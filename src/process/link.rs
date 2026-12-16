//! Phase 2 + 3: link highways to `area:highway` areas, then assign each road
//! its surface (area polygon or extruded ring) and each area its representative
//! center-line. Also splits areas where the surface of the corresponding
//! roads changes along the area.

use super::model::{AreaSplit, Ctx, Objects};
use super::shape::ProcessedTile;
use crate::geom::{
    arclens, bboxes_overlap, clip_polyline_to_poly, intersect_poly, nearest_idx, point_in_poly,
    left_normal, polyline_len, signed_area, tangent_at, V,
};
use crate::osm::model::{tag, OsmData};
use std::collections::{HashMap, HashSet};

/// Total length of a polyline after clipping it to a polygon (0 if outside).
fn clipped_len(pts: &[V], ring: &[V], holes: &[Vec<V>]) -> f64 {
    clip_polyline_to_poly(pts, ring, holes)
        .iter()
        .map(|p| polyline_len(p))
        .sum()
}

/// Link highways to areas: a road links to an area when a vertex is inside
/// the polygon AND both are on the same `layer` (default 0). Corresponding
/// roads additionally have the same class. Returns the clipped length of each
/// corresponding road inside its area (cached; used by phase 3).
pub(crate) fn link_areas(objs: &mut Objects) -> HashMap<(usize, usize), f64> {
    let mut clip = HashMap::new();
    for ai in 0..objs.areas.len() {
        for ri in 0..objs.roads.len() {
            if objs.roads[ri].layer != objs.areas[ai].layer {
                continue;
            }
            // cheap bbox prefilter before the per-vertex point-in-polygon test
            if let (Some(rbb), Some(abb)) = (objs.roads[ri].bb, objs.areas[ai].bb) {
                if !bboxes_overlap(rbb, abb) {
                    continue;
                }
            }
            let inside = objs.roads[ri].pts.iter().any(|p| {
                objs.areas[ai]
                    .bb
                    .is_none_or(|(mn, mx)| {
                        p.x >= mn.x && p.x <= mx.x && p.y >= mn.y && p.y <= mx.y
                    })
                    && point_in_poly(*p, &objs.areas[ai].outer, &objs.areas[ai].holes)
            });
            if inside && objs.roads[ri].class == objs.areas[ai].class {
                let l = clipped_len(&objs.roads[ri].pts, &objs.areas[ai].outer, &objs.areas[ai].holes);
                objs.areas[ai].corresponding.push(ri);
                objs.roads[ri].corr_areas.push(ai);
                clip.insert((ai, ri), l);
            }
        }
    }
    clip
}

/// The corresponding highway that runs longest *inside* the area defines its
/// representative center-line and its lane markings (a through-road that
/// merely touches the area must not win over the road that actually lies
/// along it) — exactly one corresponding road per area. Roads without any
/// corresponding area get an extruded surface.
pub(crate) fn assign_surfaces(
    objs: &mut Objects,
    clip: &HashMap<(usize, usize), f64>,
    out: &mut ProcessedTile,
) {
    use crate::geom::extrude_ring;
    for ai in 0..objs.areas.len() {
        let corr = objs.areas[ai].corresponding.clone();
        if corr.is_empty() {
            continue;
        }
        let mut best: Option<(usize, f64)> = None;
        for &ri in &corr {
            let l = clip[&(ai, ri)];
            if best.is_none_or(|(_, bl)| l > bl) {
                best = Some((ri, l));
            }
        }
        if let Some((ri, _)) = best {
            let clipped = clip_polyline_to_poly(
                &objs.roads[ri].pts,
                &objs.areas[ai].outer,
                &objs.areas[ai].holes,
            );
            let center = clipped
                .into_iter()
                .max_by(|a, b| polyline_len(a).total_cmp(&polyline_len(b)))
                .unwrap_or_else(|| objs.roads[ri].pts.clone());
            objs.areas[ai].best = Some(ri);
            objs.areas[ai].center = Some(center);
            if let Some(wid) = objs.areas[ai].way_id {
                out.debug_area_claims.push((wid, objs.roads[ri].id));
            }
        }
    }
    for ri in 0..objs.roads.len() {
        if !objs.roads[ri].corr_areas.is_empty() {
            // surface comes from the areas (each area draws its own polygon);
            // per-area views are built on demand in the emit phase
            continue;
        }
        let ring = extrude_ring(&objs.roads[ri].pts, objs.roads[ri].width);
        objs.roads[ri].surface = Some(ring);
        objs.roads[ri].center = Some(objs.roads[ri].pts.clone());
    }
}

/// A node is an explicit crossing node when a crossing way passes through it
/// or the node itself carries a `crossing` tag.
pub(crate) fn is_crossing_node(nid: i64, crossing_nodes: &HashSet<i64>, data: &OsmData) -> bool {
    crossing_nodes.contains(&nid)
        || data
            .node_tags
            .get(&nid)
            .is_some_and(|t| crate::osm::model::tag(t, "crossing").is_some())
}

/// Fill `road.overlays`: for every vehicle road, the extruded strips of
/// footway/cycleway/path ways that connect to it at a shared node which is
/// NOT an explicit crossing node (no crossing there — the footway is what
/// is on the ground, so the road is clipped along the strip). Only same-layer
/// connections matter (other layers are ordered by OSM layer).
pub(crate) fn assign_overlays(objs: &mut Objects, crossing_nodes: &HashSet<i64>, data: &OsmData) {
    use crate::geom::{extrude_ring, polys_overlap, ring_bbox, V};
    // node -> road indices (non-vehicle roads only need to be findable)
    let mut node_roads: HashMap<i64, Vec<usize>> = HashMap::new();
    for (fi, f) in objs.roads.iter().enumerate() {
        if f.class.is_vehicle() {
            continue;
        }
        for &n in &f.node_ids {
            node_roads.entry(n).or_default().push(fi);
        }
    }
    for ri in 0..objs.roads.len() {
        let r = &objs.roads[ri];
        if !r.class.is_vehicle() {
            continue;
        }
        // the road's own surface geometry: extruded ring, or its corresponding
        // area polygons (area roads mark lanes on the area)
        let mut refs: Vec<&[V]> = Vec::new();
        if let Some(s) = &r.surface {
            refs.push(s);
        }
        for &ai in &r.corr_areas {
            refs.push(&objs.areas[ai].outer);
        }
        if refs.is_empty() {
            continue;
        }
        // bboxes of the reference rings, precomputed for the overlap prefilter
        let ref_bbs: Vec<_> = refs.iter().map(|ring| ring_bbox(ring)).collect();
        let mut overlays: Vec<(Vec<V>, f64)> = Vec::new();
        for &n in &r.node_ids {
            if is_crossing_node(n, crossing_nodes, data) {
                continue;
            }
            for &fi in node_roads.get(&n).into_iter().flatten() {
                if fi == ri {
                    continue;
                }
                let f = &objs.roads[fi];
                if f.layer != r.layer {
                    continue;
                }
                let strip = extrude_ring(&f.pts, f.width);
                // cheap bbox prefilter before the edge-pair overlap test
                let fbb = ring_bbox(&strip);
                let overlap = refs
                    .iter()
                    .zip(&ref_bbs)
                    .any(|(ring, rbb)| match (rbb, fbb) {
                        (Some(rbb), Some(fbb)) => bboxes_overlap(*rbb, fbb) && polys_overlap(ring, &strip),
                        _ => false,
                    });
                if overlap && !overlays.iter().any(|(o, _)| o == &strip) {
                    overlays.push((strip, f.layer));
                }
            }
        }
        objs.roads[ri].overlays = overlays;
    }
}

/// Split areas where the surface of the corresponding roads changes along the
/// area (e.g. an `area:highway` whose best road way is asphalt on one side of
/// a node and concrete:plates on the other). The area polygon is cut at
/// each such change node, normal to the highway tangent there, and each piece
/// inherits the surface of the corresponding road that runs longest inside it.
/// Areas with their own `surface` tag are left alone (own tag wins).
pub(crate) fn assign_area_splits(ctx: &Ctx, objs: &mut Objects) {
    /// minimum piece area (m^2) to keep after a split — drop slivers
    const MIN_PIECE_AREA: f64 = 0.5;
    /// cap on the number of pieces per area (degenerate inputs)
    const MAX_PIECES: usize = 8;
    for ai in 0..objs.areas.len() {
        // collect first, then mutate (borrow checker)
        let (corr, best) = {
            let a = &objs.areas[ai];
            (a.corresponding.clone(), a.best)
        };
        let Some(best_ri) = best else { continue };
        if corr.len() < 2 || tag(&objs.areas[ai].tags, "surface").is_some() {
            continue;
        }
        let surf = |ri: usize| tag(&objs.roads[ri].tags, "surface").map(str::to_string);
        // only MAPPED surfaces count: a corresponding road without a surface
        // tag does not prove a surface change (it inherits like the area does)
        let mut distinct: HashSet<String> = HashSet::new();
        for &ri in &corr {
            if let Some(s) = surf(ri) {
                distinct.insert(s);
            }
        }
        if distinct.len() < 2 {
            continue;
        }
        // change nodes: nodes shared by two corresponding roads with different
        // mapped surface tags (node sets precomputed once per area)
        let node_sets: Vec<HashSet<i64>> = corr
            .iter()
            .map(|&ri| objs.roads[ri].node_ids.iter().copied().collect())
            .collect();
        let mut changes: Vec<V> = Vec::new();
        for x in 0..corr.len() {
            for y in x + 1..corr.len() {
                match (surf(corr[x]), surf(corr[y])) {
                    (Some(a), Some(b)) if a != b => {}
                    _ => continue,
                }
                for &n in &objs.roads[corr[y]].node_ids {
                    if node_sets[x].contains(&n) {
                        if let Some(p) = ctx.to_local(n) {
                            if !changes.iter().any(|c| (c - p).norm() < 0.05) {
                                changes.push(p);
                            }
                        }
                    }
                }
            }
        }
        if changes.is_empty() {
            continue;
        }
        // order the change nodes along the best road
        let best_pts = objs.roads[best_ri].pts.clone();
        let best_lens = arclens(&best_pts);
        let s_of = |p: V| -> f64 { best_lens.get(nearest_idx(&best_pts, p)).copied().unwrap_or(0.0) };
        changes.sort_by(|a, b| s_of(*a).total_cmp(&s_of(*b)));

        // split the polygon pieces at each change node
        let a = &objs.areas[ai];
        let mut pieces: Vec<(Vec<V>, Vec<Vec<V>>)> = vec![(a.outer.clone(), a.holes.clone())];
        for &c in &changes {
            if pieces.len() >= MAX_PIECES {
                break;
            }
            // find the piece containing c
            let pos = pieces
                .iter()
                .position(|(o, h)| point_in_poly(c, o, h));
            let Some(pi) = pos else { continue };
            // split direction: normal to the best road's tangent at the node
            let d = left_normal(tangent_at(&best_pts, nearest_idx(&best_pts, c)));
            let (outer, holes) = pieces.remove(pi);
            // two half-plane rectangles covering each side of the line
            // through c along d
            let bb = crate::geom::ring_bbox(&outer);
            let big = match bb {
                Some((mn, mx)) => (mx.x - mn.x).max(mx.y - mn.y).max(1.0) * 4.0 + 100.0,
                None => 1000.0,
            };
            let m = left_normal(d);
            // half-plane {q : m·(q-c) * side >= 0} as a big rectangle whose one
            // edge lies on the split line through c along d
            let half = |side: f64| -> Vec<V> {
                vec![
                    ((c + d.scale(big)) + m.scale(side * big)),
                    ((c - d.scale(big)) + m.scale(side * big)),
                    (c - d.scale(big)),
                    (c + d.scale(big)),
                ]
            };
            let mut new_pieces: Vec<(Vec<V>, Vec<Vec<V>>)> = Vec::new();
            for side in [1.0f64, -1.0] {
                for (po, ph) in intersect_poly(&outer, &holes, &half(side)) {
                    if signed_area(&po).abs() >= MIN_PIECE_AREA {
                        new_pieces.push((po, ph));
                    }
                }
            }
            if new_pieces.len() >= 2 {
                pieces.extend(new_pieces);
            } else {
                pieces.insert(pi, (outer, holes));
            }
        }
        if pieces.len() < 2 {
            continue;
        }
        // donor road per piece: the corresponding road running longest inside it
        let mut splits: Vec<AreaSplit> = Vec::new();
        for (outer, holes) in pieces {
            let mut donor: Option<(usize, f64)> = None;
            for &ri in &corr {
                let l = clipped_len(&objs.roads[ri].pts, &outer, &holes);
                if donor.is_none_or(|(_, bl)| l > bl) {
                    donor = Some((ri, l));
                }
            }
            splits.push(AreaSplit {
                outer,
                holes,
                donor: donor.map(|(ri, _)| ri),
            });
        }
        objs.areas[ai].splits = splits;
    }
}
