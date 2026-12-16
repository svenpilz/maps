//! Traffic signals: a stop line (Haltlinie) through each
//! `highway=traffic_signals` node on a road.
//!
//! Scheme: the stop line always runs through the signal node, on the road
//! surface (the geometry polygon of its `area:highway` areas, or the extruded
//! ring of an area-less road). One line per signal node, even when the node is
//! shared by several ways (a way split at the signal): the tangent is the
//! average of the tangents of all roads through the node.
//!  - case 1, node not on a common area boundary: the line is normal to the
//!    road tangent at the node and connects kerb to kerb — both ends are
//!    extended by a ray to the area outline and the line is clipped by the
//!    polygon;
//!  - case 2, node on the common boundary of two `area:highway` areas (a
//!    junction outline; the boundary may pass through the node without the
//!    node being a vertex of both rings): the line runs along that common
//!    boundary through the node;
//!  - oneway road: the line covers the whole width (the signal's direction is
//!    ignored); bidirectional road: only the signaled direction's side
//!    (`traffic_signals:direction=backward` = left of the travel direction) —
//!    half the width when both directions have the same number of lanes.

use super::{quad_overlaps_overlays, quad_patch_obstructed, z_off_of, Area, Ctx, ProcessedTile, Road, Shape};
use crate::geom::*;
use crate::layers::{self, Layer};
use crate::osm::model::tag;
use std::collections::HashSet;

pub(crate) fn process_signal(
    ctx: &Ctx,
    rids: &[usize],
    roads: &[Road],
    areas: &[Area],
    nid: i64,
    nt: &osmpbfreader::Tags,
    out: &mut ProcessedTile,
) {
    let p = match ctx.to_local(nid) {
        Some(p) => p,
        None => return,
    };
    let r0 = &roads[rids[0]];
    // the signal applies to one direction of the way
    // (`traffic_signals:direction=backward` faces oncoming traffic);
    // only used for bidirectional roads
    let backward = matches!(
        tag(nt, "traffic_signals:direction").or_else(|| tag(nt, "direction")),
        Some("backward")
    );
    // merged oneway: nonzero only when all roads through the node agree
    // (a way split at the signal node keeps the same oneway value)
    let oneway = if rids.iter().all(|&ri| roads[ri].oneway == r0.oneway) {
        r0.oneway
    } else {
        0
    };

    // the road surface: union of all areas the roads correspond to (for
    // area-less roads: their extruded ring)
    let mut polys: Vec<(&[V], &[Vec<V>])> = Vec::new();
    let mut seen: HashSet<usize> = HashSet::new();
    for &ri in rids {
        let r = &roads[ri];
        if !r.corr_areas.is_empty() {
            for &ai in &r.corr_areas {
                if seen.insert(ai) {
                    polys.push((areas[ai].outer.as_slice(), areas[ai].holes.as_slice()));
                }
            }
        } else if let Some(s) = &r.surface {
            polys.push((s.as_slice(), r.surface_holes.as_slice()));
        }
    }
    if polys.is_empty() {
        return;
    }

    // tangent at the node: average of the per-road tangents at the nearest
    // vertex, oriented by travel direction and aligned with the first road
    let mut t_acc = V::new(0.0, 0.0);
    for (k, &ri) in rids.iter().enumerate() {
        let r = &roads[ri];
        let mut t = tangent_at(&r.pts, nearest_idx(&r.pts, p));
        if r.oneway == -1 {
            t = t.scale(-1.0);
        }
        if k > 0 && t_acc.dot(&t) < 0.0 {
            t = t.scale(-1.0);
        }
        t_acc += t;
    }
    let n = left_normal(normalize_or_zero(t_acc));

    // case detection: a common boundary of areas through the node (junction
    // outline — also between two junction areas) wins over the normal line
    let chain = common_boundary_chain(p, areas);
    let line: Vec<V> = if polyline_len(&chain) >= 1.0 {
        direction_half(&chain, p, n, oneway, backward)
    } else {
        normal_line(p, n, r0, oneway, backward, &polys)
    };

    emit_stop_line(&line, ctx, r0, &polys, areas, out);
}

/// Kerb-to-kerb extent of the line through `p` along `dir` within the union
/// of the surface polygons, as `(s0, s1)` with `s0 <= 0 <= s1` (signed
/// distance along `dir` from `p`). Computed by clipping a long line to the
/// polygons and taking the merged run containing `p` — a ray cast from `p`
/// is unreliable when the node sits on a surface boundary (the area may get
/// narrow right at the node, and the ray then exits immediately even though
/// the surface continues along the line). None when `p` is outside all polys.
fn line_extent_union(p: V, dir: V, polys: &[(&[V], &[Vec<V>])]) -> Option<(f64, f64)> {
    const BIG: f64 = 1e4;
    // merge gap: adjacent surface polygons share a boundary, so allow a
    // small gap (OSM coordinate rounding leaves slivers up to ~10 cm at shared
    // edges; quads inside a real gap are still dropped by the per-quad
    // center-in-surface test in emit_stop_line)
    const MERGE_GAP: f64 = 0.25;
    let line = [(p - dir.scale(BIG)), (p + dir.scale(BIG))];
    let mut ivs: Vec<(f64, f64)> = Vec::new();
    for (outer, holes) in polys {
        for part in clip_polyline_to_poly(&line, outer, holes) {
            let mut a = f64::INFINITY;
            let mut b = f64::NEG_INFINITY;
            for q in &part {
                let s = (q - p).dot(&dir);
                a = a.min(s);
                b = b.max(s);
            }
            if b > a {
                ivs.push((a, b));
            }
        }
    }
    ivs.sort_by(|x, y| x.0.total_cmp(&y.0));
    let mut merged: Vec<(f64, f64)> = Vec::new();
    for (a, b) in ivs {
        if let Some(last) = merged.last_mut() {
            if a <= last.1 + MERGE_GAP {
                last.1 = last.1.max(b);
                continue;
            }
        }
        merged.push((a, b));
    }
    for (a, b) in &merged {
        if *a <= 1e-9 && *b >= -1e-9 {
            return Some((*a, *b));
        }
    }
    None
}

/// Case 1: straight line through `p` along the road normal `n`, spanning the
/// signaled width; both ends kerb to kerb — the extent of the line through
/// the node within the union of the surface polygons (fallback: rays to the
/// surface outline, then half the tagged width).
fn normal_line(p: V, n: V, r: &Road, oneway: i8, backward: bool, polys: &[(&[V], &[Vec<V>])]) -> Vec<V> {
    let (s0, s1) = match line_extent_union(p, n, polys) {
        Some(ext) => ext,
        None => {
            let dl = ray_exit_union(p, n, polys).unwrap_or(r.width / 2.0);
            let dr = ray_exit_union(p, n.scale(-1.0), polys).unwrap_or(r.width / 2.0);
            (-dr, dl)
        }
    };
    let (s0, s1) = if oneway != 0 {
        // oneway: the signal signals the whole road — full width
        (s0, s1)
    } else {
        // bidirectional: only the signaled direction's side; the direction
        // boundary sits at the lane-count fraction of the width
        let total = (r.lanes_fwd + r.lanes_bwd).max(1) as f64;
        let w = s1 - s0;
        if backward {
            (s1 - r.lanes_bwd as f64 / total * w, s1)
        } else {
            (s0, s0 + r.lanes_fwd as f64 / total * w)
        }
    };
    vec![(p + n.scale(s0)), (p + n.scale(s1))]
}

/// Case 2: the common boundary of areas through `p` — ring edges of two or
/// more areas that pass through `p` (an edge may pass through `p` without `p`
/// being one of its vertices; the edge is split at `p`). The boundary counts
/// when >= 2 distinct areas share the sub-edge, at least one of them is a
/// `junction=yes` area and all of them are vehicle-class areas (road
/// surface) — that is a junction outline, also between two junction areas
/// (e.g. two junction decks sharing an edge). The stop line then follows the
/// common directly reachable boundary edges of both areas. Returns the
/// chain `[q1, p, q2]` of the straightest pair of shared sub-edges through
/// `p`, or empty.
fn common_boundary_chain(p: V, areas: &[Area]) -> Vec<V> {
    // how close a ring edge must pass to p to count as "through p" (OSM node
    // coords are rounded, so a shared edge can be a few mm off the node)
    const EPS: f64 = 0.05;
    // sub-edges from p to the far endpoint of every ring edge through p,
    // flagged when the edge is directly reachable from p (p is one of its
    // endpoints)
    let mut subs: Vec<(V, usize, bool)> = Vec::new(); // (other endpoint, area idx, incident)
    for (ai, a) in areas.iter().enumerate() {
        let ring = &a.outer;
        let m = ring.len();
        for i in 0..m {
            let e0 = ring[i];
            let e1 = ring[(i + 1) % m];
            let ab = e1 - e0;
            if ab.dot(&ab) < 1e-12 {
                continue;
            }
            let t = ((p - e0).dot(&ab) / ab.dot(&ab)).clamp(0.0, 1.0);
            if (p - (e0 + ab.scale(t))).norm() > EPS {
                continue;
            }
            let incident = (e0 - p).norm() <= 1e-9 || (e1 - p).norm() <= 1e-9;
            if (e0 - p).norm() > 1e-9 {
                subs.push((e0, ai, incident));
            }
            if (e1 - p).norm() > 1e-9 {
                subs.push((e1, ai, incident));
            }
        }
    }
    // group the sub-edges geometrically; a group is a common boundary when >= 2
    // distinct areas contribute, at least one junction area and all
    // contributors are vehicle-class areas (road surface)
    let mut common: Vec<(V, bool)> = Vec::new(); // (other endpoint, directly reachable)
    for (i, (q, ai, incident)) in subs.iter().enumerate() {
        let mut junction = false;
        let mut all_vehicle = true;
        let mut shared = false;
        for (j, (q2, aj, _)) in subs.iter().enumerate() {
            if j == i || *aj == *ai || (q - *q2).norm() > 1e-9 {
                continue;
            }
            shared = true;
            if areas[*aj].junction {
                junction = true;
            }
            if !areas[*aj].class.is_vehicle() {
                all_vehicle = false;
            }
        }
        if areas[*ai].junction {
            junction = true;
        }
        if !areas[*ai].class.is_vehicle() {
            all_vehicle = false;
        }
        if shared && junction && all_vehicle && !common.iter().any(|(c, _)| (c - *q).norm() < 1e-9) {
            common.push((*q, *incident));
        }
    }
    // prefer the directly reachable (incident) boundary edges when any exist
    if common.iter().any(|(_, inc)| *inc) {
        common.retain(|(_, inc)| *inc);
    }
    if common.len() < 2 {
        return Vec::new();
    }
    // pick the straightest pair of sub-edges through p
    let mut best: Option<(usize, usize)> = None;
    let mut best_dot = -1.0f64;
    for i in 0..common.len() {
        for j in i + 1..common.len() {
            let di = normalize_or_zero(common[i].0 - p);
            let dj = normalize_or_zero(common[j].0 - p);
            let d = di.dot(&dj).abs();
            if d > best_dot {
                best_dot = d;
                best = Some((i, j));
            }
        }
    }
    let (i, j) = match best {
        Some(b) => b,
        None => return Vec::new(),
    };
    vec![common[i].0, p, common[j].0]
}

/// Keep only the signaled direction's half of a boundary chain through `p`
/// (oneway: the whole chain; the signal direction is ignored).
fn direction_half(chain: &[V], p: V, n: V, oneway: i8, backward: bool) -> Vec<V> {
    if oneway != 0 || chain.len() < 2 {
        return chain.to_vec();
    }
    // split the chain at the point nearest p into two halves; keep the one on
    // the signaled side of the road normal
    let k = chain
        .iter()
        .enumerate()
        .min_by(|a, b| (a.1 - p).norm().total_cmp(&(b.1 - p).norm()))
        .map_or(0, |(i, _)| i);
    let a = &chain[..=k];
    let b = &chain[k..];
    let mean_side = |pts: &[V]| -> f64 {
        pts.iter().map(|q| (q - p).dot(&n)).sum::<f64>() / pts.len() as f64
    };
    let want_left = backward; // backward signals the left side of travel
    let pick = |pts: &[V]| mean_side(pts) >= 0.0;
    if pick(a) == want_left && polyline_len(a) >= 0.05 {
        a.to_vec()
    } else if pick(b) == want_left && polyline_len(b) >= 0.05 {
        b.to_vec()
    } else {
        chain.to_vec()
    }
}

/// Clip the stop line by the surface polygons, cut it into short segments,
/// and emit one ribbon quad per segment that lies on the surface and is not
/// across a physical patch (traffic island, prohibited, footway area).
fn emit_stop_line(
    line: &[V],
    ctx: &Ctx,
    r: &Road,
    polys: &[(&[V], &[Vec<V>])],
    areas: &[Area],
    out: &mut ProcessedTile,
) {
    let src_nodes = r.src_nodes_for(areas);
    if line.len() < 2 || polyline_len(line) < 0.05 {
        return;
    }
    let w = ctx.country.stop_line_width();
    let center_in = |q: &[V; 4]| -> bool {
        let c = V::new(
            (q[0].x + q[1].x + q[2].x + q[3].x) / 4.0,
            (q[0].y + q[1].y + q[2].y + q[3].y) / 4.0,
        );
        polys.iter().any(|(o, h)| point_in_poly(c, o, h))
    };
    let mut quads_out: Vec<[V; 4]> = Vec::new();
    // overlay bboxes, precomputed for the per-quad overlap prefilter
    let overlay_bboxes: Vec<Option<(V, V)>> = r
        .overlays
        .iter()
        .map(|(ring, _)| crate::geom::ring_bbox(ring))
        .collect();
    // clip by each surface polygon (the union of the road's areas); each part
    // becomes a ribbon with SHARED vertices at its joints (no gaps at bends
    // — the per-edge quads are parallelograms), subdivided into <= 0.5 m
    // pieces so the per-quad tests cut the line off at kerbs and patches
    // instead of dropping it whole
    for (outer, holes) in polys {
        // only the first inside run per surface polygon: once the line leaves
        // the road geometry it stops and is not drawn again where it would
        // re-enter the same polygon
        let Some(part) = clip_polyline_to_poly_first(line, outer, holes) else {
            continue;
        };
        // Drop clip-boundary artifacts (off-line vertices appended by Clipper)
        let part = project_to_line(&part, line, 1e-4);
        {
            if part.len() < 2 || polyline_len(&part) < 0.05 {
                continue;
            }
            for q in ribbon_quads_subdivided(&part, w, 0.5) {
                // a line on an edge shared by two surface polygons is kept
                // by both — emit it only once; also never over a connected
                // footway/cycleway strip (no crossing node there)
                if center_in(&q)
                    && !quad_patch_obstructed(&q, &r.corr_areas, r.layer, areas)
                    && !quad_overlaps_overlays(&q, &r.overlays, &overlay_bboxes, r.layer)
                    && !quads_out.contains(&q)
                {
                    quads_out.push(q);
                }
            }
        }
    }
    if !quads_out.is_empty() {
        out.shapes.push(Shape::quads(
            Layer::StopLine,
            z_off_of(r.layer),
            layers::colors::STOP_LINE,
            quads_out,
        ).with_src_nodes(src_nodes.clone()));
        out.stats.stop_lines += 1;
    }
}
