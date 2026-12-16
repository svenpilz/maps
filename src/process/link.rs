//! Phase 2 + 3: link highways to `area:highway` areas, then assign each road
//! its surface (area polygon or extruded ring) and each area its representative
//! center-line. Also splits areas where the surface of the area's own
//! corresponding highway changes along the area.

use super::model::{AreaMarkings, AreaSplit, Ctx, LayerCopy, Objects, MIN_RUN_LEN};
use super::shape::ProcessedTile;
use crate::geom::{
    cumulative_arclengths, bboxes_overlap, clip_polyline_to_poly, intersect_poly, nearest_idx, point_in_poly,
    left_normal, polys_overlap, polyline_len, ring_bbox, signed_area, subtract_polys, tangent_at,
    sample_range, V,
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

/// Minimum clipped length (meters) for a road to count as "running inside"
/// an area for longest-inside selection. A road that merely touches the area
/// at a shared node has zero clipped length and must not win over a road
/// that actually runs through it.
const MIN_CLIPPED_LEN: f64 = 0.01;

/// Do road and area share at least one source node? A shared vertex means
/// the road is CONNECTED to the area (its centerline crosses or ends at the
/// area boundary at a common node) — as opposed to merely passing over it.
/// `area_nodes` is the precomputed HashSet of the area's node IDs (building
/// it per call would be O(n) anyway; callers in hot loops precompute once).
fn road_shares_node(road: &super::model::Road, area_nodes: &HashSet<i64>) -> bool {
    road.node_ids.iter().any(|n| area_nodes.contains(n))
}

/// Does a road vertex lie strictly inside the area polygon (bbox-prefiltered
/// by the caller's pair check)?
fn road_vertex_inside(road: &super::model::Road, area: &super::model::Area) -> bool {
    road.pts.iter().any(|p| {
        area.bbox.is_none_or(|(mn, mx)| {
            p.x >= mn.x && p.x <= mx.x && p.y >= mn.y && p.y <= mx.y
        }) && point_in_poly(*p, &area.outer, &area.holes)
    })
}

/// Does a road link to an area geometrically? True when a road vertex is
/// strictly inside the area polygon, OR when the road shares a source node
/// with the area (boundary touch — the centerline ends at the area edge,
/// e.g. a road transitioning onto a bridge area). Bbox-prefiltered by the
/// caller. `area_nodes` is the precomputed HashSet of the area's node IDs.
fn road_links_to_area(road: &super::model::Road, area: &super::model::Area, area_nodes: &HashSet<i64>) -> bool {
    road_shares_node(road, area_nodes) || road_vertex_inside(road, area)
}

/// Link highways to areas and establish the corresponding highways.
///
/// A road LINKS to an area when it geometrically touches it (shared node or
/// vertex inside the polygon) and either shares its OSM `layer` (default 0)
/// or meets the before/after-bridge special case: the area overlaps a
/// `man_made=bridge` polygon on the road's own layer AND road and area share
/// at least one vertex — across layers the road must be connected to the
/// area, not merely pass over it (overlay).
/// Linking is class-agnostic and many-to-many — a highway can be linked to
/// multiple areas, and class never prevents a link.
///
/// A road CORRESPONDS to an area when it links AND has the same class and
/// layer. Only corresponding roads define the area's center-line, lanes,
/// stop lines and surface properties. Returns the clipped length of each
/// corresponding road inside its area (cached; used by phase 3).
///
/// Areas without an explicit `layer` tag first inherit their layer from the
/// best (longest) corresponding road on any layer — an `area:highway` bridge
/// deck missing its `layer` tag adopts layer=1 from the `bridge=yes` highway
/// running through it, instead of defaulting to layer 0 and mismatching.
pub(crate) fn link_areas(objs: &mut Objects) -> HashMap<(usize, usize), f64> {
    // Precompute node-id sets per area: road_shares_node is called in the
    // O(areas × roads) loops below and a linear `contains` scan per call
    // would be O(area_nodes) each time.
    let area_node_sets: Vec<HashSet<i64>> = objs
        .areas
        .iter()
        .map(|a| a.node_ids.iter().copied().collect())
        .collect();

    // Pass 1: layer inheritance for areas without an explicit layer tag.
    for ai in 0..objs.areas.len() {
        if objs.areas[ai].layer_explicit {
            continue;
        }
        let mut best: Option<(usize, f64)> = None;
        for ri in 0..objs.roads.len() {
            if objs.roads[ri].class != objs.areas[ai].class {
                continue;
            }
            if let (Some(road_bbox), Some(area_bbox)) = (objs.roads[ri].bbox, objs.areas[ai].bbox) {
                if !bboxes_overlap(road_bbox, area_bbox) {
                    continue;
                }
            }
            if road_links_to_area(&objs.roads[ri], &objs.areas[ai], &area_node_sets[ai]) {
                let l = clipped_len(&objs.roads[ri].pts, &objs.areas[ai].outer, &objs.areas[ai].holes);
                if l > MIN_CLIPPED_LEN && best.is_none_or(|(_, best_len)| l > best_len) {
                    best = Some((ri, l));
                }
            }
        }
        if let Some((ri, _)) = best {
            objs.areas[ai].layer = objs.roads[ri].layer;
        }
    }

    // Bridge polygons for the before/after-bridge special case: (OSM id,
    // layer, bbox, outer ring), cloned so the loops below can mutate objs.
    type BridgeRef = (i64, f64, Option<(V, V)>, Vec<V>);
    let bridges: Vec<BridgeRef> = objs
        .bridges
        .iter()
        .map(|(id, b)| {
            (
                *id,
                super::tags::layer_of(&b.tags),
                ring_bbox(&b.outer),
                b.outer.clone(),
            )
        })
        .collect();

    // Pass 2: linking (class-agnostic) and corresponding (same class+layer).
    let mut clip = HashMap::new();
    for ai in 0..objs.areas.len() {
        for ri in 0..objs.roads.len() {
            // cheap bbox prefilter before the per-vertex point-in-polygon test
            if let (Some(road_bbox), Some(area_bbox)) = (objs.roads[ri].bbox, objs.areas[ai].bbox) {
                if !bboxes_overlap(road_bbox, area_bbox) {
                    continue;
                }
            }
            let shares = road_shares_node(&objs.roads[ri], &area_node_sets[ai]);
            if !shares && !road_vertex_inside(&objs.roads[ri], &objs.areas[ai]) {
                continue;
            }
            let same_layer = objs.roads[ri].layer == objs.areas[ai].layer;
            // before/after-bridge special case: a road on another layer still
            // links when the area overlaps a man_made=bridge polygon on the
            // road's own layer — but only when road and area share a vertex:
            // the road must be CONNECTED to the area, not merely pass over
            // it (overlay). E.g. a bridge highway crossing a lower-layer
            // junction area that extends under the bridge end shares the
            // boundary node; a bridge passing over a motorway deck without
            // shared vertices does not link.
            let bridge_link = !same_layer
                && shares
                && bridges.iter().any(|(_, bridge_layer, bridge_bbox, outer)| {
                    *bridge_layer == objs.roads[ri].layer
                        && match (objs.areas[ai].bbox, *bridge_bbox) {
                            (Some(a), Some(b)) => bboxes_overlap(a, b),
                            _ => true,
                        }
                        && polys_overlap(&objs.areas[ai].outer, outer)
                });
            if !same_layer && !bridge_link {
                continue;
            }
            // link — class does not prevent linking; a road can be linked to
            // multiple areas
            objs.areas[ai].linked.push(ri);
            objs.roads[ri].linked_areas.push(ai);
            // correspond — only the correct class and layer
            if same_layer && objs.roads[ri].class == objs.areas[ai].class {
                let l = clipped_len(&objs.roads[ri].pts, &objs.areas[ai].outer, &objs.areas[ai].holes);
                objs.areas[ai].corresponding.push(ri);
                objs.roads[ri].corr_areas.push(ai);
                clip.insert((ai, ri), l);
            }
        }
    }

    // Pass 3: multi-layer deck renderings. An area holding highways at
    // multiple layers (cross-layer before/after-bridge links) is rendered for
    // those layers too: one copy per (layer, bridge polygon), clipped to the
    // area's overlap with that bridge — the region that justifies the link.
    //
    // The copy regions are SUBTRACTED from the area's own-layer deck
    // (`layer_remainder`): the bridge-overlap part of the area belongs to the
    // copy's layer, and deck plus copy must not overlap. Both carry the
    // area's source nodes, so the drive mode's connected-layer transition
    // (shared source nodes) would otherwise let the car drop from the copy
    // onto the own-layer deck anywhere in the overlap — e.g. mid-bridge over
    // a motorway passing below. The remainder is computed as the DIFFERENCE
    // of the same polygons the copies are the INTERSECTION of (identical
    // subject and clip inputs to the same clipper), so the cut vertices are
    // bit-identical in both derived polygons and the two fit together
    // without gaps or overlaps; layer transitions between them happen only
    // across their shared boundary (the bridge end — the connected ramp).
    for ai in 0..objs.areas.len() {
        let mut layers: Vec<f64> = Vec::new();
        for &ri in &objs.areas[ai].linked {
            let l = objs.roads[ri].layer;
            if l != objs.areas[ai].layer && !layers.contains(&l) {
                layers.push(l);
            }
        }
        if layers.is_empty() {
            continue;
        }
        let mut seen: Vec<(f64, i64)> = Vec::new();
        // bridge rings that produced a copy — the cut lines for the remainder
        let mut cut_rings: Vec<Vec<V>> = Vec::new();
        for (bridge_id, bridge_layer, bridge_bbox, outer) in &bridges {
            if !layers.contains(bridge_layer) || seen.contains(&(*bridge_layer, *bridge_id)) {
                continue;
            }
            if let (Some(area_bbox), Some(bridge_bbox)) = (objs.areas[ai].bbox, *bridge_bbox) {
                if !bboxes_overlap(area_bbox, bridge_bbox) {
                    continue;
                }
            }
            if !polys_overlap(&objs.areas[ai].outer, outer) {
                continue;
            }
            seen.push((*bridge_layer, *bridge_id));
            let mut kept = false;
            for (piece_outer, piece_holes) in
                intersect_poly(&objs.areas[ai].outer, &objs.areas[ai].holes, outer)
            {
                if signed_area(&piece_outer).abs() >= 0.05 {
                    kept = true;
                    objs.areas[ai].layer_copies.push(LayerCopy {
                        layer: *bridge_layer,
                        outer: piece_outer,
                        holes: piece_holes,
                    });
                }
            }
            if kept {
                cut_rings.push(outer.clone());
            }
        }
        if !cut_rings.is_empty() {
            let (outer, holes) =
                (objs.areas[ai].outer.clone(), objs.areas[ai].holes.clone());
            objs.areas[ai].layer_remainder = subtract_polys(&outer, &holes, &cut_rings);
        }
    }
    clip
}

/// Cosine of the direction-clustering tolerance (30°): corresponding roads
/// whose travel directions through an area differ by less than this count as
/// the same direction (split ways of one street); near-opposite directions
/// (dot <= -DIR_TOL_COS) count as opposite directions.
const DIR_TOL_COS: f64 = 0.8660254;

/// Classify each area's lane-marking behavior from its corresponding
/// highways ([`AreaMarkings`]). Runs after linking: an area whose
/// corresponding highways all run the SAME direction through it (one street,
/// possibly split into several ways — ways of one street, equal name/ref,
/// always count as one direction even when the street bends inside the
/// deck) keeps the normal best-road markings; an area where corresponding
/// highways meet in DIFFERENT directions is a junction deck and gets no lane
/// markings — except the special link junction: exactly two
/// opposite-direction oneway `dual_carriageway=yes` groups of the same class
/// connected within the area, where markings continue per direction
/// (rendered in [`super::lanes`]). Directions are the tangent at the
/// arc-length midpoint of each road's longest clipped part (not the endpoint
/// chord, which misrepresents bending roads).
pub(crate) fn classify_area_markings(objs: &mut Objects) {
    for ai in 0..objs.areas.len() {
        let corr = objs.areas[ai].corresponding.clone();
        if corr.len() < 2 {
            continue;
        }
        let (outer, holes) = (&objs.areas[ai].outer, &objs.areas[ai].holes);
        // Travel direction of each corresponding road that RUNS THROUGH the
        // area: direction of its longest clipped part, flipped for
        // oneway=-1 (travel against the way direction). Bidirectional roads
        // (oneway=0) contribute an unoriented axis.
        struct Run {
            dir: V,
            oriented: bool,
            dual: bool,
            /// Street identity (name, else ref) — ways of one street always
            /// cluster together (a street bending inside the deck must not
            /// split into "different directions").
            street: Option<String>,
        }
        let mut runs: Vec<Run> = Vec::new();
        for &ri in &corr {
            let r = &objs.roads[ri];
            let part = clip_polyline_to_poly(&r.pts, outer, holes)
                .into_iter()
                .max_by(|a, b| polyline_len(a).total_cmp(&polyline_len(b)));
            let Some(part) = part else { continue };
            if polyline_len(&part) < MIN_RUN_LEN {
                continue;
            }
            // Travel direction through the area: tangent at the arc-length
            // midpoint of the clipped part, averaged over a small window (so
            // a vertex kink exactly at the midpoint does not skew it) — not
            // the endpoint chord, which misrepresents roads that bend
            // significantly inside the area (a road entering from the west
            // and exiting north has a northeast chord although its actual
            // travel direction through the middle of the deck is different).
            let arclengths = cumulative_arclengths(&part);
            let total = arclengths.last().copied().unwrap_or(0.0);
            let half = total / 2.0;
            let w = (total / 4.0).min(2.0);
            let window =
                sample_range(&part, &arclengths, (half - w).max(0.0), (half + w).min(total));
            let d = match (window.first(), window.last()) {
                (Some(a), Some(b)) if (*b - *a).norm() > 1e-9 => *b - *a,
                _ => continue,
            };
            let mut dir = d.normalize();
            if r.oneway == -1 {
                dir = -dir;
            }
            runs.push(Run {
                dir,
                oriented: r.oneway != 0,
                dual: tag(&r.tags, "dual_carriageway") == Some("yes"),
                street: tag(&r.tags, "name")
                    .or_else(|| tag(&r.tags, "ref"))
                    .map(str::to_string),
            });
        }
        if runs.len() < 2 {
            continue;
        }
        // Direction clustering. A run joins a cluster when it matches ANY
        // member (not just the first — greedy representative matching drifts
        // on gradually bending streets): same signed direction for two oneway
        // roads, same axis (either sign) when one is bidirectional.
        // Additionally, ways of the SAME street (equal name/ref) always
        // cluster together — a street bending inside the deck must not split
        // into "different directions" — unless they are opposite oneway
        // directions (the two carriageways of a dual carriageway share the
        // street name but must stay separate clusters).
        let mut clusters: Vec<Vec<usize>> = Vec::new();
        for (i, run) in runs.iter().enumerate() {
            let mut joined = false;
            for cluster in clusters.iter_mut() {
                let matches = cluster.iter().any(|&j| {
                    let other = &runs[j];
                    let dot = run.dir.dot(&other.dir);
                    let dir_match = if run.oriented && other.oriented {
                        dot >= DIR_TOL_COS
                    } else {
                        dot.abs() >= DIR_TOL_COS
                    };
                    let same_street = match (&run.street, &other.street) {
                        (Some(a), Some(b)) if a == b => {
                            !(run.oriented && other.oriented && dot <= -DIR_TOL_COS)
                        }
                        _ => false,
                    };
                    dir_match || same_street
                });
                if matches {
                    cluster.push(i);
                    joined = true;
                    break;
                }
            }
            if !joined {
                clusters.push(vec![i]);
            }
        }
        if clusters.len() == 1 {
            continue; // all corresponding roads run the same direction
        }
        // Junction deck. Special link junction: exactly two anti-parallel
        // oneway direction groups, all tagged dual_carriageway=yes (same
        // class is guaranteed — corresponding roads share the area's class).
        // Cluster direction = mean of member directions (all oriented in the
        // special case, so the signs are meaningful).
        let mean_dir = |cluster: &Vec<usize>| -> V {
            let mut m = V::new(0.0, 0.0);
            for &j in cluster.iter() {
                m += runs[j].dir;
            }
            if m.norm() < 1e-9 {
                runs[cluster[0]].dir
            } else {
                m.normalize()
            }
        };
        let special = clusters.len() == 2
            && runs.iter().all(|r| r.oriented && r.dual)
            && mean_dir(&clusters[0]).dot(&mean_dir(&clusters[1])) <= -DIR_TOL_COS;
        objs.areas[ai].markings = if special {
            AreaMarkings::DualCarriagewayLink
        } else {
            AreaMarkings::Junction
        };
    }
}

/// The corresponding highway that runs longest *inside* the area defines its
/// representative center-line and its lane markings (a through-road that
/// merely touches the area must not win over the road that actually lies
/// along it) — exactly one corresponding road per area. Roads without any
/// corresponding area get an extruded surface.
///
/// BUG (known, see todo): picking a single "best" road by longest clipped
/// segment means the area's centerline can end up far from where street
/// furniture actually stands. Linear ways fully inside the area are skipped
/// at emit (road_fully_inside_areas), so the area polygon is the only
/// drivable surface — and its centerline is this one longest segment. For
/// Wielandstraße (area ways 1115383773/1114964723, linear ways
/// 1103954184/1103954187) the drive-index centerline ends up 61.9 m from
/// lamp node 7826696248 while the actual street edge is 4.5 m away
/// (reference node 10102162281). Lamp orientation
/// (drive::nearest_high_class_surface) then can't find the street within
/// its search radius and falls back to a footway. Fix directions: keep all
/// clipped segments as the centerline instead of only the longest, or pick
/// the segment nearest to each query point rather than a single global
/// "best" road.
#[cfg_attr(not(feature = "debug-hooks"), allow(unused_variables))]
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
            if l > MIN_CLIPPED_LEN && best.is_none_or(|(_, best_len)| l > best_len) {
                best = Some((ri, l));
            }
        }
        if let Some((ri, _)) = best {
            let clipped = clip_polyline_to_poly(
                &objs.roads[ri].pts,
                &objs.areas[ai].outer,
                &objs.areas[ai].holes,
            );
            let Some(center) = clipped
                .into_iter()
                .max_by(|a, b| polyline_len(a).total_cmp(&polyline_len(b)))
            else {
                // No clipped part — the road does not actually run inside
                // the area (should not happen with MIN_CLIPPED_LEN filtering,
                // but defend against fp discrepancies). Leave best/center unset
                // rather than falling back to the full unclipped road.
                continue;
            };
            objs.areas[ai].best = Some(ri);
            objs.areas[ai].center = Some(center);
            #[cfg(feature = "debug-hooks")]
            if objs.areas[ai].osm_id > 0 {
                out.debug_area_claims.push((objs.areas[ai].osm_id, objs.roads[ri].id));
            }
        }
    }
    for ri in 0..objs.roads.len() {
        if !objs.roads[ri].corr_areas.is_empty() {
            // surface comes from the areas (each area draws its own polygon);
            // per-area views are built on demand in the emit phase
            continue;
        }
        let (ring, holes) = extrude_ring(&objs.roads[ri].pts, objs.roads[ri].width);
        objs.roads[ri].surface_bbox = ring_bbox(&ring);
        objs.roads[ri].surface_holes = holes;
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
/// ways that connect to it at a shared node which is NOT an explicit
/// crossing node.
///
/// Same-layer connections: only non-vehicle ways (footway/cycleway/path)
/// clip the road — no crossing there, the footway is what is on the ground,
/// so the road is clipped along the strip.
///
/// Different-layer connections (a road transitioning onto a bridge or into
/// a tunnel at a shared node): the LOWER-layer way's surface is clipped
/// against the higher-layer way's extruded strip — their extruded surfaces
/// must not overlap at the layer-transition node (A→B→C: the generated
/// geometry for A→B and B→C must not overlap at B). Only the lower layer is
/// clipped: clipping both directions against each other's unclipped geometry
/// can still leave an overlap in the middle, while clipping only the lower
/// layer makes the higher-layer surface (bridge deck) the clean boundary at
/// the connection node. Without this clipping, the end caps of the two
/// extruded surfaces overlap at the shared node (different widths/angles),
/// causing false overlap detection downstream (e.g. the occlusion-transparency
/// feature dimming a bridge that is merely connected to the road, not passing
/// over it).
pub(crate) fn assign_overlays(objs: &mut Objects, crossing_nodes: &HashSet<i64>, data: &OsmData) {
    use crate::geom::{extrude_ring, polys_overlap, ring_bbox, V};
    // node -> road indices (ALL roads: non-vehicle ways for same-layer
    // footway clipping, any way for different-layer bridge transitions)
    let mut node_roads: HashMap<i64, Vec<usize>> = HashMap::new();
    for (fi, f) in objs.roads.iter().enumerate() {
        for &n in &f.node_ids {
            node_roads.entry(n).or_default().push(fi);
        }
    }
    // Cache of extruded strips per road index: the same footway/bridge way
    // can connect to many vehicle roads, and extruding its strip per pair
    // would redo the ClipperOffset work each time. The ring is cloned into
    // each consumer's overlays (unavoidable — overlays owns the Vec), but
    // the expensive extrusion runs once per source road.
    let mut strip_cache: Vec<Option<(Vec<V>, Option<(V, V)>)>> = vec![None; objs.roads.len()];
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
        let ref_bboxes: Vec<_> = refs.iter().map(|ring| ring_bbox(ring)).collect();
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
                if f.layer == r.layer {
                    // same layer: only non-vehicle ways clip the road (the
                    // footway is what is on the ground at the connection)
                    if f.class.is_vehicle() {
                        continue;
                    }
                } else if f.layer < r.layer {
                    // different layer: only the LOWER-layer surface is
                    // clipped against the higher one. Clipping both directions
                    // against each other's unclipped geometry can still leave
                    // an overlap in the middle; clipping only the lower layer
                    // makes the higher-layer surface (bridge deck) the clean
                    // boundary at the connection node.
                    continue;
                }
                // different layer (higher): bridge/tunnel transition — the
                // lower-layer road is clipped against this strip.
                // Cheap prefilter before the expensive extrusion: the strip
                // stays within the way's own bbox inflated by its full width
                // (half-width offset plus the miter-join limit of 2x), so no
                // reference ring outside that box can overlap it.
                let way_bbox = ring_bbox(&f.pts).map(|(mn, mx)| {
                    (
                        V::new(mn.x - f.width, mn.y - f.width),
                        V::new(mx.x + f.width, mx.y + f.width),
                    )
                });
                let near = refs.iter().zip(&ref_bboxes).any(|(_, road_bbox)| match (road_bbox, way_bbox) {
                    (Some(road_bbox), Some(way_bbox)) => bboxes_overlap(*road_bbox, way_bbox),
                    _ => false,
                });
                if !near {
                    continue;
                }
                // extrude the strip once per source road, cached across all
                // vehicle roads that connect to it
                if strip_cache[fi].is_none() {
                    let (strip, _) = extrude_ring(&f.pts, f.width);
                    let bbox = ring_bbox(&strip);
                    strip_cache[fi] = Some((strip, bbox));
                }
                let (strip, strip_bbox) = strip_cache[fi].as_ref().unwrap();
                let overlap = refs
                    .iter()
                    .zip(&ref_bboxes)
                    .any(|(ring, road_bbox)| match (road_bbox, strip_bbox) {
                        (Some(road_bbox), Some(strip_bbox)) => bboxes_overlap(*road_bbox, *strip_bbox) && polys_overlap(ring, strip),
                        _ => false,
                    });
                if overlap && !overlays.iter().any(|(o, _)| o == strip) {
                    overlays.push((strip.clone(), f.layer));
                }
            }
        }
        objs.roads[ri].overlays = overlays;
    }
}

/// Do two roads belong to the same highway (street)? Ways of one street share
/// its `name` (or `ref`) tag. Surface differences between DIFFERENT linked
/// highways — e.g. crossing streets meeting at a junction area — must not
/// split the area into sub-polygons; only a surface change along the area's
/// own highway may.
fn same_street(a: &super::model::Road, b: &super::model::Road) -> bool {
    let name_eq = matches!(
        (tag(&a.tags, "name"), tag(&b.tags, "name")),
        (Some(x), Some(y)) if x == y
    );
    let ref_eq = matches!(
        (tag(&a.tags, "ref"), tag(&b.tags, "ref")),
        (Some(x), Some(y)) if x == y
    );
    name_eq || ref_eq
}

/// Split areas where the surface of the area's own corresponding highway
/// changes along the area (e.g. an `area:highway` whose best road's street is
/// asphalt on one side of a node and concrete:plates on the other). Only the
/// area's OWN highway counts — the best corresponding road plus the ways
/// sharing its `name`/`ref` tag; different linked highways never trigger a
/// split. The area polygon is cut at each change node, normal to the highway
/// tangent there, and each piece inherits the surface of the same-street road
/// that runs longest inside it. Areas with their own `surface` tag are left
/// alone (own tag wins).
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
        // Only the area's OWN highway may change its surface: the best
        // corresponding road plus the ways sharing its `name`/`ref`. Surface
        // differences between different linked highways (crossing streets at
        // a junction) must not cut the area into sub-polygons.
        let street: Vec<usize> = corr
            .iter()
            .copied()
            .filter(|&ri| ri == best_ri || same_street(&objs.roads[ri], &objs.roads[best_ri]))
            .collect();
        if street.len() < 2 {
            continue;
        }
        let surf = |ri: usize| tag(&objs.roads[ri].tags, "surface").map(str::to_string);
        // only MAPPED surfaces count: a road without a surface tag does not
        // prove a surface change (it inherits like the area does)
        let mut distinct: HashSet<String> = HashSet::new();
        for &ri in &street {
            if let Some(s) = surf(ri) {
                distinct.insert(s);
            }
        }
        if distinct.len() < 2 {
            continue;
        }
        // change nodes: nodes shared by two same-street roads with different
        // mapped surface tags (node sets precomputed once per area)
        let node_sets: Vec<HashSet<i64>> = street
            .iter()
            .map(|&ri| objs.roads[ri].node_ids.iter().copied().collect())
            .collect();
        let mut changes: Vec<V> = Vec::new();
        for x in 0..street.len() {
            for y in x + 1..street.len() {
                match (surf(street[x]), surf(street[y])) {
                    (Some(a), Some(b)) if a != b => {}
                    _ => continue,
                }
                for &n in &objs.roads[street[y]].node_ids {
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
        let best_pts = &objs.roads[best_ri].pts;
        let best_lens = cumulative_arclengths(best_pts);
        let s_of = |p: V| -> f64 { best_lens.get(nearest_idx(best_pts, p)).copied().unwrap_or(0.0) };
        changes.sort_by(|a, b| s_of(*a).total_cmp(&s_of(*b)));

        // split the polygon pieces at each change node; when the area has
        // layer copies (before/after-bridge special case) the own-layer deck
        // is the remainder — the copy regions are rendered at the copies'
        // layers and must not be split or styled here. Keyed off
        // `layer_copies`: an empty remainder with copies means the copies
        // cover the whole area — no own-layer pieces to split at all.
        let a = &objs.areas[ai];
        let mut pieces: Vec<(Vec<V>, Vec<Vec<V>>)> = if a.layer_copies.is_empty() {
            vec![(a.outer.clone(), a.holes.clone())]
        } else {
            a.layer_remainder.clone()
        };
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
            let d = left_normal(tangent_at(best_pts, nearest_idx(best_pts, c)));
            let (outer, holes) = pieces.remove(pi);
            // two half-plane rectangles covering each side of the line
            // through c along d
            let bbox = crate::geom::ring_bbox(&outer);
            let big = match bbox {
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
        // donor road per piece: the same-street road running longest inside it
        let mut splits: Vec<AreaSplit> = Vec::new();
        for (outer, holes) in pieces {
            let mut donor: Option<(usize, f64)> = None;
            for &ri in &street {
                let l = clipped_len(&objs.roads[ri].pts, &outer, &holes);
                if l > MIN_CLIPPED_LEN && donor.is_none_or(|(_, best_len)| l > best_len) {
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
