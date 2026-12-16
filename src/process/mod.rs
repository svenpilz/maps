//! Per-tile (1km) on-demand processing: turns raw OSM objects into renderable
//! shapes (road surfaces, lanes, markings, crossings, stop lines, landuse,
//! buildings, kerbs, points).
//!
//! All coordinates are tile-local web-mercator meters. Vertex sharing between
//! adjacent objects (e.g. `barrier=kerb` and `area:highway`) is exact because
//! every vertex derives from the same OSM node id through the same conversion.
//!
//! Pipeline phases (see `process_tile`), one module per phase/feature:
//!
//! 1. [`collect`] — ways and multipolygon relations -> areas / roads / polys
//! 2. [`link`] — area <-> highway linking, center-lines, surfaces
//! 3. [`emit`] — ground / road / area / kerb / fence / building / point shapes
//! 4. [`lanes`] / [`arrows`] / [`crossings`] / [`signals`] — markings on the
//!    surfaces
//!
//! Plus [`clip`] (marking-quad clipping helpers), [`shape`] (output types:
//! `Shape`, `ProcessedTile`, `TileStats`), [`model`] (intermediate per-tile
//! objects) and [`tags`] (OSM tag rules).
//!
//! Shapes are pushed in a fixed insertion order, then a stable sort by
//! `Shape::sort_key` (OSM layer, then render-layer z) gives the draw order;
//! ties keep the insertion order.

mod arrows;
mod clip;
mod collect;
mod crossings;
mod emit;
mod groups;
mod lanes;
mod link;
mod model;
mod restrictions;
mod shape;
mod signals;
mod tileclip;
pub(crate) mod tags;

pub use model::{FenceKind, RoadSurface};
pub use shape::{
    sorted_shapes, BridgeGroup, BuildingPartRec, FenceRec, GroundSurface, PointKind, ProcessedTile,
    Shape, ShapeKind, ShapeMeta, TileStats, z_off_of,
};

pub(crate) use clip::{clip_quads_to_surface, clip_quads_to_surface_geometric, quad_clear_of_patches, quad_overlaps_overlays, quad_patch_obstructed};
pub(crate) use collect::building_outlines_with_parts;
pub(crate) use model::{Area, AreaMarkings, Crossing, CrossingMarking, Ctx, Objects, Road, RoadGroup, MIN_RUN_LEN};
// used by lanes' unit tests via `crate::process::…`
#[cfg(test)]
pub(crate) use tags::{parse_oneway, resolve_lanes};

use crate::defaults::Country;
use crate::geom::{bboxes_overlap, point_in_poly, ring_bbox, V};
use crate::osm::model::{tag, OsmData};
use crate::process::tags::layer_of;
use crate::tile::{TileIndex, TileKey};
use std::collections::{HashMap, HashSet};
#[cfg(not(target_arch = "wasm32"))]
use std::time::Instant;

/// Process lane markings for all roads and areas of a tile.
///
/// Roads without any corresponding area render on their extruded surface;
/// each area renders the lanes of its corresponding roads, clipped to the
/// area polygon, with the area's own junction flag — unless the area
/// is classified ([`AreaMarkings`]): normal decks render EVERY ungrouped
/// corresponding road along its own centerline (grouped roads via their
/// group), junction decks (several corresponding highways meeting in
/// different directions) render the best road's lane strips only, and
/// special dual-carriageway link junctions render markings continued per
/// direction along each running corresponding road's own centerline.
///
/// Roads in a virtual physical-appearance group (see `groups`) are processed
/// together exactly once: lane geometry is computed on the group's combined
/// centerline so divider dash phase and turn-arrow spacing are continuous
/// across member way boundaries, then clipped per clip target (extruded
/// surface or area polygon) and emitted at its own layer. Grouped roads are
/// skipped in the per-road and per-area loops below to avoid double emission.
fn process_all_lanes(ctx: &Ctx, objs: &Objects, out: &mut ProcessedTile) {
    let mut processed_groups: HashSet<usize> = HashSet::new();

    for r in &objs.roads {
        if let Some(gi) = r.group {
            if processed_groups.contains(&gi) {
                continue;
            }
            processed_groups.insert(gi);
            let group = &objs.road_groups[gi];
            lanes::process_lanes_grouped(ctx, group, &objs.roads, &objs.areas, out);
        } else if r.corr_areas.is_empty() {
            lanes::process_lanes(ctx, r, &objs.areas, out);
        }
        // Ungrouped area-linked roads are processed via area views below.
    }
    for (ai, a) in objs.areas.iter().enumerate() {
        let Some(ri) = a.best else { continue };
        let road = &objs.roads[ri];
        match a.markings {
            AreaMarkings::Normal => {
                // Every corresponding road renders its own markings along
                // its own centerline (grouped roads via their group) — see
                // process_lanes_normal_deck
                lanes::process_lanes_normal_deck(ctx, ai, a, &objs.roads, &objs.areas, out);
            }
            AreaMarkings::Junction => {
                // Junction deck (several corresponding highways meeting in
                // different directions): no lane markings inside — lane
                // strips only, matching the OSM `junction` tag behavior.
                // Emitted here even when the best road is grouped: the
                // grouped path skips classified junction decks as targets.
                let mut rv = road.for_area(ai, a, ctx.country);
                rv.junction = true;
                lanes::process_lanes(ctx, &rv, &objs.areas, out);
            }
            AreaMarkings::DualCarriagewayLink => {
                // Special link junction: markings continue per direction
                // along each running corresponding road's own centerline.
                lanes::process_lanes_link_junction(ctx, ai, a, &objs.roads, &objs.areas, out);
            }
        }
    }
}

/// Process crossing markings for all crossings of a tile.
///
/// Crossing markings of a lower-rank crossing (cycleway/path) are clipped off
/// the strip of a connected higher-rank crossing (footway): where both are
/// mapped, the footway crossing is what is on the ground. Crossings of the
/// SAME marking type that meet at a node form a junction: inside the union of
/// their strips no markings are rendered (each clips the other's).
fn process_all_crossings(
    ctx: &Ctx,
    objs: &Objects,
    road_surfaces: &[RoadSurface],
    out: &mut ProcessedTile,
) {
    if objs.crossings.is_empty() {
        return;
    }

    // Build a node_id -> crossing indices index so we only consider crossings
    // that actually share nodes, instead of scanning all pairs (O(C²)).
    let mut node_to_crossings: HashMap<i64, Vec<usize>> = HashMap::new();
    for (ci, c) in objs.crossings.iter().enumerate() {
        for &nid in &c.node_ids {
            node_to_crossings.entry(nid).or_default().push(ci);
        }
    }

    // Cache of extruded strips, computed lazily only for crossings that are
    // actually needed as obstacles (avoids extruding every crossing upfront).
    let mut strip_cache: Vec<Option<Vec<V>>> = vec![None; objs.crossings.len()];

    for (ci, c) in objs.crossings.iter().enumerate() {
        // Find candidate obstacle crossings via shared nodes.
        let mut candidate_indices: HashSet<usize> = HashSet::new();
        for &nid in &c.node_ids {
            if let Some(indices) = node_to_crossings.get(&nid) {
                candidate_indices.extend(indices.iter().copied());
            }
        }
        candidate_indices.remove(&ci);

        // Filter by rank/marking_type to find which crossings are obstacles.
        // Sort for deterministic output — HashSet iteration order is randomized.
        let mut obstacle_indices: Vec<usize> = candidate_indices
            .into_iter()
            .filter(|&cj| {
                let other = &objs.crossings[cj];
                other.rank() > c.rank()
                    || match (c.marking_type(), other.marking_type()) {
                        (Some(a), Some(b)) => a == b,
                        _ => false,
                    }
            })
            .collect();
        obstacle_indices.sort_unstable();

        // Extrude strips lazily for obstacle crossings not yet cached.
        for &cj in &obstacle_indices {
            if strip_cache[cj].is_none() {
                let other = &objs.crossings[cj];
                strip_cache[cj] = Some(crate::geom::extrude_ring(&other.pts, other.width()).0);
            }
        }

        // Collect slice references to the cached strips.
        let obstacles: Vec<&[V]> = obstacle_indices
            .iter()
            .filter_map(|&cj| strip_cache[cj].as_deref())
            .collect();

        crossings::process_crossing(ctx, road_surfaces, &objs.areas, c, &obstacles, out);
    }
}

/// Collect signal nodes (highway=traffic_signals) on vehicle roads, grouped
/// by node id, sorted for deterministic processing order.
///
/// A node may be shared by several ways (e.g. a way split at the signal) —
/// still one stop line. Stop lines belong to vehicle roads only.
fn collect_signal_roads(data: &OsmData, objs: &Objects) -> Vec<(i64, Vec<usize>)> {
    let mut by_node: HashMap<i64, Vec<usize>> = HashMap::new();
    for (ri, r) in objs.roads.iter().enumerate() {
        if !r.class.is_vehicle() {
            continue;
        }
        for &nid in &r.node_ids {
            if data
                .node_tags
                .get(&nid)
                .is_some_and(|nt| tag(nt, "highway") == Some("traffic_signals"))
            {
                by_node.entry(nid).or_default().push(ri);
            }
        }
    }
    let mut signal_roads: Vec<(i64, Vec<usize>)> = by_node.into_iter().collect();
    signal_roads.sort_by_key(|(nid, _)| *nid);
    signal_roads
}

/// Associate shapes with their containing man_made=bridge area polygon.
///
/// All shapes inside a bridge polygon at the same z_off form a group. The
/// union of all group members' src_nodes (plus the bridge's own node IDs) is
/// assigned to every member, so the occlusion connectivity check
/// (`shares_src_nodes`) treats the whole bridge as one object: if any feature
/// on the bridge shares nodes with the baseline, the entire bridge — fences,
/// points, markings, surfaces — stays visible.
///
/// The bridge polygon itself is stored once in `ProcessedTile::bridge_groups`;
/// member shapes reference it by index via `Shape::bridge_group`. The
/// occlusion overlap check uses the group's ring instead of the individual
/// shape's geometry, so dimming is decided at the bridge-group level: when
/// the bridge polygon does not overlap the baseline, no member dims — even
/// if the member's own geometry (e.g. a ballast bed wider than the bridge
/// deck) would individually overlap.
fn associate_bridge_groups(objs: &Objects, out: &mut ProcessedTile) {
    if objs.bridges.is_empty() {
        return;
    }
    for (bridge_id, bridge) in &objs.bridges {
        let bridge_z_off = z_off_of(layer_of(&bridge.tags));
        let Some((bmn, bmx)) = ring_bbox(&bridge.outer) else { continue };
        // Find all shapes at the same z_off with geometry inside the bridge.
        // Use a HashSet for O(1) node dedup instead of linear Vec::contains.
        let mut group_nodes: std::collections::HashSet<i64> =
            bridge.node_ids.iter().copied().collect();
        let mut members: Vec<usize> = Vec::new();
        for (si, shape) in out.shapes.iter().enumerate() {
            if shape.z_off != bridge_z_off {
                continue;
            }
            if !shape_has_point_in_poly(shape, &bridge.outer, &bridge.holes, (bmn, bmx)) {
                continue;
            }
            members.push(si);
            group_nodes.extend(shape.src_nodes.iter().copied());
        }
        if members.is_empty() {
            continue;
        }
        // Sort for deterministic output — HashSet iteration order is randomized.
        let mut group_nodes_vec: Vec<i64> = group_nodes.into_iter().collect();
        group_nodes_vec.sort_unstable();
        let group_nodes_rc: std::sync::Arc<[i64]> = std::sync::Arc::from(group_nodes_vec);
        out.bridge_groups.push((*bridge_id, BridgeGroup {
            ring: bridge.outer.clone(),
            holes: bridge.holes.clone(),
            layer: layer_of(&bridge.tags),
            src_nodes: std::sync::Arc::from(bridge.node_ids.clone()),
        }));
        for si in members {
            out.shapes[si].src_nodes = std::sync::Arc::clone(&group_nodes_rc);
            out.shapes[si].bridge_group = Some(*bridge_id);
        }
    }
}

/// Does the shape have any representative point inside the polygon?
/// Uses bbox prefilter, then checks vertices (poly outer ring, quad corners,
/// point position) against the polygon. Handles each ShapeKind directly to
/// avoid cloning geometry.
fn shape_has_point_in_poly(
    shape: &Shape,
    outer: &[V],
    holes: &[Vec<V>],
    poly_bbox: (V, V),
) -> bool {
    match &shape.kind {
        ShapeKind::Poly { outer: o, .. } => {
            let Some((smn, smx)) = ring_bbox(o) else { return false };
            if !bboxes_overlap((smn, smx), poly_bbox) {
                return false;
            }
            o.iter().any(|p| point_in_poly(*p, outer, holes))
        }
        ShapeKind::Quads { quads } => {
            quads.iter().any(|q| {
                let Some((smn, smx)) = ring_bbox(q) else { return false };
                if !bboxes_overlap((smn, smx), poly_bbox) {
                    return false;
                }
                q.iter().any(|p| point_in_poly(*p, outer, holes))
            })
        }
        ShapeKind::Point { p, .. } => {
            if p.x < poly_bbox.0.x || p.x > poly_bbox.1.x || p.y < poly_bbox.0.y || p.y > poly_bbox.1.y {
                return false;
            }
            point_in_poly(*p, outer, holes)
        }
    }
}

/// Process one tile.
pub fn process_tile(
    data: &OsmData,
    index: &TileIndex,
    key: TileKey,
    country: Country,
) -> ProcessedTile {
    // Instant::now() panics on wasm32-unknown-unknown; stats.ms stays 0 there.
    #[cfg(not(target_arch = "wasm32"))]
    let t0 = Instant::now();
    let (ox, oy) = key.origin();
    let ctx = Ctx {
        data,
        country,
        ox,
        oy,
    };
    let mut out = ProcessedTile {
        key,
        shapes: Vec::new(),
        stats: TileStats::default(),
        road_surfaces: Vec::new(),
        bridge_groups: Vec::new(),
        building_parts: Vec::new(),
        fences: Vec::new(),
        debug_area_claims: Vec::new(),
        debug_area_links: Vec::new(),
    };

    // Phase 1+2: collect raw objects, link areas to roads, assign surfaces.
    let mut objs = Objects::default();
    collect::collect_ways(&ctx, index, key, &mut objs);
    collect::collect_relations(&ctx, index, key, &mut objs);
    let clip = link::link_areas(&mut objs);
    #[cfg(feature = "debug-hooks")]
    for a in &objs.areas {
        if a.osm_id > 0 {
            for &ri in &a.linked {
                out.debug_area_links.push((a.osm_id, objs.roads[ri].id));
            }
        }
    }
    link::assign_surfaces(&mut objs, &clip, &mut out);
    link::classify_area_markings(&mut objs);
    link::assign_area_splits(&ctx, &mut objs);
    groups::assign_road_groups(&mut objs);
    // nodes of all crossing ways = explicit crossing nodes (a vehicle road
    // meeting a footway/cycleway there keeps its surface; without a crossing
    // node the footway is on the ground and the road is clipped along it)
    let crossing_nodes: HashSet<i64> = objs
        .crossings
        .iter()
        .flat_map(|c| c.node_ids.iter().copied())
        .collect();
    link::assign_overlays(&mut objs, &crossing_nodes, data);

    // Phase 3: emit ground polygons, road surfaces, areas, rails, restrictions.
    emit::emit_ground(&objs, &mut out);
    let road_surfaces = emit::emit_road_surfaces(&objs, &mut out);
    emit::emit_areas(&objs, &mut out);
    emit::emit_steps(&objs, &mut out);
    emit::emit_parking_boundaries(&objs, &mut out);
    emit::emit_rails(&objs, &road_surfaces, &mut out);
    restrictions::emit_restrictions(&ctx, &objs, &mut out);

    // Phase 4: markings on the surfaces — lanes, crossings, stop lines.
    process_all_lanes(&ctx, &objs, &mut out);
    process_all_crossings(&ctx, &objs, &road_surfaces, &mut out);
    for (nid, rids) in collect_signal_roads(data, &objs) {
        let nt = &data.node_tags[&nid];
        signals::process_signal(&ctx, &rids, &objs.roads, &objs.areas, nid, nt, &mut out);
    }

    // Phase 5: line features and points on top.
    let node_layer = emit::area_layer_by_node(&objs.areas);
    emit::emit_kerbs(&ctx, &objs, &node_layer, &mut out);
    emit::emit_fences(&ctx, &objs, &node_layer, &mut out);
    emit::emit_buildings(&objs, &index.outlines_with_parts, &mut out);
    emit::emit_building_parts(&objs, &mut out);
    emit::emit_points(&ctx, index, key, &objs, &mut out);

    // Bridge-group association: shapes inside a man_made=bridge polygon at
    // the same z_off form a group. The union of all group members' src_nodes
    // (plus the bridge's own nodes) is assigned to every member, so the
    // occlusion connectivity check treats the whole bridge as one object —
    // if any feature on the bridge connects to the baseline, the entire
    // bridge (fences, points, markings) stays visible.
    associate_bridge_groups(&objs, &mut out);

    // keep the emitted surfaces on the tile for consumers that reuse them
    // (driving mode spatial index)
    out.road_surfaces = road_surfaces;

    // emit-time clipping: each tile emits only its own share of the objects
    // crossing its boundary — disjoint pieces with a small overlap epsilon,
    // so nothing is rendered twice and no hairline seam appears. Shapes are
    // tile-local, so the clip rect is the local tile rect.
    tileclip::clip_tile(&mut out, (0.0, 0.0, crate::tile::TILE_SIZE, crate::tile::TILE_SIZE));
    out.shapes.sort_by_key(|s| s.sort_key());
    #[cfg(not(target_arch = "wasm32"))]
    {
        out.stats.ms = t0.elapsed().as_secs_f64() * 1000.0;
    }
    out
}
