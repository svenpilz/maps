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
mod lanes;
mod link;
mod model;
mod restrictions;
mod shape;
mod signals;
mod tags;

pub use model::RoadSurface;
pub use shape::{sorted_shapes, PointKind, ProcessedTile, Shape, ShapeKind, TileStats, z_off_of};

pub(crate) use clip::{clip_quads_to_surface, quad_clear_of_patches, quad_overlaps_overlays, quad_patch_obstructed};
pub(crate) use model::{Area, Crossing, CrossingMarking, Ctx, Objects, Road};
// used by lanes' unit tests via `crate::process::…`
#[cfg(test)]
pub(crate) use tags::{parse_oneway, resolve_lanes};

use crate::defaults::Country;
use crate::geom::V;
use crate::osm::model::{tag, OsmData};
use crate::tile::{TileIndex, TileKey};
use std::collections::{HashMap, HashSet};
#[cfg(not(target_arch = "wasm32"))]
use std::time::Instant;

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
        debug_area_claims: Vec::new(),
    };

    let mut objs = Objects::default();
    collect::collect_ways(&ctx, index, key, &mut objs);
    collect::collect_relations(&ctx, index, key, &mut objs);
    let clip = link::link_areas(&mut objs);
    link::assign_surfaces(&mut objs, &clip, &mut out);
    link::assign_area_splits(&ctx, &mut objs);
    // nodes of all crossing ways = explicit crossing nodes (a vehicle road
    // meeting a footway/cycleway there keeps its surface; without a crossing
    // node the footway is on the ground and the road is clipped along it)
    let crossing_nodes: HashSet<i64> = objs
        .crossings
        .iter()
        .flat_map(|c| c.node_ids.iter().copied())
        .collect();
    link::assign_overlays(&mut objs, &crossing_nodes, data);

    emit::emit_ground(&objs, &mut out);
    let road_surfaces = emit::emit_road_surfaces(&objs, &mut out);
    emit::emit_areas(&objs, &mut out);
    // tracks (railway=rail/tram/light_rail): ballast bed + crossties on the
    // ground (before buildings, below road surfaces); the rail lines above
    // all road markings. Inside a road geometry: rail lines only.
    emit::emit_rails(&objs, &road_surfaces, &mut out);
    // restriction markings (road_marking=restriction areas and
    // area:highway=prohibited) on top of the road surfaces
    restrictions::emit_restrictions(&ctx, &objs, &mut out);
    // Lanes/markings: roads without any area render on their extruded surface;
    // each area renders the lanes of its single best corresponding road,
    // clipped to the area polygon, with the area's own junction flag.
    for r in &objs.roads {
        if r.corr_areas.is_empty() {
            lanes::process_lanes(&ctx, r, &objs.areas, &mut out);
        }
    }
    for (ai, a) in objs.areas.iter().enumerate() {
        if let Some(ri) = a.best {
            let rv = objs.roads[ri].for_area(ai, a, country);
            lanes::process_lanes(&ctx, &rv, &objs.areas, &mut out);
        }
    }
    // Crossing markings of a lower-rank crossing (cycleway/path) are clipped
    // off the strip of a connected higher-rank crossing (footway): where both
    // are mapped, the footway crossing is what is on the ground. Crossings of
    // the SAME marking type that meet at a node form a junction: inside the union
    // of their strips no markings are rendered (each clips the other's).
    let crossing_strips: Vec<(HashSet<i64>, Vec<V>)> = objs
        .crossings
        .iter()
        .map(|c| {
            (
                c.node_ids.iter().copied().collect(),
                crate::geom::extrude_ring(&c.pts, c.width()),
            )
        })
        .collect();
    for (ci, c) in objs.crossings.iter().enumerate() {
        let obstacles: Vec<&[V]> = crossing_strips
            .iter()
            .enumerate()
            .filter(|(cj, (nodes, _))| {
                if *cj == ci || !c.node_ids.iter().any(|n| nodes.contains(n)) {
                    return false;
                }
                let other = &objs.crossings[*cj];
                // higher rank wins (footway over cycleway over path), or the
                // same marking type meeting -> junction (no markings inside
                // the union of the strips)
                other.rank() > c.rank()
                    || match (c.marking_type(), other.marking_type()) {
                        (Some(a), Some(b)) => a == b,
                        _ => false,
                    }
            })
            .map(|(_, (_, strip))| strip.as_slice())
            .collect();
        crossings::process_crossing(&ctx, &road_surfaces, &objs.areas, c, &obstacles, &mut out);
    }
    // Stop lines: once per signal node (a node may be shared by several ways,
    // e.g. a way split at the signal — still one stop line); the line runs
    // through the node — normal to the road tangent, kerb to kerb (ray to
    // the area outline, clipped by the surface polygon), or along the common
    // boundary of two areas when the node sits on their shared edge (junction).
    let mut by_node: HashMap<i64, Vec<usize>> = HashMap::new();
    for (ri, r) in objs.roads.iter().enumerate() {
        // stop lines (Haltlinien) belong to vehicle roads only — a signal node
        // on a cycleway/footway alone (no vehicle road through it) renders no
        // stop line on the road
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
    // sort by node id so the processing (and thus shape insertion) order is
    // deterministic across runs (HashMap iteration order is not)
    let mut signal_roads: Vec<(i64, Vec<usize>)> = by_node.into_iter().collect();
    signal_roads.sort_by_key(|(nid, _)| *nid);
    for (nid, rids) in signal_roads {
        let nt = &data.node_tags[&nid];
        signals::process_signal(&ctx, &rids, &objs.roads, &objs.areas, nid, nt, &mut out);
    }
    let node_layer = emit::area_layer_by_node(&objs.areas);
    emit::emit_kerbs(&ctx, &objs, &node_layer, &mut out);
    emit::emit_fences(&ctx, &objs, &node_layer, &mut out);
    emit::emit_buildings(&objs, &road_surfaces, &mut out);
    emit::emit_points(&ctx, index, key, &objs, &mut out);

    // keep the emitted surfaces on the tile for consumers that reuse them
    // (driving mode spatial index)
    out.road_surfaces = road_surfaces;
    out.shapes.sort_by_key(|s| s.sort_key());
    #[cfg(not(target_arch = "wasm32"))]
    {
        out.stats.ms = t0.elapsed().as_secs_f64() * 1000.0;
    }
    out
}
