//! Generic integration tests built on small synthetic OSM scenes
//! (`tests/common/mod.rs`): no `.osm.pbf` file is needed. Each test stubs a
//! minimal in-memory dataset that reproduces the geometry of a reported
//! bug (a junction, a crossing, a signal node, a multipolygon relation,
//! ...) and asserts the renderer's invariant on it. The loader tests feed a
//! synthetic in-memory pbf through `load_pbf_bytes`.
//!
//! Run: env -u LD_LIBRARY_PATH cargo test --no-default-features --test scenes

mod common;

use common::*;
use maps::defaults::Country;
use maps::geom::{normalize_or_zero, point_in_poly, polys_overlap, V};
use maps::layers::{self, Layer, Pattern};
use maps::osm::HighwayClass;
use maps::process::{ProcessedTile, Shape, ShapeKind};

// ---------- small local helpers ----------

/// Tile-local position of a way's first node.
fn corner_of(data: &maps::osm::model::OsmData, key: maps::tile::TileKey, w: &maps::osm::model::WayRec) -> V {
    local(key, wpt(data, w.nodes[0]))
}

/// First shape of a layer whose polygon ring contains `corner` (exact vertex
/// sharing: both derive from the same OSM node id).
fn poly_with_corner(tile: &ProcessedTile, layer: Layer, corner: V, min_len: usize) -> Option<&Shape> {
    tile.shapes.iter().find(|s| {
        if s.layer != layer {
            return false;
        }
        match &s.kind {
            ShapeKind::Poly { outer, .. } => {
                outer.len() >= min_len && outer.iter().any(|p| (*p - corner).norm() < 1e-6)
            }
            _ => false,
        }
    })
}

/// Quads of a shape as a closed ring (for polys_overlap).
fn quad_ring(q: &[V; 4]) -> Vec<V> {
    vec![q[0], q[1], q[2], q[3], q[0]]
}

fn lum(c: [f32; 4]) -> f32 {
    0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]
}

// ---------- smoke ----------

/// Smoke test: a small scene processes into the expected shape classes, the
/// dataset bounds detect the country, and the SVG export works.
#[test]
fn smoke_process_tile_and_svg_export() {
    let mut s = Scene::new();
    // residential road with 2 lanes, signal node in the middle
    s.n(1, -40.0, 0.0).n(2, 0.0, 0.0).n(3, 40.0, 0.0);
    s.way(10, &[1, 2, 3], &[("highway", "residential"), ("lanes", "2"), ("width", "7.0")]);
    s.node_tag(2, &[("highway", "traffic_signals")]);
    // a footway area and a building next to the road
    let area = s.rect(20, 20.0, 10.0, 34.0, 18.0);
    s.way(11, &area, &[("area:highway", "footway")]);
    let bld = s.rect(30, -34.0, 10.0, -20.0, 18.0);
    s.way(12, &bld, &[("building", "yes")]);

    let (data, index) = s.build();
    assert_eq!(data.nodes.len(), 11);
    assert_eq!(data.ways.len(), 3);
    assert!(!index.ways.is_empty());
    assert_eq!(Country::from_bounds(data.bounds), Country::De);

    let key = scene_key();
    let tile = process_scene(&data, &index);
    let st = &tile.stats;
    eprintln!("tile {key:?}: {st:?}");
    assert!(st.roads > 0, "roads: {st:?}");
    assert!(st.areas > 0, "areas: {st:?}");
    assert!(st.lanes > 0, "lanes: {st:?}");
    assert!(st.dividers > 0, "dividers: {st:?}");
    assert!(st.stop_lines > 0, "stop_lines: {st:?}");
    assert!(st.buildings > 0, "buildings: {st:?}");
    assert!(!tile.shapes.is_empty());

    // SVG export smoke test
    let tiles = vec![key];
    let view = maps::export::view_for_tiles(&tiles, 4.0, 19.0);
    let mut svg = String::new();
    maps::export::write_svg(&[tile], view, &mut svg);
    assert!(svg.contains("<svg"));
    std::fs::create_dir_all("target/out").ok();
    std::fs::write("target/out/test_scene.svg", &svg).ok();
}

// ---------- area <-> highway correspondence / surface inheritance ----------

/// An `area:highway` way is claimed by the corresponding same-class highway
/// way (a vertex inside the polygon), and the area polygon inherits that
/// road's surface pattern (here: footway area <- footway with
/// surface=paving_stones).
#[test]
fn area_claimed_by_footway_inherits_pattern() {
    let mut s = Scene::new();
    let area = s.rect(20, 0.0, 0.0, 20.0, 8.0);
    s.way(100, &area, &[("area:highway", "footway")]);
    // footway running through the area (middle node inside the polygon)
    s.n(30, -5.0, 4.0).n(31, 10.0, 4.0).n(32, 25.0, 4.0);
    s.way(200, &[30, 31, 32], &[("highway", "footway"), ("surface", "paving_stones")]);

    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    assert!(
        tile.debug_area_claims.iter().any(|&(a, r)| a == 100 && r == 200),
        "area 100 must be claimed by footway 200: {:?}",
        tile.debug_area_claims
    );
    let w = &data.ways[0];
    let corner = corner_of(&data, key, w);
    let poly = poly_with_corner(&tile, Layer::RoadSurface, corner, 4).expect("area polygon");
    assert_eq!(
        poly.style.pattern,
        Some(Pattern::PavingStone),
        "area must inherit the paving_stones pattern of footway 200: {:?}",
        poly.style
    );
}

/// A non-vehicle area inherits its surface from the same-class *crossing* way
/// that shares more ring nodes with it than the best corresponding road does:
/// the area here touches a crossing with surface=asphalt on 2 ring nodes, so
/// the asphalt wins over the road's (untagged) surface.
#[test]
fn area_inherits_crossing_surface_via_shared_nodes() {
    let mut s = Scene::new();
    // area ring with two extra nodes on the vertical line x=5
    s.n(20, 0.0, 0.0).n(21, 5.0, 0.0).n(22, 20.0, 0.0)
        .n(23, 20.0, 8.0).n(24, 5.0, 8.0).n(25, 0.0, 8.0);
    s.way(100, &[20, 21, 22, 23, 24, 25, 20], &[("area:highway", "footway")]);
    // best corresponding road: plain footway through the area, no ring nodes shared
    s.n(30, -5.0, 4.0).n(31, 10.0, 4.0).n(32, 25.0, 4.0);
    s.way(200, &[30, 31, 32], &[("highway", "footway")]);
    // crossing way sharing the two ring nodes 21 and 24, surface=asphalt
    s.n(33, 5.0, 4.0);
    s.way(
        300,
        &[21, 33, 24],
        &[("highway", "footway"), ("footway", "crossing"), ("crossing:markings", "dashes"), ("width", "4"), ("surface", "asphalt")],
    );

    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    assert!(tile.debug_area_claims.iter().any(|&(a, r)| a == 100 && r == 200));
    let w = &data.ways[0];
    let corner = corner_of(&data, key, w);
    let poly = poly_with_corner(&tile, Layer::RoadSurface, corner, 6).expect("area polygon");
    assert_eq!(
        poly.style.pattern,
        Some(Pattern::Asphalt),
        "area must inherit the asphalt surface of crossing 300: {:?}",
        poly.style
    );
}

// ---------- stop lines ----------

/// Oneway road: the stop line at a traffic-signal node spans the FULL width.
#[test]
fn stop_line_oneway_spans_full_width() {
    let mut s = Scene::new();
    s.n(1, -30.0, 0.0).n(2, 0.0, 0.0).n(3, 30.0, 0.0);
    s.way(10, &[1, 2, 3], &[("highway", "residential"), ("oneway", "yes"), ("lanes", "2"), ("width", "9.0")]);
    s.node_tag(2, &[("highway", "traffic_signals")]);
    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    assert!(tile.stats.stop_lines > 0);
    let (span, d_node, max_off, _dir) = stop_line_bar_near(&tile, &data, 2);
    assert!(span >= 8.0, "oneway stop line span {span:.2} m < 8.0 m (full width is 9 m)");
    assert!(d_node < 0.35, "stop line off the node by {d_node:.2} m");
    assert!(max_off < 0.15, "stop line not straight (off-axis {max_off:.2} m)");
}

/// Bidirectional road: the stop line covers only the signaled direction's
/// half (lanes 1:1 -> half the width), not the whole road and not nothing.
#[test]
fn stop_line_bidirectional_spans_signaled_half() {
    let mut s = Scene::new();
    s.n(1, -30.0, 0.0).n(2, 0.0, 0.0).n(3, 30.0, 0.0);
    s.way(10, &[1, 2, 3], &[("highway", "residential"), ("lanes", "2"), ("width", "8.0")]);
    s.node_tag(2, &[("highway", "traffic_signals")]);
    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    let (span, d_node, max_off, _dir) = stop_line_bar_near(&tile, &data, 2);
    assert!(span >= 3.0, "bidirectional stop line span {span:.2} m < 3.0 m (half of 8 m)");
    assert!(span <= 4.3, "bidirectional stop line span {span:.2} m > 4.3 m (must be one half, not full width)");
    assert!(d_node < 0.35, "stop line off the node by {d_node:.2} m");
    assert!(max_off < 0.15, "stop line not straight (off-axis {max_off:.2} m)");
}

/// A way split at the signal node (the node shared by two ways) must produce
/// ONE straight bar through the node — not two angled bars.
#[test]
fn stop_line_single_bar_when_way_split_at_signal() {
    let mut s = Scene::new();
    s.n(1, -30.0, 0.0).n(2, 0.0, 0.0).n(3, 30.0, 0.0);
    let t = &[("highway", "residential"), ("oneway", "yes"), ("lanes", "2"), ("width", "8.0")][..];
    s.way(10, &[1, 2], t);
    s.way(11, &[2, 3], t);
    s.node_tag(2, &[("highway", "traffic_signals")]);
    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    let (span, d_node, max_off, _dir) = stop_line_bar_near(&tile, &data, 2);
    // exactly one bar near the node
    let (ox, oy) = tile.key.origin();
    let centers: Vec<V> = layer_quads_world(&tile, Layer::StopLine)
        .iter()
        .map(quad_center)
        .filter(|c| (*c - wpt(&data, 2)).norm() < 10.0)
        .map(|c| V::new(c.x - ox, c.y - oy))
        .collect();
    assert!(!centers.is_empty());
    assert_eq!(bar_components(&centers), 1, "node shared by two ways: must be one bar, got {} components", bar_components(&centers));
    assert!(span >= 7.0, "stop line span {span:.2} m < 7.0 m (width 8 m)");
    assert!(d_node < 0.35 && max_off < 0.15);
}

/// A signal node on the common boundary of two `junction=yes` areas: the stop
/// line follows that boundary through the node, not the road normal.
#[test]
fn stop_line_follows_common_boundary_of_junction_areas() {
    let mut s = Scene::new();
    let a1 = s.rect(20, 0.0, 0.0, 10.0, 8.0);
    s.way(100, &a1, &[("area:highway", "tertiary"), ("junction", "yes")]);
    let a2 = s.rect(30, 10.0, 0.0, 20.0, 8.0);
    s.way(101, &a2, &[("area:highway", "tertiary"), ("junction", "yes")]);
    // tertiary road crossing the shared edge x=10; signal node on the edge
    s.n(1, 5.0, 4.0).n(2, 10.0, 4.0).n(3, 15.0, 4.0);
    s.way(10, &[1, 2, 3], &[("highway", "tertiary"), ("oneway", "yes"), ("width", "8.0")]);
    s.node_tag(2, &[("highway", "traffic_signals")]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    let (span, d_node, max_off, dir) = stop_line_bar_near(&tile, &data, 2);
    // shared edge runs along (0,1) from y=0 to y=8
    let cos = dir.dot(&V::new(0.0, 1.0)).abs();
    assert!(cos > 0.98, "stop line dir ({:.3},{:.3}) not along the common boundary (0,1)", dir.x, dir.y);
    assert!(span >= 7.0, "stop line span {span:.2} m < 7.0 m (boundary chain 8 m)");
    assert!(d_node < 0.35, "stop line off the node by {d_node:.2} m");
    assert!(max_off < 0.15, "stop line not straight (off-axis {max_off:.2} m)");
}

/// The stop line spans kerb to kerb via the extent of the line through the
/// node within the UNION of the surface polygons — even where the areas
/// narrow right at the node (a ray from the node would exit immediately).
#[test]
fn stop_line_kerb_to_kerb_through_area_narrowing() {
    let mut s = Scene::new();
    let a1 = s.rect(20, 0.0, -6.0, 10.0, 6.0); // wide part, 12 m
    s.way(100, &a1, &[("area:highway", "tertiary")]);
    let a2 = s.rect(30, 10.0, -2.0, 20.0, 2.0); // narrow part, 4 m
    s.way(101, &a2, &[("area:highway", "tertiary")]);
    s.n(1, 5.0, 0.0).n(2, 10.0, 0.0).n(3, 15.0, 0.0);
    s.way(10, &[1, 2, 3], &[("highway", "tertiary"), ("oneway", "yes"), ("width", "8.0")]);
    s.node_tag(2, &[("highway", "traffic_signals")]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    let (span, d_node, max_off, _dir) = stop_line_bar_near(&tile, &data, 2);
    assert!(span >= 10.0, "stop line span {span:.2} m < 10.0 m — not kerb to kerb through the narrowing (union is 12 m)");
    assert!(d_node < 0.35, "stop line off the node by {d_node:.2} m");
    assert!(max_off < 0.15, "stop line not straight (off-axis {max_off:.2} m)");
}

/// A signal node on a cycleway (non-vehicle way) must NOT render a stop line;
/// the vehicle road's own signal renders exactly one bar.
#[test]
fn stop_line_only_for_vehicle_roads() {
    let mut s = Scene::new();
    s.n(1, -30.0, 0.0).n(2, 0.0, 0.0).n(3, 30.0, 0.0);
    s.way(10, &[1, 2, 3], &[("highway", "secondary"), ("width", "8.0")]);
    s.node_tag(2, &[("highway", "traffic_signals")]);
    // cycleway 5 m away with its own signal node — no stop line there
    s.n(4, 5.0, -8.0).n(5, 5.0, 0.0).n(6, 5.0, 8.0);
    s.way(20, &[4, 5, 6], &[("highway", "cycleway"), ("width", "2.0")]);
    s.node_tag(5, &[("highway", "traffic_signals")]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    let p2 = wpt(&data, 2);
    let p5 = wpt(&data, 5);
    let centers: Vec<V> = layer_quads_world(&tile, Layer::StopLine)
        .iter()
        .map(quad_center)
        .collect();
    let near2: Vec<V> = centers.iter().copied().filter(|c| (*c - p2).norm() < 10.0).collect();
    assert!(!near2.is_empty(), "vehicle signal node must have a stop line");
    assert_eq!(bar_components(&near2), 1, "exactly one bar near the vehicle signal node");
    assert!(
        !centers.iter().any(|c| (*c - p5).norm() < 1.0),
        "signal on the cycleway must not render a stop line"
    );
}

// ---------- crossing markings ----------

/// Crossing dashes: every dash quad runs (nearly) parallel to the crossing
/// way — never across it — and both edge lines render, dashed (0.5 m).
#[test]
fn crossing_dashes_parallel_on_both_edges() {
    let mut s = Scene::new();
    s.n(1, -30.0, 0.0).n(2, 30.0, 0.0);
    s.way(10, &[1, 2], &[("highway", "secondary"), ("width", "10.0")]); // road, y in [-5,5]
    s.n(3, 0.0, -8.0).n(4, 0.0, 0.0).n(5, 0.0, 8.0);
    s.way(20, &[3, 4, 5], &[("highway", "footway"), ("footway", "crossing"), ("crossing:markings", "dashes"), ("width", "4.0")]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    let cw = &data.ways[1];
    let pts: Vec<V> = cw.nodes.iter().map(|&n| wpt(&data, n)).collect();
    let hw = 2.0;
    let quads = layer_quads_world(&tile, Layer::Crossing);
    assert!(!quads.is_empty(), "no crossing quads");
    let mut n = 0;
    let (mut pos, mut neg) = (0, 0);
    for q in &quads {
        let c = quad_center(q);
        let (d, side, dir) = side_of(&pts, c);
        if d > hw + 0.5 {
            continue;
        }
        n += 1;
        let axis = long_axis(q);
        assert!(axis.norm() < 0.3 || normalize_or_zero(axis).dot(&dir).abs() > 0.85,
            "crossing quad at ({:.1},{:.1}) off the way direction — zigzag/across dash", c.x, c.y);
        assert!(axis.norm() <= 0.55, "dash longer than 0.5 m: {:.2}", axis.norm());
        if side > 0.0 { pos += 1 } else if side < 0.0 { neg += 1 }
    }
    assert!(n >= 10, "only {n} crossing quads near the way");
    assert!(pos >= 5 && neg >= 5, "dashes on both edges required (pos={pos}, neg={neg})");
}

/// A crossing whose center line runs exactly along the shared boundary of
/// two vehicle areas must render BOTH edge lines — one on each area's side.
#[test]
fn crossing_both_edges_across_shared_area_boundary() {
    let mut s = Scene::new();
    let a1 = s.rect(20, -12.0, -8.0, 0.0, 8.0);
    s.way(100, &a1, &[("area:highway", "secondary")]);
    let a2 = s.rect(30, 0.0, -8.0, 12.0, 8.0);
    s.way(101, &a2, &[("area:highway", "secondary")]);
    // crossing along the shared edge x=0, width 6 -> edge lines at x=+-3
    s.n(1, 0.0, -8.0).n(2, 0.0, 0.0).n(3, 0.0, 8.0);
    s.way(20, &[1, 2, 3], &[("highway", "footway"), ("footway", "crossing"), ("crossing:markings", "dashes"), ("width", "6.0")]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    let pts: Vec<V> = data.ways[2].nodes.iter().map(|&n| wpt(&data, n)).collect();
    let quads = layer_quads_world(&tile, Layer::Crossing);
    let mut pos: Vec<[V; 4]> = Vec::new();
    let mut neg: Vec<[V; 4]> = Vec::new();
    for q in &quads {
        let c = quad_center(q);
        let (d, side, _dir) = side_of(&pts, c);
        if d > 3.5 {
            continue;
        }
        if side > 0.0 { pos.push(*q) } else if side < 0.0 { neg.push(*q) }
    }
    assert!(pos.len() >= 5 && neg.len() >= 5, "both edges required (pos={}, neg={})", pos.len(), neg.len());
    // dashed, and no two quads on the same edge overlap
    for side_quads in [&pos, &neg] {
        for q in side_quads.iter() {
            assert!(long_axis(q).norm() <= 0.55, "dash > 0.5 m");
        }
        for i in 0..side_quads.len() {
            for j in i + 1..side_quads.len() {
                assert!(!polys_overlap(&quad_ring(&side_quads[i]), &quad_ring(&side_quads[j])),
                    "edge rendered twice — quads {i} and {j} overlap");
            }
        }
    }
}

/// Where an extruded road surface and an overlapping area surface both contain
/// a crossing's edge line, the dashes must render only ONCE per side (not
/// twice with phase-offset merge into a solid-looking line).
#[test]
fn crossing_not_rendered_twice_on_overlapping_surfaces() {
    let mut s = Scene::new();
    // extruded road, layer 0, y in [-12,12]
    s.n(1, -20.0, 0.0).n(2, 20.0, 0.0);
    s.way(10, &[1, 2], &[("highway", "secondary"), ("width", "24.0")]);
    // overlapping area on layer 1 (no correspondence: different layer)
    let a = s.rect(30, -8.0, -12.0, 8.0, 12.0);
    s.way(100, &a, &[("area:highway", "secondary"), ("layer", "1")]);
    s.n(3, 0.0, -14.0).n(4, 0.0, 0.0).n(5, 0.0, 14.0);
    s.way(20, &[3, 4, 5], &[("highway", "footway"), ("footway", "crossing"), ("crossing:markings", "dashes"), ("width", "5.0")]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    let pts: Vec<V> = data.ways[2].nodes.iter().map(|&n| wpt(&data, n)).collect();
    let quads = layer_quads_world(&tile, Layer::Crossing);
    let mut pos: Vec<[V; 4]> = Vec::new();
    let mut neg: Vec<[V; 4]> = Vec::new();
    for q in &quads {
        let c = quad_center(q);
        let (d, side, _dir) = side_of(&pts, c);
        if d > 3.0 {
            continue;
        }
        if side > 0.0 { pos.push(*q) } else if side < 0.0 { neg.push(*q) }
    }
    assert!(pos.len() >= 5 && neg.len() >= 5, "both edges required (pos={}, neg={})", pos.len(), neg.len());
    for side_quads in [&pos, &neg] {
        for i in 0..side_quads.len() {
            for j in i + 1..side_quads.len() {
                assert!(!polys_overlap(&quad_ring(&side_quads[i]), &quad_ring(&side_quads[j])),
                    "crossing quad rendered twice on overlapping surfaces — quads {i}/{j} overlap");
            }
        }
    }
}

/// A cycleway crossing connected to a footway crossing at a shared node: the
/// cycleway's markings must be clipped off the footway crossing's strip.
#[test]
fn cycleway_crossing_markings_clipped_on_footway_crossing() {
    let mut s = Scene::new();
    s.n(1, -15.0, 0.0).n(2, 15.0, 0.0);
    s.way(10, &[1, 2], &[("highway", "secondary"), ("width", "12.0")]); // y in [-6,6]
    // footway crossing along x=0
    s.n(3, 0.0, -10.0).n(4, 0.0, 0.0).n(5, 0.0, 10.0);
    s.way(20, &[3, 4, 5], &[("highway", "footway"), ("footway", "crossing"), ("crossing:markings", "dashes"), ("width", "4.0")]);
    // cycleway crossing along y=0, sharing node 4
    s.n(6, 12.0, 0.0);
    s.way(21, &[4, 6], &[("highway", "cycleway"), ("cycleway", "crossing"), ("crossing:markings", "dashes"), ("width", "2.5")]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    let fpts: Vec<V> = data.ways[1].nodes.iter().map(|&n| wpt(&data, n)).collect();
    let cpts: Vec<V> = data.ways[2].nodes.iter().map(|&n| wpt(&data, n)).collect();
    let (chw, fhw) = (1.25, 2.0);
    let mut n_cw = 0;
    for q in layer_quads_world(&tile, Layer::Crossing) {
        let c = quad_center(&q);
        let (dc, _s, _d) = side_of(&cpts, c);
        if dc > chw + 0.5 {
            continue;
        }
        n_cw += 1;
        let (df, _s2, _d2) = side_of(&fpts, c);
        assert!(
            df >= fhw - 0.1,
            "cycleway crossing quad at ({:.1},{:.1}) lies on the footway crossing strip (d={df:.2} < {fhw})",
            c.x, c.y
        );
    }
    assert!(n_cw >= 6, "cycleway crossing: only {n_cw} quads near it");
}

/// Two crossings of the SAME marking type meeting at a node form a junction:
/// inside the union of their strips no markings are rendered.
#[test]
fn same_type_crossing_junction_has_no_markings_inside() {
    let mut s = Scene::new();
    s.n(1, -15.0, 0.0).n(2, 15.0, 0.0);
    s.way(10, &[1, 2], &[("highway", "secondary"), ("width", "12.0")]);
    s.n(3, 0.0, -10.0).n(4, 0.0, 0.0).n(5, 0.0, 10.0);
    s.way(20, &[3, 4, 5], &[("highway", "footway"), ("footway", "crossing"), ("crossing:markings", "dashes"), ("width", "4.0")]);
    s.n(6, 12.0, 0.0);
    s.way(21, &[4, 6], &[("highway", "footway"), ("footway", "crossing"), ("crossing:markings", "dashes"), ("width", "4.0")]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    let p4 = wpt(&data, 4);
    let strips: Vec<Vec<V>> = [20i64, 21]
        .iter()
        .map(|&wid| {
            let w = data.ways.iter().find(|w| w.id == wid).unwrap();
            let pts: Vec<V> = w.nodes.iter().map(|&n| wpt(&data, n)).collect();
            maps::geom::extrude_ring(&pts, 4.0)
        })
        .collect();
    let mut n_near = 0;
    let mut n_in_junction = 0;
    for q in layer_quads_world(&tile, Layer::Crossing) {
        let c = quad_center(&q);
        if (c - p4).norm() > 15.0 {
            continue;
        }
        n_near += 1;
        let in0 = point_in_poly(c, &strips[0], &[]);
        let in1 = point_in_poly(c, &strips[1], &[]);
        if in0 && in1 {
            n_in_junction += 1;
        }
    }
    assert!(n_near > 0, "no crossing markings near the shared node at all");
    assert_eq!(n_in_junction, 0, "{n_in_junction} crossing quads inside the junction overlap — must be clean");
}

/// Crossing markings must stop at the road border: every quad corner lies
/// inside a vehicle road surface (within 1 mm), and both edges are dashed.
#[test]
fn crossing_markings_stop_at_road_border() {
    let mut s = Scene::new();
    s.n(1, -30.0, 0.0).n(2, 30.0, 0.0);
    s.way(10, &[1, 2], &[("highway", "secondary"), ("width", "8.0")]); // y in [-4,4]
    // crossing way extends beyond the road on both sides
    s.n(3, 0.0, -12.0).n(4, 0.0, 0.0).n(5, 0.0, 12.0);
    s.way(20, &[3, 4, 5], &[("highway", "footway"), ("footway", "crossing"), ("crossing:markings", "dashes"), ("width", "5.0")]);

    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    let pts: Vec<V> = data.ways[1].nodes.iter().map(|&n| wpt(&data, n)).collect();
    let vehicle_surfaces: Vec<&maps::process::RoadSurface> = tile
        .road_surfaces
        .iter()
        .filter(|rs| rs.is_vehicle())
        .collect();
    assert!(!vehicle_surfaces.is_empty(), "no vehicle surface");
    let mut n = 0;
    let (mut pos, mut neg) = (0, 0);
    for q in layer_quads_world(&tile, Layer::Crossing) {
        let c = quad_center(&q);
        let (d, side, _dir) = side_of(&pts, c);
        if d > 3.0 {
            continue;
        }
        n += 1;
        if side > 0.0 { pos += 1 } else if side < 0.0 { neg += 1 }
        for v in &q {
            let lv = local(key, *v);
            let inside = vehicle_surfaces.iter().any(|rs| point_in_poly(lv, &rs.ring, &rs.holes));
            if !inside {
                let mut best = f64::MAX;
                for rs in &vehicle_surfaces {
                    for w in rs.ring.windows(2) {
                        best = best.min(seg_dist(lv, w[0], w[1]));
                    }
                }
                assert!(best <= 0.001, "crossing quad corner is {best:.3} m outside the road surface");
            }
        }
    }
    assert!(n >= 10, "only {n} crossing quads near the way");
    assert!(pos >= 5 && neg >= 5, "dashes on both edges required (pos={pos}, neg={neg})");
}

/// A vehicle road connected to a footway way without an explicit crossing node
/// is clipped along the footway strip: the strip center renders as
/// pedestrian surface, not as the road's asphalt (checked via raster pixel).
#[test]
fn vehicle_road_clipped_at_footway_connection() {
    let mut s = Scene::new();
    s.n(1, -30.0, 0.0).n(2, 0.0, 0.0).n(3, 30.0, 0.0);
    s.way(10, &[1, 2, 3], &[("highway", "secondary"), ("width", "10.0")]);
    s.n(4, 0.0, 25.0);
    s.way(20, &[2, 4], &[("highway", "footway"), ("width", "3.0")]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    // probe on the footway strip, 3 m from the shared node
    let probe = wpos(0.0, 3.0);
    let view = maps::raster::RasterView {
        min_x: probe.x - 5.0,
        min_y: probe.y - 5.0,
        width: 10.0,
        height: 10.0,
        w: 21,
        h: 21,
    };
    let buf = maps::raster::render_tiles(&[tile], &view, 14.0, [232, 230, 225, 255]);
    let i = (10 * 21 + 10) * 4;
    let (r, g, b) = (buf[i], buf[i + 1], buf[i + 2]);
    eprintln!("probe pixel rgb=({r},{g},{b})");
    let rgb_of = |st: layers::Style| -> [i32; 3] {
        let c = st.pattern_avg();
        [
            (c[0].clamp(0.0, 1.0) * 255.0).round() as i32,
            (c[1].clamp(0.0, 1.0) * 255.0).round() as i32,
            (c[2].clamp(0.0, 1.0) * 255.0).round() as i32,
        ]
    };
    let ped = rgb_of(layers::colors::PEDESTRIAN);
    let asphalt = rgb_of(layers::road_style(HighwayClass::Secondary, None, None));
    let (r, g, b) = (r as i32, g as i32, b as i32);
    let dist = |c: [i32; 3]| ((r - c[0]).pow(2) + (g - c[1]).pow(2) + (b - c[2]).pow(2)) as f64;
    assert!(
        dist(ped) < 3.0 * 25.0,
        "footway strip renders as road (rgb=({r},{g},{b}), pedestrian={ped:?}, asphalt={asphalt:?}) — vehicle road not clipped"
    );
    assert!(dist(asphalt) > 400.0, "pixel matches asphalt?! rgb=({r},{g},{b})");
}

// ---------- multipolygon relations ----------

/// A multipolygon relation with an untagged outer member and an inner (hole)
/// member must render as one road-surface polygon with a hole.
#[test]
fn relation_multipolygon_with_hole_renders() {
    let mut s = Scene::new();
    let outer = s.rect(20, 0.0, 0.0, 20.0, 12.0);
    s.way(50, &outer, &[]); // untagged outer member
    let inner = s.rect(30, 5.0, 3.0, 15.0, 9.0);
    s.way(51, &inner, &[("natural", "heath")]); // inner member
    s.rel(500, &[("type", "multipolygon"), ("area:highway", "footway")], &[(50, "outer"), (51, "inner")]);

    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    let corner = corner_of(&data, key, &data.ways[0]);
    let found = tile.shapes.iter().any(|s| {
        s.layer == Layer::RoadSurface
            && match &s.kind {
                ShapeKind::Poly { outer, holes } => {
                    !holes.is_empty()
                        && outer.len() >= 6
                        && outer.iter().any(|p| (*p - corner).norm() < 1e-6)
                }
                _ => false,
            }
    });
    assert!(found, "multipolygon rel with hole must render as a RoadSurface polygon with holes");
}

/// An annulus relation (outer ring + inner ring as hole): the hole must not be
/// overwritten by a filled road-surface polygon of its own, and whatever is
/// mapped inside the hole (leisure=park on the inner way) renders there.
#[test]
fn annulus_relation_hole_not_overwritten() {
    let mut s = Scene::new();
    let outer = s.rect(20, 0.0, 0.0, 30.0, 20.0);
    s.way(50, &outer, &[]);
    let inner = s.rect(30, 10.0, 5.0, 20.0, 15.0);
    s.way(51, &inner, &[("leisure", "park")]);
    s.rel(500, &[("type", "multipolygon"), ("area:highway", "residential"), ("junction", "yes")], &[(50, "outer"), (51, "inner")]);

    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    let corner = corner_of(&data, key, &data.ways[0]);
    let annulus = tile.shapes.iter().any(|s| {
        s.layer == Layer::RoadSurface
            && match &s.kind {
                ShapeKind::Poly { outer, holes } => {
                    holes.len() == 1 && outer.len() >= 6 && outer.iter().any(|p| (*p - corner).norm() < 1e-6)
                }
                _ => false,
            }
    });
    assert!(annulus, "annulus relation must render as RoadSurface polygon with the inner ring as hole");
    let center = local(key, wpos(15.0, 10.0)); // inside the hole
    let covering = tile.shapes.iter().any(|s| {
        s.layer == Layer::RoadSurface
            && matches!(&s.kind, ShapeKind::Poly { outer, holes } if point_in_poly(center, outer, holes))
    });
    assert!(!covering, "a filled road-surface polygon covers the hole — the annulus renders as a closed circle");
    let park = tile.shapes.iter().any(|s| {
        s.layer == Layer::Leisure
            && matches!(&s.kind, ShapeKind::Poly { outer, holes } if point_in_poly(center, outer, holes))
    });
    assert!(park, "the leisure=park inside the hole must render");
}

// ---------- restriction areas ----------

/// `area:highway=prohibited` renders as stripe markings, not a filled polygon;
/// `landuse=*` + `road_marking=restriction` keeps its landuse polygon AND gets
/// stripe quads on top.
#[test]
fn restriction_areas_render_stripes() {
    // prohibited area
    let mut s = Scene::new();
    let w = s.rect(20, 0.0, 0.0, 12.0, 6.0);
    s.way(100, &w, &[("area:highway", "prohibited"), ("pattern", "stripes")]);
    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    assert!(tile.stats.restrictions > 0, "no restriction markings emitted");
    let corner = corner_of(&data, key, &data.ways[0]);
    let filled = poly_with_corner(&tile, Layer::RoadSurface, corner, 4).is_some();
    assert!(!filled, "area:highway=prohibited must not render as a filled polygon");
    let near_stripes = layer_quads_world(&tile, Layer::LaneDivider)
        .iter()
        .any(|q| (quad_center(q) - wpt(&data, 20)).norm() < 15.0);
    assert!(near_stripes, "no stripe quads near the prohibited area");

    // landuse + road_marking=restriction
    let mut s = Scene::new();
    let w = s.rect(20, 0.0, 0.0, 12.0, 6.0);
    s.way(100, &w, &[("landuse", "emergency"), ("road_marking", "restriction"), ("pattern", "stripes")]);
    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    assert!(tile.stats.restrictions > 0, "no restriction markings for the landuse area");
    let corner = corner_of(&data, key, &data.ways[0]);
    assert!(poly_with_corner(&tile, Layer::Landuse, corner, 4).is_some(), "landuse polygon missing");
    let near_stripes = layer_quads_world(&tile, Layer::LaneDivider)
        .iter()
        .any(|q| (quad_center(q) - wpt(&data, 20)).norm() < 15.0);
    assert!(near_stripes, "no stripe quads on the landuse area");
}

/// Restriction markings get a white outline on boundary edges that are NOT
/// connected to another restriction polygon (two adjacent restriction areas
/// share an edge -> no outline there).
#[test]
fn restriction_outline_only_on_unconnected_edges() {
    let mut s = Scene::new();
    let w1 = s.rect(20, 0.0, 0.0, 10.0, 8.0);
    s.way(100, &w1, &[("road_marking", "restriction"), ("pattern", "stripes")]);
    let w2 = s.rect(30, 10.0, 0.0, 20.0, 8.0); // shares the edge x=10 with w1
    s.way(101, &w2, &[("road_marking", "restriction"), ("pattern", "stripes")]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    for (wid, ring) in [(100i64, &w1), (101, &w2)] {
        let ring_w: Vec<V> = data.ways.iter().find(|w| w.id == wid).unwrap().nodes.iter().map(|&n| wpt(&data, n)).collect();
        let d_boundary = |c: V| ring_w.windows(2).map(|s| seg_dist(c, s[0], s[1])).fold(f64::MAX, f64::min);
        let outline = layer_quads_world(&tile, Layer::LaneDivider)
            .iter()
            .filter(|q| {
                let c = quad_center(q);
                d_boundary(c) < 0.15 && point_in_poly(c, &ring_w, &[])
            })
            .count();
        assert!(outline >= 3, "way {wid}: only {outline} outline quads on the restriction boundary");
        let _ = ring;
    }
    // no outline on the shared edge x=10: no LaneDivider quad centered near
    // it with its long axis parallel to the edge (hatch stripes cross it at 45°)
    let shared_x = wpt(&data, 30).x;
    let bad = layer_quads_world(&tile, Layer::LaneDivider).iter().any(|q| {
        let c = quad_center(q);
        (c.x - shared_x).abs() < 0.1 && normalize_or_zero(long_axis(q)).dot(&V::new(0.0, 1.0)).abs() > 0.9
    });
    assert!(!bad, "outline rendered on the shared (connected) edge x={shared_x:.1}");
}

// ---------- area styles ----------

/// An untagged `area:highway=cycleway` with no corresponding cycleway way is
/// a paved path patch (pedestrian gray), not the red cycle-lane color.
#[test]
fn cycleway_area_without_corresponding_road_is_pedestrian() {
    let mut s = Scene::new();
    let w = s.rect(20, 0.0, 0.0, 10.0, 4.0);
    s.way(100, &w, &[("area:highway", "cycleway")]);
    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    let corner = corner_of(&data, key, &data.ways[0]);
    let poly = poly_with_corner(&tile, Layer::RoadSurface, corner, 4).expect("cycleway area polygon");
    assert_ne!(poly.style.color, layers::colors::CYCLEWAY.color, "must not render in the red cycle-lane color");
    assert_eq!(poly.style.color, layers::colors::PEDESTRIAN.color);
}

/// `area:highway=traffic_island` with a landuse tag: the landuse is the
/// surface (a grass island renders grass-colored with the grass pattern).
#[test]
fn traffic_island_with_landuse_uses_landuse_surface() {
    let mut s = Scene::new();
    let w = s.rect(20, 0.0, 0.0, 6.0, 3.0);
    s.way(100, &w, &[("area:highway", "traffic_island"), ("landuse", "grass")]);
    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    let corner = corner_of(&data, key, &data.ways[0]);
    let poly = poly_with_corner(&tile, Layer::RoadSurface, corner, 4).expect("traffic island polygon");
    assert_eq!(poly.style.pattern, Some(Pattern::Grass), "island must use landuse=grass as surface: {:?}", poly.style);
    assert_eq!(poly.style.color, layers::colors::LANDUSE_GRASS.color);
}

/// `natural=scrub` renders as a ground polygon, darker than landuse=grass and
/// with the scrub pattern.
#[test]
fn natural_scrub_darker_than_grass() {
    let mut s = Scene::new();
    let w = s.rect(20, 0.0, 0.0, 10.0, 8.0);
    s.way(100, &w, &[("natural", "scrub")]);
    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    let corner = corner_of(&data, key, &data.ways[0]);
    let poly = poly_with_corner(&tile, Layer::Landuse, corner, 4).expect("scrub ground polygon");
    assert_eq!(poly.style.pattern, Some(Pattern::Scrub), "scrub pattern: {:?}", poly.style);
    let grass = layers::landuse_style("grass", None, None);
    assert!(
        lum(poly.style.color) < lum(grass.color) - 0.05,
        "scrub must be darker than landuse=grass: {:?} vs {:?}",
        poly.style.color, grass.color
    );
}

// ---------- lane arrows ----------

/// A `through;right` combined turn arrow must render complete (shaft +
/// straight head + branch + branch head — >= 4 quads, two arrow tips), not
/// cropped to a plain straight arrow.
#[test]
fn through_right_arrow_not_cropped() {
    let mut s = Scene::new();
    s.n(1, -40.0, 0.0).n(2, 0.0, 0.0).n(3, 40.0, 0.0);
    s.way(
        10,
        &[1, 2, 3],
        &[("highway", "residential"), ("width", "16.0"), ("turn:lanes:forward", "slight_left|slight_left|through;right")],
    );
    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    let (ox, oy) = tile.key.origin();
    let pts: Vec<V> = data.ways[0].nodes.iter().map(|&n| wpt(&data, n)).collect();
    let near_way = |cl: V| {
        let c = V::new(cl.x + ox, cl.y + oy);
        pts.windows(2).any(|w| seg_dist(c, w[0], w[1]) < 12.0)
    };
    let mut forks = 0;
    for s in &tile.shapes {
        if s.layer != Layer::LaneDivider {
            continue;
        }
        let ShapeKind::Quads { quads } = &s.kind else { continue };
        if quads.len() < 4 {
            continue;
        }
        if !quads.iter().any(|q| near_way(quad_center(q))) {
            continue;
        }
        // count quads carrying a duplicated vertex (arrowhead tips)
        let tips = quads
            .iter()
            .filter(|q| q.iter().any(|v| quads.iter().flat_map(|q2| q2.iter()).filter(|v2| (*v2 - *v).norm() < 1e-9).count() >= 2))
            .count();
        if tips >= 2 {
            forks += 1;
        }
    }
    assert!(forks >= 1, "no complete forked through;right arrow (shaft+head+branch+branch head) near the way — the branch is cropped");
}

/// A `left;right` turn lane renders as ONE branching arrow (a single
/// LaneDivider shape with shaft + 2 branches + 2 heads = 5 quads), not two
/// partly overlapping arrows.
#[test]
fn left_right_is_single_branching_arrow() {
    let mut s = Scene::new();
    s.n(1, -40.0, 0.0).n(2, 0.0, 0.0).n(3, 40.0, 0.0);
    s.way(
        10,
        &[1, 2, 3],
        &[("highway", "residential"), ("oneway", "yes"), ("lanes", "2"), ("width", "8.0"), ("turn:lanes", "left;right")],
    );
    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    let (ox, oy) = tile.key.origin();
    let pts: Vec<V> = data.ways[0].nodes.iter().map(|&n| wpt(&data, n)).collect();
    let near_way = |cl: V| {
        let c = V::new(cl.x + ox, cl.y + oy);
        pts.windows(2).any(|w| seg_dist(c, w[0], w[1]) < 8.0)
    };
    let mut found = 0;
    for s in &tile.shapes {
        if s.layer != Layer::LaneDivider {
            continue;
        }
        let ShapeKind::Quads { quads } = &s.kind else { continue };
        if quads.len() != 5 {
            continue;
        }
        if !quads.iter().any(|q| near_way(quad_center(q))) {
            continue;
        }
        // arrowhead triangles have a duplicated tip vertex (q[2]==q[3])
        let tips: Vec<V> = quads
            .iter()
            .filter(|q| (q[2] - q[3]).norm() < 1e-9)
            .map(|q| q[2])
            .collect();
        let separated = tips.iter().enumerate().any(|(i, t)| tips.iter().skip(i + 1).any(|u| (*t - *u).norm() > 0.5));
        if tips.len() >= 2 && separated {
            found += 1;
        }
    }
    assert!(found > 0, "no single branching left;right arrow (5 quads, two separated heads) near the way");
}

/// An `area:highway` without own lane tags gets the lane strips and markings
/// of its corresponding highway way; `lane_markings` is assumed yes when
/// lanes/turn:lanes are mapped (no explicit lane_markings=no).
#[test]
fn area_gets_lane_markings_from_corresponding_road() {
    let mut s = Scene::new();
    let a = s.rect(20, 0.0, -5.0, 30.0, 5.0);
    s.way(100, &a, &[("area:highway", "motorway_link")]);
    s.n(1, 2.0, 0.0).n(2, 15.0, 0.0).n(3, 28.0, 0.0);
    s.way(10, &[1, 2, 3], &[("highway", "motorway_link"), ("lanes", "3"), ("turn:lanes", "left|left|right")]);

    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    assert!(tile.debug_area_claims.iter().any(|&(a, r)| a == 100 && r == 10));
    let ring = ring_local(&data, key, &data.ways[0]);
    let inside = |c: V| point_in_poly(c, &ring, &[]);
    let lanes_in = tile
        .shapes
        .iter()
        .filter(|s| s.layer == Layer::Lane)
        .filter_map(|s| match &s.kind { ShapeKind::Quads { quads } => Some(quads), _ => None })
        .flatten()
        .filter(|q| inside(quad_center(q)))
        .count();
    let dividers_in = tile
        .shapes
        .iter()
        .filter(|s| s.layer == Layer::LaneDivider)
        .filter_map(|s| match &s.kind { ShapeKind::Quads { quads } => Some(quads), _ => None })
        .flatten()
        .filter(|q| inside(quad_center(q)))
        .count();
    assert!(lanes_in > 0, "area renders no lane strips");
    assert!(dividers_in > 0, "area renders no lane markings (lane_markings must be assumed yes: lanes/turn:lanes on the road, no lane_markings tag)");
}

// ---------- rail ----------

/// Tram tracks: inside a road geometry only rail lines render (no ballast
/// bed); outside road geometry a ballast bed + rail lines. RailLine sorts
/// above all road markings, Rail below buildings.
#[test]
fn tram_in_road_lines_only_and_on_ballast_bed_and_lines() {
    let mut s = Scene::new();
    let a = s.rect(20, -20.0, -8.0, 20.0, 8.0);
    s.way(100, &a, &[("area:highway", "secondary")]);
    s.n(1, -15.0, 0.0).n(2, 15.0, 0.0);
    s.way(10, &[1, 2], &[("railway", "tram")]); // inside the road area
    s.n(3, 40.0, 40.0).n(4, 80.0, 40.0);
    s.way(11, &[3, 4], &[("railway", "tram")]); // outside any road

    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    let lines_near = |p: V| {
        layer_quads_world(&tile, Layer::RailLine)
            .iter()
            .any(|q| (quad_center(q) - p).norm() < 4.0)
    };
    let bed_at = |p: V| {
        let lp = local(key, p);
        tile.shapes.iter().any(|s| {
            s.layer == Layer::Rail
                && matches!(&s.kind, ShapeKind::Poly { outer, holes } if point_in_poly(lp, outer, holes))
        })
    };
    assert!(lines_near(wpos(0.0, 0.0)), "in-road tram: no rail lines at the road midpoint");
    assert!(!bed_at(wpos(0.0, 0.0)), "in-road tram must render as tracks only (no ballast)");
    assert!(bed_at(wpos(60.0, 40.0)), "on-ballast tram: ballast bed missing");
    assert!(lines_near(wpos(60.0, 40.0)), "on-ballast tram: no rail lines");
    // layer order: rail lines above all road markings, bed before buildings
    assert!(Layer::RailLine.z() > Layer::StopLine.z());
    assert!(Layer::Rail.z() < Layer::Building.z());
}

/// Train tracks on ballast: two rail lines (both sides of the centerline) on
/// RailLine, crosstie quads + ballast bed on Rail.
#[test]
fn train_track_crossties_and_rail_lines() {
    let mut s = Scene::new();
    s.n(1, -20.0, 0.0).n(2, 0.0, 0.0).n(3, 20.0, 0.0);
    s.way(10, &[1, 2, 3], &[("railway", "rail"), ("usage", "main")]);
    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    let pts: Vec<V> = data.ways[0].nodes.iter().map(|&n| wpt(&data, n)).collect();
    let mut pos = 0;
    let mut neg = 0;
    for q in layer_quads_world(&tile, Layer::RailLine) {
        let c = quad_center(&q);
        let (d, side, _dir) = side_of(&pts, c);
        if d < 3.0 {
            if side > 0.0 { pos += 1 } else if side < 0.0 { neg += 1 }
        }
    }
    assert!(pos > 0 && neg > 0, "rail lines only on one side (pos={pos}, neg={neg})");
    // crossties: sleeper-colored quads on Rail near the centerline
    let ties = tile
        .shapes
        .iter()
        .filter(|s| s.layer == Layer::Rail && s.style.color == layers::colors::RAIL_SLEEPER.color)
        .filter_map(|s| match &s.kind { ShapeKind::Quads { quads } => Some(quads), _ => None })
        .flatten()
        .filter(|q| {
            let c = quad_center(q);
            let w = V::new(c.x + key.origin().0, c.y + key.origin().1);
            pts.windows(2).any(|s| seg_dist(w, s[0], s[1]) < 4.0)
        })
        .count();
    assert!(ties > 3, "only {ties} crosstie quads near the track");
    // ballast bed poly at the midpoint
    let mid = local(key, wpos(0.0, 0.0));
    let bed = tile.shapes.iter().any(|s| {
        s.layer == Layer::Rail && matches!(&s.kind, ShapeKind::Poly { outer, holes } if point_in_poly(mid, outer, holes))
    });
    assert!(bed, "no ballast bed poly at the track midpoint");
}

// ---------- fence / bridge ----------

/// `barrier=fence` renders with a gradient across the normal direction:
/// several nested ribbons with increasing alpha (soft edges, dark core).
#[test]
fn fence_has_normal_gradient() {
    let mut s = Scene::new();
    s.n(1, -10.0, 0.0).n(2, 10.0, 0.0);
    s.way(10, &[1, 2], &[("barrier", "fence")]);
    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    let p0 = local(key, wpt(&data, 1));
    let mut alphas: Vec<f32> = Vec::new();
    for s in &tile.shapes {
        if s.layer != Layer::Fence {
            continue;
        }
        if let ShapeKind::Quads { quads } = &s.kind {
            // match by corner proximity (long segments have centers far away)
            if quads.iter().any(|q| q.iter().any(|v| (*v - p0).norm() < 3.0)) {
                alphas.push(s.style.alpha);
            }
        }
    }
    alphas.sort_by(|a, b| a.total_cmp(b));
    assert!(
        alphas.len() >= 3 && alphas[0] < 0.5 && *alphas.last().unwrap() >= 0.99,
        "fence must render a gradient (>= 3 steps, soft -> opaque), got {alphas:?}"
    );
}

/// `landuse=railway` mapped as a bridge renders as a regular bridge structure
/// (its OSM layer), not as a ballast-patterned rail yard; a plain rail yard
/// keeps the RailBed pattern.
#[test]
fn landuse_railway_bridge_renders_as_bridge() {
    let mut s = Scene::new();
    let wb = s.rect(20, 0.0, 0.0, 16.0, 10.0);
    s.way(100, &wb, &[("landuse", "railway"), ("bridge", "yes"), ("layer", "2"), ("man_made", "bridge")]);
    let wr = s.rect(30, 30.0, 0.0, 46.0, 10.0);
    s.way(101, &wr, &[("landuse", "railway")]);
    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    let p_bridge = local(key, wpt(&data, 20));
    let p_yard = local(key, wpt(&data, 30));
    let bridge = tile.shapes.iter().any(|s| {
        s.layer == Layer::Landuse
            && s.z_off == 2000.0
            && s.style.pattern != Some(Pattern::RailBed)
            && matches!(&s.kind, ShapeKind::Poly { outer, holes } if point_in_poly(p_bridge, outer, holes))
    });
    assert!(bridge, "railway bridge must render as a bridge structure at layer 2 (no RailBed pattern)");
    let yard = tile.shapes.iter().any(|s| {
        s.layer == Layer::Landuse
            && s.style.pattern == Some(Pattern::RailBed)
            && matches!(&s.kind, ShapeKind::Poly { outer, holes } if point_in_poly(p_yard, outer, holes))
    });
    assert!(yard, "plain landuse=railway must keep the RailBed pattern");
}

// ---------- point features ----------

/// `man_made=manhole` nodes render as Manhole points (0.3 m radius default;
/// the diameter tag wins when present).
#[test]
fn manhole_points_render_with_diameter_override() {
    let mut s = Scene::new();
    s.n(1, 10.0, 10.0);
    s.node_tag(1, &[("man_made", "manhole")]);
    s.n(2, 20.0, 10.0);
    s.node_tag(2, &[("man_made", "manhole"), ("diameter", "0.8")]);
    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    let find = |nid: i64, size: f64| {
        let p = local(key, wpt(&data, nid));
        tile.shapes.iter().any(|s| {
            s.layer == Layer::Point
                && matches!(&s.kind, ShapeKind::Point { p: pp, size: sz, kind } if *kind == maps::process::PointKind::Manhole && (*pp - p).norm() < 1e-6 && (*sz - size).abs() < 1e-9)
        })
    };
    assert!(find(1, 0.3), "manhole node must render as a 0.3 m Manhole point");
    assert!(find(2, 0.4), "manhole with diameter=0.8 must render with radius 0.4");
}

/// `natural=tree` nodes render as Tree points with the canopy gradient
/// pattern.
#[test]
fn tree_points_have_canopy_pattern() {
    let mut s = Scene::new();
    s.n(1, 10.0, 10.0);
    s.node_tag(1, &[("natural", "tree")]);
    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    let p = local(key, wpt(&data, 1));
    let found = tile.shapes.iter().any(|s| {
        s.layer == Layer::Point
            && matches!(&s.kind, ShapeKind::Point { p: pp, kind, .. } if *kind == maps::process::PointKind::Tree && (*pp - p).norm() < 1e-6)
            && s.style.color == layers::colors::TREE.color
            && s.style.pattern == Some(Pattern::TreeCanopy)
    });
    assert!(found, "tree node must render as a TREE-colored Point with the TreeCanopy pattern");
}

/// Point features must be drawn after all street features of the same OSM
/// layer: in the sorted shape list no street shape may follow a point shape
/// with the same z_off.
#[test]
fn points_drawn_after_street_features() {
    let mut s = Scene::new();
    s.n(1, -30.0, 0.0).n(2, 0.0, 0.0).n(3, 30.0, 0.0);
    s.way(10, &[1, 2, 3], &[("highway", "secondary"), ("lanes", "2"), ("width", "10.0")]);
    let a = s.rect(20, 10.0, 5.0, 20.0, 12.0);
    s.way(100, &a, &[("area:highway", "footway")]);
    let b = s.rect(30, -20.0, 5.0, -10.0, 12.0);
    s.way(101, &b, &[("building", "yes")]);
    s.n(5, 0.0, 20.0);
    s.node_tag(5, &[("natural", "tree")]);
    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    assert!(tile.stats.points > 0, "scene has no points");
    let mut first_point: Option<usize> = None;
    let mut bad = 0;
    for (i, s) in tile.shapes.iter().enumerate() {
        if s.layer == Layer::Point && first_point.is_none() {
            first_point = Some(i);
        }
        if let Some(fp) = first_point {
            if i > fp
                && s.z_off == tile.shapes[fp].z_off
                && matches!(
                    s.layer,
                    Layer::Landuse | Layer::Leisure | Layer::RoadSurface | Layer::Rail
                        | Layer::Building | Layer::Lane | Layer::LaneDivider | Layer::Crossing
                        | Layer::StopLine | Layer::Kerb | Layer::Fence
                )
            {
                bad += 1;
            }
        }
    }
    assert_eq!(bad, 0, "{bad} street features drawn after point features");
}

// ---------- landuse styles / LOD ----------

/// `landuse=residential` emits a pair of shapes: the normal color only from
/// zoom 14 on, plus a low-zoom twin (average of residential and building gray)
/// only below 14, where buildings are hidden.
#[test]
fn landuse_residential_low_zoom_twin_below_14() {
    let mut s = Scene::new();
    let w = s.rect(20, 0.0, 0.0, 20.0, 14.0);
    s.way(100, &w, &[("landuse", "residential")]);
    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    let corner = corner_of(&data, key, &data.ways[0]);
    let matches_ring = |s: &Shape| match &s.kind {
        ShapeKind::Poly { outer, .. } => {
            outer.len() == 4 && outer.iter().any(|p| (*p - corner).norm() < 1e-6)
        }
        _ => false,
    };
    let normal = tile
        .shapes
        .iter()
        .filter(|s| s.layer == Layer::Landuse && matches_ring(s))
        .find(|s| s.min_zoom == 14.0 && s.max_zoom == f64::INFINITY)
        .expect("normal residential shape (min_zoom 14) missing");
    assert_eq!(normal.style.color, layers::colors::LANDUSE_RESIDENTIAL.color);
    assert_ne!(normal.style.color, layers::colors::BUILDING.color);
    let low = tile
        .shapes
        .iter()
        .filter(|s| s.layer == Layer::Landuse && matches_ring(s))
        .find(|s| s.max_zoom == 14.0)
        .expect("low-zoom twin (max_zoom 14) missing");
    assert_eq!(low.style.color, layers::colors::LANDUSE_RESIDENTIAL_LOW_ZOOM.color);
    // the low-zoom color is the average of residential and building, lying
    // strictly between them (milder than the full building color)
    let r = layers::colors::LANDUSE_RESIDENTIAL.color;
    let b = layers::colors::BUILDING.color;
    for i in 0..3 {
        assert!(
            low.style.color[i] > b[i] && low.style.color[i] < r[i],
            "low-zoom color channel {i} must lie between building and residential"
        );
    }
    assert!(!normal.visible_at_zoom(13.9) && normal.visible_at_zoom(14.0));
    assert!(low.visible_at_zoom(13.9) && !low.visible_at_zoom(14.0));
    assert!(low.visible_at_zoom(10.0), "landuse layer floor is zoom 10");
    assert!(!low.visible_at_zoom(9.9), "landuse layer hidden below 10");
}

/// `landuse=railway` renders as dirt: darker and browner than sand, clearly
/// lighter than road asphalt, brown-hued (r > g > b).
#[test]
fn landuse_railway_dirt_brown_not_sand() {
    let s = layers::landuse_style("railway", None, None);
    let c = s.color;
    let al = lum(layers::colors::ROAD_ASPHALT.color);
    assert!(lum(c) > al + 0.15, "railway landuse not clearly lighter than asphalt: {c:?}");
    assert!(lum(c) < 0.70, "railway landuse must be dirt (darker than sand, lum < 0.70): {c:?}");
    assert!(c[0] > c[1] && c[1] > c[2], "railway landuse not brown (r>g>b): {c:?}");
    assert_eq!(layers::landuse_style("rail", None, None).color, c);
}

// ---------- loader (synthetic in-memory pbf) ----------

/// The two-pass load keeps the (usually untagged) member ways of kept
/// multipolygon relations.
#[test]
fn load_keeps_relation_member_ways() {
    let mut p = Pbf::new();
    p.node(1, 52.4699, 13.3499, &[])
        .node(2, 52.4699, 13.3501, &[])
        .node(3, 52.4701, 13.3501, &[])
        .node(4, 52.4701, 13.3499, &[])
        .node(5, 52.4700, 13.3500, &[("natural", "tree")]);
    p.way(100, &[1, 2, 3, 4, 1], &[]); // untagged outer member
    p.way(101, &[2, 5, 3], &[]); // untagged inner member
    p.way(200, &[1, 5], &[("highway", "residential")]);
    p.rel(1000, &[(100, "outer"), (101, "inner")], &[("type", "multipolygon"), ("building", "yes")]);

    let data = load_pbf(&p);
    assert_eq!(data.rels.len(), 1);
    let r = &data.rels[0];
    assert_eq!(r.id, 1000);
    assert_eq!(r.members, vec![(100, "outer".to_string()), (101, "inner".to_string())]);
    for (wid, _) in &r.members {
        assert!(data.ways.iter().any(|w| w.id == *wid), "member way {wid} missing from loaded ways");
    }
    assert!(data.ways.iter().any(|w| w.id == 200 && w.tags.get("highway").map(|s| s.as_str()) == Some("residential")));
    assert_eq!(data.node_tags.len(), 1);
    assert_eq!(data.node_tags[&5].get("natural").map(|s| s.as_str()), Some("tree"));
    let (la, lo) = data.nodes.get(3).unwrap();
    assert!((la - 52.4701).abs() < 1e-6 && (lo - 13.3501).abs() < 1e-6, "node coords round-trip");
}

/// `bounds` is measured over kept renderable objects only, not over all file
/// nodes: a dropped way (e.g. a power line) with far-out nodes must not
/// inflate the dataset bounds.
#[test]
fn load_bounds_cover_only_kept_features() {
    let mut p = Pbf::new();
    // kept residential way around (13.35, 52.47)
    p.node(1, 52.4699, 13.3499, &[])
        .node(2, 52.4699, 13.3501, &[])
        .node(3, 52.4701, 13.3501, &[])
        .node(4, 52.4701, 13.3499, &[]);
    p.way(100, &[1, 2, 3, 4], &[("highway", "residential")]);
    // dropped power line with nodes far outside the mapped area
    p.node(5, 52.99, 13.35, &[]).node(6, 52.23, 13.35, &[]);
    p.way(200, &[5, 6], &[("power", "line")]);

    let data = load_pbf(&p);
    assert!(data.ways.iter().all(|w| w.id != 200), "power line must be dropped");
    assert_eq!(data.nodes.len(), 6, "all file nodes are kept in the store");
    let b = data.bounds.expect("bounds");
    eprintln!("bounds (kept features only): {b:?}");
    assert!(b.3 < 52.8 && b.1 > 52.2 && b.0 > 12.95, "bounds inflated by dropped features: {b:?}");
    assert!(
        b.0 <= 13.3499 + 1e-6 && b.2 >= 13.3501 - 1e-6 && b.1 <= 52.4699 + 1e-6 && b.3 >= 52.4701 - 1e-6,
        "bounds must cover the kept way: {b:?}"
    );
    assert_eq!(Country::from_bounds(data.bounds), Country::De);
}

/// `type=boundary` + `boundary=administrative` relations are kept separately in
/// `OsmData::boundaries` with all their member ways present, and do not leak
/// into the renderable `rels`.
#[test]
fn load_keeps_boundary_relations_separately() {
    let mut p = Pbf::new();
    p.node(1, 52.4699, 13.3499, &[])
        .node(2, 52.4699, 13.3501, &[])
        .node(3, 52.4701, 13.3501, &[])
        .node(4, 52.4701, 13.3499, &[])
        .node(5, 52.4700, 13.3500, &[])
        .node(6, 52.4700, 13.3502, &[]);
    p.way(100, &[1, 2, 3, 4, 1], &[]); // untagged boundary member
    p.way(101, &[3, 5, 6, 2], &[]); // untagged boundary member
    p.way(200, &[1, 5], &[("highway", "footway")]);
    p.rel(
        1000,
        &[(100, "outer"), (101, "outer")],
        &[("type", "boundary"), ("boundary", "administrative"), ("admin_level", "6")],
    );

    let data = load_pbf(&p);
    assert_eq!(data.boundaries.len(), 1, "boundary relation must be kept for the overview map");
    let b = &data.boundaries[0];
    assert_eq!(b.tags.get("type").map(|s| s.as_str()), Some("boundary"));
    assert_eq!(b.tags.get("boundary").map(|s| s.as_str()), Some("administrative"));
    assert!(!b.members.is_empty());
    for (wid, _) in &b.members {
        assert!(data.ways.iter().any(|w| w.id == *wid), "boundary member way {wid} must be kept");
    }
    assert!(
        !data.rels.iter().any(|r| r.tags.get("type").map(|s| s.as_str()) == Some("boundary")),
        "boundary relation leaked into renderable rels"
    );
    assert!(data.ways.iter().any(|w| w.id == 200), "tagged way kept");
}
