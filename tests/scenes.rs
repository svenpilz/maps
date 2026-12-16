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
use maps::process::{GroundSurface, ProcessedTile, Shape, ShapeKind};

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

/// Does the polygon's TRIANGULATION cover `p` (tile-local)? This is exactly
/// what the rasterizer draws. Unlike `point_in_poly` it has no boundary rule,
/// so a near-degenerate clipper edge cannot make a far point count as inside
/// (the on_segment tolerances are absolute, not scaled by edge length).
fn tri_covers(outer: &[V], holes: &[Vec<V>], p: V) -> bool {
    let (verts, tris) = maps::geom::triangulate(outer, holes);
    for t in &tris {
        let a = verts[t[0] as usize];
        let b = verts[t[1] as usize];
        let c = verts[t[2] as usize];
        let d = (b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y);
        if d.abs() < 1e-12 {
            continue;
        }
        let w0 = ((b.y - c.y) * (p.x - c.x) + (c.x - b.x) * (p.y - c.y)) / d;
        let w1 = ((c.y - a.y) * (p.x - c.x) + (a.x - c.x) * (p.y - c.y)) / d;
        let w2 = 1.0 - w0 - w1;
        if w0 >= -1e-9 && w1 >= -1e-9 && w2 >= -1e-9 {
            return true;
        }
    }
    false
}

/// Do any RoadSurface polygons' triangulations cover `p` (tile-local)?
fn road_surface_covers(tile: &ProcessedTile, p: V) -> bool {
    tile.shapes.iter().any(|s| {
        s.layer == Layer::RoadSurface
            && matches!(&s.kind, ShapeKind::Poly { outer, holes } if tri_covers(outer, holes, p))
    })
}

// ---------- smoke ----------

/// Smoke test: a small scene processes into the expected shape classes, the
/// dataset bounds detect the country, and the SVG export works.
#[test]
fn smoke_process_tile_and_svg_export() {
    let mut s = Scene::new();
    // secondary road with 2 lanes, signal node in the middle
    s.n(1, -40.0, 0.0).n(2, 0.0, 0.0).n(3, 40.0, 0.0);
    s.way(10, &[1, 2, 3], &[("highway", "secondary"), ("lanes", "2"), ("width", "7.0")]);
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

// ---------- area surface splits ----------

/// RoadSurface polygon pieces carrying the source way's node ids (split pieces
/// of one area all clone the area's `src_nodes`).
fn area_pieces<'a>(tile: &'a ProcessedTile, data: &maps::osm::model::OsmData, way_id: i64) -> Vec<&'a Shape> {
    let w = data.ways.iter().find(|w| w.id == way_id).expect("area way");
    let mut want = w.nodes.clone();
    want.sort_unstable();
    tile.shapes
        .iter()
        .filter(|s| {
            if s.layer != Layer::RoadSurface || !matches!(s.kind, ShapeKind::Poly { .. }) {
                return false;
            }
            let mut n = s.src_nodes.to_vec();
            n.sort_unstable();
            n == want
        })
        .collect()
}

/// Reported bug: a junction area was split into sub-polygons because two
/// DIFFERENT linked highways (crossing streets) carry different `surface`
/// tags and share a node inside the area. Only the area's own corresponding
/// highway may change its surface — foreign streets must never split it.
#[test]
fn junction_area_not_split_by_foreign_street_surfaces() {
    let mut s = Scene::new();
    // junction area (no own surface tag)
    let area = s.rect(20, 0.0, 0.0, 30.0, 20.0);
    s.way(100, &area, &[("area:highway", "residential"), ("junction", "yes")]);
    // "Main St" (asphalt) through the area — the best corresponding road
    s.n(1, -10.0, 10.0).n(2, 15.0, 10.0).n(3, 40.0, 10.0);
    s.way(
        200,
        &[1, 2, 3],
        &[("highway", "residential"), ("name", "Main St"), ("surface", "asphalt")],
    );
    // "Side St" (sett) crossing it at the shared node 2 INSIDE the area
    s.n(4, 15.0, -10.0).n(5, 15.0, 30.0);
    s.way(
        201,
        &[4, 2, 5],
        &[("highway", "residential"), ("name", "Side St"), ("surface", "sett")],
    );

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    assert!(
        tile.debug_area_claims.iter().any(|&(a, r)| a == 100 && r == 200),
        "area 100 must be claimed by Main St (200): {:?}",
        tile.debug_area_claims
    );
    let pieces = area_pieces(&tile, &data, 100);
    assert_eq!(
        pieces.len(),
        1,
        "junction area must render as ONE polygon — Side St's sett surface must not split it: {pieces:?}"
    );
}

/// The counter-case: the area's OWN highway (same `name` on both ways)
/// changes surface at a shared node inside the area — the area splits there
/// and each piece renders with its donor way's surface.
#[test]
fn area_split_when_own_street_changes_surface() {
    let mut s = Scene::new();
    let area = s.rect(20, 0.0, 0.0, 40.0, 20.0);
    s.way(100, &area, &[("area:highway", "residential")]);
    // "Main St" mapped as two ways meeting at node 2 (25,10) inside the area:
    // asphalt west of it, sett east of it
    s.n(1, -10.0, 10.0).n(2, 25.0, 10.0).n(3, 50.0, 10.0);
    s.way(
        200,
        &[1, 2],
        &[("highway", "residential"), ("name", "Main St"), ("surface", "asphalt")],
    );
    s.way(
        201,
        &[2, 3],
        &[("highway", "residential"), ("name", "Main St"), ("surface", "sett")],
    );

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    assert!(
        tile.debug_area_claims.iter().any(|&(a, r)| a == 100 && r == 200),
        "area 100 must be claimed by the longest Main St way (200): {:?}",
        tile.debug_area_claims
    );
    let pieces = area_pieces(&tile, &data, 100);
    assert_eq!(
        pieces.len(),
        2,
        "own-street surface change must split the area into 2 pieces: {pieces:?}"
    );
    let mut patterns: Vec<_> = pieces.iter().map(|p| p.style.pattern).collect();
    patterns.sort_by_key(|p| format!("{p:?}"));
    assert_eq!(
        patterns,
        vec![Some(Pattern::Asphalt), Some(Pattern::Sett)],
        "each piece must render with its donor way's surface: {pieces:?}"
    );
}

// ---------- non-corresponding highways vs areas ----------

/// A highway partially inside an area:highway is *linked* to that area for
/// its inside parts (the area provides the surface there) but its outside
/// parts are linked to no area and need estimated geometry. The corresponding
/// highway (longest same-class linked) defines the area's surface properties
/// but does not suppress estimated geometry for its own outside parts.
#[test]
fn non_corresponding_highway_surface_clipped_at_area() {
    let mut s = Scene::new();
    // motorway_link junction area
    let area = s.rect(20, 0.0, 0.0, 40.0, 20.0);
    s.way(100, &area, &[("area:highway", "motorway_link"), ("junction", "yes")]);
    // corresponding motorway_link road through the area (claims the deck);
    // partially inside: nodes 1 and 3 are outside, node 2 is inside
    s.n(1, -10.0, 10.0).n(2, 20.0, 10.0).n(3, 50.0, 10.0);
    s.way(200, &[1, 2, 3], &[("highway", "motorway_link")]);
    // NON-corresponding secondary road crossing the area (class mismatch,
    // vertex 5 strictly inside the area)
    s.n(4, 20.0, -10.0).n(5, 20.0, 10.0).n(6, 20.0, 30.0);
    s.way(201, &[4, 5, 6], &[("highway", "secondary"), ("width", "6")]);

    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    assert!(
        tile.debug_area_claims.iter().any(|&(a, r)| a == 100 && r == 200),
        "area 100 must be claimed by the motorway_link road 200: {:?}",
        tile.debug_area_claims
    );

    let center = local(key, wpos(20.0, 10.0)); // deep inside the area
    let outside = local(key, wpos(20.0, -5.0)); // on the road, outside the area

    // The corresponding road is partially inside: its outside parts (not
    // linked to any area) get estimated geometry, its inside parts (linked
    // to area 100) do not — the deck provides the surface there.
    let corresponding = area_pieces(&tile, &data, 200);
    assert!(!corresponding.is_empty(), "road 200 outside parts must render");
    for p in &corresponding {
        let ShapeKind::Poly { outer, .. } = &p.kind else {
            unreachable!()
        };
        assert!(
            !point_in_poly(center, outer, &[]),
            "road 200 surface must not reach inside the area: {outer:?}"
        );
    }
    // the deck itself renders
    assert_eq!(area_pieces(&tile, &data, 100).len(), 1, "deck must render");

    let secondary = area_pieces(&tile, &data, 201);
    assert!(!secondary.is_empty(), "secondary road must still render");
    for p in &secondary {
        let ShapeKind::Poly { outer, .. } = &p.kind else {
            unreachable!()
        };
        assert!(
            !point_in_poly(center, outer, &[]),
            "non-corresponding secondary surface must not reach inside the area: {outer:?}"
        );
    }
    assert!(
        secondary.iter().any(|p| {
            let ShapeKind::Poly { outer, .. } = &p.kind else {
                return false;
            };
            point_in_poly(outside, outer, &[])
        }),
        "secondary surface must still render outside the area"
    );
}

/// A highway fully inside an area:highway is fully *linked* — every part of
/// its centerline is inside the area — so it gets no estimated geometry at
/// all, regardless of class. This is the geometric linking rule, independent
/// of the corresponding-highway concept.
#[test]
fn fully_linked_highway_gets_no_estimated_geometry() {
    let mut s = Scene::new();
    // residential area:highway
    let area = s.rect(20, 0.0, 0.0, 40.0, 20.0);
    s.way(100, &area, &[("area:highway", "residential")]);
    // same-class road fully inside the area
    s.n(1, 5.0, 5.0).n(2, 20.0, 10.0).n(3, 35.0, 15.0);
    s.way(200, &[1, 2, 3], &[("highway", "residential")]);
    // different-class road also fully inside the area
    s.n(4, 5.0, 15.0).n(5, 20.0, 10.0).n(6, 35.0, 5.0);
    s.way(201, &[4, 5, 6], &[("highway", "service"), ("width", "4")]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);

    // both roads are fully inside the area → fully linked → no estimated geometry
    assert!(
        area_pieces(&tile, &data, 200).is_empty(),
        "fully-linked same-class road 200 must not extrude a surface"
    );
    assert!(
        area_pieces(&tile, &data, 201).is_empty(),
        "fully-linked different-class road 201 must not extrude a surface"
    );
    // the deck itself renders
    assert_eq!(area_pieces(&tile, &data, 100).len(), 1, "deck must render");
}

/// Same-layer only: a road on a HIGHER layer (a bridge) crossing an area
/// keeps its extruded surface — it passes over the area, not through it.
#[test]
fn higher_layer_road_surface_not_clipped_by_area() {
    let mut s = Scene::new();
    let area = s.rect(20, 0.0, 0.0, 40.0, 20.0);
    s.way(100, &area, &[("area:highway", "motorway_link"), ("junction", "yes")]);
    s.n(1, -10.0, 10.0).n(2, 20.0, 10.0).n(3, 50.0, 10.0);
    s.way(200, &[1, 2, 3], &[("highway", "motorway_link")]);
    // secondary bridge (layer 1) crossing over the layer-0 area
    s.n(4, 20.0, -10.0).n(5, 20.0, 10.0).n(6, 20.0, 30.0);
    s.way(
        201,
        &[4, 5, 6],
        &[("highway", "secondary"), ("width", "6"), ("layer", "1"), ("bridge", "yes")],
    );

    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    let center = local(key, wpos(20.0, 10.0));
    let secondary = area_pieces(&tile, &data, 201);
    assert!(
        secondary.iter().any(|p| {
            let ShapeKind::Poly { outer, .. } = &p.kind else {
                return false;
            };
            point_in_poly(center, outer, &[])
        }),
        "a higher-layer road passes OVER the area: its surface must not be clipped"
    );
}

/// Before/after-bridge special case (mirroring the Friedenauer Brücke,
/// ways 344256556 / 1117262089 / 1117262094): a bridge highway (layer 1)
/// running over a lower-layer junction area that overlaps the
/// `man_made=bridge` polygon LINKS to that area despite the layer
/// difference — but only because road and area SHARE A VERTEX (the highway
/// crosses the area ring at a common node, like 344256556 at
/// node/5964822577). A highway that merely passes over (vertex inside, no
/// shared node — like the bridge overlaying the A103 motorway decks
/// 1281936307/1281939632) does NOT link. Linking is class-agnostic and
/// many-to-many, but only the correct class CORRESPONDS: the junction
/// area's center-line stays with its motorway_link road, and the deck's
/// labels come from all linked highways.
#[test]
fn bridge_highway_links_to_lower_layer_area_overlapping_bridge() {
    let mut s = Scene::new();
    // ground-level motorway_link junction area (no layer tag -> layer 0),
    // ring with an extra vertex (40,10) on the eastern edge
    s.n(20, 0.0, 0.0).n(21, 40.0, 0.0).n(22, 40.0, 10.0).n(23, 40.0, 20.0).n(24, 0.0, 20.0);
    s.way(100, &[20, 21, 22, 23, 24, 20], &[("area:highway", "motorway_link"), ("junction", "yes")]);
    // bridge deck area on layer 1, inside the junction area's region
    let deck = s.rect(30, 10.0, 5.0, 20.0, 15.0);
    s.way(200, &deck, &[("area:highway", "secondary"), ("layer", "1")]);
    // man_made=bridge polygon on layer 1: covers the deck and overlaps the
    // junction area
    let bridge = s.rect(40, 5.0, -5.0, 45.0, 25.0);
    s.way(300, &bridge, &[("man_made", "bridge"), ("layer", "1")]);
    // bridge highway (secondary, layer 1): crosses the junction ring at the
    // SHARED node 22 (40,10) — like 344256556 at node/5964822577 — and
    // continues inside to (15,10), through the deck area
    s.n(1, 45.0, 10.0).n(2, 15.0, 10.0);
    s.way(
        400,
        &[1, 22, 2],
        &[
            ("highway", "secondary"),
            ("bridge", "yes"),
            ("layer", "1"),
            ("name", "Bridge Road"),
        ],
    );
    // ground-level continuation (secondary, layer 0): from (15,10) inside
    // the junction eastwards — same layer as the area, different class.
    // Its vertex (15,10) is also inside the layer-1 deck, but WITHOUT a
    // shared node: an overlay, not a connection — no cross-layer link.
    s.n(4, 60.0, 10.0);
    s.way(401, &[2, 4], &[("highway", "secondary"), ("name", "Bridge Road")]);
    // the junction area's own motorway_link road (the corresponding highway)
    s.n(5, -10.0, 4.0).n(6, 20.0, 4.0).n(7, 50.0, 4.0);
    s.way(500, &[5, 6, 7], &[("highway", "motorway_link")]);
    // overlay-only bridge highway (secondary, layer 1): vertex (25,10)
    // strictly inside the junction, but NO shared node — like the bridge
    // passing over the A103 motorway decks. Must NOT link across layers.
    s.n(8, 25.0, -10.0).n(9, 25.0, 10.0).n(10, 25.0, 30.0);
    s.way(
        600,
        &[8, 9, 10],
        &[("highway", "secondary"), ("bridge", "yes"), ("layer", "1")],
    );

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);

    // links: class-agnostic and many-to-many
    let links = &tile.debug_area_links;
    assert!(
        links.contains(&(100, 400)),
        "bridge highway sharing a vertex must link to the lower-layer junction area: {links:?}"
    );
    assert!(
        links.contains(&(100, 401)),
        "ground-level continuation must link to the junction area (same layer, class-agnostic): {links:?}"
    );
    assert!(
        links.contains(&(100, 500)),
        "motorway_link road must link to the junction area: {links:?}"
    );
    assert!(
        links.contains(&(200, 400)),
        "bridge highway must link to the deck area: {links:?}"
    );
    // overlay only (vertex inside, no shared vertex) must NOT link across
    // layers — neither to the junction area nor to the deck area
    assert!(
        !links.contains(&(100, 600)) && !links.contains(&(200, 600)),
        "overlay-only bridge highway must not link across layers: {links:?}"
    );
    assert!(
        !links.contains(&(200, 401)) && !links.contains(&(200, 500)),
        "layer-0 roads must not link to the layer-1 deck area: {links:?}"
    );

    // corresponding stays class- and layer-strict
    let claims = &tile.debug_area_claims;
    assert!(
        claims.contains(&(200, 400)),
        "deck area must be claimed by the bridge highway: {claims:?}"
    );
    assert!(
        claims.contains(&(100, 500)),
        "junction area must be claimed by its motorway_link road: {claims:?}"
    );
    assert!(
        !claims.contains(&(100, 400)) && !claims.contains(&(100, 401)),
        "wrong-class highways must not correspond to the junction area: {claims:?}"
    );

    // deck labels come from ALL linked highways (class-agnostic): the
    // junction deck carries the bridge highway's name even though no
    // corresponding road has one
    let junc_labels = tile
        .road_surfaces
        .iter()
        .find(|rs| rs.osm_id == 100)
        .map(|rs| rs.labels.clone())
        .unwrap_or_default();
    assert_eq!(
        junc_labels,
        vec!["Bridge Road".to_string()],
        "junction deck must carry the linked bridge highway's name: {junc_labels:?}"
    );

    // the linked junction area clips the bridge highway's estimated geometry
    // at the area boundary: the outside stub renders, nothing inside
    let key = scene_key();
    let stub_outside = local(key, wpos(42.0, 10.0)); // outside the junction
    let inside_junc = local(key, wpos(30.0, 10.0)); // inside the junction
    let bridge_shapes: Vec<&Shape> = tile
        .shapes
        .iter()
        .filter(|s| s.meta.osm_id == 400)
        .collect();
    assert!(!bridge_shapes.is_empty(), "outside stub must render");
    for s in &bridge_shapes {
        let ShapeKind::Poly { outer, .. } = &s.kind else {
            unreachable!()
        };
        assert!(
            !point_in_poly(inside_junc, outer, &[]),
            "linked area must clip the bridge highway's estimated geometry: {outer:?}"
        );
    }
    assert!(
        bridge_shapes.iter().any(|s| {
            let ShapeKind::Poly { outer, .. } = &s.kind else {
                return false;
            };
            point_in_poly(stub_outside, outer, &[])
        }),
        "bridge highway stub outside the area must render"
    );

    // the overlay-only highway keeps its estimated geometry over the area
    // (not linked -> not covered, not clipped)
    let overlay = local(key, wpos(25.0, 10.0));
    assert!(
        tile.shapes.iter().any(|s| {
            if s.meta.osm_id != 600 {
                return false;
            }
            let ShapeKind::Poly { outer, .. } = &s.kind else {
                return false;
            };
            point_in_poly(overlay, outer, &[])
        }),
        "overlay-only highway must keep its surface over the area"
    );

    // multi-layer rendering: the junction area holds highways at layers 0
    // and 1, so it is rendered for the bridge layer too — clipped to the
    // region that justifies the link (the overlap with the bridge polygon)
    assert!(
        tile.road_surfaces
            .iter()
            .any(|rs| rs.osm_id == 100 && rs.layer == 1.0),
        "junction area must be rendered at the bridge highway's layer"
    );
    let in_bridge = local(key, wpos(15.0, 10.0)); // junction ∩ bridge polygon
    let outside_bridge = local(key, wpos(2.0, 10.0)); // junction, outside bridge
    let copy = tile
        .shapes
        .iter()
        .find(|s| s.meta.osm_id == 100 && s.z_off == maps::process::z_off_of(1.0))
        .expect("layer copy shape at the bridge layer");
    let ShapeKind::Poly { outer, .. } = &copy.kind else {
        unreachable!()
    };
    assert!(
        point_in_poly(in_bridge, outer, &[]),
        "layer copy must cover the bridge overlap region"
    );
    assert!(
        !point_in_poly(outside_bridge, outer, &[]),
        "layer copy must be clipped to the bridge overlap region"
    );

    // the copy region is SUBTRACTED from the own-layer deck (before/after-
    // bridge special case): deck and copy carry the same source nodes, so
    // the iso drive mode's connected-layer transition would otherwise drop the
    // car from the copy onto the own-layer deck anywhere in the overlap —
    // e.g. mid-bridge over a motorway passing below
    let own_deck: Vec<&Shape> = tile
        .shapes
        .iter()
        .filter(|s| s.meta.osm_id == 100 && s.z_off == maps::process::z_off_of(0.0))
        .collect();
    assert!(!own_deck.is_empty(), "own-layer deck must still render");
    for s in &own_deck {
        let ShapeKind::Poly { outer, .. } = &s.kind else {
            unreachable!()
        };
        assert!(
            !point_in_poly(in_bridge, outer, &[]),
            "own-layer deck must not cover the copy region: {outer:?}"
        );
        assert!(
            point_in_poly(outside_bridge, outer, &[]),
            "own-layer deck must cover the area outside the bridge: {outer:?}"
        );
    }
    for rs in tile
        .road_surfaces
        .iter()
        .filter(|rs| rs.osm_id == 100 && rs.layer == 0.0)
    {
        assert!(
            !point_in_poly(in_bridge, &rs.ring, &rs.holes),
            "own-layer drive surface must not cover the copy region"
        );
        assert!(
            point_in_poly(outside_bridge, &rs.ring, &rs.holes),
            "own-layer drive surface must cover the area outside the bridge"
        );
    }

    // cut vertices (on the bridge polygon's western edge, through its node
    // 40 — scene nodes are stored quantized, so reference the actual node
    // position, not the ideal scene coordinate) are bit-identical in both
    // derived polygons — the remainder is the DIFFERENCE of the same
    // polygons the copy is the INTERSECTION of, so the two fit together
    // without gaps or overlaps and layer transitions happen only across
    // their shared boundary
    let ShapeKind::Poly { outer: copy_ring, .. } = &copy.kind else {
        unreachable!()
    };
    let ShapeKind::Poly { outer: own_ring, .. } = &own_deck[0].kind else {
        unreachable!()
    };
    let cut_x = local(key, wpt(&data, 40)).x; // bridge polygon west edge
    let on_cut = |v: &V| (v.x - cut_x).abs() < 1e-9;
    let copy_cut: Vec<V> = copy_ring.iter().copied().filter(on_cut).collect();
    let own_cut: Vec<V> = own_ring.iter().copied().filter(on_cut).collect();
    assert!(!copy_cut.is_empty(), "copy must have vertices on the cut line");
    assert!(!own_cut.is_empty(), "own deck must have vertices on the cut line");
    for v in &copy_cut {
        assert!(
            own_ring.iter().any(|w| w.x == v.x && w.y == v.y),
            "cut vertex {v:?} not bit-identical in the own-layer deck"
        );
    }
    for v in &own_cut {
        assert!(
            copy_ring.iter().any(|w| w.x == v.x && w.y == v.y),
            "cut vertex {v:?} not bit-identical in the layer copy"
        );
    }

    // the explore overlay shows the effective layer of each rendering: the
    // copy's layer comes from the bridge polygon, not from the area's tags
    assert_eq!(copy.meta.layer.as_deref(), Some("1"));
    assert_eq!(own_deck[0].meta.layer.as_deref(), Some("0"));
}

/// Regression test: an area FULLY inside the `man_made=bridge` polygon that
/// justifies its layer copy. The subtraction then yields an EMPTY remainder,
/// which must mean "no own-layer deck at all" — keying off
/// `layer_remainder.is_empty()` instead would fall back to the full polygon
/// and re-emit the own-layer deck over the copy region, the exact overlap
/// the subtraction exists to prevent (deck and copy carry the same source
/// nodes, so the iso drive mode's connected-layer transition would drop the car
/// from the copy onto the own-layer deck anywhere in the overlap).
#[test]
fn area_fully_inside_bridge_polygon_emits_no_own_layer_deck() {
    let mut s = Scene::new();
    // ground-level junction area (no layer tag -> layer 0), fully inside the
    // bridge polygon below; ring with an extra vertex (20,10) on the northern
    // edge for the bridge highway to share
    s.n(20, 10.0, 0.0).n(21, 30.0, 0.0).n(22, 30.0, 10.0).n(23, 20.0, 10.0).n(24, 10.0, 10.0);
    s.way(100, &[20, 21, 22, 23, 24, 20], &[("area:highway", "motorway_link"), ("junction", "yes")]);
    // man_made=bridge polygon on layer 1: covers the WHOLE area (5 m margin
    // on every side, far above the scene's node quantization)
    let bridge = s.rect(40, 5.0, -5.0, 35.0, 15.0);
    s.way(300, &bridge, &[("man_made", "bridge"), ("layer", "1")]);
    // bridge highway (secondary, layer 1): crosses the area ring at the
    // SHARED node 23 (20,10) — connected to the area, not merely passing over
    s.n(1, 40.0, 10.0).n(2, 15.0, 5.0);
    s.way(
        400,
        &[1, 23, 2],
        &[("highway", "secondary"), ("bridge", "yes"), ("layer", "1")],
    );
    // the junction area's own motorway_link road (the corresponding highway)
    s.n(5, 0.0, 5.0).n(6, 20.0, 5.0).n(7, 40.0, 5.0);
    s.way(500, &[5, 6, 7], &[("highway", "motorway_link")]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);

    // the cross-layer link forms (shared node + bridge polygon on the road's
    // layer overlapping the area), so the area gets a layer copy at layer 1
    // clipped to the overlap — here the WHOLE area
    assert!(
        tile.debug_area_links.contains(&(100, 400)),
        "bridge highway sharing a node must link to the lower-layer area: {:?}",
        tile.debug_area_links
    );
    let key = scene_key();
    let center = local(key, wpos(20.0, 5.0)); // inside the area and the bridge
    let copy = tile
        .shapes
        .iter()
        .find(|s| s.meta.osm_id == 100 && s.z_off == maps::process::z_off_of(1.0))
        .expect("layer copy shape at the bridge layer");
    let ShapeKind::Poly { outer, .. } = &copy.kind else {
        unreachable!()
    };
    assert!(
        point_in_poly(center, outer, &[]),
        "layer copy must cover the whole area: {outer:?}"
    );

    // the remainder (area minus bridge polygon) is EMPTY — the own-layer deck
    // must emit NOTHING, not fall back to the full polygon over the copy
    let own_deck: Vec<&Shape> = tile
        .shapes
        .iter()
        .filter(|s| {
            s.meta.osm_id == 100
                && s.z_off == maps::process::z_off_of(0.0)
                && matches!(&s.kind, ShapeKind::Poly { .. })
        })
        .collect();
    assert!(
        own_deck.is_empty(),
        "fully-covered area must emit no own-layer deck, not the full polygon: {own_deck:?}"
    );

    // same for the iso-drive-mode surfaces: no own-layer surface, copy surface present
    assert!(
        !tile.road_surfaces.iter().any(|rs| rs.osm_id == 100 && rs.layer == 0.0),
        "fully-covered area must emit no own-layer drive surface"
    );
    assert!(
        tile.road_surfaces.iter().any(|rs| {
            rs.osm_id == 100 && rs.layer == 1.0 && point_in_poly(center, &rs.ring, &rs.holes)
        }),
        "copy drive surface must cover the area"
    );

    // the area still counts ONCE in the debug stats, not per remainder piece
    assert_eq!(tile.stats.areas, 1, "stats.areas must count the area once");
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
            maps::geom::extrude_ring(&pts, 4.0).0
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

/// A road transitioning onto a bridge at a shared node (different OSM
/// layers): the extruded surfaces of the two ways must be clipped at the
/// connection so they do NOT overlap — otherwise the occlusion-transparency
/// feature would falsely detect the bridge as occluding the road it is
/// connected to (rather than passing over it).
#[test]
fn connected_bridge_surfaces_do_not_overlap() {
    let mut s = Scene::new();
    // road at layer 0, from west to the connection node; 10 m wide
    s.n(1, -30.0, 0.0).n(2, 0.0, 0.0);
    s.way(10, &[1, 2], &[("highway", "secondary"), ("width", "10.0")]);
    // bridge at layer 1, from the connection node at a 45° angle; 6 m wide.
    // The angled start cap crosses the road's end cap — without clipping the
    // two extruded surfaces would properly overlap at the shared node.
    s.n(3, 20.0, 20.0);
    s.way(11, &[2, 3], &[
        ("highway", "secondary"),
        ("width", "6.0"),
        ("bridge", "yes"),
        ("layer", "1"),
    ]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);

    let road = tile.shapes.iter().find(|s| {
        s.layer == Layer::RoadSurface && s.z_off == 0.0
    });
    let bridge = tile.shapes.iter().find(|s| {
        s.layer == Layer::RoadSurface && s.z_off == 1000.0
    });
    let (Some(r), Some(b)) = (road, bridge) else {
        panic!("both road surface and bridge deck must exist");
    };
    let (ShapeKind::Poly { outer: ro, .. }, ShapeKind::Poly { outer: bo, .. }) = (&r.kind, &b.kind) else {
        panic!("both must be polygon shapes");
    };
    assert!(
        !maps::geom::polys_overlap(ro, bo),
        "connected road and bridge surfaces must not overlap at the shared node"
    );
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
                        && outer.len() >= 5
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
                    holes.len() == 1 && outer.len() >= 5 && outer.iter().any(|p| (*p - corner).norm() < 1e-6)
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

/// Reported bug (Renée-Sintenis-Platz: relation/16254595 with way/310371843
/// as the inner ring, plus the roundabout ALSO mapped as the closed-ring
/// highway way/109934083): the closed ring must not paint its interior. A
/// closed input path offsets as a polygon, and keeping only the largest
/// offset ring (the old extrude_ring behavior) extruded a filled DISK that
/// covered the park; the fully-inside check also collapsed a closed loop's
/// coverage interval to zero length, so the road was extruded at all instead
/// of being served by its area.
#[test]
fn closed_ring_roundabout_does_not_fill_its_interior() {
    let mut s = Scene::new();
    // annulus relation: untagged outer ring + the park as inner ring
    let outer = s.rect(20, 0.0, 0.0, 40.0, 30.0);
    s.way(50, &outer, &[]);
    let inner = s.rect(30, 12.0, 8.0, 28.0, 22.0);
    s.way(51, &inner, &[("leisure", "park")]);
    s.rel(
        500,
        &[("type", "multipolygon"), ("area:highway", "residential"), ("junction", "yes")],
        &[(50, "outer"), (51, "inner")],
    );
    // the same roundabout as a closed-ring highway way whose centerline lies
    // fully inside the annulus band (like way/109934083)
    let ring = s.rect(40, 4.0, 2.0, 36.0, 28.0);
    s.way(
        60,
        &ring,
        &[("highway", "residential"), ("junction", "circular"), ("oneway", "yes"), ("width", "6")],
    );

    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    let center = local(key, wpos(20.0, 15.0)); // park center, inside the hole

    // the annulus deck renders with the park ring as its hole
    let deck = tile.shapes.iter().any(|s| {
        s.layer == Layer::RoadSurface
            && matches!(&s.kind, ShapeKind::Poly { holes, .. } if !holes.is_empty())
    });
    assert!(
        deck,
        "annulus relation must render as a RoadSurface polygon with the inner ring as hole"
    );

    // nothing road-surface-colored covers the park center: the closed ring
    // must extrude as a band (inner hole kept) or not at all (centerline
    // fully inside its area)
    assert!(
        !road_surface_covers(&tile, center),
        "a road surface covers the park inside the roundabout — closed-ring extrusion filled the interior"
    );

    // the park itself renders inside the hole
    let park = tile.shapes.iter().any(|s| {
        s.layer == Layer::Leisure
            && matches!(&s.kind, ShapeKind::Poly { outer, holes } if tri_covers(outer, holes, center))
    });
    assert!(park, "the leisure=park inside the hole must render");
}

/// A closed-ring road WITHOUT any area:highway relation: assign_surfaces
/// caches the extruded surface, and the hole now flows into every consumer
/// that reads `Road::surface_holes` (lane divider curves, marking-quad
/// clipping, stop-line placement) and into the emitted RoadSurface (the drive
/// mode's drivable surface). Before hole support the surface was a filled
/// disk: markings could be placed inside the roundabout interior and the
/// drive mode treated the interior as drivable.
#[test]
fn closed_ring_road_without_area_extrudes_band_with_hole() {
    let mut s = Scene::new();
    let ring = s.rect(10, 0.0, 0.0, 40.0, 30.0);
    s.way(
        100,
        &ring,
        &[
            ("highway", "secondary"),
            ("junction", "circular"),
            ("oneway", "yes"),
            ("lanes", "2"),
            ("width", "6"),
        ],
    );
    // a signal node on the ring exercises the hole-aware stop-line placement
    s.node_tag(11, &[("highway", "traffic_signals")]);

    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    let center = local(key, wpos(20.0, 15.0)); // interior center

    // exactly one surface piece, a band with the inner ring as its hole
    let surfaces: Vec<_> = tile
        .shapes
        .iter()
        .filter(|s| s.layer == Layer::RoadSurface && s.meta.osm_id == 100)
        .collect();
    assert_eq!(surfaces.len(), 1, "expected one surface piece: {surfaces:?}");
    match &surfaces[0].kind {
        ShapeKind::Poly { outer, holes } => {
            assert_eq!(holes.len(), 1, "closed-ring surface must carry its inner hole");
            assert!(!tri_covers(outer, holes, center), "surface must not cover the interior");
        }
        _ => panic!("road surface must be a polygon"),
    }

    // the drive mode's drivable surface carries the hole too (band, not disk)
    assert_eq!(tile.road_surfaces.len(), 1);
    assert_eq!(
        tile.road_surfaces[0].holes.len(),
        1,
        "drive surface must carry the inner hole"
    );

    // markings are generated (lanes, divider, stop line) but stay in the band:
    // the interior extends ~12 m from the center to the band's inner edge
    assert!(tile.stats.dividers >= 1, "lane divider expected: {:?}", tile.stats);
    assert!(tile.stats.stop_lines >= 1, "stop line expected: {:?}", tile.stats);
    for s in &tile.shapes {
        if let ShapeKind::Quads { quads } = &s.kind {
            for q in quads {
                let d = (quad_center(q) - center).norm();
                assert!(
                    d > 8.0,
                    "marking quad of layer {:?} at {:?} sits in the interior (d={d:.1})",
                    s.layer,
                    quad_center(q)
                );
            }
        }
    }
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

/// `natural=water` and `amenity=fountain` areas render as water ground
/// polygons with the water ripple pattern, and are classified as NOT
/// drivable (`GroundSurface::Water` — the drive index skips water patches,
/// so water is a barrier like unmapped ground).
#[test]
fn water_areas_render_with_water_pattern() {
    let mut s = Scene::new();
    let w = s.rect(20, 0.0, 0.0, 10.0, 8.0);
    s.way(100, &w, &[("natural", "water")]);
    let f = s.rect(40, 30.0, 0.0, 35.0, 5.0);
    s.way(101, &f, &[("amenity", "fountain")]);
    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    // natural=water renders on the Water layer (after all ground polygons),
    // amenity=fountain on the Fountain layer (above ground and road
    // surfaces, building-like LOD)
    for (i, layer, what) in [
        (0usize, Layer::Water, "natural=water"),
        (1usize, Layer::Fountain, "amenity=fountain"),
    ] {
        let corner = corner_of(&data, key, &data.ways[i]);
        let poly = poly_with_corner(&tile, layer, corner, 4)
            .unwrap_or_else(|| panic!("{what} ground polygon missing on {layer:?}"));
        assert_eq!(
            poly.style.pattern,
            Some(Pattern::Water),
            "{what} pattern: {:?}",
            poly.style
        );
        assert_eq!(poly.style.color, layers::colors::WATER.color, "{what} color");
        assert_eq!(
            poly.ground_surface,
            GroundSurface::Water,
            "{what} must be classified as not drivable"
        );
    }
    assert_eq!(tile.stats.water, 2, "water stat counts both areas");
    assert_eq!(tile.stats.natural, 0, "water is not counted as natural scrub");
}

/// A way tagged BOTH `amenity=fountain` and `natural=water` renders on the
/// Fountain layer: poly_kind classifies both tags as PolyKind::Natural (it
/// cannot distinguish them), and emit_ground's tag check lets
/// amenity=fountain win. The Fountain layer sits above road surfaces, so
/// the fountain stays visible on the plaza paving / park grass it stands
/// on — as plain water (Water layer, below road surfaces) it would
/// disappear under pedestrian paving.
#[test]
fn fountain_with_natural_water_renders_on_fountain_layer() {
    let mut s = Scene::new();
    let f = s.rect(40, 30.0, 0.0, 35.0, 5.0);
    s.way(101, &f, &[("amenity", "fountain"), ("natural", "water")]);
    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    let corner = corner_of(&data, key, &data.ways[0]);
    let poly = poly_with_corner(&tile, Layer::Fountain, corner, 4)
        .expect("doubly-tagged fountain missing on the Fountain layer");
    assert_eq!(poly.style.pattern, Some(Pattern::Water), "pattern: {:?}", poly.style);
    assert_eq!(poly.ground_surface, GroundSurface::Water, "still a water barrier");
    assert!(
        poly_with_corner(&tile, Layer::Water, corner, 4).is_none(),
        "must not also render on the Water layer"
    );
}

/// Water LOD: `water=river|canal|lake` areas render like landuse (no
/// per-shape min zoom — the Water layer threshold, zoom 10, governs);
/// other natural=water (untagged, ponds) renders like the small
/// `area:highway` areas — from zoom 15 on. `amenity=fountain` renders on
/// the Fountain layer with building-like LOD — from zoom 14 on — and after
/// landuse in the draw order. Water areas draw after the ground polygons
/// (landuse, leisure) they lie in.
#[test]
fn water_lod_river_like_landuse_rest_like_area_highway() {
    let mut s = Scene::new();
    let untagged = s.rect(20, 0.0, 0.0, 10.0, 8.0);
    s.way(100, &untagged, &[("natural", "water")]);
    let river = s.rect(40, 20.0, 0.0, 30.0, 8.0);
    s.way(101, &river, &[("natural", "water"), ("water", "river")]);
    let pond = s.rect(60, 40.0, 0.0, 50.0, 8.0);
    s.way(102, &pond, &[("natural", "water"), ("water", "pond")]);
    let fountain = s.rect(80, 60.0, 0.0, 65.0, 5.0);
    s.way(103, &fountain, &[("amenity", "fountain")]);
    // a landuse polygon the fountain stands on (draw order check below)
    let grass = s.rect(100, 55.0, -5.0, 70.0, 10.0);
    s.way(104, &grass, &[("landuse", "grass")]);
    // a leisure park containing the pond (draw order check below)
    let park = s.rect(105, 35.0, -5.0, 55.0, 12.0);
    s.way(105, &park, &[("leisure", "park")]);
    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);
    let min_zoom_of = |i: usize| -> f64 {
        let corner = corner_of(&data, key, &data.ways[i]);
        poly_with_corner(&tile, Layer::Water, corner, 4)
            .unwrap_or_else(|| panic!("water polygon {} missing", i))
            .min_zoom
    };
    // untagged water and ponds: like small area:highway areas
    assert_eq!(min_zoom_of(0), 15.0, "untagged water");
    assert_eq!(min_zoom_of(2), 15.0, "water=pond");
    // river water: like landuse — no per-shape min zoom
    assert_eq!(min_zoom_of(1), 0.0, "water=river");
    // visible_at_zoom combines the layer threshold with the per-shape min
    // zoom: river water shows from zoom 10 (water layer), small water only
    // from zoom 15
    let shape_at = |i: usize| -> &Shape {
        let corner = corner_of(&data, key, &data.ways[i]);
        poly_with_corner(&tile, Layer::Water, corner, 4).expect("water polygon")
    };
    assert!(shape_at(1).visible_at_zoom(10.0), "river like landuse from z10");
    assert!(!shape_at(1).visible_at_zoom(9.9), "water layer hidden below z10");
    assert!(!shape_at(0).visible_at_zoom(14.9), "untagged water hidden below z15");
    assert!(shape_at(0).visible_at_zoom(15.0), "untagged water from z15");
    assert!(!shape_at(2).visible_at_zoom(14.9), "pond hidden below z15");

    // fountain: on the Fountain layer with building-like LOD (from zoom 14),
    // no per-shape min zoom — the layer threshold governs
    let fcorner = corner_of(&data, key, &data.ways[3]);
    let fountain_shape = poly_with_corner(&tile, Layer::Fountain, fcorner, 4)
        .expect("fountain polygon on the Fountain layer");
    assert_eq!(fountain_shape.layer, Layer::Fountain);
    assert_eq!(fountain_shape.min_zoom, 0.0, "layer threshold governs");
    assert!(!fountain_shape.visible_at_zoom(13.9), "fountain hidden below z14");
    assert!(fountain_shape.visible_at_zoom(14.0), "fountain from z14 (like buildings)");

    // draw order: the fountain renders after the landuse polygon it stands
    // on (higher sort key = drawn later = on top)
    let gcorner = corner_of(&data, key, &data.ways[4]);
    let grass_shape = poly_with_corner(&tile, Layer::Landuse, gcorner, 4).expect("grass polygon");
    assert!(
        fountain_shape.sort_key() > grass_shape.sort_key(),
        "fountain {:?} must draw after landuse {:?}",
        fountain_shape.sort_key(),
        grass_shape.sort_key()
    );

    // draw order: water areas render after the ground polygons they lie in
    // — the pond after the landuse grass and after the leisure park that
    // contains it (a park polygon used to cover water on the Landuse layer)
    let pond_shape = shape_at(2);
    assert!(
        pond_shape.sort_key() > grass_shape.sort_key(),
        "water {:?} must draw after landuse {:?}",
        pond_shape.sort_key(),
        grass_shape.sort_key()
    );
    let pcorner = corner_of(&data, key, &data.ways[5]);
    let park_shape = poly_with_corner(&tile, Layer::Leisure, pcorner, 4).expect("park polygon");
    assert!(
        pond_shape.sort_key() > park_shape.sort_key(),
        "water {:?} must draw after leisure ground {:?}",
        pond_shape.sort_key(),
        park_shape.sort_key()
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
        &[("highway", "tertiary"), ("width", "16.0"), ("turn:lanes:forward", "slight_left|slight_left|through;right")],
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
        &[("highway", "tertiary"), ("oneway", "yes"), ("lanes", "2"), ("width", "8.0"), ("turn:lanes", "left;right")],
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

// ---------- building:part outline matching ----------

/// Reported bug (way/109329987 and way/118432715 vanishing in drive mode):
/// the outline/part matching marked an outline when ANY node of ANY
/// building:part fell inside it, so a part of a NEIGHBORING building that
/// merely overlaps an outline — or ground-level parts below an elevated
/// outline — flagged it. Flagged outlines are not extruded in iso/drive mode
/// ("parts replace them"), so the building vanished while the parts that
/// supposedly replaced it belong to other buildings. Now an outline is
/// marked only when it FULLY contains the part (all part nodes inside,
/// boundary inclusive); the any-node rule remains only as a fallback when no
/// candidate fully contains the part (a part sticking out of its true
/// outline still marks it).
#[test]
fn building_part_partial_overlap_does_not_mark_foreign_outlines() {
    let mut s = Scene::new();
    // two overlapping ground outlines; the part belongs to B and only clips
    // A's corner (the way/109329987 case)
    let a = s.rect(10, 0.0, 0.0, 20.0, 20.0);
    s.way(100, &a, &[("building", "yes")]);
    let b = s.rect(20, 10.0, 0.0, 30.0, 20.0);
    s.way(101, &b, &[("building", "yes")]);
    let p = s.rect(30, 15.0, 5.0, 25.0, 15.0);
    s.way(102, &p, &[("building:part", "yes")]);
    // an elevated outline (layer 1, min_level 1) whose footprint only
    // partially overlaps a ground building's part (the way/118432715 case)
    let c = s.rect(40, 40.0, 0.0, 60.0, 20.0);
    s.way(103, &c, &[("building", "yes"), ("layer", "1"), ("building:min_level", "1")]);
    let d = s.rect(50, 55.0, 5.0, 75.0, 15.0);
    s.way(104, &d, &[("building", "yes")]);
    let q = s.rect(60, 58.0, 7.0, 70.0, 13.0);
    s.way(105, &q, &[("building:part", "yes")]);

    let (data, index) = s.build();
    // index level: only the true full containers are flagged
    assert!(
        index.outlines_with_parts.contains(&101),
        "B fully contains its part: {:?}",
        index.outlines_with_parts
    );
    assert!(
        index.outlines_with_parts.contains(&104),
        "D fully contains its part: {:?}",
        index.outlines_with_parts
    );
    assert!(
        !index.outlines_with_parts.contains(&100),
        "A is only partially overlapped by B's part: {:?}",
        index.outlines_with_parts
    );
    assert!(
        !index.outlines_with_parts.contains(&103),
        "elevated C is only partially overlapped by D's part: {:?}",
        index.outlines_with_parts
    );

    // shape level: the flags the iso/drive mode consumes
    let tile = process_scene(&data, &index);
    let has_parts = |wid: i64| {
        tile.shapes
            .iter()
            .find(|s| s.layer == Layer::Building && s.meta.osm_id == wid)
            .unwrap_or_else(|| panic!("building shape for way {wid}"))
            .building_has_parts
    };
    assert!(!has_parts(100), "A must be extruded in drive mode");
    assert!(has_parts(101), "B is replaced by its part");
    assert!(!has_parts(103), "elevated C must be extruded in drive mode");
    assert!(has_parts(104), "D is replaced by its part");
    // both parts are emitted as part records (they replace their outlines)
    assert_eq!(
        tile.building_parts.len(),
        2,
        "both building:part ways emit part records"
    );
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
    let ll = data.nodes.get(3).unwrap();
    assert!((ll.lat - 52.4701).abs() < 1e-6 && (ll.lon - 13.3501).abs() < 1e-6, "node coords round-trip");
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

/// The explore overlay's data path: object polygons carry their source
/// object's display metadata (labels, type, OSM ID, maxspeed, junction flag)
/// on the emitted shapes, so the highlight baseline can describe every
/// object that can be highlighted — named or not.
#[test]
fn shapes_carry_source_object_metadata() {
    let mut s = Scene::new();
    // a named road with a ref and a maxspeed
    s.n(1, -40.0, 0.0).n(2, 0.0, 0.0).n(3, 40.0, 0.0);
    s.way(
        100,
        &[1, 2, 3],
        &[
            ("highway", "residential"),
            ("name", "Hauptstrasse"),
            ("ref", "B 96"),
            ("maxspeed", "50"),
            ("width", "7.0"),
        ],
    );
    // an unnamed building
    let bld = s.rect(10, 10.0, 10.0, 20.0, 18.0);
    s.way(101, &bld, &[("building", "yes")]);
    // a junction area (area:highway + junction tag)
    let j = s.rect(20, -10.0, -30.0, 10.0, -10.0);
    s.way(
        102,
        &j,
        &[
            ("area:highway", "residential"),
            ("junction", "roundabout"),
            ("name", "Kreisverkehr"),
        ],
    );

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);

    // the road surface shape carries the way's metadata
    let road = tile
        .shapes
        .iter()
        .find(|s| s.meta.osm_id == 100)
        .expect("road surface shape with the way's OSM ID");
    assert_eq!(
        road.meta.labels,
        // the ref's space is a non-breaking space (labels_of) so the ref
        // never wraps mid-code
        vec!["Hauptstrasse".to_string(), "B\u{a0}96".to_string()]
    );
    assert_eq!(road.meta.type_tag, "highway=residential");
    assert_eq!(road.meta.maxspeed, Some(50.0));
    assert!(!road.meta.junction);

    // the unnamed building still carries its OSM ID and type
    let b = tile
        .shapes
        .iter()
        .find(|s| s.layer == Layer::Building)
        .expect("building shape");
    assert_eq!(b.meta.osm_id, 101);
    assert_eq!(b.meta.type_tag, "building=yes");
    assert!(b.meta.labels.is_empty(), "unnamed building has no labels");

    // the junction area deck carries the junction flag and its labels
    let deck = tile
        .shapes
        .iter()
        .find(|s| s.meta.junction)
        .expect("junction area deck shape");
    assert_eq!(deck.meta.osm_id, 102);
    assert_eq!(deck.meta.labels, vec!["Kreisverkehr".to_string()]);
}

// ---------- negative layers (tunnels) ----------

/// Loader: roads (`highway` / `area:highway`) keep an all-negative `layer`
/// tag (tunnels); non-road objects with a negative layer stay excluded, and
/// a negative `level` still excludes roads.
#[test]
fn load_keeps_negative_layer_roads_only() {
    let mut p = Pbf::new();
    p.node(1, 52.4699, 13.3499, &[])
        .node(2, 52.4699, 13.3501, &[])
        .node(3, 52.4701, 13.3501, &[])
        .node(4, 52.4701, 13.3499, &[])
        .node(5, 52.4700, 13.3500, &[("natural", "tree"), ("layer", "-1")])
        .node(6, 52.4701, 13.3502, &[])
        .node(7, 52.4701, 13.3504, &[]);
    p.way(100, &[1, 2], &[("highway", "residential"), ("tunnel", "yes"), ("layer", "-1")]);
    p.way(101, &[1, 2, 3, 4, 1], &[("area:highway", "footway"), ("layer", "-1")]);
    p.way(102, &[1, 2, 3, 4, 1], &[("building", "yes"), ("layer", "-1")]);
    p.way(103, &[1, 2], &[("railway", "rail"), ("layer", "-1")]);
    p.way(104, &[1, 2], &[("highway", "residential"), ("level", "-1")]);
    p.way(105, &[6, 7], &[]); // untagged member of the kept road relation
    p.way(106, &[6, 7], &[]); // untagged member of the dropped building relation
    p.rel(
        200,
        &[(105, "outer")],
        &[("type", "multipolygon"), ("area:highway", "residential"), ("layer", "-1")],
    );
    p.rel(
        201,
        &[(106, "outer")],
        &[("type", "multipolygon"), ("building", "yes"), ("layer", "-1")],
    );

    let data = load_pbf(&p);
    let ids: Vec<i64> = data.ways.iter().map(|w| w.id).collect();
    for kept in [100, 101, 105] {
        assert!(ids.contains(&kept), "way {kept} must be kept: {ids:?}");
    }
    for dropped in [102, 103, 104, 106] {
        assert!(!ids.contains(&dropped), "way {dropped} must be dropped: {ids:?}");
    }
    // the tunnel keeps its layer tag
    let tunnel = data.ways.iter().find(|w| w.id == 100).unwrap();
    assert_eq!(tunnel.tags.get("layer").map(|s| s.as_str()), Some("-1"));
    // only the road relation is kept
    assert_eq!(data.rels.len(), 1);
    assert_eq!(data.rels[0].id, 200);
    // the negative-layer tree node is not a kept point feature
    assert!(!data.node_tags.contains_key(&5));
}

/// A negative-layer road (tunnel) is emitted in full at its (lowest) z_off —
/// drawn under higher-layer cover, not clipped away — and a building over it
/// stays OPAQUE: the mode-independent building transparency applies only to
/// non-negative-layer road surfaces. Control: a building over a layer-0 road
/// still renders transparent.
#[test]
fn tunnel_emitted_in_full_buildings_always_opaque() {
    let mut s = Scene::new();
    // layer-0 road
    s.n(1, 0.0, 0.0);
    s.n(2, 30.0, 0.0);
    s.way(100, &[1, 2], &[("highway", "residential"), ("name", "Above")]);
    // tunnel (layer -1) running under building B1
    s.n(3, 40.0, 0.0);
    s.n(4, 80.0, 0.0);
    s.way(
        101,
        &[3, 4],
        &[("highway", "residential"), ("tunnel", "yes"), ("layer", "-1"), ("name", "Under")],
    );
    // B1 over the tunnel only
    let b1 = s.rect(10, 50.0, -8.0, 70.0, 8.0);
    s.way(102, &b1, &[("building", "yes")]);
    // B2 over the layer-0 road only (control)
    let b2 = s.rect(20, 10.0, -8.0, 25.0, 8.0);
    s.way(103, &b2, &[("building", "yes")]);
    let (data, index) = s.build();
    let key = scene_key();
    let tile = process_scene(&data, &index);

    // both surfaces exist for the drive index, at their own layers
    let tunnel_rs = tile
        .road_surfaces
        .iter()
        .find(|rs| rs.layer == -1.0)
        .expect("tunnel road surface");
    assert!(
        tile.road_surfaces.iter().any(|rs| rs.layer == 0.0),
        "layer-0 road surface missing"
    );
    // the tunnel surface is emitted in full: it still covers the ground under B1
    let under_b1 = local(key, wpos(60.0, 0.0));
    assert!(
        point_in_poly(under_b1, &tunnel_rs.ring, &tunnel_rs.holes),
        "tunnel surface must be drawn in full under the building"
    );

    // the tunnel shape renders at its lowest z_off, before (under) the building
    let tunnel_shape = tile
        .shapes
        .iter()
        .find(|s| s.layer == Layer::RoadSurface && s.z_off == -1000.0)
        .expect("tunnel shape at z_off -1000");
    let building_at = |p: V| {
        tile.shapes.iter().find(|s| {
            s.layer == Layer::Building
                && match &s.kind {
                    ShapeKind::Poly { outer, holes } => point_in_poly(p, outer, holes),
                    _ => false,
                }
        })
    };
    let b1_shape = building_at(under_b1).expect("building shape over the tunnel");
    assert!(
        tunnel_shape.sort_key() < b1_shape.sort_key(),
        "painter's order: the opaque building covers the tunnel in browse mode"
    );

    // B1 stays opaque — buildings are always opaque (the over-road
    // transparency feature was removed)
    assert_eq!(b1_shape.style.alpha, 1.0, "building over a tunnel must stay opaque");
    assert_eq!(b1_shape.style.color, layers::colors::BUILDING.color);

    // B2 over the layer-0 road is also opaque — no more transparency
    let over_road = local(key, wpos(15.0, 0.0));
    let b2_shape = building_at(over_road).expect("building shape over the layer-0 road");
    assert_eq!(
        b2_shape.style.alpha, 1.0,
        "building over a road is opaque (transparency feature removed)"
    );
    assert_eq!(b2_shape.style.color, layers::colors::BUILDING.color);
}

/// At a tunnel portal (layer-0 road and tunnel way sharing a node) both
/// surfaces are emitted at their own layers with the shared portal node in
/// their src_nodes — the precondition for explore/iso-drive mode to follow the
/// road into the negative layer like onto a bridge.
#[test]
fn tunnel_portal_surfaces_share_portal_node() {
    let mut s = Scene::new();
    s.n(1, 0.0, 0.0);
    s.n(2, 30.0, 0.0);
    s.n(3, 50.0, 0.0);
    s.n(4, 70.0, 0.0);
    s.n(5, 90.0, 0.0);
    s.way(100, &[1, 2, 3], &[("highway", "residential"), ("name", "Teststrasse")]);
    s.way(
        101,
        &[3, 4, 5],
        &[("highway", "residential"), ("tunnel", "yes"), ("layer", "-1"), ("name", "Teststrasse")],
    );
    let (data, index) = s.build();
    let tile = process_scene(&data, &index);

    let above = tile
        .road_surfaces
        .iter()
        .find(|rs| rs.layer == 0.0)
        .expect("layer-0 road surface");
    let below = tile
        .road_surfaces
        .iter()
        .find(|rs| rs.layer == -1.0)
        .expect("tunnel road surface");
    // the shared portal node connects the two surfaces (iso drive mode's
    // connected_layer_surface / explore mode's connected_layer_occluder)
    assert!(above.src_nodes.contains(&3), "layer-0 surface carries the portal node");
    assert!(below.src_nodes.contains(&3), "tunnel surface carries the portal node");
    // the tunnel renders at its own (lowest) z_off, under the layer-0 road
    let tunnel_shape = tile
        .shapes
        .iter()
        .find(|s| s.layer == Layer::RoadSurface && s.z_off == -1000.0)
        .expect("tunnel shape at z_off -1000");
    let road_shape = tile
        .shapes
        .iter()
        .find(|s| s.layer == Layer::RoadSurface && s.z_off == 0.0)
        .expect("layer-0 road shape");
    assert!(tunnel_shape.sort_key() < road_shape.sort_key());
}

/// A layer-0 road passing under a same-layer building — e.g. a
/// `tunnel=building_passage` WITHOUT a `layer` tag (correct mapping: the OSM
/// wiki does not imply layer=-1 for building_passage) — must be hidden by the
/// building COMPLETELY: the road surface, its per-lane strips and any
/// markings all draw below the building. Reported bug: way/130650325 — the
/// passage way/1273182883's lane strips (Layer::Lane, road-colored repaints
/// of the road surface) sorted above the building and painted a road-colored
/// strip over it; way/932643869 showed the same. (way/818070409 escaped only
/// because its area:highway linkage skips lane-strip emission entirely.)
#[test]
fn building_covers_same_layer_road_and_its_lane_strips() {
    let mut s = Scene::new();
    // layer-0 service road crossing under the building; no corresponding
    // area:highway, so it gets a cached surface + center line and lane strips
    s.n(1, -20.0, 0.0);
    s.n(2, 0.0, 0.0);
    s.n(3, 20.0, 0.0);
    s.way(
        100,
        &[1, 2, 3],
        &[
            ("highway", "service"),
            ("service", "driveway"),
            ("tunnel", "building_passage"),
        ],
    );
    // building over the middle of the road, same OSM layer (no layer tag)
    let b = s.rect(10, -8.0, -8.0, 8.0, 8.0);
    s.way(101, &b, &[("building", "yes")]);
    let (data, index) = s.build();
    let tile = process_scene(&data, &index);

    let building = tile
        .shapes
        .iter()
        .find(|s| s.layer == Layer::Building && s.meta.osm_id == 101)
        .expect("building shape");
    let road_nodes: std::collections::HashSet<i64> = [1, 2, 3].into_iter().collect();
    let is_road_shape = |s: &&Shape| {
        s.z_off == building.z_off && s.src_nodes.iter().any(|n| road_nodes.contains(n))
    };
    // precondition: the road got lane strips (the bug vehicle) — a road with
    // a corresponding area would skip them and mask the bug
    assert!(
        tile.shapes.iter().any(|s| s.layer == Layer::Lane && is_road_shape(&s)),
        "precondition: lane strips emitted for the road"
    );
    // every shape of the road (surface + lane strips + any markings) must
    // draw BELOW the building at the same z_off
    let road_shapes: Vec<&Shape> = tile.shapes.iter().filter(is_road_shape).collect();
    assert!(
        road_shapes.len() >= 2,
        "road surface + lane strips expected, got {}",
        road_shapes.len()
    );
    for s in &road_shapes {
        assert!(
            s.sort_key() < building.sort_key(),
            "road shape on {:?} must draw below the building: {:?} vs {:?}",
            s.layer,
            s.sort_key(),
            building.sort_key()
        );
    }
}

// ---------- ground polygon draw order ----------

/// Ground polygons on the Landuse layer (landuse, natural, parking, places)
/// are emitted BIG FIRST so smaller, more specific polygons draw on top of
/// the larger ones containing them. Both containment directions occur in
/// real data (squares containing grass, landuse containing squares), so the
/// order is by area, the same principle emit_areas uses for area:highway
/// polygons. (The original report — landuse=grass way/552484177 overpainted
/// by place=square way/574290095 — is additionally fixed by ignoring
/// unsurfaced place=square polygons entirely, see the test below.)
#[test]
fn ground_polys_draw_small_on_top_of_big() {
    let mut s = Scene::new();
    // big place=square (80x80 m, explicit surface) containing a small
    // landuse=grass (20x20 m)
    let square = s.rect(1, -80.0, -80.0, 0.0, 0.0);
    s.way(100, &square, &[("place", "square"), ("surface", "paving_stones"), ("name", "Platz")]);
    let grass = s.rect(10, -60.0, -60.0, -40.0, -40.0);
    s.way(101, &grass, &[("landuse", "grass")]);
    // reverse direction: big landuse=forest (80x80 m) containing a small
    // place=square (20x20 m, explicit surface)
    let forest = s.rect(20, 100.0, -80.0, 180.0, 0.0);
    s.way(102, &forest, &[("landuse", "forest")]);
    let small_square = s.rect(30, 120.0, -60.0, 140.0, -40.0);
    s.way(103, &small_square, &[("place", "square"), ("surface", "sett")]);
    let (data, index) = s.build();
    let tile = process_scene(&data, &index);

    // draw order = position in tile.shapes (stable-sorted by sort_key; all
    // four polys share (z_off 0, Layer::Landuse), so emission order decides)
    let pos_of = |id: i64| {
        tile.shapes
            .iter()
            .position(|sh| sh.meta.osm_id == id)
            .unwrap_or_else(|| panic!("shape for way/{id} missing"))
    };
    let key_of = |id: i64| tile.shapes[pos_of(id)].sort_key();
    assert_eq!(key_of(100), key_of(101), "same draw-order key expected");
    assert_eq!(key_of(102), key_of(103), "same draw-order key expected");
    // grass (400 m2) inside the square (6400 m2): grass drawn later = on top
    assert!(
        pos_of(101) > pos_of(100),
        "grass inside a place=square must draw on top of the square"
    );
    // small square (400 m2) inside the forest (6400 m2): square on top
    assert!(
        pos_of(103) > pos_of(102),
        "place=square inside a landuse must draw on top of the landuse"
    );
}

/// `place=square` WITHOUT an explicit `surface` tag is ignored entirely: not
/// kept at load (unless another renderable tag keeps the way), never
/// collected into a polygon, never rendered, never a drive-mode ground
/// patch. Reported bug: the unsurfaced place=square "Innsbrucker Platz"
/// (way/574290095) rendered as paved ground and overpainted the
/// landuse=grass way/552484177 inside it.
#[test]
fn unsurfaced_place_square_is_ignored() {
    // loader level (synthetic pbf): an unsurfaced square alone is dropped,
    // a surfaced one is kept, and an unsurfaced square carrying another
    // renderable tag is kept via that tag
    let mut p = Pbf::new();
    p.node(1, 52.4699, 13.3499, &[])
        .node(2, 52.4699, 13.3501, &[])
        .node(3, 52.4701, 13.3501, &[])
        .node(4, 52.4701, 13.3499, &[]);
    p.way(100, &[1, 2, 3, 4, 1], &[("place", "square"), ("name", "Unsurfaced")]);
    p.way(101, &[1, 2, 3, 4, 1], &[("place", "square"), ("surface", "paving_stones")]);
    p.way(102, &[1, 2, 3, 4, 1], &[("place", "square"), ("landuse", "grass")]);
    p.rel(
        200,
        &[(100, "outer")],
        &[("type", "multipolygon"), ("place", "square")],
    );
    let data = load_pbf(&p);
    let ids: Vec<i64> = data.ways.iter().map(|w| w.id).collect();
    assert!(!ids.contains(&100), "unsurfaced place=square way must be dropped: {ids:?}");
    assert!(ids.contains(&101), "surfaced place=square way must be kept: {ids:?}");
    assert!(
        ids.contains(&102),
        "unsurfaced square with landuse is kept via the landuse tag: {ids:?}"
    );
    // the unsurfaced square relation is dropped too (its member way 100 is
    // not force-kept by it)
    assert!(data.rels.iter().all(|r| r.id != 200), "unsurfaced square relation must be dropped");

    // process level: a kept way whose only square classification is
    // unsurfaced emits no polygon (it falls through to its other tags)
    let mut s = Scene::new();
    let ring = s.rect(1, 0.0, 0.0, 40.0, 40.0);
    s.way(100, &ring, &[("place", "square"), ("landuse", "grass")]);
    let ring2 = s.rect(10, 100.0, 0.0, 140.0, 40.0);
    s.way(101, &ring2, &[("place", "square"), ("name", "Ignored")]);
    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    // way/100 renders as its landuse=grass, not as a square
    let shape100 = tile
        .shapes
        .iter()
        .find(|sh| sh.meta.osm_id == 100)
        .expect("way/100 kept via landuse must render");
    assert_eq!(shape100.meta.type_tag, "landuse=grass");
    assert_eq!(shape100.style.color, layers::colors::LANDUSE_GRASS.color);
    // way/101 (Scene stubs bypass the loader) collects no polygon at all
    assert!(
        tile.shapes.iter().all(|sh| sh.meta.osm_id != 101),
        "unsurfaced place=square must emit no shape"
    );
    assert_eq!(tile.stats.places, 0, "no place polygons emitted");
}

// ---------- virtual road groups: continuous lane markings ----------

/// Count LaneDivider shapes whose quads all lie within a given x-range
/// (tile-local). Used to verify dash continuity across group member
/// boundaries.
fn divider_quads_in_x_range(tile: &ProcessedTile, x0: f64, x1: f64) -> usize {
    tile.shapes
        .iter()
        .filter(|s| s.layer == Layer::LaneDivider)
        .flat_map(|s| match &s.kind {
            ShapeKind::Quads { quads } => quads.iter().collect::<Vec<_>>(),
            _ => vec![],
        })
        .filter(|q| {
            let cx = (q[0].x + q[1].x + q[2].x + q[3].x) / 4.0;
            cx >= x0 && cx <= x1
        })
        .count()
}

/// Two connected oneway secondary ways with identical physical appearance
/// (class, lanes, surface, width, oneway, parking) but different name/layer/
/// bridge tags must form a virtual group: lane strips and divider dashes are
/// generated on the combined centerline, so markings are continuous across
/// the way boundary at x=0.
#[test]
fn grouped_roads_continuous_lane_markings() {
    let mut s = Scene::new();
    // Way A: approach (layer 0, no bridge), x=-30..0
    s.n(1, -30.0, 0.0).n(2, 0.0, 0.0);
    s.way(100, &[1, 2], &[
        ("highway", "secondary"),
        ("oneway", "yes"),
        ("lanes", "4"),
        ("surface", "asphalt"),
        ("name", "Saarstraße"),
        ("parking:both", "no"),
        ("turn:lanes", "none|through|through|none"),
    ]);
    // Way B: bridge (layer 1, bridge=yes), x=0..30 — same physical appearance
    s.n(3, 30.0, 0.0);
    s.way(101, &[2, 3], &[
        ("highway", "secondary"),
        ("oneway", "yes"),
        ("lanes", "4"),
        ("surface", "asphalt"),
        ("name", "Friedenauer Brücke"),
        ("bridge", "yes"),
        ("layer", "1"),
        ("parking:left", "separate"),
        ("parking:right", "no"),
        ("turn:lanes", "none|through|through|none"),
    ]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);

    // Both ways must produce lane strips and dividers.
    assert!(tile.stats.lanes > 0, "grouped roads must emit lane strips: {:?}", tile.stats);
    assert!(tile.stats.dividers > 0, "grouped roads must emit dividers: {:?}", tile.stats);

    // Divider dashes must exist on BOTH sides of the boundary at x=0.
    // Tile-local: scene origin is at some offset; the boundary node 2 is at
    // ground x=0. Convert to tile-local.
    let key = scene_key();
    let boundary = local(key, wpos(0.0, 0.0));
    let left_count = divider_quads_in_x_range(&tile, boundary.x - 25.0, boundary.x - 1.0);
    let right_count = divider_quads_in_x_range(&tile, boundary.x + 1.0, boundary.x + 25.0);
    assert!(left_count > 0, "no divider dashes left of boundary (x<0): left={left_count}");
    assert!(right_count > 0, "no divider dashes right of boundary (x>0): right={right_count}");
}

/// Turn arrows are generated per-member from each member's own turn:lanes
/// tags. A member without turn:lanes gets no arrows; a member with
/// turn:lanes gets arrows. Both still group (turn:lanes is not in the key).
#[test]
fn grouped_roads_per_member_turn_arrows() {
    let mut s = Scene::new();
    // Way A: no turn:lanes tag — must get NO arrows
    s.n(1, -30.0, 0.0).n(2, 0.0, 0.0);
    s.way(100, &[1, 2], &[
        ("highway", "secondary"),
        ("oneway", "yes"),
        ("lanes", "4"),
        ("surface", "asphalt"),
        ("parking:both", "no"),
    ]);
    // Way B: has turn:lanes — must get arrows
    s.n(3, 30.0, 0.0);
    s.way(101, &[2, 3], &[
        ("highway", "secondary"),
        ("oneway", "yes"),
        ("lanes", "4"),
        ("surface", "asphalt"),
        ("parking:both", "no"),
        ("turn:lanes", "none|through|through|none"),
    ]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);

    // Arrows must exist (from way B).
    assert!(tile.stats.arrows > 0, "way B has turn:lanes — arrows expected: {:?}", tile.stats);

    // Arrows must only appear on way B's side (x>0), not on way A's side.
    let key = scene_key();
    let boundary = local(key, wpos(0.0, 0.0));
    let mut arrows_left = 0;
    let mut arrows_right = 0;
    for shape in &tile.shapes {
        if shape.layer != Layer::LaneDivider {
            continue;
        }
        if let ShapeKind::Quads { quads } = &shape.kind {
            // Arrow shapes have few quads (2-6 per arrow glyph); divider
            // dashes have many. Filter to arrow-sized shapes.
            if quads.len() > 6 {
                continue;
            }
            for q in quads {
                let cx = (q[0].x + q[1].x + q[2].x + q[3].x) / 4.0;
                if cx < boundary.x - 1.0 {
                    arrows_left += 1;
                } else if cx > boundary.x + 1.0 {
                    arrows_right += 1;
                }
            }
        }
    }
    assert_eq!(arrows_left, 0,
        "way A has no turn:lanes — no arrows left of boundary, got {arrows_left}");
    assert!(arrows_right > 0,
        "way B has turn:lanes — arrows expected right of boundary");
}

/// A group member linked to a junction area must not emit dividers or
/// arrows inside the junction polygon. Lane strips may still render (they
/// represent the road surface, not markings).
#[test]
fn grouped_roads_junction_area_no_dividers_arrows() {
    let mut s = Scene::new();
    // Way A: x=-30..0, way B: x=0..30 — same physical appearance, grouped.
    s.n(1, -30.0, 0.0).n(2, 0.0, 0.0).n(3, 30.0, 0.0);
    s.way(100, &[1, 2], &[
        ("highway", "secondary"),
        ("oneway", "yes"),
        ("lanes", "4"),
        ("surface", "asphalt"),
        ("turn:lanes", "none|through|through|none"),
    ]);
    s.way(101, &[2, 3], &[
        ("highway", "secondary"),
        ("oneway", "yes"),
        ("lanes", "4"),
        ("surface", "asphalt"),
        ("turn:lanes", "none|through|through|none"),
    ]);
    // Junction area overlapping x=-5..5 (straddles the boundary at x=0).
    // Same class (secondary) so the ways correspond to it.
    let junction_ring = s.rect(50, -5.0, -8.0, 5.0, 8.0);
    s.way(102, &junction_ring, &[
        ("area:highway", "secondary"),
        ("junction", "yes"),
    ]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);

    // No divider dashes or arrows inside the junction x-range.
    let key = scene_key();
    let jx0 = local(key, wpos(-5.0, 0.0)).x;
    let jx1 = local(key, wpos(5.0, 0.0)).x;
    let inside = divider_quads_in_x_range(&tile, jx0 + 0.5, jx1 - 0.5);
    assert_eq!(inside, 0,
        "no divider/arrow quads inside junction area x=[{jx0:.1},{jx1:.1}], got {inside}");
}

/// A group whose combined centerline passes through a junction area must
/// split into separate groups on either side. Markings on each side are
/// generated independently (dash phase resets at the junction).
#[test]
fn grouped_roads_split_at_junction_boundary() {
    let mut s = Scene::new();
    // Three connected ways: A(-30..-10), B(-10..10), C(10..30).
    // Junction area covers x=-5..5 (inside way B).
    s.n(1, -30.0, 0.0).n(2, -10.0, 0.0).n(3, 10.0, 0.0).n(4, 30.0, 0.0);
    let road_tags = &[
        ("highway", "secondary"),
        ("oneway", "yes"),
        ("lanes", "4"),
        ("surface", "asphalt"),
        ("turn:lanes", "none|through|through|none"),
    ];
    s.way(100, &[1, 2], road_tags);
    s.way(101, &[2, 3], road_tags);
    s.way(102, &[3, 4], road_tags);
    // Junction area overlapping the middle of way B.
    let junction_ring = s.rect(50, -5.0, -8.0, 5.0, 8.0);
    s.way(103, &junction_ring, &[
        ("area:highway", "secondary"),
        ("junction", "yes"),
    ]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);

    // The junction splits the group. Way A and way C are on opposite sides.
    // Each side should still emit markings (they may form separate groups
    // or render through the single-road path).
    assert!(tile.stats.lanes > 0, "lanes expected on both sides: {:?}", tile.stats);

    // No divider quads inside the junction x-range.
    let key = scene_key();
    let jx0 = local(key, wpos(-5.0, 0.0)).x;
    let jx1 = local(key, wpos(5.0, 0.0)).x;
    let inside = divider_quads_in_x_range(&tile, jx0 + 0.5, jx1 - 0.5);
    assert_eq!(inside, 0,
        "no divider quads inside junction split zone, got {inside}");
}

// ---------- junction deck lane-marking classification ----------

/// World-space ring of a way's nodes (for point-in-polygon tests against
/// world-space quad centers from `layer_quads_world`).
fn way_ring_world(data: &maps::osm::model::OsmData, way_id: i64) -> Vec<V> {
    let w = data.ways.iter().find(|w| w.id == way_id).expect("way in scene");
    w.nodes.iter().map(|&n| wpt(data, n)).collect()
}

/// Centers of all LaneDivider quads inside the given world ring.
fn divider_centers_in(tile: &ProcessedTile, ring: &[V]) -> Vec<V> {
    layer_quads_world(tile, Layer::LaneDivider)
        .iter()
        .map(quad_center)
        .filter(|&c| point_in_poly(c, ring, &[]))
        .collect()
}

/// Reported bug: way/1116377486 — a junction area where two opposite-direction
/// oneway `dual_carriageway=yes` highways of the same class are connected
/// within the junction. Lane markings must continue PER DIRECTION through the
/// junction (each carriageway's divider along its own centerline); the
/// connecting link road (`highway=*_link`, a different class) gets none.
#[test]
fn link_junction_markings_continue_per_direction() {
    let mut s = Scene::new();
    // junction deck spanning both carriageways and their connection
    let deck = s.rect(20, -15.0, -9.0, 15.0, 9.0);
    s.way(100, &deck, &[("area:highway", "tertiary")]);
    // direction A: north carriageway, travel west->east
    s.n(1, -40.0, 4.0).n(2, 0.0, 4.0).n(3, 40.0, 4.0);
    let car_tags = &[
        ("highway", "tertiary"),
        ("oneway", "yes"),
        ("dual_carriageway", "yes"),
        ("lanes", "2"),
    ];
    s.way(101, &[1, 2, 3], car_tags);
    // direction B: south carriageway, travel east->west (way drawn east->west)
    s.n(4, 40.0, -4.0).n(5, 0.0, -4.0).n(6, -40.0, -4.0);
    s.way(102, &[4, 5, 6], car_tags);
    // connecting link road between the two directions (different class, so
    // linked but not corresponding to the deck)
    s.way(103, &[5, 2], &[("highway", "tertiary_link"), ("lanes", "2"), ("lane_markings", "no")]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    let ring = way_ring_world(&data, 100);
    let centers = divider_centers_in(&tile, &ring);
    let y_a = wpos(0.0, 4.0).y;
    let y_b = wpos(0.0, -4.0).y;
    assert!(
        centers.iter().any(|c| (c.y - y_a).abs() < 1.5),
        "direction A's divider must continue through the junction: {centers:?}"
    );
    assert!(
        centers.iter().any(|c| (c.y - y_b).abs() < 1.5),
        "direction B's divider must continue through the junction: {centers:?}"
    );
    // no markings along the connecting link road inside the junction
    let (x_link, y_mid) = (wpos(0.0, 0.0).x, wpos(0.0, 0.0).y);
    assert!(
        !centers
            .iter()
            .any(|c| (c.x - x_link).abs() < 1.5 && (c.y - y_mid).abs() < 3.0),
        "the connecting link road must have no markings inside the junction: {centers:?}"
    );
}

/// Link junctions don't break road groups: direction A is mapped as two
/// chained ways (one physical carriageway, identical tags) meeting at a node
/// INSIDE the deck. Their group must render markings straight through the
/// junction with continuous dash phase — no restart at the way boundary.
#[test]
fn link_junction_groups_continue_through_deck() {
    let mut s = Scene::new();
    let deck = s.rect(20, -15.0, -9.0, 15.0, 9.0);
    s.way(100, &deck, &[("area:highway", "tertiary")]);
    // direction A as two chained ways meeting at node 2 inside the deck
    s.n(1, -40.0, 4.0).n(2, 0.0, 4.0).n(3, 40.0, 4.0);
    let car_tags = &[
        ("highway", "tertiary"),
        ("oneway", "yes"),
        ("dual_carriageway", "yes"),
        ("lanes", "2"),
    ];
    s.way(101, &[1, 2], car_tags);
    s.way(102, &[2, 3], car_tags);
    // direction B: single way, travel east->west (no chain partner)
    s.n(4, 40.0, -4.0).n(5, 0.0, -4.0).n(6, -40.0, -4.0);
    s.way(103, &[4, 5, 6], car_tags);
    // connecting link road
    s.way(104, &[5, 2], &[("highway", "tertiary_link"), ("lanes", "2"), ("lane_markings", "no")]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    let ring = way_ring_world(&data, 100);
    let y_a = wpos(0.0, 4.0).y;
    let y_b = wpos(0.0, -4.0).y;
    let x0 = wpos(0.0, 0.0).x;

    // direction A (grouped): markings through the deck ...
    let mut a_x: Vec<f64> = divider_centers_in(&tile, &ring)
        .iter()
        .filter(|c| (c.y - y_a).abs() < 1.5)
        .map(|c| c.x)
        .collect();
    assert!(
        !a_x.is_empty(),
        "grouped direction A must render markings through the link junction"
    );
    // ... with continuous dash phase across the way boundary at x0.
    // Each 3 m dash emits several ~1 m quads, so cluster the quad centers
    // into dashes first (intra-dash spacing ~1 m, dash period 9 m).
    a_x.sort_by(f64::total_cmp);
    a_x.dedup_by(|a, b| (*a - *b).abs() < 0.01); // group emits the deck target per member
    let mut clusters: Vec<(f64, f64)> = Vec::new(); // (first, last) quad center of each dash
    for &x in &a_x {
        match clusters.last_mut() {
            Some((_, last)) if x - *last < 4.0 => *last = x,
            _ => clusters.push((x, x)),
        }
    }
    // dash centers, keeping only dashes well inside the deck (edge dashes
    // are clipped and their centers shifted)
    let dash_centers: Vec<f64> = clusters
        .iter()
        .map(|&(a, b)| (a + b) / 2.0)
        .filter(|&c| (c - x0).abs() < 11.0)
        .collect();
    // De tertiary dash period is 9 m (3 m dash + 6 m gap); a phase restart
    // at the chain node would produce an irregular gap there.
    let mut straddle = None;
    for w in dash_centers.windows(2) {
        if w[0] < x0 && w[1] > x0 {
            straddle = Some(w[1] - w[0]);
        }
    }
    let gap = straddle.expect("dash centers on both sides of the way boundary inside the deck");
    assert!(
        (gap - 9.0).abs() < 1.0,
        "dash phase must continue across the way boundary inside the link junction (period 9 m), got gap {gap}: {dash_centers:?}"
    );

    // direction B (ungrouped) continues through the junction too
    assert!(
        divider_centers_in(&tile, &ring)
            .iter()
            .any(|c| (c.y - y_b).abs() < 1.5),
        "direction B's divider must continue through the junction"
    );
}

/// A junction deck where corresponding highways meet in different directions
/// (here: two crossing bidirectional streets) renders NO lane markings
/// inside — only the special dual-carriageway link junction keeps them.
#[test]
fn junction_deck_renders_no_lane_markings() {
    let mut s = Scene::new();
    let deck = s.rect(20, -12.0, -12.0, 12.0, 12.0);
    s.way(100, &deck, &[("area:highway", "secondary")]);
    // east-west street through the deck
    s.n(1, -40.0, 0.0).n(2, 0.0, 0.0).n(3, 40.0, 0.0);
    s.way(201, &[1, 2, 3], &[("highway", "secondary"), ("lanes", "2")]);
    // north-south street crossing it at node 2 inside the deck
    s.n(4, 0.0, -40.0).n(5, 0.0, 40.0);
    s.way(202, &[4, 2, 5], &[("highway", "secondary"), ("lanes", "2")]);
    // control street without any deck: markings must render there
    s.n(6, -40.0, 25.0).n(7, 40.0, 25.0);
    s.way(203, &[6, 7], &[("highway", "secondary"), ("lanes", "2")]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    let ring = way_ring_world(&data, 100);
    let inside = divider_centers_in(&tile, &ring);
    assert!(
        inside.is_empty(),
        "junction deck must render no lane markings, got {} divider quads inside: {inside:?}",
        inside.len()
    );
    // control: the deck-less street keeps its center line
    let y_ctrl = wpos(0.0, 25.0).y;
    let ctrl = layer_quads_world(&tile, Layer::LaneDivider)
        .iter()
        .map(quad_center)
        .any(|c| (c.y - y_ctrl).abs() < 1.5);
    assert!(ctrl, "control street without a deck must keep its lane markings");
}

/// Regression guard: a normal single-street deck (one corresponding highway)
/// keeps its best-road lane markings inside the deck.
#[test]
fn normal_street_deck_keeps_lane_markings() {
    let mut s = Scene::new();
    let deck = s.rect(20, -15.0, -6.0, 15.0, 6.0);
    s.way(100, &deck, &[("area:highway", "secondary")]);
    s.n(1, -40.0, 0.0).n(2, 0.0, 0.0).n(3, 40.0, 0.0);
    s.way(301, &[1, 2, 3], &[("highway", "secondary"), ("lanes", "2")]);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    let ring = way_ring_world(&data, 100);
    let centers = divider_centers_in(&tile, &ring);
    let y0 = wpos(0.0, 0.0).y;
    assert!(
        centers.iter().any(|c| (c.y - y0).abs() < 1.5),
        "single-street deck must keep its center line: {centers:?}"
    );
}

/// Classification path guard: SEVERAL corresponding highways running the
/// SAME direction through a deck (one street mapped as two chained ways
/// meeting inside the deck) must classify as Normal — the direction
/// clustering merges them into one cluster and the deck keeps its lane
/// markings. (The single-road deck test never reaches the clustering code:
/// corr.len() < 2 skips classification entirely.)
#[test]
fn same_direction_split_ways_deck_keeps_lane_markings() {
    let mut s = Scene::new();
    let deck = s.rect(20, -15.0, -6.0, 15.0, 6.0);
    s.way(100, &deck, &[("area:highway", "secondary")]);
    // one street as two chained oneway ways meeting at node 2 INSIDE the
    // deck — identical tags, same travel direction through the deck
    s.n(1, -40.0, 0.0).n(2, 0.0, 0.0).n(3, 40.0, 0.0);
    let st = &[("highway", "secondary"), ("oneway", "yes"), ("lanes", "2")];
    s.way(401, &[1, 2], st);
    s.way(402, &[2, 3], st);

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    let ring = way_ring_world(&data, 100);
    let centers = divider_centers_in(&tile, &ring);
    let y0 = wpos(0.0, 0.0).y;
    assert!(
        centers.iter().any(|c| (c.y - y0).abs() < 1.5),
        "same-direction split ways must classify as Normal and keep their markings: {centers:?}"
    );
}

/// A single street BENDING inside a deck, mapped as two ways whose midpoint
/// tangents differ by 90° (far beyond the 30° clustering tolerance), must
/// still classify as Normal: ways of one street (equal name) always cluster
/// together. Without street identity this deck would flip to Junction and
/// lose its markings (observed on real data: Roennebergstraße /
/// Stubenrauchstraße decks).
#[test]
fn bending_single_street_deck_keeps_lane_markings() {
    let mut s = Scene::new();
    let deck = s.rect(20, -8.0, -8.0, 8.0, 8.0);
    s.way(100, &deck, &[("area:highway", "residential")]);
    // "Main St" entering from the west, bending 90° to the north at node 2
    // (the deck center), mapped as two ways with identical tags
    s.n(1, -35.0, 0.0).n(2, 0.0, 0.0).n(3, 0.0, 35.0);
    let st = &[
        ("highway", "residential"),
        ("name", "Main St"),
        ("oneway", "yes"),
        ("lanes", "2"),
        ("lane_markings", "yes"),
    ];
    s.way(501, &[1, 2], st); // west arm: midpoint tangent ~east
    s.way(502, &[2, 3], st); // north arm: midpoint tangent ~north (90° apart)

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    let ring = way_ring_world(&data, 100);
    let centers = divider_centers_in(&tile, &ring);
    assert!(
        !centers.is_empty(),
        "bending single-street deck must keep its lane markings (Normal, not Junction)"
    );
    // west arm divider runs along the street centerline (y ≈ 0)
    let (x0, y0) = (wpos(0.0, 0.0).x, wpos(0.0, 0.0).y);
    assert!(
        centers
            .iter()
            .any(|c| (c.y - y0).abs() < 1.5 && c.x < x0 - 2.0),
        "west arm divider must run along the street centerline: {centers:?}"
    );
}

/// Reported bug: way/288681010 — a oneway motorway_link ramp widening from
/// 2 to 3 lanes inside an `area:highway=motorway_link` deck. The deck's best
/// corresponding road is the longer 2-lane segment (no turn:lanes); the
/// 3-lane segment's `turn:lanes=left|left|right` arrows were dropped because
/// only the best road rendered markings inside a deck. Normal decks now
/// render EVERY ungrouped corresponding road along its own centerline (the
/// two segments have different lane counts, hence different group keys and
/// stay ungrouped).
#[test]
fn normal_deck_renders_every_corresponding_road_markings() {
    let mut s = Scene::new();
    // ramp corridor deck; the 2-lane segment runs longest inside it (best road)
    let deck = s.rect(20, -30.0, -6.0, 20.0, 6.0);
    s.way(100, &deck, &[("area:highway", "motorway_link")]);
    // 2-lane segment (west, no turn:lanes) meeting the 3-lane segment (east,
    // turn:lanes) at node 2 inside the deck; same travel direction
    s.n(1, -50.0, 0.0).n(2, 0.0, 0.0).n(3, 40.0, 0.0);
    s.way(
        601,
        &[1, 2],
        &[("highway", "motorway_link"), ("oneway", "yes"), ("lanes", "2"), ("surface", "asphalt")],
    );
    s.way(
        602,
        &[2, 3],
        &[
            ("highway", "motorway_link"),
            ("oneway", "yes"),
            ("lanes", "3"),
            ("surface", "asphalt"),
            ("turn:lanes", "left|left|right"),
        ],
    );

    let (data, index) = s.build();
    let tile = process_scene(&data, &index);
    let ring = way_ring_world(&data, 100);
    let centers = divider_centers_in(&tile, &ring);
    let x_meet = wpos(0.0, 0.0).x;

    // the 2-lane best road keeps its markings west of the meeting node
    assert!(
        centers.iter().any(|c| c.x < x_meet - 2.0),
        "best road's markings must render west of the meeting node: {centers:?}"
    );
    // the 3-lane segment's own markings render east of it (before the fix
    // only the best road rendered inside the deck, so this was empty)
    let east: Vec<V> = centers.iter().copied().filter(|c| c.x > x_meet + 2.0).collect();
    assert!(
        !east.is_empty(),
        "non-best corresponding road's markings must render inside the deck: {centers:?}"
    );
    // and they include turn arrows (arrowhead tip = duplicated quad vertex)
    let mut tips = 0;
    for sh in &tile.shapes {
        if sh.layer != Layer::LaneDivider {
            continue;
        }
        let ShapeKind::Quads { quads } = &sh.kind else { continue };
        let (ox, oy) = tile.key.origin();
        let near_east = quads.iter().any(|q| {
            let c = quad_center(q);
            c.x + ox > x_meet + 2.0 && point_in_poly(V::new(c.x + ox, c.y + oy), &ring, &[])
        });
        if !near_east {
            continue;
        }
        tips += quads
            .iter()
            .filter(|q| {
                q.iter().any(|v| {
                    quads
                        .iter()
                        .flat_map(|q2| q2.iter())
                        .filter(|v2| (*v2 - *v).norm() < 1e-9)
                        .count()
                        >= 2
                })
            })
            .count();
    }
    assert!(tips >= 2, "turn:lanes arrows must render on the 3-lane segment inside the deck (tips={tips})");
}
