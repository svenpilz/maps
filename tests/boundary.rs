//! Tile-boundary integration tests: emit-time clipping (each tile emits only
//! its own share of boundary-crossing objects) and reach-based collection (a
//! tile collects objects whose derived geometry bulges into it).
//!
//! Run: env -u LD_LIBRARY_PATH cargo test --no-default-features --test boundary

mod common;

use common::*;
use maps::defaults::Country;
use maps::geom::V;
use maps::layers::Layer;
use maps::process::{ProcessedTile, ShapeKind};

/// Add a node at an absolute world (mercator ground-meter) position.
fn node_at(s: &mut Scene, id: i64, x: f64, y: f64) {
    s.node_ll(id, maps::mercator::y_to_lat(y), maps::mercator::x_to_lon(x));
}

/// All shape vertices of a layer, converted to world meters.
fn world_verts(tile: &ProcessedTile, layer: Layer) -> Vec<V> {
    let (ox, oy) = tile.key.origin();
    let mut out = Vec::new();
    for s in &tile.shapes {
        if s.layer != layer {
            continue;
        }
        match &s.kind {
            ShapeKind::Poly { outer, holes } => {
                out.extend(outer.iter().map(|p| V::new(p.x + ox, p.y + oy)));
                for h in holes {
                    out.extend(h.iter().map(|p| V::new(p.x + ox, p.y + oy)));
                }
            }
            ShapeKind::Quads { quads } => {
                for q in quads {
                    for p in q {
                        out.push(V::new(p.x + ox, p.y + oy));
                    }
                }
            }
            ShapeKind::Point { p, .. } => out.push(V::new(p.x + ox, p.y + oy)),
        }
    }
    out
}

/// All vertices of a tile's shapes stay inside its rect (+ clip epsilon +
/// node quantization tolerance). Point disks may overhang by design.
fn assert_within_tile(tile: &ProcessedTile, tol: f64) {
    let (minx, miny, maxx, maxy) = tile.key.rect();
    let (ox, oy) = tile.key.origin();
    for s in &tile.shapes {
        let mut pts: Vec<V> = Vec::new();
        match &s.kind {
            ShapeKind::Poly { outer, holes } => {
                pts.extend(outer.iter().copied());
                for h in holes {
                    pts.extend(h.iter().copied());
                }
            }
            ShapeKind::Quads { quads } => {
                for q in quads {
                    pts.extend(q.iter().copied());
                }
            }
            ShapeKind::Point { .. } => continue,
        }
        for p in pts {
            let (x, y) = (p.x + ox, p.y + oy);
            assert!(
                x >= minx - tol && x <= maxx + tol && y >= miny - tol && y <= maxy + tol,
                "vertex ({x}, {y}) outside tile {:?} rect ({minx},{miny})-({maxx},{maxy})",
                tile.key
            );
        }
    }
}

#[test]
fn tile_boundary_road_emitted_as_disjoint_pieces() {
    let mut s = Scene::new();
    let k0 = scene_key();
    let (_, miny, maxx, maxy) = k0.rect();
    let bx = maxx; // east boundary of the scene tile
    let my = (miny + maxy) / 2.0;
    // residential road crossing the east boundary
    node_at(&mut s, 1, bx - 100.0, my - 50.0);
    node_at(&mut s, 2, bx + 100.0, my - 50.0);
    s.way(10, &[1, 2], &[("highway", "residential"), ("width", "7.0"), ("lanes", "2")]);
    let (data, index) = s.build();
    let k1 = maps::tile::TileKey { x: k0.x + 1, y: k0.y };
    let t0 = maps::process::process_tile(&data, &index, k0, Country::De);
    let t1 = maps::process::process_tile(&data, &index, k1, Country::De);

    let tol = 0.05; // clip eps 0.02 + decimicro-degree node quantization
    assert_within_tile(&t0, tol);
    assert_within_tile(&t1, tol);

    let v0 = world_verts(&t0, Layer::RoadSurface);
    let v1 = world_verts(&t1, Layer::RoadSurface);
    assert!(!v0.is_empty(), "west tile must emit the road piece");
    assert!(!v1.is_empty(), "east tile must emit the road piece");
    // west piece stays west of the boundary (reaches it), east piece east
    assert!(
        v0.iter().all(|p| p.x <= bx + tol),
        "west piece spills east: max x {}",
        v0.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max)
    );
    assert!(v1.iter().all(|p| p.x >= bx - tol), "east piece spills west");
    assert!(v0.iter().any(|p| p.x > bx - tol), "west piece must reach the boundary");
    assert!(v1.iter().any(|p| p.x < bx + tol), "east piece must reach the boundary");
    // the union covers the whole road (start in the west, end in the east)
    assert!(v0.iter().any(|p| p.x < bx - 90.0), "west piece must cover the road start");
    assert!(v1.iter().any(|p| p.x > bx + 90.0), "east piece must cover the road end");
}

#[test]
fn tile_boundary_markings_clipped_to_each_tile() {
    let mut s = Scene::new();
    let k0 = scene_key();
    let (_, miny, maxx, maxy) = k0.rect();
    let bx = maxx;
    let my = (miny + maxy) / 2.0;
    node_at(&mut s, 1, bx - 100.0, my);
    node_at(&mut s, 2, bx + 100.0, my);
    s.way(10, &[1, 2], &[("highway", "secondary"), ("width", "7.0"), ("lanes", "2")]);
    let (data, index) = s.build();
    let k1 = maps::tile::TileKey { x: k0.x + 1, y: k0.y };
    let t0 = maps::process::process_tile(&data, &index, k0, Country::De);
    let t1 = maps::process::process_tile(&data, &index, k1, Country::De);

    let tol = 0.05;
    assert_within_tile(&t0, tol);
    assert_within_tile(&t1, tol);
    // markings exist on both sides of the boundary, each clipped to its tile
    let m0 = world_verts(&t0, Layer::LaneDivider);
    let m1 = world_verts(&t1, Layer::LaneDivider);
    assert!(!m0.is_empty(), "west tile must emit marking quads");
    assert!(!m1.is_empty(), "east tile must emit marking quads");
    assert!(m0.iter().all(|p| p.x <= bx + tol));
    assert!(m1.iter().all(|p| p.x >= bx - tol));
}

#[test]
fn tile_boundary_building_clipped_to_each_tile() {
    let mut s = Scene::new();
    let k0 = scene_key();
    let (_, miny, maxx, maxy) = k0.rect();
    let bx = maxx;
    let my = (miny + maxy) / 2.0;
    // building rectangle spanning the east boundary
    node_at(&mut s, 1, bx - 20.0, my - 20.0);
    node_at(&mut s, 2, bx + 20.0, my - 20.0);
    node_at(&mut s, 3, bx + 20.0, my + 20.0);
    node_at(&mut s, 4, bx - 20.0, my + 20.0);
    s.way(10, &[1, 2, 3, 4, 1], &[("building", "yes")]);
    let (data, index) = s.build();
    let k1 = maps::tile::TileKey { x: k0.x + 1, y: k0.y };
    let t0 = maps::process::process_tile(&data, &index, k0, Country::De);
    let t1 = maps::process::process_tile(&data, &index, k1, Country::De);

    let tol = 0.05;
    assert_within_tile(&t0, tol);
    assert_within_tile(&t1, tol);
    let v0 = world_verts(&t0, Layer::Building);
    let v1 = world_verts(&t1, Layer::Building);
    assert!(!v0.is_empty() && !v1.is_empty(), "both tiles must emit a building piece");
    assert!(v0.iter().all(|p| p.x <= bx + tol));
    assert!(v1.iter().all(|p| p.x >= bx - tol));
}

#[test]
fn wide_road_bulge_collected_by_neighbor_tile() {
    let mut s = Scene::new();
    let k0 = scene_key();
    let (_, miny, maxx, maxy) = k0.rect();
    let bx = maxx;
    let my = (miny + maxy) / 2.0;
    // road centerline fully INSIDE the west tile, 2 m from the east boundary;
    // width 7 -> the extruded surface bulges ~1.5 m into the east tile
    node_at(&mut s, 1, bx - 2.0, my - 100.0);
    node_at(&mut s, 2, bx - 2.0, my + 100.0);
    s.way(10, &[1, 2], &[("highway", "residential"), ("width", "7.0")]);
    let (data, index) = s.build();
    let k1 = maps::tile::TileKey { x: k0.x + 1, y: k0.y };
    let t0 = maps::process::process_tile(&data, &index, k0, Country::De);
    let t1 = maps::process::process_tile(&data, &index, k1, Country::De);

    let tol = 0.05;
    assert_within_tile(&t0, tol);
    assert_within_tile(&t1, tol);
    // the east tile must have collected the road via its reach-inflated bbox
    // and emitted the bulge piece of the surface
    let v1 = world_verts(&t1, Layer::RoadSurface);
    assert!(!v1.is_empty(), "east tile must emit the surface bulge piece");
    assert!(v1.iter().all(|p| p.x >= bx - tol), "bulge piece spills west");
    assert!(
        v1.iter().any(|p| p.x > bx + 1.0),
        "bulge piece must extend ~1.5 m into the east tile: max x {}",
        v1.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max)
    );
    // the west tile emits the rest of the surface
    let v0 = world_verts(&t0, Layer::RoadSurface);
    assert!(v0.iter().any(|p| p.x < bx - 4.0), "west tile must emit the main surface");
}
