//! Emit-time tile clipping: each tile emits only its own share of the objects
//! crossing its boundary — disjoint pieces with a small overlap epsilon, so
//! adjacent tiles render no double geometry and no antialiasing hairline seam.
//!
//! Shapes fully inside the rect pass through untouched (bbox prefilter); only
//! boundary-crossing shapes pay for clipping. Polygons are clipped via the
//! clipper (`intersect_poly`); marking quads are convex, so they are clipped
//! with Sutherland–Hodgman against the four rect half-planes and the result
//! is fan-triangulated into (degenerate) quads. Points are kept when their
//! center lies in the rect (their disk may overhang by its radius — the home
//! tile is always loaded when the neighbor is visible).

use super::model::RoadSurface;
use super::shape::{BuildingPartRec, FenceRec, ProcessedTile, Shape, ShapeKind};
use crate::geom::{clip_polyline_to_poly, intersect_poly, ring_bbox, V};

/// Overlap epsilon (meters): adjacent tiles both emit this band along their
/// shared boundary, so the pieces overlap slightly instead of leaving a
/// hairline seam. Far below one pixel at any rendered zoom.
pub(crate) const CLIP_EPS: f64 = 0.02;

/// The clip rect (tile rect inflated by [`CLIP_EPS`]) as (minx, miny, maxx, maxy).
fn clip_rect(rect: (f64, f64, f64, f64)) -> (f64, f64, f64, f64) {
    (
        rect.0 - CLIP_EPS,
        rect.1 - CLIP_EPS,
        rect.2 + CLIP_EPS,
        rect.3 + CLIP_EPS,
    )
}

/// Closed CCW ring of an axis-aligned rect.
fn rect_ring(minx: f64, miny: f64, maxx: f64, maxy: f64) -> Vec<V> {
    vec![
        V::new(minx, miny),
        V::new(maxx, miny),
        V::new(maxx, maxy),
        V::new(minx, maxy),
        V::new(minx, miny),
    ]
}

/// bbox relation of a ring to the clip rect.
enum RectPos {
    Outside,
    Inside,
    Crossing,
}

fn rect_pos(bbox: (V, V), r: (f64, f64, f64, f64)) -> RectPos {
    let (mn, mx) = bbox;
    if mx.x < r.0 || mn.x > r.2 || mx.y < r.1 || mn.y > r.3 {
        return RectPos::Outside;
    }
    if mn.x >= r.0 && mx.x <= r.2 && mn.y >= r.1 && mx.y <= r.3 {
        return RectPos::Inside;
    }
    RectPos::Crossing
}

/// Clip a polygon (outer + holes) to the clip rect. Returns the resulting
/// pieces as (outer, holes) pairs; empty when nothing remains.
fn clip_poly(outer: &[V], holes: &[Vec<V>], r: (f64, f64, f64, f64)) -> Vec<(Vec<V>, Vec<Vec<V>>)> {
    let ring = rect_ring(r.0, r.1, r.2, r.3);
    intersect_poly(outer, holes, &ring)
        .into_iter()
        .filter(|(o, _)| o.len() >= 3)
        .collect()
}

/// Sutherland–Hodgman clip of a convex polygon against one half-plane
/// (`keep = |p| p.axis >= bound` when `greater`, else `p.axis <= bound`).
fn clip_halfplane(pts: &[V], axis: usize, bound: f64, greater: bool) -> Vec<V> {
    let inside = |p: &V| {
        if greater {
            p[axis] >= bound
        } else {
            p[axis] <= bound
        }
    };
    let mut out: Vec<V> = Vec::with_capacity(pts.len() + 1);
    let n = pts.len();
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        let (ain, bin) = (inside(&a), inside(&b));
        if ain {
            out.push(a);
        }
        if ain != bin {
            // edge crosses the half-plane boundary: emit the intersection
            let da = if greater { a[axis] - bound } else { bound - a[axis] };
            let db = if greater { b[axis] - bound } else { bound - b[axis] };
            let t = da / (da - db);
            out.push(a + (b - a) * t);
        }
    }
    out
}

/// Clip a convex quad to the clip rect (Sutherland–Hodgman against the four
/// half-planes). Returns the resulting convex polygon (empty when fully
/// outside).
fn clip_convex_rect(q: &[V; 4], r: (f64, f64, f64, f64)) -> Vec<V> {
    let mut pts: Vec<V> = q.to_vec();
    pts = clip_halfplane(&pts, 0, r.0, true);
    if pts.is_empty() {
        return pts;
    }
    pts = clip_halfplane(&pts, 0, r.2, false);
    if pts.is_empty() {
        return pts;
    }
    pts = clip_halfplane(&pts, 1, r.1, true);
    if pts.is_empty() {
        return pts;
    }
    clip_halfplane(&pts, 1, r.3, false)
}

/// Fan-triangulate a convex polygon into (degenerate) quads: each triangle
/// (p0, pi, pi+1) becomes the quad [p0, pi, pi+1, pi+1].
fn fan_quads(pts: &[V]) -> Vec<[V; 4]> {
    let mut out = Vec::new();
    if pts.len() < 3 {
        return out;
    }
    for i in 1..pts.len() - 1 {
        out.push([pts[0], pts[i], pts[i + 1], pts[i + 1]]);
    }
    out
}

/// Clip every emitted shape, road surface and named poly of a tile to the
/// tile rect (inflated by [`CLIP_EPS`]). Bridge group rings pass through
/// unclipped: the occlusion overlap check uses them at the group level, and
/// member shapes keep their group reference through clipping.
pub(crate) fn clip_tile(out: &mut ProcessedTile, rect: (f64, f64, f64, f64)) {
    let r = clip_rect(rect);

    let shapes = std::mem::take(&mut out.shapes);
    let mut clipped: Vec<Shape> = Vec::with_capacity(shapes.len());
    // Remap old shape index -> new shape index so that `BuildingPartRec::outline_shape`
    // (a positional index into `out.shapes`) stays valid across the rebuild.
    // Split shapes map to their first piece; dropped shapes map to None.
    let mut shape_remap: Vec<Option<usize>> = vec![None; shapes.len()];
    for (old_idx, s) in shapes.into_iter().enumerate() {
        match &s.kind {
            ShapeKind::Point { p, .. } => {
                if p.x >= r.0 && p.x <= r.2 && p.y >= r.1 && p.y <= r.3 {
                    shape_remap[old_idx] = Some(clipped.len());
                    clipped.push(s);
                }
            }
            ShapeKind::Poly { outer, holes } => {
                let Some(bbox) = ring_bbox(outer) else { continue };
                match rect_pos(bbox, r) {
                    RectPos::Outside => {}
                    RectPos::Inside => {
                        shape_remap[old_idx] = Some(clipped.len());
                        clipped.push(s);
                    }
                    RectPos::Crossing => {
                        for (o, h) in clip_poly(outer, holes, r) {
                            if shape_remap[old_idx].is_none() {
                                shape_remap[old_idx] = Some(clipped.len());
                            }
                            clipped.push(Shape {
                                kind: ShapeKind::Poly { outer: o, holes: h },
                                ..s.clone()
                            });
                        }
                    }
                }
            }
            ShapeKind::Quads { quads } => {
                let mut kept: Vec<[V; 4]> = Vec::with_capacity(quads.len());
                for q in quads {
                    let bbox = ring_bbox(q).unwrap_or_default();
                    match rect_pos(bbox, r) {
                        RectPos::Outside => {}
                        RectPos::Inside => kept.push(*q),
                        RectPos::Crossing => {
                            kept.extend(fan_quads(&clip_convex_rect(q, r)));
                        }
                    }
                }
                if !kept.is_empty() {
                    shape_remap[old_idx] = Some(clipped.len());
                    clipped.push(Shape {
                        kind: ShapeKind::Quads { quads: kept },
                        ..s.clone()
                    });
                }
            }
        }
    }
    out.shapes = clipped;

    // Remap building_parts' outline_shape indices through the shape rebuild —
    // without this they would point at wrong/dropped shapes after clipping.
    // The part GEOMETRY is clipped too (like every other shape): parts are
    // fanned out to every tile their bbox touches, so an unclipped part
    // crossing a tile boundary would be extruded in full by both tiles
    // (double walls in the iso mode). A crossing part splits into one record
    // per clipped piece, each keeping the remapped outline link.
    let parts = std::mem::take(&mut out.building_parts);
    let mut clipped_parts: Vec<BuildingPartRec> = Vec::with_capacity(parts.len());
    for p in parts {
        let outline_shape = p
            .outline_shape
            .and_then(|old| shape_remap.get(old).copied().flatten());
        let Some(bbox) = ring_bbox(&p.outer) else { continue };
        match rect_pos(bbox, r) {
            RectPos::Outside => {}
            RectPos::Inside => clipped_parts.push(BuildingPartRec {
                outline_shape,
                ..p
            }),
            RectPos::Crossing => {
                for (o, h) in clip_poly(&p.outer, &p.holes, r) {
                    clipped_parts.push(BuildingPartRec {
                        outer: o,
                        holes: h,
                        outline_shape,
                        ..p.clone()
                    });
                }
            }
        }
    }
    out.building_parts = clipped_parts;

    // Clip fence polylines to the tile rect (like building parts): a
    // boundary-crossing fence would otherwise be extruded in full by both
    // tiles (double 3D geometry in the iso mode). Each clipped piece keeps
    // the remapped src_shape link for the occlusion-dimming sync.
    let fences = std::mem::take(&mut out.fences);
    let mut clipped_fences: Vec<FenceRec> = Vec::with_capacity(fences.len());
    // The clip rect as a closed ring for clip_polyline_to_poly.
    let rect_ring = vec![
        V::new(r.0, r.1),
        V::new(r.2, r.1),
        V::new(r.2, r.3),
        V::new(r.0, r.3),
        V::new(r.0, r.1),
    ];
    for f in fences {
        let src_shape = shape_remap.get(f.src_shape).copied().flatten();
        let Some(src_shape) = src_shape else { continue };
        // bbox prefilter: fully outside -> drop, fully inside -> keep as-is
        let Some(bbox) = ring_bbox(&f.pts) else { continue };
        match rect_pos(bbox, r) {
            RectPos::Outside => {}
            RectPos::Inside => clipped_fences.push(FenceRec {
                src_shape,
                ..f
            }),
            RectPos::Crossing => {
                for part in clip_polyline_to_poly(&f.pts, &rect_ring, &[]) {
                    if part.len() >= 2 {
                        clipped_fences.push(FenceRec {
                            pts: part,
                            z_off: f.z_off,
                            kind: f.kind,
                            height: f.height,
                            src_nodes: f.src_nodes.clone(),
                            src_shape,
                        });
                    }
                }
            }
        }
    }
    out.fences = clipped_fences;

    let surfaces = std::mem::take(&mut out.road_surfaces);
    let mut clipped_surfaces: Vec<RoadSurface> = Vec::with_capacity(surfaces.len());
    for s in surfaces {
        let Some(bbox) = ring_bbox(&s.ring) else { continue };
        match rect_pos(bbox, r) {
            RectPos::Outside => {}
            RectPos::Inside => clipped_surfaces.push(s),
            RectPos::Crossing => {
                for (o, h) in clip_poly(&s.ring, &s.holes, r) {
                    // the source object's attributes survive the geometric
                    // clipping: labels, node IDs, max speed, OSM ID, type,
                    // the junction flag, the building-passage flag and the
                    // drive-mode surface class
                    let ns = RoadSurface::new(o, h, s.layer, s.class)
                        .with_area_idx(s.area_idx)
                        .with_labels(s.labels.clone())
                        .with_src_nodes(s.src_nodes.clone())
                        .with_maxspeed(s.maxspeed)
                        .with_osm_id(s.osm_id)
                        .with_type_tag(s.type_tag.clone())
                        .with_junction(s.junction)
                        .with_passage(s.passage)
                        .with_surface_class(s.surface_class);
                    clipped_surfaces.push(ns);
                }
            }
        }
    }
    out.road_surfaces = clipped_surfaces;
}

#[cfg(test)]
mod tests {
    use super::*;

    fn quad(x0: f64, y0: f64, x1: f64, y1: f64) -> [V; 4] {
        [
            V::new(x0, y0),
            V::new(x1, y0),
            V::new(x1, y1),
            V::new(x0, y1),
        ]
    }

    #[test]
    fn convex_clip_keeps_inside_and_cuts_crossing() {
        let r = (0.0, 0.0, 10.0, 10.0);
        // fully inside: unchanged
        assert_eq!(clip_convex_rect(&quad(2.0, 2.0, 4.0, 4.0), r).len(), 4);
        // fully outside: empty
        assert!(clip_convex_rect(&quad(20.0, 20.0, 30.0, 30.0), r).is_empty());
        // crossing the right edge: cut to a rectangle 8..10
        let c = clip_convex_rect(&quad(8.0, 2.0, 12.0, 4.0), r);
        assert_eq!(c.len(), 4);
        assert!(c.iter().all(|p| p.x <= 10.0 + 1e-9 && p.x >= 8.0 - 1e-9));
        // crossing a corner: cut to the corner square (8..10 x 8..10)
        let c = clip_convex_rect(&quad(8.0, 8.0, 12.0, 12.0), r);
        assert_eq!(c.len(), 4);
        assert!(
            c.iter()
                .all(|p| p.x <= 10.0 + 1e-9 && p.y <= 10.0 + 1e-9 && p.x >= 8.0 - 1e-9 && p.y >= 8.0 - 1e-9)
        );
        // a rotated (diamond) quad crossing two edges gains vertices
        let diamond = [
            V::new(5.0, -5.0),
            V::new(15.0, 5.0),
            V::new(5.0, 15.0),
            V::new(-5.0, 5.0),
        ];
        let c = clip_convex_rect(&diamond, r);
        assert!(c.len() > 4, "diamond clip should add vertices, got {}", c.len());
        assert!(
            c.iter()
                .all(|p| p.x >= -1e-9 && p.x <= 10.0 + 1e-9 && p.y >= -1e-9 && p.y <= 10.0 + 1e-9)
        );
    }

    #[test]
    fn halfplane_clip_emits_intersection() {
        // square 0..10 clipped to x >= 4: rectangle 4..10
        let sq = quad(0.0, 0.0, 10.0, 10.0);
        let c = clip_halfplane(&sq, 0, 4.0, true);
        assert_eq!(c.len(), 4);
        assert!(c.iter().all(|p| p.x >= 4.0 - 1e-9));
        assert!(c.iter().any(|p| (p.x - 4.0).abs() < 1e-9));
        // fully outside: empty
        assert!(clip_halfplane(&sq, 0, 20.0, true).is_empty());
        // fully inside: unchanged
        assert_eq!(clip_halfplane(&sq, 0, -5.0, true).len(), 4);
    }

    #[test]
    fn fan_quads_cover_the_polygon() {
        let poly = vec![
            V::new(0.0, 0.0),
            V::new(4.0, 0.0),
            V::new(4.0, 4.0),
            V::new(0.0, 4.0),
            V::new(2.0, 6.0),
        ];
        let qs = fan_quads(&poly);
        assert_eq!(qs.len(), 3);
        // total area of the fan triangles equals the polygon area (5-gon:
        // rectangle 16 + triangle 4 = 20)
        let area: f64 = qs
            .iter()
            .map(|q| {
                let (a, b, c) = (q[0], q[1], q[2]);
                ((b - a).x * (c - a).y - (b - a).y * (c - a).x).abs() / 2.0
            })
            .sum();
        assert!((area - 20.0).abs() < 1e-9, "area {area}");
        // degenerate fourth vertex repeats the third
        assert!(qs.iter().all(|q| q[2] == q[3]));
    }

    #[test]
    fn building_parts_are_clipped_to_the_tile() {
        // parts are fanned out to every tile their bbox touches; without
        // clipping a boundary-crossing part would be extruded in full by
        // both tiles (double walls in the iso mode)
        let part = |x0: f64, x1: f64| BuildingPartRec {
            outer: vec![
                V::new(x0, 2.0),
                V::new(x1, 2.0),
                V::new(x1, 8.0),
                V::new(x0, 8.0),
                V::new(x0, 2.0),
            ],
            holes: vec![],
            z_off: 0.0,
            min_h: 0.0,
            max_h: 10.0,
            color: [0.6, 0.6, 0.6, 1.0],
            src_nodes: std::sync::Arc::from(vec![1]),
            outline_shape: Some(0),
        };
        let mut tile = ProcessedTile {
            key: crate::tile::TileKey { x: 0, y: 0 },
            shapes: vec![Shape::poly(
                crate::layers::Layer::Building,
                0.0,
                crate::layers::Style::solid(0.6, 0.6, 0.6),
                vec![
                    V::new(1.0, 1.0),
                    V::new(9.0, 1.0),
                    V::new(9.0, 9.0),
                    V::new(1.0, 9.0),
                    V::new(1.0, 1.0),
                ],
                vec![],
            )],
            stats: Default::default(),
            road_surfaces: vec![],
            bridge_groups: vec![],
            building_parts: vec![
                part(2.0, 4.0), // fully inside
                part(8.0, 12.0), // crossing the right edge
                part(20.0, 24.0), // fully outside
            ],
            fences: vec![],
            debug_area_claims: vec![],
            debug_area_links: vec![],
        };
        clip_tile(&mut tile, (0.0, 0.0, 10.0, 10.0));
        // inside part passes through, outside part is dropped, crossing part
        // is cut to the tile (one piece here)
        assert_eq!(tile.building_parts.len(), 2, "{:#?}", tile.building_parts);
        for p in &tile.building_parts {
            assert!(
                p.outer
                    .iter()
                    .all(|q| q.x >= -CLIP_EPS - 1e-9 && q.x <= 10.0 + CLIP_EPS + 1e-9),
                "part clipped to the tile rect: {:?}",
                p.outer
            );
            // the outline link survives the clip (shape 0 is inside -> index 0)
            assert_eq!(p.outline_shape, Some(0));
            assert_eq!(p.src_nodes.as_ref(), &[1]);
            assert_eq!(p.max_h, 10.0);
        }
        // the crossing part kept only its inside share (x <= 10 + eps)
        let crossing = tile
            .building_parts
            .iter()
            .find(|p| p.outer.iter().any(|q| q.x > 4.0))
            .expect("crossing piece present");
        assert!(crossing.outer.iter().all(|q| q.x <= 10.0 + CLIP_EPS + 1e-9));
        assert!(crossing.outer.iter().any(|q| (q.x - 8.0).abs() < 1e-9));
    }

    #[test]
    fn clipped_surfaces_keep_source_attributes() {
        // a road surface crossing the tile boundary keeps the source
        // object's attributes on every clipped piece — the drive/explore
        // overlays read labels, maxspeed, OSM ID and type tag per piece
        let mut tile = ProcessedTile {
            key: crate::tile::TileKey { x: 0, y: 0 },
            shapes: vec![],
            stats: Default::default(),
            road_surfaces: vec![RoadSurface::new(
                vec![
                    V::new(-5.0, -3.0),
                    V::new(15.0, -3.0),
                    V::new(15.0, 3.0),
                    V::new(-5.0, 3.0),
                ],
                vec![],
                0.0,
                crate::osm::HighwayClass::Residential,
            )
            .with_labels(vec!["Hauptstrasse".to_string(), "B 96".to_string()])
            .with_src_nodes(vec![1, 2])
            .with_maxspeed(Some(50.0))
            .with_osm_id(123)
            .with_type_tag("highway=residential".to_string())
            .with_junction(true)],
            bridge_groups: vec![],
            building_parts: vec![],
            fences: vec![],
            debug_area_claims: vec![],
            debug_area_links: vec![],
        };
        clip_tile(&mut tile, (0.0, 0.0, 10.0, 10.0));
        assert!(!tile.road_surfaces.is_empty());
        for s in &tile.road_surfaces {
            assert_eq!(
                s.labels,
                vec!["Hauptstrasse".to_string(), "B 96".to_string()]
            );
            assert_eq!(s.src_nodes.as_ref(), &[1, 2]);
            assert_eq!(s.maxspeed, Some(50.0));
            assert_eq!(s.osm_id, 123);
            assert_eq!(s.type_tag, "highway=residential");
            assert!(s.junction);
            // the geometry was actually clipped to the (epsilon-inflated) rect
            assert!(s
                .ring
                .iter()
                .all(|p| p.x >= -CLIP_EPS - 1e-9 && p.x <= 10.0 + CLIP_EPS + 1e-9));
        }
    }
}
