//! Marking-quad clipping helpers shared by lanes / crossings / signals: a quad
//! is kept when it lies inside the road surface polygon and does not overlap
//! another area on the same OSM layer.

use super::model::{Area, Road};
use crate::geom::{bboxes_overlap, point_in_poly, polys_overlap, V};

/// Bbox of a quad as (min, max). A quad always has exactly 4 vertices, so
/// `ring_bbox` always returns Some — but we avoid `unwrap_or_default()`
/// which would silently return a degenerate (0,0),(0,0) bbox on a logic
/// error, passing all bbox prefilters.
fn quad_bbox(q: &[V; 4]) -> (V, V) {
    let mut min = q[0];
    let mut max = q[0];
    for p in &q[1..] {
        min.x = min.x.min(p.x);
        min.y = min.y.min(p.y);
        max.x = max.x.max(p.x);
        max.y = max.y.max(p.y);
    }
    (min, max)
}

/// All 9 bilinear sample points of the quad lie inside the surface polygon.
/// `ring_bbox` (bbox of the ring) enables a cheap reject before the 9 point tests.
fn quad_inside_ring(q: &[V; 4], ring_bbox: Option<(V, V)>, ring: &[V], holes: &[Vec<V>]) -> bool {
    if let Some(bbox) = ring_bbox {
        if !bboxes_overlap(quad_bbox(q), bbox) {
            return false;
        }
    }
    for i in 0..3 {
        for j in 0..3 {
            let u = i as f64 / 2.0;
            let v = j as f64 / 2.0;
            let top = q[0].lerp(&q[1], u);
            let bot = q[3].lerp(&q[2], u);
            if !point_in_poly(top.lerp(&bot, v), ring, holes) {
                return false;
            }
        }
    }
    true
}

/// Does the quad properly overlap a polygon ring (edge crossing or a
/// vertex strictly inside — mere boundary touching does not count)?
/// `polys_overlap` wraps edges internally (closing edge included), so no
/// need to close the rings into new Vecs first.
pub(crate) fn quad_overlaps_ring(q: &[V; 4], ring: &[V], ring_bbox: Option<(V, V)>) -> bool {
    if let Some(bbox) = ring_bbox {
        if !bboxes_overlap(quad_bbox(q), bbox) {
            return false;
        }
    }
    polys_overlap(q, ring)
}

/// Does the quad properly overlap an area polygon (edge crossing or a
/// vertex strictly inside — mere boundary touching does not count)?
fn quad_overlaps_area(q: &[V; 4], a: &Area) -> bool {
    quad_overlaps_ring(q, &a.outer, a.bbox)
}

/// Does the quad overlap any of the road's footway/cycleway overlay strips on
/// the same OSM layer (connected without a crossing node — the footway is
/// on the ground there, the road's markings must not render above it)?
pub(crate) fn quad_overlaps_overlays(
    q: &[V; 4],
    overlays: &[(Vec<V>, f64)],
    overlay_bboxes: &[Option<(V, V)>],
    road_layer: f64,
) -> bool {
    overlays
        .iter()
        .zip(overlay_bboxes)
        .any(|((ring, layer), bbox)| *layer == road_layer && quad_overlaps_ring(q, ring, *bbox))
}

/// Is the quad obstructed by another area *on the same OSM layer*? Areas in
/// `friendly` (the road's own corresponding areas) are not obstacles.
/// Areas on a higher layer (e.g. a bridge deck) are NOT obstacles here:
/// their surface is drawn after the markings and hides them exactly on the
/// deck — the markings stay visible elsewhere.
pub(crate) fn quad_obstructed(q: &[V; 4], friendly: &[usize], road_layer: f64, areas: &[Area]) -> bool {
    areas.iter().enumerate().any(|(ai, a)| {
        !friendly.contains(&ai) && a.layer == road_layer && quad_overlaps_area(q, a)
    })
}

/// Obstruction for stop lines: only *physical patches* on the road (traffic
/// islands, prohibited areas, footway/pedestrian patches) block a stop line.
/// Junction decks of other roads (vehicle-class areas) overlap the road surface
/// at intersections but are still road surface — a stop line may cross them.
pub(crate) fn quad_patch_obstructed(q: &[V; 4], friendly: &[usize], road_layer: f64, areas: &[Area]) -> bool {
    areas.iter().enumerate().any(|(ai, a)| {
        !friendly.contains(&ai)
            && a.layer == road_layer
            && !a.class.is_vehicle()
            && quad_overlaps_area(q, a)
    })
}

/// A marking quad is kept when it lies inside the road surface polygon
/// (3x3 sample grid, so it cannot spill over the road edge) and does not
/// overlap any other area on the same OSM layer (traffic islands, footway
/// patches, non-corresponding roads — those are drawn before the markings and
/// would otherwise show through).
pub(crate) fn quad_on_road(
    q: &[V; 4],
    ring_bbox: Option<(V, V)>,
    ring: &[V],
    holes: &[Vec<V>],
    friendly: &[usize],
    road_layer: f64,
    areas: &[Area],
) -> bool {
    quad_inside_ring(q, ring_bbox, ring, holes) && !quad_obstructed(q, friendly, road_layer, areas)
}

/// Center of a quad not overlapping any *patch* area on the same OSM layer.
/// Used for crossing markings: only non-vehicle areas (traffic islands,
/// footway/cycleway/pedestrian patches) hide them — other vehicle-class
/// areas (e.g. a junction deck overlapping the road) are road surface too,
/// and crossings are the only markings allowed inside junctions.
pub(crate) fn quad_clear_of_patches(
    q: &[V; 4],
    own_area: Option<usize>,
    road_layer: f64,
    areas: &[Area],
) -> bool {
    !quad_patch_obstructed(q, own_area.as_ref().map_or(&[], |ai| std::slice::from_ref(ai)), road_layer, areas)
}

pub(crate) fn clip_quads_to_surface(quads: Vec<[V; 4]>, r: &Road, areas: &[Area]) -> Vec<[V; 4]> {
    let Some(ring) = &r.surface else { return quads };
    let holes = &r.surface_holes;
    let ring_bbox = r.surface_bbox;
    let friendly = &r.corr_areas;
    let overlays = &r.overlays;
    let overlay_bboxes: Vec<Option<(V, V)>> =
        overlays.iter().map(|(ring, _)| crate::geom::ring_bbox(ring)).collect();
    quads
        .into_iter()
        .filter(|q| {
            quad_on_road(q, ring_bbox, ring, holes, friendly, r.layer, areas)
                && !quad_overlaps_overlays(q, overlays, &overlay_bboxes, r.layer)
        })
        .collect()
}

/// Geometrically clip quads to a road's surface polygon. Unlike
/// [`clip_quads_to_surface`] (which filters whole quads — keep or drop),
/// this CUTS each quad at the surface boundary and returns the inside
/// portion as triangles (degenerate quads with a duplicated vertex).
///
/// Used for grouped road markings where quads are generated on the combined
/// virtual polyline and must be clipped afterwards to each member's area.
/// Filter-and-drop leaves tangential gaps at member boundaries because a
/// quad straddling two independent area polygons is rejected by both
/// targets; geometric clipping splits it between them.
///
/// Quads that pass the fast inside-check are returned unchanged (no
/// Clipper2 overhead). Quads that fail are clipped via `intersect_poly`;
/// the result polygons are triangulated as a fan from the first vertex.
/// Also applies the same overlay/obstruction checks as the filter variant.
pub(crate) fn clip_quads_to_surface_geometric(
    quads: Vec<[V; 4]>,
    r: &Road,
    areas: &[Area],
) -> Vec<[V; 4]> {
    let Some(ring) = &r.surface else { return quads };
    let holes = &r.surface_holes;
    let ring_bbox = r.surface_bbox;
    let friendly = &r.corr_areas;
    let overlays = &r.overlays;
    let overlay_bboxes: Vec<Option<(V, V)>> =
        overlays.iter().map(|(ring, _)| crate::geom::ring_bbox(ring)).collect();

    let mut out = Vec::new();
    for q in quads {
        // Fast path: fully inside and unobstructed — keep as-is.
        if quad_on_road(&q, ring_bbox, ring, holes, friendly, r.layer, areas)
            && !quad_overlaps_overlays(&q, overlays, &overlay_bboxes, r.layer)
        {
            out.push(q);
            continue;
        }

        // Slow path: geometrically clip to the surface polygon.
        // Quick bbox reject before the expensive Clipper2 call.
        if let Some(bbox) = ring_bbox {
            if !bboxes_overlap(quad_bbox(&q), bbox) {
                continue;
            }
        }
        // Obstruction checks on the original quad — same as the filter
        // variant: if an overlay or a non-friendly same-layer area overlaps
        // the quad, skip it entirely. Without this, junction areas would no
        // longer block dividers/arrows that geometrically clip to a
        // non-junction target whose polygon overlaps the junction.
        if quad_obstructed(&q, friendly, r.layer, areas)
            || quad_overlaps_overlays(&q, overlays, &overlay_bboxes, r.layer)
        {
            continue;
        }

        let clipped = crate::geom::intersect_poly(ring, holes, &q);
        for (outer, clip_holes) in clipped {
            if outer.len() < 3 {
                continue;
            }
            // Proper triangulation (earcut) handles non-convex results
            // correctly — a triangle fan from vertex 0 produces overlapping
            // or inverted triangles for non-convex polygons (e.g. a quad
            // clipped against an L-shaped area or a surface with holes).
            let (verts, tris) = crate::geom::triangulate(&outer, &clip_holes);
            for t in &tris {
                let a = verts[t[0] as usize];
                let b = verts[t[1] as usize];
                let c = verts[t[2] as usize];
                // Skip degenerate triangles.
                if (b - a).norm() > 1e-9 && (c - a).norm() > 1e-9 {
                    out.push([a, b, c, c]);
                }
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::V;
    use crate::osm::class::HighwayClass;
    use crate::process::model::{Area, Road};
    use crate::testutil::tags;

    fn make_area(id: i64, outer: Vec<V>, layer: f64, junction: bool) -> Area {
        let mut a = Area::new(
            outer,
            vec![],
            HighwayClass::Secondary,
            tags(&[("area:highway", "secondary")]),
            vec![],
        );
        a.osm_id = id;
        a.layer = layer;
        a.junction = junction;
        a
    }

    fn make_road(surface: Vec<V>, layer: f64, corr_areas: Vec<usize>) -> Road {
        Road {
            id: 1,
            pts: vec![],
            node_ids: vec![],
            tags: tags(&[("highway", "secondary")]),
            class: HighwayClass::Secondary,
            surface: Some(surface.clone()),
            surface_holes: vec![],
            surface_bbox: crate::geom::ring_bbox(&surface),
            center: None,
            area_idx: None,
            junction: false,
            layer,
            oneway: 1,
            lanes_fwd: 2,
            lanes_bwd: 0,
            width: 6.0,
            bbox: None,
            corr_areas,
            linked_areas: vec![],
            overlays: vec![],
            group: None,
        }
    }

    /// A quad straddling two adjacent area polygons on DIFFERENT layers
    /// (e.g. bridge deck vs approach road) must be split between them by
    /// geometric clipping — not dropped by both. Areas on different layers
    /// don't obstruct each other, matching the real grouped-road scenario.
    #[test]
    fn geometric_clip_splits_quad_spanning_two_areas() {
        // Area A: x=0..5 on layer 0, Area B: x=5..10 on layer 1.
        // Different layers = no mutual obstruction (bridge scenario).
        let area_a = make_area(1, vec![
            V::new(0.0, -3.0), V::new(5.0, -3.0),
            V::new(5.0, 3.0), V::new(0.0, 3.0), V::new(0.0, -3.0),
        ], 0.0, false);
        let area_b = make_area(2, vec![
            V::new(5.0, -3.0), V::new(10.0, -3.0),
            V::new(10.0, 3.0), V::new(5.0, 3.0), V::new(5.0, -3.0),
        ], 1.0, false);
        let areas = vec![area_a, area_b];

        // Quad spanning x=4..6 (crosses the boundary at x=5)
        let quad: [V; 4] = [
            V::new(4.0, -1.0), V::new(6.0, -1.0),
            V::new(6.0, 1.0), V::new(4.0, 1.0),
        ];

        // Clip to area A's surface (layer 0) — should get the x=4..5 part.
        // Area B is on layer 1, so it doesn't obstruct.
        let road_a = make_road(areas[0].outer.clone(), 0.0, vec![0]);
        let clipped_a = clip_quads_to_surface_geometric(vec![quad], &road_a, &areas);
        assert!(!clipped_a.is_empty(), "area A should get the left part of the quad");

        // Clip to area B's surface (layer 1) — should get the x=5..6 part.
        // Area A is on layer 0, so it doesn't obstruct.
        let road_b = make_road(areas[1].outer.clone(), 1.0, vec![1]);
        let clipped_b = clip_quads_to_surface_geometric(vec![quad], &road_b, &areas);
        assert!(!clipped_b.is_empty(), "area B should get the right part of the quad");

        // Verify the split: all vertices in A's result must have x <= 5+eps
        for q in &clipped_a {
            for p in q {
                assert!(p.x <= 5.0 + 1e-6, "area A result has x={} > 5", p.x);
            }
        }
        // All vertices in B's result must have x >= 5-eps
        for q in &clipped_b {
            for p in q {
                assert!(p.x >= 5.0 - 1e-6, "area B result has x={} < 5", p.x);
            }
        }
    }

    /// A quad clipped against a non-convex (L-shaped) surface must not
    /// produce overlapping or inverted triangles. The old triangle fan from
    /// vertex 0 produced artifacts for non-convex results.
    #[test]
    fn geometric_clip_non_convex_surface_no_overlapping_triangles() {
        // L-shaped surface: a rectangle with a bite taken out of the
        // top-right corner.
        let surface = vec![
            V::new(0.0, 0.0), V::new(10.0, 0.0), V::new(10.0, 5.0),
            V::new(5.0, 5.0), V::new(5.0, 10.0), V::new(0.0, 10.0),
            V::new(0.0, 0.0),
        ];
        let road = make_road(surface, 0.0, vec![]);
        let areas: Vec<Area> = vec![];

        // Quad that spans the inner corner of the L (at 5,5).
        // The intersection is non-convex.
        let quad: [V; 4] = [
            V::new(3.0, 3.0), V::new(8.0, 3.0),
            V::new(8.0, 8.0), V::new(3.0, 8.0),
        ];

        let clipped = clip_quads_to_surface_geometric(vec![quad], &road, &areas);
        assert!(!clipped.is_empty(), "should get clipped results");

        // Every emitted triangle must have positive area and must not
        // extend outside the L-shape. Check that no triangle vertex is
        // in the "bite" region (x>5 AND y>5).
        for q in &clipped {
            // Degenerate quad [a,b,c,c] — triangle is (q[0], q[1], q[2])
            let (a, b, c) = (q[0], q[1], q[2]);
            let area = ((b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y)).abs() / 2.0;
            assert!(area > 1e-9, "degenerate triangle: {:?}", q);
            for p in [a, b, c] {
                let in_bite = p.x > 5.0 + 1e-6 && p.y > 5.0 + 1e-6;
                assert!(!in_bite, "triangle vertex ({}, {}) in the L-bite region", p.x, p.y);
            }
        }
    }

    /// Geometric clipping must respect area obstruction — a quad overlapping
    /// a same-layer non-friendly area must be dropped, matching the filter
    /// variant's behavior.
    #[test]
    fn geometric_clip_respects_area_obstruction() {
        let surface = vec![
            V::new(0.0, -3.0), V::new(10.0, -3.0),
            V::new(10.0, 3.0), V::new(0.0, 3.0), V::new(0.0, -3.0),
        ];
        // Road's friendly list is [0], but the obstacle is at index 1.
        let road = make_road(surface, 0.0, vec![0]);

        // Index 0: a dummy friendly area (the road's own area, far away)
        let own_area = make_area(1, vec![
            V::new(100.0, 100.0), V::new(110.0, 100.0),
            V::new(110.0, 110.0), V::new(100.0, 110.0), V::new(100.0, 100.0),
        ], 0.0, false);
        // Index 1: the obstructing area on the same layer, NOT friendly
        let obstacle = make_area(99, vec![
            V::new(4.0, -3.0), V::new(6.0, -3.0),
            V::new(6.0, 3.0), V::new(4.0, 3.0), V::new(4.0, -3.0),
        ], 0.0, false);
        let areas = vec![own_area, obstacle];

        // Quad overlapping the obstacle
        let quad: [V; 4] = [
            V::new(3.0, -1.0), V::new(7.0, -1.0),
            V::new(7.0, 1.0), V::new(3.0, 1.0),
        ];

        let clipped = clip_quads_to_surface_geometric(vec![quad], &road, &areas);
        assert!(clipped.is_empty(), "quad overlapping same-layer obstacle must be dropped");

        // Same quad on a different layer — obstacle is on layer 0, road on layer 1
        let road_layer1 = make_road(road.surface.clone().unwrap(), 1.0, vec![0]);
        let clipped2 = clip_quads_to_surface_geometric(vec![quad], &road_layer1, &areas);
        assert!(!clipped2.is_empty(), "different-layer obstacle must not block");
    }

    /// A quad fully inside the surface and unobstructed must pass through
    /// unchanged (fast path — no triangulation artifacts).
    #[test]
    fn geometric_clip_fast_path_preserves_quad() {
        let surface = vec![
            V::new(0.0, -3.0), V::new(10.0, -3.0),
            V::new(10.0, 3.0), V::new(0.0, 3.0), V::new(0.0, -3.0),
        ];
        let road = make_road(surface, 0.0, vec![]);
        let areas: Vec<Area> = vec![];

        let quad: [V; 4] = [
            V::new(2.0, -1.0), V::new(4.0, -1.0),
            V::new(4.0, 1.0), V::new(2.0, 1.0),
        ];

        let clipped = clip_quads_to_surface_geometric(vec![quad], &road, &areas);
        assert_eq!(clipped.len(), 1, "fast path should return exactly one quad");
        assert_eq!(clipped[0], quad, "fast path must return the quad unchanged");
    }
}
