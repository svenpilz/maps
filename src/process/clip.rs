//! Marking-quad clipping helpers shared by lanes / crossings / signals: a quad
//! is kept when it lies inside the road surface polygon and does not overlap
//! another area on the same OSM layer.

use super::model::{Area, Road};
use crate::geom::{bboxes_overlap, point_in_poly, polys_overlap, ring_bbox, V};

/// Bbox of a quad as (min, max) (`ring_bbox` works on any vertex slice; a
/// quad always has 4 vertices, so this is always Some).
fn quad_bbox(q: &[V; 4]) -> (V, V) {
    ring_bbox(q).unwrap_or_default()
}

/// All 9 bilinear sample points of the quad lie inside the surface polygon.
/// `rbb` (bbox of the ring) enables a cheap reject before the 9 point tests.
fn quad_inside_ring(q: &[V; 4], rbb: Option<(V, V)>, ring: &[V], holes: &[Vec<V>]) -> bool {
    if let Some(bb) = rbb {
        if !bboxes_overlap(quad_bbox(q), bb) {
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
pub(crate) fn quad_overlaps_ring(q: &[V; 4], ring: &[V], rbb: Option<(V, V)>) -> bool {
    if let Some(rbb) = rbb {
        if !bboxes_overlap(quad_bbox(q), rbb) {
            return false;
        }
    }
    let mut qr = q.to_vec();
    qr.push(q[0]);
    let mut ar = ring.to_vec();
    if ar.first() != ar.last() {
        ar.push(ar[0]);
    }
    polys_overlap(&qr, &ar)
}

/// Does the quad properly overlap an area polygon (edge crossing or a
/// vertex strictly inside — mere boundary touching does not count)?
fn quad_overlaps_area(q: &[V; 4], a: &Area) -> bool {
    quad_overlaps_ring(q, &a.outer, a.bb)
}

/// Does the quad overlap any of the road's footway/cycleway overlay strips on
/// the same OSM layer (connected without a crossing node — the footway is
/// on the ground there, the road's markings must not render above it)?
pub(crate) fn quad_overlaps_overlays(
    q: &[V; 4],
    overlays: &[(Vec<V>, f64)],
    overlay_bbs: &[Option<(V, V)>],
    road_layer: f64,
) -> bool {
    overlays
        .iter()
        .zip(overlay_bbs)
        .any(|((ring, layer), bb)| *layer == road_layer && quad_overlaps_ring(q, ring, *bb))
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
    rbb: Option<(V, V)>,
    ring: &[V],
    holes: &[Vec<V>],
    friendly: &[usize],
    road_layer: f64,
    areas: &[Area],
) -> bool {
    quad_inside_ring(q, rbb, ring, holes) && !quad_obstructed(q, friendly, road_layer, areas)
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
    match own_area {
        Some(ai) => !quad_patch_obstructed(q, &[ai], road_layer, areas),
        None => !quad_patch_obstructed(q, &[], road_layer, areas),
    }
}

pub(crate) fn clip_quads_to_surface(quads: Vec<[V; 4]>, r: &Road, areas: &[Area]) -> Vec<[V; 4]> {
    let Some(ring) = &r.surface else { return quads };
    let holes = &r.surface_holes;
    let rbb = ring_bbox(ring);
    let friendly = &r.corr_areas;
    let overlays = &r.overlays;
    let overlay_bbs: Vec<Option<(V, V)>> = overlays.iter().map(|(ring, _)| ring_bbox(ring)).collect();
    quads
        .into_iter()
        .filter(|q| {
            quad_on_road(q, rbb, ring, holes, friendly, r.layer, areas)
                && !quad_overlaps_overlays(q, overlays, &overlay_bbs, r.layer)
        })
        .collect()
}
