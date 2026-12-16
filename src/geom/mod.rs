//! 2D geometry in tile-local web-mercator meters (f64).
//!
//! One semantic feature per module:
//! - `V` (below) — the 2D vector type (= `nalgebra::Vector2<f64>`), plus the
//!   domain helpers [`normalize_or_zero`] / [`left_normal`]
//! - [`polyline`]   — length / arc-length / resample / tangent / sub-ranges
//! - [`edge`]       — precomputed ring edges for the hot clip/ray loops
//! - [`predicate`]  — area, point-in-polygon, segment intersection, overlap, bbox
//! - [`clip`]       — polyline clipped to a polygon (via `clipper2-rust`)
//! - [`ribbon`]     — offset / extrude / quad strips / dashes
//! - [`ray`]        — ray vs ring / union of polygons
//! - [`filter`]     — median / moving-average / percentile filters for 1D profiles
//! - [`triangulate`]— polygon-with-holes triangulation via the `earcutr` crate

mod clip;
mod edge;
mod filter;
mod polyline;
mod predicate;
mod ray;
mod ribbon;
mod triangulate;

pub use clip::{
    clip_polyline_to_poly, clip_polyline_to_poly_first, clip_polyline_to_poly_inflated,
    intersect_poly, project_to_line, subtract_area_polys, subtract_polys, ClipPolygon,
};
pub use filter::{clamp_percentile, median_filter, moving_average};
pub use polyline::{arclen_pos, cumulative_arclengths, first_pos_on_line, nearest_idx, point_seg_dist, polyline_len, resample, sample_range, tangent_at};
pub use predicate::{
    bboxes_overlap, ensure_ccw, ensure_cw, point_in_poly, point_in_ring, polys_overlap,
    ring_bbox, signed_area,
};
pub use ray::{ray_exit_union, ray_ring};
pub use ribbon::{dash_quads, extrude_ring, offset_polyline, ribbon_quads, ribbon_quads_subdivided, strip_quads};
pub use triangulate::triangulate;

/// 2D vector in tile-local web-mercator meters (f64).
pub type V = nalgebra::Vector2<f64>;

/// Unit vector of `v`; `V::zeros()` for (near-)zero input (norm <= 1e-12).
#[inline]
pub fn normalize_or_zero(v: V) -> V {
    v.try_normalize(1e-12).unwrap_or_else(V::zeros)
}

/// Left normal of a direction vector: (-y, x).
#[inline]
pub fn left_normal(v: V) -> V {
    V::new(-v.y, v.x)
}

/// Scale factor for converting tile-local meter coordinates to the i64
/// coordinates used by `clipper2-rust` (Clipper64/ClipperOffset):
/// 1e-12 m quantization — small enough that points lying exactly on a
/// polygon edge keep `point_in_ring`'s 1e-9 boundary detection after the
/// round-trip (|cross| error ~ edge_len * 1e-12). Tile-local coords
/// (< ~1e5 m) * 1e12 fit comfortably in i64.
pub(crate) const I64_SCALE: f64 = 1e12;

/// Quantize a world-space point (meters) to the clipper2 i64 grid.
#[inline]
pub(crate) fn to_pt64(p: V) -> clipper2_rust::Point64 {
    clipper2_rust::Point64::new((p.x * I64_SCALE).round() as i64, (p.y * I64_SCALE).round() as i64)
}

/// Dequantize a clipper2 grid point back to world coordinates (meters).
#[inline]
pub(crate) fn from_pt64(q: clipper2_rust::Point64) -> V {
    V::new(q.x as f64 / I64_SCALE, q.y as f64 / I64_SCALE)
}

pub(crate) use edge::ring_edges;
pub(crate) use predicate::{hole_parents, ring_depths};
pub(crate) use ray::ray_edges;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nalgebra_backed_ops() {
        let a = V::new(3.0, 4.0);
        let b = V::new(1.0, -2.0);
        assert_eq!((a + b), V::new(4.0, 2.0));
        assert_eq!((a - b), V::new(2.0, 6.0));
        assert_eq!(a.scale(2.0), V::new(6.0, 8.0));
        assert_eq!(a.dot(&b), -5.0);
        assert_eq!(a.perp(&b), 3.0 * -2.0 - 4.0 * 1.0);
        assert_eq!(a.norm(), 5.0);
        assert_eq!((a - b).norm(), (2.0f64 * 2.0 + 6.0 * 6.0).sqrt());
        let n = normalize_or_zero(a);
        assert!((n.x - 0.6).abs() < 1e-12 && (n.y - 0.8).abs() < 1e-12);
        assert_eq!(normalize_or_zero(V::zeros()), V::zeros());
        assert_eq!(left_normal(V::new(1.0, 0.0)), V::new(0.0, 1.0));
        assert_eq!(a.lerp(&b, 0.5), V::new(2.0, 1.0));
        assert_eq!(V::default(), V::zeros());
    }
}
