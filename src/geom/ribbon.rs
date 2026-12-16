//! Ribbon/quad construction from polylines: offsets, extrusion, quad strips,
//! dashed ribbons.

use clipper2_rust::{ClipperOffset, EndType, JoinType, Path64, Paths64};

use super::polyline::{cumulative_arclengths, polyline_len, sample_range, tangent_at};
use super::predicate::{ensure_ccw, ensure_cw, hole_parents, ring_depths, signed_area};
use super::{from_pt64, left_normal, to_pt64, V, I64_SCALE};

/// Offset a polyline to the left by `dist` (per-vertex averaged normals).
pub fn offset_polyline(pts: &[V], dist: f64) -> Vec<V> {
    let n = pts.len();
    if n < 2 {
        return pts.to_vec();
    }
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let t = tangent_at(pts, i);
        let normal = left_normal(t);
        out.push(pts[i] + normal.scale(dist));
    }
    out
}

/// Extrude a polyline into a closed ring of the given total width, via
/// Clipper2's open-path offset (butt caps, miter joins at the default
/// limit). Returns the outer ring plus any hole rings. A CLOSED input path
/// (first == last point, e.g. a roundabout mapped as a closed way) offsets
/// as a polygon and yields an inner offset ring as well — the extruded
/// surface is then a band (annulus) around the centerline, not a filled
/// disk. Open input yields a single ring with no holes; at very tight bends
/// the offset can split the ribbon, and only the largest piece is kept.
/// Empty outer for non-positive width; per-vertex normal offsets for
/// degenerate input (fewer than 2 points).
pub fn extrude_ring(pts: &[V], width: f64) -> (Vec<V>, Vec<Vec<V>>) {
    if width <= 0.0 {
        return (Vec::new(), Vec::new());
    }
    if pts.len() < 2 {
        return (extrude_ring_naive(pts, width), Vec::new());
    }
    let path: Path64 = pts.iter().map(|&p| to_pt64(p)).collect();
    let mut off = ClipperOffset::new_default();
    off.add_path(&path, JoinType::Miter, EndType::Butt);
    let mut out: Paths64 = Vec::new();
    off.execute(width / 2.0 * I64_SCALE, &mut out);
    let mut rings: Vec<Vec<V>> = out
        .into_iter()
        .map(|p| p.into_iter().map(from_pt64).collect::<Vec<V>>())
        .filter(|r| r.len() >= 3)
        .collect();
    if rings.is_empty() {
        return (Vec::new(), Vec::new());
    }
    let area_of = |i: usize| signed_area(&rings[i]).abs();
    let closed = pts.len() >= 3 && pts.first() == pts.last();
    let (outer_idx, holes) = if closed && rings.len() > 1 {
        // closed input: group the offset rings by containment depth —
        // even depth = outer ring, odd depth = hole of the nearest outer
        // ancestor (the inner offset ring of a roundabout band)
        let parents = hole_parents(&rings);
        let depth = ring_depths(&parents);
        let outer_idx = (0..rings.len())
            .filter(|&i| depth[i] % 2 == 0)
            .max_by(|&a, &b| area_of(a).total_cmp(&area_of(b)))
            .unwrap();
        let mut holes = Vec::new();
        for i in 0..rings.len() {
            if depth[i] % 2 == 1 {
                // Walk up to the nearest even-depth ancestor and attach the
                // ring as a hole only when that ancestor is the kept outer
                // ring. In well-formed nesting the immediate parent is already
                // even-depth (depth = parent depth + 1); the walk also covers
                // depth skips from degenerate/cyclic parent chains, which
                // ring_depths breaks deterministically. Same pattern as
                // geom::clip::boolean_op.
                let mut p = parents[i];
                while let Some(pi) = p {
                    if depth[pi] % 2 == 0 {
                        if pi == outer_idx {
                            holes.push(ensure_cw(std::mem::take(&mut rings[i])));
                        }
                        break;
                    }
                    p = parents[pi];
                }
            }
        }
        (outer_idx, holes)
    } else {
        (
            (0..rings.len())
                .max_by(|&a, &b| area_of(a).total_cmp(&area_of(b)))
                .unwrap(),
            Vec::new(),
        )
    };
    let mut ring = ensure_ccw(std::mem::take(&mut rings[outer_idx]));
    if ring.first() != ring.last() {
        ring.push(ring[0]);
    }
    (ring, holes)
}

/// Per-vertex-normal extrusion (old implementation); used only for
/// degenerate input (fewer than 2 points).
fn extrude_ring_naive(pts: &[V], width: f64) -> Vec<V> {
    let left = offset_polyline(pts, width / 2.0);
    let right = offset_polyline(pts, -width / 2.0);
    let mut ring = left;
    ring.extend(right.iter().rev());
    if let Some(&f) = ring.first() {
        ring.push(f);
    }
    ring
}

/// Build a ribbon (quad strip) between two same-length polylines.
pub fn strip_quads(a: &[V], b: &[V]) -> Vec<[V; 4]> {
    let n = a.len().min(b.len());
    let mut out = Vec::with_capacity(n.saturating_sub(1));
    for i in 0..n.saturating_sub(1) {
        out.push([a[i], a[i + 1], b[i + 1], b[i]]);
    }
    out
}

/// Build a ribbon of constant `width` around a polyline (as quad strip).
pub fn ribbon_quads(pts: &[V], width: f64) -> Vec<[V; 4]> {
    let left = offset_polyline(pts, width / 2.0);
    let right = offset_polyline(pts, -width / 2.0);
    strip_quads(&left, &right)
}

/// Ribbon quads along a polyline with SHARED vertices at the joints: adjacent
/// quads use the same corner points (per-vertex averaged normals), so there
/// are no gaps at bends — the quads per edge are parallelograms there, not
/// rectangles. Each quad is additionally subdivided into pieces of at most
/// `max_len` along the strip (sharing edges), for per-quad clipping tests.
pub fn ribbon_quads_subdivided(pts: &[V], width: f64, max_len: f64) -> Vec<[V; 4]> {
    let left = offset_polyline(pts, width / 2.0);
    let right = offset_polyline(pts, -width / 2.0);
    let mut out = Vec::new();
    for q in strip_quads(&left, &right) {
        let [a, b, c, d] = q;
        // quad (a, b, c, d) = (left_i, left_{i+1}, right_{i+1}, right_i);
        // subdivide along the strip direction a->b / d->c
        let len = (a - b).norm().max((d - c).norm());
        let n = if max_len > 0.0 {
            ((len / max_len).ceil() as usize).max(1)
        } else {
            1
        };
        for i in 0..n {
            let t0 = i as f64 / n as f64;
            let t1 = (i + 1) as f64 / n as f64;
            out.push([a.lerp(&b, t0), a.lerp(&b, t1), d.lerp(&c, t1), d.lerp(&c, t0)]);
        }
    }
    out
}

/// Dashed ribbon: yields quads for each dash along the polyline.
pub fn dash_quads(pts: &[V], width: f64, dash: f64, gap: f64) -> Vec<[V; 4]> {
    let mut out = Vec::new();
    // the dash period must be positive and bounded away from zero: a negative
    // gap or a sub-nanometer period would advance the loop by ~nothing and
    // spin effectively forever
    if pts.len() < 2 || dash <= 0.0 || dash + gap < 1e-6 {
        return out;
    }
    let arclengths = cumulative_arclengths(pts);
    let Some(&total) = arclengths.last() else {
        crate::diag::error("dash_quads: no arc lengths for a polyline with >= 2 points");
        return out;
    };
    let mut d = 0.0;
    while d < total - 1e-9 {
        let seg = sample_range(pts, &arclengths, d, (d + dash).min(total));
        if seg.len() >= 2 && polyline_len(&seg) > 1e-6 {
            out.extend(ribbon_quads(&seg, width));
        }
        d += dash + gap;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn extrude() {
        let line = vec![V::new(0.0, 0.0), V::new(10.0, 0.0)];
        let (ring, holes) = extrude_ring(&line, 4.0);
        assert!((signed_area(&ring).abs() - 40.0).abs() < 1e-6);
        assert!(holes.is_empty(), "open path extrudes without holes");
        // closed ring, CCW
        assert_eq!(ring.first(), ring.last());
        assert!(signed_area(&ring) > 0.0);
    }

    #[test]
    fn extrude_bend() {
        // 90-degree bend: still a single closed CCW ring; with miter joins the
        // stroke area is leg1 (10x4) + leg2 (4x12) - overlap (2x4) = 80
        // (the old per-vertex-normal version gave ~68 at the corner).
        let line = vec![V::new(0.0, 0.0), V::new(10.0, 0.0), V::new(10.0, 10.0)];
        let (ring, holes) = extrude_ring(&line, 4.0);
        assert_eq!(ring.first(), ring.last());
        assert!(holes.is_empty(), "open path extrudes without holes");
        let a = signed_area(&ring);
        assert!((a - 80.0).abs() < 1e-6, "area {a}");
    }

    #[test]
    fn extrude_closed_ring_is_a_band() {
        // a closed circle (first == last, like a roundabout mapped as a
        // closed way) must extrude to a BAND (outer ring + inner hole),
        // not a filled disk that covers whatever lies inside the loop
        let n = 40;
        let mut circle: Vec<V> = (0..n)
            .map(|i| {
                let a = i as f64 / n as f64 * std::f64::consts::TAU;
                V::new(100.0 * a.cos(), 100.0 * a.sin())
            })
            .collect();
        circle.push(circle[0]);
        let (outer, holes) = extrude_ring(&circle, 6.0);
        assert_eq!(holes.len(), 1, "closed ring extrudes with its inner hole: {holes:?}");
        // band area = pi * (103^2 - 97^2); a filled disk would be pi * 103^2
        let band: f64 = signed_area(&outer).abs() - holes.iter().map(|h| signed_area(h).abs()).sum::<f64>();
        let expected = std::f64::consts::PI * (103f64.powi(2) - 97f64.powi(2));
        assert!((band - expected).abs() < expected * 0.01, "band area {band} vs {expected}");
        // the center is inside the outer ring but excluded by the hole
        let c = V::new(0.0, 0.0);
        assert!(!crate::geom::point_in_poly(c, &outer, &holes));
        assert!(crate::geom::point_in_ring(c, &outer));
    }

    #[test]
    fn dash_quads_count() {
        let line = vec![V::new(0.0, 0.0), V::new(20.0, 0.0)];
        let q = dash_quads(&line, 1.0, 3.0, 3.0);
        // dashes at [0,3],[6,9],[12,15],[18,20] -> 4 dashes, each 1 quad
        assert_eq!(q.len(), 4);
    }

    #[test]
    fn subdivided_ribbon_shares_vertices_no_gaps() {
        // a bent polyline: adjacent quads must share their corner vertices
        // exactly (no wedge gap at the bend) — the per-edge shapes are
        // parallelograms, not independent rectangles
        let line = vec![V::new(0.0, 0.0), V::new(10.0, 0.0), V::new(10.0, 10.0)];
        let q = ribbon_quads_subdivided(&line, 2.0, 0.5);
        assert!(q.len() > 4, "subdivided into <= 0.5 m pieces: {}", q.len());
        for w in q.windows(2) {
            // quad (a,b,c,d): next quad starts at the same b / ends at same c
            assert_eq!(w[0][1], w[1][0], "shared vertex a/b at joint");
            assert_eq!(w[0][2], w[1][3], "shared vertex c/d at joint");
        }
        // straight line: every piece is 0.5 m long
        let straight = vec![V::new(0.0, 0.0), V::new(3.0, 0.0)];
        let q = ribbon_quads_subdivided(&straight, 2.0, 0.5);
        assert_eq!(q.len(), 6);
        for quad in &q {
            let len = (quad[0] - quad[1]).norm();
            assert!((len - 0.5).abs() < 1e-9, "piece len {len}");
            // width preserved
            assert!(((quad[0] - quad[3]).norm() - 2.0).abs() < 1e-9);
        }
    }
}
