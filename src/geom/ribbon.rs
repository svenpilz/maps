//! Ribbon/quad construction from polylines: offsets, extrusion, quad strips,
//! dashed ribbons.

use clipper2_rust::{ClipperOffset, EndType, JoinType, Path64, Paths64};

use super::polyline::{arclens, polyline_len, sample_range, tangent_at};
use super::predicate::{ensure_ccw, signed_area};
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
        let nl = left_normal(t);
        out.push(pts[i] + nl.scale(dist));
    }
    out
}

/// Debug escape hatch: `MAPS_NAIVE_EXTRUDE` forces the per-vertex-normal
/// extrusion (evaluated once per process).
fn naive_extrude_enabled() -> bool {
    static ENABLED: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ENABLED.get_or_init(|| std::env::var_os("MAPS_NAIVE_EXTRUDE").is_some())
}

/// Extrude a polyline into a closed ring of the given total width, via
/// Clipper2's open-path offset (butt caps, miter joins at the default
/// limit). Falls back to per-vertex normal offsets for degenerate input.
pub fn extrude_ring(pts: &[V], width: f64) -> Vec<V> {
    if pts.len() < 2 || width <= 0.0 || naive_extrude_enabled() {
        return extrude_ring_naive(pts, width);
    }
    let path: Path64 = pts.iter().map(|&p| to_pt64(p)).collect();
    let mut off = ClipperOffset::new_default();
    off.add_path(&path, JoinType::Miter, EndType::Butt);
    let mut out: Paths64 = Vec::new();
    off.execute(width / 2.0 * I64_SCALE, &mut out);
    // at very tight bends the offset can split the ribbon; keep the largest part
    let mut best: Option<Vec<V>> = None;
    for p in out {
        let ring: Vec<V> = p.into_iter().map(from_pt64).collect();
        if best.as_ref().is_none_or(|b| signed_area(&ring).abs() > signed_area(b).abs()) {
            best = Some(ring);
        }
    }
    let mut ring = ensure_ccw(best.unwrap_or_default());
    if ring.len() >= 2 && ring.first() != ring.last() {
        ring.push(ring[0]);
    }
    ring
}

/// Per-vertex-normal extrusion (old implementation); used only for
/// degenerate input (fewer than 2 points or non-positive width).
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

/// Convert `(V, V, V, V)` quad tuples to `[V; 4]` arrays (the shape store's
/// quad type).
pub fn quads4<I: IntoIterator<Item = (V, V, V, V)>>(quads: I) -> Vec<[V; 4]> {
    quads.into_iter().map(|(a, b, c, d)| [a, b, c, d]).collect()
}

/// Build a ribbon (quad strip) between two same-length polylines.
pub fn strip_quads(a: &[V], b: &[V]) -> Vec<(V, V, V, V)> {
    let n = a.len().min(b.len());
    let mut out = Vec::with_capacity(n.saturating_sub(1));
    for i in 0..n.saturating_sub(1) {
        out.push((a[i], a[i + 1], b[i + 1], b[i]));
    }
    out
}

/// Build a ribbon of constant `width` around a polyline (as quad strip).
pub fn ribbon_quads(pts: &[V], width: f64) -> Vec<(V, V, V, V)> {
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
    for (a, b, c, d) in strip_quads(&left, &right) {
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
pub fn dash_quads(pts: &[V], width: f64, dash: f64, gap: f64) -> Vec<(V, V, V, V)> {
    let mut out = Vec::new();
    if pts.len() < 2 || dash <= 0.0 {
        return out;
    }
    let lens = arclens(pts);
    let total = *lens.last().unwrap();
    let mut d = 0.0;
    while d < total - 1e-9 {
        let seg = sample_range(pts, &lens, d, (d + dash).min(total));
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
        let ring = extrude_ring(&line, 4.0);
        assert!((signed_area(&ring).abs() - 40.0).abs() < 1e-6);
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
        let ring = extrude_ring(&line, 4.0);
        assert_eq!(ring.first(), ring.last());
        let a = signed_area(&ring);
        assert!((a - 80.0).abs() < 1e-6, "area {a}");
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
