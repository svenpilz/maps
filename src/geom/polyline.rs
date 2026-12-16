//! Polyline utilities: length, arc-length parameterization, resampling,
//! tangents, sub-ranges.

use super::{normalize_or_zero, V};

#[inline]
pub fn polyline_len(pts: &[V]) -> f64 {
    pts.windows(2).map(|w| (w[0] - w[1]).norm()).sum()
}

/// Cumulative arc lengths (len == pts.len(), starts at 0).
pub fn cumulative_arclengths(pts: &[V]) -> Vec<f64> {
    let mut out = Vec::with_capacity(pts.len());
    let mut acc = 0.0;
    for w in pts.windows(2) {
        out.push(acc);
        acc += (w[0] - w[1]).norm();
    }
    if !pts.is_empty() {
        out.push(acc);
    }
    out
}

/// Interpolate on segment `segment` at arc length `d` (segment = index such that
/// arclengths[segment] <= d <= arclengths[segment+1], or the last segment).
fn segment_point(pts: &[V], arclengths: &[f64], segment: usize, d: f64) -> V {
    if pts.is_empty() {
        return V::zeros();
    }
    if segment + 1 < pts.len() {
        let segment_len = arclengths[segment + 1] - arclengths[segment];
        let t = if segment_len > 1e-12 {
            (d - arclengths[segment]) / segment_len
        } else {
            0.0
        };
        pts[segment].lerp(&pts[segment + 1], t.clamp(0.0, 1.0))
    } else {
        // pts is non-empty here (the early return above handles the empty
        // case); the default is a defensive fallback only
        pts.last().copied().unwrap_or_default()
    }
}

/// Point at arc length `d` along a polyline (`arclengths` = [`cumulative_arclengths`] of `pts`).
fn point_at_arclen(pts: &[V], arclengths: &[f64], d: f64) -> V {
    let mut segment = 0;
    while segment + 1 < pts.len() && arclengths[segment + 1] < d {
        segment += 1;
    }
    segment_point(pts, arclengths, segment, d)
}

/// Resample a polyline at uniform arc-length spacing `step` (keeping
/// endpoints). The sample count is rounded UP (spacing <= `step`), so dense
/// sampling requests are never under-sampled by up to 2x.
pub fn resample(pts: &[V], step: f64) -> Vec<V> {
    if pts.len() < 2 || step <= 0.0 {
        return pts.to_vec();
    }
    let total = polyline_len(pts);
    // cap guards against a near-zero `step` allocating an unbounded vector
    let n = ((total / step).ceil() as usize).clamp(1, 1_000_000);
    let mut out = Vec::with_capacity(n + 1);
    let mut segment = 0;
    let arclengths = cumulative_arclengths(pts);
    for i in 0..=n {
        let d = total * (i as f64) / (n as f64);
        while segment + 1 < pts.len() && arclengths[segment + 1] < d {
            segment += 1;
        }
        out.push(segment_point(pts, &arclengths, segment, d));
    }
    out
}

/// Tangent (unit) at sample i of a polyline (central difference, skipping
/// duplicate vertices so a zero-length segment cannot zero the tangent).
#[inline]
pub fn tangent_at(pts: &[V], i: usize) -> V {
    let n = pts.len();
    if n < 2 {
        return V::new(1.0, 0.0);
    }
    if i >= n {
        debug_assert!(false, "tangent_at: index {i} out of range for a polyline of {n} points");
        crate::diag::error(&format!(
            "tangent_at: index {i} out of range for a polyline of {n} points; using a default tangent"
        ));
        return V::new(1.0, 0.0);
    }
    let p = pts[i];
    let mut a = i;
    while a > 0 && (pts[a] - p).norm() <= 1e-12 {
        a -= 1;
    }
    let mut b = i;
    while b + 1 < n && (pts[b] - p).norm() <= 1e-12 {
        b += 1;
    }
    normalize_or_zero(pts[b] - pts[a])
}

/// Clamped projection parameter of `p` onto segment a-b (0 on degenerate
/// segments, guarded at |ab| < 1e-6).
fn project_t(p: V, a: V, b: V) -> f64 {
    let ab = b - a;
    let l2 = ab.dot(&ab);
    if l2 > 1e-12 {
        ((p - a).dot(&ab) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    }
}

/// Distance from point `p` to the segment a-b.
#[inline]
pub fn point_seg_dist(p: V, a: V, b: V) -> f64 {
    let ab = b - a;
    (p - (a + ab.scale(project_t(p, a, b)))).norm()
}

/// Extract the sub-polyline between arc lengths d0..d1.
/// Reversed bounds (d0 > d1) are reported to the console and swapped —
/// panicking here would take down the whole tile render over one bad
/// marking.
pub fn sample_range(pts: &[V], arclengths: &[f64], d0: f64, d1: f64) -> Vec<V> {
    let (d0, d1) = if d0 <= d1 {
        (d0, d1)
    } else {
        debug_assert!(false, "sample_range: reversed bounds d0 ({d0}) > d1 ({d1})");
        crate::diag::error(&format!(
            "sample_range: reversed bounds d0 ({d0}) > d1 ({d1}); swapping them"
        ));
        (d1, d0)
    };
    if pts.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::new();
    out.push(point_at_arclen(pts, arclengths, d0));
    for i in 1..pts.len().saturating_sub(1) {
        if arclengths[i] > d0 && arclengths[i] < d1 {
            out.push(pts[i]);
        }
    }
    out.push(point_at_arclen(pts, arclengths, d1));
    out
}

/// Arc-length position of the nearest point of the polyline to `p`
/// (`arclengths` = [`cumulative_arclengths`] of `pts`).
pub fn arclen_pos(pts: &[V], arclengths: &[f64], p: V) -> f64 {
    let mut best_d = f64::MAX;
    let mut best_s = 0.0;
    for i in 0..pts.len().saturating_sub(1) {
        let a = pts[i];
        let b = pts[i + 1];
        let ab = b - a;
        let t = project_t(p, a, b);
        let d = (p - (a + ab.scale(t))).norm();
        if d < best_d {
            best_d = d;
            best_s = arclengths[i] + t * ab.norm();
        }
    }
    best_s
}

/// Smallest arc-length position (along `line`, with `arclengths` = [`cumulative_arclengths`] of
/// `line`) of any point of `part` — used to order clipped parts along the
/// original line.
pub fn first_pos_on_line(part: &[V], line: &[V], arclengths: &[f64]) -> f64 {
    part.iter()
        .map(|&p| arclen_pos(line, arclengths, p))
        .fold(f64::INFINITY, f64::min)
}

/// Index of the polyline vertex nearest to `p`.
///
/// # Panics
/// Panics on an empty polyline — every caller passes a road's points, which
/// are guaranteed non-empty at construction (`collect_ways` requires
/// `pts.len() >= 2`). Returning a bogus index 0 here would silently corrupt
/// geometry; a panic is caught by the tile processor's `catch_unwind` and
/// turned into an empty tile, which is the correct failure mode for a
/// programming error.
#[inline]
pub fn nearest_idx(pts: &[V], p: V) -> usize {
    assert!(!pts.is_empty(), "nearest_idx: empty polyline");
    let mut best_index = 0;
    let mut best_dist = f64::INFINITY;
    for (i, q) in pts.iter().enumerate() {
        let d = (q - p).norm_squared();
        if d < best_dist {
            best_dist = d;
            best_index = i;
        }
    }
    best_index
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tangent_skips_duplicate_vertices() {
        // a zero-length segment (duplicate vertex) must not zero the tangent
        let line = vec![V::new(0.0, 0.0), V::new(10.0, 0.0), V::new(10.0, 0.0)];
        let t = tangent_at(&line, 2);
        assert!((t.x - 1.0).abs() < 1e-12 && t.y.abs() < 1e-12, "tangent {t:?}");
        let line = vec![V::new(0.0, 0.0), V::new(0.0, 0.0), V::new(10.0, 0.0)];
        let t = tangent_at(&line, 0);
        assert!((t.x - 1.0).abs() < 1e-12 && t.y.abs() < 1e-12, "tangent {t:?}");
    }

    #[test]
    fn arclen_and_resample() {
        let line = vec![V::new(0.0, 0.0), V::new(3.0, 4.0), V::new(3.0, 14.0)];
        let arclengths = cumulative_arclengths(&line);
        assert_eq!(arclengths, vec![0.0, 5.0, 15.0]);
        assert_eq!(polyline_len(&line), 15.0);
        let r = resample(&line, 5.0);
        assert_eq!(r.len(), 4);
        assert_eq!(r[1], V::new(3.0, 4.0));
        let mid = point_at_arclen(&line, &arclengths, 10.0);
        assert_eq!(mid, V::new(3.0, 9.0));
        let sr = sample_range(&line, &arclengths, 5.0, 15.0);
        assert_eq!(sr.first(), Some(&V::new(3.0, 4.0)));
        assert_eq!(sr.last(), Some(&V::new(3.0, 14.0)));
        // sample count rounded up: a 14 m line at step 5 must be 3 spans of
        // 4.67 m (spacing <= step), not 2 spans of 7 m
        let r = resample(&[V::new(0.0, 0.0), V::new(14.0, 0.0)], 5.0);
        assert_eq!(r.len(), 4);
        assert!((r[1].x - r[0].x) <= 5.0 + 1e-9);
    }
}
