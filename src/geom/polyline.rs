//! Polyline utilities: length, arc-length parameterization, resampling,
//! tangents, sub-ranges.

use super::{normalize_or_zero, V};

pub fn polyline_len(pts: &[V]) -> f64 {
    pts.windows(2).map(|w| (w[0] - w[1]).norm()).sum()
}

/// Cumulative arc lengths (len == pts.len(), starts at 0).
pub fn arclens(pts: &[V]) -> Vec<f64> {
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

/// Interpolate on segment `seg` at arc length `d` (seg = index such that
/// lens[seg] <= d <= lens[seg+1], or the last segment).
fn seg_point(pts: &[V], lens: &[f64], seg: usize, d: f64) -> V {
    if seg + 1 < pts.len() {
        let seglen = lens[seg + 1] - lens[seg];
        let t = if seglen > 1e-12 {
            (d - lens[seg]) / seglen
        } else {
            0.0
        };
        pts[seg].lerp(&pts[seg + 1], t.clamp(0.0, 1.0))
    } else {
        *pts.last().unwrap()
    }
}

/// Point at arc length `d` along a polyline (`lens` = [`arclens`] of `pts`).
fn point_at_arclen(pts: &[V], lens: &[f64], d: f64) -> V {
    let mut seg = 0;
    while seg + 1 < pts.len() && lens[seg + 1] < d {
        seg += 1;
    }
    seg_point(pts, lens, seg, d)
}

/// Resample a polyline at uniform arc-length spacing `step` (keeping endpoints).
pub fn resample(pts: &[V], step: f64) -> Vec<V> {
    if pts.len() < 2 || step <= 0.0 {
        return pts.to_vec();
    }
    let total = polyline_len(pts);
    let n = ((total / step).floor() as usize).max(1);
    let mut out = Vec::with_capacity(n + 1);
    let mut seg = 0;
    let lens = arclens(pts);
    for i in 0..=n {
        let d = total * (i as f64) / (n as f64);
        while seg + 1 < pts.len() && lens[seg + 1] < d {
            seg += 1;
        }
        out.push(seg_point(pts, &lens, seg, d));
    }
    out
}

/// Tangent (unit) at sample i of a polyline (central difference, skipping
/// duplicate vertices so a zero-length segment cannot zero the tangent).
pub fn tangent_at(pts: &[V], i: usize) -> V {
    let n = pts.len();
    if n < 2 {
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
pub fn point_seg_dist(p: V, a: V, b: V) -> f64 {
    let ab = b - a;
    (p - (a + ab.scale(project_t(p, a, b)))).norm()
}

/// Extract the sub-polyline between arc lengths d0..d1.
pub fn sample_range(pts: &[V], lens: &[f64], d0: f64, d1: f64) -> Vec<V> {
    let mut out = Vec::new();
    out.push(point_at_arclen(pts, lens, d0));
    for i in 1..pts.len() - 1 {
        if lens[i] > d0 && lens[i] < d1 {
            out.push(pts[i]);
        }
    }
    out.push(point_at_arclen(pts, lens, d1));
    out
}

/// Arc-length position of the nearest point of the polyline to `p`
/// (`lens` = [`arclens`] of `pts`).
pub fn arclen_pos(pts: &[V], lens: &[f64], p: V) -> f64 {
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
            best_s = lens[i] + t * ab.norm();
        }
    }
    best_s
}

/// Smallest arc-length position (along `line`, with `lens` = [`arclens`] of
/// `line`) of any point of `part` — used to order clipped parts along the
/// original line.
pub fn first_pos_on_line(part: &[V], line: &[V], lens: &[f64]) -> f64 {
    part.iter()
        .map(|&p| arclen_pos(line, lens, p))
        .fold(f64::INFINITY, f64::min)
}

/// Index of the polyline vertex nearest to `p`.
pub fn nearest_idx(pts: &[V], p: V) -> usize {
    let mut bi = 0;
    let mut bd = f64::INFINITY;
    for (i, q) in pts.iter().enumerate() {
        let d = (q - p).norm();
        if d < bd {
            bd = d;
            bi = i;
        }
    }
    bi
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
        let lens = arclens(&line);
        assert_eq!(lens, vec![0.0, 5.0, 15.0]);
        assert_eq!(polyline_len(&line), 15.0);
        let r = resample(&line, 5.0);
        assert_eq!(r.len(), 4);
        assert_eq!(r[1], V::new(3.0, 4.0));
        let mid = point_at_arclen(&line, &lens, 10.0);
        assert_eq!(mid, V::new(3.0, 9.0));
        let sr = sample_range(&line, &lens, 5.0, 15.0);
        assert_eq!(sr.first(), Some(&V::new(3.0, 4.0)));
        assert_eq!(sr.last(), Some(&V::new(3.0, 14.0)));
    }
}
