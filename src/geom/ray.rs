//! Ray casting against rings / unions of polygons.

use super::edge::{ring_edges, Edge};
use super::V;

/// Ray from p along direction dir; distance to first intersection with ring
/// (None if no hit in forward direction). Works for open and closed rings
/// (the closing edge last->first is included; degenerate edges are skipped).
pub fn ray_ring(p: V, dir: V, ring: &[V]) -> Option<f64> {
    ray_edges(p, dir, &ring_edges(ring))
}

/// Distance along the ray from `p` in direction `r` (`rlen` = |r|, converting
/// the segment parameter to meters) to its intersection with edge `e` — Some
/// when the ray hits the segment in forward direction (t, u in [0, 1]).
fn ray_hit(p: V, r: V, rlen: f64, e: &Edge) -> Option<f64> {
    let denom = r.perp(&e.d);
    if denom.abs() < 1e-12 {
        return None; // parallel
    }
    let qp = e.a - p;
    let t = qp.perp(&e.d) / denom;
    let u = qp.perp(&r) / denom;
    if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
        let dist = t * rlen;
        if dist > 0.0 {
            return Some(dist);
        }
    }
    None
}

/// The ray as a very long segment; `rlen` converts the segment parameter to
/// meters.
fn long_ray(dir: V) -> (V, f64) {
    let r = dir.scale(1e9);
    let rlen = r.norm();
    (r, rlen)
}

/// Same as [`ray_ring`], but over precomputed edges (for hot loops that cast
/// many rays against the same ring).
pub(crate) fn ray_edges(p: V, dir: V, edges: &[Edge]) -> Option<f64> {
    let (r, rlen) = long_ray(dir);
    edges
        .iter()
        .filter_map(|e| ray_hit(p, r, rlen, e))
        .filter(|&d| d > 1e-9)
        .min_by(f64::total_cmp)
}

/// Ray from `p` along `dir`; distance to where the ray *exits* the union of
/// the given polygons (outer ring + holes each). Returns None when the ray
/// starts outside the union or never exits it.
///
/// Each polygon's inside/outside state is tracked independently: at each
/// crossing distance, every polygon with an odd number of edges at that
/// distance toggles its state. The union exit is the first distance after
/// which ALL polygons are outside — a single global parity toggle would be
/// wrong for overlapping polygons (exiting one polygon while still inside
/// another must not count as exiting the union).
pub fn ray_exit_union(p: V, dir: V, polys: &[(&[V], &[Vec<V>])]) -> Option<f64> {
    let (r, rlen) = long_ray(dir);
    // Per-polygon inside state at the ray origin.
    let mut inside: Vec<bool> = polys
        .iter()
        .map(|(o, h)| super::point_in_poly(p, o, h))
        .collect();
    if !inside.iter().any(|&b| b) {
        return None;
    }
    // Collect (distance, polygon_index) for every edge crossing.
    let mut crossings: Vec<(f64, usize)> = Vec::new();
    for (pi, (outer, holes)) in polys.iter().enumerate() {
        for ring in std::iter::once(*outer).chain(holes.iter().map(|h| h.as_slice())) {
            for e in ring_edges(ring) {
                if let Some(dist) = ray_hit(p, r, rlen, &e).filter(|&d| d > 1e-6) {
                    crossings.push((dist, pi));
                }
            }
        }
    }
    crossings.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut i = 0;
    while i < crossings.len() {
        // Group crossings at (nearly) the same distance.
        let mut j = i + 1;
        while j < crossings.len() && (crossings[j].0 - crossings[i].0) < 1e-9 {
            j += 1;
        }
        // Count crossings per polygon in this group. The group is tiny
        // (typically 1-4 entries) and the polygon count is small, so a
        // linear scan over a stack array beats a HashMap allocation.
        let dist = crossings[i].0;
        let group = &crossings[i..j];
        for (pi, inside) in inside.iter_mut().enumerate() {
            let count = group.iter().filter(|&&(_, p)| p == pi).count();
            if count % 2 == 1 {
                *inside = !*inside;
            }
        }
        // Union exit: all polygons outside after this crossing group.
        if !inside.iter().any(|&b| b) {
            return Some(dist);
        }
        i = j;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ray_hits_ring() {
        let sq = vec![
            V::new(0.0, 0.0),
            V::new(10.0, 0.0),
            V::new(10.0, 10.0),
            V::new(0.0, 10.0),
            V::new(0.0, 0.0),
        ];
        let d = ray_ring(V::new(5.0, 5.0), V::new(1.0, 0.0), &sq).unwrap();
        assert!((d - 5.0).abs() < 1e-9);
        let d = ray_ring(V::new(5.0, 5.0), V::new(0.0, 1.0), &sq).unwrap();
        assert!((d - 5.0).abs() < 1e-9);
        assert!(ray_ring(V::new(5.0, 5.0), V::new(-1.0, 0.0), &sq).is_some());
        // precomputed-edge variant agrees
        let edges = ring_edges(&sq);
        let d2 = ray_edges(V::new(5.0, 5.0), V::new(1.0, 0.0), &edges).unwrap();
        assert!((d2 - 5.0).abs() < 1e-9);
        // exit union: from inside, distance to boundary along +x is 5
        let ex = ray_exit_union(V::new(5.0, 5.0), V::new(1.0, 0.0), &[(&sq, &[])]).unwrap();
        assert!((ex - 5.0).abs() < 1e-9);
        // from outside: None
        assert!(ray_exit_union(V::new(-5.0, 5.0), V::new(1.0, 0.0), &[(&sq, &[])]).is_none());
    }

    #[test]
    fn ray_exit_union_overlapping_polygons() {
        // Two overlapping squares: [0,10] and [5,15].
        let sq1 = vec![
            V::new(0.0, 0.0),
            V::new(10.0, 0.0),
            V::new(10.0, 10.0),
            V::new(0.0, 10.0),
            V::new(0.0, 0.0),
        ];
        let sq2 = vec![
            V::new(5.0, 0.0),
            V::new(15.0, 0.0),
            V::new(15.0, 10.0),
            V::new(5.0, 10.0),
            V::new(5.0, 0.0),
        ];
        // From x=7.5 (inside both), casting +x: the first square exits at
        // x=10 but the union continues until x=15 (second square's edge).
        // A global parity toggle would wrongly return 10.
        let ex = ray_exit_union(V::new(7.5, 5.0), V::new(1.0, 0.0), &[(&sq1, &[]), (&sq2, &[])]).unwrap();
        assert!((ex - 7.5).abs() < 1e-9, "union exit must be at x=15, got {}", 7.5 + ex);
        // From x=2.5 (inside only sq1), casting +x: exits sq1 at x=10, but
        // enters sq2 at x=5 — the union continues until x=15.
        let ex = ray_exit_union(V::new(2.5, 5.0), V::new(1.0, 0.0), &[(&sq1, &[]), (&sq2, &[])]).unwrap();
        assert!((ex - 12.5).abs() < 1e-9, "union exit must be at x=15, got {}", 2.5 + ex);
    }
}
