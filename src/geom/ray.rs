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
/// the given polygons (outer ring + holes each). Crossings are walked with
/// parity (crossings at edges shared by two polygons come in pairs and do
/// not toggle). Returns None when the ray starts outside the union or never
/// exits it.
pub fn ray_exit_union(p: V, dir: V, polys: &[(&[V], &[Vec<V>])]) -> Option<f64> {
    let (r, rlen) = long_ray(dir);
    let mut inside = polys.iter().any(|(o, h)| super::point_in_poly(p, o, h));
    if !inside {
        return None;
    }
    let mut xs: Vec<f64> = Vec::new();
    for (outer, holes) in polys {
        for ring in std::iter::once(*outer).chain(holes.iter().map(|h| h.as_slice())) {
            for e in ring_edges(ring) {
                if let Some(dist) = ray_hit(p, r, rlen, &e).filter(|&d| d > 1e-6) {
                    xs.push(dist);
                }
            }
        }
    }
    xs.sort_by(f64::total_cmp);
    let mut i = 0;
    while i < xs.len() {
        let mut j = i + 1;
        while j < xs.len() && (xs[j] - xs[i]) < 1e-9 {
            j += 1;
        }
        if (j - i) % 2 == 1 {
            inside = !inside;
            if !inside {
                return Some(xs[i]);
            }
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
}
