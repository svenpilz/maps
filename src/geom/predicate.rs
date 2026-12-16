//! Point/segment/polygon predicates: signed area, point-in-polygon, segment
//! intersection, polygon overlap, ring orientation and bbox.

use super::edge::ring_edges;
use super::V;

/// Signed area of a ring (positive = counter-clockwise).
pub fn signed_area(ring: &[V]) -> f64 {
    let mut a = 0.0;
    for w in ring.windows(2) {
        a += w[0].perp(&w[1]);
    }
    if let (Some(f), Some(l)) = (ring.first(), ring.last()) {
        a += l.perp(f);
    }
    a * 0.5
}

/// Is `p` on the segment `a`->`b`, within tolerance (degenerate edges don't
/// count as containing any point)?
fn on_segment(p: V, a: V, b: V) -> bool {
    let ab = b - a;
    let ap = p - a;
    let d = ab.dot(&ab);
    d > 1e-12 && ab.perp(&ap).abs() < 1e-9 && ap.dot(&ab) >= -1e-9 && ap.dot(&ab) <= d + 1e-9
}

/// Ray-casting point-in-polygon. Boundary points count as inside.
pub fn point_in_ring(p: V, ring: &[V]) -> bool {
    let n = ring.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    // pairs (ring[i], ring[i-1 mod n]); cycle+skip starts the second iterator
    // at the last element, so no index arithmetic (bounds-check free) inside
    // the loop.
    let prev = ring.iter().cycle().skip(n - 1);
    for (&a, &b) in ring.iter().zip(prev) {
        if on_segment(p, a, b) {
            return true;
        }
        if (a.y > p.y) != (b.y > p.y) {
            let xint = a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
            if p.x < xint {
                inside = !inside;
            }
        }
    }
    inside
}

pub fn point_in_poly(p: V, outer: &[V], holes: &[Vec<V>]) -> bool {
    if !point_in_ring(p, outer) {
        return false;
    }
    holes.iter().all(|h| !point_in_ring(p, h))
}

/// Do two polygons properly overlap (area intersection, not just edge touching)?
/// Proper edge crossing, or a vertex strictly inside the other polygon.
pub fn polys_overlap(a: &[V], b: &[V]) -> bool {
    let eps = 1e-9;
    for ea in ring_edges(a) {
        for eb in ring_edges(b) {
            let (p, q) = (ea.a, ea.a + ea.d);
            let (r, s) = (eb.a, eb.a + eb.d);
            let pq = q - p;
            let rs = s - r;
            let denom = pq.perp(&rs);
            if denom.abs() < 1e-12 {
                continue;
            }
            let t = (r - p).perp(&rs) / denom;
            let u = (r - p).perp(&pq) / denom;
            if t > eps && t < 1.0 - eps && u > eps && u < 1.0 - eps {
                return true;
            }
        }
    }
    let strictly_inside = |p: V, ring: &[V]| -> bool {
        if !point_in_ring(p, ring) {
            return false;
        }
        // exclude boundary
        !ring.windows(2).any(|w| on_segment(p, w[0], w[1]))
    };
    a.iter().any(|&p| strictly_inside(p, b)) || b.iter().any(|&p| strictly_inside(p, a))
}

/// For each ring, the index of the smallest *other* ring containing it (its
/// hole parent), or None when it is an outer ring. Shared by multipolygon
/// assembly (`process::collect`) and polygon subtraction (`geom::clip`).
pub(crate) fn hole_parents(rings: &[Vec<V>]) -> Vec<Option<usize>> {
    let areas: Vec<f64> = rings.iter().map(|r| signed_area(r).abs()).collect();
    (0..rings.len())
        .map(|i| {
            let mut best: Option<(usize, f64)> = None;
            for (j, r) in rings.iter().enumerate() {
                if i != j && point_in_ring(rings[i][0], r) {
                    let a = areas[j];
                    if best.is_none_or(|(_, pa)| a < pa) {
                        best = Some((j, a));
                    }
                }
            }
            best.map(|(j, _)| j)
        })
        .collect()
}

/// Ensure a ring is counter-clockwise (positive signed area).
pub fn ensure_ccw(mut ring: Vec<V>) -> Vec<V> {
    if signed_area(&ring) < 0.0 {
        ring.reverse();
    }
    ring
}

/// Ensure a ring is clockwise (for holes).
pub fn ensure_cw(mut ring: Vec<V>) -> Vec<V> {
    if signed_area(&ring) > 0.0 {
        ring.reverse();
    }
    ring
}

/// Axis-aligned bbox of a ring as (min, max); None when empty.
pub fn ring_bbox(ring: &[V]) -> Option<(V, V)> {
    let mut min = *ring.first()?;
    let mut max = min;
    for p in ring {
        min.x = min.x.min(p.x);
        min.y = min.y.min(p.y);
        max.x = max.x.max(p.x);
        max.y = max.y.max(p.y);
    }
    Some((min, max))
}

/// Bbox overlap test for two (min, max) bboxes.
#[inline]
pub fn bboxes_overlap(a: (V, V), b: (V, V)) -> bool {
    !(a.1.x < b.0.x || a.0.x > b.1.x || a.1.y < b.0.y || a.0.y > b.1.y)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square() -> Vec<V> {
        vec![
            V::new(0.0, 0.0),
            V::new(10.0, 0.0),
            V::new(10.0, 10.0),
            V::new(0.0, 10.0),
            V::new(0.0, 0.0),
        ]
    }

    #[test]
    fn area_and_inside() {
        let sq = square();
        assert!((signed_area(&sq) - 100.0).abs() < 1e-9);
        assert!(point_in_ring(V::new(5.0, 5.0), &sq));
        assert!(!point_in_ring(V::new(15.0, 5.0), &sq));
        assert!(point_in_ring(V::new(0.0, 5.0), &sq)); // boundary counts inside
        assert!(point_in_poly(V::new(5.0, 5.0), &sq, &[]));
        let hole = vec![
            V::new(2.0, 2.0),
            V::new(2.0, 8.0),
            V::new(8.0, 8.0),
            V::new(8.0, 2.0),
            V::new(2.0, 2.0),
        ];
        assert!(!point_in_poly(V::new(5.0, 5.0), &sq, std::slice::from_ref(&hole)));
        assert!(point_in_poly(V::new(1.0, 1.0), &sq, &[hole]));
    }

    #[test]
    fn overlap() {
        let sq = square();
        let other = vec![
            V::new(5.0, 5.0),
            V::new(15.0, 5.0),
            V::new(15.0, 15.0),
            V::new(5.0, 15.0),
        ];
        assert!(polys_overlap(&sq, &other));
        let far = vec![
            V::new(20.0, 20.0),
            V::new(30.0, 20.0),
            V::new(30.0, 30.0),
            V::new(20.0, 30.0),
        ];
        assert!(!polys_overlap(&sq, &far));
        // touching edges do not count as proper overlap
        let touch = vec![
            V::new(10.0, 0.0),
            V::new(20.0, 0.0),
            V::new(20.0, 10.0),
            V::new(10.0, 10.0),
        ];
        assert!(!polys_overlap(&sq, &touch));
    }

    #[test]
    fn bbox_and_orientation() {
        let sq = square();
        let (mn, mx) = ring_bbox(&sq).unwrap();
        assert_eq!((mn, mx), (V::new(0.0, 0.0), V::new(10.0, 10.0)));
        assert!(bboxes_overlap((mn, mx), (V::new(5.0, 5.0), V::new(20.0, 20.0))));
        assert!(!bboxes_overlap((mn, mx), (V::new(11.0, 0.0), V::new(20.0, 5.0))));
        assert!(signed_area(&ensure_cw(sq.clone())) < 0.0);
        assert!(signed_area(&ensure_ccw(sq)) > 0.0);
    }
}
