//! Point/segment/polygon predicates: signed area, point-in-polygon, segment
//! intersection, polygon overlap, ring orientation and bbox.

use super::edge::ring_edges;
use super::V;

/// Iterates over consecutive vertex pairs of a ring, wrapping around so the
/// closing edge (last->first) is always included — consistent with
/// `point_in_ring` and `ring_edges` for both open and closed rings.
#[inline]
fn ring_pairs(ring: &[V]) -> impl Iterator<Item = (V, V)> + '_ {
    let n = ring.len();
    (0..n).map(move |i| (ring[i], ring[(i + 1) % n]))
}

/// Signed area of a ring (positive = counter-clockwise).
#[inline]
pub fn signed_area(ring: &[V]) -> f64 {
    let mut a = 0.0;
    for (p, q) in ring_pairs(ring) {
        a += p.perp(&q);
    }
    a * 0.5
}

/// Is `p` on the segment `a`->`b`, within tolerance (degenerate edges don't
/// count as containing any point)? `d` is the squared length, so the
/// degenerate threshold 1e-24 corresponds to the 1e-12 m length convention
/// used by `ring_edges`.
#[inline]
fn on_segment(p: V, a: V, b: V) -> bool {
    let ab = b - a;
    let ap = p - a;
    let d = ab.dot(&ab);
    d > 1e-24 && ab.perp(&ap).abs() < 1e-9 && ap.dot(&ab) >= -1e-9 && ap.dot(&ab) <= d + 1e-9
}

/// Ray-casting point-in-polygon. Boundary points count as inside.
#[inline]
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

#[inline]
pub fn point_in_poly(p: V, outer: &[V], holes: &[Vec<V>]) -> bool {
    if !point_in_ring(p, outer) {
        return false;
    }
    holes.iter().all(|h| !point_in_ring(p, h))
}

/// Do two polygons properly overlap (area intersection, not just edge touching)?
/// Detects: proper edge crossings, a vertex strictly inside the other ring,
/// or an edge midpoint strictly inside the other ring (catches overlaps where
/// all edge crossings occur at endpoints — e.g. two axis-aligned rectangles
/// overlapping with no vertex strictly inside either).
///
/// Precomputes the inner ring's edges once (one Vec allocation) and iterates
/// the outer ring inline — O(na + nb) direction computations instead of
/// O(na × nb), with half the allocations of the original two-`ring_edges`
/// version. In the common case (`quad_overlaps_ring`) the inner ring is the
/// larger polygon and the outer is a 4-vertex quad.
#[inline]
pub fn polys_overlap(a: &[V], b: &[V]) -> bool {
    let eps = 1e-9;
    let na = a.len();
    let nb = b.len();
    if na < 2 || nb < 2 {
        return false;
    }
    // Precompute b's edges once; a's edges are computed inline in the outer
    // loop (each used nb times, so no recomputation waste there).
    let edges_b = ring_edges(b);
    for i in 0..na {
        let a0 = a[i];
        let a1 = a[(i + 1) % na];
        let da = a1 - a0;
        if da.norm_squared() < 1e-24 {
            continue;
        }
        for eb in &edges_b {
            let denom = da.perp(&eb.d);
            if denom.abs() < 1e-12 {
                continue;
            }
            let qp = eb.a - a0;
            let t = qp.perp(&eb.d) / denom;
            let u = qp.perp(&da) / denom;
            if t > eps && t < 1.0 - eps && u > eps && u < 1.0 - eps {
                return true;
            }
        }
    }
    let strictly_inside = |p: V, ring: &[V]| -> bool {
        if !point_in_ring(p, ring) {
            return false;
        }
        // exclude boundary — use ring_pairs so the closing edge is checked
        !ring_pairs(ring).any(|(a, b)| on_segment(p, a, b))
    };
    if a.iter().any(|&p| strictly_inside(p, b)) || b.iter().any(|&p| strictly_inside(p, a)) {
        return true;
    }
    // Edge midpoints strictly inside the other ring: catches overlaps where
    // every edge crossing is at an endpoint and no vertex is strictly inside
    // (e.g. two rectangles offset by half their width). Boundary-sharing
    // (connected) surfaces have their shared-edge midpoints ON the other
    // ring's boundary, so on_segment filters them out.
    let mid_inside = |ring: &[V], other: &[V]| -> bool {
        ring_pairs(ring).any(|(p, q)| {
            let mid = p.lerp(&q, 0.5);
            strictly_inside(mid, other)
        })
    };
    mid_inside(a, b) || mid_inside(b, a)
}

/// For each ring, the index of the smallest *other* ring containing it (its
/// hole parent), or None when it is an outer ring. Shared by multipolygon
/// assembly (`process::collect`) and polygon subtraction (`geom::clip`).
/// Empty rings are skipped (no parent, never a parent).
pub(crate) fn hole_parents(rings: &[Vec<V>]) -> Vec<Option<usize>> {
    let areas: Vec<f64> = rings.iter().map(|r| signed_area(r).abs()).collect();
    (0..rings.len())
        .map(|i| {
            if rings[i].is_empty() {
                return None;
            }
            let mut best: Option<(usize, f64)> = None;
            for (j, r) in rings.iter().enumerate() {
                if i != j && !r.is_empty() && point_in_ring(rings[i][0], r) {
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

/// Nesting depth of each ring: outer = 0, hole = 1, island inside a hole = 2,
/// ... (the parent is the smallest containing ring, from [`hole_parents`]).
/// Single pass with memoization: each ring's depth is derived once from its
/// parent's depth and never recomputed or overwritten. Duplicate or touching
/// rings can make `hole_parents` produce mutual parents (boundary counts as
/// inside); a cycle is broken deterministically by treating its entry point
/// as a top ring. Shared by multipolygon assembly (`process::collect`) and
/// polygon boolean ops (`geom::clip`).
pub(crate) fn ring_depths(parents: &[Option<usize>]) -> Vec<usize> {
    const IN_PROGRESS: usize = usize::MAX;
    let mut depth: Vec<Option<usize>> = vec![None; parents.len()];
    for start in 0..parents.len() {
        // walk up the parent chain to a known depth, a chain top, or a cycle,
        // remembering the path
        let mut path: Vec<usize> = Vec::new();
        let top_depth;
        let mut cur = start;
        loop {
            match depth[cur] {
                Some(d) if d == IN_PROGRESS => {
                    top_depth = 0; // cycle (degenerate input): entry point = top
                    break;
                }
                Some(d) => {
                    top_depth = d + 1; // parent's depth is known
                    break;
                }
                None => {}
            }
            path.push(cur);
            depth[cur] = Some(IN_PROGRESS); // "in progress" = on this walk's path
            match parents[cur] {
                Some(j) if j != cur => cur = j,
                _ => {
                    top_depth = 0; // chain top (or self-parent)
                    break;
                }
            }
        }
        // fill the path from the top back down
        for (d, &node) in (top_depth..).zip(path.iter().rev()) {
            depth[node] = Some(d);
        }
    }
    depth.into_iter().map(|d| d.unwrap_or(0)).collect()
}

/// Ensure a ring is counter-clockwise (positive signed area).
#[inline]
pub fn ensure_ccw(mut ring: Vec<V>) -> Vec<V> {
    if signed_area(&ring) < 0.0 {
        ring.reverse();
    }
    ring
}

/// Ensure a ring is clockwise (for holes).
#[inline]
pub fn ensure_cw(mut ring: Vec<V>) -> Vec<V> {
    if signed_area(&ring) > 0.0 {
        ring.reverse();
    }
    ring
}

/// Axis-aligned bbox of a ring as (min, max); None when empty.
#[inline]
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

    #[test]
    fn overlap_detects_endpoint_crossing_rectangles() {
        // Two rectangles offset by half their width: all edge crossings are
        // at endpoints, no vertex strictly inside either — but they overlap
        // with area 50. The edge-midpoint check must catch this.
        let a = square(); // (0,0)..(10,10)
        let b = vec![
            V::new(5.0, 0.0),
            V::new(15.0, 0.0),
            V::new(15.0, 10.0),
            V::new(5.0, 10.0),
        ];
        assert!(polys_overlap(&a, &b), "offset rectangles overlap must be detected");
        assert!(polys_overlap(&b, &a), "symmetric");
        // mere edge-sharing (connected) must NOT count
        let touch = vec![
            V::new(10.0, 0.0),
            V::new(20.0, 0.0),
            V::new(20.0, 10.0),
            V::new(10.0, 10.0),
        ];
        assert!(!polys_overlap(&a, &touch), "edge-sharing is not overlap");
    }
}
