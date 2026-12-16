//! Triangulation of a polygon with holes via the [`earcutr`] crate (a Rust
//! port of Mapbox's earcut: z-order-hashing ear clipping that handles holes,
//! twisted and self-intersecting polygons). Returns the vertex list (outer
//! ring followed by the holes, consecutive duplicates removed) and triangle
//! index triples into it.

use super::predicate::{ensure_ccw, ensure_cw};
use super::V;

/// Remove consecutive duplicate vertices, including a repeated closing vertex.
fn dedup(ring: &[V]) -> Vec<V> {
    let mut out: Vec<V> = Vec::with_capacity(ring.len());
    for &p in ring {
        if out.last() != Some(&p) {
            out.push(p);
        }
    }
    if out.len() > 1 && out.first() == out.last() {
        out.pop();
    }
    out
}

pub fn triangulate(outer: &[V], holes: &[Vec<V>]) -> (Vec<V>, Vec<[u32; 3]>) {
    // earcutr takes one flat coordinate array plus the vertex index at which
    // each hole starts. Normalize winding (CCW outer, CW holes) so the output
    // triangles come out CCW, as with the previous in-house ear clipper.
    let mut verts: Vec<V> = ensure_ccw(dedup(outer));
    let mut hole_indices: Vec<usize> = Vec::new();
    for h in holes {
        let h = ensure_cw(dedup(h));
        if h.len() < 3 {
            continue;
        }
        hole_indices.push(verts.len());
        verts.extend_from_slice(&h);
    }

    let mut flat: Vec<f64> = Vec::with_capacity(verts.len() * 2);
    for v in &verts {
        flat.push(v.x);
        flat.push(v.y);
    }

    // On degenerate input earcutr errors out; render nothing in that case.
    let idx = earcutr::earcut(&flat, &hole_indices, 2).unwrap_or_default();
    let tris = idx
        .as_chunks::<3>()
        .0
        .iter()
        .map(|t| [t[0] as u32, t[1] as u32, t[2] as u32])
        .collect();
    (verts, tris)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tri_area(verts: &[V], t: &[u32; 3]) -> f64 {
        let (a, b, c) = (verts[t[0] as usize], verts[t[1] as usize], verts[t[2] as usize]);
        (b - a).perp(&(c - a)).abs() / 2.0
    }

    #[test]
    fn triangulate_square() {
        let sq = vec![
            V::new(0.0, 0.0),
            V::new(10.0, 0.0),
            V::new(10.0, 10.0),
            V::new(0.0, 10.0),
        ];
        let (verts, tris) = triangulate(&sq, &[]);
        assert_eq!(tris.len(), 2);
        let area: f64 = tris.iter().map(|t| tri_area(&verts, t)).sum();
        assert!((area - 100.0).abs() < 1e-9);
    }

    #[test]
    fn triangulate_with_hole() {
        let sq = vec![
            V::new(0.0, 0.0),
            V::new(10.0, 0.0),
            V::new(10.0, 10.0),
            V::new(0.0, 10.0),
        ];
        let hole = vec![
            V::new(4.0, 4.0),
            V::new(6.0, 4.0),
            V::new(6.0, 6.0),
            V::new(4.0, 6.0),
        ];
        let (verts, tris) = triangulate(&sq, &[hole]);
        // earcutr bridges the hole to the actual hit point (unlike the old
        // in-house clipper, which cut a triangle off): full 100 - 4 = 96.
        let area: f64 = tris.iter().map(|t| tri_area(&verts, t)).sum();
        assert!((area - 96.0).abs() < 1e-9, "area {area}");
        assert!(tris.iter().flatten().all(|&i| (i as usize) < verts.len()));
        // earcutr's own quality check: deviation from the input polygon area
        let mut flat = Vec::with_capacity(verts.len() * 2);
        for v in &verts {
            flat.push(v.x);
            flat.push(v.y);
        }
        let dev = earcutr::deviation(&flat, &[4], 2, &tris.iter().flatten().map(|&i| i as usize).collect::<Vec<_>>());
        assert!(dev < 1e-9, "deviation {dev}");
    }

    #[test]
    fn triangulate_degenerate() {
        // fewer than 3 outer vertices -> no triangles, no panic
        let (verts, tris) = triangulate(&[V::new(0.0, 0.0), V::new(1.0, 1.0)], &[]);
        assert!(tris.is_empty());
        assert_eq!(verts.len(), 2);
    }
}
