//! Precomputed ring edges — the hot inner loops of clipping/ray casting walk
//! every edge of a ring per query segment, so the edge direction and squared
//! length are computed once per ring instead of per query (and no `sqrt` per
//! edge: `len2 < 1e-24` is the same test as the old `dist < 1e-12`).

use super::V;

/// A directed ring edge from `a` to `a + d` (open or closed rings both work:
/// the closing edge last->first is included by the caller's wrap).
#[derive(Debug, Clone, Copy)]
pub(crate) struct Edge {
    pub a: V,
    pub d: V,
}

/// Edges of a ring (vertex i -> vertex i+1, wrapping); degenerate edges
/// (len < 1e-12, tested as len2 < 1e-24 to avoid a sqrt per edge) are dropped.
pub(crate) fn ring_edges(ring: &[V]) -> Vec<Edge> {
    let n = ring.len();
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let a = ring[i];
        let b = ring[(i + 1) % n];
        let d = b - a;
        if d.norm_squared() < 1e-24 {
            continue;
        }
        out.push(Edge { a, d });
    }
    out
}
