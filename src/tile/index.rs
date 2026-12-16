//! Object-to-tile index: which ways / relations / point nodes each 1km tile
//! must look at. Way bboxes are computed once at build time and cached, so
//! per-tile queries over oversized objects don't recompute them.

use super::key::{span_of_rect, TileKey};
use crate::geom::{bboxes_overlap, V};
use crate::mercator;
use crate::osm::model::OsmData;
use std::collections::HashMap;

/// Bbox (min_x, min_y, max_x, max_y) in world meters.
pub type BBox = (f64, f64, f64, f64);

/// Objects larger than this many tiles go into the `oversized` list and are
/// tested per-tile by bbox instead of being fanned out to every tile.
const MAX_TILES_PER_OBJ: u32 = 256;

/// Bbox of a way's nodes; None if no coordinates.
fn compute_way_bbox(data: &OsmData, wi: usize) -> Option<BBox> {
    let mut min = (f64::INFINITY, f64::INFINITY);
    let mut max = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for &n in &data.ways[wi].nodes {
        if let Some((la, lo)) = data.nodes.get(n) {
            let x = mercator::lon_to_x(lo);
            let y = mercator::lat_to_y(la);
            min.0 = min.0.min(x);
            min.1 = min.1.min(y);
            max.0 = max.0.max(x);
            max.1 = max.1.max(y);
        }
    }
    if min.0 > max.0 {
        None
    } else {
        Some((min.0, min.1, max.0, max.1))
    }
}

/// Cached bbox (the caches are fully populated by `build`).
fn cached_bbox(cache: &[Option<BBox>], i: u32) -> Option<BBox> {
    cache.get(i as usize).copied().flatten()
}

/// Bbox of a relation (union of its member ways' bboxes).
fn rel_bbox(data: &OsmData, way_by_id: &HashMap<i64, u32>, way_bb: &[Option<BBox>], ri: usize) -> Option<BBox> {
    let mut min = (f64::INFINITY, f64::INFINITY);
    let mut max = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for (wid, _role) in &data.rels[ri].members {
        if let Some(&wi) = way_by_id.get(wid) {
            if let Some((a, b, c, d)) = cached_bbox(way_bb, wi) {
                min.0 = min.0.min(a);
                min.1 = min.1.min(b);
                max.0 = max.0.max(c);
                max.1 = max.1.max(d);
            }
        }
    }
    if min.0 > max.0 {
        None
    } else {
        Some((min.0, min.1, max.0, max.1))
    }
}

/// Does a bbox overlap a tile rect?
fn bbox_overlaps_tile(b: BBox, key: TileKey) -> bool {
    let (minx, miny, maxx, maxy) = key.rect();
    bboxes_overlap(
        (V::new(b.0, b.1), V::new(b.2, b.3)),
        (V::new(minx, miny), V::new(maxx, maxy)),
    )
}

/// Append the oversized objects whose cached bbox overlaps the tile, then
/// sort + dedup the result.
fn add_overlapping(out: &mut Vec<u32>, oversized: &[u32], bbs: &[Option<BBox>], key: TileKey) {
    for &i in oversized {
        if let Some(b) = cached_bbox(bbs, i) {
            if bbox_overlaps_tile(b, key) {
                out.push(i);
            }
        }
    }
    out.sort_unstable();
    out.dedup();
}

/// Fan an object out to every tile its bbox covers, or into the `oversized`
/// list when it covers too many.
fn fan_out(
    map: &mut HashMap<TileKey, Vec<u32>>,
    oversized: &mut Vec<u32>,
    b: BBox,
    idx: u32,
) {
    let (k0, k1) = span_of_rect(b.0, b.1, b.2, b.3);
    let nx = (k1.x - k0.x + 1) as u32;
    let ny = (k1.y - k0.y + 1) as u32;
    if nx.saturating_mul(ny) > MAX_TILES_PER_OBJ {
        oversized.push(idx);
    } else {
        for x in k0.x..=k1.x {
            for y in k0.y..=k1.y {
                map.entry(TileKey { x, y }).or_default().push(idx);
            }
        }
    }
}

pub struct TileIndex {
    pub ways: HashMap<TileKey, Vec<u32>>,
    pub rels: HashMap<TileKey, Vec<u32>>,
    /// Point features (tree / lamp / bollard nodes) by tile.
    pub points: HashMap<TileKey, Vec<i64>>,
    pub oversized_ways: Vec<u32>,
    pub oversized_rels: Vec<u32>,
    /// way id -> index into data.ways
    pub way_by_id: HashMap<i64, u32>,
    /// Cached way/relation bboxes (computed once in `build`).
    pub(crate) way_bb: Vec<Option<BBox>>,
    pub(crate) rel_bb: Vec<Option<BBox>>,
}

impl TileIndex {
    pub fn build(data: &OsmData) -> TileIndex {
        let way_by_id: HashMap<i64, u32> = data
            .ways
            .iter()
            .enumerate()
            .map(|(i, w)| (w.id, i as u32))
            .collect();
        // compute every way bbox once; reused by fan-out and oversized queries
        let way_bb: Vec<Option<BBox>> = (0..data.ways.len())
            .map(|wi| compute_way_bbox(data, wi))
            .collect();
        // relation bboxes from the cached way bboxes, also once
        let rel_bb: Vec<Option<BBox>> = (0..data.rels.len())
            .map(|ri| rel_bbox(data, &way_by_id, &way_bb, ri))
            .collect();
        let mut idx = TileIndex {
            ways: HashMap::new(),
            rels: HashMap::new(),
            points: HashMap::new(),
            oversized_ways: Vec::new(),
            oversized_rels: Vec::new(),
            way_by_id,
            way_bb,
            rel_bb,
        };

        for wi in 0..data.ways.len() {
            if let Some(b) = idx.way_bb[wi] {
                fan_out(&mut idx.ways, &mut idx.oversized_ways, b, wi as u32);
            }
        }

        for ri in 0..data.rels.len() {
            if let Some(b) = idx.rel_bb[ri] {
                fan_out(&mut idx.rels, &mut idx.oversized_rels, b, ri as u32);
            }
        }

        for &nid in data.node_tags.keys() {
            if let Some((la, lo)) = data.nodes.get(nid) {
                let k = TileKey::from_lonlat(lo, la);
                idx.points.entry(k).or_default().push(nid);
            }
        }
        // node_tags is a HashMap: sort per tile so processing order (and thus
        // output) is deterministic across runs
        for v in idx.points.values_mut() {
            v.sort_unstable();
        }

        idx
    }

    /// All candidate way indices for a tile (index entries + oversized whose bbox
    /// overlaps the tile rect).
    pub fn ways_for(&self, key: TileKey) -> Vec<u32> {
        let mut out: Vec<u32> = self.ways.get(&key).cloned().unwrap_or_default();
        add_overlapping(&mut out, &self.oversized_ways, &self.way_bb, key);
        out
    }

    pub fn rels_for(&self, key: TileKey) -> Vec<u32> {
        let mut out: Vec<u32> = self.rels.get(&key).cloned().unwrap_or_default();
        add_overlapping(&mut out, &self.oversized_rels, &self.rel_bb, key);
        out
    }

    pub fn points_for(&self, key: TileKey) -> &[i64] {
        self.points.get(&key).map_or(&[], |v| v.as_slice())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fan_out_degenerate_bbox_on_tile_boundary_is_indexed() {
        // a bbox that is a zero-width line exactly on the tile boundary
        // x=1000: the raw span would compute k1.x = 0 < k0.x = 1 (the -1e-6
        // epsilon), which must not drop the object from every tile
        let mut map: HashMap<TileKey, Vec<u32>> = HashMap::new();
        let mut over = Vec::new();
        fan_out(&mut map, &mut over, (1000.0, 500.0, 1000.0, 600.0), 7);
        assert_eq!(
            map.get(&TileKey { x: 1, y: 0 }),
            Some(&vec![7]),
            "object on the tile boundary must be indexed: {map:?}"
        );
        assert!(over.is_empty());
    }

    #[test]
    fn fan_out_normal_bbox_does_not_spill_past_boundary() {
        // a bbox ending exactly at x=1000 must cover tiles x=0 only, not x=1
        let mut map: HashMap<TileKey, Vec<u32>> = HashMap::new();
        let mut over = Vec::new();
        fan_out(&mut map, &mut over, (100.0, 100.0, 1000.0, 200.0), 3);
        assert!(map.contains_key(&TileKey { x: 0, y: 0 }));
        assert!(!map.contains_key(&TileKey { x: 1, y: 0 }), "spilled past the boundary: {map:?}");
    }
}
