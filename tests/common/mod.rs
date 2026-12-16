//! Shared fixtures for the synthetic integration tests (`tests/scenes.rs`).
//!
//! No `.osm.pbf` file is needed anywhere:
//! - [`Scene`] stubs an [`OsmData`] in memory (nodes placed in ground meters
//!   around a fixed scene origin, ways/relations/node tags as plain tag
//!   lists) and builds the [`TileIndex`] — this is what the renderer tests
//!   use.
//! - [`Pbf`] is a minimal OSM-PBF encoder (raw blobs, dense nodes) so the
//!   *loader* tests can feed `load_pbf_bytes` a synthetic in-memory file.
//! - Small geometry helpers shared by the tests (`seg_dist`, `stop_line_bar_near`,

#![allow(dead_code)]
//!   ...).

use maps::defaults::Country;
use maps::geom::{normalize_or_zero, V};
use maps::layers::Layer;
use maps::mercator;
use maps::osm::model::{NodeStore, OsmData, RelRec, WayRec};
use maps::process::{process_tile, ProcessedTile, Shape, ShapeKind};
use maps::tile::{TileIndex, TileKey};
use std::collections::HashMap;

/// Scene origin (Berlin-ish): `Country::from_bounds` detects `De`, and every
/// scene sits well inside one 1 km tile.
pub const SCENE_LON: f64 = 13.35;
pub const SCENE_LAT: f64 = 52.47;

/// Fix the mercator reference latitude so world meters = ground meters at
/// `SCENE_LAT` everywhere in this test process. The loader tests use pbf
/// bounds centered on the same latitude.
///
/// Note: `set_ref_lat` is a mutable global (unlike the old `OnceLock` which
/// was first-call-wins). All tests in this process share it. This is safe
/// because every test uses the same `SCENE_LAT`, but a future test using a
/// different latitude would race with the others under parallel test execution.
pub fn ensure_ref() {
    mercator::set_ref_lat(SCENE_LAT);
}

/// Build `osmpbfreader::Tags` from key/value pairs.
pub fn tags(pairs: &[(&str, &str)]) -> osmpbfreader::Tags {
    let mut t = osmpbfreader::Tags::new();
    for (k, v) in pairs {
        t.insert(k.to_string().into(), v.to_string().into());
    }
    t
}

/// In-memory stub of a loaded dataset. Nodes are placed in ground meters
/// relative to `(SCENE_LON, SCENE_LAT)` and quantized to decimicro-degrees
/// exactly like the pbf loader does.
pub struct Scene {
    nodes: Vec<(i64, f64, f64)>, // id -> (lat, lon) degrees
    ways: Vec<WayRec>,
    rels: Vec<RelRec>,
    boundaries: Vec<RelRec>,
    node_tags: Vec<(i64, osmpbfreader::Tags)>,
}

impl Scene {
    pub fn new() -> Self {
        ensure_ref();
        Scene {
            nodes: Vec::new(),
            ways: Vec::new(),
            rels: Vec::new(),
            boundaries: Vec::new(),
            node_tags: Vec::new(),
        }
    }

    /// Node at `(dx, dy)` ground meters east/north of the scene origin.
    pub fn n(&mut self, id: i64, dx: f64, dy: f64) -> &mut Self {
        let lon = mercator::x_to_lon(mercator::lon_to_x(SCENE_LON) + dx);
        let lat = mercator::y_to_lat(mercator::lat_to_y(SCENE_LAT) + dy);
        self.node_ll(id, lat, lon)
    }

    /// Node at raw lat/lon degrees.
    pub fn node_ll(&mut self, id: i64, lat: f64, lon: f64) -> &mut Self {
        self.nodes.push((id, lat, lon));
        self
    }

    pub fn way(&mut self, id: i64, nodes: &[i64], t: &[(&str, &str)]) -> &mut Self {
        self.ways.push(WayRec {
            id,
            nodes: nodes.to_vec(),
            tags: tags(t),
        });
        self
    }

    pub fn rel(&mut self, id: i64, t: &[(&str, &str)], members: &[(i64, &str)]) -> &mut Self {
        self.rels.push(RelRec {
            id,
            tags: tags(t),
            members: members.iter().map(|(w, r)| (*w, r.to_string())).collect(),
        });
        self
    }

    pub fn node_tag(&mut self, id: i64, t: &[(&str, &str)]) -> &mut Self {
        self.node_tags.push((id, tags(t)));
        self
    }

    /// Closed rectangle ring as way node ids: 4 corner nodes + the first id
    /// repeated at the end (closed way).
    pub fn rect(&mut self, base: i64, x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<i64> {
        let pts = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)];
        let mut ids = Vec::with_capacity(5);
        for (i, (x, y)) in pts.iter().enumerate() {
            self.n(base + i as i64, *x, *y);
            ids.push(base + i as i64);
        }
        ids.push(ids[0]);
        ids
    }

    /// Build the `OsmData` (bounds over kept ways + tagged nodes, mirroring
    /// the loader) plus its tile index.
    pub fn build(self) -> (OsmData, TileIndex) {
        ensure_ref();
        let triples: Vec<(i64, i32, i32)> = self
            .nodes
            .iter()
            .map(|(id, la, lo)| (*id, (la * 1e7).round() as i32, (lo * 1e7).round() as i32))
            .collect();
        let store = NodeStore::new(triples);
        // bounds over kept objects only, exactly like osm::load
        let mut bounds: Option<(f64, f64, f64, f64)> = None;
        for w in &self.ways {
            for &n in &w.nodes {
                if let Some(ll) = store.get(n) {
                    maps::osm::model::extend_bounds(&mut bounds, ll.lat, ll.lon);
                }
            }
        }
        for (nid, _) in &self.node_tags {
            if let Some(ll) = store.get(*nid) {
                maps::osm::model::extend_bounds(&mut bounds, ll.lat, ll.lon);
            }
        }
        let node_tags: HashMap<i64, osmpbfreader::Tags> = self.node_tags.into_iter().collect();
        let data = OsmData {
            nodes: store,
            node_tags,
            ways: self.ways,
            rels: self.rels,
            boundaries: self.boundaries,
            bounds,
        };
        let index = TileIndex::build(&data);
        (data, index)
    }
}

impl Default for Scene {
    fn default() -> Self {
        Self::new()
    }
}

// ---------- processing / coordinate helpers ----------

pub fn scene_key() -> TileKey {
    TileKey::from_lonlat(SCENE_LON, SCENE_LAT)
}

/// Process the one tile that contains the whole scene.
pub fn process_scene(data: &OsmData, index: &TileIndex) -> ProcessedTile {
    process_tile(data, index, scene_key(), Country::De)
}

/// World (ground-meter) position of a node.
pub fn wpt(data: &OsmData, nid: i64) -> V {
    let ll = data.nodes.get(nid).expect("node in store");
    V::new(mercator::lon_to_x(ll.lon), mercator::lat_to_y(ll.lat))
}

/// World position of a point (dx, dy) meters east/north of the scene origin.
pub fn wpos(dx: f64, dy: f64) -> V {
    V::new(mercator::lon_to_x(SCENE_LON) + dx, mercator::lat_to_y(SCENE_LAT) + dy)
}

/// Nearest distance of c to a polyline, the sign of the cross product
/// (which side), and the segment direction.
pub fn side_of(pts: &[V], c: V) -> (f64, f64, V) {
    let mut best = f64::MAX;
    let mut side = 0.0;
    let mut dir = V::new(1.0, 0.0);
    for w in pts.windows(2) {
        let d = seg_dist(c, w[0], w[1]);
        if d < best {
            best = d;
            side = (w[1].x - w[0].x) * (c.y - w[0].y) - (w[1].y - w[0].y) * (c.x - w[0].x);
            dir = normalize_or_zero(w[1] - w[0]);
        }
    }
    (best, side, dir)
}

/// World meters -> tile-local meters.
pub fn local(key: TileKey, p: V) -> V {
    let (ox, oy) = key.origin();
    V::new(p.x - ox, p.y - oy)
}

/// Tile-local ring of a way's nodes (world->local).
pub fn ring_local(data: &OsmData, key: TileKey, w: &WayRec) -> Vec<V> {
    let (ox, oy) = key.origin();
    w.nodes
        .iter()
        .filter_map(|&n| data.nodes.get(n))
        .map(|ll| V::new(mercator::lon_to_x(ll.lon) - ox, mercator::lat_to_y(ll.lat) - oy))
        .collect()
}

/// Distance from point p to segment a-b (world meters).
pub fn seg_dist(p: V, a: V, b: V) -> f64 {
    let ab = b - a;
    let l2 = ab.dot(&ab);
    let t = if l2 > 0.0 {
        (p - a).dot(&ab) / l2
    } else {
        0.0
    }
    .clamp(0.0, 1.0);
    (p - (a + ab.scale(t))).norm()
}

pub fn quad_center(q: &[V; 4]) -> V {
    V::new(
        (q[0].x + q[1].x + q[2].x + q[3].x) / 4.0,
        (q[0].y + q[1].y + q[2].y + q[3].y) / 4.0,
    )
}

/// Long axis of a quad.
pub fn long_axis(q: &[V; 4]) -> V {
    let mut axis = q[1] - q[0];
    for (a, b) in [(q[1], q[2]), (q[2], q[3]), (q[3], q[0])] {
        let e = b - a;
        if e.norm() > axis.norm() {
            axis = e;
        }
    }
    axis
}

/// All quads of a layer, converted to world meters.
pub fn layer_quads_world(tile: &ProcessedTile, layer: Layer) -> Vec<[V; 4]> {
    let (ox, oy) = tile.key.origin();
    let mut out = Vec::new();
    for s in &tile.shapes {
        if s.layer != layer {
            continue;
        }
        if let ShapeKind::Quads { quads } = &s.kind {
            for q in quads {
                out.push([
                    V::new(ox + q[0].x, oy + q[0].y),
                    V::new(ox + q[1].x, oy + q[1].y),
                    V::new(ox + q[2].x, oy + q[2].y),
                    V::new(ox + q[3].x, oy + q[3].y),
                ]);
            }
        }
    }
    out
}

/// Collect the stop-line quads near a node and measure the bar: max span
/// (farthest quad centers), distance of the node from the bar axis, and the
/// max off-axis deviation of quad centers (0 for a single straight bar).
pub fn stop_line_bar_near(
    tile: &ProcessedTile,
    data: &OsmData,
    nid: i64,
) -> (f64, f64, f64, V) {
    let p_w = wpt(data, nid);
    let (ox, oy) = tile.key.origin();
    let p = V::new(p_w.x - ox, p_w.y - oy);
    let mut centers: Vec<V> = Vec::new();
    for s in &tile.shapes {
        if let Shape {
            layer: Layer::StopLine,
            kind: ShapeKind::Quads { quads },
            ..
        } = s
        {
            for q in quads {
                let c = quad_center(q);
                if (c - p).norm() < 8.0 {
                    centers.push(c);
                }
            }
        }
    }
    assert!(!centers.is_empty(), "node {nid}: no stop line quads near node");
    // isolate this node's bar: connected component (centers <= 0.75 m apart)
    // containing the center nearest to the node — neighboring signals have
    // their own bar a few meters away
    let nearest = centers
        .iter()
        .enumerate()
        .min_by(|a, b| (a.1 - p).norm().total_cmp(&(b.1 - p).norm()))
        .map(|(i, _)| i)
        .unwrap();
    let labels = component_labels(&centers);
    let bar: Vec<V> = centers
        .iter()
        .zip(&labels)
        .filter(|(_, &l)| l == labels[nearest])
        .map(|(c, _)| *c)
        .collect();
    assert!(
        (centers[nearest] - p).norm() < 0.35,
        "node {nid}: nearest stop line quad is {:.2} m from the node",
        (centers[nearest] - p).norm()
    );
    let mut span = 0.0f64;
    let (mut ia, mut ib) = (0usize, 0usize);
    for i in 0..bar.len() {
        for j in 0..bar.len() {
            let d = (bar[i] - bar[j]).norm();
            if d > span {
                span = d;
                ia = i;
                ib = j;
            }
        }
    }
    let a = bar[ia];
    let ab = bar[ib] - a;
    let axis_len = ab.norm();
    let dir = ab.scale(1.0 / axis_len);
    let d_node = (p - (a + dir.scale((p - a).dot(&dir).clamp(0.0, axis_len)))).norm();
    let max_off = bar
        .iter()
        .map(|c| (c - (a + dir.scale((c - a).dot(&dir).clamp(0.0, axis_len)))).norm())
        .fold(0.0f64, f64::max);
    (span, d_node, max_off, dir)
}

/// Number of connected components (centers <= 0.75 m apart) among the
/// given quad centers.
pub fn bar_components(centers: &[V]) -> usize {
    component_labels(centers).into_iter().max().map_or(0, |m| m + 1)
}

/// Connected-component labels (quad centers <= 0.75 m apart): one component
/// id (0-based) per center. Shared by the stop-line bar tests.
fn component_labels(centers: &[V]) -> Vec<usize> {
    let mut label = vec![usize::MAX; centers.len()];
    let mut n = 0usize;
    for i in 0..centers.len() {
        if label[i] != usize::MAX {
            continue;
        }
        label[i] = n;
        let mut stack = vec![i];
        while let Some(a) = stack.pop() {
            for b in 0..centers.len() {
                if label[b] == usize::MAX && (centers[a] - centers[b]).norm() <= 0.75 {
                    label[b] = n;
                    stack.push(b);
                }
            }
        }
        n += 1;
    }
    label
}

// ---------- minimal OSM-PBF writer (for loader tests) ----------

fn varint(o: &mut Vec<u8>, mut v: u64) {
    loop {
        let b = (v & 0x7f) as u8;
        v >>= 7;
        if v == 0 {
            o.push(b);
            break;
        }
        o.push(b | 0x80);
    }
}
fn zz(n: i64) -> u64 {
    ((n << 1) ^ (n >> 63)) as u64
}
fn f_varint(o: &mut Vec<u8>, field: u32, v: u64) {
    varint(o, (field << 3) as u64);
    varint(o, v);
}
fn f_bytes(o: &mut Vec<u8>, field: u32, data: &[u8]) {
    varint(o, ((field << 3) | 2) as u64);
    varint(o, data.len() as u64);
    o.extend_from_slice(data);
}
fn packed_zz(vals: &[i64]) -> Vec<u8> {
    let mut o = Vec::new();
    for v in vals {
        varint(&mut o, zz(*v));
    }
    o
}
fn packed_u32(vals: &[u32]) -> Vec<u8> {
    let mut o = Vec::new();
    for v in vals {
        varint(&mut o, *v as u64);
    }
    o
}

/// One dense node of the synthetic pbf: id, decimicro lat/lon, tag pairs.
struct PbfNode {
    id: i64,
    lat: i64,
    lon: i64,
    tags: Vec<(u32, u32)>,
}

/// One way: id, node refs, tag pairs.
struct PbfWay {
    id: i64,
    refs: Vec<i64>,
    tags: Vec<(u32, u32)>,
}

/// One relation: id, (member way id, role sid) pairs, tag pairs.
struct PbfRel {
    id: i64,
    members: Vec<(i64, u32)>,
    tags: Vec<(u32, u32)>,
}

/// Minimal OSM PBF encoder: uncompressed (`raw`) blobs, dense nodes, ways and
/// way-member relations. Enough for `load_pbf_bytes`.
pub struct Pbf {
    strings: Vec<String>,
    str_idx: HashMap<String, u32>,
    nodes: Vec<PbfNode>,
    ways: Vec<PbfWay>,
    rels: Vec<PbfRel>,
}

impl Pbf {
    pub fn new() -> Self {
        ensure_ref();
        Pbf {
            strings: vec![String::new()], // string table entry 0 is the empty string
            str_idx: HashMap::new(),
            nodes: Vec::new(),
            ways: Vec::new(),
            rels: Vec::new(),
        }
    }

    fn s(&mut self, v: &str) -> u32 {
        if let Some(&i) = self.str_idx.get(v) {
            return i;
        }
        let i = self.strings.len() as u32;
        self.strings.push(v.to_string());
        self.str_idx.insert(v.to_string(), i);
        i
    }

    fn tag_pairs(&mut self, t: &[(&str, &str)]) -> Vec<(u32, u32)> {
        let mut pairs = Vec::new();
        for (k, v) in t {
            let ki = self.s(k);
            let vi = self.s(v);
            pairs.push((ki, vi));
        }
        pairs
    }

    /// Node at lat/lon degrees (quantized to decimicro-degrees).
    pub fn node(&mut self, id: i64, lat_deg: f64, lon_deg: f64, t: &[(&str, &str)]) -> &mut Self {
        let la = (lat_deg * 1e7).round() as i64;
        let lo = (lon_deg * 1e7).round() as i64;
        let tags = self.tag_pairs(t);
        self.nodes.push(PbfNode { id, lat: la, lon: lo, tags });
        self
    }

    pub fn way(&mut self, id: i64, refs: &[i64], t: &[(&str, &str)]) -> &mut Self {
        let tags = self.tag_pairs(t);
        self.ways.push(PbfWay { id, refs: refs.to_vec(), tags });
        self
    }

    /// Relation with way members (`(way id, role)`).
    pub fn rel(&mut self, id: i64, members: &[(i64, &str)], t: &[(&str, &str)]) -> &mut Self {
        let tags = self.tag_pairs(t);
        let mems: Vec<(i64, u32)> = members
            .iter()
            .map(|(w, role)| (*w, self.s(role)))
            .collect();
        self.rels.push(PbfRel { id, members: mems, tags });
        self
    }

    pub fn finish(&self) -> Vec<u8> {
        // string table
        let mut st = Vec::new();
        for s in &self.strings {
            f_bytes(&mut st, 1, s.as_bytes());
        }
        // dense nodes (delta-encoded ids and coordinates, granularity 100
        // nanodegrees = 1 decimicro-degree, so stored value = decimicro)
        let mut ids: Vec<i64> = Vec::new();
        let mut lats: Vec<i64> = Vec::new();
        let mut lons: Vec<i64> = Vec::new();
        let mut kv: Vec<u32> = Vec::new();
        let (mut pid, mut plat, mut plon) = (0i64, 0i64, 0i64);
        for n in &self.nodes {
            ids.push(n.id - pid);
            pid = n.id;
            lats.push(n.lat - plat);
            plat = n.lat;
            lons.push(n.lon - plon);
            plon = n.lon;
            for (k, v) in &n.tags {
                kv.push(*k);
                kv.push(*v);
            }
            kv.push(0);
        }
        let mut dense = Vec::new();
        f_bytes(&mut dense, 1, &packed_zz(&ids));
        f_bytes(&mut dense, 8, &packed_zz(&lats));
        f_bytes(&mut dense, 9, &packed_zz(&lons));
        f_bytes(&mut dense, 10, &packed_u32(&kv));
        // ways (way id is a plain varint; refs are zigzag-delta packed sint64)
        let mut ways_msg = Vec::new();
        for way in &self.ways {
            let mut w = Vec::new();
            f_varint(&mut w, 1, way.id as u64);
            let keys: Vec<u32> = way.tags.iter().map(|(k, _)| *k).collect();
            let vals: Vec<u32> = way.tags.iter().map(|(_, v)| *v).collect();
            f_bytes(&mut w, 2, &packed_u32(&keys));
            f_bytes(&mut w, 3, &packed_u32(&vals));
            let mut deltas = Vec::new();
            let mut prev = 0i64;
            for r in &way.refs {
                deltas.push(r - prev);
                prev = *r;
            }
            f_bytes(&mut w, 8, &packed_zz(&deltas));
            f_bytes(&mut ways_msg, 3, &w);
        }
        // relations: id plain varint, keys/vals, roles_sid field 8 (plain u32),
        // memids field 9 (zigzag-delta packed sint64), types field 10
        let mut rels_msg = Vec::new();
        for rel in &self.rels {
            let mut r = Vec::new();
            f_varint(&mut r, 1, rel.id as u64);
            let keys: Vec<u32> = rel.tags.iter().map(|(k, _)| *k).collect();
            let vals: Vec<u32> = rel.tags.iter().map(|(_, v)| *v).collect();
            f_bytes(&mut r, 2, &packed_u32(&keys));
            f_bytes(&mut r, 3, &packed_u32(&vals));
            let mut memids = Vec::new();
            let mut roles = Vec::new();
            let mut types = Vec::new();
            let mut prev = 0i64;
            for (m, role) in &rel.members {
                memids.push(m - prev);
                prev = *m;
                roles.push(*role);
                types.push(1u32); // MemberType WAY
            }
            f_bytes(&mut r, 8, &packed_u32(&roles));
            f_bytes(&mut r, 9, &packed_zz(&memids));
            f_bytes(&mut r, 10, &packed_u32(&types));
            f_bytes(&mut rels_msg, 4, &r);
        }
        // primitive group + block
        let mut group = Vec::new();
        if !dense.is_empty() {
            f_bytes(&mut group, 2, &dense);
        }
        group.extend_from_slice(&ways_msg);
        group.extend_from_slice(&rels_msg);
        let mut block = Vec::new();
        f_bytes(&mut block, 1, &st);
        f_bytes(&mut block, 2, &group);
        f_varint(&mut block, 3, 100); // granularity (nanodegrees)
        // header block
        let mut header = Vec::new();
        f_bytes(&mut header, 4, b"maps-test-pbf");
        f_bytes(&mut header, 32, b"OsmSchema-V0.6");
        f_bytes(&mut header, 32, b"DenseNodes");
        // file: (u32 BE header len, BlobHeader, Blob)*
        let mut out = Vec::new();
        let blob = |typ: &str, payload: &[u8], out: &mut Vec<u8>| {
            let mut b = Vec::new();
            f_bytes(&mut b, 1, payload); // raw
            let mut bh = Vec::new();
            f_bytes(&mut bh, 1, typ.as_bytes());
            f_varint(&mut bh, 3, b.len() as u64); // datasize = blob message length
            out.extend_from_slice(&(bh.len() as u32).to_be_bytes());
            out.extend_from_slice(&bh);
            out.extend_from_slice(&b);
        };
        blob("OSMHeader", &header, &mut out);
        blob("OSMData", &block, &mut out);
        out
    }
}

impl Default for Pbf {
    fn default() -> Self {
        Self::new()
    }
}

/// Load a synthetic pbf through the real loader.
pub fn load_pbf(b: &Pbf) -> OsmData {
    let data = maps::osm::load::load_pbf_bytes(b.finish()).expect("synthetic pbf must load");
    // The mercator reference latitude is a process-wide global: `osm::load`
    // sets it from the dataset bounds' latitude midpoint, and every
    // concurrently-running test in this process reads it. All scene fixtures
    // sit at SCENE_LAT; a pbf fixture whose kept-feature bounds midpoint
    // differs would silently shift the geometry of every test that quantizes
    // nodes or converts coordinates while the load is in flight (observed as
    // order-dependent test failures under --test-threads > 1). Fail loudly
    // instead.
    if let Some((_, minla, _, maxla)) = data.bounds {
        let mid = f64::midpoint(minla, maxla);
        assert!(
            (mid - SCENE_LAT).abs() < 1e-9,
            "pbf fixture bounds latitude midpoint {mid} != SCENE_LAT {SCENE_LAT}: \
             a differing reference latitude corrupts concurrently-running tests"
        );
    }
    data
}
