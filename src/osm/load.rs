//! Loading of `.osm.pbf` files into [`OsmData`].
//!
//! Two streaming passes over the file (parallel blob decoding on native
//! targets via osmpbfreader's `par_iter`, sequential on WASM): PBF object
//! order is nodes, ways, relations, so multipolygon member ways (usually
//! untagged) would already be gone by the time their relation is seen. Pass 1
//! therefore collects the member way ids of all kept relations (renderable
//! multipolygons and administrative boundaries alike); pass 2 keeps every way
//! that is itself renderable OR a member of a kept relation. All
//! nodes are kept in the compact [`NodeStore`] because ways are decoded after
//! nodes in PBF order and per-tile processing later needs coordinates on
//! demand. Administrative boundary relations (`type=boundary` +
//! `boundary=administrative`) are stored separately in
//! [`OsmData::boundaries`] for the overview map, not in `rels`.

use super::model::*;
use osmpbfreader::{OsmObj, OsmPbfReader};
use std::collections::{HashMap, HashSet};
use std::io::{Read, Seek, SeekFrom};

/// Drive the per-object loop over any iterator of PBF results.
fn drive_objs<I: Iterator<Item = Result<OsmObj, osmpbfreader::Error>>>(
    objs: I,
    mut f: impl FnMut(OsmObj),
) -> Result<(), String> {
    for obj in objs {
        match obj {
            Ok(o) => f(o),
            Err(e) => return Err(format!("pbf decode error: {e}")),
        }
    }
    Ok(())
}

/// Run `f` over every PBF object — parallel blob decoding on native targets
/// via osmpbfreader's `par_iter`, sequential on WASM.
fn for_each_obj<R: Read + Seek>(reader: &mut R, f: impl FnMut(OsmObj)) -> Result<(), String> {
    let mut pbf = OsmPbfReader::new(reader);
    #[cfg(not(target_arch = "wasm32"))]
    {
        drive_objs(pbf.par_iter(), f)
    }
    #[cfg(target_arch = "wasm32")]
    {
        drive_objs(pbf.iter(), f)
    }
}

/// Pass 1: collect the way ids that are members of a kept relation
/// (renderable multipolygon/boundary or administrative boundary — the latter
/// only for the overview map outlines, but their member ways are usually
/// untagged and must be kept too).
fn collect_member_way_ids<R: Read + Seek>(reader: &mut R) -> Result<HashSet<i64>, String> {
    let mut ids: HashSet<i64> = HashSet::new();
    for_each_obj(reader, |obj| {
        if let OsmObj::Relation(r) = obj {
            if rel_interesting(&r.tags) || rel_boundary(&r.tags) {
                for m in &r.refs {
                    if let osmpbfreader::OsmId::Way(w) = m.member {
                        ids.insert(w.0);
                    }
                }
            }
        }
    })?;
    Ok(ids)
}

pub fn load_pbf<R: Read + Seek>(mut reader: R) -> Result<OsmData, String> {
    // pass 1: which ways are members of kept multipolygon relations?
    let member_way_ids = collect_member_way_ids(&mut reader)?;
    reader
        .seek(SeekFrom::Start(0))
        .map_err(|e| format!("pbf rewind error: {e}"))?;

    let mut nodes: Vec<(i64, i32, i32)> = Vec::new();
    let mut node_tags: HashMap<i64, osmpbfreader::Tags> = HashMap::new();
    let mut ways: Vec<WayRec> = Vec::new();
    let mut rels: Vec<RelRec> = Vec::new();
    let mut boundaries: Vec<RelRec> = Vec::new();

    for_each_obj(&mut reader, |obj| match obj {
        OsmObj::Node(n) => {
            nodes.push((n.id.0, n.decimicro_lat, n.decimicro_lon));
            if !n.tags.is_empty() && node_tags_interesting(&n.tags) {
                node_tags.insert(n.id.0, n.tags);
            }
        }
        OsmObj::Way(w) => {
            if way_interesting(&w.tags) || member_way_ids.contains(&w.id.0) {
                ways.push(WayRec {
                    id: w.id.0,
                    nodes: w.nodes.iter().map(|n| n.0).collect(),
                    tags: w.tags,
                });
            }
        }
        OsmObj::Relation(r) => {
            let interesting = rel_interesting(&r.tags);
            if interesting || rel_boundary(&r.tags) {
                let members = r
                    .refs
                    .iter()
                    .filter_map(|m| match m.member {
                        osmpbfreader::OsmId::Way(w) => {
                            Some((w.0, m.role.to_string()))
                        }
                        _ => None,
                    })
                    .collect();
                let rec = RelRec {
                    id: r.id.0,
                    tags: r.tags,
                    members,
                };
                if interesting {
                    rels.push(rec);
                } else {
                    boundaries.push(rec);
                }
            }
        }
    })?;

    // Bounds over kept objects only (renderable ways + tagged point nodes) —
    // NOT over all file nodes: dropped objects (e.g. power lines crossing the
    // extract) can extend far beyond the mapped area and would inflate the
    // dataset bounds (used for the overview map, country detection, origin).
    let store = NodeStore::new(nodes);
    let mut bounds: Option<(f64, f64, f64, f64)> = None;
    for w in &ways {
        for &n in &w.nodes {
            if let Some(ll) = store.get(n) {
                extend_bounds(&mut bounds, ll.lat, ll.lon);
            }
        }
    }
    for &nid in node_tags.keys() {
        if let Some(ll) = store.get(nid) {
            extend_bounds(&mut bounds, ll.lat, ll.lon);
        }
    }

    // World units are ground meters at the dataset's center latitude.
    if let Some((_, minla, _, maxla)) = bounds {
        crate::mercator::set_ref_lat(f64::midpoint(minla, maxla));
    }

    Ok(OsmData {
        nodes: store,
        node_tags,
        ways,
        rels,
        boundaries,
        bounds,
    })
}

/// Load from a file path (native) or an in-memory buffer (wasm drag&drop).
pub fn load_pbf_file(path: &std::path::Path) -> Result<OsmData, String> {
    let f = std::fs::File::open(path).map_err(|e| format!("open {}: {e}", path.display()))?;
    if f.metadata().is_ok_and(|m| m.len() == 0) {
        return Err(format!("empty file: {}", path.display()));
    }
    load_pbf(f)
}

pub fn load_pbf_bytes(bytes: Vec<u8>) -> Result<OsmData, String> {
    // osmpbfreader treats an empty stream as a clean EOF and yields Ok with
    // zero objects; surface that as an error instead of a silent empty map.
    if bytes.is_empty() {
        return Err("empty input (0 bytes)".to_string());
    }
    load_pbf(std::io::Cursor::new(bytes))
}
