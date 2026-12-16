//! Phase 1: collect ways and multipolygon relations of a tile into the
//! intermediate object model (areas / roads / polygons / kerbs / crossings).

use super::model::{Area, Ctx, Line, Objects, Poly, Road};
use crate::osm::class::HighwayClass;
use super::tags::{
    fold_oneway, is_crossing_way, is_platform_area, layer_of, opt_layer_of, parse_oneway, poly_kind,
    resolve_lanes, resolve_width, PolyKind,
};
use crate::geom::{ensure_ccw, hole_parents, point_in_poly, ring_bbox, ring_depths, V};
use crate::osm::model::{tag, OsmData, WayRec};
use crate::tile::{TileIndex, TileKey};
use std::collections::{HashMap, HashSet};

/// Closed way -> CCW ring (without the duplicated closing vertex).
fn closed_ring(w: &WayRec, pts: &[V]) -> Option<Vec<V>> {
    if w.nodes.len() >= 4 && w.nodes.first() == w.nodes.last() && pts.len() >= 4 {
        let mut ring: Vec<V> = pts.to_vec();
        ring.pop();
        Some(ensure_ccw(ring))
    } else {
        None
    }
}

fn push_poly(objs: &mut Objects, kind: PolyKind, outer: Vec<V>, holes: Vec<Vec<V>>, tags: osmpbfreader::Tags, node_ids: Vec<i64>, osm_id: i64) {
    let p = Poly { outer, holes, tags, node_ids, osm_id };
    match kind {
        PolyKind::Place => objs.places.push(p),
        PolyKind::Building => objs.buildings.push(p),
        PolyKind::BuildingPart => objs.building_parts.push(p),
        PolyKind::Landuse => objs.landuse.push(p),
        PolyKind::Leisure => objs.leisure.push(p),
        PolyKind::Natural => objs.natural.push(p),
        PolyKind::TrolleyBay => objs.trolley_bays.push(p),
    }
}

/// `landuse=rail` / `landuse=railway`.
fn is_rail_landuse(t: &osmpbfreader::Tags) -> bool {
    matches!(tag(t, "landuse"), Some("rail" | "railway"))
}

/// Push a kerb/fence line. A closed polygon way can still carry a linear
/// barrier (e.g. a cemetery fence: barrier=fence + landuse=cemetery) — then
/// both the polygon and the line are kept.
fn push_barrier_line(objs: &mut Objects, b: &str, pts: &[V], nodes: &[i64], t: &osmpbfreader::Tags) {
    if (b == "kerb" || b == "fence") && pts.len() >= 2 {
        let fence_kind = if b == "fence" && tag(t, "fence_type") == Some("railing") {
            super::model::FenceKind::Railing
        } else {
            super::model::FenceKind::Fence
        };
        let height = if b == "fence" {
            tag(t, "height").and_then(crate::defaults::parse_height_m)
        } else {
            None
        };
        let line = Line {
            pts: pts.to_vec(),
            node_ids: nodes.to_vec(),
            layer: opt_layer_of(t),
            fence_kind,
            height,
        };
        if b == "kerb" {
            objs.kerbs.push(line);
        } else {
            objs.fences.push(line);
        }
    }
}

/// Mapped as a bridge structure (`man_made=bridge` or a `bridge` tag).
fn mapped_as_bridge(t: &osmpbfreader::Tags) -> bool {
    tag(t, "man_made") == Some("bridge")
        || tag(t, "bridge").is_some_and(|v| v != "no")
}

/// All member node ids of a relation (via its member ways), for kerb layer
/// inheritance and crossing-node detection.
fn rel_node_ids(ctx: &Ctx, index: &TileIndex, members: &[(i64, String)]) -> Vec<i64> {
    members
        .iter()
        .filter_map(|(wid, _)| index.way_by_id.get(wid))
        .flat_map(|&wi| ctx.data.ways[wi as usize].nodes.iter().copied())
        .collect()
}

pub(crate) fn make_road(
    w: &WayRec,
    pts: Vec<V>,
    class: HighwayClass,
    t: &osmpbfreader::Tags,
    country: crate::defaults::Country,
) -> Road {
    let oneway = parse_oneway(t, class);
    // oneway: all lanes travel in the oneway direction
    let (lf, lb) = resolve_lanes(t, class, country);
    let (lf, lb) = fold_oneway(oneway, lf, lb);
    Road {
        id: w.id,
        bbox: ring_bbox(&pts),
        pts,
        node_ids: w.nodes.clone(),
        tags: t.clone(),
        class,
        surface: None,
        surface_holes: Vec::new(),
        surface_bbox: None,
        center: None,
        area_idx: None,
        junction: false,
        layer: layer_of(t),
        oneway,
        lanes_fwd: lf,
        lanes_bwd: lb,
        width: resolve_width(t, class, country),
        corr_areas: Vec::new(),
        linked_areas: Vec::new(),
        overlays: Vec::new(),
        group: None,
    }
}

pub(crate) fn collect_ways(ctx: &Ctx, index: &TileIndex, key: crate::tile::TileKey, objs: &mut Objects) {
    for wi in index.ways_for(key) {
        let w = &ctx.data.ways[wi as usize];
        let t = &w.tags;
        let pts = ctx.way_pts(w);
        // computed up front: `pts` is moved into roads/crossings below
        let restriction_ring = if tag(t, "road_marking") == Some("restriction")
            && tag(t, "area:highway").is_none()
        {
            closed_ring(w, &pts)
        } else {
            None
        };
        if let Some(ah) = tag(t, "area:highway") {
            if let Some(ring) = closed_ring(w, &pts) {
                objs.areas.push(Area::new(ring, Vec::new(), HighwayClass::from_tag(ah), t.clone(), w.nodes.clone())
                    .with_junction(tag(t, "junction").is_some_and(|v| v != "no"))
                    .with_osm_id(w.id));
            }
        } else if tag(t, "amenity") == Some("parking") {
            // amenity=parking mapped as an area: treated like area:highway
            // (HighwayClass::Parking) — links with highway=service,
            // service=parking_aisle ways and inherits surface from them.
            if let Some(ring) = closed_ring(w, &pts) {
                objs.areas.push(Area::new(ring, Vec::new(), HighwayClass::Parking, t.clone(), w.nodes.clone())
                    .with_osm_id(w.id));
            }
        } else if is_platform_area(t, w.nodes.len() >= 4 && w.nodes.first() == w.nodes.last()) {
            // railway=platform forming an area: a platform patch (rendered
            // like a paved pedestrian area), not a road. An open way tagged
            // `area=yes` (or an unclosable ring) is a linear platform and
            // renders as a platform strip instead of vanishing.
            match closed_ring(w, &pts) {
                Some(ring) => {
                    objs.areas.push(Area::new(ring, Vec::new(), HighwayClass::Platform, t.clone(), w.nodes.clone())
                        .with_osm_id(w.id));
                }
                None if pts.len() >= 2 => {
                    objs.roads.push(make_road(w, pts, HighwayClass::Platform, t, ctx.country));
                }
                None => {}
            }
        } else if let Some(h) = tag(t, "highway") {
            if pts.len() >= 2 {
                let class = HighwayClass::from_tag(h);
                if class.is_crossing_candidate() && is_crossing_way(t) {
                    objs.crossings.push(super::model::Crossing {
                        pts,
                        node_ids: w.nodes.clone(),
                        tags: t.clone(),
                    });
                } else {
                    objs.roads.push(make_road(w, pts, class, t, ctx.country));
                }
            }
        } else if let Some(kind) = poly_kind(t) {
            if let Some(ring) = closed_ring(w, &pts) {
                // landuse=rail/railway mapped as a bridge (man_made=bridge or a
                // bridge tag) renders as a regular bridge structure, not as a
                // ballast-patterned rail yard
                if kind == PolyKind::Landuse && is_rail_landuse(t) && mapped_as_bridge(t) {
                    objs.bridges.push((w.id, Poly { outer: ring, holes: Vec::new(), tags: t.clone(), node_ids: w.nodes.clone(), osm_id: w.id }));
                } else {
                    push_poly(objs, kind, ring, Vec::new(), t.clone(), w.nodes.clone(), w.id);
                }
            }
            // a closed polygon way can still carry a linear barrier
            // (e.g. a cemetery fence: barrier=fence + landuse=cemetery)
            if let Some(b) = tag(t, "barrier") {
                push_barrier_line(objs, b, &pts, &w.nodes, t);
            }
        } else if let Some(b) = tag(t, "barrier") {
            push_barrier_line(objs, b, &pts, &w.nodes, t);
        } else if let Some(rw) = tag(t, "railway") {
            // tracks (rail/tram/light_rail): rendered as rail lines, plus a
            // ballast bed with crossties when not inside a road geometry
            if matches!(rw, "rail" | "tram" | "light_rail") && pts.len() >= 2 {
                let gauge = tag(t, "gauge")
                    .and_then(crate::defaults::parse_gauge_m)
                    .unwrap_or(crate::defaults::RAIL_GAUGE_DE);
                objs.rails.push(super::model::RailTrack {
                    pts,
                    node_ids: w.nodes.clone(),
                    gauge,
                    layer: opt_layer_of(t),
                    kind: super::model::RailKind::from_tag(rw),
                });
            }
        } else if tag(t, "man_made") == Some("bridge") {
            if let Some(ring) = closed_ring(w, &pts) {
                objs.bridges.push((w.id, Poly {
                    outer: ring,
                    holes: Vec::new(),
                    tags: t.clone(),
                    node_ids: w.nodes.clone(),
                    osm_id: w.id,
                }));
            }
        }
        // road_marking=restriction areas (Sperrfläche): marking quads on top
        // of the ground, independent of any polygon role the way may also have
        // (e.g. landuse=emergency). area:highway=prohibited ways are handled
        // through their Area (rendered as restriction markings in emit).
        if let Some(ring) = restriction_ring {
            objs.restrictions.push(Poly {
                outer: ring,
                holes: Vec::new(),
                tags: t.clone(),
                node_ids: w.nodes.clone(),
                osm_id: w.id,
            });
        }
    }
}

pub(crate) fn collect_relations(ctx: &Ctx, index: &TileIndex, key: crate::tile::TileKey, objs: &mut Objects) {
    for ri in index.rels_for(key) {
        let r = &ctx.data.rels[ri as usize];
        let t = &r.tags;
        let rings = assemble_rings(ctx, index, &r.members);
        if rings.is_empty() {
            continue;
        }
        for (ring, holes) in ring_polys(rings) {
            // assemble_rings returns closed rings — only re-close when needed
            let mut outer = ensure_ccw(ring);
            if outer.first() != outer.last() {
                outer.push(outer[0]);
            }
            if let Some(ah) = tag(t, "area:highway") {
                let node_ids = rel_node_ids(ctx, index, &r.members);
                objs.areas.push(Area::new(outer, holes, HighwayClass::from_tag(ah), t.clone(), node_ids)
                    .with_junction(tag(t, "junction").is_some_and(|v| v != "no"))
                    .with_osm_id(-r.id));
            } else if tag(t, "amenity") == Some("parking") {
                // amenity=parking multipolygon: treated like area:highway
                let node_ids = rel_node_ids(ctx, index, &r.members);
                objs.areas.push(Area::new(outer, holes, HighwayClass::Parking, t.clone(), node_ids)
                    .with_osm_id(-r.id));
            } else if tag(t, "railway") == Some("platform") {
                // railway=platform multipolygon: a platform area
                let node_ids = rel_node_ids(ctx, index, &r.members);
                objs.areas.push(Area::new(outer, holes, HighwayClass::Platform, t.clone(), node_ids)
                    .with_osm_id(-r.id));
            } else if tag(t, "road_marking") == Some("restriction") {
                let node_ids = rel_node_ids(ctx, index, &r.members);
                objs.restrictions.push(Poly {
                    outer,
                    holes,
                    tags: t.clone(),
                    node_ids,
                    osm_id: -r.id,
                });
            } else if let Some(kind) = poly_kind(t) {
                // landuse=rail/railway mapped as a bridge renders as a
                // regular bridge structure (same rule as for ways)
                let node_ids = rel_node_ids(ctx, index, &r.members);
                if kind == PolyKind::Landuse && is_rail_landuse(t) && mapped_as_bridge(t) {
                    objs.bridges.push((-r.id, Poly { outer, holes, tags: t.clone(), node_ids, osm_id: -r.id }));
                } else {
                    push_poly(objs, kind, outer, holes, t.clone(), node_ids, -r.id);
                }
            }
        }
    }
}

/// Semantic IDs of building outlines that contain at least one
/// `building:part` ANYWHERE in the dataset (not just within one tile): way
/// IDs positive, relation IDs negated (the `Poly::osm_id` convention). The
/// iso mode's extrusion and the drive mode's collision use the parts instead
/// of such outlines everywhere ("parts replace their outline"); 2D modes
/// keep rendering the outline. Computed once at index build from the tile
/// fan-out: a part lies inside its outline, so the outline is indexed in
/// the tile of every part node. An outline is marked when it FULLY contains
/// a part (all part nodes inside, boundary inclusive); only when no
/// candidate outline fully contains the part does the any-node rule apply
/// (a part sticking out of its true outline still marks it) — a partial
/// overlap alone (a neighboring building's part clipping the outline) must
/// not mark it.
pub(crate) fn building_outlines_with_parts(data: &OsmData, index: &TileIndex) -> HashSet<i64> {
    let country = crate::defaults::Country::from_bounds(data.bounds);
    let node_pt = |nid: i64| -> Option<V> {
        data.nodes
            .get(nid)
            .map(|ll| V::new(crate::mercator::lon_to_x(ll.lon), crate::mercator::lat_to_y(ll.lat)))
    };
    let is_outline_way = |wi: u32| {
        let w = &data.ways[wi as usize];
        poly_kind(&w.tags) == Some(PolyKind::Building)
            && w.nodes.len() >= 4
            && w.nodes.first() == w.nodes.last()
    };
    let is_outline_rel = |ri: u32| poly_kind(&data.rels[ri as usize].tags) == Some(PolyKind::Building);
    // Per-tile candidate outline lists, built once from the fan-out (scanning
    // a dense tile's whole way list per part would be too slow); oversized
    // outlines are collected into their own prefiltered lists below.
    let mut outline_ways: HashMap<TileKey, Vec<u32>> = HashMap::new();
    for (key, list) in &index.ways {
        for &wi in list {
            if is_outline_way(wi) {
                outline_ways.entry(*key).or_default().push(wi);
            }
        }
    }
    let mut outline_rels: HashMap<TileKey, Vec<u32>> = HashMap::new();
    for (key, list) in &index.rels {
        for &ri in list {
            if is_outline_rel(ri) {
                outline_rels.entry(*key).or_default().push(ri);
            }
        }
    }
    // oversized outlines are not in the per-tile lists — prefilter them once
    // (the per-candidate tag check below would otherwise run per part)
    let oversized_outline_ways: Vec<u32> = index
        .oversized_ways
        .iter()
        .copied()
        .filter(|&wi| is_outline_way(wi))
        .collect();
    let oversized_outline_rels: Vec<u32> = index
        .oversized_rels
        .iter()
        .copied()
        .filter(|&ri| is_outline_rel(ri))
        .collect();
    // Assembled relation outline rings (world meters), cached per relation.
    let ctx = Ctx {
        data,
        country,
        ox: 0.0,
        oy: 0.0,
    };
    // Outline way rings (world meters), cached per way — rebuilt per
    // part/candidate pair otherwise
    let mut way_rings: HashMap<u32, Vec<V>> = HashMap::new();
    let mut rel_rings: HashMap<u32, Vec<(Vec<V>, Vec<Vec<V>>)>> = HashMap::new();
    let mut out: HashSet<i64> = HashSet::new();

    // Test one part (its member node ids) against the candidate outlines;
    // outlines fully containing the part are marked, else (fallback) any
    // outline with a part node inside (the boundary counts as inside, so
    // parts sharing nodes with their outline match too).
    let test_part = |part_nodes: &[i64],
                         out: &mut HashSet<i64>,
                         way_rings: &mut HashMap<u32, Vec<V>>,
                         rel_rings: &mut HashMap<u32, Vec<(Vec<V>, Vec<Vec<V>>)>>| {
        let pts: Vec<V> = part_nodes.iter().filter_map(|&n| node_pt(n)).collect();
        if pts.is_empty() {
            return;
        }
        // the part's own bbox for the O(1) candidate prefilter
        let mut pmn = V::new(f64::INFINITY, f64::INFINITY);
        let mut pmx = V::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
        for p in &pts {
            pmn.x = pmn.x.min(p.x);
            pmn.y = pmn.y.min(p.y);
            pmx.x = pmx.x.max(p.x);
            pmx.y = pmx.y.max(p.y);
        }
        let overlaps = |b: (f64, f64, f64, f64)| {
            pmn.x <= b.2 && pmx.x >= b.0 && pmn.y <= b.3 && pmx.y >= b.1
        };
        // Candidate outlines are gathered from the tiles of ALL part nodes, not
        // just the first: an outline containing any part node covers that
        // node's tile in its (inclusive, monotonic) bbox fan-out, so no
        // containing outline is missed even when the first node sticks out
        // of the outline into another tile. Collected into Vecs (cheaper
        // than hashing), bbox-prefiltered, then sorted/deduped so each
        // candidate is tested once.
        let mut cand_ways: Vec<u32> = Vec::new();
        let mut cand_rels: Vec<u32> = Vec::new();
        for p in &pts {
            let key = TileKey::from_pos(p.x, p.y);
            if let Some(list) = outline_ways.get(&key) {
                for &wi in list {
                    if let Some(b) = index.way_bboxes[wi as usize] {
                        if overlaps(b) {
                            cand_ways.push(wi);
                        }
                    }
                }
            }
            if let Some(list) = outline_rels.get(&key) {
                for &ri in list {
                    if let Some(b) = index.rel_bboxes[ri as usize] {
                        if overlaps(b) {
                            cand_rels.push(ri);
                        }
                    }
                }
            }
        }
        cand_ways.sort_unstable();
        cand_ways.dedup();
        cand_rels.sort_unstable();
        cand_rels.dedup();
        // Test one candidate outline: returns how many of the part's points
        // lie inside it (the boundary counts as inside, so parts sharing
        // nodes with their outline match too). 0 = no overlap.
        let test_way = |wi: u32, way_rings: &mut HashMap<u32, Vec<V>>| -> usize {
            let Some(b) = index.way_bboxes[wi as usize] else {
                return 0;
            };
            if !overlaps(b) {
                return 0;
            }
            let ring = way_rings.entry(wi).or_insert_with(|| {
                data.ways[wi as usize]
                    .nodes
                    .iter()
                    .filter_map(|&n| node_pt(n))
                    .collect()
            });
            pts.iter().filter(|p| point_in_poly(**p, ring, &[])).count()
        };
        let test_rel = |ri: u32, rel_rings: &mut HashMap<u32, Vec<(Vec<V>, Vec<Vec<V>>)>>| -> usize {
            let Some(b) = index.rel_bboxes[ri as usize] else {
                return 0;
            };
            if !overlaps(b) {
                return 0;
            }
            let polys = rel_rings.entry(ri).or_insert_with(|| {
                ring_polys(assemble_rings(&ctx, index, &data.rels[ri as usize].members))
            });
            pts.iter()
                .filter(|p| polys.iter().any(|(o, h)| point_in_poly(**p, o, h)))
                .count()
        };
        // Mark the outlines that FULLY contain the part (all its points
        // inside). Only when NO candidate fully contains it fall back to
        // the any-node rule: a part of a NEIGHBORING building (or of the
        // building below an elevated outline) that merely overlaps the
        // outline must not mark it — the outline would then be replaced by
        // parts that belong to another building and vanish in the iso/drive
        // mode — while a part sticking out of its true outline still marks
        // it via the fallback.
        let mut full: Vec<i64> = Vec::new();
        let mut partial: Vec<i64> = Vec::new();
        for &wi in cand_ways.iter().chain(oversized_outline_ways.iter()) {
            let inside = test_way(wi, way_rings);
            if inside == 0 {
                continue;
            }
            if inside == pts.len() {
                full.push(data.ways[wi as usize].id);
            } else {
                partial.push(data.ways[wi as usize].id);
            }
        }
        for &ri in cand_rels.iter().chain(oversized_outline_rels.iter()) {
            let inside = test_rel(ri, rel_rings);
            if inside == 0 {
                continue;
            }
            if inside == pts.len() {
                full.push(-data.rels[ri as usize].id);
            } else {
                partial.push(-data.rels[ri as usize].id);
            }
        }
        if full.is_empty() {
            out.extend(partial);
        } else {
            out.extend(full);
        }
    };

    for w in &data.ways {
        if poly_kind(&w.tags) != Some(PolyKind::BuildingPart) {
            continue;
        }
        // only closed ways become part polygons (see collect_ways)
        if w.nodes.len() < 4 || w.nodes.first() != w.nodes.last() {
            continue;
        }
        test_part(&w.nodes, &mut out, &mut way_rings, &mut rel_rings);
    }
    for r in &data.rels {
        if poly_kind(&r.tags) != Some(PolyKind::BuildingPart) {
            continue;
        }
        let nodes = rel_node_ids(&ctx, index, &r.members);
        if !nodes.is_empty() {
            test_part(&nodes, &mut out, &mut way_rings, &mut rel_rings);
        }
    }
    out
}

/// Assemble relation member ways into closed rings (joined by shared node ids).
/// Uses a HashMap from endpoint node id to segment indices for O(1) lookups
/// instead of the previous O(n²) linear scan + Vec::remove.
///
/// Behavior note: the rewrite checks `end`-attachments before `start`-attachments
/// when both are possible at a junction node. The old linear scan took the first
/// segment matching any of the four join conditions in scan order. At ambiguous
/// junctions (a node where more than two segment endpoints meet), this can
/// assemble different-but-valid rings. Well-formed multipolygon relations have
/// exactly two segment endpoints per junction node, so the behavior is identical
/// for valid input.
fn assemble_rings(ctx: &Ctx, index: &TileIndex, members: &[(i64, String)]) -> Vec<Vec<V>> {
    let mut segs: Vec<Vec<i64>> = Vec::new();
    for (wid, _role) in members {
        if let Some(&wi) = index.way_by_id.get(wid) {
            let w = &ctx.data.ways[wi as usize];
            if w.nodes.len() >= 2 {
                segs.push(w.nodes.clone());
            }
        }
    }
    if segs.is_empty() {
        return Vec::new();
    }

    // Map each endpoint node id to the indices of segments that start or end
    // there. Each segment appears under both its first and last node id.
    let mut endpoint_map: std::collections::HashMap<i64, Vec<usize>> = std::collections::HashMap::new();
    for (si, seg) in segs.iter().enumerate() {
        let (Some(&first), Some(&last)) = (seg.first(), seg.last()) else {
            crate::diag::error("assemble_rings: empty member-way segment; skipping it");
            continue;
        };
        endpoint_map.entry(first).or_default().push(si);
        if last != first {
            endpoint_map.entry(last).or_default().push(si);
        }
    }

    let mut used = vec![false; segs.len()];
    let mut rings = Vec::new();

    for start_idx in 0..segs.len() {
        if used[start_idx] {
            continue;
        }
        used[start_idx] = true;
        let mut cur = segs[start_idx].clone();

        loop {
            let (Some(&start), Some(&end)) = (cur.first(), cur.last()) else {
                crate::diag::error("assemble_rings: assembled ring ran empty; stopping the join");
                break;
            };
            if end == start && cur.len() > 3 {
                break;
            }

            // Find an unused segment sharing the current end or start node.
            let mut grew = false;
            for &node in &[end, start] {
                if let Some(candidates) = endpoint_map.get(&node) {
                    for &si in candidates {
                        if used[si] {
                            continue;
                        }
                        let s = &segs[si];
                        let (Some(&s_first), Some(&s_last)) = (s.first(), s.last()) else {
                            crate::diag::error("assemble_rings: empty member-way segment; skipping it");
                            continue;
                        };

                        if node == end {
                            if s_first == end {
                                // s starts where cur ends: append s (minus shared node)
                                cur.extend_from_slice(&s[1..]);
                            } else if s_last == end {
                                // s ends where cur ends: append s reversed
                                cur.extend(s[..s.len() - 1].iter().rev().copied());
                            } else {
                                continue;
                            }
                        } else {
                            // node == start
                            if s_last == start {
                                // s ends where cur starts: prepend s (minus shared node)
                                let mut nc = s[..s.len() - 1].to_vec();
                                nc.extend_from_slice(&cur);
                                cur = nc;
                            } else if s_first == start {
                                // s starts where cur starts: prepend s reversed
                                let mut nc: Vec<i64> = s[1..].iter().rev().copied().collect();
                                nc.extend_from_slice(&cur);
                                cur = nc;
                            } else {
                                continue;
                            }
                        }
                        used[si] = true;
                        grew = true;
                        break;
                    }
                }
                if grew {
                    break;
                }
            }
            if !grew {
                break;
            }
        }

        if cur.len() >= 4 && cur.first() == cur.last() {
            let pts: Vec<V> = cur.iter().filter_map(|&n| ctx.to_local(n)).collect();
            if pts.len() >= 4 {
                rings.push(pts);
            }
        }
    }
    rings
}

/// Group assembled rings into polygons by nesting: rings at even depth are
/// outer rings, rings at odd depth are holes of their parent (closed and
/// wound CW). Only outer rings are returned — a hole ring must NOT be
/// emitted as a standalone polygon too, or it would fill its own hole
/// (an annulus relation would render as a closed circle and overwrite
/// whatever is mapped inside the hole).
fn ring_polys(mut rings: Vec<Vec<V>>) -> Vec<(Vec<V>, Vec<Vec<V>>)> {
    use crate::geom::ensure_cw;
    let n = rings.len();
    let parents = hole_parents(&rings);
    let depth = ring_depths(&parents);
    let mut polys: Vec<(Vec<V>, Vec<Vec<V>>)> = Vec::new();
    let mut slot: Vec<Option<usize>> = vec![None; n];
    for i in 0..n {
        if depth[i].is_multiple_of(2) {
            slot[i] = Some(polys.len());
            polys.push((std::mem::take(&mut rings[i]), Vec::new()));
        }
    }
    for i in 0..n {
        if !depth[i].is_multiple_of(2) {
            let Some(j) = parents[i] else {
                crate::diag::error(&format!(
                    "ring_polys: hole ring {i} has no parent outer ring; dropping it"
                ));
                continue;
            };
            if let Some(s) = slot[j] {
                let mut h = ensure_cw(std::mem::take(&mut rings[i]));
                if h.first() != h.last() {
                    h.push(h[0]);
                }
                polys[s].1.push(h);
            }
        }
    }
    polys
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{signed_area, V};

    fn ring(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<V> {
        vec![
            V::new(x0, y0),
            V::new(x1, y0),
            V::new(x1, y1),
            V::new(x0, y1),
            V::new(x0, y0),
        ]
    }

    #[test]
    fn ring_polys_annulus_emits_only_outer() {
        // outer 0..10 with inner 4..6: exactly one polygon (outer + hole);
        // the inner ring must NOT be emitted as its own polygon — that would
        // fill the hole and overwrite whatever is inside it
        let polys = ring_polys(vec![ring(0.0, 0.0, 10.0, 10.0), ring(4.0, 4.0, 6.0, 6.0)]);
        assert_eq!(polys.len(), 1, "hole ring emitted as standalone polygon: {polys:?}");
        assert_eq!(polys[0].0.len(), 5);
        assert_eq!(polys[0].1.len(), 1);
        // closed hole ring (closing vertex duplicated, as before)
        assert_eq!(polys[0].1[0].first(), polys[0].1[0].last());
        assert!(signed_area(&polys[0].1[0]) < 0.0, "hole must be CW");
    }

    #[test]
    fn ring_polys_island_in_hole_is_outer_again() {
        // outer 0..10, hole 2..8, island 4..6 inside the hole: the island is
        // an outer ring again (nesting alternates)
        let polys = ring_polys(vec![
            ring(0.0, 0.0, 10.0, 10.0),
            ring(2.0, 2.0, 8.0, 8.0),
            ring(4.0, 4.0, 6.0, 6.0),
        ]);
        assert_eq!(polys.len(), 2, "{polys:?}");
        let with_hole = polys.iter().find(|(_, h)| !h.is_empty()).expect("outer with hole");
        assert_eq!(with_hole.1.len(), 1);
        assert!((signed_area(&with_hole.0).abs() - 100.0).abs() < 1e-9);
        let island = polys.iter().find(|(_, h)| h.is_empty()).expect("island as outer");
        assert!((signed_area(&island.0).abs() - 4.0).abs() < 1e-9);
    }

    #[test]
    fn ring_polys_two_disjoint_outers() {
        let polys = ring_polys(vec![ring(0.0, 0.0, 10.0, 10.0), ring(20.0, 20.0, 30.0, 30.0)]);
        assert_eq!(polys.len(), 2);
        assert!(polys.iter().all(|(_, h)| h.is_empty()));
    }

    /// Build a tiny dataset: `node_coords` (id -> decimicro lat/lon) and ways
    /// (way id -> node ids), plus a Ctx/TileIndex pair for `assemble_rings`.
    fn ring_setup(
        node_coords: &[(i64, i32, i32)],
        ways: &[(i64, Vec<i64>)],
    ) -> (crate::osm::model::OsmData, TileIndex) {
        use crate::osm::model::{NodeStore, OsmData, WayRec};
        use std::collections::HashMap;
        let data = OsmData {
            nodes: NodeStore::new(node_coords.to_vec()),
            node_tags: HashMap::new(),
            ways: ways
                .iter()
                .map(|(id, nodes)| WayRec {
                    id: *id,
                    nodes: nodes.clone(),
                    tags: osmpbfreader::Tags::new(),
                })
                .collect(),
            rels: Vec::new(),
            boundaries: Vec::new(),
            bounds: None,
        };
        let way_by_id: HashMap<i64, u32> = ways
            .iter()
            .enumerate()
            .map(|(i, (id, _))| (*id, i as u32))
            .collect();
        let index = TileIndex {
            ways: HashMap::new(),
            rels: HashMap::new(),
            points: HashMap::new(),
            oversized_ways: Vec::new(),
            oversized_rels: Vec::new(),
            way_by_id,
            way_bboxes: vec![None; ways.len()],
            rel_bboxes: Vec::new(),
            way_reach: vec![0.0; ways.len()],
            rel_reach: Vec::new(),
            outlines_with_parts: HashSet::new(),
        };
        (data, index)
    }

    #[test]
    fn assemble_rings_joins_reverse_oriented_members() {
        // Hexagon 1-2-3-4-5-6-1 split into three ways, two of which are
        // oriented "backwards" relative to the first: way 11 ends where way 10
        // ends (join at end/end, needs reversing way 11), way 12 starts where
        // the extended ring starts... all joins must reconstruct the ring.
        let node_coords: Vec<(i64, i32, i32)> =
            (1..=6i64).map(|i| (i, i as i32 * 1000, i as i32 * 1007)).collect();
        let ways: Vec<(i64, Vec<i64>)> = vec![
            (10, vec![1, 2, 3]),
            (11, vec![5, 4, 3]), // ends at 3 == cur end: reverse-join at the end
            (12, vec![1, 6, 5]), // starts at 1 == cur start: reverse-join at the start
        ];
        let (data, index) = ring_setup(&node_coords, &ways);
        let ctx = Ctx {
            data: &data,
            country: crate::defaults::Country::De,
            ox: 0.0,
            oy: 0.0,
        };
        let members: Vec<(i64, String)> = ways.iter().map(|(id, _)| (*id, "outer".into())).collect();
        let rings = assemble_rings(&ctx, &index, &members);
        assert_eq!(rings.len(), 1, "ring lost/corrupted: {rings:?}");
        let ring = &rings[0];
        assert_eq!(ring.first(), ring.last(), "ring must be closed");
        let mut xs: Vec<f64> = ring.iter().map(|p| p.x).collect();
        xs.sort_by(|a, b| a.total_cmp(b));
        xs.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        assert_eq!(xs.len(), 6, "ring must contain all 6 nodes exactly once: {xs:?}");
    }

    #[test]
    fn assemble_rings_reverse_join_at_start() {
        // Ring 9-8-3-2-1-5-9: first way [3,2,1], then a way STARTING at the
        // current start (3): [3,8,9] must be prepended reversed, then [1,5,9]
        // closes it.
        let node_coords: Vec<(i64, i32, i32)> = [1i64, 2, 3, 5, 8, 9]
            .iter()
            .map(|&i| (i, i as i32 * 1000, i as i32 * 1009))
            .collect();
        let ways: Vec<(i64, Vec<i64>)> = vec![
            (20, vec![3, 2, 1]),
            (21, vec![3, 8, 9]), // starts at 3 == cur start: prepend reversed
            (22, vec![1, 5, 9]),
        ];
        let (data, index) = ring_setup(&node_coords, &ways);
        let ctx = Ctx {
            data: &data,
            country: crate::defaults::Country::De,
            ox: 0.0,
            oy: 0.0,
        };
        let members: Vec<(i64, String)> = ways.iter().map(|(id, _)| (*id, "outer".into())).collect();
        let rings = assemble_rings(&ctx, &index, &members);
        assert_eq!(rings.len(), 1, "ring lost/corrupted: {rings:?}");
        let ring = &rings[0];
        assert_eq!(ring.first(), ring.last(), "ring must be closed");
        let mut xs: Vec<f64> = ring.iter().map(|p| p.x).collect();
        xs.sort_by(|a, b| a.total_cmp(b));
        xs.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        assert_eq!(xs.len(), 6, "ring must contain all 6 nodes exactly once: {xs:?}");
    }

    #[test]
    fn ring_depths_survives_mutual_parents() {
        // duplicate rings: each contains the other's first vertex (boundary
        // counts as inside) -> mutual parents; must not recurse/loop forever
        let parents = vec![Some(1usize), Some(0usize)];
        let d = ring_depths(&parents);
        assert_eq!(d.len(), 2);
        // and a normal chain
        let parents = vec![None, Some(0usize), Some(1usize)];
        assert_eq!(ring_depths(&parents), vec![0, 1, 2]);
    }

    /// Build a synthetic dataset for the outline/part matching: node coords
    /// in decimicro degrees (topology is all that matters — the mercator
    /// transform is monotonic per axis, so containment is preserved).
    fn parts_setup() -> crate::osm::model::OsmData {
        use crate::osm::model::{NodeStore, OsmData, RelRec, WayRec};
        use std::collections::HashMap;
        // squares (decimicro degrees): outline A 0..10000, part inside
        // 2000..4000, part outside 20000..22000, part sharing outline node 1;
        // relation outline B 50000..60000 (member way 103) with part inside
        let nodes: Vec<(i64, i32, i32)> = vec![
            (1, 0, 0),
            (2, 0, 10000),
            (3, 10000, 10000),
            (4, 10000, 0),
            (5, 2000, 2000),
            (6, 2000, 4000),
            (7, 4000, 4000),
            (8, 4000, 2000),
            (9, 20000, 20000),
            (10, 20000, 22000),
            (11, 22000, 22000),
            (12, 22000, 20000),
            (13, 50000, 50000),
            (14, 50000, 60000),
            (15, 60000, 60000),
            (16, 60000, 50000),
            (17, 52000, 52000),
            (18, 52000, 54000),
            (19, 54000, 54000),
            (20, 54000, 52000),
            (21, 3000, 1000),
            (22, 1000, 3000),
            // outline C 200000..210000 with a part whose FIRST node lies far
            // outside it (10 degrees away, another tile entirely)
            (23, 100_000_000, 100_000_000),
            (24, 202_000, 202_000),
            (25, 202_000, 208_000),
            (26, 208_000, 208_000),
            (27, 200_000, 200_000),
            (28, 200_000, 210_000),
            (29, 210_000, 210_000),
            (30, 210_000, 200_000),
        ];
        let tags = |pairs: &[(&str, &str)]| crate::testutil::tags(pairs);
        let ways = vec![
            WayRec { id: 100, nodes: vec![1, 2, 3, 4, 1], tags: tags(&[("building", "yes")]) },
            WayRec { id: 101, nodes: vec![5, 6, 7, 8, 5], tags: tags(&[("building:part", "yes")]) },
            WayRec { id: 102, nodes: vec![9, 10, 11, 12, 9], tags: tags(&[("building:part", "yes")]) },
            WayRec { id: 103, nodes: vec![13, 14, 15, 16, 13], tags: osmpbfreader::Tags::new() },
            WayRec { id: 104, nodes: vec![17, 18, 19, 20, 17], tags: tags(&[("building:part", "yes")]) },
            // part sharing outline node 1 (boundary counts as inside)
            WayRec { id: 105, nodes: vec![1, 21, 22, 1], tags: tags(&[("building:part", "yes")]) },
            WayRec { id: 107, nodes: vec![27, 28, 29, 30, 27], tags: tags(&[("building", "yes")]) },
            // part 108: first node 23 is ~1000 km away (another tile), the
            // other nodes lie inside outline C (way 107)
            WayRec { id: 108, nodes: vec![23, 24, 25, 26, 23], tags: tags(&[("building:part", "yes")]) },
        ];
        let rels = vec![RelRec {
            id: 200,
            tags: tags(&[("type", "multipolygon"), ("building", "yes")]),
            members: vec![(103, "outer".to_string())],
        }];
        OsmData {
            nodes: NodeStore::new(nodes),
            node_tags: HashMap::new(),
            ways,
            rels,
            boundaries: Vec::new(),
            bounds: None,
        }
    }

    #[test]
    fn outlines_with_parts_are_matched_globally() {
        let data = parts_setup();
        let index = crate::tile::TileIndex::build(&data);
        let set = &index.outlines_with_parts;
        // way outline 100 contains parts 101 and 105 (boundary node counts)
        assert!(set.contains(&100), "way outline with parts: {set:?}");
        // relation outline 200 (negated ID) contains part 104
        assert!(set.contains(&-200), "relation outline with parts: {set:?}");
        // outline 107 contains part 108 (first node sticks out, see the
        // dedicated test below)
        assert!(set.contains(&107), "outline with stick-out part: {set:?}");
        // the outside part 102 marks nothing; no other outlines exist
        assert_eq!(set.len(), 3, "only the containing outlines: {set:?}");
    }

    #[test]
    fn outlines_with_parts_matched_when_first_node_sticks_out() {
        let data = parts_setup();
        let index = crate::tile::TileIndex::build(&data);
        let set = &index.outlines_with_parts;
        // part 108's first node is ~1000 km from outline C (another tile);
        // its other nodes lie inside C. Candidates must be gathered from
        // EVERY part node's tile, not just the first node's, or C is missed.
        assert!(
            set.contains(&107),
            "outline whose part sticks out in its first node: {set:?}"
        );
    }

    #[test]
    fn outlines_with_parts_prefer_full_containment() {
        // Two overlapping outlines A (0..10000) and B (5000..15000); a part
        // fully inside B that only partially overlaps A must mark B ONLY.
        // Under the any-node rule A would be marked too — and then replaced
        // by parts that belong to B's building, vanishing in the iso/drive
        // mode (the reported bug: way/109329987, way/118432715).
        use crate::osm::model::{NodeStore, OsmData, WayRec};
        use std::collections::HashMap;
        let nodes: Vec<(i64, i32, i32)> = vec![
            // outline A: square 0..10000
            (1, 0, 0),
            (2, 0, 10000),
            (3, 10000, 10000),
            (4, 10000, 0),
            // outline B: square 5000..15000 (overlaps A's upper right)
            (5, 5000, 5000),
            (6, 5000, 15000),
            (7, 15000, 15000),
            (8, 15000, 5000),
            // part: square 8000..12000 — fully inside B, half inside A
            (9, 8000, 8000),
            (10, 8000, 12000),
            (11, 12000, 12000),
            (12, 12000, 8000),
        ];
        let tags = |pairs: &[(&str, &str)]| crate::testutil::tags(pairs);
        let ways = vec![
            WayRec { id: 100, nodes: vec![1, 2, 3, 4, 1], tags: tags(&[("building", "yes")]) },
            WayRec { id: 101, nodes: vec![5, 6, 7, 8, 5], tags: tags(&[("building", "yes")]) },
            WayRec { id: 102, nodes: vec![9, 10, 11, 12, 9], tags: tags(&[("building:part", "yes")]) },
        ];
        let data = OsmData {
            nodes: NodeStore::new(nodes),
            node_tags: HashMap::new(),
            ways,
            rels: Vec::new(),
            boundaries: Vec::new(),
            bounds: None,
        };
        let index = crate::tile::TileIndex::build(&data);
        let set = &index.outlines_with_parts;
        assert!(set.contains(&101), "full container B marked: {set:?}");
        assert!(!set.contains(&100), "partial overlap A must NOT be marked: {set:?}");
        assert_eq!(set.len(), 1, "only B: {set:?}");
    }
}
