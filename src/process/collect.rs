//! Phase 1: collect ways and multipolygon relations of a tile into the
//! intermediate object model (areas / roads / polygons / kerbs / crossings).

use super::model::{Area, Ctx, Line, Objects, Poly, Road};
use crate::osm::class::HighwayClass;
use super::tags::{
    fold_oneway, is_crossing_way, is_platform_area, layer_of, opt_layer_of, parse_oneway, poly_kind,
    resolve_lanes, resolve_width, PolyKind,
};
use crate::geom::{ensure_ccw, hole_parents, ring_bbox, V};
use crate::osm::model::{tag, WayRec};
use crate::tile::TileIndex;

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

fn push_poly(objs: &mut Objects, kind: PolyKind, outer: Vec<V>, holes: Vec<Vec<V>>, tags: osmpbfreader::Tags) {
    let p = Poly { outer, holes, tags };
    match kind {
        PolyKind::Parking => objs.parking.push(p),
        PolyKind::Building => objs.buildings.push(p),
        PolyKind::Landuse => objs.landuse.push(p),
        PolyKind::Leisure => objs.leisure.push(p),
        PolyKind::Natural => objs.natural.push(p),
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
        let line = Line {
            pts: pts.to_vec(),
            node_ids: nodes.to_vec(),
            layer: opt_layer_of(t),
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

/// Push one area object (an `area:highway` / `railway=platform` polygon,
/// from a way or a relation).
#[allow(clippy::too_many_arguments)]
fn push_area(
    objs: &mut Objects,
    outer: Vec<V>,
    holes: Vec<Vec<V>>,
    class: HighwayClass,
    junction: bool,
    t: &osmpbfreader::Tags,
    node_ids: Vec<i64>,
    way_id: Option<i64>,
) {
    let bb = ring_bbox(&outer);
    objs.areas.push(Area {
        bb,
        outer,
        holes,
        class,
        junction,
        layer: layer_of(t),
        tags: t.clone(),
        node_ids,
        way_id,
        corresponding: Vec::new(),
        best: None,
        center: None,
        splits: Vec::new(),
    });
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
        bb: ring_bbox(&pts),
        pts,
        node_ids: w.nodes.clone(),
        tags: t.clone(),
        class,
        surface: None,
        surface_holes: Vec::new(),
        center: None,
        area_idx: None,
        junction: false,
        layer: layer_of(t),
        oneway,
        lanes_fwd: lf,
        lanes_bwd: lb,
        width: resolve_width(t, class, country),
        corr_areas: Vec::new(),
        overlays: Vec::new(),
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
                push_area(objs, ring, Vec::new(), HighwayClass::from_tag(ah), tag(t, "junction").is_some(), t, w.nodes.clone(), Some(w.id));
            }
        } else if is_platform_area(t, w.nodes.len() >= 4 && w.nodes.first() == w.nodes.last()) {
            // railway=platform forming an area: a platform patch (rendered
            // like a paved pedestrian area), not a road
            if let Some(ring) = closed_ring(w, &pts) {
                push_area(objs, ring, Vec::new(), HighwayClass::Platform, false, t, w.nodes.clone(), Some(w.id));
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
                    objs.bridges.push(Poly { outer: ring, holes: Vec::new(), tags: t.clone() });
                } else {
                    push_poly(objs, kind, ring, Vec::new(), t.clone());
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
                    .and_then(crate::defaults::parse_width_m)
                    .unwrap_or(crate::defaults::RAIL_GAUGE_DE);
                objs.rails.push(super::model::RailTrack {
                    pts,
                    gauge,
                    layer: opt_layer_of(t),
                    kind: super::model::RailKind::from_tag(rw),
                });
            }
        } else if tag(t, "man_made") == Some("bridge") {
            if let Some(ring) = closed_ring(w, &pts) {
                objs.bridges.push(Poly {
                    outer: ring,
                    holes: Vec::new(),
                    tags: t.clone(),
                });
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
            let mut outer = ensure_ccw(ring);
            outer.push(outer[0]);
            if let Some(ah) = tag(t, "area:highway") {
                let node_ids = rel_node_ids(ctx, index, &r.members);
                push_area(objs, outer, holes, HighwayClass::from_tag(ah), tag(t, "junction").is_some(), t, node_ids, None);
            } else if tag(t, "railway") == Some("platform") {
                // railway=platform multipolygon: a platform area
                let node_ids = rel_node_ids(ctx, index, &r.members);
                push_area(objs, outer, holes, HighwayClass::Platform, false, t, node_ids, None);
            } else if tag(t, "road_marking") == Some("restriction") {
                objs.restrictions.push(Poly {
                    outer,
                    holes,
                    tags: t.clone(),
                });
            } else if let Some(kind) = poly_kind(t) {
                // landuse=rail/railway mapped as a bridge renders as a
                // regular bridge structure (same rule as for ways)
                if kind == PolyKind::Landuse && is_rail_landuse(t) && mapped_as_bridge(t) {
                    objs.bridges.push(Poly { outer, holes, tags: t.clone() });
                } else {
                    push_poly(objs, kind, outer, holes, t.clone());
                }
            }
        }
    }
}

/// Assemble relation member ways into closed rings (joined by shared node ids).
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
    let mut rings = Vec::new();
    let mut unused: std::collections::VecDeque<Vec<i64>> = segs.into();
    while let Some(mut cur) = unused.pop_front() {
        loop {
            let end = *cur.last().unwrap();
            let start = *cur.first().unwrap();
            if end == start && cur.len() > 3 {
                break;
            }
            let mut grew = false;
            for i in 0..unused.len() {
                let s = &unused[i];
                if *s.first().unwrap() == end {
                    // s starts where cur ends: append s (minus the shared node)
                    cur.extend_from_slice(&s[1..]);
                } else if *s.last().unwrap() == end {
                    // s ends where cur ends: append s reversed (minus the shared node)
                    cur.extend(s[..s.len() - 1].iter().rev().copied());
                } else if *s.last().unwrap() == start {
                    // s ends where cur starts: prepend s (minus the shared node)
                    let mut nc = s[..s.len() - 1].to_vec();
                    nc.extend_from_slice(&cur);
                    cur = nc;
                } else if *s.first().unwrap() == start {
                    // s starts where cur starts: prepend s reversed (minus the shared node)
                    let mut nc: Vec<i64> = s[1..].iter().rev().copied().collect();
                    nc.extend_from_slice(&cur);
                    cur = nc;
                } else {
                    continue;
                }
                unused.remove(i);
                grew = true;
                break;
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

/// Nesting depth of each ring: outer = 0, hole = 1, island inside a hole = 2,
/// ... (the parent is the smallest containing ring). Iterative with a cycle
/// guard: duplicate or touching rings can make `hole_parents` produce mutual
/// parents (boundary counts as inside), which must not recurse forever.
fn ring_depths(parents: &[Option<usize>]) -> Vec<usize> {
    let n = parents.len();
    let mut depth = vec![0usize; n];
    for i in 0..n {
        // walk up the parent chain, remembering the path
        let mut path: Vec<usize> = vec![i];
        let mut cur = i;
        while let Some(j) = parents[cur] {
            if j == cur || path.contains(&j) {
                break; // cycle (degenerate input): treat cur as the top
            }
            path.push(j);
            cur = j;
        }
        // path[last] is the topmost ring (depth 0), path[0] = i the deepest
        for (k, &node) in path.iter().enumerate() {
            depth[node] = path.len() - 1 - k;
        }
    }
    depth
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
            let j = parents[i].unwrap();
            if let Some(s) = slot[j] {
                let mut h = ensure_cw(std::mem::take(&mut rings[i]));
                h.push(h[0]);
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
            way_bb: vec![None; ways.len()],
            rel_bb: Vec::new(),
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
}
