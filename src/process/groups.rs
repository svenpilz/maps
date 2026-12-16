//! Virtual grouping of connected roads by physical appearance.
//!
//! Ways of one physical road are often split in OSM (e.g. at a bridge: the
//! approach way at layer 0 and the bridge way at layer 1 share an endpoint
//! node but differ in `name`, `layer`, `bridge` tags). When the physical
//! appearance is identical — class, oneway, lane counts, turn:lanes, surface,
//! lane_markings, width, parking-on-road, junction — lane markings and turn
//! arrows should be continuous across the split. This module detects such
//! groups and builds a combined centerline polyline per group. Marking
//! generation then runs on the combined centerline (so dash phase and arrow
//! spacing continue across member boundaries) and the resulting quads are
//! clipped per member road to its own surface and emitted at its own layer.
//!
//! Only extruded roads (no corresponding area) are grouped: area-linked roads
//! derive their centerline from the area polygon, which is computed
//! independently per area.

use super::model::{Area, Objects, Road, RoadGroup};
use crate::geom::{polyline_len, V};
use crate::osm::class::HighwayClass;
use crate::osm::model::tag;
use std::collections::HashMap;

/// Physical-appearance key for grouping. Two connected roads group only when
/// all fields match. `name`, `layer`, `bridge` and other non-physical tags
/// are deliberately excluded. `turn:lanes` is NOT part of the key: ways of
/// one physical road may differ in turn:lanes tagging (e.g. the approach to
/// a bridge has no turn:lanes while the bridge itself does) while the lanes
/// themselves are physically continuous. Turn arrows are generated per-member
/// from each member's own turn:lanes tags.
#[derive(PartialEq, Eq, Hash, Clone, Debug)]
struct GroupKey {
    class: HighwayClass,
    oneway: i8,
    lanes_fwd: u32,
    lanes_bwd: u32,
    surface: Option<String>,
    lane_markings: Option<String>,
    /// Resolved width in meters, quantized to mm to avoid fp noise.
    width_mm: i64,
    junction: bool,
    /// True when parking is mapped ON the road (parking:lane etc.), as
    /// opposed to no parking or parking on a separate area.
    parking_on_road: bool,
}

/// Normalize parking tags to "is there parking ON the road?". Values like
/// `parking:lane=*|parallel|diagonal|perpendicular|marked`, `parking=street|surface|lane`,
/// `half_on_kerb`, `on_kerb`, `street_side` mean parking occupies the
/// roadway. `no`, `separate` mean no parking on the road. Missing tags
/// default to false.
fn parking_on_road(t: &osmpbfreader::Tags) -> bool {
    for key in [
        "parking:both",
        "parking:left",
        "parking:right",
        "parking:lane:both",
        "parking:lane:left",
        "parking:lane:right",
        "parking",
    ] {
        if let Some(
            "lane" | "street" | "surface" | "half_on_kerb" | "on_kerb" | "yes"
            | "parallel" | "diagonal" | "perpendicular" | "marked" | "street_side",
        ) = tag(t, key)
        {
            return true;
        }
    }
    false
}

fn group_key(r: &Road) -> GroupKey {
    GroupKey {
        class: r.class,
        oneway: r.oneway,
        lanes_fwd: r.lanes_fwd,
        lanes_bwd: r.lanes_bwd,
        surface: tag(&r.tags, "surface").map(str::to_string),
        lane_markings: tag(&r.tags, "lane_markings").map(str::to_string),
        width_mm: (r.width * 1000.0).round() as i64,
        junction: r.junction,
        parking_on_road: parking_on_road(&r.tags),
    }
}

/// Orient a road's centerline points along the group's travel direction.
/// Uses `pts` (always set from way geometry) rather than `center` (None for
/// area-linked roads). oneway=1: pts already follow travel direction.
/// oneway=-1: reverse. oneway=0: use pts as-is (forward = pts direction).
fn oriented_pts(r: &Road) -> Vec<V> {
    if r.oneway == -1 {
        r.pts.iter().rev().copied().collect()
    } else {
        r.pts.clone()
    }
}

/// Endpoint node IDs of a road, oriented along travel direction: returns
/// (start_node, end_node) in travel order.
fn travel_endpoints(r: &Road) -> (i64, i64) {
    let first = r.node_ids.first().copied().unwrap_or(0);
    let last = r.node_ids.last().copied().unwrap_or(0);
    if r.oneway == -1 {
        (last, first)
    } else {
        (first, last)
    }
}

/// Detect groups of connected roads with identical physical appearance and
/// build a combined centerline per group. Sets `road.group` and fills
/// `objs.road_groups`. Only roads without corresponding areas (extruded
/// roads) are considered; groups of size 1 are not stored.
pub(crate) fn assign_road_groups(objs: &mut Objects) {
    // All roads with usable geometry participate — both extruded roads and
    // area-linked roads (whose markings render through area:highway polygons
    // via for_area views). The combined centerline is built from `pts`, which
    // is always set from the way geometry.
    let candidates: Vec<usize> = (0..objs.roads.len())
        .filter(|&ri| {
            let r = &objs.roads[ri];
            r.pts.len() >= 2 && r.lanes_fwd + r.lanes_bwd > 0
        })
        .collect();
    if candidates.len() < 2 {
        return;
    }

    // Group candidates by physical-appearance key.
    let mut by_key: HashMap<GroupKey, Vec<usize>> = HashMap::new();
    for &ri in &candidates {
        by_key.entry(group_key(&objs.roads[ri])).or_default().push(ri);
    }

    // For each key group, chain roads connected by shared endpoint nodes.
    for (_, members) in by_key {
        if members.len() < 2 {
            continue;
        }
        // Build endpoint-node -> member indices map for connectivity.
        // Each member appears under its travel-start and travel-end node.
        let mut endpoint_map: HashMap<i64, Vec<usize>> = HashMap::new();
        for (mi, &ri) in members.iter().enumerate() {
            let (start, end) = travel_endpoints(&objs.roads[ri]);
            endpoint_map.entry(start).or_default().push(mi);
            if end != start {
                endpoint_map.entry(end).or_default().push(mi);
            }
        }

        let mut used = vec![false; members.len()];
        for start_mi in 0..members.len() {
            if used[start_mi] {
                continue;
            }
            // Chain forward and backward from the start member.
            let mut chain: Vec<usize> = vec![start_mi];
            used[start_mi] = true;

            // Extend forward: find a member whose travel-start matches the
            // current chain end's travel-end.
            loop {
                let last_ri = members[*chain.last().unwrap()];
                let (_, last_end) = travel_endpoints(&objs.roads[last_ri]);
                let mut found = None;
                for &cand_mi in endpoint_map.get(&last_end).into_iter().flatten() {
                    if used[cand_mi] {
                        continue;
                    }
                    let (cand_start, _) = travel_endpoints(&objs.roads[members[cand_mi]]);
                    if cand_start == last_end {
                        found = Some(cand_mi);
                        break;
                    }
                }
                match found {
                    Some(mi) => {
                        used[mi] = true;
                        chain.push(mi);
                    }
                    None => break,
                }
            }

            // Extend backward: find a member whose travel-end matches the
            // current chain start's travel-start.
            loop {
                let first_ri = members[chain[0]];
                let (first_start, _) = travel_endpoints(&objs.roads[first_ri]);
                let mut found = None;
                for &cand_mi in endpoint_map.get(&first_start).into_iter().flatten() {
                    if used[cand_mi] {
                        continue;
                    }
                    let (_, cand_end) = travel_endpoints(&objs.roads[members[cand_mi]]);
                    if cand_end == first_start {
                        found = Some(cand_mi);
                        break;
                    }
                }
                match found {
                    Some(mi) => {
                        used[mi] = true;
                        chain.insert(0, mi);
                    }
                    None => break,
                }
            }

            if chain.len() < 2 {
                continue;
            }

            // Build the combined centerline and per-member arc-length ranges.
            let mut combined: Vec<V> = Vec::new();
            let mut ranges: Vec<(f64, f64)> = Vec::with_capacity(chain.len());
            let mut arc: f64 = 0.0;
            for (i, &mi) in chain.iter().enumerate() {
                let ri = members[mi];
                let pts = oriented_pts(&objs.roads[ri]);
                let start = arc;
                if i == 0 {
                    combined.extend_from_slice(&pts);
                    arc += polyline_len(&pts);
                } else {
                    // Skip the shared first point (already the last point of
                    // the previous member's contribution).
                    combined.extend_from_slice(&pts[1..]);
                    arc += polyline_len(&pts);
                }
                ranges.push((start, arc));
            }

            let road_indices: Vec<usize> = chain.iter().map(|&mi| members[mi]).collect();

            // Split the group at junction area boundaries: portions of the
            // combined centerline inside a junction area (an area:highway
            // polygon with junction=yes that a member corresponds to) are
            // excluded. The group breaks into separate segments on either
            // side — dash phase and arrow spacing reset at the junction.
            let segments = split_at_junctions(
                &combined,
                &ranges,
                &road_indices,
                &objs.roads,
                &objs.areas,
            );

            for (seg_combined, seg_members, seg_ranges) in segments {
                if seg_members.len() < 2 {
                    // A single-member segment is not a group — leave the road
                    // ungrouped so it renders through the single-road path.
                    continue;
                }
                let group_idx = objs.road_groups.len();
                objs.road_groups.push(RoadGroup {
                    members: seg_members.clone(),
                    combined_center: seg_combined,
                    member_ranges: seg_ranges,
                });
                for ri in seg_members {
                    objs.roads[ri].group = Some(group_idx);
                }
            }
        }
    }
}

/// Split a group's combined centerline at junction area boundaries.
///
/// Collects all junction areas (area:highway polygons with junction=yes) that
/// any member corresponds to, clips the combined centerline against them, and
/// returns the outside segments. Each segment is a tuple of (combined
/// centerline, member road indices, member arc-length ranges) with ranges
/// re-based to the segment start.
///
/// Members that only partially overlap a segment are included with their
/// clipped range. Segments with fewer than 2 members are returned but the
/// caller filters them out (a single road is not a group).
/// One segment of a group after splitting at junction boundaries:
/// (combined centerline, member road indices, member arc-length ranges).
type GroupSegment = (Vec<V>, Vec<usize>, Vec<(f64, f64)>);

fn split_at_junctions(
    combined: &[V],
    ranges: &[(f64, f64)],
    road_indices: &[usize],
    roads: &[Road],
    areas: &[Area],
) -> Vec<GroupSegment> {
    use crate::geom::{clip_polyline_to_poly, cumulative_arclengths, polyline_len, sample_range};

    // Collect junction area polygons from all members' corresponding AND
    // linked areas. A road bounded by junctions may only be *linked* to the
    // junction area (shared boundary node) without *corresponding* to it
    // (different class). The clip against the combined centerline below
    // filters out junctions that don't actually overlap the road geometry.
    let mut junction_area_ids: Vec<usize> = Vec::new();
    for &ri in road_indices {
        for &ai in roads[ri].corr_areas.iter().chain(roads[ri].linked_areas.iter()) {
            if let Some(a) = areas.get(ai) {
                if a.junction && !junction_area_ids.contains(&ai) {
                    junction_area_ids.push(ai);
                }
            }
        }
    }
    let junction_polys: Vec<(&Vec<V>, &Vec<Vec<V>>)> = junction_area_ids
        .iter()
        .map(|&ai| (&areas[ai].outer, &areas[ai].holes))
        .collect();
    if junction_polys.is_empty() {
        // No junctions — return the group as a single segment.
        return vec![(combined.to_vec(), road_indices.to_vec(), ranges.to_vec())];
    }

    let total_len = polyline_len(combined);
    if total_len < 1e-9 {
        return vec![];
    }
    let arclengths = cumulative_arclengths(combined);

    // Find arc-length ranges of the combined centerline inside any junction.
    let mut inside_ranges: Vec<(f64, f64)> = Vec::new();
    for (outer, holes) in &junction_polys {
        let parts = clip_polyline_to_poly(combined, outer, holes);
        for part in &parts {
            if part.len() < 2 {
                continue;
            }
            // Map the inside part back to arc-length ranges on the combined
            // centerline by projecting its endpoints. The endpoints lie
            // exactly on the centerline (they are either original vertices
            // or Clipper2 intersection points on a centerline segment), so
            // the nearest-point projection finds the correct segment with
            // distance ~0. Known limitation: on a centerline that
            // self-intersects within floating-point epsilon (a data error,
            // not a mere hairpin), the projection could snap to the wrong
            // segment. Tracking arc-length through the clip operation would
            // eliminate this but requires changes to the clip pipeline.
            let start_s = crate::geom::arclen_pos(combined, &arclengths, part[0]);
            let end_s = crate::geom::arclen_pos(combined, &arclengths, part[part.len() - 1]);
            let (lo, hi) = if start_s <= end_s { (start_s, end_s) } else { (end_s, start_s) };
            if hi - lo > 0.01 {
                inside_ranges.push((lo, hi));
            }
        }
    }
    if inside_ranges.is_empty() {
        return vec![(combined.to_vec(), road_indices.to_vec(), ranges.to_vec())];
    }

    // Merge overlapping inside ranges.
    inside_ranges.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut merged: Vec<(f64, f64)> = Vec::new();
    for &(lo, hi) in &inside_ranges {
        if let Some(last) = merged.last_mut() {
            if lo <= last.1 + 0.01 {
                last.1 = last.1.max(hi);
                continue;
            }
        }
        merged.push((lo, hi));
    }

    // Build outside segments: the complement of the merged inside ranges.
    let mut segments: Vec<(f64, f64)> = Vec::new();
    let mut cursor = 0.0f64;
    for &(lo, hi) in &merged {
        if lo > cursor + 0.01 {
            segments.push((cursor, lo));
        }
        cursor = hi;
    }
    if cursor < total_len - 0.01 {
        segments.push((cursor, total_len));
    }

    // For each outside segment, extract the sub-centerline and determine
    // which members contribute (those whose range overlaps the segment).
    let mut result = Vec::new();
    for &(seg_start, seg_end) in &segments {
        let seg_len = seg_end - seg_start;
        if seg_len < 0.01 {
            continue;
        }
        let sub = sample_range(combined, &arclengths, seg_start, seg_end);
        if sub.len() < 2 {
            continue;
        }

        let mut seg_members: Vec<usize> = Vec::new();
        let mut seg_ranges: Vec<(f64, f64)> = Vec::new();
        for (i, &ri) in road_indices.iter().enumerate() {
            let (m_start, m_end) = ranges[i];
            // Check overlap between member range and segment range.
            let overlap_start = m_start.max(seg_start);
            let overlap_end = m_end.min(seg_end);
            if overlap_end > overlap_start + 0.01 {
                seg_members.push(ri);
                // Re-base the member's range to the segment start.
                seg_ranges.push((overlap_start - seg_start, overlap_end - seg_start));
            }
        }
        if !seg_members.is_empty() {
            result.push((sub, seg_members, seg_ranges));
        }
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::osm::class::HighwayClass;
    use crate::testutil::tags;

    fn make_test_road(id: i64, nodes: Vec<i64>, pts: Vec<V>, extra_tags: &[(&str, &str)]) -> Road {
        let mut t = tags(&[
            ("highway", "secondary"),
            ("oneway", "yes"),
            ("lanes", "4"),
            ("surface", "asphalt"),
            ("turn:lanes", "none|through|through|none"),
        ]);
        for (k, v) in extra_tags {
            t.insert(k.to_string().into(), v.to_string().into());
        }
        let oneway = crate::process::tags::parse_oneway(&t, HighwayClass::Secondary);
        let (lf, lb) = crate::process::tags::resolve_lanes(&t, HighwayClass::Secondary, crate::defaults::Country::De);
        let (lf, lb) = crate::process::tags::fold_oneway(oneway, lf, lb);
        let width = crate::process::tags::resolve_width(&t, HighwayClass::Secondary, crate::defaults::Country::De);
        Road {
            id,
            pts: pts.clone(),
            node_ids: nodes,
            tags: t,
            class: HighwayClass::Secondary,
            surface: None,
            surface_holes: Vec::new(),
            surface_bbox: None,
            center: Some(pts.clone()),
            area_idx: None,
            junction: false,
            layer: 0.0,
            oneway,
            lanes_fwd: lf,
            lanes_bwd: lb,
            width,
            bbox: crate::geom::ring_bbox(&pts),
            corr_areas: Vec::new(),
            linked_areas: Vec::new(),
            overlays: Vec::new(),
            group: None,
        }
    }

    #[test]
    fn bridge_and_approach_group_together() {
        // Two connected oneway secondary ways with identical physical
        // appearance but different name/layer/bridge tags must group.
        let mut road_a = make_test_road(
            1196780749,
            vec![11104724166, 26907964],
            vec![V::new(0.0, 0.0), V::new(10.0, 0.0)],
            &[("name", "Saarstraße"), ("parking:both", "no")],
        );
        road_a.layer = 0.0;

        let mut road_b = make_test_road(
            32845669,
            vec![26907964, 4540437646],
            vec![V::new(10.0, 0.0), V::new(25.0, 0.0)],
            &[
                ("name", "Friedenauer Brücke"),
                ("bridge", "yes"),
                ("layer", "1"),
                ("parking:left", "separate"),
                ("parking:right", "no"),
            ],
        );
        road_b.layer = 1.0;

        let mut objs = Objects::default();
        objs.roads.push(road_a);
        objs.roads.push(road_b);

        assign_road_groups(&mut objs);

        assert_eq!(objs.road_groups.len(), 1, "expected one group");
        let g = &objs.road_groups[0];
        assert_eq!(g.members.len(), 2, "expected two members");
        assert!(objs.roads[0].group.is_some(), "road A should be grouped");
        assert!(objs.roads[1].group.is_some(), "road B should be grouped");
        assert_eq!(objs.roads[0].group, objs.roads[1].group, "same group");

        // Combined centerline should span both roads: 0..25
        assert_eq!(g.combined_center.len(), 3, "combined: 3 points (shared node deduped)");
        assert!((g.combined_center[0].x - 0.0).abs() < 1e-9);
        assert!((g.combined_center[2].x - 25.0).abs() < 1e-9);

        // Member ranges: A = [0, 10], B = [10, 25]
        assert!((g.member_ranges[0].0 - 0.0).abs() < 1e-9);
        assert!((g.member_ranges[0].1 - 10.0).abs() < 1e-9);
        assert!((g.member_ranges[1].0 - 10.0).abs() < 1e-9);
        assert!((g.member_ranges[1].1 - 25.0).abs() < 1e-9);
    }

    #[test]
    fn different_lanes_do_not_group() {
        let road_a = make_test_road(
            1,
            vec![1, 2],
            vec![V::new(0.0, 0.0), V::new(10.0, 0.0)],
            &[],
        );
        // Same connectivity but lanes=2 instead of 4
        let mut road_b = make_test_road(
            2,
            vec![2, 3],
            vec![V::new(10.0, 0.0), V::new(20.0, 0.0)],
            &[("lanes", "2")],
        );
        road_b.lanes_fwd = 2;
        road_b.lanes_bwd = 0;

        let mut objs = Objects::default();
        objs.roads.push(road_a);
        objs.roads.push(road_b);

        assign_road_groups(&mut objs);

        assert_eq!(objs.road_groups.len(), 0, "different lanes must not group");
        assert!(objs.roads[0].group.is_none());
        assert!(objs.roads[1].group.is_none());
    }

    #[test]
    fn different_surface_do_not_group() {
        let road_a = make_test_road(1, vec![1, 2], vec![V::new(0.0, 0.0), V::new(10.0, 0.0)], &[]);
        let road_b = make_test_road(
            2,
            vec![2, 3],
            vec![V::new(10.0, 0.0), V::new(20.0, 0.0)],
            &[("surface", "sett")],
        );

        let mut objs = Objects::default();
        objs.roads.push(road_a);
        objs.roads.push(road_b);

        assign_road_groups(&mut objs);

        assert_eq!(objs.road_groups.len(), 0, "different surface must not group");
    }

    #[test]
    fn different_turn_lanes_still_group() {
        // turn:lanes is NOT part of the grouping key: ways of one physical
        // road may differ in turn:lanes tagging (e.g. approach has none,
        // bridge has some) while lanes are physically continuous. Arrows are
        // generated per-member from each member's own tags.
        let road_a = make_test_road(1, vec![1, 2], vec![V::new(0.0, 0.0), V::new(10.0, 0.0)], &[]);
        let road_b = make_test_road(
            2,
            vec![2, 3],
            vec![V::new(10.0, 0.0), V::new(20.0, 0.0)],
            &[("turn:lanes", "left|through|through|right")],
        );

        let mut objs = Objects::default();
        objs.roads.push(road_a);
        objs.roads.push(road_b);

        assign_road_groups(&mut objs);

        assert_eq!(objs.road_groups.len(), 1, "different turn:lanes should still group");
        assert!(objs.roads[0].group.is_some());
        assert!(objs.roads[1].group.is_some());
    }

    #[test]
    fn unconnected_ways_do_not_group() {
        // Same physical appearance but not sharing endpoint nodes.
        let road_a = make_test_road(1, vec![1, 2], vec![V::new(0.0, 0.0), V::new(10.0, 0.0)], &[]);
        let road_b = make_test_road(2, vec![3, 4], vec![V::new(50.0, 0.0), V::new(60.0, 0.0)], &[]);

        let mut objs = Objects::default();
        objs.roads.push(road_a);
        objs.roads.push(road_b);

        assign_road_groups(&mut objs);

        assert_eq!(objs.road_groups.len(), 0, "unconnected ways must not group");
    }

    #[test]
    fn three_way_chain_groups() {
        // A -> B -> C chained by shared endpoints.
        let road_a = make_test_road(1, vec![1, 2], vec![V::new(0.0, 0.0), V::new(10.0, 0.0)], &[]);
        let road_b = make_test_road(2, vec![2, 3], vec![V::new(10.0, 0.0), V::new(20.0, 0.0)], &[]);
        let road_c = make_test_road(3, vec![3, 4], vec![V::new(20.0, 0.0), V::new(30.0, 0.0)], &[]);

        let mut objs = Objects::default();
        objs.roads.push(road_a);
        objs.roads.push(road_b);
        objs.roads.push(road_c);

        assign_road_groups(&mut objs);

        assert_eq!(objs.road_groups.len(), 1, "expected one group of three");
        let g = &objs.road_groups[0];
        assert_eq!(g.members.len(), 3);
        assert_eq!(g.combined_center.len(), 4, "4 points: 3 segments, shared nodes deduped");
        assert!((g.member_ranges[2].1 - 30.0).abs() < 1e-9);
    }

    #[test]
    fn area_linked_roads_are_grouped() {
        // Area-linked roads (corr_areas non-empty) participate in grouping:
        // their markings render through for_area views, and the combined
        // centerline ensures dash/arrow continuity across area boundaries.
        let mut road_a = make_test_road(1, vec![1, 2], vec![V::new(0.0, 0.0), V::new(10.0, 0.0)], &[]);
        road_a.corr_areas = vec![0]; // area-linked
        let mut road_b = make_test_road(2, vec![2, 3], vec![V::new(10.0, 0.0), V::new(20.0, 0.0)], &[]);
        road_b.corr_areas = vec![1]; // area-linked

        let mut objs = Objects::default();
        objs.roads.push(road_a);
        objs.roads.push(road_b);
        // Mock non-junction areas so corr_areas references are valid.
        for _ in 0..2 {
            objs.areas.push(Area::new(
                vec![V::new(0.0, 0.0), V::new(20.0, 0.0), V::new(20.0, 10.0), V::new(0.0, 10.0)],
                Vec::new(),
                HighwayClass::Secondary,
                tags(&[("area:highway", "secondary")]),
                vec![],
            ));
        }

        assign_road_groups(&mut objs);

        assert_eq!(objs.road_groups.len(), 1, "area-linked roads should group");
        assert!(objs.roads[0].group.is_some());
        assert!(objs.roads[1].group.is_some());
    }

    #[test]
    fn no_turn_lanes_groups_with_turn_lanes() {
        // The approach way (no turn:lanes tag) must group with the bridge way
        // (has turn:lanes) — same physical road, arrows generated per-member.
        // This is the way/288689072 → way/1196780749 → way/32845669 case.
        let mut road_a = make_test_road(
            288689072,
            vec![1, 2],
            vec![V::new(0.0, 0.0), V::new(10.0, 0.0)],
            &[("name", "Saarstraße"), ("parking:both", "no")],
        );
        // Remove turn:lanes — this way has none.
        road_a.tags.remove("turn:lanes");

        let road_b = make_test_road(
            1196780749,
            vec![2, 3],
            vec![V::new(10.0, 0.0), V::new(20.0, 0.0)],
            &[("name", "Saarstraße"), ("parking:both", "no")],
        );

        let mut objs = Objects::default();
        objs.roads.push(road_a);
        objs.roads.push(road_b);

        assign_road_groups(&mut objs);

        assert_eq!(objs.road_groups.len(), 1, "no-turn:lanes way should group with turn:lanes way");
        assert!(objs.roads[0].group.is_some());
        assert!(objs.roads[1].group.is_some());
    }

    #[test]
    fn junction_area_splits_group() {
        // A group whose combined centerline passes through a junction area
        // must split into separate segments on either side of the junction.
        // road_a (0-10) and road_b (10-20) chain at node 2. A junction area
        // covers x=8..12, so the combined centerline is split at x=8 and x=12.
        let road_a = make_test_road(1, vec![1, 2], vec![V::new(0.0, 0.0), V::new(10.0, 0.0)], &[]);
        let mut road_b = make_test_road(2, vec![2, 3], vec![V::new(10.0, 0.0), V::new(20.0, 0.0)], &[]);
        road_b.corr_areas = vec![0]; // corresponds to the junction area

        let mut objs = Objects::default();
        objs.roads.push(road_a);
        objs.roads.push(road_b);
        // Junction area covering x=8..12, y=-5..5 (the centerline at y=0 passes through).
        let mut junction = Area::new(
            vec![
                V::new(8.0, -5.0),
                V::new(12.0, -5.0),
                V::new(12.0, 5.0),
                V::new(8.0, 5.0),
            ],
            Vec::new(),
            HighwayClass::Secondary,
            tags(&[("area:highway", "secondary"), ("junction", "yes")]),
            vec![],
        );
        junction.junction = true;
        objs.areas.push(junction);

        assign_road_groups(&mut objs);

        // The group should split into two segments: [0,8] and [12,20].
        // Segment [0,8] has only road_a (1 member) — not a group.
        // Segment [12,20] has only road_b (1 member) — not a group.
        // So no groups should remain.
        assert_eq!(objs.road_groups.len(), 0,
            "junction split should leave only single-member segments, got {} groups",
            objs.road_groups.len());
        assert!(objs.roads[0].group.is_none(), "road_a should be ungrouped after split");
        assert!(objs.roads[1].group.is_none(), "road_b should be ungrouped after split");
    }

    #[test]
    fn junction_area_splits_group_into_two_groups() {
        // Three roads chained: a(0-10), b(10-20), c(20-30). Junction covers
        // x=15..25 (inside b and c). After split:
        // - Segment [0,15]: members a, b (2 members) → group
        // - Segment [25,30]: member c only (1 member) → not a group
        let road_a = make_test_road(1, vec![1, 2], vec![V::new(0.0, 0.0), V::new(10.0, 0.0)], &[]);
        let mut road_b = make_test_road(2, vec![2, 3], vec![V::new(10.0, 0.0), V::new(20.0, 0.0)], &[]);
        road_b.corr_areas = vec![0];
        let road_c = make_test_road(3, vec![3, 4], vec![V::new(20.0, 0.0), V::new(30.0, 0.0)], &[]);

        let mut objs = Objects::default();
        objs.roads.push(road_a);
        objs.roads.push(road_b);
        objs.roads.push(road_c);
        let mut junction = Area::new(
            vec![
                V::new(15.0, -5.0),
                V::new(25.0, -5.0),
                V::new(25.0, 5.0),
                V::new(15.0, 5.0),
            ],
            Vec::new(),
            HighwayClass::Secondary,
            tags(&[("area:highway", "secondary"), ("junction", "yes")]),
            vec![],
        );
        junction.junction = true;
        objs.areas.push(junction);

        assign_road_groups(&mut objs);

        // One group should remain: segment [0,15] with members a and b.
        assert_eq!(objs.road_groups.len(), 1,
            "expected one group from the non-junction segment, got {}",
            objs.road_groups.len());
        let g = &objs.road_groups[0];
        assert_eq!(g.members.len(), 2, "segment should have 2 members");
        assert!(objs.roads[0].group.is_some(), "road_a should be grouped");
        assert!(objs.roads[1].group.is_some(), "road_b should be grouped");
        assert!(objs.roads[2].group.is_none(), "road_c should be ungrouped (single-member segment)");
    }

    #[test]
    fn parking_on_road_prevents_grouping() {
        let road_a = make_test_road(1, vec![1, 2], vec![V::new(0.0, 0.0), V::new(10.0, 0.0)], &[]);
        let road_b = make_test_road(
            2,
            vec![2, 3],
            vec![V::new(10.0, 0.0), V::new(20.0, 0.0)],
            &[("parking:lane:both", "parallel")],
        );

        let mut objs = Objects::default();
        objs.roads.push(road_a);
        objs.roads.push(road_b);

        assign_road_groups(&mut objs);

        assert_eq!(objs.road_groups.len(), 0, "parking on road must prevent grouping");
    }

    #[test]
    fn junction_bounding_via_linked_areas_splits_group() {
        // Regression: way/344256556 is bounded by junctions it is LINKED to
        // (shared boundary node, different class) but does not CORRESPOND to.
        // split_at_junctions must check linked_areas, not just corr_areas.
        //
        // Three roads chained: a(0-10), b(10-20), c(20-30). Road b is linked
        // to a junction area covering x=15..25 (overlapping b and c). The
        // junction is in b's linked_areas but NOT in its corr_areas.
        let road_a = make_test_road(1, vec![1, 2], vec![V::new(0.0, 0.0), V::new(10.0, 0.0)], &[]);
        let mut road_b = make_test_road(2, vec![2, 3], vec![V::new(10.0, 0.0), V::new(20.0, 0.0)], &[]);
        road_b.linked_areas = vec![0]; // linked to junction, not corresponding
        let road_c = make_test_road(3, vec![3, 4], vec![V::new(20.0, 0.0), V::new(30.0, 0.0)], &[]);

        let mut objs = Objects::default();
        objs.roads.push(road_a);
        objs.roads.push(road_b);
        objs.roads.push(road_c);
        let mut junction = Area::new(
            vec![
                V::new(15.0, -5.0),
                V::new(25.0, -5.0),
                V::new(25.0, 5.0),
                V::new(15.0, 5.0),
            ],
            Vec::new(),
            HighwayClass::Residential, // different class — linked but not corresponding
            tags(&[("area:highway", "residential"), ("junction", "yes")]),
            vec![],
        );
        junction.junction = true;
        objs.areas.push(junction);

        assign_road_groups(&mut objs);

        // After split: segment [0,15] has members a+b (group), segment
        // [25,30] has only c (not a group). Road c must be ungrouped.
        assert_eq!(objs.road_groups.len(), 1,
            "expected one group from segment [0,15], got {}", objs.road_groups.len());
        let g = &objs.road_groups[0];
        assert_eq!(g.members.len(), 2, "segment [0,15] should have 2 members");
        assert!(objs.roads[0].group.is_some(), "road_a should be grouped");
        assert!(objs.roads[1].group.is_some(), "road_b should be grouped");
        assert!(objs.roads[2].group.is_none(),
            "road_c should be ungrouped — bounded by junction via linked_areas");
    }

    #[test]
    fn group_key_excludes_name_layer_bridge() {
        // Regression: the bridge case — ways differing only in name, layer,
        // and bridge tag must have identical group keys.
        let road_a = make_test_road(
            1196780749,
            vec![1, 2],
            vec![V::new(0.0, 0.0), V::new(10.0, 0.0)],
            &[("name", "Saarstraße"), ("parking:both", "no")],
        );
        let mut road_b = make_test_road(
            32845669,
            vec![2, 3],
            vec![V::new(10.0, 0.0), V::new(20.0, 0.0)],
            &[
                ("name", "Friedenauer Brücke"),
                ("bridge", "yes"),
                ("layer", "1"),
                ("parking:left", "separate"),
                ("parking:right", "no"),
            ],
        );
        road_b.layer = 1.0;

        assert_eq!(group_key(&road_a), group_key(&road_b),
            "name/layer/bridge differences must not affect the group key");
    }

    #[test]
    fn oneway_reverse_direction_chains_correctly() {
        // oneway=-1 roads: travel direction is opposite to pts order.
        // road_a: nodes=[1,2], pts=[(10,0),(20,0)], oneway=-1 → travel 2→1 (x=20→x=10).
        // road_b: nodes=[0,1], pts=[(0,0),(10,0)], oneway=-1 → travel 1→0 (x=10→x=0).
        // road_a's travel-end (node 1) = road_b's travel-start (node 1).
        // Full travel path: x=20 → x=10 → x=0. Combined centerline oriented
        // along travel must start at x=20 and end at x=0.
        let mut road_a = make_test_road(1, vec![1, 2], vec![V::new(10.0, 0.0), V::new(20.0, 0.0)], &[("oneway", "-1")]);
        road_a.oneway = -1;
        let mut road_b = make_test_road(2, vec![0, 1], vec![V::new(0.0, 0.0), V::new(10.0, 0.0)], &[("oneway", "-1")]);
        road_b.oneway = -1;

        let mut objs = Objects::default();
        objs.roads.push(road_a);
        objs.roads.push(road_b);

        assign_road_groups(&mut objs);

        assert_eq!(objs.road_groups.len(), 1, "oneway=-1 roads should chain");
        let g = &objs.road_groups[0];
        assert_eq!(g.members.len(), 2);
        // Combined centerline oriented along travel: starts at x=20 (travel
        // origin), ends at x=0 (travel destination).
        assert!((g.combined_center[0].x - 20.0).abs() < 1e-9,
            "combined should start at travel origin (x=20), got {}", g.combined_center[0].x);
        let last_x = g.combined_center[g.combined_center.len() - 1].x;
        assert!((last_x - 0.0).abs() < 1e-9,
            "combined should end at travel destination (x=0), got {}", last_x);
    }

    #[test]
    fn lanes_change_breaks_group_saarstrasse_case() {
        // Real-world regression: way/1102705121 (lanes=3) and way/344256557
        // (lanes=3, bridge) form a group. way/4693389 (lanes=2) connects to
        // way/1102705121 at a shared node but must NOT join the group —
        // the lane count change breaks it.
        //
        // Chain: 344256557 -> 1102705121 -> 4693389
        //   344256557: nodes [A, B], lanes=3, bridge=yes, layer=1
        //   1102705121: nodes [B, C], lanes=3
        //   4693389:   nodes [C, D], lanes=2
        let road_bridge = make_test_road(
            344256557,
            vec![1, 2],
            vec![V::new(0.0, 0.0), V::new(10.0, 0.0)],
            &[
                ("lanes", "3"),
                ("name", "Friedenauer Brücke"),
                ("bridge", "yes"),
                ("layer", "1"),
                ("parking:left", "separate"),
                ("parking:right", "no"),
            ],
        );
        let road_mid = make_test_road(
            1102705121,
            vec![2, 3],
            vec![V::new(10.0, 0.0), V::new(20.0, 0.0)],
            &[
                ("lanes", "3"),
                ("name", "Saarstraße"),
                ("parking:both", "no"),
            ],
        );
        let road_lanes2 = make_test_road(
            4693389,
            vec![3, 4],
            vec![V::new(20.0, 0.0), V::new(30.0, 0.0)],
            &[
                ("lanes", "2"),
                ("name", "Saarstraße"),
                ("parking:left", "no"),
                ("parking:right", "street_side"),
            ],
        );

        let mut objs = Objects::default();
        objs.roads.push(road_bridge);
        objs.roads.push(road_mid);
        objs.roads.push(road_lanes2);

        assign_road_groups(&mut objs);

        // way/344256557 and way/1102705121 must form a group (both lanes=3).
        assert!(objs.roads[0].group.is_some(), "way/344256557 should be grouped");
        assert!(objs.roads[1].group.is_some(), "way/1102705121 should be grouped");
        assert_eq!(objs.roads[0].group, objs.roads[1].group,
            "way/344256557 and way/1102705121 must be in the same group");

        // way/4693389 must NOT be in that group (lanes=2 != lanes=3).
        assert!(objs.roads[2].group.is_none(),
            "way/4693389 (lanes=2) must NOT be grouped with lanes=3 ways");

        // Verify the group has exactly 2 members.
        let gi = objs.roads[0].group.unwrap();
        assert_eq!(objs.road_groups[gi].members.len(), 2,
            "group should have exactly 2 members (344256557, 1102705121)");
    }

    #[test]
    fn parking_street_side_counts_as_on_road() {
        // parking:right=street_side means on-street parking on the roadway.
        // It must prevent grouping, same as parking:lane:*:parallel.
        assert!(parking_on_road(&tags(&[("parking:right", "street_side")])));
        assert!(parking_on_road(&tags(&[("parking:left", "street_side")])));
        assert!(parking_on_road(&tags(&[("parking:both", "street_side")])));
        // Other on-road values
        assert!(parking_on_road(&tags(&[("parking:lane:right", "parallel")])));
        assert!(parking_on_road(&tags(&[("parking:right", "half_on_kerb")])));
        assert!(parking_on_road(&tags(&[("parking:right", "on_kerb")])));
        // Off-road / no-parking values
        assert!(!parking_on_road(&tags(&[("parking:right", "no")])));
        assert!(!parking_on_road(&tags(&[("parking:right", "separate")])));
        assert!(!parking_on_road(&tags(&[("parking:right", "prohibited")])));
        assert!(!parking_on_road(&tags(&[])));
    }

    #[test]
    fn street_side_parking_prevents_grouping() {
        // Two otherwise-identical roads where one has street_side parking
        // must NOT group — the physical appearance differs (parking occupies
        // the roadway on one but not the other).
        let road_a = make_test_road(1, vec![1, 2], vec![V::new(0.0, 0.0), V::new(10.0, 0.0)], &[]);
        let road_b = make_test_road(
            2, vec![2, 3], vec![V::new(10.0, 0.0), V::new(20.0, 0.0)],
            &[("parking:right", "street_side")],
        );

        let mut objs = Objects::default();
        objs.roads.push(road_a);
        objs.roads.push(road_b);

        assign_road_groups(&mut objs);

        assert_eq!(objs.road_groups.len(), 0,
            "street_side parking must prevent grouping");
        assert!(objs.roads[0].group.is_none());
        assert!(objs.roads[1].group.is_none());
    }
}
