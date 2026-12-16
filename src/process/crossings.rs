//! Crossing markings: zebra stripes or dashed edge lines along a
//! `footway|cycleway|path=crossing` way, kerb to kerb on the road surface.

use super::{quad_clear_of_patches, z_off_of, Area, Crossing, CrossingMarking, Ctx, ProcessedTile, RoadSurface, Shape};
use crate::geom::*;
use crate::layers::{self, Layer};
use crate::osm::model::tag;

/// Vertices of a clipped part further than this from the original line are
/// clip-boundary artifacts, not line points (0.1 mm, the clip inflation).
const PROJ_EPS: f64 = 1e-4;

/// Does the quad properly overlap one of the obstacle strips (strips of
/// connected higher-rank crossings — e.g. a footway crossing connected to a
/// cycleway crossing: the cycleway markings must not show on the footway
/// crossing)?
fn quad_on_obstacle(q: &[V; 4], obstacles: &[&[V]]) -> bool {
    obstacles.iter().any(|o| {
        super::clip::quad_overlaps_ring(q, o, ring_bbox(o))
    })
}

/// A marking quad already emitted for this crossing, as its interval along
/// the crossing center line on one side of it. Overlapping vehicle surfaces
/// (e.g. a junction deck over an extruded road surface) both contain the same
/// edge line — it must still render only once, or the phase-offset dashes of
/// the two copies merge into a solid-looking line.
struct EmittedQuad {
    /// +cw/2, -cw/2 (edge lines) or 0.0 (zebra bars)
    side: f64,
    s0: f64,
    s1: f64,
}

/// Interval [min, max] of the arc-length positions of the quad's corners
/// along the crossing line.
fn quad_interval(pts: &[V], arclengths: &[f64], q: &[V; 4]) -> (f64, f64) {
    let mut s0 = f64::MAX;
    let mut s1 = f64::NEG_INFINITY;
    for v in q {
        let s = arclen_pos(pts, arclengths, *v);
        s0 = s0.min(s);
        s1 = s1.max(s);
    }
    (s0, s1)
}

/// Is this quad a duplicate of an already-emitted one (same side of the
/// crossing, overlapping interval along the line)?
fn is_dup(emitted: &[EmittedQuad], pts: &[V], arclengths: &[f64], q: &[V; 4], side: f64) -> bool {
    let (s0, s1) = quad_interval(pts, arclengths, q);
    emitted
        .iter()
        .any(|e| e.side == side && e.s0 < s1 - 1e-6 && e.s1 > s0 + 1e-6)
}

/// Distance from `p` to the border (edges) of a road surface ring (+ holes).
/// Uses wrap-aware edge iteration so the closing edge (last->first) of
/// unclosed rings is included — `windows(2)` alone would miss it.
/// Iterates edges directly without collecting into an intermediate Vec.
fn dist_to_border(p: V, rs: &RoadSurface) -> f64 {
    let edge_dist = |ring: &[V]| -> f64 {
        let n = ring.len();
        (0..n)
            .map(|i| point_seg_dist(p, ring[i], ring[(i + 1) % n]))
            .fold(f64::INFINITY, f64::min)
    };
    let outer_dist = edge_dist(&rs.ring);
    rs.holes
        .iter()
        .fold(outer_dist, |acc, h| acc.min(edge_dist(h)))
}

/// An end node of the crossing way "has contact to the road geometry border"
/// when it lies on (within a small epsilon of) the outline of a vehicle road
/// surface.
const BORDER_CONTACT_EPS: f64 = 0.3;

/// Does this point have contact to the road geometry border (within
/// `BORDER_CONTACT_EPS` of a vehicle road surface's outline)?
fn touches_road_border(p: V, road_surfaces: &[RoadSurface]) -> bool {
    road_surfaces.iter().any(|rs| {
        if !rs.is_vehicle() {
            return false;
        }
        // cheap bbox prefilter: the point must be near the surface
        if let Some((mn, mx)) = rs.bbox {
            if p.x < mn.x - BORDER_CONTACT_EPS
                || p.x > mx.x + BORDER_CONTACT_EPS
                || p.y < mn.y - BORDER_CONTACT_EPS
                || p.y > mx.y + BORDER_CONTACT_EPS
            {
                return false;
            }
        }
        dist_to_border(p, rs) <= BORDER_CONTACT_EPS
    })
}

/// Extend both ends of a clipped polyline out to the road boundary (kerb to
/// kerb), following the end tangents. An extension that would leave the road
/// geometry (the segment to the border hit runs outside the ring, e.g. a
/// chord across a corner when the end node is already on the border) is
/// skipped — the marking stops at the first border intersection.
///
/// The segment-inside test samples multiple points along the segment (not
/// just the midpoint) and checks against outer + holes, so a concave ring or
/// a hole cannot be exited and re-entered undetected.
fn extend_kerb_to_kerb(part: &[V], ring: &[V], holes: &[Vec<V>]) -> Vec<V> {
    let mut p = part.to_vec();
    if p.len() < 2 {
        return p;
    }
    // does the segment a -> b stay inside the ring (+ holes)? Sample at
    // quarter points — a single midpoint test misses concave exits.
    let stays_inside = |a: V, b: V| {
        [0.25, 0.5, 0.75].iter().all(|&t| {
            point_in_poly(a.lerp(&b, t), ring, holes)
        })
    };
    // extend the start backwards. The origin sits 0.5 m before the part, so
    // any boundary hit lies strictly behind the start (the kerb is at least
    // 0.5 m back) — extend whenever the ray finds one. (Unlike the end side
    // below, a short hit cannot mean "boundary before the extension origin":
    // the ray points away from the part.)
    let t0 = tangent_at(&p, 0);
    let q0 = p[0] - t0.scale(0.5);
    if let Some(d) = ray_ring(q0, t0.scale(-1.0), ring) {
        let e = q0 + t0.scale(-d);
        if d > 0.0 && stays_inside(p[0], e) {
            p.insert(0, e);
        }
    }
    // extend the end forwards (skip a hit right at the current end: the
    // extension point would duplicate it and zero the end tangent)
    if let Some(&last) = p.last() {
        let t1 = tangent_at(&p, p.len() - 1);
        let q1 = last - t1.scale(0.5);
        if let Some(d) = ray_ring(q1, t1, ring) {
            let e = q1 + t1.scale(d);
            if d > 0.5 && (e - last).norm() > 0.01 && stays_inside(last, e) {
                p.push(e);
            }
        }
    }
    p
}

pub(crate) fn process_crossing(
    ctx: &Ctx,
    road_surfaces: &[RoadSurface],
    areas: &[Area],
    crossing: &Crossing,
    obstacles: &[&[V]],
    out: &mut ProcessedTile,
) {
    let pts = &crossing.pts;
    let t = &crossing.tags;
    // rendered as crossing markings only when mapped (`crossing:markings`, or
    // `crossing=zebra|marked`); None = not rendered at all.
    let Some(marking) = crossing.marking_type() else {
        return;
    };
    let is_zebra = marking == CrossingMarking::Zebra;
    // crossing strip width (edge-line offset / zebra bar length) — single
    // source of truth via tags::crossing_width
    let cw = super::tags::crossing_width(t);
    // the crossing strip reaches this far sideways from the center line;
    // the clip below and the bbox prefilter both use the same inflation
    let inflate = cw / 2.0 + 0.25;
    let arclengths = cumulative_arclengths(pts);
    // kerb-to-kerb extension only when BOTH end nodes of the crossing way
    // have contact to the road geometry border (lie on a vehicle road
    // surface's outline) — otherwise the markings stop where the surface
    // ends instead of being pushed out to the kerb
    let kerb_to_kerb = [pts.first(), pts.last()]
        .into_iter()
        .flatten()
        .all(|&e| touches_road_border(e, road_surfaces));
    // marking intervals already emitted for this crossing (across all surfaces)
    let mut emitted: Vec<EmittedQuad> = Vec::new();
    // the line bbox must be inflated by the crossing half-width: the
    // center line may run just outside a surface's bbox while its edge
    // line (offset by the half-width) is inside that surface
    let lb = ring_bbox(pts).map(|(mn, mx)| {
        (
            V::new(mn.x - inflate, mn.y - inflate),
            V::new(mx.x + inflate, mx.y + inflate),
        )
    });
    // Area surfaces first: where an extruded road surface and a junction
    // deck overlap, the deck is on the ground, so its (longer, kerb-to-kerb)
    // markings win and the extruded surface's duplicates are dropped.
    let mut order: Vec<usize> = (0..road_surfaces.len()).collect();
    order.sort_by_key(|&i| road_surfaces[i].area_idx.is_none());
    for ri in order {
        let rs = &road_surfaces[ri];
        // crossing markings belong on the crossed *vehicle* road surface
        // only — not on footway/cycleway/pedestrian patches (a crossing way
        // also overlaps the sidewalk it starts from). They also belong only
        // on surfaces at the crossing's own layer: a layer-0 crossing must
        // not paint zebra bars onto a layer-1 bridge deck (or vice versa).
        if !rs.is_vehicle() || rs.layer != super::tags::layer_of(t) {
            continue;
        }
        let ring = &rs.ring;
        let holes = &rs.holes;
        let bbox = rs.bbox;
        let overlaps = match (bbox, lb) {
            (Some(area_bbox), Some(line_bbox)) => bboxes_overlap(area_bbox, line_bbox),
            _ => false,
        };
        if !overlaps {
            continue;
        }
        // Clip the crossing line to the road surface, inflated by the
        // crossing half-width: the center line may run exactly along the
        // shared boundary of two vehicle areas, and with only the boundary
        // epsilon it would clip to a part in one of them only — the edge
        // line on the other side of the crossing strip would never be
        // generated for the surface that contains it. The markings themselves
        // are clipped to the true rings below, so they cannot spill outside.
        // Clip-boundary artifacts are dropped by the projection onto the line.
        let parts = clip_polyline_to_poly_inflated(pts, ring, holes, inflate);
        // Stop at the first border intersection: keep only the first
        // clipped part of this surface (by position along the crossing
        // line) — a marking that leaves the road geometry stops at the exit
        // and is not drawn again where its line would re-enter.
        let mut parts: Vec<Vec<V>> = parts
            .into_iter()
            .map(|p| project_to_line(&p, pts, PROJ_EPS))
            .filter(|p| p.len() >= 2)
            .collect();
        if parts.len() > 1 {
            // keep only the first part in line order. The key (arc-length
            // position of each part) is O(|part| * |line|) to compute, so
            // compute it once per part and take the minimum.
            let first = parts
                .into_iter()
                .map(|p| (first_pos_on_line(&p, pts, &arclengths), p))
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .map(|(_, p)| p);
            match first {
                Some(f) => parts = vec![f],
                None => {
                    crate::diag::error("crossings: multi-part crossing yielded no parts; dropping the marking");
                    parts = Vec::new();
                }
            }
        }
        for part in parts {
            let part = if kerb_to_kerb {
                extend_kerb_to_kerb(&part, ring, holes)
            } else {
                part
            };
            if part.len() < 2 {
                continue;
            }
            if is_zebra {
                let plens = cumulative_arclengths(&part);
                let Some(&total) = plens.last() else {
                    crate::diag::error("crossings: zebra crossing part has no arc lengths; skipping stripes");
                    continue;
                };
                let sw = crate::defaults::ZEBRA_STRIPE_DE;
                let gap = crate::defaults::ZEBRA_GAP_DE;
                // stripe bars run along the road; their length is the crossing
                // width (the `width` tag of the kerb-to-kerb crossing way),
                // clamped to the actual road surface on both sides
                let mut d = 0.0;
                while d + sw <= total + 1e-9 {
                    let seg = sample_range(&part, &plens, d, (d + sw).min(total));
                    if seg.len() >= 2 {
                        let p = seg[seg.len() / 2];
                        let tan = tangent_at(&seg, seg.len() / 2);
                        let n = left_normal(tan);
                        let l = ray_ring(p, n, ring).unwrap_or(5.0).min(cw / 2.0);
                        let r = ray_ring(p, n.scale(-1.0), ring).unwrap_or(5.0).min(cw / 2.0);
                        let a = p + n.scale(-r);
                        let b = p + n.scale(l);
                        let t2 = tan.scale(sw / 2.0);
                        let q = [(a - t2), (a + t2), (b + t2), (b - t2)];
                        // Clip to the TRUE ring + holes: ray_ring only casts
                        // against the outer ring, so a bar near a hole or a
                        // concave boundary could extend outside the road
                        // surface. All 4 corners must be inside.
                        if !q.iter().all(|&c| point_in_poly(c, ring, holes)) {
                            d += sw + gap;
                            continue;
                        }
                        // never over islands/footway patches (the bar itself is
                        // clamped to the road ring by the ray distances), nor on
                        // a connected higher-rank crossing (e.g. the footway
                        // crossing a cycleway crossing connects to)
                        if !quad_clear_of_patches(&q, rs.area_idx, rs.layer, areas)
                            || quad_on_obstacle(&q, obstacles)
                            || is_dup(&emitted, pts, &arclengths, &q, 0.0)
                        {
                            d += sw + gap;
                            continue;
                        }
                        let (s0, s1) = quad_interval(pts, &arclengths, &q);
                        emitted.push(EmittedQuad { side: 0.0, s0, s1 });
                        out.shapes.push(Shape::quads(
                            Layer::Crossing,
                            z_off_of(rs.layer),
                            layers::colors::ZEBRA,
                            vec![q],
                        ).with_src_nodes(crossing.node_ids.clone()));
                        out.stats.crossings += 1;
                    }
                    d += sw + gap;
                }
            } else {
                // two lines along both edges of the crossing path
                // dashes are drawn as dashed lines; other markings solid
                // crossing edge lines (Fußgängerfurt): 0.5 m dash / 0.2 m gap
                let (dash_len, dash_gap) = ctx.country.crossing_dash();
                let dashed = matches!(tag(t, "crossing:markings"), Some("dashes" | "dashed"));
                for side in [cw / 2.0, -cw / 2.0] {
                    let off_line = offset_polyline(&part, side);
                    // clip to the road surface so the dashes end at the kerbs;
                    // each clipped part is dashed on its own — concatenating
                    // the parts would draw dashes along the gap between them.
                    // Boundary artifacts of the clip are dropped by projecting
                    // the parts back onto the offset line.
                    let mut quads: Vec<[V; 4]> = Vec::new();
                    for off in clip_polyline_to_poly(&off_line, ring, holes) {
                        let off = project_to_line(&off, &off_line, PROJ_EPS);
                        if off.len() < 2 {
                            continue;
                        }
                        let q = if dashed {
                            dash_quads(&off, ctx.country.lane_line_width(), dash_len, dash_gap)
                        } else {
                            ribbon_quads(&off, ctx.country.lane_line_width())
                        };
                        quads.extend(q);
                    }
                    let quads: Vec<[V; 4]> = quads
                        .into_iter()
                        .filter(|q| {
                            quad_clear_of_patches(q, rs.area_idx, rs.layer, areas)
                                && !quad_on_obstacle(q, obstacles)
                                && !is_dup(&emitted, pts, &arclengths, q, side)
                        })
                        .collect();
                    if !quads.is_empty() {
                        for q in &quads {
                            let (s0, s1) = quad_interval(pts, &arclengths, q);
                            emitted.push(EmittedQuad { side, s0, s1 });
                        }
                        out.shapes.push(Shape::quads(
                            Layer::Crossing,
                            z_off_of(rs.layer),
                            layers::colors::MARKING,
                            quads,
                        ).with_src_nodes(crossing.node_ids.clone()));
                        out.stats.crossings += 1;
                    }
                }
            }
        }
    }
}
