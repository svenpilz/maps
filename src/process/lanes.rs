//! Lane geometry: lane strips and dividers (dashed/solid) along the lane
//! boundary curves of a road. Turn arrows live in [`super::arrows`].

use super::{clip_quads_to_surface, clip_quads_to_surface_geometric, z_off_of, Area, AreaMarkings, Ctx, ProcessedTile, Road, RoadGroup, Shape, MIN_RUN_LEN};
use crate::geom::*;
use crate::layers::{self, Layer};
use crate::osm::model::tag;

/// Smooth a curve (limit curvature / zigzag). Works directly on V values
/// with two sliding-window sums — no intermediate x/y coordinate vectors.
fn smooth_curve(pts: &[V], win: usize) -> Vec<V> {
    let n = pts.len();
    if n == 0 || win <= 1 {
        return pts.to_vec();
    }
    let win = if win % 2 == 1 { win } else { win + 1 };
    let half = win / 2;
    let mut out = Vec::with_capacity(n);
    let (mut lo, mut hi) = (0usize, 0usize);
    let (mut sum_x, mut sum_y) = (0.0f64, 0.0f64);
    for i in 0..n {
        let want_hi = (i + half).min(n - 1) + 1;
        while hi < want_hi {
            sum_x += pts[hi].x;
            sum_y += pts[hi].y;
            hi += 1;
        }
        let want_lo = i.saturating_sub(half);
        while lo < want_lo {
            sum_x -= pts[lo].x;
            sum_y -= pts[lo].y;
            lo += 1;
        }
        let count = (hi - lo) as f64;
        out.push(V::new(sum_x / count, sum_y / count));
    }
    out
}

/// Compute lane boundary offsets and curves from a centerline and width
/// profile. Returns (bounds, curves) where curves[i] is the polyline of
/// bounds[i] along the centerline.
///
/// When `break_indices` is given, the boundary curves are smoothed per
/// segment between consecutive break indices, and the raw (unsmoothed)
/// point is kept at each break index. This prevents the smoothing window
/// from mixing points across member boundaries in a virtual road group,
/// which would shift the curve off the exact boundary position and cause
/// strip quads to span two members' area polygons (both clip targets then
/// drop the quad, leaving a tangential gap).
#[allow(clippy::too_many_arguments)]
fn compute_boundary_curves(
    samples: &[V],
    sample_normals: &[V],
    w_left: &[f64],
    w_right: &[f64],
    avg_left: f64,
    avg_right: f64,
    lanes_fwd: u32,
    lanes_bwd: u32,
    oneway: i8,
    div: f64,
    break_indices: Option<&[usize]>,
) -> (Vec<Bound>, Vec<Vec<V>>) {
    let n_total = lanes_fwd + lanes_bwd;

    // Build the ordered boundary list from left edge to right edge.
    // Offsets are along the left normal of travel direction (+ = left).
    let mut bounds: Vec<Bound> = Vec::new();

    let cum_bwd = lane_boundary_offsets(avg_left, lanes_bwd, div);
    let cum_fwd = lane_boundary_offsets(avg_right, lanes_fwd, div);

    if oneway == 0 {
        // backward group on the left [0, +left], forward group on the right
        for &offset in cum_bwd.iter().rev() {
            bounds.push(Bound {
                offset,
                left_side: true,
                frac: None,
                direction_sign: -1,
            });
        }
        for &offset in &cum_fwd {
            bounds.push(Bound {
                offset: -offset,
                left_side: false,
                frac: None,
                direction_sign: 1,
            });
        }
    } else {
        // oneway: all lanes span the full width; each boundary is interpolated
        // per sample between the right edge (-w_right) and the left edge
        // (+w_left), so asymmetric width profiles keep the lanes on the road
        let total_avg = avg_left + avg_right;
        let cum = lane_boundary_offsets(total_avg, n_total, div);
        for &c in &cum {
            let frac = if total_avg > 1e-9 { c / total_avg } else { 0.0 };
            bounds.push(Bound {
                offset: -avg_right + frac * total_avg,
                left_side: true,
                frac: Some(frac),
                direction_sign: oneway,
            });
        }
    }
    // sort left (positive) to right (negative)
    bounds.sort_by(|a, b| b.offset.total_cmp(&a.offset));

    // Build boundary curves, scaling base offset by the per-sample width ratio.
    let curves: Vec<Vec<V>> = bounds
        .iter()
        .map(|b| {
            let pts: Vec<V> = samples
                .iter()
                .enumerate()
                .map(|(i, p)| {
                    let nl = sample_normals[i];
                    let o = if let Some(frac) = b.frac {
                        // oneway: interpolate between right edge and left edge
                        -w_right[i] + frac * (w_left[i] + w_right[i])
                    } else {
                        let (w, avg) = if b.left_side {
                            (w_left[i], avg_left)
                        } else {
                            (-w_right[i], -avg_right)
                        };
                        if avg.abs() > 1e-9 { b.offset * (w / avg) } else { b.offset }
                    };
                    p + nl.scale(o)
                })
                .collect();
            match break_indices {
                Some(breaks) if !breaks.is_empty() => {
                    smooth_curve_with_breaks(&pts, 5, breaks)
                }
                _ => smooth_curve(&pts, 5),
            }
        })
        .collect();

    (bounds, curves)
}

/// Smooth a curve but keep the raw point at each break index and never let
/// the smoothing window cross a break. Each segment between consecutive
/// breaks (inclusive of both endpoints) is smoothed independently; the
/// shared break point keeps its raw value so the curve passes exactly
/// through it.
fn smooth_curve_with_breaks(pts: &[V], win: usize, breaks: &[usize]) -> Vec<V> {
    let n = pts.len();
    if n == 0 || win <= 1 || breaks.is_empty() {
        return smooth_curve(pts, win);
    }
    // Build segment boundaries: [0, b0], [b0, b1], ..., [bk, n-1].
    let mut indices: Vec<usize> = Vec::with_capacity(breaks.len() + 2);
    indices.push(0);
    for &b in breaks {
        if b > 0 && b < n - 1 {
            indices.push(b);
        }
    }
    indices.push(n - 1);
    indices.dedup();

    let mut out: Vec<V> = vec![V::new(0.0, 0.0); n];
    let mut is_break = vec![false; n];
    for &b in &indices[1..indices.len().saturating_sub(1)] {
        is_break[b] = true;
    }

    for seg in indices.windows(2) {
        let (lo, hi) = (seg[0], seg[1]);
        if hi <= lo {
            continue;
        }
        let smoothed = smooth_curve(&pts[lo..=hi], win);
        for (j, &p) in smoothed.iter().enumerate() {
            let idx = lo + j;
            // Keep the raw value at break indices (except the very first
            // and last point of the whole curve, which have no breaks).
            if is_break[idx] {
                out[idx] = pts[idx];
            } else {
                out[idx] = p;
            }
        }
    }
    out
}

/// Compute the width profile for a road: ray-cast to the surface boundary for
/// area roads; constant for extruded roads. Returns (w_left, w_right, avg_left, avg_right).
/// When `constant_half_width` is given, the profile is that constant on both
/// sides (no ray-cast) — used for per-direction marking continuation through
/// dual-carriageway link junctions, where ray-casting against the junction
/// deck polygon (which spans both directions) would spread the lanes all
/// over the junction.
fn compute_width_profile(
    r: &Road,
    samples: &[V],
    sample_normals: &[V],
    surface: &[V],
    constant_half_width: Option<f64>,
) -> (Vec<f64>, Vec<f64>, f64, f64) {
    if let Some(h) = constant_half_width {
        let w = vec![h; samples.len()];
        return (w.clone(), w, h, h);
    }
    let mut w_left = vec![r.width / 2.0; samples.len()];
    let mut w_right = vec![r.width / 2.0; samples.len()];
    if r.area_idx.is_some() {
        let mut edges = ring_edges(surface);
        for h in &r.surface_holes {
            edges.extend(ring_edges(h));
        }
        for (i, p) in samples.iter().enumerate() {
            let nl = sample_normals[i];
            w_left[i] = ray_edges(*p, nl, &edges)
                .unwrap_or(r.width / 2.0)
                .clamp(0.3, 40.0);
            w_right[i] = ray_edges(*p, nl.scale(-1.0), &edges)
                .unwrap_or(r.width / 2.0)
                .clamp(0.3, 40.0);
        }
        w_left = median_filter(&w_left, 9);
        w_right = median_filter(&w_right, 9);
        w_left = clamp_percentile(&w_left, 5.0, 95.0).0;
        w_right = clamp_percentile(&w_right, 5.0, 95.0).0;
        w_left = moving_average(&w_left, 9);
        w_right = moving_average(&w_right, 9);
        if r.junction {
            let al = w_left.iter().sum::<f64>() / w_left.len() as f64;
            let ar = w_right.iter().sum::<f64>() / w_right.len() as f64;
            w_left.fill(al);
            w_right.fill(ar);
        }
    }
    let avg_left = w_left.iter().sum::<f64>() / w_left.len() as f64;
    let avg_right = w_right.iter().sum::<f64>() / w_right.len() as f64;
    (w_left, w_right, avg_left, avg_right)
}

/// Emit lane strip shapes for one road from precomputed boundary curves.
fn emit_lane_strips(
    r: &Road,
    bounds: &[Bound],
    curves: &[Vec<V>],
    areas: &[Area],
    out: &mut ProcessedTile,
) {
    let src_nodes = r.src_nodes_for(areas);
    for k in 0..curves.len().saturating_sub(1) {
        if bounds[k].offset == bounds[k + 1].offset {
            continue;
        }
        let quads = strip_quads(&curves[k], &curves[k + 1]);
        if quads.is_empty() {
            continue;
        }
        let quads = clip_quads_to_surface(quads, r, areas);
        if quads.is_empty() {
            continue;
        }
        out.shapes.push(Shape::quads(
            Layer::Lane,
            z_off_of(r.layer),
            layers::road_style(
                r.class,
                tag(&r.tags, "surface"),
                tag(&r.tags, "surface:colour"),
            ),
            quads,
        ).with_src_nodes(src_nodes.clone()));
        out.stats.lanes += 1;
    }
}

pub(crate) fn process_lanes(ctx: &Ctx, r: &Road, areas: &[Area], out: &mut ProcessedTile) {
    process_lanes_inner(ctx, r, areas, out, None);
}

/// Inner lane processing with an optional constant half-width profile (see
/// [`compute_width_profile`]).
fn process_lanes_inner(
    ctx: &Ctx,
    r: &Road,
    areas: &[Area],
    out: &mut ProcessedTile,
    constant_half_width: Option<f64>,
) {
    let src_nodes = r.src_nodes_for(areas);
    let n_total = r.lanes_fwd + r.lanes_bwd;
    if n_total == 0 {
        return;
    }
    let Some(center) = r.center.as_deref().filter(|c| c.len() >= 2) else {
        return;
    };
    let Some(surface) = r.surface.as_deref() else {
        return;
    };

    let samples = resample(center, 1.0);
    if samples.len() < 2 {
        return;
    }
    let div = ctx.country.lane_line_width();

    let sample_normals: Vec<V> = (0..samples.len())
        .map(|i| left_normal(tangent_at(&samples, i)))
        .collect();

    let (w_left, w_right, avg_left, avg_right) =
        compute_width_profile(r, &samples, &sample_normals, surface, constant_half_width);

    let (bounds, curves) = compute_boundary_curves(
        &samples, &sample_normals, &w_left, &w_right,
        avg_left, avg_right,
        r.lanes_fwd, r.lanes_bwd, r.oneway, div,
        None,
    );

    emit_lane_strips(r, &bounds, &curves, areas, out);

    // dividers / center line — skipped inside junctions (only crossings
    // there). Markings are assumed when there is no `lane_markings=*` tag and
    // there are explicit lanes or turn:lanes (lane_markings=yes); only an
    // explicit `lane_markings=no` disables them — never just because parking
    // lanes imply extra width.
    if !r.junction && lane_markings_enabled(&r.tags) {
        let marking = layers::colors::MARKING;
        let (dash_len, dash_gap) = ctx.country.dash_for(r.class, r.junction);
        for k in 1..curves.len().saturating_sub(1) {
            if bounds[k].offset == bounds[k + 1].offset {
                continue;
            }
            let left_sign = bounds[k - 1].direction_sign;
            let right_sign = bounds[k].direction_sign;
            let curve = &curves[k];
            if left_sign == right_sign {
                let n_side = if left_sign == 1 { r.lanes_fwd } else { r.lanes_bwd };
                if n_side > 1 {
                    let quads = curve_quads(curve, surface, &r.surface_holes, |p| {
                        dash_quads(p, div, dash_len, dash_gap)
                    });
                    let quads = clip_quads_to_surface(quads, r, areas);
                    if !quads.is_empty() {
                        out.shapes.push(Shape::quads(Layer::LaneDivider, z_off_of(r.layer), marking, quads).with_src_nodes(src_nodes.clone()));
                        out.stats.dividers += 1;
                    }
                }
            } else {
                let cw = ctx.country.center_line_width();
                let quads = curve_quads(curve, surface, &r.surface_holes, |p| ribbon_quads(p, cw));
                let quads = clip_quads_to_surface(quads, r, areas);
                if !quads.is_empty() {
                    out.shapes.push(Shape::quads(Layer::LaneDivider, z_off_of(r.layer), marking, quads).with_src_nodes(src_nodes.clone()));
                    out.stats.dividers += 1;
                }
            }
        }
        super::arrows::process_arrows(r, &curves, areas, &bounds, out);
    }
}

/// Normal deck ([`AreaMarkings::Normal`]): EVERY corresponding road renders
/// its own markings along its own centerline clipped to the area — not just
/// the best road. A deck covering several consecutive ways of one road keeps
/// each way's lane count and turn:lanes (reported bug: way/288681010, a
/// motorway_link ramp widening from 2 to 3 lanes inside an
/// `area:highway=motorway_link` deck whose best road is the 2-lane segment —
/// the 3-lane segment's turn arrows were dropped). Grouped roads render
/// through the deck via their group and are skipped here. The width profile
/// is ray-cast against the area polygon as before (a Normal deck runs one
/// direction, so the ray-cast does not spread lanes mid-deck); the best
/// road's view is bit-identical to the previous best-road-only rendering
/// (the area center IS its longest clipped part).
pub(crate) fn process_lanes_normal_deck(
    ctx: &Ctx,
    ai: usize,
    a: &Area,
    roads: &[Road],
    areas: &[Area],
    out: &mut ProcessedTile,
) {
    // same precondition as the previous best-road-only loop: an area
    // without a best road rendered nothing
    if a.best.is_none() {
        return;
    }
    for &ri in &a.corresponding {
        let r = &roads[ri];
        if r.group.is_some() {
            continue; // renders through the deck via its group
        }
        if r.lanes_fwd + r.lanes_bwd == 0 {
            continue;
        }
        let center = clip_polyline_to_poly(&r.pts, &a.outer, &a.holes)
            .into_iter()
            .max_by(|x, y| polyline_len(x).total_cmp(&polyline_len(y)));
        let Some(center) = center else { continue };
        // the best road keeps its exact previous rendering; other roads must
        // actually RUN through the deck, not merely touch its boundary
        if Some(ri) != a.best && polyline_len(&center) < MIN_RUN_LEN {
            continue;
        }
        let mut rv = r.for_area(ai, a, ctx.country);
        rv.center = Some(center);
        process_lanes_inner(ctx, &rv, areas, out, None);
    }
}

/// Special dual-carriageway link junction ([`AreaMarkings::DualCarriagewayLink`]):
/// two opposite-direction oneway `dual_carriageway=yes` highways of the same
/// class connected within one junction area. Lane markings continue PER
/// DIRECTION through the junction. Grouped roads render through the deck via
/// their group (link junctions don't break groups — dash phase and arrow
/// spacing stay continuous); this function covers the UNGROUPED running
/// corresponding roads: each renders its own markings along its own
/// centerline (clipped to the area), at the road's own resolved width as a
/// constant profile — not ray-cast against the junction deck polygon, which
/// spans both directions and would spread the lanes all over the junction.
/// The connecting link road (`highway=*_link`) is a different class, hence
/// not corresponding, and gets no markings here.
pub(crate) fn process_lanes_link_junction(
    ctx: &Ctx,
    ai: usize,
    a: &Area,
    roads: &[Road],
    areas: &[Area],
    out: &mut ProcessedTile,
) {
    for &ri in &a.corresponding {
        let r = &roads[ri];
        if r.group.is_some() {
            continue; // renders through the deck via its group
        }
        if r.lanes_fwd + r.lanes_bwd == 0 {
            continue;
        }
        let center = clip_polyline_to_poly(&r.pts, &a.outer, &a.holes)
            .into_iter()
            .max_by(|x, y| polyline_len(x).total_cmp(&polyline_len(y)));
        let Some(center) = center else { continue };
        if polyline_len(&center) < MIN_RUN_LEN {
            continue;
        }
        let mut rv = r.for_area(ai, a, ctx.country);
        rv.center = Some(center);
        process_lanes_inner(ctx, &rv, areas, out, Some(r.width / 2.0));
    }
}

/// Are grouped markings blocked on this clip target? OSM `junction` decks and
/// classified junction decks ([`AreaMarkings::Junction`]) get no grouped
/// markings. Dual-carriageway link junction decks are NOT blocked: link
/// junctions don't break groups — the group's combined-centerline markings
/// continue through the junction per direction (dash phase and arrow spacing
/// stay continuous), with the width profile held at the group's constant road
/// width inside the deck (see [`compute_group_width_profile`]), so the lanes
/// don't spread all over the junction polygon.
fn target_blocked(t: &Road, areas: &[Area]) -> bool {
    t.junction || t.area_idx.is_some_and(|ai| areas[ai].markings == AreaMarkings::Junction)
}

/// Grouped variant: lane geometry is computed once on the group's combined
/// centerline, so divider dash phase and turn-arrow spacing are continuous
/// across member way boundaries. Marking quads are generated on the full
/// combined curves, then clipped per clip target and emitted at its layer.
///
/// Clip targets: extruded members contribute their own road (clipped to their
/// extruded surface); area-linked members contribute one `for_area` view per
/// corresponding area (clipped to the area polygon). Markings splitting at
/// area:highway boundaries is the desired behavior — continuity comes from
/// the shared combined centerline, not from merged geometry.
///
/// Turn arrows are generated per-member from each member's own `turn:lanes`
/// tags (members without turn:lanes get no arrows), but positioned on the
/// combined centerline so arrow spacing is globally aligned across members.
///
/// The width profile is computed per-sample: each sample falls within one
/// member's arc-length range, and the width is ray-cast against that member's
/// area polygons (area-linked) or constant (extruded), then smoothed across
/// member boundaries so lane boundaries transition continuously.
pub(crate) fn process_lanes_grouped(
    ctx: &Ctx,
    group: &RoadGroup,
    roads: &[Road],
    areas: &[Area],
    out: &mut ProcessedTile,
) {
    let first = &roads[group.members[0]];
    let n_total = first.lanes_fwd + first.lanes_bwd;
    if n_total == 0 {
        return;
    }
    let center = &group.combined_center;
    if center.len() < 2 {
        return;
    }

    let mut samples = resample(center, 1.0);
    let mut break_indices: Vec<usize> = Vec::new();

    // Insert samples at member boundary arc-length positions so that no
    // strip quad spans two members' area polygons. A quad spanning a
    // boundary is dropped by BOTH members' clip targets — each target's
    // `quad_inside_ring` check sees part of the quad outside its area
    // polygon and discards the whole quad — leaving a tangential gap at
    // the member transition (e.g. where a bridge starts/ends).
    if group.members.len() > 1 {
        let center_arclengths = cumulative_arclengths(center);
        let total_len = center_arclengths.last().copied().unwrap_or(0.0);
        let mut breaks: Vec<f64> = Vec::new();
        for &(start, end) in &group.member_ranges {
            for &d in &[start, end] {
                if d > 1e-6 && d < total_len - 1e-6 {
                    breaks.push(d);
                }
            }
        }
        breaks.sort_by(f64::total_cmp);
        breaks.dedup_by(|a, b| (*a - *b).abs() < 1e-6);

        if !breaks.is_empty() && samples.len() >= 2 {
            // resample() places sample i at arc-length total*i/(len-1).
            let denom = (samples.len() - 1) as f64;
            let mut merged: Vec<V> = Vec::with_capacity(samples.len() + breaks.len());
            let mut bi = 0;
            for (i, &p) in samples.iter().enumerate() {
                let s = total_len * i as f64 / denom;
                while bi < breaks.len() && breaks[bi] < s - 1e-9 {
                    let bp = sample_range(center, &center_arclengths, breaks[bi], breaks[bi]);
                    if let Some(&pt) = bp.first() {
                        break_indices.push(merged.len());
                        merged.push(pt);
                    }
                    bi += 1;
                }
                merged.push(p);
            }
            while bi < breaks.len() {
                let bp = sample_range(center, &center_arclengths, breaks[bi], breaks[bi]);
                if let Some(&pt) = bp.first() {
                    break_indices.push(merged.len());
                    merged.push(pt);
                }
                bi += 1;
            }
            samples = merged;
        }
    }

    if samples.len() < 2 {
        return;
    }
    let div = ctx.country.lane_line_width();

    let sample_normals: Vec<V> = (0..samples.len())
        .map(|i| left_normal(tangent_at(&samples, i)))
        .collect();

    // Per-sample width profile: each sample falls within one member's
    // arc-length range. Area-linked members ray-cast against their area
    // polygons; extruded members use constant width. The profile is smoothed
    // across member boundaries for continuity.
    let (w_left, w_right, avg_left, avg_right) = compute_group_width_profile(
        group, roads, areas, &samples, &sample_normals,
    );

    let (bounds, curves) = compute_boundary_curves(
        &samples, &sample_normals, &w_left, &w_right,
        avg_left, avg_right,
        first.lanes_fwd, first.lanes_bwd, first.oneway, div,
        if break_indices.is_empty() { None } else { Some(&break_indices) },
    );

    // Build clip targets per member: Vec of (member_index, target_road).
    // Extruded members use a clone of their road; area-linked members use a
    // for_area view per corresponding area.
    let mut member_targets: Vec<Vec<Road>> = Vec::with_capacity(group.members.len());
    for &ri in &group.members {
        let r = &roads[ri];
        let mut targets: Vec<Road> = Vec::new();
        if r.corr_areas.is_empty() {
            if r.surface.is_some() {
                targets.push(road_clone_for_clipping(r));
            }
        } else {
            for &ai in &r.corr_areas {
                let rv = r.for_area(ai, &areas[ai], ctx.country);
                if rv.surface.is_some() {
                    targets.push(rv);
                }
            }
        }
        member_targets.push(targets);
    }

    let all_targets: Vec<&Road> = member_targets.iter().flatten().collect();
    if all_targets.is_empty() {
        return;
    }

    // Lane strips: generate on the full combined curves (the virtual
    // polyline), then clip afterwards to each target. Geometric clipping
    // cuts quads at area boundaries instead of filtering whole quads — a
    // quad straddling two members' area polygons is split between them
    // rather than dropped by both, eliminating the tangential gap at
    // member transitions.
    for k in 0..curves.len().saturating_sub(1) {
        if bounds[k].offset == bounds[k + 1].offset {
            continue;
        }
        let quads = strip_quads(&curves[k], &curves[k + 1]);
        if quads.is_empty() {
            continue;
        }
        for target in &all_targets {
            if target_blocked(target, areas) {
                continue; // no lane strips inside junction areas
            }
            let clipped = clip_quads_to_surface_geometric(quads.clone(), target, areas);
            if clipped.is_empty() {
                continue;
            }
            let src_nodes = target.src_nodes_for(areas);
            out.shapes.push(Shape::quads(
                Layer::Lane,
                z_off_of(target.layer),
                layers::road_style(target.class, tag(&target.tags, "surface"), tag(&target.tags, "surface:colour")),
                clipped,
            ).with_src_nodes(src_nodes));
            out.stats.lanes += 1;
        }
    }

    // Dividers: generate on the FULL combined curves (dash phase continuous
    // across members), then clip quads per target. Junction area targets are
    // skipped — markings must not render inside junctions (matches the
    // single-road `!r.junction` behavior).
    if !first.junction && lane_markings_enabled(&first.tags) {
        let marking = layers::colors::MARKING;
        let (dash_len, dash_gap) = ctx.country.dash_for(first.class, first.junction);
        for k in 1..curves.len().saturating_sub(1) {
            if bounds[k].offset == bounds[k + 1].offset {
                continue;
            }
            let left_sign = bounds[k - 1].direction_sign;
            let right_sign = bounds[k].direction_sign;
            let curve = &curves[k];
            let quads: Vec<[V; 4]> = if left_sign == right_sign {
                let n_side = if left_sign == 1 { first.lanes_fwd } else { first.lanes_bwd };
                if n_side <= 1 {
                    continue;
                }
                dash_quads(curve, div, dash_len, dash_gap)
            } else {
                let cw = ctx.country.center_line_width();
                ribbon_quads(curve, cw)
            };
            if quads.is_empty() {
                continue;
            }
            for target in &all_targets {
                if target_blocked(target, areas) {
                    continue; // no dividers inside junction areas
                }
                // Geometric clipping: a dash quad spanning two members' area
                // polygons is split between them instead of dropped by both,
                // which would leave a tangential gap at the member boundary.
                let clipped = clip_quads_to_surface_geometric(quads.clone(), target, areas);
                if clipped.is_empty() {
                    continue;
                }
                let src_nodes = target.src_nodes_for(areas);
                out.shapes.push(Shape::quads(Layer::LaneDivider, z_off_of(target.layer), marking, clipped).with_src_nodes(src_nodes));
                out.stats.dividers += 1;
            }
        }

        // Turn arrows: generated per-member using each member's own
        // turn:lanes tags, positioned on the combined centerline (globally
        // aligned 10 m spacing), then clipped to that member's targets only.
        // Junction area targets are skipped.
        let style = layers::colors::MARKING;
        for (mi, &ri) in group.members.iter().enumerate() {
            let member = &roads[ri];
            let (fwd_turns, bwd_turns) = super::arrows::parse_turn_lanes(member);
            if fwd_turns.is_empty() && bwd_turns.is_empty() {
                continue; // no turn:lanes tagging — no arrows for this member
            }
            let targets = &member_targets[mi];
            if targets.is_empty() {
                continue;
            }
            // Restrict arrow generation to this member's arc-length range on
            // the combined centerline. Without this, arrows generated for
            // a member with turn:lanes would be placed on the FULL combined
            // mid-curve and could land on adjacent members' geographic
            // portions (e.g. a member without turn:lanes getting arrows).
            // The 10 m phase is preserved: arrows stay on the global grid.
            let member_range = group.member_ranges.get(mi).copied();
            super::arrows::for_each_lane_arrows(member, &curves, &bounds, |k, dir_sign, turns| {
                let mid = super::arrows::lane_mid_curve(&curves, k);
                for quads in super::arrows::generate_arrow_quads_for_lane(&mid, dir_sign, turns, member_range) {
                    for target in targets {
                        if target_blocked(target, areas) {
                            continue; // no arrows inside junction areas
                        }
                        // Geometric clipping: an arrow quad straddling a
                        // member boundary is split between targets instead of
                        // dropped by both (same tangential-gap fix as strips
                        // and dividers).
                        let clipped = clip_quads_to_surface_geometric(quads.clone(), target, areas);
                        if clipped.is_empty() {
                            continue;
                        }
                        let src_nodes = target.src_nodes_for(areas);
                        out.shapes.push(Shape::quads(Layer::LaneDivider, z_off_of(target.layer), style, clipped).with_src_nodes(src_nodes));
                        out.stats.arrows += 1;
                    }
                }
            });
        }
    }
}

/// Compute the width profile for a road group's combined centerline.
///
/// Width is measured along the virtual (combined) polyline by ray-casting
/// against the UNION of all linked areas from all group members — not just
/// each member's corresponding areas. Area polygons are independent and
/// have internal edges at their shared boundaries; ray-casting against a
/// single area hits those internal edges and returns too-short widths,
/// insetting the outermost lane boundaries. The road's actual surface is
/// the union of its linked areas, so the union exit gives the true width.
///
/// Samples whose centerline point falls outside every linked area (e.g.
/// extruded members or way pts extending beyond the areas) fall back to
/// the member's corresponding-area ray-cast, then to the constant resolved
/// width. The profile is median-filtered and smoothed across member
/// boundaries.
fn compute_group_width_profile(
    group: &RoadGroup,
    roads: &[Road],
    areas: &[Area],
    samples: &[V],
    sample_normals: &[V],
) -> (Vec<f64>, Vec<f64>, f64, f64) {
    let n = samples.len();
    let mut w_left = vec![0.0f64; n];
    let mut w_right = vec![0.0f64; n];

    // Collect the union of all linked areas from all group members.
    // Linked areas (class-agnostic, any layer) together provide the road's
    // surface — measuring against their union avoids hitting internal edges
    // at area boundaries.
    let mut union_area_ids: Vec<usize> = Vec::new();
    for &ri in &group.members {
        for &ai in &roads[ri].linked_areas {
            if !union_area_ids.contains(&ai) {
                union_area_ids.push(ai);
            }
        }
        // Also include corresponding areas (they may not all be in
        // linked_areas for every member).
        for &ai in &roads[ri].corr_areas {
            if !union_area_ids.contains(&ai) {
                union_area_ids.push(ai);
            }
        }
    }
    let union_polys: Vec<(&[V], &[Vec<V>])> = union_area_ids
        .iter()
        .map(|&ai| (areas[ai].outer.as_slice(), areas[ai].holes.as_slice()))
        .collect();

    // Bbox of each union polygon, expanded by the maximum plausible
    // half-width (40m clamp in the ray-cast). Used to pre-filter polygons
    // for each sample: a sample point outside a polygon's expanded bbox
    // cannot be inside that polygon, so the polygon is skipped entirely
    // (saves iterating its edges in ray_exit_union).
    let union_bboxes: Vec<Option<(V, V)>> = union_area_ids
        .iter()
        .map(|&ai| {
            areas[ai].bbox.map(|(mn, mx)| {
                (V::new(mn.x - 40.0, mn.y - 40.0), V::new(mx.x + 40.0, mx.y + 40.0))
            })
        })
        .collect();

    // Per-member edge lists for fallback ray-casting when the union
    // ray-cast fails (sample point outside all linked areas).
    let member_edges: Vec<Vec<_>> = group.members.iter().map(|&ri| {
        let r = &roads[ri];
        let mut edges = Vec::new();
        if !r.corr_areas.is_empty() {
            for &ai in &r.corr_areas {
                let a = &areas[ai];
                edges.extend(ring_edges(&a.outer));
                for h in &a.holes {
                    edges.extend(ring_edges(h));
                }
            }
        }
        edges
    }).collect();

    // Arc-length position of each sample along the combined centerline.
    let arclengths = cumulative_arclengths(samples);

    // Default half-width from the first member (all members share the same
    // resolved width by the grouping key). Clamped once here to the same
    // range as the ray-cast path below, so the link-junction override
    // (which assigns this value directly) cannot produce out-of-range widths.
    let default_half = (roads[group.members[0]].width / 2.0).clamp(0.3, 40.0);

    // Link junction decks among the union areas (dual-carriageway link
    // junctions): groups continue through them, but the width profile is held
    // at the group's constant road width for samples inside the deck —
    // ray-casting against the junction polygon (which spans both directions
    // and their connection) would spread the lanes all over the junction.
    let link_junctions: Vec<usize> = union_area_ids
        .iter()
        .copied()
        .filter(|&ai| areas[ai].markings == AreaMarkings::DualCarriagewayLink)
        .collect();

    for (i, &p) in samples.iter().enumerate() {
        let s = arclengths[i];
        let mi = group.member_ranges.iter().position(|&(start, end)| {
            s >= start && s <= end
        }).unwrap_or(0);
        let nl = sample_normals[i];

        // Primary: ray-cast against the union of all linked areas.
        // ray_exit_union returns None when the point is outside every
        // polygon — fall back to the member's own areas, then default.
        // Bbox pre-filter: only pass polygons whose expanded bbox contains
        // the sample point (others cannot contain it).
        let nearby: Vec<(&[V], &[Vec<V>])> = union_polys
            .iter()
            .zip(&union_bboxes)
            .filter(|(_, bb)| match bb {
                Some((mn, mx)) => {
                    p.x >= mn.x && p.x <= mx.x && p.y >= mn.y && p.y <= mx.y
                }
                None => false,
            })
            .map(|(poly, _)| *poly)
            .collect();

        let left = if !nearby.is_empty() {
            ray_exit_union(p, nl, &nearby)
        } else {
            None
        };
        let right = if !nearby.is_empty() {
            ray_exit_union(p, nl.scale(-1.0), &nearby)
        } else {
            None
        };

        let edges = &member_edges[mi];
        w_left[i] = left
            .or_else(|| if edges.is_empty() { None } else { ray_edges(p, nl, edges) })
            .unwrap_or(default_half)
            .clamp(0.3, 40.0);
        w_right[i] = right
            .or_else(|| if edges.is_empty() { None } else { ray_edges(p, nl.scale(-1.0), edges) })
            .unwrap_or(default_half)
            .clamp(0.3, 40.0);

        // Inside a link junction deck: constant group width (see above).
        if !link_junctions.is_empty()
            && link_junctions.iter().any(|&ai| {
                areas[ai].bbox.is_none_or(|(mn, mx)| {
                    p.x >= mn.x && p.x <= mx.x && p.y >= mn.y && p.y <= mx.y
                }) && point_in_poly(p, &areas[ai].outer, &areas[ai].holes)
            })
        {
            w_left[i] = default_half;
            w_right[i] = default_half;
        }
    }

    // Smooth across member boundaries: median filter + moving average.
    w_left = median_filter(&w_left, 9);
    w_right = median_filter(&w_right, 9);
    w_left = moving_average(&w_left, 9);
    w_right = moving_average(&w_right, 9);

    let avg_left = w_left.iter().sum::<f64>() / n as f64;
    let avg_right = w_right.iter().sum::<f64>() / n as f64;
    (w_left, w_right, avg_left, avg_right)
}

/// Clone a road for use as a clip target in grouped processing. Only the
/// fields read by `clip_quads_to_surface` and emission metadata are copied;
/// geometry fields (pts, center) are emptied to avoid unnecessary clones.
fn road_clone_for_clipping(r: &Road) -> Road {
    Road {
        id: r.id,
        pts: Vec::new(),
        node_ids: r.node_ids.clone(),
        tags: r.tags.clone(),
        class: r.class,
        surface: r.surface.clone(),
        surface_holes: r.surface_holes.clone(),
        surface_bbox: r.surface_bbox,
        center: None,
        area_idx: r.area_idx,
        junction: r.junction,
        layer: r.layer,
        oneway: r.oneway,
        lanes_fwd: r.lanes_fwd,
        lanes_bwd: r.lanes_bwd,
        width: r.width,
        bbox: r.bbox,
        corr_areas: r.corr_areas.clone(),
        linked_areas: r.linked_areas.clone(),
        overlays: r.overlays.clone(),
        group: None,
    }
}

/// Build marking quads along a curve *clipped by the road surface polygon*:
/// the curve is cut at the polygon boundary (so markings never leave the
/// road surface); only the FIRST inside run is used — a marking that leaves
/// the road geometry stops there and does not continue where the curve
/// would re-enter — then `f` turns the part into quads (dashes/ribbon).
/// Clip-boundary artifacts (offset-curve vertices appended by Clipper when the
/// subject touches the ring at a vertex) are dropped by projecting the part
/// back onto the curve.
fn curve_quads<F>(curve: &[V], surface: &[V], holes: &[Vec<V>], f: F) -> Vec<[V; 4]>
where
    F: Fn(&[V]) -> Vec<[V; 4]>,
{
    let mut out = Vec::new();
    if let Some(part) = clip_polyline_to_poly_first(curve, surface, holes) {
        let part = project_to_line(&part, curve, 1e-4);
        if part.len() >= 2 {
            out.extend(f(&part));
        }
    }
    out
}

/// Are lane markings enabled for these tags? Only an explicit
/// `lane_markings=no` disables them; when there is no `lane_markings=*` tag
/// at all but explicit lanes or turn:lanes are mapped, `lane_markings=yes`
/// is assumed (e.g. area way/1281760557's highway way/59156126 has
/// `lanes`/`turn:lanes` but no `lane_markings` tag — its markings must
/// render).
///
/// Exception: low-speed urban streets (`highway=living_street|residential|
/// service`) never assume markings from lanes/turn:lanes tags alone — these
/// streets typically have no marked lanes (parking occupies the width, and
/// a mapped `lanes=1` on a bidirectional living_street must not produce a
/// direction divider). They only render markings when `lane_markings=yes`
/// is explicitly mapped (reported bug: way/25494196, a living_street with
/// lanes=1 rendered with a solid direction divider).
pub(crate) fn lane_markings_enabled(t: &osmpbfreader::Tags) -> bool {
    if tag(t, "lane_markings") == Some("no") {
        return false;
    }
    if tag(t, "lane_markings") != Some("yes") {
        let class = tag(t, "highway")
            .map(crate::osm::class::HighwayClass::from_tag)
            .or_else(|| tag(t, "area:highway").map(crate::osm::class::HighwayClass::from_tag));
        if let Some(c) = class {
            if matches!(
                c,
                crate::osm::class::HighwayClass::LivingStreet
                    | crate::osm::class::HighwayClass::Residential
                    | crate::osm::class::HighwayClass::Service
            ) {
                return false;
            }
        }
    }
    super::tags::LANE_KEYS.iter().any(|k| tag(t, k).is_some())
}

/// A lane boundary between two lanes (or road edge).
#[derive(Clone)]
pub(crate) struct Bound {
    pub offset: f64,       // offset at average width (along left normal)
    pub left_side: bool,
    /// oneway full-width boundaries: fraction from the right edge to the left
    /// edge (per-sample interpolation between -w_right and +w_left)
    pub frac: Option<f64>,
    pub direction_sign: i8,        // direction of the lane to the right of this boundary
}

/// Cumulative boundary offsets (meters from group start) for n lanes with
/// dividers of width `div` between them: n lane widths plus (n-1) dividers
/// span exactly `total_w`, so the last boundary (the road edge) sits at
/// `total_w`.
fn lane_boundary_offsets(total_w: f64, n: u32, div: f64) -> Vec<f64> {
    if n == 0 {
        return vec![0.0];
    }
    let usable = (total_w - (n - 1) as f64 * div).max(0.1);
    let lw = usable / n as f64;
    let mut offs = Vec::with_capacity((n + 1) as usize);
    let mut acc = 0.0;
    for k in 0..=n {
        offs.push(acc);
        if k + 1 < n {
            acc += lw + div;
        } else if k + 1 == n {
            // after the last lane only the lane width remains to the edge
            acc += lw;
        }
    }
    offs
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::defaults::{parse_int, Country};
    use crate::process::{parse_oneway, resolve_lanes};
    use crate::testutil::tags;

    #[test]
    fn lane_markings_assumed_yes_with_explicit_lanes_or_turns() {
        // no lane_markings tag + explicit lanes or turn:lanes -> assumed yes
        assert!(lane_markings_enabled(&tags(&[("lanes", "3"), ("turn:lanes", "left|left|right")])));
        assert!(lane_markings_enabled(&tags(&[("turn:lanes", "left|left|right")])));
        assert!(lane_markings_enabled(&tags(&[("lanes:forward", "2")])));
        // explicit yes
        assert!(lane_markings_enabled(&tags(&[("lane_markings", "yes"), ("lanes", "2")])));
        // explicit no wins even with lanes
        assert!(!lane_markings_enabled(&tags(&[("lane_markings", "no"), ("lanes", "2")])));
        // no lane tags at all -> no markings (never just from parking-lane width)
        assert!(!lane_markings_enabled(&tags(&[])));
        assert!(!lane_markings_enabled(&tags(&[("lane_markings", "yes")])));
    }

    #[test]
    fn lane_markings_not_assumed_for_low_speed_urban_streets() {
        // living_street|residential|service never assume markings from lanes
        // tags alone — only an explicit lane_markings=yes enables them
        // (reported bug: way/25494196, living_street with lanes=1 rendered
        // with a direction divider)
        for h in ["living_street", "residential", "service"] {
            assert!(
                !lane_markings_enabled(&tags(&[("highway", h), ("lanes", "2")])),
                "highway={h} with lanes=2 but no lane_markings must not render markings"
            );
            assert!(
                !lane_markings_enabled(&tags(&[("highway", h), ("lanes", "1")])),
                "highway={h} with lanes=1 must not render a direction divider"
            );
            assert!(
                lane_markings_enabled(&tags(&[("highway", h), ("lanes", "2"), ("lane_markings", "yes")])),
                "highway={h} with explicit lane_markings=yes must render markings"
            );
            // explicit no still wins
            assert!(
                !lane_markings_enabled(&tags(&[("highway", h), ("lanes", "2"), ("lane_markings", "no")])),
                "highway={h} with lane_markings=no must not render markings"
            );
        }
        // higher-class roads keep the assumed-yes behavior
        assert!(lane_markings_enabled(&tags(&[("highway", "secondary"), ("lanes", "2")])));
        assert!(lane_markings_enabled(&tags(&[("highway", "tertiary"), ("lanes", "3")])));
        // area:highway tag is also checked
        assert!(!lane_markings_enabled(&tags(&[("area:highway", "residential"), ("lanes", "2")])));
        assert!(lane_markings_enabled(&tags(&[("area:highway", "secondary"), ("lanes", "2")])));
    }

    #[test]
    fn turn_lanes_activate_lane_counts() {
        use crate::osm::HighwayClass;
        let de = Country::De;
        // turn:lanes without lanes -> lane count derived from turn entries
        let t = tags(&[("turn:lanes:forward", "left|through")]);
        assert_eq!(resolve_lanes(&t, HighwayClass::Secondary, de), (2, 1));
        // plain turn:lanes on a bidirectional road applies to both directions
        let t = tags(&[("turn:lanes", "left|through|right")]);
        assert_eq!(resolve_lanes(&t, HighwayClass::Tertiary, de), (3, 3));
        // on a oneway the turn count is not double-counted by the oneway fold
        let t = tags(&[("turn:lanes", "left|through"), ("oneway", "yes")]);
        assert_eq!(resolve_lanes(&t, HighwayClass::Tertiary, de), (2, 0));
        // explicit lanes still win
        let t = tags(&[("lanes", "4"), ("turn:lanes", "left|through")]);
        assert_eq!(resolve_lanes(&t, HighwayClass::Secondary, de), (2, 2));
        // no tags -> class default
        let t = tags(&[]);
        assert_eq!(resolve_lanes(&t, HighwayClass::Residential, de), (1, 1));
    }

    #[test]
    fn oneway_parse() {
        use crate::osm::HighwayClass;
        assert_eq!(parse_oneway(&tags(&[("oneway", "yes")]), HighwayClass::Residential), 1);
        assert_eq!(parse_oneway(&tags(&[("oneway", "-1")]), HighwayClass::Residential), -1);
        assert_eq!(parse_oneway(&tags(&[]), HighwayClass::Motorway), 1);
        assert_eq!(parse_oneway(&tags(&[("junction", "roundabout")]), HighwayClass::Residential), 1);
        assert_eq!(parse_oneway(&tags(&[("oneway", "no")]), HighwayClass::Motorway), 0);
    }


    /// Point in convex quad (consistent cross-product signs).
    fn in_quad(p: V, q: &[V; 4]) -> bool {
        let mut sign = 0.0f64;
        for i in 0..4 {
            let a = q[i];
            let b = q[(i + 1) % 4];
            let c = (b - a).perp(&(p - a));
            if c.abs() < 1e-12 {
                continue;
            }
            let s = if c > 0.0 { 1.0 } else { -1.0 };
            if sign == 0.0 {
                sign = s;
            } else if s != sign {
                return false;
            }
        }
        true
    }

    #[test]
    fn oneway_area_lanes_follow_asymmetric_width() {
        use super::super::model::{Area, Road};
        use crate::osm::model::{NodeStore, OsmData};
        use crate::process::shape::{ProcessedTile, TileStats};
        use crate::process::ShapeKind;
        use crate::tile::TileKey;
        use std::collections::HashMap;

        let data = OsmData {
            nodes: NodeStore::new(vec![]),
            node_tags: HashMap::new(),
            ways: vec![],
            rels: vec![],
            boundaries: vec![],
            bounds: None,
        };
        let ctx = Ctx {
            data: &data,
            country: Country::De,
            ox: 0.0,
            oy: 0.0,
        };
        // oneway area road: center line y=2 from x=1..9 (extending past the
        // surface so the ends are not clipped away), surface bottom edge
        // y=0, top edge slanted (2,5)-(8,3) — much wider on the left than on
        // the right (w_left 3->1, w_right = 2 constant)
        let surface = vec![
            V::new(2.0, 0.0),
            V::new(8.0, 0.0),
            V::new(8.0, 3.0),
            V::new(2.0, 5.0),
            V::new(2.0, 0.0),
        ];
        let center = vec![V::new(1.0, 2.0), V::new(9.0, 2.0)];
        let area = Area {
            outer: surface.clone(),
            holes: vec![],
            class: crate::osm::HighwayClass::Residential,
            junction: false,
            layer: 0.0,
            layer_explicit: true,
            tags: tags(&[("area:highway", "residential")]),
            node_ids: vec![],
            osm_id: 0,
            linked: vec![],
            corresponding: vec![],
            layer_copies: vec![],
            layer_remainder: vec![],
            best: None,
            center: None,
            markings: AreaMarkings::Normal,
            bbox: ring_bbox(&surface),
            splits: vec![],
        };
        let road = Road {
            id: 1,
            pts: center.clone(),
            node_ids: vec![],
            tags: tags(&[("highway", "residential"), ("lanes", "2"), ("oneway", "yes")]),
            class: crate::osm::HighwayClass::Residential,
            surface: Some(surface.clone()),
            surface_holes: vec![],
            surface_bbox: ring_bbox(&surface),
            center: Some(center.clone()),
            area_idx: Some(0),
            junction: false,
            layer: 0.0,
            oneway: 1,
            lanes_fwd: 2,
            lanes_bwd: 0,
            width: 4.0,
            bbox: ring_bbox(&center),
            corr_areas: vec![0],
            linked_areas: vec![0],
            overlays: vec![],
            group: None,
        };
        let mut out = ProcessedTile {
            key: TileKey { x: 0, y: 0 },
            shapes: Vec::new(),
            stats: TileStats::default(),
            road_surfaces: Vec::new(),
            bridge_groups: Vec::new(),
            building_parts: Vec::new(),
            fences: Vec::new(),
            debug_area_claims: Vec::new(),
            debug_area_links: Vec::new(),
        };
        process_lanes(&ctx, &road, std::slice::from_ref(&area), &mut out);
        let lane_quads: Vec<&[V; 4]> = out
            .shapes
            .iter()
            .filter(|s| s.layer == Layer::Lane)
            .flat_map(|s| match &s.kind {
                ShapeKind::Quads { quads } => quads.iter().collect::<Vec<_>>(),
                _ => vec![],
            })
            .collect();
        assert!(!lane_quads.is_empty(), "no lane strips emitted");
        // the lane strips must cover the surface down to the bottom edge
        // everywhere — also where the road is much wider on the left (the
        // oneway boundaries interpolate between the two edges per sample)
        for x in [3.0, 4.0, 5.5, 7.0, 7.9] {
            let p = V::new(x, 0.02);
            assert!(
                lane_quads.iter().any(|q| in_quad(p, q)),
                "bottom edge point ({x}, 0.02) not covered by any lane strip"
            );
        }
    }

    #[test]
    fn lane_boundary_offsets_span() {
        // n+1 boundaries: uniform lane+divider steps, then the road edge at
        // exactly total_w (n lane widths + (n-1) dividers)
        let offs = lane_boundary_offsets(7.0, 2, 0.12);
        assert_eq!(offs.len(), 3);
        assert_eq!(offs[0], 0.0);
        assert!((offs[1] - 3.56).abs() < 1e-9);
        assert!((offs[2] - 7.0).abs() < 1e-9, "outermost boundary must be at the road edge: {}", offs[2]);
        assert_eq!(lane_boundary_offsets(5.0, 0, 0.12), vec![0.0]);
        // single lane: the one boundary is the full group width
        assert!((lane_boundary_offsets(5.0, 1, 0.12)[1] - 5.0).abs() < 1e-9);
        let _ = parse_int("2").unwrap();
    }

    #[test]
    fn bidirectional_no_degenerate_center_lane() {
        use super::super::model::Road;
        use crate::osm::model::{NodeStore, OsmData};
        use crate::process::shape::{ProcessedTile, TileStats};
        use crate::process::ShapeKind;
        use crate::tile::TileKey;
        use std::collections::HashMap;

        let data = OsmData {
            nodes: NodeStore::new(vec![]),
            node_tags: HashMap::new(),
            ways: vec![],
            rels: vec![],
            boundaries: vec![],
            bounds: None,
        };
        let ctx = Ctx {
            data: &data,
            country: Country::De,
            ox: 0.0,
            oy: 0.0,
        };
        // plain bidirectional residential road (1 lane per direction) on its
        // extruded surface: center line y=0 from x=-1..11 (extending past the
        // surface so the ends are clipped cleanly), surface x=0..10, y=-3..3
        // (wider than the lane span y=-2..2 so no quad lies on an edge)
        let surface = vec![
            V::new(0.0, -3.0),
            V::new(10.0, -3.0),
            V::new(10.0, 3.0),
            V::new(0.0, 3.0),
            V::new(0.0, -3.0),
        ];
        let center = vec![V::new(-1.0, 0.0), V::new(11.0, 0.0)];
        let road = Road {
            id: 1,
            pts: center.clone(),
            node_ids: vec![],
            tags: tags(&[("highway", "secondary"), ("lanes", "2")]),
            class: crate::osm::HighwayClass::Secondary,
            surface: Some(surface.clone()),
            surface_holes: vec![],
            surface_bbox: ring_bbox(&surface),
            center: Some(center.clone()),
            area_idx: None,
            junction: false,
            layer: 0.0,
            oneway: 0,
            lanes_fwd: 1,
            lanes_bwd: 1,
            width: 4.0,
            bbox: ring_bbox(&center),
            corr_areas: vec![],
            linked_areas: vec![],
            overlays: vec![],
            group: None,
        };
        let mut out = ProcessedTile {
            key: TileKey { x: 0, y: 0 },
            shapes: Vec::new(),
            stats: TileStats::default(),
            road_surfaces: Vec::new(),
            bridge_groups: Vec::new(),
            building_parts: Vec::new(),
            fences: Vec::new(),
            debug_area_claims: Vec::new(),
            debug_area_links: Vec::new(),
        };
        process_lanes(&ctx, &road, &[], &mut out);

        // exactly the two real lanes — the zero-width strip between the
        // +0.0/-0.0 center boundaries must not be emitted
        assert_eq!(out.stats.lanes, 2, "stats: {:?}", out.stats);
        let lane_quads: Vec<&[V; 4]> = out
            .shapes
            .iter()
            .filter(|s| s.layer == Layer::Lane)
            .flat_map(|s| match &s.kind {
                ShapeKind::Quads { quads } => quads.iter().collect::<Vec<_>>(),
                _ => vec![],
            })
            .collect();
        assert!(!lane_quads.is_empty(), "no lane strips emitted");
        for q in &lane_quads {
            // shoelace area — every emitted lane quad must have real area
            let area = (0..4)
                .map(|i| {
                    let a = q[i];
                    let b = q[(i + 1) % 4];
                    a.x * b.y - b.x * a.y
                })
                .sum::<f64>()
                .abs()
                / 2.0;
            assert!(area > 1e-9, "degenerate zero-area lane quad: {q:?}");
        }
        // the solid center line between the two directions still emits
        assert_eq!(out.stats.dividers, 1, "stats: {:?}", out.stats);
    }

    #[test]
    fn bidirectional_multi_lane_no_double_center_line() {
        // 2 backward + 1 forward lanes: the backward internal divider (dashed)
        // and the center line (solid) must not overlap. Before the fix, the
        // divider loop emitted a dashed line at the degenerate center pair
        // (bounds[k].offset == bounds[k+1].offset == 0) in addition to the solid
        // center line, so two markings stacked on the same curve.
        use super::super::model::Road;
        use crate::osm::model::{NodeStore, OsmData};
        use crate::process::shape::{ProcessedTile, TileStats};
        use crate::tile::TileKey;
        use std::collections::HashMap;

        let data = OsmData {
            nodes: NodeStore::new(vec![]),
            node_tags: HashMap::new(),
            ways: vec![],
            rels: vec![],
            boundaries: vec![],
            bounds: None,
        };
        let ctx = Ctx {
            data: &data,
            country: Country::De,
            ox: 0.0,
            oy: 0.0,
        };
        let surface = vec![
            V::new(0.0, -5.0),
            V::new(10.0, -5.0),
            V::new(10.0, 5.0),
            V::new(0.0, 5.0),
            V::new(0.0, -5.0),
        ];
        let center = vec![V::new(-1.0, 0.0), V::new(11.0, 0.0)];
        let road = Road {
            id: 1,
            pts: center.clone(),
            node_ids: vec![],
            tags: tags(&[("highway", "secondary"), ("lanes", "3"), ("lanes:forward", "1"), ("lanes:backward", "2")]),
            class: crate::osm::HighwayClass::Secondary,
            surface: Some(surface.clone()),
            surface_holes: vec![],
            surface_bbox: ring_bbox(&surface),
            center: Some(center.clone()),
            area_idx: None,
            junction: false,
            layer: 0.0,
            oneway: 0,
            lanes_fwd: 1,
            lanes_bwd: 2,
            width: 8.0,
            bbox: ring_bbox(&center),
            corr_areas: vec![],
            linked_areas: vec![],
            overlays: vec![],
            group: None,
        };
        let mut out = ProcessedTile {
            key: TileKey { x: 0, y: 0 },
            shapes: Vec::new(),
            stats: TileStats::default(),
            road_surfaces: Vec::new(),
            bridge_groups: Vec::new(),
            building_parts: Vec::new(),
            fences: Vec::new(),
            debug_area_claims: Vec::new(),
            debug_area_links: Vec::new(),
        };
        process_lanes(&ctx, &road, &[], &mut out);

        // 3 lane strips (2 backward + 1 forward), no degenerate center strip
        assert_eq!(out.stats.lanes, 3, "stats: {:?}", out.stats);
        // Exactly 2 dividers: 1 dashed (between the 2 backward lanes) + 1 solid
        // (center line). The bug emitted 3: an extra dashed at the center.
        assert_eq!(out.stats.dividers, 2, "stats: {:?}", out.stats);
    }
}
