//! Turn-arrow geometry (Zeichen 297 Richtungspfeile / Zeichen 214-10
//! branching arrows): quads for `turn:lanes*` values along the lane
//! mid-curves of a road. Called from [`super::lanes::process_lanes`].

use super::lanes::Bound;
use super::{clip_quads_to_surface, z_off_of, Area, ProcessedTile, Road, Shape};
use crate::geom::*;
use crate::layers::{self, Layer};
use crate::osm::model::tag;

/// Rotate unit vector `a` by `angle` radians toward the left normal
/// (`side` = +1 left, -1 right).
fn rot_side(a: V, n: V, side: f64, angle: f64) -> V {
    a.scale(angle.cos()) + n.scale(side * angle.sin())
}

/// Render scale for turn arrows: drawn 15% smaller than the standard Zeichen
/// 297 glyph so they fit narrow (e.g. squeezed area) lanes and stay legible.
const ARROW_SCALE: f64 = 0.85;

/// Arrow dimensions (length, shaft half-width, head half-width, head length,
/// bend) after the render scale.
fn arrow_dims() -> (f64, f64, f64, f64, f64) {
    (
        crate::defaults::ARROW_LEN_DE * ARROW_SCALE,
        crate::defaults::ARROW_SHAFT_W_DE / 2.0 * ARROW_SCALE,
        crate::defaults::ARROW_HEAD_W_DE / 2.0 * ARROW_SCALE,
        crate::defaults::ARROW_HEAD_LEN_DE * ARROW_SCALE,
        crate::defaults::ARROW_BEND_DE * ARROW_SCALE,
    )
}

/// Direction of a bent turn indication as (side, angle from the lane axis):
/// `left`/`right` a 90° bend, `slight_*` 45°, `sharp_*` 135°,
/// `merge_to_*` a 45° diagonal (Verschwenkungspfeil). None for
/// non-directional values (`through`, `reverse`, ...).
fn turn_side_angle(turn: &str) -> Option<(f64, f64)> {
    match turn {
        "left" => Some((1.0, std::f64::consts::FRAC_PI_2)),
        "right" => Some((-1.0, std::f64::consts::FRAC_PI_2)),
        "slight_left" | "merge_to_left" => Some((1.0, std::f64::consts::FRAC_PI_4)),
        "slight_right" | "merge_to_right" => Some((-1.0, std::f64::consts::FRAC_PI_4)),
        "sharp_left" => Some((1.0, 3.0 * std::f64::consts::FRAC_PI_4)),
        "sharp_right" => Some((-1.0, 3.0 * std::f64::consts::FRAC_PI_4)),
        _ => None,
    }
}

/// Rectangular strip quad between two centerline points with half-width w.
fn arrow_strip(c0: V, c1: V, w: f64) -> [V; 4] {
    let d = c1 - c0;
    let len = d.norm();
    if len < 1e-6 {
        return [c0, c0, c0, c0];
    }
    let dir = d.scale(1.0 / len);
    let nn = left_normal(dir).scale(w);
    [(c0 + nn), (c1 + nn), (c1 - nn), (c0 - nn)]
}

/// Triangular arrow head: base of half-width `head_half_width` perpendicular to `dir` at
/// `base`, tip `head_len` further along `dir`.
fn arrow_head(base: V, dir: V, head_half_width: f64, head_len: f64) -> [V; 4] {
    let perp = left_normal(dir);
    let tip = base + dir.scale(head_len);
    [(base + perp.scale(head_half_width)), (base - perp.scale(head_half_width)), tip, tip]
}

/// Build the quads of a German turn arrow (Zeichen 297 Pfeilmarkierung /
/// Richtungspfeil): a rectangular shaft with a triangular head. The head
/// direction follows the OSM `turn` value (as in the standard lane-icon
/// glyphs): `through` straight ahead, `slight_*` a 45° diagonal, `left` /
/// `right` a 90° bend, `sharp_*` a 135° bend (head pointing back-sideways),
/// `merge_to_*` a single diagonal straight arrow (Verschwenkungspfeil,
/// Zeichen 297.1, 45°), `reverse` a U-turn arrow. `a` is the lane direction
/// unit vector at `p` (the arrow center).
///
/// Bent arrows (`left`/`right`/`slight_*`/`sharp_*`) curve smoothly: the
/// shaft runs into a circular arc that turns by the bend angle (no kink at
/// the corner), and the head sits at the arc's end pointing along the exit
/// direction.
fn arrow_quads(p: V, a: V, turn: &str) -> Vec<[V; 4]> {
    let (length, shaft_half_width, head_half_width, head_len, bend) = arrow_dims();
    let n = left_normal(a);
    match turn_side_angle(turn) {
        // Verschwenkungspfeil (Zeichen 297.1): one straight arrow at 45°
        Some((side, angle)) if matches!(turn, "merge_to_left" | "merge_to_right") => {
            let dir = rot_side(a, n, side, angle);
            let tail = p - dir.scale(length / 2.0);
            let hb = p + dir.scale(length / 2.0 - head_len);
            vec![arrow_strip(tail, hb, shaft_half_width), arrow_head(hb, dir, head_half_width, head_len)]
        }
        // Bent arrows (`left`/`right`/`slight_*`/`sharp_*`) curve smoothly:
        // the shaft runs into a circular arc that turns by the bend angle (no
        // kink at the corner), and the head sits at the arc's end pointing
        // along the exit direction.
        Some((side, angle)) => {
            let dir = rot_side(a, n, side, angle);
            // circular arc from the shaft end (tangent `a`) to the exit
            // direction `dir`; radius chosen so the arc displaces sideways
            // by `bend`
            let r = bend / (1.0 - angle.cos()).max(1e-6);
            let arc_fwd = r * angle.sin();
            let c0 = p - a.scale(length / 2.0);
            let c1 = p + a.scale(length / 2.0 - head_len - arc_fwd);
            let mut line = vec![c0, c1];
            // sample the arc so consecutive strip segments are nearly
            // collinear — the bend looks smooth, not kinked
            let steps = 6;
            for i in 1..=steps {
                let phi = angle * i as f64 / steps as f64;
                line.push(
                    (c1 + a.scale(r * phi.sin()))
                        + n.scale(side * r * (1.0 - phi.cos())),
                );
            }
            let end = match line.last() {
                Some(&e) => e,
                None => {
                    crate::diag::error("arrow_quads: bent-arrow arc line is empty; using the arc start");
                    c1
                }
            };
            let mut quads: Vec<[V; 4]> = line
                .windows(2)
                .map(|w| arrow_strip(w[0], w[1], shaft_half_width))
                .collect();
            quads.push(arrow_head(end, dir, head_half_width, head_len));
            quads
        }
        None if matches!(turn, "reverse" | "uturn") => {
            // U-turn: arrow pointing back along the lane
            let base = p - a.scale(length / 2.0 - head_len);
            let tail = p + a.scale(length / 2.0);
            vec![arrow_strip(tail, base, shaft_half_width), arrow_head(base, a.scale(-1.0), head_half_width, head_len)]
        }
        _ => {
            // straight arrow: shaft + triangular head
            let tail = p - a.scale(length / 2.0);
            let hb = p + a.scale(length / 2.0 - head_len);
            vec![arrow_strip(tail, hb, shaft_half_width), arrow_head(hb, a, head_half_width, head_len)]
        }
    }
}

/// One branching arrow for a multi-direction lane (`through;left`,
/// `left;right`, ... — Zeichen 214-10 style "Geradeaus oder links", and for
/// `left;right` a single fork to both sides): ONE arrow, never side-by-side
/// arrows that overlap. With `through` among the parts it is a straight
/// shaft with a straight head plus one branch per additional direction;
/// without `through` (`left;right`) it is a shaft that forks into one branch
/// per direction. Each branch leaves the shaft at 45°, starting
/// `branch_drop` *below* the head base (further away from the top), so the
/// heads stay separate and remain visible; the diagonal branches also keep
/// the arrow narrow enough to fit the lane (a perpendicular branch would
/// run past the road edge and get cropped).
fn combined_arrow_quads(p: V, a: V, parts: &[String]) -> Vec<[V; 4]> {
    let (length, shaft_half_width, head_half_width, head_len, bend) = arrow_dims();
    let n = left_normal(a);
    let tail = p - a.scale(length / 2.0);
    // how far below the head base a branch leaves the shaft
    let branch_drop = (head_len + bend) * 0.75;
    let c1 = p + a.scale(length / 2.0 - head_len - branch_drop);
    let mut quads = Vec::new();
    if parts.iter().any(|tn| tn == "through") {
        // straight shaft + straight head
        let hb = p + a.scale(length / 2.0 - head_len);
        quads.push(arrow_strip(tail, hb, shaft_half_width));
        quads.push(arrow_head(hb, a, head_half_width, head_len));
    } else {
        // no `through`: the shaft ends at the fork point (no straight head)
        quads.push(arrow_strip(tail, c1, shaft_half_width));
    }
    for tn in parts {
        if tn == "through" {
            continue;
        }
        let Some((side, _angle)) = turn_side_angle(tn) else {
            continue;
        };
        // branch at a fixed 45° diagonal toward the turn side
        let dir = rot_side(a, n, side, std::f64::consts::FRAC_PI_4);
        let c2 = c1 + dir.scale(bend);
        quads.push(arrow_strip(c1, c2, shaft_half_width));
        quads.push(arrow_head(c2, dir, head_half_width, head_len));
    }
    quads
}

/// Split turn:lanes entries into individual arrow indications: split on `;` for
/// combinations within one lane, drop empty and `none` entries (a `none` lane
/// gets no arrow).
fn arrow_parts(turns: &[String]) -> Vec<String> {
    turns
        .iter()
        .flat_map(|t| t.split(';'))
        .map(|p| p.trim())
        .filter(|p| !p.is_empty() && *p != "none")
        .map(|p| p.to_string())
        .collect()
}

/// Parse turn:lanes tags into forward and backward turn lists.
/// Returns (fwd_turns, bwd_turns). Plain `turn:lanes` on a bidirectional road
/// applies to both directions; on a oneway it applies to the travel direction.
pub(crate) fn parse_turn_lanes(r: &Road) -> (Vec<String>, Vec<String>) {
    let t = &r.tags;
    let parse = |value: &str| -> Vec<String> {
        value.split('|').map(|x| x.trim().to_string()).collect()
    };
    let fwd_turns: Vec<String> = tag(t, "turn:lanes:forward")
        .or_else(|| tag(t, "turn:lanes"))
        .map_or_default(parse);
    let bwd_turns: Vec<String> = tag(t, "turn:lanes:backward")
        .or_else(|| if r.oneway == 0 { tag(t, "turn:lanes") } else { None })
        .map_or_default(parse);
    (fwd_turns, bwd_turns)
}

/// Classify lane indices (between consecutive boundary curves) into forward
/// and backward travel direction groups. Skips the degenerate center lane
/// (both boundaries at offset 0, where the direction changes).
pub(crate) fn classify_lanes(curves: &[Vec<V>], bounds: &[Bound]) -> (Vec<usize>, Vec<usize>) {
    let nlanes = curves.len().saturating_sub(1);
    let mut fwd_lanes: Vec<usize> = Vec::new();
    let mut bwd_lanes: Vec<usize> = Vec::new();
    for k in 0..nlanes {
        if bounds.get(k + 1).is_some_and(|b| b.direction_sign != bounds[k].direction_sign) {
            continue;
        }
        if bounds[k].direction_sign == 1 {
            fwd_lanes.push(k);
        } else {
            bwd_lanes.push(k);
        }
    }
    (fwd_lanes, bwd_lanes)
}

/// Lane mid-curve between two consecutive boundary curves.
pub(crate) fn lane_mid_curve(curves: &[Vec<V>], k: usize) -> Vec<V> {
    curves[k]
        .iter()
        .zip(curves[k + 1].iter())
        .map(|(a, b)| a.lerp(b, 0.5))
        .collect()
}

/// Generate arrow quads at all arrow positions along a lane mid-curve.
/// Returns one quad vector per arrow position (before surface clipping).
/// Arrow spacing is 10 m starting at `arrow_len` from the curve start.
///
/// When `range` is Some((start, end)), only arrows whose center position
/// falls within [start, end] are generated. The 10 m phase is preserved:
/// arrows stay at global positions `arrow_len + k*10`, so arrows on adjacent
/// members of a virtual group remain aligned across the member boundary.
pub(crate) fn generate_arrow_quads_for_lane(
    mid: &[V],
    dir_sign: f64,
    turns: &[String],
    range: Option<(f64, f64)>,
) -> Vec<Vec<[V; 4]>> {
    let mut result = Vec::new();
    if mid.len() < 2 || turns.is_empty() {
        return result;
    }
    let (arrow_len, ..) = arrow_dims();
    let arclengths = cumulative_arclengths(mid);
    let Some(&total) = arclengths.last() else {
        crate::diag::error("arrow markings: no arc lengths for a mid line with >= 2 points");
        return result;
    };
    let (range_start, range_end) = range.unwrap_or((0.0, total));
    let range_end = range_end.min(total);
    if range_start >= range_end {
        return result;
    }
    // Find the first arrow position >= range_start that stays on the global
    // 10 m grid (arrow_len + k*10).
    let mut d = arrow_len;
    if d < range_start {
        let k = ((range_start - arrow_len) / 10.0).ceil() as i64;
        d = arrow_len + (k.max(0) as f64) * 10.0;
    }
    while d < range_end {
        let seg = sample_range(mid, &arclengths, (d - arrow_len / 2.0).max(0.0), (d + arrow_len / 2.0).min(total));
        if seg.len() >= 2 {
            let i = seg.len() / 2;
            let tan = tangent_at(&seg, i);
            let a = tan.scale(dir_sign);
            let parts = arrow_parts(turns);
            if parts.len() > 1 {
                result.push(combined_arrow_quads(seg[i], a, &parts));
            } else if let Some(tn) = parts.first() {
                result.push(arrow_quads(seg[i], a, tn.as_str()));
            }
        }
        d += 10.0;
    }
    result
}

/// Iterate over all (lane_index, dir_sign, turns) triples for arrow emission,
/// applying the driver-perspective ordering of turn:lanes entries.
pub(crate) fn for_each_lane_arrows(
    r: &Road,
    curves: &[Vec<V>],
    bounds: &[Bound],
    mut f: impl FnMut(usize, f64, &[String]),
) {
    let (fwd_turns, bwd_turns) = parse_turn_lanes(r);
    if fwd_turns.is_empty() && bwd_turns.is_empty() {
        return;
    }
    let (fwd_lanes, bwd_lanes) = classify_lanes(curves, bounds);

    // Forward lanes: driver's leftmost = first in code order.
    for (i, &k) in fwd_lanes.iter().enumerate() {
        if i < fwd_turns.len() {
            f(k, 1.0, std::slice::from_ref(&fwd_turns[i]));
        }
    }

    // Backward lanes: driver's leftmost = LAST in code order.
    // For oneway=-1 all lanes are backward and the turn:lanes tag (collected
    // into fwd_turns) describes that single travel direction.
    let bwd_source: &[String] = if r.oneway == -1 { &fwd_turns } else { &bwd_turns };
    for (i, &k) in bwd_lanes.iter().rev().enumerate() {
        if i < bwd_source.len() {
            f(k, -1.0, std::slice::from_ref(&bwd_source[i]));
        }
    }
}

pub(crate) fn process_arrows(
    r: &Road,
    curves: &[Vec<V>],
    areas: &[Area],
    bounds: &[Bound],
    out: &mut ProcessedTile,
) {
    let src_nodes = r.src_nodes_for(areas);
    let style = layers::colors::MARKING;

    for_each_lane_arrows(r, curves, bounds, |k, dir_sign, turns| {
        let mid = lane_mid_curve(curves, k);
        for quads in generate_arrow_quads_for_lane(&mid, dir_sign, turns, None) {
            let quads = clip_quads_to_surface(quads, r, areas);
            if !quads.is_empty() {
                out.shapes.push(Shape::quads(Layer::LaneDivider, z_off_of(r.layer), style, quads).with_src_nodes(src_nodes.clone()));
                out.stats.arrows += 1;
            }
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn arrow_parts_skip_none() {
        let turns: Vec<String> = ["none", "through", "through", "none"]
            .iter()
            .map(|turn| turn.to_string())
            .collect();
        assert_eq!(arrow_parts(&turns), vec!["through", "through"]);
        let turns: Vec<String> = vec!["left;through;right".to_string(), "none".to_string()];
        assert_eq!(arrow_parts(&turns), vec!["left", "through", "right"]);
        let turns: Vec<String> = vec!["none".to_string()];
        assert!(arrow_parts(&turns).is_empty());
    }


    #[test]
    fn arrow_glyph_shapes() {
        let p = V::new(0.0, 0.0);
        let a = V::new(1.0, 0.0); // travel direction +x; left normal = +y
        let (length, _s, _hw, head_len, bend) = arrow_dims();
        // arrows render 15% smaller than the standard glyph
        assert!((length - crate::defaults::ARROW_LEN_DE * 0.85).abs() < 1e-12);
        // helper: the arrow tip = the quad vertex farthest from the shaft tail
        // (the duplicated tip vertex of the head triangle)
        let tip_of = |quads: &[[V; 4]]| -> V {
            // tip appears twice (degenerate triangle); find the vertex that
            // occurs exactly twice
            let mut counts: Vec<(V, usize)> = Vec::new();
            for q in quads {
                for v in q {
                    match counts.iter_mut().find(|(c, _)| (c - *v).norm() < 1e-9) {
                        Some(e) => e.1 += 1,
                        None => counts.push((*v, 1)),
                    }
                }
            }
            counts
                .into_iter()
                .filter(|(_, c)| *c >= 2)
                .map(|(v, _)| v)
                .max_by(|x, y| (x - p).norm().total_cmp(&(y - p).norm()))
                .unwrap()
        };
        // straight: tip dead ahead
        let q = arrow_quads(p, a, "through");
        let tip = tip_of(&q);
        assert!((tip.x - length / 2.0).abs() < 1e-9 && tip.y.abs() < 1e-9, "through tip {tip:?}");
        // left: 90° bend, tip to the left (+y) of the lane axis
        let q = arrow_quads(p, a, "left");
        let tip = tip_of(&q);
        assert!(tip.y > 0.5 && tip.x < length / 2.0, "left tip {tip:?}");
        // right: tip to the right (-y)
        let q = arrow_quads(p, a, "right");
        let tip = tip_of(&q);
        assert!(tip.y < -0.5 && tip.x < length / 2.0, "right tip {tip:?}");
        // slight_right: 45° diagonal — tip forward AND right
        let q = arrow_quads(p, a, "slight_right");
        let tip = tip_of(&q);
        assert!(tip.x > 0.3 && tip.y < -0.3, "slight_right tip {tip:?}");
        // slight_left: 45° forward-left
        let q = arrow_quads(p, a, "slight_left");
        let tip = tip_of(&q);
        assert!(tip.x > 0.3 && tip.y > 0.3, "slight_left tip {tip:?}");
        // sharp_left: 135° — head points back-left
        let q = arrow_quads(p, a, "sharp_left");
        let tip = tip_of(&q);
        assert!(tip.x < 0.3 && tip.y > 0.3, "sharp_left tip {tip:?}");
        // merge_to_right: single diagonal straight arrow (Verschwenkungspfeil),
        // tip at 45° right-forward at full arrow length
        let q = arrow_quads(p, a, "merge_to_right");
        let tip = tip_of(&q);
        let expect = length / 2.0 * std::f64::consts::FRAC_1_SQRT_2;
        assert!(
            (tip.x - expect).abs() < 1e-9 && (tip.y + expect).abs() < 1e-9,
            "merge_to_right tip {tip:?} expect ({expect},{expect})"
        );
        assert_eq!(q.len(), 2, "merge arrow is shaft + head only");
        // reverse: tip behind
        let q = arrow_quads(p, a, "reverse");
        let tip = tip_of(&q);
        assert!((tip.x + length / 2.0).abs() < 1e-9 && tip.y.abs() < 1e-9, "reverse tip {tip:?}");
        let _ = (head_len, bend);
    }


    #[test]
    fn bent_arrows_are_smooth_not_kinked() {
        // the bend must be a curve: consecutive shaft segments of a bent
        // arrow turn by a small, uniform angle — no single sharp corner
        for turn in ["slight_left", "slight_right", "left", "right", "sharp_left", "sharp_right"] {
            let p = V::new(0.0, 0.0);
            let a = V::new(1.0, 0.0);
            let q = arrow_quads(p, a, turn);
            // collect the strip segments (skip the head triangle: it has a
            // duplicated vertex)
            let mut segs: Vec<V> = Vec::new();
            for quad in &q {
                // head triangles have two identical vertices (the tip)
                if (quad[2] - quad[3]).norm() < 1e-9 {
                    continue;
                }
                // strip quads are [c0+n, c1+n, c1-n, c0-n]: q0->q1 is the
                // along-strip edge
                segs.push(normalize_or_zero(quad[1] - quad[0]));
            }
            let max_turn = segs
                .windows(2)
                .map(|w| w[0].dot(&w[1]).acos())
                .fold(0.0_f64, f64::max);
            assert!(
                max_turn < 0.6,
                "{turn}: kink in the bend (max segment turn {max_turn:.2} rad)"
            );
        }
    }


    #[test]
    fn combined_through_arrow_is_one_forked_arrow() {
        // through;left (Zeichen 214-10, "Geradeaus oder links"): ONE arrow —
        // straight shaft + straight head + one diagonal branch with its own
        // head, starting below the head base (further from the top)
        let p = V::new(0.0, 0.0);
        let a = V::new(1.0, 0.0); // travel +x, left normal = +y
        let (length, _s, _hw, head_len, bend) = arrow_dims();
        let parts = vec!["through".to_string(), "left".to_string()];
        let q = combined_arrow_quads(p, a, &parts);
        assert_eq!(q.len(), 4, "shaft + straight head + branch + branch head");
        let verts: Vec<V> = q.iter().flatten().copied().collect();
        // straight tip dead ahead
        assert!(
            verts.iter().any(|v| (v.x - length / 2.0).abs() < 1e-9 && v.y.abs() < 1e-9),
            "straight tip missing"
        );
        // branch: starts below the head base and leaves at 45°; its tip is
        // forward-left of the arrow center but clearly below the straight tip
        let drop = (head_len + bend) * 0.75;
        let c1x = length / 2.0 - head_len - drop;
        let s45 = std::f64::consts::FRAC_1_SQRT_2;
        let tipx = c1x + (bend + head_len) * s45;
        let tipy = (bend + head_len) * s45;
        assert!(
            verts.iter().any(|v| (v.x - tipx).abs() < 1e-9 && (v.y - tipy).abs() < 1e-9),
            "left branch tip missing (expected ({tipx:.3},{tipy:.3}))"
        );
        // the branch leaves the shaft below the head base (further from the
        // top), so the two heads do not merge
        assert!(c1x < length / 2.0 - head_len - 0.3, "branch starts at the head base");
        // through;left;right: one arrow with branches to both sides
        let parts = vec!["through".to_string(), "left".to_string(), "right".to_string()];
        let q = combined_arrow_quads(p, a, &parts);
        assert_eq!(q.len(), 6);
        let verts: Vec<V> = q.iter().flatten().copied().collect();
        assert!(verts.iter().any(|v| v.y > 0.5), "left branch");
        assert!(verts.iter().any(|v| v.y < -0.5), "right branch");
        // through alone stays the plain straight arrow
        let parts = vec!["through".to_string()];
        let q = combined_arrow_quads(p, a, &parts);
        assert_eq!(q.len(), 2);
    }


    #[test]
    fn left_right_is_one_branching_arrow() {
        // `left;right` (and `right;left`): ONE branching arrow — a shaft that
        // forks into one 45° branch with a head per side — not two
        // side-by-side arrows rendered partly over each other
        let p = V::new(0.0, 0.0);
        let a = V::new(1.0, 0.0); // travel +x, left normal = +y
        for parts in [
            vec!["left".to_string(), "right".to_string()],
            vec!["right".to_string(), "left".to_string()],
        ] {
            let q = combined_arrow_quads(p, a, &parts);
            // shaft + branch + branch head per part: 1 + 2*2 = 5 quads, no
            // straight head (no `through`)
            assert_eq!(q.len(), 5, "left;right must be one 5-quad fork, got {}", q.len());
            let verts: Vec<V> = q.iter().flatten().copied().collect();
            // both branch tips present, one to the left (+y) and one to the
            // right (-y) of the lane axis
            assert!(verts.iter().any(|v| v.y > 0.3), "left branch tip missing");
            assert!(verts.iter().any(|v| v.y < -0.3), "right branch tip missing");
            // no straight tip dead ahead (that would be a `through` head)
            let (length, ..) = arrow_dims();
            assert!(
                !verts.iter().any(|v| (v.x - length / 2.0).abs() < 1e-9 && v.y.abs() < 1e-9),
                "left;right must not have a straight head"
            );
            // the two branch heads stay separate: no vertex is shared between
            // the two head triangles (they must not merge into one blob)
            let heads = &q[1..];
            let head_tips = |qs: &[[V; 4]]| -> Vec<V> {
                let mut tips = Vec::new();
                for quad in qs {
                    if (quad[2] - quad[3]).norm() < 1e-9 {
                        tips.push(quad[2]);
                    }
                }
                tips
            };
            let tips = head_tips(heads);
            assert_eq!(tips.len(), 2, "two branch heads");
            assert!((tips[0] - tips[1]).norm() > 0.5, "branch heads overlap/merge");
        }
    }


    #[test]
    fn combined_branch_fits_a_narrow_lane() {
        // the forked through;right arrow must not run past the road edge in
        // a squeezed lane: its sideways extent stays well inside the lane
        let p = V::new(0.0, 0.0);
        let a = V::new(0.0, -1.0); // travel -y; right = -x
        let parts = vec!["through".to_string(), "right".to_string()];
        let q = combined_arrow_quads(p, a, &parts);
        let max_side = q
            .iter()
            .flatten()
            .map(|v| -v.x) // right of travel = -x
            .fold(0.0_f64, f64::max);
        assert!(
            max_side < 0.9,
            "combined through;right branch extends {max_side:.2} m sideways — cropped at the road edge"
        );
    }

}
