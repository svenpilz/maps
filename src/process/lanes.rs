//! Lane geometry: lane strips and dividers (dashed/solid) along the lane
//! boundary curves of a road. Turn arrows live in [`super::arrows`].

use super::{clip_quads_to_surface, z_off_of, Area, Ctx, ProcessedTile, Road, Shape};
use crate::geom::*;
use crate::layers::{self, Layer};
use crate::osm::model::tag;

/// Smooth a curve (limit curvature / zigzag).
fn smooth_curve(pts: &[V], win: usize) -> Vec<V> {
    let xs: Vec<f64> = pts.iter().map(|p| p.x).collect();
    let ys: Vec<f64> = pts.iter().map(|p| p.y).collect();
    let sx = moving_average(&xs, win);
    let sy = moving_average(&ys, win);
    sx.iter().zip(sy.iter()).map(|(&x, &y)| V::new(x, y)).collect()
}

pub(crate) fn process_lanes(ctx: &Ctx, r: &Road, areas: &[Area], out: &mut ProcessedTile) {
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

    // width profile: ray-cast from center-line to the surface boundary for
    // area roads; constant for extruded roads
    let mut w_left = vec![r.width / 2.0; samples.len()];
    let mut w_right = vec![r.width / 2.0; samples.len()];
    if r.area_idx.is_some() {
        // cast both rays against one precomputed edge list of the surface ring
        let edges = ring_edges(surface);
        for (i, p) in samples.iter().enumerate() {
            let t = tangent_at(&samples, i);
            let nl = left_normal(t);
            w_left[i] = ray_edges(*p, nl, &edges)
                .unwrap_or(r.width / 2.0)
                .clamp(0.3, 40.0);
            w_right[i] = ray_edges(*p, nl.scale(-1.0), &edges)
                .unwrap_or(r.width / 2.0)
                .clamp(0.3, 40.0);
        }
        // robust against local bulges/outliers: median filter, clamp to
        // percentiles, then smooth
        w_left = median_filter(&w_left, 9);
        w_right = median_filter(&w_right, 9);
        w_left = clamp_percentile(&w_left, 5.0, 95.0).0;
        w_right = clamp_percentile(&w_right, 5.0, 95.0).0;
        w_left = moving_average(&w_left, 9);
        w_right = moving_average(&w_right, 9);
        if r.junction {
            // features constant over a junction area
            let al = w_left.iter().sum::<f64>() / w_left.len() as f64;
            let ar = w_right.iter().sum::<f64>() / w_right.len() as f64;
            w_left.fill(al);
            w_right.fill(ar);
        }
    }

    let avg_left = w_left.iter().sum::<f64>() / w_left.len() as f64;
    let avg_right = w_right.iter().sum::<f64>() / w_right.len() as f64;

    // Build the ordered boundary list from left edge to right edge.
    // Offsets are along the left normal of travel direction (+ = left).
    let mut bounds: Vec<Bound> = Vec::new();

    let cum_bwd = lane_boundary_offsets(avg_left, r.lanes_bwd, div);
    let cum_fwd = lane_boundary_offsets(avg_right, r.lanes_fwd, div);

    if r.oneway == 0 {
        // backward group on the left [0, +left], forward group on the right
        for &off in cum_bwd.iter().rev() {
            bounds.push(Bound {
                off,
                left_side: true,
                frac: None,
                dir: -1,
            });
        }
        for &off in &cum_fwd {
            bounds.push(Bound {
                off: -off,
                left_side: false,
                frac: None,
                dir: 1,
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
                off: -avg_right + frac * total_avg,
                left_side: true,
                frac: Some(frac),
                dir: r.oneway,
            });
        }
    }
    // sort left (positive) to right (negative)
    bounds.sort_by(|a, b| b.off.total_cmp(&a.off));

    // Build boundary curves, scaling base offset by the per-sample width ratio.
    let curves: Vec<Vec<V>> = bounds
        .iter()
        .map(|b| {
            let pts: Vec<V> = samples
                .iter()
                .enumerate()
                .map(|(i, p)| {
                    let t = tangent_at(&samples, i);
                    let nl = left_normal(t);
                    let o = if let Some(frac) = b.frac {
                        // oneway: interpolate between right edge and left edge
                        -w_right[i] + frac * (w_left[i] + w_right[i])
                    } else {
                        let (w, avg) = if b.left_side {
                            (w_left[i], avg_left)
                        } else {
                            (-w_right[i], -avg_right)
                        };
                        if avg.abs() > 1e-9 { b.off * (w / avg) } else { b.off }
                    };
                    p + nl.scale(o)
                })
                .collect();
            smooth_curve(&pts, 5)
        })
        .collect();

    // lane strips (each lane an individual object)
    for k in 0..curves.len().saturating_sub(1) {
        let quads = strip_quads(&curves[k], &curves[k + 1]);
        if quads.is_empty() {
            continue;
        }
        let quads = clip_quads_to_surface(quads4(quads), r, areas);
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
        ));
        out.stats.lanes += 1;
    }

    // dividers / center line — skipped inside junctions (only crossings
    // there). Markings are assumed when there is no `lane_markings=*` tag and
    // there are explicit lanes or turn:lanes (lane_markings=yes); only an
    // explicit `lane_markings=no` disables them — never just because parking
    // lanes imply extra width.
    if !r.junction && lane_markings_enabled(&r.tags) {
        let marking = layers::colors::MARKING;
        let (dash_len, dash_gap) = ctx.country.dash_for(r.class, r.junction);
        for k in 1..curves.len().saturating_sub(1) {
            let dir_a = bounds[k - 1].dir;
            let dir_b = bounds[k].dir;
            let curve = &curves[k];
            if dir_a == dir_b {
                // same direction: dashed divider if that direction has >1 lane
                let n_side = if dir_a == 1 { r.lanes_fwd } else { r.lanes_bwd };
                if n_side > 1 {
                    let quads = curve_quads(curve, surface, &r.surface_holes, |p| {
                        dash_quads(p, div, dash_len, dash_gap)
                    });
                    let quads = clip_quads_to_surface(quads, r, areas);
                    if !quads.is_empty() {
                        out.shapes.push(Shape::quads(Layer::LaneDivider, z_off_of(r.layer), marking, quads));
                        out.stats.dividers += 1;
                    }
                }
            } else {
                // direction change: solid center line
                let cw = ctx.country.center_line_width();
                let quads = curve_quads(curve, surface, &r.surface_holes, |p| ribbon_quads(p, cw));
                let quads = clip_quads_to_surface(quads, r, areas);
                if !quads.is_empty() {
                    out.shapes.push(Shape::quads(Layer::LaneDivider, z_off_of(r.layer), marking, quads));
                    out.stats.dividers += 1;
                }
            }
        }
        super::arrows::process_arrows(r, &curves, areas, &bounds, out);
    }
}

/// Build marking quads along a curve *clipped by the road surface polygon*:
/// the curve is cut at the polygon boundary (so markings never leave the
/// road surface); only the FIRST inside run is used — a marking that leaves
/// the road geometry stops there and does not continue where the curve
/// would re-enter — then `f` turns the part into quads (dashes/ribbon).
fn curve_quads<F>(curve: &[V], surface: &[V], holes: &[Vec<V>], f: F) -> Vec<[V; 4]>
where
    F: Fn(&[V]) -> Vec<(V, V, V, V)>,
{
    let mut out = Vec::new();
    for part in clip_polyline_to_poly_first(curve, surface, holes) {
        if part.len() >= 2 {
            out.extend(quads4(f(&part)));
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
pub(crate) fn lane_markings_enabled(t: &osmpbfreader::Tags) -> bool {
    if tag(t, "lane_markings") == Some("no") {
        return false;
    }
    super::tags::LANE_KEYS.iter().any(|k| tag(t, k).is_some())
}

/// A lane boundary between two lanes (or road edge).
#[derive(Clone)]
pub(crate) struct Bound {
    pub off: f64,       // offset at average width (along left normal)
    pub left_side: bool,
    /// oneway full-width boundaries: fraction from the right edge to the left
    /// edge (per-sample interpolation between -w_right and +w_left)
    pub frac: Option<f64>,
    pub dir: i8,        // direction of the lane to the right of this boundary
}

/// Cumulative boundary offsets (meters from group start) for n lanes with
/// dividers of width `div` between them.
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
        if k < n {
            acc += lw + div;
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
            tags: tags(&[("area:highway", "residential")]),
            node_ids: vec![],
            way_id: None,
            corresponding: vec![],
            best: None,
            center: None,
            bb: ring_bbox(&surface),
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
            center: Some(center.clone()),
            area_idx: Some(0),
            junction: false,
            layer: 0.0,
            oneway: 1,
            lanes_fwd: 2,
            lanes_bwd: 0,
            width: 4.0,
            bb: ring_bbox(&center),
            corr_areas: vec![0],
            overlays: vec![],
        };
        let mut out = ProcessedTile {
            key: TileKey { x: 0, y: 0 },
            shapes: Vec::new(),
            stats: TileStats::default(),
            road_surfaces: Vec::new(),
            debug_area_claims: Vec::new(),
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
        // n+1 boundaries at uniform spacing lw+div, starting at 0
        let offs = lane_boundary_offsets(7.0, 2, 0.12);
        assert_eq!(offs.len(), 3);
        assert_eq!(offs[0], 0.0);
        let step = (7.0 - 0.12) / 2.0 + 0.12;
        assert!((offs[1] - step).abs() < 1e-9);
        assert!((offs[2] - 2.0 * step).abs() < 1e-9);
        assert_eq!(lane_boundary_offsets(5.0, 0, 0.12), vec![0.0]);
        let _ = parse_int("2").unwrap();
    }
}
