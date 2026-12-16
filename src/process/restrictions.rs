//! `road_marking=restriction` areas (Sperrfläche, Zeichen 298/299): rendered
//! as marking quads clipped to the area polygon — diagonal white stripes
//! (`pattern=stripes`, cf. the Sperrfläche sign) or zigzag lines
//! (`pattern=zigzag`). `area:highway=prohibited` areas are handled the same
//! way (stripes unless a `pattern` tag says otherwise): no filled polygon, the
//! ground (road) shows between the marking lines.

use super::model::Objects;
use super::shape::{z_off_of, ProcessedTile, Shape};
use super::tags::{layer_of, restriction_pattern, RestrictionPattern};
use crate::osm::class::HighwayClass;
use crate::geom::{left_normal, ring_bbox, ribbon_quads, ClipPolygon, V};
use crate::layers::{self, Layer};
use crate::osm::model::tag;

/// Stripe width / spacing of the diagonal hatch (Sperrfläche: 45° stripes,
/// roughly equal stripe and gap).
const STRIPE_WIDTH: f64 = 0.3;
const STRIPE_PERIOD: f64 = 0.6;
/// Zigzag line: amplitude / wavelength / line width / spacing between lines.
const ZIGZAG_AMP: f64 = 0.25;
const ZIGZAG_WAVE: f64 = 1.0;
const ZIGZAG_WIDTH: f64 = 0.12;
const ZIGZAG_SPACING: f64 = 0.8;

/// Projection range of the ring's bbox onto direction `d` and its normal:
/// (min, max) of the normal coordinate, (min, max) of the along-`d`
/// coordinate. None when the ring is empty.
fn bbox_proj(ring: &[V], d: V) -> Option<(f64, f64, f64, f64)> {
    let (mn, mx) = ring_bbox(ring)?;
    let n = left_normal(d);
    let corners = [
        V::new(mn.x, mn.y),
        V::new(mx.x, mn.y),
        V::new(mn.x, mx.y),
        V::new(mx.x, mx.y),
    ];
    let mut cmin = f64::INFINITY;
    let mut cmax = f64::NEG_INFINITY;
    let mut dmin = f64::INFINITY;
    let mut dmax = f64::NEG_INFINITY;
    for c in corners {
        cmin = cmin.min(c.dot(&n));
        cmax = cmax.max(c.dot(&n));
        dmin = dmin.min(c.dot(&d));
        dmax = dmax.max(c.dot(&d));
    }
    Some((cmin, cmax, dmin, dmax))
}

/// Diagonal hatch lines at `angle` across the polygon, clipped to it
/// (outer + holes), as ribbon quads of width `w`, spaced `period` apart
/// perpendicular to the line direction. The clip polygon is inflated once
/// and reused for all lines (ClipPolygon) instead of re-inflating per line.
fn hatch_quads(outer: &[V], holes: &[Vec<V>], angle: f64, w: f64, period: f64) -> Vec<[V; 4]> {
    let d = V::new(angle.cos(), angle.sin());
    let Some((cmin, cmax, dmin, dmax)) = bbox_proj(outer, d) else {
        return Vec::new();
    };
    let Some(clip) = ClipPolygon::new(outer, holes, 1e-4) else {
        return Vec::new();
    };
    let n = left_normal(d);
    // lines run along `d`: base at the along-coordinate center of the bbox,
    // half-length spanning the whole bbox (plus margin)
    let dmid = f64::midpoint(dmin, dmax);
    let l = (dmax - dmin) / 2.0 + 1.0;
    let mut quads: Vec<[V; 4]> = Vec::new();
    let mut c = cmin;
    while c <= cmax {
        let base = n.scale(c) + d.scale(dmid);
        let line = vec![(base - d.scale(l)), (base + d.scale(l))];
        for part in clip.clip_line(&line) {
            if part.len() >= 2 {
                quads.extend(ribbon_quads(&part, w));
            }
        }
        c += period;
    }
    quads
}

/// Zigzag lines across the polygon (for `pattern=zigzag`): parallel zigzag
/// polylines along the polygon bbox's longer axis, clipped to the polygon.
/// The clip polygon is inflated once and reused for all zigzag lines.
fn zigzag_quads(outer: &[V], holes: &[Vec<V>]) -> Vec<[V; 4]> {
    let Some((mn, mx)) = ring_bbox(outer) else {
        return Vec::new();
    };
    let Some(clip) = ClipPolygon::new(outer, holes, 1e-4) else {
        return Vec::new();
    };
    let size = V::new(mx.x - mn.x, mx.y - mn.y);
    // long axis of the bbox as the zigzag direction
    let d = if size.x >= size.y {
        V::new(1.0, 0.0)
    } else {
        V::new(0.0, 1.0)
    };
    let Some((cmin, cmax, dmin, dmax)) = bbox_proj(outer, d) else {
        return Vec::new();
    };
    let n = left_normal(d);
    // zigzag polylines run along `d`, centered on the bbox along-range
    let dmid = f64::midpoint(dmin, dmax);
    let l = (dmax - dmin) / 2.0 + 2.0 * ZIGZAG_AMP + ZIGZAG_WAVE;
    let mut quads: Vec<[V; 4]> = Vec::new();
    let mut c = cmin;
    while c <= cmax {
        // one zigzag polyline: alternating +/- amp every half wavelength
        let base = n.scale(c) + d.scale(dmid);
        let mut pts: Vec<V> = Vec::new();
        let mut t = -l;
        let mut up = true;
        while t <= l {
            pts.push((base + d.scale(t)) + n.scale(if up { ZIGZAG_AMP } else { -ZIGZAG_AMP }));
            t += ZIGZAG_WAVE / 2.0;
            up = !up;
        }
        for part in clip.clip_line(&pts) {
            if part.len() >= 2 {
                quads.extend(ribbon_quads(&part, ZIGZAG_WIDTH));
            }
        }
        c += ZIGZAG_SPACING;
    }
    quads
}

/// Marking quads of one restriction area, per its `pattern` tag.
pub(crate) fn restriction_quads(outer: &[V], holes: &[Vec<V>], t: &osmpbfreader::Tags) -> Vec<[V; 4]> {
    match restriction_pattern(t) {
        RestrictionPattern::Zigzag => zigzag_quads(outer, holes),
        // stripes (the default, also for any unknown pattern tag value)
        RestrictionPattern::Stripes => {
            hatch_quads(outer, holes, std::f64::consts::FRAC_PI_4, STRIPE_WIDTH, STRIPE_PERIOD)
        }
    }
}

/// Quantized vertex key (shared OSM nodes convert to identical f64 bits).
fn qkey(p: V) -> (u64, u64) {
    (p.x.to_bits(), p.y.to_bits())
}

/// Directed edge (qkey a -> qkey b) -> indices of the polygons carrying it.
type EdgeOwners = std::collections::HashMap<((u64, u64), (u64, u64)), Vec<usize>>;

/// All directed edges of the given rings, mapped to the indices of the
/// polygons carrying them. An edge shared by two polygons appears reversed
/// in the other — that is a "connected" boundary (no outline between the
/// two markings).
fn edge_owners(rings: &[&[V]]) -> EdgeOwners {
    let mut m: EdgeOwners = Default::default();
    for (pi, ring) in rings.iter().enumerate() {
        let n = ring.len();
        for i in 0..n {
            let a = ring[i];
            let b = ring[(i + 1) % n];
            if (a - b).norm() < 1e-9 {
                continue;
            }
            m.entry((qkey(a), qkey(b))).or_default().push(pi);
        }
    }
    m
}

/// White outline quads along the boundary edges of ring `idx` that are NOT
/// shared with another restriction polygon (where two marking polygons
/// touch, no line is drawn between them).
fn outline_quads(ring: &[V], idx: usize, owners: &EdgeOwners, w: f64) -> Vec<[V; 4]> {
    let n = ring.len();
    let mut quads = Vec::new();
    for i in 0..n {
        let a = ring[i];
        let b = ring[(i + 1) % n];
        if (a - b).norm() < 1e-9 {
            continue;
        }
        // connected to another polygon? the reverse edge exists in another ring
        let connected = owners
            .get(&(qkey(b), qkey(a)))
            .is_some_and(|ps| ps.iter().any(|&p| p != idx));
        if connected {
            continue;
        }
        quads.extend(ribbon_quads(&[a, b], w));
    }
    quads
}

/// Emit all restriction markings: `road_marking=restriction` polygons (ways and
/// multipolygon relations) plus every `area:highway=prohibited` area (which is
/// handled as a restriction marking with stripes unless tagged otherwise).
/// Each marking gets a white outline on the boundary edges that are not
/// connected to another restriction polygon.
pub(crate) fn emit_restrictions(ctx: &super::model::Ctx, objs: &Objects, out: &mut ProcessedTile) {
    // all restriction polygons (marking ways + prohibited areas) — for the
    // shared-edge ("connected") test of the outline
    let mut rings: Vec<&[V]> = Vec::new();
    for p in &objs.restrictions {
        rings.push(&p.outer);
    }
    for a in &objs.areas {
        if a.class == HighwayClass::Prohibited {
            rings.push(&a.outer);
        }
    }
    let owners = edge_owners(&rings);
    let outline_w = ctx.country.lane_line_width();
    let mut ring_idx = 0usize;

    let emit_one = |outer: &[V], holes: &[Vec<V>], t: &osmpbfreader::Tags, layer: f64, idx: usize, node_ids: &[i64], out: &mut ProcessedTile| {
        let quads = restriction_quads(outer, holes, t);
        if !quads.is_empty() {
            // marking color: the `colour` tag (white/red/yellow), else road-marking white
            let style = tag(t, "colour").and_then(layers::surface_colour).map_or(
                layers::colors::MARKING,
                |c| layers::Style::solid(c[0], c[1], c[2]),
            );
            out.shapes.push(Shape::quads(
                Layer::LaneDivider,
                z_off_of(layer),
                style,
                quads,
            ).with_src_nodes(node_ids.to_vec()));
            out.stats.restrictions += 1;
        }
        // white outline on the boundary edges not connected to other polygons
        let outline = outline_quads(outer, idx, &owners, outline_w);
        if !outline.is_empty() {
            out.shapes.push(Shape::quads(
                Layer::LaneDivider,
                z_off_of(layer),
                layers::colors::MARKING,
                outline,
            ).with_src_nodes(node_ids.to_vec()));
        }
    };
    for p in &objs.restrictions {
        let layer = layer_of(&p.tags);
        emit_one(&p.outer, &p.holes, &p.tags, layer, ring_idx, &p.node_ids, out);
        ring_idx += 1;
    }
    for a in &objs.areas {
        if a.class == HighwayClass::Prohibited {
            emit_one(&a.outer, &a.holes, &a.tags, a.layer, ring_idx, &a.node_ids, out);
            ring_idx += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::point_in_poly;
    use crate::osm::model::tag;
    use crate::testutil::tags;

    fn square() -> (Vec<V>, Vec<Vec<V>>) {
        let outer = vec![
            V::new(0.0, 0.0),
            V::new(10.0, 0.0),
            V::new(10.0, 10.0),
            V::new(0.0, 10.0),
        ];
        let mut hole = vec![
            V::new(4.0, 4.0),
            V::new(6.0, 4.0),
            V::new(6.0, 6.0),
            V::new(4.0, 6.0),
        ];
        hole.push(hole[0]); // holes are closed rings in the pipeline
        (outer, vec![hole])
    }

    #[test]
    fn stripes_hatch_inside_polygon_with_hole() {
        let (outer, holes) = square();
        let t = tags(&[("road_marking", "restriction"), ("pattern", "stripes")]);
        let q = restriction_quads(&outer, &holes, &t);
        assert!(q.len() >= 10, "expected a hatch, got {} quads", q.len());
        // every quad center lies inside the outer ring and outside the hole
        for quad in &q {
            let c = V::new(
                (quad[0].x + quad[1].x + quad[2].x + quad[3].x) / 4.0,
                (quad[0].y + quad[1].y + quad[2].y + quad[3].y) / 4.0,
            );
            assert!(point_in_poly(c, &outer, &[]), "stripe outside polygon: {c:?}");
            assert!(!point_in_poly(c, &holes[0], &[]), "stripe inside the hole: {c:?}");
        }
        // stripes run diagonally: quad long edges at 45°
        let q0 = q[0];
        let axis = q0[1] - q0[0];
        let ang = axis.y.atan2(axis.x).abs();
        assert!((ang - std::f64::consts::FRAC_PI_4).abs() < 0.01, "stripe angle {ang}");
    }

    #[test]
    fn zigzag_pattern_renders_lines() {
        let (outer, holes) = square();
        let t = tags(&[("road_marking", "restriction"), ("pattern", "zigzag")]);
        let q = restriction_quads(&outer, &holes, &t);
        assert!(q.len() >= 4, "expected zigzag lines, got {} quads", q.len());
        for quad in &q {
            let c = V::new(
                (quad[0].x + quad[1].x + quad[2].x + quad[3].x) / 4.0,
                (quad[0].y + quad[1].y + quad[2].y + quad[3].y) / 4.0,
            );
            // inside the outer ring (boundary lines may touch the edge) and
            // never inside the hole
            assert!(
                point_in_poly(c, &outer, &[]) || (c.x > -0.2 && c.y > -0.2 && c.x < 10.2 && c.y < 10.2),
                "zigzag outside polygon: {c:?}"
            );
            // (boundary-touching quads kept by the clip epsilon are fine)
            let d_hole = holes[0]
                .windows(2)
                .map(|w| crate::geom::point_seg_dist(c, w[0], w[1]))
                .fold(f64::MAX, f64::min);
            assert!(
                !point_in_poly(c, &holes[0], &[]) || d_hole < 0.15,
                "zigzag inside the hole: {c:?}"
            );
        }
    }

    #[test]
    fn pattern_defaults_to_stripes() {
        assert_eq!(restriction_pattern(&tags(&[("road_marking", "restriction")])), RestrictionPattern::Stripes);
        assert_eq!(restriction_pattern(&tags(&[("pattern", "zigzag")])), RestrictionPattern::Zigzag);
        let _ = tag;
    }

    #[test]
    fn outline_only_on_edges_not_connected_to_other_polygons() {
        // two adjacent squares sharing the edge x=10: 0..10 and 10..20
        let a = vec![
            V::new(0.0, 0.0),
            V::new(10.0, 0.0),
            V::new(10.0, 10.0),
            V::new(0.0, 10.0),
        ];
        let b = vec![
            V::new(10.0, 0.0),
            V::new(20.0, 0.0),
            V::new(20.0, 10.0),
            V::new(10.0, 10.0),
        ];
        let rings: Vec<&[V]> = vec![&a, &b];
        let owners = edge_owners(&rings);
        // polygon 0: 4 edges, one (10,0)->(10,10) shared with polygon 1 -> 3 outline quads
        let qa = outline_quads(&a, 0, &owners, 0.12);
        assert_eq!(qa.len(), 3, "shared edge must have no outline: {qa:?}");
        let qb = outline_quads(&b, 1, &owners, 0.12);
        assert_eq!(qb.len(), 3);
        // no outline quad crosses the shared edge x=10
        for q in qa.iter().chain(qb.iter()) {
            let c = V::new(
                (q[0].x + q[1].x + q[2].x + q[3].x) / 4.0,
                (q[0].y + q[1].y + q[2].y + q[3].y) / 4.0,
            );
            assert!((c.x - 10.0).abs() > 0.05, "outline on the shared edge: {c:?}");
        }
        // a single polygon: all 4 edges get an outline
        let owners1 = edge_owners(&[&a]);
        assert_eq!(outline_quads(&a, 0, &owners1, 0.12).len(), 4);
    }
}
