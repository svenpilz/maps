//! Phase 4: emit shapes for ground polygons, road surfaces, areas, kerbs,
//! fences, buildings and point features.

use super::model::{Area, Objects, Poly, RoadSurface};
use super::shape::{z_off_of, PointKind, ProcessedTile, Shape};
use super::tags::layer_of;
use crate::osm::class::HighwayClass;
use crate::geom::{
    bboxes_overlap, left_normal, nearest_idx, point_in_poly, polys_overlap, quads4,
    ribbon_quads, ring_bbox, signed_area, tangent_at, V,
};
use crate::layers::{self, Layer, Style};
use crate::osm::model::tag;
use crate::tile::{TileIndex, TileKey};
use crate::defaults::parse_width_m;
use std::collections::HashMap;

/// Push one polygon shape per poly with a per-poly style; returns the count.
fn emit_polys<'a>(
    out: &mut ProcessedTile,
    layer: Layer,
    polys: impl IntoIterator<Item = &'a Poly>,
    style: impl Fn(&osmpbfreader::Tags) -> Style,
) -> usize {
    let mut n = 0;
    for p in polys {
        out.shapes.push(Shape::poly(
            layer,
            z_off_of(layer_of(&p.tags)),
            style(&p.tags),
            p.outer.clone(),
            p.holes.clone(),
        ));
        n += 1;
    }
    n
}

/// Below this zoom, `landuse=residential` (and retail/commercial) render in
/// the low-zoom residential color (average of residential and building
/// gray) — buildings themselves are hidden below zoom 14, and that ground
/// simulates the built-up area from afar. From zoom 14 on the normal landuse
/// color shows.
const RESIDENTIAL_AS_BUILDING_MAX_ZOOM: f64 = 14.0;

/// Landuse polygons. Residential-class values are emitted twice: the normal
/// style only from zoom 14 on, plus a twin in the low-zoom residential color
/// (average of residential and building gray) only below zoom 14, where
/// buildings are hidden (skipped when the polygon carries a surface
/// pattern — then the normal style applies at all zooms).
fn emit_landuse(polys: &[Poly], out: &mut ProcessedTile) -> usize {
    let mut n = 0;
    for p in polys {
        let v = tag(&p.tags, "landuse").unwrap_or("");
        let style = layers::landuse_style(v, tag(&p.tags, "surface"), tag(&p.tags, "surface:colour"));
        let z = z_off_of(layer_of(&p.tags));
        if matches!(v, "residential" | "retail" | "commercial") && style.pattern.is_none() {
            out.shapes.push(
                Shape::poly(Layer::Landuse, z, style, p.outer.clone(), p.holes.clone())
                    .with_min_zoom(RESIDENTIAL_AS_BUILDING_MAX_ZOOM),
            );
            // low-zoom (average residential/building) color below zoom 14,
            // where buildings are hidden
            out.shapes.push(
                Shape::poly(
                    Layer::Landuse,
                    z,
                    layers::colors::LANDUSE_RESIDENTIAL_LOW_ZOOM,
                    p.outer.clone(),
                    p.holes.clone(),
                )
                .with_max_zoom(RESIDENTIAL_AS_BUILDING_MAX_ZOOM),
            );
        } else {
            out.shapes.push(Shape::poly(Layer::Landuse, z, style, p.outer.clone(), p.holes.clone()));
        }
        n += 1;
    }
    n
}

/// landuse / leisure / natural / parking / bridge-structure ground polygons.
pub(crate) fn emit_ground(objs: &Objects, out: &mut ProcessedTile) {
    // bridge structures (`man_made=bridge`) first: they are ground-like but
    // carry a `layer` — with Layer::Landuse's z of 0 they are the first
    // shapes drawn for their layer (before roads/markings of that layer)
    out.stats.bridges += emit_polys(out, Layer::Landuse, &objs.bridges, |t| {
        layers::bridge_style(tag(t, "surface"), tag(t, "surface:colour"))
    });
    out.stats.landuse += emit_landuse(&objs.landuse, out);
    out.stats.natural += emit_polys(out, Layer::Landuse, &objs.natural, |t| {
        layers::natural_style(
            tag(t, "natural").unwrap_or(""),
            tag(t, "surface"),
            tag(t, "surface:colour"),
        )
    });
    // leisure facilities (pitch/track/...) mapped on an area:highway plaza
    // render above the road surface; parks etc. stay below it
    let leisure_style_of = |t: &osmpbfreader::Tags| -> Style {
        layers::leisure_style(
            tag(t, "leisure").unwrap_or(""),
            tag(t, "surface"),
            tag(t, "surface:colour"),
        )
    };
    let (facilities, plain): (Vec<&Poly>, Vec<&Poly>) = objs
        .leisure
        .iter()
        .partition(|p| layers::leisure_on_road(tag(&p.tags, "leisure").unwrap_or("")));
    out.stats.leisure += emit_polys(out, Layer::LeisureOnRoad, facilities.iter().copied(), leisure_style_of);
    out.stats.leisure += emit_polys(out, Layer::Leisure, plain.iter().copied(), leisure_style_of);
    out.stats.parking += emit_polys(out, Layer::Landuse, &objs.parking, |t| {
        layers::parking_style(tag(t, "surface"), tag(t, "surface:colour"))
    });
}

/// The crossing way of the area's class that shares more nodes with the area's
/// ring than the best corresponding road does — the way that defines the
/// area where they touch, e.g. a crossing way through a footway area at a
/// crossing (its `surface` is what is on the ground there). Used as the
/// preferred surface donor for non-vehicle areas; roads are not donors (a
/// road's surface already comes in via `best`). None when no crossing qualifies.
fn shared_node_way<'a>(objs: &'a Objects, a: &Area) -> Option<&'a osmpbfreader::Tags> {
    use std::collections::HashSet;
    // only when the area has a corresponding road at all — its surface is
    // what the donor can override
    let ri = a.best?;
    let nodes: HashSet<i64> = a.node_ids.iter().copied().collect();
    let count = |nids: &[i64]| nids.iter().filter(|n| nodes.contains(n)).count();
    let best_count = count(&objs.roads[ri].node_ids);
    let mut best: Option<(usize, &osmpbfreader::Tags)> = None;
    for c in &objs.crossings {
        if HighwayClass::from_tag(tag(&c.tags, "highway").unwrap_or("")) != a.class {
            continue;
        }
        if let (Some(abb), Some(cbb)) = (a.bb, ring_bbox(&c.pts)) {
            if !bboxes_overlap(abb, cbb) {
                continue;
            }
        }
        let c_shared = count(&c.node_ids);
        if c_shared > best_count && c_shared > 0 && best.is_none_or(|(bc, _)| c_shared > bc) {
            best = Some((c_shared, &c.tags));
        }
    }
    best.map(|(_, t)| t)
}

/// Extruded road surfaces (roads without any corresponding area) plus the
/// list of all road surface polygons (area polygons + extruded surfaces),
/// used for crossings, stop lines and the building-transparency test.
///
/// Draw order within one OSM layer (all before the `area:highway` polygons,
/// which are emitted later and thus always on top of these estimated
/// geometries): vehicle road surfaces first, then footway/cycleway strips.
/// A vehicle road that connects to a footway/cycleway way without an
/// explicit crossing node is additionally *clipped* along the connected
/// strip (`r.overlays`) — there is no crossing, so the footway is what is on
/// the ground and the road must not render above it.
/// The `name` tag as a single-element vec (empty when unnamed).
fn name_of(tags: &osmpbfreader::Tags) -> Vec<String> {
    tag(tags, "name").map_or_default(|n| vec![n.to_string()])
}

/// Names of ALL highways linked to an area (its `corresponding` roads),
/// deduped in first-seen order; falls back to the area's own `name`. Used for
/// junction decks, where the driving mode's overlay shows all linked names.
fn area_names(objs: &Objects, a: &Area) -> Vec<String> {
    let mut names: Vec<String> = Vec::new();
    for &ri in &a.corresponding {
        if let Some(n) = tag(&objs.roads[ri].tags, "name").map(str::to_string) {
            if !names.contains(&n) {
                names.push(n);
            }
        }
    }
    if names.is_empty() {
        names = name_of(&a.tags);
    }
    names
}

pub(crate) fn emit_road_surfaces(objs: &Objects, out: &mut ProcessedTile) -> Vec<RoadSurface> {
    use crate::geom::subtract_polys;
    let mut surfaces: Vec<RoadSurface> = Vec::new();
    // vehicle roads first, then non-vehicle strips (footway/cycleway/...)
    let mut order: Vec<usize> = (0..objs.roads.len()).collect();
    order.sort_by_key(|&ri| !objs.roads[ri].class.is_vehicle());
    for ri in order {
        let r = &objs.roads[ri];
        if !r.corr_areas.is_empty() {
            // area roads don't render an extruded polygon — the area does
            continue;
        }
        let Some(s) = &r.surface else {
            continue;
        };
        let style = layers::road_style(r.class, tag(&r.tags, "surface"), tag(&r.tags, "surface:colour"));
        // cut out connected footway/cycleway strips (no crossing node there)
        let clip_rings: Vec<Vec<V>> = r
            .overlays
            .iter()
            .filter(|(_, l)| *l == r.layer)
            .map(|(ring, _)| ring.clone())
            .collect();
        let polys = if clip_rings.is_empty() {
            vec![(s.clone(), r.surface_holes.clone())]
        } else {
            subtract_polys(s, &r.surface_holes, &clip_rings)
        };
        for (outer, holes) in polys {
            if outer.len() < 3 {
                continue;
            }
            surfaces.push(RoadSurface::new(
                outer.clone(),
                holes.clone(),
                r.layer,
                None,
                r.class,
                name_of(&r.tags),
            ));
            out.shapes.push(
                Shape::poly(
                    Layer::RoadSurface,
                    z_off_of(r.layer),
                    style,
                    outer,
                    holes,
                )
                // highway=track (field/forest tracks) only renders from zoom 14 on
                .with_min_zoom(layers::road_min_zoom(r.class)),
            );
            out.stats.roads += 1;
        }
    }
    for (ai, a) in objs.areas.iter().enumerate() {
        surfaces.push(RoadSurface::new(
            a.outer.clone(),
            a.holes.clone(),
            a.layer,
            Some(ai),
            a.class,
            area_names(objs, a),
        ));
    }
    surfaces
}

/// Tag inheritance chain for an area polygon: the area's own tag, then a
/// same-class way sharing nodes with the ring (a crossing), then a split
/// piece's donor road, then the best corresponding road.
fn area_inherited<'a>(
    key: &str,
    own: Option<&'a str>,
    shared: Option<&'a osmpbfreader::Tags>,
    donor: Option<&'a osmpbfreader::Tags>,
    best: Option<&'a osmpbfreader::Tags>,
) -> Option<&'a str> {
    own.or_else(|| shared.and_then(|t| tag(t, key)))
        .or_else(|| donor.and_then(|t| tag(t, key)))
        .or_else(|| best.and_then(|t| tag(t, key)))
}

/// Area polygons (`area:highway` and `railway=platform`), big polygons first
/// so small strips (footway/cycleway) stay on top of large junction decks;
/// traffic islands last so they stay on top of the areas they overlap.
/// `area:highway=prohibited` areas emit no polygon here — they are rendered
/// as `road_marking=restriction` stripe markings (see `restrictions`).
pub(crate) fn emit_areas(objs: &Objects, out: &mut ProcessedTile) {
    // sort keys: traffic islands last (on top of the areas they overlap),
    // big areas first so small strips (footway/cycleway) stay on top of
    // large junction decks
    let keys: Vec<(bool, f64)> = objs
        .areas
        .iter()
        .map(|a| {
            (
                matches!(a.class, HighwayClass::TrafficIsland),
                signed_area(&a.outer).abs(),
            )
        })
        .collect();
    let mut order: Vec<usize> = (0..objs.areas.len()).collect();
    order.sort_by(|&a, &b| {
        keys[a].0.cmp(&keys[b].0)
            .then_with(|| keys[b].1.total_cmp(&keys[a].1))
    });
    for ai in order {
        let a = &objs.areas[ai];
        if a.class == HighwayClass::Prohibited {
            // handled as a restriction marking (stripes) in emit_restrictions
            continue;
        }
        // The area's own tags win; a missing surface/surface:colour is
        // inherited first from the same-class way sharing the most nodes with
        // the area ring (a footway area at a crossing takes the crossing
        // way's surface), then from a split piece's donor road, then from the
        // corresponding highway that defines the area (area:highway polygons
        // usually don't repeat their footway's surface).
        let own_s = tag(&a.tags, "surface");
        let own_c = tag(&a.tags, "surface:colour");
        let shared = if !a.class.is_vehicle() {
            shared_node_way(objs, a)
        } else {
            None
        };
        let best = a.best.map(|ri| &objs.roads[ri].tags);
        // surface-change split: each piece gets its donor road's surface,
        // with the same inheritance fallback as the unsplit area
        if !a.splits.is_empty() {
            for split in &a.splits {
                let donor = split.donor.map(|ri| &objs.roads[ri].tags);
                let style = layers::road_style(
                    a.class,
                    area_inherited("surface", own_s, shared, donor, best),
                    area_inherited("surface:colour", own_c, shared, donor, best),
                );
                out.shapes.push(
                    Shape::poly(
                        Layer::RoadSurface,
                        z_off_of(a.layer),
                        style,
                        split.outer.clone(),
                        split.holes.clone(),
                    )
                    // small non-vehicle areas (islands, footway/cycleway/path/
                    // service areas) only render from zoom 15 on; platforms
                    // from zoom 14.5
                    .with_min_zoom(layers::area_min_zoom(a.class)),
                );
                out.stats.areas += 1;
            }
            if a.junction {
                out.stats.junction_areas += 1;
            }
            continue;
        }
        let surface = area_inherited("surface", own_s, shared, None, best);
        let colour = area_inherited("surface:colour", own_c, shared, None, best);
        let style = if a.class == HighwayClass::TrafficIsland && own_s.is_none() {
            // a traffic island with a landuse tag: the landuse is the surface
            // (a grass island renders grass, not the default sett)
            match tag(&a.tags, "landuse") {
                Some(lu) => layers::landuse_style(lu, Some(lu), colour),
                None => layers::road_style(a.class, surface, colour),
            }
        } else if a.best.is_none()
            && a.class == HighwayClass::Cycleway
            && surface.is_none()
            && colour.is_none()
        {
            // an untagged cycleway area with no corresponding cycleway way is a
            // paved path patch, not an on-road cycle lane — no red lane color
            // (way/1188616208: rendered red while the cycleway it belongs to
            // has no color)
            layers::colors::PEDESTRIAN
        } else {
            layers::road_style(a.class, surface, colour)
        };
        out.shapes.push(
            Shape::poly(
                Layer::RoadSurface,
                z_off_of(a.layer),
                style,
                a.outer.clone(),
                a.holes.clone(),
            )
            .with_min_zoom(layers::area_min_zoom(a.class)),
        );
        if a.junction {
            out.stats.junction_areas += 1;
        }
        out.stats.areas += 1;
    }
}

/// node id -> max OSM layer of the areas containing that node. Kerbs/fences
/// without their own `layer` tag inherit it from the area they share
/// vertices with (exact vertex sharing via shared OSM node ids).
pub(crate) fn area_layer_by_node(areas: &[Area]) -> HashMap<i64, f64> {
    let mut m: HashMap<i64, f64> = HashMap::new();
    for a in areas {
        for &n in &a.node_ids {
            m.entry(n).and_modify(|l| *l = l.max(a.layer)).or_insert(a.layer);
        }
    }
    m
}

/// Effective OSM layer of a kerb/fence line: its own `layer` tag, else the
/// max layer of the areas it shares nodes with.
fn line_layer(own: Option<f64>, nids: &[i64], node_layer: &HashMap<i64, f64>) -> f64 {
    own.unwrap_or_else(|| {
        nids.iter()
            .filter_map(|n| node_layer.get(n))
            .fold(0.0f64, |a, b| a.max(*b))
    })
}

/// Emit a kerb/fence-style line set as ribbon quads; returns the count. Each
/// line is drawn once per pass — `passes` are (width fraction, style) pairs,
/// widest/softest first so a darker core draws on top (fences use a gradient).
fn emit_lines(
    lines: &[super::model::Line],
    node_layer: &HashMap<i64, f64>,
    layer: Layer,
    passes: &[(f64, Style)],
    width: f64,
    out: &mut ProcessedTile,
) -> usize {
    let mut n = 0;
    for l in lines {
        let z = z_off_of(line_layer(l.layer, &l.node_ids, node_layer));
        let mut any = false;
        for &(frac, style) in passes {
            let quads = ribbon_quads(&l.pts, width * frac);
            if quads.is_empty() {
                continue;
            }
            any = true;
            out.shapes.push(Shape::quads(layer, z, style, quads4(quads)));
        }
        if any {
            n += 1;
        }
    }
    n
}

/// Kerbs (share vertices with area boundaries via shared node ids). Drawn
/// after the road and after all markings.
pub(crate) fn emit_kerbs(ctx: &super::model::Ctx, objs: &Objects, node_layer: &HashMap<i64, f64>, out: &mut ProcessedTile) {
    out.stats.kerbs += emit_lines(
        &objs.kerbs,
        node_layer,
        Layer::Kerb,
        &[(1.0, layers::colors::KERB)],
        ctx.country.kerb_width(),
        out,
    );
}

/// Fences (`barrier=fence`): thin black lines with a gradient across the
/// normal direction (dark core fading to soft edges), so a fence reads as a
/// separator. Like kerbs, a fence without its own `layer` tag inherits the
/// layer of the area it shares vertices with (fences on a bridge deck share
/// nodes with the `area:highway` ring), so the fence follows its structure's
/// layer.
pub(crate) fn emit_fences(ctx: &super::model::Ctx, objs: &Objects, node_layer: &HashMap<i64, f64>, out: &mut ProcessedTile) {
    // (width fraction, style) steps of the normal-direction gradient,
    // widest/softest first so the darker core is drawn on top
    const GRADIENT: [(f64, Style); 3] = [
        (1.0, layers::colors::FENCE.with_alpha(0.35)),
        (0.62, layers::colors::FENCE.with_alpha(0.65)),
        (0.32, layers::colors::FENCE.with_alpha(1.0)),
    ];
    out.stats.fences += emit_lines(
        &objs.fences,
        node_layer,
        Layer::Fence,
        &GRADIENT,
        ctx.country.fence_width(),
        out,
    );
}

/// Is this track inside a road geometry (running on the road surface, e.g. a
/// tram track embedded in the carriageway)? Tests the centerline samples
/// against the vehicle road surfaces of the same OSM layer.
fn track_in_road(tr: &super::model::RailTrack, road_surfaces: &[RoadSurface]) -> bool {
    let layer = tr.layer.unwrap_or(0.0);
    let samples = crate::geom::resample(&tr.pts, 2.0);
    if samples.len() < 2 {
        return false;
    }
    samples
        .iter()
        .filter(|&&p| {
            road_surfaces.iter().any(|rs| {
                rs.is_vehicle()
                    && rs.layer == layer
                    && match rs.bb {
                        Some((mn, mx)) => {
                            p.x >= mn.x && p.x <= mx.x && p.y >= mn.y && p.y <= mx.y
                        }
                        None => false,
                    }
                    && point_in_poly(p, &rs.ring, &rs.holes)
            })
        })
        .count()
        * 2
        > samples.len()
}

/// Ballast bed width of a track (outside road geometry).
fn ballast_width(tr: &super::model::RailTrack) -> f64 {
    match tr.kind {
        super::model::RailKind::Rail => (tr.gauge + 1.8).max(crate::defaults::RAIL_BALLAST_W_DE),
        _ => (tr.gauge + 1.4).max(2.6),
    }
}

/// Crosstie (sleeper) quads along a track: perpendicular bars every
/// ~0.6 m, spanning slightly wider than the gauge.
fn crosstie_quads(tr: &super::model::RailTrack) -> Vec<[V; 4]> {
    let spacing = crate::defaults::SLEEPER_SPACING_DE;
    let w = crate::defaults::SLEEPER_WIDTH_DE;
    let len = tr.gauge + 1.0;
    let lens = crate::geom::arclens(&tr.pts);
    let total = *lens.last().unwrap_or(&0.0);
    let mut out = Vec::new();
    let mut d = spacing / 2.0;
    while d < total {
        let p = crate::geom::sample_range(&tr.pts, &lens, d, d)[0];
        let t = tangent_at(&tr.pts, nearest_idx(&tr.pts, p));
        let n = left_normal(t);
        let ht = t.scale(w / 2.0);
        let hn = n.scale(len / 2.0);
        out.push([
            ((p - hn) - ht),
            ((p + hn) - ht),
            ((p + hn) + ht),
            ((p - hn) + ht),
        ]);
        d += spacing;
    }
    out
}

/// Tracks (`railway=rail|tram|light_rail`): outside road geometry a ballast
/// bed with crossties on the Rail layer (before buildings, below road
/// surfaces), plus two rail lines at +/- gauge/2 on the RailLine layer
/// (above all road markings). Inside a road geometry: the rail lines only —
/// no ballast, no crossties.
pub(crate) fn emit_rails(objs: &Objects, road_surfaces: &[RoadSurface], out: &mut ProcessedTile) {
    for tr in &objs.rails {
        let z = z_off_of(tr.layer.unwrap_or(0.0));
        let in_road = track_in_road(tr, road_surfaces);
        // rail lines (always, above road markings)
        let mut quads: Vec<[V; 4]> = Vec::new();
        for side in [tr.gauge / 2.0, -tr.gauge / 2.0] {
            let off = crate::geom::offset_polyline(&tr.pts, side);
            quads.extend(quads4(crate::geom::ribbon_quads(
                &off,
                crate::defaults::RAIL_LINE_WIDTH_DE,
            )));
        }
        if !quads.is_empty() {
            out.shapes.push(Shape::quads(Layer::RailLine, z, layers::colors::RAIL, quads));
        }
        if !in_road {
            // ballast bed, then crossties (same layer, insertion order)
            let bed = crate::geom::extrude_ring(&tr.pts, ballast_width(tr));
            if bed.len() >= 3 {
                out.shapes.push(Shape::poly(
                    Layer::Rail,
                    z,
                    layers::colors::RAIL_BALLAST,
                    bed,
                    Vec::new(),
                ));
            }
            if tr.kind == super::model::RailKind::Rail {
                let ties = crosstie_quads(tr);
                if !ties.is_empty() {
                    out.shapes.push(Shape::quads(
                        Layer::Rail,
                        z,
                        layers::colors::RAIL_SLEEPER,
                        ties,
                    ));
                }
            }
        }
        out.stats.rails += 1;
    }
}



/// Min zoom of a building polygon: roof-only buildings (`building=roof`)
/// render only from zoom 14.5 on (together with platforms), shelters
/// (`building=shelter` / `amenity=shelter`) only from zoom 15 on (together
/// with the small non-vehicle areas and tracks); everything else follows the
/// Building layer's own threshold (zoom 14).
fn building_min_zoom(t: &osmpbfreader::Tags) -> f64 {
    match tag(t, "building") {
        Some("roof") => 14.5,
        Some("shelter") => 15.0,
        _ if tag(t, "amenity") == Some("shelter") => 15.0,
        _ => 0.0,
    }
}

/// Buildings (transparent when they overlay roads).
pub(crate) fn emit_buildings(objs: &Objects, road_surfaces: &[RoadSurface], out: &mut ProcessedTile) {
    for b in &objs.buildings {
        let bb = ring_bbox(&b.outer);
        let transparent = road_surfaces.iter().any(|rs| {
            // cheap bbox prefilter before the O(n*m) edge-pair test
            match (bb, rs.bb) {
                (Some(bb), Some(rbb)) if !bboxes_overlap(bb, rbb) => false,
                _ => polys_overlap(&b.outer, &rs.ring),
            }
        });
        let style = if transparent {
            out.stats.buildings_transparent += 1;
            layers::colors::BUILDING_TRANSPARENT.with_alpha(0.55)
        } else {
            layers::colors::BUILDING
        };
        out.shapes.push(
            Shape::poly(
                Layer::Building,
                z_off_of(layer_of(&b.tags)),
                style,
                b.outer.clone(),
                b.holes.clone(),
            )
            .with_min_zoom(building_min_zoom(&b.tags)),
        );
        out.stats.buildings += 1;
    }
}

/// Point features (street lamps, trees, bollards, manholes): style, size and
/// semantic kind per OSM tag. Returns None for nodes that are no renderable
/// point.
fn point_style_size(t: &osmpbfreader::Tags, p: V, objs: &Objects) -> Option<(Style, f64, PointKind)> {
    if tag(t, "highway") == Some("street_lamp") {
        Some((layers::colors::LAMP, 0.4, PointKind::Lamp))
    } else if tag(t, "natural") == Some("tree") {
        // trees inside a building footprint or on a vehicle road surface are
        // mapping errors (the OSM node sits on the road/building geometry)
        // — skip them
        let in_building = objs
            .buildings
            .iter()
            .any(|b| point_in_poly(p, &b.outer, &b.holes));
        let on_road = objs
            .areas
            .iter()
            .any(|a| a.class.is_vehicle() && point_in_poly(p, &a.outer, &a.holes));
        if in_building || on_road {
            return None;
        }
        let size = tag(t, "diameter")
            .or_else(|| tag(t, "width"))
            .and_then(parse_width_m)
            .map_or(1.5, |w| (w / 2.0).clamp(0.8, 6.0));
        Some((layers::colors::TREE, size, PointKind::Tree))
    } else if tag(t, "barrier") == Some("bollard") {
        Some((layers::colors::BOLLARD, 0.3, PointKind::Bollard))
    } else if tag(t, "man_made") == Some("manhole") {
        // manhole cover: typical German covers are NW 600 (DIN EN 124) ->
        // 0.6 m diameter -> 0.3 m radius; an explicit diameter/width tag on
        // the node wins
        let size = tag(t, "diameter")
            .or_else(|| tag(t, "width"))
            .and_then(parse_width_m)
            .map_or(0.3, |d| (d / 2.0).clamp(0.2, 1.0));
        Some((layers::colors::MANHOLE, size, PointKind::Manhole))
    } else {
        None
    }
}

/// Point features (street lamps, trees, bollards).
pub(crate) fn emit_points(ctx: &super::model::Ctx, index: &TileIndex, key: TileKey, objs: &Objects, out: &mut ProcessedTile) {
    for &nid in index.points_for(key) {
        let (Some((la, lo)), Some(t)) = (ctx.data.nodes.get(nid), ctx.data.node_tags.get(&nid)) else {
            continue;
        };
        let p = V::new(crate::mercator::lon_to_x(lo) - ctx.ox, crate::mercator::lat_to_y(la) - ctx.oy);
        let Some((style, size, kind)) = point_style_size(t, p, objs) else {
            continue;
        };
        out.shapes.push(Shape::point(
            Layer::Point,
            z_off_of(layer_of(t)),
            style,
            p,
            size,
            kind,
        ));
        out.stats.points += 1;
    }
}
