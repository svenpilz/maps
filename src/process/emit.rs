//! Phase 4: emit shapes for ground polygons, road surfaces, areas, kerbs,
//! fences, buildings and point features.

use super::model::{Area, Objects, Poly, RoadSurface};
use super::shape::{
    z_off_of, BuildingPartRec, FenceRec, GroundSurface, PointKind, ProcessedTile, Shape, ShapeKind,
    ShapeMeta,
};
use super::tags::layer_of;
use crate::osm::class::HighwayClass;
use crate::geom::{
    bboxes_overlap, left_normal, point_in_poly, polys_overlap,
    ribbon_quads, ring_bbox, signed_area, V,
};
use crate::layers::{self, Layer, Style};
use crate::osm::model::tag;
use crate::tile::{TileIndex, TileKey};
use crate::defaults::parse_width_m;
use std::collections::HashMap;
use std::sync::Arc;

/// Push one polygon shape per poly with a per-poly style; returns the count.
/// Driving surface class of a ground polygon, from its OSM tags — the drive
/// mode's speed penalty lookup (grass/dirt/sett limit acceleration, sand more,
/// scrub also limits the top speed, paving stones are a mild bump; everything
/// else is baseline). Road/highway surfaces are always baseline (classified
/// separately, see `app::drive`).
fn ground_surface_of(t: &osmpbfreader::Tags) -> GroundSurface {
    // water is not drivable — the drive index skips water patches, so water
    // is a barrier like unmapped ground (see app::drive)
    if matches!(tag(t, "natural"), Some("water")) || tag(t, "amenity") == Some("fountain") {
        return GroundSurface::Water;
    }
    match tag(t, "surface") {
        Some("sand") => return GroundSurface::Sand,
        Some("scrub") => return GroundSurface::Scrub,
        Some("grass") => return GroundSurface::Grass,
        Some("dirt") => return GroundSurface::Dirt,
        Some("paving_stones" | "paved") => return GroundSurface::PavingStone,
        Some("sett") => return GroundSurface::Sett,
        _ => {}
    }
    if matches!(tag(t, "natural"), Some("scrub")) || matches!(tag(t, "landuse"), Some("scrub")) {
        return GroundSurface::Scrub;
    }
    if matches!(
        tag(t, "landuse"),
        Some("grass" | "meadow" | "greenfield" | "village_green" | "recreation_ground")
    ) {
        return GroundSurface::Grass;
    }
    if matches!(
        tag(t, "leisure"),
        Some("park" | "garden" | "pitch" | "playground" | "dog_park")
    ) {
        return GroundSurface::Grass;
    }
    // Built-up landuse without an explicit surface tag is implicitly paved
    // (paving stones). A present but unrecognized surface tag (e.g.
    // `concrete`) does NOT trigger this — only a missing one does.
    if tag(t, "surface").is_none()
        && matches!(tag(t, "landuse"), Some("residential" | "commercial" | "retail"))
    {
        return GroundSurface::PavingStone;
    }
    GroundSurface::Baseline
}

/// Drive-mode surface class of a traffic island area. Mirrors the render
/// default (see `emit_areas`): an explicit `surface` tag classifies as that
/// surface, a `landuse` tag as the landuse (a grass island drives as grass),
/// and without either the island defaults to sett — drivable with the sett
/// penalty. Ordinary highway surfaces never use this (always baseline).
fn island_surface_class(t: &osmpbfreader::Tags) -> GroundSurface {
    if tag(t, "surface").is_some() || tag(t, "landuse").is_some() {
        ground_surface_of(t)
    } else {
        GroundSurface::Sett
    }
}

/// Push one ground-polygon shape (Landuse-layer polys and bridge structures)
/// with the given style; sets source nodes, display metadata and the
/// drive-mode surface class.
fn push_ground_shape(out: &mut ProcessedTile, layer: Layer, p: &Poly, style: Style) {
    let mut shape = Shape::poly(
        layer,
        z_off_of(layer_of(&p.tags)),
        style,
        p.outer.clone(),
        p.holes.clone(),
    )
    .with_src_nodes(p.node_ids.clone())
    .with_meta(meta_of_poly(p));
    shape.ground_surface = ground_surface_of(&p.tags);
    out.shapes.push(shape);
}

fn emit_polys<'a>(
    out: &mut ProcessedTile,
    layer: Layer,
    polys: impl IntoIterator<Item = &'a Poly>,
    style: impl Fn(&osmpbfreader::Tags) -> Style,
) -> usize {
    let mut n = 0;
    for p in polys {
        push_ground_shape(out, layer, p, style(&p.tags));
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

/// One landuse polygon: the normal style, plus (for residential-class values
/// without a surface pattern) the low-zoom building-colored twin visible only
/// below zoom 14. Returns the stats increment (1 per polygon).
fn emit_landuse_poly(p: &Poly, out: &mut ProcessedTile) -> usize {
    let v = tag(&p.tags, "landuse").unwrap_or("");
    let style = layers::landuse_style(v, tag(&p.tags, "surface"), tag(&p.tags, "surface:colour"));
    let z = z_off_of(layer_of(&p.tags));
    let ground = ground_surface_of(&p.tags);
    if matches!(v, "residential" | "retail" | "commercial") && style.pattern.is_none() {
        let mut shape = Shape::poly(Layer::Landuse, z, style, p.outer.clone(), p.holes.clone())
            .with_src_nodes(p.node_ids.clone())
            .with_min_zoom(RESIDENTIAL_AS_BUILDING_MAX_ZOOM)
            .with_meta(meta_of_poly(p));
        shape.ground_surface = ground;
        out.shapes.push(shape);
        // low-zoom (average residential/building) color below zoom 14,
        // where buildings are hidden
        let mut twin = Shape::poly(
            Layer::Landuse,
            z,
            layers::colors::LANDUSE_RESIDENTIAL_LOW_ZOOM,
            p.outer.clone(),
            p.holes.clone(),
        )
        .with_src_nodes(p.node_ids.clone())
        .with_max_zoom(RESIDENTIAL_AS_BUILDING_MAX_ZOOM)
        .with_meta(meta_of_poly(p));
        twin.ground_surface = ground;
        out.shapes.push(twin);
    } else {
        push_ground_shape(out, Layer::Landuse, p, style);
    }
    1
}

/// The emission kind of a Landuse-layer ground polygon — style function and
/// stats counter differ per kind.
#[derive(Clone, Copy)]
enum GroundKind {
    Landuse,
    Natural,
    Place,
    TrolleyBay,
}

/// Sort-key area of a ground polygon (outer ring only, like `emit_areas`).
fn ground_area(p: &Poly) -> f64 {
    signed_area(&p.outer).abs()
}

/// landuse / leisure / natural / parking / bridge-structure ground polygons.
pub(crate) fn emit_ground(objs: &Objects, out: &mut ProcessedTile) {
    // bridge structures (`man_made=bridge`) first: they are ground-like but
    // carry a `layer` — with Layer::Landuse's z of 0 they are the first
    // shapes drawn for their layer (before roads/markings of that layer)
    out.stats.bridges += emit_polys(out, Layer::Landuse, objs.bridges.iter().map(|(_, p)| p), |t| {
        layers::bridge_style(tag(t, "surface"), tag(t, "surface:colour"))
    });
    // Landuse-layer ground polygons (landuse, natural, parking, places):
    // emitted BIG FIRST so smaller, more specific polygons draw on top of
    // the larger ones containing them — a grass patch inside a place=square,
    // a square inside a residential area. Both containment directions occur
    // in real data, so no fixed per-kind batch order is correct; area order
    // is the same principle `emit_areas` uses ("big areas first so small
    // strips stay on top"). The stable sort keeps the collection order for
    // equal areas. Shapes on different OSM layers are re-ordered by the
    // final sort_key anyway; among equal keys the area order decides.
    let mut ground: Vec<(f64, GroundKind, &Poly)> = Vec::new();
    ground.extend(objs.landuse.iter().map(|p| (ground_area(p), GroundKind::Landuse, p)));
    ground.extend(objs.natural.iter().map(|p| (ground_area(p), GroundKind::Natural, p)));
    ground.extend(objs.places.iter().map(|p| (ground_area(p), GroundKind::Place, p)));
    ground.extend(objs.trolley_bays.iter().map(|p| (ground_area(p), GroundKind::TrolleyBay, p)));
    ground.sort_by(|a, b| b.0.total_cmp(&a.0));
    for (_, kind, p) in ground {
        match kind {
            GroundKind::Landuse => out.stats.landuse += emit_landuse_poly(p, out),
            GroundKind::Natural => {
                // water areas render with the water ripple pattern; scrub
                // and other natural values keep the natural style
                let fountain = tag(&p.tags, "amenity") == Some("fountain");
                let water = fountain || tag(&p.tags, "natural") == Some("water");
                let style = if water {
                    layers::water_style(tag(&p.tags, "surface:colour"))
                } else {
                    layers::natural_style(
                        tag(&p.tags, "natural").unwrap_or(""),
                        tag(&p.tags, "surface"),
                        tag(&p.tags, "surface:colour"),
                    )
                };
                if fountain {
                    // Fountains render on the Fountain layer: above landuse,
                    // leisure and road surfaces (sort_key guarantees they
                    // draw after landuse), so a fountain stays visible on
                    // the park grass or plaza paving it stands on. This also
                    // wins when natural=water is tagged alongside
                    // (amenity=fountain is the more specific feature tag;
                    // as plain water the shape would sit below road
                    // surfaces and disappear under pedestrian paving).
                    // LOD like
                    // buildings — the Fountain layer is visible from zoom 14
                    // (see layers::Layer::visible_at_zoom), so no per-shape
                    // min zoom is set here.
                    push_ground_shape(out, Layer::Fountain, p, style);
                    out.stats.water += 1;
                } else if water {
                    // Water areas render on the Water layer: after all ground
                    // polygons (landuse, leisure, natural, parking, places),
                    // so a pond stays visible on the park grass or forest it
                    // lies in — but below the rail bed and road surfaces, so
                    // roads, bridges and fords stay on top of rivers.
                    push_ground_shape(out, Layer::Water, p, style);
                    // LOD: water=river|canal|lake renders like landuse
                    // (no per-shape min zoom — the Water layer
                    // threshold, zoom 10, governs); all other water like
                    // the small area:highway areas, from zoom 15 on
                    // (see layers::water_min_zoom)
                    out.shapes
                        .last_mut()
                        .expect("push_ground_shape pushed exactly one shape")
                        .min_zoom = layers::water_min_zoom(tag(&p.tags, "water"));
                    out.stats.water += 1;
                } else {
                    push_ground_shape(out, Layer::Landuse, p, style);
                    out.stats.natural += 1;
                }
            }
            GroundKind::Place => {
                push_ground_shape(
                    out,
                    Layer::Landuse,
                    p,
                    layers::place_style(tag(&p.tags, "surface"), tag(&p.tags, "surface:colour")),
                );
                out.stats.places += 1;
            }
            GroundKind::TrolleyBay => {
                // trolley bays render on the LeisureOnRoad layer (z=15,
                // above RoadSurface at z=10) so they stay visible on top of
                // the parking areas and road surfaces they sit on — emit_ground
                // runs before emit_road_surfaces/emit_areas, so on the same
                // layer they would be drawn below (insertion order).
                push_ground_shape(
                    out,
                    Layer::LeisureOnRoad,
                    p,
                    layers::trolley_bay_style(tag(&p.tags, "surface"), tag(&p.tags, "surface:colour")),
                );
            }
        }
    }
    // leisure facilities (pitch/track/...) mapped on an area:highway plaza
    // render above the road surface; parks etc. stay below it. Leisure
    // polygons keep their own layers (Leisure / LeisureOnRoad sit above
    // Landuse in the z order, so insertion order across layers never
    // matters).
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
        if let (Some(area_bbox), Some(clip_bbox)) = (a.bbox, ring_bbox(&c.pts)) {
            if !bboxes_overlap(area_bbox, clip_bbox) {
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

/// The `name` and `ref` tags as a vec (name first, each when present) — the
/// labels the overlays show. Ref values replace spaces with non-breaking
/// spaces (U+00A0): refs like "A 103" are atomic codes and must never wrap
/// mid-ref — the overlay's word wrap splits on regular spaces only, and
/// U+00A0 renders as a normal space in the monospace font. Names keep
/// regular spaces so long names still wrap.
fn labels_of(tags: &osmpbfreader::Tags) -> Vec<String> {
    ["name", "ref"]
        .iter()
        .filter_map(|k| {
            tag(tags, k).map(|v| {
                if *k == "ref" {
                    v.replace(' ', "\u{a0}")
                } else {
                    v.to_string()
                }
            })
        })
        .collect()
}

/// Raw tag value as an owned String, when present — used for the `layer` /
/// `level` display in the explore overlay (the raw mapped value, not the
/// parsed numeric default).
fn raw_tag(tags: &osmpbfreader::Tags, key: &str) -> Option<String> {
    tag(tags, key).map(|v| v.to_string())
}

/// Effective OSM layer as a display string ("0", "1", "-2", "0.5") — the
/// explore overlay falls back to this when the object carries no raw `layer`
/// tag, so the stacking is visible even for untagged (default-layer) objects
/// and for layer copies, whose layer comes from the bridge, not from a tag.
fn layer_string(layer: f64) -> String {
    if layer.fract() == 0.0 {
        format!("{}", layer as i64)
    } else {
        format!("{layer}")
    }
}

/// Type description of an object from its tags: the primary classification
/// tag as "key=value" (e.g. "highway=residential", "place=square",
/// "building=yes"). Used by the explore mode's hover overlay.
fn type_of(tags: &osmpbfreader::Tags) -> String {
    // Priority order mirrors poly_kind / collect_ways classification.
    for key in [
        "highway",
        "area:highway",
        "place",
        "building",
        "amenity",
        "landuse",
        "leisure",
        "natural",
        "railway",
        "man_made",
        "barrier",
        "road_marking",
    ] {
        if let Some(v) = tag(tags, key) {
            // an unsurfaced place=square is ignored entirely (see
            // poly_kind) — it must not describe the shape either; the way
            // falls through to its other tags
            if key == "place" && v == "square" && tag(tags, "surface").is_none() {
                continue;
            }
            return format!("{key}={v}");
        }
    }
    String::new()
}

/// Parse an OSM `maxspeed` tag value into km/h. Handles plain numbers
/// ("50"), explicit units ("50 km/h", "30 mph"), and common implicit values
/// ("DE:urban" -> 50, "walk" -> 5). Returns None for unparsable values.
fn parse_maxspeed(v: &str) -> Option<f64> {
    let v = v.trim();
    // implicit / non-numeric values
    match v {
        "walk" | "walking" => return Some(5.0),
        "none" | "unlimited" => return None, // no limit — don't display
        "DE:urban" | "urban" => return Some(50.0),
        "DE:rural" | "rural" => return Some(100.0),
        "DE:motorway" | "motorway" => return None, // no general limit
        _ => {}
    }
    // numeric with optional unit suffix
    let lower = v.to_ascii_lowercase();
    let (num_str, factor) = if let Some(s) = lower.strip_suffix("mph") {
        (s.trim(), 1.60934)
    } else if let Some(s) = lower.strip_suffix("km/h") {
        (s.trim(), 1.0)
    } else if let Some(s) = lower.strip_suffix("kmh") {
        (s.trim(), 1.0)
    } else {
        (lower.as_str(), 1.0)
    };
    num_str
        .replace(',', ".")
        .parse::<f64>()
        .ok()
        .map(|v| v * factor)
        .filter(|v| *v > 0.0 && *v < 500.0)
}

/// Name+ref labels of ALL highways linked to an area (its `linked` roads —
/// class-agnostic, so a junction deck carries the names of every highway
/// running through or over it, e.g. a bridge highway crossing a lower-layer
/// junction area), deduped in first-seen order; falls back to the area's own
/// name/ref. Used for junction decks, where the overlays show all linked
/// highways.
fn area_labels(objs: &Objects, a: &Area) -> Vec<String> {
    let mut labels: Vec<String> = Vec::new();
    for &ri in &a.linked {
        for l in labels_of(&objs.roads[ri].tags) {
            if !labels.contains(&l) {
                labels.push(l);
            }
        }
    }
    if labels.is_empty() {
        labels = labels_of(&a.tags);
    }
    labels
}

/// Check if a road's centerline is fully covered by the union of area
/// polygons. Same-layer areas count with their own-layer deck (the remainder
/// when the area has layer copies — the copy regions belong to the copies'
/// layers); areas on other layers count with their full polygon when the road
/// Compute the arclength intervals of the road that lie within the tile rect
/// (inflated by the road's reach) and the union of arclength intervals
/// covered by same-layer areas plus linked cross-layer areas.
///
/// Returns `(tile_intervals, area_union, arclengths)` where:
/// - `tile_intervals` — merged arclength intervals of the road inside the
///   inflated tile rect (empty when the road does not enter this tile)
/// - `area_union` — merged union of arclength intervals covered by areas
/// - `arclengths` — cumulative arclengths of the road polyline (for
///   `sample_range` extraction of sub-polylines)
///
/// The check is TILE-AWARE: only the part of the road within `tile_rect`
/// (inflated by the road's reach) is considered. Without this, a road
/// spanning a tile boundary would appear partially uncovered in each tile —
/// the area covering its distant part is not collected in this tile —
/// causing spurious estimated geometry (reported bug: way/4693387).
fn road_coverage_intervals(
    r: &super::model::Road,
    objs: &Objects,
    tile_rect: (f64, f64, f64, f64),
) -> (Vec<(f64, f64)>, Vec<(f64, f64)>, Vec<f64>) {
    use crate::geom::{arclen_pos, cumulative_arclengths, clip_polyline_to_poly, polyline_len};

    let arclengths = cumulative_arclengths(&r.pts);
    let arclen_at = |p: V| -> f64 { arclen_pos(&r.pts, &arclengths, p) };

    // Clip the road polyline to the tile rect inflated by the road's reach
    // (half width + slack) — only the part that can produce geometry in this
    // tile matters for the coverage check.
    let (minx, miny, maxx, maxy) = tile_rect;
    let margin = r.width / 2.0 + 1.0;
    let rect_ring = vec![
        V::new(minx - margin, miny - margin),
        V::new(maxx + margin, miny - margin),
        V::new(maxx + margin, maxy + margin),
        V::new(minx - margin, maxy + margin),
        V::new(minx - margin, miny - margin),
    ];
    let tile_parts = clip_polyline_to_poly(&r.pts, &rect_ring, &[]);

    // arclength intervals of the road inside the (inflated) tile rect
    let mut tile_intervals: Vec<(f64, f64)> = Vec::new();
    for part in &tile_parts {
        if part.len() < 2 {
            continue;
        }
        let s0 = arclen_at(part[0]);
        let s1 = if part.first() == part.last() {
            s0 + polyline_len(part)
        } else {
            arclen_at(part[part.len() - 1])
        };
        tile_intervals.push((s0.min(s1), s0.max(s1)));
    }
    // merge tile intervals (a winding road may enter/exit multiple times)
    tile_intervals.sort_by(|x, y| x.0.total_cmp(&y.0));
    let mut merged_tile: Vec<(f64, f64)> = Vec::new();
    if !tile_intervals.is_empty() {
        let (mut cs, mut ce) = tile_intervals[0];
        for &(s0, s1) in &tile_intervals[1..] {
            if s0 <= ce + 1e-9 {
                ce = ce.max(s1);
            } else {
                merged_tile.push((cs, ce));
                cs = s0;
                ce = s1;
            }
        }
        merged_tile.push((cs, ce));
    }

    // area coverage intervals along the full road
    let mut intervals: Vec<(f64, f64)> = Vec::new();
    for (ai, a) in objs.areas.iter().enumerate() {
        let same_layer = a.layer == r.layer;
        if !same_layer && !r.linked_areas.contains(&ai) {
            continue;
        }
        // bbox prefilter before the expensive polyline clip
        if let (Some(road_bbox), Some(area_bbox)) = (r.bbox, a.bbox) {
            if !bboxes_overlap(road_bbox, area_bbox) {
                continue;
            }
        }
        // Same-layer coverage comes from the area's OWN-LAYER deck only: with
        // layer copies (before/after-bridge special case) the copy regions
        // belong to the copies' layers, so a same-layer road reaching into a
        // copy region is not covered there and keeps its estimated geometry
        // (it passes under/over the bridge deck). Cross-layer linked areas
        // cover with their full polygon — copies plus connected transitions
        // serve the road across the layers. Keyed off `layer_copies`, not
        // `layer_remainder`: when the copies cover the whole area the
        // remainder is empty too, and the own-layer deck is then NOTHING
        // (not the full polygon).
        let pieces: Vec<(&Vec<V>, &Vec<Vec<V>>)> = if same_layer && !a.layer_copies.is_empty() {
            a.layer_remainder.iter().map(|(o, h)| (o, h)).collect()
        } else {
            vec![(&a.outer, &a.holes)]
        };
        for (outer, holes) in pieces {
            for part in clip_polyline_to_poly(&r.pts, outer, holes) {
                if part.len() < 2 {
                    continue;
                }
                let s0 = arclen_at(part[0]);
                // a CLOSED part (first == last: the whole loop of a closed
                // ring road lies inside the area) ends where it starts —
                // arclen_pos resolves both endpoints to the same (first)
                // occurrence, collapsing the interval to zero length. Use
                // the part's own length for the end instead.
                let s1 = if part.first() == part.last() {
                    s0 + polyline_len(&part)
                } else {
                    arclen_at(part[part.len() - 1])
                };
                intervals.push((s0.min(s1), s0.max(s1)));
            }
        }
    }
    // union of the covered intervals
    intervals.sort_by(|x, y| x.0.total_cmp(&y.0));
    let mut area_union: Vec<(f64, f64)> = Vec::new();
    if !intervals.is_empty() {
        let (mut cs, mut ce) = intervals[0];
        for &(s0, s1) in &intervals[1..] {
            if s0 <= ce + 1e-9 {
                ce = ce.max(s1);
            } else {
                area_union.push((cs, ce));
                cs = s0;
                ce = s1;
            }
        }
        area_union.push((cs, ce));
    }

    (merged_tile, area_union, arclengths)
}

/// Check if a road's centerline is fully covered by the union of area
/// polygons within the tile rect. Roads fully covered are served by their
/// area(s) — no estimated geometry is needed.
fn road_fully_inside_areas(r: &super::model::Road, objs: &Objects, tile_rect: (f64, f64, f64, f64)) -> bool {
    use crate::geom::polyline_len;
    let total_len = polyline_len(&r.pts);
    if total_len < 1e-9 {
        return true; // degenerate road — nothing to emit
    }
    let (merged_tile, area_union, _) = road_coverage_intervals(r, objs, tile_rect);
    if merged_tile.is_empty() {
        return true; // road does not enter this tile — nothing to emit here
    }
    if area_union.is_empty() {
        return false;
    }
    // every tile interval must be fully covered by the area union
    for &(ts, te) in &merged_tile {
        let mut covered = 0.0f64;
        for &(as_, ae) in &area_union {
            let lo = ts.max(as_);
            let hi = te.min(ae);
            if hi > lo {
                covered += hi - lo;
            }
        }
        if covered < (te - ts) - 0.01 {
            return false;
        }
    }
    true
}

/// Compute the arclength intervals of the road within the tile rect that are
/// NOT covered by any same-layer area or linked cross-layer area. These are
/// the parts that need estimated (extruded) geometry — the covered parts are
/// served by their area(s).
///
/// Returns the uncovered intervals as (start, end) arclength pairs along the
/// road polyline, plus the cumulative arclengths for `sample_range`.
fn road_uncovered_intervals(
    r: &super::model::Road,
    objs: &Objects,
    tile_rect: (f64, f64, f64, f64),
) -> (Vec<(f64, f64)>, Vec<f64>) {
    let (merged_tile, area_union, arclengths) = road_coverage_intervals(r, objs, tile_rect);
    if merged_tile.is_empty() {
        return (Vec::new(), arclengths);
    }
    // For each tile interval, subtract the area union to get uncovered parts
    let mut uncovered: Vec<(f64, f64)> = Vec::new();
    for &(ts, te) in &merged_tile {
        let mut cursor = ts;
        for &(as_, ae) in &area_union {
            if ae <= cursor + 1e-9 {
                continue;
            }
            if as_ >= te - 1e-9 {
                break;
            }
            if as_ > cursor + 1e-9 {
                uncovered.push((cursor, as_.min(te)));
            }
            cursor = cursor.max(ae);
            if cursor >= te - 1e-9 {
                break;
            }
        }
        if cursor < te - 1e-9 {
            uncovered.push((cursor, te));
        }
    }
    (uncovered, arclengths)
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
pub(crate) fn emit_road_surfaces(objs: &Objects, out: &mut ProcessedTile) -> Vec<RoadSurface> {
    use crate::geom::subtract_area_polys;
    const TILE_RECT: (f64, f64, f64, f64) = (0.0, 0.0, crate::tile::TILE_SIZE, crate::tile::TILE_SIZE);
    let mut surfaces: Vec<RoadSurface> = Vec::new();
    // vehicle roads first, then non-vehicle strips (footway/cycleway/...)
    let mut order: Vec<usize> = (0..objs.roads.len()).collect();
    order.sort_by_key(|&ri| !objs.roads[ri].class.is_vehicle());
    for ri in order {
        let r = &objs.roads[ri];
        // Skip roads fully inside same-layer areas — every part of their
        // centerline is linked to an area and the area provides the surface.
        // This is a geometric check (centerline containment), independent of
        // class. Tile-aware: only the part within this tile's rect (inflated
        // by the road's reach) is checked. Road points are tile-local, so the
        // rect is (0, 0, TILE_SIZE, TILE_SIZE).
        if road_fully_inside_areas(r, objs, TILE_RECT) {
            continue;
        }
        let style = layers::road_style(r.class, tag(&r.tags, "surface"), tag(&r.tags, "surface:colour"));
        // display metadata shared by the RoadSurface (drive/explore indexes)
        // and the emitted shapes (highlight-baseline overlay); depends only
        // on the road, so compute once before the surface loop
        let labels = labels_of(&r.tags);
        let type_tag = type_of(&r.tags);
        let maxspeed = tag(&r.tags, "maxspeed").and_then(parse_maxspeed);
        let passage = tag(&r.tags, "tunnel") == Some("building_passage");

        // Collect the surface polygons to process. Roads with a cached
        // surface (assign_surfaces extruded them because corr_areas was
        // empty) use it directly. Roads linked to an area (corr_areas
        // non-empty, so no cached surface) are extruded on-the-fly — but only
        // their UNCOVERED sub-polylines (the parts not inside any same-layer
        // or linked cross-layer area), not the full polyline. The covered
        // parts are served by their area(s) and must not get estimated
        // geometry (reported bug: way/26976786, partly linked to areas, got
        // estimated geometry for the linked parts because the full polyline
        // was extruded).
        let is_on_the_fly = r.surface.is_none();
        let mut surface_polys: Vec<(Vec<V>, Vec<Vec<V>>)> = Vec::new();
        if is_on_the_fly {
            let (uncovered, arclengths) = road_uncovered_intervals(r, objs, TILE_RECT);
            for (s0, s1) in &uncovered {
                let sub = crate::geom::sample_range(&r.pts, &arclengths, *s0, *s1);
                if sub.len() >= 2 {
                    let (ring, holes) = crate::geom::extrude_ring(&sub, r.width);
                    if ring.len() >= 3 {
                        surface_polys.push((ring, holes));
                    }
                }
            }
        } else if let Some(s) = &r.surface {
            surface_polys.push((s.clone(), r.surface_holes.clone()));
        }

        // Process each surface polygon: cut out connected way strips
        // (overlays) and area polygons. Overlays are only applied to cached
        // surfaces — for on-the-fly extrusions they were computed against
        // area outers (not the extruded ring) and would clip incorrectly.
        // Same-layer areas clip with their own-layer deck (the remainder when
        // the area has layer copies — the copy regions belong to the copies'
        // layers, and a same-layer road passing through one keeps its
        // estimated geometry there); areas on other layers clip with their
        // full polygon when the road is linked to them (before/after-bridge
        // special case): the linked area provides the road's surface there
        // via its copies plus connected layer transitions, so no estimated
        // geometry may be generated inside it. For on-the-fly roads the
        // uncovered sub-polylines are already outside the areas at the
        // centerline level; the clip removes boundary slivers where the
        // extruded width extends into an area.
        for (s, surface_holes) in surface_polys {
            let surface_bbox = ring_bbox(&s);
            // Clips are collected as references into objs (areas, overlays) —
            // subtract_area_polys takes &[(&[V], &[Vec<V>])] so no ring is
            // cloned just to be passed as a clip polygon.
            let mut clips: Vec<(&[V], &[Vec<V>])> = if is_on_the_fly {
                Vec::new()
            } else {
                r.overlays
                    .iter()
                    .map(|(ring, _)| (ring.as_slice(), &[][..]))
                    .collect()
            };
            for (ai, a) in objs.areas.iter().enumerate() {
                let same_layer = a.layer == r.layer;
                if !same_layer && !r.linked_areas.contains(&ai) {
                    continue;
                }
                if let (Some((amn, amx)), Some((smn, smx))) = (a.bbox, surface_bbox) {
                    if !bboxes_overlap((amn, amx), (smn, smx)) {
                        continue;
                    }
                }
                // keyed off `layer_copies`: an empty remainder with copies means
                // the copies cover the whole area — no own-layer clip at all
                if same_layer && !a.layer_copies.is_empty() {
                    for (o, h) in &a.layer_remainder {
                        clips.push((o.as_slice(), h.as_slice()));
                    }
                } else {
                    clips.push((a.outer.as_slice(), a.holes.as_slice()));
                }
            }
            let polys = if clips.is_empty() {
                vec![(s, surface_holes)]
            } else {
                subtract_area_polys(&s, &surface_holes, &clips)
            };
            for (outer, holes) in polys {
                if outer.len() < 3 {
                    continue;
                }
                surfaces.push(
                    RoadSurface::new(outer.clone(), holes.clone(), r.layer, r.class)
                        .with_centerline(r.center.clone().unwrap_or_default())
                        .with_labels(labels.clone())
                        .with_src_nodes(r.node_ids.clone())
                        .with_maxspeed(maxspeed)
                        .with_osm_id(r.id)
                        .with_type_tag(type_tag.clone())
                        .with_passage(passage),
                );
                out.shapes.push(
                    Shape::poly(
                        Layer::RoadSurface,
                        z_off_of(r.layer),
                        style,
                        outer,
                        holes,
                    )
                    .with_src_nodes(r.node_ids.clone())
                    // highway=track (field/forest tracks) only renders from zoom 14 on
                    .with_min_zoom(layers::road_min_zoom(r.class))
                    .with_meta(ShapeMeta {
                        labels: labels.clone(),
                        type_tag: type_tag.clone(),
                        osm_id: r.id,
                        maxspeed,
                        junction: false,
                        layer: raw_tag(&r.tags, "layer").or_else(|| Some(layer_string(r.layer))),
                        level: raw_tag(&r.tags, "level"),
                        group_id: r.group,
                    }),
                );
                out.stats.roads += 1;
            }
        }
    }
    for (ai, a) in objs.areas.iter().enumerate() {
        let meta = area_meta(objs, a);
        // a passage through a building (tunnel=building_passage) on the area
        // itself or its best corresponding road
        let passage = tag(&a.tags, "tunnel") == Some("building_passage")
            || a.best
                .map(|ri| tag(&objs.roads[ri].tags, "tunnel") == Some("building_passage"))
                .unwrap_or(false);
        // drive-mode speed class: traffic islands carry their own surface
        // class (sett by default), all other areas stay baseline
        let surface_class = if a.class == HighwayClass::TrafficIsland {
            island_surface_class(&a.tags)
        } else {
            GroundSurface::Baseline
        };
        // own-layer deck: the remainder when the area has layer copies — the
        // copy regions are rendered at the copies' layers and must not be
        // covered by the own-layer deck too (before/after-bridge special
        // case, see `Area::layer_remainder`).
        let own_pieces = a.own_deck_pieces();
        for (outer, holes) in own_pieces {
            surfaces.push(
                RoadSurface::new(outer.clone(), holes.clone(), a.layer, a.class)
                    .with_centerline(a.center.clone().unwrap_or_default())
                    .with_area_idx(Some(ai))
                    .with_labels(meta.labels.clone())
                    .with_src_nodes(a.node_ids.clone())
                    .with_maxspeed(meta.maxspeed)
                    .with_osm_id(meta.osm_id)
                    .with_type_tag(meta.type_tag.clone())
                    .with_junction(meta.junction)
                    .with_passage(passage)
                    .with_surface_class(surface_class),
            );
        }
        // multi-layer deck copies: the area is rendered for the layers of its
        // cross-layer linked highways (before/after-bridge special case), so
        // those highways get their surface at their own layer
        for copy in &a.layer_copies {
            surfaces.push(
                RoadSurface::new(copy.outer.clone(), copy.holes.clone(), copy.layer, a.class)
                    .with_centerline(a.center.clone().unwrap_or_default())
                    .with_area_idx(Some(ai))
                    .with_labels(meta.labels.clone())
                    .with_src_nodes(a.node_ids.clone())
                    .with_maxspeed(meta.maxspeed)
                    .with_osm_id(meta.osm_id)
                    .with_type_tag(meta.type_tag.clone())
                    .with_junction(meta.junction)
                    .with_passage(passage)
                    .with_surface_class(surface_class),
            );
        }
    }
    surfaces
}

/// Display metadata of an area deck — shared by the emitted RoadSurface
/// (drive/explore indexes) and the deck's Shape (highlight-baseline overlay),
/// so both describe the same object. maxspeed/type: from the best
/// corresponding road when present (the area polygon usually doesn't repeat
/// those tags), else the area itself. OSM ID: the area's way ID, or the
/// negated relation ID.
fn area_meta(objs: &Objects, a: &Area) -> ShapeMeta {
    let best_tags = a.best.map(|ri| &objs.roads[ri].tags);
    ShapeMeta {
        labels: area_labels(objs, a),
        type_tag: best_tags
            .map(type_of)
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| type_of(&a.tags)),
        osm_id: a.osm_id,
        maxspeed: best_tags
            .and_then(|t| tag(t, "maxspeed"))
            .or_else(|| tag(&a.tags, "maxspeed"))
            .and_then(parse_maxspeed),
        junction: a.junction,
        // layer/level: the area's own tag, else the best corresponding
        // road's (an area deck usually doesn't repeat those tags), else the
        // effective layer so the stacking stays visible for untagged decks
        layer: raw_tag(&a.tags, "layer")
            .or_else(|| best_tags.and_then(|t| raw_tag(t, "layer")))
            .or_else(|| Some(layer_string(a.layer))),
        level: raw_tag(&a.tags, "level").or_else(|| best_tags.and_then(|t| raw_tag(t, "level"))),
        group_id: a.best.and_then(|ri| objs.roads[ri].group),
    }
}

/// Display metadata of a polygon-sourced shape (ground polys, buildings,
/// bridges): labels, type and OSM ID from the source Poly.
fn meta_of_poly(p: &Poly) -> ShapeMeta {
    ShapeMeta {
        labels: labels_of(&p.tags),
        type_tag: type_of(&p.tags),
        osm_id: p.osm_id,
        layer: raw_tag(&p.tags, "layer"),
        level: raw_tag(&p.tags, "level"),
        ..ShapeMeta::default()
    }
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

/// Does this parking area have a linked `highway=service,service=parking_aisle`
/// road? Used for style decisions (parkings with aisles render like service
/// roads) and for the markings=yes boundary (only drawn when NO aisle is
/// linked).
fn has_linked_parking_aisle(objs: &Objects, a: &Area) -> bool {
    a.linked.iter().any(|&ri| {
        let r = &objs.roads[ri];
        r.class == HighwayClass::Service && tag(&r.tags, "service") == Some("parking_aisle")
    })
}

/// Surface/colour fallback for parking areas (`amenity=parking` as area):
/// when the parking area has no corresponding highway (class mismatch with
/// the linking service roads), inherit the surface from:
/// 1. A linked `highway=service,service=parking_aisle` road (the parking
///    aisles running through the lot), or
/// 2. An adjacent vehicle `area:highway` — but only when there is exactly
///    one (ambiguous adjacency must not guess).
///
/// Returns the donor tags to use as the `best` fallback in the inheritance
/// chain, or None when no donor qualifies.
fn parking_surface_donor<'a>(objs: &'a Objects, a: &Area) -> Option<&'a osmpbfreader::Tags> {
    // 1. linked parking aisle roads
    for &ri in &a.linked {
        let r = &objs.roads[ri];
        if r.class == HighwayClass::Service
            && tag(&r.tags, "service") == Some("parking_aisle")
        {
            return Some(&r.tags);
        }
    }
    // 2. adjacent vehicle area:highway — only when exactly one qualifies
    let mut adjacent: Option<&osmpbfreader::Tags> = None;
    let mut count = 0usize;
    for other in &objs.areas {
        if other.class == HighwayClass::Parking || !other.class.is_vehicle() {
            continue;
        }
        if other.layer != a.layer {
            continue;
        }
        // bbox prefilter — compute on the fly when the cached bbox is
        // None (only happens for degenerate empty rings). Skipping the
        // prefilter silently would fall through to the expensive
        // polys_overlap for every pair.
        let a_bbox = match a.bbox {
            Some(b) => Some(b),
            None => ring_bbox(&a.outer),
        };
        let o_bbox = match other.bbox {
            Some(b) => Some(b),
            None => ring_bbox(&other.outer),
        };
        if let (Some(ab), Some(ob)) = (a_bbox, o_bbox) {
            if !bboxes_overlap(ab, ob) {
                continue;
            }
        }
        // adjacent: shares a node or genuinely overlaps. polys_overlap only
        // checks outer rings — two areas whose outers overlap but whose
        // filled regions don't (due to holes) must not count. Verify with a
        // point-in-polygon test that accounts for holes: any vertex of one
        // inside the other's filled region, or vice versa.
        let shares_node = a.node_ids.iter().any(|n| other.node_ids.contains(n));
        if !shares_node {
            if !polys_overlap(&a.outer, &other.outer) {
                continue;
            }
            // outer rings overlap — verify the filled regions actually do
            let fills_overlap = a.outer.iter().any(|p| point_in_poly(*p, &other.outer, &other.holes))
                || other.outer.iter().any(|p| point_in_poly(*p, &a.outer, &a.holes));
            if !fills_overlap {
                continue;
            }
        }
        count += 1;
        adjacent = Some(&other.tags);
        if count > 1 {
            return None; // ambiguous — don't guess
        }
    }
    adjacent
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
        // Style class: parking areas with linked parking aisles render like
        // highway=service — the aisles are service roads and the lot shares
        // their surface character. Parking without aisles keeps the default
        // asphalt. (Service renders like normal roads, so both currently
        // resolve to the same asphalt base; the distinction is kept for the
        // surface-character intent.)
        let style_class = if a.class == HighwayClass::Parking
            && has_linked_parking_aisle(objs, a)
        {
            HighwayClass::Service
        } else {
            a.class
        };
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
        // parking areas have no corresponding highway (class mismatch with
        // the linking service=parking_aisle roads) — fall back to the
        // parking-specific donor: a linked parking aisle, else a single
        // adjacent vehicle area
        let best = if a.class == HighwayClass::Parking && a.best.is_none() {
            parking_surface_donor(objs, a)
        } else {
            a.best.map(|ri| &objs.roads[ri].tags)
        };
        let surface = area_inherited("surface", own_s, shared, None, best);
        let colour = area_inherited("surface:colour", own_c, shared, None, best);
        // surface-change split: each piece gets its donor road's surface,
        // with the same inheritance fallback as the unsplit area
        if !a.splits.is_empty() {
            for split in &a.splits {
                let donor = split.donor.map(|ri| &objs.roads[ri].tags);
                let style = layers::road_style(
                    style_class,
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
                    .with_src_nodes(a.node_ids.clone())
                    // small non-vehicle areas (islands, footway/cycleway/path/
                    // service areas) only render from zoom 15 on; platforms
                    // from zoom 14.5
                    .with_min_zoom(layers::area_min_zoom(a.class))
                    .with_meta(area_meta(objs, a)),
                );
                out.stats.areas += 1;
            }
            if a.junction {
                out.stats.junction_areas += 1;
            }
            // deck copies (before/after-bridge links) must render for split
            // areas too — with the inherited fallback style; the donor styles
            // apply to the pieces at the area's own layer
            emit_layer_copies(objs, a, layers::road_style(style_class, surface, colour), out);
            continue;
        }
        let style = if a.class == HighwayClass::TrafficIsland && own_s.is_none() {
            // a traffic island with a landuse tag: the landuse is the surface
            // (a grass island renders grass, not the default sett)
            match tag(&a.tags, "landuse") {
                Some(lu) => layers::landuse_style(lu, surface, colour),
                None => layers::road_style(style_class, surface, colour),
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
            layers::road_style(style_class, surface, colour)
        };
        // own-layer deck: the remainder pieces when the area has layer
        // copies — the copy regions are rendered at the copies' layers
        // (before/after-bridge special case, see `Area::layer_remainder`).
        let own_pieces = a.own_deck_pieces();
        for (outer, holes) in own_pieces {
            out.shapes.push(
                Shape::poly(
                    Layer::RoadSurface,
                    z_off_of(a.layer),
                    style,
                    outer.clone(),
                    holes.clone(),
                )
                .with_src_nodes(a.node_ids.clone())
                .with_min_zoom(layers::area_min_zoom(a.class))
                .with_meta(area_meta(objs, a)),
            );
        }
        // count the area once, not per remainder piece
        out.stats.areas += 1;
        emit_layer_copies(objs, a, style, out);
        if a.junction {
            out.stats.junction_areas += 1;
        }
    }
}

/// Multi-layer deck copies (before/after-bridge links): the area is
/// rendered for the layers of its cross-layer linked highways, each
/// copy clipped to the region that justifies the link. The copy's overlay
/// metadata shows the copy's own layer — it comes from the bridge polygon,
/// not from the area's tags.
fn emit_layer_copies(objs: &Objects, a: &Area, style: layers::Style, out: &mut ProcessedTile) {
    for copy in &a.layer_copies {
        let mut meta = area_meta(objs, a);
        meta.layer = Some(layer_string(copy.layer));
        out.shapes.push(
            Shape::poly(
                Layer::RoadSurface,
                z_off_of(copy.layer),
                style,
                copy.outer.clone(),
                copy.holes.clone(),
            )
            .with_src_nodes(a.node_ids.clone())
            .with_min_zoom(layers::area_min_zoom(a.class))
            .with_meta(meta),
        );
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
/// max layer of the areas it shares nodes with. Uses `reduce` (not `fold`
/// with a 0.0 seed) so an all-negative set of area layers (e.g. a tunnel at
/// layer -1) yields -1, not 0 — a kerb in a tunnel must render at the
/// tunnel's layer, not at ground level.
fn line_layer(own: Option<f64>, nids: &[i64], node_layer: &HashMap<i64, f64>) -> f64 {
    own.unwrap_or_else(|| {
        nids.iter()
            .filter_map(|n| node_layer.get(n))
            .copied()
            .reduce(f64::max)
            .unwrap_or(0.0)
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
            out.shapes.push(Shape::quads(layer, z, style, quads).with_src_nodes(l.node_ids.clone()));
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
/// layer. Also records a [`FenceRec`] per fence for the iso mode's 3D
/// extrusion (see [`crate::app::prop`]).
pub(crate) fn emit_fences(ctx: &super::model::Ctx, objs: &Objects, node_layer: &HashMap<i64, f64>, out: &mut ProcessedTile) {
    // (width fraction, style) steps of the normal-direction gradient,
    // widest/softest first so the darker core is drawn on top
    const GRADIENT: [(f64, Style); 3] = [
        (1.0, layers::colors::FENCE.with_alpha(0.35)),
        (0.62, layers::colors::FENCE.with_alpha(0.65)),
        (0.32, layers::colors::FENCE.with_alpha(1.0)),
    ];
    let width = ctx.country.fence_width();
    for l in &objs.fences {
        let z = z_off_of(line_layer(l.layer, &l.node_ids, node_layer));
        let mut first_shape: Option<usize> = None;
        for &(frac, style) in &GRADIENT {
            let quads = ribbon_quads(&l.pts, width * frac);
            if quads.is_empty() {
                continue;
            }
            if first_shape.is_none() {
                first_shape = Some(out.shapes.len());
            }
            out.shapes.push(Shape::quads(Layer::Fence, z, style, quads).with_src_nodes(l.node_ids.clone()));
        }
        if let Some(src_shape) = first_shape {
            out.stats.fences += 1;
            let height = l.height.unwrap_or_else(|| match l.fence_kind {
                super::model::FenceKind::Railing => ctx.country.fence_railing_height(),
                super::model::FenceKind::Fence => ctx.country.fence_height(),
            });
            out.fences.push(FenceRec {
                pts: l.pts.clone(),
                z_off: z,
                kind: l.fence_kind,
                height: height as f32,
                src_nodes: Arc::from(l.node_ids.clone()),
                src_shape,
            });
        }
    }
}

/// Step edge lines for `highway=steps` ways and `area:highway=steps` areas.
///
/// For a linear `highway=steps` way (no corresponding area): perpendicular
/// bars across the path at regular intervals along the centerline — each bar
/// spans the path width, oriented normal to the local tangent.
///
/// For an `area:highway=steps` polygon: parallel bars within the area,
/// perpendicular to the best corresponding `highway=steps` road's tangent
/// (the direction of travel through the steps). Areas without a
/// corresponding road fall back to the polygon's longest edge direction.
///
/// Step depth (spacing between bars) defaults to 0.30 m; the `step_count`
/// tag on a linear way overrides it (total length / step_count).
pub(crate) fn emit_steps(objs: &Objects, out: &mut ProcessedTile) {
    const DEFAULT_STEP_DEPTH: f64 = 0.30;
    const STEP_LINE_WIDTH: f64 = 0.04;

    // linear steps ways (no corresponding area — the area case is handled below)
    for r in &objs.roads {
        if r.class != HighwayClass::Steps || !r.corr_areas.is_empty() {
            continue;
        }
        if r.pts.len() < 2 {
            continue;
        }
        let total_len = crate::geom::polyline_len(&r.pts);
        if total_len < 0.1 {
            continue;
        }
        // step depth: from step_count tag if present, else default
        let depth = tag(&r.tags, "step_count")
            .and_then(|v| v.parse::<f64>().ok())
            .filter(|&n| n > 0.0)
            .map(|n| total_len / n)
            .unwrap_or(DEFAULT_STEP_DEPTH)
            .clamp(0.15, 1.0);
        let half_w = r.width / 2.0;
        let z = z_off_of(r.layer);
        let mut quads: Vec<[V; 4]> = Vec::new();
        let mut d = depth / 2.0;
        while d < total_len {
            // find the center point and segment index at arclength d
            let mut acc = 0.0;
            let mut center = r.pts[0];
            let mut seg_idx = 0usize;
            for (i, w) in r.pts.windows(2).enumerate() {
                let seg = (w[1] - w[0]).norm();
                if acc + seg >= d {
                    let t = (d - acc) / seg.max(1e-12);
                    center = w[0].lerp(&w[1], t.clamp(0.0, 1.0));
                    seg_idx = i;
                    break;
                }
                acc += seg;
                center = w[1];
                seg_idx = i;
            }
            let tangent = crate::geom::normalize_or_zero(
                r.pts[(seg_idx + 1).min(r.pts.len() - 1)] - r.pts[seg_idx],
            );
            let normal = crate::geom::left_normal(tangent);
            let ht = tangent.scale(STEP_LINE_WIDTH / 2.0);
            let hn = normal.scale(half_w);
            quads.push([
                (center - hn) - ht,
                (center + hn) - ht,
                (center + hn) + ht,
                (center - hn) + ht,
            ]);
            d += depth;
        }
        if !quads.is_empty() {
            out.shapes.push(
                Shape::quads(Layer::Steps, z, layers::colors::STEPS, quads)
                    .with_src_nodes(r.node_ids.clone()),
            );
            out.stats.steps += 1;
        }
    }

    // area:highway=steps polygons: bars ortho to the direction of travel
    // (spaced along the tangent, each bar spanning across the path)
    for a in &objs.areas {
        if a.class != HighwayClass::Steps {
            continue;
        }
        // direction of travel: from the best corresponding road's tangent,
        // else from the polygon's longest edge
        let dir: V = if let Some(best_ri) = a.best {
            let road = &objs.roads[best_ri];
            if road.pts.len() >= 2 {
                let mid = road.pts.len() / 2;
                crate::geom::normalize_or_zero(road.pts[mid] - road.pts[mid.saturating_sub(1)])
            } else {
                V::new(1.0, 0.0)
            }
        } else {
            // fallback: longest edge direction of the outer ring
            let mut best_len = 0.0f64;
            let mut best_dir = V::new(1.0, 0.0);
            for w in a.outer.windows(2) {
                let d = w[1] - w[0];
                let len = d.norm();
                if len > best_len {
                    best_len = len;
                    best_dir = d;
                }
            }
            crate::geom::normalize_or_zero(best_dir)
        };
        if dir.norm() < 1e-9 {
            continue;
        }
        let normal = crate::geom::left_normal(dir);
        let z = z_off_of(a.layer);

        // step depth: from the linked highway's step_count tag (clipped to
        // the area), else the default
        let depth = if let Some(best_ri) = a.best {
            let road = &objs.roads[best_ri];
            tag(&road.tags, "step_count")
                .and_then(|v| v.parse::<f64>().ok())
                .filter(|&n| n > 0.0)
                .map(|n| {
                    let clipped =
                        crate::geom::clip_polyline_to_poly(&road.pts, &a.outer, &a.holes);
                    let clipped_len: f64 =
                        clipped.iter().map(|p| crate::geom::polyline_len(p)).sum();
                    let len = if clipped_len > 0.1 {
                        clipped_len
                    } else {
                        crate::geom::polyline_len(&road.pts)
                    };
                    len / n
                })
                .unwrap_or(DEFAULT_STEP_DEPTH)
                .clamp(0.15, 1.0)
        } else {
            DEFAULT_STEP_DEPTH.clamp(0.15, 1.0)
        };

        // Project all outer ring points onto the DIR axis (direction of
        // travel) to find the extent, then draw bars at regular intervals
        // along DIR. Each bar is ortho to DIR — long along NORMAL (across
        // the path), thin along DIR (along the path).
        let mut min_proj = f64::INFINITY;
        let mut max_proj = f64::NEG_INFINITY;
        for p in &a.outer {
            let proj = p.dot(&dir);
            min_proj = min_proj.min(proj);
            max_proj = max_proj.max(proj);
        }
        let span = max_proj - min_proj;
        if span < 0.1 {
            continue;
        }

        // Cross-section of the outer ring at a given dir projection: the
        // min/max normal-coordinate where the line {p : p·dir == proj}
        // crosses the ring edges. Unlike projecting ALL ring points (which
        // gives the full polygon width at every position — wrong for
        // L-shaped or other non-rectangular polygons), this computes the
        // actual cross-section width at each bar position.
        // Rings are stored WITHOUT the duplicated closing vertex, so the
        // last-to-first edge is checked explicitly.
        let cross_section = |proj: f64| -> Option<(f64, f64)> {
            let mut min_n = f64::INFINITY;
            let mut max_n = f64::NEG_INFINITY;
            let n = a.outer.len();
            for i in 0..n {
                let p0 = a.outer[i];
                let p1 = a.outer[(i + 1) % n];
                let d0 = p0.dot(&dir);
                let d1 = p1.dot(&dir);
                // edge crosses the bar line when the endpoints straddle proj
                if (d0 - proj) * (d1 - proj) > 0.0 {
                    continue;
                }
                let dd = d1 - d0;
                if dd.abs() < 1e-12 {
                    continue; // edge parallel to the bar line
                }
                let t = (proj - d0) / dd;
                let ix = p0 + (p1 - p0) * t;
                let n_coord = ix.dot(&normal);
                min_n = min_n.min(n_coord);
                max_n = max_n.max(n_coord);
            }
            if min_n.is_finite() && max_n.is_finite() && max_n - min_n > 0.05 {
                Some((min_n, max_n))
            } else {
                None
            }
        };

        let mut quads: Vec<[V; 4]> = Vec::new();
        let mut proj = min_proj + depth / 2.0;
        while proj < max_proj {
            let Some((min_n, max_n)) = cross_section(proj) else {
                proj += depth;
                continue;
            };
            let mid_n = (min_n + max_n) / 2.0;
            let half_len = (max_n - min_n) / 2.0;
            // bar center: on the dir axis at proj, offset along normal to
            // the cross-section midpoint
            let center = dir.scale(proj) + normal.scale(mid_n);
            // bar is LONG along normal (across path = ortho to tangent),
            // thin along dir (along path)
            let ht = normal.scale(half_len);
            let hn = dir.scale(STEP_LINE_WIDTH / 2.0);
            let quad = [
                (center - ht) - hn,
                (center + ht) - hn,
                (center + ht) + hn,
                (center - ht) + hn,
            ];
            // clip the quad to the polygon: check if center is inside
            if point_in_poly(center, &a.outer, &a.holes) {
                quads.push(quad);
            }
            proj += depth;
        }
        if !quads.is_empty() {
            out.shapes.push(
                Shape::quads(Layer::Steps, z, layers::colors::STEPS, quads)
                    .with_src_nodes(a.node_ids.clone()),
            );
            out.stats.steps += 1;
        }
    }
}

/// White boundary outline for parking areas (`amenity=parking` as area) that
/// carry `markings=yes` but have NO linked `highway=service,service=parking_aisle`
/// road. When parking aisles are mapped, they provide the internal structure
/// and no boundary is needed; without them, an explicit `markings=yes` tag
/// requests a painted boundary around the lot.
///
/// The boundary is a ribbon of [`PARKING_BOUNDARY_WIDTH`] meters centered on
/// the area's outer ring (and hole rings), rendered on the Lane layer in the
/// standard marking white.
pub(crate) fn emit_parking_boundaries(objs: &Objects, out: &mut ProcessedTile) {
    const PARKING_BOUNDARY_WIDTH: f64 = 0.10;

    /// Close a ring for `ribbon_quads` (which only connects consecutive
    /// points — the last-to-first edge would be missing otherwise).
    fn closed(r: &[V]) -> Vec<V> {
        if r.len() >= 2 && r.first() != r.last() {
            let mut c = r.to_vec();
            c.push(r[0]);
            c
        } else {
            r.to_vec()
        }
    }

    for a in &objs.areas {
        if a.class != HighwayClass::Parking {
            continue;
        }
        // only when markings are explicitly requested
        if tag(&a.tags, "markings") != Some("yes") {
            continue;
        }
        // skip when a parking aisle is linked — the aisles provide the
        // internal structure, no boundary needed
        if has_linked_parking_aisle(objs, a) {
            continue;
        }
        let z = z_off_of(a.layer);
        let mut quads: Vec<[V; 4]> = Vec::new();
        if a.outer.len() >= 2 {
            quads.extend(ribbon_quads(&closed(&a.outer), PARKING_BOUNDARY_WIDTH));
        }
        for h in &a.holes {
            if h.len() >= 2 {
                quads.extend(ribbon_quads(&closed(h), PARKING_BOUNDARY_WIDTH));
            }
        }
        if !quads.is_empty() {
            out.shapes.push(
                Shape::quads(Layer::Lane, z, layers::colors::MARKING, quads)
                    .with_src_nodes(a.node_ids.clone()),
            );
        }
    }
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
                    && match rs.bbox {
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
/// ~0.6 m, spanning slightly wider than the gauge. Single forward pass with
/// a monotonically advancing segment index — O(n) instead of the previous
/// O(n²) from per-sleeper `sample_range` + `nearest_idx` scans.
fn crosstie_quads(tr: &super::model::RailTrack) -> Vec<[V; 4]> {
    let spacing = crate::defaults::SLEEPER_SPACING_DE;
    let w = crate::defaults::SLEEPER_WIDTH_DE;
    let len = tr.gauge + 1.0;
    let arclengths = crate::geom::cumulative_arclengths(&tr.pts);
    let total = *arclengths.last().unwrap_or(&0.0);
    let mut out = Vec::new();
    let mut seg = 0usize;
    let mut d = spacing / 2.0;
    while d < total {
        // advance seg to the segment containing d
        while seg + 1 < tr.pts.len() && arclengths[seg + 1] < d {
            seg += 1;
        }
        // interpolate position within the segment
        let seg_len = arclengths[seg + 1] - arclengths[seg];
        let t_seg = if seg_len > 1e-12 { (d - arclengths[seg]) / seg_len } else { 0.0 };
        let p = tr.pts[seg].lerp(&tr.pts[seg + 1], t_seg.clamp(0.0, 1.0));
        // tangent = the segment's own direction (not nearest-vertex tangent,
        // which misrotates sleepers on long segments)
        let t = crate::geom::normalize_or_zero(tr.pts[seg + 1] - tr.pts[seg]);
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
            quads.extend(crate::geom::ribbon_quads(
                &off,
                crate::defaults::RAIL_LINE_WIDTH_DE,
            ));
        }
        if !quads.is_empty() {
            out.shapes.push(Shape::quads(Layer::RailLine, z, layers::colors::RAIL, quads).with_src_nodes(tr.node_ids.clone()));
        }
        if !in_road {
            // ballast bed, then crossties (same layer, insertion order)
            let (bed, bed_holes) = crate::geom::extrude_ring(&tr.pts, ballast_width(tr));
            if bed.len() >= 3 {
                out.shapes.push(Shape::poly(
                    Layer::Rail,
                    z,
                    layers::colors::RAIL_BALLAST,
                    bed,
                    bed_holes,
                ).with_src_nodes(tr.node_ids.clone()));
            }
            if tr.kind == super::model::RailKind::Rail {
                let ties = crosstie_quads(tr);
                if !ties.is_empty() {
                    out.shapes.push(Shape::quads(
                        Layer::Rail,
                        z,
                        layers::colors::RAIL_SLEEPER,
                        ties,
                    ).with_src_nodes(tr.node_ids.clone()));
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

/// Parse a metric tag value ("12", "12.5", "12 m", "12,5") as meters.
/// No range filter — building heights can exceed 100 m. Uses the shared
/// [`crate::defaults::parse_metric`].
fn parse_meters(v: &str) -> Option<f64> {
    crate::defaults::parse_metric(v)
}

/// Building height in meters: `height` tag, else `building:levels` × 3 m,
/// else a 6 m default (two floors). List values ("5;3") take the first.
pub(crate) fn building_height(t: &osmpbfreader::Tags) -> f64 {
    tag(t, "height")
        .and_then(parse_meters)
        .or_else(|| {
            tag(t, "building:levels")
                .and_then(|v| v.split(';').next())
                .and_then(parse_meters)
                .map(|l| l * 3.0)
        })
        .unwrap_or(6.0)
        .clamp(1.0, 1000.0)
}

/// Building min height in meters: `min_height` tag, else
/// `building:min_level` × 3 m, else 0.
pub(crate) fn building_min_height(t: &osmpbfreader::Tags) -> f64 {
    tag(t, "min_height")
        .and_then(parse_meters)
        .or_else(|| {
            tag(t, "building:min_level")
                .and_then(|v| v.split(';').next())
                .and_then(parse_meters)
                .map(|l| l * 3.0)
        })
        .unwrap_or(0.0)
        .clamp(0.0, 1000.0)
}

/// Buildings.
pub(crate) fn emit_buildings(
    objs: &Objects,
    outlines_with_parts: &std::collections::HashSet<i64>,
    out: &mut ProcessedTile,
) {
    for b in &objs.buildings {
        let mut shape = Shape::poly(
            Layer::Building,
            z_off_of(layer_of(&b.tags)),
            layers::colors::BUILDING,
            b.outer.clone(),
            b.holes.clone(),
        )
        .with_src_nodes(b.node_ids.clone())
        .with_min_zoom(building_min_zoom(&b.tags))
        .with_meta(meta_of_poly(b));
        // height data for the iso mode's building extrusion (inert in 2D)
        shape.building_height = building_height(&b.tags) as f32;
        shape.building_min_height = building_min_height(&b.tags) as f32;
        // outlines with building:parts anywhere in the dataset are not
        // extruded (iso) and not collision targets (drive) — the parts
        // replace them; the 2D rendering keeps the outline
        shape.building_has_parts = outlines_with_parts.contains(&b.osm_id);
        out.shapes.push(shape);
        out.stats.buildings += 1;
    }
}

/// `building:part` records for the iso mode's building extrusion. Parts are
/// NEVER emitted as 2D shapes (2D modes don't render them at all — they were
/// not even kept before the iso mode existed). Each part gets its height
/// range from its own tags. Outlines with parts ANYWHERE in the dataset are
/// flagged globally at index build (`Shape::building_has_parts`, see
/// [`crate::process::collect::building_outlines_with_parts`]) and never
/// extruded — parts replace them. The per-tile `outline_shape` link (when an
/// outline in this tile contains the part) additionally syncs the part's
/// occlusion dimming with the outline's 2D shape.
pub(crate) fn emit_building_parts(objs: &Objects, out: &mut ProcessedTile) {
    if objs.building_parts.is_empty() {
        return;
    }
    for p in &objs.building_parts {
        if p.outer.len() < 3 {
            continue;
        }
        let max_h = building_height(&p.tags);
        let min_h = building_min_height(&p.tags).min(max_h - 0.5).max(0.0);
        // containing outline in this tile (first vertex inside is enough —
        // parts are mapped inside their outline)
        let outline_shape = out
            .shapes
            .iter()
            .position(|s| {
                s.layer == Layer::Building
                    && matches!(&s.kind, ShapeKind::Poly { outer, holes, .. }
                        if point_in_poly(p.outer[0], outer, holes))
            });
        out.building_parts.push(BuildingPartRec {
            outer: p.outer.clone(),
            holes: p.holes.clone(),
            z_off: z_off_of(layer_of(&p.tags)),
            min_h: min_h as f32,
            max_h: max_h as f32,
            color: layers::colors::BUILDING.color,
            src_nodes: std::sync::Arc::from(p.node_ids.clone()),
            outline_shape,
        });
    }
}

/// Point features (street lamps, trees, bollards, manholes): style, size and
/// semantic kind per OSM tag. Returns None for nodes that are no renderable
/// point.
fn point_style_size(t: &osmpbfreader::Tags, p: V, objs: &Objects) -> Option<(Style, f64, PointKind)> {
    if tag(t, "highway") == Some("street_lamp") {
        Some((layers::colors::LAMP, 0.4, PointKind::Lamp))
    } else if tag(t, "amenity") == Some("trolley_bay") {
        // trolley bay node: a small cart return point, typically on parking
        // aisles in front of supermarkets
        Some((layers::colors::TROLLEY_BAY, 0.5, PointKind::TrolleyBay))
    } else if tag(t, "natural") == Some("tree") {
        // trees inside a building footprint or on a vehicle road surface are
        // mapping errors (the OSM node sits on the road/building geometry)
        // — skip them. Parking areas are exempt: trees in parking lots
        // (landscaped islands, along edges, between rows) are legitimate.
        let in_building = objs
            .buildings
            .iter()
            .any(|b| point_in_poly(p, &b.outer, &b.holes));
        let on_road = objs
            .areas
            .iter()
            .any(|a| {
                a.class.is_vehicle()
                    && a.class != HighwayClass::Parking
                    && point_in_poly(p, &a.outer, &a.holes)
            });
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
        let (Some(ll), Some(t)) = (ctx.data.nodes.get(nid), ctx.data.node_tags.get(&nid)) else {
            continue;
        };
        let p = V::new(crate::mercator::lon_to_x(ll.lon) - ctx.ox, crate::mercator::lat_to_y(ll.lat) - ctx.oy);
        let Some((style, size, kind)) = point_style_size(t, p, objs) else {
            continue;
        };
        let mut shape = Shape::point(
            Layer::Point,
            z_off_of(layer_of(t)),
            style,
            p,
            size,
            kind,
        );
        // lamp details for the iso mode's 3D lamp prop (mount type, height,
        // light color, facing direction) — parsed from the OSM tags at emit
        if kind == PointKind::Lamp {
            shape.lamp_mount = match tag(t, "lamp_mount")
                .or_else(|| tag(t, "support"))
            {
                Some("wall" | "wall_mounted" | "building") => 1,
                Some("wire" | "suspended" | "catenary" | "overhead") => 2,
                _ => 0,
            };
            shape.lamp_height = tag(t, "light:height")
                .or_else(|| tag(t, "height"))
                .and_then(crate::defaults::parse_metric)
                .map(|h| h.clamp(2.0, 20.0) as f32)
                .unwrap_or(0.0);
            shape.lamp_color = lamp_light_color(t);
            shape.lamp_direction = tag(t, "light:direction")
                .or_else(|| tag(t, "direction"))
                .and_then(parse_lamp_direction)
                .unwrap_or(f32::NAN);
        }
        out.shapes.push(shape);
        out.stats.points += 1;
    }
}

/// Parse an OSM direction tag (`direction` / `light:direction`) into a
/// world-space Z-rotation angle in radians — the direction the lamp arm
/// points. Accepts compass cardinals ("N", "north", "NE", ...), intercardinals
/// ("NNE", ...), and compass degrees ("0" = N, "90" = E, "180" = S,
/// "270" = W). Returns None for unparsable values.
///
/// World space: +x = east, +y = north (mercator). The angle is atan2(dy, dx)
/// of the facing direction, matching the prop spawner's rotation convention.
fn parse_lamp_direction(v: &str) -> Option<f32> {
    let v = v.trim().to_ascii_lowercase();
    // compass degrees: 0 = N, 90 = E, 180 = S, 270 = W
    // convert to math angle: math = (90 - compass) in degrees
    if let Ok(deg) = v.parse::<f64>() {
        if deg.is_finite() {
            let math_deg = 90.0 - deg;
            return Some(math_deg.to_radians() as f32);
        }
        return None;
    }
    // cardinal / intercardinal names
    let deg: f64 = match v.as_str() {
        "n" | "north" => 0.0,
        "nne" | "north-northeast" | "north_northeast" => 22.5,
        "ne" | "northeast" | "north-east" | "north_east" => 45.0,
        "ene" | "east-northeast" | "east_northeast" => 67.5,
        "e" | "east" => 90.0,
        "ese" | "east-southeast" | "east_southeast" => 112.5,
        "se" | "southeast" | "south-east" | "south_east" => 135.0,
        "sse" | "south-southeast" | "south_southeast" => 157.5,
        "s" | "south" => 180.0,
        "ssw" | "south-southwest" | "south_southwest" => 202.5,
        "sw" | "southwest" | "south-west" | "south_west" => 225.0,
        "wsw" | "west-southwest" | "west_southwest" => 247.5,
        "w" | "west" => 270.0,
        "wnw" | "west-northwest" | "west_northwest" => 292.5,
        "nw" | "northwest" | "north-west" | "north_west" => 315.0,
        "nnw" | "north-northwest" | "north_northwest" => 337.5,
        _ => return None,
    };
    let math_deg = 90.0 - deg;
    Some(math_deg.to_radians() as f32)
}

/// Light color of a street lamp from `light:colour` / `lamp_type` tags.
/// Returns the RGB tint for the lamp head's night-mode "on" state.
fn lamp_light_color(t: &osmpbfreader::Tags) -> [f32; 3] {
    if let Some(c) = tag(t, "light:colour").or_else(|| tag(t, "light:color")) {
        let c = c.trim().to_ascii_lowercase();
        return match c.as_str() {
            "white" => [1.0, 0.98, 0.92],
            "warm_white" => [1.0, 0.90, 0.75],
            "yellow" => [1.0, 0.85, 0.40],
            "orange" => [1.0, 0.65, 0.25],
            "red" => [1.0, 0.25, 0.15],
            "green" => [0.30, 1.0, 0.40],
            "blue" => [0.40, 0.55, 1.0],
            _ => [1.0, 0.74, 0.40],
        };
    }
    let lt = tag(t, "lamp_type")
        .or_else(|| tag(t, "light:method"))
        .or_else(|| tag(t, "light_source"))
        .unwrap_or("")
        .to_ascii_lowercase();
    if lt.contains("led") {
        [1.0, 0.98, 0.92]
    } else if lt.contains("sodium") || lt.contains("son") || lt.contains("sox") {
        [1.0, 0.74, 0.40]
    } else if lt.contains("mercury") {
        [0.80, 0.90, 1.0]
    } else if lt.contains("metal") && lt.contains("halide") {
        [1.0, 0.95, 0.85]
    } else if lt.contains("fluorescent") {
        [0.95, 1.0, 0.95]
    } else {
        [1.0, 0.74, 0.40]
    }
}

#[cfg(test)]
mod tests {
    use super::{
        building_height, building_min_height, ground_surface_of, island_surface_class, parse_maxspeed,
    };
    use crate::process::GroundSurface;
    use crate::testutil::tags;

    #[test]
    fn ground_surface_classification() {
        use GroundSurface::*;
        assert_eq!(ground_surface_of(&tags(&[("landuse", "grass")])), Grass);
        assert_eq!(ground_surface_of(&tags(&[("landuse", "meadow")])), Grass);
        assert_eq!(ground_surface_of(&tags(&[("leisure", "park")])), Grass);
        assert_eq!(ground_surface_of(&tags(&[("leisure", "garden")])), Grass);
        assert_eq!(ground_surface_of(&tags(&[("leisure", "pitch")])), Grass);
        assert_eq!(ground_surface_of(&tags(&[("surface", "grass")])), Grass);
        assert_eq!(ground_surface_of(&tags(&[("surface", "dirt")])), Dirt);
        assert_eq!(ground_surface_of(&tags(&[("surface", "sand")])), Sand);
        assert_eq!(ground_surface_of(&tags(&[("natural", "scrub")])), Scrub);
        assert_eq!(ground_surface_of(&tags(&[("landuse", "scrub")])), Scrub);
        assert_eq!(ground_surface_of(&tags(&[("surface", "scrub")])), Scrub);
        // water is not drivable (a barrier, like unmapped ground)
        assert_eq!(ground_surface_of(&tags(&[("natural", "water")])), Water);
        assert_eq!(ground_surface_of(&tags(&[("amenity", "fountain")])), Water);
        assert_eq!(ground_surface_of(&tags(&[("surface", "paving_stones")])), PavingStone);
        assert_eq!(ground_surface_of(&tags(&[("surface", "paved")])), PavingStone);
        assert_eq!(ground_surface_of(&tags(&[("surface", "sett")])), Sett);
        // built-up landuse without a surface tag is implicitly paved
        assert_eq!(ground_surface_of(&tags(&[("landuse", "residential")])), PavingStone);
        assert_eq!(ground_surface_of(&tags(&[("landuse", "commercial")])), PavingStone);
        assert_eq!(ground_surface_of(&tags(&[("landuse", "retail")])), PavingStone);
        // everything else is baseline (no penalty)
        assert_eq!(ground_surface_of(&tags(&[("landuse", "forest")])), Baseline);
        assert_eq!(ground_surface_of(&tags(&[("landuse", "industrial")])), Baseline);
        assert_eq!(ground_surface_of(&tags(&[("leisure", "track")])), Baseline);
        assert_eq!(ground_surface_of(&tags(&[("surface", "asphalt")])), Baseline);
        assert_eq!(ground_surface_of(&tags(&[])), Baseline);
        // the surface tag wins over the landuse/leisure value
        assert_eq!(
            ground_surface_of(&tags(&[("landuse", "grass"), ("surface", "sand")])),
            Sand
        );
        assert_eq!(
            ground_surface_of(&tags(&[("landuse", "grass"), ("surface", "dirt")])),
            Dirt
        );
        assert_eq!(
            ground_surface_of(&tags(&[("natural", "scrub"), ("surface", "grass")])),
            Grass
        );
        assert_eq!(
            ground_surface_of(&tags(&[("landuse", "grass"), ("surface", "sett")])),
            Sett
        );
        assert_eq!(
            ground_surface_of(&tags(&[("landuse", "residential"), ("surface", "grass")])),
            Grass
        );
        // a present but unrecognized surface tag does not trigger the
        // implicit paving-stone class
        assert_eq!(
            ground_surface_of(&tags(&[("landuse", "residential"), ("surface", "concrete")])),
            Baseline
        );
    }

    #[test]
    fn traffic_island_surface_class() {
        use GroundSurface::*;
        // without surface/landuse tags the island defaults to sett (the
        // render default) — drivable with the sett penalty
        assert_eq!(island_surface_class(&tags(&[])), Sett);
        assert_eq!(
            island_surface_class(&tags(&[("area:highway", "traffic_island")])),
            Sett
        );
        // an explicit surface tag classifies as that surface
        assert_eq!(island_surface_class(&tags(&[("surface", "grass")])), Grass);
        assert_eq!(island_surface_class(&tags(&[("surface", "sett")])), Sett);
        assert_eq!(island_surface_class(&tags(&[("surface", "asphalt")])), Baseline);
        assert_eq!(
            island_surface_class(&tags(&[("surface", "paving_stones")])),
            PavingStone
        );
        // a landuse tag is the surface, mirroring the render default
        assert_eq!(island_surface_class(&tags(&[("landuse", "grass")])), Grass);
        assert_eq!(island_surface_class(&tags(&[("landuse", "forest")])), Baseline);
    }

    #[test]
    fn building_height_parsing() {
        assert_eq!(building_height(&tags(&[("building", "yes")])), 6.0, "default");
        assert_eq!(building_height(&tags(&[("height", "12")])), 12.0);
        assert_eq!(building_height(&tags(&[("height", "12.5 m")])), 12.5);
        assert_eq!(
            building_height(&tags(&[("building:levels", "4")])),
            12.0,
            "levels x 3m"
        );
        assert_eq!(
            building_height(&tags(&[("building:levels", "4;2")])),
            12.0,
            "list takes the first value"
        );
        assert_eq!(
            building_height(&tags(&[("height", "20"), ("building:levels", "4")])),
            20.0,
            "explicit height wins"
        );
        assert_eq!(building_height(&tags(&[("height", "abc")])), 6.0, "garbage -> default");
        assert_eq!(building_height(&tags(&[("height", "3ft")])), 6.0, "trailing unit -> default");
        assert_eq!(building_height(&tags(&[("height", "2,5")])), 2.5, "decimal comma");
        assert_eq!(building_height(&tags(&[("height", "12mm")])), 6.0, "double m suffix rejected");
    }

    #[test]
    fn building_min_height_parsing() {
        assert_eq!(building_min_height(&tags(&[("building", "yes")])), 0.0);
        assert_eq!(building_min_height(&tags(&[("min_height", "5")])), 5.0);
        assert_eq!(
            building_min_height(&tags(&[("building:min_level", "2")])),
            6.0,
            "min_level x 3m"
        );
        assert_eq!(
            building_min_height(&tags(&[("min_height", "7"), ("building:min_level", "2")])),
            7.0,
            "explicit min_height wins"
        );
    }

    #[test]
    fn parse_maxspeed_basic_values() {
        assert_eq!(parse_maxspeed("50"), Some(50.0));
        assert_eq!(parse_maxspeed("30"), Some(30.0));
        assert_eq!(parse_maxspeed("50 km/h"), Some(50.0));
        assert_eq!(parse_maxspeed("50 kmh"), Some(50.0));
        assert_eq!(parse_maxspeed(" 50 "), Some(50.0));
    }

    #[test]
    fn parse_maxspeed_implicit_values() {
        assert_eq!(parse_maxspeed("walk"), Some(5.0));
        assert_eq!(parse_maxspeed("DE:urban"), Some(50.0));
        assert_eq!(parse_maxspeed("DE:rural"), Some(100.0));
        assert_eq!(parse_maxspeed("none"), None);
        assert_eq!(parse_maxspeed("unlimited"), None);
        assert_eq!(parse_maxspeed("DE:motorway"), None);
    }

    #[test]
    fn parse_maxspeed_mph_converted_before_range_filter() {
        // The range filter (0 < v < 500) is applied AFTER unit conversion,
        // so the bound is in km/h. 30 mph = 48.3 km/h passes; 400 mph =
        // 643.7 km/h exceeds 500 km/h and is rejected.
        assert_eq!(parse_maxspeed("30 mph"), Some(30.0 * 1.60934));
        assert_eq!(parse_maxspeed("310 mph"), Some(310.0 * 1.60934)); // ~499 km/h, just under
        assert_eq!(parse_maxspeed("400 mph"), None); // ~644 km/h, over the limit
    }

    #[test]
    fn parse_maxspeed_rejects_invalid() {
        assert_eq!(parse_maxspeed("0"), None);
        assert_eq!(parse_maxspeed("-5"), None);
        assert_eq!(parse_maxspeed("500"), None); // at the boundary, excluded
        assert_eq!(parse_maxspeed("600"), None);
        assert_eq!(parse_maxspeed("fast"), None);
        assert_eq!(parse_maxspeed(""), None);
    }
}
