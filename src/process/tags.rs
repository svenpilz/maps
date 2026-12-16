//! OSM tag interpretation: layer, oneway, lane counts, widths, and the
//! classification of ways into polygon kinds / crossings.

use crate::defaults::{parse_int, parse_width_m, Country};
use crate::osm::class::HighwayClass;
use crate::osm::model::tag;

/// The lane-count / turn tags: they activate lane markings (see
/// `lanes::lane_markings_enabled`) and are copied from an `area:highway` way
/// onto its road view (`Road::for_area`, which also copies `lane_markings`).
pub(crate) const LANE_KEYS: [&str; 6] = [
    "lanes",
    "lanes:forward",
    "lanes:backward",
    "turn:lanes",
    "turn:lanes:forward",
    "turn:lanes:backward",
];

/// Non-road polygon class, shared by the way and relation classification
/// (checked in this order when a way carries several of these tags).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum PolyKind {
    /// `place=square` (town squares, plazas) — rendered only with an
    /// explicit `surface` tag (see [`poly_kind`]).
    Place,
    Building,
    /// `building:part` — kept for the iso mode's building extrusion only;
    /// 2D modes never emit them (see [`super::emit::emit_building_parts`]).
    BuildingPart,
    Landuse,
    Leisure,
    /// `natural=scrub|water` and `amenity=fountain` ground polygons (other
    /// `natural` values stay unrendered, as before)
    Natural,
    /// `amenity=trolley_bay` area — shopping cart return bay, typically on
    /// parking aisles in front of supermarkets.
    TrolleyBay,
}

pub(crate) fn poly_kind(t: &osmpbfreader::Tags) -> Option<PolyKind> {
    // amenity=parking is NOT classified here — closed parking ways are
    // collected as Areas (HighwayClass::Parking) in collect_ways, treated
    // like area:highway with linking to highway=service,service=parking_aisle.
    // amenity=trolley_bay areas are small ground polygons (cart return bays
    // on parking aisles), checked before the building/landuse classifications
    // so a trolley bay with a building tag still renders as a trolley bay.
    if tag(t, "amenity") == Some("trolley_bay") {
        return Some(PolyKind::TrolleyBay);
    }
    // place=square renders only with an explicit `surface` tag — without
    // one it is a named place boundary, not a mapped ground surface:
    // rendering it as paved ground overpaints whatever is mapped inside it
    // (reported bug: landuse=grass way/552484177 inside place=square
    // way/574290095 "Innsbrucker Platz"). An unsurfaced square falls
    // through to the classifications below (a place=square + landuse=grass
    // way renders as the grass, a place=square + building as the building).
    if tag(t, "place") == Some("square") && tag(t, "surface").is_some() {
        return Some(PolyKind::Place);
    }
    // `building=no` / `building:part=no` are explicit negations, not buildings
    let building = tag(t, "building").filter(|v| *v != "no");
    let building_part = tag(t, "building:part").filter(|v| *v != "no");
    match (
        building,
        building_part,
        tag(t, "landuse"),
        tag(t, "leisure"),
        tag(t, "natural"),
    ) {
        (Some(_), _, _, _, _) => Some(PolyKind::Building),
        (None, Some(_), _, _, _) => Some(PolyKind::BuildingPart),
        (None, None, Some(_), _, _) => Some(PolyKind::Landuse),
        (None, None, None, Some(_), _) => Some(PolyKind::Leisure),
        (None, None, None, None, Some("scrub" | "water")) => Some(PolyKind::Natural),
        // amenity=fountain areas are renderable water ground polygons —
        // only when the way carries no other area tag (a fountain way with
        // e.g. a building tag is a building instead). poly_kind only decides
        // WHETHER a way is a ground polygon and cannot distinguish fountain
        // from water (both are PolyKind::Natural); the layer choice happens
        // in emit_ground, where amenity=fountain wins (Layer::Fountain) even
        // when natural=water is tagged alongside — see tests/scenes.rs
        (None, None, None, None, None) if tag(t, "amenity") == Some("fountain") => Some(PolyKind::Natural),
        _ => None,
    }
}

/// Is this `footway|cycleway|path` highway way a crossing?
pub(crate) fn is_crossing_way(t: &osmpbfreader::Tags) -> bool {
    tag(t, "footway") == Some("crossing")
        || tag(t, "cycleway") == Some("crossing")
        || tag(t, "path") == Some("crossing")
        || tag(t, "crossing").is_some()
}

/// Does this way form a `railway=platform` area (closed ring or `area=yes`)?
pub(crate) fn is_platform_area(t: &osmpbfreader::Tags, closed: bool) -> bool {
    tag(t, "railway") == Some("platform")
        && (closed || tag(t, "area") == Some("yes"))
}

/// The marking pattern of a `road_marking=restriction` area (Sperrfläche).
/// Defaults to diagonal stripes (`area:highway=prohibited` without a
/// pattern tag renders as stripes too).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum RestrictionPattern {
    /// Diagonal white stripes (Zeichen 298/299 Sperrfläche).
    Stripes,
    /// Zigzag lines.
    Zigzag,
}

pub(crate) fn restriction_pattern(t: &osmpbfreader::Tags) -> RestrictionPattern {
    match tag(t, "pattern") {
        Some("zigzag") => RestrictionPattern::Zigzag,
        _ => RestrictionPattern::Stripes,
    }
}

/// `layer` tag as f64 when present, parsable and finite; None = inherit from
/// the object's context (used by kerbs/fences, which inherit the area layer).
/// Non-finite values (NaN, inf) are rejected — they would poison `z_off`.
pub(crate) fn opt_layer_of(t: &osmpbfreader::Tags) -> Option<f64> {
    tag(t, "layer")
        .and_then(|v| v.trim().parse::<f64>().ok())
        .filter(|v| v.is_finite())
}

/// `layer` tag as f64; missing/unparsable counts as the default layer 0.
pub(crate) fn layer_of(t: &osmpbfreader::Tags) -> f64 {
    opt_layer_of(t).unwrap_or(0.0)
}

pub(crate) fn parse_oneway(t: &osmpbfreader::Tags, class: HighwayClass) -> i8 {
    if matches!(tag(t, "junction"), Some("circular" | "roundabout")) {
        return 1;
    }
    match tag(t, "oneway") {
        Some("yes" | "true" | "1") => 1,
        Some("-1" | "reverse") => -1,
        Some("no" | "false" | "0") => 0,
        _ => match class {
            HighwayClass::Motorway | HighwayClass::MotorwayLink => 1,
            _ => 0,
        },
    }
}

/// Fold lane counts into the oneway direction: oneway=1 -> all forward,
/// oneway=-1 -> all backward, else unchanged.
pub(crate) fn fold_oneway(oneway: i8, lf: u32, lb: u32) -> (u32, u32) {
    match oneway {
        1 => (lf + lb, 0),
        -1 => (0, lf + lb),
        _ => (lf, lb),
    }
}

pub(crate) fn resolve_lanes(t: &osmpbfreader::Tags, class: HighwayClass, country: Country) -> (u32, u32) {
    let fwd = tag(t, "lanes:forward").and_then(parse_int);
    let bwd = tag(t, "lanes:backward").and_then(parse_int);
    let total = tag(t, "lanes").and_then(parse_int);
    if let (Some(f), Some(b)) = (fwd, bwd) {
        return (f, b);
    }
    // oneway: the caller folds both groups into the travel direction, so a
    // lone directional tag IS the total — don't assume a symmetric opposite
    // group (that would double the lane count after folding)
    let ow = parse_oneway(t, class);
    if let Some(f) = fwd {
        if ow != 0 {
            return (f, 0);
        }
        let total = total.unwrap_or(f * 2);
        return (f, total.saturating_sub(f));
    }
    if let Some(b) = bwd {
        if ow != 0 {
            return (0, b);
        }
        let total = total.unwrap_or(b * 2);
        return (total.saturating_sub(b), b);
    }
    if let Some(total) = total {
        if total == 0 {
            return (0, 0);
        }
        let f = total.div_ceil(2);
        return (f, total - f);
    }
    // No explicit lane count: turn lanes define the lanes per direction —
    // a turn:lanes tag must activate the lane markings (dividers + arrows).
    let count_turns = |v: &str| -> u32 {
        v.split('|').filter(|s| !s.trim().is_empty()).count() as u32
    };
    let (df, db) = country.default_lanes(class);
    let fwd_tag = tag(t, "turn:lanes:forward");
    let plain_tag = tag(t, "turn:lanes");
    let tf = fwd_tag.or(plain_tag).map_or(df, count_turns);
    let tb = match tag(t, "turn:lanes:backward") {
        Some(v) => count_turns(v),
        // no turn tags at all: class default
        None if fwd_tag.is_none() && plain_tag.is_none() => db,
        // oneway: backward lanes would be folded into forward by the
        // caller — don't add the default on top of the turn count
        None if ow != 0 => 0,
        // plain turn:lanes on a bidirectional road: same both ways
        None if plain_tag.is_some() => tf,
        None => db,
    };
    (tf, tb)
}

pub(crate) fn resolve_width(t: &osmpbfreader::Tags, class: HighwayClass, country: Country) -> f64 {
    if let Some(w) = tag(t, "width").and_then(parse_width_m) {
        return w;
    }
    // highway=service: don't estimate the width from lane counts — service
    // roads (driveways, parking aisles, access roads) are typically narrow
    // single-lane tracks whose mapped `lanes=*` (when present at all) says
    // nothing reliable about the physical width. Use the class default (one
    // narrow lane) unless an explicit `width` is mapped (reported bug:
    // service ways rendered far too wide from lanes-based estimation).
    if class == HighwayClass::Service {
        return country.default_width(class);
    }
    let (lf, lb) = resolve_lanes(t, class, country);
    let n = lf + lb;
    if n > 0 {
        let lw = country.lane_width(class);
        return n as f64 * lw + (n - 1) as f64 * country.lane_line_width();
    }
    country.default_width(class)
}

/// Slack added to every reach: marking ribbons, stop-line bars and clip
/// epsilons extend derived geometry slightly beyond the object's own
/// geometry. Over-estimating is safe (a tile collects an object it does not
/// need), under-estimating loses cross-tile context.
const REACH_SLACK: f64 = 0.5;
/// Polygon objects derive no geometry beyond their ring, but stop-line bars
/// along area boundaries and restriction outlines extend ~half a line width.
const POLY_SLACK: f64 = 0.5;

/// Reach of a barrier line (`barrier=kerb|fence`): half the ribbon width.
fn barrier_reach(b: &str, country: Country) -> f64 {
    let w = match b {
        "kerb" => country.kerb_width(),
        "fence" => country.fence_width(),
        _ => 0.0,
    };
    w / 2.0 + REACH_SLACK
}

/// Reach of a track way: half the ballast bed width (crossties stay inside).
fn rail_reach(t: &osmpbfreader::Tags, rw: &str) -> f64 {
    let gauge = tag(t, "gauge")
        .and_then(crate::defaults::parse_gauge_m)
        .unwrap_or(crate::defaults::RAIL_GAUGE_DE);
    let ballast = if rw == "rail" {
        (gauge + 1.8).max(crate::defaults::RAIL_BALLAST_W_DE)
    } else {
        (gauge + 1.4).max(2.6)
    };
    ballast / 2.0 + REACH_SLACK
}

/// Crossing strip width: the `width` tag if present, else ZEBRA_WIDTH_DE
/// for zebra crossings, else 3.0 for edge-line crossings. Single source of
/// truth used by Crossing::width(), way_reach, and process_crossing.
pub(crate) fn crossing_width(t: &osmpbfreader::Tags) -> f64 {
    if let Some(w) = tag(t, "width").and_then(parse_width_m) {
        return w;
    }
    let markings = tag(t, "crossing:markings");
    let crossing_tag = tag(t, "crossing");
    let zebra = matches!(markings, Some("zebra" | "zebra_crossing" | "ladder"))
        || matches!(crossing_tag, Some("zebra"));
    if zebra {
        crate::defaults::ZEBRA_WIDTH_DE
    } else {
        3.0
    }
}

/// How far a way's DERIVED geometry (extruded surfaces, crossing strips,
/// ribbons, markings) can extend beyond its node bbox. Mirrors the branch
/// structure of `collect::collect_ways` — the tile index collects a way into
/// every tile its derived geometry can touch, so boundary-crossing surfaces
/// are emitted (clipped) by each tile they enter.
pub(crate) fn way_reach(t: &osmpbfreader::Tags, closed: bool, country: Country) -> f64 {
    let mut reach = 0.0f64;
    if tag(t, "area:highway").is_some()
        || is_platform_area(t, closed)
        || (tag(t, "amenity") == Some("parking") && closed)
    {
        reach = POLY_SLACK;
    } else if let Some(h) = tag(t, "highway") {
        let class = HighwayClass::from_tag(h);
        if class.is_crossing_candidate() && is_crossing_way(t) {
            // crossing strip plus the kerb-to-kerb inflation of its markings
            let w = crossing_width(t);
            reach = w / 2.0 + 0.25 + REACH_SLACK;
        } else {
            reach = resolve_width(t, class, country) / 2.0 + REACH_SLACK;
        }
    } else if poly_kind(t).is_some() {
        reach = POLY_SLACK;
        // a closed polygon way can still carry a linear barrier
        if let Some(b) = tag(t, "barrier") {
            reach = reach.max(barrier_reach(b, country));
        }
    } else if let Some(b) = tag(t, "barrier") {
        reach = barrier_reach(b, country);
    } else if let Some(rw) = tag(t, "railway") {
        if matches!(rw, "rail" | "tram" | "light_rail") {
            reach = rail_reach(t, rw);
        }
    } else if tag(t, "man_made") == Some("bridge") {
        reach = POLY_SLACK;
    }
    // restriction markings are collected independently of the branch above
    if tag(t, "road_marking") == Some("restriction") && tag(t, "area:highway").is_none() {
        reach = reach.max(country.lane_line_width() / 2.0 + REACH_SLACK);
    }
    reach
}

/// Reach of a relation's derived geometry, mirroring
/// `collect::collect_relations` (rings assembled from member ways stay
/// inside the member bboxes, so only tag-driven extensions count).
pub(crate) fn rel_reach(t: &osmpbfreader::Tags, country: Country) -> f64 {
    if tag(t, "area:highway").is_some()
        || tag(t, "railway") == Some("platform")
        || tag(t, "amenity") == Some("parking")
    {
        POLY_SLACK
    } else if tag(t, "road_marking") == Some("restriction") {
        country.lane_line_width() / 2.0 + REACH_SLACK
    } else if poly_kind(t).is_some() {
        POLY_SLACK
    } else {
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testutil::tags;

    #[test]
    fn poly_kind_order() {
        // amenity=parking is NOT a PolyKind — it is collected as an Area
        // (HighwayClass::Parking) in collect_ways. A parking+building way
        // classifies as Building (parking is handled before poly_kind).
        assert_eq!(poly_kind(&tags(&[("amenity", "parking"), ("building", "yes")])), Some(PolyKind::Building));
        assert_eq!(poly_kind(&tags(&[("amenity", "parking")])), None);
        assert_eq!(poly_kind(&tags(&[("building", "yes"), ("landuse", "grass")])), Some(PolyKind::Building));
        assert_eq!(poly_kind(&tags(&[("landuse", "grass"), ("leisure", "park")])), Some(PolyKind::Landuse));
        assert_eq!(poly_kind(&tags(&[("leisure", "park")])), Some(PolyKind::Leisure));
        assert_eq!(poly_kind(&tags(&[("barrier", "kerb")])), None);
        // natural=scrub and natural=water are renderable ground polygons;
        // other natural values (tree, ...) are kept at load but not rendered
        // as ground; amenity=fountain areas render as water
        assert_eq!(poly_kind(&tags(&[("natural", "scrub")])), Some(PolyKind::Natural));
        assert_eq!(poly_kind(&tags(&[("natural", "water")])), Some(PolyKind::Natural));
        assert_eq!(poly_kind(&tags(&[("amenity", "fountain")])), Some(PolyKind::Natural));
        // a fountain way with another area tag classifies as that instead
        assert_eq!(poly_kind(&tags(&[("amenity", "fountain"), ("building", "yes")])), Some(PolyKind::Building));
        // ... including a natural tag: natural=water classifies as Natural
        // via the natural arm above (both arms return PolyKind::Natural —
        // the fountain-vs-water layer choice is emit_ground's, where
        // amenity=fountain wins); other natural values are not renderable
        // ground at all
        assert_eq!(poly_kind(&tags(&[("amenity", "fountain"), ("natural", "water")])), Some(PolyKind::Natural));
        assert_eq!(poly_kind(&tags(&[("amenity", "fountain"), ("natural", "tree")])), None);
        assert_eq!(poly_kind(&tags(&[("natural", "tree")])), None);
        // place=square renders only with an explicit surface tag; without
        // one it is ignored and falls through to the other classifications
        assert_eq!(poly_kind(&tags(&[("place", "square")])), None);
        assert_eq!(poly_kind(&tags(&[("place", "square"), ("surface", "paving_stones")])), Some(PolyKind::Place));
        // a surfaced square still beats building/landuse/leisure (checked
        // before them); an unsurfaced one falls through to them
        assert_eq!(poly_kind(&tags(&[("place", "square"), ("surface", "sett"), ("building", "yes")])), Some(PolyKind::Place));
        assert_eq!(poly_kind(&tags(&[("place", "square"), ("building", "yes")])), Some(PolyKind::Building));
        assert_eq!(poly_kind(&tags(&[("place", "square"), ("landuse", "grass")])), Some(PolyKind::Landuse));
        // other place values are not rendered
        assert_eq!(poly_kind(&tags(&[("place", "city")])), None);
        assert_eq!(poly_kind(&tags(&[("place", "neighbourhood")])), None);
    }

    #[test]
    fn crossing_detection() {
        assert!(is_crossing_way(&tags(&[("footway", "crossing")])));
        assert!(is_crossing_way(&tags(&[("crossing", "zebra")])));
        assert!(!is_crossing_way(&tags(&[("footway", "sidewalk")])));
    }

    #[test]
    fn oneway_folding() {
        let de = Country::De;
        let t = tags(&[("lanes", "3"), ("oneway", "yes")]);
        let (lf, lb) = resolve_lanes(&t, HighwayClass::Residential, de);
        // oneway fold happens in make_road, not resolve_lanes
        assert_eq!((lf, lb), (2, 1));
    }

    #[test]
    fn service_width_not_estimated_from_lanes() {
        // highway=service: width comes from the explicit width tag or the
        // class default (one narrow lane) — never from lanes-based estimation
        // (reported bug: service ways rendered far too wide)
        let de = Country::De;
        // explicit width wins
        assert_eq!(
            resolve_width(&tags(&[("highway", "service"), ("width", "5.5")]), HighwayClass::Service, de),
            5.5
        );
        // no width tag: class default (one narrow lane), not lanes-based
        assert_eq!(
            resolve_width(&tags(&[("highway", "service")]), HighwayClass::Service, de),
            de.default_width(HighwayClass::Service)
        );
        // even with explicit lanes tags, the width is NOT estimated from them
        assert_eq!(
            resolve_width(&tags(&[("highway", "service"), ("lanes", "2")]), HighwayClass::Service, de),
            de.default_width(HighwayClass::Service)
        );
        // other classes keep the lanes-based estimation
        let w = resolve_width(&tags(&[("highway", "residential"), ("lanes", "2")]), HighwayClass::Residential, de);
        assert!(w > de.default_width(HighwayClass::Residential), "residential lanes=2 should exceed default width");
    }
}
