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
    Parking,
    Building,
    Landuse,
    Leisure,
    /// `natural=scrub` ground polygons (other `natural` values stay
    /// unrendered, as before)
    Natural,
}

pub(crate) fn poly_kind(t: &osmpbfreader::Tags) -> Option<PolyKind> {
    if tag(t, "amenity") == Some("parking") {
        Some(PolyKind::Parking)
    } else if tag(t, "building").is_some() {
        Some(PolyKind::Building)
    } else if tag(t, "landuse").is_some() {
        Some(PolyKind::Landuse)
    } else if tag(t, "leisure").is_some() {
        Some(PolyKind::Leisure)
    } else if tag(t, "natural") == Some("scrub") {
        Some(PolyKind::Natural)
    } else {
        None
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

/// `layer` tag as f64 when present and parsable; None = inherit from the
/// object's context (used by kerbs/fences, which inherit the area layer).
pub(crate) fn opt_layer_of(t: &osmpbfreader::Tags) -> Option<f64> {
    tag(t, "layer").and_then(|v| v.trim().parse::<f64>().ok())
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
    if let Some(f) = fwd {
        let total = total.unwrap_or(f * 2);
        return (f, total.saturating_sub(f));
    }
    if let Some(b) = bwd {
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
    let ow = parse_oneway(t, class);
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
    let (lf, lb) = resolve_lanes(t, class, country);
    let n = lf + lb;
    if n > 0 {
        let lw = country.lane_width(class);
        return n as f64 * lw + (n - 1) as f64 * country.lane_line_width();
    }
    country.default_width(class)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testutil::tags;

    #[test]
    fn poly_kind_order() {
        // parking beats building beats landuse beats leisure (check order)
        assert_eq!(poly_kind(&tags(&[("amenity", "parking"), ("building", "yes")])), Some(PolyKind::Parking));
        assert_eq!(poly_kind(&tags(&[("building", "yes"), ("landuse", "grass")])), Some(PolyKind::Building));
        assert_eq!(poly_kind(&tags(&[("landuse", "grass"), ("leisure", "park")])), Some(PolyKind::Landuse));
        assert_eq!(poly_kind(&tags(&[("leisure", "park")])), Some(PolyKind::Leisure));
        assert_eq!(poly_kind(&tags(&[("barrier", "kerb")])), None);
        // natural=scrub is a renderable ground polygon; other natural values
        // (water, ...) are kept at load but not rendered as ground
        assert_eq!(poly_kind(&tags(&[("natural", "scrub")])), Some(PolyKind::Natural));
        assert_eq!(poly_kind(&tags(&[("natural", "water")])), None);
        assert_eq!(poly_kind(&tags(&[("natural", "tree")])), None);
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
}
