//! German defaults (FGSV / StVO marking standards), as commonly used in
//! OSM-based renderers. All in meters unless noted.

use crate::osm::HighwayClass;

/// Default total road width (both directions) per highway class, when neither
/// `width` nor `lanes` is mapped. German typical carriageway widths.
pub fn default_width_de(class: HighwayClass) -> f64 {
    match class {
        HighwayClass::Motorway => 12.0, // 2x 3.75m lanes + median-ish; conservative
        HighwayClass::MotorwayLink | HighwayClass::Trunk | HighwayClass::TrunkLink => 7.5,
        HighwayClass::Primary | HighwayClass::PrimaryLink => 7.5,
        HighwayClass::Secondary | HighwayClass::SecondaryLink => 7.0,
        HighwayClass::Tertiary | HighwayClass::TertiaryLink => 6.5,
        HighwayClass::Residential | HighwayClass::Unclassified => 6.0,
        HighwayClass::LivingStreet => 5.0,
        HighwayClass::Service => 3.0, // one narrow lane — no lanes-based width estimation
        HighwayClass::Busway => 7.0,
        HighwayClass::Track => 3.0,
        HighwayClass::Pedestrian => 6.0,
        HighwayClass::Footway => 2.5,
        HighwayClass::Cycleway => 2.0,
        HighwayClass::Path | HighwayClass::Steps | HighwayClass::Corridor => 1.5,
        _ => 6.0,
    }
}

/// Default lanes per direction when nothing is mapped (Germany).
pub fn default_lanes_per_direction_de(class: HighwayClass) -> (u32, u32) {
    match class {
        HighwayClass::Motorway
        | HighwayClass::MotorwayLink
        | HighwayClass::Trunk
        | HighwayClass::TrunkLink => (2, 2),
        HighwayClass::Primary
        | HighwayClass::PrimaryLink
        | HighwayClass::Secondary
        | HighwayClass::SecondaryLink
        | HighwayClass::Tertiary
        | HighwayClass::TertiaryLink
        | HighwayClass::Residential
        | HighwayClass::Unclassified
        | HighwayClass::LivingStreet
        | HighwayClass::Service => (1, 1),
        _ => (0, 0), // footway/cycleway/path etc. have no vehicle lanes
    }
}

/// Standard lane width (Fahrstreifenbreite) for German roads.
pub const LANE_WIDTH_DE: f64 = 3.5;
/// Narrow lane width used for residential/service (typical 3.0m or less).
pub const LANE_WIDTH_NARROW_DE: f64 = 3.0;

/// Width of a lane divider marking (Fahrbahnmarkierung, normal line 0.12m).
pub const LANE_LINE_WIDTH_DE: f64 = 0.12;
/// Width of the solid center line between directions (often a Breitstrich).
pub const CENTER_LINE_WIDTH_DE: f64 = 0.12;
/// Stop line (Haltlinie) width.
pub const STOP_LINE_WIDTH_DE: f64 = 0.5;
/// Dashed lane line (Leitlinie / Fahrstreifenbegrenzung, RMS 2.1.3):
/// ratio dash:gap = 1:2 outside junctions, 1:1 inside junctions; dash length
/// 3 m on urban roads, 6 m on motorways (gap doubles accordingly).
pub const DASH_LEN_DE: f64 = 3.0;
pub const DASH_GAP_DE: f64 = 6.0;
/// Motorway (BAB) dashed line: 6 m dash / 12 m gap (RMS 2.1.3).
pub const DASH_LEN_MOTORWAY_DE: f64 = 6.0;
pub const DASH_GAP_MOTORWAY_DE: f64 = 12.0;
/// Dashed edge lines of a marked pedestrian crossing (Fußgängerfurt,
/// `crossing:markings=dashes`, RMS 4.8.2): Schmalstriche with 0.50 m dash
/// and 0.20 m gap; the two lines are ~4 m apart (the crossing width).
pub const CROSSING_DASH_LEN_DE: f64 = 0.5;
pub const CROSSING_DASH_GAP_DE: f64 = 0.2;
/// Kerb rendered width.
pub const KERB_WIDTH_DE: f64 = 0.15;
/// Fence rendered width (thin black line).
pub const FENCE_WIDTH_DE: f64 = 0.10;
/// Default 3D fence height (m) when no `height` tag is mapped — typical
/// German garden / chain-link fence.
pub const FENCE_HEIGHT_DE: f64 = 1.2;
/// Default 3D railing height (m) for `fence_type=railing` when no `height`
/// tag is mapped — typical baluster railing height.
pub const FENCE_RAILING_HEIGHT_DE: f64 = 1.0;
/// Zebra crossing stripe width / gap.
pub const ZEBRA_STRIPE_DE: f64 = 0.5;
pub const ZEBRA_GAP_DE: f64 = 0.5;
/// Zebra stripe length along the road (= crossing width); overridden by the
/// crossing way's `width` tag when mapped.
pub const ZEBRA_WIDTH_DE: f64 = 4.0;
/// Turn arrow (Zeichen 297 Pfeilmarkierung) length along the lane.
pub const ARROW_LEN_DE: f64 = 3.0;
/// Arrow shaft width.
pub const ARROW_SHAFT_W_DE: f64 = 0.35;
/// Arrow head width.
pub const ARROW_HEAD_W_DE: f64 = 0.9;
/// Arrow head length.
pub const ARROW_HEAD_LEN_DE: f64 = 0.8;
/// Sideways bend length of a turn arrow before the head.
pub const ARROW_BEND_DE: f64 = 0.5;
/// Standard track gauge (Regelspurweite) for railway=rail: the two rails are
/// drawn as two lines at +/- gauge/2 from the way centerline.
pub const RAIL_GAUGE_DE: f64 = 1.435;
/// Rendered width of one rail line.
pub const RAIL_LINE_WIDTH_DE: f64 = 0.14;
/// Minimum width of the rendered ballast bed under a track outside road
/// geometry.
pub const RAIL_BALLAST_W_DE: f64 = 3.2;
/// Crosstie (sleeper) spacing along the track.
pub const SLEEPER_SPACING_DE: f64 = 0.6;
/// Crosstie width (along the track).
pub const SLEEPER_WIDTH_DE: f64 = 0.24;
