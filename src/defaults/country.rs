//! Country detection from dataset bounds and the per-country defaults API.

use super::de::*;
use crate::osm::HighwayClass;

/// Country detected from dataset bounds. Easy to extend.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Country {
    De,
    #[default]
    Other,
}

impl Country {
    /// Detect from (min_lon, min_lat, max_lon, max_lat) of the dataset.
    pub fn from_bounds(bounds: Option<(f64, f64, f64, f64)>) -> Country {
        // Germany bounding box (approx, incl. islands)
        const DE: (f64, f64, f64, f64) = (5.5, 47.0, 15.5, 55.5);
        if let Some((minlon, minlat, maxlon, maxlat)) = bounds {
            let cx = f64::midpoint(minlon, maxlon);
            let cy = f64::midpoint(minlat, maxlat);
            if cx >= DE.0 && cx <= DE.2 && cy >= DE.1 && cy <= DE.3 {
                return Country::De;
            }
        }
        Country::Other
    }

    // Only Germany is researched so far; other countries fall back to the
    // German defaults. Extend by adding per-country tables here.
    pub fn default_width(&self, class: HighwayClass) -> f64 {
        default_width_de(class)
    }

    pub fn default_lanes(&self, class: HighwayClass) -> (u32, u32) {
        default_lanes_per_direction_de(class)
    }

    pub fn lane_line_width(&self) -> f64 {
        LANE_LINE_WIDTH_DE
    }
    pub fn center_line_width(&self) -> f64 {
        CENTER_LINE_WIDTH_DE
    }
    pub fn stop_line_width(&self) -> f64 {
        STOP_LINE_WIDTH_DE
    }
    /// Dash length/gap for a lane divider of the given highway class:
    /// motorways use 6 m/12 m, junctions (innerorts) use 1:1 (3 m/3 m),
    /// other roads 3 m/6 m (RMS 2.1.3).
    pub fn dash_for(&self, class: HighwayClass, junction: bool) -> (f64, f64) {
        if matches!(class, HighwayClass::Motorway | HighwayClass::Trunk) {
            (DASH_LEN_MOTORWAY_DE, DASH_GAP_MOTORWAY_DE)
        } else if junction {
            (DASH_LEN_DE, DASH_LEN_DE)
        } else {
            (DASH_LEN_DE, DASH_GAP_DE)
        }
    }
    /// Dash length/gap for crossing edge lines (Fußgängerfurt, RMS 4.8.2):
    /// 0.50 m dash / 0.20 m gap.
    pub fn crossing_dash(&self) -> (f64, f64) {
        (CROSSING_DASH_LEN_DE, CROSSING_DASH_GAP_DE)
    }
    pub fn kerb_width(&self) -> f64 {
        KERB_WIDTH_DE
    }
    pub fn fence_width(&self) -> f64 {
        FENCE_WIDTH_DE
    }
    /// Default 3D fence height (m) when no `height` tag is mapped.
    pub fn fence_height(&self) -> f64 {
        FENCE_HEIGHT_DE
    }
    /// Default 3D railing height (m) for `fence_type=railing` when no
    /// `height` tag is mapped.
    pub fn fence_railing_height(&self) -> f64 {
        FENCE_RAILING_HEIGHT_DE
    }
    pub fn lane_width(&self, class: HighwayClass) -> f64 {
        match class {
            HighwayClass::Residential
            | HighwayClass::Unclassified
            | HighwayClass::LivingStreet
            | HighwayClass::Service
            | HighwayClass::Track => LANE_WIDTH_NARROW_DE,
            _ => LANE_WIDTH_DE,
        }
    }
}
