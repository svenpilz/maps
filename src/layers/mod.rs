//! Render layers, surface patterns and zoom-level-of-detail rules.
//! Styles (colors, pattern/color mapping) live in [`style`].

mod style;

pub use style::*;

/// Render layer. Base z-order comes from [`Layer::z`] (NOT the declaration
/// order here); draw order within a layer is insertion order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Layer {
    Landuse,
    Leisure,
    RoadSurface,
    /// Leisure facilities (pitch, track, ...) mapped on top of an
    /// `area:highway` plaza: rendered above the road surface so the facility
    /// stays visible (a sports track on a pedestrian area is not road).
    LeisureOnRoad,
    /// Track bed of train/tram tracks outside road geometry: ballast strip +
    /// crossties. Before buildings, below road surfaces (at a grade crossing
    /// the road is what is on top of the bed).
    Rail,
    Building,
    Lane,
    LaneDivider,
    Crossing,
    StopLine,
    /// The two steel rail lines of a track — always above road markings, so
    /// tracks stay visible where they cross or run inside a road.
    RailLine,
    Kerb,
    Fence,
    Point,
}

impl Layer {
    pub fn z(self) -> f32 {
        match self {
            Layer::Landuse => 0.0,
            Layer::Leisure => 1.0,
            Layer::RoadSurface => 10.0,
            Layer::LeisureOnRoad => 15.0,
            Layer::Rail => 5.0,
            Layer::Building => 20.0,
            Layer::Lane => 40.0,
            Layer::LaneDivider => 41.0,
            Layer::Crossing => 42.0,
            Layer::StopLine => 43.0,
            // rail lines above all road markings, below kerbs/fences
            Layer::RailLine => 43.5,
            // kerbs are drawn after the road surface and after all markings
            Layer::Kerb => 44.0,
            // fences on top of everything linear (black line)
            Layer::Fence => 45.0,
            Layer::Point => 50.0,
        }
    }

    /// LOD: is this layer rendered at the given OSM-style zoom level?
    /// Zooming out: below 18 all line features (kerbs, fences — including
    /// closed lines that are not an area) are skipped along with the shader
    /// patterns, point features drop out from zoom 17 down, road markings
    /// (lanes, dividers, crossings, stop lines) below 16, tracks (rail bed
    /// and rail lines) below 15, buildings below 14, landuse below 10.
    pub fn visible_at_zoom(self, zoom: f64) -> bool {
        match self {
            Layer::Landuse => zoom >= 10.0,
            Layer::Leisure => zoom >= 10.0,
            Layer::RoadSurface => true,
            Layer::LeisureOnRoad => zoom >= 10.0,
            Layer::Rail => zoom >= 15.0,
            Layer::RailLine => zoom >= 15.0,
            Layer::Building => zoom >= 14.0,
            // line features (kerbs, fences — also closed non-area lines)
            // only from zoom 18 on, together with the shader patterns
            Layer::Kerb => zoom >= 18.0,
            Layer::Fence => zoom >= 18.0,
            // all road markings only from zoom 16 on
            Layer::Lane => zoom >= 16.0,
            Layer::LaneDivider => zoom >= 16.0,
            Layer::Crossing => zoom >= 16.0,
            Layer::StopLine => zoom >= 16.0,
            // point features only when zoomed in past 17 (from zoom 17 and
            // below they are not rendered)
            Layer::Point => zoom > 17.0,
        }
    }
}

/// Above this zoom, surfaces are rendered with shader patterns; at this zoom
/// and below, as solid colors (the pattern's static average color, so the
/// transition is seamless and subpixel patterns don't flicker on camera
/// moves). Below zoom 19 a 0.25 m pattern cell is under ~1 px at Berlin
/// latitude, i.e. pure aliasing noise.
pub fn patterns_enabled(zoom: f64) -> bool {
    zoom > 18.0
}

/// Min zoom at which an `area:highway` / `railway=platform` polygon of the
/// given class renders. Small non-vehicle areas (traffic islands,
/// footway/cycleway/path/service areas) only from zoom 15 on, platform
/// areas only from zoom 14.5, `area:highway=track` areas only from zoom 14;
/// other vehicle areas and everything else always.
pub fn area_min_zoom(class: crate::osm::HighwayClass) -> f64 {
    match class {
        crate::osm::HighwayClass::TrafficIsland
        | crate::osm::HighwayClass::Footway
        | crate::osm::HighwayClass::Cycleway
        | crate::osm::HighwayClass::Path
        | crate::osm::HighwayClass::Service => 15.0,
        crate::osm::HighwayClass::Platform => 14.5,
        crate::osm::HighwayClass::Track => 14.0,
        _ => 0.0,
    }
}

/// Min zoom at which a road of the given class renders as an extruded surface
/// (a `highway=*` way without a corresponding `area:highway` polygon).
/// `highway=track` (field/forest tracks) only from zoom 14 on — below that
/// only the proper road network renders; everything else always (the
/// RoadSurface layer itself is always visible).
pub fn road_min_zoom(class: crate::osm::HighwayClass) -> f64 {
    match class {
        crate::osm::HighwayClass::Track => 14.0,
        _ => 0.0,
    }
}

/// Pattern detail factor for a zoom level and pattern: 1 above the ramp end,
/// 0 at and below zoom 18, linear in between. The sett and paving-stone
/// patterns carry the highest-frequency features (thin joints/gaps between
/// small stones), so they alias earliest when the viewport changes; their
/// ramp is wider (full detail only from zoom 22) so the high-frequency
/// features fade out sooner. Other patterns ramp from 18 to 20.
pub fn pattern_detail(zoom: f64, p: Pattern) -> f32 {
    let span = match p {
        Pattern::Sett | Pattern::PavingStone => 4.0,
        _ => 2.0,
    };
    ((zoom - 18.0) / span).clamp(0.0, 1.0) as f32
}

/// Surface pattern rendered in-shader as if part of the geometry.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Pattern {
    Grass,
    Scrub,
    PavingStone,
    Sett,
    Asphalt,
    /// `landuse=rail` / `landuse=railway`: a mix of gravel (ballast), scrub
    /// and dirt patches.
    RailBed,
    /// `natural=tree` points: a radial canopy gradient (bright center,
    /// shaded rim, leaf noise) over the point's unit disk. Not a world-
    /// anchored surface pattern — the shader reads the per-vertex unit-disk
    /// UV directly (see mesh.rs), so the cell size is a dummy.
    TreeCanopy,
}

impl Pattern {
    /// Shader pattern id.
    pub fn id(self) -> u32 {
        match self {
            Pattern::Asphalt => 0,
            Pattern::PavingStone => 1,
            Pattern::Sett => 2,
            Pattern::Grass => 3,
            Pattern::Scrub => 4,
            Pattern::RailBed => 5,
            Pattern::TreeCanopy => 6,
        }
    }
    /// Characteristic cell size in meters used by the shader. Sized to real
    /// slabs/stones (sidewalk plates ~0.5 m, setts ~0.25 m) and rendered 25%
    /// larger than that so the pattern stays legible at high zoom instead of
    /// aliasing into noise; the sett/paving-stone cells were enlarged by
    /// another 25% on top (plates 0.78125 m, setts 0.390625 m).
    pub fn cell(self) -> f32 {
        match self {
            Pattern::Asphalt => 0.5,
            Pattern::PavingStone => 0.5 * 1.25 * 1.25,
            Pattern::Sett => 0.25 * 1.25 * 1.25,
            Pattern::Grass => 0.25,
            Pattern::Scrub => 0.4,
            Pattern::RailBed => 0.5,
            // unused by the shader (the canopy reads the unit-disk UV), but
            // must be non-zero so the phase computation stays finite
            Pattern::TreeCanopy => 1.0,
        }
    }
    /// Static average of the shader pattern over one cell, as a multiplier
    /// on the base color (integrated numerically from the WGSL pattern
    /// functions). Used as the solid color when patterns are off (low zoom
    /// and software renderers). Keep in sync with AVG_F in app/pattern.wgsl.
    pub fn avg_factor(self) -> [f32; 3] {
        match self {
            Pattern::Asphalt => [1.0, 1.0, 1.0],
            Pattern::PavingStone => [0.878, 0.878, 0.878],
            Pattern::Sett => [0.783, 0.783, 0.783],
            Pattern::Grass => [0.989, 1.006, 0.987],
            Pattern::Scrub => [0.650, 0.735, 0.465],
            // numerically integrated from the WGSL rail_bed() (see
            // app/pattern.wgsl); gravel + scrub + dirt mix
            Pattern::RailBed => [0.886, 0.879, 0.798],
            // numerically integrated from the WGSL tree_canopy() over the
            // unit disk
            Pattern::TreeCanopy => [0.993, 0.998, 0.970],
        }
    }
    /// Additive part of the pattern's average (asphalt's speckle); keep in
    /// sync with AVG_ADD in app/pattern.wgsl.
    pub fn avg_add(self) -> [f32; 3] {
        match self {
            Pattern::Asphalt => [0.0012, 0.0012, 0.0012],
            _ => [0.0, 0.0, 0.0],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Layer, Pattern};

    #[test]
    fn pattern_cell_sizes() {
        // sett / paving stone cells are 25% larger than the (already 25%
        // enlarged) base stone sizes: setts 0.25 -> 0.390625, plates
        // 0.5 -> 0.78125
        assert!((Pattern::Sett.cell() - 0.25 * 1.25 * 1.25).abs() < 1e-6);
        assert!((Pattern::PavingStone.cell() - 0.5 * 1.25 * 1.25).abs() < 1e-6);
        assert!((Pattern::Asphalt.cell() - 0.5).abs() < 1e-6);
    }

    #[test]
    fn point_layer_is_drawn_after_all_street_features() {
        // point features (trees, lamps, bollards) must sort after every
        // street feature (road surface, markings, kerbs, fences, ...) of the
        // same OSM layer — within one z_off the layer z decides, and Point
        // is the topmost layer
        let street: [Layer; 13] = [
            Layer::Landuse,
            Layer::Leisure,
            Layer::RoadSurface,
            Layer::LeisureOnRoad,
            Layer::Rail,
            Layer::Building,
            Layer::Lane,
            Layer::LaneDivider,
            Layer::Crossing,
            Layer::StopLine,
            Layer::RailLine,
            Layer::Kerb,
            Layer::Fence,
        ];
        for l in street {
            assert!(
                Layer::Point.z() > l.z(),
                "Point ({}) must be above {l:?} ({})",
                Layer::Point.z(),
                l.z()
            );
        }
    }

    #[test]
    fn lod_thresholds() {
        use super::{area_min_zoom, pattern_detail, patterns_enabled, Layer, Pattern};
        use crate::osm::HighwayClass;
        // solid colors (no shader patterns) from zoom 18 and below
        assert!(!patterns_enabled(18.0));
        assert!(!patterns_enabled(15.0));
        assert!(patterns_enabled(18.5));
        assert!(patterns_enabled(19.0));
        // point features not rendered from zoom 17 and below
        assert!(!Layer::Point.visible_at_zoom(17.0));
        assert!(!Layer::Point.visible_at_zoom(16.9));
        assert!(Layer::Point.visible_at_zoom(17.1));
        assert!(Layer::Point.visible_at_zoom(18.0));
        // all road markings only from zoom 16 on
        for l in [Layer::Lane, Layer::LaneDivider, Layer::Crossing, Layer::StopLine] {
            assert!(!l.visible_at_zoom(15.9), "{l:?} must be hidden below 16");
            assert!(l.visible_at_zoom(16.0), "{l:?} must show from 16");
        }
        // buildings only from zoom 14 on
        assert!(!Layer::Building.visible_at_zoom(13.9));
        assert!(Layer::Building.visible_at_zoom(14.0));
        // line features (kerbs, fences) only from zoom 18 on, with patterns
        for l in [Layer::Kerb, Layer::Fence] {
            assert!(!l.visible_at_zoom(17.9), "{l:?} must be hidden below 18");
            assert!(l.visible_at_zoom(18.0), "{l:?} must show from 18");
        }
        // tracks (rail bed + rail lines) only from zoom 15 on
        for l in [Layer::Rail, Layer::RailLine] {
            assert!(!l.visible_at_zoom(14.9), "{l:?} must be hidden below 15");
            assert!(l.visible_at_zoom(15.0), "{l:?} must show from 15");
        }
        // small non-vehicle areas (islands, footway/cycleway/path/service
        // areas) from zoom 15, platform areas from zoom 14.5
        for c in [
            HighwayClass::TrafficIsland,
            HighwayClass::Footway,
            HighwayClass::Cycleway,
            HighwayClass::Path,
            HighwayClass::Service,
        ] {
            assert_eq!(area_min_zoom(c), 15.0, "{c:?}");
        }
        assert_eq!(area_min_zoom(HighwayClass::Platform), 14.5);
        // area:highway=track only from zoom 14 on
        assert_eq!(area_min_zoom(HighwayClass::Track), 14.0);
        assert_eq!(area_min_zoom(HighwayClass::Tertiary), 0.0);
        assert_eq!(area_min_zoom(HighwayClass::Residential), 0.0);
        // same for extruded road surfaces of highway=track ways
        assert_eq!(super::road_min_zoom(HighwayClass::Track), 14.0);
        assert_eq!(super::road_min_zoom(HighwayClass::Residential), 0.0);
        assert_eq!(super::road_min_zoom(HighwayClass::Service), 0.0);
        // sett / paving stone fade their high-frequency features over a wider
        // ramp (18 -> 22) than the other patterns (18 -> 20)
        for p in [Pattern::Sett, Pattern::PavingStone] {
            assert_eq!(pattern_detail(18.0, p), 0.0);
            assert_eq!(pattern_detail(20.0, p), 0.5);
            assert_eq!(pattern_detail(22.0, p), 1.0);
            assert!((pattern_detail(19.0, p) - 0.25).abs() < 1e-6);
        }
        for p in [Pattern::Asphalt, Pattern::Grass, Pattern::Scrub, Pattern::RailBed] {
            assert_eq!(pattern_detail(20.0, p), 1.0);
            assert!((pattern_detail(19.0, p) - 0.5).abs() < 1e-6);
        }
    }

    #[test]
    fn pattern_avg_factors() {
        use super::Pattern;
        // asphalt averages to (about) its base color plus a tiny speckle add
        assert!((Pattern::Asphalt.avg_factor()[0] - 1.0).abs() < 0.01);
        assert!(Pattern::Asphalt.avg_add()[0] > 0.0);
        // sett renders brighter than its old average but still darker than
        // asphalt (whose factor is 1.0)
        let s = Pattern::Sett.avg_factor()[0];
        assert!(s > 0.75 && s < 1.0, "sett avg factor {s}");
        // paving stone joints darken the average below the base
        assert!(Pattern::PavingStone.avg_factor()[0] < 1.0);
        // tree canopy: shader id 6, dummy cell (the shader reads the unit
        // disk UV), average factor ~1 so the solid stand-in keeps the base
        // tree color (numerically integrated)
        assert_eq!(Pattern::TreeCanopy.id(), 6);
        assert_eq!(Pattern::TreeCanopy.cell(), 1.0);
        let f = Pattern::TreeCanopy.avg_factor();
        for c in f {
            assert!((c - 1.0).abs() < 0.05, "canopy avg factor {f:?}");
        }
        assert_eq!(Pattern::TreeCanopy.avg_add(), [0.0, 0.0, 0.0]);
    }
}
