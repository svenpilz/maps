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
    /// Water areas (`natural=water`): rendered after all ground polygons
    /// (landuse, leisure, natural, parking, places — sort_key guarantees
    /// they draw after landuse and leisure), so a pond stays visible on the
    /// park grass or forest it lies in. Below the rail bed and the road
    /// surfaces: roads, bridges and fords stay on top of rivers, exactly
    /// like before. LOD like landuse — the layer is visible from zoom 10
    /// on; the per-shape min zoom keeps small water out until zoom 15 (see
    /// [`water_min_zoom`]).
    Water,
    RoadSurface,
    /// Leisure facilities (pitch, track, ...) mapped on top of an
    /// `area:highway` plaza: rendered above the road surface so the facility
    /// stays visible (a sports track on a pedestrian area is not road).
    LeisureOnRoad,
    /// Fountain areas (`amenity=fountain`): rendered above ground and
    /// road surfaces (after landuse, leisure and road polygons) so a
    /// fountain stays visible on the park grass or plaza paving it stands
    /// on. LOD like buildings — the layer is visible from zoom 14 on.
    Fountain,
    /// Track bed of train/tram tracks outside road geometry: ballast strip +
    /// crossties. Before buildings, below road surfaces (at a grade crossing
    /// the road is what is on top of the bed).
    Rail,
    Lane,
    LaneDivider,
    Crossing,
    StopLine,
    /// The two steel rail lines of a track — always above road markings, so
    /// tracks stay visible where they cross or run inside a road.
    RailLine,
    Kerb,
    /// Buildings draw above ALL road layers (surfaces, lane strips, markings,
    /// kerbs, steps, rail lines) within the same OSM layer, so a building
    /// covering a road hides it completely — e.g. a `tunnel=building_passage`
    /// at layer 0 under its building (reported bug: way/130650325, the
    /// passage's lane strips used to paint over the building). Still below
    /// Fence and Point (fences along walls and wall lamps stay visible).
    Building,
    Fence,
    /// Step edge lines of `highway=steps` / `area:highway=steps` — perpendicular
    /// bars across the path, above the road surface and below markings.
    Steps,
    Point,
}

impl Layer {
    pub fn z(self) -> f32 {
        match self {
            Layer::Landuse => 0.0,
            Layer::Leisure => 1.0,
            // water areas after all ground polygons, below rail bed + roads
            Layer::Water => 2.0,
            Layer::RoadSurface => 10.0,
            Layer::LeisureOnRoad => 15.0,
            // fountains above ground and road surfaces, below buildings
            Layer::Fountain => 16.0,
            Layer::Rail => 5.0,
            // above every road layer (Kerb 44) so a same-layer building covers
            // a road and all its features; below Fence (45) and Point (50)
            Layer::Building => 44.5,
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
            // step edges above the road surface, below markings
            Layer::Steps => 30.0,
            Layer::Point => 50.0,
        }
    }

    /// LOD: is this layer rendered at the given OSM-style zoom level?
    /// Zooming out: below 18 all line features (kerbs, fences — including
    /// closed lines that are not an area) are skipped along with the shader
    /// patterns, point features drop out from zoom 17 down, road markings
    /// (lanes, dividers, crossings, stop lines) below 16, tracks (rail bed
    /// and rail lines) below 15, buildings and fountains below 14, landuse,
    /// leisure and water areas below 10 (small water keeps its per-shape
    /// min zoom 15 on top of the layer threshold).
    pub fn visible_at_zoom(self, zoom: f64) -> bool {
        match self {
            Layer::Landuse => zoom >= 10.0,
            Layer::Leisure => zoom >= 10.0,
            // water areas like landuse: from zoom 10 on (rivers/canals/lakes
            // have no per-shape min zoom, so the layer threshold governs;
            // smaller water keeps min zoom 15 — see water_min_zoom)
            Layer::Water => zoom >= 10.0,
            Layer::RoadSurface => true,
            Layer::LeisureOnRoad => zoom >= 10.0,
            // fountains with building-like LOD: from zoom 14 on, like the
            // Building layer
            Layer::Fountain => zoom >= 14.0,
            Layer::Rail => zoom >= 15.0,
            Layer::RailLine => zoom >= 15.0,
            Layer::Building => zoom >= 14.0,
            // line features (kerbs, fences — also closed non-area lines)
            // only from zoom 18 on, together with the shader patterns
            Layer::Kerb => zoom >= 18.0,
            Layer::Fence => zoom >= 18.0,
            // step edges with the line features (from zoom 18 on)
            Layer::Steps => zoom >= 18.0,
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

/// Min zoom for a water area, from its `water` tag. `water=river|canal|lake`
/// renders like landuse — 0.0, i.e. no per-shape min zoom, so the Water
/// layer threshold (zoom 10) governs. All other water (ponds, basins,
/// untagged `natural=water`) renders like the small `area:highway`
/// polygons (traffic islands, footway/cycleway/path/service areas): from
/// zoom 15 on, so small water does not clutter zoomed-out views. Fountains
/// are not governed by this — they render on the Fountain layer (zoom 14).
pub fn water_min_zoom(water: Option<&str>) -> f64 {
    match water {
        Some("river" | "canal" | "lake") => 0.0,
        _ => 15.0,
    }
}

/// Pattern detail factor for a zoom level and pattern: 1 above the ramp end,
/// 0 at and below zoom 18, linear in between. The sett, paving-stone and
/// pebblestone patterns carry the highest-frequency features (thin
/// joints/gaps between small stones), so they alias earliest when the
/// viewport changes; their ramp is wider (full detail only from zoom 22) so
/// the high-frequency features fade out sooner. Other patterns ramp from 18
/// to 20.
pub fn pattern_detail(zoom: f64, p: Pattern) -> f32 {
    let span = match p {
        Pattern::Sett | Pattern::PavingStone | Pattern::Pebblestone => 4.0,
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
    /// `natural=water` / `amenity=fountain` areas: a choppy wind-ripple
    /// surface — three interfering, stretched wave trains with meandering
    /// crests plus patchy specular glints, all zero-mean around the base
    /// color so the static average equals the base color.
    Water,
    /// `surface=pebblestone`: small round pebbles (~12 cm) packed tightly
    /// with thin dark joints — smaller and rounder than setts, with
    /// per-pebble size, position and shade variation.
    Pebblestone,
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
            Pattern::Water => 7,
            Pattern::Pebblestone => 8,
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
            // wind-ripple chop with ~1.5-2 m wavelengths inside the cell
            Pattern::Water => 4.0,
            // one ~12 cm pebble per cell, rendered 25% larger than real
            // pebbles like the other stone patterns
            Pattern::Pebblestone => 0.125 * 1.25,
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
            // the water pattern is zero-mean around the base color by
            // construction (sines + interference products average out, the
            // glint peak's measured mean is subtracted in the shader — see
            // app/pattern.wgsl), so the solid stand-in is the base color
            Pattern::Water => [1.0, 1.0, 1.0],
            // numerically integrated from the WGSL pebblestone() (see
            // app/pattern.wgsl): tight small pebbles, thin joints — between
            // sett and paving stone
            Pattern::Pebblestone => [0.801, 0.801, 0.801],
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
        let street: [Layer; 15] = [
            Layer::Landuse,
            Layer::Leisure,
            Layer::Water,
            Layer::RoadSurface,
            Layer::LeisureOnRoad,
            Layer::Fountain,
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
        // water areas like landuse: from zoom 10 on
        assert!(!Layer::Water.visible_at_zoom(9.9));
        assert!(Layer::Water.visible_at_zoom(10.0));
        // fountains with building-like LOD: from zoom 14
        assert!(!Layer::Fountain.visible_at_zoom(13.9));
        assert!(Layer::Fountain.visible_at_zoom(14.0));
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
        for p in [Pattern::Asphalt, Pattern::Grass, Pattern::Scrub, Pattern::RailBed, Pattern::Water] {
            assert_eq!(pattern_detail(20.0, p), 1.0);
            assert!((pattern_detail(19.0, p) - 0.5).abs() < 1e-6);
        }
    }

    #[test]
    fn water_lod() {
        use super::water_min_zoom;
        // river/canal/lake water renders like landuse: no per-shape min zoom,
        // the Water layer threshold (zoom 10) governs
        for v in ["river", "canal", "lake"] {
            assert_eq!(water_min_zoom(Some(v)), 0.0, "{v}");
        }
        // all other water renders like the small area:highway areas (zoom 15)
        for v in [Some("pond"), Some("basin"), Some("reservoir"), None] {
            assert_eq!(water_min_zoom(v), 15.0, "{v:?}");
        }
        // the Water layer (natural=water areas) renders after all ground
        // polygons (landuse, leisure) but below the rail bed and road
        // surfaces, so roads/bridges stay on top of rivers
        assert!(Layer::Water.z() > Layer::Landuse.z(), "after landuse");
        assert!(Layer::Water.z() > Layer::Leisure.z(), "after leisure");
        assert!(Layer::Water.z() < Layer::Rail.z(), "below rail bed");
        assert!(Layer::Water.z() < Layer::RoadSurface.z(), "below roads");
        assert!(Layer::Water.z() < Layer::LeisureOnRoad.z());
        // the Fountain layer (amenity=fountain) renders after landuse,
        // leisure and road surfaces, but below road markings and buildings
        // alike (buildings sit above the markings, fountains below both)
        assert!(Layer::Fountain.z() > Layer::Landuse.z(), "after landuse");
        assert!(Layer::Fountain.z() > Layer::Leisure.z(), "after leisure");
        assert!(Layer::Fountain.z() > Layer::RoadSurface.z(), "after roads");
        assert!(Layer::Fountain.z() > Layer::LeisureOnRoad.z());
        assert!(Layer::Fountain.z() < Layer::Building.z(), "below buildings");
        assert!(Layer::Fountain.z() < Layer::Lane.z(), "below markings");
        // fountains draw after water areas too
        assert!(Layer::Fountain.z() > Layer::Water.z());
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
        // water: shader id 7, zero-mean pattern -> solid stand-in is the base
        assert_eq!(Pattern::Water.id(), 7);
        assert_eq!(Pattern::Water.avg_factor(), [1.0, 1.0, 1.0]);
        assert_eq!(Pattern::Water.avg_add(), [0.0, 0.0, 0.0]);
        assert!(Pattern::Water.cell() > 0.0);
    }
}
