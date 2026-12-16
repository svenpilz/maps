//! Shape styles: base colors, surface pattern/color mapping from OSM tags.

use super::Pattern;
use crate::osm::HighwayClass;

/// Style of a shape: base color (linear-ish rgba, we use srgb values directly)
/// plus optional surface pattern and alpha override.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Style {
    pub color: [f32; 4],
    pub pattern: Option<Pattern>,
    pub alpha: f32,
}

impl Style {
    pub const fn solid(r: f32, g: f32, b: f32) -> Style {
        Style {
            color: [r, g, b, 1.0],
            pattern: None,
            alpha: 1.0,
        }
    }
    pub const fn with_alpha(mut self, a: f32) -> Style {
        self.alpha = a;
        self
    }
    pub const fn with_pattern(mut self, p: Pattern) -> Style {
        self.pattern = Some(p);
        self
    }
    /// Solid stand-in for a patterned surface (zoomed out / software
    /// renderers without shader patterns): the pattern's static average color
    /// over one cell (see [`Pattern::avg_factor`]), so the solid rendering
    /// matches what the pattern looks like from afar.
    pub fn pattern_avg(&self) -> [f32; 4] {
        match self.pattern {
            Some(p) => {
                let f = p.avg_factor();
                let a = p.avg_add();
                [
                    (self.color[0] * f[0] + a[0]).clamp(0.0, 1.0),
                    (self.color[1] * f[1] + a[1]).clamp(0.0, 1.0),
                    (self.color[2] * f[2] + a[2]).clamp(0.0, 1.0),
                    self.color[3],
                ]
            }
            None => self.color,
        }
    }
    /// Hash key for material caches (color + alpha + pattern).
    /// Uses a fast FxHash-style mixer instead of SipHash (DefaultHasher) —
    /// this is called per shape spawn in the tile handler and SipHash is
    /// needlessly expensive for a non-adversarial cache key.
    pub fn key(&self) -> u64 {
        const K: u64 = 0x517c_c1b7_2722_0a95;
        let mut h = 0u64;
        for c in self.color {
            h = (h ^ (c.to_bits() as u64).rotate_left(5)).wrapping_mul(K);
        }
        h = (h ^ (self.alpha.to_bits() as u64)).wrapping_mul(K);
        // +1 inside the closure: None -> 0, Some(Asphalt id=0) -> 1, so the
        // two never collide (they currently never share a cache, but a
        // future refactor routing patterned styles through the solid path
        // would silently share materials otherwise).
        h = (h ^ self.pattern.map_or(0, |p| p.id() as u64 + 1)).wrapping_mul(K);
        h
    }
}

/// Parse an OSM `surface:colour` value: a named color or `#rgb`/`#rrggbb`
/// hex. Returns sRGB 0..1.
pub fn surface_colour(v: &str) -> Option<[f32; 3]> {
    let v = v.trim().to_ascii_lowercase();
    // muted, low-saturation tones (matched to aerial imagery, not pure hues)
    let named: [f32; 3] = match v.as_str() {
        "white" => [1.0, 1.0, 1.0],
        "black" => [0.02, 0.02, 0.02],
        "red" => [0.66, 0.50, 0.44],
        // sports surfaces (used as `surface` values on leisure=pitch/track)
        "tartan" => [0.63, 0.42, 0.35],
        "rubber" => [0.48, 0.36, 0.32],
        "artificial_turf" => [0.38, 0.58, 0.34],
        "green" => [0.35, 0.52, 0.35],
        "lime" => [0.55, 0.68, 0.35],
        "blue" => [0.32, 0.44, 0.66],
        "navy" => [0.20, 0.28, 0.48],
        "yellow" => [0.85, 0.72, 0.35],
        "orange" => [0.82, 0.55, 0.32],
        "purple" => [0.55, 0.40, 0.58],
        "magenta" | "fuchsia" => [0.72, 0.40, 0.60],
        "pink" => [0.85, 0.60, 0.66],
        "brown" => [0.52, 0.42, 0.32],
        "cyan" | "aqua" => [0.35, 0.65, 0.68],
        "teal" => [0.30, 0.50, 0.50],
        "olive" => [0.55, 0.55, 0.35],
        "maroon" => [0.55, 0.30, 0.32],
        "silver" => [0.75, 0.75, 0.77],
        "gray" | "grey" => [0.50, 0.50, 0.50],
        _ => {
            let hex = v.strip_prefix('#')?;
            let digit = |c: u8| (c as char).to_digit(16);
            let b = hex.as_bytes();
            return match hex.len() {
                // shorthand #abc expands to #aabbcc
                3 => Some([
                    (digit(b[0])? * 17) as f32 / 255.0,
                    (digit(b[1])? * 17) as f32 / 255.0,
                    (digit(b[2])? * 17) as f32 / 255.0,
                ]),
                6 => Some([
                    (digit(b[0])? * 16 + digit(b[1])?) as f32 / 255.0,
                    (digit(b[2])? * 16 + digit(b[3])?) as f32 / 255.0,
                    (digit(b[4])? * 16 + digit(b[5])?) as f32 / 255.0,
                ]),
                _ => None,
            };
        }
    };
    Some(named)
}

/// If a `surface:colour` value is present and parseable, override the style's
/// base color with it (the pattern stays, so the pattern shows the color).
fn with_surface_colour(mut s: Style, colour: Option<&str>) -> Style {
    if let Some(c) = colour.and_then(surface_colour) {
        s.color = [c[0], c[1], c[2], s.color[3]];
    }
    s
}

/// Apply an optional `surface` pattern and `surface:colour` override to a
/// base style.
fn with_surface(mut s: Style, surface: Option<&str>, colour: Option<&str>) -> Style {
    if let Some(p) = surface.and_then(surface_pattern) {
        s = s.with_pattern(p);
    }
    with_surface_colour(s, colour)
}

/// Map an OSM `surface` value to a pattern. Common values researched from the
/// OSM wiki; unknown -> None (solid asphalt-ish color).
pub fn surface_pattern(surface: &str) -> Option<Pattern> {
    match surface {
        // grass_paver (reinforced grass, e.g. emergency access and parking
        // aisles) renders as grass
        "grass" | "grass_paver" => Some(Pattern::Grass),
        "scrub" => Some(Pattern::Scrub),
        "paving_stones" | "paved" => Some(Pattern::PavingStone),
        "sett" | "cobblestone" | "unhewn_cobblestone" => Some(Pattern::Sett),
        "pebblestone" => Some(Pattern::Pebblestone),
        // concrete (incl. concrete:plates) renders like asphalt — same fine
        // pattern, just a brighter base color (see road_style)
        "asphalt" | "chipseal" | "metal" | "wood" | "concrete" | "concrete:plates" => {
            Some(Pattern::Asphalt)
        }
        _ => None,
    }
}

/// Base colors (sRGB 0..1), roughly OSM-carto inspired.
pub mod colors {
    use super::{Pattern, Style};
    pub const LANDUSE_DEFAULT: Style = Style::solid(0.78, 0.77, 0.74);
    pub const LANDUSE_GRASS: Style = Style::solid(0.56, 0.64, 0.46);
    pub const LANDUSE_FOREST: Style = Style::solid(0.46, 0.57, 0.41);
    /// Railway ground (`landuse=railway` / `landuse=rail`): a dirt brown,
    /// clearly lighter than the road asphalt so rail corridors read as
    /// ballast/dirt beds, not roads — but darker and browner than sand.
    pub const LANDUSE_RAILWAY: Style = Style::solid(0.66, 0.57, 0.44);
    /// Residential landuse (and its equivalents retail/commercial). From
    /// zoom 14 on this base color shows.
    pub const LANDUSE_RESIDENTIAL: Style = Style::solid(0.80, 0.79, 0.77);
    /// Below zoom 14 buildings are hidden, and the emitter renders these
    /// polygons in this color instead to simulate the built-up area from
    /// afar: the average of [`LANDUSE_RESIDENTIAL`] and [`BUILDING`], so the
    /// zoom-14 switch is a mild shift, not a jump to the full building gray.
    pub const LANDUSE_RESIDENTIAL_LOW_ZOOM: Style = Style::solid(0.71, 0.70, 0.685);
    pub const LANDUSE_COMMERCIAL: Style = Style::solid(0.76, 0.72, 0.71);
    pub const LANDUSE_INDUSTRIAL: Style = Style::solid(0.72, 0.68, 0.65);
    /// natural=scrub / landuse=scrub: darker than landuse=grass, and the
    /// scrub pattern (two-tone green-brown) gives it more contrast than the
    /// grass pattern.
    pub const NATURAL_SCRUB: Style = Style::solid(0.46, 0.54, 0.36).with_pattern(Pattern::Scrub);
    /// Water (`natural=water`, `amenity=fountain`): a muted blue with the
    /// water ripple pattern. Muted like the other ground colors (matched to
    /// aerial imagery, not a pure saturated blue).
    pub const WATER: Style = Style::solid(0.36, 0.50, 0.64).with_pattern(Pattern::Water);
    pub const LEISURE_PARK: Style = Style::solid(0.55, 0.65, 0.46);
    /// Running/sports track (`leisure=track`, tartan): reddish-brown.
    pub const LEISURE_TRACK: Style = Style::solid(0.64, 0.44, 0.36);
    pub const LEISURE_DEFAULT: Style = Style::solid(0.63, 0.69, 0.55);
    /// Track bed ballast (rendered under rail tracks outside road geometry).
    pub const RAIL_BALLAST: Style = Style::solid(0.82, 0.75, 0.62);
    /// Crossties (sleepers) of a track on ballast.
    pub const RAIL_SLEEPER: Style = Style::solid(0.33, 0.30, 0.27);
    pub const BUILDING: Style = Style::solid(0.62, 0.61, 0.60);
    pub const ROAD_ASPHALT: Style = Style::solid(0.32, 0.32, 0.34);
    /// Concrete: same fine pattern as asphalt, but a brighter base color.
    pub const ROAD_CONCRETE: Style = Style::solid(0.56, 0.56, 0.57);
    /// Unpaved dirt ground (`surface=dirt|compacted|unpaved|ground`): a dirt brown with the
    /// fine asphalt grain (the same idiom as concrete — own base color,
    /// asphalt pattern), so unpaved ways read as compacted earth rather than
    /// pavement. Darker and browner than the rail-bed dirt brown, clearly
    /// distinct from the pedestrian and asphalt grays.
    pub const ROAD_DIRT: Style = Style::solid(0.55, 0.45, 0.34);
    /// Light gray base — now only for `highway=track` (service roads render
    /// like normal roads, see [`road_style`]).
    pub const ROAD_LIGHT: Style = Style::solid(0.58, 0.58, 0.59);
    pub const PEDESTRIAN: Style = Style::solid(0.78, 0.76, 0.73);
    /// On-road cycle lanes — muted brick red, as in the Berlin aerial imagery
    /// (measured ~rgb(168,136,124) on the DOP, not a pure saturated red).
    pub const CYCLEWAY: Style = Style::solid(0.66, 0.53, 0.49);
    pub const KERB: Style = Style::solid(0.72, 0.72, 0.72);
    pub const FENCE: Style = Style::solid(0.0, 0.0, 0.0);
    /// Step edge lines on `highway=steps` — a darker shade than the
    /// pedestrian surface so the steps read as physical edges.
    pub const STEPS: Style = Style::solid(0.55, 0.53, 0.50);
    /// `amenity=trolley_bay` — shopping cart return bays. A muted metal-gray
    /// that reads as a small structure on the parking surface.
    pub const TROLLEY_BAY: Style = Style::solid(0.45, 0.47, 0.50);
    /// Train track rails (`railway=rail`): dark steel lines.
    pub const RAIL: Style = Style::solid(0.26, 0.26, 0.28);
    pub const MARKING: Style = Style::solid(0.95, 0.95, 0.95);
    pub const STOP_LINE: Style = Style::solid(0.95, 0.95, 0.95);
    pub const ZEBRA: Style = Style::solid(0.95, 0.95, 0.95);
    /// Tree points get the canopy gradient pattern (radial shading in the
    /// shader); the solid stand-in (`pattern_avg`) stays close to the flat
    /// base color for software renderers and low zoom.
    pub const TREE: Style = Style::solid(0.42, 0.54, 0.36).with_pattern(Pattern::TreeCanopy);
    pub const LAMP: Style = Style::solid(0.86, 0.79, 0.48);
    pub const BOLLARD: Style = Style::solid(0.72, 0.48, 0.42);
    /// Manhole covers (`man_made=manhole`): cast iron, dark gray. Typical
    /// German road manhole covers are NW 600 (DIN EN 124) -> 0.6 m
    /// diameter -> 0.3 m radius (the emit code's default size).
    pub const MANHOLE: Style = Style::solid(0.25, 0.25, 0.27);
}

/// Landuse color by OSM value. Tuned to match aerial imagery (Berlin DOP):
/// roofs/ground are mid-gray, vegetation muted green, rail corridors very
/// light brown (ballast).
pub fn landuse_style(value: &str, surface: Option<&str>, colour: Option<&str>) -> Style {
    let mut s = match value {
        "forest" | "wood" => colors::LANDUSE_FOREST,
        "grass" | "meadow" | "greenfield" | "village_green" | "recreation_ground" => {
            colors::LANDUSE_GRASS
        }
        // retail and commercial render like residential
        "residential" | "retail" | "commercial" => colors::LANDUSE_RESIDENTIAL,
        "industrial" => colors::LANDUSE_INDUSTRIAL,
        // railway landuse renders as ballast bed with a gravel/scrub/dirt
        // pattern (bridge-mapped ones are rendered as regular bridges
        // instead — see osm collect)
        "railway" | "rail" => colors::LANDUSE_RAILWAY.with_pattern(Pattern::RailBed),
        "scrub" => colors::NATURAL_SCRUB,
        _ => colors::LANDUSE_DEFAULT,
    };
    if let Some(p) = surface.and_then(surface_pattern) {
        s = s.with_pattern(p);
    }
    // vegetation values always get a vegetation pattern, overriding the
    // surface tag's pattern
    if matches!(value, "grass" | "meadow" | "forest" | "wood" | "scrub") {
        s = s.with_pattern(if matches!(value, "forest" | "wood" | "scrub") {
            Pattern::Scrub
        } else {
            Pattern::Grass
        });
    }
    with_surface_colour(s, colour)
}

/// `natural=*` ground polygons (currently collected for `scrub` and `water`).
pub fn natural_style(value: &str, surface: Option<&str>, colour: Option<&str>) -> Style {
    // water ignores a `surface` tag (water is water) — same as water_style
    if value == "water" {
        return water_style(colour);
    }
    let s = match value {
        // scrub: darker than and a bit more contrast than landuse=grass
        "scrub" => colors::NATURAL_SCRUB,
        _ => colors::LANDUSE_DEFAULT,
    };
    with_surface(s, surface, colour)
}

/// Water areas (`natural=water`, `amenity=fountain`): the water ripple
/// pattern; an explicit `surface:colour` overrides the base color (the
/// pattern stays). A `surface` tag is ignored — water is water.
pub fn water_style(colour: Option<&str>) -> Style {
    with_surface_colour(colors::WATER, colour)
}

/// Leisure values that are facilities mapped *on* a surface (a sports track
/// or pitch on a pedestrian plaza): rendered above road surfaces
/// (`Layer::LeisureOnRoad`), so the facility stays visible where an
/// `area:highway` polygon overlaps it.
pub fn leisure_on_road(value: &str) -> bool {
    matches!(
        value,
        "pitch" | "track" | "sports_centre" | "playground" | "dog_park" | "golf_course" | "stadium"
    )
}

pub fn leisure_style(value: &str, surface: Option<&str>, colour: Option<&str>) -> Style {
    let s = match value {
        "park" | "playground" | "pitch" | "dog_park" => colors::LEISURE_PARK,
        // a running/sports track is tartan (reddish) by default
        "track" => colors::LEISURE_TRACK,
        // a sports centre without a surface tag is usually an indoor
        // facility / building complex, not a tartan track — render it like
        // landuse=residential (building-gray ground); with a surface tag it
        // is an outdoor facility and keeps the tartan default
        "sports_centre" if surface.is_none() => colors::LANDUSE_RESIDENTIAL,
        "sports_centre" => colors::LEISURE_TRACK,
        // garden renders like landuse=grass
        "garden" => colors::LANDUSE_GRASS.with_pattern(Pattern::Grass),
        _ => colors::LEISURE_DEFAULT,
    };
    // the surface value can also be a colour (tartan/rubber/artificial_turf
    // on pitches and tracks); an explicit surface:colour wins
    with_surface(s, surface, colour.or(surface))
}

/// Bridge structures (`man_made=bridge` closed ways): a ground-like polygon
/// with its own `layer`. Concrete when no `surface` is tagged.
pub fn bridge_style(surface: Option<&str>, colour: Option<&str>) -> Style {
    with_surface(Style::solid(0.76, 0.75, 0.73), surface.or(Some("concrete")), colour)
}

/// Town squares / plazas (`place=square`): paved pedestrian ground cover,
/// slightly warmer than parking. The `surface` tag selects the pattern.
/// Only reached for squares with an explicit `surface` tag — unsurfaced
/// squares are ignored entirely (see `process::tags::poly_kind`).
pub fn place_style(surface: Option<&str>, colour: Option<&str>) -> Style {
    with_surface(Style::solid(0.76, 0.74, 0.70), surface, colour)
}

/// Trolley bay areas (`amenity=trolley_bay`): a muted metal-gray structure
/// on the parking surface. The `surface` tag selects the pattern.
pub fn trolley_bay_style(surface: Option<&str>, colour: Option<&str>) -> Style {
    with_surface(colors::TROLLEY_BAY, surface, colour)
}

/// Road surface style by highway class + surface tag.
pub fn road_style(class: HighwayClass, surface: Option<&str>, colour: Option<&str>) -> Style {
    // a traffic island without a surface tag is assumed paved (sett)
    let surface = match (class, surface) {
        (HighwayClass::TrafficIsland, None) => Some("sett"),
        _ => surface,
    };
    let base = match class {
        HighwayClass::Footway
        | HighwayClass::Path
        | HighwayClass::Steps
        | HighwayClass::Pedestrian
        | HighwayClass::Platform => colors::PEDESTRIAN,
        // cycle lanes on asphalt render red; paved (stone) cycle paths stay
        // gray, and an explicit surface:colour=none means no special color
        HighwayClass::Cycleway => {
            let no_colour = colour.is_some_and(|c| {
                c.eq_ignore_ascii_case("none") || c.eq_ignore_ascii_case("no")
            });
            let paved = matches!(
                surface,
                Some(
                    "paving_stones" | "paved" | "sett" | "cobblestone" | "unhewn_cobblestone"
                        | "concrete" | "concrete:plates"
                )
            );
            if no_colour || paved {
                colors::PEDESTRIAN
            } else {
                colors::CYCLEWAY
            }
        }
        // service roads render like normal roads (default asphalt base) — a
        // service road or area no longer stands out brighter than the street
        // it connects to (reported: way/1128022238 vs way/1128022239);
        // tracks keep the light base
        HighwayClass::Track => colors::ROAD_LIGHT,
        // traffic islands / prohibited areas are paved (sett by default) — light base
        HighwayClass::TrafficIsland | HighwayClass::Prohibited => colors::PEDESTRIAN,
        // parking areas use the default asphalt (same as other vehicle
        // roads) — the surface is inherited from linked parking aisles or
        // adjacent vehicle areas via parking_surface_donor
        _ => colors::ROAD_ASPHALT,
    };
    let mut s = base;
    if let Some(surf) = surface {
        if matches!(surf, "dirt" | "compacted" | "unpaved" | "ground") {
            // unpaved ground (dirt/compacted/unpaved/ground): dirt-brown base
            // with the fine asphalt grain
            // (own base color + asphalt pattern, the concrete idiom) — an
            // explicit surface tag wins over the class base color, so an
            // unpaved footway/cycleway/track reads as earth, not pavement
            s = colors::ROAD_DIRT.with_pattern(Pattern::Asphalt);
        } else {
            // concrete (incl. concrete:plates) on a vehicle road: asphalt's
            // pattern with a brighter concrete base color
            if matches!(surf, "concrete" | "concrete:plates") && base == colors::ROAD_ASPHALT {
                s = colors::ROAD_CONCRETE;
            }
            if let Some(p) = surface_pattern(surf) {
                s = s.with_pattern(p);
            }
        }
    } else if !matches!(
        class,
        HighwayClass::Footway | HighwayClass::Path | HighwayClass::Cycleway
    ) {
        // default asphalt pattern for vehicle roads
        s = s.with_pattern(Pattern::Asphalt);
    }
    with_surface_colour(s, colour)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn surface_colour_parsing() {
        assert_eq!(surface_colour("red"), Some([0.66, 0.50, 0.44]));
        assert_eq!(surface_colour(" Grey "), Some([0.50, 0.50, 0.50]));
        assert_eq!(surface_colour("#ff0000"), Some([1.0, 0.0, 0.0]));
        assert_eq!(surface_colour("#f00"), Some([1.0, 0.0, 0.0]));
        assert_eq!(surface_colour("#00ff80"), Some([0.0, 1.0, 128.0 / 255.0]));
        assert_eq!(surface_colour("notacolor"), None);
        assert_eq!(surface_colour("#12345"), None);
    }

    #[test]
    fn surface_colour_overrides_base_keeps_pattern() {
        let s = road_style(HighwayClass::Residential, Some("asphalt"), Some("blue"));
        assert_eq!(s.color, [0.32, 0.44, 0.66, 1.0]);
        assert_eq!(s.pattern, Some(Pattern::Asphalt));
        // without the tag the class base color is kept
        let s = road_style(HighwayClass::Residential, Some("asphalt"), None);
        assert_eq!(s.color, colors::ROAD_ASPHALT.color);
        // cycleway default red is replaced by an explicit surface:colour
        let s = road_style(HighwayClass::Cycleway, Some("asphalt"), Some("#00ff00"));
        assert_eq!(s.color, [0.0, 1.0, 0.0, 1.0]);
        // paved cycleway stays pedestrian gray
        let s = road_style(HighwayClass::Cycleway, Some("paving_stones"), None);
        assert_eq!(s.color, colors::PEDESTRIAN.color);
        // surface:colour=none disables the red even on asphalt
        let s = road_style(HighwayClass::Cycleway, Some("asphalt"), Some("none"));
        assert_eq!(s.color, colors::PEDESTRIAN.color);
    }

    #[test]
    fn landuse_railway_is_dirt_brown_not_sand() {
        for value in ["railway", "rail"] {
            let s = landuse_style(value, None, None);
            let lum = |c: [f32; 4]| 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2];
            assert!(
                lum(s.color) > lum(colors::ROAD_ASPHALT.color) + 0.15,
                "railway landuse must be clearly brighter than road asphalt: {s:?}"
            );
            // dirt, not sand: darker than the old light-sand brown (lum 0.79)
            // but still clearly above asphalt, and brown-hued (r > g > b)
            assert!(
                lum(s.color) < 0.70,
                "railway landuse must be dirtier/darker than sand (lum < 0.70): {s:?}"
            );
            assert!(
                s.color[0] > s.color[1] && s.color[1] > s.color[2],
                "railway landuse must be brown (r > g > b): {s:?}"
            );
        }
    }

    #[test]
    fn landuse_residential_keeps_own_color_low_zoom_is_average() {
        // from zoom 14 on residential keeps its own light gray; below 14 the
        // emitter duplicates these polygons in the low-zoom color (see
        // emit_landuse) — the base style itself must NOT be the building color
        assert_ne!(colors::LANDUSE_RESIDENTIAL.color, colors::BUILDING.color);
        for v in ["residential", "retail", "commercial"] {
            assert_eq!(landuse_style(v, None, None).color, colors::LANDUSE_RESIDENTIAL.color, "{v}");
        }
        // the low-zoom color is the average of residential and building, so
        // the zoom-14 switch is a mild shift, not a jump to full building gray
        let r = colors::LANDUSE_RESIDENTIAL.color;
        let b = colors::BUILDING.color;
        let low = colors::LANDUSE_RESIDENTIAL_LOW_ZOOM.color;
        for i in 0..3 {
            let avg = f32::midpoint(r[i], b[i]);
            let (lv, bv, rv) = (low[i], b[i], r[i]);
            assert!((lv - avg).abs() < 1e-6, "low_zoom ch {i}: {lv} != avg {avg}");
            assert!(lv > bv && lv < rv, "low_zoom ch {i} must lie between building ({bv}) and residential ({rv})");
        }
    }

    #[test]
    fn surface_pattern_mapping() {
        assert_eq!(surface_pattern("concrete"), Some(Pattern::Asphalt));
        assert_eq!(surface_pattern("concrete:plates"), Some(Pattern::Asphalt));
        assert_eq!(surface_pattern("paving_stones"), Some(Pattern::PavingStone));
        assert_eq!(surface_pattern("sett"), Some(Pattern::Sett));
        assert_eq!(surface_pattern("asphalt"), Some(Pattern::Asphalt));
        assert_eq!(surface_pattern("pebblestone"), Some(Pattern::Pebblestone));
        // grass_paver renders as grass
        assert_eq!(surface_pattern("grass_paver"), surface_pattern("grass"));
        assert_eq!(surface_pattern("grass_paver"), Some(Pattern::Grass));
    }

    #[test]
    fn unpaved_surfaces_render_as_dirt_brown() {
        // unpaved surfaces win the base color over every class default and
        // carry the fine asphalt grain (the concrete idiom)
        for surf in ["dirt", "compacted", "unpaved", "ground"] {
            for class in [
                HighwayClass::Residential,
                HighwayClass::Service,
                HighwayClass::Track,
                HighwayClass::Footway,
                HighwayClass::Cycleway,
                HighwayClass::TrafficIsland,
            ] {
                let s = road_style(class, Some(surf), None);
                assert_eq!(s.color, colors::ROAD_DIRT.color, "{class:?} + {surf}");
                assert_eq!(s.pattern, Some(Pattern::Asphalt), "{class:?} + {surf}");
            }
        }
        // dirt brown is clearly browner than the grays it replaces
        let d = colors::ROAD_DIRT.color;
        assert!(d[0] > d[1] && d[1] > d[2], "dirt must be a brown ramp: {d:?}");
        // an explicit surface:colour still wins over the dirt base
        let s = road_style(HighwayClass::Footway, Some("dirt"), Some("gray"));
        assert_eq!(s.color, [0.50, 0.50, 0.50, 1.0]);
        assert_eq!(s.pattern, Some(Pattern::Asphalt));
    }

    #[test]
    fn service_renders_like_normal_roads() {
        // reported bug: way/1128022238 (area:highway=service) stood out
        // brighter than the adjacent tertiary deck way/1128022239 — service
        // now uses the default asphalt base like every normal vehicle road
        for surf in [None, Some("asphalt"), Some("sett"), Some("paving_stones"), Some("concrete")] {
            assert_eq!(
                road_style(HighwayClass::Service, surf, None),
                road_style(HighwayClass::Residential, surf, None),
                "service must render like a normal road (surface={surf:?})"
            );
        }
        // tracks keep the light gray base
        assert_eq!(
            road_style(HighwayClass::Track, None, None).color,
            colors::ROAD_LIGHT.color
        );
    }

    #[test]
    fn retail_and_commercial_render_like_residential() {
        for v in ["retail", "commercial"] {
            assert_eq!(
                landuse_style(v, None, None).color,
                landuse_style("residential", None, None).color
            );
            assert_eq!(
                landuse_style(v, None, None).color,
                colors::LANDUSE_RESIDENTIAL.color
            );
            assert_ne!(
                landuse_style(v, None, None).color,
                colors::LANDUSE_INDUSTRIAL.color
            );
        }
    }

    #[test]
    fn landuse_rail_has_rail_bed_pattern() {
        for v in ["railway", "rail"] {
            let s = landuse_style(v, None, None);
            assert_eq!(s.pattern, Some(Pattern::RailBed), "{v}");
            // base stays the very light brown ballast color
            assert_eq!(s.color, colors::LANDUSE_RAILWAY.color, "{v}");
        }
    }

    #[test]
    fn leisure_track_is_tartan_and_surface_colours_apply() {
        let t = leisure_style("track", None, None);
        assert_eq!(t.color, colors::LEISURE_TRACK.color);
        let t2 = leisure_style("track", Some("tartan"), None);
        assert_eq!(t2.color, [0.63, 0.42, 0.35, 1.0]);
        // pitch with surface=grass keeps the grass pattern
        let p = leisure_style("pitch", Some("grass"), None);
        assert_eq!(p.pattern, Some(Pattern::Grass));
        // leisure facilities render above road surfaces
        assert!(super::leisure_on_road("track"));
        assert!(super::leisure_on_road("pitch"));
        assert!(!super::leisure_on_road("park"));
        assert!(!super::leisure_on_road("garden"));
    }

    #[test]
    fn sports_centre_without_surface_renders_as_landuse_residential() {
        let s = leisure_style("sports_centre", None, None);
        assert_eq!(s.color, colors::LANDUSE_RESIDENTIAL.color);
        assert_eq!(s.color, landuse_style("residential", None, None).color);
        assert_eq!(s.pattern, None, "no surface -> no surface pattern");
        // with a surface tag it stays an outdoor facility (tartan default)
        let t = leisure_style("sports_centre", Some("tartan"), None);
        assert_eq!(t.color, [0.63, 0.42, 0.35, 1.0]);
        let a = leisure_style("sports_centre", Some("asphalt"), None);
        assert_eq!(a.pattern, Some(Pattern::Asphalt));
        assert_eq!(a.color, colors::LEISURE_TRACK.color);
        // track is unchanged
        assert_eq!(leisure_style("track", None, None).color, colors::LEISURE_TRACK.color);
    }

    #[test]
    fn tree_point_has_canopy_gradient_pattern() {
        assert_eq!(colors::TREE.pattern, Some(Pattern::TreeCanopy));
        // the solid stand-in (raster / svg / patterns off) stays close to the
        // old flat tree green so low-zoom and software renders barely change
        let avg = colors::TREE.pattern_avg();
        for (i, base) in [0.42, 0.54, 0.36].iter().enumerate() {
            assert!(
                (avg[i] - base).abs() < 0.05,
                "pattern_avg ch {i}: {} vs base {base}",
                avg[i]
            );
        }
    }

    #[test]
    fn garden_renders_like_landuse_grass() {
        let g = leisure_style("garden", None, None);
        let l = landuse_style("grass", None, None);
        assert_eq!(g.color, l.color, "garden color == landuse=grass color");
        assert_eq!(g.pattern, l.pattern, "garden pattern == landuse=grass pattern");
        assert_eq!(g.pattern, Some(Pattern::Grass));
    }

    #[test]
    fn scrub_darker_and_more_contrast_than_grass() {
        let lum = |c: [f32; 4]| 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2];
        let scrub = natural_style("scrub", None, None);
        let grass = landuse_style("grass", None, None);
        assert_eq!(scrub.pattern, Some(Pattern::Scrub));
        assert_eq!(grass.pattern, Some(Pattern::Grass));
        assert!(
            lum(scrub.color) < lum(grass.color) - 0.05,
            "scrub ({:.3}) must be darker than landuse=grass ({:.3})",
            lum(scrub.color),
            lum(grass.color)
        );
        // scrub pattern factor spread (contrast) exceeds the grass one:
        // the scrub shader mixes two hues; its avg factor spread is larger
        // than grass's nearly-uniform one
        let sf = Pattern::Scrub.avg_factor();
        let gf = Pattern::Grass.avg_factor();
        let scrub_spread = sf[1] / sf[2];
        let grass_spread = gf[1] / gf[2];
        assert!(scrub_spread > grass_spread, "scrub more contrast than grass");
        // landuse=scrub uses the same scrub style
        assert_eq!(landuse_style("scrub", None, None).color, colors::NATURAL_SCRUB.color);
        assert_eq!(landuse_style("scrub", None, None).pattern, Some(Pattern::Scrub));
    }

    #[test]
    fn asphalt_darker_sett_brighter_but_still_darker() {
        // asphalt base got darker (was 0.36)
        const { assert!(colors::ROAD_ASPHALT.color[0] < 0.36, "asphalt darker") };
        // sett pattern average: brighter than the old 0.71, still below the
        // asphalt factor (1.0) — sett stays darker than asphalt
        let s = Pattern::Sett.avg_factor()[0];
        let a = Pattern::Asphalt.avg_factor()[0];
        assert!(s > 0.71, "sett brighter than before ({s})");
        assert!(s < a, "sett still darker than asphalt ({s} < {a})");
    }

    #[test]
    fn pattern_avg_matches_base_for_unpatterned() {
        let s = Style::solid(0.5, 0.6, 0.7);
        assert_eq!(s.pattern_avg(), s.color);
        let p = road_style(HighwayClass::Residential, Some("asphalt"), None);
        let avg = p.pattern_avg();
        // asphalt avg ~ base + speckle
        assert!((avg[0] - (p.color[0] + 0.0012)).abs() < 0.01, "{avg:?}");
        assert_eq!(avg[3], p.color[3]);
    }

    #[test]
    fn water_renders_with_ripple_pattern() {
        for s in [natural_style("water", None, None), water_style(None)] {
            assert_eq!(s.pattern, Some(Pattern::Water));
            assert_eq!(s.color, colors::WATER.color);
            // the solid stand-in (low zoom / software renderers) is the base
            // color itself — the pattern is zero-mean
            assert_eq!(s.pattern_avg(), s.color);
        }
        // a surface tag does not turn water into something else
        assert_eq!(natural_style("water", Some("grass"), None).pattern, Some(Pattern::Water));
        // an explicit surface:colour overrides the base, pattern stays
        let c = water_style(Some("#00ff00"));
        assert_eq!(c.color, [0.0, 1.0, 0.0, 1.0]);
        assert_eq!(c.pattern, Some(Pattern::Water));
    }

    #[test]
    fn concrete_renders_like_brighter_asphalt() {
        // vehicle road with surface=concrete / concrete:plates: asphalt
        // pattern, brighter concrete base color (asphalt itself darker)
        for surf in ["concrete", "concrete:plates"] {
            let s = road_style(HighwayClass::Secondary, Some(surf), None);
            assert_eq!(s.pattern, Some(Pattern::Asphalt), "{surf}");
            assert_eq!(s.color, colors::ROAD_CONCRETE.color, "{surf}");
            assert!(s.color[0] > colors::ROAD_ASPHALT.color[0], "concrete brighter than asphalt");
        }
        // plain vehicle road keeps the (darker) asphalt base
        let s = road_style(HighwayClass::Secondary, Some("asphalt"), None);
        assert_eq!(s.color, colors::ROAD_ASPHALT.color);
        assert_eq!(s.pattern, Some(Pattern::Asphalt));
        // footway with surface=concrete keeps the pedestrian base color
        let s = road_style(HighwayClass::Footway, Some("concrete"), None);
        assert_eq!(s.color, colors::PEDESTRIAN.color);
        assert_eq!(s.pattern, Some(Pattern::Asphalt));
    }
}
