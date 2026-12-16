//! In-memory OSM data model.
//!
//! Only the objects relevant for rendering are kept (see SPECS.md):
//! ways with `highway` / `area:highway` / `building` / `landuse` / `leisure` /
//! `barrier=kerb` / `barrier=fence` / `man_made=bridge` / `natural` /
//! `amenity=parking|fountain`,
//! multipolygon relations carrying those area tags,
//! and nodes carrying point tags (`natural=tree`, `highway=street_lamp`,
//! `highway=traffic_signals`, `barrier=bollard`, `man_made=manhole`).

use osmpbfreader::Tags;
use std::collections::HashMap;

/// A geographic coordinate in degrees. Named fields prevent lat/lon
/// transposition bugs that a bare `(f64, f64)` tuple would allow.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LatLon {
    pub lat: f64,
    pub lon: f64,
}

/// Compact node coordinate store: nodes sorted by id, coordinates as
/// decimicro-degrees (i32), binary-searched. 8 bytes per coordinate pair.
#[derive(Debug, Default)]
pub struct NodeStore {
    ids: Vec<i64>,
    lat: Vec<i32>, // decimicro degrees
    lon: Vec<i32>,
}

impl NodeStore {
    pub fn new(mut triples: Vec<(i64, i32, i32)>) -> NodeStore {
        triples.sort_unstable_by_key(|t| t.0);
        triples.dedup_by_key(|t| t.0);
        let n = triples.len();
        let mut ids = Vec::with_capacity(n);
        let mut lat = Vec::with_capacity(n);
        let mut lon = Vec::with_capacity(n);
        for (id, la, lo) in triples {
            ids.push(id);
            lat.push(la);
            lon.push(lo);
        }
        NodeStore { ids, lat, lon }
    }

    pub fn len(&self) -> usize {
        self.ids.len()
    }

    pub fn is_empty(&self) -> bool {
        self.ids.is_empty()
    }

    /// Coordinate in degrees, if present.
    pub fn get(&self, id: i64) -> Option<LatLon> {
        let idx = self.ids.binary_search(&id).ok()?;
        Some(LatLon {
            lat: self.lat[idx] as f64 * 1e-7,
            lon: self.lon[idx] as f64 * 1e-7,
        })
    }
}

/// A kept way: node references + tags.
#[derive(Debug, Clone)]
pub struct WayRec {
    pub id: i64,
    pub nodes: Vec<i64>,
    pub tags: Tags,
}

/// A kept relation (multipolygon): way members + tags.
#[derive(Debug, Clone)]
pub struct RelRec {
    pub id: i64,
    pub tags: Tags,
    /// (way id, role)
    pub members: Vec<(i64, String)>,
}

/// Whole loaded dataset.
pub struct OsmData {
    pub nodes: NodeStore,
    /// Tags of nodes that carry a renderable point feature.
    pub node_tags: HashMap<i64, Tags>,
    pub ways: Vec<WayRec>,
    pub rels: Vec<RelRec>,
    /// `type=boundary` + `boundary=administrative` relations, kept separately
    /// (not rendered into tiles) so the app can draw them as overview-map
    /// outlines. Their member ways are kept in `ways` as well.
    pub boundaries: Vec<RelRec>,
    /// (min_lon, min_lat, max_lon, max_lat) in degrees over the nodes of KEPT
    /// objects only (renderable ways / relation members + tagged point nodes)
    /// — the actual mapped area, not the file extent (dropped objects like
    /// power lines crossing the extract can extend far beyond it).
    pub bounds: Option<(f64, f64, f64, f64)>,
}

/// Excluded at load: negative `level` (underground levels: basements, ...)
/// and indoor features (`indoor=yes|room|corridor|...`). A list value is
/// excluded only when *all* of its values are negative. Negative `layer` is
/// handled separately (see [`excluded_by_negative_layer`]): roads keep it
/// (tunnels), other objects don't.
pub fn excluded_by_level_or_indoor(t: &Tags) -> bool {
    if t.get("indoor").is_some_and(|v| v != "no") {
        return true;
    }
    all_negative(t, "level")
}

/// Excluded at load for NON-road objects: an all-negative `layer` tag
/// (below-ground stacking: basements, ...). Roads (`highway` /
/// `area:highway`, see [`road_tags`]) are NOT excluded by a negative layer —
/// tunnels keep it and are rendered from-top: drawn in full at their (lowest)
/// z_off, so opaque higher-layer cover hides them in browse mode, while
/// explore/drive mode follows them and dims the cover above like a bridge.
pub fn excluded_by_negative_layer(t: &Tags) -> bool {
    all_negative(t, "layer")
}

/// All values of `key` parse and are negative (a list value counts only when
/// *all* of its values are negative; at least one must parse).
fn all_negative(t: &Tags, key: &str) -> bool {
    t.get(key).is_some_and(|v| {
        let mut levels = v.split(';').filter_map(|s| s.trim().parse::<f64>().ok());
        levels.next().is_some_and(|l0| l0 < 0.0 && levels.all(|l| l < 0.0))
    })
}

/// True when the tags classify the object as a road (`highway` /
/// `area:highway`) — roads keep a negative `layer` (tunnels).
fn road_tags(t: &Tags) -> bool {
    t.get("highway").is_some() || t.get("area:highway").is_some()
}


/// Tags that make a way or relation renderable as an area polygon (shared by
/// [`way_interesting`] and [`rel_interesting`]). `building:part` ways are
/// kept for the iso mode's building extrusion (they render only there; 2D
/// modes never emit them). `amenity=parking|fountain` areas are kept
/// (parking lots and fountain water). `place=square` counts only with an explicit
/// `surface` tag — without one the square is ignored entirely (a named place
/// boundary, not a mapped ground surface; rendering it as paved ground
/// overpaints whatever is mapped inside it, e.g. landuse=grass way/552484177
/// inside place=square way/574290095). A way carrying other renderable tags
/// besides an unsurfaced place=square is still kept via those tags.
fn area_tag_interesting(t: &Tags) -> bool {
    ["area:highway", "building", "building:part", "landuse", "leisure", "natural"]
        .iter()
        .any(|k| t.get(*k).is_some())
        || t.get("amenity").is_some_and(|v| {
            v == "parking" || v == "fountain" || v == "trolley_bay"
        })
        || (t.get("place").is_some_and(|v| v == "square") && t.get("surface").is_some())
        || t.get("railway").is_some_and(|v| v == "platform")
        || t.get("road_marking").is_some_and(|v| v == "restriction")
}

/// `highway=platform` / `area:highway=platform` are public-transport
/// platforms, not roads — ignore them entirely (area-forming
/// `railway=platform` is handled separately).
fn platform_excluded(t: &Tags) -> bool {
    ["highway", "area:highway"]
        .iter()
        .any(|k| t.get(*k).is_some_and(|v| v == "platform"))
}

/// Railway infrastructure (tracks and platforms) is outdoor transportation
/// infrastructure: `level` indicates relative height within a structure
/// (e.g. a rail in a cutting at level=-1), not underground status. Only
/// `layer` determines vertical stacking for these — they are excluded by
/// `indoor` and by an all-negative `layer` (like other non-road objects),
/// but NOT by an all-negative `level` (reported bug: rail way/238563878 with
/// level=-1 and implicit layer=0 is at ground level and must render).
fn is_rail_infrastructure(t: &Tags) -> bool {
    t.get("railway").is_some_and(|v| {
        matches!(v.as_str(), "rail" | "tram" | "light_rail" | "platform")
    })
}

/// Should this way be kept?
///
/// Besides the directly renderable objects, ways carrying `railway=platform`
/// (area-forming ones become platform areas) and closed
/// `road_marking=restriction` areas (Sperrfläche markings) are kept. Ways
/// that are only members of a kept multipolygon relation are kept by the
/// loader separately (see [`crate::osm::load`]).
pub fn way_interesting(t: &Tags) -> bool {
    if is_rail_infrastructure(t) {
        // rails/platforms: only indoor and negative `layer` exclude, not `level`
        if t.get("indoor").is_some_and(|v| v != "no") {
            return false;
        }
    } else if excluded_by_level_or_indoor(t) || platform_excluded(t) {
        return false;
    }
    // a negative `layer` excludes non-road objects; roads (tunnels) keep it
    if excluded_by_negative_layer(t) && !road_tags(t) {
        return false;
    }
    t.get("highway").is_some()
        || area_tag_interesting(t)
        || t.get("barrier").is_some_and(|v| matches!(v.as_str(), "kerb" | "fence"))
        || t.get("man_made").is_some_and(|v| v == "bridge")
        // tracks (railway=platform areas are handled via area_tag_interesting)
        || t.get("railway").is_some_and(|v| matches!(v.as_str(), "rail" | "tram" | "light_rail"))
}

/// Should this node's tags be kept (point features / signals on ways)?
pub fn node_tags_interesting(t: &Tags) -> bool {
    if excluded_by_level_or_indoor(t) || excluded_by_negative_layer(t) {
        return false;
    }
    t.get("highway").is_some_and(|h| matches!(h.as_str(), "street_lamp" | "traffic_signals"))
        || t.get("natural").is_some_and(|v| v == "tree")
        || t.get("barrier").is_some_and(|v| v == "bollard")
        || t.get("man_made").is_some_and(|v| v == "manhole")
        || t.get("amenity").is_some_and(|v| v == "trolley_bay")
        // crossing nodes (crossing=* on the node) mark explicit crossings where a
        // vehicle road meets a footway/cycleway — kept so the renderer can tell
        // them apart from plain connections
        || t.get("crossing").is_some()
}

/// Should this relation be kept?
pub fn rel_interesting(t: &Tags) -> bool {
    if is_rail_infrastructure(t) {
        // railway=platform relations: only indoor excludes, not `level`
        if t.get("indoor").is_some_and(|v| v != "no") {
            return false;
        }
    } else if excluded_by_level_or_indoor(t) {
        return false;
    }
    // a negative `layer` excludes non-road relations; road areas
    // (area:highway multipolygons, e.g. an underground junction deck) keep it
    if excluded_by_negative_layer(t) && !road_tags(t) {
        return false;
    }
    if !t.get("type").is_some_and(|v| matches!(v.as_str(), "multipolygon" | "boundary")) {
        return false;
    }
    if t.get("area:highway").is_some_and(|h| h == "platform") {
        return false;
    }
    area_tag_interesting(t)
}

/// Should this relation be kept as an administrative boundary (for the
/// overview map outlines)? `type=boundary` + `boundary=administrative`.
/// Kept separately from renderable multipolygons — boundary relations are
/// not area features and must not go through per-tile processing.
pub fn rel_boundary(t: &Tags) -> bool {
    if excluded_by_level_or_indoor(t) || excluded_by_negative_layer(t) {
        return false;
    }
    t.get("type").is_some_and(|v| v == "boundary")
        && t.get("boundary").is_some_and(|v| v == "administrative")
}

/// Convenience tag accessors on `osmpbfreader::Tags`.
pub fn tag<'a>(t: &'a Tags, key: &str) -> Option<&'a str> {
    t.get(key).map(|s| s.as_str())
}

/// Grow a `(min_lon, min_lat, max_lon, max_lat)` bbox by one (lat, lon) point.
pub fn extend_bounds(bounds: &mut Option<(f64, f64, f64, f64)>, lat: f64, lon: f64) {
    *bounds = Some(match *bounds {
        None => (lon, lat, lon, lat),
        Some((minlo, minla, maxlo, maxla)) => {
            (minlo.min(lon), minla.min(lat), maxlo.max(lon), maxla.max(lat))
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testutil::tags;

    #[test]
    fn negative_level_excluded() {
        assert!(!way_interesting(&tags(&[("highway", "residential"), ("level", "-1")])));
        assert!(!way_interesting(&tags(&[("building", "yes"), ("level", "-2")])));
        assert!(!way_interesting(&tags(&[("highway", "footway"), ("level", "-1;-2")])));
        assert!(way_interesting(&tags(&[("highway", "residential"), ("level", "0")])));
        assert!(way_interesting(&tags(&[("highway", "residential"), ("level", "1")])));
        assert!(way_interesting(&tags(&[("highway", "residential"), ("level", "0;-1")]))); // mixed: has ground level
        assert!(way_interesting(&tags(&[("highway", "residential")])));
        assert!(!node_tags_interesting(&tags(&[("natural", "tree"), ("level", "-1")])));
        assert!(!rel_interesting(&tags(&[("type", "multipolygon"), ("building", "yes"), ("level", "-1")])));
    }

    #[test]
    fn negative_layer_kept_for_roads_only() {
        // roads (highway / area:highway) keep a negative layer — tunnels
        assert!(way_interesting(&tags(&[("highway", "residential"), ("layer", "-1")])));
        assert!(way_interesting(&tags(&[("highway", "residential"), ("tunnel", "yes"), ("layer", "-1")])));
        assert!(way_interesting(&tags(&[("area:highway", "motorway"), ("layer", "-2")])));
        assert!(way_interesting(&tags(&[("highway", "residential"), ("layer", "1")])));
        assert!(way_interesting(&tags(&[("highway", "residential"), ("layer", "0")])));
        assert!(way_interesting(&tags(&[("highway", "residential"), ("layer", "-1;1")]))); // mixed: has above-ground layer
        // ... but non-road objects with an all-negative layer stay excluded
        assert!(!way_interesting(&tags(&[("building", "yes"), ("layer", "-1")])));
        assert!(!way_interesting(&tags(&[("landuse", "residential"), ("layer", "-1")])));
        assert!(!way_interesting(&tags(&[("railway", "rail"), ("layer", "-1")])));
        assert!(!node_tags_interesting(&tags(&[("natural", "tree"), ("layer", "-1")])));
        assert!(!rel_interesting(&tags(&[("type", "multipolygon"), ("building", "yes"), ("layer", "-1")])));
        // road relations (area:highway multipolygons) keep a negative layer
        assert!(rel_interesting(&tags(&[
            ("type", "multipolygon"),
            ("area:highway", "residential"),
            ("layer", "-1")
        ])));
        // negative `level` still excludes roads
        assert!(!way_interesting(&tags(&[("highway", "residential"), ("level", "-1"), ("layer", "-1")])));
    }

    #[test]
    fn platform_excluded() {
        // highway=platform / area:highway=platform are public-transport
        // platforms, not roads — still ignored
        assert!(!way_interesting(&tags(&[("highway", "platform")])));
        assert!(!way_interesting(&tags(&[("highway", "platform"), ("area", "yes")])));
        assert!(!way_interesting(&tags(&[("area:highway", "platform")])));
        assert!(!rel_interesting(&tags(&[("type", "multipolygon"), ("area:highway", "platform")])));
        assert!(way_interesting(&tags(&[("highway", "footway")])));
        assert!(way_interesting(&tags(&[("area:highway", "footway")])));
        // railway=platform (an area-forming platform) and road_marking=
        // restriction areas are kept
        assert!(way_interesting(&tags(&[("railway", "platform"), ("area", "yes")])));
        assert!(way_interesting(&tags(&[("railway", "platform")])));
        assert!(rel_interesting(&tags(&[("type", "multipolygon"), ("railway", "platform")])));
        assert!(way_interesting(&tags(&[("road_marking", "restriction"), ("pattern", "stripes")])));
        assert!(rel_interesting(&tags(&[("type", "multipolygon"), ("road_marking", "restriction")])));
        // water areas are kept: natural=water (any natural value is kept at
        // load) and amenity=fountain ways/relations
        assert!(way_interesting(&tags(&[("natural", "water")])));
        assert!(way_interesting(&tags(&[("amenity", "fountain")])));
        assert!(rel_interesting(&tags(&[("type", "multipolygon"), ("amenity", "fountain")])));
        assert!(rel_interesting(&tags(&[("type", "multipolygon"), ("natural", "water")])));
    }

    #[test]
    fn railway_rail_kept() {
        // train/tram/light-rail tracks are renderable lines
        for v in ["rail", "tram", "light_rail"] {
            assert!(way_interesting(&tags(&[("railway", v)])), "{v}");
        }
        assert!(!way_interesting(&tags(&[("railway", "rail"), ("layer", "-1")])));
        // but not other rail values (platforms are kept via area_tag_interesting)
        assert!(!way_interesting(&tags(&[("railway", "abandoned")])));
        assert!(!way_interesting(&tags(&[("railway", "subway")])));
    }

    #[test]
    fn rail_infrastructure_keeps_negative_level() {
        // Rails and platforms are outdoor infrastructure: `level` indicates
        // relative height (e.g. a rail in a cutting), not underground status.
        // Only `layer` determines vertical stacking — a negative `level` with
        // an implicit or explicit non-negative `layer` must NOT exclude.
        // (Reported bug: rail way/238563878 with level=-1, layer=0 implicit.)
        for v in ["rail", "tram", "light_rail", "platform"] {
            assert!(
                way_interesting(&tags(&[("railway", v), ("level", "-1")])),
                "railway={v} with level=-1 must be kept"
            );
            assert!(
                way_interesting(&tags(&[("railway", v), ("level", "-1"), ("layer", "0")])),
                "railway={v} with level=-1, layer=0 must be kept"
            );
        }
        // platform relations too (reported bug: relation/11762599)
        assert!(rel_interesting(&tags(&[
            ("type", "multipolygon"),
            ("railway", "platform"),
            ("level", "-1")
        ])));
        // but an all-negative `layer` still excludes rails (not roads)
        assert!(!way_interesting(&tags(&[("railway", "rail"), ("level", "-1"), ("layer", "-1")])));
        // and indoor still excludes
        assert!(!way_interesting(&tags(&[("railway", "rail"), ("level", "-1"), ("indoor", "yes")])));
        // non-rail objects keep the old level-based exclusion
        assert!(!way_interesting(&tags(&[("highway", "residential"), ("level", "-1")])));
        assert!(!way_interesting(&tags(&[("building", "yes"), ("level", "-1")])));
    }

    #[test]
    fn manhole_node_kept() {
        assert!(node_tags_interesting(&tags(&[("man_made", "manhole")])));
        assert!(node_tags_interesting(&tags(&[("man_made", "manhole"), ("diameter", "0.6")])));
        assert!(!node_tags_interesting(&tags(&[("man_made", "manhole"), ("level", "-1")])));
        // other man_made values are not point features
        assert!(!node_tags_interesting(&tags(&[("man_made", "bridge")])));
    }

    #[test]
    fn boundary_relations() {
        // type=boundary + boundary=administrative is kept as a boundary
        assert!(rel_boundary(&tags(&[
            ("type", "boundary"),
            ("boundary", "administrative"),
            ("admin_level", "6")
        ])));
        // but not other boundary kinds or non-boundary types
        assert!(!rel_boundary(&tags(&[
            ("type", "boundary"),
            ("boundary", "postal_code")
        ])));
        assert!(!rel_boundary(&tags(&[
            ("type", "multipolygon"),
            ("boundary", "administrative")
        ])));
        assert!(!rel_boundary(&tags(&[("boundary", "administrative")])));
        // a boundary with a renderable area tag still goes through
        // rel_interesting first (it is an area, not an outline source)
        assert!(!rel_interesting(&tags(&[
            ("type", "boundary"),
            ("boundary", "administrative")
        ])));
        // excluded like everything else when underground/indoor
        assert!(!rel_boundary(&tags(&[
            ("type", "boundary"),
            ("boundary", "administrative"),
            ("indoor", "yes")
        ])));
    }

    #[test]
    fn indoor_excluded() {
        assert!(!way_interesting(&tags(&[("building", "yes"), ("indoor", "yes")])));
        assert!(!way_interesting(&tags(&[("highway", "corridor"), ("indoor", "corridor")])));
        assert!(!node_tags_interesting(&tags(&[("highway", "street_lamp"), ("indoor", "yes")])));
        assert!(way_interesting(&tags(&[("building", "yes"), ("indoor", "no")])));
        assert!(way_interesting(&tags(&[("building", "yes")])));
    }
}
