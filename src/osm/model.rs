//! In-memory OSM data model.
//!
//! Only the objects relevant for rendering are kept (see SPECS.md):
//! ways with `highway` / `area:highway` / `building` / `landuse` / `leisure` /
//! `barrier=kerb` / `barrier=fence` / `man_made=bridge` / `natural`,
//! multipolygon relations carrying those area tags,
//! and nodes carrying point tags (`natural=tree`, `highway=street_lamp`,
//! `highway=traffic_signals`, `barrier=bollard`, `man_made=manhole`).

use osmpbfreader::Tags;
use std::collections::HashMap;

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

    /// (lat, lon) in degrees, if present.
    pub fn get(&self, id: i64) -> Option<(f64, f64)> {
        let idx = self.ids.binary_search(&id).ok()?;
        Some((self.lat[idx] as f64 * 1e-7, self.lon[idx] as f64 * 1e-7))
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

/// Excluded at load: negative `level` or negative `layer` (underground /
/// below-ground stacking: tunnels, basements, ...) and indoor features
/// (`indoor=yes|room|corridor|...`). A list value is excluded only when *all*
/// of its values are negative.
pub fn excluded_by_level_or_indoor(t: &Tags) -> bool {
    if let Some(v) = t.get("indoor") {
        if v != "no" {
            return true;
        }
    }
    for key in ["level", "layer"] {
        if let Some(v) = t.get(key) {
            // all mapped levels below ground (at least one must parse)
            let mut levels = v.split(';').filter_map(|s| s.trim().parse::<f64>().ok());
            if levels.next().is_some_and(|l0| l0 < 0.0 && levels.all(|l| l < 0.0)) {
                return true;
            }
        }
    }
    false
}


/// Tags that make a way or relation renderable as an area polygon (shared by
/// [`way_interesting`] and [`rel_interesting`]).
fn area_tag_interesting(t: &Tags) -> bool {
    t.get("area:highway").is_some()
        || t.get("building").is_some()
        || t.get("landuse").is_some()
        || t.get("leisure").is_some()
        || t.get("natural").is_some()
        || t.get("amenity").is_some_and(|v| v == "parking")
        || t.get("railway").is_some_and(|v| v == "platform")
        || t.get("road_marking").is_some_and(|v| v == "restriction")
}

/// `highway=platform` / `area:highway=platform` are public-transport
/// platforms, not roads — ignore them entirely (area-forming
/// `railway=platform` is handled separately).
fn platform_excluded(t: &Tags) -> bool {
    t.get("highway").is_some_and(|h| h == "platform")
        || t.get("area:highway").is_some_and(|h| h == "platform")
}

/// Should this way be kept?
///
/// Besides the directly renderable objects, ways carrying `railway=platform`
/// (area-forming ones become platform areas) and closed
/// `road_marking=restriction` areas (Sperrfläche markings) are kept. Ways
/// that are only members of a kept multipolygon relation are kept by the
/// loader separately (see [`crate::osm::load`]).
pub fn way_interesting(t: &Tags) -> bool {
    if excluded_by_level_or_indoor(t) || platform_excluded(t) {
        return false;
    }
    t.get("highway").is_some()
        || area_tag_interesting(t)
        || t.get("barrier").is_some_and(|v| v == "kerb" || v == "fence")
        || t.get("man_made").is_some_and(|v| v == "bridge")
        // tracks (railway=platform areas are handled via area_tag_interesting)
        || t.get("railway")
            .is_some_and(|v| v == "rail" || v == "tram" || v == "light_rail")
}

/// Should this node's tags be kept (point features / signals on ways)?
pub fn node_tags_interesting(t: &Tags) -> bool {
    if excluded_by_level_or_indoor(t) {
        return false;
    }
    if let Some(h) = t.get("highway") {
        if h == "street_lamp" || h == "traffic_signals" {
            return true;
        }
    }
    if t.get("natural").is_some_and(|v| v == "tree") {
        return true;
    }
    if t.get("barrier").is_some_and(|v| v == "bollard") {
        return true;
    }
    if t.get("man_made").is_some_and(|v| v == "manhole") {
        return true;
    }
    // crossing nodes (crossing=* on the node) mark explicit crossings where a
    // vehicle road meets a footway/cycleway — kept so the renderer can tell
    // them apart from plain connections
    if t.get("crossing").is_some() {
        return true;
    }
    false
}

/// Should this relation be kept?
pub fn rel_interesting(t: &Tags) -> bool {
    if excluded_by_level_or_indoor(t) {
        return false;
    }
    let is_multipolygon = t.get("type").is_some_and(|v| v == "multipolygon" || v == "boundary");
    if !is_multipolygon {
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
    if excluded_by_level_or_indoor(t) {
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
        // negative `layer` is excluded the same way
        assert!(!way_interesting(&tags(&[("area:highway", "motorway"), ("layer", "-2")])));
        assert!(!way_interesting(&tags(&[("highway", "residential"), ("layer", "-1")])));
        assert!(way_interesting(&tags(&[("highway", "residential"), ("layer", "1")])));
        assert!(way_interesting(&tags(&[("highway", "residential"), ("layer", "0")])));
        assert!(way_interesting(&tags(&[("highway", "residential"), ("layer", "-1;1")]))); // mixed: has above-ground layer
        assert!(!node_tags_interesting(&tags(&[("natural", "tree"), ("layer", "-1")])));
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
