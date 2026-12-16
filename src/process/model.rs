//! Intermediate per-tile object model: collected areas, roads, polygons and
//! the processing context (tile-local coordinate conversion).

use crate::defaults::Country;
use crate::geom::{ring_bbox, V};
use crate::mercator;
use crate::osm::class::HighwayClass;
use crate::osm::model::{OsmData, WayRec};

pub(crate) struct Area {
    pub outer: Vec<V>,
    pub holes: Vec<Vec<V>>,
    pub class: HighwayClass,
    pub junction: bool,
    pub layer: f64,
    pub tags: osmpbfreader::Tags,
    /// member nodes (kerbs inherit their layer via shared nodes)
    pub node_ids: Vec<i64>,
    /// Some for plain way areas, None for relation areas
    pub way_id: Option<i64>,
    /// indices into roads, same class + same layer
    pub corresponding: Vec<usize>,
    /// The longest corresponding road (by clipped length) — defines the
    /// area's center-line, lane markings and stop lines.
    pub best: Option<usize>,
    /// representative center-line, clipped to the area
    pub center: Option<Vec<V>>,
    /// bbox of outer, for cheap overlap prefilters
    pub bb: Option<(V, V)>,
    /// When the area's corresponding roads change surface along the area
    /// (e.g. asphalt -> concrete:plates at a shared node), the area polygon
    /// is split there (normal to the highway tangent) and each piece gets
    /// its donor road's surface. Empty = emit the plain area polygon.
    pub splits: Vec<AreaSplit>,
}

/// One piece of a split area polygon, with its donor road (the corresponding
/// road running longest inside the piece), if any.
pub(crate) struct AreaSplit {
    pub outer: Vec<V>,
    pub holes: Vec<Vec<V>>,
    pub donor: Option<usize>,
}

pub(crate) struct Road {
    pub id: i64,
    pub pts: Vec<V>,
    pub node_ids: Vec<i64>,
    pub tags: osmpbfreader::Tags,
    pub class: HighwayClass,
    pub surface: Option<Vec<V>>, // polygon ring (closed)
    pub surface_holes: Vec<Vec<V>>,
    pub center: Option<Vec<V>>,
    pub area_idx: Option<usize>,
    pub junction: bool,
    pub layer: f64,
    pub oneway: i8, // 1 forward, -1 backward, 0 bidirectional
    pub lanes_fwd: u32,
    pub lanes_bwd: u32,
    pub width: f64,
    /// bbox of pts, for cheap overlap prefilters
    pub bb: Option<(V, V)>,
    /// Areas this road corresponds to (same class + layer, vertex inside).
    /// Used as the "friendly" set when clipping this road's markings: those
    /// areas are its own surface, not obstacles.
    pub corr_areas: Vec<usize>,
    /// Extruded strips (ring, OSM layer) of footway/cycleway/path ways that
    /// connect to this road at a shared node which is NOT an explicit crossing
    /// node. Where they overlap the road, the footway is what is on the ground
    /// — the road surface is cut along them and its markings are clipped.
    pub overlays: Vec<(Vec<V>, f64)>,
}

impl Road {
    /// A view of this road restricted to one corresponding area: the area's
    /// polygon is the surface, the area's junction flag applies. Lane-
    /// related tags of the AREA itself (`lanes*`, `turn:lanes*`,
    /// `lane_markings`) override the road's — an `area:highway` way carrying
    /// explicit lanes or turn:lanes gets its lane markings rendered (with no
    /// `lane_markings` tag, `lane_markings=yes` is assumed).
    pub fn for_area(&self, ai: usize, a: &Area, country: crate::defaults::Country) -> Road {
        use super::tags::resolve_lanes;
        let mut tags = self.tags.clone();
        let mut area_has_lane_tags = false;
        for k in super::tags::LANE_KEYS.iter().chain(std::iter::once(&"lane_markings")) {
            if let Some(v) = a.tags.get(*k) {
                tags.insert(k.to_string().into(), v.clone());
                area_has_lane_tags = true;
            }
        }
        let (mut lf, mut lb) = (self.lanes_fwd, self.lanes_bwd);
        if area_has_lane_tags {
            let (f, b) = resolve_lanes(&tags, self.class, country);
            (lf, lb) = super::tags::fold_oneway(self.oneway, f, b);
        }
        Road {
            id: self.id,
            pts: self.pts.clone(),
            node_ids: self.node_ids.clone(),
            tags,
            class: self.class,
            surface: Some(a.outer.clone()),
            surface_holes: a.holes.clone(),
            center: a.center.clone(),
            area_idx: Some(ai),
            junction: a.junction,
            layer: self.layer,
            oneway: self.oneway,
            lanes_fwd: lf,
            lanes_bwd: lb,
            width: self.width,
            bb: self.bb,
            corr_areas: self.corr_areas.clone(),
            overlays: self.overlays.clone(),
        }
    }
}

pub(crate) struct Poly {
    pub outer: Vec<V>,
    pub holes: Vec<Vec<V>>,
    pub tags: osmpbfreader::Tags,
}

/// One emitted road surface polygon. Several roads can share one surface
/// ring; it is emitted only once (dedup by ring identity).
pub struct RoadSurface {
    pub ring: Vec<V>,
    pub holes: Vec<Vec<V>>,
    pub layer: f64,
    pub area_idx: Option<usize>,
    pub class: HighwayClass,
    /// Names of the OSM highway(s) this surface belongs to: the road's own
    /// `name` for an extruded road surface, or the names of ALL linked
    /// (corresponding) highways for a junction/area deck — used by the driving
    /// mode's navigation overlay.
    pub names: Vec<String>,
    /// bbox of ring, for cheap overlap prefilters
    pub bb: Option<(V, V)>,
}

impl RoadSurface {
    pub fn new(ring: Vec<V>, holes: Vec<Vec<V>>, layer: f64, area_idx: Option<usize>, class: HighwayClass, names: Vec<String>) -> RoadSurface {
        let bb = ring_bbox(&ring);
        RoadSurface {
            ring,
            holes,
            layer,
            area_idx,
            class,
            names,
            bb,
        }
    }

    /// Surfaces of vehicle roads (where crossing markings belong). Footway /
    /// cycleway / pedestrian patches are not crossed by markings.
    pub fn is_vehicle(&self) -> bool {
        self.class.is_vehicle()
    }
}

/// A barrier line (`barrier=kerb` / `barrier=fence`): polyline, member node
/// ids (kerbs/fences inherit the OSM layer of the areas sharing their nodes)
/// and its own `layer` tag if any.
pub(crate) struct Line {
    pub pts: Vec<V>,
    pub node_ids: Vec<i64>,
    pub layer: Option<f64>,
}

/// A `footway|cycleway|path=crossing` way: polyline, node ids (to detect
/// connected crossings and explicit crossing nodes) and tags.
pub(crate) struct Crossing {
    pub pts: Vec<V>,
    pub node_ids: Vec<i64>,
    pub tags: osmpbfreader::Tags,
}

/// How a crossing is marked: zebra bars or edge lines (dashed/solid).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum CrossingMarking {
    Zebra,
    EdgeLines,
}

impl Crossing {
    /// Class rank for connected-crossing clipping: a footway crossing is what
    /// is on the ground where it meets a cycleway/path crossing, so the lower
    /// rank's markings are clipped off the higher rank's strip.
    pub fn rank(&self) -> u8 {
        match HighwayClass::from_tag(crate::osm::model::tag(&self.tags, "highway").unwrap_or("")) {
            HighwayClass::Footway => 3,
            HighwayClass::Cycleway => 2,
            _ => 1, // path
        }
    }
    /// Crossing strip width (the `width` tag, as used for the edge lines).
    pub fn width(&self) -> f64 {
        crate::osm::model::tag(&self.tags, "width")
            .and_then(crate::defaults::parse_width_m)
            .unwrap_or(3.0)
    }
    /// The marking type of this crossing, when it is rendered with markings
    /// at all. `None` = not rendered (`crossing:markings=no` etc.).
    pub fn marking_type(&self) -> Option<CrossingMarking> {
        let markings = crate::osm::model::tag(&self.tags, "crossing:markings");
        let crossing_tag = crate::osm::model::tag(&self.tags, "crossing");
        if matches!(markings, Some("no" | "none"))
            || matches!(crossing_tag, Some("no" | "unmarked"))
        {
            return None;
        }
        let zebra = matches!(
            markings,
            Some("zebra" | "zebra_crossing" | "ladder")
        ) || matches!(crossing_tag, Some("zebra"));
        let mapped =
            markings.is_some() || matches!(crossing_tag, Some("zebra" | "marked"));
        mapped.then_some(if zebra {
            CrossingMarking::Zebra
        } else {
            CrossingMarking::EdgeLines
        })
    }
}

/// Kind of a track way (`railway=rail|tram|light_rail`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum RailKind {
    Rail,
    Tram,
    LightRail,
}

impl RailKind {
    pub fn from_tag(v: &str) -> RailKind {
        match v {
            "tram" => RailKind::Tram,
            "light_rail" => RailKind::LightRail,
            _ => RailKind::Rail,
        }
    }
}

/// A track way (`railway=rail|tram|light_rail`): polyline, track gauge in
/// meters (`gauge` tag or standard gauge), own `layer` tag if any, kind.
pub(crate) struct RailTrack {
    pub pts: Vec<V>,
    pub gauge: f64,
    pub layer: Option<f64>,
    pub kind: RailKind,
}

/// All raw objects collected for one tile.
#[derive(Default)]
pub(crate) struct Objects {
    pub areas: Vec<Area>,
    pub roads: Vec<Road>,
    pub buildings: Vec<Poly>,
    pub landuse: Vec<Poly>,
    pub leisure: Vec<Poly>,
    pub natural: Vec<Poly>,
    pub parking: Vec<Poly>,
    pub bridges: Vec<Poly>,
    pub kerbs: Vec<Line>,
    pub fences: Vec<Line>,
    /// Tracks (`railway=rail|tram|light_rail` ways).
    pub rails: Vec<RailTrack>,
    pub crossings: Vec<Crossing>,
    /// `road_marking=restriction` areas (Sperrfläche): rendered as hatched /
    /// zigzag marking quads on top of the ground, not as a filled polygon.
    /// `area:highway=prohibited` areas are rendered the same way (they are
    /// emitted from `areas`, see [`super::emit`]).
    pub restrictions: Vec<Poly>,
}

pub(crate) struct Ctx<'a> {
    pub data: &'a OsmData,
    pub country: Country,
    pub ox: f64,
    pub oy: f64,
}

impl Ctx<'_> {
    pub(crate) fn to_local(&self, node: i64) -> Option<V> {
        self.data.nodes.get(node).map(|(la, lo)| {
            V::new(
                mercator::lon_to_x(lo) - self.ox,
                mercator::lat_to_y(la) - self.oy,
            )
        })
    }
    pub fn way_pts(&self, w: &WayRec) -> Vec<V> {
        w.nodes.iter().filter_map(|&n| self.to_local(n)).collect()
    }
}
