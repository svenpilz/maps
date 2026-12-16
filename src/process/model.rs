//! Intermediate per-tile object model: collected areas, roads, polygons and
//! the processing context (tile-local coordinate conversion).

use crate::defaults::Country;
use crate::geom::{ring_bbox, V};
use crate::mercator;
use crate::osm::class::HighwayClass;
use crate::osm::model::{OsmData, WayRec};
use super::shape::GroundSurface;

/// How lane markings render on an `area:highway` deck, classified from the
/// area's corresponding highways (see [`super::link::classify_area_markings`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub(crate) enum AreaMarkings {
    /// One running corresponding highway (or several running the same
    /// direction — split ways of one street): the deck renders the best
    /// road's markings, as before.
    #[default]
    Normal,
    /// Several corresponding highways meeting in different directions (a
    /// junction deck): NO lane markings inside the deck (lane strips only,
    /// like an OSM `junction` tag).
    Junction,
    /// Special link junction: two opposite-direction oneway
    /// `dual_carriageway=yes` highways of the same class connected within
    /// the area. Markings continue PER DIRECTION through the junction along
    /// each direction's own centerline; link junctions don't break road
    /// groups — a group's combined-centerline markings continue through the
    /// deck with continuous dash phase and arrow spacing. The connecting
    /// link road (`highway=*_link`, a different class) is not corresponding
    /// and gets no markings.
    DualCarriagewayLink,
}

/// Minimum clipped length (m) inside an area for a corresponding road to
/// count as running through it. A road that merely touches the area at a
/// shared boundary node has ~0 clipped length and defines no direction.
///
/// Defined here next to [`AreaMarkings`] whose classification it feeds;
/// consumed by `link::classify_area_markings` (direction analysis) and
/// `lanes::process_lanes_link_junction` (per-direction rendering).
pub(crate) const MIN_RUN_LEN: f64 = 1.0;

pub(crate) struct Area {
    pub outer: Vec<V>,
    pub holes: Vec<Vec<V>>,
    pub class: HighwayClass,
    pub junction: bool,
    pub layer: f64,
    /// True when the source way/relation carries an explicit, parsable
    /// `layer` tag. False means the layer is a default (0) and may be
    /// inherited from the corresponding centerline road during linking
    /// (e.g. an `area:highway` bridge deck missing its `layer` tag inherits
    /// layer=1 from the `bridge=yes` highway running through it).
    pub layer_explicit: bool,
    pub tags: osmpbfreader::Tags,
    /// member nodes (kerbs inherit their layer via shared nodes)
    pub node_ids: Vec<i64>,
    /// Semantic OSM ID: positive = way ID, negative = relation ID, 0 = unknown.
    pub osm_id: i64,
    /// All highways linked to this area (class-agnostic, many-to-many: a
    /// highway can be linked to multiple areas). A road links when it
    /// geometrically touches the area (shared node or vertex inside) and
    /// either shares its OSM `layer` or meets the before/after-bridge special
    /// case — the area overlaps a `man_made=bridge` polygon on the road's own
    /// layer and road and area share a vertex (connected across layers, not
    /// merely overlaid). Class never prevents linking.
    pub linked: Vec<usize>,
    /// Subset of `linked` with the same class and layer — the corresponding
    /// highways. Only these define the area's center-line, lanes, stop lines
    /// and surface properties.
    pub corresponding: Vec<usize>,
    /// Additional renderings of this area's deck at the layers of cross-layer
    /// linked highways (before/after-bridge special case): an area holding
    /// highways at multiple layers is rendered for those layers, each copy
    /// clipped to the region that justifies the link (the area's overlap with
    /// the `man_made=bridge` polygon at that layer). Computed in `link`.
    pub layer_copies: Vec<LayerCopy>,
    /// Own-layer deck geometry after subtracting the layer-copy regions
    /// (before/after-bridge special case, see `layer_copies`). Each copy
    /// renders the area's bridge-overlap part at the cross-layer linked
    /// highway's layer, so the own-layer deck must not cover that region
    /// too: deck and copy carry the same source nodes, and the drive mode's
    /// connected-layer transition (shared source nodes) would otherwise let
    /// the car drop from the copy onto the own-layer deck anywhere in the
    /// overlap — e.g. mid-bridge over a motorway passing below. Empty when
    /// the area has no layer copies, AND when the copies cover the whole
    /// area (the subtraction yields nothing) — consumers must therefore key
    /// off `layer_copies.is_empty()`, never off this field's emptiness: with
    /// copies and an empty remainder the own-layer deck is NOTHING, not the
    /// full polygon. Computed in `link` pass 3 from the
    /// same clip inputs as the copies (intersection vs difference of the
    /// identical polygons), so the cut vertices are bit-identical in both
    /// derived polygons and the two fit together without gaps or overlaps.
    pub layer_remainder: Vec<(Vec<V>, Vec<Vec<V>>)>,
    /// The longest corresponding road (by clipped length) — defines the
    /// area's center-line, lane markings and stop lines.
    pub best: Option<usize>,
    /// representative center-line, clipped to the area
    pub center: Option<Vec<V>>,
    /// How lane markings render on this deck (classified from the
    /// corresponding highways, see [`AreaMarkings`]).
    pub markings: AreaMarkings,
    /// bbox of outer, for cheap overlap prefilters
    pub bbox: Option<(V, V)>,
    /// When the surface of the area's own corresponding highway changes along
    /// the area (e.g. asphalt -> concrete:plates at a shared node of two ways
    /// of the same street), the area polygon is split there (normal to the
    /// highway tangent) and each piece gets its donor road's surface. Surface
    /// differences between different linked highways never split the area.
    /// Empty = emit the plain area polygon.
    pub splits: Vec<AreaSplit>,
}

/// One additional rendering of an area deck at a cross-layer linked
/// highway's layer (before/after-bridge special case), clipped to the region
/// that justifies the link.
pub(crate) struct LayerCopy {
    pub layer: f64,
    pub outer: Vec<V>,
    pub holes: Vec<Vec<V>>,
}

impl Area {
    pub(crate) fn new(
        outer: Vec<V>,
        holes: Vec<Vec<V>>,
        class: HighwayClass,
        tags: osmpbfreader::Tags,
        node_ids: Vec<i64>,
    ) -> Area {
        let bbox = ring_bbox(&outer);
        let layer = super::tags::layer_of(&tags);
        let layer_explicit = super::tags::opt_layer_of(&tags).is_some();
        Area {
            outer,
            holes,
            class,
            junction: false,
            layer,
            layer_explicit,
            tags,
            node_ids,
            osm_id: 0,
            linked: Vec::new(),
            corresponding: Vec::new(),
            layer_copies: Vec::new(),
            layer_remainder: Vec::new(),
            best: None,
            center: None,
            markings: AreaMarkings::Normal,
            bbox,
            splits: Vec::new(),
        }
    }

    pub(crate) fn with_junction(mut self, junction: bool) -> Area {
        self.junction = junction;
        self
    }

    pub(crate) fn with_osm_id(mut self, osm_id: i64) -> Area {
        self.osm_id = osm_id;
        self
    }

    /// Own-layer deck pieces: the full polygon when there are no layer
    /// copies, else the remainder after subtracting the copy regions.
    /// Keyed off `layer_copies` (not `layer_remainder`): when copies cover
    /// the whole area the remainder is empty and the own-layer deck is
    /// NOTHING, not the full polygon.
    pub(crate) fn own_deck_pieces(&self) -> Vec<(&Vec<V>, &Vec<Vec<V>>)> {
        if self.layer_copies.is_empty() {
            vec![(&self.outer, &self.holes)]
        } else {
            self.layer_remainder.iter().map(|(o, h)| (o, h)).collect()
        }
    }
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
    /// bbox of surface ring, cached to avoid recomputation in hot loops
    pub surface_bbox: Option<(V, V)>,
    pub center: Option<Vec<V>>,
    pub area_idx: Option<usize>,
    pub junction: bool,
    pub layer: f64,
    pub oneway: i8, // 1 forward, -1 backward, 0 bidirectional
    pub lanes_fwd: u32,
    pub lanes_bwd: u32,
    pub width: f64,
    /// bbox of pts, for cheap overlap prefilters
    pub bbox: Option<(V, V)>,
    /// Areas this road corresponds to (same class + layer, vertex inside).
    /// Used as the "friendly" set when clipping this road's markings: those
    /// areas are its own surface, not obstacles.
    pub corr_areas: Vec<usize>,
    /// All areas this road is linked to (class-agnostic, any layer — see
    /// [`Area::linked`]). A road can be linked to multiple areas; linked
    /// areas provide its surface (no estimated geometry inside them) and
    /// clip its extruded surface, across layers for before/after-bridge
    /// links.
    pub linked_areas: Vec<usize>,
    /// Extruded strips (ring, OSM layer) of footway/cycleway/path ways that
    /// connect to this road at a shared node which is NOT an explicit crossing
    /// node. Where they overlap the road, the footway is what is on the ground
    /// — the road surface is cut along them and its markings are clipped.
    pub overlays: Vec<(Vec<V>, f64)>,
    /// Index into `Objects::road_groups` when this road is part of a virtual
    /// physical-appearance group (connected ways with identical class, lanes,
    /// turn:lanes, surface, parking and width). Markings for grouped roads
    /// are computed on the group's combined centerline so dash phase and
    /// arrow spacing stay continuous across way boundaries, then clipped per
    /// member road to its own surface and emitted at its own layer.
    pub group: Option<usize>,
}

/// A virtual group of connected roads with identical physical appearance
/// (class, oneway, lanes, turn:lanes, surface, lane_markings, width, parking,
/// junction). The group exists only for marking computation: lane boundaries,
/// divider dashes and turn arrows are generated on the combined centerline so
/// they are continuous across member way boundaries, then clipped per member
/// road to its own surface and emitted at its own OSM layer. Roads keep their
/// own geometry, surface and layer — nothing is merged.
pub(crate) struct RoadGroup {
    /// Member road indices into `Objects::roads`, ordered along the group's
    /// travel direction (chained by shared endpoint nodes).
    pub members: Vec<usize>,
    /// Combined centerline polyline: concatenation of member center lines,
    /// oriented along the group's travel direction, joined at shared nodes.
    pub combined_center: Vec<V>,
    /// Arc-length range [start, end] of each member within `combined_center`.
    pub member_ranges: Vec<(f64, f64)>,
}

impl Road {
    /// Source node IDs for occlusion connectivity: the road's own nodes, plus
    /// the area's nodes when this road is viewed through a corresponding area
    /// (markings on an area-linked road visually belong to the area surface,
    /// so the connectivity check must match against either).
    pub(crate) fn src_nodes_for(&self, areas: &[Area]) -> Vec<i64> {
        match self.area_idx {
            Some(ai) => {
                // Node lists are small (tens to hundreds); a linear `contains`
                // scan avoids the HashSet allocation for no measurable gain.
                let mut nodes = self.node_ids.clone();
                for &n in &areas[ai].node_ids {
                    if !nodes.contains(&n) {
                        nodes.push(n);
                    }
                }
                nodes
            }
            None => self.node_ids.clone(),
        }
    }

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
        // pts is never read by process_lanes or its callees for area-road
        // views — the area's center and surface replace it. Skip the clone.
        // node_ids IS read (for the occlusion connectivity src_nodes union),
        // so keep it.
        Road {
            id: self.id,
            pts: Vec::new(),
            node_ids: self.node_ids.clone(),
            tags,
            class: self.class,
            surface: Some(a.outer.clone()),
            surface_holes: a.holes.clone(),
            surface_bbox: a.bbox,
            center: a.center.clone(),
            area_idx: Some(ai),
            junction: a.junction,
            layer: self.layer,
            oneway: self.oneway,
            lanes_fwd: lf,
            lanes_bwd: lb,
            width: self.width,
            bbox: self.bbox,
            corr_areas: self.corr_areas.clone(),
            linked_areas: self.linked_areas.clone(),
            overlays: self.overlays.clone(),
            group: None,
        }
    }
}

pub(crate) struct Poly {
    pub outer: Vec<V>,
    pub holes: Vec<Vec<V>>,
    pub tags: osmpbfreader::Tags,
    /// Node IDs of the source OSM way (empty for relation-assembled polys).
    /// Used by the occlusion-transparency connectivity check.
    pub node_ids: Vec<i64>,
    /// Semantic OSM ID: positive = way ID, negative = relation ID, 0 = unknown.
    pub osm_id: i64,
}

/// One emitted road surface polygon. Several roads can share one surface
/// ring; it is emitted only once (dedup by ring identity).
pub struct RoadSurface {
    pub ring: Vec<V>,
    pub holes: Vec<Vec<V>>,
    /// Centerline polyline of the source highway (tile-local meters). Empty
    /// when no centerline is available (e.g. virtual bridge surfaces). Used
    /// by the iso mode's street lamp spawner to orient lamps toward the
    /// road's center line rather than the surface polygon edge.
    pub centerline: Vec<V>,
    pub layer: f64,
    pub area_idx: Option<usize>,
    pub class: HighwayClass,
    /// Name and ref of the OSM highway(s) this surface belongs to: the road's
    /// own `name`/`ref` for an extruded road surface, or the name/ref labels
    /// of ALL linked (corresponding) highways for a junction/area deck — used
    /// by the explore mode's hover overlay and the driving mode's navigation
    /// overlay.
    pub labels: Vec<String>,
    /// bbox of ring, for cheap overlap prefilters
    pub bbox: Option<(V, V)>,
    /// Node IDs of the source OSM way(s). Used by the occlusion-transparency
    /// connectivity check in drive mode (same as `Shape::src_nodes` does for
    /// explore mode). Shared via Rc to avoid clones across tile-clipped pieces.
    pub src_nodes: std::sync::Arc<[i64]>,
    /// Maximum speed limit in km/h from the `maxspeed` tag, when present and
    /// parsable. Shown in the drive mode's navigation overlay.
    pub maxspeed: Option<f64>,
    /// Semantic OSM ID of the source object: positive = way ID, negative =
    /// relation ID, 0 = unknown. Shown in the explore mode's hover overlay.
    pub osm_id: i64,
    /// Type description of the source object (e.g. "highway=residential",
    /// "place=square"). Shown in the explore mode's hover overlay.
    pub type_tag: String,
    /// True when the source is a junction area — an `area:highway` polygon
    /// carrying an OSM `junction` tag (e.g. `junction=roundabout`), not merely
    /// any area deck. The overlays prefix the street line with "Junction:"
    /// only then. Extruded road surfaces never carry the flag.
    pub junction: bool,
    /// True when the source way is a passage through a building
    /// (`tunnel=building_passage`). The drive mode treats buildings
    /// overlapping such a surface as drive-through (no collision), like
    /// buildings over ordinary roads.
    pub passage: bool,
    /// Drive-mode speed class of this surface. Ordinary highway surfaces are
    /// always [`GroundSurface::Baseline`] (asphalt); traffic islands carry
    /// their own class — an explicit `surface` tag classifies as that
    /// surface, without one the island defaults to sett (the render
    /// default), so it is drivable with the sett penalty.
    pub surface_class: GroundSurface,
}

impl RoadSurface {
    pub fn new(ring: Vec<V>, holes: Vec<Vec<V>>, layer: f64, class: HighwayClass) -> RoadSurface {
        let bbox = ring_bbox(&ring);
        RoadSurface {
            ring,
            holes,
            centerline: Vec::new(),
            layer,
            area_idx: None,
            class,
            labels: Vec::new(),
            bbox,
            src_nodes: std::sync::Arc::from(&[][..]),
            maxspeed: None,
            osm_id: 0,
            type_tag: String::new(),
            junction: false,
            passage: false,
            surface_class: GroundSurface::Baseline,
        }
    }

    pub fn with_centerline(mut self, centerline: Vec<V>) -> RoadSurface {
        self.centerline = centerline;
        self
    }

    pub fn with_area_idx(mut self, area_idx: Option<usize>) -> RoadSurface {
        self.area_idx = area_idx;
        self
    }

    pub fn with_labels(mut self, labels: Vec<String>) -> RoadSurface {
        self.labels = labels;
        self
    }

    pub fn with_src_nodes(mut self, src_nodes: impl Into<std::sync::Arc<[i64]>>) -> RoadSurface {
        self.src_nodes = src_nodes.into();
        self
    }

    pub fn with_maxspeed(mut self, maxspeed: Option<f64>) -> RoadSurface {
        self.maxspeed = maxspeed;
        self
    }

    pub fn with_osm_id(mut self, osm_id: i64) -> RoadSurface {
        self.osm_id = osm_id;
        self
    }

    pub fn with_type_tag(mut self, type_tag: String) -> RoadSurface {
        self.type_tag = type_tag;
        self
    }

    pub fn with_junction(mut self, junction: bool) -> RoadSurface {
        self.junction = junction;
        self
    }

    pub fn with_passage(mut self, passage: bool) -> RoadSurface {
        self.passage = passage;
        self
    }

    pub fn with_surface_class(mut self, surface_class: GroundSurface) -> RoadSurface {
        self.surface_class = surface_class;
        self
    }

    /// Surfaces of vehicle roads (where crossing markings belong). Footway /
    /// cycleway / pedestrian patches are not crossed by markings.
    pub fn is_vehicle(&self) -> bool {
        self.class.is_vehicle()
    }
}

/// The 3D style of a `barrier=fence` line, from the `fence_type` tag.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum FenceKind {
    /// Default fence: simple post-and-rail (posts + single top rail).
    #[default]
    Fence,
    /// `fence_type=railing`: metal railing (top/bottom rails + vertical bars).
    Railing,
}

/// A barrier line (`barrier=kerb` / `barrier=fence`): polyline, member node
/// ids (kerbs/fences inherit the OSM layer of the areas sharing their nodes)
/// and its own `layer` tag if any. Fences also carry their `fence_type`
/// (3D style) and `height` tag (3D extrusion height) for the iso mode.
pub(crate) struct Line {
    pub pts: Vec<V>,
    pub node_ids: Vec<i64>,
    pub layer: Option<f64>,
    /// 3D style of a fence (`fence_type` tag); always `Fence` for kerbs.
    pub fence_kind: FenceKind,
    /// Explicit `height` tag in meters (3D extrusion); None = use default.
    pub height: Option<f64>,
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
        super::tags::crossing_width(&self.tags)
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
    pub node_ids: Vec<i64>,
    pub gauge: f64,
    pub layer: Option<f64>,
    pub kind: RailKind,
}

/// All raw objects collected for one tile.
#[derive(Default)]
pub(crate) struct Objects {
    pub areas: Vec<Area>,
    pub roads: Vec<Road>,
    pub road_groups: Vec<RoadGroup>,
    pub buildings: Vec<Poly>,
    /// `building:part` polygons — extruded only in the iso drive mode (see
    /// [`super::emit::emit_building_parts`]); never rendered in 2D modes.
    pub building_parts: Vec<Poly>,
    pub landuse: Vec<Poly>,
    pub leisure: Vec<Poly>,
    pub natural: Vec<Poly>,
    /// `place=square` polygons (town squares, plazas).
    pub places: Vec<Poly>,
    /// `amenity=trolley_bay` areas (shopping cart return bays).
    pub trolley_bays: Vec<Poly>,
    /// Bridge polygons (`man_made=bridge` or rail landuse mapped as a
    /// bridge), each paired with its semantic OSM ID: the way ID for
    /// way-based bridges, the negated relation ID for relation-based ones
    /// (negation avoids way/relation ID collisions). Member shapes reference
    /// the bridge by this ID via `Shape::bridge_group`.
    pub bridges: Vec<(i64, Poly)>,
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
        self.data.nodes.get(node).map(|ll| {
            V::new(
                mercator::lon_to_x(ll.lon) - self.ox,
                mercator::lat_to_y(ll.lat) - self.oy,
            )
        })
    }
    pub fn way_pts(&self, w: &WayRec) -> Vec<V> {
        w.nodes.iter().filter_map(|&n| self.to_local(n)).collect()
    }
}
