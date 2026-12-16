//! The renderable output of a processed tile: shapes plus per-tile stats.

use super::model::RoadSurface;
use crate::geom::V;
use crate::layers::{Layer, Style};
use crate::tile::TileKey;
use std::sync::Arc;

/// Display metadata of a shape's source object — what the explore-mode
/// overlay shows for the highlighted object (the occlusion baseline). Set at
/// emission for object polygons (road surfaces, area decks, buildings, ground
/// polys, bridges); generated shapes (markings, kerbs, ballast beds, points)
/// carry the default (no object of their own).
#[derive(Debug, Clone, Default)]
pub struct ShapeMeta {
    /// Name/ref labels of the source object (empty when unnamed).
    pub labels: Vec<String>,
    /// Type description (e.g. "highway=residential", "building=yes").
    pub type_tag: String,
    /// Semantic OSM ID: positive = way ID, negative = relation ID, 0 = unknown.
    pub osm_id: i64,
    /// Maximum speed limit in km/h from the `maxspeed` tag, when present.
    pub maxspeed: Option<f64>,
    /// True for a junction area (OSM `junction` tag on an area deck).
    pub junction: bool,
    /// OSM `layer` for display: the raw tag value when mapped (e.g. "1",
    /// "-2", "1;2"), else the effective layer as a number — so the explore
    /// overlay shows the stacking even for untagged (default-layer) objects
    /// and for layer copies, whose layer comes from the bridge polygon.
    pub layer: Option<String>,
    /// Raw OSM `level` tag value, when present (e.g. "0", "-1").
    pub level: Option<String>,
    /// Virtual road-group index (into `Objects::road_groups`) when this road
    /// is part of a physical-appearance group. Markings are computed on the
    /// group's combined centerline so dash phase and arrow spacing stay
    /// continuous across member way boundaries. Displayed in explore mode.
    pub group_id: Option<usize>,
}

/// Driving surface class of a ground polygon — the drive mode's speed
/// penalty lookup (see [`crate::app::drive`]). Classified from the OSM tags
/// at emit; road/highway surfaces are always baseline (asphalt).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum GroundSurface {
    /// No penalty — paved or other ground, and the default for shapes that
    /// are no ground polygon.
    #[default]
    Baseline,
    /// Grass (`landuse=grass|meadow|...`, `leisure=park|garden|pitch|...`,
    /// `surface=grass`): acceleration x0.5.
    Grass,
    /// Dirt (`surface=dirt`): like grass, acceleration x0.5.
    Dirt,
    /// Sand (`surface=sand`): acceleration x0.25, top speed x0.5.
    Sand,
    /// Scrub (`natural=scrub`, `landuse=scrub`, `surface=scrub`): acceleration
    /// x0.15 AND the lowest top speed (x0.4).
    Scrub,
    /// Paving stones (`surface=paving_stones|paved`, or built-up landuse
    /// `residential|commercial|retail` without a surface tag): mild bump —
    /// acceleration x0.8, top speed x0.9.
    PavingStone,
    /// Sett paving (`surface=sett`): acceleration x0.5 (like grass/dirt),
    /// no top-speed limit.
    Sett,
    /// Water (`natural=water`, `amenity=fountain`): NOT drivable — water
    /// ground patches are excluded from the drive index, so water is a
    /// barrier like unmapped ground (see [`crate::app::drive`]). The factors
    /// below are never applied; they exist only to keep the enum total.
    Water,
}

impl GroundSurface {
    /// Acceleration factor in drive mode (engine power on this ground).
    pub fn accel_factor(self) -> f64 {
        match self {
            GroundSurface::Baseline => 1.0,
            GroundSurface::Grass | GroundSurface::Dirt | GroundSurface::Sett => 0.5,
            GroundSurface::Sand => 0.25,
            GroundSurface::Scrub => 0.15,
            GroundSurface::PavingStone => 0.8,
            GroundSurface::Water => 0.0,
        }
    }

    /// Top-speed factor in drive mode (scrub limits the total speed most).
    pub fn vmax_factor(self) -> f64 {
        match self {
            GroundSurface::Sand => 0.5,
            GroundSurface::Scrub => 0.4,
            GroundSurface::PavingStone => 0.9,
            GroundSurface::Water => 0.0,
            _ => 1.0,
        }
    }
}

/// One renderable shape. The draw order is `sort_key()` = (OSM `layer` x 1000,
/// render-layer z): a higher-layer road surface hides lower-layer markings,
/// and within one key the insertion order is kept (stable sort upstream).
#[derive(Debug, Clone)]
pub struct Shape {
    pub layer: Layer,
    /// OSM `layer` of the source object, scaled (dominates the draw order).
    pub z_off: f32,
    pub style: Style,
    pub kind: ShapeKind,
    /// Min zoom level at which this shape renders (0 = always, subject to the
    /// layer's own threshold). Used for LOD-graded objects within one layer,
    /// e.g. `area:highway=traffic_island|footway|cycleway|path|service` only
    /// from zoom 15, `railway=platform` areas and `building=roof` from 14.5.
    pub min_zoom: f64,
    /// Max zoom level at which this shape renders (infinity = always).
    /// Used for low-zoom stand-ins, e.g. `landuse=residential` rendered in
    /// the building color below zoom 14 (where buildings are hidden).
    pub max_zoom: f64,
    /// Node IDs of the source OSM way. Used by the occlusion-transparency
    /// feature to distinguish connected surfaces (a road transitioning onto
    /// a bridge at a shared node — directly reachable via the centerline,
    /// NOT an occlusion) from genuine occlusions (a bridge passing over a
    /// road without sharing nodes). Empty for generated shapes (markings,
    /// kerbs, points) that have no single source way. Shared via Rc so
    /// bridge-group members can share one allocation.
    pub src_nodes: Arc<[i64]>,
    /// Semantic OSM ID of the containing `man_made=bridge` polygon (way ID,
    /// or negated relation ID for relation-based bridges). Set by
    /// `associate_bridge_groups` for every shape inside a bridge polygon at
    /// the same z_off. Look up the polygon in
    /// `ProcessedTile::bridge_groups`. The occlusion overlap check uses the
    /// group's ring (stored once per tile) instead of the individual
    /// shape's geometry, so dimming is decided at the bridge-group level.
    pub bridge_group: Option<i64>,
    /// Display metadata of the source object (explore-mode overlay for the
    /// highlighted object).
    pub meta: ShapeMeta,
    /// Building height in meters (0 for non-building shapes) — parsed from
    /// `height` / `building:levels` at emit; used by the iso mode's building
    /// extrusion (see [`crate::app::prop`]).
    pub building_height: f32,
    /// Building min height in meters (`min_height` / `building:min_level`).
    pub building_min_height: f32,
    /// True when the source building outline contains at least one
    /// `building:part` anywhere in the dataset (computed globally at index
    /// build, see [`crate::tile::TileIndex::outlines_with_parts`]). The iso
    /// mode's extrusion and the drive mode's collision then use the parts
    /// instead of this outline; inert in 2D (the outline still renders).
    pub building_has_parts: bool,
    /// Driving surface class of a ground polygon (landuse/leisure/natural/
    /// parking/place polygons) — the drive mode's speed penalty lookup.
    /// Baseline for everything else.
    pub ground_surface: GroundSurface,
    /// Lamp mount type (0 = pole, 1 = wall, 2 = wire) — only meaningful for
    /// PointKind::Lamp point shapes; parsed from `lamp_mount`/`support` at
    /// emit. Used by the iso mode's 3D lamp prop (see [`crate::app::prop`]).
    pub lamp_mount: u8,
    /// Lamp height in meters — only meaningful for PointKind::Lamp point
    /// shapes; parsed from `height`/`light:height` at emit (0 = use default).
    pub lamp_height: f32,
    /// Lamp light color (RGB) for the night-mode "on" state — only meaningful
    /// for PointKind::Lamp point shapes; parsed from `light:colour`/
    /// `lamp_type` at emit.
    pub lamp_color: [f32; 3],
    /// Lamp facing direction as a world-space Z-rotation angle in radians
    /// (the direction the arm/light points) — only meaningful for
    /// PointKind::Lamp point shapes; parsed from `direction`/`light:direction`
    /// at emit. NaN = no direction tag (fall back to nearest-surface
    /// orientation in the iso mode's prop spawner).
    pub lamp_direction: f32,
}

/// A `building:part` polygon record — extruded only in the iso drive mode,
/// never rendered as a 2D shape. Stored per tile in
/// [`ProcessedTile::building_parts`]; the iso mode's prop builder turns them
/// into extruded meshes (see [`crate::app::prop`]).
#[derive(Debug, Clone)]
pub struct BuildingPartRec {
    pub outer: Vec<V>,
    pub holes: Vec<Vec<V>>,
    /// OSM layer offset of the part.
    pub z_off: f32,
    /// Height range in meters (min_h..max_h); min_h > 0 for parts spanning
    /// over something (archways, bridges between wings).
    pub min_h: f32,
    pub max_h: f32,
    /// Wall/roof base color (the 2D building style color).
    pub color: [f32; 4],
    /// Node IDs of the source way (occlusion connectivity).
    pub src_nodes: Arc<[i64]>,
    /// Index of the containing building outline's shape in
    /// [`ProcessedTile::shapes`], when one contains this part in the same
    /// tile — used to sync the part's occlusion dimming with the outline's
    /// 2D shape. (The extrusion skip itself comes from the global
    /// `Shape::building_has_parts` flag, matched at index build across all
    /// tiles.)
    pub outline_shape: Option<usize>,
}

/// A `barrier=fence` polyline record — extruded as a 3D mesh only in the
/// iso drive mode; the 2D modes render the flat ribbon shapes instead.
/// Stored per tile in [`ProcessedTile::fences`]; the iso mode's prop
/// builder turns them into 3D fence/railing meshes (see [`crate::app::prop`]).
#[derive(Debug, Clone)]
pub struct FenceRec {
    /// Polyline in tile-local meters.
    pub pts: Vec<V>,
    /// OSM layer offset of the fence.
    pub z_off: f32,
    /// 3D style: chain-link fence vs. baluster railing.
    pub kind: super::model::FenceKind,
    /// Extrusion height in meters (from the `height` tag or the default).
    pub height: f32,
    /// Node IDs of the source way (occlusion connectivity).
    pub src_nodes: Arc<[i64]>,
    /// Index of the first 2D ribbon shape of this fence in
    /// [`ProcessedTile::shapes`] — used to sync the 3D prop's occlusion
    /// dimming with the 2D shapes.
    pub src_shape: usize,
}

/// Semantic kind of a point feature, classified from the OSM tags at emit
/// time so consumers (e.g. the driving mode's collision index) can match on
/// the type instead of sniffing the render style.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PointKind {
    Lamp,
    Tree,
    Bollard,
    Manhole,
    /// `amenity=trolley_bay` node — shopping cart return bay, typically in
    /// front of supermarkets on parking aisles.
    TrolleyBay,
}

#[derive(Debug, Clone)]
pub enum ShapeKind {
    Poly { outer: Vec<V>, holes: Vec<Vec<V>> },
    Quads { quads: Vec<[V; 4]> },
    Point { p: V, size: f64, kind: PointKind },
}

impl Shape {
    fn new(layer: Layer, z_off: f32, style: Style, kind: ShapeKind) -> Shape {
        Shape {
            layer,
            z_off,
            style,
            kind,
            min_zoom: 0.0,
            max_zoom: f64::INFINITY,
            src_nodes: Arc::from(&[][..]),
            bridge_group: None,
            meta: ShapeMeta::default(),
            building_height: 0.0,
            building_min_height: 0.0,
            building_has_parts: false,
            ground_surface: GroundSurface::Baseline,
            lamp_mount: 0,
            lamp_height: 0.0,
            lamp_color: [1.0, 0.74, 0.40],
            lamp_direction: f32::NAN,
        }
    }
    pub fn poly(layer: Layer, z_off: f32, style: Style, outer: Vec<V>, holes: Vec<Vec<V>>) -> Shape {
        Shape::new(layer, z_off, style, ShapeKind::Poly { outer, holes })
    }
    pub fn quads(layer: Layer, z_off: f32, style: Style, quads: Vec<[V; 4]>) -> Shape {
        Shape::new(layer, z_off, style, ShapeKind::Quads { quads })
    }
    pub fn point(layer: Layer, z_off: f32, style: Style, p: V, size: f64, kind: PointKind) -> Shape {
        Shape::new(layer, z_off, style, ShapeKind::Point { p, size, kind })
    }
    pub fn with_min_zoom(mut self, min_zoom: f64) -> Shape {
        self.min_zoom = min_zoom;
        self
    }
    pub fn with_max_zoom(mut self, max_zoom: f64) -> Shape {
        self.max_zoom = max_zoom;
        self
    }
    /// Set the source way's node IDs (for the occlusion connectivity check).
    pub fn with_src_nodes(mut self, src_nodes: impl Into<Arc<[i64]>>) -> Shape {
        self.src_nodes = src_nodes.into();
        self
    }
    /// Set the source object's display metadata (explore-mode overlay).
    pub fn with_meta(mut self, meta: ShapeMeta) -> Shape {
        self.meta = meta;
        self
    }
    /// LOD: is this shape rendered at the given OSM-style zoom level? Combines
    /// the layer threshold with the shape's own `min_zoom`/`max_zoom`.
    pub fn visible_at_zoom(&self, zoom: f64) -> bool {
        self.layer.visible_at_zoom(zoom) && zoom >= self.min_zoom && zoom < self.max_zoom
    }
    /// Draw order: OSM layer first, then the layer z — so markings are drawn
    /// with their road and a higher-layer deck hides markings below it.
    /// The layer z is doubled before casting to i32 so fractional z values
    /// (e.g. RailLine at 43.5) are not truncated — 43.5 becomes 87, keeping
    /// it strictly above StopLine at 43.0 (86).
    /// `z_off` uses `floor()` (not `as i32` truncation) so negative fractional
    /// values round away from zero: -0.5 -> -1, not 0 (which would collide
    /// with z_off = 0.0).
    pub fn sort_key(&self) -> (i32, i32) {
        (self.z_off.floor() as i32, (self.layer.z() * 2.0) as i32)
    }
}

/// `z_off` value for an OSM layer value (default 0).
pub fn z_off_of(layer: f64) -> f32 {
    (layer * 1000.0) as f32
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layers::Layer;

    #[test]
    fn ground_surface_factors() {
        assert_eq!(GroundSurface::Baseline.accel_factor(), 1.0);
        assert_eq!(GroundSurface::Baseline.vmax_factor(), 1.0);
        assert_eq!(GroundSurface::Grass.accel_factor(), 0.5);
        assert_eq!(GroundSurface::Grass.vmax_factor(), 1.0);
        assert_eq!(GroundSurface::Dirt.accel_factor(), 0.5);
        assert_eq!(GroundSurface::Dirt.vmax_factor(), 1.0);
        assert_eq!(GroundSurface::Sand.accel_factor(), 0.25);
        assert_eq!(GroundSurface::Sand.vmax_factor(), 0.5);
        assert_eq!(GroundSurface::Scrub.accel_factor(), 0.15);
        assert_eq!(GroundSurface::Scrub.vmax_factor(), 0.4);
        assert_eq!(GroundSurface::PavingStone.accel_factor(), 0.8);
        assert_eq!(GroundSurface::PavingStone.vmax_factor(), 0.9);
        assert_eq!(GroundSurface::Sett.accel_factor(), 0.5);
        assert_eq!(GroundSurface::Sett.vmax_factor(), 1.0);
        // water is not drivable (barrier): patches never enter the drive
        // index, so these factors are never applied
        assert_eq!(GroundSurface::Water.accel_factor(), 0.0);
        assert_eq!(GroundSurface::Water.vmax_factor(), 0.0);
    }

    #[test]
    fn shape_min_zoom_combines_with_layer_threshold() {
        // default: governed by the layer alone (RoadSurface is always visible)
        let s = Shape::poly(Layer::RoadSurface, 0.0, Style::solid(0.3, 0.3, 0.3), vec![], vec![]);
        assert!(s.visible_at_zoom(10.0));
        // a traffic-island area shape hides below zoom 15 even though the
        // RoadSurface layer itself is always visible
        let island = s.clone().with_min_zoom(15.0);
        assert!(!island.visible_at_zoom(14.9));
        assert!(island.visible_at_zoom(15.0));
        // ... and below the layer's own threshold it stays hidden regardless
        let b = Shape::poly(Layer::Building, 0.0, Style::solid(0.6, 0.6, 0.6), vec![], vec![])
            .with_min_zoom(15.0);
        assert!(!b.visible_at_zoom(14.0), "building layer hidden below 14 anyway");
        assert!(b.visible_at_zoom(15.0));
        // markings: hidden below 16 even with min_zoom 0
        let m = Shape::quads(Layer::Crossing, 0.0, Style::solid(1.0, 1.0, 1.0), vec![]);
        assert!(!m.visible_at_zoom(15.9));
        assert!(m.visible_at_zoom(16.0));
        // max_zoom: a low-zoom stand-in (e.g. landuse=residential in building
        // color below zoom 14) is visible only below its max_zoom
        let low = s.clone().with_max_zoom(14.0);
        assert!(low.visible_at_zoom(13.9));
        assert!(!low.visible_at_zoom(14.0));
        // combined min/max: normal residential color only from zoom 14 on
        let normal = s.clone().with_min_zoom(14.0);
        assert!(!normal.visible_at_zoom(13.9));
        assert!(normal.visible_at_zoom(14.0));
    }
}

macro_rules! tile_stats {
    ($($(#[$meta:meta])* $name:ident : $t:ty),* $(,)?) => {
        #[derive(Debug, Default, Clone)]
        pub struct TileStats {
            $( $(#[$meta])* pub $name: $t ),*
        }
        impl std::ops::AddAssign<&TileStats> for TileStats {
            fn add_assign(&mut self, o: &TileStats) {
                $( self.$name += o.$name; )*
            }
        }
    };
}

tile_stats! {
    roads: usize,
    areas: usize,
    junction_areas: usize,
    lanes: usize,
    dividers: usize,
    arrows: usize,
    crossings: usize,
    stop_lines: usize,
    buildings: usize,
    landuse: usize,
    leisure: usize,
    natural: usize,
    /// `natural=water` / `amenity=fountain` water areas.
    water: usize,
    places: usize,
    bridges: usize,
    kerbs: usize,
    fences: usize,
    steps: usize,
    rails: usize,
    points: usize,
    /// `road_marking=restriction` / `area:highway=prohibited` marking areas.
    restrictions: usize,
    ms: f64,
}

/// A `man_made=bridge` polygon and the group of shapes inside it at the same
/// z_off. Stored once per tile in `ProcessedTile::bridge_groups`, keyed by
/// the bridge's semantic OSM ID; member shapes reference it via
/// `Shape::bridge_group`. The occlusion check uses this ring for the overlap
/// test (group-level dimming) instead of each member's own geometry.
///
/// The driving mode also uses the bridge polygon as a virtual drivable
/// surface at the bridge's own layer (the before/after-bridge special case,
/// see `app::drive`): the bridge deck `area:highway` polygons often leave
/// holes in the bridge-layer surface, and this polygon fills them so the car
/// cannot drop through onto lower-layer surfaces below.
pub struct BridgeGroup {
    pub ring: Vec<V>,
    pub holes: Vec<Vec<V>>,
    /// OSM `layer` of the bridge polygon. Used by the driving mode to provide
    /// a virtual drivable surface at the bridge layer, filling gaps between
    /// the bridge deck areas so the car does not fall off the deck onto
    /// lower-layer surfaces below.
    pub layer: f64,
    /// Node IDs of the bridge polygon's source way. Used as the virtual
    /// drivable surface's src_nodes for the connectivity checks.
    pub src_nodes: Arc<[i64]>,
}

/// One processed 1 km tile: the shapes to render plus bookkeeping. Also the
/// placeholder value for a tile whose processing panicked (see
/// `app::tiles::process_with_meshes`): the empty tile unblocks the app's
/// bookkeeping (the tile key leaves the in-flight set) instead of wedging it.
#[derive(Default)]
pub struct ProcessedTile {
    pub key: TileKey,
    pub shapes: Vec<Shape>,
    pub stats: TileStats,
    /// The emitted road surfaces (tile-local meters), kept alongside the
    /// shapes so consumers can reuse them without re-deriving geometry —
    /// e.g. the app's driving mode builds its spatial index from these.
    pub road_surfaces: Vec<RoadSurface>,
    /// Bridge polygons (tile-local meters), each stored once, paired with
    /// the bridge's semantic OSM ID (way ID, or negated relation ID).
    /// Member shapes reference them via `Shape::bridge_group`.
    pub bridge_groups: Vec<(i64, BridgeGroup)>,
    /// `building:part` records (tile-local meters) — extruded only in the
    /// iso drive mode; never rendered as 2D shapes.
    pub building_parts: Vec<BuildingPartRec>,
    /// `barrier=fence` polyline records (tile-local meters) — extruded as
    /// 3D meshes only in the iso drive mode; the 2D modes render the flat
    /// ribbon shapes instead.
    pub fences: Vec<FenceRec>,
    /// Test hook: (area way id, its best corresponding road way id) pairs.
    #[doc(hidden)]
    pub debug_area_claims: Vec<(i64, i64)>,
    /// Test hook: (area way id, linked road way id) pairs for every link —
    /// the class-agnostic link relation (a road can be linked to multiple
    /// areas; only same-class same-layer links also correspond).
    #[doc(hidden)]
    pub debug_area_links: Vec<(i64, i64)>,
}

/// All shapes of all tiles in draw order: a stable sort by [`Shape::sort_key`]
/// (so insertion order is kept within one key), each shape paired with its
/// tile origin in world meters for mapping tile-local coordinates to world.
/// Shared by the software rasterizer and the SVG export.
pub fn sorted_shapes(tiles: &[ProcessedTile]) -> Vec<(&Shape, f64, f64)> {
    let mut out: Vec<(&Shape, f64, f64)> = Vec::new();
    for t in tiles {
        let (ox, oy) = t.key.origin();
        for s in &t.shapes {
            out.push((s, ox, oy));
        }
    }
    out.sort_by_key(|(s, _, _)| s.sort_key());
    out
}
