//! Interaction modes: mouse-interactive browsing (default), OSM data explore
//! (hover shows the name/ref, type, OSM ID and max speed of the object under
//! the cursor) and the isometric 3D drive mode (a small car driven freely
//! with the cursor keys, the camera following it and tilting with the zoom —
//! see [`super::iso`]).
//!
//! The mode is chosen with three radio-button icons in a strip left of the
//! compass (upper-right corner): a cursor (browse), a folded map (explore)
//! and a car (iso drive). Explore and iso drive share this module's
//! implementations:
//! the same spatial index ([`DriveIndex`], one entry per processed 1 km tile),
//! the same point lookup ([`surface_at`]) and the same navigation overlay
//! left of the overview map, whose text both modes build through
//! [`overlay_text`] and whose max-speed sign both modes position through
//! [`update_maxspeed_sign`]. The panel layout is shared: the top row holds the
//! current speed at the left (iso drive only — explore leaves the top left
//! empty) and the max-speed sign at the right (both modes, whenever the
//! looked-up object has a maxspeed); below it the street name/ref line —
//! prefixed with "Junction: " when the looked-up object is a junction area
//! (an area deck carrying an OSM `junction` tag — not merely any deck), and
//! in explore mode, which leaves the top left empty, starting a bit higher
//! with a margin line between the street name and the type/OSM ID block. Explore's overlay describes the
//! HIGHLIGHTED object — the occlusion baseline under the mouse cursor
//! ([`super::occlude`]), published via `OcclusionState::baseline_meta` — for
//! every object that can be highlighted, named or not: its name/ref, type and
//! OSM ID (shapes carry this metadata, see `ShapeMeta`). Iso drive looks up the
//! CAR's position and shows the speed plus the road's
//! name/ref labels — for junction decks (area surfaces) the labels of ALL
//! linked highways. Activating iso drive places
//! the car on the nearest highway surface to the screen center. In iso drive the
//! cursor keys drive the car (up/down throttle/brake, left/right steer,
//! space = handbrake) instead of panning the map (see
//! [`super::input::controls`]); in browse and explore mode they pan as usual.
//! A controls hint in the window's lower-left corner (iso drive only) lists
//! the keys, and the 3D car's brake lights light up while braking (down
//! arrow at positive speed or the handbrake). N toggles the night mode (see
//! [`super::night`]): the whole scene darkens and street lamps plus the
//! car's headlights illuminate it with light cones on the ground. F toggles
//! an FPS counter in a small panel directly below the compass (top-right
//! corner, iso drive only).
//!
//! The car drives on the EMITTED road surfaces, not on re-derived geometry: a
//! spatial index ([`DriveIndex`], one entry per processed 1 km tile) is fed
//! from [`crate::process::ProcessedTile::road_surfaces`] (all highway
//! surfaces — vehicle roads AND non-vehicle highways like footways,
//! cycleways and paths, with their linked highway name/ref labels —
//! RoadSurface -> Area -> linked roads), the emitted ground polygons
//! (landuse/leisure/natural/parking/place, with their [`GroundSurface`]
//! speed-penalty class), kerb line segments, and the collision shapes
//! (buildings as polygons, trees/lamps/bollards as circles, fences as
//! quads). Drivable area: highway surfaces and ground polygons of the car's
//! own OSM `layer` — "no ground" (no mapped surface or ground polygon
//! covering the point at that layer) is a BARRIER, so the car can only drive
//! on mapped geometry. Layer changes remain possible
//! ONLY via connected highways (see below); moving between highway and
//! non-highway ground is possible whenever both share the car's layer, and a
//! car on non-highway ground (no highway surface under it) cannot change
//! layer at all. Collision
//! targets of the car's layer: building footprints — `building:part`
//! polygons instead of the outline when the building has parts, with holes
//! respected (courtyards are drivable) — except elevated buildings/parts
//! (`building:min_level`/`min_height` > 0, drive underneath) and buildings
//! overlapping a same-layer vehicle surface or building passage
//! (`tunnel=building_passage`); tree/lamp/bollard point circles (a tree
//! standing ON a vehicle surface is ignored as a mapping error — except on
//! parking areas, where trees are legitimate; trees on footways or grass
//! still collide); and fence segments. Kerbs are passable
//! everywhere, but crossing one brakes the car (up to speed x [`KERB_SLOW`])
//! and deflects its heading toward the kerb direction (up to
//! [`KERB_STEER_MAX`]) — both scaled by how orthogonal the hit is and by
//! speed.
//! **Surface speed penalties** ([`surface_factors`]): highway surfaces are
//! baseline (asphalt) — except traffic islands, which are drivable with
//! their own class (sett by default, or their explicit `surface`/`landuse`
//! tag) and win over the road or deck beneath them; ground polygons use their
//! [`GroundSurface`] factors — grass and dirt x0.5 acceleration, sand x0.25
//! acceleration and x0.5 top speed, scrub x0.15 acceleration AND x0.4 top
//! speed, paving stones x0.8 acceleration and x0.9 top speed, sett x0.5
//! acceleration (decaying toward the cap at
//! [`SURFACE_DECEL`] m/s^2 instead of clamping instantly). Steering rotates
//! the car around its FRONT WHEELS ([`PIVOT_OFF`] ahead of
//! the center), not around its center — the rear swings wide in turns.
//! Movement is free
//! (position + heading + speed); a step is only accepted when the target
//! position is drivable on the car's layer and
//! collision-free, otherwise the car slides along the blocking axis or
//! stops. **Layer changes — the before/after-bridge special case:** the car
//! changes OSM layer ONLY along connected roads, i.e. surfaces whose source
//! ways share OSM nodes ([`connected_layer_surface`]). A path from layer to
//! layer must work in both directions — onto a bridge deck, off a bridge end,
//! into a tunnel (negative layer). Surfaces that are NOT connected in the OSM
//! data model can never be transitioned between: the car cannot fall off a
//! bridge deck onto an unrelated surface passing below, and passing under a
//! bridge keeps the lower layer. Additionally, each `man_made=bridge` polygon
//! provides a virtual drivable surface at the bridge's own layer (see
//! [`build_tile_drive`]), filling gaps between the bridge deck areas so the
//! car cannot drop through holes in the bridge-layer surface.

use super::camera::{Cam, Dirty};
use super::occlude::OcclusionState;
use super::overview::{
    disk_mesh, overlay_output_mode, quads_mesh, ring_mesh, ring_pts, tris_mesh, ui_rects,
    COMPASS_NOMINAL, MARGIN, PxRect,
};
use super::state::MapState;
use crate::geom::{bboxes_overlap, point_in_poly, point_in_ring, point_seg_dist, polys_overlap, ribbon_quads, ring_bbox, V};
use crate::layers::Layer;
use crate::process::{GroundSurface, PointKind, ProcessedTile, ShapeKind, ShapeMeta};
use crate::tile::TileKey;
use bevy::camera::visibility::RenderLayers;
use bevy::ecs::system::SystemParam;
use bevy::math::DVec2;
use bevy::prelude::*;
use bevy::sprite::{Anchor, Text2d};
use bevy::text::{TextColor, TextFont};
use std::collections::{HashMap, HashSet};

/// Collision radius of the car (half its width plus a small margin), meters.
pub const CAR_R: f64 = 0.6;
/// Throttle acceleration (m/s^2), braking deceleration, max speed (~120 km/h),
/// max reverse speed, coasting deceleration, steering rate (rad/s).
pub const ACCEL: f64 = 7.0;
pub const BRAKE: f64 = 14.0;
/// Handbrake deceleration (m/s^2, space bar): much stronger than the foot
/// brake, brings the car to a full stop without reversing.
pub const HANDBRAKE: f64 = 25.0;
pub const VMAX: f64 = 33.0;
pub const VREV: f64 = -6.0;
pub const COAST: f64 = 2.5;
pub const STEER_RATE: f64 = 2.4;
/// Steering input ramp rate (per second): how fast the steering state moves
/// toward the key target. Digital keys are on/off; ramping simulates analog
/// input so short taps give fine control and holds ramp to full lock.
pub const STEER_RAMP: f64 = 5.0;
/// Steering auto-center rate (per second): how fast the steering state
/// returns to zero when no key is pressed, so the car naturally straightens
/// out instead of keeping the last steering angle.
pub const STEER_RETURN: f64 = 7.0;
/// Rotation center offset toward the front (meters ahead of the car's
/// center): steering rotates the car around its FRONT WHEELS (the car
/// mesh's front axle sits at +0.55 in car-local y), not around its center —
/// the rear swings wide in turns like a real car steering at the front
/// wheels. At a standstill the front axle stays fixed in world space and
/// the center orbits it on a circle of this radius.
pub const PIVOT_OFF: f64 = 0.55;
/// Deceleration (m/s^2) toward a surface's top-speed cap when the car is
/// above it (e.g. entered scrub at full speed) — decays instead of clamping
/// instantly. Must exceed ACCEL so full throttle cannot hold a speed above
/// the cap. The per-surface acceleration/top-speed factors live on
/// [`GroundSurface::accel_factor`]/[`GroundSurface::vmax_factor`].
pub const SURFACE_DECEL: f64 = 10.0;
/// Speed multiplier per kerb crossing at a perpendicular (orthogonal) hit;
/// shallower crossings brake less — the brake scales with |sin| of the
/// crossing angle, from KERB_SLOW (orthogonal) to 1.0 (parallel, no brake).
pub const KERB_SLOW: f64 = 0.7;
/// Maximum heading deflection per kerb crossing (radians, ~20 deg) — reached
/// at VMAX crossing the kerb perpendicularly; scales with speed and with how
/// perpendicular the crossing is.
pub const KERB_STEER_MAX: f64 = 0.35;
/// Speed-limit traffic sign (German/European style: white disk, red ring,
/// black number) shown at the nav panel's top-right corner in explore and
/// iso drive mode, whenever the looked-up object has a maxspeed. Dimensions
/// in nav-panel pixels.
pub const SIGN_R: f64 = 20.0;
/// Red ring width (px); the ring path radius is SIGN_R - SIGN_RING_W/2.
pub const SIGN_RING_W: f64 = 5.0;
/// White disk radius (px), fits inside the red ring.
pub const SIGN_DISK_R: f64 = 14.5;
/// Sign number font size (px).
pub const SIGN_FONT_SIZE: f32 = 19.0;
/// Controls-hint panel (lower-left corner, iso drive mode only): panel size
/// in logical px, font size, and padding inside the panel. The width fits
/// the longest line ("up/down = throttle/brake", 23 chars) at the monospace
/// advance of ~0.6 em plus padding, with slack; the height fits five lines.
pub const HINT_W: f64 = 240.0;
pub const HINT_H: f64 = 124.0;
pub const HINT_FONT_SIZE: f32 = 15.0;
pub const HINT_PAD: f64 = 12.0;
/// The controls-hint text (iso drive mode): which key does what.
pub const HINT_TEXT: &str =
    "up/down = throttle/brake\nleft/right = steer\nspace = handbrake\nn = night mode\nf = fps counter";
/// FPS counter panel (top-right corner, directly below the compass, iso
/// drive mode only): panel size in logical px, font size and padding.
/// Toggled with the F key.
pub const FPS_W: f64 = 110.0;
pub const FPS_H: f64 = 30.0;
pub const FPS_FONT_SIZE: f32 = 15.0;
pub const FPS_PAD: f64 = 8.0;
/// Brake-light material tints (multiplied with the lamps' white vertex
/// color, lambert-shaded by prop.wgsl): dark red when off, bright red while
/// braking.
pub const BRAKE_LIGHT_OFF: Vec4 = Vec4::new(0.30, 0.04, 0.04, 1.0);
pub const BRAKE_LIGHT_ON: Vec4 = Vec4::new(1.0, 0.08, 0.05, 1.0);

/// The interaction mode, chosen with the radio-button icons in the strip
/// left of the compass (cursor / map / car).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum Mode {
    /// Mouse-interactive map browsing (default): pan/zoom/rotate, no overlay.
    #[default]
    Browse,
    /// OSM data explore: the overlay shows the name/ref of the object under
    /// the mouse cursor.
    Explore,
    /// Isometric 3D drive mode: the cursor keys drive a car, the camera
    /// follows it and tilts with the zoom; buildings/trees/lights/bollards
    /// render as 3D (see [`super::iso`]).
    Iso,
}

impl Mode {
    /// The mode's index within the button strip (0 = cursor, 1 = map,
    /// 2 = car).
    pub(crate) fn button_index(self) -> usize {
        match self {
            Mode::Browse => 0,
            Mode::Explore => 1,
            Mode::Iso => 2,
        }
    }

    /// The mode of a button-strip index (inverse of [`Mode::button_index`]).
    pub(crate) fn from_button_index(i: usize) -> Mode {
        match i {
            0 => Mode::Browse,
            1 => Mode::Explore,
            _ => Mode::Iso,
        }
    }

    /// True for the driving mode (cursor keys drive the car, camera follows).
    pub(crate) fn is_driving(self) -> bool {
        matches!(self, Mode::Iso)
    }
}

// ---------------------------------------------------------------- drive index

/// One drivable road surface in the index (app-origin-relative meters).
/// (Kerbs are deliberately NOT collision targets — cars drive over them
/// everywhere; the drivable-surface clamp keeps the car on the road/footway
/// geometry. Non-vehicle highway surfaces — footways, cycleways, paths —
/// are drivable too; excluded are restriction markings, traffic islands and
/// railway platforms.)
#[derive(Debug)]
pub struct DrivableSurface {
    pub ring: Vec<V>, // closed
    pub holes: Vec<Vec<V>>,
    /// Centerline polyline of the source highway (app-origin-relative
    /// meters). Empty when no centerline is available (e.g. virtual bridge
    /// surfaces). Used by the iso mode's street lamp spawner to orient lamps
    /// toward the road's center line rather than the surface polygon edge.
    pub centerline: Vec<V>,
    /// Highway class of the source object — used to rank nearby highways
    /// (e.g. street lamps orient toward the highest-class highway within
    /// reach, see [`nearest_high_class_surface`]).
    pub class: crate::osm::HighwayClass,
    /// OSM `layer` of the source object — the car drives on one layer only.
    pub osm_layer: f64,
    /// True for an area surface (junction deck / area road): its `labels` are
    /// ALL linked highways, and it wins over overlapping extruded road
    /// surfaces in lookups.
    pub area: bool,
    /// True when the source is a junction area — an area deck carrying an OSM
    /// `junction` tag, not merely any area deck. The overlay prefixes the
    /// street line with "Junction:" only then.
    pub junction: bool,
    /// Linked highway name/ref labels (all of them for a junction deck) —
    /// what the iso drive mode's overlay shows, same as explore mode's hover.
    pub labels: Vec<String>,
    /// Node IDs of the source OSM way(s). Used by the occlusion-transparency
    /// connectivity check in iso drive mode (same as explore mode uses
    /// `Occluder::src_nodes`).
    pub src_nodes: std::sync::Arc<[i64]>,
    /// Maximum speed limit in km/h from the `maxspeed` tag, when present.
    pub maxspeed: Option<f64>,
    /// True for a vehicle road surface. Non-vehicle surfaces (footway,
    /// cycleway, path, ...) are drivable too, but they do NOT exempt
    /// overlapping buildings from collision (a building along a footway still
    /// blocks) and they do not ignore trees standing on them.
    pub vehicle: bool,
    /// True for a passage through a building (`tunnel=building_passage`):
    /// buildings overlapping such a surface are drive-through.
    pub passage: bool,
    /// Drive-mode speed class of this surface. Ordinary highway surfaces are
    /// baseline (asphalt); traffic islands carry their own class (sett by
    /// default, or their explicit `surface` tag) — see
    /// [`crate::process::emit`]'s `island_surface_class`.
    pub surface_class: GroundSurface,
    /// True for a traffic island (`area:highway=traffic_island`): wins over
    /// overlapping area decks and extruded roads in lookups, so its surface
    /// class applies where it covers them.
    pub island: bool,
}

/// A collision target (app-origin-relative meters).
#[derive(Debug)]
pub enum Obstacle {
    /// Building polygon (outline or `building:part`), with its holes — a
    /// courtyard inside the ring is drivable. Elevated buildings/parts
    /// (`building:min_level`/`min_height` > 0) are not targets at all: the
    /// car drives underneath them.
    Poly {
        ring: Vec<V>,
        holes: Vec<Vec<V>>,
        osm_layer: f64,
    },
    /// Point feature (tree / lamp / bollard), `r` = rendered radius. A tree
    /// standing ON a vehicle road surface is ignored (mapping error — the
    /// renderer skips those on vehicle areas for the same reason), except on
    /// parking areas where trees are legitimate. Trees on non-vehicle
    /// surfaces (footways etc.) and bollards and lamps on the road are hard
    /// targets.
    Circle {
        p: V,
        r: f64,
        osm_layer: f64,
        kind: PointKind,
    },
    /// Fence quad. Kerbs are NOT targets anywhere (cars drive over them,
    /// including on bridge decks — the surface clamp keeps the car on the
    /// drivable geometry). The quad is the
    /// emitted render piece: an intact ribbon rectangle, or a degenerate fan
    /// triangle `[a, b, c, c]` when emit-time tile clipping cut a
    /// boundary-crossing quad (see `process::tileclip`). Collision follows
    /// the quad's actual geometry — deriving a centerline segment + radius
    /// from assumed ribbon corners would give those fan triangles phantom
    /// multi-meter radii.
    Quad { q: [V; 4], osm_layer: f64 },
}

/// One occludable shape in the index (app-origin-relative meters): its
/// geometry, draw-order key and per-tile shape index. Used by the
/// occlusion-transparency feature (see [`super::occlude`]): in explore/iso-drive
/// mode, shapes on a higher draw-order layer that overlap the current object
/// (under the cursor / car) are drawn extra transparent.
#[derive(Debug)]
pub struct Occluder {
    pub ring: Vec<V>, // closed
    pub holes: Vec<Vec<V>>,
    /// Draw-order key: (OSM layer offset z_off, render-layer z). An occluder
    /// must have a strictly higher key than the baseline to occlude it.
    pub key: (f32, f32),
    /// The render layer of the source shape. Stored as the enum (not just
    /// the z value in `key.1`) so callers can match on it directly without
    /// fragile float comparisons.
    pub layer: Layer,
    /// Index into `ProcessedTile::shapes` (for the entity lookup).
    pub shape_idx: usize,
    /// Whether this shape can serve as the explore-mode baseline (the
    /// "current object"). Only polygon shapes qualify — markings, kerbs and
    /// point features are part of their parent object, not standalone
    /// objects under the cursor.
    pub baseline_eligible: bool,
    /// Node IDs of the source OSM way. Used to distinguish connected surfaces
    /// (a road transitioning onto a bridge at a shared node — directly
    /// reachable via the centerline, NOT an occlusion) from genuine
    /// occlusions (a bridge passing over a road without sharing nodes).
    /// Empty for generated shapes without a single source way.
    pub src_nodes: std::sync::Arc<[i64]>,
    /// Semantic OSM ID of the containing `man_made=bridge` polygon (way ID,
    /// or negated relation ID). When set, the occlusion overlap check uses
    /// the bridge's ring from `TileDrive::bridge_groups` instead of the
    /// shape's own geometry — dimming is decided at the bridge-group level.
    pub bridge_group: Option<i64>,
    /// Display metadata of the source object — what the explore-mode overlay
    /// shows for the highlighted object (only polygon occluders are
    /// baseline-eligible; quad/point occluders carry the default).
    pub meta: ShapeMeta,
}

/// One ground polygon in the index (app-origin-relative meters): drivable
/// off-road area with its speed-penalty surface class. Ground polygons exist
/// per OSM layer; the topmost (highest draw-order key) patch containing the
/// point wins the penalty lookup.
#[derive(Debug)]
pub struct GroundPatch {
    pub ring: Vec<V>, // closed
    pub holes: Vec<Vec<V>>,
    pub osm_layer: f64,
    pub surface: GroundSurface,
    /// Draw-order key (z_off, render-layer z) for the topmost-wins lookup.
    pub key: (f32, f32),
}

/// One kerb line segment in the index (app-origin-relative meters): the
/// longest edge of an emitted kerb quad (ribbon quads are long and thin;
/// the longest edge is also robust for the degenerate fan triangles that
/// emit-time tile clipping produces). Used for the kerb-crossing effect —
/// kerbs are passable, but crossing one brakes and deflects the car.
#[derive(Debug)]
pub struct KerbSeg {
    pub a: V,
    pub b: V,
    pub osm_layer: f64,
}

#[derive(Default)]
pub struct TileDrive {
    pub surfaces: Vec<DrivableSurface>,
    pub obstacles: Vec<Obstacle>,
    /// Ground polygons (landuse/leisure/natural/parking/place) — drivable
    /// off-road area with speed penalties.
    pub grounds: Vec<GroundPatch>,
    /// Kerb line segments for the crossing effect.
    pub kerbs: Vec<KerbSeg>,
    /// Polygon shapes for the occlusion-transparency lookup.
    pub occluders: Vec<Occluder>,
    /// Bridge polygon rings (app-origin-relative), each stored once, keyed
    /// by the bridge's semantic OSM ID. Occluders reference them via
    /// `Occluder::bridge_group`.
    pub bridge_groups: HashMap<i64, Vec<V>>,
}

/// Grid cell size (meters) of the drive index's uniform grid.
const GRID_CELL: f64 = 25.0;

fn cell_of(p: V) -> (i64, i64) {
    (
        (p.x / GRID_CELL).floor() as i64,
        (p.y / GRID_CELL).floor() as i64,
    )
}

/// All grid cells overlapped by a bbox.
fn cells_over(bbox: (V, V)) -> Vec<(i64, i64)> {
    let c0 = cell_of(bbox.0);
    let c1 = cell_of(bbox.1);
    let mut out = Vec::new();
    for cx in c0.0..=c1.0 {
        for cy in c0.1..=c1.1 {
            out.push((cx, cy));
        }
    }
    out
}

/// Twice the signed area of a quad (shoelace formula); ~0 for degenerate
/// quads such as the fan triangles `[a, b, c, c]` from emit-time clipping.
fn quad_area2(q: &[V; 4]) -> f64 {
    let mut a = 0.0;
    for i in 0..4 {
        let (p, r) = (q[i], q[(i + 1) % 4]);
        a += p.x * r.y - r.x * p.y;
    }
    a
}

/// bbox of an obstacle, padded so that a query disc of radius `CAR_R` at any
/// point of the bbox finds the obstacle in the point's own grid cell.
fn obstacle_bbox(o: &Obstacle) -> (V, V) {
    match o {
        Obstacle::Poly { ring, .. } => {
            let (mn, mx) = ring_bbox(ring).unwrap_or((V::new(0.0, 0.0), V::new(0.0, 0.0)));
            (mn - V::new(CAR_R, CAR_R), mx + V::new(CAR_R, CAR_R))
        }
        Obstacle::Circle { p, r, .. } => {
            let d = *r + CAR_R;
            (*p - V::new(d, d), *p + V::new(d, d))
        }
        Obstacle::Quad { q, .. } => {
            let (mn, mx) =
                ring_bbox(q).unwrap_or((V::new(0.0, 0.0), V::new(0.0, 0.0)));
            (mn - V::new(CAR_R, CAR_R), mx + V::new(CAR_R, CAR_R))
        }
    }
}

/// Spatial index over the emitted per-tile geometry, fed from
/// [`crate::process::ProcessedTile`]s as they are processed (see
/// [`super::tiles::handle_tile_msgs`]). Besides the per-tile lists, a uniform
/// grid (25 m cells) maps each cell to the surfaces/obstacles/named objects
/// whose bbox covers it, so the per-frame queries are single-cell lookups.
/// Serves both the driving mode (surfaces + obstacles) and the explore mode
/// (named objects).
#[derive(Resource, Default)]
pub struct DriveIndex {
    /// Dataset generation the index was built for (cleared on reload).
    pub gen: u64,
    pub tiles: HashMap<TileKey, TileDrive>,
    /// cell -> (tile, surface index) for drivable surfaces.
    surf_cells: HashMap<(i64, i64), Vec<(TileKey, usize)>>,
    /// cell -> (tile, obstacle index) for collision targets.
    obs_cells: HashMap<(i64, i64), Vec<(TileKey, usize)>>,
    /// cell -> (tile, ground patch index) for the off-road drivable area and
    /// speed penalties.
    ground_cells: HashMap<(i64, i64), Vec<(TileKey, usize)>>,
    /// cell -> (tile, kerb segment index) for the kerb-crossing effect.
    kerb_cells: HashMap<(i64, i64), Vec<(TileKey, usize)>>,
    /// cell -> (tile, occluder index) for the occlusion-transparency lookup.
    occ_cells: HashMap<(i64, i64), Vec<(TileKey, usize)>>,
}

impl DriveIndex {
    pub fn clear(&mut self) {
        self.tiles.clear();
        self.surf_cells.clear();
        self.obs_cells.clear();
        self.ground_cells.clear();
        self.kerb_cells.clear();
        self.occ_cells.clear();
    }
}

/// Drop the index when a new dataset was loaded (its tiles re-ingest as they
/// are processed again).
fn sync_gen(index: &mut DriveIndex, state: &MapState) {
    if index.gen != state.data_gen {
        index.clear();
        index.gen = state.data_gen;
    }
}

/// Insert one tile's drive data into the index (per-tile lists + grid cells).
pub fn add_tile(idx: &mut DriveIndex, key: TileKey, td: TileDrive) {
    for (i, s) in td.surfaces.iter().enumerate() {
        if let Some(bbox) = ring_bbox(&s.ring) {
            for c in cells_over(bbox) {
                idx.surf_cells.entry(c).or_default().push((key, i));
            }
        }
    }
    for (i, o) in td.obstacles.iter().enumerate() {
        for c in cells_over(obstacle_bbox(o)) {
            idx.obs_cells.entry(c).or_default().push((key, i));
        }
    }
    for (i, g) in td.grounds.iter().enumerate() {
        if let Some(bbox) = ring_bbox(&g.ring) {
            for c in cells_over(bbox) {
                idx.ground_cells.entry(c).or_default().push((key, i));
            }
        }
    }
    for (i, s) in td.kerbs.iter().enumerate() {
        // padded generously: the crossing query covers the movement segment
        // bbox (up to ~VMAX * 0.1 s per step) plus the car radius
        let pad = CAR_R + 4.0;
        let mn = V::new(s.a.x.min(s.b.x), s.a.y.min(s.b.y)) - V::new(pad, pad);
        let mx = V::new(s.a.x.max(s.b.x), s.a.y.max(s.b.y)) + V::new(pad, pad);
        for c in cells_over((mn, mx)) {
            idx.kerb_cells.entry(c).or_default().push((key, i));
        }
    }
    for (i, o) in td.occluders.iter().enumerate() {
        if let Some(bbox) = ring_bbox(&o.ring) {
            for c in cells_over(bbox) {
                idx.occ_cells.entry(c).or_default().push((key, i));
            }
        }
    }
    idx.tiles.insert(key, td);
}

/// Build one tile's drive data — highway surfaces (drivable, with their
/// linked highway name/ref labels; vehicle and non-vehicle classes alike,
/// except restriction markings, traffic islands and platforms) and the
/// collision shapes (building polygons — outlines without parts, plus
/// `building:part` records; point features; fence quads), converted from
/// tile-local to app-origin-relative meters — without touching the index.
/// This is the expensive part (geometry copying plus the building/surface
/// overlap pass), so it runs on the tile worker threads; the main thread
/// only inserts the result via [`add_tile`].
pub fn build_tile_drive(tile: &ProcessedTile, origin: (f64, f64)) -> TileDrive {
    let (ko_x, ko_y) = tile.key.origin();
    let tr = |p: V| V::new(p.x + ko_x - origin.0, p.y + ko_y - origin.1);
    let mut td = TileDrive::default();
    // Bridge group rings, transformed once — occluders reference them by ID.
    for (id, g) in &tile.bridge_groups {
        td.bridge_groups.insert(*id, g.ring.iter().map(|p| tr(*p)).collect());
    }
    for s in &tile.road_surfaces {
        // All highway surfaces are drivable — vehicle roads and non-vehicle
        // highways (footway/cycleway/path/pedestrian/steps/...) alike, so the
        // car can leave the asphalt and drive over kerbs onto footways.
        // Traffic islands are drivable too — with their own surface class
        // (sett by default), which wins over the road/deck beneath them.
        // Excluded: restriction markings (prohibited) and railway platforms
        // (not a highway).
        if matches!(
            s.class,
            crate::osm::HighwayClass::Prohibited | crate::osm::HighwayClass::Platform
        ) {
            continue;
        }
        td.surfaces.push(DrivableSurface {
            ring: s.ring.iter().map(|p| tr(*p)).collect(),
            holes: s.holes.iter().map(|h| h.iter().map(|p| tr(*p)).collect()).collect(),
            centerline: s.centerline.iter().map(|p| tr(*p)).collect(),
            class: s.class,
            osm_layer: s.layer,
            area: s.area_idx.is_some(),
            junction: s.junction,
            labels: s.labels.clone(),
            src_nodes: s.src_nodes.clone(),
            maxspeed: s.maxspeed,
            vehicle: s.is_vehicle(),
            passage: s.passage,
            surface_class: s.surface_class,
            island: s.class == crate::osm::HighwayClass::TrafficIsland,
        });
    }
    // Virtual drivable surface per bridge polygon at the bridge's OSM layer
    // (the before/after-bridge special case, see the module doc): the bridge
    // deck `area:highway` polygons often don't cover the full `man_made=bridge`
    // polygon, leaving holes in the bridge-layer drivable surface. Without
    // this fallback the car would drop through a hole — and since layer
    // changes require connected source ways ([`connected_layer_surface`]), an
    // unconnected lower-layer surface below must never catch it. `area: false`
    // so real area decks and road surfaces at the same layer always win in
    // lookups — the virtual surface is only a last-resort fallback.
    for (_, g) in &tile.bridge_groups {
        td.surfaces.push(DrivableSurface {
            ring: g.ring.iter().map(|p| tr(*p)).collect(),
            holes: g.holes.iter().map(|h| h.iter().map(|p| tr(*p)).collect()).collect(),
            centerline: Vec::new(),
            class: crate::osm::HighwayClass::Other,
            osm_layer: g.layer,
            area: false,
            junction: false,
            labels: Vec::new(),
            src_nodes: g.src_nodes.clone(),
            maxspeed: None,
            // counts as a vehicle surface for the building-exemption rule
            // (as before, when only vehicle surfaces existed)
            vehicle: true,
            passage: false,
            surface_class: GroundSurface::Baseline,
            island: false,
        });
    }
    for sh in &tile.shapes {
        let osm_layer = sh.z_off as f64 / 1000.0;
        match (&sh.kind, sh.layer) {
            (ShapeKind::Poly { outer, holes }, Layer::Building) => {
                // outlines with building:parts are replaced by the parts
                // (collision comes from the part records below); elevated
                // outlines (min_level/min_height > 0) are drive-under — no
                // collision at ground level
                if sh.building_has_parts || sh.building_min_height > 0.0 {
                    continue;
                }
                td.obstacles.push(Obstacle::Poly {
                    ring: outer.iter().map(|p| tr(*p)).collect(),
                    holes: holes.iter().map(|h| h.iter().map(|p| tr(*p)).collect()).collect(),
                    osm_layer,
                });
            }
            (ShapeKind::Point { p, size, kind }, Layer::Point) => {
                // manhole covers are flat — not a collision target; trees,
                // street lamps and bollards are
                if *kind != PointKind::Manhole {
                    // Trees and lamps collide only with their trunk, not the
                    // canopy/arm: the 2D point size is the canopy radius
                    // (tree, default 1.5 m) or the dot radius (lamp, 0.4 m),
                    // but the trunk is ~0.3 m (tree) / ~0.1 m (lamp).
                    // Bollards keep their rendered radius.
                    let r = match kind {
                        PointKind::Tree => 0.3,
                        PointKind::Lamp => 0.1,
                        _ => *size,
                    };
                    td.obstacles.push(Obstacle::Circle {
                        p: tr(*p),
                        r,
                        osm_layer,
                        kind: *kind,
                    });
                }
            }
            // fences are hard collision targets; kerbs are not (cars drive over
            // kerbs everywhere — the drivable-surface clamp keeps the car on
            // the road/footway geometry, including on bridge decks, where the
            // virtual bridge surface ends at the bridge polygon). Collision
            // follows each quad's actual geometry: intact ribbon rectangles
            // and the degenerate fan triangles [a, b, c, c] that emit-time
            // tile clipping produces for boundary-crossing quads (deriving a
            // segment + radius from assumed ribbon corners gave those
            // triangles phantom multi-meter radii).
            (ShapeKind::Quads { quads }, Layer::Fence) => {
                for q in quads {
                    if quad_area2(q).abs() < 1e-9 {
                        continue; // zero-area degenerate
                    }
                    td.obstacles.push(Obstacle::Quad {
                        q: [tr(q[0]), tr(q[1]), tr(q[2]), tr(q[3])],
                        osm_layer,
                    });
                }
            }
            // kerb quads: passable, but crossing one brakes and deflects the
            // car (see kerb_crossing_effect). Store the longest edge as the
            // kerb line — ribbon quads are long and thin, and the longest
            // edge is also robust for the degenerate fan triangles [a, b, c, c]
            // that emit-time tile clipping produces.
            (ShapeKind::Quads { quads }, Layer::Kerb) => {
                for q in quads {
                    if quad_area2(q).abs() < 1e-9 {
                        continue; // zero-area degenerate
                    }
                    let mut best = (0.0f64, q[0], q[1]);
                    for i in 0..4 {
                        let (a, b) = (q[i], q[(i + 1) % 4]);
                        let l = (b - a).norm();
                        if l > best.0 {
                            best = (l, a, b);
                        }
                    }
                    if best.0 > 1e-9 {
                        td.kerbs.push(KerbSeg {
                            a: tr(best.1),
                            b: tr(best.2),
                            osm_layer,
                        });
                    }
                }
            }
            // ground polygons (landuse/leisure/natural/parking/place):
            // drivable off-road area with their speed-penalty surface class.
            // Water patches (natural=water, amenity=fountain) are NOT
            // indexed: water is a barrier like unmapped ground, so the car
            // cannot drive onto it.
            (ShapeKind::Poly { outer, holes }, Layer::Landuse | Layer::Leisure | Layer::LeisureOnRoad) => {
                if outer.len() < 3 || sh.ground_surface == GroundSurface::Water {
                    continue;
                }
                td.grounds.push(GroundPatch {
                    ring: outer.iter().map(|p| tr(*p)).collect(),
                    holes: holes.iter().map(|h| h.iter().map(|p| tr(*p)).collect()).collect(),
                    osm_layer,
                    surface: sh.ground_surface,
                    key: (sh.z_off, sh.layer.z()),
                });
            }
            _ => {}
        }
    }
    // `building:part` records as collision targets (they replace their
    // outline, see above). Elevated parts (min_h > 0 — archways, wings
    // spanning over a passage) are drive-under: no collision at ground
    // level. Part geometry is tile-clipped at emit, so each record is this
    // tile's own piece.
    for part in &tile.building_parts {
        if part.min_h > 0.0 {
            continue;
        }
        td.obstacles.push(Obstacle::Poly {
            ring: part.outer.iter().map(|p| tr(*p)).collect(),
            holes: part
                .holes
                .iter()
                .map(|h| h.iter().map(|p| tr(*p)).collect())
                .collect(),
            osm_layer: part.z_off as f64 / 1000.0,
        });
    }
    // Buildings overlapping a drivable surface of the same layer don't block
    // (the renderer draws them transparent over the road — the road wins).
    // With non-vehicle surfaces drivable too, the exemption is restricted to
    // VEHICLE surfaces and building passages (tunnel=building_passage): a
    // building along a plain footway still blocks. Precompute surface bboxes
    // for a cheap reject before the O(n*m) polys_overlap edge-pair test.
    let surface_bboxes: Vec<Option<(V, V)>> = td.surfaces.iter().map(|s| ring_bbox(&s.ring)).collect();
    td.obstacles.retain(|o| match o {
        Obstacle::Poly { ring, osm_layer, .. } => {
            let Some(obstacle_bbox) = ring_bbox(ring) else { return true };
            !td.surfaces.iter().zip(&surface_bboxes).any(|(s, surface_bbox)| {
                if !same_layer(s.osm_layer, *osm_layer) || !(s.vehicle || s.passage) {
                    return false;
                }
                // bbox prefilter before the expensive edge-pair test
                if let Some(surface_bbox) = surface_bbox {
                    if !bboxes_overlap(obstacle_bbox, *surface_bbox) {
                        return false;
                    }
                }
                polys_overlap(ring, &s.ring)
            })
        }
        _ => true,
    });
    // occlusion-transparency index: every shape (polygons, quad strips like
    // markings/kerbs/fences, point features) with its draw-order key, so the
    // explore/iso-drive modes can find shapes on higher layers overlapping the
    // current object and draw them extra transparent. Polygons use their
    // exact ring; quad strips use the bbox of all quads; points use a small
    // box around the center. Only polygons are baseline-eligible (the
    // explore-mode "current object" under the cursor).
    for (si, sh) in tile.shapes.iter().enumerate() {
        let key = (sh.z_off, sh.layer.z());
        match &sh.kind {
            ShapeKind::Poly { outer, holes } => {
                if outer.len() < 3 {
                    continue;
                }
                td.occluders.push(Occluder {
                    ring: outer.iter().map(|p| tr(*p)).collect(),
                    holes: holes.iter().map(|h| h.iter().map(|p| tr(*p)).collect()).collect(),
                    key,
                    layer: sh.layer,
                    shape_idx: si,
                    baseline_eligible: true,
                    src_nodes: sh.src_nodes.clone(),
                    bridge_group: sh.bridge_group,
                    meta: sh.meta.clone(),
                });
            }
            ShapeKind::Quads { quads } => {
                if quads.is_empty() {
                    continue;
                }
                // bbox of all quads (in app-relative coords) as the ring —
                // conservative: won't miss actual overlaps, may occasionally
                // dim a shape whose bbox overlaps but whose quads don't
                let mut mn = V::new(f64::INFINITY, f64::INFINITY);
                let mut mx = V::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
                for q in quads {
                    for p in q {
                        let rp = tr(*p);
                        mn.x = mn.x.min(rp.x);
                        mn.y = mn.y.min(rp.y);
                        mx.x = mx.x.max(rp.x);
                        mx.y = mx.y.max(rp.y);
                    }
                }
                td.occluders.push(Occluder {
                    ring: vec![
                        V::new(mn.x, mn.y),
                        V::new(mx.x, mn.y),
                        V::new(mx.x, mx.y),
                        V::new(mn.x, mx.y),
                        V::new(mn.x, mn.y),
                    ],
                    holes: vec![],
                    key,
                    layer: sh.layer,
                    shape_idx: si,
                    baseline_eligible: false,
                    src_nodes: sh.src_nodes.clone(),
                    bridge_group: sh.bridge_group,
                    meta: ShapeMeta::default(),
                });
            }
            ShapeKind::Point { p, size, .. } => {
                let rp = tr(*p);
                let d = *size;
                td.occluders.push(Occluder {
                    ring: vec![
                        V::new(rp.x - d, rp.y - d),
                        V::new(rp.x + d, rp.y - d),
                        V::new(rp.x + d, rp.y + d),
                        V::new(rp.x - d, rp.y + d),
                        V::new(rp.x - d, rp.y - d),
                    ],
                    holes: vec![],
                    key,
                    layer: sh.layer,
                    shape_idx: si,
                    baseline_eligible: false,
                    src_nodes: sh.src_nodes.clone(),
                    bridge_group: sh.bridge_group,
                    meta: ShapeMeta::default(),
                });
            }
        }
    }
    // src_nodes are only ever looked up by membership ([`shares_src_nodes`],
    // which binary-searches); sort once here so the per-frame checks do not
    // scan hundreds of nodes per candidate
    for s in &mut td.surfaces {
        std::sync::Arc::make_mut(&mut s.src_nodes).sort_unstable();
    }
    for o in &mut td.occluders {
        std::sync::Arc::make_mut(&mut o.src_nodes).sort_unstable();
    }
    td
}

/// Ingest one processed tile into the drive index: build its drive data and
/// insert it (per-tile lists + grid cells).
pub fn ingest_tile(idx: &mut DriveIndex, tile: &ProcessedTile, origin: (f64, f64)) {
    add_tile(idx, tile.key, build_tile_drive(tile, origin));
}

/// OSM layer comparison (layers come back from the f32 z_off encoding).
fn same_layer(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-6
}

/// The drivable surface containing `p` on the car's layer, if any. Lookup
/// priority: traffic islands win over area surfaces (junction decks, which
/// carry ALL linked highway labels), which win over extruded road surfaces —
/// so an island's own surface class applies where it covers a road. Single-cell
/// lookup: an object covering `p` covers `p`'s grid cell.
pub fn surface_at(idx: &DriveIndex, p: V, car_layer: f64) -> Option<&DrivableSurface> {
    let list = idx.surf_cells.get(&cell_of(p))?;
    let mut best: Option<(&DrivableSurface, u8)> = None;
    for &(k, i) in list {
        let Some(td) = idx.tiles.get(&k) else { continue };
        let s = &td.surfaces[i];
        if !same_layer(s.osm_layer, car_layer) {
            continue;
        }
        if !point_in_poly(p, &s.ring, &s.holes) {
            continue;
        }
        // lookup priority, explicit so it cannot tie by accident:
        // traffic island (2) > area deck (1) > extruded road (0)
        let rank = if s.island { 2 } else if s.area { 1 } else { 0 };
        if best.is_none_or(|(_, b_rank)| rank > b_rank) {
            best = Some((s, rank));
        }
    }
    best.map(|(s, _)| s)
}

pub fn on_road(idx: &DriveIndex, p: V, car_layer: f64) -> bool {
    surface_at(idx, p, car_layer).is_some()
}

/// The ground surface class under `p` on `layer` — the topmost ground patch
/// (highest draw-order key; ties go to the later-drawn patch, matching the
/// render order) containing `p` wins. Single-cell lookup. Returns None when
/// no ground polygon covers `p` at this layer ("no ground").
pub fn ground_at(idx: &DriveIndex, p: V, layer: f64) -> Option<GroundSurface> {
    let list = idx.ground_cells.get(&cell_of(p))?;
    let mut best: Option<(GroundSurface, (f32, f32))> = None;
    for &(k, i) in list {
        let Some(td) = idx.tiles.get(&k) else { continue };
        let g = &td.grounds[i];
        if !same_layer(g.osm_layer, layer) || !point_in_poly(p, &g.ring, &g.holes) {
            continue;
        }
        if best.is_none_or(|(_, bk)| g.key >= bk) {
            best = Some((g.surface, g.key));
        }
    }
    best.map(|(s, _)| s)
}

/// Is `p` drivable for a car on `layer`? Highway surfaces and ground polygons
/// of the same layer are drivable; "no ground" (no highway surface and no
/// ground polygon covering `p` at this layer) is a BARRIER — the car can
/// only drive on mapped geometry. Layer changes remain possible only via
/// connected highways (see [`connected_layer_surface`]); moving between
/// highway and non-highway ground is possible whenever both share the car's
/// layer.
pub fn drivable_at(idx: &DriveIndex, p: V, layer: f64) -> bool {
    surface_at(idx, p, layer).is_some() || ground_at(idx, p, layer).is_some()
}

/// Speed factors of the ground under the car: (acceleration factor, top-speed
/// factor). Highway surfaces are baseline (asphalt) — except traffic islands,
/// which carry their own [`GroundSurface`] class (sett by default, or their
/// explicit `surface` tag) and win over the road beneath them. Ground polygons
/// use their [`GroundSurface`] factors (grass/dirt x0.5 acceleration, sand
/// x0.25 acceleration and x0.5 top speed, scrub x0.15 acceleration and x0.4
/// top speed, paving stones x0.8 acceleration and x0.9 top speed, sett x0.5
/// acceleration). The None fallback (baseline) is unreachable in practice — no
/// ground is a barrier, so the car always stands on a surface or ground
/// polygon.
fn surface_factors(idx: &DriveIndex, p: V, layer: f64) -> (f64, f64) {
    if let Some(s) = surface_at(idx, p, layer) {
        return (
            s.surface_class.accel_factor(),
            s.surface_class.vmax_factor(),
        );
    }
    match ground_at(idx, p, layer) {
        Some(g) => (g.accel_factor(), g.vmax_factor()),
        None => (1.0, 1.0),
    }
}

/// Name/ref labels and the junction flag of the road geometry containing `p`
/// (all linked highways on a junction deck) — what the iso drive mode's
/// navigation overlay shows. The flag is true only for a junction area (an
/// area deck carrying an OSM `junction` tag), which the overlay prefixes
/// with "Junction:".
pub fn labels_at(idx: &DriveIndex, p: V, car_layer: f64) -> (Vec<String>, bool) {
    surface_at(idx, p, car_layer)
        .map(|s| (s.labels.clone(), s.junction))
        .unwrap_or_default()
}

/// Format a semantic OSM ID for display: "way/123" for positive IDs,
/// "relation/456" for negative IDs, empty string for 0 (unknown).
pub fn format_osm_id(osm_id: i64) -> String {
    if osm_id > 0 {
        format!("way/{osm_id}")
    } else if osm_id < 0 {
        format!("relation/{}", -osm_id)
    } else {
        String::new()
    }
}

/// Max speed limit (km/h) of the road surface containing `p` on the car's
/// layer, if any. Used by the iso drive mode's navigation overlay.
pub fn maxspeed_at(idx: &DriveIndex, p: V, car_layer: f64) -> Option<f64> {
    surface_at(idx, p, car_layer).and_then(|s| s.maxspeed)
}

/// The topmost baseline-eligible occluder (polygon shape) containing `p` —
/// the highest draw-order key wins, mirroring what is rendered on top. Used
/// as the explore mode's occlusion baseline (the "current object" under the
/// cursor) and for the explore-mode highlight outline. Markings, kerbs and
/// point features are skipped (they are part of their parent object, not
/// standalone objects). Returns the tile key and the occluder.
pub fn topmost_occluder_at(idx: &DriveIndex, p: V) -> Option<(TileKey, &Occluder)> {
    let list = idx.occ_cells.get(&cell_of(p))?;
    let mut best: Option<(TileKey, &Occluder)> = None;
    for &(k, i) in list {
        let Some(td) = idx.tiles.get(&k) else { continue };
        let o = &td.occluders[i];
        if !o.baseline_eligible || !point_in_poly(p, &o.ring, &o.holes) {
            continue;
        }
        if best.is_none_or(|(_, b)| o.key > b.key) {
            best = Some((k, o));
        }
    }
    best
}

/// Like [`topmost_occluder_at`], but restricted to occluders on one specific
/// OSM layer (`z_off`). Used for the explore mode's sticky baseline: while
/// following a road, the baseline stays on the road's layer and does not jump
/// to a bridge above it.
pub fn topmost_occluder_at_layer(
    idx: &DriveIndex,
    p: V,
    z_off: f32,
) -> Option<(TileKey, &Occluder)> {
    let list = idx.occ_cells.get(&cell_of(p))?;
    let mut best: Option<(TileKey, &Occluder)> = None;
    for &(k, i) in list {
        let Some(td) = idx.tiles.get(&k) else { continue };
        let o = &td.occluders[i];
        if !o.baseline_eligible
            || (o.key.0 - z_off).abs() > 1e-3
            || !point_in_poly(p, &o.ring, &o.holes)
        {
            continue;
        }
        if best.is_none_or(|(_, b)| o.key > b.key) {
            best = Some((k, o));
        }
    }
    best
}

/// All occluders whose ring overlaps `ring` and whose OSM layer (z_off) is
/// strictly higher than `min_z_off` — the shapes occluding the baseline
/// object (see [`super::occlude`]). Only the OSM layer is compared, not the
/// render-layer z: a road's own markings/kerbs share its OSM layer and must
/// NOT be dimmed when the road is the baseline — only objects on a genuinely
/// higher layer (a bridge deck and everything on it) occlude it.
///
/// The connection-vs-occlusion distinction uses the source ways' node IDs:
/// when the baseline's source way and the occluder's source way share a node,
/// they are directly reachable via the centerline (the same road at two
/// layers, or a road transitioning onto a bridge) — a connection, NOT an
/// occlusion — and the occluder is skipped regardless of cursor position.
/// Only objects NOT sharing nodes (a bridge passing over a different road)
/// occlude. The geometric overlap test uses [`polys_overlap`] (any vertex
/// strictly inside the other ring). Returns (tile key, occluder index) pairs,
/// deduplicated.
pub fn occluders_overlapping(
    idx: &DriveIndex,
    ring: &[V],
    min_z_off: f32,
    baseline_nodes: &[i64],
) -> Vec<(TileKey, usize)> {
    let Some((mn, mx)) = ring_bbox(ring) else {
        return Vec::new();
    };
    let mut seen: HashSet<(TileKey, usize)> = HashSet::new();
    let mut out = Vec::new();
    for c in cells_over((mn, mx)) {
        let Some(list) = idx.occ_cells.get(&c) else { continue };
        for &(k, i) in list {
            if !seen.insert((k, i)) {
                continue;
            }
            let Some(td) = idx.tiles.get(&k) else { continue };
            let o = &td.occluders[i];
            if o.key.0 <= min_z_off {
                continue;
            }
            // Connected via shared source nodes (same road at two layers, or
            // a road transitioning onto a bridge) — not an occlusion.
            if shares_src_nodes(baseline_nodes, &o.src_nodes) {
                continue;
            }
            // Bridge-group members are checked against the bridge polygon's
            // ring (stored once per tile), not their own geometry: dimming
            // is decided at the group level, so a ballast bed wider than the
            // bridge deck does not dim when the bridge itself does not
            // overlap the baseline.
            let check_ring: &[V] = match o.bridge_group {
                Some(id) => td.bridge_groups.get(&id).map_or(&o.ring, |r| r.as_slice()),
                None => &o.ring,
            };
            // bbox prefilter before the O(n*m) edge-pair test
            let Some((omn, omx)) = ring_bbox(check_ring) else { continue };
            if !bboxes_overlap((mn, mx), (omn, omx)) {
                continue;
            }
            if polys_overlap(ring, check_ring) {
                out.push((k, i));
            }
        }
    }
    out
}

/// All occluders whose ring overlaps `ring` and whose OSM layer (z_off) is
/// strictly lower than `baseline_z_off` — the shapes UNDER the baseline object.
/// Mirror of [`occluders_overlapping`] for the reverse direction: used to
/// cull 3D fence props on a lower layer that the flat baseline deck cannot
/// depth-occlude in iso mode (see [`super::occlude`]). Same connection-vs-
/// occlusion distinction via shared source nodes, same bridge-group ring
/// substitution, same bbox prefilter.
pub fn occluders_below(
    idx: &DriveIndex,
    ring: &[V],
    baseline_z_off: f32,
    baseline_nodes: &[i64],
) -> Vec<(TileKey, usize)> {
    let Some((mn, mx)) = ring_bbox(ring) else {
        return Vec::new();
    };
    let mut seen: HashSet<(TileKey, usize)> = HashSet::new();
    let mut out = Vec::new();
    for c in cells_over((mn, mx)) {
        let Some(list) = idx.occ_cells.get(&c) else { continue };
        for &(k, i) in list {
            if !seen.insert((k, i)) {
                continue;
            }
            let Some(td) = idx.tiles.get(&k) else { continue };
            let o = &td.occluders[i];
            if o.key.0 >= baseline_z_off {
                continue;
            }
            // Connected via shared source nodes — not an occlusion.
            if shares_src_nodes(baseline_nodes, &o.src_nodes) {
                continue;
            }
            let check_ring: &[V] = match o.bridge_group {
                Some(id) => td.bridge_groups.get(&id).map_or(&o.ring, |r| r.as_slice()),
                None => &o.ring,
            };
            let Some((omn, omx)) = ring_bbox(check_ring) else { continue };
            if !bboxes_overlap((mn, mx), (omn, omx)) {
                continue;
            }
            if polys_overlap(ring, check_ring) {
                out.push((k, i));
            }
        }
    }
    out
}

/// All occluders whose ring overlaps `ring` and whose full draw-order key is
/// strictly higher than `min_key` — the shapes drawn ON TOP of the given
/// shape. Used for cascade dimming (see [`super::occlude`]): when a bridge
/// deck is dimmed, everything on top of it (road surface, markings, buildings
/// on the bridge) is dimmed as well, even if it does not directly overlap the
/// baseline below the bridge.
pub fn occluders_above(
    idx: &DriveIndex,
    ring: &[V],
    min_key: (f32, f32),
) -> Vec<(TileKey, usize)> {
    let Some((mn, mx)) = ring_bbox(ring) else {
        return Vec::new();
    };
    let mut seen: HashSet<(TileKey, usize)> = HashSet::new();
    let mut out = Vec::new();
    for c in cells_over((mn, mx)) {
        let Some(list) = idx.occ_cells.get(&c) else { continue };
        for &(k, i) in list {
            if !seen.insert((k, i)) {
                continue;
            }
            let Some(td) = idx.tiles.get(&k) else { continue };
            let o = &td.occluders[i];
            if o.key <= min_key {
                continue;
            }
            let Some((omn, omx)) = ring_bbox(&o.ring) else { continue };
            if !bboxes_overlap((mn, mx), (omn, omx)) {
                continue;
            }
            if polys_overlap(ring, &o.ring) {
                out.push((k, i));
            }
        }
    }
    out
}

/// Does a circle of radius `r` at `p` hit a collision target of the car's layer?
pub fn collides_at(idx: &DriveIndex, p: V, r: f64, car_layer: f64) -> bool {
    // obstacles are filed under every cell their (radius-padded) bbox covers,
    // so a query disc of radius <= CAR_R at p only needs p's own cell
    let Some(list) = idx.obs_cells.get(&cell_of(p)) else {
        return false;
    };
    for &(k, i) in list {
        let Some(td) = idx.tiles.get(&k) else { continue };
        let o = &td.obstacles[i];
        let hit = match o {
            Obstacle::Poly {
                ring,
                holes,
                osm_layer,
            } => {
                same_layer(*osm_layer, car_layer)
                    && (point_in_poly(p, ring, holes)
                        // wrap-aware: rings may or may not repeat the first
                        // vertex at the end (a duplicated closing vertex only
                        // adds a degenerate pair, which cannot understate the
                        // distance); hole edges count too — the car collides
                        // with the inner walls of a courtyard
                        || (0..ring.len()).any(|i| {
                            point_seg_dist(p, ring[i], ring[(i + 1) % ring.len()]) < r
                        })
                        || holes.iter().any(|h| {
                            (0..h.len()).any(|i| {
                                point_seg_dist(p, h[i], h[(i + 1) % h.len()]) < r
                            })
                        }))
            }
            Obstacle::Circle {
                p: cp,
                r: cr,
                osm_layer,
                kind,
            } => {
                // a tree standing ON a vehicle road surface is ignored
                // (mapping error — the renderer skips those on vehicle
                // areas for the same reason); trees on non-vehicle surfaces
                // (footways etc.) and bollards/lamps on the road stay hard
                // targets. Parking areas are exempt: trees in parking lots
                // are legitimate obstacles (landscaped islands, along edges).
                same_layer(*osm_layer, car_layer)
                    && !(*kind == PointKind::Tree
                        && surface_at(idx, *cp, car_layer).is_some_and(|s| {
                            s.vehicle && s.class != crate::osm::HighwayClass::Parking
                        }))
                    && (p - *cp).norm() < r + *cr
            }
            Obstacle::Quad { q, osm_layer } => {
                same_layer(*osm_layer, car_layer)
                    && (point_in_ring(p, q)
                        || [[q[0], q[1]], [q[1], q[2]], [q[2], q[3]], [q[3], q[0]]]
                            .iter()
                            .any(|e| point_seg_dist(p, e[0], e[1]) < r))
            }
        };
        if hit {
            return true;
        }
    }
    false
}

/// Distance from `p` to an open polyline: the distance to the nearest
/// segment — plus that segment's closest point and direction. Unlike
/// [`dist_to_ring`], does NOT wrap around (the polyline is open) and does
/// NOT return 0 when inside (a polyline has no inside).
fn dist_to_polyline(p: V, pts: &[V]) -> (f64, V, V) {
    if pts.len() < 2 {
        return (f64::MAX, p, V::new(1.0, 0.0));
    }
    let mut best = (f64::MAX, p, V::new(1.0, 0.0));
    for w in pts.windows(2) {
        let (w0, w1) = (w[0], w[1]);
        let ab = w1 - w0;
        let l2 = ab.dot(&ab);
        let t = if l2 > 1e-12 {
            ((p - w0).dot(&ab) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let q = w0 + ab * t;
        let d = (p - q).norm();
        if d < best.0 {
            let n = ab.norm();
            best = (d, q, if n > 1e-12 { ab * (1.0 / n) } else { best.2 });
        }
    }
    best
}

/// Distance from `p` to a ring: 0 with `p` itself when inside, else the
/// distance to the nearest edge — plus that edge's closest point and
/// direction (a sensible travel direction when inside).
fn dist_to_ring(p: V, ring: &[V]) -> (f64, V, V) {
    let mut best = (f64::MAX, p, V::new(1.0, 0.0));
    // wrap-aware: rings may or may not repeat the first vertex at the end
    for i in 0..ring.len() {
        let w0 = ring[i];
        let w1 = ring[(i + 1) % ring.len()];
        let ab = w1 - w0;
        let l2 = ab.dot(&ab);
        let t = if l2 > 1e-12 {
            ((p - w0).dot(&ab) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let q = w0 + ab * t;
        let d = (p - q).norm();
        if d < best.0 {
            let n = ab.norm();
            best = (d, q, if n > 1e-12 { ab * (1.0 / n) } else { best.2 });
        }
    }
    if point_in_ring(p, ring) {
        (0.0, p, best.2)
    } else {
        best
    }
}

/// Nearest drivable surface to `p` (searching up to `max_ring` tile rings
/// around p's tile): returns (position on the surface, travel direction, OSM
/// layer, surface).
pub fn nearest_surface(
    idx: &DriveIndex,
    origin: (f64, f64),
    p: V,
    max_ring: i32,
) -> Option<(V, V, f64, &DrivableSurface)> {
    let k0 = TileKey::from_pos(p.x + origin.0, p.y + origin.1);
    let mut best: Option<(f64, V, V, f64, &DrivableSurface)> = None;
    for ring in 0..=max_ring {
        for dx in -ring..=ring {
            for dy in -ring..=ring {
                if ring > 0 && dx.abs() != ring && dy.abs() != ring {
                    continue; // only the ring border (inner rings were covered)
                }
                let key = TileKey {
                    x: k0.x + dx,
                    y: k0.y + dy,
                };
                let Some(td) = idx.tiles.get(&key) else { continue };
                for s in &td.surfaces {
                    let (d, q, dir) = dist_to_ring(p, &s.ring);
                    if best.as_ref().is_none_or(|(bd, ..)| d < *bd) {
                        best = Some((d, q, dir, s.osm_layer, s));
                    }
                }
            }
        }
    }
    best.map(|(_, q, dir, layer, s)| (q, dir, layer, s))
}

/// Find the nearest highway surface within `max_dist` meters of `p`,
/// considering only surfaces with [`HighwayClass::rank`] >= `min_rank`.
/// Among all surfaces within range, the CLOSEST wins; ties are broken by
/// class rank (higher wins). Distance-first matches how street lamps are
/// oriented in practice: a lamp on a residential street points at that
/// street, not at a higher-class road further away.
///
/// The direction is computed toward the surface's **centerline** (the road's
/// middle), not the surface polygon edge — a lamp beside a road points its
/// arm over the carriageway toward the center line. Surfaces without a
/// centerline (e.g. virtual bridge surfaces) fall back to the ring edge.
///
/// Returns the nearest point on the centerline (or ring), the direction from
/// `p` to that point, the OSM layer, and the surface itself — same tuple
/// shape as [`nearest_surface`]. Used by the iso mode's street lamp spawner
/// to orient lamps without an explicit `direction` tag toward the most
/// important nearby road (see [`super::prop`]). `min_rank` lets the caller
/// restrict the search to real roads (e.g. residential and up), excluding
/// footways/cycleways that a lamp merely stands beside.
///
/// TODO (matching scheme): pure distance-first is a stopgap. A weighted
/// score (e.g. `distance / class_rank` or `distance - rank * weight`) would
/// let a closer lower-class road beat a farther higher-class one while still
/// preferring real roads over footways. Blocked in practice by the
/// area-centerline bug documented at [`crate::process::link::assign_surfaces`]
/// — until area centerlines pass near the lamps, no scoring scheme can find
/// the right street within a reasonable radius.
pub fn nearest_high_class_surface(
    idx: &DriveIndex,
    origin: (f64, f64),
    p: V,
    max_dist: f64,
    min_rank: u8,
) -> Option<(V, V, f64, &DrivableSurface)> {
    let k0 = TileKey::from_pos(p.x + origin.0, p.y + origin.1);
    // Search enough tile rings to cover max_dist. A point at distance
    // max_dist from p can be at most ceil(max_dist / TILE_SIZE) tiles away
    // from p's tile — no safety +1 needed: ring N tiles are at least
    // (N-1)*TILE_SIZE meters away, already beyond max_dist when
    // N > ceil(max_dist / TILE_SIZE). For max_dist=5m and TILE_SIZE=1000m
    // this gives max_ring=1 (3x3 tile grid), not 2 (5x5).
    let max_ring = (max_dist / crate::tile::TILE_SIZE).ceil() as i32;
    let mut best: Option<(u8, f64, V, V, f64, &DrivableSurface)> = None;
    for ring in 0..=max_ring {
        for dx in -ring..=ring {
            for dy in -ring..=ring {
                if ring > 0 && dx.abs() != ring && dy.abs() != ring {
                    continue;
                }
                let key = TileKey {
                    x: k0.x + dx,
                    y: k0.y + dy,
                };
                let Some(td) = idx.tiles.get(&key) else { continue };
                for s in &td.surfaces {
                    let rank = s.class.rank();
                    if rank < min_rank {
                        continue;
                    }
                    // prefer the centerline for direction; fall back to the
                    // ring edge when no centerline is available
                    let (d, q, dir) = if !s.centerline.is_empty() {
                        dist_to_polyline(p, &s.centerline)
                    } else {
                        dist_to_ring(p, &s.ring)
                    };
                    if d > max_dist {
                        continue;
                    }
                    // distance-first: the closest surface wins; class rank
                    // only breaks (near-)ties
                    let better = match &best {
                        None => true,
                        Some((brank, bd, ..)) => {
                            d < *bd - 1e-9 || ((d - *bd).abs() <= 1e-9 && rank > *brank)
                        }
                    };
                    if better {
                        best = Some((rank, d, q, dir, s.osm_layer, s));
                    }
                }
            }
        }
    }
    best.map(|(_, _, q, dir, layer, s)| (q, dir, layer, s))
}

// ---------------------------------------------------------------- car

/// The car: free position, heading and speed, on one OSM layer.
#[derive(Clone, Default)]
pub struct Car {
    pub pos: V,
    /// World angle of the car front (rad).
    pub heading: f64,
    /// m/s (negative = reverse).
    pub speed: f64,
    /// OSM layer the car is driving on (decided at placement).
    pub layer: f64,
    /// Smoothed steering input state in [-1, 1]. Ramps toward the key target
    /// (see [`STEER_RAMP`]) and auto-centers when no key is pressed (see
    /// [`STEER_RETURN`]), giving analog-like control from digital keys.
    pub steer_state: f64,
}

/// Wrap `a - b` into [-pi, pi].
pub fn angle_diff(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(std::f64::consts::TAU);
    if d > std::f64::consts::PI {
        d - std::f64::consts::TAU
    } else {
        d
    }
}

/// Brake-light state: on while the foot brake decelerates the car (down
/// arrow at positive speed) or the handbrake is pulled; off again once the
/// car is reversing (the down arrow then accelerates backwards, it is not
/// braking).
fn brake_lights_on(throttle: f64, handbrake: bool, speed: f64) -> bool {
    handbrake || (throttle < 0.0 && speed > 0.0)
}

/// Place a car on the nearest highway surface to `p` (heading along the
/// surface edge). When the nearest point sits inside a collision target (e.g.
/// a lamp standing on the road), the car is nudged to a nearby free spot on
/// the same surface.
pub fn place_car(idx: &DriveIndex, origin: (f64, f64), p: V) -> Option<Car> {
    let (pos, dir, layer, _s) = nearest_surface(idx, origin, p, 2)?;
    let pos = if collides_at(idx, pos, CAR_R, layer) {
        let mut found = pos;
        'outer: for r in [1.0, 2.0, 3.0, 5.0, 8.0] {
            for k in 0..24 {
                let a = k as f64 / 24.0 * std::f64::consts::TAU;
                let q = pos + V::new(a.cos(), a.sin()) * r;
                if on_road(idx, q, layer) && !collides_at(idx, q, CAR_R, layer) {
                    found = q;
                    break 'outer;
                }
            }
        }
        found
    } else {
        pos
    };
    Some(Car {
        pos,
        heading: dir.y.atan2(dir.x),
        speed: 0.0,
        layer,
        steer_state: 0.0,
    })
}

/// Do two source-node lists share at least one node? Used by the
/// connected-layer transition logic shared by explore and iso drive mode:
/// surfaces/occluders whose source ways share a node are directly reachable
/// via the centerline (a road transitioning onto a bridge), not passing
/// under each other. Both lists must be sorted (they are, everywhere: the
/// drive index sorts `src_nodes` when a tile is built, and every caller's
/// list derives from an index entry) — membership is binary-searched, and
/// the lists can hold hundreds of road nodes per candidate per frame.
pub fn shares_src_nodes(a: &[i64], b: &[i64]) -> bool {
    if a.is_empty() || b.is_empty() {
        return false;
    }
    let (needle, haystack) = if a.len() <= b.len() { (a, b) } else { (b, a) };
    needle.iter().any(|n| haystack.binary_search(n).is_ok())
}

/// Find a surface at `p` on a layer different from `from_layer` whose source
/// way shares nodes with the car's current surface — i.e. the two surfaces
/// are directly connected via the centerline (a road transitioning onto a
/// bridge at a shared node). This is the ONLY way the car changes OSM layer:
/// surfaces not connected in the OSM data model can never be transitioned
/// between. Used by [`try_accept`], which prefers the connected transition
/// over a same-layer surface at the target — a path from layer to layer must
/// work in both directions (onto a bridge deck, off a bridge end, into a
/// tunnel). Returns (layer, surface) of the connected surface.
fn connected_layer_surface(
    idx: &DriveIndex,
    p: V,
    from_pos: V,
    from_layer: f64,
) -> Option<(f64, &DrivableSurface)> {
    // the car's current surface (for src_nodes comparison)
    let current = surface_at(idx, from_pos, from_layer)?;
    if current.src_nodes.is_empty() {
        return None;
    }
    let c = cell_of(p);
    for dx in -1..=1 {
        for dy in -1..=1 {
            let Some(list) = idx.surf_cells.get(&(c.0 + dx, c.1 + dy)) else {
                continue;
            };
            for &(k, i) in list {
                let Some(td) = idx.tiles.get(&k) else { continue };
                let s = &td.surfaces[i];
                if same_layer(s.osm_layer, from_layer)
                    || !point_in_poly(p, &s.ring, &s.holes)
                    || s.src_nodes.is_empty()
                {
                    continue;
                }
                if shares_src_nodes(&current.src_nodes, &s.src_nodes) {
                    return Some((s.osm_layer, s));
                }
            }
        }
    }
    None
}

/// Explore-mode counterpart of [`connected_layer_surface`]: find a
/// baseline-eligible occluder at `p` on a layer different from `from_z_off`
/// whose source way shares nodes with the given baseline occluder. Used by
/// `compute_baseline` so moving the cursor onto a connected bridge deck
/// transitions the baseline to the bridge — same as driving onto it — and
/// onto a connected negative-layer road (a tunnel) transitions it down.
/// Returns (tile key, occluder) of the connected higher/lower-layer object.
pub fn connected_layer_occluder<'a>(
    idx: &'a DriveIndex,
    p: V,
    from_z_off: f32,
    from_nodes: &[i64],
) -> Option<(TileKey, &'a Occluder)> {
    if from_nodes.is_empty() {
        return None;
    }
    let list = idx.occ_cells.get(&cell_of(p))?;
    let mut best: Option<(TileKey, &Occluder)> = None;
    for &(k, i) in list {
        let Some(td) = idx.tiles.get(&k) else { continue };
        let o = &td.occluders[i];
        if !o.baseline_eligible
            || (o.key.0 - from_z_off).abs() < 1e-3
            || !point_in_poly(p, &o.ring, &o.holes)
        {
            continue;
        }
        if !shares_src_nodes(from_nodes, &o.src_nodes) {
            continue;
        }
        // prefer the highest key among connected candidates
        if best.is_none_or(|(_, b)| o.key > b.key) {
            best = Some((k, o));
        }
    }
    best
}

/// Try to move the car to `p`: accepted when `p` is drivable on the car's
/// layer (highway surface, ground polygon, or no ground at layer 0) or on a
/// connected different-layer highway surface (shared source nodes — the ONLY
/// way to change OSM layer, e.g. onto a bridge deck, off a bridge end, or
/// into a tunnel) — and collision-free on that layer. Commits `pos` (and
/// `layer` on a transition). Moving between highway and non-highway ground
/// is possible whenever both share the car's layer; a car on non-highway
/// ground has no highway surface under it, so it cannot change layer.
///
/// Layer transitions ONLY happen via [`connected_layer_surface`] (shared
/// source nodes): surfaces that are not connected in the OSM data model can
/// never be transitioned between, so the car cannot fall off a bridge deck
/// onto an unrelated surface passing below. Connected transitions take
/// priority over same-layer surfaces — a path from layer to layer must work
/// in both directions.
fn try_accept(idx: &DriveIndex, car: &mut Car, p: V) -> bool {
    let layer = if let Some((l, _s)) = connected_layer_surface(idx, p, car.pos, car.layer) {
        l
    } else {
        car.layer
    };
    if !drivable_at(idx, p, layer) {
        return false;
    }
    if collides_at(idx, p, CAR_R, layer) {
        return false;
    }
    car.pos = p;
    car.layer = layer;
    true
}

/// Advance the car by `dt` seconds. `throttle` in [-1, 1] (up/down),
/// `steer` in [-1, 1] (left = +1 = counterclockwise on screen), `handbrake`
/// (space bar) applies strong deceleration to a full stop without reversing,
/// overriding the throttle. The step is only accepted when the target stays
/// on a drivable surface (possibly changing OSM layer across a shared edge)
/// and collision-free; otherwise the car slides along the free axis, or stops
/// when fully blocked.
///
/// Steering rotates the car around its FRONT WHEELS ([`PIVOT_OFF`] ahead of
/// the center, where the car mesh's front axle sits): the heading update
/// moves the center on an arc around the front axle (at a standstill the
/// axle stays fixed in world space and the center orbits it), so the rear
/// swings wide in turns like a real car steering at the front wheels.
///
/// Steering uses a smoothed input state ([`Car::steer_state`]): the raw key
/// input ramps toward the target ([`STEER_RAMP`]) and auto-centers when
/// released ([`STEER_RETURN`]), simulating analog input from digital keys.
/// The turn rate is speed-sensitive — reduced at high speed for stability,
/// full at low speed for maneuverability.
pub fn step_car(
    idx: &DriveIndex,
    car: &mut Car,
    throttle: f64,
    steer: f64,
    handbrake: bool,
    dt: f64,
) {
    if dt <= 0.0 {
        return;
    }
    // speed penalty of the ground under the car (GroundSurface factors:
    // grass/dirt x0.5, sand x0.25, scrub x0.15 acceleration and x0.4 top
    // speed, paving stones x0.8/x0.9, sett x0.5 acceleration); highway surfaces
    // and no ground are baseline (asphalt)
    let (accel_f, vmax_f) = surface_factors(idx, car.pos, car.layer);
    let vmax = VMAX * vmax_f;
    // handbrake overrides throttle: strong deceleration to a full stop,
    // never reversing
    if handbrake {
        let d = HANDBRAKE * dt;
        car.speed = if car.speed > 0.0 {
            (car.speed - d).max(0.0)
        } else {
            (car.speed + d).min(0.0)
        };
    } else if throttle > 0.0 {
        car.speed += ACCEL * throttle * dt * accel_f;
    } else if throttle < 0.0 {
        car.speed = (car.speed + BRAKE * throttle * dt).max(VREV);
    } else {
        let d = COAST * dt;
        car.speed = if car.speed > 0.0 {
            (car.speed - d).max(0.0)
        } else {
            (car.speed + d).min(0.0)
        };
    }
    // top-speed cap of the current surface: above it (e.g. entered scrub at
    // full speed) decay toward the cap instead of clamping instantly
    if car.speed > vmax {
        car.speed = (car.speed - SURFACE_DECEL * dt).max(vmax);
    }

    // --- steering input smoothing ---
    // Ramp the steering state toward the key target; auto-center when no key
    // is pressed. This turns digital on/off keys into analog-like input:
    // short taps give small corrections, holds ramp to full lock, and the
    // car straightens out naturally when the key is released.
    if steer != 0.0 {
        let rate = STEER_RAMP * dt;
        let diff = steer - car.steer_state;
        if diff.abs() <= rate {
            car.steer_state = steer;
        } else {
            car.steer_state += rate * diff.signum();
        }
    } else {
        let rate = STEER_RETURN * dt;
        if car.steer_state.abs() <= rate {
            car.steer_state = 0.0;
        } else {
            car.steer_state -= rate * car.steer_state.signum();
        }
    }

    // --- heading update ---
    // Speed-sensitive steering: full turn rate at low speed, reduced at high
    // speed (up to 60% reduction at VMAX) so the car is stable on fast roads
    // but still maneuverable in tight spots. A small minimum factor keeps
    // steering possible when nearly stationary (a blocked car can turn away).
    // Steering flips in reverse (sgn = -1).
    let speed_ratio = (car.speed.abs() / VMAX).clamp(0.0, 1.0);
    let speed_factor = (1.0 - speed_ratio * 0.6).clamp(0.4, 1.0);
    let motion_factor = (car.speed.abs() / 3.0).clamp(0.15, 1.0);
    let sgn = if car.speed < 0.0 { -1.0 } else { 1.0 };
    let dtheta = car.steer_state * STEER_RATE * dt * speed_factor * motion_factor * sgn;

    // The rotation center sits at the front wheels (PIVOT_OFF ahead of the
    // center): turning moves the center on an arc around the front axle
    // instead of spinning in place. The heading itself updates
    // unconditionally (a blocked car can still turn away); the induced
    // position change is validated like a movement step below.
    let old_pos = car.pos;
    let old_heading = car.heading;
    car.heading += dtheta;
    let rot_pos = if dtheta.abs() > 1e-12 {
        let pivot = old_pos + V::new(old_heading.cos(), old_heading.sin()) * PIVOT_OFF;
        let rel = old_pos - pivot;
        let (s, c) = (dtheta.sin(), dtheta.cos());
        pivot + V::new(rel.x * c - rel.y * s, rel.x * s + rel.y * c)
    } else {
        old_pos
    };

    // move, clamped to the drivable surfaces and collision-free: take the
    // full step (rotation + drive), else the rotation alone, else slide
    // along one axis, else stop (bump). The slides run only when the full
    // step AND the rotation-only step were both rejected, so the car still
    // stands at old_pos — they base on old_pos (basing them on the rejected
    // rot_pos would keep a displacement that was just deemed invalid).
    let step = V::new(car.heading.cos(), car.heading.sin()) * car.speed * dt;
    let new = rot_pos + step;
    let accepted = try_accept(idx, car, new)
        || (dtheta.abs() > 1e-12 && try_accept(idx, car, rot_pos))
        || (step.x != 0.0 && try_accept(idx, car, V::new(old_pos.x + step.x, old_pos.y)))
        || (step.y != 0.0 && try_accept(idx, car, V::new(old_pos.x, old_pos.y + step.y)));
    if accepted {
        // driving over a kerb brakes the car a bit and deflects it toward
        // the kerb direction, depending on speed
        kerb_crossing_effect(idx, car, old_pos);
    } else {
        car.speed *= 0.2; // fully blocked: bump
    }
}

/// 2D cross product (z component) of two vectors.
fn cross2(a: V, b: V) -> f64 {
    a.x * b.y - a.y * b.x
}

/// Do the segments a0-a1 and b0-b1 cross properly (strict orientation test;
/// touching/collinear does not count)?
fn segments_cross(a0: V, a1: V, b0: V, b1: V) -> bool {
    let d1 = cross2(b1 - b0, a0 - b0);
    let d2 = cross2(b1 - b0, a1 - b0);
    let d3 = cross2(a1 - a0, b0 - a0);
    let d4 = cross2(a1 - a0, b1 - a0);
    ((d1 > 0.0) != (d2 > 0.0)) && ((d3 > 0.0) != (d4 > 0.0))
}

/// Kerb-crossing effect after an accepted move from `from` to `car.pos`:
/// when the movement segment crosses a kerb line of the car's layer, the car
/// brakes and its heading is nudged toward the kerb's direction. BOTH scale
/// with how orthogonal the hit is (|sin| of the crossing angle): a
/// perpendicular crossing brakes fully (speed x KERB_SLOW) and deflects up to
/// KERB_STEER_MAX at VMAX; a shallow crossing brakes and deflects less;
/// driving along a kerb (no side change) triggers nothing.
fn kerb_crossing_effect(idx: &DriveIndex, car: &mut Car, from: V) {
    let to = car.pos;
    let d = to - from;
    let d_len = d.norm();
    if d_len < 1e-9 {
        return;
    }
    // query the cells over the movement segment bbox (padded by the car
    // radius); kerb segments are filed with a generous padding
    let mn = V::new(from.x.min(to.x), from.y.min(to.y)) - V::new(CAR_R, CAR_R);
    let mx = V::new(from.x.max(to.x), from.y.max(to.y)) + V::new(CAR_R, CAR_R);
    let mut tangent: Option<V> = None;
    'cells: for c in cells_over((mn, mx)) {
        let Some(list) = idx.kerb_cells.get(&c) else { continue };
        for &(k, i) in list {
            let Some(td) = idx.tiles.get(&k) else { continue };
            let s = &td.kerbs[i];
            if !same_layer(s.osm_layer, car.layer) {
                continue;
            }
            if segments_cross(from, to, s.a, s.b) {
                tangent = Some(s.b - s.a);
                break 'cells;
            }
        }
    }
    let Some(t) = tangent else { return };
    let t_len = t.norm();
    if t_len < 1e-9 {
        return;
    }
    let mut tang = t * (1.0 / t_len);
    let heading_dir = V::new(car.heading.cos(), car.heading.sin());
    if tang.dot(&heading_dir) < 0.0 {
        tang = -tang; // orient the tangent toward the current heading
    }
    let move_dir = d * (1.0 / d_len);
    let perp = cross2(move_dir, tang).abs(); // |sin| of the crossing angle
    // brake — the more orthogonal the hit, the more it brakes
    car.speed *= 1.0 - (1.0 - KERB_SLOW) * perp;
    // steer a bit toward the kerb direction, depending on speed and angle
    let speed_ratio = (car.speed.abs() / VMAX).clamp(0.0, 1.0);
    let max_nudge = KERB_STEER_MAX * speed_ratio * perp;
    if max_nudge <= 0.0 {
        return;
    }
    let tang_angle = tang.y.atan2(tang.x);
    let diff = angle_diff(tang_angle, car.heading);
    car.heading += diff.clamp(-max_nudge, max_nudge);
}

// ---------------------------------------------------------------- UI rects

/// The mode buttons are smaller than the compass: their side is this fraction
/// of the compass side. The icon content keeps its nominal size (authored for
/// COMPASS_NOMINAL-sized buttons, scaled with the compass), so the group hugs
/// the icons tighter instead of scaling them down.
const BUTTON_REL: f64 = 0.75;
/// Nominal gap between the mode buttons and padding at the strip's ends (in
/// content units, where COMPASS_NOMINAL is one full-size button).
const BUTTON_GAP: f64 = 3.0;
const BUTTON_PAD: f64 = 3.0;
/// Nominal side of one mode button (content units). The buttons fill the
/// strip height, so this is also the strip's nominal height.
const BUTTON_NOMINAL: f64 = COMPASS_NOMINAL as f64 * BUTTON_REL;
/// Nominal width of the strip's rounded background and its corner radius.
const STRIP_NOMINAL_W: f64 = 2.0 * BUTTON_PAD + 3.0 * BUTTON_NOMINAL + 2.0 * BUTTON_GAP;
const STRIP_CORNER_R: f64 = 10.0;

/// Physical layout of the mode-button strip: (strip rect, button side, gap,
/// pad, content scale). The content scale maps nominal content units to
/// physical px and stays tied to the compass, so the icons keep their size
/// while the buttons shrink around them. `scale` is the window's
/// scale_factor for HiDPI — logical-px constants are multiplied by it.
fn mode_layout(win: UVec2, scale: f64) -> (PxRect, u32, u32, u32, f64) {
    let margin = (MARGIN as f64 * scale).round() as u32;
    let (_, c) = ui_rects(win, scale);
    let s = c.2 as f64 / COMPASS_NOMINAL as f64;
    let side = ((c.2 as f64 * BUTTON_REL).round() as u32).max((16.0 * scale) as u32);
    let gap = (BUTTON_GAP * s).round() as u32;
    let pad = (BUTTON_PAD * s).round() as u32;
    let w = pad + 3 * side + 2 * gap + pad;
    // directly left of the compass, vertically centered on it
    let x = c.0.saturating_sub(margin + w);
    let y = c.1 + c.3.saturating_sub(side) / 2;
    ((x, y, w, side), side, gap, pad, s)
}

/// The mode-button strip rect (physical px): a row of three buttons smaller
/// than the compass, directly left of it (upper-right corner), visually
/// grouped on one shared rounded background.
pub(crate) fn mode_strip_rect(win: UVec2, scale: f64) -> PxRect {
    mode_layout(win, scale).0
}

/// The three mode-button rects (physical px) within the strip, in mode order:
/// cursor (browse), map (explore), car (iso drive).
pub(crate) fn mode_button_rects(win: UVec2, scale: f64) -> [PxRect; 3] {
    let (strip, side, gap, pad, _) = mode_layout(win, scale);
    let x0 = strip.0 + pad;
    [
        (x0, strip.1, side, side),
        (x0 + side + gap, strip.1, side, side),
        (x0 + 2 * (side + gap), strip.1, side, side),
    ]
}

/// Navigation overlay rect: directly left of the overview map, same height.
/// `scale` is the window's scale_factor for HiDPI.
pub(crate) fn nav_rect(map_rect: PxRect, scale: f64) -> PxRect {
    let margin = (MARGIN as f64 * scale).round() as u32;
    let max_w = (250.0 * scale).round() as u32;
    let min_w = (120.0 * scale).round() as u32;
    let pw = max_w.min(map_rect.0.saturating_sub(margin)).max(min_w);
    (
        map_rect.0.saturating_sub(margin + pw),
        map_rect.1,
        pw,
        map_rect.3,
    )
}

/// Controls-hint panel rect (physical px): the lower-left corner of the
/// window, with the same `MARGIN` as the other corner elements. Shown in
/// iso drive mode only. `scale` is the window's scale_factor for HiDPI.
pub(crate) fn hint_rect(win: UVec2, scale: f64) -> PxRect {
    let margin = (MARGIN as f64 * scale).round() as u32;
    let w = (HINT_W * scale).round() as u32;
    let h = (HINT_H * scale).round() as u32;
    (
        margin,
        win.y.saturating_sub(margin + h),
        w.min(win.x.saturating_sub(2 * margin)),
        h.min(win.y.saturating_sub(2 * margin)),
    )
}

/// FPS counter panel rect (physical px): directly below the compass in the
/// top-right corner, right-aligned with it, with the same `MARGIN` gap.
/// Shown in iso drive mode only (F key toggles). `scale` is the window's
/// scale_factor for HiDPI.
pub(crate) fn fps_rect(win: UVec2, scale: f64) -> PxRect {
    let margin = (MARGIN as f64 * scale).round() as u32;
    let (_, compass) = ui_rects(win, scale);
    let w = (FPS_W * scale).round() as u32;
    let h = (FPS_H * scale).round() as u32;
    let x = (compass.0 + compass.2).saturating_sub(w);
    let y = compass.1.saturating_add(compass.3).saturating_add(margin);
    (
        x,
        y,
        w.min(win.x.saturating_sub(x)),
        h.min(win.y.saturating_sub(y)),
    )
}

/// Simple word wrap for the overlay text: at most `max_chars` characters
/// (Unicode scalar values, not bytes — road names are UTF-8) per line and
/// `max_lines` lines, then an ellipsis.
pub(crate) fn wrap_text(s: &str, max_chars: usize, max_lines: usize) -> String {
    if max_chars < 4 || max_lines == 0 {
        return s.to_string();
    }
    let mut lines: Vec<String> = vec![String::new()];
    let mut overflow = false;
    for word in s.split(' ') {
        let Some(line) = lines.last_mut() else {
            crate::diag::error("wrap_text: line list ran empty; stopping the wrap");
            break;
        };
        if line.is_empty() {
            line.push_str(word);
        } else if line.chars().count() + 1 + word.chars().count() <= max_chars {
            line.push(' ');
            line.push_str(word);
        } else if lines.len() < max_lines {
            lines.push(word.to_string());
        } else {
            overflow = true;
        }
    }
    let mut out = lines.join("\n");
    if overflow {
        out.push_str(if out.contains('\n') { "\n…" } else { "…" });
    }
    out
}

/// The navigation overlay's text — the ONE implementation both interaction
/// modes use, so explore and iso drive show the street identically: the name/ref
/// labels joined into one line — with "  ·  " as separator normally, with
/// "/" in a junction — prefixed with "Junction: " when the looked-up object
/// is a junction area (OSM `junction` tag), then any extra lines appended
/// verbatim (explore mode passes a margin line, its type tag and the OSM ID;
/// iso drive passes none), wrapped to the panel width of `max_chars`
/// characters and at most 5 lines.
fn overlay_text(
    labels: &[String],
    junction: bool,
    extra_lines: &[String],
    max_chars: usize,
) -> String {
    let mut parts: Vec<String> = Vec::new();
    let line = if junction {
        let names = labels.join("/");
        if names.is_empty() {
            "Junction:".to_string()
        } else {
            format!("Junction: {names}")
        }
    } else {
        labels.join("  ·  ")
    };
    if !line.is_empty() {
        parts.push(line);
    }
    parts.extend(extra_lines.iter().cloned());
    wrap_text(&parts.join("\n"), max_chars, 5)
}

// ---------------------------------------------------------------- bevy UI

/// Render layer of the mode-button strip camera and content. Its own layer,
/// not the compass's layer 2: both corner viewports are pixel-space cameras
/// centered on (0,0), so sharing a layer would make each camera also draw
/// the other's content — the strip would show the (rotating) compass needle
/// under the icons, and the compass the icons.
const BUTTON_LAYER: usize = 4;

/// Render layer of the controls-hint camera and its text (lower-left
/// corner, iso drive mode only). Own layer for the same reason as
/// BUTTON_LAYER: pixel-space cameras centered on (0,0) would otherwise draw
/// each other's content.
const HINT_LAYER: usize = 5;

/// Render layer of the FPS counter camera and its text (below the compass,
/// iso drive mode only). Layers 1-8 are taken (overview 1, compass 2, nav
/// 3, button strip 4, hint 5, night lights 6, night dark 7, spinner 8).
const FPS_LAYER: usize = 9;

/// Font for the navigation overlay texts, from the `dejavu` crate so the
/// bytes work on native and WASM alike with no vendored file. Bevy's built-in
/// default font (FiraMono-subset) has ASCII-only glyphs, so any non-ASCII road
/// name (ß, ü, Cyrillic, …) — and even the `·` separator / `…` ellipsis the
/// overlay itself uses — would render as missing-glyph boxes. DejaVu Sans
/// Mono covers Latin (incl. extended), Greek, Cyrillic, Armenian, Georgian,
/// Hebrew and common punctuation, and stays monospace so the px-per-char
/// width estimate in `drive_frame` remains valid.
fn nav_font_bytes() -> &'static [u8] {
    dejavu::sans_mono::regular()
}

#[derive(Component)]
pub(crate) struct ButtonCam;
#[derive(Component)]
pub(crate) struct NavCam;
#[derive(Component)]
pub(crate) struct HintCam;
#[derive(Component)]
pub(crate) struct FpsCam;
#[derive(Component)]
struct StripRoot;
#[derive(Component)]
struct ButtonRing;
/// Marker for the explore-mode highlight outline entity (see
/// [`super::occlude`]).
#[derive(Component)]
pub(crate) struct HighlightRoot;
#[derive(Component)]
pub(crate) struct NavText;
#[derive(Component)]
struct SpeedText;
#[derive(Component)]
struct UnitText;
#[derive(Component)]
struct RoadText;
#[derive(Component)]
struct HintText;
#[derive(Component)]
struct FpsText;
/// Root of the speed-limit traffic sign (disk + ring + number text children).
#[derive(Component)]
struct SignRoot;

/// Mode state: the active mode, the car and the UI entity handles. The
/// spatial index over the emitted tiles is the separate [`DriveIndex`]
/// resource (fed by [`super::tiles::handle_tile_msgs`]).
#[derive(Resource, Default)]
pub struct ModeUi {
    pub mode: Mode,
    pub car: Car,
    /// True once the car has been placed on a road surface (set_mode or the
    /// drive_frame placement); false initially and after a dataset reload.
    /// Needed because an unplaced car at the origin could coincidentally
    /// stand on drivable ground, so the position alone cannot tell an
    /// unplaced car from a driving one.
    car_placed: bool,
    strip_root: Option<Entity>,
    strip_bg: Option<Entity>,
    /// Icon roots of the three mode buttons (cursor, map, car).
    icon_roots: [Option<Entity>; 3],
    btn_ring: Option<Entity>,
    /// The 3D RC car (iso drive mode, see [`super::prop`]).
    car3d_root: Option<Entity>,
    /// Brake-light material of the 3D car (child entity of car3d_root);
    /// drive_frame switches its tint between BRAKE_LIGHT_OFF and
    /// BRAKE_LIGHT_ON.
    brake_mat: Option<Handle<super::prop::PropMaterial>>,
    /// Tail-light cone material of the 3D car (child entity of car3d_root,
    /// night mode only, see [`super::night`]); drive_frame switches its tint
    /// between dim red (rolling) and bright red (braking) on the same state.
    tail_mat: Option<Handle<super::night::LightMaterial>>,
    /// Current brake-light state, so the tint is written only on change.
    braking: bool,
    speed_txt: Option<Entity>,
    unit_txt: Option<Entity>,
    road_txt: Option<Entity>,
    /// Controls-hint text (lower-left corner panel, iso drive mode only).
    hint_txt: Option<Entity>,
    /// FPS counter text (panel below the compass, iso drive mode only).
    fps_txt: Option<Entity>,
    /// FPS counter on/off (F key toggles). Off by default.
    fps_on: bool,
    /// FPS measurement window: frames and seconds accumulated since the
    /// last text update.
    fps_frames: u32,
    fps_elapsed: f64,
    last_fps: String,
    /// Speed-limit traffic sign root (positioned at the nav panel's top-right
    /// corner by update_maxspeed_sign).
    sign_root: Option<Entity>,
    /// Number text inside the sign (child of sign_root, centered).
    sign_txt: Option<Entity>,
    last_speed: String,
    last_road: String,
    last_sign: String,
}

pub struct DrivePlugin;

impl Plugin for DrivePlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<ModeUi>();
        app.init_resource::<DriveIndex>();
        app.init_resource::<super::state::ShapeEntities>();
        app.init_resource::<super::occlude::OcclusionState>();
        app.add_systems(Startup, setup_drive);
        app.add_systems(
            Update,
            drive_frame
                .after(super::input::controls)
                .before(super::camera::apply_camera),
        );
        // before update_lod: the LOD system reads the tunnel-reveal state
        // (OcclusionState::revealed_z_off) written here, so tunnel shapes
        // show/hide in the same frame the baseline enters/leaves a tunnel
        app.add_systems(
            Update,
            super::occlude::update_occlusion
                .after(drive_frame)
                .before(super::lod::update_lod),
        );
    }
}

/// Switch the interaction mode (radio-button semantics: choosing the active
/// mode again is a no-op). Entering iso drive mode places the car on the
/// nearest highway surface to the screen center and the camera starts
/// following it; when no road is found (or no data is loaded) the mode stays
/// unchanged.
pub fn set_mode(
    ui: &mut ModeUi,
    index: &mut DriveIndex,
    state: &MapState,
    cam: &mut Cam,
    dirty: &mut Dirty,
    mode: Mode,
) {
    if ui.mode == mode {
        return;
    }
    if mode.is_driving() && !ui.mode.is_driving() {
        // Place the car when ENTERING the driving mode from a non-driving one.
        if state.data.is_none() {
            return;
        }
        sync_gen(index, state);
        let Some(car) = place_car(index, state.origin, V::new(cam.center.x, cam.center.y)) else {
            return;
        };
        cam.center = DVec2::new(car.pos.x, car.pos.y);
        cam.rot = car.heading - std::f64::consts::FRAC_PI_2;
        ui.car = car;
        ui.car_placed = true;
    }
    // entering iso mode: set zoom to 20.5 for the tilted 3D view
    if mode == Mode::Iso {
        cam.ppm = 1.0 / crate::mercator::ground_meters_per_pixel(20.5);
    }
    // leaving iso mode: back to the top-down camera (the iso z re-encoding
    // is reverted by iso::iso_update)
    if mode != Mode::Iso {
        cam.pitch = 0.0;
    }
    ui.mode = mode;
    dirty.set();
}

impl ModeUi {
    /// Place the car at `pos` (app-origin-relative meters) with an explicit
    /// heading (radians) — the screenshot mode's config-driven placement
    /// (see [`super::shot`]). The camera follows the car from here on.
    /// Returns false when no drivable surface is near `pos` (the car stays
    /// unplaced). Native only (the config-driven screenshot state machine
    /// is native-only; the S hotkey itself works on WASM too).
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) fn place_car_at(
        &mut self,
        index: &mut DriveIndex,
        state: &MapState,
        pos: V,
        heading: f64,
    ) -> bool {
        if state.data.is_none() {
            return false;
        }
        sync_gen(index, state);
        let Some(mut car) = place_car(index, state.origin, pos) else {
            return false;
        };
        car.heading = heading;
        self.car = car;
        self.car_placed = true;
        true
    }
}

fn spawn_nav_text(
    commands: &mut Commands,
    font: &Handle<Font>,
    s: &str,
    size: f32,
    color: Color,
    layer: usize,
    marker: impl Bundle,
) -> Entity {
    commands
        .spawn((
            Text2d::new(s.to_string()),
            TextFont {
                font: font.clone(),
                font_size: size,
                ..default()
            },
            TextColor(color),
            Anchor::TOP_LEFT,
            Transform::default(),
            RenderLayers::layer(layer),
            Visibility::default(),
            NavText,
            marker,
        ))
        .id()
}

/// Red ring of the speed-limit traffic sign: a ribbon along a circle of
/// radius `SIGN_R - SIGN_RING_W/2` with width `SIGN_RING_W`, so the ring's
/// outer edge is at `SIGN_R`. `scale` is the window's scale_factor for HiDPI.
fn sign_ring_mesh(scale: f64) -> Mesh {
    let sign_r = SIGN_R * scale;
    let ring_w = SIGN_RING_W * scale;
    let path_r = sign_r - ring_w / 2.0;
    quads_mesh(&ribbon_quads(&ring_pts(path_r, 48), ring_w))
}

/// Rounded-rectangle mesh centered on (0,0), `w` x `h` with corner radius
/// `r`: the mode-button strip's grouped background, also used for the WASM
/// loading-text frame (see super::overview). Author the mesh at the intended
/// logical size and scale it uniformly (the WASM frame does; the strip is
/// scaled ~1:1) so the corners stay circular.
pub(crate) fn rounded_rect_mesh(w: f64, h: f64, r: f64) -> Mesh {
    let r = r.min(w / 2.0).min(h / 2.0);
    let (hw, hh) = (w / 2.0 - r, h / 2.0 - r);
    // corner-arc centers + start angle, counterclockwise from the bottom-right
    let corners = [
        (hw, -hh, -std::f64::consts::FRAC_PI_2),
        (hw, hh, 0.0),
        (-hw, hh, std::f64::consts::FRAC_PI_2),
        (-hw, -hh, std::f64::consts::PI),
    ];
    let seg = 8;
    let mut ring: Vec<V> = Vec::with_capacity(4 * (seg + 1) + 1);
    for (cx, cy, a0) in corners {
        for i in 0..=seg {
            let a = a0 + i as f64 / seg as f64 * std::f64::consts::FRAC_PI_2;
            ring.push(V::new(cx + r * a.cos(), cy + r * a.sin()));
        }
    }
    ring.push(ring[0]);
    let (verts, tris) = crate::geom::triangulate(&ring, &[]);
    let verts: Vec<[f32; 3]> = verts.iter().map(|p| [p.x as f32, p.y as f32, 0.0]).collect();
    tris_mesh(&verts, &tris)
}

/// The cursor icon (browse mode button): a classic arrow-pointer polygon,
/// triangulated. Nominal button px, y up, centered on (0,0), tip pointing
/// up-left.
fn cursor_icon_mesh() -> Mesh {
    let arrow = [
        V::new(-7.0, 11.5),  // tip
        V::new(-7.0, -8.5),  // left edge bottom
        V::new(-2.0, -3.5),  // inner notch
        V::new(1.0, -11.5),  // tail bottom left
        V::new(4.0, -10.5),  // tail bottom right
        V::new(1.0, -2.5),   // tail top
        V::new(7.0, -2.5),   // right barb
    ];
    let (verts, tris) = crate::geom::triangulate(&arrow, &[]);
    let verts: Vec<[f32; 3]> = verts.iter().map(|p| [p.x as f32, p.y as f32, 0.0]).collect();
    tris_mesh(&verts, &tris)
}

/// The map icon (explore mode button): a tri-fold map — three zigzag panels
/// in alternating shades with an orange route line across the folds. Returns
/// (quads, color) part groups; nominal button px, y up, centered on (0,0).
fn map_icon_parts() -> Vec<(Vec<[V; 4]>, [f32; 3])> {
    // panel x boundaries -11 / -3.7 / 3.7 / 11; the top and bottom edges
    // zigzag between the folds (y 6/8 top, -8/-6 bottom)
    let panel = |x0: f64, x1: f64, y0t: f64, y1t: f64, y0b: f64, y1b: f64| {
        [
            V::new(x0, y0b),
            V::new(x1, y1b),
            V::new(x1, y1t),
            V::new(x0, y0t),
        ]
    };
    let dark = [0.25, 0.25, 0.30];
    let light = [0.55, 0.55, 0.62];
    let route = [1.0, 0.55, 0.10];
    vec![
        (vec![panel(-11.0, -3.7, 6.0, 8.0, -8.0, -6.0)], dark),
        (vec![panel(-3.7, 3.7, 8.0, 6.0, -6.0, -8.0)], light),
        (vec![panel(3.7, 11.0, 6.0, 8.0, -8.0, -6.0)], dark),
        (
            ribbon_quads(
                &[V::new(-8.0, -3.0), V::new(-1.0, 3.0), V::new(6.0, -1.0)],
                1.6,
            ),
            route,
        ),
    ]
}

fn setup_drive(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut mats: ResMut<Assets<ColorMaterial>>,
    mut prop_mats: ResMut<Assets<super::prop::PropMaterial>>,
    mut light_mats: ResMut<Assets<super::night::LightMaterial>>,
    mut fonts: ResMut<Assets<Font>>,
    mut ui: ResMut<ModeUi>,
    window_q: Query<&Window>,
) {
    // HiDPI: scale nav-panel pixel sizes (fonts, sign geometry) by the
    // window's scale_factor so they keep their intended logical size.
    let scale = window_q
        .single()
        .map(|w| w.resolution.scale_factor() as f64)
        .unwrap_or(1.0);
    let font_scale = scale as f32;
    // nav overlay font: DejaVu Sans Mono from the `dejavu` crate, full
    // non-ASCII coverage (see nav_font_bytes). A parse failure is reported
    // and falls back to bevy's embedded default font (ASCII-only); if that
    // fails too, only the nav texts are skipped (None) — cameras, icons,
    // lights and the sign geometry still spawn, and the per-frame text
    // helpers no-op on the missing entities.
    let nav_font: Option<Handle<Font>> = match Font::try_from_bytes(nav_font_bytes().to_vec()) {
        Ok(f) => Some(fonts.add(f)),
        Err(e) => {
            crate::diag::error(&format!(
                "nav font: embedded DejaVu bytes failed to parse ({e}); falling back to bevy's default font (ASCII-only)"
            ));
            match Font::try_from_bytes(bevy::text::DEFAULT_FONT_DATA.to_vec()) {
                Ok(f) => Some(fonts.add(f)),
                Err(e2) => {
                    crate::diag::error(&format!(
                        "nav font: bevy's default font also failed to parse ({e2}); nav overlay texts disabled"
                    ));
                    None
                }
            }
        }
    };
    // Camera orders: map camera 0, night-mode cameras 1-2 (see super::night),
    // overview/compass 3-4 (see super::overview), the UI overlay cameras
    // below 5-7 plus the FPS counter at 9 (the spinner sits at 8, see
    // super::overview) — the night cameras must render after the map and
    // before all UI.
    // mode-button strip camera (left of the compass): pixel space, own layer
    commands.spawn((
        Camera2d,
        Camera {
            order: 5,
            is_active: false,
            output_mode: overlay_output_mode(),
            clear_color: ClearColorConfig::Custom(Color::srgba(0.0, 0.0, 0.0, 0.0)),
            ..default()
        },
        RenderLayers::layer(BUTTON_LAYER),
        ButtonCam,
    ));
    // navigation overlay camera (left of the overview map): pixel space,
    // layer 3, translucent dark panel background
    commands.spawn((
        Camera2d,
        Camera {
            order: 6,
            is_active: false,
            output_mode: overlay_output_mode(),
            clear_color: ClearColorConfig::Custom(Color::srgba(0.05, 0.06, 0.09, 0.78)),
            ..default()
        },
        RenderLayers::layer(3),
        NavCam,
    ));
    // controls-hint camera (lower-left corner, iso drive mode only): pixel
    // space, own layer, same translucent dark panel background as the nav
    // panel
    commands.spawn((
        Camera2d,
        Camera {
            order: 7,
            is_active: false,
            output_mode: overlay_output_mode(),
            clear_color: ClearColorConfig::Custom(Color::srgba(0.05, 0.06, 0.09, 0.78)),
            ..default()
        },
        RenderLayers::layer(HINT_LAYER),
        HintCam,
    ));
    // FPS counter camera (directly below the compass, iso drive mode only):
    // pixel space, own layer, same translucent dark panel background
    commands.spawn((
        Camera2d,
        Camera {
            order: 9,
            is_active: false,
            output_mode: overlay_output_mode(),
            clear_color: ClearColorConfig::Custom(Color::srgba(0.05, 0.06, 0.09, 0.78)),
            ..default()
        },
        RenderLayers::layer(FPS_LAYER),
        FpsCam,
    ));
    // the FPS counter starts off (F toggles it)

    // mode-button strip: one shared translucent rounded background grouping
    // the three radio buttons (cursor / map / car), with an orange ring
    // marking the active mode. The buttons are smaller than the compass while
    // the icon content keeps its compass-tied scale, so the strip hugs the
    // icons; icon x positions follow the physical button rects each frame.
    let strip_root = commands
        .spawn((StripRoot, Transform::default(), Visibility::Hidden))
        .id();
    ui.strip_root = Some(strip_root);
    // shared background: a rounded rect authored at the nominal strip size,
    // scaled to the exact strip rect each frame
    let bg = meshes.add(rounded_rect_mesh(STRIP_NOMINAL_W, BUTTON_NOMINAL, STRIP_CORNER_R));
    ui.strip_bg = Some(
        commands
            .spawn((
                bevy::ecs::hierarchy::ChildOf(strip_root),
                Mesh2d(bg),
                MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgba(
                    1.0, 1.0, 1.0, 0.72,
                )))),
                Transform::from_xyz(0.0, 0.0, 0.0),
                RenderLayers::layer(BUTTON_LAYER),
                Visibility::default(),
            ))
            .id(),
    );
    // icon roots (x positioned each frame from the physical button rects);
    // bound directly from the spawn calls, so there is no Option round-trip
    // and no failure branch to handle
    let icon_roots: [Entity; 3] = std::array::from_fn(|_| {
        commands
            .spawn((
                bevy::ecs::hierarchy::ChildOf(strip_root),
                Transform::from_xyz(0.0, 0.0, 1.0),
                RenderLayers::layer(BUTTON_LAYER),
                Visibility::default(),
            ))
            .id()
    });
    ui.icon_roots = icon_roots.map(Some);
    let [cursor_icon_root, map_icon_root, car_icon_root] = icon_roots;
    // cursor icon (browse mode)
    commands.spawn((
        bevy::ecs::hierarchy::ChildOf(cursor_icon_root),
        Mesh2d(meshes.add(cursor_icon_mesh())),
        MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgba(
            0.25, 0.25, 0.30, 0.95,
        )))),
        Transform::from_xyz(0.0, 0.0, 0.0),
        RenderLayers::layer(BUTTON_LAYER),
        Visibility::default(),
    ));
    // map icon (explore mode)
    for (i, (quads, color)) in map_icon_parts().iter().enumerate() {
        commands.spawn((
            bevy::ecs::hierarchy::ChildOf(map_icon_root),
            Mesh2d(meshes.add(quads_mesh(quads))),
            MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgb(
                color[0], color[1], color[2],
            )))),
            Transform::from_xyz(0.0, 0.0, 0.01 * i as f32),
            RenderLayers::layer(BUTTON_LAYER),
            Visibility::default(),
        ));
    }
    // car icon (iso drive mode): the same 3D RC car model the mode drives
    // (prop::car_mesh), seen top-down through the pixel-space button camera
    // (front = +y = up). The uniform scale keeps the mesh normals valid for
    // the lambert shading, and the real z heights depth-sort the parts
    // (cabin over body, wheels peeking out at the sides, antenna tip last).
    commands.spawn((
        bevy::ecs::hierarchy::ChildOf(car_icon_root),
        Mesh2d(meshes.add(super::prop::car_mesh())),
        MeshMaterial2d(prop_mats.add(super::prop::PropMaterial { tint: Vec4::ONE })),
        Transform::from_scale(Vec3::splat(18.0 / 1.9)),
        RenderLayers::layer(BUTTON_LAYER),
        Visibility::default(),
    ));
    // the ring marking the active mode's button (x positioned each frame)
    let ring = meshes.add(ring_mesh());
    ui.btn_ring = Some(
        commands
            .spawn((
                bevy::ecs::hierarchy::ChildOf(strip_root),
                Mesh2d(ring),
                MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgba(
                    1.0, 0.55, 0.10, 0.95,
                )))),
                Transform::from_xyz(0.0, 0.0, 2.0),
                RenderLayers::layer(BUTTON_LAYER),
                ButtonRing,
                Visibility::default(),
            ))
            .id(),
    );

    // the 3D RC car (iso drive mode): opaque, real z heights, depth-tested
    // against the map per pixel (see super::iso). Entity z stays 0 (ground);
    // the geometry carries the heights.
    let car3d = commands
        .spawn((
            Mesh2d(meshes.add(super::prop::car_mesh())),
            MeshMaterial2d(prop_mats.add(super::prop::PropMaterial {
                tint: Vec4::ONE,
            })),
            Transform::default(),
            Visibility::Hidden,
        ))
        .id();
    ui.car3d_root = Some(car3d);
    // brake lights: two lamp boxes on the car's rear face as a child entity
    // (inherits the car's transform and visibility), with their own
    // material so drive_frame can switch them dark (off) / bright red
    // (braking)
    let brake_mat = prop_mats.add(super::prop::PropMaterial {
        tint: BRAKE_LIGHT_OFF,
    });
    ui.brake_mat = Some(brake_mat.clone());
    commands.spawn((
        bevy::ecs::hierarchy::ChildOf(car3d),
        Mesh2d(meshes.add(super::prop::brake_light_mesh())),
        MeshMaterial2d(brake_mat),
        Transform::default(),
        Visibility::default(),
    ));
    // headlights: two light cones on the ground ahead of the car (car-local
    // frame, front = +y), as a child of the car so they follow its position
    // and heading. They render only through the night-mode light camera (own
    // render layer, see super::night) — invisible while night mode is off,
    // because that camera is inactive then.
    commands.spawn((
        bevy::ecs::hierarchy::ChildOf(car3d),
        Mesh2d(meshes.add(super::night::headlight_mesh())),
        MeshMaterial2d(light_mats.add(super::night::LightMaterial {
            tint: super::night::HEADLIGHT_TINT,
            falloff: super::night::HEADLIGHT_FALLOFF,
        })),
        Transform::from_xyz(0.0, 0.0, 0.02),
        RenderLayers::layer(super::night::LIGHT_LAYER),
        Visibility::default(),
    ));
    // tail lights: two short red cones behind the car (car-local frame,
    // rear = -y), also a child of the car and night-mode only. Their
    // material tint switches between dim red (rolling) and bright red
    // (braking) in drive_frame — the same brake state as the brake-light
    // boxes above.
    let tail_mat = light_mats.add(super::night::LightMaterial {
        tint: super::night::TAILLIGHT_TINT_OFF,
        falloff: super::night::TAILLIGHT_FALLOFF,
    });
    ui.tail_mat = Some(tail_mat.clone());
    commands.spawn((
        bevy::ecs::hierarchy::ChildOf(car3d),
        Mesh2d(meshes.add(super::night::taillight_mesh())),
        MeshMaterial2d(tail_mat),
        Transform::from_xyz(0.0, 0.0, 0.02),
        RenderLayers::layer(super::night::LIGHT_LAYER),
        Visibility::default(),
    ));

    // explore-mode highlight outline around the current object (layer 0,
    // above all map content; mesh rebuilt by the occlusion
    // system via the HighlightRoot query)
    commands.spawn((
        Mesh2d(meshes.add(Mesh::new(
            bevy::mesh::PrimitiveTopology::TriangleList,
            bevy::asset::RenderAssetUsages::default(),
        ))),
        MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgba(
            1.0, 0.55, 0.10, 0.95,
        )))),
        Transform::from_xyz(0.0, 0.0, 1.0e5),
        RenderLayers::layer(0),
        Visibility::Hidden,
        HighlightRoot,
    ));

    // navigation overlay texts (nav camera pixel space, top-left anchored);
    // skipped entirely when no font could be loaded (nav_font = None)
    if let Some(font) = &nav_font {
        ui.speed_txt = Some(spawn_nav_text(
            &mut commands,
            font,
            "0",
            40.0 * font_scale,
            Color::WHITE,
            3,
            SpeedText,
        ));
        ui.unit_txt = Some(spawn_nav_text(
            &mut commands,
            font,
            "km/h",
            15.0 * font_scale,
            Color::srgb(0.75, 0.78, 0.85),
            3,
            UnitText,
        ));
        ui.road_txt = Some(spawn_nav_text(
            &mut commands,
            font,
            "",
            17.0 * font_scale,
            Color::WHITE,
            3,
            RoadText,
        ));
        // controls hint (lower-left corner panel, iso drive mode only; static
        // text, positioned inside its own viewport each frame by drive_frame)
        ui.hint_txt = Some(spawn_nav_text(
            &mut commands,
            font,
            HINT_TEXT,
            HINT_FONT_SIZE * font_scale,
            Color::srgb(0.85, 0.88, 0.95),
            HINT_LAYER,
            HintText,
        ));
        // FPS counter (panel below the compass, iso drive mode only;
        // content updated by drive_frame, F key toggles)
        ui.fps_txt = Some(spawn_nav_text(
            &mut commands,
            font,
            "",
            FPS_FONT_SIZE * font_scale,
            Color::srgb(0.85, 0.88, 0.95),
            FPS_LAYER,
            FpsText,
        ));
    }

    // speed-limit traffic sign (iso drive mode): a root entity positioned right
    // of the speed text each frame, with the white disk, red ring and number
    // text as children (visibility inherits from the root).
    let sign_root = commands
        .spawn((SignRoot, Transform::default(), Visibility::Hidden))
        .id();
    ui.sign_root = Some(sign_root);
    // white disk
    commands.spawn((
        bevy::ecs::hierarchy::ChildOf(sign_root),
        Mesh2d(meshes.add(disk_mesh(SIGN_DISK_R * scale, 32))),
        MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgb(1.0, 1.0, 1.0)))),
        Transform::from_xyz(0.0, 0.0, 0.0),
        RenderLayers::layer(3),
        Visibility::default(),
    ));
    // red ring on top of the disk
    commands.spawn((
        bevy::ecs::hierarchy::ChildOf(sign_root),
        Mesh2d(meshes.add(sign_ring_mesh(scale))),
        MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgb(0.80, 0.10, 0.10)))),
        Transform::from_xyz(0.0, 0.0, 0.1),
        RenderLayers::layer(3),
        Visibility::default(),
    ));
    // black number, centered on the sign (skipped when no font loaded)
    if let Some(font) = &nav_font {
        ui.sign_txt = Some(
            commands
                .spawn((
                    bevy::ecs::hierarchy::ChildOf(sign_root),
                    Text2d::new(String::new()),
                    TextFont {
                        font: font.clone(),
                        font_size: SIGN_FONT_SIZE * font_scale,
                        ..default()
                    },
                    TextColor(Color::srgb(0.05, 0.05, 0.05)),
                    Anchor::CENTER,
                    Transform::from_xyz(0.0, 0.0, 0.2),
                    RenderLayers::layer(3),
                    Visibility::default(),
                    NavText,
                ))
                .id(),
        );
    }
}

// Query types shared by drive_frame and the helpers below.
type OverlayCamQ<'w, 's, F> = Query<
    'w,
    's,
    (
        &'static mut Camera,
        &'static mut Projection,
        &'static mut Transform,
    ),
    F,
>;
type TfQ<'w, 's> = Query<
    'w,
    's,
    &'static mut Transform,
    (
        Without<ButtonCam>,
        Without<NavCam>,
        Without<HintCam>,
        Without<FpsCam>,
        Without<NavText>,
    ),
>;
type VisQ<'w, 's> = Query<
    'w,
    's,
    &'static mut Visibility,
    (
        Without<ButtonCam>,
        Without<NavCam>,
        Without<HintCam>,
        Without<FpsCam>,
    ),
>;
type TextQ<'w, 's> = Query<
    'w,
    's,
    (&'static mut Text2d, &'static mut Transform),
    (
        With<NavText>,
        Without<ButtonCam>,
        Without<NavCam>,
        Without<HintCam>,
        Without<FpsCam>,
    ),
>;

/// The overlay cameras of the drive mode (mode-button strip, nav panel,
/// controls hint, FPS counter) grouped into one system param — `drive_frame`
/// sits at bevy's system-param tuple limit, so they cannot stay separate
/// params.
#[derive(SystemParam)]
pub(crate) struct OverlayCams<'w, 's> {
    btn: OverlayCamQ<'w, 's, (With<ButtonCam>, Without<NavCam>, Without<HintCam>, Without<FpsCam>)>,
    nav: OverlayCamQ<'w, 's, (With<NavCam>, Without<ButtonCam>, Without<HintCam>, Without<FpsCam>)>,
    hint: OverlayCamQ<'w, 's, (With<HintCam>, Without<ButtonCam>, Without<NavCam>, Without<FpsCam>)>,
    fps: OverlayCamQ<'w, 's, (With<FpsCam>, Without<ButtonCam>, Without<NavCam>, Without<HintCam>)>,
}

/// Point an overlay camera at `rect` (physical px) with a pixel-space
/// orthographic projection; active only when `active`.
fn set_overlay_cam(
    camera: &mut Camera,
    proj: &mut Projection,
    tf: &mut Transform,
    rect: PxRect,
    active: bool,
) {
    camera.is_active = active;
    camera.viewport = Some(bevy::camera::Viewport {
        physical_position: UVec2::new(rect.0, rect.1),
        physical_size: UVec2::new(rect.2, rect.3),
        depth: 0.0..1.0,
    });
    if let Projection::Orthographic(o) = proj {
        o.scaling_mode = bevy::camera::ScalingMode::Fixed {
            width: rect.2 as f32,
            height: rect.3 as f32,
        };
        o.scale = 1.0;
        o.far = 2.0e6;
    }
    tf.translation = Vec3::new(0.0, 0.0, 1.0e6);
}

/// Set an entity's visibility (only on change, marking the frame dirty).
fn set_vis(vis_q: &mut VisQ, e: Option<Entity>, v: Visibility, dirty: &mut Dirty) {
    if let Some(e) = e {
        if let Ok(mut vis) = vis_q.get_mut(e) {
            if *vis != v {
                *vis = v;
                dirty.set();
            }
        }
    }
}

/// Uniform-scale an entity to `s` (only on change, marking the frame dirty).
fn set_scale(tf_q: &mut TfQ, e: Entity, s: f32, dirty: &mut Dirty) {
    if let Ok(mut tf) = tf_q.get_mut(e) {
        if tf.scale.x != s {
            tf.scale = Vec3::new(s, s, 1.0);
            dirty.set();
        }
    }
}

/// Move a nav text entity to `p` (only on change).
fn place_text(texts: &mut TextQ, e: Option<Entity>, p: Vec3) {
    if let Some(e) = e {
        if let Ok((_, mut tf)) = texts.get_mut(e) {
            if tf.translation != p {
                tf.translation = p;
            }
        }
    }
}

/// Set a nav text's content when it changed (tracked via `cache`), marking
/// the frame dirty so the change gets rendered.
fn set_text(texts: &mut TextQ, e: Option<Entity>, s: String, cache: &mut String, dirty: &mut Dirty) {
    if *cache != s {
        *cache = s.clone();
        if let Some(e) = e {
            if let Ok((mut t, _)) = texts.get_mut(e) {
                t.0 = s;
                dirty.set();
            }
        }
    }
}

/// The max-speed sign at the nav panel's top-right corner — the ONE
/// implementation both interaction modes use. Shown whenever the looked-up
/// object has a maxspeed (iso drive: the surface under the car; explore: the
/// hovered object), hidden otherwise. Vertically centered on the top row
/// (the 40 px speed digits while driving), with the same 14 px pad against
/// the right edge as the left-side texts have against the left edge.
/// `scale` is the window's scale_factor for HiDPI positioning.
fn update_maxspeed_sign(
    ui: &mut ModeUi,
    tf_q: &mut TfQ,
    vis_q: &mut VisQ,
    texts: &mut TextQ,
    maxspeed: Option<f64>,
    nav: PxRect,
    scale: f64,
    dirty: &mut Dirty,
) {
    let Some(root) = ui.sign_root else { return };
    if let Some(limit) = maxspeed {
        let (nw, nh) = (nav.2 as f32, nav.3 as f32);
        let sign_r = (SIGN_R * scale) as f32;
        let pad_right = (14.0 * scale) as f32;
        let pad_top = (16.0 * scale) as f32;
        let top_row_h = (22.0 * scale) as f32;
        let p = Vec3::new(nw / 2.0 - pad_right - sign_r, nh / 2.0 - pad_top - top_row_h, 1.0);
        if let Ok(mut tf) = tf_q.get_mut(root) {
            if tf.translation != p {
                tf.translation = p;
                dirty.set();
            }
        }
        set_vis(vis_q, Some(root), Visibility::Visible, dirty);
        let limit_str = (limit.round() as i64).to_string();
        set_text(texts, ui.sign_txt, limit_str, &mut ui.last_sign, dirty);
    } else {
        set_vis(vis_q, Some(root), Visibility::Hidden, dirty);
    }
}

#[allow(clippy::too_many_arguments)] // bevy system params
pub(crate) fn drive_frame(
    mut ui: ResMut<ModeUi>,
    mut drive_index: ResMut<DriveIndex>,
    state: Res<MapState>,
    mut cam: ResMut<Cam>,
    mut dirty: ResMut<Dirty>,
    keys: Res<ButtonInput<KeyCode>>,
    time: Res<Time>,
    occ_state: Res<OcclusionState>,
    overlays: Res<super::shot::OverlaysOn>,
    mut prop_mats: ResMut<Assets<super::prop::PropMaterial>>,
    mut light_mats: ResMut<Assets<super::night::LightMaterial>>,
    window_q: Query<&Window>,
    mut cams: OverlayCams,
    mut tf_q: TfQ,
    mut vis_q: VisQ,
    mut texts: TextQ,
) {
    let Ok(window) = window_q.single() else {
        return;
    };
    let win = window.resolution.physical_size();
    let scale = window.resolution.scale_factor() as f64;
    let has_data = state.data.is_some();
    let (map_rect, compass) = ui_rects(win, scale);
    let strip = mode_strip_rect(win, scale);
    let btns = mode_button_rects(win, scale);
    let nav = nav_rect(map_rect, scale);
    let hint = hint_rect(win, scale);
    let fps = fps_rect(win, scale);

    // headless verification hook (like MAPS_AUTOSHOT): MAPS_START_MODE=
    // explore|iso switches to that mode once data and tiles are
    // loaded, like clicking the mode button
    if ui.mode == Mode::Browse && has_data && !drive_index.tiles.is_empty() {
        if let Ok(want) = std::env::var("MAPS_START_MODE") {
            let want = match want.as_str() {
                "explore" => Some(Mode::Explore),
                "iso" => Some(Mode::Iso),
                _ => None,
            };
            if let Some(want) = want {
                set_mode(&mut ui, &mut drive_index, &state, &mut cam, &mut dirty, want);
            }
        }
    }
    let mode = ui.mode;

    // F toggles the FPS counter (panel below the compass, iso drive mode)
    if keys.just_pressed(KeyCode::KeyF) {
        ui.fps_on = !ui.fps_on;
        dirty.set();
    }

    // overlay cameras: mode-button strip (left of the compass), nav panel
    // (left of the overview map; explore + iso drive modes). All gated on
    // the O-key overlay toggle (super::shot::OverlaysOn).
    let ov = overlays.0;
    for (mut camera, mut proj, mut tf) in cams.btn.iter_mut() {
        set_overlay_cam(&mut camera, &mut proj, &mut tf, strip, has_data && ov);
    }
    let nav_active = mode != Mode::Browse && has_data && ov;
    for (mut camera, mut proj, mut tf) in cams.nav.iter_mut() {
        set_overlay_cam(&mut camera, &mut proj, &mut tf, nav, nav_active);
    }
    // controls hint (lower-left corner): iso drive mode only
    let hint_active = mode.is_driving() && has_data && ov;
    for (mut camera, mut proj, mut tf) in cams.hint.iter_mut() {
        set_overlay_cam(&mut camera, &mut proj, &mut tf, hint, hint_active);
    }
    // FPS counter (directly below the compass): iso drive mode only, F toggles
    let fps_active = mode.is_driving() && has_data && ui.fps_on && ov;
    for (mut camera, mut proj, mut tf) in cams.fps.iter_mut() {
        set_overlay_cam(&mut camera, &mut proj, &mut tf, fps, fps_active);
    }

    // strip content: scale the nominal content to the strip rect, visible
    // with data; position the icons and the active-mode ring from the
    // physical button rects so they stay centered in their hit areas. The
    // content scale stays tied to the compass (icons keep their size) while
    // the buttons are smaller than the compass.
    let s = compass.2 as f32 / COMPASS_NOMINAL as f32;
    if let Some(root) = ui.strip_root {
        set_scale(&mut tf_q, root, s, &mut dirty);
        set_vis(
            &mut vis_q,
            Some(root),
            if has_data && ov {
                Visibility::Visible
            } else {
                Visibility::Hidden
            },
            &mut dirty,
        );
    }
    if let Some(bg) = ui.strip_bg {
        if let Ok(mut tf) = tf_q.get_mut(bg) {
            // exact fit: scale the nominal-sized rounded rect to the strip
            // rect (the scale stays ~1, so the corner radius is not distorted)
            let w = strip.2 as f32 / (s * STRIP_NOMINAL_W as f32);
            let h = strip.3 as f32 / (s * BUTTON_NOMINAL as f32);
            if tf.scale.x != w || tf.scale.y != h {
                tf.scale = Vec3::new(w, h, 1.0);
                dirty.set();
            }
        }
    }
    let strip_cx = strip.0 as f64 + strip.2 as f64 / 2.0;
    let mut icon_x = [0.0f32; 3];
    for (i, slot) in ui.icon_roots.iter().enumerate() {
        let cx = btns[i].0 as f64 + btns[i].2 as f64 / 2.0;
        icon_x[i] = ((cx - strip_cx) / s as f64) as f32;
        if let Some(root) = slot {
            if let Ok(mut tf) = tf_q.get_mut(*root) {
                if tf.translation.x != icon_x[i] {
                    tf.translation.x = icon_x[i];
                    dirty.set();
                }
            }
        }
    }
    if let Some(ring) = ui.btn_ring {
        if let Ok(mut tf) = tf_q.get_mut(ring) {
            let x = icon_x[mode.button_index()];
            if tf.translation.x != x {
                tf.translation.x = x;
                dirty.set();
            }
        }
    }

    // text positions in the nav viewport (origin at its center); the street
    // name sits below the top row (current speed left, max-speed sign right) —
    // in explore mode, where the top left stays empty, it starts a bit higher.
    // Offsets are logical px scaled by the window's scale_factor for HiDPI.
    let (nw, nh) = (nav.2 as f32, nav.3 as f32);
    let fs = scale as f32;
    let x = -nw / 2.0 + 14.0 * fs; // pad
    let driving = mode.is_driving();
    place_text(&mut texts, ui.speed_txt, Vec3::new(x, nh / 2.0 - 16.0 * fs, 1.0));
    place_text(&mut texts, ui.unit_txt, Vec3::new(x, nh / 2.0 - 64.0 * fs, 1.0));
    place_text(
        &mut texts,
        ui.road_txt,
        Vec3::new(x, nh / 2.0 - if driving { 90.0 * fs } else { 72.0 * fs }, 1.0),
    );
    // speed/unit only while driving; the sign starts hidden and is shown by
    // the mode sections below (via update_maxspeed_sign) when the looked-up
    // object has a maxspeed
    let speed_vis = if driving && nav_active {
        Visibility::Visible
    } else {
        Visibility::Hidden
    };
    set_vis(&mut vis_q, ui.speed_txt, speed_vis, &mut dirty);
    set_vis(&mut vis_q, ui.unit_txt, speed_vis, &mut dirty);
    if !nav_active {
        set_vis(&mut vis_q, ui.sign_root, Visibility::Hidden, &mut dirty);
    }
    // controls hint text: top-left anchored inside its panel viewport
    // (viewport origin at its center, y up)
    let (hw, hh) = (hint.2 as f32, hint.3 as f32);
    let hint_pad = HINT_PAD as f32 * fs;
    place_text(
        &mut texts,
        ui.hint_txt,
        Vec3::new(-hw / 2.0 + hint_pad, hh / 2.0 - hint_pad, 1.0),
    );
    set_vis(
        &mut vis_q,
        ui.hint_txt,
        if hint_active {
            Visibility::Visible
        } else {
            Visibility::Hidden
        },
        &mut dirty,
    );
    // FPS counter text: top-left anchored inside its panel viewport
    // (viewport origin at its center, y up)
    let (fw, fh) = (fps.2 as f32, fps.3 as f32);
    let fps_pad = FPS_PAD as f32 * fs;
    place_text(
        &mut texts,
        ui.fps_txt,
        Vec3::new(-fw / 2.0 + fps_pad, fh / 2.0 - fps_pad, 1.0),
    );
    set_vis(
        &mut vis_q,
        ui.fps_txt,
        if fps_active {
            Visibility::Visible
        } else {
            Visibility::Hidden
        },
        &mut dirty,
    );
    if !fps_active {
        // reset the measurement window so the first frames after
        // re-activation don't show a stale average
        ui.fps_frames = 0;
        ui.fps_elapsed = 0.0;
    }

    if mode == Mode::Browse {
        set_vis(&mut vis_q, ui.car3d_root, Visibility::Hidden, &mut dirty);
        return;
    }
    if !has_data {
        return;
    }
    // a new dataset was loaded: drop the stale index (tiles re-ingest as they
    // are processed) and re-place the car — its position may be anywhere in
    // the new dataset
    let gen_before = drive_index.gen;
    sync_gen(&mut drive_index, &state);
    if drive_index.gen != gen_before {
        ui.car_placed = false;
    }

    // panel width in characters: ~9.4 px per char at font size 17 (monospace
    // font, so one advance per Unicode scalar value). Padding and the
    // per-char advance are logical px, scaled for HiDPI.
    let max_chars = (((nav.2 as f64 - 28.0 * scale) / (9.4 * scale)) as usize).max(8);

    if mode == Mode::Explore {
        set_vis(&mut vis_q, ui.car3d_root, Visibility::Hidden, &mut dirty);
        // The overlay describes the highlighted object: the occlusion
        // baseline, which update_occlusion computes from the same cursor
        // position (published one frame ahead in OcclusionState) — for every
        // object that can be highlighted, named or not. Street name
        // (Junction:-prefixed on a junction area) on the first line(s), then
        // a margin line, the type and the OSM ID; the max speed shows as the
        // sign at the panel's top right.
        let mut display = String::new();
        let mut maxspeed = None;
        if let Some(m) = &occ_state.baseline_meta {
            // margin line between the street name and the metadata block
            // (type + OSM ID sit together below it, then layer/level when
            // mapped)
            let id = format_osm_id(m.osm_id);
            let mut extras: Vec<String> = Vec::new();
            if !m.type_tag.is_empty() || !id.is_empty() {
                extras.push(String::new());
            }
            if !m.type_tag.is_empty() {
                extras.push(m.type_tag.clone());
            }
            if !id.is_empty() {
                extras.push(id);
            }
            if let Some(l) = &m.layer {
                extras.push(format!("layer={l}"));
            }
            if let Some(l) = &m.level {
                extras.push(format!("level={l}"));
            }
            if let Some(g) = m.group_id {
                extras.push(format!("group={g}"));
            }
            display = overlay_text(&m.labels, m.junction, &extras, max_chars);
            maxspeed = m.maxspeed;
        }
        set_text(&mut texts, ui.road_txt, display, &mut ui.last_road, &mut dirty);
        update_maxspeed_sign(&mut ui, &mut tf_q, &mut vis_q, &mut texts, maxspeed, nav, scale, &mut dirty);
        return;
    }

    // --- iso drive mode ---
    // (re)place the car when it has not been placed yet or is not on
    // drivable ground (e.g. the tiles around the screen center were still
    // being processed at activation)
    if !ui.car_placed || !drivable_at(&drive_index, ui.car.pos, ui.car.layer) {
        if let Some(car) = place_car(&drive_index, state.origin, V::new(cam.center.x, cam.center.y)) {
            ui.car = car;
            ui.car_placed = true;
        }
    }

    // cursor keys drive the car; space bar is the handbrake
    let dt = (time.delta_secs() as f64).clamp(0.0, 0.1);
    let k = |key: KeyCode| keys.pressed(key) as i8 as f64;
    let throttle = k(KeyCode::ArrowUp) - k(KeyCode::ArrowDown);
    let steer = k(KeyCode::ArrowLeft) - k(KeyCode::ArrowRight);
    let handbrake = keys.pressed(KeyCode::Space);
    step_car(&drive_index, &mut ui.car, throttle, steer, handbrake, dt);

    // brake lights: on while the foot brake decelerates the car (down arrow
    // at positive speed) or the handbrake is pulled; off again once the car
    // is reversing. The same state drives the night-mode tail-light cones:
    // dim red while rolling, bright red while braking.
    let braking = brake_lights_on(throttle, handbrake, ui.car.speed);
    if braking != ui.braking {
        ui.braking = braking;
        if let Some(mat) = &ui.brake_mat {
            if let Some(m) = prop_mats.get_mut(mat) {
                m.tint = if braking { BRAKE_LIGHT_ON } else { BRAKE_LIGHT_OFF };
            }
        }
        if let Some(mat) = &ui.tail_mat {
            if let Some(m) = light_mats.get_mut(mat) {
                m.tint = if braking {
                    super::night::TAILLIGHT_TINT_ON
                } else {
                    super::night::TAILLIGHT_TINT_OFF
                };
            }
        }
        dirty.set();
    }

    // the camera follows the car and rotates so the car front faces screen up
    cam.center = DVec2::new(ui.car.pos.x, ui.car.pos.y);
    let target = ui.car.heading - std::f64::consts::FRAC_PI_2;
    let diff = angle_diff(target, cam.rot);
    // snap when imperceptibly close (< 1e-6 rad): the asymptotic easing would
    // otherwise keep changing cam.rot bit-wise for thousands of frames, and
    // the overview's camera check marks the frame dirty on every change —
    // which keeps the screenshot ready signal from ever firing
    cam.rot = if diff.abs() < 1e-6 {
        target
    } else {
        cam.rot + diff * (1.0 - (-10.0 * dt).exp())
    };
    // the camera tilt ramps in with the zoom (see super::iso)
    cam.pitch = super::iso::iso_pitch(super::camera::camera_zoom(cam.ppm));
    // the 3D RC car at ground level (its geometry carries the heights; the
    // depth buffer resolves occlusion per pixel, see super::iso)
    if let Some(root) = ui.car3d_root {
        if let Ok(mut tf) = tf_q.get_mut(root) {
            tf.translation = Vec3::new(ui.car.pos.x as f32, ui.car.pos.y as f32, 0.0);
            tf.rotation = Quat::from_rotation_z(cam.rot as f32);
        }
        set_vis(&mut vis_q, Some(root), Visibility::Visible, &mut dirty);
    }

    // navigation overlay: speed + max-speed sign (top right) + street name
    let kmh = (ui.car.speed * 3.6).round() as i64;
    let speed_str = kmh.to_string();
    set_text(&mut texts, ui.speed_txt, speed_str, &mut ui.last_speed, &mut dirty);
    // FPS counter: averaged over ~0.5 s windows so the text stays readable
    ui.fps_frames += 1;
    ui.fps_elapsed += time.delta_secs() as f64;
    if ui.fps_elapsed >= 0.5 {
        let fps_val = ui.fps_frames as f64 / ui.fps_elapsed;
        set_text(
            &mut texts,
            ui.fps_txt,
            format!("{fps_val:.0} fps"),
            &mut ui.last_fps,
            &mut dirty,
        );
        ui.fps_frames = 0;
        ui.fps_elapsed = 0.0;
    }
    // one lookup for both overlay texts (labels_at + maxspeed_at would each
    // rescan the grid cell and point-in-poly test every candidate surface)
    let surface = surface_at(&drive_index, ui.car.pos, ui.car.layer);
    let (labels, junction) = surface
        .map(|s| (s.labels.clone(), s.junction))
        .unwrap_or_default();
    let maxspeed = surface.and_then(|s| s.maxspeed);

    update_maxspeed_sign(&mut ui, &mut tf_q, &mut vis_q, &mut texts, maxspeed, nav, scale, &mut dirty);

    set_text(
        &mut texts,
        ui.road_txt,
        overlay_text(&labels, junction, &[], max_chars),
        &mut ui.last_road,
        &mut dirty,
    );
    dirty.redraw(); // keep redrawing while driving (no visual change: must not advance the screenshot readiness generation)
}

// ---------------------------------------------------------------- tests

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layers::Style;
    use crate::process::{RoadSurface, Shape};

    fn ring(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<V> {
        vec![
            V::new(x0, y0),
            V::new(x1, y0),
            V::new(x1, y1),
            V::new(x0, y1),
            V::new(x0, y0),
        ]
    }

    /// Test index (origin (0,0), one tile): a road strip along x that changes
    /// OSM layer at x=20 (layer 0: x in [-50,20] "Hauptstrasse"; layer 1:
    /// x in [20,50] "Anschluss" — connected via the road), a junction deck
    /// (square [-10,10]^2, overlapping the strip) labelled ["A", "B"], a layer-1
    /// deck north of the road (y in [10,20], "Bruecke"), a tree beside the
    /// road at (20,5), a tree ON the layer-1 road at (40,0), a bollard beside
    /// the road at (23.5,5), a building at x in [27,33], and a fence across
    /// the layer-0 road at x=45.
    fn test_index() -> DriveIndex {
        let mut idx = DriveIndex::default();
        let mut td = TileDrive::default();
        td.surfaces.push(DrivableSurface {
            ring: ring(-50.0, -3.0, 20.0, 3.0),
            holes: vec![],
            centerline: Vec::new(),
            class: crate::osm::HighwayClass::Other,
            osm_layer: 0.0,
            area: false,
            junction: false,
            labels: vec!["Hauptstrasse".to_string(), "B 96".to_string()],
            // shares node 100 with the layer-1 continuation at x=20 — the
            // connected layer transition point
            src_nodes: std::sync::Arc::from(vec![100]),
            maxspeed: None,
            vehicle: true,
            passage: false,
            surface_class: GroundSurface::Baseline,
            island: false,
        });
        td.surfaces.push(DrivableSurface {
            ring: ring(20.0, -3.0, 50.0, 3.0),
            holes: vec![],
            centerline: Vec::new(),
            class: crate::osm::HighwayClass::Other,
            osm_layer: 1.0,
            area: false,
            junction: false,
            labels: vec!["Anschluss".to_string()],
            src_nodes: std::sync::Arc::from(vec![100]),
            maxspeed: None,
            vehicle: true,
            passage: false,
            surface_class: GroundSurface::Baseline,
            island: false,
        });
        td.surfaces.push(DrivableSurface {
            ring: ring(-10.0, -10.0, 10.0, 10.0),
            holes: vec![],
            centerline: Vec::new(),
            class: crate::osm::HighwayClass::Other,
            osm_layer: 0.0,
            area: true,
            junction: true,
            labels: vec!["A".to_string(), "B".to_string()],
            src_nodes: std::sync::Arc::from(&[][..]),
            maxspeed: None,
            vehicle: true,
            passage: false,
            surface_class: GroundSurface::Baseline,
            island: false,
        });
        td.surfaces.push(DrivableSurface {
            ring: ring(-50.0, 10.0, 50.0, 20.0),
            holes: vec![],
            centerline: Vec::new(),
            class: crate::osm::HighwayClass::Other,
            osm_layer: 1.0,
            area: false,
            junction: false,
            labels: vec!["Bruecke".to_string()],
            src_nodes: std::sync::Arc::from(&[][..]),
            maxspeed: None,
            vehicle: true,
            passage: false,
            surface_class: GroundSurface::Baseline,
            island: false,
        });
        // a plain area deck WITHOUT a junction tag (e.g. a pedestrian zone):
        // it wins lookups like any deck, but gets no "Junction:" prefix.
        // Non-vehicle deck: drivable, but it does not exempt buildings
        // from collision and does not ignore trees standing on it.
        td.surfaces.push(DrivableSurface {
            ring: ring(-50.0, -30.0, -20.0, -15.0),
            holes: vec![],
            centerline: Vec::new(),
            class: crate::osm::HighwayClass::Other,
            osm_layer: 0.0,
            area: true,
            junction: false,
            labels: vec!["Fussgaengerzone".to_string()],
            src_nodes: std::sync::Arc::from(&[][..]),
            maxspeed: None,
            vehicle: false,
            passage: false,
            surface_class: GroundSurface::Baseline,
            island: false,
        });
        td.obstacles.push(Obstacle::Circle {
            p: V::new(20.0, 5.0),
            r: 1.5,
            osm_layer: 0.0,
            kind: PointKind::Tree,
        });
        td.obstacles.push(Obstacle::Circle {
            p: V::new(40.0, 0.0),
            r: 1.5,
            osm_layer: 1.0,
            kind: PointKind::Tree,
        });
        td.obstacles.push(Obstacle::Circle {
            p: V::new(23.5, 5.0),
            r: 0.3,
            osm_layer: 0.0,
            kind: PointKind::Bollard,
        });
        td.obstacles.push(Obstacle::Poly {
            ring: ring(27.0, -3.0, 33.0, 3.0),
            holes: vec![],
            osm_layer: 0.0,
        });
        td.obstacles.push(Obstacle::Quad {
            q: [
                V::new(45.0, -3.0),
                V::new(45.0, 3.0),
                V::new(45.1, 3.0),
                V::new(45.1, -3.0),
            ],
            osm_layer: 0.0,
        });
        add_tile(&mut idx, TileKey { x: 0, y: 0 }, td);
        idx
    }

    #[test]
    fn surface_and_labels_lookup() {
        let idx = test_index();
        assert!(on_road(&idx, V::new(0.0, 0.0), 0.0));
        // on the layer-0 strip outside the deck: the road's own name+ref,
        // no junction
        assert_eq!(
            labels_at(&idx, V::new(-30.0, 0.0), 0.0),
            (vec!["Hauptstrasse".to_string(), "B 96".to_string()], false)
        );
        // inside the junction deck (also overlapping the strip): the deck wins,
        // all linked highway labels, flagged as a junction
        assert!(on_road(&idx, V::new(0.0, 8.0), 0.0));
        assert_eq!(
            labels_at(&idx, V::new(0.0, 8.0), 0.0),
            (vec!["A".to_string(), "B".to_string()], true)
        );
        assert_eq!(
            labels_at(&idx, V::new(0.0, 0.0), 0.0),
            (vec!["A".to_string(), "B".to_string()], true),
            "area surface wins over the overlapping road strip"
        );
        // layer matters: the layer-1 continuation is drivable only on layer 1
        assert!(on_road(&idx, V::new(30.0, 0.0), 1.0));
        assert!(!on_road(&idx, V::new(30.0, 0.0), 0.0));
        assert_eq!(
            labels_at(&idx, V::new(30.0, 0.0), 1.0),
            (vec!["Anschluss".to_string()], false)
        );
        assert!(on_road(&idx, V::new(0.0, 15.0), 1.0));
        assert!(!on_road(&idx, V::new(0.0, 15.0), 0.0));
        assert_eq!(
            labels_at(&idx, V::new(0.0, 15.0), 1.0),
            (vec!["Bruecke".to_string()], false)
        );
        // a plain area deck without a junction tag (pedestrian zone): it wins
        // the lookup like any deck, but gets NO "Junction:" prefix
        assert!(on_road(&idx, V::new(-35.0, -22.0), 0.0));
        assert_eq!(
            labels_at(&idx, V::new(-35.0, -22.0), 0.0),
            (vec!["Fussgaengerzone".to_string()], false)
        );
        // off road
        assert!(!on_road(&idx, V::new(60.0, 0.0), 0.0));
        assert!(on_road(&idx, V::new(0.0, 5.0), 0.0), "deck covers (0,5)");
        assert!(!on_road(&idx, V::new(30.0, 5.0), 0.0));
    }

    #[test]
    fn collisions() {
        let idx = test_index();
        assert!(collides_at(&idx, V::new(20.0, 5.0), CAR_R, 0.0), "tree beside the road");
        assert!(!collides_at(&idx, V::new(20.0, 8.0), CAR_R, 0.0), "beside the tree");
        assert!(!collides_at(&idx, V::new(40.0, 0.0), CAR_R, 1.0), "tree ON the road is ignored");
        assert!(collides_at(&idx, V::new(23.5, 5.0), CAR_R, 0.0), "bollard is a hard target");
        assert!(collides_at(&idx, V::new(30.0, 0.0), CAR_R, 0.0), "building");
        assert!(collides_at(&idx, V::new(45.0, 0.0), CAR_R, 0.0), "fence across the road");
        assert!(!collides_at(&idx, V::new(-30.0, 3.0), CAR_R, 0.0), "road edge (no kerb obstacle)");
        assert!(!collides_at(&idx, V::new(-30.0, 2.0), CAR_R, 0.0), "middle of the road");
        // obstacles of another layer don't collide
        assert!(!collides_at(&idx, V::new(20.0, 5.0), CAR_R, 1.0));
        assert!(!collides_at(&idx, V::new(45.0, 0.0), CAR_R, 1.0), "layer-0 fence not on layer 1");
    }

    /// One-tile index from hand-built tile data (tile origin == app origin).
    fn index_from_tile(shapes: Vec<Shape>, surfaces: Vec<RoadSurface>, parts: Vec<crate::process::BuildingPartRec>) -> DriveIndex {
        let tile = ProcessedTile {
            key: TileKey { x: 1, y: 2 },
            shapes,
            stats: Default::default(),
            road_surfaces: surfaces,
            bridge_groups: vec![],
            building_parts: parts,
            fences: vec![],
            debug_area_claims: vec![],
            debug_area_links: vec![],
        };
        let mut idx = DriveIndex::default();
        ingest_tile(&mut idx, &tile, (1000.0, 2000.0));
        idx
    }

    #[test]
    fn elevated_buildings_are_drive_under() {
        // a building with building:min_level (min height > 0) has an open
        // ground floor — no collision; a normal building blocks
        let mut elevated = Shape::poly(
            Layer::Building,
            0.0,
            Style::solid(0.6, 0.6, 0.6),
            ring(10.0, 10.0, 20.0, 20.0),
            vec![],
        );
        elevated.building_min_height = 3.0;
        elevated.building_height = 12.0;
        let normal = Shape::poly(
            Layer::Building,
            0.0,
            Style::solid(0.6, 0.6, 0.6),
            ring(30.0, 10.0, 40.0, 20.0),
            vec![],
        );
        let idx = index_from_tile(vec![elevated, normal], vec![], vec![]);
        assert!(!collides_at(&idx, V::new(15.0, 15.0), CAR_R, 0.0), "elevated: drive under");
        assert!(collides_at(&idx, V::new(35.0, 15.0), CAR_R, 0.0), "normal building blocks");
    }

    #[test]
    fn building_holes_are_drivable_courtyards() {
        // a donut building: the hole (courtyard) is free, the ring blocks,
        // and the inner walls collide from inside the courtyard
        let mut outer = ring(0.0, 0.0, 20.0, 20.0);
        outer.pop(); // open ring (no duplicated closing vertex)
        let mut hole = ring(8.0, 8.0, 12.0, 12.0);
        hole.pop();
        let b = Shape::poly(
            Layer::Building,
            0.0,
            Style::solid(0.6, 0.6, 0.6),
            outer,
            vec![hole],
        );
        let idx = index_from_tile(vec![b], vec![], vec![]);
        assert!(collides_at(&idx, V::new(4.0, 10.0), CAR_R, 0.0), "in the ring");
        assert!(!collides_at(&idx, V::new(10.0, 10.0), CAR_R, 0.0), "courtyard is free");
        assert!(
            collides_at(&idx, V::new(10.0, 8.5), CAR_R, 0.0),
            "inner courtyard wall collides (within CAR_R of the hole edge)"
        );
        assert!(
            !collides_at(&idx, V::new(10.0, 10.0), CAR_R, 0.0),
            "courtyard center stays free"
        );
    }

    #[test]
    fn building_parts_replace_outline_for_collision() {
        // outline flagged with parts: no obstacle from the outline itself;
        // ground-level parts collide, elevated parts (min_h > 0) are
        // drive-under
        let mut outline = Shape::poly(
            Layer::Building,
            0.0,
            Style::solid(0.6, 0.6, 0.6),
            ring(0.0, 0.0, 40.0, 40.0),
            vec![],
        );
        outline.building_has_parts = true;
        outline.building_height = 12.0;
        let part_ground = crate::process::BuildingPartRec {
            outer: ring(2.0, 2.0, 10.0, 10.0),
            holes: vec![],
            z_off: 0.0,
            min_h: 0.0,
            max_h: 12.0,
            color: [0.6, 0.6, 0.6, 1.0],
            src_nodes: std::sync::Arc::from(&[][..]),
            outline_shape: None,
        };
        let part_elevated = crate::process::BuildingPartRec {
            outer: ring(20.0, 20.0, 30.0, 30.0),
            holes: vec![],
            z_off: 0.0,
            min_h: 6.0,
            max_h: 12.0,
            color: [0.6, 0.6, 0.6, 1.0],
            src_nodes: std::sync::Arc::from(&[][..]),
            outline_shape: None,
        };
        let idx = index_from_tile(vec![outline], vec![], vec![part_ground, part_elevated]);
        assert!(!collides_at(&idx, V::new(35.0, 35.0), CAR_R, 0.0), "outline replaced by parts");
        assert!(collides_at(&idx, V::new(6.0, 6.0), CAR_R, 0.0), "ground part collides");
        assert!(!collides_at(&idx, V::new(25.0, 25.0), CAR_R, 0.0), "elevated part: drive under");
    }

    #[test]
    fn building_passage_exempts_but_plain_footway_does_not() {
        // a building overlapping a same-layer VEHICLE surface or a
        // building_passage surface is drive-through; a plain footway surface
        // does NOT exempt it
        let building = |x0: f64| {
            Shape::poly(
                Layer::Building,
                0.0,
                Style::solid(0.6, 0.6, 0.6),
                ring(x0, -2.0, x0 + 6.0, 2.0),
                vec![],
            )
        };
        let surfaces = vec![
            // vehicle road under building A
            RoadSurface::new(ring(0.0, -3.0, 10.0, 3.0), vec![], 0.0, crate::osm::HighwayClass::Residential),
            // building_passage footway under building B
            RoadSurface::new(ring(20.0, -3.0, 30.0, 3.0), vec![], 0.0, crate::osm::HighwayClass::Footway)
                .with_passage(true),
            // plain footway under building C
            RoadSurface::new(ring(40.0, -3.0, 50.0, 3.0), vec![], 0.0, crate::osm::HighwayClass::Footway),
        ];
        let idx = index_from_tile(
            vec![building(2.0), building(22.0), building(42.0)],
            surfaces,
            vec![],
        );
        assert!(!collides_at(&idx, V::new(5.0, 0.0), CAR_R, 0.0), "over vehicle road: dropped");
        assert!(!collides_at(&idx, V::new(25.0, 0.0), CAR_R, 0.0), "over building_passage: dropped");
        assert!(collides_at(&idx, V::new(45.0, 0.0), CAR_R, 0.0), "over plain footway: still blocks");
    }

    #[test]
    fn tree_on_footway_still_collides() {
        // the tree-on-surface ignore applies to VEHICLE surfaces only
        // (mapping errors); a tree standing on a footway remains a target
        let surfaces = vec![
            RoadSurface::new(ring(0.0, -3.0, 10.0, 3.0), vec![], 0.0, crate::osm::HighwayClass::Residential),
            RoadSurface::new(ring(20.0, -3.0, 30.0, 3.0), vec![], 0.0, crate::osm::HighwayClass::Footway),
        ];
        let tree = |x: f64| {
            Shape::point(
                Layer::Point,
                0.0,
                Style::solid(0.42, 0.54, 0.36),
                V::new(x, 0.0),
                1.5,
                PointKind::Tree,
            )
        };
        let idx = index_from_tile(vec![tree(5.0), tree(25.0)], surfaces, vec![]);
        assert!(!collides_at(&idx, V::new(5.0, 0.0), CAR_R, 0.0), "tree on vehicle road ignored");
        assert!(collides_at(&idx, V::new(25.0, 0.0), CAR_R, 0.0), "tree on footway collides");
    }

    #[test]
    fn steering_pivots_around_the_front_axle() {
        // at a standstill with steering held, the front axle stays fixed in
        // world space and the center orbits it (rotation center at the front
        // wheels, PIVOT_OFF ahead of the center)
        let idx = test_index();
        let mut car = Car {
            pos: V::new(0.0, 0.0),
            heading: 0.0, // front = +x
            speed: 0.0,
            layer: 0.0,
            steer_state: 0.0,
        };
        let front_axle = |c: &Car| c.pos + V::new(c.heading.cos(), c.heading.sin()) * PIVOT_OFF;
        let axle0 = front_axle(&car);
        let pos0 = car.pos;
        for _ in 0..30 {
            step_car(&idx, &mut car, 0.0, 1.0, false, 1.0 / 60.0);
            assert!(on_road(&idx, car.pos, car.layer), "stayed on the deck: {:?}", car.pos);
        }
        assert!(car.heading > 0.0, "steering turned the car");
        let axle1 = front_axle(&car);
        assert!(
            (axle1 - axle0).norm() < 1e-9,
            "front axle fixed in world space: {axle0:?} -> {axle1:?}"
        );
        assert!(
            (car.pos - pos0).norm() > 1e-6,
            "the center moved on its orbit around the front axle"
        );
        // the center orbits at exactly PIVOT_OFF from the axle
        assert!(
            ((car.pos - axle1).norm() - PIVOT_OFF).abs() < 1e-9,
            "center at PIVOT_OFF from the axle: {:?}",
            car.pos
        );
    }

    /// Index for the off-road tests: a layer-0 road strip ENDING at x=0 (src node
    /// 100), a connected layer-1 deck continuing east from x=0 over the road
    /// end AND the grass north of it (shares node 100 — like a road
    /// transitioning onto a bridge, where the lower way's surface ends at the
    /// transition), a layer-0 grass patch north of the road, and a layer-1
    /// ground patch far northwest.
    fn offroad_index() -> DriveIndex {
        let mut td = TileDrive::default();
        td.surfaces.push(DrivableSurface {
            ring: ring(-500.0, -3.0, 0.0, 3.0),
            holes: vec![],
            centerline: Vec::new(),
            class: crate::osm::HighwayClass::Other,
            osm_layer: 0.0,
            area: false,
            junction: false,
            labels: vec![],
            src_nodes: std::sync::Arc::from(vec![100]),
            maxspeed: None,
            vehicle: true,
            passage: false,
            surface_class: GroundSurface::Baseline,
            island: false,
        });
        td.surfaces.push(DrivableSurface {
            ring: ring(0.0, -3.0, 500.0, 20.0),
            holes: vec![],
            centerline: Vec::new(),
            class: crate::osm::HighwayClass::Other,
            osm_layer: 1.0,
            area: false,
            junction: false,
            labels: vec![],
            src_nodes: std::sync::Arc::from(vec![100]),
            maxspeed: None,
            vehicle: true,
            passage: false,
            surface_class: GroundSurface::Baseline,
            island: false,
        });
        td.grounds.push(GroundPatch {
            ring: ring(-500.0, 5.0, 500.0, 20.0),
            holes: vec![],
            osm_layer: 0.0,
            surface: GroundSurface::Grass,
            key: (0.0, 0.0),
        });
        td.grounds.push(GroundPatch {
            ring: ring(-500.0, 30.0, -10.0, 40.0),
            holes: vec![],
            osm_layer: 1.0,
            surface: GroundSurface::Baseline,
            key: (1000.0, 0.0),
        });
        let mut idx = DriveIndex::default();
        add_tile(&mut idx, TileKey { x: 0, y: 0 }, td);
        idx
    }

    #[test]
    fn offroad_driving_and_layer_rules() {
        let idx = offroad_index();
        // ground lookup is per layer
        assert_eq!(ground_at(&idx, V::new(-20.0, 10.0), 0.0), Some(GroundSurface::Grass));
        assert_eq!(ground_at(&idx, V::new(-20.0, 10.0), 1.0), None);
        assert_eq!(ground_at(&idx, V::new(-20.0, 35.0), 1.0), Some(GroundSurface::Baseline));
        assert_eq!(ground_at(&idx, V::new(0.0, 45.0), 0.0), None, "no ground");
        // drivable at layer 0: road and grass (mapped geometry only)
        assert!(drivable_at(&idx, V::new(-20.0, 0.0), 0.0), "road");
        assert!(drivable_at(&idx, V::new(-20.0, 10.0), 0.0), "grass");
        // no ground is a BARRIER at every layer
        assert!(!drivable_at(&idx, V::new(0.0, 45.0), 0.0), "no ground is a barrier");
        assert!(
            !drivable_at(&idx, V::new(-20.0, 35.0), 0.0),
            "no ground at layer 0 under the layer-1 patch is a barrier"
        );
        // at layer 1 only the deck and the layer-1 ground patch are drivable
        assert!(drivable_at(&idx, V::new(10.0, 10.0), 1.0), "deck over the grass");
        assert!(drivable_at(&idx, V::new(-20.0, 35.0), 1.0), "layer-1 ground patch");
        assert!(!drivable_at(&idx, V::new(-20.0, 10.0), 1.0), "grass is layer 0");
        assert!(!drivable_at(&idx, V::new(0.0, 45.0), 1.0), "no ground is a barrier");
        // negative layers (tunnels): only highway surfaces
        assert!(!drivable_at(&idx, V::new(0.0, 45.0), -1.0));
        assert!(!drivable_at(&idx, V::new(-20.0, 10.0), -1.0));

        // the barrier in practice: driving north off the road into the
        // unmapped strip between road (y<=3) and grass (y>=5) is blocked
        let mut car = Car {
            pos: V::new(-20.0, 0.0),
            heading: std::f64::consts::FRAC_PI_2,
            speed: 10.0,
            layer: 0.0,
            steer_state: 0.0,
        };
        for _ in 0..120 {
            step_car(&idx, &mut car, 1.0, 0.0, false, 1.0 / 60.0);
        }
        assert!(
            car.pos.y <= 3.0 + 1e-6,
            "blocked at the road edge by the no-ground barrier: {:?}",
            car.pos
        );
    }

    #[test]
    fn layer_changes_only_via_highways() {
        let idx = offroad_index();
        // on the road at layer 0, driving east into the connected deck
        // transitions up (shared src node 100)
        let mut car = Car {
            pos: V::new(-10.0, 0.0),
            heading: 0.0,
            speed: 10.0,
            layer: 0.0,
            steer_state: 0.0,
        };
        for _ in 0..60 {
            step_car(&idx, &mut car, 1.0, 0.0, false, 1.0 / 60.0);
        }
        assert_eq!(car.layer, 1.0, "transitioned onto the connected deck");
        assert!(car.pos.x > 0.0, "drove onto the deck: {:?}", car.pos);
        // on the grass at layer 0, driving east into the same deck area does
        // NOT change layer — no highway surface under the car; the car drives
        // under the deck at layer 0
        let mut car = Car {
            pos: V::new(-10.0, 10.0),
            heading: 0.0,
            speed: 10.0,
            layer: 0.0,
            steer_state: 0.0,
        };
        for _ in 0..60 {
            step_car(&idx, &mut car, 1.0, 0.0, false, 1.0 / 60.0);
        }
        assert_eq!(car.layer, 0.0, "no layer change from non-highway ground");
        assert!(car.pos.x > 0.0, "drove under the deck: {:?}", car.pos);
        // on the deck at layer 1, driving north past the deck edge (y=20) is
        // blocked — no layer-1 ground there
        let mut car = Car {
            pos: V::new(10.0, 15.0),
            heading: std::f64::consts::FRAC_PI_2,
            speed: 10.0,
            layer: 1.0,
            steer_state: 0.0,
        };
        for _ in 0..120 {
            step_car(&idx, &mut car, 1.0, 0.0, false, 1.0 / 60.0);
        }
        assert_eq!(car.layer, 1.0);
        assert!(car.pos.y <= 20.0 + 1e-6, "stayed on the deck: {:?}", car.pos);
    }

    #[test]
    fn surface_penalties_grass_sand_scrub() {
        let mut td = TileDrive::default();
        td.surfaces.push(DrivableSurface {
            ring: ring(-500.0, -3.0, 500.0, 3.0),
            holes: vec![],
            centerline: Vec::new(),
            class: crate::osm::HighwayClass::Other,
            osm_layer: 0.0,
            area: false,
            junction: false,
            labels: vec![],
            src_nodes: std::sync::Arc::from(&[][..]),
            maxspeed: None,
            vehicle: true,
            passage: false,
            surface_class: GroundSurface::Baseline,
            island: false,
        });
        td.grounds.push(GroundPatch {
            ring: ring(-500.0, 5.0, 0.0, 20.0),
            holes: vec![],
            osm_layer: 0.0,
            surface: GroundSurface::Grass,
            key: (0.0, 0.0),
        });
        td.grounds.push(GroundPatch {
            ring: ring(0.0, 5.0, 500.0, 20.0),
            holes: vec![],
            osm_layer: 0.0,
            surface: GroundSurface::Scrub,
            key: (0.0, 0.0),
        });
        td.grounds.push(GroundPatch {
            ring: ring(-500.0, 25.0, 500.0, 40.0),
            holes: vec![],
            osm_layer: 0.0,
            surface: GroundSurface::Sand,
            key: (0.0, 0.0),
        });
        td.grounds.push(GroundPatch {
            ring: ring(-500.0, 45.0, 0.0, 60.0),
            holes: vec![],
            osm_layer: 0.0,
            surface: GroundSurface::Dirt,
            key: (0.0, 0.0),
        });
        td.grounds.push(GroundPatch {
            ring: ring(0.0, 45.0, 500.0, 60.0),
            holes: vec![],
            osm_layer: 0.0,
            surface: GroundSurface::PavingStone,
            key: (0.0, 0.0),
        });
        td.grounds.push(GroundPatch {
            ring: ring(-500.0, 65.0, 500.0, 80.0),
            holes: vec![],
            osm_layer: 0.0,
            surface: GroundSurface::Sett,
            key: (0.0, 0.0),
        });
        let mut idx = DriveIndex::default();
        add_tile(&mut idx, TileKey { x: 0, y: 0 }, td);

        // factors: road and no ground baseline, grass/dirt/sett x0.5 accel, sand
        // x0.25, scrub x0.15 accel and x0.4 top speed, paving stone x0.8/x0.9
        assert_eq!(surface_factors(&idx, V::new(0.0, 0.0), 0.0), (1.0, 1.0), "road");
        assert_eq!(
            surface_factors(&idx, V::new(-20.0, 10.0), 0.0),
            (GroundSurface::Grass.accel_factor(), 1.0),
            "grass"
        );
        assert_eq!(
            surface_factors(&idx, V::new(-20.0, 50.0), 0.0),
            (GroundSurface::Dirt.accel_factor(), 1.0),
            "dirt"
        );
        assert_eq!(
            surface_factors(&idx, V::new(0.0, 30.0), 0.0),
            (
                GroundSurface::Sand.accel_factor(),
                GroundSurface::Sand.vmax_factor()
            ),
            "sand"
        );
        assert_eq!(
            surface_factors(&idx, V::new(20.0, 10.0), 0.0),
            (
                GroundSurface::Scrub.accel_factor(),
                GroundSurface::Scrub.vmax_factor()
            ),
            "scrub"
        );
        assert_eq!(
            surface_factors(&idx, V::new(20.0, 50.0), 0.0),
            (
                GroundSurface::PavingStone.accel_factor(),
                GroundSurface::PavingStone.vmax_factor()
            ),
            "paving stone"
        );
        assert_eq!(
            surface_factors(&idx, V::new(0.0, 70.0), 0.0),
            (GroundSurface::Sett.accel_factor(), 1.0),
            "sett"
        );
        assert_eq!(
            surface_factors(&idx, V::new(0.0, 90.0), 0.0),
            (1.0, 1.0),
            "no ground (unreachable fallback — no ground is a barrier)"
        );

        // acceleration on grass is halved vs the road, on sand quartered vs
        // the road (half of grass)
        let mut car_road = Car {
            pos: V::new(-400.0, 0.0),
            heading: 0.0,
            speed: 0.0,
            layer: 0.0,
            steer_state: 0.0,
        };
        let mut car_grass = Car {
            pos: V::new(-400.0, 10.0),
            heading: 0.0,
            speed: 0.0,
            layer: 0.0,
            steer_state: 0.0,
        };
        let mut car_sand = Car {
            pos: V::new(-400.0, 30.0),
            heading: 0.0,
            speed: 0.0,
            layer: 0.0,
            steer_state: 0.0,
        };
        let mut car_paving = Car {
            pos: V::new(400.0, 50.0),
            heading: 0.0,
            speed: 0.0,
            layer: 0.0,
            steer_state: 0.0,
        };
        let mut car_sett = Car {
            pos: V::new(-400.0, 70.0),
            heading: 0.0,
            speed: 0.0,
            layer: 0.0,
            steer_state: 0.0,
        };
        for _ in 0..60 {
            step_car(&idx, &mut car_road, 1.0, 0.0, false, 1.0 / 60.0);
            step_car(&idx, &mut car_grass, 1.0, 0.0, false, 1.0 / 60.0);
            step_car(&idx, &mut car_sand, 1.0, 0.0, false, 1.0 / 60.0);
            step_car(&idx, &mut car_paving, 1.0, 0.0, false, 1.0 / 60.0);
            step_car(&idx, &mut car_sett, 1.0, 0.0, false, 1.0 / 60.0);
        }
        assert!(
            car_road.speed > car_grass.speed * 1.9,
            "road {} vs grass {}",
            car_road.speed,
            car_grass.speed
        );
        assert!(
            car_grass.speed > car_sand.speed * 1.9,
            "grass {} vs sand {}",
            car_grass.speed,
            car_sand.speed
        );
        assert!(
            car_road.speed > car_paving.speed * 1.15,
            "road {} vs paving stone {} (accel x0.8)",
            car_road.speed,
            car_paving.speed
        );
        assert!(
            car_road.speed > car_sett.speed * 1.9,
            "road {} vs sett {} (accel x0.5, like grass)",
            car_road.speed,
            car_sett.speed
        );

        // entering scrub at full speed with full throttle: decays toward the
        // scrub cap instead of clamping instantly, and cannot hold above it
        let cap = VMAX * GroundSurface::Scrub.vmax_factor();
        let mut car = Car {
            pos: V::new(5.0, 10.0),
            heading: 0.0,
            speed: 30.0,
            layer: 0.0,
            steer_state: 0.0,
        };
        step_car(&idx, &mut car, 1.0, 0.0, false, 1.0 / 60.0);
        assert!(
            car.speed < 30.0 && car.speed > cap,
            "decays toward the cap, no instant clamp: {}",
            car.speed
        );
        for _ in 0..300 {
            step_car(&idx, &mut car, 1.0, 0.0, false, 1.0 / 60.0);
        }
        assert!(
            (car.speed - cap).abs() < 0.5,
            "settled at the scrub cap {}: {}",
            cap,
            car.speed
        );
    }

    #[test]
    fn blocked_rotation_slides_from_the_actual_position() {
        // Car at the north road edge, steering right (toward the edge): the
        // rotation arc swings the center off-road, so the full step and the
        // rotation-only step are both rejected. The slide must base on the
        // position the car actually occupies (old_pos) — sliding east along
        // the edge — not on the rejected rot_pos (which would keep the
        // off-road displacement and fail every slide, ending in a bump).
        let mut td = TileDrive::default();
        td.surfaces.push(DrivableSurface {
            ring: ring(-100.0, -3.0, 100.0, 3.0),
            holes: vec![],
            centerline: Vec::new(),
            class: crate::osm::HighwayClass::Other,
            osm_layer: 0.0,
            area: false,
            junction: false,
            labels: vec![],
            src_nodes: std::sync::Arc::from(&[][..]),
            maxspeed: None,
            vehicle: true,
            passage: false,
            surface_class: GroundSurface::Baseline,
            island: false,
        });
        let mut idx = DriveIndex::default();
        add_tile(&mut idx, TileKey { x: 0, y: 0 }, td);
        let mut car = Car {
            pos: V::new(0.0, 2.99),
            heading: 0.0,
            speed: 10.0,
            layer: 0.0,
            steer_state: -1.0, // full right, toward the north edge
        };
        step_car(&idx, &mut car, 1.0, -1.0, false, 1.0 / 60.0);
        assert!(
            car.pos.x > 0.0,
            "slid east along the edge instead of bumping: {:?}",
            car.pos
        );
        assert!(
            (car.pos.y - 2.99).abs() < 1e-9,
            "slide keeps the actual y, not the rejected rotation's: {:?}",
            car.pos
        );
        assert!(
            car.speed > 9.0,
            "no bump penalty on a successful slide: {}",
            car.speed
        );
    }

    #[test]
    fn baseline_speed_never_exceeds_vmax() {
        // Full throttle at VMAX on a baseline surface: the per-frame accel
        // overshoot is removed by the top-speed cap within the same step
        // (SURFACE_DECEL > ACCEL), so the post-cap speed — the one the
        // movement uses — never exceeds VMAX.
        let mut td = TileDrive::default();
        td.surfaces.push(DrivableSurface {
            ring: ring(-500.0, -3.0, 500.0, 3.0),
            holes: vec![],
            centerline: Vec::new(),
            class: crate::osm::HighwayClass::Other,
            osm_layer: 0.0,
            area: false,
            junction: false,
            labels: vec![],
            src_nodes: std::sync::Arc::from(&[][..]),
            maxspeed: None,
            vehicle: true,
            passage: false,
            surface_class: GroundSurface::Baseline,
            island: false,
        });
        let mut idx = DriveIndex::default();
        add_tile(&mut idx, TileKey { x: 0, y: 0 }, td);
        let mut car = Car {
            pos: V::new(-400.0, 0.0),
            heading: 0.0,
            speed: VMAX,
            layer: 0.0,
            steer_state: 0.0,
        };
        for _ in 0..120 {
            step_car(&idx, &mut car, 1.0, 0.0, false, 1.0 / 60.0);
            assert!(
                car.speed <= VMAX + 1e-9,
                "post-cap speed {} exceeds VMAX {}",
                car.speed,
                VMAX
            );
        }
    }

    #[test]
    fn traffic_island_drivable_with_sett_penalty() {
        let mut td = TileDrive::default();
        // extruded road
        td.surfaces.push(DrivableSurface {
            ring: ring(-50.0, -3.0, 50.0, 3.0),
            holes: vec![],
            centerline: Vec::new(),
            class: crate::osm::HighwayClass::Other,
            osm_layer: 0.0,
            area: false,
            junction: false,
            labels: vec![],
            src_nodes: std::sync::Arc::from(&[][..]),
            maxspeed: None,
            vehicle: true,
            passage: false,
            surface_class: GroundSurface::Baseline,
            island: false,
        });
        // junction deck over the road (area surface, baseline)
        td.surfaces.push(DrivableSurface {
            ring: ring(-50.0, -10.0, 50.0, 10.0),
            holes: vec![],
            centerline: Vec::new(),
            class: crate::osm::HighwayClass::Other,
            osm_layer: 0.0,
            area: true,
            junction: false,
            labels: vec![],
            src_nodes: std::sync::Arc::from(&[][..]),
            maxspeed: None,
            vehicle: true,
            passage: false,
            surface_class: GroundSurface::Baseline,
            island: false,
        });
        // traffic island inside both — sett class, wins all lookups
        td.surfaces.push(DrivableSurface {
            ring: ring(-10.0, -2.0, 10.0, 2.0),
            holes: vec![],
            centerline: Vec::new(),
            class: crate::osm::HighwayClass::Other,
            osm_layer: 0.0,
            area: true,
            junction: false,
            labels: vec![],
            src_nodes: std::sync::Arc::from(&[][..]),
            maxspeed: None,
            vehicle: false,
            passage: false,
            surface_class: GroundSurface::Sett,
            island: true,
        });
        let mut idx = DriveIndex::default();
        add_tile(&mut idx, TileKey { x: 0, y: 0 }, td);

        // the island wins over the deck and the road: drivable, and its sett
        // penalty applies where it covers them
        assert!(drivable_at(&idx, V::new(0.0, 0.0), 0.0), "island drivable");
        let s = surface_at(&idx, V::new(0.0, 0.0), 0.0).unwrap();
        assert!(s.island, "island wins the lookup");
        assert_eq!(
            surface_factors(&idx, V::new(0.0, 0.0), 0.0),
            (GroundSurface::Sett.accel_factor(), 1.0),
            "sett penalty on the island"
        );
        // outside the island the deck wins over the road (both baseline)
        let s = surface_at(&idx, V::new(30.0, 0.0), 0.0).unwrap();
        assert!(!s.island && s.area, "deck wins over the road");
        assert_eq!(surface_factors(&idx, V::new(30.0, 0.0), 0.0), (1.0, 1.0));

        // acceleration on the island is halved vs the road (sett x0.5)
        let mut car_road = Car {
            pos: V::new(-40.0, 0.0),
            heading: 0.0,
            speed: 0.0,
            layer: 0.0,
            steer_state: 0.0,
        };
        let mut car_island = Car {
            pos: V::new(0.0, 0.0),
            heading: 0.0,
            speed: 0.0,
            layer: 0.0,
            steer_state: 0.0,
        };
        for _ in 0..60 {
            step_car(&idx, &mut car_road, 1.0, 0.0, false, 1.0 / 60.0);
            step_car(&idx, &mut car_island, 1.0, 0.0, false, 1.0 / 60.0);
        }
        assert!(
            car_road.speed > car_island.speed * 1.9,
            "road {} vs island {}",
            car_road.speed,
            car_island.speed
        );
    }

    #[test]
    fn kerb_crossing_brakes_and_deflects() {
        let mut td = TileDrive::default();
        td.surfaces.push(DrivableSurface {
            ring: ring(-50.0, -3.0, 50.0, 3.0),
            holes: vec![],
            centerline: Vec::new(),
            class: crate::osm::HighwayClass::Other,
            osm_layer: 0.0,
            area: false,
            junction: false,
            labels: vec![],
            src_nodes: std::sync::Arc::from(&[][..]),
            maxspeed: None,
            vehicle: true,
            passage: false,
            surface_class: GroundSurface::Baseline,
            island: false,
        });
        // kerb line across the road at x=0 (running north-south)
        td.kerbs.push(KerbSeg {
            a: V::new(0.0, -5.0),
            b: V::new(0.0, 5.0),
            osm_layer: 0.0,
        });
        let mut idx = DriveIndex::default();
        add_tile(&mut idx, TileKey { x: 0, y: 0 }, td);

        // perpendicular crossing at speed: brakes (x KERB_SLOW) and deflects
        // toward the kerb direction, bounded by KERB_STEER_MAX
        let mut car = Car {
            pos: V::new(-0.05, 0.0),
            heading: 0.0,
            speed: 10.0,
            layer: 0.0,
            steer_state: 0.0,
        };
        step_car(&idx, &mut car, 0.0, 0.0, false, 0.02);
        let expected = (10.0 - COAST * 0.02) * KERB_SLOW;
        assert!(
            (car.speed - expected).abs() < 1e-9,
            "kerb brakes: {} vs {}",
            car.speed,
            expected
        );
        assert!(car.heading > 0.0, "deflected toward the kerb: {}", car.heading);
        assert!(
            car.heading <= KERB_STEER_MAX,
            "deflection bounded: {}",
            car.heading
        );

        // shallow crossing: brakes and deflects less than a perpendicular hit
        // — both scale with |sin| of the crossing angle
        let heading = 1.0f64.atan2(0.3); // direction (0.3, 1): mostly along the kerb
        let mut car_shallow = Car {
            pos: V::new(-0.03, -2.0),
            heading,
            speed: 10.0,
            layer: 0.0,
            steer_state: 0.0,
        };
        step_car(&idx, &mut car_shallow, 0.0, 0.0, false, 0.02);
        let coast_only = 10.0 - COAST * 0.02;
        let perp = heading.cos().abs(); // |sin| against the north-south kerb
        let expected_shallow = coast_only * (1.0 - (1.0 - KERB_SLOW) * perp);
        assert!(
            (car_shallow.speed - expected_shallow).abs() < 1e-6,
            "shallow crossing brakes by the angle-scaled amount: {} vs {}",
            car_shallow.speed,
            expected_shallow
        );
        assert!(
            car_shallow.speed > coast_only * KERB_SLOW,
            "less braking than a perpendicular hit: {}",
            car_shallow.speed
        );
        assert!(
            car_shallow.speed < coast_only,
            "still brakes at all: {}",
            car_shallow.speed
        );
        assert!(
            car_shallow.heading > heading,
            "deflected toward the kerb direction: {} vs {}",
            car_shallow.heading,
            heading
        );

        // driving along the kerb line (collinear): no effect at all
        let mut car2 = Car {
            pos: V::new(0.0, -2.0),
            heading: std::f64::consts::FRAC_PI_2,
            speed: 5.0,
            layer: 0.0,
            steer_state: 0.0,
        };
        step_car(&idx, &mut car2, 0.0, 0.0, false, 0.02);
        let expected2 = 5.0 - COAST * 0.02;
        assert!(
            (car2.speed - expected2).abs() < 1e-9,
            "no kerb effect when driving along it: {} vs {}",
            car2.speed,
            expected2
        );
        assert!(
            (car2.heading - std::f64::consts::FRAC_PI_2).abs() < 1e-9,
            "heading unchanged: {}",
            car2.heading
        );

        // a kerb of another layer has no effect
        let mut td = TileDrive::default();
        td.surfaces.push(DrivableSurface {
            ring: ring(-50.0, -3.0, 50.0, 3.0),
            holes: vec![],
            centerline: Vec::new(),
            class: crate::osm::HighwayClass::Other,
            osm_layer: 0.0,
            area: false,
            junction: false,
            labels: vec![],
            src_nodes: std::sync::Arc::from(&[][..]),
            maxspeed: None,
            vehicle: true,
            passage: false,
            surface_class: GroundSurface::Baseline,
            island: false,
        });
        td.kerbs.push(KerbSeg {
            a: V::new(0.0, -5.0),
            b: V::new(0.0, 5.0),
            osm_layer: 1.0,
        });
        let mut idx = DriveIndex::default();
        add_tile(&mut idx, TileKey { x: 0, y: 0 }, td);
        let mut car3 = Car {
            pos: V::new(-0.05, 0.0),
            heading: 0.0,
            speed: 10.0,
            layer: 0.0,
            steer_state: 0.0,
        };
        step_car(&idx, &mut car3, 0.0, 0.0, false, 0.02);
        assert!(
            (car3.speed - (10.0 - COAST * 0.02)).abs() < 1e-9,
            "other-layer kerb ignored: {}",
            car3.speed
        );
        assert!(car3.heading.abs() < 1e-9, "no deflection: {}", car3.heading);
    }

    #[test]
    fn free_driving_crosses_layer_change_along_road() {
        let idx = test_index();
        let mut car = Car {
            pos: V::new(-10.0, 0.0),
            heading: 0.0, // east along the road
            speed: 0.0,
            layer: 0.0,
            steer_state: 0.0,
        };
        // accelerate east across the layer change at x=20 (connected via the
        // road); the strip ends at x=50, so the car stops there
        for i in 0..1200 {
            step_car(&idx, &mut car, 1.0, 0.0, false, 1.0 / 60.0);
            assert!(on_road(&idx, car.pos, car.layer), "left the road at step {i}: {:?}", car.pos);
            assert!(
                !collides_at(&idx, car.pos, CAR_R, car.layer),
                "collision at step {i}: {:?}",
                car.pos
            );
        }
        assert_eq!(car.layer, 1.0, "crossed onto the layer-1 continuation");
        assert!(car.pos.x > 40.0, "drove along the layer-1 strip: {:?}", car.pos);
        assert!(car.pos.x <= 50.0 + 1e-6, "stopped at the end of the surface: {:?}", car.pos);
        // steer hard left (north) from the layer-1 strip: clamped at its edge
        car.pos = V::new(40.0, 0.0);
        car.heading = 0.0;
        for _ in 0..600 {
            step_car(&idx, &mut car, 1.0, 1.0, false, 1.0 / 60.0);
            assert!(on_road(&idx, car.pos, car.layer), "left the road at {:?}", car.pos);
        }
        assert!(car.pos.y <= 3.0 + 1e-6, "crossed the road edge: {:?}", car.pos);
        assert!(car.heading > 0.0, "steering turned the car: {}", car.heading);
    }

    #[test]
    fn driving_under_overlapping_deck_stays_on_own_layer() {
        // the layer-1 "Bruecke" deck (y in [10,20]) overlaps nothing here, so
        // build the overlap case directly: put the car on the layer-0 strip
        // under a layer-1 deck and check it does NOT switch layers
        let mut idx = test_index();
        let mut td = TileDrive::default();
        td.surfaces.push(DrivableSurface {
            ring: ring(-50.0, -3.0, 50.0, 3.0),
            holes: vec![],
            centerline: Vec::new(),
            class: crate::osm::HighwayClass::Other,
            osm_layer: 1.0, // deck directly over the layer-0 strip
            area: false,
            junction: false,
            labels: vec!["Flyover".to_string()],
            src_nodes: std::sync::Arc::from(&[][..]),
            maxspeed: None,
            vehicle: true,
            passage: false,
            surface_class: GroundSurface::Baseline,
            island: false,
        });
        add_tile(&mut idx, TileKey { x: 5, y: 5 }, td);
        let mut car = Car {
            pos: V::new(-15.0, 0.0),
            heading: 0.0,
            speed: 10.0,
            layer: 0.0,
            steer_state: 0.0,
        };
        // 0.5 s: drives ~5 m, staying under the overlapping deck (and away from
        // the legitimate layer change at x=20)
        for _ in 0..30 {
            step_car(&idx, &mut car, 1.0, 0.0, false, 1.0 / 60.0);
        }
        assert_eq!(car.layer, 0.0, "must stay below the overlapping deck");
        assert!(car.pos.x > -12.0, "kept driving on layer 0: {:?}", car.pos);
    }

    #[test]
    fn placement_picks_nearest_surface() {
        let idx = test_index();
        let o = (0.0, 0.0);
        let car = place_car(&idx, o, V::new(5.0, 1.0)).unwrap();
        assert!(on_road(&idx, car.pos, car.layer));
        assert_eq!(car.layer, 0.0);
        assert!(car.heading.abs() < 1e-9 || (car.heading.abs() - std::f64::consts::PI).abs() < 1e-9,
            "heading along the road: {}", car.heading);
        // near the layer-1 continuation: placed on layer 1
        let car = place_car(&idx, o, V::new(30.0, 0.5)).unwrap();
        assert_eq!(car.layer, 1.0);
        assert!(on_road(&idx, car.pos, car.layer));
        assert_eq!(
            labels_at(&idx, car.pos, car.layer),
            (vec!["Anschluss".to_string()], false)
        );
        // near the junction deck only: placed inside the deck
        let car = place_car(&idx, o, V::new(0.0, 8.0)).unwrap();
        assert!(on_road(&idx, car.pos, car.layer));
        assert_eq!(
            labels_at(&idx, car.pos, car.layer),
            (vec!["A".to_string(), "B".to_string()], true)
        );
    }

    #[test]
    fn ingest_tile_maps_surfaces_and_obstacles() {
        // build a ProcessedTile by hand: one vehicle road surface with name/ref
        // labels, one footway area (drivable since non-vehicle highways are
        // drive-over-able), a building poly, a tree point, a bollard point,
        // a manhole point and kerb/fence quads; all tile-local,
        // tile origin == app origin -> coordinates unchanged
        let road_ring = ring(-50.0, -3.0, 50.0, 3.0);
        let surfaces = vec![
            RoadSurface::new(road_ring.clone(), vec![], 0.0, crate::osm::HighwayClass::Residential)
                .with_labels(vec!["Hauptstrasse".to_string(), "B 96".to_string()])
                .with_maxspeed(Some(50.0)),
            RoadSurface::new(ring(-5.0, 5.0, 5.0, 12.0), vec![], 0.0, crate::osm::HighwayClass::Footway)
                .with_area_idx(Some(0)),
            // a junction area deck (area:highway + junction tag)
            RoadSurface::new(ring(60.0, 60.0, 70.0, 70.0), vec![], 0.0, crate::osm::HighwayClass::Residential)
                .with_area_idx(Some(1))
                .with_labels(vec!["Kreuzung".to_string()])
                .with_junction(true),
        ];
        let shapes = vec![
            // a building OVERLAPPING the road (strictly inside the strip):
            // dropped as obstacle (the renderer draws it transparent over
            // the road)
            Shape::poly(
                Layer::Building,
                0.0,
                Style::solid(0.6, 0.6, 0.6),
                ring(27.0, -2.0, 33.0, 2.0),
                vec![],
            ),
            // a building beside the road: hard obstacle
            Shape::poly(
                Layer::Building,
                0.0,
                Style::solid(0.6, 0.6, 0.6),
                ring(36.0, 5.0, 42.0, 8.0),
                vec![],
            )
            .with_meta(ShapeMeta {
                labels: vec!["Schule".to_string()],
                type_tag: "building=yes".to_string(),
                osm_id: 4242,
                ..ShapeMeta::default()
            }),
            // a tree point beside the road: collision target
            Shape::point(
                Layer::Point,
                0.0,
                Style::solid(0.42, 0.54, 0.36),
                V::new(20.0, 5.0),
                1.5,
                PointKind::Tree,
            ),
            // a bollard point: collision target
            Shape::point(
                Layer::Point,
                0.0,
                Style::solid(0.72, 0.48, 0.42),
                V::new(23.5, 5.0),
                0.3,
                PointKind::Bollard,
            ),
            // a manhole point: NOT a collision target (flat cover)
            Shape::point(
                Layer::Point,
                0.0,
                Style::solid(0.25, 0.25, 0.27),
                V::new(25.0, 5.0),
                0.3,
                PointKind::Manhole,
            ),
            // a kerb strip along the road edge: NOT a collision target
            Shape::quads(
                Layer::Kerb,
                0.0,
                Style::solid(0.5, 0.5, 0.5),
                vec![[
                    V::new(-50.0, 3.15),
                    V::new(50.0, 3.15),
                    V::new(50.0, 3.25),
                    V::new(-50.0, 3.25),
                ]],
            ),
            // a fence across the road at x=45: hard target
            Shape::quads(
                Layer::Fence,
                0.0,
                Style::solid(0.1, 0.1, 0.1),
                vec![[
                    V::new(45.0, -3.0),
                    V::new(45.0, 3.0),
                    V::new(45.1, 3.0),
                    V::new(45.1, -3.0),
                ]],
            ),
        ];
        let tile = ProcessedTile {
            key: TileKey { x: 1, y: 2 },
            shapes,
            stats: Default::default(),
            road_surfaces: surfaces,
            bridge_groups: vec![],
            building_parts: vec![],
            fences: vec![],
            debug_area_claims: vec![],
            debug_area_links: vec![],
        };
        let mut idx = DriveIndex::default();
        ingest_tile(&mut idx, &tile, (1000.0, 2000.0));
        // tile-local coords equal app-origin-relative coords here (tile origin
        // == app origin)
        assert!(on_road(&idx, V::new(0.0, 0.0), 0.0));
        // iso-drive-mode lookup: the road surface's name+ref labels, no junction
        assert_eq!(
            labels_at(&idx, V::new(0.0, 0.0), 0.0),
            (vec!["Hauptstrasse".to_string(), "B 96".to_string()], false)
        );
        // the footway area surface is drivable too (non-vehicle highways are
        // drive-over-able), but it carries no labels of its own
        assert!(on_road(&idx, V::new(0.0, 8.0), 0.0));
        assert!(collides_at(&idx, V::new(20.0, 5.0), CAR_R, 0.0), "tree point");
        assert!(collides_at(&idx, V::new(23.5, 5.0), CAR_R, 0.0), "bollard point");
        assert!(!collides_at(&idx, V::new(25.0, 5.0), CAR_R, 0.0), "manhole is not a target");
        assert!(!collides_at(&idx, V::new(30.0, 0.0), CAR_R, 0.0), "building over road is dropped");
        assert!(collides_at(&idx, V::new(39.0, 6.5), CAR_R, 0.0), "building beside the road");
        assert!(collides_at(&idx, V::new(45.0, 0.0), CAR_R, 0.0), "fence quad");
        assert!(!collides_at(&idx, V::new(0.0, 3.2), CAR_R, 0.0), "kerb is not a target");
        // the junction area deck carries its junction flag through the pipeline
        let (labels, junction) = labels_at(&idx, V::new(65.0, 65.0), 0.0);
        assert_eq!(labels, vec!["Kreuzung".to_string()]);
        assert!(junction);
        // the highlighted object's display metadata flows from the shape into
        // the occluder index (the explore overlay reads it from there)
        let (_, o) = topmost_occluder_at(&idx, V::new(39.0, 6.5)).unwrap();
        assert_eq!(o.meta.osm_id, 4242);
        assert_eq!(o.meta.labels, vec!["Schule".to_string()]);
        assert_eq!(o.meta.type_tag, "building=yes");
    }

    #[test]
    fn kerbs_are_passable_everywhere() {
        // Kerbs are NOT collision targets anywhere — cars drive over them,
        // including on bridge decks (the drivable-surface clamp keeps the
        // car on the road/footway geometry; on a bridge deck the virtual
        // bridge surface ends at the bridge polygon, so the car cannot
        // leave the deck). Only fences (and point features) block.
        let surfaces = vec![
            RoadSurface::new(
                ring(-50.0, -3.0, 50.0, 3.0),
                vec![],
                1.0,
                crate::osm::HighwayClass::Secondary,
            ),
            RoadSurface::new(
                ring(-50.0, -3.0, 50.0, 3.0),
                vec![],
                0.0,
                crate::osm::HighwayClass::Secondary,
            ),
        ];
        // deck-edge kerb along y=3.2 at layer 1, inside a bridge group
        let mut deck_kerb = Shape::quads(
            Layer::Kerb,
            1000.0,
            Style::solid(0.5, 0.5, 0.5),
            vec![[
                V::new(-50.0, 3.15),
                V::new(50.0, 3.15),
                V::new(50.0, 3.25),
                V::new(-50.0, 3.25),
            ]],
        );
        deck_kerb.bridge_group = Some(396510718);
        // the same kerb at ground level, no bridge group
        let ground_kerb = Shape::quads(
            Layer::Kerb,
            0.0,
            Style::solid(0.5, 0.5, 0.5),
            vec![[
                V::new(-50.0, -3.25),
                V::new(50.0, -3.25),
                V::new(50.0, -3.15),
                V::new(-50.0, -3.15),
            ]],
        );
        let tile = ProcessedTile {
            key: TileKey { x: 1, y: 2 },
            shapes: vec![deck_kerb, ground_kerb],
            stats: Default::default(),
            road_surfaces: surfaces,
            bridge_groups: vec![],
            building_parts: vec![],
            fences: vec![],
            debug_area_claims: vec![],
            debug_area_links: vec![],
        };
        let mut idx = DriveIndex::default();
        ingest_tile(&mut idx, &tile, (1000.0, 2000.0));
        // tile-local coords equal app-origin-relative coords here
        assert!(
            !collides_at(&idx, V::new(0.0, 3.2), CAR_R, 1.0),
            "bridge-deck kerb is passable at its own layer"
        );
        assert!(
            !collides_at(&idx, V::new(0.0, 3.2), CAR_R, 0.0),
            "bridge-deck kerb must not block other layers (driving below)"
        );
        assert!(
            !collides_at(&idx, V::new(0.0, -3.2), CAR_R, 0.0),
            "ground kerb is passable"
        );
        assert!(
            !collides_at(&idx, V::new(0.0, -3.2), CAR_R, 1.0),
            "ground kerb must not block the deck layer"
        );
    }

    #[test]
    fn clipped_fence_fan_triangles_collide_as_their_own_geometry() {
        // Emit-time tile clipping cuts boundary-crossing fence quads into
        // degenerate fan triangles [a, b, c, c] (process::tileclip). Deriving
        // the collision segment from assumed ribbon corners (edge midpoints,
        // half the q0-q3 distance as radius) gave those triangles phantom
        // multi-meter radii — a wall across the road (found on way 24223515
        // at node 10536253206 in the Berlin extract). Collision must follow
        // the quad's actual geometry.
        let surfaces = vec![RoadSurface::new(
            ring(-50.0, -3.0, 50.0, 3.0),
            vec![],
            0.0,
            crate::osm::HighwayClass::Residential,
        )];
        // a ~0.1 m wide fence piece along x≈8, cut at a tile boundary at y=0:
        // the piece below the boundary as two fan triangles
        let shapes = vec![Shape::quads(
            Layer::Fence,
            0.0,
            Style::solid(0.1, 0.1, 0.1),
            vec![
                [
                    V::new(8.0, -10.0),
                    V::new(8.05, 0.0),
                    V::new(8.1, 0.0),
                    V::new(8.1, 0.0),
                ],
                [
                    V::new(8.0, -10.0),
                    V::new(8.1, 0.0),
                    V::new(8.15, -10.0),
                    V::new(8.15, -10.0),
                ],
            ],
        )];
        let tile = ProcessedTile {
            key: TileKey { x: 1, y: 2 },
            shapes,
            stats: Default::default(),
            road_surfaces: surfaces,
            bridge_groups: vec![],
            building_parts: vec![],
            fences: vec![],
            debug_area_claims: vec![],
            debug_area_links: vec![],
        };
        let mut idx = DriveIndex::default();
        ingest_tile(&mut idx, &tile, (1000.0, 2000.0));
        // on the fence piece itself: hard target
        assert!(collides_at(&idx, V::new(8.05, -3.0), CAR_R, 0.0));
        // beside the piece: no phantom radius (the old derivation gave these
        // triangles a ~5 m radius, blocking the whole road)
        assert!(!collides_at(&idx, V::new(6.0, -2.0), CAR_R, 0.0));
        assert!(!collides_at(&idx, V::new(4.0, -2.0), CAR_R, 0.0));
        // the car drives past the fence line along the road
        let mut car = Car {
            pos: V::new(-10.0, 1.5),
            heading: 0.0,
            speed: 0.0,
            layer: 0.0,
            steer_state: 0.0,
        };
        for i in 0..600 {
            step_car(&idx, &mut car, 1.0, 0.0, false, 1.0 / 60.0);
            assert!(
                drivable_at(&idx, car.pos, car.layer),
                "left drivable ground at step {i}: {:?}",
                car.pos
            );
            assert!(
                !collides_at(&idx, car.pos, CAR_R, car.layer),
                "collision at step {i}: {:?}",
                car.pos
            );
        }
        assert!(
            car.pos.x > 12.0,
            "drove past the fence line: {:?}",
            car.pos
        );
        // at the road end (x=50) the no-ground barrier stops the car
        assert!(
            car.pos.x <= 50.0 + 1e-6,
            "stopped at the road end by the no-ground barrier: {:?}",
            car.pos
        );
    }

    #[test]
    fn overlay_text_is_shared_by_both_modes() {
        // iso drive mode (street line only) and explore mode (street line + type
        // + OSM ID) build their text through the same implementation
        let labels = vec!["Hauptstrasse".to_string(), "B 96".to_string()];
        assert_eq!(
            overlay_text(&labels, false, &[], 200),
            "Hauptstrasse  ·  B 96"
        );
        assert_eq!(
            overlay_text(
                &labels,
                false,
                &["highway=residential".to_string(), "way/123".to_string()],
                200
            ),
            "Hauptstrasse  ·  B 96\nhighway=residential\nway/123"
        );
        // in a junction both modes prefix the street line with "Junction:"
        // and join the names with "/"
        assert_eq!(
            overlay_text(&labels, true, &[], 200),
            "Junction: Hauptstrasse/B 96"
        );
        assert_eq!(
            overlay_text(&labels, true, &["way/123".to_string()], 200),
            "Junction: Hauptstrasse/B 96\nway/123"
        );
        // an unnamed junction still shows the prefix
        assert_eq!(overlay_text(&[], true, &[], 200), "Junction:");
        // extra lines are appended verbatim — explore mode puts a margin
        // line between the street name and the type/OSM ID block
        assert_eq!(
            overlay_text(
                &labels,
                false,
                &[
                    String::new(),
                    "highway=residential".to_string(),
                    "way/123".to_string()
                ],
                200
            ),
            "Hauptstrasse  ·  B 96\n\nhighway=residential\nway/123"
        );
        // empty labels leave only the extras
        assert_eq!(
            overlay_text(&[], false, &["highway=residential".to_string()], 200),
            "highway=residential"
        );
        assert_eq!(overlay_text(&[], false, &[], 200), "");
    }

    #[test]
    fn wrap_text_never_breaks_a_nonbreaking_ref() {
        // regular spaces wrap mid-ref (names should wrap this way); the
        // U+00A0 that labels_of writes into ref values keeps the ref atomic
        assert_eq!(wrap_text("A 103", 4, 5), "A\n103");
        assert_eq!(wrap_text("A\u{a0}103", 4, 5), "A\u{a0}103");
        // and the line breaks at the label separator instead
        assert_eq!(
            wrap_text("Hauptstrasse  ·  A\u{a0}103", 12, 5),
            "Hauptstrasse\n·  A\u{a0}103"
        );
    }

    #[test]
    fn wrap_text_wraps_and_truncates() {
        assert_eq!(wrap_text("hello world foo", 8, 3), "hello\nworld\nfoo");
        assert_eq!(wrap_text("a b c d e f", 4, 2), "a b\nc d\n…");
        // a single long word is kept on its own line even if too long
        assert_eq!(wrap_text("verylongword x", 5, 3), "verylongword\nx");
        assert_eq!(wrap_text("short", 10, 2), "short");
    }

    #[test]
    fn wrap_text_counts_chars_not_bytes() {
        // ß is 2 bytes in UTF-8 but 1 char: "ab ß" is 4 chars and fits in 4
        assert_eq!(wrap_text("ab ß c", 4, 2), "ab ß\nc");
        // Cyrillic: 2 bytes per char — "ЖЖ a" is 4 chars and fits in 4
        // (byte counting would wrap after "ЖЖ")
        assert_eq!(wrap_text("ЖЖ a b c", 4, 2), "ЖЖ a\nb c");
        // a multibyte word longer than the limit still gets its own line
        assert_eq!(wrap_text("Straßenverkehr x", 6, 2), "Straßenverkehr\nx");
    }

    #[test]
    fn nav_font_parses() {
        assert!(Font::try_from_bytes(nav_font_bytes().to_vec()).is_ok());
    }

    #[test]
    fn mode_buttons_form_a_row_left_of_the_compass() {
        let win = UVec2::new(1280, 800);
        let (_, compass) = ui_rects(win, 1.0);
        let strip = mode_strip_rect(win, 1.0);
        let btns = mode_button_rects(win, 1.0);
        // the strip sits directly left of the compass, vertically centered on
        // it, and is smaller than the compass
        assert_eq!(strip.0 + strip.2 + MARGIN, compass.0);
        assert_eq!(strip.1, compass.1 + (compass.3 - strip.3) / 2);
        assert_eq!(strip.3, (compass.3 as f64 * BUTTON_REL).round() as u32);
        assert!(strip.3 < compass.3, "smaller than the compass");
        // three equal square buttons filling the strip height, equal gaps
        for b in btns {
            assert_eq!(b.2, b.3, "buttons are square");
            assert_eq!(b.2, strip.3, "buttons fill the strip height");
            assert_eq!(b.1, strip.1);
            assert!(b.0 >= strip.0 && b.0 + b.2 <= strip.0 + strip.2, "inside the strip");
        }
        assert!(
            btns[0].0 < btns[1].0 && btns[1].0 < btns[2].0,
            "left to right"
        );
        let gap0 = btns[1].0 - (btns[0].0 + btns[0].2);
        let gap1 = btns[2].0 - (btns[1].0 + btns[1].2);
        assert_eq!(gap0, gap1, "equal gaps between the buttons");
        assert!(gap0 > 0, "buttons do not touch");
        // mode <-> button index roundtrip
        for (i, m) in [Mode::Browse, Mode::Explore, Mode::Iso].iter().enumerate()
        {
            assert_eq!(m.button_index(), i);
            assert_eq!(Mode::from_button_index(i), *m);
        }
    }

    #[test]
    fn hint_panel_sits_in_the_lower_left_corner() {
        let win = UVec2::new(1280, 800);
        let hint = hint_rect(win, 1.0);
        assert_eq!(hint.0, MARGIN, "at the left margin");
        assert_eq!(hint.1 + hint.3, 800 - MARGIN, "bottom edge at the margin");
        assert_eq!(hint.2, HINT_W as u32);
        assert_eq!(hint.3, HINT_H as u32);
        // HiDPI: logical sizes and margins scale with the scale_factor
        let hint2 = hint_rect(win, 2.0);
        assert_eq!(hint2.0, 2 * MARGIN);
        assert_eq!(hint2.2, (HINT_W * 2.0) as u32);
        assert_eq!(hint2.3, (HINT_H * 2.0) as u32);
        // a tiny window clamps the panel instead of underflowing
        let small = hint_rect(UVec2::new(100, 60), 1.0);
        assert!(small.2 <= 100 - 2 * MARGIN);
        assert!(small.1 + small.3 <= 60 - MARGIN);
    }

    #[test]
    fn fps_panel_sits_directly_below_the_compass() {
        let win = UVec2::new(1280, 800);
        let (_, compass) = ui_rects(win, 1.0);
        let fps = fps_rect(win, 1.0);
        assert_eq!(
            fps.1,
            compass.1 + compass.3 + MARGIN,
            "directly below the compass with the margin gap"
        );
        assert_eq!(
            fps.0 + fps.2,
            compass.0 + compass.2,
            "right-aligned with the compass"
        );
        assert_eq!(fps.2, FPS_W as u32);
        assert_eq!(fps.3, FPS_H as u32);
        // HiDPI scaling
        let (_, compass2) = ui_rects(win, 2.0);
        let fps2 = fps_rect(win, 2.0);
        assert_eq!(fps2.1, compass2.1 + compass2.3 + 2 * MARGIN);
        assert_eq!(fps2.0 + fps2.2, compass2.0 + compass2.2);
    }

    #[test]
    fn cursor_icon_triangulates_to_the_arrow_area() {
        let m = cursor_icon_mesh();
        let pos = m
            .attribute(Mesh::ATTRIBUTE_POSITION)
            .unwrap()
            .as_float3()
            .unwrap();
        assert_eq!(pos.len(), 7, "one vertex per arrow corner");
        let indices = m.indices().unwrap();
        assert_eq!(indices.len(), 5 * 3, "a 7-gon triangulates to 5 triangles");
        // the triangle area sum matches the polygon's shoelace area
        let shoelace: f64 = (0..7)
            .map(|i| {
                let a = pos[i];
                let b = pos[(i + 1) % 7];
                a[0] as f64 * b[1] as f64 - b[0] as f64 * a[1] as f64
            })
            .sum();
        let idx: Vec<usize> = indices.iter().collect();
        let tri_area: f64 = idx
            .chunks(3)
            .map(|t| {
                let (a, b, c) = (pos[t[0]], pos[t[1]], pos[t[2]]);
                ((b[0] - a[0]) as f64 * (c[1] - a[1]) as f64
                    - (c[0] - a[0]) as f64 * (b[1] - a[1]) as f64)
                    / 2.0
            })
            .sum();
        assert!((tri_area - shoelace.abs() / 2.0).abs() < 1e-3, "area {tri_area} vs {shoelace}");
    }

    #[test]
    fn rounded_rect_mesh_cuts_the_corners() {
        let (w, h, r) = (STRIP_NOMINAL_W, BUTTON_NOMINAL, STRIP_CORNER_R);
        let m = rounded_rect_mesh(w, h, r);
        let pos = m
            .attribute(Mesh::ATTRIBUTE_POSITION)
            .unwrap()
            .as_float3()
            .unwrap();
        // 4 corner arcs of 9 points each (the repeated closing point is deduped)
        assert_eq!(pos.len(), 4 * 9);
        for p in pos {
            // all vertices inside the rect ...
            assert!(p[0].abs() <= w as f32 / 2.0 + 1e-4 && p[1].abs() <= h as f32 / 2.0 + 1e-4);
            // ... and no vertex sits in a sharp corner
            assert!(
                !(p[0].abs() > w as f32 / 2.0 - 0.01 && p[1].abs() > h as f32 / 2.0 - 0.01),
                "sharp corner vertex: {p:?}"
            );
        }
        // area = rect minus the four corner cutouts: w*h - (4 - pi) * r^2
        // (the chord-arc polygon is slightly smaller; tolerance covers that)
        let idx: Vec<usize> = m.indices().unwrap().iter().collect();
        let area: f64 = idx
            .chunks(3)
            .map(|t| {
                let (a, b, c) = (pos[t[0]], pos[t[1]], pos[t[2]]);
                ((b[0] - a[0]) as f64 * (c[1] - a[1]) as f64
                    - (c[0] - a[0]) as f64 * (b[1] - a[1]) as f64)
                    / 2.0
            })
            .sum();
        let expected = w * h - (4.0 - std::f64::consts::PI) * r * r;
        assert!((area - expected).abs() < 5.0, "area {area} vs {expected}");
    }

    #[test]
    fn map_icon_has_three_panels_and_a_route() {
        let parts = map_icon_parts();
        assert_eq!(parts.len(), 4, "three panels + the route line");
        for (quads, _) in &parts[..3] {
            assert_eq!(quads.len(), 1, "one quad per panel");
        }
        assert!(!parts[3].0.is_empty(), "the route ribbon has quads");
    }

    #[test]
    fn angle_diff_wraps() {
        use std::f64::consts::{PI, TAU};
        assert!((angle_diff(0.1, TAU - 0.1) - 0.2).abs() < 1e-12);
        assert!((angle_diff(-PI + 0.1, PI - 0.1) - 0.2).abs() < 1e-12);
        assert!((angle_diff(1.0, 1.0)).abs() < 1e-12);
    }

    #[test]
    fn brake_lights_follow_the_brake_input() {
        // foot brake (down arrow) while rolling forward: on
        assert!(brake_lights_on(-1.0, false, 5.0));
        // handbrake (space): on at any speed, even at standstill
        assert!(brake_lights_on(0.0, true, 0.0));
        assert!(brake_lights_on(0.0, true, -3.0));
        assert!(brake_lights_on(1.0, true, 5.0));
        // coasting or accelerating: off
        assert!(!brake_lights_on(0.0, false, 5.0));
        assert!(!brake_lights_on(1.0, false, 5.0));
        // down arrow at standstill or while reversing: off (the car
        // reverses, it is not braking)
        assert!(!brake_lights_on(-1.0, false, 0.0));
        assert!(!brake_lights_on(-1.0, false, -2.0));
    }

    /// Test index for the occlusion lookups: a layer-0 road strip, a layer-1
    /// bridge deck over its eastern half, a layer-0 building overlapping its
    /// western half (higher render layer, same OSM layer), and a layer-0
    /// landuse poly underneath everything.
    fn occlusion_test_index() -> DriveIndex {
        let mut idx = DriveIndex::default();
        let mut td = TileDrive::default();
        // shape indices match the order shapes would be emitted in
        td.occluders.push(Occluder {
            ring: ring(-60.0, -10.0, 60.0, 10.0),
            holes: vec![],
            key: (0.0, Layer::Landuse.z()),
            layer: Layer::Landuse,
            shape_idx: 0,
            baseline_eligible: true,
            src_nodes: std::sync::Arc::from(&[][..]),
            bridge_group: None,
            meta: ShapeMeta::default(),
        });
        td.occluders.push(Occluder {
            ring: ring(-50.0, -3.0, 50.0, 3.0),
            holes: vec![],
            key: (0.0, Layer::RoadSurface.z()),
            layer: Layer::RoadSurface,
            shape_idx: 1,
            baseline_eligible: true,
            src_nodes: std::sync::Arc::from(&[][..]),
            bridge_group: None,
            meta: ShapeMeta::default(),
        });
        // building properly overlaps the road's western half (inset, so
        // polys_overlap's strict test triggers)
        td.occluders.push(Occluder {
            ring: ring(-40.0, -2.0, -10.0, 2.0),
            holes: vec![],
            key: (0.0, Layer::Building.z()),
            layer: Layer::Building,
            shape_idx: 2,
            baseline_eligible: true,
            src_nodes: std::sync::Arc::from(&[][..]),
            bridge_group: None,
            meta: ShapeMeta::default(),
        });
        td.occluders.push(Occluder {
            ring: ring(0.0, -2.0, 50.0, 2.0),
            holes: vec![],
            key: (1000.0, Layer::RoadSurface.z()),
            layer: Layer::RoadSurface, // OSM layer 1
            shape_idx: 3,
            baseline_eligible: true,
            src_nodes: std::sync::Arc::from(&[][..]),
            bridge_group: None,
            meta: ShapeMeta::default(),
        });
        // a layer-1 lane marking (quads shape) on the bridge deck — not
        // baseline-eligible but dimmable as an occluder
        td.occluders.push(Occluder {
            ring: ring(10.0, -1.0, 40.0, 1.0),
            holes: vec![],
            key: (1000.0, Layer::LaneDivider.z()),
            layer: Layer::LaneDivider,
            shape_idx: 4,
            baseline_eligible: false,
            src_nodes: std::sync::Arc::from(&[][..]),
            bridge_group: None,
            meta: ShapeMeta::default(),
        });
        add_tile(&mut idx, TileKey { x: 0, y: 0 }, td);
        idx
    }

    #[test]
    fn topmost_occluder_at_layer_filters_by_osm_layer() {
        let idx = occlusion_test_index();
        // at (25, 0): the layer-1 bridge deck and the layer-0 road both contain
        // the point; the layer filter picks the requested layer
        let (_, o) = topmost_occluder_at_layer(&idx, V::new(25.0, 0.0), 0.0).unwrap();
        assert_eq!(o.key.0, 0.0, "layer-0 road, not the layer-1 bridge above");
        assert_eq!(o.shape_idx, 1);
        let (_, o) = topmost_occluder_at_layer(&idx, V::new(25.0, 0.0), 1000.0).unwrap();
        assert_eq!(o.key.0, 1000.0, "layer-1 bridge deck");
        assert_eq!(o.shape_idx, 3);
        // no layer-1 object at (-25, 0) — only layer-0 objects there
        assert!(topmost_occluder_at_layer(&idx, V::new(-25.0, 0.0), 1000.0).is_none());
        // the lane marking is not baseline-eligible, so layer 1 at (25,0)
        // still returns the deck (shape 3), not the marking (shape 4)
        let (_, o) = topmost_occluder_at_layer(&idx, V::new(25.0, 0.0), 1000.0).unwrap();
        assert_eq!(o.shape_idx, 3);
    }

    #[test]
    fn connected_surfaces_do_not_occlude() {
        // a road at layer 0 that transitions onto a bridge at layer 1: the
        // two source ways share a node (the connection node). The bridge
        // ring overlaps the road ring. Because they share source nodes,
        // the bridge must NEVER be dimmed when the road is the baseline —
        // they are the same road at two layers, directly reachable via the
        // centerline.
        let mut idx = DriveIndex::default();
        let mut td = TileDrive::default();
        td.occluders.push(Occluder {
            ring: ring(-50.0, -3.0, 50.0, 3.0), // road, layer 0
            holes: vec![],
            key: (0.0, Layer::RoadSurface.z()),
            layer: Layer::RoadSurface,
            shape_idx: 0,
            baseline_eligible: true,
            src_nodes: std::sync::Arc::from(vec![1, 2, 3]),
            bridge_group: None,
            meta: ShapeMeta::default(),
        });
        td.occluders.push(Occluder {
            ring: ring(0.0, -2.0, 50.0, 2.0), // bridge, layer 1, overlaps road
            holes: vec![],
            key: (1000.0, Layer::RoadSurface.z()),
            layer: Layer::RoadSurface,
            shape_idx: 1,
            baseline_eligible: true,
            src_nodes: std::sync::Arc::from(vec![3, 4, 5]), // shares node 3 with the road
            bridge_group: None,
            meta: ShapeMeta::default(),
        });
        add_tile(&mut idx, TileKey { x: 0, y: 0 }, td);

        let road = ring(-50.0, -3.0, 50.0, 3.0);

        // shared source nodes -> connected -> never dimmed
        assert!(
            occluders_overlapping(&idx, &road, 0.0, &[1, 2, 3]).is_empty(),
            "shared source nodes -> bridge is reachable, not an occlusion"
        );

        // now remove the shared node (bridge passes OVER a different road,
        // not connected): no common src_nodes -> occluding
        let mut idx2 = DriveIndex::default();
        let mut td2 = TileDrive::default();
        td2.occluders.push(Occluder {
            ring: ring(-50.0, -3.0, 50.0, 3.0),
            holes: vec![],
            key: (0.0, Layer::RoadSurface.z()),
            layer: Layer::RoadSurface,
            shape_idx: 0,
            baseline_eligible: true,
            src_nodes: std::sync::Arc::from(vec![1, 2, 3]),
            bridge_group: None,
            meta: ShapeMeta::default(),
        });
        td2.occluders.push(Occluder {
            ring: ring(0.0, -2.0, 50.0, 2.0), // bridge overlaps road
            holes: vec![],
            key: (1000.0, Layer::RoadSurface.z()),
            layer: Layer::RoadSurface,
            shape_idx: 1,
            baseline_eligible: true,
            src_nodes: std::sync::Arc::from(vec![10, 11, 12]), // no shared nodes with the road
            bridge_group: None,
            meta: ShapeMeta::default(),
        });
        add_tile(&mut idx2, TileKey { x: 0, y: 0 }, td2);

        // no shared nodes -> occluding
        let found = occluders_overlapping(&idx2, &road, 0.0, &[1, 2, 3]);
        assert_eq!(found.len(), 1, "no shared nodes -> bridge occludes");
    }

    #[test]
    fn multiple_bridges_per_road_all_occlude() {
        // two bridges crossing the same road at different positions — both
        // must be found as occluders
        let mut idx = DriveIndex::default();
        let mut td = TileDrive::default();
        td.occluders.push(Occluder {
            ring: ring(-50.0, -3.0, 50.0, 3.0), // road, layer 0
            holes: vec![],
            key: (0.0, Layer::RoadSurface.z()),
            layer: Layer::RoadSurface,
            shape_idx: 0,
            baseline_eligible: true,
            src_nodes: std::sync::Arc::from(&[][..]),
            bridge_group: None,
            meta: ShapeMeta::default(),
        });
        td.occluders.push(Occluder {
            ring: ring(-30.0, -2.0, -10.0, 2.0), // bridge 1, layer 1
            holes: vec![],
            key: (1000.0, Layer::RoadSurface.z()),
            layer: Layer::RoadSurface,
            shape_idx: 1,
            baseline_eligible: true,
            src_nodes: std::sync::Arc::from(&[][..]),
            bridge_group: None,
            meta: ShapeMeta::default(),
        });
        td.occluders.push(Occluder {
            ring: ring(10.0, -2.0, 30.0, 2.0), // bridge 2, layer 1
            holes: vec![],
            key: (1000.0, Layer::RoadSurface.z()),
            layer: Layer::RoadSurface,
            shape_idx: 2,
            baseline_eligible: true,
            src_nodes: std::sync::Arc::from(&[][..]),
            bridge_group: None,
            meta: ShapeMeta::default(),
        });
        add_tile(&mut idx, TileKey { x: 0, y: 0 }, td);

        let road = ring(-50.0, -3.0, 50.0, 3.0);
        let found = occluders_overlapping(&idx, &road, 0.0, &[]);
        let mut idxs: Vec<usize> = found
            .iter()
            .map(|(_, i)| idx.tiles[&TileKey { x: 0, y: 0 }].occluders[*i].shape_idx)
            .collect();
        idxs.sort();
        assert_eq!(idxs, vec![1, 2], "both bridges must occlude the road");
    }

    #[test]
    fn occluders_above_finds_shapes_on_top() {
        let idx = occlusion_test_index();
        // above the layer-1 bridge deck (key (1000, RoadSurface.z)): the lane
        // marking (key (1000, LaneDivider.z)) is on top of it
        let bridge = ring(0.0, -2.0, 50.0, 2.0);
        let found = occluders_above(&idx, &bridge, (1000.0, Layer::RoadSurface.z()));
        assert_eq!(found.len(), 1);
        assert_eq!(idx.tiles[&found[0].0].occluders[found[0].1].shape_idx, 4);
        // above the layer-0 road: the building (same layer, higher render z)
        // and the layer-1 bridge deck + marking are all on top
        let road = ring(-50.0, -3.0, 50.0, 3.0);
        let found = occluders_above(&idx, &road, (0.0, Layer::RoadSurface.z()));
        let mut idxs: Vec<usize> = found
            .iter()
            .map(|(_, i)| idx.tiles[&TileKey { x: 0, y: 0 }].occluders[*i].shape_idx)
            .collect();
        idxs.sort();
        assert_eq!(idxs, vec![2, 3, 4], "building + bridge + marking above road");
        // above the building: nothing (the bridge doesn't overlap it)
        let building = ring(-40.0, -2.0, -10.0, 2.0);
        assert!(occluders_above(&idx, &building, (0.0, Layer::Building.z())).is_empty());
        // above the landuse: everything else is on top
        let landuse = ring(-60.0, -10.0, 60.0, 10.0);
        let found = occluders_above(&idx, &landuse, (0.0, Layer::Landuse.z()));
        assert_eq!(found.len(), 4);
    }

    #[test]
    fn topmost_occluder_picks_highest_draw_order() {
        let idx = occlusion_test_index();
        // on the road strip under the building: the building (render layer
        // 44.5, above all road layers) wins over the road (10) over the
        // landuse (0)
        let (_, o) = topmost_occluder_at(&idx, V::new(-25.0, 0.0)).unwrap();
        assert_eq!(o.key, (0.0, Layer::Building.z()));
        // on the road strip under the bridge: the layer-1 deck wins
        let (_, o) = topmost_occluder_at(&idx, V::new(25.0, 0.0)).unwrap();
        assert_eq!(o.key, (1000.0, Layer::RoadSurface.z()));
        // on the bridge deck where the lane marking is: the marking is NOT
        // baseline-eligible, so the deck below it wins
        let (_, o) = topmost_occluder_at(&idx, V::new(25.0, 0.0)).unwrap();
        assert_eq!(o.shape_idx, 3, "marking (shape 4) skipped, deck (shape 3) wins");
        // beside the strip: only the landuse
        let (_, o) = topmost_occluder_at(&idx, V::new(-25.0, 8.0)).unwrap();
        assert_eq!(o.key, (0.0, Layer::Landuse.z()));
        // outside everything
        assert!(topmost_occluder_at(&idx, V::new(0.0, 50.0)).is_none());
    }

    #[test]
    fn occluders_overlapping_finds_higher_layer_shapes() {
        let idx = occlusion_test_index();
        // baseline: the layer-0 road strip; only shapes on a strictly higher
        // OSM layer occlude it — the layer-1 bridge deck and its lane marking.
        // The same-layer building is NOT dimmed (it keeps its static 0.55
        // transparency; only higher-OSM-layer objects get the dynamic dim).
        let road = ring(-50.0, -3.0, 50.0, 3.0);
        let found = occluders_overlapping(&idx, &road, 0.0, &[]);
        let mut idxs: Vec<usize> = found
            .iter()
            .map(|(k, i)| {
                assert_eq!(*k, TileKey { x: 0, y: 0 });
                idx.tiles[k].occluders[*i].shape_idx
            })
            .collect();
        idxs.sort();
        assert_eq!(
            idxs,
            vec![3, 4],
            "bridge deck + lane marking occlude the road; same-layer building does not"
        );
        // baseline: the building (layer 0); the layer-1 deck and marking are
        // above it but don't overlap it spatially
        let building = ring(-40.0, -2.0, -10.0, 2.0);
        let found = occluders_overlapping(&idx, &building, 0.0, &[]);
        assert!(found.is_empty());
        // baseline: the layer-1 bridge deck; the lane marking is on the same
        // OSM layer (z_off 1000) -> NOT dimmed. Nothing occludes the deck.
        let bridge = ring(0.0, -2.0, 50.0, 2.0);
        assert!(occluders_overlapping(&idx, &bridge, 1000.0, &[]).is_empty());
        // baseline: the landuse (layer 0); the road, building (both layer 0)
        // are NOT dimmed; only the layer-1 bridge deck and marking are
        let landuse = ring(-60.0, -10.0, 60.0, 10.0);
        let found = occluders_overlapping(&idx, &landuse, 0.0, &[]);
        let mut idxs: Vec<usize> = found
            .iter()
            .map(|(_, i)| idx.tiles[&TileKey { x: 0, y: 0 }].occluders[*i].shape_idx)
            .collect();
        idxs.sort();
        assert_eq!(idxs, vec![3, 4]);
    }

    #[test]
    fn occluders_below_finds_lower_layer_shapes() {
        let idx = occlusion_test_index();
        // baseline: the layer-1 bridge deck; shapes on a strictly lower OSM
        // layer that overlap it — the layer-0 road and the layer-0 landuse.
        // The same-layer lane marking (z_off 1000) is NOT below.
        let bridge = ring(0.0, -2.0, 50.0, 2.0);
        let found = occluders_below(&idx, &bridge, 1000.0, &[]);
        let mut idxs: Vec<usize> = found
            .iter()
            .map(|(_, i)| idx.tiles[&TileKey { x: 0, y: 0 }].occluders[*i].shape_idx)
            .collect();
        idxs.sort();
        assert_eq!(
            idxs,
            vec![0, 1],
            "landuse + road are below the bridge; same-layer marking is not"
        );
        // baseline: the layer-0 road; nothing is on a lower OSM layer
        let road = ring(-50.0, -3.0, 50.0, 3.0);
        assert!(occluders_below(&idx, &road, 0.0, &[]).is_empty());
        // baseline: the landuse at layer 0; nothing below it either
        let landuse = ring(-60.0, -10.0, 60.0, 10.0);
        assert!(occluders_below(&idx, &landuse, 0.0, &[]).is_empty());
        // connected shapes (shared source nodes) are skipped, same as
        // occluders_overlapping: a road transitioning onto a bridge is not
        // "under" it
        let mut idx2 = DriveIndex::default();
        let mut td2 = TileDrive::default();
        td2.occluders.push(Occluder {
            ring: ring(-50.0, -3.0, 50.0, 3.0),
            holes: vec![],
            key: (0.0, Layer::RoadSurface.z()),
            layer: Layer::RoadSurface,
            shape_idx: 0,
            baseline_eligible: true,
            src_nodes: std::sync::Arc::from(vec![1, 2, 3]),
            bridge_group: None,
            meta: ShapeMeta::default(),
        });
        td2.occluders.push(Occluder {
            ring: ring(0.0, -2.0, 50.0, 2.0),
            holes: vec![],
            key: (1000.0, Layer::RoadSurface.z()),
            layer: Layer::RoadSurface,
            shape_idx: 1,
            baseline_eligible: true,
            src_nodes: std::sync::Arc::from(vec![3, 4, 5]),
            bridge_group: None,
            meta: ShapeMeta::default(),
        });
        add_tile(&mut idx2, TileKey { x: 0, y: 0 }, td2);
        let bridge2 = ring(0.0, -2.0, 50.0, 2.0);
        assert!(
            occluders_below(&idx2, &bridge2, 1000.0, &[3, 4, 5]).is_empty(),
            "shared source nodes -> connected, not below"
        );
        // without the connection, the lower road IS found
        let found = occluders_below(&idx2, &bridge2, 1000.0, &[]);
        assert_eq!(found.len(), 1);
        assert_eq!(idx2.tiles[&found[0].0].occluders[found[0].1].shape_idx, 0);
    }
}
