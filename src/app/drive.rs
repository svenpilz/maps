//! Driving mode: a small car driven freely with the cursor keys, viewed
//! top-down with the map rotating so the car's front always faces the top of
//! the screen.
//!
//! Toggled with the car symbol left of the compass (upper-right corner). While
//! active, a navigation overlay left of the overview map shows the speed and
//! the name of the road geometry the car is currently on — for junction decks
//! (area surfaces) the names of ALL linked highways. Activating places the
//! car on the nearest vehicle road to the screen center. In car mode the
//! cursor keys drive the car (up/down throttle/brake, left/right steer) instead
//! of panning the map (see [`super::input::controls`]).
//!
//! The car drives on the EMITTED road surfaces, not on re-derived geometry: a
//! spatial index ([`DriveIndex`], one entry per processed 1 km tile) is fed
//! from [`crate::process::ProcessedTile::road_surfaces`] (vehicle surfaces with
//! their linked highway names — RoadSurface -> Area -> corresponding roads)
//! plus the emitted collision shapes (buildings as polygons, trees/lamps/
//! bollards as circles, fences as segments). The car is clamped to the vehicle
//! surfaces of its own OSM `layer`, so it stays on its bridge deck or below a
//! bridge and never mixes levels; buildings/trees/lights/kerbs of the same
//! layer are collision targets. Movement is free (position + heading + speed);
//! a step is only accepted when the target position is still on a drivable
//! surface of the car's layer and collision-free, otherwise the car slides
//! along the blocking axis or stops.

use super::camera::{Cam, Dirty};
use super::overview::{
    disk_mesh, overlay_output_mode, quads_mesh, ring_pts, ui_rects, COMPASS_NOMINAL, MARGIN,
    PxRect,
};
use super::state::MapState;
use crate::geom::{point_in_poly, point_in_ring, point_seg_dist, polys_overlap, quads4, ribbon_quads, ring_bbox, V};
use crate::layers::Layer;
use crate::process::{PointKind, ProcessedTile, ShapeKind};
use crate::tile::TileKey;
use bevy::camera::visibility::RenderLayers;
use bevy::math::DVec2;
use bevy::prelude::*;
use bevy::sprite::{Anchor, Text2d};
use bevy::text::{TextColor, TextFont};
use std::collections::HashMap;

/// Collision radius of the car (half its width plus a small margin), meters.
pub const CAR_R: f64 = 0.6;
/// Throttle acceleration (m/s^2), braking deceleration, max speed (~120 km/h),
/// max reverse speed, coasting deceleration, steering rate (rad/s).
pub const ACCEL: f64 = 7.0;
pub const BRAKE: f64 = 14.0;
pub const VMAX: f64 = 33.0;
pub const VREV: f64 = -6.0;
pub const COAST: f64 = 2.5;
pub const STEER_RATE: f64 = 2.4;

// ---------------------------------------------------------------- drive index

/// One drivable road surface in the index (app-origin-relative meters).
/// (Kerbs are deliberately NOT collision targets — cars can pass kerbs; the
/// drivable-surface clamp keeps the car on the asphalt.)
#[derive(Debug)]
pub struct DSurface {
    pub ring: Vec<V>, // closed
    pub holes: Vec<Vec<V>>,
    /// OSM `layer` of the source object — the car drives on one layer only.
    pub osm_layer: f64,
    /// True for an area surface (junction deck / area road): its `names` are
    /// ALL linked highways, and it wins over overlapping extruded road
    /// surfaces in lookups.
    pub area: bool,
    /// Linked highway names (all of them for a junction deck).
    pub names: Vec<String>,
}

/// A collision target (app-origin-relative meters).
#[derive(Debug)]
pub enum Obstacle {
    /// Building polygon.
    Poly { ring: Vec<V>, osm_layer: f64 },
    /// Point feature (tree / lamp / bollard), `r` = rendered radius. A tree
    /// standing ON a drivable surface is ignored (mapping error — the
    /// renderer skips those on vehicle areas for the same reason); bollards
    /// and lamps on the road are hard targets.
    Circle {
        p: V,
        r: f64,
        osm_layer: f64,
        kind: PointKind,
    },
    /// Fence quad strip segment (kerbs are NOT targets — cars pass kerbs).
    Seg { a: V, b: V, r: f64, osm_layer: f64 },
}

#[derive(Default)]
pub struct TileDrive {
    pub surfaces: Vec<DSurface>,
    pub obstacles: Vec<Obstacle>,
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
fn cells_over(bb: (V, V)) -> Vec<(i64, i64)> {
    let c0 = cell_of(bb.0);
    let c1 = cell_of(bb.1);
    let mut out = Vec::new();
    for cx in c0.0..=c1.0 {
        for cy in c0.1..=c1.1 {
            out.push((cx, cy));
        }
    }
    out
}

/// bbox of an obstacle, padded so that a query disc of radius `CAR_R` at any
/// point of the bbox finds the obstacle in the point's own grid cell.
fn obstacle_bb(o: &Obstacle) -> (V, V) {
    match o {
        Obstacle::Poly { ring, .. } => {
            let (mn, mx) = ring_bbox(ring).unwrap_or((V::new(0.0, 0.0), V::new(0.0, 0.0)));
            (mn - V::new(CAR_R, CAR_R), mx + V::new(CAR_R, CAR_R))
        }
        Obstacle::Circle { p, r, .. } => {
            let d = *r + CAR_R;
            (*p - V::new(d, d), *p + V::new(d, d))
        }
        Obstacle::Seg { a, b, r, .. } => {
            let d = *r + CAR_R;
            (
                V::new(a.x.min(b.x) - d, a.y.min(b.y) - d),
                V::new(a.x.max(b.x) + d, a.y.max(b.y) + d),
            )
        }
    }
}

/// Spatial index over the emitted per-tile geometry, fed from
/// [`crate::process::ProcessedTile`]s as they are processed (see
/// [`super::tiles::handle_tile_msgs`]). Besides the per-tile lists, a uniform
/// grid (25 m cells) maps each cell to the surfaces/obstacles whose bbox covers
/// it, so the per-frame queries are single-cell lookups.
#[derive(Resource, Default)]
pub struct DriveIndex {
    /// Dataset generation the index was built for (cleared on reload).
    pub gen: u64,
    pub tiles: HashMap<TileKey, TileDrive>,
    /// cell -> (tile, surface index) for drivable surfaces.
    surf_cells: HashMap<(i64, i64), Vec<(TileKey, usize)>>,
    /// cell -> (tile, obstacle index) for collision targets.
    obs_cells: HashMap<(i64, i64), Vec<(TileKey, usize)>>,
}

impl DriveIndex {
    pub fn clear(&mut self) {
        self.tiles.clear();
        self.surf_cells.clear();
        self.obs_cells.clear();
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
        if let Some(bb) = ring_bbox(&s.ring) {
            for c in cells_over(bb) {
                idx.surf_cells.entry(c).or_default().push((key, i));
            }
        }
    }
    for (i, o) in td.obstacles.iter().enumerate() {
        for c in cells_over(obstacle_bb(o)) {
            idx.obs_cells.entry(c).or_default().push((key, i));
        }
    }
    idx.tiles.insert(key, td);
}

/// Ingest one processed tile into the drive index: vehicle road surfaces
/// (drivable, with their linked highway names) and the collision shapes
/// (building polygons, point features, kerb/fence segments), converted from
/// tile-local to app-origin-relative meters.
pub fn ingest_tile(idx: &mut DriveIndex, tile: &ProcessedTile, origin: (f64, f64)) {
    let (ko_x, ko_y) = tile.key.origin();
    let tr = |p: V| V::new(p.x + ko_x - origin.0, p.y + ko_y - origin.1);
    let mut td = TileDrive::default();
    for s in &tile.road_surfaces {
        if !s.is_vehicle() {
            continue;
        }
        td.surfaces.push(DSurface {
            ring: s.ring.iter().map(|p| tr(*p)).collect(),
            holes: s.holes.iter().map(|h| h.iter().map(|p| tr(*p)).collect()).collect(),
            osm_layer: s.layer,
            area: s.area_idx.is_some(),
            names: s.names.clone(),
        });
    }
    for sh in &tile.shapes {
        let osm_layer = sh.z_off as f64 / 1000.0;
        match (&sh.kind, sh.layer) {
            (ShapeKind::Poly { outer, .. }, Layer::Building) => {
                td.obstacles.push(Obstacle::Poly {
                    ring: outer.iter().map(|p| tr(*p)).collect(),
                    osm_layer,
                });
            }
            (ShapeKind::Point { p, size, kind }, Layer::Point) => {
                // manhole covers are flat — not a collision target; trees,
                // street lamps and bollards are
                if *kind != PointKind::Manhole {
                    td.obstacles.push(Obstacle::Circle {
                        p: tr(*p),
                        r: *size,
                        osm_layer,
                        kind: *kind,
                    });
                }
            }
            // fences are hard collision targets; kerbs are not (cars pass
            // kerbs — the road-surface clamp already keeps them on asphalt)
            (ShapeKind::Quads { quads }, Layer::Fence) => {
                for q in quads {
                    let a = tr((q[0] + q[3]) * 0.5);
                    let b = tr((q[1] + q[2]) * 0.5);
                    let r = (q[0] - q[3]).norm() * 0.5; // tr is a pure translation: cancels
                    if (b - a).norm() > 1e-9 {
                        td.obstacles.push(Obstacle::Seg {
                            a,
                            b,
                            r: r.max(0.05),
                            osm_layer,
                        });
                    }
                }
            }
            _ => {}
        }
    }
    // buildings overlapping a drivable surface of the same layer don't block
    // (the renderer draws them transparent over the road — the road wins)
    td.obstacles.retain(|o| match o {
        Obstacle::Poly { ring, osm_layer } => !td.surfaces.iter().any(|s| {
            same_layer(s.osm_layer, *osm_layer) && polys_overlap(ring, &s.ring)
        }),
        _ => true,
    });
    add_tile(idx, tile.key, td);
}

/// OSM layer comparison (layers come back from the f32 z_off encoding).
fn same_layer(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-6
}

/// The drivable surface containing `p` on the car's layer, if any. Area
/// surfaces (junction decks, which carry ALL linked highway names) win over
/// overlapping extruded road surfaces.
pub fn surface_at(idx: &DriveIndex, p: V, car_layer: f64) -> Option<&DSurface> {
    // a surface containing p covers p's grid cell — one cell lookup
    let list = idx.surf_cells.get(&cell_of(p))?;
    let mut fallback: Option<&DSurface> = None;
    for &(k, i) in list {
        let Some(td) = idx.tiles.get(&k) else { continue };
        let s = &td.surfaces[i];
        if same_layer(s.osm_layer, car_layer) && point_in_poly(p, &s.ring, &s.holes) {
            if s.area {
                return Some(s);
            }
            if fallback.is_none() {
                fallback = Some(s);
            }
        }
    }
    fallback
}

pub fn on_road(idx: &DriveIndex, p: V, car_layer: f64) -> bool {
    surface_at(idx, p, car_layer).is_some()
}

/// Names of the road geometry containing `p` (all linked highways on a
/// junction deck).
pub fn names_at(idx: &DriveIndex, p: V, car_layer: f64) -> Vec<String> {
    surface_at(idx, p, car_layer)
        .map(|s| s.names.clone())
        .unwrap_or_default()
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
            Obstacle::Poly { ring, osm_layer } => {
                same_layer(*osm_layer, car_layer)
                    && (point_in_ring(p, ring)
                        || ring
                            .windows(2)
                            .any(|w| point_seg_dist(p, w[0], w[1]) < r))
            }
            Obstacle::Circle {
                p: cp,
                r: cr,
                osm_layer,
                kind,
            } => {
                // a tree standing ON a drivable surface is ignored
                // (mapping error — the renderer skips those on vehicle
                // areas for the same reason); bollards/lamps on the
                // road stay hard targets
                same_layer(*osm_layer, car_layer)
                    && !(*kind == PointKind::Tree && surface_at(idx, *cp, car_layer).is_some())
                    && (p - *cp).norm() < r + *cr
            }
            Obstacle::Seg {
                a,
                b,
                r: sr,
                osm_layer,
            } => same_layer(*osm_layer, car_layer) && point_seg_dist(p, *a, *b) < r + *sr,
        };
        if hit {
            return true;
        }
    }
    false
}

/// Distance from `p` to a ring: 0 with `p` itself when inside, else the
/// distance to the nearest edge — plus that edge's closest point and
/// direction (a sensible travel direction when inside).
fn dist_to_ring(p: V, ring: &[V]) -> (f64, V, V) {
    let mut best = (f64::MAX, p, V::new(1.0, 0.0));
    for w in ring.windows(2) {
        let ab = w[1] - w[0];
        let l2 = ab.dot(&ab);
        let t = if l2 > 1e-12 {
            ((p - w[0]).dot(&ab) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let q = w[0] + ab * t;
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
) -> Option<(V, V, f64, &DSurface)> {
    let k0 = TileKey::from_pos(p.x + origin.0, p.y + origin.1);
    let mut best: Option<(f64, V, V, f64, &DSurface)> = None;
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

/// Place a car on the nearest drivable surface to `p` (heading along the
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
    })
}

/// A foreign-layer surface containing `p` whose boundary is near `from_pos`
/// — i.e. the car is stepping ACROSS its edge (e.g. onto a bridge deck whose
/// approach road has a different OSM layer). Overlapping surfaces (a bridge
/// deck over the road below) don't count: `from_pos` inside them means the
/// car is passing UNDER, not onto.
fn foreign_touching(
    idx: &DriveIndex,
    p: V,
    car_layer: f64,
    from_pos: V,
) -> Option<(f64, &DSurface)> {
    // the layer change happens within a step of p, so the 3x3 cells around p
    // (25 m each) cover the 4 m edge margin
    let c = cell_of(p);
    for dx in -1..=1 {
        for dy in -1..=1 {
            let Some(list) = idx.surf_cells.get(&(c.0 + dx, c.1 + dy)) else {
                continue;
            };
            for &(k, i) in list {
                let Some(td) = idx.tiles.get(&k) else { continue };
                let s = &td.surfaces[i];
                if same_layer(s.osm_layer, car_layer) || !point_in_poly(p, &s.ring, &s.holes) {
                    continue;
                }
                if point_in_ring(from_pos, &s.ring) {
                    continue; // overlap, not an edge crossing
                }
                let edge_d = s
                    .ring
                    .windows(2)
                    .map(|w| point_seg_dist(from_pos, w[0], w[1]))
                    .fold(f64::MAX, f64::min);
                if edge_d < 4.0 {
                    return Some((s.osm_layer, s));
                }
            }
        }
    }
    None
}

/// Try to move the car to `p`: accepted when `p` is on a drivable surface of
/// the car's layer, or on a foreign-layer surface the car is stepping across
/// (layer change, e.g. onto a bridge) — and collision-free on that layer.
/// Commits `pos` (and `layer` on a transition).
fn try_accept(idx: &DriveIndex, car: &mut Car, p: V) -> bool {
    let layer = if let Some(s) = surface_at(idx, p, car.layer) {
        s.osm_layer
    } else if let Some((l, _s)) = foreign_touching(idx, p, car.layer, car.pos) {
        l
    } else {
        return false;
    };
    if collides_at(idx, p, CAR_R, layer) {
        return false;
    }
    car.pos = p;
    car.layer = layer;
    true
}

/// Advance the car by `dt` seconds. `throttle` in [-1, 1] (up/down),
/// `steer` in [-1, 1] (left = +1 = counterclockwise on screen). The step is
/// only accepted when the target stays on a drivable surface (possibly
/// changing OSM layer across a shared edge) and collision-free; otherwise
/// the car slides along the free axis, or stops when fully blocked.
pub fn step_car(
    idx: &DriveIndex,
    car: &mut Car,
    throttle: f64,
    steer: f64,
    dt: f64,
) {
    if dt <= 0.0 {
        return;
    }
    // throttle / brake / coast
    if throttle > 0.0 {
        car.speed = (car.speed + ACCEL * throttle * dt).min(VMAX);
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
    // free steering (flips in reverse); always possible at low speed so a
    // blocked car can still turn away
    let sgn = if car.speed < 0.0 { -1.0 } else { 1.0 };
    car.heading += steer * STEER_RATE * dt * (car.speed.abs() / 5.0).clamp(0.35, 1.0) * sgn;
    // move, clamped to the drivable surfaces and collision-free: take the
    // full step, else slide along one axis, else stop (bump)
    let step = V::new(car.heading.cos(), car.heading.sin()) * car.speed * dt;
    let new = car.pos + step;
    let accepted = try_accept(idx, car, new)
        || (step.x != 0.0 && try_accept(idx, car, V::new(new.x, car.pos.y)))
        || (step.y != 0.0 && try_accept(idx, car, V::new(car.pos.x, new.y)));
    if !accepted {
        car.speed *= 0.2; // fully blocked: bump
    }
}

// ---------------------------------------------------------------- UI rects

/// Car-toggle button rect: a square the size of the compass, directly left
/// of it (upper-right corner).
pub(crate) fn car_button_rect(win: UVec2) -> PxRect {
    let (_, c) = ui_rects(win);
    (c.0.saturating_sub(MARGIN + c.2), c.1, c.2, c.3)
}

/// Navigation overlay rect: directly left of the overview map, same height.
pub(crate) fn nav_rect(map_rect: PxRect) -> PxRect {
    let pw = 250u32.min(map_rect.0.saturating_sub(MARGIN)).max(120);
    (
        map_rect.0.saturating_sub(MARGIN + pw),
        map_rect.1,
        pw,
        map_rect.3,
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
        let line = lines.last_mut().unwrap();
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

// ---------------------------------------------------------------- bevy UI

/// Render layer of the car-toggle button camera and content. Its own layer,
/// not the compass's layer 2: both corner viewports are pixel-space cameras
/// centered on (0,0), so sharing a layer would make each camera also draw
/// the other's content — the button would show the (rotating) compass needle
/// under the car glyph, and the compass the car glyph.
const BUTTON_LAYER: usize = 4;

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
struct ButtonCam;
#[derive(Component)]
struct NavCam;
#[derive(Component)]
struct DriveButton;
#[derive(Component)]
struct ButtonRing;
#[derive(Component)]
struct CarRoot;
#[derive(Component)]
struct NavText;
#[derive(Component)]
struct SpeedText;
#[derive(Component)]
struct UnitText;
#[derive(Component)]
struct RoadText;

/// Driving-mode state: toggle, car and the UI entity handles. The spatial
/// index over the emitted tiles is the separate [`DriveIndex`] resource
/// (fed by [`super::tiles::handle_tile_msgs`]).
#[derive(Resource, Default)]
pub struct DriveUi {
    pub active: bool,
    pub car: Car,
    btn_root: Option<Entity>,
    btn_ring: Option<Entity>,
    car_root: Option<Entity>,
    speed_txt: Option<Entity>,
    unit_txt: Option<Entity>,
    road_txt: Option<Entity>,
    last_speed: String,
    last_road: String,
}

pub struct DrivePlugin;

impl Plugin for DrivePlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<DriveUi>();
        app.init_resource::<DriveIndex>();
        app.add_systems(Startup, setup_drive);
        app.add_systems(
            Update,
            drive_frame
                .after(super::input::controls)
                .before(super::camera::apply_camera),
        );
    }
}

/// Toggle driving mode. On activation the car is placed on the nearest
/// vehicle road surface to the screen center and the camera starts following
/// it.
pub fn toggle_drive(
    ui: &mut DriveUi,
    index: &mut DriveIndex,
    state: &MapState,
    cam: &mut Cam,
    dirty: &mut Dirty,
) {
    if ui.active {
        ui.active = false;
    } else if state.data.is_some() {
        sync_gen(index, state);
        if let Some(car) = place_car(index, state.origin, V::new(cam.center.x, cam.center.y)) {
            cam.center = DVec2::new(car.pos.x, car.pos.y);
            cam.rot = car.heading - std::f64::consts::FRAC_PI_2;
            ui.car = car;
            ui.active = true;
        }
    }
    dirty.0 = true;
}

/// Axis-aligned rect of the car (top view, front = +y), in meters: ~1.9 m x
/// ~0.95 m, so it fits a lane. Returns (quads, color) part groups; the parts
/// are stacked by the caller's child z.
fn car_parts() -> Vec<(Vec<[V; 4]>, [f32; 3])> {
    fn rq(cx: f64, cy: f64, hw: f64, hh: f64) -> [V; 4] {
        [
            V::new(cx - hw, cy - hh),
            V::new(cx + hw, cy - hh),
            V::new(cx + hw, cy + hh),
            V::new(cx - hw, cy + hh),
        ]
    }
    vec![
        // wheels
        (
            vec![
                rq(-0.40, -0.55, 0.07, 0.16),
                rq(0.40, -0.55, 0.07, 0.16),
                rq(-0.40, 0.55, 0.07, 0.16),
                rq(0.40, 0.55, 0.07, 0.16),
            ],
            [0.05, 0.05, 0.06],
        ),
        // body
        (vec![rq(0.0, 0.0, 0.475, 0.95)], [0.91, 0.36, 0.10]),
        // cabin
        (vec![rq(0.0, 0.15, 0.36, 0.42)], [0.10, 0.13, 0.18]),
    ]
}

fn spawn_nav_text(
    commands: &mut Commands,
    font: &Handle<Font>,
    s: &str,
    size: f32,
    color: Color,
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
            RenderLayers::layer(3),
            Visibility::default(),
            NavText,
            marker,
        ))
        .id()
}

/// Spawn the car's parts (wheels/body/cabin) as children of `parent` on
/// render `layer`, stacked in z from `z0` in steps of `z_step`.
fn spawn_car_parts(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    mats: &mut Assets<ColorMaterial>,
    parent: Entity,
    layer: usize,
    z0: f32,
    z_step: f32,
) {
    for (i, (quads, color)) in car_parts().iter().enumerate() {
        let mesh = meshes.add(quads_mesh(quads));
        commands.spawn((
            bevy::ecs::hierarchy::ChildOf(parent),
            Mesh2d(mesh),
            MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgb(
                color[0], color[1], color[2],
            )))),
            Transform::from_xyz(0.0, 0.0, z0 + z_step * i as f32),
            RenderLayers::layer(layer),
            Visibility::default(),
        ));
    }
}

fn setup_drive(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut mats: ResMut<Assets<ColorMaterial>>,
    mut fonts: ResMut<Assets<Font>>,
    mut ui: ResMut<DriveUi>,
) {
    // nav overlay font: DejaVu Sans Mono from the `dejavu` crate, full
    // non-ASCII coverage (see nav_font_bytes)
    let nav_font = fonts.add(
        Font::try_from_bytes(nav_font_bytes().to_vec()).expect("embedded nav font must parse"),
    );
    // car-toggle button camera (left of the compass): pixel space, own layer
    commands.spawn((
        Camera2d,
        Camera {
            order: 3,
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
            order: 4,
            is_active: false,
            output_mode: overlay_output_mode(),
            clear_color: ClearColorConfig::Custom(Color::srgba(0.05, 0.06, 0.09, 0.78)),
            ..default()
        },
        RenderLayers::layer(3),
        NavCam,
    ));

    // car button: white disk + orange ring (only while driving) + car glyph,
    // nominal COMPASS_NOMINAL-sized content scaled to the rect each frame
    let btn_root = commands.spawn((DriveButton, Transform::default(), Visibility::Hidden)).id();
    ui.btn_root = Some(btn_root);
    let disk = meshes.add(disk_mesh(17.0, 48));
    commands.spawn((
        bevy::ecs::hierarchy::ChildOf(btn_root),
        Mesh2d(disk),
        MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgba(
            1.0, 1.0, 1.0, 0.72,
        )))),
        Transform::from_xyz(0.0, 0.0, 0.0),
        RenderLayers::layer(BUTTON_LAYER),
        Visibility::default(),
    ));
    let ring = meshes.add(quads_mesh(&quads4(ribbon_quads(&ring_pts(14.0, 48), 1.8))));
    ui.btn_ring = Some(
        commands
            .spawn((
                bevy::ecs::hierarchy::ChildOf(btn_root),
                Mesh2d(ring),
                MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgba(
                    1.0, 0.55, 0.10, 0.95,
                )))),
                Transform::from_xyz(0.0, 0.0, 1.0),
                RenderLayers::layer(BUTTON_LAYER),
                ButtonRing,
                Visibility::Hidden,
            ))
            .id(),
    );
    // glyph: the car symbol, ~18 px long in nominal button px
    let glyph = commands
        .spawn((
            bevy::ecs::hierarchy::ChildOf(btn_root),
            Transform::from_scale(Vec3::splat(18.0 / 1.9)),
            RenderLayers::layer(BUTTON_LAYER),
            Visibility::default(),
        ))
        .id();
    spawn_car_parts(
        &mut commands,
        &mut meshes,
        &mut mats,
        glyph,
        BUTTON_LAYER,
        0.0,
        0.01,
    );

    // the car on the main map (layer 0, above all map content incl. spinner)
    let car_root = commands.spawn((CarRoot, Transform::default(), Visibility::Hidden)).id();
    ui.car_root = Some(car_root);
    spawn_car_parts(&mut commands, &mut meshes, &mut mats, car_root, 0, 0.0, 0.001);

    // navigation overlay texts (nav camera pixel space, top-left anchored)
    ui.speed_txt = Some(spawn_nav_text(
        &mut commands,
        &nav_font,
        "0",
        40.0,
        Color::WHITE,
        SpeedText,
    ));
    ui.unit_txt = Some(spawn_nav_text(
        &mut commands,
        &nav_font,
        "km/h",
        15.0,
        Color::srgb(0.75, 0.78, 0.85),
        UnitText,
    ));
    ui.road_txt = Some(spawn_nav_text(
        &mut commands,
        &nav_font,
        "",
        17.0,
        Color::WHITE,
        RoadText,
    ));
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
type TfQ<'w, 's> =
    Query<'w, 's, &'static mut Transform, (Without<ButtonCam>, Without<NavCam>, Without<NavText>)>;
type VisQ<'w, 's> = Query<'w, 's, &'static mut Visibility, (Without<ButtonCam>, Without<NavCam>)>;
type TextQ<'w, 's> = Query<
    'w,
    's,
    (&'static mut Text2d, &'static mut Transform),
    (With<NavText>, Without<ButtonCam>, Without<NavCam>),
>;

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
                dirty.0 = true;
            }
        }
    }
}

/// Uniform-scale an entity to `s` (only on change, marking the frame dirty).
fn set_scale(tf_q: &mut TfQ, e: Entity, s: f32, dirty: &mut Dirty) {
    if let Ok(mut tf) = tf_q.get_mut(e) {
        if tf.scale.x != s {
            tf.scale = Vec3::new(s, s, 1.0);
            dirty.0 = true;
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

/// Set a nav text's content when it changed (tracked via `cache`).
fn set_text(texts: &mut TextQ, e: Option<Entity>, s: String, cache: &mut String) {
    if *cache != s {
        *cache = s.clone();
        if let Some(e) = e {
            if let Ok((mut t, _)) = texts.get_mut(e) {
                t.0 = s;
            }
        }
    }
}

#[allow(clippy::too_many_arguments)] // bevy system params
fn drive_frame(
    mut ui: ResMut<DriveUi>,
    mut drive_index: ResMut<DriveIndex>,
    state: Res<MapState>,
    mut cam: ResMut<Cam>,
    mut dirty: ResMut<Dirty>,
    keys: Res<ButtonInput<KeyCode>>,
    time: Res<Time>,
    window_q: Query<&Window>,
    mut btn_cam_q: OverlayCamQ<(With<ButtonCam>, Without<NavCam>)>,
    mut nav_cam_q: OverlayCamQ<(With<NavCam>, Without<ButtonCam>)>,
    mut tf_q: TfQ,
    mut vis_q: VisQ,
    mut texts: TextQ,
) {
    let Ok(window) = window_q.single() else {
        return;
    };
    let win = window.resolution.physical_size();
    let has_data = state.data.is_some();
    let (map_rect, _compass) = ui_rects(win);
    let btn_rect = car_button_rect(win);
    let nav = nav_rect(map_rect);

    // overlay cameras: car button (left of the compass), nav panel (left of
    // the overview map)
    for (mut camera, mut proj, mut tf) in btn_cam_q.iter_mut() {
        set_overlay_cam(&mut camera, &mut proj, &mut tf, btn_rect, has_data);
    }
    let nav_active = ui.active && has_data;
    for (mut camera, mut proj, mut tf) in nav_cam_q.iter_mut() {
        set_overlay_cam(&mut camera, &mut proj, &mut tf, nav, nav_active);
    }

    // button content: scale nominal content to the rect, visible with data
    if let Some(root) = ui.btn_root {
        set_scale(&mut tf_q, root, btn_rect.3 as f32 / COMPASS_NOMINAL as f32, &mut dirty);
        set_vis(
            &mut vis_q,
            Some(root),
            if has_data { Visibility::Visible } else { Visibility::Hidden },
            &mut dirty,
        );
    }
    set_vis(
        &mut vis_q,
        ui.btn_ring,
        if ui.active { Visibility::Visible } else { Visibility::Hidden },
        &mut dirty,
    );

    // text positions in the nav viewport (origin at its center)
    let (nw, nh) = (nav.2 as f32, nav.3 as f32);
    let x = -nw / 2.0 + 14.0; // pad
    place_text(&mut texts, ui.speed_txt, Vec3::new(x, nh / 2.0 - 16.0, 1.0));
    place_text(&mut texts, ui.unit_txt, Vec3::new(x, nh / 2.0 - 64.0, 1.0));
    place_text(&mut texts, ui.road_txt, Vec3::new(x, nh / 2.0 - 90.0, 1.0));

    if !ui.active {
        set_vis(&mut vis_q, ui.car_root, Visibility::Hidden, &mut dirty);
        return;
    }
    if !has_data {
        return;
    }
    // a new dataset was loaded: drop the stale index (tiles re-ingest as they
    // are processed)
    sync_gen(&mut drive_index, &state);
    // (re)place the car when it is not on any surface (e.g. the tiles around
    // the screen center were still being processed at activation)
    if surface_at(&drive_index, ui.car.pos, ui.car.layer).is_none() {
        if let Some(car) = place_car(&drive_index, state.origin, V::new(cam.center.x, cam.center.y)) {
            ui.car = car;
        }
    }

    // cursor keys drive the car
    let dt = (time.delta_secs() as f64).clamp(0.0, 0.1);
    let k = |key: KeyCode| keys.pressed(key) as i8 as f64;
    let throttle = k(KeyCode::ArrowUp) - k(KeyCode::ArrowDown);
    let steer = k(KeyCode::ArrowLeft) - k(KeyCode::ArrowRight);
    step_car(&drive_index, &mut ui.car, throttle, steer, dt);

    // the camera follows the car and rotates so the car front faces screen up
    cam.center = DVec2::new(ui.car.pos.x, ui.car.pos.y);
    let target = ui.car.heading - std::f64::consts::FRAC_PI_2;
    cam.rot += angle_diff(target, cam.rot) * (1.0 - (-10.0 * dt).exp());
    if let Some(root) = ui.car_root {
        if let Ok(mut tf) = tf_q.get_mut(root) {
            tf.translation = Vec3::new(ui.car.pos.x as f32, ui.car.pos.y as f32, 6.0e5);
            tf.rotation = Quat::from_rotation_z(cam.rot as f32);
        }
        set_vis(&mut vis_q, Some(root), Visibility::Visible, &mut dirty);
    }

    // navigation overlay: speed + current road name(s)
    let kmh = (ui.car.speed * 3.6).round() as i64;
    set_text(&mut texts, ui.speed_txt, kmh.to_string(), &mut ui.last_speed);
    let names = names_at(&drive_index, ui.car.pos, ui.car.layer);
    // panel width in characters: ~9.4 px per char at font size 17 (monospace
    // font, so one advance per Unicode scalar value, not per byte)
    let max_chars = (((nav.2 as f64 - 28.0) / 9.4) as usize).max(8);
    set_text(
        &mut texts,
        ui.road_txt,
        wrap_text(&names.join("  ·  "), max_chars, 4),
        &mut ui.last_road,
    );
    dirty.0 = true; // keep redrawing while driving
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
    /// (square [-10,10]^2, overlapping the strip) named ["A", "B"], a layer-1
    /// deck north of the road (y in [10,20], "Bruecke"), a tree beside the
    /// road at (20,5), a tree ON the layer-1 road at (40,0), a bollard beside
    /// the road at (23.5,5), a building at x in [27,33], and a fence across
    /// the layer-0 road at x=45.
    fn test_index() -> DriveIndex {
        let mut idx = DriveIndex::default();
        let mut td = TileDrive::default();
        td.surfaces.push(DSurface {
            ring: ring(-50.0, -3.0, 20.0, 3.0),
            holes: vec![],
            osm_layer: 0.0,
            area: false,
            names: vec!["Hauptstrasse".to_string()],
        });
        td.surfaces.push(DSurface {
            ring: ring(20.0, -3.0, 50.0, 3.0),
            holes: vec![],
            osm_layer: 1.0,
            area: false,
            names: vec!["Anschluss".to_string()],
        });
        td.surfaces.push(DSurface {
            ring: ring(-10.0, -10.0, 10.0, 10.0),
            holes: vec![],
            osm_layer: 0.0,
            area: true,
            names: vec!["A".to_string(), "B".to_string()],
        });
        td.surfaces.push(DSurface {
            ring: ring(-50.0, 10.0, 50.0, 20.0),
            holes: vec![],
            osm_layer: 1.0,
            area: false,
            names: vec!["Bruecke".to_string()],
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
            osm_layer: 0.0,
        });
        td.obstacles.push(Obstacle::Seg {
            a: V::new(45.0, -3.0),
            b: V::new(45.0, 3.0),
            r: 0.1,
            osm_layer: 0.0,
        });
        add_tile(&mut idx, TileKey { x: 0, y: 0 }, td);
        idx
    }

    #[test]
    fn surface_and_names_lookup() {
        let idx = test_index();
        assert!(on_road(&idx, V::new(0.0, 0.0), 0.0));
        // on the layer-0 strip outside the deck: the road's own name
        assert_eq!(names_at(&idx, V::new(-30.0, 0.0), 0.0), vec!["Hauptstrasse"]);
        // inside the junction deck (also overlapping the strip): the deck wins,
        // all linked highway names
        assert!(on_road(&idx, V::new(0.0, 8.0), 0.0));
        assert_eq!(
            names_at(&idx, V::new(0.0, 8.0), 0.0),
            vec!["A".to_string(), "B".to_string()]
        );
        assert_eq!(
            names_at(&idx, V::new(0.0, 0.0), 0.0),
            vec!["A".to_string(), "B".to_string()],
            "area surface wins over the overlapping road strip"
        );
        // layer matters: the layer-1 continuation is drivable only on layer 1
        assert!(on_road(&idx, V::new(30.0, 0.0), 1.0));
        assert!(!on_road(&idx, V::new(30.0, 0.0), 0.0));
        assert_eq!(names_at(&idx, V::new(30.0, 0.0), 1.0), vec!["Anschluss"]);
        assert!(on_road(&idx, V::new(0.0, 15.0), 1.0));
        assert!(!on_road(&idx, V::new(0.0, 15.0), 0.0));
        assert_eq!(names_at(&idx, V::new(0.0, 15.0), 1.0), vec!["Bruecke"]);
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

    #[test]
    fn free_driving_crosses_layer_change_along_road() {
        let idx = test_index();
        let mut car = Car {
            pos: V::new(-10.0, 0.0),
            heading: 0.0, // east along the road
            speed: 0.0,
            layer: 0.0,
        };
        // accelerate east across the layer change at x=20 (connected via the
        // road); the strip ends at x=50, so the car stops there
        for i in 0..1200 {
            step_car(&idx, &mut car, 1.0, 0.0, 1.0 / 60.0);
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
            step_car(&idx, &mut car, 1.0, 1.0, 1.0 / 60.0);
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
        td.surfaces.push(DSurface {
            ring: ring(-50.0, -3.0, 50.0, 3.0),
            holes: vec![],
            osm_layer: 1.0, // deck directly over the layer-0 strip
            area: false,
            names: vec!["Flyover".to_string()],
        });
        add_tile(&mut idx, TileKey { x: 5, y: 5 }, td);
        let mut car = Car {
            pos: V::new(-15.0, 0.0),
            heading: 0.0,
            speed: 10.0,
            layer: 0.0,
        };
        // 0.5 s: drives ~5 m, staying under the overlapping deck (and away from
        // the legitimate layer change at x=20)
        for _ in 0..30 {
            step_car(&idx, &mut car, 1.0, 0.0, 1.0 / 60.0);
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
        assert_eq!(names_at(&idx, car.pos, car.layer), vec!["Anschluss".to_string()]);
        // near the junction deck only: placed inside the deck
        let car = place_car(&idx, o, V::new(0.0, 8.0)).unwrap();
        assert!(on_road(&idx, car.pos, car.layer));
        assert_eq!(names_at(&idx, car.pos, car.layer), vec!["A".to_string(), "B".to_string()]);
    }

    #[test]
    fn ingest_tile_maps_surfaces_and_obstacles() {
        // build a ProcessedTile by hand: one vehicle road surface with a name,
        // one footway area (not drivable), a building poly, a tree point, a
        // bollard point, a manhole point and kerb/fence quads; all tile-local,
        // tile origin == app origin -> coordinates unchanged
        let road_ring = ring(-50.0, -3.0, 50.0, 3.0);
        let surfaces = vec![
            RoadSurface::new(
                road_ring.clone(),
                vec![],
                0.0,
                None,
                crate::osm::HighwayClass::Residential,
                vec!["Hauptstrasse".to_string()],
            ),
            RoadSurface::new(
                ring(-5.0, 5.0, 5.0, 12.0),
                vec![],
                0.0,
                Some(0),
                crate::osm::HighwayClass::Footway,
                vec![],
            ),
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
            ),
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
            debug_area_claims: vec![],
        };
        let mut idx = DriveIndex::default();
        ingest_tile(&mut idx, &tile, (1000.0, 2000.0));
        // tile-local coords equal app-origin-relative coords here (tile origin
        // == app origin)
        assert!(on_road(&idx, V::new(0.0, 0.0), 0.0));
        assert_eq!(names_at(&idx, V::new(0.0, 0.0), 0.0), vec!["Hauptstrasse"]);
        // the footway area surface was skipped (not a vehicle surface)
        assert!(!on_road(&idx, V::new(0.0, 8.0), 0.0));
        assert!(collides_at(&idx, V::new(20.0, 5.0), CAR_R, 0.0), "tree point");
        assert!(collides_at(&idx, V::new(23.5, 5.0), CAR_R, 0.0), "bollard point");
        assert!(!collides_at(&idx, V::new(25.0, 5.0), CAR_R, 0.0), "manhole is not a target");
        assert!(!collides_at(&idx, V::new(30.0, 0.0), CAR_R, 0.0), "building over road is dropped");
        assert!(collides_at(&idx, V::new(39.0, 6.5), CAR_R, 0.0), "building beside the road");
        assert!(collides_at(&idx, V::new(45.0, 0.0), CAR_R, 0.0), "fence seg");
        assert!(!collides_at(&idx, V::new(0.0, 3.2), CAR_R, 0.0), "kerb is not a target");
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
    fn angle_diff_wraps() {
        use std::f64::consts::{PI, TAU};
        assert!((angle_diff(0.1, TAU - 0.1) - 0.2).abs() < 1e-12);
        assert!((angle_diff(-PI + 0.1, PI - 0.1) - 0.2).abs() < 1e-12);
        assert!((angle_diff(1.0, 1.0)).abs() < 1e-12);
    }
}
