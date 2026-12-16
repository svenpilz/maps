//! Overview map (minimap) in the lower-right corner: administrative boundary
//! outlines (`type=boundary` + `boundary=administrative`, kept in
//! [`crate::osm::model::OsmData::boundaries`]) drawn by a dedicated camera with
//! a small viewport, a transparent viewport indicator on top (draggable —
//! pans the main view), a compass in the upper-right corner (shows rotation,
//! click resets it to north-up), and a loading spinner while an OSM file is
//! being read.
//!
//! Rendering uses three cameras: the main map camera (render layer 0, full
//! window), the overview camera (layer 1, lower-right viewport) and the
//! compass camera (layer 2, small viewport in the upper-right corner). The overview
//! camera is an orthographic camera over the same world coordinates as the
//! main map, scaled so the dataset bounds fit the minimap viewport; the
//! compass camera works in plain pixels centered on (0, 0).

use super::camera::{Cam, Dirty};
use super::input::CursorState;
use super::state::MapState;
use crate::geom::{quads4, ribbon_quads, V};
use crate::mercator;
use crate::osm::model::{tag, WayRec};
use bevy::camera::visibility::RenderLayers;
use bevy::camera::CameraOutputMode;
use bevy::math::DVec2;
use bevy::prelude::*;
use bevy::render::render_resource::BlendState;
use std::collections::HashMap;

/// Physical-px rect: (x, y, w, h), top-left origin.
pub(crate) type PxRect = (u32, u32, u32, u32);

/// Side length of the square overview map in physical pixels.
const MAP_SIZE: u32 = 220;
/// Gap between the window edge and the overview map.
pub(crate) const MARGIN: u32 = 16;
/// Nominal size of the compass content (the compass rect is 25% larger).
pub(crate) const COMPASS_NOMINAL: u32 = 55;
/// Side of the square compass rect in the upper-right corner (+25%).
pub(crate) const COMPASS_SIZE: u32 = COMPASS_NOMINAL * 5 / 4;
/// Opacity of the overview-map / compass-circle background.
const BG_ALPHA: f32 = 0.72;

/// Overlay cameras blend their (alpha-carrying) output over the map instead of
/// overwriting their viewport rect as-is, and don't clear the final target:
/// the overview blends a translucent white background, the compass only its
/// circle/needle (its intermediate texture is cleared transparent).
pub(crate) fn overlay_output_mode() -> CameraOutputMode {
    CameraOutputMode::Write {
        blend_state: Some(BlendState::ALPHA_BLENDING),
        clear_color: ClearColorConfig::None,
    }
}

/// Overview (minimap) camera marker.
#[derive(Component)]
pub struct OverviewCam;
/// Compass camera marker.
#[derive(Component)]
pub struct CompassCam;
/// Viewport indicator fill (transparent rect over the current view).
#[derive(Component)]
pub struct IndicatorFill;
/// Viewport indicator border (opaque frame around the current view).
#[derive(Component)]
pub struct IndicatorBorder;
/// Orange dot shown instead of the rect when the viewport would be smaller than
/// 10% of the overview map.
#[derive(Component)]
pub struct IndicatorDot;
/// Compass needle parts (rotated with the map rotation).
#[derive(Component)]
pub struct CompassNeedle;
/// Loading spinner (main render layer, above all map content).
#[derive(Component)]
pub struct Spinner;
/// One administrative-boundary outline entity.
#[derive(Component)]
pub struct BoundaryOutline;

/// Shared overview UI state: viewport rects, the world->minimap mapping,
/// interaction state and entity handles.
#[derive(Resource)]
pub struct OverviewUi {
    /// Overview map rect in physical px.
    map_rect: PxRect,
    /// Compass rect in physical px.
    compass_rect: PxRect,
    /// Effective overview center, app-origin-relative world meters.
    center: DVec2,
    /// Dataset bounds center, app-origin-relative world meters.
    bounds_center: DVec2,
    /// Dataset bounds size (w, h) in world meters.
    bounds_size: (f64, f64),
    /// Physical px per world meter in the overview map.
    scale: f64,
    /// While dragging inside the overview: grab offset in world meters
    /// (world point under the cursor at drag start minus the camera center).
    drag: Option<DVec2>,
    /// (data generation, map w, map h) the boundary outlines were built for.
    built: Option<(u64, u32, u32)>,
    boundary_ents: Vec<Entity>,
    fill: Option<Entity>,
    border: Option<Entity>,
    dot: Option<Entity>,
    dot_center: Option<Entity>,
    border_mesh: Option<Handle<Mesh>>,
    /// (hw, hv, thickness) the border mesh was last built with.
    border_params: Option<(f64, f64, f64)>,
    needle: Vec<Entity>,
    /// Compass background disk, ring and center dot (scaled to the compass
    /// rect height each frame).
    compass: Vec<Entity>,
    spinner: Option<Entity>,
    /// Spinner animation angle.
    spin: f64,
    /// Last applied (center, ppm, rot) — to detect changes for redraws.
    last_cam: Option<(DVec2, f64, f64)>,
}

impl Default for OverviewUi {
    fn default() -> Self {
        OverviewUi {
            map_rect: (0, 0, MAP_SIZE, MAP_SIZE),
            compass_rect: (0, 0, COMPASS_SIZE, COMPASS_SIZE),
            center: DVec2::ZERO,
            bounds_center: DVec2::ZERO,
            bounds_size: (1.0, 1.0),
            scale: 1.0,
            drag: None,
            built: None,
            boundary_ents: Vec::new(),
            fill: None,
            border: None,
            dot: None,
            dot_center: None,
            border_mesh: None,
            border_params: None,
            needle: Vec::new(),
            compass: Vec::new(),
            spinner: None,
            spin: 0.0,
            last_cam: None,
        }
    }
}

pub struct OverviewPlugin;

impl Plugin for OverviewPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<OverviewUi>();
        app.add_systems(Startup, setup_overview);
        app.add_systems(Update, update_overview);
        // overview input must run before the main controls so the suppress
        // flag is set before controls reads it
        app.add_systems(Update, overview_input.before(super::input::controls));
    }
}

// ---------------------------------------------------------------- helpers

/// Is the cursor `cur` (physical px, top-left origin) inside rect `r`?
fn in_rect(cur: DVec2, r: PxRect) -> bool {
    cur.x >= r.0 as f64
        && cur.x <= (r.0 + r.2) as f64
        && cur.y >= r.1 as f64
        && cur.y <= (r.1 + r.3) as f64
}

/// Overview map rect and compass rect (physical px, top-left origin) for a
/// window size: map is a square in the lower-right corner, compass a smaller
/// square in the upper-right corner, both with the same `MARGIN`.
pub(crate) fn ui_rects(win: UVec2) -> (PxRect, PxRect) {
    let avail_w = win.x.saturating_sub(2 * MARGIN);
    let avail_h = win.y.saturating_sub(2 * MARGIN);
    let s = MAP_SIZE.min(avail_w).min(avail_h).clamp(40, MAP_SIZE);
    let x = win.x.saturating_sub(MARGIN + s);
    let y = win.y.saturating_sub(MARGIN + s);
    let cs = COMPASS_SIZE.min(s / 3).max(24);
    let map = (x, y, s, s);
    let compass = (win.x.saturating_sub(MARGIN + cs), MARGIN, cs, cs);
    (map, compass)
}

/// Physical px per world meter so the dataset bounds fit the minimap with a
/// small margin.
fn overview_scale(bounds_w: f64, bounds_h: f64, w: u32, h: u32) -> f64 {
    if bounds_w <= 0.0 || bounds_h <= 0.0 {
        return 1.0;
    }
    0.94 * (w as f64 / bounds_w).min(h as f64 / bounds_h)
}

/// Viewport indicator half extents (hw, hv) in world meters — the exact viewport
/// size, never clamped — plus whether the rect is still "too small". The
/// orange circle has diameter = 10% of the overview map; while the rect's
/// LONGEST on-screen edge is shorter than 90% of that diameter, the circle is
/// drawn — the indicator switches to the rectangle as soon as the longest edge
/// reaches 90% of the circle diameter.
fn indicator_half_extents(vp: DVec2, ppm: f64, map_w: u32, map_h: u32, scale: f64) -> (f64, f64, bool) {
    let hw = vp.x / 2.0 / ppm;
    let hv = vp.y / 2.0 / ppm;
    // circle diameter in px = 10% of the map; switch at 90% of it
    let circle_diam_px = 0.10 * map_w.min(map_h) as f64;
    let longest_edge_px = (2.0 * hw * scale).max(2.0 * hv * scale);
    let too_small = longest_edge_px < 0.90 * circle_diam_px;
    (hw, hv, too_small)
}

/// Orange circle with a smaller blue circle in the center (25% of the orange
/// radius) — the orange reads as an annulus around a blue point.
fn dot_meshes() -> (Mesh, Mesh) {
    (disk_mesh(1.0, 24), disk_mesh(0.25, 24))
}

/// Screen point (physical px) -> app-origin-relative world meters, through
/// the overview camera mapping (identity rotation, center `center`, px per
/// world unit `scale`, viewport `map_rect`).
fn overview_world_at(center: DVec2, scale: f64, map_rect: PxRect, s: DVec2) -> DVec2 {
    let (mx, my, mw, mh) = map_rect;
    let vx = (s.x - (mx as f64 + mw as f64 / 2.0)) / scale;
    let vy = ((my as f64 + mh as f64 / 2.0) - s.y) / scale;
    center + DVec2::new(vx, vy)
}

/// Rect frame (border) as 4 quads in local coords: rect half extents
/// (hw, hv), bar thickness t.
pub(crate) fn frame_quads(hw: f64, hv: f64, t: f64) -> Vec<[V; 4]> {
    let x0 = -(hw + t / 2.0);
    let x1 = hw + t / 2.0;
    let y0 = -(hv + t / 2.0);
    let y1 = hv + t / 2.0;
    let ix0 = -(hw - t / 2.0);
    let ix1 = hw - t / 2.0;
    let iy0 = -(hv - t / 2.0);
    let iy1 = hv - t / 2.0;
    vec![
        // top / bottom bars
        [V::new(x0, iy1), V::new(x1, iy1), V::new(x1, y1), V::new(x0, y1)],
        [V::new(x0, y0), V::new(x1, y0), V::new(x1, iy0), V::new(x0, iy0)],
        // left / right bars
        [V::new(x0, y0), V::new(ix0, y0), V::new(ix0, y1), V::new(x0, y1)],
        [V::new(ix1, y0), V::new(x1, y0), V::new(x1, y1), V::new(ix1, y1)],
    ]
}

/// Triangle-list mesh from quads (no culling on 2d materials, winding free).
pub(crate) fn quads_mesh(quads: &[[V; 4]]) -> Mesh {
    let mut positions: Vec<[f32; 3]> = Vec::with_capacity(quads.len() * 4);
    let mut indices: Vec<u32> = Vec::with_capacity(quads.len() * 6);
    for q in quads {
        let base = positions.len() as u32;
        for p in q {
            positions.push([p.x as f32, p.y as f32, 0.0]);
        }
        indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }
    Mesh::new(
        bevy::mesh::PrimitiveTopology::TriangleList,
        bevy::asset::RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
    .with_inserted_indices(bevy::mesh::Indices::U32(indices))
}

/// Triangle-list mesh from raw vertices + index triples.
pub(crate) fn tris_mesh(verts: &[[f32; 3]], tris: &[[u32; 3]]) -> Mesh {
    Mesh::new(
        bevy::mesh::PrimitiveTopology::TriangleList,
        bevy::asset::RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, verts.to_vec())
    .with_inserted_indices(bevy::mesh::Indices::U32(
        tris.iter().flat_map(|t| t.iter().copied()).collect(),
    ))
}

/// Unit quad centered on the origin (for the indicator fill, scaled by the
/// viewport size in world units).
fn unit_quad_mesh() -> Mesh {
    tris_mesh(
        &[
            [-0.5, -0.5, 0.0],
            [0.5, -0.5, 0.0],
            [0.5, 0.5, 0.0],
            [-0.5, 0.5, 0.0],
        ],
        &[[0, 1, 2], [0, 2, 3]],
    )
}

/// Closed circle polyline.
pub(crate) fn ring_pts(radius: f64, n: usize) -> Vec<V> {
    let mut pts: Vec<V> = (0..n)
        .map(|i| {
            let a = i as f64 / n as f64 * std::f64::consts::TAU;
            V::new(a.cos() * radius, a.sin() * radius)
        })
        .collect();
    pts.push(pts[0]);
    pts
}

/// Arc ribbon (spinner) in unit radius; scaled to screen px via Transform.
fn arc_mesh(a0: f64, a1: f64, n: usize) -> Mesh {
    let pts: Vec<V> = (0..=n)
        .map(|i| {
            let a = a0 + (a1 - a0) * i as f64 / n as f64;
            V::new(a.cos(), a.sin())
        })
        .collect();
    quads_mesh(&quads4(ribbon_quads(&pts, 0.24)))
}

/// Filled disk (compass center dot).
pub(crate) fn disk_mesh(radius: f64, n: usize) -> Mesh {
    let mut verts: Vec<[f32; 3]> = vec![[0.0, 0.0, 0.0]];
    let mut tris: Vec<[u32; 3]> = Vec::new();
    for i in 0..n {
        let a = i as f64 / n as f64 * std::f64::consts::TAU;
        verts.push([(a.cos() * radius) as f32, (a.sin() * radius) as f32, 0.0]);
    }
    for i in 0..n {
        let j = (i + 1) % n;
        tris.push([0, (i + 1) as u32, (j + 1) as u32]);
    }
    tris_mesh(&verts, &tris)
}

// ---------------------------------------------------------------- setup

#[allow(clippy::too_many_arguments)] // bevy system params
fn setup_overview(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut mats: ResMut<Assets<ColorMaterial>>,
    mut ui: ResMut<OverviewUi>,
) {
    // overview (minimap) camera — lower-right viewport, render layer 1.
    // Intermediate texture cleared to translucent white; blitted with alpha
    // blending so the map shows through the minimap background.
    commands.spawn((
        Camera2d,
        Camera {
            order: 1,
            is_active: false,
            output_mode: overlay_output_mode(),
            clear_color: ClearColorConfig::Custom(Color::srgba(1.0, 1.0, 1.0, BG_ALPHA)),
            ..default()
        },
        RenderLayers::layer(1),
        OverviewCam,
    ));
    // compass camera — small viewport in the upper-right corner, render layer 2.
    // Intermediate texture cleared transparent + alpha-blended blit: no
    // rectangular background at all, only the white disk entity is visible.
    commands.spawn((
        Camera2d,
        Camera {
            order: 2,
            is_active: false,
            output_mode: overlay_output_mode(),
            clear_color: ClearColorConfig::Custom(Color::srgba(0.0, 0.0, 0.0, 0.0)),
            ..default()
        },
        RenderLayers::layer(2),
        CompassCam,
    ));

    // compass content (compass-local px around (0,0), nominal size for a
    // COMPASS_NOMINAL-sized; scaled to the actual compass rect each frame):
    // white background disk, ring, needle, center dot
    let disk = meshes.add(disk_mesh(17.0, 48));
    ui.compass.push(
        commands
            .spawn((
                Mesh2d(disk),
                MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgba(
                    1.0, 1.0, 1.0, BG_ALPHA,
                )))),
                Transform::from_xyz(0.0, 0.0, 0.0),
                RenderLayers::layer(2),
                Visibility::default(),
            ))
            .id(),
    );
    let ring = meshes.add(quads_mesh(&quads4(ribbon_quads(&ring_pts(14.0, 48), 1.8))));
    ui.compass.push(
        commands
            .spawn((
                Mesh2d(ring),
                MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgba(
                    0.25, 0.25, 0.30, 0.85,
                )))),
                Transform::from_xyz(0.0, 0.0, 1.0),
                RenderLayers::layer(2),
                Visibility::default(),
            ))
            .id(),
    );
    // needle: red north half + gray south half, pointing +y (north)
    let needle_n = meshes.add(tris_mesh(
        &[[0.0, 15.5, 0.0], [-5.2, -8.5, 0.0], [5.2, -8.5, 0.0]],
        &[[0, 1, 2]],
    ));
    let needle_s = meshes.add(tris_mesh(
        &[[0.0, -15.5, 0.0], [-5.2, -8.5, 0.0], [5.2, -8.5, 0.0]],
        &[[0, 2, 1]],
    ));
    ui.needle.push(
        commands
            .spawn((
                Mesh2d(needle_n),
                MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgba(
                    0.85, 0.20, 0.20, 1.0,
                )))),
                Transform::from_xyz(0.0, 0.0, 2.0),
                RenderLayers::layer(2),
                CompassNeedle,
                Visibility::default(),
            ))
            .id(),
    );
    ui.needle.push(
        commands
            .spawn((
                Mesh2d(needle_s),
                MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgba(
                    0.45, 0.45, 0.50, 1.0,
                )))),
                Transform::from_xyz(0.0, 0.0, 2.0),
                RenderLayers::layer(2),
                CompassNeedle,
                Visibility::default(),
            ))
            .id(),
    );
    let dot = meshes.add(disk_mesh(3.0, 16));
    ui.compass.push(
        commands
            .spawn((
                Mesh2d(dot),
                MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgba(
                    0.25, 0.25, 0.30, 1.0,
                )))),
                Transform::from_xyz(0.0, 0.0, 3.0),
                RenderLayers::layer(2),
                Visibility::default(),
            ))
            .id(),
    );

    // viewport indicator: transparent fill (unit quad scaled to the viewport
    // size) + opaque border frame (mesh in local coords, rebuilt on change)
    let fill_mesh = meshes.add(unit_quad_mesh());
    ui.fill = Some(
        commands
            .spawn((
                Mesh2d(fill_mesh),
                MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgba(
                    1.0, 0.55, 0.10, 0.40,
                )))),
                Transform::default(),
                RenderLayers::layer(1),
                IndicatorFill,
                Visibility::Hidden,
            ))
            .id(),
    );
    let border_mesh = meshes.add(quads_mesh(&frame_quads(1.0, 1.0, 0.1)));
    ui.border_mesh = Some(border_mesh.clone());
    ui.border = Some(
        commands
            .spawn((
                Mesh2d(border_mesh),
                MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgba(
                    1.0, 0.55, 0.10, 0.95,
                )))),
                Transform::default(),
                RenderLayers::layer(1),
                IndicatorBorder,
                Visibility::Hidden,
            ))
            .id(),
    );
    // orange dot shown when the viewport rect would be < 10% of the minimap,
    // with a smaller blue center circle (25% radius) -> orange annulus
    let (dot_mesh, dot_center_mesh) = dot_meshes();
    let dot_mesh = meshes.add(dot_mesh);
    let dot_center_mesh = meshes.add(dot_center_mesh);
    ui.dot = Some(
        commands
            .spawn((
                Mesh2d(dot_mesh),
                MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgba(
                    1.0, 0.55, 0.10, 0.95,
                )))),
                Transform::default(),
                RenderLayers::layer(1),
                IndicatorDot,
                Visibility::Hidden,
            ))
            .id(),
    );
    ui.dot_center = Some(
        commands
            .spawn((
                Mesh2d(dot_center_mesh),
                MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgba(
                    0.13, 0.39, 0.92, 0.95,
                )))),
                Transform::default(),
                RenderLayers::layer(1),
                IndicatorDot,
                Visibility::Hidden,
            ))
            .id(),
    );

    // loading spinner: 3/4 arc in unit radius, main render layer above all
    // map content (main camera sits at z=1e6 with far=2e6)
    let spin_mesh = meshes.add(arc_mesh(0.0, 1.5 * std::f64::consts::PI, 24));
    ui.spinner = Some(
        commands
            .spawn((
                Mesh2d(spin_mesh),
                MeshMaterial2d(mats.add(ColorMaterial::from_color(Color::srgba(
                    0.20, 0.20, 0.24, 0.9,
                )))),
                Transform::default(),
                Spinner,
                Visibility::Hidden,
            ))
            .id(),
    );
}

// ---------------------------------------------------------------- update

/// Build the administrative-boundary outline entities (render layer 1, world
/// coordinates). Member ways shared by several relations are drawn once, at
/// the lowest admin_level they belong to; low admin levels get a thicker,
/// darker line.
fn build_boundaries(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    mats: &mut Assets<ColorMaterial>,
    ui: &mut OverviewUi,
    state: &MapState,
) {
    let Some(data) = state.data.as_ref() else { return };
    let origin = state.origin;
    let way_by_id: HashMap<i64, &WayRec> = data.ways.iter().map(|w| (w.id, w)).collect();
    // way id -> (admin level, polyline in app-origin-relative meters)
    let mut best: HashMap<i64, (u32, Vec<V>)> = HashMap::new();
    for rel in &data.boundaries {
        let lvl: u32 = tag(&rel.tags, "admin_level")
            .and_then(|s| s.parse().ok())
            .unwrap_or(10);
        for (wid, _role) in &rel.members {
            let Some(w) = way_by_id.get(wid) else { continue };
            let pts: Vec<V> = w
                .nodes
                .iter()
                .filter_map(|n| data.nodes.get(*n))
                .map(|(la, lo)| {
                    V::new(
                        mercator::lon_to_x(lo) - origin.0,
                        mercator::lat_to_y(la) - origin.1,
                    )
                })
                .collect();
            if pts.len() < 2 {
                continue;
            }
            best.entry(*wid)
                .and_modify(|e| {
                    if lvl < e.0 {
                        e.0 = lvl;
                        e.1 = pts.clone();
                    }
                })
                .or_insert((lvl, pts));
        }
    }
    // bucket by major (admin_level <= 6) / minor
    let mut groups: HashMap<bool, Vec<[V; 4]>> = HashMap::new();
    for (lvl, pts) in best.values() {
        let major = *lvl <= 6;
        let width_px = if major { 2.0 } else { 1.2 };
        let quads = ribbon_quads(pts, width_px / ui.scale);
        groups.entry(major).or_default().extend(quads4(quads));
    }
    for (major, quads) in groups {
        if quads.is_empty() {
            continue;
        }
        let mesh = meshes.add(quads_mesh(&quads));
        let color = if major {
            Color::srgba(0.30, 0.30, 0.36, 0.95)
        } else {
            Color::srgba(0.45, 0.45, 0.52, 0.70)
        };
        let e = commands
            .spawn((
                Mesh2d(mesh),
                MeshMaterial2d(mats.add(ColorMaterial::from_color(color))),
                Transform::from_xyz(0.0, 0.0, if major { 2.0 } else { 1.0 }),
                RenderLayers::layer(1),
                BoundaryOutline,
                Visibility::default(),
            ))
            .id();
        ui.boundary_ents.push(e);
    }
    ui.built = Some((state.data_gen, ui.map_rect.2, ui.map_rect.3));
}

#[allow(clippy::too_many_arguments, clippy::type_complexity)] // bevy system params
fn update_overview(
    mut commands: Commands,
    mut ui: ResMut<OverviewUi>,
    state: Res<MapState>,
    cam: Res<Cam>,
    mut dirty: ResMut<Dirty>,
    time: Res<Time>,
    window_q: Query<&Window>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut mats: ResMut<Assets<ColorMaterial>>,
    mut ov_cam_q: Query<
        (&mut Camera, &mut Projection, &mut Transform),
        (With<OverviewCam>, Without<CompassCam>),
    >,
    mut cp_cam_q: Query<
        (&mut Camera, &mut Projection, &mut Transform),
        (With<CompassCam>, Without<OverviewCam>),
    >,
    mut tf_q: Query<&mut Transform, (Without<OverviewCam>, Without<CompassCam>)>,
    mut vis_q: Query<&mut Visibility>,
) {
    let Ok(window) = window_q.single() else {
        return;
    };
    let win = window.resolution.physical_size();
    let (map_rect, compass_rect) = ui_rects(win);
    let resized = ui.map_rect != map_rect;
    ui.map_rect = map_rect;
    ui.compass_rect = compass_rect;
    let (mx, my, mw, mh) = ui.map_rect;
    let has_data = state.data.is_some();

    // overview mapping from the dataset bounds (kept features only — see
    // `osm::load`: dropped objects like crossing power lines don't count)
    if let Some(data) = state.data.as_ref() {
        if let Some(b) = data.bounds {
            let bw = mercator::lon_to_x(b.2) - mercator::lon_to_x(b.0);
            let bh = mercator::lat_to_y(b.3) - mercator::lat_to_y(b.1);
            ui.bounds_size = (bw.max(1.0), bh.max(1.0));
            ui.bounds_center = DVec2::new(
                mercator::lon_to_x((b.0 + b.2) / 2.0) - state.origin.0,
                mercator::lat_to_y((b.1 + b.3) / 2.0) - state.origin.1,
            );
        }
    }
    // The overview map is NOT zoomed with the main view: it always fits the
    // whole dataset bounds, centered on the bounds center.
    let vp = win.as_dvec2();
    ui.scale = if has_data {
        overview_scale(ui.bounds_size.0, ui.bounds_size.1, mw, mh)
    } else {
        1.0
    };
    ui.center = ui.bounds_center;

    // (re)build boundary outlines on new data or minimap resize
    if has_data && ui.built != Some((state.data_gen, mw, mh)) {
        for e in ui.boundary_ents.drain(..) {
            commands.entity(e).despawn();
        }
        build_boundaries(&mut commands, &mut meshes, &mut mats, &mut ui, &state);
        dirty.0 = true;
    }

    // overview camera: viewport + fit-the-bounds orthographic projection
    for (mut camera, mut proj, mut tf) in ov_cam_q.iter_mut() {
        camera.is_active = has_data;
        camera.viewport = Some(bevy::camera::Viewport {
            physical_position: UVec2::new(mx, my),
            physical_size: UVec2::new(mw, mh),
            depth: 0.0..1.0,
        });
        if let Projection::Orthographic(o) = proj.as_mut() {
            o.scaling_mode = bevy::camera::ScalingMode::Fixed {
                width: mw as f32,
                height: mh as f32,
            };
            o.scale = (1.0 / ui.scale) as f32;
            o.far = 2.0e6;
        }
        tf.translation = Vec3::new(ui.center.x as f32, ui.center.y as f32, 1.0e6);
    }
    // compass camera: viewport in the upper-right corner, 1 world unit = 1 px
    for (mut camera, mut proj, mut tf) in cp_cam_q.iter_mut() {
        camera.is_active = has_data;
        let (cx, cy, cw, ch) = ui.compass_rect;
        camera.viewport = Some(bevy::camera::Viewport {
            physical_position: UVec2::new(cx, cy),
            physical_size: UVec2::new(cw, ch),
            depth: 0.0..1.0,
        });
        if let Projection::Orthographic(o) = proj.as_mut() {
            o.scaling_mode = bevy::camera::ScalingMode::Fixed {
                width: cw as f32,
                height: ch as f32,
            };
            o.scale = 1.0;
            o.far = 2.0e6;
        }
        tf.translation = Vec3::new(0.0, 0.0, 1.0e6);
    }

    // viewport indicator: transparent orange rect at the exact viewport size,
    // rotated with the map — but while it would be smaller than the orange
    // circle (10% of the overview map), the circle is drawn instead; the
    // switch happens exactly when the rect reaches the circle's size
    let (hw, hv, too_small) = indicator_half_extents(vp, cam.ppm, mw, mh, ui.scale);
    if let (Some(fill), Some(border)) = (ui.fill, ui.border) {
        let vis = if has_data && !too_small {
            Visibility::Visible
        } else {
            Visibility::Hidden
        };
        if let Ok(mut tf) = tf_q.get_mut(fill) {
            tf.translation = Vec3::new(cam.center.x as f32, cam.center.y as f32, 50.0);
            tf.rotation = Quat::from_rotation_z(cam.rot as f32);
            tf.scale = Vec3::new((2.0 * hw) as f32, (2.0 * hv) as f32, 1.0);
        }
        if let Ok(mut tf) = tf_q.get_mut(border) {
            tf.translation = Vec3::new(cam.center.x as f32, cam.center.y as f32, 51.0);
            tf.rotation = Quat::from_rotation_z(cam.rot as f32);
            tf.scale = Vec3::ONE;
        }
        // border frame thickness: 2 physical px, in world units
        let t = 2.0 / ui.scale;
        if ui.border_params != Some((hw, hv, t)) {
            if let Some(h) = &ui.border_mesh {
                if let Some(m) = meshes.get_mut(h) {
                    *m = quads_mesh(&frame_quads(hw, hv, t));
                }
            }
            ui.border_params = Some((hw, hv, t));
        }
        for e in [fill, border] {
            if let Ok(mut v) = vis_q.get_mut(e) {
                if *v != vis {
                    *v = vis;
                }
            }
        }
    }
    if let (Some(dot), Some(dot_center)) = (ui.dot, ui.dot_center) {
        let vis = if has_data && too_small {
            Visibility::Visible
        } else {
            Visibility::Hidden
        };
        // dot radius: diameter = 10% of the (square) overview map, in world units
        let r = 0.05 * mw.min(mh) as f64 / ui.scale;
        if let Ok(mut tf) = tf_q.get_mut(dot) {
            tf.translation = Vec3::new(cam.center.x as f32, cam.center.y as f32, 52.0);
            tf.rotation = Quat::from_rotation_z(cam.rot as f32);
            tf.scale = Vec3::new(r as f32, r as f32, 1.0);
        }
        // blue center circle: 25% of the orange radius, on top (z 53)
        if let Ok(mut tf) = tf_q.get_mut(dot_center) {
            tf.translation = Vec3::new(cam.center.x as f32, cam.center.y as f32, 53.0);
            tf.rotation = Quat::from_rotation_z(cam.rot as f32);
            tf.scale = Vec3::new(r as f32, r as f32, 1.0);
        }
        for e in [dot, dot_center] {
            if let Ok(mut v) = vis_q.get_mut(e) {
                if *v != vis {
                    *v = vis;
                }
            }
        }
    }

    // compass content: scale the nominal (COMPASS_NOMINAL-sized) content to the
    // actual compass strip height; the needle points to world north as seen
    // on screen (the main camera rotates the world by `rot`, so the needle
    // needs -rot in the compass camera's unrotated frame)
    let (_, _, _, ch) = ui.compass_rect;
    let cs = ch as f32 / COMPASS_NOMINAL as f32;
    let needle_rot = Quat::from_rotation_z(-cam.rot as f32);
    for e in ui.compass.iter().copied() {
        if let Ok(mut tf) = tf_q.get_mut(e) {
            tf.scale = Vec3::new(cs, cs, 1.0);
        }
    }
    for e in ui.needle.iter().copied() {
        if let Ok(mut tf) = tf_q.get_mut(e) {
            tf.rotation = needle_rot;
            tf.scale = Vec3::new(cs, cs, 1.0);
        }
    }

    // loading spinner at the top-center of the main view
    if let Some(spinner) = ui.spinner {
        if let Ok(mut v) = vis_q.get_mut(spinner) {
            let vis = if state.loading {
                Visibility::Visible
            } else {
                Visibility::Hidden
            };
            if *v != vis {
                *v = vis;
                dirty.0 = true;
            }
        }
        if state.loading {
            ui.spin += time.delta_secs() as f64 * 5.0;
            if let Ok(mut tf) = tf_q.get_mut(spinner) {
                // spinner at the center of the window: screen (vp.x/2, vp.y/2)
                // maps to view (0, 0), i.e. exactly the camera center
                let w = cam.center;
                tf.translation = Vec3::new(w.x as f32, w.y as f32, 5.0e5);
                tf.rotation = Quat::from_rotation_z(ui.spin as f32);
                let s = 30.0 / cam.ppm; // 30 px radius, constant on screen
                tf.scale = Vec3::new(s as f32, s as f32, 1.0);
            }
            dirty.0 = true; // keep animating while loading
        }
    }

    let cur_cam = (cam.center, cam.ppm, cam.rot);
    if resized || ui.last_cam != Some(cur_cam) {
        ui.last_cam = Some(cur_cam);
        dirty.0 = true;
    }
}

// ---------------------------------------------------------------- input

/// Overview/compass interaction: clicking the compass resets the rotation to
/// north-up; dragging inside the overview map pans the main viewport so the
/// grabbed world point stays under the cursor (the viewport indicator is
/// dragged along). Sets [`CursorState::suppress`] while the cursor is over
/// either UI element so the main-map drag pan/rotate does not fire too.
#[allow(clippy::too_many_arguments)] // bevy system params
fn overview_input(
    mut ui: ResMut<OverviewUi>,
    state: Res<MapState>,
    mut drive: ResMut<crate::app::drive::DriveUi>,
    mut drive_index: ResMut<crate::app::drive::DriveIndex>,
    mut cam: ResMut<Cam>,
    mut dirty: ResMut<Dirty>,
    mut cursor_state: ResMut<CursorState>,
    mouse_btn: Res<ButtonInput<MouseButton>>,
    window_q: Query<&Window>,
) {
    let Ok(window) = window_q.single() else {
        return;
    };
    let scale = window.resolution.scale_factor() as f64;
    let cursor = window
        .cursor_position()
        .map(|p| p.as_dvec2() * scale);
    let Some(cur) = cursor else {
        cursor_state.suppress = false;
        ui.drag = None;
        return;
    };
    let has_data = state.data.is_some();
    let in_map = has_data && in_rect(cur, ui.map_rect);
    let in_compass = has_data && in_rect(cur, ui.compass_rect);
    // driving-mode UI: the car toggle button left of the compass and the
    // navigation overlay left of the overview map
    let btn = crate::app::drive::car_button_rect(window.resolution.physical_size());
    let in_car_btn = has_data && in_rect(cur, btn);
    let in_nav = drive.active && in_rect(cur, crate::app::drive::nav_rect(ui.map_rect));
    cursor_state.suppress = in_map || in_compass || in_car_btn || in_nav;
    if !has_data {
        ui.drag = None;
        return;
    }
    let old = (cam.center, cam.rot);
    if mouse_btn.just_pressed(MouseButton::Left) {
        if in_car_btn {
            // click on the car symbol: toggle driving mode
            crate::app::drive::toggle_drive(&mut drive, &mut drive_index, &state, &mut cam, &mut dirty);
        } else if in_compass {
            // click on the compass: reset rotation, north up
            cam.rot = 0.0;
        } else if in_map {
            ui.drag = Some(overview_world_at(ui.center, ui.scale, ui.map_rect, cur) - cam.center);
        }
    }
    if !mouse_btn.pressed(MouseButton::Left) {
        ui.drag = None;
    } else if let Some(off) = ui.drag {
        cam.center = overview_world_at(ui.center, ui.scale, ui.map_rect, cur) - off;
    }
    if (cam.center, cam.rot) != old {
        dirty.0 = true;
    }
}

// ---------------------------------------------------------------- tests

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rects_are_lower_right_map_upper_right_compass() {
        let (map, compass) = ui_rects(UVec2::new(1280, 800));
        let (mx, my, mw, mh) = map;
        assert_eq!(mw, mh, "map is square");
        assert_eq!(mx + mw, 1280 - MARGIN, "map right edge at the margin");
        assert_eq!(my + mh, 800 - MARGIN, "map bottom edge at the margin");
        let (cx, cy, cw, ch) = compass;
        assert_eq!(cw, ch, "compass is square");
        assert_eq!(cw, COMPASS_SIZE, "compass side = nominal * 1.25");
        assert_eq!(cx + cw, 1280 - MARGIN, "compass right edge at the same margin");
        assert_eq!(cy, MARGIN, "compass at the top margin");
        assert!(cw < mw, "compass smaller than the map, in the corner");
        assert!(cy + ch < my, "compass in the upper-right, map in the lower-right");
        // small window: still inside the window
        let (map, compass) = ui_rects(UVec2::new(300, 240));
        assert!(map.0 + map.2 <= 300 && map.1 + map.3 <= 240);
        assert!(map.2 >= 40 && map.3 >= 40);
        assert!(compass.0 + compass.2 <= 300 && compass.1 + compass.3 <= 240);
        assert!(compass.2 >= 24 && compass.3 >= 24);
    }

    #[test]
    fn indicator_switches_circle_to_rect_at_90_percent_of_diameter() {
        let map = (220u32, 220u32);
        let scale = 0.01; // px per world meter
        // circle diameter = 10% of the 220 px map = 22 px on screen;
        // switch when the rect's longest edge reaches 90% of it = 19.8 px
        // viewport with edges 44x22 px (longest 44 >= 19.8): rect, exact size
        let (hw, hv, too_small) =
            indicator_half_extents(DVec2::new(44000.0, 22000.0), 10.0, map.0, map.1, scale);
        assert!(!too_small, "longest edge >= 90% of diameter: draw the rect");
        assert!((hw - 2200.0).abs() < 1e-9 && (hv - 1100.0).abs() < 1e-9, "exact, unclamped");
        // longest edge exactly 19.8 px (90% of 22): rect (threshold inclusive)
        let (hw, _hv, too_small) =
            indicator_half_extents(DVec2::new(19800.0, 10000.0), 10.0, map.0, map.1, scale);
        assert!(!too_small, "longest edge == 90% of diameter: switch to rect");
        assert!((2.0 * hw * scale - 19.8).abs() < 1e-9);
        // longest edge just below (19.6 px < 19.8): circle instead
        let (_hw, _hv, too_small) =
            indicator_half_extents(DVec2::new(19600.0, 10000.0), 10.0, map.0, map.1, scale);
        assert!(too_small, "longest edge < 90% of diameter: draw the circle");
        // tiny viewport: circle, exact size returned unclamped
        let (hw, hv, too_small) =
            indicator_half_extents(DVec2::new(10.0, 8.0), 10.0, map.0, map.1, scale);
        assert!(too_small);
        assert!((hw - 0.5).abs() < 1e-9 && (hv - 0.4).abs() < 1e-9);
    }

    #[test]
    fn dot_meshes_are_annulus_with_25_percent_center() {
        let (outer, center) = dot_meshes();
        fn pos(m: &Mesh) -> &[[f32; 3]] {
            m.attribute(Mesh::ATTRIBUTE_POSITION)
                .unwrap()
                .as_float3()
                .unwrap()
        }
        // outer disk: unit radius, fan of 24 triangles; center: 0.25 radius
        let op = pos(&outer);
        let max_r = op
            .iter()
            .skip(1)
            .map(|p| (p[0] as f64) * (p[0] as f64) + (p[1] as f64) * (p[1] as f64))
            .fold(0.0, f64::max);
        assert!((max_r - 1.0).abs() < 1e-6, "orange radius 1: {max_r}");
        let cp = pos(&center);
        let max_r = cp
            .iter()
            .skip(1)
            .map(|p| (p[0] as f64) * (p[0] as f64) + (p[1] as f64) * (p[1] as f64))
            .fold(0.0, f64::max);
        assert!((max_r - 0.25 * 0.25).abs() < 1e-6, "blue radius 0.25: {max_r}");
        assert_eq!(outer.indices().unwrap().len(), 24 * 3);
        assert_eq!(center.indices().unwrap().len(), 24 * 3);
        // no vertex colors anymore (plain ColorMaterial)
        assert!(outer.attribute(Mesh::ATTRIBUTE_COLOR).is_none());
    }

    #[test]
    fn overview_scale_fits_bounds() {
        // wide bounds in a square viewport: limited by width
        let s = overview_scale(2000.0, 500.0, 200, 200);
        assert!((s - 0.94 * 200.0 / 2000.0).abs() < 1e-12);
        // degenerate bounds: identity
        assert_eq!(overview_scale(0.0, 100.0, 200, 200), 1.0);
    }

    #[test]
    fn world_at_cursor_roundtrip() {
        let rect = (1000, 500, 200, 200);
        let center = DVec2::new(1234.0, -567.0);
        let scale = 0.01;
        // viewport center maps to the overview center
        let c = overview_world_at(center, scale, rect, DVec2::new(1100.0, 600.0));
        assert!((c - center).length() < 1e-9, "center: {c:?}");
        // +x on screen = +x in world; -y on screen (up) = +y in world
        let e = overview_world_at(center, scale, rect, DVec2::new(1100.0 + 50.0, 600.0));
        assert!((e.x - center.x - 50.0 / scale).abs() < 1e-9);
        let n = overview_world_at(center, scale, rect, DVec2::new(1100.0, 600.0 - 30.0));
        assert!((n.y - center.y - 30.0 / scale).abs() < 1e-9);
    }

    #[test]
    fn frame_quads_cover_the_border() {
        let quads = frame_quads(10.0, 5.0, 2.0);
        assert_eq!(quads.len(), 4);
        // bars span the full outer width/height and overlap at the 4 corners:
        // 2*(22*2) + 2*(2*12) = 136; the frame itself is outer 22x12 minus
        // inner 18x8 = 120 (= 136 - 4 corners of 2x2)
        let area: f64 = quads
            .iter()
            .map(|q| (q[1] - q[0]).norm() * (q[3] - q[0]).norm())
            .sum();
        assert!((area - 136.0).abs() < 1e-9, "area {area}");
        let expected_frame = (22.0 * 12.0) - (18.0 * 8.0);
        assert!((area - 4.0 * 2.0 * 2.0 - expected_frame).abs() < 1e-9);
        // bars stay within the outer rect
        for q in &quads {
            for p in q {
                assert!(p.x.abs() <= 11.0 + 1e-9 && p.y.abs() <= 6.0 + 1e-9);
            }
        }
    }
}
