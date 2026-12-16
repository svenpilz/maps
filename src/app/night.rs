//! Night mode for the iso drive mode: the whole scene is darkened and
//! street lamps plus the car's headlights illuminate it with light cones on
//! the ground (see [`super::drive`] for the drive mode itself).
//!
//! ## How it renders
//!
//! Two extra cameras sit between the map camera (order 0) and the UI overlay
//! cameras (orders 3..=7, renumbered to make room — see [`super::overview`]
//! and [`super::drive`]):
//!
//! 1. The darkness camera (order 1) renders no entities at all: its
//!    intermediate texture is cleared to a translucent dark blue and blitted
//!    alpha-blended over the full window — the same mechanism the nav panel
//!    uses for its background. Everything the map camera drew (flat shapes,
//!    3D props, the car) is darkened uniformly; the UI cameras render after
//!    it and stay bright.
//! 2. The light camera (order 2) copies the map camera's transform and
//!    projection every frame and renders ONLY the light-cone entities (render
//!    layer [`LIGHT_LAYER`]): ground-projected cone footprints with a soft
//!    falloff shader ([`LightMaterial`], light.wgsl). Its intermediate
//!    texture is cleared transparent and blitted ADDITIVELY over the
//!    darkened frame, so the cones read as light cutting through the
//!    darkness. Because it is a separate render pass, cones are not
//!    depth-tested against buildings — light shines through walls, accepted
//!    (same pragmatism as flat bridges in iso mode). The cones do follow the
//!    lamp's culling state, though: they inherit the lamp prop's visibility
//!    through the hierarchy (zoom LOD, iso gating, tunnel layer culling —
//!    see [`super::prop::update_props`]) and are hidden while the lamp is
//!    occlusion-dimmed, so a lamp behind a bridge casts no light.
//!
//! Both cameras are inactive unless the iso drive mode is active AND night
//! mode is on, so all other modes render exactly as before.
//!
//! ## Lights
//!
//! - Street lamps ([`super::prop`]): each lamp prop rotates its arm toward
//!   the nearest drivable surface (looked up in the [`super::drive`]
//!   `DriveIndex` at spawn time) and carries two light children: a beam
//!   cone whose walls run from the lamp head at the top straight down to
//!   the ground, and a pool disk on the ground under the head shading a
//!   radial gradient — with their own materials, so beam and pool falloff
//!   tune independently.
//! - Headlights: one entity with two cones in the car's local frame (front =
//!   +y), spawned as a child of the 3D car in [`super::drive`], so they
//!   follow position and heading automatically and point forward.
//! - Tail lights: two short red cones behind the car (rear = -y), also a
//!   child of the 3D car; their material tint switches from dim red to
//!   bright red while braking (same state as the brake-light boxes).
//!
//! ## Toggle
//!
//! N toggles night mode while driving (listed in the controls-hint panel).
//! The state persists across mode switches; the cameras simply deactivate
//! outside the drive mode. `MAPS_NIGHT=1` switches night mode on once the
//! drive mode becomes active (headless verification, like `MAPS_START_MODE`).

use super::camera::Dirty;
use super::drive::ModeUi;
use super::state::MapCamera;
use crate::geom::V;
use bevy::camera::visibility::RenderLayers;
use bevy::camera::CameraOutputMode;
use bevy::prelude::*;
use bevy::render::render_resource::{
    BlendComponent, BlendFactor, BlendOperation, BlendState,
};
use bevy::shader::ShaderRef;
use bevy::sprite_render::{AlphaMode2d, Material2d, Material2dPlugin};
use bevy::asset::{embedded_asset, embedded_path, AssetPath};
use bevy::render::render_resource::AsBindGroup;

/// Render layer of the light-cone entities and the light camera. Layers 0..=5
/// are taken (map, overview, compass, nav panel, mode buttons, controls
/// hint); the darkness camera uses [`DARK_LAYER`].
pub const LIGHT_LAYER: usize = 6;
/// Render layer of the darkness camera (it renders no entities — its layer
/// only keeps the map's layer-0 content out of its intermediate texture).
const DARK_LAYER: usize = 7;

/// The darkness blitted over the whole window while night mode is on:
/// a dark blue at 80% alpha, so the map stays faintly visible underneath.
pub const NIGHT_COLOR: Color = Color::srgba(0.02, 0.03, 0.09, 0.80);

/// Headlight cone tint: warm white, peak intensity in `w`.
pub const HEADLIGHT_TINT: Vec4 = Vec4::new(1.0, 0.96, 0.86, 0.22);
/// Headlight falloff exponents (x: along the cone, y: across it) — a long
/// throw with a gentle lateral fade.
pub const HEADLIGHT_FALLOFF: Vec4 = Vec4::new(1.2, 1.0, 0.0, 0.0);
/// Street-lamp beam tint (the cone walls from the head down to the ground):
/// warm sodium yellow, peak intensity in `w`.
pub const LAMP_BEAM_TINT: Vec4 = Vec4::new(1.0, 0.74, 0.40, 0.07);
/// Beam falloff exponent — gradual, so the beam stays visible along the
/// whole drop from the head to the ground.
pub const LAMP_BEAM_FALLOFF: Vec4 = Vec4::new(1.5, 1.0, 0.0, 0.0);
/// Street-lamp pool tint (the ground disk under the head): peak intensity
/// in `w`.
pub const LAMP_POOL_TINT: Vec4 = Vec4::new(1.0, 0.74, 0.40, 0.14);
/// Pool falloff exponent — a radial gradient: bright center under the head,
/// fading smoothly to zero at the rim. The across exponent is unused (the
/// lamp UVs carry v = 0; the beam's soft horizontal profile comes from the
/// front and back walls accumulating).
pub const LAMP_POOL_FALLOFF: Vec4 = Vec4::new(2.0, 1.0, 0.0, 0.0);
/// Tail-light cone tint while rolling: dim red (the tail lights are on
/// whenever the headlights are).
pub const TAILLIGHT_TINT_OFF: Vec4 = Vec4::new(1.0, 0.12, 0.08, 0.10);
/// Tail-light cone tint while braking: bright red. drive_frame switches
/// between the two on the same brake state as the car's brake-light boxes.
pub const TAILLIGHT_TINT_ON: Vec4 = Vec4::new(1.0, 0.12, 0.08, 0.32);
/// Tail-light falloff exponents — short range, quick fade.
pub const TAILLIGHT_FALLOFF: Vec4 = Vec4::new(1.5, 1.0, 0.0, 0.0);

/// Night-mode state. The toggle itself lives here; the cameras gate on
/// `on && mode.is_driving()` every frame in [`night_frame`].
#[derive(Resource, Default)]
pub struct NightState {
    pub on: bool,
    /// Whether the MAPS_NIGHT env hook has been applied (once per run).
    env_checked: bool,
}

/// Light-cone material: a flat color whose alpha is shaped per fragment from
/// the cone's UVs (light.wgsl) — x = 0 at the apex .. 1 at the far arc,
/// y = -1 .. 1 across the cone. Rendered through the light camera's
/// additive blit, so the fragment color adds light over the darkened frame.
#[derive(Asset, TypePath, AsBindGroup, Clone, Debug)]
pub struct LightMaterial {
    /// rgb: light color; a: peak intensity.
    #[uniform(0)]
    pub tint: Vec4,
    /// x: falloff exponent along the cone, y: across it.
    #[uniform(1)]
    pub falloff: Vec4,
}

impl Material2d for LightMaterial {
    fn fragment_shader() -> ShaderRef {
        ShaderRef::Path(AssetPath::from_path_buf(embedded_path!("light.wgsl")).with_source("embedded"))
    }
    fn alpha_mode(&self) -> AlphaMode2d {
        // Alpha-blended within the light camera's (transparent-cleared)
        // intermediate texture; the camera's additive blit turns the result
        // into pure added light over the frame.
        AlphaMode2d::Blend
    }
}

/// Marker for the darkness camera (order 1).
#[derive(Component)]
pub struct NightDarkCam;
/// Marker for the light camera (order 2).
#[derive(Component)]
pub struct NightLightCam;

pub struct NightPlugin;

impl Plugin for NightPlugin {
    fn build(&self, app: &mut App) {
        embedded_asset!(app, "light.wgsl");
        app.add_plugins(Material2dPlugin::<LightMaterial>::default());
        app.init_resource::<NightState>();
        app.add_systems(Startup, setup_night);
        app.add_systems(Update, night_frame.after(super::camera::apply_camera));
    }
}

/// Additive blit for the light camera: the intermediate texture's content is
/// added onto the frame as-is (its transparent-cleared background adds
/// nothing), so cone fragments read as pure added light.
fn additive_blend() -> BlendState {
    BlendState {
        color: BlendComponent {
            src_factor: BlendFactor::One,
            dst_factor: BlendFactor::One,
            operation: BlendOperation::Add,
        },
        alpha: BlendComponent {
            src_factor: BlendFactor::One,
            dst_factor: BlendFactor::One,
            operation: BlendOperation::Add,
        },
    }
}

fn setup_night(mut commands: Commands) {
    // darkness camera (order 1, between the map camera and the UI cameras):
    // full window, no entities — the intermediate texture is cleared to the
    // translucent night color and alpha-blended over the frame.
    commands.spawn((
        Camera2d,
        Camera {
            order: 1,
            is_active: false,
            output_mode: CameraOutputMode::Write {
                blend_state: Some(BlendState::ALPHA_BLENDING),
                clear_color: bevy::camera::ClearColorConfig::None,
            },
            clear_color: bevy::camera::ClearColorConfig::Custom(NIGHT_COLOR),
            ..default()
        },
        RenderLayers::layer(DARK_LAYER),
        NightDarkCam,
    ));
    // light camera (order 2): copies the map camera's view every frame and
    // renders only the light cones; additive blit over the darkened frame.
    commands.spawn((
        Camera2d,
        Camera {
            order: 2,
            is_active: false,
            output_mode: CameraOutputMode::Write {
                blend_state: Some(additive_blend()),
                clear_color: bevy::camera::ClearColorConfig::None,
            },
            clear_color: bevy::camera::ClearColorConfig::Custom(Color::srgba(0.0, 0.0, 0.0, 0.0)),
            ..default()
        },
        RenderLayers::layer(LIGHT_LAYER),
        NightLightCam,
    ));
}

/// Night-mode frame update: the N-key toggle, the env hook, and the two
/// cameras. Runs after `apply_camera` so the light camera copies the map
/// camera's final transform/projection of this frame.
#[allow(clippy::too_many_arguments)] // bevy system params
pub(crate) fn night_frame(
    mode_ui: Res<ModeUi>,
    mut night: ResMut<NightState>,
    keys: Res<ButtonInput<KeyCode>>,
    map_cam_q: Query<
        (&Transform, &Projection),
        (With<MapCamera>, Without<NightLightCam>, Without<NightDarkCam>),
    >,
    mut light_cam_q: Query<
        (&mut Camera, &mut Transform, &mut Projection),
        (With<NightLightCam>, Without<MapCamera>, Without<NightDarkCam>),
    >,
    mut dark_cam_q: Query<
        &mut Camera,
        (With<NightDarkCam>, Without<MapCamera>, Without<NightLightCam>),
    >,
    mut lamp_head_q: Query<
        (&mut super::prop::LampHead, &mut MeshMaterial2d<super::prop::PropMaterial>),
    >,
    mut prop_mats: ResMut<Assets<super::prop::PropMaterial>>,
    mut dirty: ResMut<Dirty>,
) {
    let driving = mode_ui.mode.is_driving();
    // headless verification hook (like MAPS_START_MODE): MAPS_NIGHT=1
    // switches night mode on once the drive mode becomes active
    if !night.env_checked && driving {
        night.env_checked = true;
        if std::env::var("MAPS_NIGHT").as_deref() == Ok("1") {
            night.on = true;
            dirty.set();
        }
    }
    if driving && keys.just_pressed(KeyCode::KeyN) {
        night.on = !night.on;
        dirty.set();
    }
    let active = driving && night.on;
    for mut cam in dark_cam_q.iter_mut() {
        if cam.is_active != active {
            cam.is_active = active;
            dirty.set();
        }
    }
    // street lamp heads: switch between dim (day/off) and bright (night/on)
    // — the head's material tint carries the lamp's light color when on
    for (mut head, mat) in lamp_head_q.iter_mut() {
        if head.on != active {
            head.on = active;
            if let Some(m) = prop_mats.get_mut(&mat.0) {
                if active {
                    // "on": full brightness in the lamp's light color
                    m.tint = Vec4::new(head.color[0], head.color[1], head.color[2], 1.0);
                } else {
                    // "off": dim warm gray
                    m.tint = Vec4::new(
                        head.color[0] * 0.55,
                        head.color[1] * 0.55,
                        head.color[2] * 0.55,
                        1.0,
                    );
                }
            }
            dirty.set();
        }
    }
    let Ok((map_tf, map_proj)) = map_cam_q.single() else {
        return;
    };
    for (mut cam, mut tf, mut proj) in light_cam_q.iter_mut() {
        if cam.is_active != active {
            cam.is_active = active;
            dirty.set();
        }
        if active {
            // same world view as the map camera, so the cones sit exactly on
            // the ground where the map draws them
            *tf = map_tf.clone();
            *proj = map_proj.clone();
        }
    }
}

// ---------------------------------------------------------------- cone meshes

/// Push one light-cone footprint (a circular sector on the ground) into raw
/// mesh buffers. `apex` is the sector's tip, `angle` its center direction
/// (radians), `half_angle` its half opening, `length` its reach in meters.
/// UVs: x = 0 at the apex .. 1 at the far arc, y = -1 .. 1 across the cone —
/// the light shader shapes its falloff from them. `rings` x `segs` quads.
fn push_cone(
    positions: &mut Vec<[f32; 3]>,
    uvs: &mut Vec<[f32; 2]>,
    indices: &mut Vec<u32>,
    apex: V,
    angle: f64,
    half_angle: f64,
    length: f64,
    rings: usize,
    segs: usize,
) {
    let base = positions.len() as u32;
    let row = segs as u32 + 1;
    for r in 0..=rings {
        let t = r as f64 / rings as f64;
        let rad = t * length;
        for s in 0..=segs {
            let f = s as f64 / segs as f64 * 2.0 - 1.0; // -1 .. 1 across
            let a = angle + f * half_angle;
            positions.push([
                (apex.x + a.cos() * rad) as f32,
                (apex.y + a.sin() * rad) as f32,
                0.0,
            ]);
            uvs.push([t as f32, f as f32]);
        }
    }
    for r in 0..rings as u32 {
        for s in 0..segs as u32 {
            let a = base + r * row + s;
            let b = a + 1;
            let c = a + row;
            let d = c + 1;
            // counterclockwise seen from +z
            indices.extend_from_slice(&[a, b, d, a, d, c]);
        }
    }
}

fn cones_mesh(cones: &[(V, f64, f64, f64)], rings: usize, segs: usize) -> Mesh {
    let mut positions = Vec::new();
    let mut uvs = Vec::new();
    let mut indices = Vec::new();
    for &(apex, angle, half_angle, length) in cones {
        push_cone(
            &mut positions,
            &mut uvs,
            &mut indices,
            apex,
            angle,
            half_angle,
            length,
            rings,
            segs,
        );
    }
    Mesh::new(
        bevy::mesh::PrimitiveTopology::TriangleList,
        bevy::asset::RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
    .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uvs)
    .with_inserted_indices(bevy::mesh::Indices::U32(indices))
}

/// The car's headlights: two cones in the car's local frame (front = +y, same
/// convention as `prop::car_mesh`), apexes at the front corners, toed out
/// slightly so the beams point forward and spread over the street. ~7 m
/// reach, 20° half opening — short and wide. Spawned as a child of the 3D
/// car entity (see [`super::drive`]), so they follow its position and
/// heading.
pub fn headlight_mesh() -> Mesh {
    let toe = 8.0f64.to_radians();
    let half = 20.0f64.to_radians();
    cones_mesh(
        &[
            (V::new(-0.30, 0.90), std::f64::consts::FRAC_PI_2 + toe, half, 7.0),
            (V::new(0.30, 0.90), std::f64::consts::FRAC_PI_2 - toe, half, 7.0),
        ],
        6,
        12,
    )
}

/// The car's tail lights: two short red cones in the car's local frame
/// (rear = -y), apexes at the rear corners, toed out slightly. ~3.5 m
/// reach, 25° half opening — short and wide. Spawned as a child of the 3D
/// car entity (see [`super::drive`]); the material tint switches from dim
/// red to bright red while braking (see [`TAILLIGHT_TINT_OFF`] /
/// [`TAILLIGHT_TINT_ON`]).
pub fn taillight_mesh() -> Mesh {
    let toe = 15.0f64.to_radians();
    let half = 25.0f64.to_radians();
    cones_mesh(
        &[
            (
                V::new(-0.30, -0.95),
                -std::f64::consts::FRAC_PI_2 - toe,
                half,
                3.5,
            ),
            (
                V::new(0.30, -0.95),
                -std::f64::consts::FRAC_PI_2 + toe,
                half,
                3.5,
            ),
        ],
        4,
        10,
    )
}

/// Fan mesh from `source` to a ground ring of `radius` centered under it
/// (ring at z = 0.02): with the source high up this builds a cone's walls
/// (the lamp beam), with the source on the ground a disk (the lamp pool).
/// UVs: x = 0 at the source .. 1 at the ring, y = 0 — the light shader
/// shapes its falloff from them; the across shaping is unused (v = 0), the
/// beam's soft horizontal profile comes from the front and back walls
/// accumulating additively.
fn lamp_fan_mesh(source: [f32; 3], radius: f32, segs: u32) -> Mesh {
    let mut positions = vec![source];
    let mut uvs = vec![[0.0f32, 0.0f32]];
    let mut indices = Vec::with_capacity(segs as usize * 3);
    for i in 0..segs {
        let a = i as f32 / segs as f32 * std::f32::consts::TAU;
        positions.push([
            source[0] + a.cos() * radius,
            source[1] + a.sin() * radius,
            0.02,
        ]);
        uvs.push([1.0, 0.0]);
    }
    for i in 0..segs {
        indices.extend_from_slice(&[0, 1 + i, 1 + (i + 1) % segs]);
    }
    Mesh::new(
        bevy::mesh::PrimitiveTopology::TriangleList,
        bevy::asset::RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
    .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uvs)
    .with_inserted_indices(bevy::mesh::Indices::U32(indices))
}

/// The street lamp's beam: the walls of a cone from the light source at the
/// top — the lamp head at the arm's end (+x local, ~4.5 m up, see
/// `prop::lamp_mesh`) — straight down to the ground ring under it, so the
/// light visibly starts at the head and shines towards the ground. Spawned
/// as a child of the lamp prop entity (see [`super::prop`]).
pub fn lamp_beam_mesh() -> Mesh {
    lamp_fan_mesh([0.6, 0.0, 4.5], 6.5, 24)
}

/// The street lamp's pool: the ground disk under the head where the beam
/// lands, shading a radial gradient from its center to the rim. Keeps the
/// pool visible in the top-down view, where the beam walls are edge-on.
/// Spawned as a child of the lamp prop entity (see [`super::prop`]).
pub fn lamp_pool_mesh() -> Mesh {
    lamp_fan_mesh([0.6, 0.0, 0.02], 6.5, 24)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn positions(m: &Mesh) -> &[[f32; 3]] {
        m.attribute(Mesh::ATTRIBUTE_POSITION).unwrap().as_float3().unwrap()
    }

    fn uvs(m: &Mesh) -> &[[f32; 2]] {
        match m.attribute(Mesh::ATTRIBUTE_UV_0).unwrap() {
            bevy::mesh::VertexAttributeValues::Float32x2(v) => v,
            other => panic!("unexpected uv attribute: {other:?}"),
        }
    }

    #[test]
    fn cone_mesh_spans_apex_to_arc_with_shaped_uvs() {
        let apex = V::new(1.0, 2.0);
        let m = cones_mesh(&[(apex, 0.0, 0.5, 10.0)], 4, 8);
        let pos = positions(&m);
        let uv = uvs(&m);
        assert_eq!(pos.len(), uv.len());
        assert_eq!(pos.len(), 5 * 9, "(rings+1) x (segs+1) vertices");
        // apex row: all vertices at the apex, u = 0
        for i in 0..9 {
            assert!((pos[i][0] - 1.0).abs() < 1e-6 && (pos[i][1] - 2.0).abs() < 1e-6);
            assert_eq!(uv[i][0], 0.0);
        }
        // far arc: distance == length, u = 1
        for i in 4 * 9..5 * 9 {
            let d = ((pos[i][0] as f64 - 1.0).powi(2) + (pos[i][1] as f64 - 2.0).powi(2)).sqrt();
            assert!((d - 10.0).abs() < 1e-4, "arc distance {d}");
            assert_eq!(uv[i][0], 1.0);
        }
        // v spans -1 .. 1 across the cone
        assert_eq!(uv[0][1], -1.0);
        assert_eq!(uv[8][1], 1.0);
        // all vertices inside the sector: within length of the apex and
        // within the half angle of the center direction
        for p in pos {
            let dx = p[0] as f64 - 1.0;
            let dy = p[1] as f64 - 2.0;
            assert!(dx * dx + dy * dy <= 100.0 + 1e-3);
            assert!(dy.abs() <= dx * 0.5f64.tan() + 1e-4, "outside the half angle: {p:?}");
        }
    }

    #[test]
    fn headlights_point_forward_from_the_front_corners() {
        let m = headlight_mesh();
        let pos = positions(&m);
        // two cones x (6+1) x (12+1) vertices
        assert_eq!(pos.len(), 2 * 7 * 13);
        for p in pos {
            // front = +y: every vertex at or ahead of the apexes (y = 0.90);
            // the toe-out keeps the beams within a forward-facing wedge
            assert!(p[1] >= 0.90 - 1e-6, "behind the apex: {p:?}");
            assert!(p[1] <= 0.90 + 7.0 + 1e-4, "beyond the reach: {p:?}");
        }
        // both headlights present: geometry on the left and the right
        assert!(pos.iter().any(|p| p[0] < -0.3));
        assert!(pos.iter().any(|p| p[0] > 0.3));
        // the beams reach forward, not sideways: max |x| stays well below the
        // forward reach
        let max_x = pos.iter().map(|p| p[0].abs()).fold(0.0f32, f32::max);
        assert!(max_x < 8.0, "beams spread too wide: {max_x}");
    }

    #[test]
    fn taillights_point_backward_from_the_rear_corners() {
        let m = taillight_mesh();
        let pos = positions(&m);
        // two cones x (4+1) x (10+1) vertices
        assert_eq!(pos.len(), 2 * 5 * 11);
        for p in pos {
            // rear = -y: every vertex at or behind the apexes (y = -0.95)
            assert!(p[1] <= -0.95 + 1e-6, "ahead of the apex: {p:?}");
            assert!(p[1] >= -0.95 - 3.5 - 1e-4, "beyond the reach: {p:?}");
        }
        // both tail lights present: geometry on the left and the right
        assert!(pos.iter().any(|p| p[0] < -0.3));
        assert!(pos.iter().any(|p| p[0] > 0.3));
    }

    #[test]
    fn lamp_beam_starts_at_the_head_and_reaches_the_ground() {
        let m = lamp_beam_mesh();
        let pos = positions(&m);
        let uv = uvs(&m);
        assert_eq!(pos.len(), 25, "apex + 24 ring vertices");
        // the source at the top: the apex sits at the lamp head (~4.5 m up,
        // at the arm's end x = 0.6)
        assert_eq!(pos[0], [0.6, 0.0, 4.5]);
        assert_eq!(uv[0], [0.0, 0.0]);
        // the ring: on the ground under the head, at the pool radius
        for i in 1..pos.len() {
            let p = pos[i];
            assert!((p[2] - 0.02).abs() < 1e-6, "ring on the ground: {p:?}");
            let d = ((p[0] as f64 - 0.6).powi(2) + (p[1] as f64).powi(2)).sqrt();
            assert!((d - 6.5).abs() < 1e-4, "ring radius {d}");
            assert_eq!(uv[i], [1.0, 0.0]);
        }
    }

    #[test]
    fn lamp_pool_is_a_ground_disk_under_the_head() {
        let m = lamp_pool_mesh();
        let pos = positions(&m);
        let uv = uvs(&m);
        assert_eq!(pos.len(), 25, "center + 24 ring vertices");
        // the center on the ground directly under the head (x = 0.6)
        assert_eq!(pos[0], [0.6, 0.0, 0.02]);
        assert_eq!(uv[0], [0.0, 0.0]);
        for i in 1..pos.len() {
            let p = pos[i];
            assert!((p[2] - 0.02).abs() < 1e-6, "ring on the ground: {p:?}");
            let d = ((p[0] as f64 - 0.6).powi(2) + (p[1] as f64).powi(2)).sqrt();
            assert!((d - 6.5).abs() < 1e-4, "ring radius {d}");
            assert_eq!(uv[i], [1.0, 0.0]);
        }
        // the pool is wide: it reaches far out over the street (+x) and back
        // behind the post
        let min_x = pos.iter().map(|p| p[0]).fold(f32::INFINITY, f32::min);
        let max_x = pos.iter().map(|p| p[0]).fold(f32::NEG_INFINITY, f32::max);
        assert!(min_x < -5.0, "pool reaches back: {min_x}");
        assert!(max_x > 7.0, "pool reaches out over the street: {max_x}");
    }

    #[test]
    fn night_state_defaults_off() {
        let n = NightState::default();
        assert!(!n.on);
        assert!(!n.env_checked);
    }
}
