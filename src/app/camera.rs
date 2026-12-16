//! Camera state (center / zoom / rotation) and its bevy-side application.
//! Input handling lives in [`crate::app::input`].
//!
//! World space is web-mercator meters relative to the app origin. The bevy
//! camera is an orthographic 2d camera with a `Fixed` projection of
//! (viewport px) and `scale = 1/ppm`, so exactly `ppm` pixels per meter.
//! All input math is done against this exact mapping (screen y is down,
//! world y is up):
//!   view  = ((s.x - vp.x/2)/ppm, (vp.y/2 - s.y)/ppm)
//!   world = center + R(rot) * view

use bevy::math::DVec2;
use bevy::prelude::*;

#[derive(Resource)]
pub struct Cam {
    /// App-origin-relative mercator meters.
    pub center: DVec2,
    /// Pixels per meter.
    pub ppm: f64,
    /// Rotation, radians.
    pub rot: f64,
    /// Camera tilt from top-down, radians (0 in all 2D modes; ramps in with
    /// the zoom in the isometric drive mode, see [`super::iso`]).
    pub pitch: f64,
}

impl Default for Cam {
    fn default() -> Self {
        Cam {
            center: DVec2::ZERO,
            ppm: 1.0 / crate::mercator::ground_meters_per_pixel(crate::app::DEFAULT_ZOOM),
            rot: 0.0,
            pitch: 0.0,
        }
    }
}

/// OSM-style zoom level for a given pixels-per-meter (ground meters).
pub fn camera_zoom(ppm: f64) -> f64 {
    let mpp = 1.0 / ppm.max(1e-9);
    (2.0 * std::f64::consts::PI * crate::mercator::EARTH_RADIUS * crate::mercator::ref_cos()
        / (256.0 * mpp))
    .log2()
}

/// Set when any system changed visual state; drives render-on-change.
///
/// Also carries the explicit scene-readiness signal the screenshot capture
/// waits on (see [`super::shot`], [`super::autoshot`]): `gen` counts
/// visual-state changes (every [`Dirty::set`]), and `rendered` is `gen` as
/// of the last frame boundary — copied by [`acknowledge_frame`] in the
/// `Last` schedule, after all Update/PostUpdate work is applied. The
/// frame's render runs after the main schedules, so `rendered == gen`
/// means the previous frame's render included all current visual state:
/// a capture spawned now is guaranteed to show the complete scene, with
/// no settle timer.
#[derive(Resource, Default)]
pub struct Dirty {
    /// Visual state changed since the last redraw request.
    pub pending: bool,
    /// Counts visual-state changes.
    pub gen: u64,
    /// `gen` as of the last frame boundary (see above).
    pub rendered: u64,
}

impl Dirty {
    /// Mark visual state changed: request a redraw and advance the
    /// readiness generation.
    pub fn set(&mut self) {
        self.pending = true;
        self.gen += 1;
    }

    /// Request a redraw WITHOUT marking a visual-state change (keeps frames
    /// coming, e.g. while driving) — does not advance the readiness
    /// generation, so the screenshot ready signal can still fire.
    pub fn redraw(&mut self) {
        self.pending = true;
    }
}

pub struct CameraPlugin;

impl Plugin for CameraPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Cam>();
        app.init_resource::<super::input::TouchState>();
        app.init_resource::<super::input::CursorState>();
        app.init_resource::<Dirty>();
        app.add_systems(
            Update,
            (
                super::input::controls,
                super::input::quit_on_close_or_esc,
                apply_camera,
                request_redraw_if_dirty,
            )
                .chain(),
        );
        app.add_systems(Last, acknowledge_frame);
    }
}

pub(crate) fn apply_camera(
    cam: Res<Cam>,
    enc: Res<super::iso::IsoEncoding>,
    mut q: Query<(&mut Transform, &mut Projection), With<crate::app::state::MapCamera>>,
    window_q: Query<&Window>,
) {
    let Ok(window) = window_q.single() else {
        return;
    };
    let vp = window.resolution.physical_size();
    for (mut tf, mut proj) in q.iter_mut() {
        if enc.active {
            // isometric mode: tilted camera pulled back along the view
            // direction (see super::iso). The pullback distance and near/far
            // come from iso::cam_geometry.
            let (sin_p, cos_p) = (cam.pitch.sin(), cam.pitch.cos());
            let (dist, near, far) = super::iso::cam_geometry(&cam, vp);
            // camera sits behind the view center along the view direction:
            // center - Rz(rot) * (0, sin(p)*dist, -cos(p)*dist)
            let off = DVec2::from_angle(cam.rot).rotate(DVec2::new(0.0, -sin_p * dist));
            tf.translation = Vec3::new(
                (cam.center.x + off.x) as f32,
                (cam.center.y + off.y) as f32,
                (cos_p * dist) as f32,
            );
            tf.rotation = Quat::from_rotation_z(cam.rot as f32)
                * Quat::from_rotation_x(cam.pitch as f32);
            if let Projection::Orthographic(o) = proj.as_mut() {
                o.scaling_mode = bevy::camera::ScalingMode::Fixed {
                    width: vp.x as f32,
                    height: vp.y as f32,
                };
                o.scale = (1.0 / cam.ppm) as f32;
                o.near = near as f32;
                o.far = far as f32;
            }
            continue;
        }
        // stay above all layer z values incl. OSM layer offsets (layer*1000)
        tf.translation = Vec3::new(cam.center.x as f32, cam.center.y as f32, 1.0e6);
        tf.rotation = Quat::from_rotation_z(cam.rot as f32);
        if let Projection::Orthographic(o) = proj.as_mut() {
            // fixed viewport in physical pixels; scale = 1/ppm -> ppm px/m
            o.scaling_mode = bevy::camera::ScalingMode::Fixed {
                width: vp.x as f32,
                height: vp.y as f32,
            };
            o.scale = (1.0 / cam.ppm) as f32;
            // camera sits at z=1e6; content z = layer.z() + osm_layer*1000,
            // so the far plane must cover that distance. near is the
            // Camera2d default (negative, so positive-z ordering works);
            // restore it in case the iso path changed it.
            o.near = -1000.0;
            o.far = 2.0e6;
        }
    }
}

fn request_redraw_if_dirty(
    mut dirty: ResMut<Dirty>,
    mut redraw: MessageWriter<bevy::window::RequestRedraw>,
) {
    if dirty.pending {
        redraw.write(bevy::window::RequestRedraw);
        dirty.pending = false;
    }
}

/// Frame-boundary acknowledgment for the screenshot readiness signal: runs
/// in `Last`, after all Update/PostUpdate work is applied; the frame's
/// render runs after the main schedules, so copying `gen` to `rendered`
/// here means this frame's render includes all visual state up to `gen`.
fn acknowledge_frame(mut dirty: ResMut<Dirty>) {
    dirty.rendered = dirty.gen;
}
