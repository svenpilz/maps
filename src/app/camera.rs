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
}

impl Default for Cam {
    fn default() -> Self {
        Cam {
            center: DVec2::ZERO,
            ppm: 1.0 / crate::mercator::ground_meters_per_pixel(crate::app::DEFAULT_ZOOM),
            rot: 0.0,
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
#[derive(Resource, Default)]
pub struct Dirty(pub bool);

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
    }
}

pub(crate) fn apply_camera(
    cam: Res<Cam>,
    mut q: Query<(&mut Transform, &mut Projection), With<crate::app::state::MapCamera>>,
    window_q: Query<&Window>,
) {
    let Ok(window) = window_q.single() else {
        return;
    };
    let vp = window.resolution.physical_size();
    for (mut tf, mut proj) in q.iter_mut() {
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
            // so the far plane must cover that distance
            o.far = 2.0e6;
        }
    }
}

fn request_redraw_if_dirty(
    mut dirty: ResMut<Dirty>,
    mut redraw: MessageWriter<bevy::window::RequestRedraw>,
) {
    if dirty.0 {
        redraw.write(bevy::window::RequestRedraw);
        dirty.0 = false;
    }
}
