//! Isometric 3D drive mode: a tilted camera that reuses the entire 2D render
//! path (same shape entities, same materials, same pattern shader, same draw
//! order). Nothing here changes how the other modes render.
//!
//! ## Camera
//!
//! The map camera stays an orthographic `Camera2d`; in iso mode it is rotated
//! by `pitch` around its local X axis (after the usual Z rotation) and pulled
//! back along the view direction, so the ground plane is seen foreshortened
//! and objects with real z heights (extruded buildings, props, the 3D car)
//! stand up. `pitch` ramps in with the zoom ([`iso_pitch`]): zoomed out the
//! view is top-down like 2D, zoomed in it tilts toward the RC-car perspective.
//!
//! ## Draw order under tilt
//!
//! All flat map shapes render through the blend path in every mode (see
//! [`super::material::PatternMaterial::alpha_mode`]): bevy sorts transparent
//! 2D items by entity world z on the CPU and blend items do not write depth,
//! so no two flat shapes can z-fight — their order is the exact draw order
//! (OSM layer * 1000 + render-layer z + rank), the same order 2D uses. In 2D
//! top-down this is identical to depth-testing (depth is a pure monotonic
//! function of z there). Under a tilted camera the depth buffer CANNOT
//! resolve draw-order z gaps: the f32 view transform mixes the km-scale
//! world x/y into the depth with millimetre rounding noise, orders of
//! magnitude above any encodable gap — overlapping shapes fought per pixel
//! and the winner flipped as the camera moved (the flicker the old
//! depth-resolution-sized gaps invited). Real 3D
//! geometry (props, extruded buildings, the RC car) stays opaque and
//! depth-tested: its centimetre-to-metre height differences are far above
//! that noise, and the flat map still depth-tests against it per pixel for
//! correct occlusion in both directions.
//!
//! The iso z encoding ([`IsoEncoding`]) is therefore a pure sort key: a
//! constant, strictly monotonic encoding of the same draw order, with gaps
//! sized only for f32 distinctness of the sort key. The total spread is
//! ~5e-3 m, so the encoded map stays physically at ground level (the car's
//! wheels clear it) and the parallax is sub-pixel at every zoom. Being
//! camera-independent, it needs no re-encoding while iso mode stays active.
//!
//! Bridges get no estimated ground height (they stay flat at their encoded
//! z) — they look wrong in iso mode, which is accepted.

use super::camera::{Cam, Dirty};
use super::drive::{drive_frame, Mode, ModeUi};
use super::state::LayerEntity;
use bevy::math::DVec2;
use bevy::prelude::*;

/// Maximum camera tilt from top-down (radians) at high zoom.
pub const MAX_PITCH: f64 = 35.0 * std::f64::consts::PI / 180.0;
/// Zoom at which the tilt starts ramping in (below: top-down like 2D).
pub const PITCH_ZOOM_START: f64 = 15.0;
/// Zoom at which the tilt reaches [`MAX_PITCH`].
pub const PITCH_ZOOM_END: f64 = 20.0;
/// Maximum content height (m) the iso near/far planes cover. Building
/// extrusion clamps to this so nothing pokes through the near plane.
pub const H_MAX: f32 = 128.0;

/// Camera tilt for an OSM-style zoom level: smoothstep ramp from 0 at
/// [`PITCH_ZOOM_START`] to [`MAX_PITCH`] at [`PITCH_ZOOM_END`].
pub fn iso_pitch(zoom: f64) -> f64 {
    let t = ((zoom - PITCH_ZOOM_START) / (PITCH_ZOOM_END - PITCH_ZOOM_START)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t) * MAX_PITCH
}

/// The z re-encoding for iso mode: a pure draw-order sort key. All gaps are
/// constant (camera-independent) and sized only for f32 distinctness of the
/// sort key at the encoding's magnitude — the depth buffer plays no role in
/// flat-shape ordering anymore (see the module doc), so the gaps no longer
/// track the depth resolution. The total spread (~5e-3 m worst case) keeps
/// the encoded map physically at ground level and the parallax sub-pixel.
#[derive(Resource, Clone, Copy)]
pub struct IsoEncoding {
    /// True while iso mode is active (entities carry encoded z).
    pub active: bool,
    /// z step per OSM layer.
    pub z_per_osm_layer: f32,
    /// z step per render-layer z unit.
    pub z_per_layer_z: f32,
    /// z step per shape rank within its (z_off, layer) bucket.
    pub z_per_rank: f32,
    /// z above all encoded map shapes (car, spinners, dimmed ghosts).
    pub top: f32,
}

/// z step per shape rank — the smallest draw-order step. At the encoding's
/// largest magnitude (~5.4e-3, extreme layer 16 + layer z 64 + rank 4096)
/// one f32 ulp is ~6.5e-10, so rank steps stay distinct even there; at
/// realistic magnitudes (~6e-4) the margin is ~15 ulps.
const Z_PER_RANK: f32 = 1e-9;
/// z step per render-layer z unit: keeps 2048 ranks (2.05e-6) below half a
/// layer step (2.5e-6), so ranks never spill into the next render layer.
const Z_PER_LAYER_Z: f32 = 5e-6;
/// z step per OSM layer: covers the whole render-layer spread (max layer z
/// 50 -> 2.5e-4, plus the rank spread) with margin.
const Z_PER_OSM_LAYER: f32 = 3.2e-4;
/// Above every encodable shape (|z_off| <= 16000, layer z <= 64,
/// rank < 4096 -> max encode ~5.5e-3).
const TOP: f32 = 8e-3;

impl Default for IsoEncoding {
    fn default() -> Self {
        IsoEncoding {
            active: false,
            z_per_osm_layer: Z_PER_OSM_LAYER,
            z_per_layer_z: Z_PER_LAYER_Z,
            z_per_rank: Z_PER_RANK,
            top: TOP,
        }
    }
}

impl IsoEncoding {
    /// Encoded z for a shape with the given 2D draw-order components.
    pub fn encode(&self, z_off: f32, layer_z: f32, rank: u32) -> f32 {
        (z_off / 1000.0) * self.z_per_osm_layer + layer_z * self.z_per_layer_z + rank as f32 * self.z_per_rank
    }
}

/// Camera pullback distance and near/far for the tilted view. `y_vis` is the
/// visible ground half-height in the view frame (foreshortened by cos(pitch))
/// plus a small margin. Used by [`super::camera::apply_camera`].
pub(crate) fn cam_geometry(cam: &Cam, vp: UVec2) -> (f64, f64, f64) {
    let (sin_p, cos_p) = (cam.pitch.sin(), cam.pitch.cos());
    let y_vis = (vp.y as f64 / 2.0) / cam.ppm / cos_p.max(0.2) + 10.0;
    let dist = y_vis * sin_p + H_MAX as f64 * cos_p + 50.0;
    let far = dist + y_vis * sin_p + 50.0;
    (dist, 1.0, far)
}

/// Screen (physical px) -> ground point (z=0 plane, app-origin-relative
/// meters) for the tilted view. Exact inverse of the render mapping; with
/// pitch 0 it reduces to the 2D mapping.
pub fn screen_to_ground(cam: &Cam, vp: Vec2, s: DVec2) -> DVec2 {
    let cos_p = cam.pitch.cos().max(0.2);
    let view = DVec2::new(
        (s.x - vp.x as f64 / 2.0) / cam.ppm,
        (vp.y as f64 / 2.0 - s.y) / (cam.ppm * cos_p),
    );
    cam.center + DVec2::from_angle(cam.rot).rotate(view)
}

pub struct IsoPlugin;

impl Plugin for IsoPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<IsoEncoding>();
        app.add_systems(
            Update,
            iso_update
                .after(drive_frame)
                .before(super::camera::apply_camera),
        );
    }
}

/// Re-encode every shape entity's z when iso mode activates/deactivates.
/// The encoding itself is constant (see [`IsoEncoding`]), so no re-encoding
/// is needed while the mode stays active — tiles spawning in between always
/// use the same encoding as the existing entities.
#[allow(clippy::too_many_arguments)] // bevy system params
pub(crate) fn iso_update(
    mode_ui: Res<ModeUi>,
    mut enc: ResMut<IsoEncoding>,
    mut q: Query<(&LayerEntity, &mut Transform)>,
    mut dirty: ResMut<Dirty>,
) {
    let iso = mode_ui.mode == Mode::Iso;
    if iso == enc.active {
        return;
    }
    enc.active = iso;
    for (le, mut tf) in q.iter_mut() {
        tf.translation.z = if iso {
            enc.encode(le.z_off, le.layer.z(), le.rank)
        } else {
            le.z2d
        };
    }
    dirty.set();
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pitch_ramps_with_zoom() {
        assert_eq!(iso_pitch(10.0), 0.0, "top-down below the ramp start");
        assert_eq!(iso_pitch(15.0), 0.0);
        assert_eq!(iso_pitch(20.0), MAX_PITCH);
        assert_eq!(iso_pitch(25.0), MAX_PITCH, "saturated above the ramp end");
        let mid = iso_pitch(17.5);
        assert!(mid > 0.0 && mid < MAX_PITCH);
        // monotonic
        let mut prev = 0.0f64;
        for z in [15.0, 16.0, 17.0, 18.0, 19.0, 20.0] {
            let p = iso_pitch(z);
            assert!(p >= prev, "pitch must not decrease with zoom");
            prev = p;
        }
    }

    /// The iso encoding must preserve the 2D draw order: for any two
    /// shapes, encode() orders them the same as the 2D z
    /// (z_off + layer_z + rank * eps) does, and every step must stay
    /// distinct in f32 (the sort key is an f32 world z).
    #[test]
    fn encoding_preserves_draw_order() {
        let enc = IsoEncoding { active: true, ..Default::default() };
        assert!(enc.z_per_osm_layer > 0.0 && enc.z_per_layer_z > 0.0 && enc.z_per_rank > 0.0);
        // 2D order samples: (z_off, layer_z, rank) in ascending 2D z
        let samples: [(f32, f32, u32); 8] = [
            (-1000.0, 10.0, 0),  // tunnel road
            (0.0, 0.0, 0),      // landuse
            (0.0, 10.0, 0),     // road surface
            (0.0, 10.0, 5),     // second road shape (rank)
            (0.0, 20.0, 0),     // building
            (0.0, 43.5, 0),     // rail line
            (0.0, 50.0, 0),     // point
            (1000.0, 10.0, 0),  // bridge deck
        ];
        let mut prev = f32::NEG_INFINITY;
        for (z_off, layer_z, rank) in samples {
            let z = enc.encode(z_off, layer_z, rank);
            assert!(
                z > prev,
                "encoding must be strictly increasing along the 2D draw order: {z} <= {prev}"
            );
            prev = z;
        }
        // rank steps stay below the smallest render-layer gap (0.5 * z_per_layer_z)
        assert!(2048.0 * enc.z_per_rank < 0.5 * enc.z_per_layer_z, "rank spread overflows the layer gap");
        // the render-layer spread (max layer z 50) plus ranks stays below the
        // next OSM layer's step
        assert!(50.0 * enc.z_per_layer_z + 2048.0 * enc.z_per_rank < enc.z_per_osm_layer);
        // the top covers |layer| <= 16
        assert!(enc.top > enc.encode(16000.0, 64.0, 4096));
        // every step stays distinct in f32 at the encoding's largest
        // magnitude (extreme layer 16 + layer z 64 + rank 4096): one ulp
        // there must be smaller than the rank step
        let max_z = enc.encode(16000.0, 64.0, 4096);
        let ulp = (max_z.abs() * 2f32.powi(-23)).max(f32::MIN_POSITIVE);
        assert!(enc.z_per_rank > ulp, "rank step {0} not distinct in f32 at {max_z} (ulp {ulp})", enc.z_per_rank);
        // ... and consecutive ranks differ as f32 values at realistic
        // magnitudes too
        let a = enc.encode(0.0, 10.0, 100);
        let b = enc.encode(0.0, 10.0, 101);
        assert!(a != b, "consecutive ranks must differ in f32");
        // the whole encoding stays physically negligible (ground level):
        // even the extreme encode is below the car's wheel clearance (~8 mm)
        assert!(max_z.abs() < 8e-3 && enc.top < 1e-2);
    }
}
