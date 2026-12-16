//! Camera input: mouse (wheel zoom / left-drag pan / right-drag rotate), cursor
//! keys, and touch (1-finger pan, 2-finger pinch + twist).

use super::camera::{Cam, Dirty};
use bevy::input::mouse::MouseWheel;
use bevy::input::touch::TouchInput;
use bevy::math::DVec2;
use bevy::prelude::*;
use std::collections::HashMap;

#[derive(Resource, Default)]
pub(crate) struct TouchState {
    prev: HashMap<u64, Vec2>,
}

/// Last cursor position in physical pixels (pan/rotate track the real cursor,
/// so panning is exactly 1:1 with cursor movement).
#[derive(Resource, Default)]
pub(crate) struct CursorState {
    last: Option<DVec2>,
    /// Set by the overview-map input system while the cursor is over the
    /// overview map / compass: the main-map drag pan/rotate is skipped then
    /// (the overview handles the drag itself).
    pub suppress: bool,
}

/// Rotate `v` by `ang` (glam: complex multiplication by the unit vector at `ang`).
fn rotate(v: DVec2, ang: f64) -> DVec2 {
    DVec2::from_angle(ang).rotate(v)
}

/// screen px -> view-space delta (world units before rotation).
/// `cos_p` is cos(camera pitch): 1 in 2D modes, < 1 in the tilted iso view
/// (the ground plane is foreshortened vertically there).
fn view_delta(d: Vec2, ppm: f64, cos_p: f64) -> DVec2 {
    DVec2::new(d.x as f64 / ppm, -(d.y as f64) / (ppm * cos_p))
}

#[allow(clippy::too_many_arguments)] // bevy system params
pub(crate) fn controls(
    mut cam: ResMut<Cam>,
    mut dirty: ResMut<Dirty>,
    mut touch: ResMut<TouchState>,
    mut cursor_state: ResMut<CursorState>,
    mouse_btn: Res<ButtonInput<MouseButton>>,
    mut wheel: MessageReader<MouseWheel>,
    keys: Res<ButtonInput<KeyCode>>,
    mut touches: MessageReader<TouchInput>,
    mode_ui: Res<super::drive::ModeUi>,
    window_q: Query<&Window>,
) {
    let Ok(window) = window_q.single() else {
        return;
    };
    let vp = window.resolution.physical_size().as_dvec2();
    let scale = window.resolution.scale_factor() as f64;
    // cursor in physical pixels (cursor_position() is logical)
    let cursor = window
        .cursor_position()
        .map(|p| p.as_dvec2() * scale);
    let old = (cam.center, cam.ppm, cam.rot);

    // screen -> world, exact inverse of the render mapping
    // screen px -> view-space point (world units before rotation/center).
    // Iso mode tilts the camera, foreshortening the ground plane vertically
    // by cos(pitch); pitch is 0 in all 2D modes (cos = 1, identical mapping).
    let cos_p = cam.pitch.cos().max(0.2);
    let view = |s: DVec2, ppm: f64| -> DVec2 {
        DVec2::new(
            (s.x - vp.x / 2.0) / ppm,
            (vp.y / 2.0 - s.y) / (ppm * cos_p),
        )
    };
    let to_world = |s: DVec2, center: DVec2, ppm: f64, rot: f64| -> DVec2 {
        center + rotate(view(s, ppm), rot)
    };

    // --- mouse wheel: zoom towards cursor ---
    for w in wheel.read() {
        let f = match w.unit {
            bevy::input::mouse::MouseScrollUnit::Line => 1.2f64.powf(w.y as f64),
            bevy::input::mouse::MouseScrollUnit::Pixel => (w.y as f64 * 0.0025).exp(),
        };
        let s = cursor.unwrap_or(vp / 2.0);
        let wpt = to_world(s, cam.center, cam.ppm, cam.rot);
        cam.ppm = (cam.ppm * f).clamp(0.02, 5000.0);
        // keep wpt under the cursor
        cam.center = wpt - rotate(view(s, cam.ppm), cam.rot);
    }

    // --- mouse drag: left = pan, right = rotate around cursor ---
    // Pan/rotate by the cursor *position* delta since the last update, so the
    // map tracks the cursor exactly (no dependence on motion-event deltas).
    // cursor outside the window: forget the last position, so re-entry while
    // a button is held starts a fresh delta instead of one giant jump
    let last = match cursor {
        Some(c) => cursor_state.last.replace(c),
        None => cursor_state.last.take(),
    };
    if let (Some(s), Some(prev)) = (cursor, last) {
        let d = s - prev; // physical px
        if mouse_btn.pressed(MouseButton::Left) && d != DVec2::ZERO && !cursor_state.suppress {
            let dv = rotate(view_delta(d.as_vec2(), cam.ppm, cos_p), cam.rot);
            cam.center -= dv;
        } else if mouse_btn.pressed(MouseButton::Right) && !cursor_state.suppress {
            // horizontal drag rotates around the cursor
            let wpt = to_world(s, cam.center, cam.ppm, cam.rot);
            let dtheta = -d.x * 0.006;
            cam.rot += dtheta;
            cam.center = wpt - rotate(view(s, cam.ppm), cam.rot);
        }
    }

    // --- cursor keys: pan; +/- zoom at screen center ---
    // In the driving mode (iso) the cursor keys drive the car instead
    // (see `drive::drive_frame`); the map does not pan with them. In browse
    // and explore mode they pan as usual.
    let step = 60.0;
    let k = |key: KeyCode| keys.pressed(key) as i8 as f64;
    let mut pan = Vec2::ZERO;
    if !mode_ui.mode.is_driving() {
        pan.x = (step * (k(KeyCode::ArrowRight) - k(KeyCode::ArrowLeft))) as f32;
        pan.y = (step * (k(KeyCode::ArrowUp) - k(KeyCode::ArrowDown))) as f32;
    }
    if pan != Vec2::ZERO {
        let dv = rotate(view_delta(pan, cam.ppm, cos_p), cam.rot);
        cam.center -= dv;
    }
    let zoom_key = k(KeyCode::Equal) + k(KeyCode::NumpadAdd) - k(KeyCode::Minus) - k(KeyCode::NumpadSubtract);
    if zoom_key != 0.0 {
        cam.ppm = (cam.ppm * 1.15f64.powf(zoom_key)).clamp(0.02, 5000.0);
    }

    // --- touch: 1 finger pan, 2 fingers pinch-zoom + twist-rotate ---
    // Keyed by touch id: multiple Moved events from one finger in a single
    // frame must not look like two fingers (spurious pinch/rotate). The
    // entry keeps the EARLIEST prev (position before the first Moved this
    // frame) and the LATEST now.
    let mut active: HashMap<u64, (Vec2, Vec2)> = HashMap::new(); // id -> (now, prev) in physical px
    let tscale = scale as f32;
    for t in touches.read() {
        let now = t.position * tscale; // logical -> physical
        let prev = touch.prev.get(&t.id).copied();
        match t.phase {
            bevy::input::touch::TouchPhase::Started => {
                touch.prev.insert(t.id, now);
            }
            bevy::input::touch::TouchPhase::Moved => {
                if let Some(p) = prev {
                    active
                        .entry(t.id)
                        .and_modify(|(n, _)| *n = now)
                        .or_insert((now, p));
                }
                touch.prev.insert(t.id, now);
            }
            bevy::input::touch::TouchPhase::Ended
            | bevy::input::touch::TouchPhase::Canceled => {
                touch.prev.remove(&t.id);
            }
        }
    }
    let active: Vec<(Vec2, Vec2)> = active.into_values().collect();
    if active.len() == 1 {
        let (now, prev) = active[0];
        let dv = rotate(view_delta(now - prev, cam.ppm, cos_p), cam.rot);
        cam.center -= dv;
    } else if active.len() >= 2 {
        let (now0, prev0) = active[0];
        let (now1, prev1) = active[1];
        let mid_now = (now0 + now1) / 2.0;
        let mid_prev = (prev0 + prev1) / 2.0;
        let d_now = (now0 - now1).length() as f64;
        let d_prev = (prev0 - prev1).length() as f64;
        let a_now = ((now1 - now0).y as f64).atan2((now1 - now0).x as f64);
        let a_prev = ((prev1 - prev0).y as f64).atan2((prev1 - prev0).x as f64);
        if d_prev > 1.0 && d_now > 1.0 {
            let wpt = to_world(mid_now.as_dvec2(), cam.center, cam.ppm, cam.rot);
            cam.ppm = (cam.ppm * (d_now / d_prev)).clamp(0.02, 5000.0);
            // normalize the angle delta to [-π, π) — raw atan2 difference
            // wraps at ±π, causing a full-turn spin on small rotations
            let d_angle = (a_now - a_prev + std::f64::consts::PI)
                .rem_euclid(2.0 * std::f64::consts::PI)
                - std::f64::consts::PI;
            cam.rot += d_angle;
            let v = view(mid_now.as_dvec2(), cam.ppm);
            cam.center = wpt - rotate(v, cam.rot);
        }
        // pan with midpoint movement
        let dv = rotate(view_delta(mid_now - mid_prev, cam.ppm, cos_p), cam.rot);
        cam.center -= dv;
    }

    if (cam.center, cam.ppm, cam.rot) != old {
        dirty.set();
    }
}

/// Quit immediately on window close or Esc: bevy/winit teardown can take a
/// few seconds, which is noticeable as a lag when closing the app — exit the
/// process right away instead.
pub(crate) fn quit_on_close_or_esc(
    mut close: MessageReader<bevy::window::WindowCloseRequested>,
    keys: Res<ButtonInput<KeyCode>>,
    mut commands: Commands,
) {
    if close.read().next().is_some() || keys.just_pressed(KeyCode::Escape) {
        commands.write_message(bevy::app::AppExit::Success);
        // native: skip the slow bevy/winit teardown entirely
        #[cfg(not(target_arch = "wasm32"))]
        std::process::exit(0);
    }
}
