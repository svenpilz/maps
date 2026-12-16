//! Screenshot hotkeys and the headless `maps screenshot <config>` mode.
//!
//! - **S** (all modes): save a screenshot of the current view as
//!   `{yyyymmdd}_{hhmmss}_{lon},{lat}_{zoom}_{rotation}.png` (UTC timestamp).
//!   Native: written to the working directory, plus a TOML scene config with
//!   the same stem (`.toml`) that reproduces the scene — see [`crate::scene`].
//!   The OSM file is NOT stored in the config; pass it on the command line
//!   when re-shooting. WASM: no config export (there is no filesystem) —
//!   the image is downloaded in the browser instead (bevy's `save_to_disk`
//!   observer triggers the download on wasm).
//! - **O** (all modes): toggle all UI overlays (overview map, compass, mode
//!   buttons, nav panel, controls hint, FPS counter, spinners, explore
//!   highlight outline). The map itself and the night-mode darkening stay.
//! - **`maps screenshot <config> <file.osm.pbf>`** (native): run the app
//!   automated — apply each of the config's `[[scene]]` entries in turn
//!   (window size, center, zoom, rotation, mode, car, night, overlays; the
//!   window is resized per scene), wait for the explicit ready signal
//!   (dataset installed, no tiles queued/in flight, and the current visual
//!   state through a rendered frame — [`Dirty`]), save the image
//!   (.png/.jpg/.jpeg per `out`) and exit after the last scene.
//!   The window scale factor is pinned to 1.0, so each image size equals its
//!   configured size exactly.

use super::camera::{camera_zoom, Cam, Dirty};
use super::drive::ModeUi;
#[cfg(not(target_arch = "wasm32"))]
use super::drive::DriveIndex;
use super::night::NightState;
use super::state::MapState;
#[cfg(not(target_arch = "wasm32"))]
use crate::scene::SceneConfig;
#[cfg(not(target_arch = "wasm32"))]
use super::drive::Mode;
#[cfg(not(target_arch = "wasm32"))]
use crate::scene::SceneMode;
use bevy::ecs::system::SystemParam;
use bevy::math::DVec2;
use bevy::prelude::*;

/// Whether the UI overlays are shown (O toggles). Gates the overlay cameras
/// in [`super::drive`]/[`super::overview`] and the explore highlight outline
/// in [`super::occlude`].
#[derive(Resource)]
pub struct OverlaysOn(pub bool);

impl Default for OverlaysOn {
    fn default() -> Self {
        OverlaysOn(true)
    }
}

/// A synthetic cursor position (physical px) used instead of the real mouse
/// cursor — the screenshot mode sets it to the window center so explore mode
/// describes the object at the view center.
#[derive(Resource, Default)]
pub struct SyntheticCursor(pub Option<DVec2>);

/// The shot-mode resources bundled into one system param — systems like
/// [`super::occlude::update_occlusion`] are already at bevy's
/// function-parameter limit.
#[derive(SystemParam)]
pub struct ShotParams<'w> {
    pub overlays: Res<'w, OverlaysOn>,
    pub synthetic: Res<'w, SyntheticCursor>,
}

/// A pending headless screenshot run (`maps screenshot <config> <file.osm.pbf>`):
/// the config's scenes are shot one after another, then the app exits.
/// Native only (there is no command line on WASM); the S hotkey works on
/// WASM too — see [`take_shot_wasm`].
#[cfg(not(target_arch = "wasm32"))]
#[derive(Resource)]
pub struct ShotRequest {
    /// The scenes to shoot, in file order. `out` is defaulted/resolved by
    /// [`SceneFile::load`](crate::scene::SceneFile::load).
    pub scenes: Vec<SceneConfig>,
    /// Index of the scene currently being shot.
    index: usize,
    phase: Phase,
    /// Elapsed seconds for the current scene (timeout safeguard).
    elapsed: f64,
    /// Set by the screenshot-captured observer; advances to the next scene.
    captured: bool,
}

#[cfg(not(target_arch = "wasm32"))]
#[derive(PartialEq)]
enum Phase {
    /// Wait for the dataset, then apply the configured view.
    Camera,
    /// Driving mode: wait for the view to be fully loaded, then place the
    /// car from the drive index.
    DriveIndex,
    /// Wait for the explicit ready signal (pipeline idle and the current
    /// visual state through a rendered frame — see [`Dirty`]), then shoot.
    Settle,
    /// Screenshot spawned; force redraws until the capture lands.
    Shooting,
}

#[cfg(not(target_arch = "wasm32"))]
impl ShotRequest {
    pub fn new(scenes: Vec<SceneConfig>) -> ShotRequest {
        ShotRequest {
            scenes,
            index: 0,
            phase: Phase::Camera,
            elapsed: 0.0,
            captured: false,
        }
    }
}

/// Give up on a scene that never signals ready after this many seconds
/// (failure safeguard, not a wait: the capture fires on the ready signal).
#[cfg(not(target_arch = "wasm32"))]
const SHOT_TIMEOUT_S: f64 = 120.0;

/// A window resize requested by the shot state machine (which runs in
/// PostUpdate), applied by [`apply_pending_resize`] in PreUpdate.
#[cfg(not(target_arch = "wasm32"))]
#[derive(Resource, Default)]
struct PendingResize(Option<(u32, u32)>);

/// Apply a requested window resize in PreUpdate — before every Update
/// system that reads the window size (tile requests, camera projection,
/// overlay viewports). Applying it in PostUpdate instead would render one
/// frame with the new render target but camera viewports still computed
/// for the old size (wgpu scissor-rect validation error).
#[cfg(not(target_arch = "wasm32"))]
fn apply_pending_resize(
    mut pending: ResMut<PendingResize>,
    mut window_q: Query<&mut Window>,
    mut dirty: ResMut<Dirty>,
) {
    let Some((w, h)) = pending.0.take() else {
        return;
    };
    if let Ok(mut win) = window_q.single_mut() {
        let vp = win.resolution.physical_size();
        if vp.x != w || vp.y != h {
            win.resolution.set_physical_resolution(w, h);
            dirty.set();
        }
    }
}

pub struct ShotPlugin;

impl Plugin for ShotPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<OverlaysOn>();
        app.init_resource::<SyntheticCursor>();
        app.add_systems(Update, hotkeys);
        #[cfg(not(target_arch = "wasm32"))]
        {
            app.init_resource::<PendingResize>();
            app.add_systems(PreUpdate, apply_pending_resize);
            // PostUpdate: every content system runs in Update, so the state
            // machine observes the fully-updated frame — the ready signal
            // (pipeline idle + current visual state through a rendered frame)
            // cannot be invalidated by a system running later in the frame.
            app.add_systems(PostUpdate, shot_mode);
        }
    }
}

/// S / O hotkeys, active in every mode.
#[allow(clippy::too_many_arguments)] // bevy system params
#[cfg_attr(target_arch = "wasm32", allow(unused_variables))] // ui/night/window_q are native-only params
fn hotkeys(
    keys: Res<ButtonInput<KeyCode>>,
    mut overlays: ResMut<OverlaysOn>,
    mut dirty: ResMut<Dirty>,
    cam: Res<Cam>,
    state: Res<MapState>,
    ui: Res<ModeUi>,
    night: Res<NightState>,
    window_q: Query<&Window>,
    mut commands: Commands,
) {
    if keys.just_pressed(KeyCode::KeyO) {
        overlays.0 = !overlays.0;
        dirty.set();
    }
    if keys.just_pressed(KeyCode::KeyS) {
        #[cfg(not(target_arch = "wasm32"))]
        take_scene_shot(&mut commands, &cam, &state, &ui, &night, &overlays, &window_q);
        #[cfg(target_arch = "wasm32")]
        take_shot_wasm(&mut commands, &cam, &state);
    }
}

/// S hotkey on WASM: download the current view as a PNG image in the
/// browser. No scene config export — there is no filesystem to write it
/// to, and the config's purpose is re-shooting via the native CLI. bevy's
/// `save_to_disk` observer triggers the browser download on wasm (Blob +
/// object URL + anchor click), using the path's file name.
#[cfg(target_arch = "wasm32")]
fn take_shot_wasm(commands: &mut Commands, cam: &Cam, state: &MapState) {
    if state.data.is_none() {
        return;
    }
    let origin = state.origin;
    let center = (
        crate::mercator::x_to_lon(cam.center.x + origin.0),
        crate::mercator::y_to_lat(cam.center.y + origin.1),
    );
    let zoom = camera_zoom(cam.ppm);
    let rot_deg = cam.rot.to_degrees();
    // std::time::SystemTime::now() panics on wasm — the JS clock instead
    let now = crate::web::unix_seconds();
    let stem = crate::scene::shot_stem(now, center, zoom, rot_deg);
    let png = format!("{stem}.png");
    bevy::log::info!("screenshot {png} (browser download)");
    commands
        .spawn(bevy::render::view::window::screenshot::Screenshot::primary_window())
        .observe(bevy::render::view::window::screenshot::save_to_disk(png));
}

/// S hotkey (native): write the scene config and spawn the screenshot
/// capture. On WASM see [`take_shot_wasm`] — same capture, no config export.
#[cfg(not(target_arch = "wasm32"))]
fn take_scene_shot(
    commands: &mut Commands,
    cam: &Cam,
    state: &MapState,
    ui: &ModeUi,
    night: &NightState,
    overlays: &OverlaysOn,
    window_q: &Query<&Window>,
) {
    if state.data.is_none() {
        return;
    }
    let Ok(window) = window_q.single() else {
        return;
    };
    let origin = state.origin;
    let center = (
        crate::mercator::x_to_lon(cam.center.x + origin.0),
        crate::mercator::y_to_lat(cam.center.y + origin.1),
    );
    let zoom = camera_zoom(cam.ppm);
    let rot_deg = cam.rot.to_degrees();
    let now = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0);
    let stem = crate::scene::shot_stem(now, center, zoom, rot_deg);
    let png = std::path::PathBuf::from(format!("{stem}.png"));
    let cfg_path = std::path::PathBuf::from(format!("{stem}.toml"));
    let (mode, car) = match ui.mode {
        Mode::Browse => (SceneMode::Standard, None),
        Mode::Explore => (SceneMode::Explore, None),
        Mode::Iso => {
            // in driving mode the camera follows the car, so the car line
            // (not center/rotation) reproduces the view on reload
            let c = ui.car.pos;
            let car = (
                crate::mercator::x_to_lon(c.x + origin.0),
                crate::mercator::y_to_lat(c.y + origin.1),
                ui.car.heading.to_degrees(),
            );
            (SceneMode::Driving, Some(car))
        }
    };
    let vp = window.resolution.physical_size();
    let config = SceneConfig {
        width: vp.x,
        height: vp.y,
        center,
        zoom,
        rotation_deg: rot_deg,
        mode,
        car,
        night: night.on,
        overlays: overlays.0,
        out: Some(png.clone()),
    };
    if let Err(e) = std::fs::write(&cfg_path, config.to_text()) {
        bevy::log::error!("cannot write {}: {e}", cfg_path.display());
        return;
    }
    bevy::log::info!(
        "screenshot {} (+ scene config {})",
        png.display(),
        cfg_path.display()
    );
    commands
        .spawn(bevy::render::view::window::screenshot::Screenshot::primary_window())
        .observe(bevy::render::view::window::screenshot::save_to_disk(png));
}

/// The `maps screenshot <config> <file.osm.pbf>` state machine (native only):
/// shoots the config's scenes one after another, then exits.
#[cfg(not(target_arch = "wasm32"))]
#[allow(clippy::too_many_arguments)] // bevy system params
fn shot_mode(
    mut commands: Commands,
    time: Res<Time>,
    shot: Option<ResMut<ShotRequest>>,
    mut cam: ResMut<Cam>,
    state: Res<MapState>,
    mut ui: ResMut<ModeUi>,
    mut index: ResMut<DriveIndex>,
    mut night: ResMut<NightState>,
    mut overlays: ResMut<OverlaysOn>,
    mut synthetic: ResMut<SyntheticCursor>,
    mut dirty: ResMut<Dirty>,
    mut pending: ResMut<PendingResize>,
    window_q: Query<&Window>,
) {
    let Some(mut shot) = shot else {
        return;
    };
    let dt = time.delta_secs() as f64;

    // a finished capture advances to the next scene (or exits after the last)
    if shot.captured {
        shot.captured = false;
        shot.index += 1;
        if shot.index >= shot.scenes.len() {
            commands.write_message(bevy::app::AppExit::Success);
            return;
        }
        shot.phase = Phase::Camera;
        shot.elapsed = 0.0;
    }

    shot.elapsed += dt;
    if shot.elapsed > SHOT_TIMEOUT_S {
        bevy::log::error!(
            "screenshot: scene {} never signaled ready within {SHOT_TIMEOUT_S:.0}s — giving up",
            shot.index + 1
        );
        commands.write_message(bevy::app::AppExit::Error(
            std::num::NonZeroU8::new(1).unwrap(),
        ));
        return;
    }
    let cfg = shot.scenes[shot.index].clone();
    match shot.phase {
        Phase::Camera => {
            if state.data.is_none() || state.loading {
                return;
            }
            // window size per scene; the scale factor is pinned to 1.0 at
            // window creation, so the PNG is exactly this size. The resize
            // is applied in PreUpdate of the next frame (see
            // apply_pending_resize), so every Update system that reads the
            // window size sees it in the same frame.
            if let Ok(w) = window_q.single() {
                let vp = w.resolution.physical_size();
                if vp.x != cfg.width || vp.y != cfg.height {
                    pending.0 = Some((cfg.width, cfg.height));
                }
            }
            // apply the configured view (origin is known once data is loaded)
            let origin = state.origin;
            cam.center = DVec2::new(
                crate::mercator::lon_to_x(cfg.center.0) - origin.0,
                crate::mercator::lat_to_y(cfg.center.1) - origin.1,
            );
            cam.ppm = 1.0 / crate::mercator::ground_meters_per_pixel(cfg.zoom);
            cam.rot = cfg.rotation_deg.to_radians();
            overlays.0 = cfg.overlays;
            dirty.set();
            match cfg.mode {
                SceneMode::Standard => {
                    // reset the app mode: a standard scene after a
                    // driving/explore scene must not inherit the iso 3D
                    // props, the tilted camera or the car (set_mode reverts
                    // the pitch and the iso z-encoding via iso_update)
                    super::drive::set_mode(
                        &mut ui,
                        &mut index,
                        &state,
                        &mut cam,
                        &mut dirty,
                        Mode::Browse,
                    );
                    synthetic.0 = None;
                    shot.phase = Phase::Settle;
                }
                SceneMode::Explore => {
                    super::drive::set_mode(
                        &mut ui,
                        &mut index,
                        &state,
                        &mut cam,
                        &mut dirty,
                        Mode::Explore,
                    );
                    // synthetic cursor at the center of the configured
                    // view, so the explore overlay describes the object at
                    // the view center (the configured size, not the
                    // window's current size — a resize may still be pending)
                    synthetic.0 = Some(DVec2::new(
                        cfg.width as f64 / 2.0,
                        cfg.height as f64 / 2.0,
                    ));
                    shot.phase = Phase::Settle;
                }
                SceneMode::Driving => {
                    // the car placement needs the drive index (fed from the
                    // processed tiles) — wait for it
                    synthetic.0 = None;
                    shot.phase = Phase::DriveIndex;
                }
            }
        }
        Phase::DriveIndex => {
            // Wait until the view is fully loaded, not just until the index
            // has any tile: the car is placed from the drive index, and
            // placing it while its surroundings are still loading puts it on
            // whatever drivable spot happens to be loaded — a cold run then
            // places the car elsewhere than a warm run (tiles pre-loaded by
            // earlier scenes). With the view fully loaded the car's
            // surroundings are in the index (the car sits at/near the view
            // center in practice); a car far outside the view still degrades
            // to the warning below.
            if state.data.is_none()
                || state.loading
                || !state.queued.is_empty()
                || state.want_count != 0
                || index.tiles.is_empty()
                || index.gen != state.data_gen
            {
                return;
            }
            super::drive::set_mode(
                &mut ui,
                &mut index,
                &state,
                &mut cam,
                &mut dirty,
                Mode::Iso,
            );
            // place the car at the configured position with the configured
            // heading; the camera follows it from here on (center/rotation
            // from the config are ignored in driving mode)
            match cfg.car {
                Some((lon, lat, heading_deg)) => {
                    let origin = state.origin;
                    let pos = crate::geom::V::new(
                        crate::mercator::lon_to_x(lon) - origin.0,
                        crate::mercator::lat_to_y(lat) - origin.1,
                    );
                    if !ui.place_car_at(&mut index, &state, pos, heading_deg.to_radians()) {
                        bevy::log::warn!(
                            "screenshot: no drivable surface near the configured car \
                             position ({lon},{lat}) — keeping the default placement"
                        );
                    }
                }
                None => {
                    bevy::log::warn!("screenshot: driving mode without a car line");
                }
            }
            // snap the follow camera to the car's final pose: the screenshot
            // must not wait for drive_frame's per-frame rotation easing —
            // while it runs, cam.rot changes bit-wise every frame and the
            // overview's camera check (overview.rs) marks the frame dirty
            // every frame, so the ready signal can never fire
            cam.center = DVec2::new(ui.car.pos.x, ui.car.pos.y);
            cam.rot = ui.car.heading - std::f64::consts::FRAC_PI_2;
            // the config zoom wins over set_mode's iso default (20.5)
            cam.ppm = 1.0 / crate::mercator::ground_meters_per_pixel(cfg.zoom);
            night.on = cfg.night;
            dirty.set();
            shot.phase = Phase::Settle;
        }
        Phase::Settle => {
            // Explicit ready signal, no timer: the dataset is installed, no
            // tiles are queued/in flight/backlogged or still wanted for the
            // current view, and the current visual state has been through a
            // rendered frame (Dirty::rendered == Dirty::gen — see
            // camera.rs). This runs in PostUpdate, after every content
            // system, so nothing can still change the scene later in this
            // frame; the capture spawned now lands on this frame's render,
            // which shows the complete scene.
            let ready = state.data.is_some()
                && !state.loading
                && state.queued.is_empty()
                && state.want_count == 0
                && dirty.rendered == dirty.gen;
            if !ready {
                return;
            }
            // `out` is defaulted/resolved by SceneFile::load; the fallback
            // only covers configs built without it
            let out = cfg
                .out
                .clone()
                .unwrap_or_else(|| std::path::PathBuf::from("screenshot.png"));
            bevy::log::info!(
                "screenshot: scene {}/{} saving {}",
                shot.index + 1,
                shot.scenes.len(),
                out.display()
            );
            commands
                .spawn(bevy::render::view::window::screenshot::Screenshot::primary_window())
                .observe(bevy::render::view::window::screenshot::save_to_disk(out))
                .observe(
                    |_t: bevy::ecs::observer::On<
                        bevy::render::view::window::screenshot::ScreenshotCaptured,
                    >,
                     mut shot: ResMut<ShotRequest>| {
                        // the state machine advances to the next scene (or
                        // exits after the last) on the next frame
                        shot.captured = true;
                    },
                );
            // restart the timeout for the capture itself: the safeguard is
            // about a scene that never signals ready, and must not fire
            // while the PNG is still encoding/writing
            shot.elapsed = 0.0;
            shot.phase = Phase::Shooting;
        }
        Phase::Shooting => {
            // shot mode runs with continuous frames (see run()), but keep
            // requesting redraws until the captured flag arrives — without
            // advancing the readiness generation
            dirty.redraw();
        }
    }
}
