//! Auto screenshot (for headless verification): when `MAPS_AUTOSHOT` is set,
//! take a screenshot of the primary window as soon as the scene signals
//! ready — dataset installed, no tiles queued/in flight, and the current
//! visual state through a rendered frame (the [`Dirty`] readiness signal,
//! see [`super::shot`]) — and exit. There is no fixed delay or settle
//! timer: the shot is written directly once the scene is ready. The
//! MAPS_AUTOSHOT hook itself is native only (env var + process exit); the
//! S hotkey works on WASM too, see [`super::shot`].

#![cfg(not(target_arch = "wasm32"))]

use super::camera::Dirty;
use super::state::MapState;
use bevy::prelude::*;

/// Give up on a view that never signals ready after this many seconds
/// (failure safeguard, not a wait: the shot fires on the ready signal).
const TIMEOUT_S: f64 = 120.0;

pub struct AutoShotPlugin;

#[derive(Resource)]
struct AutoShot {
    path: std::path::PathBuf,
    /// Total elapsed seconds (timeout safeguard).
    elapsed: f64,
    /// Screenshot spawned; force redraws until the capture lands.
    shooting: bool,
}

impl Plugin for AutoShotPlugin {
    fn build(&self, app: &mut App) {
        if let Ok(path) = std::env::var("MAPS_AUTOSHOT") {
            app.insert_resource(AutoShot {
                path: std::path::PathBuf::from(path),
                elapsed: 0.0,
                shooting: false,
            });
            // PostUpdate: every content system runs in Update, so this
            // observes the fully-updated frame (see super::shot).
            app.add_systems(PostUpdate, auto_shot);
        }
    }
}

fn auto_shot(
    time: Res<Time>,
    mut shot: ResMut<AutoShot>,
    state: Res<MapState>,
    mut dirty: ResMut<Dirty>,
    mut commands: Commands,
) {
    let dt = time.delta_secs() as f64;
    shot.elapsed += dt;
    if shot.elapsed > TIMEOUT_S {
        bevy::log::error!(
            "auto screenshot: view never signaled ready within {TIMEOUT_S:.0}s — giving up"
        );
        commands.write_message(bevy::app::AppExit::Error(
            std::num::NonZeroU8::new(1).unwrap(),
        ));
        return;
    }
    if shot.shooting {
        // keep requesting redraws until the AppExit arrives — without
        // advancing the readiness generation
        dirty.redraw();
        return;
    }
    // Explicit ready signal, no timer: dataset installed, no tiles queued
    // or in flight or still wanted, and the current visual state through a
    // rendered frame.
    let ready = state.data.is_some()
        && !state.loading
        && state.queued.is_empty()
        && state.want_count == 0
        && dirty.rendered == dirty.gen;
    if !ready {
        return;
    }
    let path = shot.path.clone();
    bevy::log::info!("auto screenshot to {}", path.display());
    shot.shooting = true;
    // restart the timeout for the capture itself: the safeguard is about a
    // view that never signals ready, and must not fire while the PNG is
    // still encoding/writing
    shot.elapsed = 0.0;
    dirty.set();
    commands
        .spawn(bevy::render::view::window::screenshot::Screenshot::primary_window())
        .observe(bevy::render::view::window::screenshot::save_to_disk(path))
        // exit after the shot is written (test mode)
        .observe(
            |_t: bevy::ecs::observer::On<
                bevy::render::view::window::screenshot::ScreenshotCaptured,
            >,
             mut commands: Commands| {
                commands.write_message(bevy::app::AppExit::Success);
            },
        );
}
