//! Auto screenshot (for headless verification): when `MAPS_AUTSHOT` is set,
//! take a screenshot of the primary window after 8 s and exit.

use super::state::TileRoot;
use bevy::prelude::*;

pub struct AutoShotPlugin;

#[derive(Resource)]
struct AutoShot {
    path: std::path::PathBuf,
    timer: Timer,
}

impl Plugin for AutoShotPlugin {
    fn build(&self, app: &mut App) {
        if let Ok(path) = std::env::var("MAPS_AUTSHOT") {
            app.insert_resource(AutoShot {
                path: std::path::PathBuf::from(path),
                timer: Timer::from_seconds(8.0, TimerMode::Once),
            });
            app.add_systems(Update, auto_shot);
        }
    }
}

fn auto_shot(
    time: Res<Time>,
    mut shot: ResMut<AutoShot>,
    mut commands: Commands,
    loaded: Query<(), With<TileRoot>>,
) {
    if loaded.is_empty() {
        return;
    }
    shot.timer.tick(time.delta());
    if shot.timer.just_finished() {
        let path = shot.path.clone();
        bevy::log::info!("auto screenshot to {}", path.display());
        commands
            .spawn(bevy::render::view::window::screenshot::Screenshot::primary_window())
            .observe(bevy::render::view::window::screenshot::save_to_disk(path))
            // exit after the shot is written (test mode)
            .observe(|_t: bevy::ecs::observer::On<bevy::render::view::window::screenshot::ScreenshotCaptured>,
                      mut commands: Commands| {
                commands.write_message(bevy::app::AppExit::Success);
            });
    }
}
