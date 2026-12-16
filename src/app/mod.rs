//! Bevy application: window, camera controls, on-demand tile loading and
//! rendering. Native (CLI arg / drag&drop) and WASM (drag&drop via JS shim).
//!
//! Modules: [`camera`] + [`input`] (view controls), [`channels`]/[`loading`]/
//! [`tiles`]/[`lod`]/[`state`] (data pipeline), [`mesh`]/[`material`] (rendering),
//! [`autoshot`] (headless screenshots).

pub mod autoshot;
pub mod camera;
pub mod channels;
pub mod drive;
pub mod input;
pub mod loading;
pub mod lod;
pub mod material;
pub mod mesh;
pub mod overview;
pub mod state;
pub mod tiles;

use bevy::prelude::*;
use bevy::window::{PresentMode, WindowResolution};

/// Zoom level used when neither `--center` nor `--zoom` is given (and as the
/// pre-load camera zoom): start at the dataset center at level 19.
pub const DEFAULT_ZOOM: f64 = 19.0;

#[derive(Resource, Default)]
pub struct StartView {
    pub center: Option<(f64, f64)>, // lon, lat
    pub zoom: Option<f64>,
}

pub fn run() {
    let mut args = std::env::args().skip(1);
    let mut cli_path = None;
    let mut start = StartView::default();
    while let Some(a) = args.next() {
        match a.as_str() {
            "--center" => {
                if let Some(v) = args.next() {
                    let p: Vec<f64> = v.split(',').filter_map(|s| s.parse().ok()).collect();
                    if p.len() == 2 {
                        start.center = Some((p[0], p[1]));
                    }
                }
            }
            "--zoom" => {
                if let Some(v) = args.next() {
                    start.zoom = v.parse().ok();
                }
            }
            _ if !a.starts_with("--") && a.ends_with(".osm.pbf") => cli_path = Some(a),
            _ => {}
        }
    }

    let mut app = App::new();
    app.add_plugins(
        DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "maps".to_string(),
                resolution: WindowResolution::new(1280, 800),
                present_mode: PresentMode::AutoVsync,
                #[cfg(target_arch = "wasm32")]
                canvas: Some("#maps-canvas".to_string()),
                #[cfg(target_arch = "wasm32")]
                fit_canvas_to_parent: true,
                ..default()
            }),
            ..default()
        }),
    );
    app.insert_resource(ClearColor(Color::srgb(0.85, 0.83, 0.80)));
    // Render on change only: update reactively (on input/redraw events), not
    // continuously. Our systems request redraws when state changes.
    app.insert_resource(bevy::winit::WinitSettings {
        focused_mode: bevy::winit::UpdateMode::reactive(std::time::Duration::from_secs(1)),
        unfocused_mode: bevy::winit::UpdateMode::reactive_low_power(
            std::time::Duration::from_secs(5),
        ),
    });
    app.add_plugins(material::PatternMaterialPlugin);
    app.add_plugins(state::MapPlugin);
    app.add_plugins(camera::CameraPlugin);
    app.add_plugins(overview::OverviewPlugin);
    app.add_plugins(drive::DrivePlugin);
    app.insert_resource(start);
    app.add_plugins(autoshot::AutoShotPlugin);

    if let Some(p) = cli_path {
        state::load_from_path(&mut app, std::path::PathBuf::from(p));
    }

    #[cfg(target_arch = "wasm32")]
    {
        crate::web::init_drop_channel(&mut app);
        // keep the JS-callable exports from being GC'd
        let _ = crate::web::load_file_bytes as fn(&str, &[u8]);
        let _ = crate::web::set_start_view as fn(f64, f64, f64);
        let _ = crate::web::view_link as fn() -> Option<String>;
    }

    app.run();
}
