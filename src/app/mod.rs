//! Bevy application: window, camera controls, on-demand tile loading and
//! rendering. Native (CLI arg / drag&drop) and WASM (drag&drop via JS shim).
//!
//! Modules: [`camera`] + [`input`] (view controls), [`channels`]/[`loading`]/
//! [`tiles`]/[`lod`]/[`state`] (data pipeline), [`mesh`]/[`material`] (rendering),
//! [`autoshot`] (headless screenshots).

#[cfg(not(target_arch = "wasm32"))]
pub mod autoshot;
pub mod camera;
pub mod channels;
pub mod drive;
pub mod input;
pub mod iso;
pub mod loading;
pub mod lod;
pub mod material;
pub mod mesh;
pub mod night;
pub mod occlude;
pub mod overview;
pub mod prop;
pub mod shot;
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

/// A parsed `maps screenshot` CLI invocation (native only).
#[cfg(not(target_arch = "wasm32"))]
struct ShotCli {
    scenes: Vec<crate::scene::SceneConfig>,
    osm: std::path::PathBuf,
}

/// Parse `maps screenshot <config-file> <file.osm.pbf>` (native only — the
/// CLI has no WASM entry point; the S hotkey works on WASM too, see
/// [`super::shot`]). Returns the scenes, the OSM
/// path and the number of leading args consumed — or None when the first
/// arg is not `screenshot`. Exits with a usage error on bad input.
#[cfg(not(target_arch = "wasm32"))]
fn screenshot_cli(argv: &[String]) -> Option<(ShotCli, usize)> {
    if !argv.first().is_some_and(|a| a == "screenshot") {
        return None;
    }
    let usage = || -> ! {
        eprintln!("usage: maps screenshot <config-file> <file.osm.pbf>");
        std::process::exit(2);
    };
    let Some(cfg_path) = argv.get(1) else {
        usage()
    };
    let Some(osm_path) = argv.get(2) else {
        usage()
    };
    if !osm_path.ends_with(".osm.pbf") {
        eprintln!("screenshot: OSM file must end with .osm.pbf, got `{osm_path}`");
        std::process::exit(2);
    }
    match crate::scene::SceneFile::load(std::path::Path::new(cfg_path)) {
        Ok(f) => Some((
            ShotCli {
                scenes: f.scenes,
                osm: std::path::PathBuf::from(osm_path),
            },
            3,
        )),
        Err(e) => {
            eprintln!("screenshot config: {e}");
            std::process::exit(2);
        }
    }
}

pub fn run() {
    // Report any panic to the console (stderr / browser console) with its
    // location — installed again below right before app.run() so a hook
    // installed by a plugin during app build cannot silence it.
    crate::diag::install_panic_hook();
    let argv: Vec<String> = std::env::args().skip(1).collect();

    // `maps screenshot <config-file> <file.osm.pbf>`: headless scene
    // reproduction — see [`shot`]. Native only: screenshots are disabled in
    // WASM builds, so the whole CLI exists only there.
    #[cfg(not(target_arch = "wasm32"))]
    let (shot, skip) = match screenshot_cli(&argv) {
        Some((s, n)) => (Some(s), n),
        None => (None, 0),
    };
    #[cfg(target_arch = "wasm32")]
    let skip = 0;
    #[cfg(not(target_arch = "wasm32"))]
    let is_shot = shot.is_some();
    #[cfg(target_arch = "wasm32")]
    let is_shot = false;

    let mut cli_path = None;
    let mut start = StartView::default();
    let mut args = argv.iter().skip(skip);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--center" => {
                if let Some(v) = args.next() {
                    // strict: both components must parse and be finite (silent
                    // dropping would accept garbled input as a wrong position;
                    // NaN/inf would wedge the renderer)
                    match v.split(',').map(|s| s.trim().parse::<f64>()).collect::<Result<Vec<_>, _>>() {
                        Ok(p) if p.len() == 2 && p.iter().all(|x| x.is_finite()) => {
                            start.center = Some((p[0], p[1]))
                        }
                        _ => eprintln!("ignoring bad --center value: {v} (expected finite lon,lat)"),
                    }
                }
            }
            "--zoom" => {
                if let Some(v) = args.next() {
                    // strict like --center: report garbled input instead of
                    // silently dropping it; reject NaN/inf
                    match v.parse::<f64>() {
                        Ok(z) if z.is_finite() => start.zoom = Some(z),
                        _ => eprintln!("ignoring bad --zoom value: {v} (expected a finite number)"),
                    }
                }
            }
            _ if !a.starts_with("--") && a.ends_with(".osm.pbf") => cli_path = Some(a.clone()),
            _ => {}
        }
    }

    // window size: the first screenshot scene's size (with the scale factor
    // pinned to 1.0, so the image is exactly this size; later scenes resize
    // the window at runtime), else the default
    #[cfg(not(target_arch = "wasm32"))]
    let (win_w, win_h) = shot
        .as_ref()
        .and_then(|s| s.scenes.first())
        .map(|c| (c.width, c.height))
        .unwrap_or((1280, 800));
    #[cfg(target_arch = "wasm32")]
    let (win_w, win_h) = (1280, 800);
    let mut app = App::new();
    app.add_plugins(DefaultPlugins.set(WindowPlugin {
        primary_window: Some(Window {
            title: "maps".to_string(),
            resolution: {
                let mut r = WindowResolution::new(win_w, win_h);
                if is_shot {
                    r.set_scale_factor_override(Some(1.0));
                }
                r
            },
            present_mode: PresentMode::AutoVsync,
            #[cfg(target_arch = "wasm32")]
            canvas: Some("#maps-canvas".to_string()),
            #[cfg(target_arch = "wasm32")]
            fit_canvas_to_parent: true,
            ..default()
        }),
        ..default()
    }));
    app.insert_resource(ClearColor(Color::srgb(0.85, 0.83, 0.80)));
    // Render on change only: update reactively (on input/redraw events), not
    // continuously. Our systems request redraws when state changes. The
    // screenshot modes run with continuous frames instead: their state
    // machines and the readiness signal advance per frame, and a reactive
    // wake-up timer would stall a capture for seconds after the scene
    // signaled ready (WinitSettings::desktop_app() is reactive — 5s focused,
    // 60s unfocused — not continuous).
    #[cfg(not(target_arch = "wasm32"))]
    let continuous = is_shot || std::env::var_os("MAPS_AUTOSHOT").is_some();
    #[cfg(target_arch = "wasm32")]
    let continuous = false;
    if continuous {
        app.insert_resource(bevy::winit::WinitSettings {
            focused_mode: bevy::winit::UpdateMode::Continuous,
            unfocused_mode: bevy::winit::UpdateMode::Continuous,
        });
    } else {
        app.insert_resource(bevy::winit::WinitSettings {
            focused_mode: bevy::winit::UpdateMode::reactive(std::time::Duration::from_secs(1)),
            unfocused_mode: bevy::winit::UpdateMode::reactive_low_power(
                std::time::Duration::from_secs(5),
            ),
        });
    }
    app.add_plugins(material::PatternMaterialPlugin);
    app.add_plugins(prop::PropMaterialPlugin);
    app.add_plugins(prop::PropPlugin);
    app.add_plugins(state::MapPlugin);
    app.add_plugins(camera::CameraPlugin);
    app.add_plugins(overview::OverviewPlugin);
    app.add_plugins(drive::DrivePlugin);
    app.add_plugins(iso::IsoPlugin);
    app.add_plugins(night::NightPlugin);
    app.insert_resource(start);
    #[cfg(not(target_arch = "wasm32"))]
    app.add_plugins(autoshot::AutoShotPlugin);
    app.add_plugins(shot::ShotPlugin);

    #[cfg(not(target_arch = "wasm32"))]
    {
        if let Some(s) = shot {
            // headless screenshot run: load the OSM file from the command
            // line and hand the scenes to the shot state machine
            app.insert_resource(shot::ShotRequest::new(s.scenes));
            state::load_from_path(&mut app, s.osm);
        } else if let Some(p) = cli_path {
            state::load_from_path(&mut app, std::path::PathBuf::from(p));
        }
    }
    #[cfg(target_arch = "wasm32")]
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

    crate::diag::install_panic_hook();
    app.run();
}
