//! Loading pipeline: file messages (CLI arg / drag&drop) -> load .osm.pbf on
//! a worker thread -> data messages -> install into `MapState` and set the
//! initial camera view.

use super::camera::{Cam, Dirty};
use super::channels::{drain_rx, Channels, DataMsg, FileMsg};
use super::state::{MapState, TileRoot};
use crate::defaults::Country;
#[cfg(not(target_arch = "wasm32"))]
use crate::osm::load::load_pbf;
use crate::osm::load::load_pbf_bytes;
use crate::osm::model::OsmData;
use crate::tile::TileIndex;
use bevy::math::DVec2;
use bevy::prelude::*;
use std::sync::Arc;

/// Load result -> data message: on success, derive the country + tile index
/// and wrap in Arcs; on failure, prefix the error with the file name.
fn to_data_msg(name: &str, res: Result<OsmData, String>) -> DataMsg {
    match res {
        Ok(data) => {
            let country = Country::from_bounds(data.bounds);
            let index = TileIndex::build(&data);
            DataMsg::Loaded {
                data: Arc::new(data),
                index: Arc::new(index),
                country,
            }
        }
        Err(e) => DataMsg::Failed(format!("{name}: {e}")),
    }
}

/// Load `.osm.pbf` bytes into a data message, converting a worker panic into
/// a failed load instead of wedging the app (a panicked loader thread would
/// otherwise never send anything, leaving the spinner up forever).
fn to_data_msg_catching(name: &str, load: impl FnOnce() -> Result<OsmData, String>) -> DataMsg {
    let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(load))
        .unwrap_or_else(|_| Err("internal error (loader panicked)".to_string()));
    to_data_msg(name, res)
}

pub(crate) fn handle_file_msgs(
    mut state: ResMut<MapState>,
    ch: Res<Channels>,
    mut dirty: ResMut<Dirty>,
) {
    for msg in drain_rx(&ch.file_rx) {
        match msg {
            FileMsg::Path(path) => {
                // one load at a time: two concurrent loads would install in
                // arrival order and race the origin/camera reset against each
                // other (and the spinner would clear on the first finisher)
                if state.loading {
                    continue;
                }
                state.loading = true;
                state.initial_scene_pending = true;
                state.status = "loading ...".to_string();
                dirty.set(); // show the loading spinner immediately
                let tx = ch.data_tx.clone();
                #[cfg(not(target_arch = "wasm32"))]
                std::thread::spawn(move || {
                    let _ = tx.send(to_data_msg_catching(&path.display().to_string(), || {
                        std::fs::File::open(&path)
                            .map_err(|e| e.to_string())
                            .and_then(load_pbf)
                    }));
                });
                #[cfg(target_arch = "wasm32")]
                {
                    let _ = &path;
                    let _ = tx.send(DataMsg::Failed("file paths unsupported on wasm".into()));
                }
            }
            FileMsg::Bytes(name, bytes) => {
                bevy::log::info!("loading {name} ({} bytes)", bytes.len());
                state.loading = true;
                state.initial_scene_pending = true;
                state.status = "loading ...".to_string();
                dirty.set();
                let _ = ch
                    .data_tx
                    .send(to_data_msg_catching(&name, || load_pbf_bytes(bytes)));
            }
        }
    }
}

pub(crate) fn handle_data_msgs(
    mut commands: Commands,
    roots: Query<Entity, With<TileRoot>>,
    mut state: ResMut<MapState>,
    ch: Res<Channels>,
    mut cam: ResMut<Cam>,
    start: Res<crate::app::StartView>,
    mut dirty: ResMut<Dirty>,
) {
    for msg in drain_rx(&ch.data_rx) {
        match msg {
            DataMsg::Loaded {
                data,
                index,
                country,
            } => {
                bevy::log::info!(
                    "loaded: {} nodes, {} ways, {} rels",
                    data.nodes.len(),
                    data.ways.len(),
                    data.rels.len()
                );
                let origin = match data.bounds {
                    Some((minlon, minlat, maxlon, maxlat)) => (
                        crate::mercator::lon_to_x(f64::midpoint(minlon, maxlon)),
                        crate::mercator::lat_to_y(f64::midpoint(minlat, maxlat)),
                    ),
                    None => (0.0, 0.0),
                };
                state.origin = origin;
                // Start view: CLI --center/--zoom (native) or the page URL
                // #center=lon,lat&zoom=N (wasm, via web::set_start_view);
                // no zoom given: default to level 19
                #[cfg(target_arch = "wasm32")]
                let (center, zoom) = match crate::web::start_view_override() {
                    Some((lon, lat, z)) => (Some((lon, lat)), Some(z)),
                    None => (start.center, start.zoom),
                };
                #[cfg(not(target_arch = "wasm32"))]
                let (center, zoom) = (start.center, start.zoom);
                let zoom = zoom.unwrap_or(crate::app::DEFAULT_ZOOM);
                cam.ppm = 1.0 / crate::mercator::ground_meters_per_pixel(zoom);
                cam.center = match center {
                    Some((lon, lat)) => DVec2::new(
                        crate::mercator::lon_to_x(lon) - origin.0,
                        crate::mercator::lat_to_y(lat) - origin.1,
                    ),
                    None => DVec2::ZERO,
                };
                cam.rot = 0.0;
                let n_ways = data.ways.len();
                // a reload tears the previous dataset down completely: stale
                // tile entities would keep rendering (at the old origin), the
                // stale `loaded` bookkeeping would block re-processing, and
                // stale queued keys would spin the loading indicator forever
                for root in roots.iter() {
                    commands.entity(root).despawn();
                }
                state.loaded.clear();
                state.queued.clear();
                // drop tile messages still backed up from the previous
                // dataset; workers still running will have their later
                // messages rejected by the generation check in
                // handle_tile_msgs
                drain_rx(&ch.tile_rx);
                state.data = Some(data);
                state.index = Some(index);
                state.country = country;
                state.loading = false;
                state.data_gen += 1;
                state.status = format!("loaded ({n_ways} ways)");
                dirty.set();
            }
            DataMsg::Failed(e) => {
                bevy::log::error!("load failed: {e}");
                state.loading = false;
                state.initial_scene_pending = false;
                state.status = format!("load failed: {e}");
                dirty.set();
            }
        }
    }
}

pub(crate) fn handle_drag_drop(mut ev: MessageReader<bevy::window::FileDragAndDrop>, ch: Res<Channels>) {
    for e in ev.read() {
        if let bevy::window::FileDragAndDrop::DroppedFile { path_buf, .. } = e {
            let _ = ch.file_tx.send(FileMsg::Path(path_buf.clone()));
        }
    }
}
