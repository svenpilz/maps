//! Loading pipeline: file messages (CLI arg / drag&drop) -> load .osm.pbf on
//! a worker thread -> data messages -> install into `MapState` and set the
//! initial camera view.

use super::camera::{Cam, Dirty};
use super::channels::{drain_rx, Channels, DataMsg, FileMsg};
use super::state::MapState;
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

pub(crate) fn handle_file_msgs(
    mut state: ResMut<MapState>,
    ch: Res<Channels>,
    mut dirty: ResMut<Dirty>,
) {
    for msg in drain_rx(&ch.file_rx) {
        state.loading = true;
        state.status = "loading ...".to_string();
        dirty.0 = true; // show the loading spinner immediately
        match msg {
            FileMsg::Path(path) => {
                let tx = ch.data_tx.clone();
                #[cfg(not(target_arch = "wasm32"))]
                std::thread::spawn(move || {
                    let res = std::fs::File::open(&path)
                        .map_err(|e| e.to_string())
                        .and_then(load_pbf);
                    let _ = tx.send(to_data_msg(&path.display().to_string(), res));
                });
                #[cfg(target_arch = "wasm32")]
                {
                    let _ = &path;
                    let _ = tx.send(DataMsg::Failed("file paths unsupported on wasm".into()));
                }
            }
            FileMsg::Bytes(name, bytes) => {
                bevy::log::info!("loading {name} ({} bytes)", bytes.len());
                let res = load_pbf_bytes(bytes);
                let _ = ch.data_tx.send(to_data_msg(&name, res));
            }
        }
    }
}

pub(crate) fn handle_data_msgs(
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
                state.data = Some(data);
                state.index = Some(index);
                state.country = country;
                state.loading = false;
                state.data_gen += 1;
                state.status = format!("loaded ({n_ways} ways)");
                dirty.0 = true;
            }
            DataMsg::Failed(e) => {
                bevy::log::info!("load failed: {e}");
                state.loading = false;
                state.status = format!("load failed: {e}");
                dirty.0 = true;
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
