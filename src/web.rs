//! WASM glue: the page (index.html) reads dropped/selected `.osm.pbf` files
//! and passes the bytes to [`load_file_bytes`], which forwards them into the
//! app's file channel. It also passes the start view encoded in the URL
//! (`#center=lon,lat&zoom=N`, the web equivalent of the `--center`/`--zoom`
//! CLI args) via [`set_start_view`], and reads the current view back through
//! [`view_link`] to keep the URL a copyable link to the position + zoom.

#![cfg(target_arch = "wasm32")]

use crate::app::channels::{Channels, FileMsg};
use bevy::prelude::App;
use std::sync::mpsc::Sender;
use std::sync::{Mutex, OnceLock};
use wasm_bindgen::prelude::*;

static SENDER: OnceLock<Mutex<Option<Sender<FileMsg>>>> = OnceLock::new();

pub fn init_drop_channel(app: &mut App) {
    let ch = app.world().resource::<Channels>();
    let tx = ch.file_tx.clone();
    let _ = SENDER.set(Mutex::new(Some(tx)));
}

/// Called from JS with the contents of a dropped/selected `.osm.pbf` file.
#[wasm_bindgen]
pub fn load_file_bytes(name: &str, bytes: &[u8]) {
    bevy::log::info!("load_file_bytes: {name}, {} bytes", bytes.len());
    if let Some(m) = SENDER.get() {
        if let Ok(lock) = m.lock() {
            if let Some(tx) = lock.as_ref() {
                let _ = tx.send(FileMsg::Bytes(name.to_string(), bytes.to_vec()));
            }
        }
    }
}

/// Start view from the page URL, set via [`set_start_view`]; consumed in
/// `app::loading` exactly like the CLI `--center`/`--zoom` args.
static START_VIEW: Mutex<Option<(f64, f64, f64)>> = Mutex::new(None);

/// Current camera view (lon, lat, zoom), published by the app each frame via
/// [`publish_view`] and read back through [`view_link`].
static VIEW: Mutex<Option<(f64, f64, f64)>> = Mutex::new(None);

/// Called from JS with the start view encoded in the URL
/// (`#center=lon,lat&zoom=N`) — the web equivalent of `--center lon,lat --zoom N`.
#[wasm_bindgen]
pub fn set_start_view(lon: f64, lat: f64, zoom: f64) {
    bevy::log::info!("set_start_view: {lon}, {lat}, zoom {zoom}");
    if let Ok(mut g) = START_VIEW.lock() {
        *g = Some((lon, lat, zoom));
    }
}

/// The start view set via [`set_start_view`], if any.
pub fn start_view_override() -> Option<(f64, f64, f64)> {
    START_VIEW.lock().ok().and_then(|g| *g)
}

/// Called by the app (wasm only) each frame with the current view as
/// (lon, lat, zoom).
pub fn publish_view(lon: f64, lat: f64, zoom: f64) {
    if let Ok(mut g) = VIEW.lock() {
        *g = Some((lon, lat, zoom));
    }
}

/// Current view as a URL fragment (`center=lon,lat&zoom=z`), or `None` before
/// a dataset is loaded. The page mirrors this into `location.hash` so the
/// address bar is always a copyable link to the current position + zoom.
#[wasm_bindgen]
pub fn view_link() -> Option<String> {
    VIEW.lock()
        .ok()
        .and_then(|g| *g)
        .map(|(lon, lat, zoom)| format!("center={lon:.6},{lat:.6}&zoom={zoom:.2}"))
}
