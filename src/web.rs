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
    let Some(m) = SENDER.get() else {
        crate::diag::error("load_file_bytes: drop channel not initialized (app not started?); file ignored");
        return;
    };
    let Ok(lock) = m.lock() else {
        crate::diag::error("load_file_bytes: drop channel mutex is poisoned; file ignored");
        return;
    };
    let Some(tx) = lock.as_ref() else {
        crate::diag::error("load_file_bytes: drop channel is closed; file ignored");
        return;
    };
    if tx.send(FileMsg::Bytes(name.to_string(), bytes.to_vec())).is_err() {
        crate::diag::error("load_file_bytes: could not hand the file to the app (channel disconnected); file ignored");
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
    match START_VIEW.lock() {
        Ok(mut g) => *g = Some((lon, lat, zoom)),
        Err(_) => crate::diag::error("set_start_view: start-view mutex is poisoned; start view ignored"),
    }
}

/// The start view set via [`set_start_view`], consumed on first use (a view
/// from the page URL is a *start* position: later dataset loads must keep the
/// camera where the user navigated to, not snap back to the page-load URL).
pub fn start_view_override() -> Option<(f64, f64, f64)> {
    match START_VIEW.lock() {
        Ok(mut g) => g.take(),
        Err(_) => {
            crate::diag::error("start_view_override: start-view mutex is poisoned; no start view");
            None
        }
    }
}

/// Called by the app (wasm only) each frame with the current view as
/// (lon, lat, zoom).
pub fn publish_view(lon: f64, lat: f64, zoom: f64) {
    match VIEW.lock() {
        Ok(mut g) => *g = Some((lon, lat, zoom)),
        Err(_) => {
            // once only: this runs every frame, a poisoned mutex must not
            // spam the console (the panic that poisoned it is already reported)
            static LOGGED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
            if !LOGGED.swap(true, std::sync::atomic::Ordering::Relaxed) {
                crate::diag::error("publish_view: view mutex is poisoned; the URL view link stops updating");
            }
        }
    }
}

/// Current view as a URL fragment (`center=lon,lat&zoom=z`), or `None` before
/// a dataset is loaded. The page mirrors this into `location.hash` so the
/// address bar is always a copyable link to the current position + zoom.
#[wasm_bindgen]
pub fn view_link() -> Option<String> {
    match VIEW.lock() {
        Ok(g) => g.map(|(lon, lat, zoom)| format!("center={lon:.6},{lat:.6}&zoom={zoom:.2}")),
        Err(_) => {
            // once only: the page polls this every 250 ms, a poisoned mutex
            // must not spam the console
            static LOGGED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
            if !LOGGED.swap(true, std::sync::atomic::Ordering::Relaxed) {
                crate::diag::error("view_link: view mutex is poisoned; no view link");
            }
            None
        }
    }
}

/// Unix time in seconds from the JS clock. `std::time::SystemTime::now()`
/// panics on wasm32-unknown-unknown (no OS clock), so screenshot file names
/// on WASM take the time from `Date.now()` instead.
#[wasm_bindgen(inline_js = "export function maps_now_millis() { return Date.now(); }")]
extern "C" {
    fn maps_now_millis() -> f64;
}

pub fn unix_seconds() -> i64 {
    (maps_now_millis() / 1000.0) as i64
}
