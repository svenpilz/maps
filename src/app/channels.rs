//! Message channels between the loader/worker threads and the bevy world.

use super::drive::TileDrive;
use super::mesh::MeshBuild;
use super::prop::TileProps;
use crate::defaults::Country;
use crate::osm::model::OsmData;
use crate::process::ProcessedTile;
use crate::tile::{TileIndex, TileKey};
use bevy::prelude::Resource;
use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::{Arc, Mutex};

/// A file to load: from CLI/drag&drop path (native) or dropped bytes (wasm).
pub enum FileMsg {
    Path(std::path::PathBuf),
    Bytes(String, Vec<u8>),
}

pub enum DataMsg {
    Loaded {
        data: Arc<OsmData>,
        index: Arc<TileIndex>,
        country: Country,
    },
    Failed(String),
}

/// One processed tile plus its prebuilt shape meshes and drive data. Both are
/// built on the worker thread (alongside `process_tile`) so polygon
/// triangulation, vertex generation and the drive-index geometry copying stay
/// off the main thread; the main thread only registers the assets, spawns
/// entities and inserts the drive data into the spatial grid.
pub struct TileMsg {
    pub key: TileKey,
    /// Dataset generation this tile was processed from (captured in
    /// `request_tiles` next to the data/index/origin it was built from).
    /// `handle_tile_msgs` drops messages whose generation is stale, so a
    /// reload cannot ingest tiles of the previous dataset.
    pub gen: u64,
    pub tile: ProcessedTile,
    /// One mesh per entry in `tile.shapes`, in the same order.
    pub meshes: Vec<MeshBuild>,
    /// Driving/explore-mode spatial index data for this tile (see
    /// [`super::drive::build_tile_drive`]).
    pub drive: TileDrive,
    /// 3D prop spawn records for the iso drive mode (see
    /// [`super::prop::build_tile_props`]).
    pub props: TileProps,
}

/// The (tx, rx) pairs for the file / data / tile message channels.
pub type ChannelTriple = (
    Sender<FileMsg>,
    Mutex<Receiver<FileMsg>>,
    Sender<DataMsg>,
    Mutex<Receiver<DataMsg>>,
    Sender<TileMsg>,
    Mutex<Receiver<TileMsg>>,
);

/// Create the channel triple used by the app.
pub fn channels() -> ChannelTriple {
    let (file_tx, file_rx) = channel();
    let (data_tx, data_rx) = channel();
    let (tile_tx, tile_rx) = channel();
    (
        file_tx,
        Mutex::new(file_rx),
        data_tx,
        Mutex::new(data_rx),
        tile_tx,
        Mutex::new(tile_rx),
    )
}

#[derive(Resource)]
pub struct Channels {
    pub file_tx: Sender<FileMsg>,
    pub file_rx: Mutex<Receiver<FileMsg>>,
    pub data_tx: Sender<DataMsg>,
    pub data_rx: Mutex<Receiver<DataMsg>>,
    pub tile_tx: Sender<TileMsg>,
    pub tile_rx: Mutex<Receiver<TileMsg>>,
}

/// Drain all pending messages from a channel receiver.
pub(crate) fn drain_rx<T>(rx: &Mutex<Receiver<T>>) -> Vec<T> {
    let mut out = Vec::new();
    if let Ok(rx) = rx.lock() {
        while let Ok(m) = rx.try_recv() {
            out.push(m);
        }
    }
    out
}

/// Pop one pending message from a channel receiver, if any.
pub(crate) fn try_recv<T>(rx: &Mutex<Receiver<T>>) -> Option<T> {
    rx.lock().ok()?.try_recv().ok()
}
