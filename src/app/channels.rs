//! Message channels between the loader/worker threads and the bevy world.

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

pub type TileMsg = (TileKey, ProcessedTile);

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
