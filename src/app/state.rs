//! Map state: loaded OSM data, tile index, on-demand per-tile processing and
//! entity spawning. Processing runs multi-threaded (rayon) on native targets
//! and inline on WASM. See [`super::loading`], [`super::tiles`], [`super::lod`]
//! for the systems; this module holds the shared state and plugin wiring.

use crate::app::channels::Channels;
use crate::app::material::{PatternKind, PatternMaterial};
use crate::defaults::Country;
use crate::layers::Layer;
use crate::osm::model::OsmData;
use crate::tile::{TileIndex, TileKey};
use bevy::prelude::*;
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

#[derive(Resource, Default)]
pub struct MapState {
    pub data: Option<Arc<OsmData>>,
    pub index: Option<Arc<TileIndex>>,
    pub country: Country,
    /// Global origin subtracted from all world coordinates (bounds center).
    pub origin: (f64, f64),
    pub loaded: HashMap<TileKey, Entity>,
    pub queued: HashSet<TileKey>,
    pub status: String,
    /// True while an OSM file is being read/parsed (drives the loading
    /// spinner at the center of the window).
    pub loading: bool,
    /// Incremented every time a new dataset is installed; the overview map
    /// rebuilds its boundary outlines when this changes.
    pub data_gen: u64,
    pub pattern_kinds: HashMap<AssetId<PatternMaterial>, PatternKind>,
    pub patterns_on: bool,
    /// Pattern detail factor 0..1 for the current zoom (1 above zoom 20, 0 at
    /// and below zoom 18); fades high-frequency pattern features in between.
    /// Sett and paving stone fade over a wider ramp (full detail from zoom
    /// 22) — see [`crate::layers::pattern_detail`].
    pub pattern_detail: f32,
    /// Current OSM-style zoom (set by the LOD system; used when spawning new
    /// pattern materials so they get the right per-pattern detail factor).
    pub zoom: f64,
}

#[derive(Component)]
pub struct TileRoot {
    pub key: TileKey,
}

#[derive(Component)]
pub struct LayerEntity {
    pub layer: Layer,
    /// Per-shape min zoom (e.g. area:highway=traffic_island/footway/cycleway
    /// only from zoom 15); 0 = governed by the layer threshold alone.
    pub min_zoom: f64,
    /// Per-shape max zoom (e.g. landuse=residential's building-colored twin
    /// only below zoom 14); infinity = no upper bound.
    pub max_zoom: f64,
}

#[derive(Component)]
pub struct MapCamera;

pub struct MapPlugin;

impl Plugin for MapPlugin {
    fn build(&self, app: &mut App) {
        let (file_tx, file_rx, data_tx, data_rx, tile_tx, tile_rx) =
            crate::app::channels::channels();
        app.insert_resource(Channels {
            file_tx,
            file_rx,
            data_tx,
            data_rx,
            tile_tx,
            tile_rx,
        });
        app.init_resource::<MapState>();
        app.add_systems(Startup, setup_camera);
        app.add_systems(
            Update,
            (
                super::loading::handle_file_msgs,
                super::loading::handle_data_msgs,
                super::tiles::request_tiles,
                super::tiles::handle_tile_msgs,
                super::lod::update_lod,
            )
                .chain(),
        );
        // handle native drag&drop
        app.add_systems(Update, super::loading::handle_drag_drop);
        // wasm: publish the camera view so the page can mirror it into the URL
        #[cfg(target_arch = "wasm32")]
        app.add_systems(Update, publish_view_wasm);
    }
}

/// Publish the current camera view as (lon, lat, zoom) for the web page's URL
/// link (`crate::web::view_link`); wasm only.
#[cfg(target_arch = "wasm32")]
fn publish_view_wasm(cam: Res<super::camera::Cam>, state: Res<MapState>) {
    if state.data.is_none() {
        return;
    }
    let lon = crate::mercator::x_to_lon(cam.center.x + state.origin.0);
    let lat = crate::mercator::y_to_lat(cam.center.y + state.origin.1);
    crate::web::publish_view(lon, lat, super::camera::camera_zoom(cam.ppm));
}

fn setup_camera(mut commands: Commands) {
    commands.spawn((Camera2d, MapCamera));
}

/// Public entry: queue a file for loading (CLI arg or native drag&drop).
pub fn load_from_path(app: &mut App, path: std::path::PathBuf) {
    let world = app.world_mut();
    if let Some(ch) = world.get_resource::<Channels>() {
        let _ = ch.file_tx.send(crate::app::channels::FileMsg::Path(path));
    }
}
