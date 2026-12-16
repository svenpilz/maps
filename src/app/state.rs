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
    /// Visible tiles that are neither loaded nor queued, as of the last
    /// [`super::tiles::request_tiles`] run (it defers some behind the
    /// in-flight cap and the per-frame limit, so `queued` alone can be
    /// transiently empty while tiles are still missing). Part of the
    /// screenshot readiness signal: ready requires `want_count == 0` and
    /// `queued` empty. Set pessimistically nonzero on early returns so a
    /// stale zero cannot fire the signal.
    pub want_count: usize,
    pub status: String,
    /// True while an OSM file is being read/parsed (drives the loading
    /// spinner at the center of the window).
    pub loading: bool,
    /// True from the start of a file load until the initial scene is ready
    /// (dataset installed, no tiles queued/wanted, current frame rendered —
    /// the same ready signal the screenshot mode waits on). Keeps the loading
    /// spinner up through the initial tile processing, not just the file
    /// parse; cleared by [`update_scene_ready`] once the scene signals ready.
    /// On WASM it is set from app start (see [`MapPlugin`]): the inline parse
    /// blocks the main thread, so the loading text must already be on screen
    /// before a file is dropped.
    pub initial_scene_pending: bool,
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
    /// OSM layer offset of the shape (z_off = layer * 1000) — draw-order
    /// component for the iso-mode z re-encoding (see [`super::iso`]).
    pub z_off: f32,
    /// Rank of the shape within its (z_off, layer) bucket — draw-order
    /// component for the iso-mode z re-encoding.
    pub rank: u32,
    /// The entity's z in 2D modes (the exact draw-order encoding); restored
    /// when leaving iso mode.
    pub z2d: f32,
    /// True for shapes replaced by 3D props in iso mode (buildings, trees,
    /// lamps, bollards — not manholes): the LOD system keeps them hidden
    /// while iso mode is active (see [`super::prop`]).
    pub hide_in_iso: bool,
}

#[derive(Component)]
pub struct MapCamera;

/// Per-shape-entity data for the occlusion-transparency feature (see
/// [`super::occlude`]): the shape's draw-order key and its original/dimmed
/// material handles. Exactly one of the solid/pattern handle pairs is Some,
/// matching the entity's material type.
#[derive(Component)]
pub struct Occludable {
    /// Draw-order key: (OSM layer offset z_off, render-layer z).
    pub key: (f32, f32),
    pub solid_orig: Option<Handle<ColorMaterial>>,
    pub solid_dim: Option<Handle<ColorMaterial>>,
    pub pattern_orig: Option<Handle<PatternMaterial>>,
    pub pattern_dim: Option<Handle<PatternMaterial>>,
    /// Whether the entity currently shows its dimmed material.
    pub dimmed: bool,
}

/// Map from (tile key, shape index) to the shape's entity, for the occlusion
/// system's material swapping. Cleared when a new dataset is loaded.
#[derive(Resource, Default)]
pub struct ShapeEntities {
    pub gen: u64,
    pub map: HashMap<(TileKey, usize), Entity>,
}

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
        // WASM: the file parse runs inline on the main thread and blocks it,
        // so no frame can render between a file drop and the end of the parse
        // — an indicator shown only from load start would appear too late
        // (after the parse). Mark the initial scene pending from app start so
        // the loading text is already on screen from the first frames (window
        // creation); cleared on load failure (see handle_data_msgs) or when
        // the first scene signals ready. Native parses on a worker thread, so
        // its spinner starts with the load.
        // TODO(workaround): setting this from app start means the "loading ..."
        // text is already spawned and visible underneath the web modal before
        // any file is dropped. It is not seen there (the modal covers it), but
        // it must pre-exist so that when a file is dropped and the inline parse
        // blocks the main thread, the text is already on screen — otherwise the
        // page would show a blank frozen frame for the entire parse + initial
        // tile generation. A cleaner fix would spawn the indicator lazily on
        // the first frame after a file drop, before the parse begins.
        #[cfg(target_arch = "wasm32")]
        {
            app.world_mut().resource_mut::<MapState>().initial_scene_pending = true;
        }
        app.add_systems(Startup, setup_camera);
        app.add_systems(
            Update,
            (
                super::loading::handle_file_msgs,
                super::loading::handle_data_msgs,
                super::tiles::request_tiles,
                super::tiles::handle_tile_msgs,
                super::lod::update_lod,
                update_scene_ready,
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

/// Clear `initial_scene_pending` once the initial scene is ready: the dataset
/// is installed, no file is being loaded, and no tiles are queued/in flight/
/// backlogged or still wanted for the current view.
///
/// Note: this deliberately does NOT check `dirty.rendered == dirty.gen` (the
/// screenshot ready signal does, see [`super::shot`]). The spinner animation
/// calls `dirty.set()` every frame while visible, so that condition could
/// never become true while the spinner is up — a circular dependency that
/// kept the spinner on screen forever. The tile-pipeline conditions above are
/// sufficient: once they hold, the initial view is fully processed.
fn update_scene_ready(mut state: ResMut<MapState>) {
    if !state.initial_scene_pending {
        return;
    }
    let ready = state.data.is_some()
        && !state.loading
        && state.queued.is_empty()
        && state.want_count == 0;
    if ready {
        state.initial_scene_pending = false;
    }
}
