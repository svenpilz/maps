//! On-demand tile processing and entity spawning: compute the visible tile
//! keys, process missing ones (rayon-parallel on native, inline on WASM), and
//! spawn one entity per shape with a unique z encoding the draw order.
//!
//! Mesh building (polygon triangulation, vertex generation) and drive-index
//! data construction happen on the worker threads alongside `process_tile`;
//! the main thread only registers the finished meshes, spawns entities and
//! inserts the drive data into the spatial grid, bounded per frame by a shape
//! budget so a backed-up channel cannot block it for seconds.

use super::camera::Dirty;
use super::channels::{try_recv, Channels, TileMsg};
use super::material::{PatternKind, PatternMaterial};
use super::mesh::{build_mesh, MeshBuild};
use super::occlude::DIM_FACTOR;
use super::state::{LayerEntity, MapCamera, MapState, Occludable, ShapeEntities, TileRoot};
use crate::defaults::Country;
use crate::layers::Layer;
use crate::osm::model::OsmData;
#[cfg(not(target_arch = "wasm32"))]
use crate::par;
use crate::process::process_tile;
use crate::tile::{TileIndex, TileKey, TILE_SIZE};
use bevy::prelude::*;
use bevy::sprite_render::AlphaMode2d;
use std::collections::HashMap;

/// Pattern-material cache key: (tile, pattern kind, style key, dataset
/// generation, quantized detail level). The generation is part of the key
/// because a material's pattern phase is baked from the dataset origin, which
/// changes on reload. The detail level (quantized to 5 steps) is part of the
/// key because the material's LOD depends on the zoom — without it, revisiting
/// a tile at a different zoom would reuse a stale-LOD material.
type PatternCacheKey = (TileKey, PatternKind, u64, u64, u8);

/// Max tiles in flight (queued but not yet handled): worker-busy plus
/// channel backlog. Caps how far the request side can run ahead of the main
/// thread's handling capacity (backpressure).
#[cfg(not(target_arch = "wasm32"))]
const MAX_IN_FLIGHT: usize = 32;
#[cfg(target_arch = "wasm32")]
const MAX_IN_FLIGHT: usize = 8;

/// Main-thread shape budget per frame in `handle_tile_msgs`: whole tiles are
/// handled until this many shapes have been spawned (always at least one
/// tile), leaving the rest in the channel for the next frames.
const SHAPE_BUDGET_PER_FRAME: usize = 2000;

/// Highest rank offset a shape gets within its (z_off, layer) bucket. Both z
/// encodings are designed for ranks below 2048 (the iso encoding keeps
/// 2048 * c below the smallest render-layer gap; the 2D ulp-floored eps keeps
/// 2047 offsets below it too), and neither can represent more without ranks
/// spilling into the NEXT bucket's z range (draw-order inversion). Buckets
/// larger than this (dense city tiles) collide within the bucket — harmless,
/// the shapes share a base z anyway — instead of spilling over.
const MAX_SHAPE_RANK: u32 = 2047;

/// Process one tile and prebuild everything the main thread needs: shape
/// meshes and driving-mode index data. Runs on the worker threads on native,
/// inline on the main thread on WASM (single-threaded there). `origin` is the
/// app origin used to map tile-local to app-relative meters.
///
/// A panic anywhere in processing is converted into an empty tile message: a
/// worker thread that dies would otherwise never send anything, leaving the
/// key in `state.queued` forever (the loading spinner spins and the render
/// loop busy-redraws until MAX_IN_FLIGHT blocks all further tile requests).
fn process_with_meshes(
    data: &OsmData,
    index: &TileIndex,
    key: TileKey,
    country: Country,
    origin: (f64, f64),
    gen: u64,
) -> TileMsg {
    let build = || {
        let tile = process_tile(data, index, key, country);
        let (ox, oy) = key.origin();
        let to_rel = move |p: crate::geom::V| {
            crate::geom::V::new(p.x + ox - origin.0, p.y + oy - origin.1)
        };
        let meshes = tile.shapes.iter().map(|s| build_mesh(s, to_rel)).collect();
        let drive = super::drive::build_tile_drive(&tile, origin);
        let props = super::prop::build_tile_props(&tile, origin);
        TileMsg { key, gen, tile, meshes, drive, props }
    };
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(build)).unwrap_or_else(|_| {
        bevy::log::error!("tile {key:?}: processing panicked, emitting an empty tile");
        TileMsg {
            key,
            gen,
            tile: crate::process::ProcessedTile { key, ..Default::default() },
            meshes: Vec::new(),
            drive: Default::default(),
            props: Default::default(),
        }
    })
}

/// Compute the tiles visible in the current view and queue missing ones.
pub(crate) fn request_tiles(
    mut state: ResMut<MapState>,
    camera_q: Query<(&Camera, &GlobalTransform), With<MapCamera>>,
    window_q: Query<&Window>,
    ch: Res<Channels>,
    cam: Res<super::camera::Cam>,
    enc: Res<super::iso::IsoEncoding>,
) {
    let (Some(data), Some(index)) = (state.data.clone(), state.index.clone()) else {
        return;
    };
    // Pessimistic default until the visible set is computed below: any
    // early return leaves want_count nonzero, so the screenshot readiness
    // signal cannot fire on a stale "all visible tiles satisfied" value.
    state.want_count = 1;
    let Ok((camera, cam_tf)) = camera_q.single() else {
        return;
    };
    let Ok(window) = window_q.single() else {
        return;
    };
    let vp = window.resolution.physical_size().as_vec2();
    let corners = [
        Vec2::new(0.0, 0.0),
        Vec2::new(vp.x, 0.0),
        Vec2::new(0.0, vp.y),
        Vec2::new(vp.x, vp.y),
    ];
    let mut min = (f64::INFINITY, f64::INFINITY);
    let mut max = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for c in corners {
        // iso mode: unproject analytically onto the ground plane (the bevy
        // helper assumes the top-down mapping); 2D modes: the exact
        // existing path
        let w = if enc.active {
            Some(super::iso::screen_to_ground(&cam, vp, c.as_dvec2()).as_vec2())
        } else {
            camera.viewport_to_world_2d(cam_tf, c).ok()
        };
        if let Some(w) = w {
            // camera world space is app-origin-relative; tile keys are absolute
            let (rx, ry) = (w.x as f64 + state.origin.0, w.y as f64 + state.origin.1);
            min.0 = min.0.min(rx);
            min.1 = min.1.min(ry);
            max.0 = max.0.max(rx);
            max.1 = max.1.max(ry);
        }
    }
    if !min.0.is_finite() {
        return;
    }
    // expand by half a tile for rotation coverage
    let pad = TILE_SIZE * 0.75;
    let k0 = TileKey::from_pos(min.0 - pad, min.1 - pad);
    let k1 = TileKey::from_pos(max.0 + pad, max.1 + pad);
    let mut want: Vec<TileKey> = Vec::new();
    for x in k0.x..=k1.x {
        for y in k0.y..=k1.y {
            let k = TileKey { x, y };
            if !state.loaded.contains_key(&k) && !state.queued.contains(&k) {
                want.push(k);
            }
        }
    }
    // visible tiles neither loaded nor queued — including any deferred
    // behind the in-flight cap / per-frame limit below (readiness signal)
    state.want_count = want.len();
    // backpressure: stop queueing while many tiles are already in flight, so
    // the channel backlog cannot grow without bound while the main thread is
    // busy handling tiles
    if want.is_empty() || state.queued.len() >= MAX_IN_FLIGHT {
        return;
    }
    // limit per frame (fewer on wasm, where processing is inline)
    #[cfg(not(target_arch = "wasm32"))]
    let max_new = 24;
    #[cfg(target_arch = "wasm32")]
    let max_new = 3;
    let country = state.country;
    let origin = state.origin;
    let gen = state.data_gen;
    let tx = ch.tile_tx.clone();
    let keys: Vec<TileKey> = want.into_iter().take(max_new).collect();
    for k in &keys {
        state.queued.insert(*k);
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        let data = data.clone();
        let index = index.clone();
        std::thread::spawn(move || {
            let results = par::map_collect(keys, |key| {
                process_with_meshes(&data, &index, key, country, origin, gen)
            });
            for r in results {
                let _ = tx.send(r);
            }
        });
    }
    #[cfg(target_arch = "wasm32")]
    {
        // wasm: process inline (a few per frame to stay responsive)
        for key in keys {
            let _ = tx.send(process_with_meshes(&data, &index, key, country, origin, gen));
        }
    }
}

#[allow(clippy::too_many_arguments)] // bevy system params
pub(crate) fn handle_tile_msgs(
    mut commands: Commands,
    mut state: ResMut<MapState>,
    ch: Res<Channels>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut solid_mats: ResMut<Assets<ColorMaterial>>,
    mut pattern_mats: ResMut<Assets<PatternMaterial>>,
    mut solid_cache: Local<HashMap<u64, Handle<ColorMaterial>>>,
    mut pattern_cache: Local<HashMap<PatternCacheKey, Handle<PatternMaterial>>>,
    mut solid_dim_cache: Local<HashMap<u64, Handle<ColorMaterial>>>,
    mut pattern_dim_cache: Local<HashMap<PatternCacheKey, Handle<PatternMaterial>>>,
    mut cache_gen: Local<u64>,
    mut dirty: ResMut<Dirty>,
    mut drive_index: ResMut<super::drive::DriveIndex>,
    mut shape_entities: ResMut<ShapeEntities>,
    mut props_index: ResMut<super::prop::PropsIndex>,
    enc: Res<super::iso::IsoEncoding>,
) {
    // a new dataset was loaded: drop the stale shape->entity map
    if shape_entities.gen != state.data_gen {
        shape_entities.map.clear();
        shape_entities.gen = state.data_gen;
    }
    // dataset reload: evict all material caches — old-gen entries would leak
    // (never matched again but never freed) and solid-cache entries keyed only
    // by style would collide across datasets with different origins
    if *cache_gen != state.data_gen {
        solid_cache.clear();
        pattern_cache.clear();
        solid_dim_cache.clear();
        pattern_dim_cache.clear();
        // stale handle->kind entries would never match again (their assets
        // are gone) but would grow the map and the lod.rs sweep forever
        state.pattern_kinds.clear();
        *cache_gen = state.data_gen;
    }
    // Handle whole tiles until the per-frame shape budget is spent (always at
    // least one tile), leaving the rest in the channel for the next frames —
    // spawning every pending tile in one frame would block the main thread.
    let mut spent = 0usize;
    let mut handled = 0usize;
    while handled == 0 || spent < SHAPE_BUDGET_PER_FRAME {
        let Some(msg) = try_recv(&ch.tile_rx) else {
            break;
        };
        let TileMsg { key, gen, tile, meshes: mesh_builds, drive, props } = msg;
        // stale message from a previous dataset (in flight across a reload):
        // drop it without touching queued/loaded — the new dataset may have
        // re-queued the same key (see handle_data_msgs)
        if gen != state.data_gen {
            continue;
        }
        spent += tile.shapes.len();
        handled += 1;
        state.queued.remove(&key);
        let origin = state.origin;
        // insert the worker-built drive data into the spatial grid; clear the
        // grid first when the dataset changed, so surfaces/obstacles of the
        // old dataset never linger as ghost collisions (the per-tile insert
        // below must not re-stamp a stale gen either)
        if drive_index.gen != state.data_gen {
            drive_index.clear();
            drive_index.gen = state.data_gen;
        }
        super::drive::add_tile(&mut drive_index, key, drive);
        // prop spawn records for the iso mode (entities are spawned by
        // prop::update_props while iso mode is active); register the
        // worker-built extruded building meshes
        let mut props = props;
        props.gen = gen;
        for b in props.buildings.iter_mut() {
            if let Some(mb) = b.mesh_build.take() {
                b.mesh = Some(meshes.add(mb.build()));
            }
        }
        for f in props.fences.iter_mut() {
            if let Some(mb) = f.mesh_build.take() {
                f.mesh = Some(meshes.add(mb.build()));
            }
        }
        if props_index.gen != state.data_gen {
            props_index.tiles.clear();
            props_index.gen = state.data_gen;
        }
        props_index.tiles.insert(key, props);
        // prebuilt on the worker thread, one per shape, consumed by index
        let mut mesh_builds: Vec<Option<MeshBuild>> =
            mesh_builds.into_iter().map(Some).collect();

        // bevy sorts 2D render phases by entity z only, so every shape gets its
        // own entity with a unique z encoding the exact draw order:
        // (OSM layer offset, layer z, stable shape index) — the same order the
        // raster uses via its stable sort. Shapes sharing a z (e.g. all road
        // areas of one OSM layer) would otherwise resolve arbitrarily and a
        // big area could cover a small one (island, cycleway area).
        let mut buckets: HashMap<(i32, Layer), Vec<usize>> = HashMap::new();
        for (i, s) in tile.shapes.iter().enumerate() {
            buckets
                .entry((s.z_off.floor() as i32, s.layer))
                .or_default()
                .push(i);
        }
        // sort buckets by base z: each bucket's rank offsets must stay below
        // the NEXT bucket's base — adjacent render layers can be only 0.5
        // apart (StopLine 43 / RailLine 43.5 / Kerb 44), so a flat 0.9
        // spread would let a large bucket spill over the next layer's shapes
        let mut sorted: Vec<((i32, Layer), Vec<usize>)> = buckets.into_iter().collect();
        sorted.sort_by(|a, b| {
            let (ka, la) = a.0;
            let (kb, lb) = b.0;
            (ka as f32 + la.z()).total_cmp(&(kb as f32 + lb.z()))
        });

        let root = commands
            .spawn((TileRoot { key }, Transform::default(), Visibility::default()))
            .id();
        for (bi, ((zoff, layer), idxs)) in sorted.iter().enumerate() {
            let base = *zoff as f32 + layer.z();
            let n = idxs.len() as f32;
            let next_base = sorted
                .get(bi + 1)
                .map(|(k, _)| k.0 as f32 + k.1.z());
            let gap = next_base.map(|nb| (nb - base).max(0.0)).unwrap_or(1.0);
            // rank offset: below the gap to the next bucket, but above the
            // f32 ulp at this magnitude so every z stays distinct
            let eps = (gap.min(1.0) * 0.9 / n).max(base.abs() * 2.4e-7);
            // TODO: Ranks clamp at MAX_SHAPE_RANK — dense tiles (2400+ points
            // in one bucket is common) lose deterministic draw order within
            // the bucket. May need a better z-encoding scheme (e.g. per-layer
            // rank spaces, or sorting by a stable key instead of f32 z).
            for (rank, &si) in idxs.iter().enumerate() {
                let s = &tile.shapes[si];
                let rank = (rank as u32).min(MAX_SHAPE_RANK);
                let z2d = base + rank as f32 * eps;
                // iso mode: compressed draw-order z (see super::iso)
                let z = if enc.active {
                    enc.encode(s.z_off, s.layer.z(), rank)
                } else {
                    z2d
                };
                let Some(build) = mesh_builds.get_mut(si).and_then(|b| b.take()) else {
                    bevy::log::error!(
                        "tile {key:?}: shape {si} has no mesh build (internal bookkeeping mismatch); skipping the shape"
                    );
                    continue;
                };
                let mesh = meshes.add(Mesh::from(build));
                let style = s.style;
                let alpha = style.alpha * style.color[3];
                let draw_key = (s.z_off, s.layer.z());
                // iso mode replaces buildings, point features (except
                // manholes) and fences with 3D props — the LOD system hides
                // these
                let hide_in_iso = s.layer == Layer::Building
                    || s.layer == Layer::Fence
                    || matches!(
                        &s.kind,
                        crate::process::ShapeKind::Point { kind, .. }
                            if !matches!(
                                *kind,
                                crate::process::PointKind::Manhole
                                    | crate::process::PointKind::TrolleyBay
                            )
                    );
                let layer_ent = LayerEntity {
                    layer: s.layer,
                    min_zoom: s.min_zoom,
                    max_zoom: s.max_zoom,
                    z_off: s.z_off,
                    rank,
                    z2d,
                    hide_in_iso,
                };
                if let Some(p) = style.pattern {
                    let kind = PatternKind::from(p);
                    let cell = p.cell() as f64;
                    let tile_origin = key.origin();
                    let phase = (
                        ((tile_origin.0 - origin.0) / cell).fract(),
                        ((tile_origin.1 - origin.1) / cell).fract(),
                    );
                    let detail = crate::layers::pattern_detail(state.zoom, kind.into());
                    // quantize detail to 5 levels (0..=4) for the cache key —
                    // enough resolution to avoid visible LOD popping while
                    // bounding cache growth across zoom changes
                    let detail_q = (detail * 4.0).round() as u8;
                    let cache_key = (key, kind, style.key(), state.data_gen, detail_q);
                    let handle = pattern_cache
                        .entry(cache_key)
                        .or_insert_with(|| {
                            let h = pattern_mats.add(PatternMaterial {
                                data: Vec4::new(
                                    phase.0 as f32,
                                    phase.1 as f32,
                                    cell as f32,
                                    // patterns off: 255 + kind, the shader then
                                    // renders the pattern's static average color
                                    if state.patterns_on {
                                        kind as u32 as f32
                                    } else {
                                        255.0 + kind as u32 as f32
                                    },
                                ),
                                color: Vec4::new(style.color[0], style.color[1], style.color[2], alpha),
                                lod: Vec4::new(detail, 0.0, 0.0, 0.0),
                            });
                            state.pattern_kinds.insert(h.id(), kind);
                            h
                        })
                        .clone();
                    // dimmed variant for the occlusion-transparency feature:
                    // same pattern/phase, alpha scaled by DIM_FACTOR
                    let dim_handle = pattern_dim_cache
                        .entry(cache_key)
                        .or_insert_with(|| {
                            let h = pattern_mats.add(PatternMaterial {
                                data: Vec4::new(
                                    phase.0 as f32,
                                    phase.1 as f32,
                                    cell as f32,
                                    if state.patterns_on {
                                        kind as u32 as f32
                                    } else {
                                        255.0 + kind as u32 as f32
                                    },
                                ),
                                color: Vec4::new(
                                    style.color[0],
                                    style.color[1],
                                    style.color[2],
                                    alpha * DIM_FACTOR,
                                ),
                                lod: Vec4::new(detail, 0.0, 0.0, 0.0),
                            });
                            state.pattern_kinds.insert(h.id(), kind);
                            h
                        })
                        .clone();
                    let e = spawn_shape(
                        &mut commands,
                        root,
                        mesh,
                        handle.clone(),
                        z,
                        layer_ent,
                        Occludable {
                            key: draw_key,
                            solid_orig: None,
                            solid_dim: None,
                            pattern_orig: Some(handle),
                            pattern_dim: Some(dim_handle),
                            dimmed: false,
                        },
                    );
                    shape_entities.map.insert((key, si), e);
                } else {
                    // Solid map shapes also always render through the blend
                    // path (CPU z-sort, no depth writes) so flat shapes can
                    // never z-fight — see PatternMaterial::alpha_mode.
                    let color = Color::srgba(style.color[0], style.color[1], style.color[2], alpha);
                    let handle = solid_cache
                        .entry(style.key())
                        .or_insert_with(|| {
                            solid_mats.add(ColorMaterial {
                                color,
                                alpha_mode: AlphaMode2d::Blend,
                                ..Default::default()
                            })
                        })
                        .clone();
                    let dim_handle = solid_dim_cache
                        .entry(style.key())
                        .or_insert_with(|| {
                            solid_mats.add(ColorMaterial {
                                color: Color::srgba(
                                    style.color[0],
                                    style.color[1],
                                    style.color[2],
                                    alpha * DIM_FACTOR,
                                ),
                                alpha_mode: AlphaMode2d::Blend,
                                ..Default::default()
                            })
                        })
                        .clone();
                    let e = spawn_shape(
                        &mut commands,
                        root,
                        mesh,
                        handle.clone(),
                        z,
                        layer_ent,
                        Occludable {
                            key: draw_key,
                            solid_orig: Some(handle),
                            solid_dim: Some(dim_handle),
                            pattern_orig: None,
                            pattern_dim: None,
                            dimmed: false,
                        },
                    );
                    shape_entities.map.insert((key, si), e);
                }
            }
        }
        state.loaded.insert(key, root);
    }
    if handled > 0 || !state.queued.is_empty() {
        // new content to show, and/or more tiles in flight or backed up in
        // the channel: keep frames coming so the backlog drains over the
        // next frames instead of stalling until the next input event
        dirty.set();
    }
}

/// Spawn one shape entity under the tile root at the given z. Returns the
/// entity id (for the shape->entity map used by the occlusion system).
fn spawn_shape<M: bevy::sprite_render::Material2d>(
    commands: &mut Commands,
    root: Entity,
    mesh: Handle<Mesh>,
    material: Handle<M>,
    z: f32,
    layer_ent: LayerEntity,
    occludable: Occludable,
) -> Entity {
    commands
        .spawn((
            bevy::ecs::hierarchy::ChildOf(root),
            Mesh2d(mesh),
            MeshMaterial2d(material),
            Transform::from_xyz(0.0, 0.0, z),
            layer_ent,
            occludable,
            Visibility::default(),
        ))
        .id()
}
