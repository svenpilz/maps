//! On-demand tile processing and entity spawning: compute the visible tile
//! keys, process missing ones (rayon-parallel on native, inline on WASM), and
//! spawn one entity per shape with a unique z encoding the draw order.

use super::camera::Dirty;
use super::channels::{drain_rx, Channels};
use super::material::{PatternKind, PatternMaterial};
use super::mesh::build_mesh;
use super::state::{LayerEntity, MapCamera, MapState, TileRoot};
use crate::layers::Layer;
#[cfg(not(target_arch = "wasm32"))]
use crate::par;
use crate::process::process_tile;
use crate::tile::{TileKey, TILE_SIZE};
use bevy::prelude::*;
use std::collections::HashMap;

/// Compute the tiles visible in the current view and queue missing ones.
pub(crate) fn request_tiles(
    mut state: ResMut<MapState>,
    camera_q: Query<(&Camera, &GlobalTransform), With<MapCamera>>,
    window_q: Query<&Window>,
    ch: Res<Channels>,
) {
    let (Some(data), Some(index)) = (state.data.clone(), state.index.clone()) else {
        return;
    };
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
        if let Ok(w) = camera.viewport_to_world_2d(cam_tf, c) {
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
    if want.is_empty() {
        return;
    }
    // limit per frame (fewer on wasm, where processing is inline)
    #[cfg(not(target_arch = "wasm32"))]
    let max_new = 24;
    #[cfg(target_arch = "wasm32")]
    let max_new = 3;
    let country = state.country;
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
                process_tile(&data, &index, key, country)
            });
            for r in results {
                let _ = tx.send((r.key, r));
            }
        });
    }
    #[cfg(target_arch = "wasm32")]
    {
        // wasm: process inline (a few per frame to stay responsive)
        for key in keys {
            let r = process_tile(&data, &index, key, country);
            let _ = tx.send((r.key, r));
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
    mut pattern_cache: Local<HashMap<(TileKey, PatternKind, u64), Handle<PatternMaterial>>>,
    mut dirty: ResMut<Dirty>,
    mut drive_index: ResMut<super::drive::DriveIndex>,
) {
    for (key, tile) in drain_rx(&ch.tile_rx) {
        state.queued.remove(&key);
        let origin = state.origin;
        // feed the driving mode's spatial index with this tile's emitted
        // road surfaces + collision shapes
        super::drive::ingest_tile(&mut drive_index, &tile, origin);
        drive_index.gen = state.data_gen;
        let to_rel = move |p: crate::geom::V| crate::geom::V::new(
            p.x + key.origin().0 - origin.0,
            p.y + key.origin().1 - origin.1,
        );

        // bevy sorts 2D render phases by entity z only, so every shape gets its
        // own entity with a unique z encoding the exact draw order:
        // (OSM layer offset, layer z, stable shape index) — the same order the
        // raster uses via its stable sort. Shapes sharing a z (e.g. all road
        // areas of one OSM layer) would otherwise resolve arbitrarily and a
        // big area could cover a small one (island, cycleway area).
        let mut buckets: HashMap<(i32, Layer), Vec<usize>> = HashMap::new();
        for (i, s) in tile.shapes.iter().enumerate() {
            buckets
                .entry((s.z_off as i32, s.layer))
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
            for (rank, &si) in idxs.iter().enumerate() {
                let s = &tile.shapes[si];
                let z = base + rank as f32 * eps;
                let mesh = meshes.add(Mesh::from(build_mesh(s, to_rel)));
                let style = s.style;
                let alpha = style.alpha * style.color[3];
                if let Some(p) = style.pattern {
                    let kind = PatternKind::from(p);
                    let cell = p.cell() as f64;
                    let ko = key.origin();
                    let phase = (
                        ((ko.0 - origin.0) / cell).fract(),
                        ((ko.1 - origin.1) / cell).fract(),
                    );
                    let handle = pattern_cache
                        .entry((key, kind, style.key()))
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
                                lod: Vec4::new(
                                    crate::layers::pattern_detail(state.zoom, kind.into()),
                                    0.0,
                                    0.0,
                                    0.0,
                                ),
                            });
                            state.pattern_kinds.insert(h.id(), kind);
                            h
                        })
                        .clone();
                    spawn_shape(
                        &mut commands,
                        root,
                        mesh,
                        handle,
                        z,
                        LayerEntity { layer: *layer, min_zoom: s.min_zoom, max_zoom: s.max_zoom },
                    );
                } else {
                    let color = Color::srgba(style.color[0], style.color[1], style.color[2], alpha);
                    let handle = solid_cache
                        .entry(style.key())
                        .or_insert_with(|| solid_mats.add(ColorMaterial::from_color(color)))
                        .clone();
                    spawn_shape(
                        &mut commands,
                        root,
                        mesh,
                        handle,
                        z,
                        LayerEntity { layer: *layer, min_zoom: s.min_zoom, max_zoom: s.max_zoom },
                    );
                }
            }
        }
        state.loaded.insert(key, root);
        dirty.0 = true;
    }
}

/// Spawn one shape entity under the tile root at the given z.
fn spawn_shape<M: bevy::sprite_render::Material2d>(
    commands: &mut Commands,
    root: Entity,
    mesh: Handle<Mesh>,
    material: Handle<M>,
    z: f32,
    layer_ent: LayerEntity,
) {
    commands.spawn((
        bevy::ecs::hierarchy::ChildOf(root),
        Mesh2d(mesh),
        MeshMaterial2d(material),
        Transform::from_xyz(0.0, 0.0, z),
        layer_ent,
        Visibility::default(),
    ));
}
