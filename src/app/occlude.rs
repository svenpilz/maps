//! Occlusion transparency: in explore/iso-drive mode the current object (under
//! the cursor / car) defines the baseline; shapes on a strictly higher OSM
//! layer that overlap it are drawn extra transparent (alpha × [`DIM_FACTOR`])
//! so the road and its features underneath stay visible. Connected objects
//! (source ways sharing nodes — a road transitioning onto a bridge) never
//! dim each other; only genuine occlusions (a bridge passing over a different
//! road) do. See [`super::drive`] for the spatial index and the overlap /
//! connectivity queries this system builds on. The baseline's display
//! metadata is published in `OcclusionState::baseline_meta` for the explore
//! mode's overlay (read by `super::drive::drive_frame`).

use super::camera::{Cam, Dirty};
use super::drive::{
    connected_layer_occluder, occluders_above, occluders_below, occluders_overlapping,
    shares_src_nodes, topmost_occluder_at, topmost_occluder_at_layer, DriveIndex, HighlightRoot,
    Mode, ModeUi, Occluder,
};
use super::input::CursorState;
use super::material::PatternMaterial;
use super::overview::quads_mesh;
use super::prop::{PropAssets, PropEntity};
use super::state::{MapState, Occludable, ShapeEntities};
use crate::geom::{ribbon_quads, V};
use crate::layers::Layer;
use crate::process::ShapeMeta;
use crate::tile::TileKey;
use bevy::math::DVec2;
use bevy::prelude::*;
use std::collections::HashSet;

/// Alpha multiplier for dimmed shapes: 5% of the original alpha.
pub const DIM_FACTOR: f32 = 0.05;

/// Occlusion system state: which entities are currently dimmed, plus the
/// explore-mode highlight tracking.
#[derive(Resource, Default)]
pub struct OcclusionState {
    /// Entities currently showing their dimmed material.
    dimmed: HashSet<Entity>,
    /// Identity ((tile key, shape index)) of the currently highlighted
    /// object in explore mode, plus the outline width bucket (rounded to
    /// 0.05 m) — the outline mesh is rebuilt when either changes.
    highlight_id: Option<((TileKey, usize), i32)>,
    /// Sticky explore-mode baseline: the OSM layer offset (z_off) of the
    /// object the cursor is currently on. While any baseline-eligible object
    /// on this layer is under the cursor, the baseline stays on this layer —
    /// following a road does not switch to a bridge above it. Cleared when
    /// the cursor leaves all objects on this layer.
    sticky_z_off: Option<f32>,
    /// Source node IDs of the previous baseline object (paired with
    /// `sticky_z_off`): used to follow a connected road into a negative
    /// layer (a tunnel) when the cursor moves off the road onto the cover
    /// above the tunnel portal.
    sticky_nodes: std::sync::Arc<[i64]>,
    /// Display metadata of the current baseline object — read by the explore
    /// mode's overlay (drive_frame) so the overlay describes the highlighted
    /// object. Written here, one frame ahead of the overlay's read.
    pub(crate) baseline_meta: Option<ShapeMeta>,
    /// Negative OSM layer offset (z_off) whose tunnel shapes are currently
    /// revealed: the baseline's z_off while the baseline itself is on a
    /// negative layer (explore mode following a road into a tunnel, iso
    /// drive inside one). Negative-z_off shape entities stay hidden unless
    /// their z_off matches this — tunnels are covered and must not render
    /// from the top (see [`super::lod`]). None in browse mode and whenever
    /// the baseline is not in a tunnel.
    pub(crate) revealed_z_off: Option<f32>,
    /// (tile key, shape index) of fence and point-feature shapes whose 3D
    /// prop must be hidden in iso mode because the flat map cannot
    /// depth-occlude them. The iso z encoding keeps all flat shapes
    /// (including bridge decks) at ground level as a pure sort key, so a
    /// flat deck cannot occlude a 3D prop via the depth buffer: a fence or
    /// lamp/tree/bollard on a bridge deck (higher OSM layer) pokes through
    /// when driving underneath, and a ground-level one (lower OSM layer)
    /// pokes through the deck when driving on the bridge. Contains shapes
    /// that are higher-layer occluders of the baseline (dimmed), shapes on
    /// a lower layer covered by the baseline, and cascade-dimmed shapes.
    /// Read by [`super::prop::update_props`].
    pub(crate) hidden_prop_ids: HashSet<(TileKey, usize)>,
}

/// The current object whose higher-layer occluders get dimmed.
struct Baseline {
    ring: Vec<V>,
    holes: Vec<Vec<V>>,
    /// OSM layer offset (z_off = layer * 1000). Only shapes on a strictly
    /// higher OSM layer occlude the baseline — same-layer features (markings,
    /// kerbs) are part of the baseline object and stay opaque.
    z_off: f32,
    /// Identity for highlight change detection (explore mode only):
    /// (tile key, shape index). None in iso drive mode.
    id: Option<(TileKey, usize)>,
    /// Node IDs of the baseline's source OSM way. Used to skip occluders
    /// connected to the baseline via a shared node.
    src_nodes: std::sync::Arc<[i64]>,
    /// Display metadata of the baseline's source object (explore overlay).
    meta: ShapeMeta,
}

impl Baseline {
    fn from_occluder(key: TileKey, o: &Occluder, explore: bool) -> Baseline {
        Baseline {
            ring: o.ring.clone(),
            holes: o.holes.clone(),
            z_off: o.key.0,
            id: if explore { Some((key, o.shape_idx)) } else { None },
            src_nodes: o.src_nodes.clone(),
            meta: o.meta.clone(),
        }
    }
}

/// May the explore-mode baseline transition from `from_z` to `to_z` along a
/// connected road (shared source nodes)? Up onto a higher layer from a
/// non-negative layer (moving onto a bridge deck), or down into a negative
/// layer (into a tunnel) — negative layers are followed like bridges.
/// Up-transitions OUT of a negative layer are not taken (the sticky layer
/// clears when the cursor leaves the negative-layer object instead), so the
/// two directions cannot oscillate in a portal overlap region.
fn layer_transition_allowed(from_z: f32, to_z: f32) -> bool {
    (to_z > from_z && from_z >= 0.0) || (to_z < from_z && to_z < 0.0)
}

/// Find the baseline object at `pos`.
///
/// Explore mode uses a sticky layer: while any baseline-eligible object on
/// the current layer is under the cursor, the baseline stays on that layer
/// (following a road does not switch to a foreign bridge overhead). Moving
/// onto a connected higher-layer object — a bridge whose source way shares
/// nodes with the current object, i.e. driving onto the bridge — transitions
/// the baseline up; moving onto a connected NEGATIVE-layer object (a tunnel
/// at a shared portal node) transitions it down — negative layers are
/// followed like bridges. Connected lower-layer objects on non-negative
/// layers never pull the baseline down, so overlap regions cannot oscillate.
/// When the cursor moves off the followed road onto an unconnected object on
/// the same layer (e.g. the building above a tunnel portal), a connected
/// negative-layer object under the cursor (the tunnel) is followed first.
/// Drive mode follows the car's layer strictly — the baseline is looked up
/// only on the car's own OSM layer, with no fallback to other layers, so the
/// dimmed set cannot oscillate across gaps in a layer's occluder coverage
/// (the before/after-bridge special case: the car's layer is authoritative).
fn compute_baseline(
    idx: &DriveIndex,
    pos: V,
    sticky: &mut Option<f32>,
    sticky_nodes: &mut std::sync::Arc<[i64]>,
    mode: Mode,
    car_layer: f64,
) -> Option<Baseline> {
    if mode.is_driving() {
        let z = (car_layer * 1000.0) as f32;
        if let Some((key, o)) = topmost_occluder_at_layer(idx, pos, z) {
            return Some(Baseline::from_occluder(key, o, false));
        }
        // No fallback to other layers: the car's layer defines the baseline.
        // Falling back to a different-layer object (e.g. the ground above a
        // tunnel) made the baseline — and thus the dimmed set — oscillate as
        // the car moved across gaps in the layer's occluder coverage,
        // causing visible transparency flicker.
        return None;
    }
    if let Some(z) = *sticky {
        if let Some((key, o)) = topmost_occluder_at_layer(idx, pos, z) {
            // connected layer transition from the current object (up onto a
            // bridge, down into a tunnel)
            if let Some((key2, o2)) = connected_layer_occluder(idx, pos, o.key.0, &o.src_nodes) {
                if layer_transition_allowed(o.key.0, o2.key.0) {
                    *sticky = Some(o2.key.0);
                    *sticky_nodes = o2.src_nodes.clone();
                    return Some(Baseline::from_occluder(key2, o2, true));
                }
            }
            // the object on the sticky layer changed to one NOT connected to
            // the previous baseline (e.g. the followed road ends at a tunnel
            // portal and the cursor is now over the building above the
            // tunnel): follow a connected negative-layer object (the tunnel)
            // under the cursor before switching to the new object
            if !shares_src_nodes(&o.src_nodes, &sticky_nodes) {
                if let Some((key2, o2)) = connected_layer_occluder(idx, pos, z, &sticky_nodes) {
                    // only DOWN into a negative layer (the down clause of
                    // layer_transition_allowed relative to the sticky layer),
                    // so this cannot oscillate with the transition above
                    if o2.key.0 < z && o2.key.0 < 0.0 {
                        *sticky = Some(o2.key.0);
                        *sticky_nodes = o2.src_nodes.clone();
                        return Some(Baseline::from_occluder(key2, o2, true));
                    }
                }
            }
            *sticky_nodes = o.src_nodes.clone();
            return Some(Baseline::from_occluder(key, o, true));
        }
        // cursor left all objects on the sticky layer
        *sticky = None;
        *sticky_nodes = std::sync::Arc::from(&[][..]);
    }
    if let Some((key, o)) = topmost_occluder_at(idx, pos) {
        *sticky = Some(o.key.0);
        *sticky_nodes = o.src_nodes.clone();
        return Some(Baseline::from_occluder(key, o, true));
    }
    None
}

/// Highlight outline width in world meters: constant ~3 px on screen, so it
/// scales inversely with the zoom (pixels per meter).
fn highlight_width(cam: &Cam) -> f64 {
    3.0 / cam.ppm.max(1e-9)
}

/// Outline mesh around a ring (and its holes): a ribbon of the given width
/// centered on each edge. Positions are app-origin-relative meters (the
/// baseline ring already is), matching the highlight entity's identity
/// transform.
///
/// Shape rings are stored WITHOUT the duplicated closing vertex (see
/// `collect::closed_ring`), but `ribbon_quads`/`strip_quads` only connect
/// consecutive points — so the ring must be explicitly closed here or the
/// last-to-first edge would be missing from the outline.
fn build_outline_mesh(ring: &[V], holes: &[Vec<V>], width: f64) -> Mesh {
    fn closed(r: &[V]) -> Vec<V> {
        if r.len() >= 2 && r.first() != r.last() {
            let mut c = r.to_vec();
            c.push(r[0]);
            c
        } else {
            r.to_vec()
        }
    }
    let mut quads: Vec<[V; 4]> = Vec::new();
    if ring.len() >= 2 {
        quads.extend(ribbon_quads(&closed(ring), width));
    }
    for h in holes {
        if h.len() >= 2 {
            quads.extend(ribbon_quads(&closed(h), width));
        }
    }
    quads_mesh(&quads)
}

/// Query type for solid-material shape entities. The `Without` filter makes
/// the two material queries disjoint (bevy error B0001): an entity carries
/// exactly one material type.
type SolidQ<'w, 's> = Query<
    'w,
    's,
    (&'static mut Occludable, &'static mut MeshMaterial2d<ColorMaterial>),
    Without<MeshMaterial2d<PatternMaterial>>,
>;

/// Query type for pattern-material shape entities (see [`SolidQ`]).
type PatternQ<'w, 's> = Query<
    'w,
    's,
    (&'static mut Occludable, &'static mut MeshMaterial2d<PatternMaterial>),
    Without<MeshMaterial2d<ColorMaterial>>,
>;

/// Query type for 3D prop entities (iso mode): they dim together with
/// their source 2D shape.
type PropQ<'w, 's> = Query<
    'w,
    's,
    (
        &'static mut PropEntity,
        &'static mut MeshMaterial2d<super::prop::PropMaterial>,
    ),
>;

/// Swap one entity between its original and dimmed material.
fn set_dimmed_entity(e: Entity, dim: bool, solid_q: &mut SolidQ, pattern_q: &mut PatternQ) {
    if let Ok((mut occ, mut mat)) = solid_q.get_mut(e) {
        if occ.dimmed != dim {
            let handle = if dim { occ.solid_dim.clone() } else { occ.solid_orig.clone() };
            occ.dimmed = dim;
            if let Some(h) = handle {
                mat.0 = h;
            }
        }
    } else if let Ok((mut occ, mut mat)) = pattern_q.get_mut(e) {
        if occ.dimmed != dim {
            let handle = if dim { occ.pattern_dim.clone() } else { occ.pattern_orig.clone() };
            occ.dimmed = dim;
            if let Some(h) = handle {
                mat.0 = h;
            }
        }
    }
}

/// Per-frame occlusion system (runs after [`super::drive::drive_frame`]): 
/// compute the baseline, update the explore-mode highlight outline, find the
/// shapes to dim (direct overlap + one cascade level), and swap materials
/// only on change.
#[allow(clippy::too_many_arguments)] // bevy system params
pub(crate) fn update_occlusion(
    mut occ_state: ResMut<OcclusionState>,
    ui: Res<ModeUi>,
    index: Res<DriveIndex>,
    state: Res<MapState>,
    shape_entities: Res<ShapeEntities>,
    cam: Res<Cam>,
    cursor_state: Res<CursorState>,
    shot: super::shot::ShotParams,
    window_q: Query<&Window>,
    mut dirty: ResMut<Dirty>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut highlight_q: Query<(&mut Mesh2d, &mut Visibility), With<HighlightRoot>>,
    mut solid_q: SolidQ,
    mut pattern_q: PatternQ,
    mut prop_q: PropQ,
    prop_assets: Res<PropAssets>,
) {
    // a new dataset invalidates all entity handles and the index
    if index.gen != state.data_gen || shape_entities.gen != state.data_gen {
        occ_state.dimmed.clear();
        occ_state.highlight_id = None;
        occ_state.sticky_z_off = None;
        occ_state.sticky_nodes = std::sync::Arc::from(&[][..]);
        occ_state.baseline_meta = None;
        occ_state.revealed_z_off = None;
        occ_state.hidden_prop_ids.clear();
        return;
    }
    let mode = ui.mode;

    // current position: the car in iso drive mode, the mouse cursor in explore
    // mode (the same screen -> world mapping as the camera controls; skipped
    // while the cursor is over a UI element). The screenshot mode substitutes
    // a synthetic cursor (window center) for the real mouse position.
    let pos: Option<V> = if mode.is_driving() {
        Some(ui.car.pos)
    } else if mode == Mode::Explore && !cursor_state.suppress && state.data.is_some() {
        let Ok(window) = window_q.single() else {
            return;
        };
        let scale = window.resolution.scale_factor() as f64;
        let win = window.resolution.physical_size();
        shot.synthetic
            .0
            .or_else(|| window.cursor_position().map(|p| p.as_dvec2() * scale))
            .map(|cur| {
                let vp = win.as_dvec2();
                let view =
                    DVec2::new((cur.x - vp.x / 2.0) / cam.ppm, (vp.y / 2.0 - cur.y) / cam.ppm);
                let w = cam.center + DVec2::from_angle(cam.rot).rotate(view);
                V::new(w.x, w.y)
            })
    } else {
        None
    };

    let occ = &mut *occ_state;
    let baseline = pos.and_then(|p| {
        compute_baseline(
            &index,
            p,
            &mut occ.sticky_z_off,
            &mut occ.sticky_nodes,
            mode,
            ui.car.layer,
        )
    });
    // publish the baseline's display metadata for the explore-mode overlay
    // (drive_frame reads it next frame and describes the highlighted object)
    occ_state.baseline_meta = baseline.as_ref().map(|b| b.meta.clone());

    // tunnel reveal: negative-layer shapes render only while the occlusion
    // baseline is on the same negative layer (the followed tunnel highway —
    // its area decks, centerlines and markings all share that z_off).
    // Browse mode has no baseline, so tunnels stay hidden there; the LOD
    // system applies this to every shape entity's Visibility.
    let reveal = baseline.as_ref().and_then(|b| (b.z_off < 0.0).then_some(b.z_off));
    if occ_state.revealed_z_off != reveal {
        occ_state.revealed_z_off = reveal;
        dirty.set();
    }

    // explore-mode highlight: outline the current object with a zoom-adaptive
    // width; rebuild the mesh when the object or the width bucket changes.
    // Hidden while the overlays are toggled off (O key).
    let width = highlight_width(&cam);
    let width_bucket = (width / 0.05).round() as i32;
    let highlight_id = if mode == Mode::Explore && shot.overlays.0 {
        baseline.as_ref().and_then(|b| b.id.map(|id| (id, width_bucket)))
    } else {
        None
    };
    if highlight_id != occ_state.highlight_id {
        occ_state.highlight_id = highlight_id;
        if let Ok((mut mesh2d, mut vis)) = highlight_q.single_mut() {
            match (highlight_id, baseline.as_ref()) {
                (Some(_), Some(b)) => {
                    let mesh = build_outline_mesh(&b.ring, &b.holes, width);
                    let old = std::mem::replace(&mut mesh2d.0, meshes.add(mesh));
                    meshes.remove(old.id());
                    *vis = Visibility::Visible;
                    dirty.set();
                }
                _ => {
                    *vis = Visibility::Hidden;
                    dirty.set();
                }
            }
        }
    }

    // find the entities to dim: shapes on a higher OSM layer overlapping
    // the baseline object
    let mut new_dimmed: HashSet<Entity> = HashSet::new();
    let mut dimmed_occluders: Vec<(TileKey, usize)> = Vec::new();
    // (tile, shape index) ids of the dimmed shapes — the iso mode's 3D
    // props dim together with their source shape
    let mut dimmed_shape_ids: HashSet<(TileKey, usize)> = HashSet::new();
    // (tile, shape index) ids of fence and point-feature shapes whose 3D
    // prop must be hidden in iso mode (the flat map cannot depth-occlude
    // them — see OcclusionState::hidden_prop_ids)
    let mut hidden_prop_ids: HashSet<(TileKey, usize)> = HashSet::new();
    let baseline_nodes: &[i64] = baseline.as_ref().map_or(&[], |b| &b.src_nodes);
    if let Some(b) = &baseline {
        for (tile_key, oi) in occluders_overlapping(&index, &b.ring, b.z_off, &b.src_nodes) {
            let Some(td) = index.tiles.get(&tile_key) else { continue };
            let o = &td.occluders[oi];
            if let Some(&e) = shape_entities.map.get(&(tile_key, o.shape_idx)) {
                new_dimmed.insert(e);
                dimmed_shape_ids.insert((tile_key, o.shape_idx));
                dimmed_occluders.push((tile_key, oi));
                // a fence or point feature on a higher layer than the
                // baseline: its 3D prop would poke through the flat
                // baseline deck — hide it
                if matches!(o.layer, Layer::Fence | Layer::Point) {
                    hidden_prop_ids.insert((tile_key, o.shape_idx));
                }
            }
        }
        // fences and point features on a LOWER OSM layer covered by the
        // baseline: the flat baseline deck cannot depth-occlude their 3D
        // props — hide them
        for (tile_key, oi) in occluders_below(&index, &b.ring, b.z_off, &b.src_nodes) {
            let Some(td) = index.tiles.get(&tile_key) else { continue };
            let o = &td.occluders[oi];
            if matches!(o.layer, Layer::Fence | Layer::Point) {
                hidden_prop_ids.insert((tile_key, o.shape_idx));
            }
        }
    }

    // cascade: when a shape is dimmed (e.g. a bridge deck), everything drawn
    // on top of it (road surface, markings, buildings on the bridge) is
    // dimmed as well — even if it does not directly overlap the baseline
    // below the bridge. One level of cascade; the key always increases, so
    // this terminates. Shapes sharing source nodes with the baseline are
    // skipped: they are connected to the current object via the centerline,
    // not occluding it.
    for &(tk, oi) in &dimmed_occluders {
        let Some(td) = index.tiles.get(&tk) else { continue };
        let o = &td.occluders[oi];
        for (tk2, oi2) in occluders_above(&index, &o.ring, o.key) {
            let Some(td2) = index.tiles.get(&tk2) else { continue };
            let o2 = &td2.occluders[oi2];
            if shares_src_nodes(baseline_nodes, &o2.src_nodes) {
                continue;
            }
            if let Some(&e) = shape_entities.map.get(&(tk2, o2.shape_idx)) {
                new_dimmed.insert(e);
                dimmed_shape_ids.insert((tk2, o2.shape_idx));
                // a fence or point feature cascaded onto a dimmed occluder
                // (e.g. a lamp on a dimmed bridge deck) is hidden too
                if matches!(o2.layer, Layer::Fence | Layer::Point) {
                    hidden_prop_ids.insert((tk2, o2.shape_idx));
                }
            }
        }
    }

    // diff against the previous frame and swap materials only on change
    if new_dimmed != occ_state.dimmed {
        for &e in occ_state.dimmed.difference(&new_dimmed) {
            set_dimmed_entity(e, false, &mut solid_q, &mut pattern_q);
        }
        for &e in new_dimmed.difference(&occ_state.dimmed) {
            set_dimmed_entity(e, true, &mut solid_q, &mut pattern_q);
        }
        occ_state.dimmed = new_dimmed;
        dirty.set();
    }

    // publish the hidden-prop set for the iso mode's prop culling
    if hidden_prop_ids != occ_state.hidden_prop_ids {
        occ_state.hidden_prop_ids = hidden_prop_ids;
        dirty.set();
    }

    // iso mode: 3D props dim together with their source 2D shape (a tree on
    // a dimmed bridge deck, a building occluding the car, ...). Dimmed props
    // draw as blend ghosts above the map (prop::update_props lifts their z).
    if mode == Mode::Iso {
        for (mut pe, mut mat) in prop_q.iter_mut() {
            let want = pe.src.is_some_and(|src| dimmed_shape_ids.contains(&src));
            if pe.dimmed != want {
                pe.dimmed = want;
                mat.0 = if want {
                    prop_assets.mat_dim.clone()
                } else {
                    prop_assets.mat.clone()
                };
                dirty.set();
            }
        }
    }
}
