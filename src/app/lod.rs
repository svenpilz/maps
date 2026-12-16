//! LOD: toggle layer visibility and pattern/solid rendering by zoom level,
//! and update the window title.

use super::camera::{camera_zoom, Cam, Dirty};
use super::material::{PatternKind, PatternMaterial};
use super::state::{LayerEntity, MapState};
use crate::layers::{pattern_detail, patterns_enabled};
use bevy::prelude::*;

pub(crate) fn update_lod(
    mut state: ResMut<MapState>,
    cam: Res<Cam>,
    enc: Res<super::iso::IsoEncoding>,
    occ: Res<super::occlude::OcclusionState>,
    mut q: Query<(&LayerEntity, &mut Visibility)>,
    mut pattern_mats: ResMut<Assets<PatternMaterial>>,
    mut window_q: Query<&mut Window>,
    mut dirty: ResMut<Dirty>,
) {
    let zoom = camera_zoom(cam.ppm);
    state.zoom = zoom;
    let on = patterns_enabled(zoom);
    // per-pattern detail factor: sett and paving stone fade their
    // high-frequency features over a wider ramp (18 -> 22) than the other
    // patterns (18 -> 20), so their joints/gaps alias less when the viewport
    // changes. The sett ramp strictly contains every other pattern's ramp,
    // so sampling it catches detail changes of ALL patterns (asphalt's
    // factor saturates at zoom 20 and would miss 20..22).
    let detail = pattern_detail(zoom, crate::layers::Pattern::Sett);
    if on != state.patterns_on || state.pattern_detail != detail {
        dirty.set();
        state.patterns_on = on;
        state.pattern_detail = detail;
        let kinds: Vec<(AssetId<PatternMaterial>, PatternKind)> =
            state.pattern_kinds.iter().map(|(a, k)| (*a, *k)).collect();
        for (id, kind) in kinds {
            if let Some(m) = pattern_mats.get_mut(id) {
                // patterns off: 255 + kind — the shader renders the pattern's
                // static average color as a solid (no subpixel flicker)
                m.data.w = if on {
                    kind as u32 as f32
                } else {
                    255.0 + kind as u32 as f32
                };
                // zoom LOD: fade high-frequency pattern features below the
                // pattern's ramp end (20, or 22 for sett/paving stone)
                m.lod.x = pattern_detail(zoom, kind.into());
            }
        }
    }
    let mut changed = false;
    let revealed_z = occ.revealed_z_off;
    for (le, mut vis) in q.iter_mut() {
        // iso mode: shapes replaced by 3D props (buildings, trees, lamps,
        // bollards) stay hidden — their 3D counterparts render instead
        let replaced = enc.active && le.hide_in_iso;
        // tunnels (negative OSM layer) render only while the occlusion
        // baseline follows them on the same negative layer — they are
        // covered and must not be viewable from the top (browse mode has no
        // baseline, so tunnels stay hidden there; see super::occlude)
        let tunnel_hidden =
            le.z_off < 0.0 && !revealed_z.is_some_and(|z| (z - le.z_off).abs() < 1e-3);
        let v = if !replaced
            && !tunnel_hidden
            && le.layer.visible_at_zoom(zoom)
            && zoom >= le.min_zoom
            && zoom < le.max_zoom
        {
            Visibility::Visible
        } else {
            Visibility::Hidden
        };
        if *vis != v {
            *vis = v;
            changed = true;
        }
    }
    if changed {
        dirty.set();
    }
    if let Ok(mut w) = window_q.single_mut() {
        // only assign on change: a changed Window is flushed to winit
        let title = format!(
            "maps — zoom {:.1} — {} tiles — {}",
            zoom,
            state.loaded.len(),
            state.status
        );
        if w.title != title {
            w.title = title;
        }
    }
}
