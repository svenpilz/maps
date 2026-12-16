//! Raw text dump of processed tiles — the data behind mapstool's `--dump`.
//!
//! For reasoning about renderer output against the OSM source: every shape
//! with its full geometry (world ground meters), draw order, source node IDs
//! and display metadata ([`ShapeMeta`]), plus the per-tile bookkeeping
//! (stats, the area link/claim debug hooks, road surfaces, bridge groups,
//! building parts, fences). Coordinates are WORLD ground meters (tile-local
//! plus the tile origin), so values can be compared across tiles and against
//! other tools.

use crate::geom::V;
use crate::layers::Layer;
use crate::process::{ProcessedTile, Shape, ShapeKind};
use std::collections::HashSet;
use std::fmt::Write as _;

/// What [`write_dump`] emits.
pub struct DumpOptions {
    /// When set, only shapes on these layers get their full geometry dumped;
    /// shapes on other layers are listed as one compact line (metadata, no
    /// geometry). `None` dumps everything.
    pub layers: Option<HashSet<Layer>>,
}

impl DumpOptions {
    pub fn all() -> DumpOptions {
        DumpOptions { layers: None }
    }
}

fn pt(p: V) -> String {
    format!("({:.2},{:.2})", p.x, p.y)
}

fn pts_line(ps: &[V]) -> String {
    ps.iter().map(|&p| pt(p)).collect::<Vec<_>>().join(" ")
}

fn write_pt_list(out: &mut String, indent: &str, label: &str, ps: &[V]) {
    let _ = writeln!(out, "{indent}{label}: {}", pts_line(ps));
}

/// Write the raw dump of all tiles to `out`.
pub fn write_dump(tiles: &[ProcessedTile], out: &mut String, opts: &DumpOptions) {
    let _ = writeln!(out, "# mapstool raw dump — world ground meters, {} tile(s)", tiles.len());
    if cfg!(feature = "debug-hooks") {
        let _ = writeln!(out, "# debug-hooks: ON (area claims/links populated)");
    } else {
        let _ = writeln!(
            out,
            "# debug-hooks: OFF (area claims/links empty — rebuild with --features debug-hooks)"
        );
    }
    for t in tiles {
        write_tile(t, out, opts);
    }
}

fn write_tile(t: &ProcessedTile, out: &mut String, opts: &DumpOptions) {
    let (ox, oy) = t.key.origin();
    let w = |p: V| V::new(p.x + ox, p.y + oy);
    let _ = writeln!(
        out,
        "=== tile key=({}, {}) origin=({:.2},{:.2}) ===",
        t.key.x, t.key.y, ox, oy
    );
    let _ = writeln!(out, "stats: {:?}", t.stats);

    // Area link/claim debug hooks (populated only with the debug-hooks feature).
    if !t.debug_area_claims.is_empty() {
        let _ = writeln!(out, "area_claims (area_osm_id -> best road_osm_id):");
        for (a, r) in &t.debug_area_claims {
            let _ = writeln!(out, "  {a} -> {r}");
        }
    }
    if !t.debug_area_links.is_empty() {
        let _ = writeln!(out, "area_links (area_osm_id -> linked road_osm_id):");
        for (a, r) in &t.debug_area_links {
            let _ = writeln!(out, "  {a} -> {r}");
        }
    }

    // Road surfaces (the drivable polygons markings are clipped to).
    let _ = writeln!(out, "road_surfaces: {}", t.road_surfaces.len());
    for (i, s) in t.road_surfaces.iter().enumerate() {
        let _ = writeln!(
            out,
            "surface[{i}]: osm_id={} type={:?} labels={:?} layer={} class={:?} junction={} passage={} maxspeed={:?} area_idx={:?} surface_class={:?} src_nodes={:?}",
            s.osm_id, s.type_tag, s.labels, s.layer, s.class, s.junction, s.passage,
            s.maxspeed, s.area_idx, s.surface_class, s.src_nodes,
        );
        write_pt_list(out, "  ", "ring", &s.ring.iter().map(|&p| w(p)).collect::<Vec<_>>());
        for (hi, h) in s.holes.iter().enumerate() {
            write_pt_list(out, "  ", &format!("hole[{hi}]"), &h.iter().map(|&p| w(p)).collect::<Vec<_>>());
        }
        if !s.centerline.is_empty() {
            write_pt_list(out, "  ", "centerline", &s.centerline.iter().map(|&p| w(p)).collect::<Vec<_>>());
        }
    }

    // Bridge groups.
    let _ = writeln!(out, "bridge_groups: {}", t.bridge_groups.len());
    for (i, (id, b)) in t.bridge_groups.iter().enumerate() {
        let _ = writeln!(
            out,
            "bridge[{i}]: id={id} layer={} src_nodes={:?}",
            b.layer, b.src_nodes
        );
        write_pt_list(out, "  ", "ring", &b.ring.iter().map(|&p| w(p)).collect::<Vec<_>>());
        for (hi, h) in b.holes.iter().enumerate() {
            write_pt_list(out, "  ", &format!("hole[{hi}]"), &h.iter().map(|&p| w(p)).collect::<Vec<_>>());
        }
    }

    // Building parts (iso-mode extrusion records).
    let _ = writeln!(out, "building_parts: {}", t.building_parts.len());
    for (i, p) in t.building_parts.iter().enumerate() {
        let _ = writeln!(
            out,
            "part[{i}]: z_off={} min_h={} max_h={} color={:?} outline_shape={:?} src_nodes={:?}",
            p.z_off, p.min_h, p.max_h, p.color, p.outline_shape, p.src_nodes
        );
        write_pt_list(out, "  ", "outer", &p.outer.iter().map(|&p| w(p)).collect::<Vec<_>>());
        for (hi, h) in p.holes.iter().enumerate() {
            write_pt_list(out, "  ", &format!("hole[{hi}]"), &h.iter().map(|&p| w(p)).collect::<Vec<_>>());
        }
    }

    // Fences (iso-mode extrusion records).
    let _ = writeln!(out, "fences: {}", t.fences.len());
    for (i, f) in t.fences.iter().enumerate() {
        let _ = writeln!(
            out,
            "fence[{i}]: z_off={} kind={:?} height={} src_shape={} src_nodes={:?}",
            f.z_off, f.kind, f.height, f.src_shape, f.src_nodes
        );
        write_pt_list(out, "  ", "pts", &f.pts.iter().map(|&p| w(p)).collect::<Vec<_>>());
    }

    // Shapes, in tile insertion order (the tile is already sorted by
    // sort_key upstream, so this is draw order within the tile).
    let _ = writeln!(out, "shapes: {}", t.shapes.len());
    for (i, s) in t.shapes.iter().enumerate() {
        write_shape(i, s, w, out, opts);
    }
}

fn write_shape(
    i: usize,
    s: &Shape,
    w: impl Fn(V) -> V,
    out: &mut String,
    opts: &DumpOptions,
) {
    let (sk0, sk1) = s.sort_key();
    let full = opts.layers.as_ref().is_none_or(|ls| ls.contains(&s.layer));
    if !full {
        // compact line: identity + display metadata, no geometry
        let _ = writeln!(
            out,
            "shape[{i}]: layer={:?} z_off={} sort=({sk0},{sk1}) osm_id={} type={:?} labels={:?} (geometry omitted by --dump-layers)",
            s.layer, s.z_off, s.meta.osm_id, s.meta.type_tag, s.meta.labels
        );
        return;
    }
    let _ = writeln!(
        out,
        "shape[{i}]: layer={:?} z_off={} sort=({sk0},{sk1}) zoom={}..{} src_nodes={:?} bridge_group={:?}",
        s.layer, s.z_off, s.min_zoom, s.max_zoom, s.src_nodes, s.bridge_group
    );
    let m = &s.meta;
    let _ = writeln!(
        out,
        "  meta: osm_id={} type={:?} labels={:?} maxspeed={:?} junction={} layer={:?} level={:?} group_id={:?}",
        m.osm_id, m.type_tag, m.labels, m.maxspeed, m.junction, m.layer, m.level, m.group_id
    );
    let _ = writeln!(
        out,
        "  style: color={:?} pattern={:?} alpha={}",
        s.style.color, s.style.pattern, s.style.alpha
    );
    let _ = writeln!(
        out,
        "  ground_surface={:?} building_height={} building_min_height={} building_has_parts={} lamp_mount={} lamp_height={} lamp_color={:?} lamp_direction={}",
        s.ground_surface, s.building_height, s.building_min_height, s.building_has_parts,
        s.lamp_mount, s.lamp_height, s.lamp_color, s.lamp_direction
    );
    match &s.kind {
        ShapeKind::Poly { outer, holes } => {
            let _ = writeln!(out, "  poly: outer_pts={} holes={}", outer.len(), holes.len());
            write_pt_list(out, "    ", "outer", &outer.iter().map(|&p| w(p)).collect::<Vec<_>>());
            for (hi, h) in holes.iter().enumerate() {
                write_pt_list(out, "    ", &format!("hole[{hi}]"), &h.iter().map(|&p| w(p)).collect::<Vec<_>>());
            }
        }
        ShapeKind::Quads { quads } => {
            let _ = writeln!(out, "  quads: {}", quads.len());
            for q in quads {
                let _ = writeln!(
                    out,
                    "    {} {} {} {}",
                    pt(w(q[0])),
                    pt(w(q[1])),
                    pt(w(q[2])),
                    pt(w(q[3]))
                );
            }
        }
        ShapeKind::Point { p, size, kind } => {
            let _ = writeln!(out, "  point: {} size={} kind={:?}", pt(w(*p)), size, kind);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layers::Style;
    use crate::process::{ShapeMeta, TileStats};
    use crate::tile::TileKey;

    fn tile() -> ProcessedTile {
        let mut t = ProcessedTile {
            key: TileKey { x: 3, y: 5 },
            shapes: Vec::new(),
            stats: TileStats::default(),
            road_surfaces: Vec::new(),
            bridge_groups: Vec::new(),
            building_parts: Vec::new(),
            fences: Vec::new(),
            debug_area_claims: vec![(1116377486, 4525730)],
            debug_area_links: vec![(1116377486, 4525730), (1116377486, 67704027)],
        };
        let (ox, oy) = t.key.origin();
        let mut quad = Shape::quads(
            Layer::LaneDivider,
            0.0,
            Style::solid(1.0, 1.0, 1.0),
            vec![[
                V::new(1.0 - ox, 2.0 - oy),
                V::new(3.0 - ox, 2.0 - oy),
                V::new(3.0 - ox, 2.5 - oy),
                V::new(1.0 - ox, 2.5 - oy),
            ]],
        );
        quad.meta = ShapeMeta {
            osm_id: 1116377486,
            type_tag: "area:highway=tertiary".to_string(),
            ..ShapeMeta::default()
        };
        t.shapes.push(quad);
        t.shapes.push(Shape::point(
            Layer::Point,
            0.0,
            Style::solid(0.0, 0.0, 0.0),
            V::new(10.0 - ox, 10.0 - oy),
            1.0,
            crate::process::PointKind::Tree,
        ));
        t
    }

    #[test]
    fn dump_contains_geometry_meta_and_hooks() {
        let t = tile();
        let mut out = String::new();
        write_dump(std::slice::from_ref(&t), &mut out, &DumpOptions::all());
        // world coordinates (tile-local + origin), not tile-local
        assert!(out.contains("(1.00,2.00) (3.00,2.00) (3.00,2.50) (1.00,2.50)"), "{out}");
        assert!(out.contains("osm_id=1116377486"), "{out}");
        assert!(out.contains("type=\"area:highway=tertiary\""), "{out}");
        assert!(out.contains("1116377486 -> 4525730"), "{out}");
        assert!(out.contains("1116377486 -> 67704027"), "{out}");
        assert!(out.contains("kind=Tree"), "{out}");
    }

    #[test]
    fn dump_layers_filter_omits_other_geometry() {
        let t = tile();
        let mut layers = HashSet::new();
        layers.insert(Layer::LaneDivider);
        let mut out = String::new();
        write_dump(
            std::slice::from_ref(&t),
            &mut out,
            &DumpOptions { layers: Some(layers) },
        );
        // the divider keeps its geometry ...
        assert!(out.contains("(1.00,2.00)"), "{out}");
        // ... the point shape is reduced to a compact line
        assert!(out.contains("layer=Point") && out.contains("geometry omitted by --dump-layers"), "{out}");
        assert!(!out.contains("kind=Tree"), "{out}");
    }
}
