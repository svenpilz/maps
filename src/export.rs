//! SVG export of processed tiles — used for headless verification/tests.

use crate::geom::{triangulate, V};
use crate::process::{sorted_shapes, ProcessedTile, ShapeKind};
use crate::tile::TileKey;
use std::fmt::Write as _;

fn hex(c: [f32; 4]) -> String {
    let r = (c[0].clamp(0.0, 1.0) * 255.0).round() as u8;
    let g = (c[1].clamp(0.0, 1.0) * 255.0).round() as u8;
    let b = (c[2].clamp(0.0, 1.0) * 255.0).round() as u8;
    format!("#{r:02x}{g:02x}{b:02x}")
}

#[derive(Clone, Copy)]
pub struct SvgView {
    pub min_x: f64,
    pub min_y: f64,
    pub width: f64,
    pub height: f64,
    pub scale: f64, // svg units per meter
    pub zoom: f64,
}

impl SvgView {
    fn tx(&self, p: V) -> (f64, f64) {
        (
            (p.x - self.min_x) * self.scale,
            (self.min_y + self.height - p.y) * self.scale, // flip y for SVG
        )
    }
}

/// Write processed tiles as an SVG document.
pub fn write_svg(
    tiles: &[ProcessedTile],
    view: SvgView,
    out: &mut String,
) {
    let w = view.width * view.scale;
    let h = view.height * view.scale;
    let _ = writeln!(
        out,
        r#"<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" width="{w:.0}" height="{h:.0}" viewBox="0 0 {w:.2} {h:.2}">"#
    );
    let _ = writeln!(out, r##"<rect width="100%" height="100%" fill="#e8e6e1"/>"##);

    // Draw globally sorted by draw order (same as the rasterizer), so e.g.
    // point features (trees) are always painted after street features
    // (kerbs, markings) even across tile boundaries.
    for (shape, ox, oy) in sorted_shapes(tiles) {
        // tile-local -> world; view.tx() subtracts the view origin
        let to_view = |p: V| view.tx(V::new(p.x + ox, p.y + oy));
        if !shape.visible_at_zoom(view.zoom) {
            continue;
        }
        let style = shape.style;
        // patterns are shader-only in the GPU app; SVG uses the pattern's
        // static average color as a solid stand-in
        let fill = hex(style.pattern_avg());
        let alpha = style.alpha * style.color[3];
        match &shape.kind {
            ShapeKind::Poly { outer, holes } => {
                let (verts, tris) = triangulate(outer, holes);
                let _ = write!(out, r#"<path d=""#);
                for t in &tris {
                    let a = to_view(verts[t[0] as usize]);
                    let b = to_view(verts[t[1] as usize]);
                    let c = to_view(verts[t[2] as usize]);
                    let _ = write!(out, "M{:.2},{:.2}L{:.2},{:.2}L{:.2},{:.2}Z", a.0, a.1, b.0, b.1, c.0, c.1);
                }
                let _ = writeln!(
                    out,
                    r#"" fill="{fill}" fill-opacity="{alpha:.3}" stroke="none"/>"#
                );
            }
            ShapeKind::Quads { quads } => {
                for q in quads {
                    let a = to_view(q[0]);
                    let b = to_view(q[1]);
                    let c = to_view(q[2]);
                    let d = to_view(q[3]);
                    let _ = writeln!(
                        out,
                        r#"<polygon points="{:.2},{:.2} {:.2},{:.2} {:.2},{:.2} {:.2},{:.2}" fill="{fill}" fill-opacity="{alpha:.3}" stroke="none"/>"#,
                        a.0, a.1, b.0, b.1, c.0, c.1, d.0, d.1
                    );
                }
            }
            ShapeKind::Point { p, size, .. } => {
                let c = to_view(*p);
                let r = size * view.scale;
                let _ = writeln!(
                    out,
                    r#"<circle cx="{:.2}" cy="{:.2}" r="{r:.2}" fill="{fill}" fill-opacity="{alpha:.3}"/>"#,
                    c.0, c.1
                );
            }
        }
    }
    let _ = writeln!(out, "</svg>");
}

/// Compute the view covering a set of tiles.
pub fn view_for_tiles(tiles: &[TileKey], scale: f64, zoom: f64) -> SvgView {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for k in tiles {
        let (x, y, x2, y2) = k.rect();
        min_x = min_x.min(x);
        min_y = min_y.min(y);
        max_x = max_x.max(x2);
        max_y = max_y.max(y2);
    }
    if !min_x.is_finite() {
        min_x = 0.0;
        min_y = 0.0;
        max_x = 1000.0;
        max_y = 1000.0;
    }
    SvgView {
        min_x,
        min_y,
        width: max_x - min_x,
        height: max_y - min_y,
        scale,
        zoom,
    }
}
