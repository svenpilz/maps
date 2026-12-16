//! Rasterization of processed tiles into an RGBA buffer.

use super::view::RasterView;
use crate::geom::{triangulate, V};
use crate::layers::Style;
use crate::process::{sorted_shapes, ProcessedTile, ShapeKind};

fn style_rgb(style: Style) -> ([u8; 3], u8) {
    // the software rasterizer cannot draw shader patterns: use the pattern's
    // static average color (same as the GPU app's solid low-zoom rendering)
    let c = style.pattern_avg();
    let rgb = [
        (c[0].clamp(0.0, 1.0) * 255.0).round() as u8,
        (c[1].clamp(0.0, 1.0) * 255.0).round() as u8,
        (c[2].clamp(0.0, 1.0) * 255.0).round() as u8,
    ];
    let a = (style.alpha * style.color[3] * 255.0).round() as u8;
    (rgb, a)
}

#[allow(clippy::too_many_arguments)]
fn fill_tri(
    buf: &mut [[u8; 4]],
    w: usize,
    h: usize,
    a: (f64, f64),
    b: (f64, f64),
    c: (f64, f64),
    col: [u8; 3],
    alpha: u8,
) {
    if w == 0 || h == 0 {
        return;
    }
    let minx = a.0.min(b.0).min(c.0).floor().max(0.0) as i64;
    let maxx = a.0.max(b.0).max(c.0).ceil().min(w as f64 - 1.0).max(0.0) as i64;
    let miny = a.1.min(b.1).min(c.1).floor().max(0.0) as i64;
    let maxy = a.1.max(b.1).max(c.1).ceil().min(h as f64 - 1.0).max(0.0) as i64;
    if minx > maxx || miny > maxy {
        return;
    }
    let d = (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0);
    if d.abs() < 1e-9 {
        return;
    }
    let a_ = alpha as f32 / 255.0;
    let inv = 1.0 - a_;
    for y in miny..=maxy {
        for x in minx..=maxx {
            let px = x as f64 + 0.5;
            let py = y as f64 + 0.5;
            let w0 = ((b.0 - px) * (c.1 - py) - (c.0 - px) * (b.1 - py)) / d;
            let w1 = ((c.0 - px) * (a.1 - py) - (a.0 - px) * (c.1 - py)) / d;
            let w2 = 1.0 - w0 - w1;
            if w0 >= -1e-6 && w1 >= -1e-6 && w2 >= -1e-6 {
                let i = (y as usize) * w + x as usize;
                let dst = buf[i];
                buf[i] = [
                    (col[0] as f32 * a_ + dst[0] as f32 * inv) as u8,
                    (col[1] as f32 * a_ + dst[1] as f32 * inv) as u8,
                    (col[2] as f32 * a_ + dst[2] as f32 * inv) as u8,
                    255,
                ];
            }
        }
    }
}

pub fn render_tiles(tiles: &[ProcessedTile], view: &RasterView, zoom: f64, bg: [u8; 4]) -> Vec<u8> {
    let mut buf = vec![bg; view.w * view.h];

    // Draw globally sorted by draw order so lane markings are always painted
    // after road surfaces, even across tile boundaries.
    for (shape, ox, oy) in sorted_shapes(tiles) {
        let to_view = |p: V| V::new(p.x + ox, p.y + oy);
        if !shape.visible_at_zoom(zoom) {
            continue;
        }
        let (col, alpha) = style_rgb(shape.style);
        match &shape.kind {
            ShapeKind::Poly { outer, holes } => {
                let (verts, tris) = triangulate(outer, holes);
                for t in &tris {
                    let a = view.to_px(to_view(verts[t[0] as usize]));
                    let b = view.to_px(to_view(verts[t[1] as usize]));
                    let c = view.to_px(to_view(verts[t[2] as usize]));
                    fill_tri(&mut buf, view.w, view.h, a, b, c, col, alpha);
                }
            }
            ShapeKind::Quads { quads } => {
                for q in quads {
                    let p: Vec<(f64, f64)> = q.iter().map(|v| view.to_px(to_view(*v))).collect();
                    fill_tri(&mut buf, view.w, view.h, p[0], p[1], p[2], col, alpha);
                    fill_tri(&mut buf, view.w, view.h, p[0], p[2], p[3], col, alpha);
                }
            }
            ShapeKind::Point { p, size, .. } => {
                let c = view.to_px(to_view(*p));
                let r = size / view.width * view.w as f64;
                let steps = 16;
                for i in 0..steps {
                    let a0 = i as f64 / steps as f64 * std::f64::consts::TAU;
                    let a1 = (i + 1) as f64 / steps as f64 * std::f64::consts::TAU;
                    fill_tri(
                        &mut buf,
                        view.w,
                        view.h,
                        c,
                        (c.0 + a0.cos() * r, c.1 + a0.sin() * r),
                        (c.0 + a1.cos() * r, c.1 + a1.sin() * r),
                        col,
                        alpha,
                    );
                }
            }
        }
    }

    // flatten to Vec<u8>
    buf.into_flattened()
}
