//! Convert processed-tile shapes into bevy meshes.
//!
//! Mesh positions are stored relative to a global app origin (f64 on CPU, so
//! tile seams stay exact), as f32. The UV attribute carries tile-local meters
//! for the pattern shader.

use crate::geom::{triangulate, V};
use crate::process::{Shape, ShapeKind};
use bevy::mesh::{Indices, Mesh};
use bevy::prelude::*;

pub struct MeshBuild {
    pub positions: Vec<[f32; 3]>,
    pub uvs: Vec<[f32; 2]>,
    pub indices: Vec<u32>,
}

impl MeshBuild {
    fn push_vert(&mut self, p: V, local: V) {
        self.positions.push([p.x as f32, p.y as f32, 0.0]);
        self.uvs.push([local.x as f32, local.y as f32]);
    }
    fn tri(&mut self, a: u32, b: u32, c: u32) {
        self.indices.extend_from_slice(&[a, b, c]);
    }
    fn quad(&mut self, a: u32, b: u32, c: u32, d: u32) {
        self.tri(a, b, c);
        self.tri(a, c, d);
    }
}

/// Build a mesh from one shape. `to_rel` maps tile-local to app-origin-
/// relative meters (f64).
pub fn build_mesh(shape: &Shape, to_rel: impl Fn(V) -> V) -> MeshBuild {
    let mut m = MeshBuild {
        positions: Vec::new(),
        uvs: Vec::new(),
        indices: Vec::new(),
    };
    match &shape.kind {
        ShapeKind::Poly {
            outer, holes, ..
        } => {
            let (verts, tris) = triangulate(outer, holes);
            for v in &verts {
                m.push_vert(to_rel(*v), *v);
            }
            for t in &tris {
                m.tri(t[0], t[1], t[2]);
            }
        }
        ShapeKind::Quads { quads, .. } => {
            for q in quads {
                let base = m.positions.len() as u32;
                for p in q {
                    m.push_vert(to_rel(*p), *p);
                }
                m.quad(base, base + 1, base + 2, base + 3);
            }
        }
        ShapeKind::Point { p, size, .. } => {
            let n = 14;
            let base = m.positions.len() as u32;
            // UV carries the unit-disk coordinate (0 at the center, 1 on the
            // rim) instead of tile-local meters: the tree canopy pattern
            // shades a radial gradient from it (pattern.wgsl). Solid point
            // styles don't read UVs, so this is free for lamps/bollards.
            for i in 0..n {
                let a = (i as f64) / (n as f64) * std::f64::consts::TAU;
                let c = V::new(p.x + a.cos() * size, p.y + a.sin() * size);
                m.push_vert(to_rel(c), V::new((c.x - p.x) / size, (c.y - p.y) / size));
            }
            let center = m.positions.len() as u32;
            m.push_vert(to_rel(*p), V::new(0.0, 0.0));
            for i in 0..n {
                let j = (i + 1) % n;
                m.tri(center, base + i as u32, base + j as u32);
            }
        }
    }
    m
}

impl From<MeshBuild> for Mesh {
    fn from(m: MeshBuild) -> Mesh {
        Mesh::new(
            bevy::mesh::PrimitiveTopology::TriangleList,
            bevy::asset::RenderAssetUsages::default(),
        )
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, m.positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, m.uvs)
        .with_inserted_indices(Indices::U32(m.indices))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layers::{Layer, Style};
    use crate::process::Shape;

    #[test]
    fn point_uv_is_unit_disk_for_canopy_gradient() {
        let s = Shape::point(Layer::Point, 0.0, Style::solid(0.42, 0.54, 0.36), V::new(10.0, 20.0), 2.0, crate::process::PointKind::Tree);
        let m = build_mesh(&s, |p: V| p);
        // 14 rim vertices + 1 center vertex
        assert_eq!(m.positions.len(), 15);
        assert_eq!(m.uvs[14], [0.0, 0.0], "center vertex uv = disk center");
        for uv in &m.uvs[..14] {
            let r = ((uv[0] as f64) * (uv[0] as f64) + (uv[1] as f64) * (uv[1] as f64)).sqrt();
            assert!((r - 1.0).abs() < 1e-6, "rim vertex uv must be on the unit circle: {uv:?}");
        }
        // positions stay world-relative, not unit-disk
        let c = m.positions[14];
        assert!((c[0] - 10.0).abs() < 1e-6 && (c[1] - 20.0).abs() < 1e-6);
    }
}


