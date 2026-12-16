//! 3D props for the isometric drive mode: a vertex-colored, lambert-shaded
//! material and procedurally built low-poly meshes (RC car, trees, lamps,
//! bollards). Props render through the same Mesh2d pipeline as the map
//! (see [`super::iso`]): they are opaque with real z heights, so the depth
//! buffer resolves their occlusion per pixel against the map and each other.

use super::camera::{camera_zoom, Cam, Dirty};
use super::drive::{Mode, ModeUi};
use super::iso::{IsoEncoding, iso_update};
use super::occlude::OcclusionState;
use super::state::MapState;
use crate::geom::V;
use crate::layers::Layer;
use crate::process::{PointKind, ProcessedTile};
use crate::tile::TileKey;
use bevy::asset::{embedded_asset, embedded_path, AssetPath};
use bevy::camera::visibility::RenderLayers;
use bevy::prelude::*;
use bevy::render::render_resource::AsBindGroup;
use bevy::shader::ShaderRef;
use bevy::sprite_render::{AlphaMode2d, Material2d, Material2dPlugin};
use std::collections::HashMap;

/// Prop material: vertex color × uniform tint, lambert-shaded with a fixed
/// world-space light (prop.wgsl). Opaque unless the tint alpha < 1 (the
/// dimmed variant used by the occlusion transparency, see
/// [`super::occlude`]).
#[derive(Asset, TypePath, AsBindGroup, Clone, Debug)]
pub struct PropMaterial {
    /// rgb: multiplier on the vertex color; a: alpha.
    #[uniform(0)]
    pub tint: Vec4,
}

impl Material2d for PropMaterial {
    fn fragment_shader() -> ShaderRef {
        ShaderRef::Path(AssetPath::from_path_buf(embedded_path!("prop.wgsl")).with_source("embedded"))
    }
    fn alpha_mode(&self) -> AlphaMode2d {
        if self.tint.w < 1.0 {
            AlphaMode2d::Blend
        } else {
            AlphaMode2d::Opaque
        }
    }
}

pub struct PropMaterialPlugin;

impl Plugin for PropMaterialPlugin {
    fn build(&self, app: &mut App) {
        embedded_asset!(app, "prop.wgsl");
        app.add_plugins(Material2dPlugin::<PropMaterial>::default());
    }
}

/// Low-poly mesh builder with per-vertex normals and colors.
pub struct PropMeshBuilder {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub colors: Vec<[f32; 4]>,
    pub indices: Vec<u32>,
}

impl PropMeshBuilder {
    pub fn new() -> Self {
        PropMeshBuilder {
            positions: Vec::new(),
            normals: Vec::new(),
            colors: Vec::new(),
            indices: Vec::new(),
        }
    }

    fn vert(&mut self, p: [f32; 3], n: [f32; 3], c: [f32; 4]) -> u32 {
        let i = self.positions.len() as u32;
        self.positions.push(p);
        self.normals.push(n);
        self.colors.push(c);
        i
    }

    fn quad(&mut self, a: u32, b: u32, c: u32, d: u32) {
        self.indices.extend_from_slice(&[a, b, c, a, c, d]);
    }

    /// Axis-aligned box: center + half extents, one color, flat face normals.
    pub fn push_box(&mut self, center: [f32; 3], half: [f32; 3], color: [f32; 4]) {
        let (cx, cy, cz) = (center[0], center[1], center[2]);
        let (hx, hy, hz) = (half[0], half[1], half[2]);
        // 6 faces: (normal, 4 corners ccw seen from outside)
        let faces: [([f32; 3], [[f32; 3]; 4]); 6] = [
            ([1.0, 0.0, 0.0], [
                [cx + hx, cy - hy, cz - hz],
                [cx + hx, cy + hy, cz - hz],
                [cx + hx, cy + hy, cz + hz],
                [cx + hx, cy - hy, cz + hz],
            ]),
            ([-1.0, 0.0, 0.0], [
                [cx - hx, cy - hy, cz - hz],
                [cx - hx, cy - hy, cz + hz],
                [cx - hx, cy + hy, cz + hz],
                [cx - hx, cy + hy, cz - hz],
            ]),
            ([0.0, 1.0, 0.0], [
                [cx - hx, cy + hy, cz - hz],
                [cx - hx, cy + hy, cz + hz],
                [cx + hx, cy + hy, cz + hz],
                [cx + hx, cy + hy, cz - hz],
            ]),
            ([0.0, -1.0, 0.0], [
                [cx - hx, cy - hy, cz - hz],
                [cx + hx, cy - hy, cz - hz],
                [cx + hx, cy - hy, cz + hz],
                [cx - hx, cy - hy, cz + hz],
            ]),
            ([0.0, 0.0, 1.0], [
                [cx - hx, cy - hy, cz + hz],
                [cx + hx, cy - hy, cz + hz],
                [cx + hx, cy + hy, cz + hz],
                [cx - hx, cy + hy, cz + hz],
            ]),
            ([0.0, 0.0, -1.0], [
                [cx - hx, cy - hy, cz - hz],
                [cx - hx, cy + hy, cz - hz],
                [cx + hx, cy + hy, cz - hz],
                [cx + hx, cy - hy, cz - hz],
            ]),
        ];
        for (n, corners) in faces {
            let base = self.positions.len() as u32;
            for p in corners {
                self.vert(p, n, color);
            }
            self.quad(base, base + 1, base + 2, base + 3);
        }
    }

    /// Capped cylinder along the Z axis (trunks, lamp posts, antennas).
    /// `base` is the center of the bottom cap.
    pub fn push_cylinder_z(
        &mut self,
        base: [f32; 3],
        radius: f32,
        height: f32,
        segs: usize,
        color: [f32; 4],
    ) {
        self.push_cylinder(base, radius, height, segs, color, [0.0, 0.0, 1.0]);
    }

    /// Capped cylinder along the X axis (wheels). `base` is the center of
    /// the -X cap.
    pub fn push_cylinder_x(
        &mut self,
        base: [f32; 3],
        radius: f32,
        length: f32,
        segs: usize,
        color: [f32; 4],
    ) {
        self.push_cylinder(base, radius, length, segs, color, [1.0, 0.0, 0.0]);
    }

    /// UV sphere (tree canopies): `segs` longitude steps, `rings` latitude
    /// steps.
    pub fn push_sphere(
        &mut self,
        center: [f32; 3],
        radius: f32,
        segs: usize,
        rings: usize,
        color: [f32; 4],
    ) {
        let c = Vec3::from(center);
        let segs = segs.max(3);
        let rings = rings.max(2);
        let mut grid: Vec<Vec<u32>> = Vec::new();
        for r in 0..=rings {
            let phi = r as f32 / rings as f32 * std::f32::consts::PI; // 0..pi from top
            let (sp, cp) = (phi.sin(), phi.cos());
            let mut row = Vec::new();
            for s in 0..=segs {
                let theta = s as f32 / segs as f32 * std::f32::consts::TAU;
                let n = Vec3::new(sp * theta.cos(), sp * theta.sin(), cp);
                let p = c + n * radius;
                row.push(self.vert([p.x, p.y, p.z], [n.x, n.y, n.z], color));
            }
            grid.push(row);
        }
        for r in 0..rings {
            for s in 0..segs {
                let (a, b) = (grid[r][s], grid[r][s + 1]);
                let (d, e) = (grid[r + 1][s], grid[r + 1][s + 1]);
                // wind ccw seen from outside
                self.indices.extend_from_slice(&[a, d, e, a, e, b]);
            }
        }
    }

    /// Capped cylinder along `axis` (unit vector); `base` = center of the
    /// cap at the base end, extending `height` along the axis.
    fn push_cylinder(
        &mut self,
        base: [f32; 3],
        radius: f32,
        height: f32,
        segs: usize,
        color: [f32; 4],
        axis: [f32; 3],
    ) {
        // orthonormal frame (u, v, axis)
        let a = Vec3::from(axis);
        let helper = if a.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
        let u = a.cross(helper).normalize();
        let v = a.cross(u).normalize();
        let b = Vec3::from(base);
        let segs = segs.max(3);
        // side
        let side_base = self.positions.len() as u32;
        for i in 0..=segs {
            let ang = i as f32 / segs as f32 * std::f32::consts::TAU;
            let dir = u * ang.cos() + v * ang.sin();
            let n = [dir.x, dir.y, dir.z];
            let p0 = b + dir * radius;
            let p1 = p0 + a * height;
            self.vert([p0.x, p0.y, p0.z], n, color);
            self.vert([p1.x, p1.y, p1.z], n, color);
        }
        for i in 0..segs {
            let (a0, a1) = (side_base + 2 * i as u32, side_base + 2 * i as u32 + 2);
            // wind ccw seen from outside
            self.indices
                .extend_from_slice(&[a0, a0 + 1, a1 + 1, a0, a1 + 1, a1]);
        }
        // caps
        for (end, n) in [(b, -a), (b + a * height, a)] {
            let center = self.vert([end.x, end.y, end.z], [n.x, n.y, n.z], color);
            let ring_base = self.positions.len() as u32;
            for i in 0..segs {
                let ang = i as f32 / segs as f32 * std::f32::consts::TAU;
                let dir = u * ang.cos() + v * ang.sin();
                let p = end + dir * radius;
                self.vert([p.x, p.y, p.z], [n.x, n.y, n.z], color);
            }
            for i in 0..segs {
                let (r0, r1) = (
                    ring_base + i as u32,
                    ring_base + ((i + 1) % segs) as u32,
                );
                // wind so the cap faces along n
                if n.z > 0.5 || n.x > 0.5 {
                    self.indices.extend_from_slice(&[center, r0, r1]);
                } else {
                    self.indices.extend_from_slice(&[center, r1, r0]);
                }
            }
        }
    }

    pub fn build(self) -> Mesh {
        Mesh::new(
            bevy::mesh::PrimitiveTopology::TriangleList,
            bevy::asset::RenderAssetUsages::default(),
        )
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, self.positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, self.normals)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, self.colors)
        .with_inserted_indices(bevy::mesh::Indices::U32(self.indices))
    }
}

/// The 3D RC model car (iso drive mode): body, cabin, four wheels, a rear
/// spoiler and a whip antenna with a tip ball. Front = +y (same convention
/// as the 2D car), ~1.9 m long, wheels on the ground (z=0).
pub fn car_mesh() -> Mesh {
    let mut m = PropMeshBuilder::new();
    let wheel = [0.05, 0.05, 0.06, 1.0];
    let body = [0.91, 0.36, 0.10, 1.0];
    let cabin = [0.10, 0.13, 0.18, 1.0];
    let black = [0.02, 0.02, 0.02, 1.0];
    let tip = [0.85, 0.10, 0.10, 1.0];
    // wheels (axis along x), radius 0.17 -> bottom at z=0; they stick out
    // past the body sides so they stay visible from the tilted view
    for (x, y) in [(-0.45, -0.55), (0.45, -0.55), (-0.45, 0.55), (0.45, 0.55)] {
        m.push_cylinder_x([x - 0.07, y, 0.17], 0.17, 0.14, 10, wheel);
    }
    // body: z 0.16..0.42
    m.push_box([0.0, 0.0, 0.29], [0.475, 0.95, 0.13], body);
    // cabin: z 0.42..0.66, slightly rear
    m.push_box([0.0, -0.10, 0.54], [0.36, 0.42, 0.12], cabin);
    // rear spoiler: blade + two struts
    m.push_box([0.0, -0.88, 0.60], [0.42, 0.05, 0.02], black);
    for x in [-0.30, 0.30] {
        m.push_box([x, -0.88, 0.50], [0.03, 0.03, 0.08], black);
    }
    // whip antenna at the rear left, with a tip ball
    m.push_cylinder_z([-0.30, -0.75, 0.42], 0.015, 0.55, 6, black);
    m.push_box([-0.30, -0.75, 0.99], [0.045, 0.045, 0.045], tip);
    m.build()
}

/// Brake-light lamps of the RC car: two small boxes on the rear face
/// (front = +y, so the rear is -y), authored in the car's local frame at
/// the same scale as [`car_mesh`]. Rendered as a separate entity with its
/// own material (see [`super::drive`]) so the lamps can switch between
/// dark (off) and bright red (braking); the vertex color is white and the
/// material tint carries the red.
pub fn brake_light_mesh() -> Mesh {
    let mut m = PropMeshBuilder::new();
    let lamp = [1.0, 1.0, 1.0, 1.0];
    // the body's rear face is at y = -0.95 (body center z 0.29, half
    // extents [0.475, 0.95, 0.13]); the lamps sit on it, protruding
    // slightly so they never z-fight with the body
    for x in [-0.30, 0.30] {
        m.push_box([x, -0.96, 0.34], [0.10, 0.03, 0.05], lamp);
    }
    m.build()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn car_mesh_has_antenna_and_wheels_on_ground() {
        let m = car_mesh();
        let pos = m.attribute(Mesh::ATTRIBUTE_POSITION).unwrap().as_float3().unwrap();
        let norm = m.attribute(Mesh::ATTRIBUTE_NORMAL).unwrap().as_float3().unwrap();
        let col = match m.attribute(Mesh::ATTRIBUTE_COLOR).unwrap() {
            bevy::mesh::VertexAttributeValues::Float32x4(v) => v,
            other => panic!("unexpected color attribute: {other:?}"),
        };
        assert_eq!(pos.len(), norm.len());
        assert_eq!(pos.len(), col.len());
        // wheels touch the ground, the antenna tip is the highest point
        let min_z = pos.iter().map(|p| p[2]).fold(f32::INFINITY, f32::min);
        let max_z = pos.iter().map(|p| p[2]).fold(f32::NEG_INFINITY, f32::max);
        // the 10-segment wheel rim does not sample the exact bottom angle,
        // so the lowest vertex sits ~8 mm above z=0
        assert!(min_z >= 0.0 && min_z < 0.01, "wheels on the ground: {min_z}");
        assert!(max_z > 0.9 && max_z < 1.2, "antenna tip height: {max_z}");
        // front = +y: the body extends further +y than -y
        let max_y = pos.iter().map(|p| p[1]).fold(f32::NEG_INFINITY, f32::max);
        assert!(max_y > 0.9, "front at +y: {max_y}");
    }

    #[test]
    fn brake_lights_sit_on_the_rear_face() {
        let m = brake_light_mesh();
        let pos = m.attribute(Mesh::ATTRIBUTE_POSITION).unwrap().as_float3().unwrap();
        // two lamp boxes (6 faces x 4 verts each)
        assert_eq!(pos.len(), 2 * 6 * 4);
        // all lamp geometry is at the rear (behind the body's rear face at
        // y = -0.95, protruding to y = -0.99) and within the body's width
        // and height (x +-0.475, z 0.16..0.42)
        for p in pos {
            assert!(p[1] <= -0.93 && p[1] >= -0.99, "lamp at the rear: {p:?}");
            assert!(p[0].abs() <= 0.475, "lamp within the body width: {p:?}");
            assert!(p[2] >= 0.16 && p[2] <= 0.42, "lamp within the body height: {p:?}");
        }
        // both lamps present: geometry on the left and the right
        assert!(pos.iter().any(|p| p[0] < -0.2));
        assert!(pos.iter().any(|p| p[0] > 0.2));
    }

    #[test]
    fn extrude_building_walls_and_roof() {
        let mut m = PropMeshBuilder::new();
        let outer = vec![
            V::new(0.0, 0.0),
            V::new(10.0, 0.0),
            V::new(10.0, 8.0),
            V::new(0.0, 8.0),
        ];
        extrude_building(&mut m, &outer, &[], 0.0, 12.0, [0.6, 0.6, 0.6, 1.0]);
        // 4 walls x 4 verts + roof (4 verts, 2 tris)
        assert_eq!(m.positions.len(), 4 * 4 + 4);
        assert_eq!(m.indices.len(), 4 * 6 + 2 * 3);
        let max_z = m.positions.iter().map(|p| p[2]).fold(f32::NEG_INFINITY, f32::max);
        let min_z = m.positions.iter().map(|p| p[2]).fold(f32::INFINITY, f32::min);
        assert_eq!(max_z, 12.0, "roof at max height");
        assert_eq!(min_z, 0.0, "walls from the ground");
        // roof verts carry the +z normal
        let roof_normal = m.normals[16];
        assert_eq!(roof_normal, [0.0, 0.0, 1.0]);
        // wall normals are horizontal and point outward: the bottom edge
        // (0,0)->(10,0) of the CCW ring faces -y
        assert_eq!(m.normals[0], [0.0, -1.0, 0.0]);
    }

    #[test]
    fn extrude_building_respects_min_height() {
        let mut m = PropMeshBuilder::new();
        let outer = vec![
            V::new(0.0, 0.0),
            V::new(10.0, 0.0),
            V::new(10.0, 8.0),
            V::new(0.0, 8.0),
        ];
        extrude_building(&mut m, &outer, &[], 5.0, 12.0, [0.6, 0.6, 0.6, 1.0]);
        let min_z = m.positions.iter().map(|p| p[2]).fold(f32::INFINITY, f32::min);
        assert_eq!(min_z, 5.0, "no walls below min_height (archway stays open)");
        // clamped to H_MAX
        let mut m2 = PropMeshBuilder::new();
        extrude_building(&mut m2, &outer, &[], 0.0, 500.0, [0.6, 0.6, 0.6, 1.0]);
        let max_z = m2.positions.iter().map(|p| p[2]).fold(f32::NEG_INFINITY, f32::max);
        assert_eq!(max_z, super::super::iso::H_MAX);
    }

    #[test]
    fn extrude_fence_default_has_posts_and_rails() {
        let mut m = PropMeshBuilder::new();
        let pts = vec![V::new(0.0, 0.0), V::new(10.0, 0.0)];
        extrude_fence(&mut m, &pts, crate::process::FenceKind::Fence, 1.2);
        // should have geometry: posts, top rail, wires
        assert!(!m.positions.is_empty(), "fence mesh should have vertices");
        assert!(!m.indices.is_empty(), "fence mesh should have indices");
        let max_z = m.positions.iter().map(|p| p[2]).fold(f32::NEG_INFINITY, f32::max);
        let min_z = m.positions.iter().map(|p| p[2]).fold(f32::INFINITY, f32::min);
        assert!(max_z <= 1.2 + 0.01, "fence height should not exceed 1.2m: {max_z}");
        assert!(min_z >= -0.01, "fence should start at ground: {min_z}");
        // posts extend from ground to full height
        assert!(max_z > 1.0, "fence should reach near full height: {max_z}");
    }

    #[test]
    fn extrude_fence_railing_has_balusters() {
        let mut m = PropMeshBuilder::new();
        let pts = vec![V::new(0.0, 0.0), V::new(5.0, 0.0)];
        extrude_fence(&mut m, &pts, crate::process::FenceKind::Railing, 1.0);
        assert!(!m.positions.is_empty(), "railing mesh should have vertices");
        let max_z = m.positions.iter().map(|p| p[2]).fold(f32::NEG_INFINITY, f32::max);
        assert!(max_z <= 1.0 + 0.01, "railing height should not exceed 1.0m: {max_z}");
        // railing should have more vertices than a simple fence (many balusters)
        let mut m_fence = PropMeshBuilder::new();
        extrude_fence(&mut m_fence, &pts, crate::process::FenceKind::Fence, 1.0);
        assert!(
            m.positions.len() > m_fence.positions.len(),
            "railing should have more geometry than default fence: {} vs {}",
            m.positions.len(),
            m_fence.positions.len()
        );
    }

    #[test]
    fn extrude_fence_empty_polyline_is_noop() {
        let mut m = PropMeshBuilder::new();
        extrude_fence(&mut m, &[], crate::process::FenceKind::Fence, 1.2);
        assert!(m.positions.is_empty(), "empty polyline should produce no geometry");
        let mut m2 = PropMeshBuilder::new();
        extrude_fence(&mut m2, &[V::new(0.0, 0.0)], crate::process::FenceKind::Fence, 1.2);
        assert!(m2.positions.is_empty(), "single-point polyline should produce no geometry");
    }
}

/// 3D tree: trunk + spherical canopy, ~5 m tall, canopy radius 1.5 m at
/// scale 1 (the 2D point size maps through as scale = size / 1.5).
pub fn tree_mesh() -> Mesh {
    let mut m = PropMeshBuilder::new();
    m.push_cylinder_z([0.0, 0.0, 0.0], 0.13, 2.4, 6, [0.35, 0.24, 0.15, 1.0]);
    m.push_sphere([0.0, 0.0, 3.3], 1.5, 8, 5, [0.42, 0.54, 0.36, 1.0]);
    m.build()
}

/// Mount type of a street lamp, from the OSM `lamp_mount`/`support` tag.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LampMount {
    /// Free-standing pole (the default): post + arm + head.
    #[default]
    Pole,
    /// Wall-mounted: short arm from a wall, no post.
    Wall,
    /// Suspended from a wire/catenary: head hanging from above.
    Wire,
}

/// 3D street lamp post + arm (without the head), ~4.6 m tall at scale 1.
/// The head is a separate entity (see [`lamp_head_mesh`]) so its material
/// can switch between off (day) and on (night).
pub fn lamp_mesh() -> Mesh {
    let mut m = PropMeshBuilder::new();
    let post = [0.25, 0.26, 0.28, 1.0];
    m.push_cylinder_z([0.0, 0.0, 0.0], 0.07, 4.6, 6, post);
    m.push_box([0.30, 0.0, 4.62], [0.30, 0.05, 0.05], post);
    m.build()
}

/// The street lamp's head (light source): a small box at the arm's end.
/// Rendered as a separate child entity with its own material so it can
/// switch between dim (day, off) and bright (night, on) — same pattern as
/// the car's brake lights. Authored at the arm's end position matching
/// [`lamp_mesh`] (x = 0.6, z = 4.52 at scale 1).
pub fn lamp_head_mesh() -> Mesh {
    let mut m = PropMeshBuilder::new();
    // vertex color white — the material tint carries the actual color
    m.push_box([0.60, 0.0, 4.52], [0.18, 0.10, 0.08], [1.0, 1.0, 1.0, 1.0]);
    m.build()
}

/// 3D street lamp for wall mounting: a short arm sticking out from the
/// wall (no post). The head sits at the arm's end.
pub fn lamp_wall_mesh() -> Mesh {
    let mut m = PropMeshBuilder::new();
    let post = [0.25, 0.26, 0.28, 1.0];
    // short horizontal arm from the wall at ~4.5 m height
    m.push_box([0.25, 0.0, 4.50], [0.25, 0.04, 0.04], post);
    // small wall plate
    m.push_box([0.0, 0.0, 4.50], [0.03, 0.08, 0.12], post);
    m.build()
}

/// 3D street lamp for wire/catenary mounting: a short vertical drop rod
/// from above with the head at the bottom.
pub fn lamp_wire_mesh() -> Mesh {
    let mut m = PropMeshBuilder::new();
    let post = [0.25, 0.26, 0.28, 1.0];
    // drop rod from ~5.5 m down to ~4.5 m
    m.push_cylinder_z([0.0, 0.0, 4.50], 0.02, 1.0, 4, post);
    m.build()
}

/// 3D bollard: short post with a light band at the top, ~0.9 m tall.
pub fn bollard_mesh() -> Mesh {
    let mut m = PropMeshBuilder::new();
    m.push_cylinder_z([0.0, 0.0, 0.0], 0.09, 0.82, 8, [0.72, 0.48, 0.42, 1.0]);
    m.push_cylinder_z([0.0, 0.0, 0.82], 0.095, 0.08, 8, [0.88, 0.88, 0.86, 1.0]);
    m.build()
}

// ---------------------------------------------------------------- props index

/// One 3D prop to spawn for a tile: a point feature (tree / lamp / bollard)
/// that replaces its flat 2D point shape in iso mode.
pub struct PropPoint {
    /// Index into `ProcessedTile::shapes` of the source 2D point shape (for
    /// the occlusion-dimming sync, see [`super::occlude`]).
    pub shape_idx: usize,
    /// App-origin-relative meters.
    pub pos: V,
    /// The 2D rendered radius (tree canopy radius; lamps/bollards fixed).
    pub size: f64,
    pub kind: PointKind,
    /// OSM layer offset of the source node (z_off = layer * 1000).
    pub z_off: f32,
    /// Lamp mount type (pole/wall/wire) — only meaningful for PointKind::Lamp.
    pub lamp_mount: LampMount,
    /// Lamp height in meters — only meaningful for PointKind::Lamp.
    pub lamp_height: f32,
    /// Lamp light color (RGB) for the night-mode "on" state — only meaningful
    /// for PointKind::Lamp.
    pub lamp_color: [f32; 3],
    /// Lamp facing direction as a world-space Z-rotation angle in radians
    /// (the direction the arm points) — only meaningful for PointKind::Lamp.
    /// None = no direction tag (fall back to nearest-surface orientation).
    pub lamp_direction: Option<f32>,
}

/// One extruded building to spawn for a tile (outline or `building:part`).
pub struct PropBuilding {
    /// Source 2D shape for the occlusion-dimming sync: the outline's shape
    /// index (for outlines and for parts matched to their outline).
    pub src_shape: Option<usize>,
    /// OSM layer offset (z_off = layer * 1000).
    pub z_off: f32,
    /// Prebuilt extruded mesh (worker thread); converted to a handle by
    /// [`super::tiles::handle_tile_msgs`].
    pub mesh_build: Option<PropMeshBuilder>,
    /// The registered mesh (main thread).
    pub mesh: Option<Handle<Mesh>>,
}

/// One extruded fence to spawn for a tile (`barrier=fence` polyline).
pub struct PropFence {
    /// Source 2D shape for the occlusion-dimming sync: the first ribbon
    /// shape of the fence.
    pub src_shape: usize,
    /// OSM layer offset (z_off = layer * 1000).
    pub z_off: f32,
    /// Prebuilt extruded mesh (worker thread); converted to a handle by
    /// [`super::tiles::handle_tile_msgs`].
    pub mesh_build: Option<PropMeshBuilder>,
    /// The registered mesh (main thread).
    pub mesh: Option<Handle<Mesh>>,
}

/// Per-tile prop spawn records, built on the worker thread alongside the
/// shape meshes (see [`super::tiles`]).
#[derive(Default)]
pub struct TileProps {
    /// Dataset generation the records were built from (stamped by
    /// [`super::tiles::handle_tile_msgs`]); update_props skips stale tiles
    /// so a reload cannot spawn props from the previous dataset regardless
    /// of system order.
    pub gen: u64,
    pub points: Vec<PropPoint>,
    pub buildings: Vec<PropBuilding>,
    pub fences: Vec<PropFence>,
}

/// Extrude a building footprint into walls + roof. Rings are app-origin-
/// relative meters; `min_h`/`max_h` are the height range (min_h > 0 for
/// parts spanning over something — no walls below min_h, no floor).
/// Wall normals point away from the building mass (outer rings: outward;
/// hole rings: into the hole), the roof normal is +z.
pub fn extrude_building(
    m: &mut PropMeshBuilder,
    outer: &[V],
    holes: &[Vec<V>],
    min_h: f32,
    max_h: f32,
    color: [f32; 4],
) {
    let max_h = max_h.min(super::iso::H_MAX);
    let min_h = min_h.clamp(0.0, (max_h - 0.5).max(0.0));
    if max_h - min_h < 0.1 {
        return;
    }
    let mut ring = |r: &[V], is_hole: bool| {
        if r.len() < 2 {
            return;
        }
        // orientation sign: outer rings push normals out of the polygon,
        // hole rings push them into the hole (away from the building mass)
        let area = crate::geom::signed_area(r);
        let s = if area >= 0.0 { 1.0 } else { -1.0 };
        let s = if is_hole { -s } else { s };
        for i in 0..r.len() {
            let p0 = r[i];
            let p1 = r[(i + 1) % r.len()];
            let (dx, dy) = (p1.x - p0.x, p1.y - p0.y);
            let len = (dx * dx + dy * dy).sqrt();
            if len < 1e-9 {
                continue;
            }
            let n = [(dy / len * s) as f32, (-dx / len * s) as f32, 0.0];
            let base = m.positions.len() as u32;
            for (p, z) in [(p0, min_h), (p1, min_h), (p1, max_h), (p0, max_h)] {
                m.vert([p.x as f32, p.y as f32, z], n, color);
            }
            m.quad(base, base + 1, base + 2, base + 3);
        }
    };
    ring(outer, false);
    for h in holes {
        ring(h, true);
    }
    // roof at max_h
    if outer.len() >= 3 {
        let (verts, tris) = crate::geom::triangulate(outer, holes);
        let base = m.positions.len() as u32;
        for v in &verts {
            m.vert([v.x as f32, v.y as f32, max_h], [0.0, 0.0, 1.0], color);
        }
        for t in &tris {
            m.indices
                .extend_from_slice(&[base + t[0], base + t[1], base + t[2]]);
        }
    }
}

/// Extrude a fence polyline into a 3D mesh. Two styles, kept low-poly:
///
/// - `FenceKind::Fence` (default): simple post-and-rail — vertical posts
///   every ~4 m and a single top rail. Dark gray metal.
/// - `FenceKind::Railing` (`fence_type=railing`): top and bottom rails with
///   sparse vertical bars every ~0.5 m. Lighter metallic gray, visually
///   distinct from the default fence's wider post spacing and single rail.
///
/// `pts` are app-origin-relative meters; `height` is the extrusion height
/// in meters (from the `height` tag or the country default).
pub fn extrude_fence(
    m: &mut PropMeshBuilder,
    pts: &[V],
    kind: crate::process::FenceKind,
    height: f32,
) {
    use crate::process::FenceKind;
    if pts.len() < 2 || height <= 0.0 {
        return;
    }
    let height = height.min(super::iso::H_MAX);
    let (post_color, rail_color) = match kind {
        FenceKind::Fence => (
            [0.30, 0.30, 0.32, 1.0], // dark gray metal
            [0.35, 0.35, 0.38, 1.0], // slightly lighter top rail
        ),
        FenceKind::Railing => (
            [0.55, 0.57, 0.60, 1.0], // metallic gray bars
            [0.62, 0.64, 0.68, 1.0], // lighter top/bottom rails
        ),
    };

    let n_segments = pts.len() - 1;
    match kind {
        FenceKind::Fence => {
            const POST_SPACING: f64 = 4.0;
            const POST_HALF: f32 = 0.04;
            const RAIL_HALF: f32 = 0.025;
            for (seg_idx, seg) in pts.windows(2).enumerate() {
                let (p0, p1) = (seg[0], seg[1]);
                let dx = p1.x - p0.x;
                let dy = p1.y - p0.y;
                let len = (dx * dx + dy * dy).sqrt();
                if len < 1e-9 {
                    continue;
                }
                let ux = dx / len;
                let uy = dy / len;
                let cx = ((p0.x + p1.x) / 2.0) as f32;
                let cy = ((p0.y + p1.y) / 2.0) as f32;
                let angle = uy.atan2(ux) as f32;
                let cos_a = angle.cos();
                let sin_a = angle.sin();
                // single top rail along the segment
                push_oriented_box(m, &OrientedBox {
                    center: [cx, cy, height - RAIL_HALF],
                    half: [len as f32 / 2.0, RAIL_HALF, RAIL_HALF],
                    rot: (cos_a, sin_a),
                    color: rail_color,
                });
                // posts along the segment; skip the endpoint on all but the
                // last segment — the next segment's first post covers it
                // (avoids duplicate coplanar geometry at shared vertices)
                let n_posts = (len / POST_SPACING).ceil() as usize;
                let is_last = seg_idx == n_segments - 1;
                let end = if is_last { n_posts + 1 } else { n_posts };
                for i in 0..end {
                    let t = i as f64 / n_posts.max(1) as f64;
                    let px = (p0.x + dx * t) as f32;
                    let py = (p0.y + dy * t) as f32;
                    m.push_box([px, py, height / 2.0], [POST_HALF, POST_HALF, height / 2.0], post_color);
                }
            }
        }
        FenceKind::Railing => {
            const BAR_SPACING: f64 = 0.5;
            const BAR_HALF: f32 = 0.015;
            const RAIL_HALF: f32 = 0.03;
            const BOTTOM_RAIL_Z: f32 = 0.08;
            for (seg_idx, seg) in pts.windows(2).enumerate() {
                let (p0, p1) = (seg[0], seg[1]);
                let dx = p1.x - p0.x;
                let dy = p1.y - p0.y;
                let len = (dx * dx + dy * dy).sqrt();
                if len < 1e-9 {
                    continue;
                }
                let ux = dx / len;
                let uy = dy / len;
                let cx = ((p0.x + p1.x) / 2.0) as f32;
                let cy = ((p0.y + p1.y) / 2.0) as f32;
                let angle = uy.atan2(ux) as f32;
                let cos_a = angle.cos();
                let sin_a = angle.sin();
                // top rail
                push_oriented_box(m, &OrientedBox {
                    center: [cx, cy, height - RAIL_HALF],
                    half: [len as f32 / 2.0, RAIL_HALF, RAIL_HALF],
                    rot: (cos_a, sin_a),
                    color: rail_color,
                });
                // bottom rail
                push_oriented_box(m, &OrientedBox {
                    center: [cx, cy, BOTTOM_RAIL_Z],
                    half: [len as f32 / 2.0, RAIL_HALF, RAIL_HALF],
                    rot: (cos_a, sin_a),
                    color: rail_color,
                });
                // sparse vertical bars between the rails; skip the endpoint
                // on all but the last segment (same duplicate-avoidance as
                // the Fence style above)
                let rail_bottom = BOTTOM_RAIL_Z + RAIL_HALF;
                let rail_top = height - RAIL_HALF * 2.0;
                let bar_h = (rail_top - rail_bottom).max(0.0);
                if bar_h > 0.01 {
                    let n_bars = (len / BAR_SPACING).ceil() as usize;
                    let is_last = seg_idx == n_segments - 1;
                    let end = if is_last { n_bars + 1 } else { n_bars };
                    for i in 0..end {
                        let t = i as f64 / n_bars.max(1) as f64;
                        let px = (p0.x + dx * t) as f32;
                        let py = (p0.y + dy * t) as f32;
                        let bz = rail_bottom + bar_h / 2.0;
                        m.push_box([px, py, bz], [BAR_HALF, BAR_HALF, bar_h / 2.0], post_color);
                    }
                }
            }
        }
    }
}

/// Parameters for [`push_oriented_box`]: an axis-aligned box rotated around
/// the Z axis, used for fence rails that follow a polyline segment.
struct OrientedBox {
    /// Center in the XY plane and center height.
    center: [f32; 3],
    /// Half extents (x along the segment direction, y across it, z vertical).
    half: [f32; 3],
    /// Z-rotation as (cos, sin).
    rot: (f32, f32),
    color: [f32; 4],
}

/// Push an axis-aligned box rotated around the Z axis. Each face gets its
/// own 4 vertices (24 total, matching `PropMeshBuilder::push_box`) so face
/// normals stay flat.
fn push_oriented_box(m: &mut PropMeshBuilder, b: &OrientedBox) {
    let (cx, cy, cz) = (b.center[0], b.center[1], b.center[2]);
    let (hx, hy, hz) = (b.half[0], b.half[1], b.half[2]);
    let (cos_a, sin_a) = b.rot;
    // 8 corners of the box in local frame, then rotate around Z
    let corners: [[f32; 3]; 8] = [
        [-hx, -hy, -hz], [hx, -hy, -hz], [hx, hy, -hz], [-hx, hy, -hz],
        [-hx, -hy, hz], [hx, -hy, hz], [hx, hy, hz], [-hx, hy, hz],
    ];
    let rotated: Vec<[f32; 3]> = corners
        .iter()
        .map(|[x, y, z]| {
            [
                cx + x * cos_a - y * sin_a,
                cy + x * sin_a + y * cos_a,
                cz + z,
            ]
        })
        .collect();
    // face normals in local frame, then rotated
    let faces: [([f32; 3], [usize; 4]); 6] = [
        ([1.0, 0.0, 0.0], [1, 2, 6, 5]),
        ([-1.0, 0.0, 0.0], [0, 4, 7, 3]),
        ([0.0, 1.0, 0.0], [2, 3, 7, 6]),
        ([0.0, -1.0, 0.0], [0, 1, 5, 4]),
        ([0.0, 0.0, 1.0], [4, 5, 6, 7]),
        ([0.0, 0.0, -1.0], [0, 3, 2, 1]),
    ];
    for (n, idx) in faces {
        let rn = [
            n[0] * cos_a - n[1] * sin_a,
            n[0] * sin_a + n[1] * cos_a,
            n[2],
        ];
        let base = m.positions.len() as u32;
        for &i in &idx {
            m.vert(rotated[i], rn, b.color);
        }
        m.quad(base, base + 1, base + 2, base + 3);
    }
}

/// Build one tile's prop records from its emitted shapes. Runs on the worker
/// threads; `origin` maps tile-local to app-origin-relative meters.
pub fn build_tile_props(tile: &ProcessedTile, origin: (f64, f64)) -> TileProps {
    let (ko_x, ko_y) = tile.key.origin();
    let tr = |p: V| V::new(p.x + ko_x - origin.0, p.y + ko_y - origin.1);
    let mut tp = TileProps::default();
    for (si, sh) in tile.shapes.iter().enumerate() {
        match &sh.kind {
            crate::process::ShapeKind::Point { p, size, kind } if sh.layer == Layer::Point => {
                // manholes and trolley bay nodes stay flat 2D; trees, lamps
                // and bollards get 3D replacements in iso mode
                if matches!(*kind, PointKind::Manhole | PointKind::TrolleyBay) {
                    continue;
                }
                tp.points.push(PropPoint {
                    shape_idx: si,
                    pos: tr(*p),
                    size: *size,
                    kind: *kind,
                    z_off: sh.z_off,
                    lamp_mount: match sh.lamp_mount {
                        1 => LampMount::Wall,
                        2 => LampMount::Wire,
                        _ => LampMount::Pole,
                    },
                    lamp_height: if sh.lamp_height > 0.0 { sh.lamp_height } else { 4.6 },
                    lamp_color: sh.lamp_color,
                    lamp_direction: if sh.lamp_direction.is_nan() {
                        None
                    } else {
                        Some(sh.lamp_direction)
                    },
                });
            }
            crate::process::ShapeKind::Poly { outer, holes } if sh.layer == Layer::Building => {
                if sh.building_height <= 0.0 {
                    continue;
                }
                // outlines with building:parts are NOT extruded — the parts
                // replace them. The global flag covers parts in OTHER tiles
                // (matched at index build); the per-tile link additionally
                // catches parts matched geometrically in this tile.
                if sh.building_has_parts
                    || tile.building_parts.iter().any(|p| p.outline_shape == Some(si))
                {
                    continue;
                }
                let outer: Vec<V> = outer.iter().map(|p| tr(*p)).collect();
                let holes: Vec<Vec<V>> =
                    holes.iter().map(|h| h.iter().map(|p| tr(*p)).collect()).collect();
                let mut m = PropMeshBuilder::new();
                extrude_building(
                    &mut m,
                    &outer,
                    &holes,
                    sh.building_min_height,
                    sh.building_height,
                    [sh.style.color[0], sh.style.color[1], sh.style.color[2], 1.0],
                );
                tp.buildings.push(PropBuilding {
                    src_shape: Some(si),
                    z_off: sh.z_off,
                    mesh_build: Some(m),
                    mesh: None,
                });
            }
            _ => {}
        }
    }
    for part in &tile.building_parts {
        let outer: Vec<V> = part.outer.iter().map(|p| tr(*p)).collect();
        let holes: Vec<Vec<V>> = part
            .holes
            .iter()
            .map(|h| h.iter().map(|p| tr(*p)).collect())
            .collect();
        let mut m = PropMeshBuilder::new();
        extrude_building(
            &mut m,
            &outer,
            &holes,
            part.min_h,
            part.max_h,
            [part.color[0], part.color[1], part.color[2], 1.0],
        );
        tp.buildings.push(PropBuilding {
            src_shape: part.outline_shape,
            z_off: part.z_off,
            mesh_build: Some(m),
            mesh: None,
        });
    }
    for fence in &tile.fences {
        let pts: Vec<V> = fence.pts.iter().map(|p| tr(*p)).collect();
        let mut m = PropMeshBuilder::new();
        extrude_fence(&mut m, &pts, fence.kind, fence.height);
        tp.fences.push(PropFence {
            src_shape: fence.src_shape,
            z_off: fence.z_off,
            mesh_build: Some(m),
            mesh: None,
        });
    }
    tp
}

/// Shared prop meshes and materials (colors are per-vertex, so all props
/// share one opaque material and batch into few draw calls — bevy's mesh2d
/// automatic batching instances them).
#[derive(Resource)]
pub struct PropAssets {
    pub tree: Handle<Mesh>,
    pub lamp: Handle<Mesh>,
    pub lamp_wall: Handle<Mesh>,
    pub lamp_wire: Handle<Mesh>,
    pub lamp_head: Handle<Mesh>,
    pub bollard: Handle<Mesh>,
    pub mat: Handle<PropMaterial>,
    /// Dimmed variant for the occlusion transparency (alpha x DIM_FACTOR,
    /// see [`super::occlude`]); props dim together with their source 2D
    /// shape.
    pub mat_dim: Handle<PropMaterial>,
    /// Light-cone children of a street lamp (night mode only, see
    /// [`super::night`]): the beam from the lamp head down to the ground and
    /// the pool disk under it, each with its own material so their falloff
    /// tunes independently.
    pub lamp_beam: Handle<Mesh>,
    pub lamp_beam_light: Handle<super::night::LightMaterial>,
    pub lamp_pool: Handle<Mesh>,
    pub lamp_pool_light: Handle<super::night::LightMaterial>,
}

fn setup_prop_assets(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut mats: ResMut<Assets<PropMaterial>>,
    mut light_mats: ResMut<Assets<super::night::LightMaterial>>,
) {
    let dim = super::occlude::DIM_FACTOR;
    commands.insert_resource(PropAssets {
        tree: meshes.add(tree_mesh()),
        lamp: meshes.add(lamp_mesh()),
        lamp_wall: meshes.add(lamp_wall_mesh()),
        lamp_wire: meshes.add(lamp_wire_mesh()),
        lamp_head: meshes.add(lamp_head_mesh()),
        bollard: meshes.add(bollard_mesh()),
        mat: mats.add(PropMaterial { tint: Vec4::ONE }),
        mat_dim: mats.add(PropMaterial {
            tint: Vec4::new(1.0, 1.0, 1.0, dim),
        }),
        lamp_beam: meshes.add(super::night::lamp_beam_mesh()),
        lamp_beam_light: light_mats.add(super::night::LightMaterial {
            tint: super::night::LAMP_BEAM_TINT,
            falloff: super::night::LAMP_BEAM_FALLOFF,
        }),
        lamp_pool: meshes.add(super::night::lamp_pool_mesh()),
        lamp_pool_light: light_mats.add(super::night::LightMaterial {
            tint: super::night::LAMP_POOL_TINT,
            falloff: super::night::LAMP_POOL_FALLOFF,
        }),
    });
}

/// One spawned 3D prop entity.
#[derive(Component)]
pub struct PropEntity {
    /// OSM layer offset of the source object (for the iso z re-encoding).
    pub z_off: f32,
    /// Layer whose zoom threshold governs this prop's visibility
    /// (Layer::Point for point features, Layer::Building for buildings).
    pub lod: Layer,
    /// Source 2D shape: (tile key, shape index) — the occlusion-dimming
    /// sync dims the prop together with its 2D shape.
    pub src: Option<(TileKey, usize)>,
    /// Whether the occlusion system currently dims this prop (material
    /// swapped to the dim variant; z lifted to the encoding top so the
    /// blend ghost draws over the map).
    pub dimmed: bool,
}

/// Prop spawn records per tile plus the spawned entities, keyed by the
/// source shape ((tile key, shape index)). The tiles map and its `gen` are
/// owned by [`super::tiles::handle_tile_msgs`]; `entities_gen` is owned by
/// [`update_props`] so a dataset reload despawns stale prop entities
/// regardless of the order the two systems run in.
#[derive(Resource, Default)]
pub struct PropsIndex {
    pub gen: u64,
    pub tiles: HashMap<TileKey, TileProps>,
    pub entities: HashMap<(TileKey, usize), Entity>,
    pub entities_gen: u64,
}

/// Spawn one prop entity for a point record. The mesh is shared per kind
/// (instanced via bevy's mesh2d batching); the transform carries position,
/// a deterministic z-rotation for variety and the size-based scale. Street
/// lamps are the exception: they rotate their arm toward the nearest
/// drivable surface (looked up in the drive index) so the arm and its
/// night-mode light cone point at the street, and they get a light-cone
/// child entity (rendering only through the night-mode light camera, see
/// [`super::night`]).
fn spawn_prop(
    commands: &mut Commands,
    assets: &PropAssets,
    enc: &IsoEncoding,
    drive_index: &super::drive::DriveIndex,
    origin: (f64, f64),
    key: TileKey,
    p: &PropPoint,
    lamp_head_mats: &mut ResMut<Assets<PropMaterial>>,
) -> Option<Entity> {
    let mesh = match p.kind {
        PointKind::Tree => assets.tree.clone(),
        PointKind::Lamp => match p.lamp_mount {
            LampMount::Pole => assets.lamp.clone(),
            LampMount::Wall => assets.lamp_wall.clone(),
            LampMount::Wire => assets.lamp_wire.clone(),
        },
        PointKind::Bollard => assets.bollard.clone(),
        PointKind::Manhole | PointKind::TrolleyBay => {
            // build_tile_props filters manholes and trolley bay nodes out; a
            // record that still arrives here is an internal bookkeeping bug
            // — report and skip it instead of crashing the app
            crate::diag::error(&format!(
                "spawn_prop: {:?} point record (tile {key:?}, shape {}) reached the prop spawner; not a 3D prop, skipping it",
                p.kind, p.shape_idx
            ));
            return None;
        }
    };
    // tree scale maps the 2D canopy radius through (authored at 1.5 m);
    // lamps scale by height (authored at 4.6 m); bollards stay at scale 1
    let scale = match p.kind {
        PointKind::Tree => (p.size / 1.5) as f32,
        PointKind::Lamp => p.lamp_height / 4.6,
        _ => 1.0,
    };
    // deterministic pseudo-random z-rotation from the position, so rows of
    // trees/lamps don't look stamped
    let h = ((p.pos.x * 73856093.0) as i64).wrapping_mul(19349663)
        ^ ((p.pos.y * 83492791.0) as i64);
    let rand_rot =
        ((h.unsigned_abs() % 100000) as f64 / 100000.0 * std::f64::consts::TAU) as f32;
    // street lamps face the highest-class highway within 5 m: the arm (+x
    // local) and its light cone point at the most important nearby road
    // (a lamp between a residential street and a footway points at the
    // residential street). Lamps with no highway within 5 m keep the random
    // rotation. A lamp with an explicit `direction`/`light:direction` tag
    // overrides this — the arm points the tagged way regardless.
    let rot = if p.kind == PointKind::Lamp {
        if let Some(dir) = p.lamp_direction {
            dir
        } else {
            // Two-tier search: prefer a real road (residential or higher)
            // within 10 m — a lamp beside a footway must point at the
            // street, not the footway. Fall back to any surface within 5 m
            // (footways, cycleways, ...) for lamps that genuinely have no
            // road nearby (parks, plazas).
            super::drive::nearest_high_class_surface(
                drive_index,
                origin,
                p.pos,
                10.0,
                crate::osm::HighwayClass::Residential.rank(),
            )
            .or_else(|| {
                super::drive::nearest_high_class_surface(drive_index, origin, p.pos, 5.0, 0)
            })
            .map(|(q, _, _, _)| q - p.pos)
            .filter(|d| d.norm() > 1e-6)
            .map(|d| d.y.atan2(d.x) as f32)
            .unwrap_or(rand_rot)
        }
    } else {
        rand_rot
    };
    let e = commands
        .spawn((
            Mesh2d(mesh),
            MeshMaterial2d(assets.mat.clone()),
            Transform {
                translation: Vec3::new(
                    p.pos.x as f32,
                    p.pos.y as f32,
                    enc.encode(p.z_off, 0.0, 0),
                ),
                rotation: Quat::from_rotation_z(rot),
                scale: Vec3::splat(scale),
            },
            Visibility::Hidden,
            PropEntity {
                z_off: p.z_off,
                lod: Layer::Point,
                src: Some((key, p.shape_idx)),
                dimmed: false,
            },
        ))
        .id();
    if p.kind == PointKind::Lamp {
        // lamp head (light source): separate child entity with its own
        // material so night mode can switch it between off (dim) and on
        // (bright, tinted with the lamp's light color) — same pattern as
        // the car's brake lights. The head material is per-lamp (each lamp
        // may have a different light color from its OSM tags).
        let head_mat = lamp_head_mats.add(PropMaterial {
            tint: Vec4::new(
                p.lamp_color[0] * 0.55,
                p.lamp_color[1] * 0.55,
                p.lamp_color[2] * 0.55,
                1.0,
            ),
        });
        commands.spawn((
            bevy::ecs::hierarchy::ChildOf(e),
            Mesh2d(assets.lamp_head.clone()),
            MeshMaterial2d(head_mat),
            Transform::default(),
            Visibility::default(),
            LampHead {
                color: p.lamp_color,
                on: false,
            },
        ));
        // beam from the lamp head straight down to the ground + the pool
        // disk under it where the beam lands; both night-mode only (the
        // light camera is inactive while night mode is off). The cones
        // inherit the lamp's visibility (zoom LOD, iso gating, tunnel layer
        // culling) through the hierarchy; update_props additionally hides
        // them while the lamp is occlusion-dimmed, so an occluded lamp casts
        // no light.
        for (mesh, mat) in [
            (&assets.lamp_beam, &assets.lamp_beam_light),
            (&assets.lamp_pool, &assets.lamp_pool_light),
        ] {
            commands.spawn((
                bevy::ecs::hierarchy::ChildOf(e),
                Mesh2d(mesh.clone()),
                MeshMaterial2d(mat.clone()),
                Transform::default(),
                RenderLayers::layer(super::night::LIGHT_LAYER),
                Visibility::default(),
                LampLightCone,
            ));
        }
    }
    Some(e)
}

/// Marker component for a street lamp's head (light source) child entity.
/// The night-mode system switches the material tint between the dim "off"
/// state and the bright "on" state (tinted with the lamp's light color).
#[derive(Component)]
pub struct LampHead {
    /// The lamp's light color (RGB) for the "on" state.
    pub color: [f32; 3],
    /// Whether the head is currently in the "on" (night) state.
    pub on: bool,
}

/// Marker for a street lamp's night-mode light-cone children (beam + pool).
/// They inherit the lamp prop's visibility through the hierarchy;
/// [`update_props`] sets them to [`Visibility::Hidden`] while the lamp is
/// occlusion-dimmed, so a lamp hidden behind a bridge casts no light.
#[derive(Component)]
pub struct LampLightCone;

/// Spawn one extruded building entity. The mesh is prebuilt in
/// app-origin-relative meters, so the entity sits at the origin with only
/// its z set (encoded ground level). Buildings always render solid in the
/// iso drive mode — the 2D transparent-over-road look is not carried over.
fn spawn_building(
    commands: &mut Commands,
    assets: &PropAssets,
    enc: &IsoEncoding,
    key: TileKey,
    b: &PropBuilding,
) -> Option<Entity> {
    let mesh = b.mesh.clone()?;
    Some(
        commands
            .spawn((
                Mesh2d(mesh),
                MeshMaterial2d(assets.mat.clone()),
                Transform::from_xyz(0.0, 0.0, enc.encode(b.z_off, 0.0, 0)),
                Visibility::Hidden,
                PropEntity {
                    z_off: b.z_off,
                    lod: Layer::Building,
                    src: b.src_shape.map(|si| (key, si)),
                    dimmed: false,
                },
            ))
            .id(),
    )
}

/// Spawn one extruded fence entity. Like buildings, the mesh is prebuilt in
/// app-origin-relative meters, so the entity sits at the origin with only
/// its z set (encoded ground level).
fn spawn_fence(
    commands: &mut Commands,
    assets: &PropAssets,
    enc: &IsoEncoding,
    key: TileKey,
    f: &PropFence,
) -> Option<Entity> {
    let mesh = f.mesh.clone()?;
    Some(
        commands
            .spawn((
                Mesh2d(mesh),
                MeshMaterial2d(assets.mat.clone()),
                Transform::from_xyz(0.0, 0.0, enc.encode(f.z_off, 0.0, 0)),
                Visibility::Hidden,
                PropEntity {
                    z_off: f.z_off,
                    lod: Layer::Fence,
                    src: Some((key, f.src_shape)),
                    dimmed: false,
                },
            ))
            .id(),
    )
}

pub struct PropPlugin;

impl Plugin for PropPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<PropsIndex>();
        app.add_systems(Startup, setup_prop_assets);
        // after update_occlusion: reads the tunnel-reveal state
        // (OcclusionState::revealed_z_off) and the props' dimmed flags
        // written there, so props and their light cones show/hide in the
        // same frame the baseline enters/leaves a tunnel or an occluder
        app.add_systems(
            Update,
            update_props
                .after(iso_update)
                .after(super::occlude::update_occlusion),
        );
    }
}

/// Prop lifecycle: spawn props for loaded tiles while iso mode is active,
/// drop everything on a dataset reload, and each frame set visibility
/// (iso mode + the prop's layer zoom LOD + tunnel layer culling, mirroring
/// the 2D shapes' rules in [`super::lod`]) and the iso-encoded z. Street
/// lamps' night-mode light cones follow the lamp's visibility through the
/// hierarchy and are additionally hidden while the lamp is dimmed.
#[allow(clippy::too_many_arguments)] // bevy system params
pub(crate) fn update_props(
    mut commands: Commands,
    mode_ui: Res<ModeUi>,
    state: Res<MapState>,
    cam: Res<Cam>,
    enc: Res<IsoEncoding>,
    occ: Res<OcclusionState>,
    assets: Res<PropAssets>,
    drive_index: Res<super::drive::DriveIndex>,
    mut index: ResMut<PropsIndex>,
    mut q: Query<
        (&PropEntity, &mut Transform, &mut Visibility, Option<&Children>),
        Without<LampLightCone>,
    >,
    mut cone_q: Query<&mut Visibility, (With<LampLightCone>, Without<PropEntity>)>,
    mut dirty: ResMut<Dirty>,
    mut prop_mats: ResMut<Assets<PropMaterial>>,
) {
    // dataset reload: despawn all prop entities (the tiles map is cleared
    // by handle_tile_msgs on its own gen check)
    if index.entities_gen != state.data_gen {
        for (_, e) in index.entities.drain() {
            commands.entity(e).despawn();
        }
        index.entities_gen = state.data_gen;
        dirty.set();
    }
    let iso = mode_ui.mode == Mode::Iso;
    // spawn missing props for loaded tiles while iso is active (tiles that
    // loaded before the mode switch, and tiles loading during it)
    if iso {
        // (key, idx, kind) where kind: 0 = point, 1 = building, 2 = fence
        let mut to_spawn: Vec<(TileKey, usize, u8)> = Vec::new();
        for (key, tp) in index.tiles.iter() {
            if tp.gen != state.data_gen {
                continue; // stale records of a previous dataset
            }
            for (i, p) in tp.points.iter().enumerate() {
                if !index.entities.contains_key(&(*key, p.shape_idx)) {
                    to_spawn.push((*key, i, 0));
                }
            }
            for (i, _b) in tp.buildings.iter().enumerate() {
                // buildings key by their index in a separate namespace
                // (usize::MAX - i) so they cannot collide with point shape
                // indices; multiple parts of one outline each get their own
                let id = usize::MAX - i;
                if !index.entities.contains_key(&(*key, id)) {
                    to_spawn.push((*key, i, 1));
                }
            }
            for i in 0..tp.fences.len() {
                // fences key in a third namespace (usize::MAX/2 - i) so they
                // cannot collide with points or buildings
                let id = usize::MAX / 2 - i;
                if !index.entities.contains_key(&(*key, id)) {
                    to_spawn.push((*key, i, 2));
                }
            }
        }
        for (key, i, kind) in to_spawn {
            // end the index.tiles borrow before inserting into entities
            let spawned = {
                let Some(tp) = index.tiles.get(&key) else { continue };
                match kind {
                    1 => tp.buildings.get(i).and_then(|b| {
                        spawn_building(&mut commands, &assets, &enc, key, b)
                            .map(|e| (usize::MAX - i, e))
                    }),
                    2 => tp.fences.get(i).and_then(|f| {
                        spawn_fence(&mut commands, &assets, &enc, key, f)
                            .map(|e| (usize::MAX / 2 - i, e))
                    }),
                    _ => tp.points.get(i).and_then(|p| {
                        spawn_prop(
                            &mut commands,
                            &assets,
                            &enc,
                            &drive_index,
                            state.origin,
                            key,
                            p,
                            &mut prop_mats,
                        )
                        .map(|e| (p.shape_idx, e))
                    }),
                }
            };
            if let Some((id, e)) = spawned {
                index.entities.insert((key, id), e);
            }
        }
    }
    // per-frame visibility (iso + the prop's layer zoom LOD + tunnel layer
    // culling + fence/point occlusion culling) and encoded z, written only on change
    let zoom = camera_zoom(cam.ppm);
    let revealed_z = occ.revealed_z_off;
    for (pe, mut tf, mut vis, children) in q.iter_mut() {
        // tunnels (negative OSM layer) render only while the occlusion
        // baseline follows them on the same negative layer — the same rule
        // the LOD system applies to the 2D shapes (see super::lod), so props
        // in a covered tunnel stay hidden like their 2D counterparts
        let tunnel_hidden =
            pe.z_off < 0.0 && !revealed_z.is_some_and(|z| (z - pe.z_off).abs() < 1e-3);
        // Fence and point-feature props (lamps, trees, bollards) whose
        // source shape is occlusion-culled (on a bridge deck above the
        // baseline, or at ground level under the baseline deck): the iso z
        // encoding keeps all flat shapes at ground level as a pure sort
        // key, so the flat deck cannot depth-occlude the 3D prop — it
        // would poke through. Hide it entirely.
        let prop_culled = matches!(pe.lod, Layer::Fence | Layer::Point)
            && pe.src.is_some_and(|src| occ.hidden_prop_ids.contains(&src));
        let want = if iso && !tunnel_hidden && !prop_culled && pe.lod.visible_at_zoom(zoom) {
            Visibility::Visible
        } else {
            Visibility::Hidden
        };
        if *vis != want {
            *vis = want;
            dirty.set();
        }
        let z = if !iso {
            0.0
        } else if pe.dimmed {
            // dimmed props draw above the map (blend ghosts over it, like
            // the dimmed 2D shapes)
            enc.top
        } else {
            enc.encode(pe.z_off, 0.0, 0)
        };
        if tf.translation.z != z {
            tf.translation.z = z;
            dirty.set();
        }
        // night-mode light cones of a street lamp: hidden while the lamp is
        // occlusion-dimmed (a lamp behind a bridge casts no light onto the
        // road below); otherwise they inherit the lamp's visibility through
        // the hierarchy (zoom LOD, iso gating, tunnel culling)
        if let Some(ch) = children {
            for c in ch.iter() {
                if let Ok(mut cv) = cone_q.get_mut(c) {
                    let want = if pe.dimmed {
                        Visibility::Hidden
                    } else {
                        Visibility::Inherited
                    };
                    if *cv != want {
                        *cv = want;
                        dirty.set();
                    }
                }
            }
        }
    }
}
