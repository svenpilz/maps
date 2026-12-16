//! Surface-pattern material: patterns are generated in a fragment shader,
//! anchored to world position so they behave as if part of the geometry.

use bevy::prelude::*;
use bevy::asset::{embedded_asset, embedded_path, AssetPath};
use bevy::render::render_resource::AsBindGroup;
use bevy::shader::ShaderRef;
use bevy::sprite_render::{AlphaMode2d, Material2d, Material2dPlugin};

/// Pattern kind, mirrored in the WGSL shader.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PatternKind {
    Asphalt = 0,
    PavingStone = 1,
    Sett = 2,
    Grass = 3,
    Scrub = 4,
    RailBed = 5,
    TreeCanopy = 6,
}

impl From<crate::layers::Pattern> for PatternKind {
    fn from(p: crate::layers::Pattern) -> Self {
        match p {
            crate::layers::Pattern::Asphalt => PatternKind::Asphalt,
            crate::layers::Pattern::PavingStone => PatternKind::PavingStone,
            crate::layers::Pattern::Sett => PatternKind::Sett,
            crate::layers::Pattern::Grass => PatternKind::Grass,
            crate::layers::Pattern::Scrub => PatternKind::Scrub,
            crate::layers::Pattern::RailBed => PatternKind::RailBed,
            crate::layers::Pattern::TreeCanopy => PatternKind::TreeCanopy,
        }
    }
}

impl From<PatternKind> for crate::layers::Pattern {
    fn from(k: PatternKind) -> Self {
        match k {
            PatternKind::Asphalt => crate::layers::Pattern::Asphalt,
            PatternKind::PavingStone => crate::layers::Pattern::PavingStone,
            PatternKind::Sett => crate::layers::Pattern::Sett,
            PatternKind::Grass => crate::layers::Pattern::Grass,
            PatternKind::Scrub => crate::layers::Pattern::Scrub,
            PatternKind::RailBed => crate::layers::Pattern::RailBed,
            PatternKind::TreeCanopy => crate::layers::Pattern::TreeCanopy,
        }
    }
}

#[derive(Asset, TypePath, AsBindGroup, Clone, Debug)]
pub struct PatternMaterial {
    /// x,y: fract(world_origin / cell) for pattern phase continuity across
    /// tiles; z: cell size in meters; w: pattern kind.
    #[uniform(0)]
    pub data: Vec4,
    #[uniform(1)]
    pub color: Vec4,
    /// x: pattern detail 0..1 — below the pattern's ramp end the shader
    /// fades the high-frequency pattern features toward the static average
    /// (aliasing LOD when the viewport changes); 1 above the ramp end
    /// (zoom 20, or 22 for sett/paving stone), 0 at/below zoom 18.
    #[uniform(2)]
    pub lod: Vec4,
}

impl Material2d for PatternMaterial {
    fn fragment_shader() -> ShaderRef {
        ShaderRef::Path(
            AssetPath::from_path_buf(embedded_path!("pattern.wgsl")).with_source("embedded"),
        )
    }
    fn alpha_mode(&self) -> AlphaMode2d {
        if self.color.w < 1.0 {
            AlphaMode2d::Blend
        } else {
            AlphaMode2d::Opaque
        }
    }
}

pub struct PatternMaterialPlugin;

impl Plugin for PatternMaterialPlugin {
    fn build(&self, app: &mut App) {
        embedded_asset!(app, "pattern.wgsl");
        app.add_plugins(Material2dPlugin::<PatternMaterial>::default());
    }
}
