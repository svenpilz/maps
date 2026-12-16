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
    Water = 7,
    Pebblestone = 8,
}

/// Generate bidirectional `From` impls between `PatternKind` and `layers::Pattern`
/// from a single variant list, eliminating the mechanical mirror-image match arms.
macro_rules! impl_pattern_conversions {
    ($($variant:ident),* $(,)?) => {
        impl From<crate::layers::Pattern> for PatternKind {
            fn from(p: crate::layers::Pattern) -> Self {
                match p {
                    $(crate::layers::Pattern::$variant => PatternKind::$variant,)*
                }
            }
        }
        impl From<PatternKind> for crate::layers::Pattern {
            fn from(k: PatternKind) -> Self {
                match k {
                    $(PatternKind::$variant => crate::layers::Pattern::$variant,)*
                }
            }
        }
    };
}

impl_pattern_conversions!(Asphalt, PavingStone, Sett, Grass, Scrub, RailBed, TreeCanopy, Water, Pebblestone);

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
        // Always blend, even at full opacity: flat map shapes must order by
        // the CPU z-sort (bevy sorts transparent 2D items by entity world z)
        // and must not write depth, so no two flat shapes can z-fight. Under
        // a tilted camera (iso mode) the depth buffer cannot resolve
        // draw-order z gaps — the f32 view transform mixes the km-scale world
        // x/y into the depth with millimetre noise, far above any encodable
        // gap — which caused z-fighting flicker. In 2D top-down the z-sort
        // order is identical to the depth order (depth is monotonic in z
        // there), so this changes nothing visually in 2D. Real 3D geometry
        // (props, buildings, car — PropMaterial) stays opaque and
        // depth-tested; the flat map still depth-tests against it per pixel.
        AlphaMode2d::Blend
    }
}

pub struct PatternMaterialPlugin;

impl Plugin for PatternMaterialPlugin {
    fn build(&self, app: &mut App) {
        embedded_asset!(app, "pattern.wgsl");
        app.add_plugins(Material2dPlugin::<PatternMaterial>::default());
    }
}
