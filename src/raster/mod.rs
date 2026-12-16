//! Tiny software rasterizer: renders processed tiles to an RGBA buffer and
//! encodes PNG. Surface patterns fall back to solid colors here (the GPU
//! app renders them in-shader).
//!
//! - [`view`]   — `RasterView`: world-rect -> pixel mapping
//! - [`render`] — `render_tiles`: shape rasterization
//! - [`png`]    — PNG encode/decode + alpha overlay

mod png;
mod render;
mod view;

pub use png::{blend_overlay, read_png, write_png};
pub use render::render_tiles;
pub use view::RasterView;
