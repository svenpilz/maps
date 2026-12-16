//! 1km tile grid in web-mercator meters + object-to-tile index.
//!
//! - [`key`]   — `TileKey` and tile rects
//! - [`index`] — `TileIndex`: which ways/rels/points each tile must see

mod index;
mod key;

pub use index::TileIndex;
pub use key::{span_of_rect, tiles_for_rect, TileKey, TILE_SIZE};
