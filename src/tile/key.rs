//! Tile keys: the 1km grid in web-mercator (ground) meters.

use crate::mercator;

pub const TILE_SIZE: f64 = 1000.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct TileKey {
    pub x: i32,
    pub y: i32,
}

impl TileKey {
    #[inline]
    pub fn from_pos(wx: f64, wy: f64) -> TileKey {
        TileKey {
            x: (wx / TILE_SIZE).floor() as i32,
            y: (wy / TILE_SIZE).floor() as i32,
        }
    }
    #[inline]
    pub fn from_lonlat(lon: f64, lat: f64) -> TileKey {
        TileKey::from_pos(mercator::lon_to_x(lon), mercator::lat_to_y(lat))
    }
    /// World-space min corner (meters).
    #[inline]
    pub fn origin(self) -> (f64, f64) {
        (
            self.x as f64 * TILE_SIZE,
            self.y as f64 * TILE_SIZE,
        )
    }
    /// (min_x, min_y, max_x, max_y)
    #[inline]
    pub fn rect(self) -> (f64, f64, f64, f64) {
        let (x, y) = self.origin();
        (x, y, x + TILE_SIZE, y + TILE_SIZE)
    }
}

/// First/last tile key covered by a world rect. A degenerate rect exactly on
/// a tile boundary (min == max == boundary) would span "backwards" after
/// the -1e-6 epsilon; the last key is clamped so such a rect still covers
/// its own tile instead of none.
pub fn span_of_rect(min_x: f64, min_y: f64, max_x: f64, max_y: f64) -> (TileKey, TileKey) {
    let k0 = TileKey::from_pos(min_x, min_y);
    let k1 = TileKey::from_pos(max_x - 1e-6, max_y - 1e-6);
    (
        k0,
        TileKey {
            x: k1.x.max(k0.x),
            y: k1.y.max(k0.y),
        },
    )
}

/// Tiles covering a world rect.
pub fn tiles_for_rect(min_x: f64, min_y: f64, max_x: f64, max_y: f64) -> Vec<TileKey> {
    let (k0, k1) = span_of_rect(min_x, min_y, max_x, max_y);
    let mut v = Vec::new();
    for x in k0.x..=k1.x {
        for y in k0.y..=k1.y {
            v.push(TileKey { x, y });
        }
    }
    v
}
