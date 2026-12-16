//! Raster view: maps a world (mercator meter) rect to a pixel buffer.

use crate::geom::V;
use crate::mercator;

pub struct RasterView {
    /// world (mercator meters) min corner
    pub min_x: f64,
    pub min_y: f64,
    pub width: f64,
    pub height: f64,
    pub w: usize,
    pub h: usize,
}

impl RasterView {
    pub fn from_bbox_wgs84(minlon: f64, minlat: f64, maxlon: f64, maxlat: f64, w: usize, h: usize) -> RasterView {
        let x0 = mercator::lon_to_x(minlon);
        let x1 = mercator::lon_to_x(maxlon);
        let y0 = mercator::lat_to_y(minlat);
        let y1 = mercator::lat_to_y(maxlat);
        RasterView {
            min_x: x0,
            min_y: y0,
            width: x1 - x0,
            height: y1 - y0,
            w,
            h,
        }
    }
    /// world (meters) -> pixel coords (y flipped: screen y is down)
    #[inline]
    pub(crate) fn to_px(&self, p: V) -> (f64, f64) {
        (
            (p.x - self.min_x) / self.width * self.w as f64,
            (self.min_y + self.height - p.y) / self.height * self.h as f64,
        )
    }
}
