//! Raster view: maps a world (mercator meter) rect to a pixel buffer.

use crate::diag;
use crate::geom::V;
use crate::mercator;

/// Order a (min, max) pair, reporting and repairing non-finite, swapped or
/// equal corners instead of panicking. Zero extents are left for the caller,
/// which clamps width/height to a minimum.
fn ordered(min: f64, max: f64, axis: &str) -> (f64, f64) {
    let finite = |v: f64| {
        if v.is_finite() {
            v
        } else {
            diag::error(&format!(
                "RasterView::from_bbox_wgs84: non-finite bbox {axis} corner ({v}); using 0"
            ));
            0.0
        }
    };
    let (min, max) = (finite(min), finite(max));
    if min < max {
        (min, max)
    } else if min > max {
        diag::error(&format!(
            "RasterView::from_bbox_wgs84: bbox {axis} corners must be ordered min < max (got {min}..{max}); swapping them"
        ));
        (max, min)
    } else {
        diag::error(&format!(
            "RasterView::from_bbox_wgs84: bbox {axis} has zero extent ({min}); the view extent is clamped to a minimum"
        ));
        (min, max)
    }
}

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
        // Swapped corners would mirror the whole map and a zero extent would
        // divide by zero in `to_px`: report the bad bbox to the console and
        // repair it (swap / minimal extent) instead of asserting — a bad
        // bbox must not take down the whole render.
        let (minlon, maxlon) = ordered(minlon, maxlon, "lon");
        let (minlat, maxlat) = ordered(minlat, maxlat, "lat");
        let x0 = mercator::lon_to_x(minlon);
        let x1 = mercator::lon_to_x(maxlon);
        let y0 = mercator::lat_to_y(minlat);
        let y1 = mercator::lat_to_y(maxlat);
        RasterView {
            min_x: x0,
            min_y: y0,
            width: (x1 - x0).max(1e-9),
            height: (y1 - y0).max(1e-9),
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
