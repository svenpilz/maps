//! Web-mercator projection helpers, scaled to *ground* meters.
//!
//! OSM lat/lon (degrees, WGS84) <-> spherical mercator meters (EPSG:3857),
//! multiplied by cos(ref_lat) so that 1 world unit = 1 ground meter at the
//! reference latitude. OSM metric tags (`width`, `lanes`, ...) are ground
//! meters, so the whole pipeline works in ground meters to render them
//! true to scale against aerial imagery. The y axis is *not* flipped: y
//! grows to the north, matching screen space after the renderer applies its
//! own y-down flip.

use std::sync::OnceLock;

pub const EARTH_RADIUS: f64 = 6378137.0;
pub const MAX_LAT: f64 = 85.05112878;

static REF_COS: OnceLock<f64> = OnceLock::new();

/// Set the reference latitude (degrees) for the ground-meter scaling.
/// Call once per dataset with the dataset's center latitude (done in
/// `osm::load`). Default 0 = pure mercator meters (cos 0 = 1).
pub fn set_ref_lat(lat_deg: f64) {
    let _ = REF_COS.set(lat_deg.to_radians().cos());
}

/// cos of the reference latitude — the mercator->ground scale factor.
#[inline]
pub fn ref_cos() -> f64 {
    REF_COS.get().copied().unwrap_or(1.0)
}

/// Longitude (degrees) -> x (ground meters at ref lat).
#[inline]
pub fn lon_to_x(lon: f64) -> f64 {
    lon.to_radians() * EARTH_RADIUS * ref_cos()
}

/// Latitude (degrees) -> y (ground meters at ref lat).
#[inline]
pub fn lat_to_y(lat: f64) -> f64 {
    let lat = lat.clamp(-MAX_LAT, MAX_LAT);
    // standard formulation: y = R * ln(tan(pi/4 + lat/2))
    EARTH_RADIUS * (std::f64::consts::PI / 4.0 + lat.to_radians() * 0.5).tan().ln() * ref_cos()
}

/// x (ground meters) -> longitude (degrees).
#[inline]
pub fn x_to_lon(x: f64) -> f64 {
    (x / (EARTH_RADIUS * ref_cos())).to_degrees()
}

/// y (ground meters) -> latitude (degrees).
#[inline]
pub fn y_to_lat(y: f64) -> f64 {
    (2.0 * (y / (EARTH_RADIUS * ref_cos())).exp().atan() - std::f64::consts::PI / 2.0).to_degrees()
}

/// Meters per pixel at a given OSM-style zoom level at the equator.
#[inline]
pub fn meters_per_pixel(zoom: f64) -> f64 {
    2.0 * std::f64::consts::PI * EARTH_RADIUS / (256.0 * 2f64.powf(zoom))
}

/// Ground meters per pixel at a zoom level, at the reference latitude.
#[inline]
pub fn ground_meters_per_pixel(zoom: f64) -> f64 {
    meters_per_pixel(zoom) * ref_cos()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip() {
        for lat in [-85.0, -33.86, 0.0, 52.52, 85.0] {
            let y = lat_to_y(lat);
            let back = y_to_lat(y);
            assert!((back - lat).abs() < 1e-9, "lat {lat} -> {back}");
        }
        for lon in [-179.9, 0.0, 13.4, 179.9] {
            let x = lon_to_x(lon);
            assert!((x_to_lon(x) - lon).abs() < 1e-9);
        }
    }

    #[test]
    fn berlin() {
        // Berlin center ~ 13.405, 52.52
        let x = lon_to_x(13.405);
        let y = lat_to_y(52.52);
        assert!((x - 1492000.0).abs() < 2000.0, "x={x}");
        assert!((y - 6890000.0).abs() < 20000.0, "y={y}");
    }
}
