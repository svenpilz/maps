//! maps — 2D map renderer for OpenStreetMap data.
//!
//! See SPECS.md. Core pipeline: OSM PBF -> tiled model -> per-tile geometry
//! (roads, lanes, markings, crossings, signals, landuse, buildings) -> render.

pub mod mercator;
pub mod diag;
pub mod osm;
pub mod geom;
pub mod defaults;
pub mod tile;
pub mod process;
pub mod layers;
pub mod export;
pub mod dump;
pub mod par;
pub mod raster;
pub mod scene;

#[cfg(feature = "app")]
pub mod app;

#[cfg(all(target_arch = "wasm32", feature = "app"))]
pub mod web;

/// Shared helpers for unit tests inside the crate.
#[cfg(test)]
pub(crate) mod testutil {
    /// Build `osmpbfreader::Tags` from key/value pairs.
    pub fn tags(pairs: &[(&str, &str)]) -> osmpbfreader::Tags {
        let mut t = osmpbfreader::Tags::new();
        for (k, v) in pairs {
            t.insert(k.to_string().into(), v.to_string().into());
        }
        t
    }
}
