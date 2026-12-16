//! Per-country defaults (Germany for now; stored in source, easy to replace).
//!
//! - [`de`]      — German (FGSV/StVO) marking and width constants
//! - [`country`] — country detection from dataset bounds + the `Country` API
//! - [`parse`]   — OSM tag value parsing (`width`, `lanes`, ...)
//!
//! All values in meters unless noted.

mod country;
mod de;
mod parse;

pub use country::Country;
pub use de::*;
pub use parse::*;
