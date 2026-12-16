//! Scene configuration for screenshots: the S hotkey writes one next to every
//! screenshot, and the headless `maps screenshot <config> <file.osm.pbf>` mode
//! reads it back to reproduce the exact scene(s) — window size, center, zoom,
//! rotation, viewing mode, car position/heading, night mode, overlays. The
//! OSM file comes from the command line, not the config.
//!
//! The format is TOML (parsed with the `toml`/`serde` crates). One config
//! file can describe **multiple screenshots**: root keys are defaults
//! inherited by every scene, and each `[[scene]]` array-of-tables entry
//! configures one screenshot (its keys override the defaults):
//!
//! ```toml
//! # maps scene config — read by `maps screenshot <this file> <file.osm.pbf>`
//! # Root keys are defaults for all scenes:
//! size = [1280, 800]             # window/screenshot size in pixels
//! overlays = true
//!
//! [[scene]]
//! center = [13.40500, 52.52000]  # lon,lat (degrees)
//! zoom = 19.0                    # OSM-style zoom level
//! rotation = 0.0                 # degrees, clockwise
//! mode = "standard"              # standard | explore | driving
//! out = "shot1.png"              # output image (.png, .jpg, .jpeg)
//!
//! [[scene]]
//! center = [13.39720, 52.51700]
//! zoom = 20.0
//! mode = "driving"
//! car = [13.39720, 52.51700, 90.0]  # lon,lat,heading deg (driving mode)
//! night = true                   # night mode (driving scenes only)
//! out = "shot2.jpg"
//! ```
//!
//! A file with no `[[scene]]` entry defines a single scene from the root
//! keys. Required keys per scene (after defaults): `size`, `center`, `zoom`;
//! `mode` defaults to standard, `rotation` to 0, `night` to false,
//! `overlays` to true. Driving mode requires a `car` line. Integer values
//! are accepted for float keys (`zoom = 19` works like `19.0`). `out` must end in .png,
//! .jpg or .jpeg; relative paths resolve against the config file's
//! directory, and a missing `out` defaults to `<config-stem>.png` (one
//! scene) or `<config-stem>_<n>.png` (n scenes, 1-based). In driving mode
//! the camera follows the car, so `center`/`rotation` are ignored there —
//! the `car` line defines the view. `night` applies to driving scenes only:
//! it is silently ignored for standard/explore scenes (night rendering is
//! gated on driving mode, and the S hotkey writes the current night state
//! into every config regardless of mode).

use serde::Deserialize;
use std::path::{Path, PathBuf};

/// The viewing mode of a scene.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SceneMode {
    /// Plain map browsing (the app's browse mode).
    Standard,
    /// Explore mode: the overlay describes the object under the cursor
    /// (the view center in a headless shot).
    Explore,
    /// Isometric drive mode with the 3D RC car.
    Driving,
}

impl SceneMode {
    pub fn as_str(self) -> &'static str {
        match self {
            SceneMode::Standard => "standard",
            SceneMode::Explore => "explore",
            SceneMode::Driving => "driving",
        }
    }

    fn parse(s: &str) -> Option<SceneMode> {
        match s {
            "standard" => Some(SceneMode::Standard),
            "explore" => Some(SceneMode::Explore),
            "driving" => Some(SceneMode::Driving),
            _ => None,
        }
    }
}

/// One screenshot scene, round-tripped between the S hotkey and
/// `maps screenshot <config> <file.osm.pbf>`.
#[derive(Debug, Clone, PartialEq)]
pub struct SceneConfig {
    /// Window/screenshot size in pixels.
    pub width: u32,
    pub height: u32,
    /// View center, lon/lat degrees.
    pub center: (f64, f64),
    /// OSM-style zoom level.
    pub zoom: f64,
    /// Camera rotation, degrees clockwise.
    pub rotation_deg: f64,
    pub mode: SceneMode,
    /// Car position (lon, lat) and heading (degrees) — driving mode only.
    pub car: Option<(f64, f64, f64)>,
    /// Night mode (driving mode only).
    pub night: bool,
    /// UI overlays visible.
    pub overlays: bool,
    /// Output image path for `maps screenshot` (.png/.jpg/.jpeg; defaulted
    /// by [`SceneFile::load`]: the config file's stem, numbered when the
    /// file holds multiple scenes).
    pub out: Option<PathBuf>,
}

/// A parsed config file: one [`SceneConfig`] per screenshot.
#[derive(Debug, Clone, PartialEq)]
pub struct SceneFile {
    pub scenes: Vec<SceneConfig>,
}

/// The TOML representation of a scene's keys (root defaults or one
/// `[[scene]]` entry), before defaults are applied and required keys are
/// validated. All fields optional so defaults and scenes merge
/// field-by-field (the scene wins). Unknown keys are rejected.
#[derive(Debug, Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
struct TomlScene {
    size: Option<[u32; 2]>,
    center: Option<[f64; 2]>,
    zoom: Option<f64>,
    rotation: Option<f64>,
    mode: Option<String>,
    car: Option<[f64; 3]>,
    night: Option<bool>,
    overlays: Option<bool>,
    out: Option<String>,
}

/// The known root keys (scene fields plus the `[[scene]]` array).
const KNOWN_KEYS: [&str; 10] = [
    "size", "center", "zoom", "rotation", "mode", "car", "night", "overlays", "out", "scene",
];

/// A scene's keys as parsed, before defaults are applied and required keys
/// are validated.
#[derive(Debug, Default, Clone)]
struct PartialScene {
    size: Option<(u32, u32)>,
    center: Option<(f64, f64)>,
    zoom: Option<f64>,
    rotation_deg: Option<f64>,
    mode: Option<SceneMode>,
    car: Option<(f64, f64, f64)>,
    night: Option<bool>,
    overlays: Option<bool>,
    out: Option<PathBuf>,
}

impl TomlScene {
    /// Convert to a PartialScene, validating the `mode` string. `what`
    /// names the scene in error messages (e.g. "scene 2").
    fn into_partial(self, what: &str) -> Result<PartialScene, String> {
        let mode = match self.mode {
            Some(m) => Some(SceneMode::parse(&m).ok_or_else(|| {
                format!("{what}: `mode` must be standard|explore|driving, got `{m}`")
            })?),
            None => None,
        };
        Ok(PartialScene {
            size: self.size.map(|[w, h]| (w, h)),
            center: self.center.map(|[x, y]| (x, y)),
            zoom: self.zoom,
            rotation_deg: self.rotation,
            mode,
            car: self.car.map(|[x, y, h]| (x, y, h)),
            night: self.night,
            overlays: self.overlays,
            out: self.out.map(PathBuf::from),
        })
    }
}

impl PartialScene {
    /// Merge: every field of `over` that is set wins over `self`.
    fn merged(&self, over: &PartialScene) -> PartialScene {
        PartialScene {
            size: over.size.or(self.size),
            center: over.center.or(self.center),
            zoom: over.zoom.or(self.zoom),
            rotation_deg: over.rotation_deg.or(self.rotation_deg),
            mode: over.mode.or(self.mode),
            car: over.car.or(self.car),
            night: over.night.or(self.night),
            overlays: over.overlays.or(self.overlays),
            out: over.out.clone().or_else(|| self.out.clone()),
        }
    }

    /// Validate and build the scene. `what` names the scene in error
    /// messages (e.g. "scene 2").
    fn finish(&self, what: &str) -> Result<SceneConfig, String> {
        let (width, height) = self
            .size
            .ok_or_else(|| format!("{what}: missing `size = [w, h]`"))?;
        if width == 0 || height == 0 {
            return Err(format!("{what}: `size` must be positive"));
        }
        let center = self
            .center
            .ok_or_else(|| format!("{what}: missing `center = [lon, lat]`"))?;
        let zoom = self
            .zoom
            .ok_or_else(|| format!("{what}: missing `zoom = <level>`"))?;
        let rotation_deg = self.rotation_deg.unwrap_or(0.0);
        let finite = [center.0, center.1, zoom, rotation_deg]
            .into_iter()
            .chain(self.car.map(|c| [c.0, c.1, c.2]).unwrap_or([0.0; 3]))
            .all(|v| v.is_finite());
        if !finite {
            return Err(format!("{what}: coordinates, zoom and rotation must be finite"));
        }
        let mode = self.mode.unwrap_or(SceneMode::Standard);
        if mode == SceneMode::Driving && self.car.is_none() {
            return Err(format!(
                "{what}: driving mode needs a `car = [lon, lat, heading]` line"
            ));
        }
        if let Some(out) = &self.out {
            if !supported_image_extension(out) {
                return Err(format!(
                    "{what}: `out` must end in .png, .jpg or .jpeg, got `{}`",
                    out.display()
                ));
            }
        }
        Ok(SceneConfig {
            width,
            height,
            center,
            zoom,
            rotation_deg,
            mode,
            car: self.car,
            night: self.night.unwrap_or(false),
            overlays: self.overlays.unwrap_or(true),
            out: self.out.clone(),
        })
    }
}

/// Is this path a supported screenshot image format (.png/.jpg/.jpeg)?
pub fn supported_image_extension(path: &Path) -> bool {
    path.extension()
        .map(|e| {
            let e = e.to_string_lossy().to_ascii_lowercase();
            e == "png" || e == "jpg" || e == "jpeg"
        })
        .unwrap_or(false)
}

impl SceneFile {
    /// Parse the TOML config. Root keys are defaults inherited by every
    /// scene; each `[[scene]]` entry is one screenshot whose keys override
    /// the defaults. A file without any `[[scene]]` entry is a single scene
    /// defined by its root keys.
    pub fn parse(text: &str) -> Result<SceneFile, String> {
        let value: toml::Value =
            toml::from_str(text).map_err(|e| format!("invalid TOML: {e}"))?;
        let table = value
            .as_table()
            .ok_or_else(|| "config root must be a TOML table".to_string())?;
        // strict root keys (serde's deny_unknown_fields does not cover the
        // root table once the [[scene]] array is split off)
        for k in table.keys() {
            if !KNOWN_KEYS.contains(&k.as_str()) {
                return Err(format!(
                    "unknown key `{k}` (known keys: {})",
                    KNOWN_KEYS.join(", ")
                ));
            }
        }
        // defaults: the root table without the [[scene]] array
        let mut defaults_table = table.clone();
        let scenes_value = defaults_table.remove("scene");
        let defaults: TomlScene = toml::Value::Table(defaults_table)
            .try_into()
            .map_err(|e| format!("defaults: {e}"))?;
        let defaults = defaults.into_partial("defaults")?;

        let scenes = match scenes_value {
            None => vec![defaults.finish("config")?],
            Some(v) => {
                let arr = v
                    .as_array()
                    .ok_or_else(|| "`scene` must be an array of tables ([[scene]])".to_string())?;
                arr.iter()
                    .enumerate()
                    .map(|(i, v)| {
                        let what = format!("scene {}", i + 1);
                        let raw: TomlScene = v
                            .clone()
                            .try_into()
                            .map_err(|e| format!("{what}: {e}"))?;
                        defaults.merged(&raw.into_partial(&what)?).finish(&what)
                    })
                    .collect::<Result<Vec<_>, _>>()?
            }
        };
        Ok(SceneFile { scenes })
    }

    /// Load a config file. Relative `out` paths resolve against the config
    /// file's directory; a missing `out` defaults to `<stem>.png` for a
    /// single scene, `<stem>_<n>.png` (1-based) for multiple.
    pub fn load(path: &Path) -> Result<SceneFile, String> {
        let text = std::fs::read_to_string(path)
            .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        let mut file = SceneFile::parse(&text)?;
        let dir = path.parent().unwrap_or_else(|| Path::new("."));
        let stem = path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_else(|| "screenshot".to_string());
        let count = file.scenes.len();
        for (i, s) in file.scenes.iter_mut().enumerate() {
            if s.out.is_none() {
                s.out = Some(dir.join(default_out_name(&stem, i, count)));
            } else if let Some(p) = s.out.as_mut() {
                if p.is_relative() {
                    *p = dir.join(&*p);
                }
            }
        }
        Ok(file)
    }
}

/// Default output file name for scene `index` (0-based) of `count` scenes.
fn default_out_name(stem: &str, index: usize, count: usize) -> String {
    if count <= 1 {
        format!("{stem}.png")
    } else {
        format!("{stem}_{}.png", index + 1)
    }
}

impl SceneConfig {
    /// Parse a config file that must hold exactly one scene (convenience
    /// wrapper around [`SceneFile::parse`]).
    pub fn parse(text: &str) -> Result<SceneConfig, String> {
        let file = SceneFile::parse(text)?;
        if file.scenes.len() != 1 {
            return Err(format!(
                "expected exactly one scene, got {}",
                file.scenes.len()
            ));
        }
        Ok(file.scenes.into_iter().next().expect("len checked"))
    }

    /// Serialize as a single-scene TOML config (root keys only; round-trips
    /// through [`SceneConfig::parse`]).
    pub fn to_text(&self) -> String {
        let mut s = String::new();
        s.push_str("# maps scene config — read by `maps screenshot <this file> <file.osm.pbf>`\n");
        s.push_str(&format!("size = [{}, {}]\n", self.width, self.height));
        s.push_str(&format!(
            "center = [{}, {}]\n",
            toml_f64(self.center.0),
            toml_f64(self.center.1)
        ));
        s.push_str(&format!("zoom = {}\n", toml_f64(self.zoom)));
        s.push_str(&format!("rotation = {}\n", toml_f64(self.rotation_deg)));
        s.push_str(&format!("mode = {}\n", toml_str(self.mode.as_str())));
        if let Some((lon, lat, heading)) = self.car {
            s.push_str(&format!(
                "car = [{}, {}, {}]\n",
                toml_f64(lon),
                toml_f64(lat),
                toml_f64(heading)
            ));
        }
        s.push_str(&format!("night = {}\n", self.night));
        s.push_str(&format!("overlays = {}\n", self.overlays));
        if let Some(p) = &self.out {
            s.push_str(&format!("out = {}\n", toml_str(&p.to_string_lossy())));
        }
        s
    }
}

/// Format an f64 as a TOML float (shortest round-trip representation,
/// always with a decimal point or exponent so TOML reads it as a float).
fn toml_f64(v: f64) -> String {
    let s = format!("{v:?}");
    if s.contains(['.', 'e', 'E']) || s == "inf" || s == "-inf" || s == "NaN" {
        s
    } else {
        format!("{s}.0")
    }
}

/// Quote a string as a TOML basic string.
fn toml_str(s: &str) -> String {
    format!("\"{}\"", s.replace('\\', "\\\\").replace('"', "\\\""))
}

/// Normalize an angle in degrees to [-180, 180).
pub fn norm_deg(deg: f64) -> f64 {
    (deg + 180.0).rem_euclid(360.0) - 180.0
}

/// (year, month, day, hour, minute, second) UTC from Unix seconds
/// (Howard Hinnant's civil_from_days algorithm).
pub fn civil_from_unix(secs: i64) -> (i64, u32, u32, u32, u32, u32) {
    let days = secs.div_euclid(86400);
    let rem = secs.rem_euclid(86400);
    let (hour, min, sec) = (rem / 3600, (rem % 3600) / 60, rem % 60);
    let z = days + 719468;
    let era = z.div_euclid(146097);
    let doe = z.rem_euclid(146097);
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = if m <= 2 { y + 1 } else { y };
    (y, m as u32, d as u32, hour as u32, min as u32, sec as u32)
}

/// The screenshot filename stem:
/// `{yyyymmdd}_{hhmmss}_{lon},{lat}_{zoom}_{rotation}` (UTC timestamp,
/// center lon/lat at 5 decimals, zoom at 2, rotation in degrees at 1).
pub fn shot_stem(now_secs: i64, center: (f64, f64), zoom: f64, rotation_deg: f64) -> String {
    let (y, mo, d, h, mi, s) = civil_from_unix(now_secs);
    format!(
        "{y:04}{mo:02}{d:02}_{h:02}{mi:02}{s:02}_{:.5},{:.5}_{zoom:.2}_{:.1}",
        center.0,
        center.1,
        norm_deg(rotation_deg)
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn civil_time_utc() {
        assert_eq!(civil_from_unix(0), (1970, 1, 1, 0, 0, 0));
        assert_eq!(civil_from_unix(-1), (1969, 12, 31, 23, 59, 59));
        assert_eq!(civil_from_unix(1767225600), (2026, 1, 1, 0, 0, 0));
        // 2000 is a leap year
        assert_eq!(civil_from_unix(951782400), (2000, 2, 29, 0, 0, 0));
        // 2100 is not a leap year: 4107542400 = 2100-03-01T00:00:00Z
        assert_eq!(civil_from_unix(4107542400), (2100, 3, 1, 0, 0, 0));
        assert_eq!(civil_from_unix(1735689600 + 86399), (2025, 1, 1, 23, 59, 59));
    }

    #[test]
    fn shot_stem_format() {
        let stem = shot_stem(1767225600 + 3661, (13.405, 52.52), 19.0, 0.0);
        assert_eq!(stem, "20260101_010101_13.40500,52.52000_19.00_0.0");
        // rotation normalizes to [-180, 180)
        assert!(shot_stem(0, (0.0, 0.0), 1.0, 190.0).ends_with("_1.00_-170.0"));
        assert!(shot_stem(0, (0.0, 0.0), 1.0, -180.0).ends_with("_1.00_-180.0"));
    }

    #[test]
    fn config_roundtrip() {
        let text = "\
# comment line
size = [1280, 800]
center = [13.405, 52.52]
zoom = 19.0
rotation = -30.5
mode = \"driving\"
car = [13.405, 52.52, 90.0]
night = true
overlays = false
out = \"shot.png\"
";
        let cfg = SceneConfig::parse(text).unwrap();
        assert_eq!(cfg.width, 1280);
        assert_eq!(cfg.height, 800);
        assert_eq!(cfg.center, (13.405, 52.52));
        assert_eq!(cfg.zoom, 19.0);
        assert_eq!(cfg.rotation_deg, -30.5);
        assert_eq!(cfg.mode, SceneMode::Driving);
        assert_eq!(cfg.car, Some((13.405, 52.52, 90.0)));
        assert!(cfg.night);
        assert!(!cfg.overlays);
        // round-trip: parse(to_text(cfg)) == cfg
        let cfg2 = SceneConfig::parse(&cfg.to_text()).unwrap();
        assert_eq!(cfg, cfg2);
    }

    #[test]
    fn config_defaults_and_errors() {
        // minimal config: mode standard, rotation 0, night off, overlays on
        let cfg = SceneConfig::parse("size = [100, 100]\ncenter = [1.0, 2.0]\nzoom = 10.0\n").unwrap();
        assert_eq!(cfg.mode, SceneMode::Standard);
        assert_eq!(cfg.rotation_deg, 0.0);
        assert!(!cfg.night);
        assert!(cfg.overlays);
        // the OSM file comes from the command line, not the config
        assert!(SceneConfig::parse(
            "size = [1, 1]\ncenter = [1.0, 2.0]\nzoom = 3.0\npbf = \"/x.osm.pbf\"\n"
        )
        .is_err());
        // missing required keys
        assert!(SceneConfig::parse("center = [1.0, 2.0]\nzoom = 10.0\n").is_err());
        assert!(SceneConfig::parse("size = [100, 100]\nzoom = 10.0\n").is_err());
        assert!(SceneConfig::parse("size = [100, 100]\ncenter = [1.0, 2.0]\n").is_err());
        // driving without a car line
        assert!(
            SceneConfig::parse("size = [1, 1]\ncenter = [1.0, 2.0]\nzoom = 3.0\nmode = \"driving\"\n")
                .is_err()
        );
        // unknown key / bad values
        assert!(
            SceneConfig::parse("size = [1, 1]\ncenter = [1.0, 2.0]\nzoom = 3.0\nbogus = 1\n").is_err()
        );
        assert!(SceneConfig::parse(
            "size = [1, 1]\ncenter = [1.0, 2.0]\nzoom = 3.0\nmode = \"fly\"\n"
        )
        .is_err());
        assert!(SceneConfig::parse("size = [0, 1]\ncenter = [1.0, 2.0]\nzoom = 3.0\n").is_err());
        // non-finite floats are rejected (TOML has inf/nan literals)
        assert!(
            SceneConfig::parse("size = [1, 1]\ncenter = [1.0, 2.0]\nzoom = inf\n").is_err()
        );
        assert!(SceneConfig::parse(
            "size = [1, 1]\ncenter = [nan, 2.0]\nzoom = 3.0\n"
        )
        .is_err());
        // unsupported output formats are rejected
        assert!(SceneConfig::parse(
            "size = [1, 1]\ncenter = [1.0, 2.0]\nzoom = 3.0\nout = \"shot.bmp\"\n"
        )
        .is_err());
        assert!(SceneConfig::parse(
            "size = [1, 1]\ncenter = [1.0, 2.0]\nzoom = 3.0\nout = \"shot\"\n"
        )
        .is_err());
        // png/jpg/jpeg are accepted (case-insensitive)
        for ext in ["png", "jpg", "jpeg", "PNG", "JPG"] {
            let text = format!(
                "size = [1, 1]\ncenter = [1.0, 2.0]\nzoom = 3.0\nout = \"shot.{ext}\"\n"
            );
            assert!(SceneConfig::parse(&text).is_ok(), "{ext}");
        }
        // invalid TOML is reported
        assert!(SceneConfig::parse("size = [1, 1\n").is_err());
        // integers are accepted for float keys (toml coerces int -> f64)
        let cfg = SceneConfig::parse("size = [100, 100]\ncenter = [1, 2]\nzoom = 10\n").unwrap();
        assert_eq!(cfg.zoom, 10.0);
        assert_eq!(cfg.center, (1.0, 2.0));
    }

    #[test]
    fn multi_scene_sections_inherit_defaults() {
        let text = "\
# defaults for all scenes
size = [800, 600]
overlays = false

[[scene]]
center = [13.399, 52.517]
zoom = 19.0
out = \"a.png\"

[[scene]]
center = [13.3972, 52.517]
zoom = 20.0
mode = \"driving\"
car = [13.3972, 52.517, 90.0]
night = true
overlays = true
out = \"b.jpg\"
";
        let f = SceneFile::parse(text).unwrap();
        assert_eq!(f.scenes.len(), 2);
        let (a, b) = (&f.scenes[0], &f.scenes[1]);
        // scene 1: size and overlays inherited from the root defaults
        assert_eq!((a.width, a.height), (800, 600));
        assert!(!a.overlays);
        assert_eq!(a.mode, SceneMode::Standard);
        assert_eq!(a.center, (13.399, 52.517));
        assert_eq!(a.zoom, 19.0);
        assert_eq!(a.out.as_deref(), Some(Path::new("a.png")));
        // scene 2: overrides the overlays default, adds driving mode
        assert_eq!((b.width, b.height), (800, 600));
        assert!(b.overlays);
        assert!(b.night);
        assert_eq!(b.mode, SceneMode::Driving);
        assert_eq!(b.car, Some((13.3972, 52.517, 90.0)));
        assert_eq!(b.out.as_deref(), Some(Path::new("b.jpg")));
    }

    #[test]
    fn multi_scene_errors_name_the_scene() {
        // unknown root key
        let e = SceneFile::parse("size = [1, 1]\nbogus = 1\n").unwrap_err();
        assert!(e.contains("unknown key `bogus`"), "{e}");
        // unknown key inside a scene (serde deny_unknown_fields)
        let e = SceneFile::parse("[[scene]]\nsize = [1, 1]\ncenter = [1.0, 2.0]\nzoom = 3.0\nbogus = 1\n")
            .unwrap_err();
        assert!(e.contains("scene 1"), "{e}");
        // scene 2 misses a required key the defaults don't provide
        let e = SceneFile::parse(
            "size = [1, 1]\n[[scene]]\ncenter = [1.0, 2.0]\nzoom = 3.0\n[[scene]]\nzoom = 4.0\n",
        )
        .unwrap_err();
        assert!(e.contains("scene 2"), "{e}");
        assert!(e.contains("center"), "{e}");
        // driving in scene 2 without a car line anywhere
        let e = SceneFile::parse(
            "size = [1, 1]\ncenter = [1.0, 2.0]\nzoom = 3.0\n[[scene]]\n[[scene]]\nmode = \"driving\"\n",
        )
        .unwrap_err();
        assert!(e.contains("scene 2"), "{e}");
        assert!(e.contains("car"), "{e}");
        // `scene` must be an array of tables
        let e = SceneFile::parse("scene = 1\n").unwrap_err();
        assert!(e.contains("array of tables"), "{e}");
        // the single-scene convenience parser rejects multi-scene files
        assert!(SceneConfig::parse(
            "size = [1, 1]\ncenter = [1.0, 2.0]\nzoom = 3.0\n[[scene]]\n[[scene]]\ncenter = [4.0, 5.0]\n"
        )
        .is_err());
    }

    #[test]
    fn default_out_names() {
        assert_eq!(default_out_name("shot", 0, 1), "shot.png");
        assert_eq!(default_out_name("shot", 0, 3), "shot_1.png");
        assert_eq!(default_out_name("shot", 2, 3), "shot_3.png");
    }

    #[test]
    fn toml_float_formatting() {
        // always a TOML float (decimal point or exponent), round-trips exactly
        for v in [19.0, 0.5, -30.5, 1e-5, 1234567.0, 0.1] {
            let s = toml_f64(v);
            let back: f64 = toml::from_str(&format!("v = {s}"))
                .map(|t: toml::Value| t.get("v").unwrap().as_float().unwrap())
                .unwrap();
            assert_eq!(back, v, "{s}");
        }
        assert_eq!(toml_f64(19.0), "19.0");
    }

    #[test]
    fn norm_deg_range() {
        assert_eq!(norm_deg(0.0), 0.0);
        assert_eq!(norm_deg(190.0), -170.0);
        assert_eq!(norm_deg(-190.0), 170.0);
        assert_eq!(norm_deg(180.0), -180.0);
        assert_eq!(norm_deg(-180.0), -180.0);
        assert_eq!(norm_deg(360.0), 0.0);
    }
}
