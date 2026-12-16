//! Parsing of OSM tag values used by the pipeline.

/// Parse a metric tag value: trim, strip a single trailing 'm', normalize
/// decimal comma. Returns the raw f64 without range filtering — callers
/// apply their own bounds. Rejects trailing garbage ("3ft", "12mm").
pub fn parse_metric(s: &str) -> Option<f64> {
    let s = s.trim();
    // Strip a single trailing 'm' (not trim_end_matches which would accept
    // invalid values like "7.5mm" as 7.5).
    let s = s.strip_suffix('m').unwrap_or(s).trim();
    // Normalize decimal comma only when present (avoids allocation otherwise).
    let s = if s.contains(',') {
        s.replace(',', ".")
    } else {
        s.to_string()
    };
    s.parse::<f64>().ok().filter(|v| v.is_finite())
}

/// Parse a `width=*` tag value in meters ("7.5", "7.5 m", "7,5").
/// Range-filtered to (0, 100) meters.
pub fn parse_width_m(s: &str) -> Option<f64> {
    parse_metric(s).filter(|v| *v > 0.0 && *v < 100.0)
}

/// Parse a `height=*` tag value in meters ("1.2", "1.2 m", "1,2").
/// Range-filtered to (0, 10) meters — fence/railing heights beyond that
/// are mapping errors.
pub fn parse_height_m(s: &str) -> Option<f64> {
    parse_metric(s).filter(|v| *v > 0.0 && *v < 10.0)
}

/// Parse a `gauge=*` tag value in meters. OSM gauges are typically mapped in
/// millimetres ("1435" for standard gauge); values >= 100 are treated as mm
/// and converted, smaller values as meters ("1.435").
pub fn parse_gauge_m(s: &str) -> Option<f64> {
    let s = s.trim();
    let s = s.strip_suffix("mm").unwrap_or(s).trim();
    let s = s.strip_suffix('m').unwrap_or(s).trim();
    let s = if s.contains(',') {
        s.replace(',', ".")
    } else {
        s.to_string()
    };
    s.parse::<f64>()
        .ok()
        .filter(|v| v.is_finite() && *v > 0.0)
        .map(|v| if v >= 100.0 { v / 1000.0 } else { v })
        .filter(|v| *v < 10.0)
}

/// Parse an integer-ish tag (`lanes`, `lanes:forward`, ...).
pub fn parse_int(s: &str) -> Option<u32> {
    s.trim().parse::<u32>().ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_values() {
        assert_eq!(parse_width_m("7.5"), Some(7.5));
        assert_eq!(parse_width_m("7.5 m"), Some(7.5));
        assert_eq!(parse_width_m("7,5"), Some(7.5));
        assert_eq!(parse_width_m("0"), None);
        assert_eq!(parse_width_m("wide"), None);
        // "7.5mm" must be rejected — strip_suffix removes only one 'm'
        assert_eq!(parse_width_m("7.5mm"), None);
        assert_eq!(parse_int("3"), Some(3));
        assert_eq!(parse_int(" 2 "), Some(2));
        assert_eq!(parse_int("x"), None);
    }

    #[test]
    fn parse_metric_no_range_filter() {
        // parse_metric itself has no range filter — callers apply their own
        assert_eq!(parse_metric("0"), Some(0.0));
        assert_eq!(parse_metric("-5"), Some(-5.0));
        assert_eq!(parse_metric("200"), Some(200.0));
        assert_eq!(parse_metric("12.5 m"), Some(12.5));
        assert_eq!(parse_metric("12,5"), Some(12.5));
        assert_eq!(parse_metric("12mm"), None);
        assert_eq!(parse_metric("abc"), None);
        assert_eq!(parse_metric("NaN"), None);
        assert_eq!(parse_metric("inf"), None);
    }

    #[test]
    fn parse_gauge_values() {
        // millimetres (the common OSM mapping)
        assert_eq!(parse_gauge_m("1435"), Some(1.435));
        assert_eq!(parse_gauge_m("1000"), Some(1.0));
        assert_eq!(parse_gauge_m("1435 mm"), Some(1.435));
        assert_eq!(parse_gauge_m("750"), Some(0.75));
        // meters
        assert_eq!(parse_gauge_m("1.435"), Some(1.435));
        assert_eq!(parse_gauge_m("1,435"), Some(1.435));
        assert_eq!(parse_gauge_m("0.75"), Some(0.75));
        // invalid
        assert_eq!(parse_gauge_m("0"), None);
        assert_eq!(parse_gauge_m("-1"), None);
        assert_eq!(parse_gauge_m("wide"), None);
        assert_eq!(parse_gauge_m(""), None);
        assert_eq!(parse_gauge_m("NaN"), None);
        // unreasonably wide (after mm conversion)
        assert_eq!(parse_gauge_m("20000"), None);
    }
}
