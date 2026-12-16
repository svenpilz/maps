//! Parsing of OSM tag values used by the pipeline.

/// Parse a `width=*` tag value in meters ("7.5", "7.5 m", "7,5").
pub fn parse_width_m(s: &str) -> Option<f64> {
    let s = s.trim().trim_end_matches('m').trim().replace(',', ".");
    s.parse::<f64>().ok().filter(|v| *v > 0.0 && *v < 100.0)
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
        assert_eq!(parse_int("3"), Some(3));
        assert_eq!(parse_int(" 2 "), Some(2));
        assert_eq!(parse_int("x"), None);
    }
}
