//! The `highway=*` / `area:highway=*` value as a typed enum, instead of a
//! magic string compared against literals in every match.

/// Highway / area class (the `highway=*` or `area:highway=*` tag value).
/// Known values get their own variant; anything else is [`HighwayClass::Other`]
/// and is handled like an ordinary vehicle road by the style/default tables.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum HighwayClass {
    Motorway,
    MotorwayLink,
    Trunk,
    TrunkLink,
    Primary,
    PrimaryLink,
    Secondary,
    SecondaryLink,
    Tertiary,
    TertiaryLink,
    Residential,
    Unclassified,
    LivingStreet,
    Service,
    Busway,
    Track,
    Pedestrian,
    Footway,
    Cycleway,
    Path,
    Steps,
    Corridor,
    /// `area:highway=traffic_island`
    TrafficIsland,
    /// `area:highway=prohibited` (rendered as a restriction marking)
    Prohibited,
    /// `railway=platform` area
    Platform,
    Other,
}

impl HighwayClass {
    /// Parse a `highway=*` / `area:highway=*` tag value.
    pub fn from_tag(v: &str) -> HighwayClass {
        match v {
            "motorway" => HighwayClass::Motorway,
            "motorway_link" => HighwayClass::MotorwayLink,
            "trunk" => HighwayClass::Trunk,
            "trunk_link" => HighwayClass::TrunkLink,
            "primary" => HighwayClass::Primary,
            "primary_link" => HighwayClass::PrimaryLink,
            "secondary" => HighwayClass::Secondary,
            "secondary_link" => HighwayClass::SecondaryLink,
            "tertiary" => HighwayClass::Tertiary,
            "tertiary_link" => HighwayClass::TertiaryLink,
            "residential" => HighwayClass::Residential,
            "unclassified" => HighwayClass::Unclassified,
            "living_street" => HighwayClass::LivingStreet,
            "service" => HighwayClass::Service,
            "busway" => HighwayClass::Busway,
            "track" => HighwayClass::Track,
            "pedestrian" => HighwayClass::Pedestrian,
            "footway" => HighwayClass::Footway,
            "cycleway" => HighwayClass::Cycleway,
            "path" => HighwayClass::Path,
            "steps" => HighwayClass::Steps,
            "corridor" => HighwayClass::Corridor,
            "traffic_island" => HighwayClass::TrafficIsland,
            "prohibited" => HighwayClass::Prohibited,
            "platform" => HighwayClass::Platform,
            _ => HighwayClass::Other,
        }
    }

    /// Vehicle road classes: areas of these classes are road surface (junction
    /// decks), not physical patches lying on the road.
    pub fn is_vehicle(self) -> bool {
        !matches!(
            self,
            HighwayClass::Footway
                | HighwayClass::Cycleway
                | HighwayClass::Path
                | HighwayClass::Pedestrian
                | HighwayClass::Steps
                | HighwayClass::TrafficIsland
                | HighwayClass::Prohibited
                | HighwayClass::Platform
        )
    }

    /// The classes a crossing way can have (`footway|cycleway|path=crossing`).
    pub fn is_crossing_candidate(self) -> bool {
        matches!(
            self,
            HighwayClass::Footway | HighwayClass::Cycleway | HighwayClass::Path
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn from_tag_roundtrip_and_vehicle() {
        assert_eq!(HighwayClass::from_tag("motorway"), HighwayClass::Motorway);
        assert_eq!(HighwayClass::from_tag("area:weird"), HighwayClass::Other);
        assert!(HighwayClass::Residential.is_vehicle());
        assert!(HighwayClass::Other.is_vehicle());
        assert!(!HighwayClass::Footway.is_vehicle());
        assert!(!HighwayClass::TrafficIsland.is_vehicle());
        assert!(HighwayClass::Cycleway.is_crossing_candidate());
        assert!(!HighwayClass::Residential.is_crossing_candidate());
    }
}
