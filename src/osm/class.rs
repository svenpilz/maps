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
    /// `amenity=parking` mapped as an area — treated like `area:highway`,
    /// links with `highway=service,service=parking_aisle` ways.
    Parking,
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
            "parking" => HighwayClass::Parking,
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

    /// Is this the parking class (`amenity=parking` as area)?
    pub fn is_parking(self) -> bool {
        self == HighwayClass::Parking
    }

    /// The classes a crossing way can have (`footway|cycleway|path=crossing`).
    pub fn is_crossing_candidate(self) -> bool {
        matches!(
            self,
            HighwayClass::Footway | HighwayClass::Cycleway | HighwayClass::Path
        )
    }

    /// Importance rank for orientation decisions (e.g. street lamps pointing
    /// at the highest-class nearby highway): higher = more important road.
    /// Motorways rank highest, footways/paths/steps lowest.
    pub fn rank(self) -> u8 {
        match self {
            HighwayClass::Motorway => 100,
            HighwayClass::MotorwayLink => 95,
            HighwayClass::Trunk => 90,
            HighwayClass::TrunkLink => 85,
            HighwayClass::Primary => 80,
            HighwayClass::PrimaryLink => 75,
            HighwayClass::Secondary => 70,
            HighwayClass::SecondaryLink => 65,
            HighwayClass::Tertiary => 60,
            HighwayClass::TertiaryLink => 55,
            HighwayClass::Residential => 50,
            HighwayClass::Unclassified => 45,
            HighwayClass::LivingStreet => 40,
            HighwayClass::Busway => 38,
            HighwayClass::Service => 35,
            HighwayClass::Parking => 34,
            HighwayClass::Track => 30,
            HighwayClass::Pedestrian => 25,
            HighwayClass::Other => 20,
            HighwayClass::Cycleway => 15,
            HighwayClass::Footway => 10,
            HighwayClass::Path => 8,
            HighwayClass::Steps => 5,
            HighwayClass::Corridor => 4,
            HighwayClass::TrafficIsland => 3,
            HighwayClass::Prohibited => 2,
            HighwayClass::Platform => 1,
        }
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
