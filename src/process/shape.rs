//! The renderable output of a processed tile: shapes plus per-tile stats.

use super::model::RoadSurface;
use crate::geom::V;
use crate::layers::{Layer, Style};
use crate::tile::TileKey;

/// One renderable shape. The draw order is `sort_key()` = (OSM `layer` x 1000,
/// render-layer z): a higher-layer road surface hides lower-layer markings,
/// and within one key the insertion order is kept (stable sort upstream).
#[derive(Debug, Clone)]
pub struct Shape {
    pub layer: Layer,
    /// OSM `layer` of the source object, scaled (dominates the draw order).
    pub z_off: f32,
    pub style: Style,
    pub kind: ShapeKind,
    /// Min zoom level at which this shape renders (0 = always, subject to the
    /// layer's own threshold). Used for LOD-graded objects within one layer,
    /// e.g. `area:highway=traffic_island|footway|cycleway|path|service` only
    /// from zoom 15, `railway=platform` areas and `building=roof` from 14.5.
    pub min_zoom: f64,
    /// Max zoom level at which this shape renders (infinity = always).
    /// Used for low-zoom stand-ins, e.g. `landuse=residential` rendered in
    /// the building color below zoom 14 (where buildings are hidden).
    pub max_zoom: f64,
}

/// Semantic kind of a point feature, classified from the OSM tags at emit
/// time so consumers (e.g. the driving mode's collision index) can match on
/// the type instead of sniffing the render style.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PointKind {
    Lamp,
    Tree,
    Bollard,
    Manhole,
}

#[derive(Debug, Clone)]
pub enum ShapeKind {
    Poly { outer: Vec<V>, holes: Vec<Vec<V>> },
    Quads { quads: Vec<[V; 4]> },
    Point { p: V, size: f64, kind: PointKind },
}

impl Shape {
    pub fn poly(layer: Layer, z_off: f32, style: Style, outer: Vec<V>, holes: Vec<Vec<V>>) -> Shape {
        Shape {
            layer,
            z_off,
            style,
            kind: ShapeKind::Poly { outer, holes },
            min_zoom: 0.0,
            max_zoom: f64::INFINITY,
        }
    }
    pub fn quads(layer: Layer, z_off: f32, style: Style, quads: Vec<[V; 4]>) -> Shape {
        Shape {
            layer,
            z_off,
            style,
            kind: ShapeKind::Quads { quads },
            min_zoom: 0.0,
            max_zoom: f64::INFINITY,
        }
    }
    pub fn point(layer: Layer, z_off: f32, style: Style, p: V, size: f64, kind: PointKind) -> Shape {
        Shape {
            layer,
            z_off,
            style,
            kind: ShapeKind::Point { p, size, kind },
            min_zoom: 0.0,
            max_zoom: f64::INFINITY,
        }
    }
    pub fn with_min_zoom(mut self, min_zoom: f64) -> Shape {
        self.min_zoom = min_zoom;
        self
    }
    pub fn with_max_zoom(mut self, max_zoom: f64) -> Shape {
        self.max_zoom = max_zoom;
        self
    }
    /// LOD: is this shape rendered at the given OSM-style zoom level? Combines
    /// the layer threshold with the shape's own `min_zoom`/`max_zoom`.
    pub fn visible_at_zoom(&self, zoom: f64) -> bool {
        self.layer.visible_at_zoom(zoom) && zoom >= self.min_zoom && zoom < self.max_zoom
    }
    /// Draw order: OSM layer first, then the layer z — so markings are drawn
    /// with their road and a higher-layer deck hides markings below it.
    pub fn sort_key(&self) -> (i32, i32) {
        (self.z_off as i32, self.layer.z() as i32)
    }
}

/// `z_off` value for an OSM layer value (default 0).
pub fn z_off_of(layer: f64) -> f32 {
    (layer * 1000.0) as f32
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layers::Layer;

    #[test]
    fn shape_min_zoom_combines_with_layer_threshold() {
        // default: governed by the layer alone (RoadSurface is always visible)
        let s = Shape::poly(Layer::RoadSurface, 0.0, Style::solid(0.3, 0.3, 0.3), vec![], vec![]);
        assert!(s.visible_at_zoom(10.0));
        // a traffic-island area shape hides below zoom 15 even though the
        // RoadSurface layer itself is always visible
        let island = s.clone().with_min_zoom(15.0);
        assert!(!island.visible_at_zoom(14.9));
        assert!(island.visible_at_zoom(15.0));
        // ... and below the layer's own threshold it stays hidden regardless
        let b = Shape::poly(Layer::Building, 0.0, Style::solid(0.6, 0.6, 0.6), vec![], vec![])
            .with_min_zoom(15.0);
        assert!(!b.visible_at_zoom(14.0), "building layer hidden below 14 anyway");
        assert!(b.visible_at_zoom(15.0));
        // markings: hidden below 16 even with min_zoom 0
        let m = Shape::quads(Layer::Crossing, 0.0, Style::solid(1.0, 1.0, 1.0), vec![]);
        assert!(!m.visible_at_zoom(15.9));
        assert!(m.visible_at_zoom(16.0));
        // max_zoom: a low-zoom stand-in (e.g. landuse=residential in building
        // color below zoom 14) is visible only below its max_zoom
        let low = s.clone().with_max_zoom(14.0);
        assert!(low.visible_at_zoom(13.9));
        assert!(!low.visible_at_zoom(14.0));
        // combined min/max: normal residential color only from zoom 14 on
        let normal = s.clone().with_min_zoom(14.0);
        assert!(!normal.visible_at_zoom(13.9));
        assert!(normal.visible_at_zoom(14.0));
    }
}

macro_rules! tile_stats {
    ($($(#[$meta:meta])* $name:ident : $t:ty),* $(,)?) => {
        #[derive(Debug, Default, Clone)]
        pub struct TileStats {
            $( $(#[$meta])* pub $name: $t ),*
        }
        impl std::ops::AddAssign<&TileStats> for TileStats {
            fn add_assign(&mut self, o: &TileStats) {
                $( self.$name += o.$name; )*
            }
        }
    };
}

tile_stats! {
    roads: usize,
    areas: usize,
    junction_areas: usize,
    lanes: usize,
    dividers: usize,
    arrows: usize,
    crossings: usize,
    stop_lines: usize,
    buildings: usize,
    buildings_transparent: usize,
    landuse: usize,
    leisure: usize,
    natural: usize,
    parking: usize,
    bridges: usize,
    kerbs: usize,
    fences: usize,
    rails: usize,
    points: usize,
    /// `road_marking=restriction` / `area:highway=prohibited` marking areas.
    restrictions: usize,
    ms: f64,
}

pub struct ProcessedTile {
    pub key: TileKey,
    pub shapes: Vec<Shape>,
    pub stats: TileStats,
    /// The emitted road surfaces (tile-local meters), kept alongside the
    /// shapes so consumers can reuse them without re-deriving geometry —
    /// e.g. the app's driving mode builds its spatial index from these.
    pub road_surfaces: Vec<RoadSurface>,
    /// Test hook: (area way id, its best corresponding road way id) pairs.
    #[doc(hidden)]
    pub debug_area_claims: Vec<(i64, i64)>,
}

/// All shapes of all tiles in draw order: a stable sort by [`Shape::sort_key`]
/// (so insertion order is kept within one key), each shape paired with its
/// tile origin in world meters for mapping tile-local coordinates to world.
/// Shared by the software rasterizer and the SVG export.
pub fn sorted_shapes(tiles: &[ProcessedTile]) -> Vec<(&Shape, f64, f64)> {
    let mut out: Vec<(&Shape, f64, f64)> = Vec::new();
    for t in tiles {
        let (ox, oy) = t.key.origin();
        for s in &t.shapes {
            out.push((s, ox, oy));
        }
    }
    out.sort_by_key(|(s, _, _)| s.sort_key());
    out
}
