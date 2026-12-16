//! Clipping a polyline to a polygon (outer ring + holes) via the pure-Rust
//! `clipper2-rust` crate (a port of Clipper2): the polyline is added as an *open
//! subject*, the polygon as the clip (CCW outer, CW holes, NonZero fill),
//! and the open paths of the intersection are exactly the sub-polylines of
//! the line that lie inside the polygon, boundary crossings included.
//!
//! The clip polygon is inflated by a sub-millimeter epsilon first, because
//! Clipper2 drops open-subject pieces lying exactly *on* the clip boundary —
//! while this pipeline treats the boundary as inside (stop-line chains run
//! along shared area edges).

use clipper2_rust::{ClipType, Clipper64, ClipperOffset, EndType, FillRule, JoinType, Path64, Paths64};

use super::polyline::point_seg_dist;
use super::predicate::{ensure_ccw, ensure_cw, hole_parents, ring_depths, signed_area};
use super::{from_pt64, to_pt64, V, I64_SCALE};

/// Boundary-inclusion epsilon: 0.1 mm.
const INFLATE: f64 = 1e-4;

/// A clip polygon with pre-inflated paths, for hot loops that clip many
/// lines against the same polygon (e.g. restriction hatch/zigzag stripes).
/// Building the inflated paths involves orientation normalization, i64
/// quantization, and a ClipperOffset pass — doing that once per polygon
/// instead of once per line avoids repeated allocation and computation.
pub struct ClipPolygon {
    inflated: Paths64,
}

impl ClipPolygon {
    /// Precompute the inflated clip paths for a polygon (outer + holes).
    pub fn new(outer: &[V], holes: &[Vec<V>], inflate: f64) -> Option<ClipPolygon> {
        if outer.len() < 3 {
            return None;
        }
        let clip_paths: Paths64 = poly_paths64(outer, holes);
        let mut off = ClipperOffset::new_default();
        off.add_paths(&clip_paths, JoinType::Round, EndType::Polygon);
        let mut inflated: Paths64 = Vec::new();
        off.execute(inflate * I64_SCALE, &mut inflated);
        if inflated.is_empty() {
            return None;
        }
        Some(ClipPolygon { inflated })
    }

    /// Clip a polyline to this pre-inflated polygon. Returns the inside parts.
    pub fn clip_line(&self, line: &[V]) -> Vec<Vec<V>> {
        if line.len() < 2 {
            return Vec::new();
        }
        let mut clipper = Clipper64::new();
        let open: Paths64 = vec![to_i64(line)];
        clipper.add_open_subject(&open);
        clipper.add_clip(&self.inflated);
        let mut closed = Paths64::new();
        let mut open = Paths64::new();
        clipper.execute(ClipType::Intersection, FillRule::NonZero, &mut closed, Some(&mut open));
        open.into_iter()
            .map(|path| path.into_iter().map(from_pt64).collect::<Vec<V>>())
            .filter(|p| p.len() >= 2)
            .collect()
    }
}

fn to_i64(pts: &[V]) -> Path64 {
    pts.iter().map(|&p| to_pt64(p)).collect()
}

/// A polygon (CCW outer + CW holes, holes shorter than 3 vertices dropped)
/// as clipper paths. Checks orientation before cloning — `ensure_ccw`/
/// `ensure_cw` on an already-correctly-wound ring would clone for nothing.
fn poly_paths64(outer: &[V], holes: &[Vec<V>]) -> Paths64 {
    let mut paths: Paths64 = Vec::with_capacity(1 + holes.len());
    // to_i64 takes &[V]; build the quantized path directly, reversing only
    // when the winding is wrong (avoids a full Vec clone per ring).
    let outer_ccw: Vec<V> = if signed_area(outer) < 0.0 {
        outer.iter().rev().copied().collect()
    } else {
        outer.to_vec()
    };
    paths.push(to_i64(&outer_ccw));
    for h in holes {
        if h.len() < 3 {
            continue;
        }
        let h_cw: Vec<V> = if signed_area(h) > 0.0 {
            h.iter().rev().copied().collect()
        } else {
            h.clone()
        };
        paths.push(to_i64(&h_cw));
    }
    paths
}

pub fn clip_polyline_to_poly(line: &[V], outer: &[V], holes: &[Vec<V>]) -> Vec<Vec<V>> {
    clip_polyline_to_poly_inflated(line, outer, holes, INFLATE)
}

/// Like [`clip_polyline_to_poly`], but inflates the clip polygon by `inflate`
/// meters instead of the 0.1 mm boundary epsilon. Used for crossing ways,
/// whose center line may run exactly along the shared boundary of two road
/// areas: with only the boundary epsilon, the line clips to a part in one
/// area only and the markings on the other side of the crossing strip are
/// never generated. Inflating by (at least) the crossing half-width makes
/// every surface whose area the crossing strip overlaps produce its part;
/// the markings themselves are still clipped to the true rings afterwards.
pub fn clip_polyline_to_poly_inflated(line: &[V], outer: &[V], holes: &[Vec<V>], inflate: f64) -> Vec<Vec<V>> {
    if line.len() < 2 || outer.len() < 3 {
        return Vec::new();
    }
    let clip_paths: Paths64 = poly_paths64(outer, holes);

    // Inflate outer and holes alike: positive delta grows each ring's area
    // regardless of winding, which under NonZero fill means "outer boundary
    // inclusive, hole boundary exclusive" — the previous semantics.
    let mut off = ClipperOffset::new_default();
    off.add_paths(&clip_paths, JoinType::Round, EndType::Polygon);
    let mut inflated: Paths64 = Vec::new();
    off.execute(inflate * I64_SCALE, &mut inflated);
    if inflated.is_empty() {
        return Vec::new();
    }

    let mut clipper = Clipper64::new();
    let open: Paths64 = vec![to_i64(line)];
    clipper.add_open_subject(&open);
    clipper.add_clip(&inflated);
    let mut closed = Paths64::new();
    let mut open = Paths64::new();
    clipper.execute(ClipType::Intersection, FillRule::NonZero, &mut closed, Some(&mut open));

    open.into_iter()
        .map(|path| path.into_iter().map(from_pt64).collect::<Vec<V>>())
        .filter(|p| p.len() >= 2)
        .collect()
}

/// Boolean polygon operation (Difference / Intersection) of a subject
/// polygon (`outer` + `holes`) against pre-built clip paths.
/// Returns the resulting polygons as (outer, holes) pairs, grouped by
/// nesting (a result ring inside another becomes its hole).
fn boolean_op(
    outer: &[V],
    holes: &[Vec<V>],
    clip_paths: Paths64,
    clip_type: ClipType,
) -> Vec<(Vec<V>, Vec<Vec<V>>)> {
    if outer.len() < 3 {
        return Vec::new();
    }
    if clip_type == ClipType::Difference && clip_paths.is_empty() {
        return vec![(outer.to_vec(), holes.to_vec())];
    }
    let subject: Paths64 = poly_paths64(outer, holes);
    let mut clipper = Clipper64::new();
    clipper.add_subject(&subject);
    clipper.add_clip(&clip_paths);
    let mut result: Paths64 = Vec::new();
    clipper.execute(clip_type, FillRule::NonZero, &mut result, None);
    // group result rings into polygons by containment depth: even depth =
    // outer ring, odd depth = hole. This handles arbitrary nesting
    // (outer -> hole -> island -> hole-in-island -> ...) correctly, unlike
    // attaching only direct children of parentless rings which silently
    // drops islands inside holes.
    let mut rings: Vec<Vec<V>> = result
        .into_iter()
        .map(|p| p.into_iter().map(from_pt64).collect::<Vec<V>>())
        .filter(|r| r.len() >= 3)
        .collect();
    let parents = hole_parents(&rings);
    // Compute containment depth using the shared ring_depths (path-memoized,
    // cycle-guarded) instead of a per-ring parent-chain walk.
    let depth = ring_depths(&parents);
    let mut out: Vec<(Vec<V>, Vec<Vec<V>>)> = Vec::new();
    // slot_of[i] = position in `out` of the outer ring that ring i belongs to
    let mut slot_of: Vec<Option<usize>> = vec![None; rings.len()];
    // First pass: create outer rings (even depth) and record their slots.
    for i in 0..rings.len() {
        if depth[i] % 2 == 0 {
            slot_of[i] = Some(out.len());
            out.push((std::mem::take(&mut rings[i]), Vec::new()));
        }
    }
    // Second pass: attach holes (odd depth) to their nearest outer ancestor.
    for i in 0..rings.len() {
        if depth[i] % 2 == 1 {
            // Walk up to find the nearest even-depth ancestor.
            let mut p = parents[i];
            while let Some(pi) = p {
                if depth[pi] % 2 == 0 {
                    if let Some(slot) = slot_of[pi] {
                        out[slot].1.push(ensure_cw(std::mem::take(&mut rings[i])));
                    }
                    break;
                }
                p = parents[pi];
            }
        }
    }
    out
}

/// Subtract clip polygons (`clips`, closed rings) from a subject polygon
/// (`outer` + `holes`). Returns the resulting polygons as (outer, holes) pairs.
/// Used to cut footway/cycleway strips out of a vehicle road's extruded
/// surface where they connect without a crossing (the footway is on the
/// ground there, the estimated road geometry is not).
pub fn subtract_polys(outer: &[V], holes: &[Vec<V>], clips: &[Vec<V>]) -> Vec<(Vec<V>, Vec<Vec<V>>)> {
    let clip_paths: Paths64 = clips
        .iter()
        .filter(|c| c.len() >= 3)
        .map(|c| to_i64(&ensure_ccw(c.clone())))
        .collect();
    boolean_op(outer, holes, clip_paths, ClipType::Difference)
}

/// Subtract clip polygons (`clips`, each an outer ring + holes) from a
/// subject polygon (`outer` + `holes`). Unlike [`subtract_polys`], clip
/// polygons may carry holes: a subject part inside a clip hole is kept.
/// Used to cut area polygons out of a road's extruded surface — a road that
/// corresponds to no area must not generate surface inside an area.
///
/// Takes clip polygons by reference (`&[(&[V], &[Vec<V>])]`) so callers do
/// not need to clone area rings just to pass them as clips.
pub fn subtract_area_polys(
    outer: &[V],
    holes: &[Vec<V>],
    clips: &[(&[V], &[Vec<V>])],
) -> Vec<(Vec<V>, Vec<Vec<V>>)> {
    if outer.len() < 3 {
        return Vec::new();
    }
    if clips.is_empty() {
        return vec![(outer.to_vec(), holes.to_vec())];
    }
    let clip_paths: Paths64 = clips
        .iter()
        .filter(|(o, _)| o.len() >= 3)
        .flat_map(|(o, h)| poly_paths64(o, h))
        .collect();
    boolean_op(outer, holes, clip_paths, ClipType::Difference)
}

/// Intersect a polygon (`outer` + `holes`) with one clip polygon (closed
/// ring). Returns the resulting polygons as (outer, holes) pairs. Used to
/// split an area polygon along a chord (the clip ring is a half-plane).
pub fn intersect_poly(outer: &[V], holes: &[Vec<V>], clip: &[V]) -> Vec<(Vec<V>, Vec<Vec<V>>)> {
    let clip_paths: Paths64 = if clip.len() >= 3 {
        vec![to_i64(&ensure_ccw(clip.to_vec()))]
    } else {
        Vec::new()
    };
    boolean_op(outer, holes, clip_paths, ClipType::Intersection)
}

/// Keep only the vertices of a clipped `part` that lie on the original `line`
/// (within `eps`). Clipper2 can append clip-boundary vertices to an open
/// subject path that touches the ring at a vertex; those boundary-tailing
/// segments are not part of the line and would render as spurious geometry
/// (e.g. a dash across the road at the kerb).
pub fn project_to_line(part: &[V], line: &[V], eps: f64) -> Vec<V> {
    if line.len() < 2 {
        return part.to_vec();
    }
    part
        .iter()
        .copied()
        .filter(|&p| line.windows(2).any(|w| point_seg_dist(p, w[0], w[1]) <= eps))
        .collect()
}

/// Clip a polyline to a polygon, keeping only the FIRST inside run (in line
/// order): a marking that leaves the road geometry stops at the exit and is
/// not drawn again where the line would re-enter the geometry. Returns None
/// when no part lies inside.
pub fn clip_polyline_to_poly_first(line: &[V], outer: &[V], holes: &[Vec<V>]) -> Option<Vec<V>> {
    let mut parts = clip_polyline_to_poly(line, outer, holes);
    if parts.is_empty() {
        return None;
    }
    if parts.len() == 1 {
        return parts.pop();
    }
    // keep only the first part in line order. The key (arc-length position
    // of each part) is O(|part| * |line|) to compute, so compute it once per
    // part and take the minimum (min_by keeps the earlier part on ties, as
    // the previous stable sort did).
    let arclengths = super::polyline::cumulative_arclengths(line);
    parts
        .into_iter()
        .map(|p| (super::polyline::first_pos_on_line(&p, line, &arclengths), p))
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, p)| p)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::signed_area;

    #[test]
    fn clip_first_returns_earliest_part_along_line() {
        // ring = rectangle with a rectangular bite [4,12]x[0,1] out of its
        // bottom edge. Both lines cross TWO disjoint inside regions; the
        // diagonal one does so in an order clipper does NOT emit in line
        // order (verified: parts come back as [13.08, 4.53]) — so this pins
        // the selection by arc-length position, not emission order.
        let ring = vec![
            V::new(0.0, 0.0),
            V::new(4.0, 0.0),
            V::new(4.0, 1.0),
            V::new(12.0, 1.0),
            V::new(12.0, 0.0),
            V::new(16.0, 0.0),
            V::new(16.0, 6.0),
            V::new(0.0, 6.0),
            V::new(0.0, 0.0),
        ];
        for line in [
            vec![V::new(-1.0, 0.5), V::new(17.0, 0.5)],
            vec![V::new(-1.0, -0.5), V::new(17.0, 1.5)],
        ] {
            let all = clip_polyline_to_poly(&line, &ring, &[]);
            assert_eq!(all.len(), 2, "line must clip to two parts: {all:?}");
            let arclengths = crate::geom::cumulative_arclengths(&line);
            let first = clip_polyline_to_poly_first(&line, &ring, &[]).unwrap();
            let pos = crate::geom::first_pos_on_line(&first, &line, &arclengths);
            let min_pos = all
                .iter()
                .map(|p| crate::geom::first_pos_on_line(p, &line, &arclengths))
                .fold(f64::INFINITY, f64::min);
            assert!(
                (pos - min_pos).abs() < 1e-9,
                "returned part at {pos} but earliest part at {min_pos}"
            );
        }
    }

    #[test]
    fn project_to_line_drops_boundary_artifacts() {
        // a clipped part of the x-axis line, with a clipper-appended boundary
        // vertex off the line (as happens when the subject touches the ring
        // at a vertex): the off-line vertex must be dropped
        let line = vec![V::new(0.0, 0.0), V::new(10.0, 0.0)];
        let part = vec![V::new(2.0, 0.0), V::new(8.0, 0.0), V::new(8.0, 1.0)];
        let p = project_to_line(&part, &line, 1e-4);
        assert_eq!(p, vec![V::new(2.0, 0.0), V::new(8.0, 0.0)]);
        // intersection points on the line are kept
        let part = vec![V::new(2.0, 0.0), V::new(5.0, 1e-6), V::new(8.0, 0.0)];
        let p = project_to_line(&part, &line, 1e-4);
        assert_eq!(p.len(), 3);
    }


    // Output is quantized to 1e-8 m and boundary crossings shift by the
    // 1e-4 m inflation epsilon, so compare with a 1e-3 tolerance.
    const EPS: f64 = 1e-3;

    fn square() -> Vec<V> {
        vec![
            V::new(0.0, 0.0),
            V::new(10.0, 0.0),
            V::new(10.0, 10.0),
            V::new(0.0, 10.0),
            V::new(0.0, 0.0),
        ]
    }

    #[test]
    fn clip_line() {
        let sq = square();
        let line = vec![V::new(-5.0, 5.0), V::new(15.0, 5.0)];
        let parts = clip_polyline_to_poly(&line, &sq, &[]);
        assert_eq!(parts.len(), 1);
        assert!((parts[0][0].x - 0.0).abs() < EPS);
        assert!((parts[0].last().unwrap().x - 10.0).abs() < EPS);

        // a diagonal through two corners (vertex pass-through): one part
        let line2 = vec![V::new(-5.0, -5.0), V::new(15.0, 15.0)];
        let parts2 = clip_polyline_to_poly(&line2, &sq, &[]);
        assert_eq!(parts2.len(), 1);
        assert!((parts2[0][0].x - 0.0).abs() < EPS && (parts2[0].last().unwrap().x - 10.0).abs() < EPS);

        // line fully outside -> nothing
        let line3 = vec![V::new(-5.0, 15.0), V::new(15.0, 15.0)];
        assert!(clip_polyline_to_poly(&line3, &sq, &[]).is_empty());

        // with a hole: the middle part through the hole is removed
        let hole = vec![
            V::new(4.0, 4.0),
            V::new(4.0, 6.0),
            V::new(6.0, 6.0),
            V::new(6.0, 4.0),
            V::new(4.0, 4.0),
        ];
        let line4 = vec![V::new(-5.0, 5.0), V::new(15.0, 5.0)];
        let parts4 = clip_polyline_to_poly(&line4, &sq, &[hole]);
        assert_eq!(parts4.len(), 2);
    }

    #[test]
    fn clip_boundary_collinear_kept() {
        // a segment running exactly along a boundary edge counts as inside
        let sq = square();
        let line = vec![V::new(-2.0, 0.0), V::new(5.0, 0.0), V::new(12.0, 0.0)];
        let parts = clip_polyline_to_poly(&line, &sq, &[]);
        assert_eq!(parts.len(), 1);
        assert!((parts[0][0].x - 0.0).abs() < EPS);
        assert!((parts[0].last().unwrap().x - 10.0).abs() < EPS);
    }

    #[test]
    fn subtract_strip_cuts_notch() {
        // 10x4 road ring, cut by a 2-wide vertical strip crossing it:
        // result is two rectangles (left and right of the strip)
        let road = vec![
            V::new(0.0, 0.0),
            V::new(10.0, 0.0),
            V::new(10.0, 4.0),
            V::new(0.0, 4.0),
        ];
        let strip = vec![
            V::new(4.0, -1.0),
            V::new(6.0, -1.0),
            V::new(6.0, 5.0),
            V::new(4.0, 5.0),
        ];
        let out = subtract_polys(&road, &[], &[strip]);
        let total: f64 = out.iter().map(|(r, _)| signed_area(r).abs()).sum();
        assert_eq!(out.len(), 2, "expected two pieces, got {}", out.len());
        assert!((total - (10.0 * 4.0 - 2.0 * 4.0)).abs() < 1e-6, "area {total}");
        // no clips -> unchanged
        let out = subtract_polys(&road, &[], &[]);
        assert_eq!(out.len(), 1);
        assert!((signed_area(&out[0].0).abs() - 40.0).abs() < 1e-9);
        // full cover -> empty
        let big = vec![
            V::new(-5.0, -5.0),
            V::new(15.0, -5.0),
            V::new(15.0, 15.0),
            V::new(-5.0, 15.0),
        ];
        assert!(subtract_polys(&road, &[], &[big]).is_empty());
    }

    #[test]
    fn first_part_stops_at_first_exit() {
        // U-shaped polygon (open at the top): a horizontal line through both
        // arms leaves the geometry between them and re-enters the other arm
        let u = vec![
            V::new(0.0, 0.0),
            V::new(10.0, 0.0),
            V::new(10.0, 10.0),
            V::new(7.0, 10.0),
            V::new(7.0, 3.0),
            V::new(3.0, 3.0),
            V::new(3.0, 10.0),
            V::new(0.0, 10.0),
            V::new(0.0, 0.0),
        ];
        let line = vec![V::new(-1.0, 6.0), V::new(11.0, 6.0)];
        let parts = clip_polyline_to_poly(&line, &u, &[]);
        assert_eq!(parts.len(), 2, "line crosses both arms: two inside runs");
        // keeping only the first run: the marking stops at the first exit and
        // does not continue into the re-entered arm
        let first = clip_polyline_to_poly_first(&line, &u, &[]);
        assert!(first.is_some(), "re-entered part must be dropped");
        let first = first.unwrap();
        assert!(first[0].x < 3.0 && first.last().unwrap().x <= 3.0 + EPS);
        // a line that stays inside is unaffected
        let inside = vec![V::new(1.0, 1.0), V::new(9.0, 1.0)];
        assert!(clip_polyline_to_poly_first(&inside, &u, &[]).is_some());
    }

    #[test]
    fn clip_multi_segment_line() {
        // zigzag entering at (0,5), corner at (5,5), exiting at (5,10):
        // one continuous part of length 10, interior vertex preserved
        let sq = square();
        let line = vec![
            V::new(-5.0, 5.0),
            V::new(5.0, 5.0),
            V::new(5.0, 15.0),
        ];
        let parts = clip_polyline_to_poly(&line, &sq, &[]);
        assert_eq!(parts.len(), 1);
        let total: f64 = parts[0]
            .windows(2)
            .map(|w| (w[1].x - w[0].x).hypot(w[1].y - w[0].y))
            .sum();
        assert!((total - 10.0).abs() < EPS, "total {total}");
        assert!(parts[0].iter().any(|p| (p.x - 5.0).abs() < EPS && (p.y - 5.0).abs() < EPS));
    }
}
