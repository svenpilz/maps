# SPECS — current state

Note: Keep brief and precise, compact and easy to read.

2D map renderer for OpenStreetMap data. One Rust crate (`maps`): a bevy 0.18
GUI app for native desktop and web/WASM32, plus the headless tool `mapstool`
(load .osm.pbf, process tiles, print stats / export SVG).

## Pipeline
`.osm.pbf` -> `OsmData` (only renderable objects kept) -> `TileIndex` over a
1 km tile grid -> per-tile `process_tile` on demand (rayon-parallel on
native, inline on WASM) -> shapes (`Poly`/`Quads`/`Point`, tile-local meters)
-> bevy meshes with a WGSL pattern shader (GUI), software rasterizer / SVG
(headless).

Coordinates: web-mercator scaled to ground meters at the dataset center
latitude; y not flipped. All metric OSM tags are ground meters.

## Kept / excluded OSM objects
Loading is two-pass (PBF order is nodes, ways, relations): pass 1 collects
the member way ids of every kept relation, pass 2 keeps a way when it is
itself renderable OR a relation member (multipolygon members are usually
untagged and would otherwise be gone before their relation is seen).
Ways: `highway`, `area:highway`, `building`, `landuse`, `leisure`, `natural`,
`amenity=parking`, `barrier=kerb|fence` (a closed polygon way carrying
`barrier=fence|kerb`, e.g. a cemetery fence, keeps its polygon AND renders
the line), `man_made=bridge`, area-forming `railway=platform`, closed
`road_marking=restriction` areas, and `railway=rail|tram|light_rail`
(tracks). Relations:
`type=multipolygon|boundary` with `area:highway`, `building`, `landuse`,
`leisure`, `natural`, `amenity=parking`, `railway=platform` or
`road_marking=restriction` — assembled into rings, inner rings become holes
(grouped by nesting depth; a hole ring is never emitted as a standalone
polygon too, so an annulus relation stays an annulus and does not overwrite
what is mapped inside the hole). `landuse=rail|railway` mapped as a bridge
(`man_made=bridge` or a `bridge` tag != no) is collected as a bridge
structure, not as a patterned rail yard.
Nodes: `highway=street_lamp|traffic_signals`, `natural=tree`,
`barrier=bollard`, `man_made=manhole`, plus `crossing=*` nodes (explicit
crossing nodes — see Crossings). Excluded: all-negative `level`/`layer`,
`indoor` != no,
`highway=platform` / `area:highway=platform` (public-transport platforms;
`railway=platform` areas are rendered instead).
Separately, `type=boundary` + `boundary=administrative` relations go to
`OsmData::boundaries` (their member ways are kept too, via pass 1) — used only
for the overview-map outlines, not processed into tiles.
`OsmData::bounds` is measured over kept renderable objects only (kept ways +
tagged point nodes), NOT over all file nodes: dropped objects (e.g. power
lines crossing the extract) can extend far beyond the mapped area.

## Per-tile processing
1. Collect: `area:highway` rings (way or multipolygon, with holes),
   `railway=platform` area rings, `highway` road polylines,
   building/landuse/leisure/parking/bridge polygons, kerb and fence lines,
   crossing ways, `road_marking=restriction` area polygons; point nodes
   come from the tile index.
2. Link: a road links to an area when a vertex is inside and both share the
   OSM `layer`; corresponding = same class. The longest corresponding road
   inside an area defines its center-line.
3. Surface: area roads use the area polygon; other roads are extruded along
   the polyline. An `area:highway` polygon without its own `surface` tag
   inherits it from a same-class crossing way that shares more ring nodes
   than the best corresponding road (a footway area at a crossing takes the
   crossing's surface), else from the best corresponding highway;
   the polyline — `width` tag, else lanes x lane width plus one lane-line
   width per divider between them, else per-class default
   (Germany, `defaults.rs`; country detected from dataset bounds). Vehicle
   roads connected to a footway/cycleway way without an explicit crossing
   node are clipped along that strip (see Crossings).
4. Emit shapes, sorted by (OSM `layer` x 1000, layer z). Within one key the
   insertion order is kept: estimated (extruded) surfaces are emitted before
   all `area:highway` polygons — vehicle road surfaces first, then
   footway/cycleway strips, then the areas (big areas first so small strips
   stay on top of junction decks; traffic islands last). `area:highway=prohibited`
   areas emit no polygon — they are restriction markings (see above), emitted
   after the areas on the LaneDivider layer.

Lanes: center-line resampled at 1 m; on areas the width profile is ray-cast
to the boundary, median-filtered, percentile-clamped, smoothed (constant
over junction areas). Lane strips are individual objects. Dividers: dashed
within a direction with >1 lane, solid between directions. Turn arrows
(Zeichen 297 Richtungspfeile) from `turn:lanes*`, drawn 15% smaller than the
standard glyph so they fit narrow (squeezed) lanes: `through` straight,
`slight_*` a 45° bent arrow, `left`/`right` a 90° bend, `sharp_*` a 135°
bend, `merge_to_*` a single 45° diagonal straight arrow
(Verschwenkungspfeil, Zeichen 297.1), `reverse` a U-turn arrow. Bent arrows
curve smoothly — the shaft runs into a sampled circular arc (no kink at the
corner), the head sits at the arc's end. Any `;​`-combination of more than
one direction is ONE branching arrow, never side-by-side arrows that partly
overlap: with `through` (`through;left`, ...) it is a straight shaft +
straight head plus one 45° diagonal branch per other direction (Zeichen
214-10, "Geradeaus oder links"); without `through` (`left;right`,
`right;left`) the shaft forks into one 45° branch with a head per direction.
Each branch leaves the shaft below the head base (further from the top) so
the heads stay separate and the branch stays inside the lane instead of
being cropped at the road edge. Markings are assumed when there is no
`lane_markings=*` tag but explicit `lanes`/`turn:lanes` are mapped
(`lane_markings=yes`); only an explicit `lane_markings=no` disables them;
none in junctions. For an `area:highway` polygon the area's own
`lanes*`/`turn:lanes*`/`lane_markings` tags override the corresponding
road's. All clipped to the road surface — a marking that leaves the road
geometry stops at the exit and is not drawn again where its line would
re-enter (dividers and stop lines keep only the first inside run of the
clipped polyline) — hidden under other same-`layer` areas and under
connected footway/cycleway strips. Lane count from
`lanes:forward/backward`/`lanes`/`turn:lanes`, else class default; oneway
(`oneway`, roundabout, motorway default) folds all lanes one way.

Restriction markings: `road_marking=restriction` areas (ways and
multipolygon relations, holes supported) and `area:highway=prohibited` areas
render as marking quads clipped to the area polygon — no filled polygon, the
ground shows between the lines. The `pattern` tag selects the marking:
`stripes` (default, also for plain `prohibited`) is a 45° diagonal hatch
(Sperrfläche, 0.3 m stripes on a 0.6 m period), `zigzag` is zigzag lines
along the polygon's long axis. Color from the `colour` tag, else marking
white. Each marking additionally gets a white outline (lane-line width)
along the boundary edges that are NOT connected to another restriction
polygon (an edge shared with another `road_marking=restriction` /
`area:highway=prohibited` polygon gets no line between the two). Emitted on
the LaneDivider layer, so above all road surfaces.

Crossings: `footway|cycleway|path=crossing` ways (a `crossing=*` tag on a
footway/cycleway/path way also marks it as a crossing), rendered only when
mapped (`crossing:markings`, or `crossing=zebra|marked`): zebra stripes or edge
lines (dashed/solid), clipped kerb-to-kerb to vehicle road surfaces. The
only markings inside junctions. The crossing line is clipped to each vehicle
surface with the ring inflated by the crossing half-width plus 0.25 m (the
surface bbox prefilter uses the same inflation), so a crossing running along the shared
boundary of two vehicle areas still gets both edge lines (each on the surface
that contains it); the markings themselves are clipped to the true rings.
Like dividers and stop lines, a crossing keeps only the FIRST clipped part
per surface (by position along the line): a marking that leaves the road
geometry stops at the first border intersection and is not drawn again
where its line would re-enter. The kerb-to-kerb extension of the clipped
line (following the end tangents out to the ring) is applied only when BOTH
end nodes of the crossing way have contact to the road geometry border
(within 0.3 m of a vehicle road surface's outline) — otherwise the markings
stop where the surface ends — and an extension whose segment would leave the
ring (e.g. a chord across a corner when the end node is already on the
border) is skipped, so the markings stop at the first border intersection.
Where two vehicle surfaces overlap (e.g. a junction deck over an extruded
road), area surfaces are processed first and each marking renders only once:
a quad duplicating an already-emitted one on the same side of the crossing
(overlapping interval along the line) is dropped, so doubled dashes never
merge into a solid line. A crossing connected (shared node) to a
higher-rank crossing (footway over cycleway over path) has its markings
clipped off that crossing's strip — the footway crossing is what is on the
ground there. Crossings of the SAME marking type (both zebra or both
non-zebra) meeting at a node form a junction: each clips the other's
markings off its own strip, so inside the union of their strips no markings
render.

Area surface splits: when the corresponding roads of an `area:highway`
polygon without its own `surface` tag change their mapped `surface` along
the area (>= 2 distinct `surface` values), the polygon is split at each
shared node of two corresponding roads with different surfaces — along the
line through the node normal to the best road's tangent (half-plane
intersection, min piece area 0.5 m², max 8 pieces). Each piece renders with
its donor road's surface (the corresponding road running longest inside the
piece), falling back to the usual inheritance (own tags, same-class way
sharing nodes, best road) when the donor has no surface.

Vehicle roads connected to a footway/cycleway/path way at a node that is not
an explicit crossing node (no crossing way through it, no `crossing` node
tag) are clipped along the connected strip: the strip is cut out of the
road's extruded surface polygon, and the road's lane/stop-line quads are
dropped over it. With no crossing, the footway is what is on the ground.

Signals: one stop line per `highway=traffic_signals` node on a VEHICLE road
(a signal node on a cycleway/footway alone renders no stop line) — normal
to the averaged road tangent, kerb-to-kerb, or along
the common boundary of two or more areas through the node (>= 2 distinct
areas, at least one `junction=yes`, all vehicle-class — e.g. the shared edge
of two junction areas; the line follows the directly reachable boundary
edges through the node); on bidirectional
roads only the signaled direction (`traffic_signals:direction`), on oneway
the full width. Kerb-to-kerb extent: the line through the node is clipped to
the union of the signaled surface polygons (intervals along the normal merged
with a 0.25 m gap for shared-boundary slivers), taking the run containing
the node — so the bar spans the full width even where the road narrows;
fallback: rays to the surface outline, then half the tagged width.
Stop-line quads are built as a ribbon with shared vertices
at the joints (parallelograms at bends, no gaps), subdivided into <= 0.5 m
pieces for the per-quad clipping tests.

Kerbs share vertices with area rings and inherit the area's `layer` when they
have none. Fences render as 3 nested ribbons with a normal-direction
gradient (width fractions 1.0/0.62/0.32 at alphas 0.35/0.65/1.0, soft wide
edge to opaque dark core) so they read as separators.

Tracks: `railway=rail|tram|light_rail` render two rail lines at +/- gauge/2
on the RailLine layer (above all road markings, from zoom 15). Outside road
geometry they additionally get a ballast bed polygon and (rail only)
crossties every 0.6 m on the Rail layer, rendered before buildings, below
road surfaces. A track is "in road" when > 50% of its resampled (2 m)
centerline lies inside a vehicle road surface of the same OSM layer — then
only the rail lines render (no ballast, no crossties).

Leisure facilities mapped on top of an `area:highway` polygon
(`leisure=pitch|track|sports_centre|playground|dog_park|golf_course|stadium`,
incl. multipolygon relations — a running track relation renders as an
annulus above the road) go to the LeisureOnRoad layer (z between
RoadSurface and Lane), not onto the ground.

## Layers, styles, LOD
z order: Landuse < Leisure < Rail < RoadSurface < LeisureOnRoad < Building
< Lane < LaneDivider < Crossing < StopLine < RailLine < Kerb < Fence <
Point (point features always draw after the street features of their OSM
layer — trees after kerbs). RailLine is above all road markings; the Rail
layer (ballast bed, crossties) renders before buildings, below road surfaces at
grade crossings.
Visible from
zoom: landuse/leisure >= 10, building >= 14, rail/railline >= 15,
all road markings (lane/divider/crossing/stop line) >= 16, points > 17 (not
rendered from zoom 17 and below), line features kerb/fence (including closed
lines that are not an area) >= 18 — below 18 only solid colors, no patterns
and no lines. Per-shape LOD within a layer via
`Shape::min_zoom` / `Shape::max_zoom`: `area:highway=traffic_island|footway|cycleway|path|service`
polygons render from zoom 15 on, `railway=platform` areas from zoom 14.5,
`highway=track` (way surfaces and `area:highway=track` areas) from zoom 14,
`building=roof` from zoom 14.5 and shelters (`building=shelter` /
`amenity=shelter`) from zoom 15 (`area_min_zoom` / `road_min_zoom` /
`building_min_zoom`), and
`landuse=residential|retail|commercial` polygons are emitted twice — normal
color from zoom 14 on, plus a twin in `LANDUSE_RESIDENTIAL_LOW_ZOOM` (the
average of the residential and building grays, so the zoom-14 switch is a
mild shift) visible only below zoom 14, where buildings are hidden and the
ground simulates the built-up area from afar. Shader
surface patterns (asphalt, paving stone, sett, grass, scrub, rail bed) plus
the tree-canopy gradient on point features
above zoom 18 with full detail from zoom 20 (sett and paving stone, whose
thin joints/gaps alias earliest, from zoom 22); between 18 and the ramp end
the pattern is blended toward its static average color
(`pattern_detail(zoom, pattern)`, uniform `lod` in the pattern shader),
and at zoom 18 and below solid colors only — the pattern's static average
color (`Pattern::avg_factor`, mirrored in the WGSL shader), so high-frequency
pattern features neither alias nor flicker on camera moves at smaller zooms
and the pattern/solid switch is seamless. Buildings overlapping a
road surface render transparent. `surface` / `surface:colour` drive
pattern/color per object. `concrete` and `concrete:plates` render like
asphalt (same pattern) with a brighter concrete base color. The sett and
paving-stone pattern cells are 25% larger than the base stone sizes, and
were enlarged by another 25% (setts 0.390625 m, plates 0.78125 m; base
stones 0.25 m / 0.5 m). Asphalt is a dark gray (0.32); the sett pattern is
brighter than before but its average stays below asphalt's, so sett still
renders slightly darker than asphalt. `leisure=garden`
like `landuse=grass`, and `natural=scrub`
is rendered as ground darker than and with more contrast than
`landuse=grass` (scrub pattern). An `area:highway=traffic_island` with a
`landuse=*` tag uses that landuse as its surface. `landuse=railway`
(`landuse=rail`) renders with the rail-bed shader pattern (gravel/scrub/dirt
mix, base color a dirt brown — darker and browner than sand, still clearly
lighter than road asphalt) —
except when mapped as a bridge (`man_made=bridge` / `bridge` tag), which
renders as a regular bridge structure. A `cycleway` area with no
surface tag and no corresponding cycleway way renders as a plain paved
(pedestrian-gray) patch, not in the red on-road cycle-lane color.
`man_made=manhole` nodes render as Point-layer dots (dark gray cast iron,
radius 0.3 m — typical German NW 600 covers per DIN EN 124; an explicit
`diameter`/`width` tag wins, clamped to 0.2..1.0 m). `natural=tree` points
carry the tree-canopy shader pattern: a radial gradient over the point's
unit disk (bright sunlit center, shaded rim, leaf noise) to simulate the
canopy — point meshes store unit-disk UVs (0 at the center, 1 on the rim),
and the pattern's static average (near the flat base green) is the solid
stand-in for low zoom / software renderers. `leisure=sports_centre` without a
`surface` tag renders like `landuse=residential` (building-gray — usually
an indoor facility, not a tartan ground); with a `surface` tag it keeps the
tartan default like `leisure=track`.

## App
Pan: left mouse / cursor keys / one-finger drag. Zoom: wheel toward cursor,
+/- keys, pinch. Rotate: right-mouse around cursor, two-finger twist. Visible
tiles are processed on demand; render-on-change. Input file: CLI arg (native)
or drag&drop (native and WASM). Closing the window (or Esc) exits the
process immediately — no teardown delay.
Without `--center`/`--zoom` the view starts at the dataset center at zoom 19.
While an OSM file is being read, a spinner shows at the center of the
window (`MapState.loading`).

Overview map (lower-right corner, `app::overview`): a second camera with a
small viewport renders `type=boundary` + `boundary=administrative` relations
(kept separately in `OsmData::boundaries`, member ways kept via the loader's
pass 1) as outlines over the dataset bounds (the overview is never zoomed —
it always fits the whole dataset) — thicker/darker for
`admin_level` <= 6. On top, a transparent rectangle marks the current
viewport (size `viewport_px / ppm`, rotated with the map; while its longest
edge is below 90% of the orange circle's diameter — the circle is 10% of the
minimap — an orange circle with a smaller blue center circle (25% radius) is
drawn instead — orange annulus); dragging inside the minimap pans the main
view (the grabbed world
point stays under the cursor). In the upper-right corner, a compass camera
shows a needle (red north half) on a white circle over a transparent background —
both overlay cameras blit with alpha blending and no target clear, so no
rectangular background is painted — pointing to screen-north (rotated by
`-cam.rot`); clicking it resets the rotation to north-up. Drags starting on
the minimap/compass are suppressed in the main pan/rotate handler
(`CursorState::suppress`).

Driving mode (`app::drive`): toggled with a car symbol in a small button
directly left of the compass. Activating places a small car (~1.9 x 0.95 m) on
the nearest vehicle road surface to the screen center. While active, a
navigation overlay left of the overview map shows the speed (km/h) and the
name(s) of the road geometry under the car — for junction decks (area
surfaces) the names of ALL linked highways. The map camera follows the car
and rotates so the car's front faces the top of the screen; the cursor keys
drive the car (up/down throttle/brake, left/right steer) instead of panning
the map. The car drives freely but is clamped to the drivable surfaces: a
`DriveIndex` spatial index (uniform 25 m grid over the emitted per-tile
geometry, fed from `ProcessedTile::road_surfaces` and the collision shapes as
tiles are processed) provides single-cell lookups per frame. `RoadSurface`
carries the linked highway `names` (the road's own `name`, or all
corresponding roads' names for an area — RoadSurface -> Area ->
corresponding roads). The car stays on its OSM `layer`: surfaces of other
layers are drivable only when the car steps across their shared edge (layer
change along a connected road, e.g. onto a bridge deck), never through
overlapping ones (passing under a bridge keeps the lower layer). Collision
targets of the car's layer: building polygons (except those overlapping a
same-layer road surface — rendered transparent over the road), tree/lamp/
bollard point circles (a tree standing on a road surface is ignored; manholes
are flat and skipped), and fence segments. Point features carry an emitted
`PointKind` (lamp/tree/bollard/manhole) on `ShapeKind::Point`, so the driving
index matches on the type, not on the render style. Kerbs are NOT collision
targets (cars pass kerbs; the surface clamp keeps the car on the asphalt).

## Tests
Inline unit tests. `tests/scenes.rs` are generic integration tests that need
no data file: each test stubs a minimal in-memory `OsmData` with
`tests/common/mod.rs` (`Scene`, nodes placed in ground meters around a fixed
scene origin) reproducing the geometry of a reported bug, plus a minimal
in-memory PBF writer (`Pbf`) that feeds the loader tests through
`load_pbf_bytes`. Run with `env -u LD_LIBRARY_PATH cargo test
--no-default-features` (core only, no bevy). The Berlin extract in
`~/Downloads` is only needed for scratch experiments with `mapstool`.
