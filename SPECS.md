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

Tiling: objects are fanned out by their REACH-INFLATED bbox (node bbox +
`process::tags::way_reach`/`rel_reach` — how far derived geometry such as
extruded surfaces, crossing strips and ribbons can extend beyond the nodes),
so a tile collects every object whose derived geometry can enter it. At emit
time every shape and road surface is clipped to the tile rect + 0.02 m
overlap (`process::tileclip`): boundary-crossing objects render as disjoint
per-tile pieces (no double rendering, no hairline seams); polygons are
clipped via the clipper, convex marking quads via Sutherland–Hodgman +
fan triangulation, points pass through when their center is inside. Point
features are indexed by home tile only and are not clipped (their disk may
overhang by its radius).

Coordinates: web-mercator scaled to ground meters at the dataset center
latitude; y not flipped. All metric OSM tags are ground meters.

## Kept / excluded OSM objects
Loading is two-pass (PBF order is nodes, ways, relations): pass 1 collects
the member way ids of every kept relation, pass 2 keeps a way when it is
itself renderable OR a relation member (multipolygon members are usually
untagged and would otherwise be gone before their relation is seen).
Ways: `highway`, `area:highway`, `building`, `landuse`, `leisure`,
`natural`, `amenity=parking|fountain`, `place=square` **with an explicit `surface` tag**
(without one the square is ignored entirely — a named place boundary, not a
mapped ground surface; rendering it as paved ground overpaints whatever is
mapped inside it, e.g. landuse=grass way/552484177 inside place=square
way/574290095; a way carrying other renderable tags besides an unsurfaced
place=square is kept via those tags and renders as them),
`barrier=kerb|fence` (a closed polygon way
carrying `barrier=fence|kerb`, e.g. a cemetery fence, keeps its polygon AND
renders the line), `man_made=bridge`, area-forming `railway=platform`, closed
`road_marking=restriction` areas, and `railway=rail|tram|light_rail`
(tracks). Relations:
`type=multipolygon|boundary` with `area:highway`, `building`, `landuse`,
`leisure`, `natural`, `amenity=parking|fountain`, `place=square` (again only with an
explicit `surface`), `railway=platform` or
`road_marking=restriction` — assembled into rings, inner rings become holes
(grouped by nesting depth; a hole ring is never emitted as a standalone
polygon too, so an annulus relation stays an annulus and does not overwrite
what is mapped inside the hole). `landuse=rail|railway` mapped as a bridge
(`man_made=bridge` or a `bridge` tag != no) is collected as a bridge
structure, not as a patterned rail yard.
Nodes: `highway=street_lamp|traffic_signals`, `natural=tree`,
`barrier=bollard`, `man_made=manhole`, plus `crossing=*` nodes (explicit
crossing nodes — see Crossings). Excluded: all-negative `level`,
`indoor` != no, an all-negative `layer` on NON-road objects,
`highway=platform` / `area:highway=platform` (public-transport platforms;
`railway=platform` areas are rendered instead).
Roads (`highway` / `area:highway` ways and relations) KEEP an all-negative
`layer` — tunnels: they are emitted in full at their (lowest) z_off (the
drive/occlusion indexes need the geometry), but the APP hides every
negative-z_off shape entity unless the occlusion baseline is on the same
negative layer — tunnels are covered and must not render from the top. In
explore/iso-drive mode, following a road into a tunnel (connected portal
node) puts the baseline on the tunnel's layer: its shapes render and the
cover above dims like a bridge (see App). The headless rasterizer/SVG export
keep rendering tunnels (inspection tools; they have no occlusion mode).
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
2. Link: a road links to an area when it geometrically touches it (shared
   node or vertex inside) and both share the OSM `layer`. Linking is
   class-agnostic and many-to-many — a highway can be linked to multiple
   areas, and class never prevents a link. Before/after bridges the layer
   rule is relaxed: a road also links across layers when the area overlaps
   a `man_made=bridge` polygon on the road's own layer AND road and area
   share at least one vertex — across layers the road must be connected to
   the area, not merely pass over it (a bridge overlaying a motorway deck
   without shared vertices does not link). Corresponding = linked +
   same class + same layer; only corresponding roads define an area's
   center-line, lanes and surface properties. The longest corresponding road
   inside an area defines its center-line. Within a Normal-markings deck
   EVERY ungrouped corresponding road renders its own markings along its own
   centerline clipped to the deck (grouped roads via their group) — a deck
   covering consecutive ways of one road keeps each way's lane count and
   turn:lanes (reported bug: way/288681010, a ramp widening from 2 to 3
   lanes whose 3-lane segment's arrows were dropped when only the best road
   rendered). Non-best roads must run >= 1 m inside the deck (MIN_RUN_LEN),
   not merely touch its boundary.
3. Surface: area roads use the area polygon; other roads are extruded along
   the polyline. A CLOSED polyline (a roundabout mapped as a closed way)
   extrudes to a band (outer ring + inner hole), not a filled disk, so
   whatever lies inside the loop stays visible; a road whose centerline is
   fully covered by same-layer/linked areas emits no estimated geometry at
   all (closed-ring coverage is measured by arclength intervals, with a
   fully-inside loop counting its whole length). An `area:highway` polygon
   without its own `surface` tag inherits it from a same-class crossing way
   that shares more ring nodes than the best corresponding road (a footway
   area at a crossing takes the crossing's surface), else from the best
   corresponding highway;
   the polyline — `width` tag, else lanes x lane width plus one lane-line
   width per divider between them, else per-class default
   (Germany, `defaults.rs`; country detected from dataset bounds). Vehicle
   roads connected to a footway/cycleway way without an explicit crossing
   node are clipped along that strip (see Crossings). Extruded surfaces are
   also clipped by area polygons: every same-layer area, plus areas on other
   layers the road is linked to (before/after-bridge links) — a road must
   never generate estimated geometry inside an area it is linked to; its
   estimated geometry stops at the area boundary. A road fully covered by
   its linked areas emits no estimated geometry at all. An area holding
   highways at multiple layers (cross-layer links) is rendered for those
   layers too: one deck copy per linked layer, clipped to the area's
   overlap with the `man_made=bridge` polygon at that layer. The copy
   regions are SUBTRACTED from the area's own-layer deck (the remainder is
   the difference of the same polygons the copy is the intersection of, so
   cut vertices are bit-identical and the two fit together without gaps) —
   deck and copy carry the same source nodes, and must not overlap, or the
   iso drive mode's connected-layer transition would drop the car from the copy
   onto the own-layer deck anywhere in the overlap (e.g. mid-bridge over a
   motorway passing below). When the copies cover the whole area the
   remainder is empty and the own-layer deck emits NOTHING (consumers key
   off the presence of layer copies, not of remainder pieces — an empty
   remainder must never fall back to the full polygon). Same-layer roads clip against the own-layer
   remainder (a road passing through a copy region keeps its estimated
   geometry there); cross-layer linked roads clip against the full area
   polygon (areas on other
   layers, e.g. a bridge deck over the road, otherwise do not clip).
4. Emit shapes, sorted by (OSM `layer` x 1000, layer z). Within one key the
   insertion order is kept: estimated (extruded) surfaces are emitted before
   all `area:highway` polygons — vehicle road surfaces first, then
   footway/cycleway strips, then the areas (big areas first so small strips
   stay on top of junction decks; traffic islands last). `area:highway=prohibited`
   areas emit no polygon — they are restriction markings (see above), emitted
   after the areas on the LaneDivider layer. Ground polygons on the Landuse
   layer (landuse, natural, parking, places — surfaced squares only; bridges
   keep their own first position) are emitted BIG FIRST across all kinds, so
   smaller, more specific polygons draw on top of the larger ones containing
   them (a grass patch inside a `place=square`, a square inside a residential
   area) — both containment directions occur in real data, so no fixed
   per-kind order is correct; equal areas keep the collection order. Leisure
   polygons keep their own layers (Leisure/LeisureOnRoad sit above Landuse in
   the z order, so insertion order across layers never matters).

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
none in junctions. Junction decks (an `area:highway` polygon whose
corresponding highways run through it in DIFFERENT directions — classified
by the tangent at the arc-length midpoint of each corresponding road's
clipped centerline, 30° tolerance; ways of one street, equal name/ref,
always count as one direction even when the street bends inside the deck,
except opposite oneway directions which stay separate) render no lane
markings inside, only lane strips. Exception —
the special link junction: exactly two opposite-direction oneway
`dual_carriageway=yes` groups of the same class connected within one deck
(reported bug: way/1116377486). There markings continue PER DIRECTION
through the junction along each direction's own centerline at the road's
own resolved width (constant inside the deck — ray-casting against the
junction polygon would spread the lanes all over it), and link junctions
don't break road groups: a group's combined-centerline markings continue
through the deck with continuous dash phase and arrow spacing. The
connecting link road (`highway=*_link`, a different class) is not
corresponding and gets no markings. For an `area:highway` polygon the area's own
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

Area surface splits: when the surface of an `area:highway` polygon's OWN
corresponding highway changes along the area — the best corresponding road
plus the ways sharing its `name`/`ref` tag, with >= 2 distinct mapped
`surface` values among them — the polygon is split at each node shared by two
same-street ways with different surfaces, along the line through the node
normal to the best road's tangent (half-plane intersection, min piece area
0.5 m², max 8 pieces). Surface differences between DIFFERENT linked highways
(e.g. crossing streets meeting at a junction area) never split the area — no
sub-polygons from foreign streets. Each piece renders with its donor road's
surface (the same-street road running longest inside the piece), falling back
to the usual inheritance (own tags, same-class way sharing nodes, best road)
when the donor has no surface.

Vehicle roads connected to a footway/cycleway/path way at a node that is not
an explicit crossing node (no crossing way through it, no `crossing` node
tag) are clipped along the connected strip: the strip is cut out of the
road's extruded surface polygon, and the road's lane/stop-line quads are
dropped over it. With no crossing, the footway is what is on the ground.

The same clipping applies to **different-layer connections** (a road
transitioning onto a bridge or into a tunnel at a shared node): the
lower-layer way's extruded surface is clipped against the higher-layer way's
extruded strip, so the generated geometry of connected ways (A→B→C) does not
overlap at the transition node B. Only the lower layer is clipped — clipping
both directions against each other's unclipped geometry can still leave an
overlap in the middle. This prevents false overlap detection downstream
(e.g. the occlusion-transparency feature dimming a bridge that is merely
connected to the road, not passing over it).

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
z order: Landuse < Leisure < Water < Rail < RoadSurface < LeisureOnRoad <
Fountain < Steps < Lane < LaneDivider < Crossing < StopLine < RailLine <
Kerb < Building < Fence < Point (point features always draw after the street features
of their OSM layer — trees after kerbs). Buildings draw above ALL road
layers within the same OSM layer, so a building covering a road (e.g. a
`tunnel=building_passage` at layer 0) hides the road surface, lane strips,
markings and kerbs completely (reported bug: way/130650325, the passage's
lane strips painted over the building). RailLine is above all road markings;
the Rail layer (ballast bed, crossties) renders before buildings, below road
surfaces at grade crossings. Water (`natural=water` areas) sits above all
ground polygons (landuse, leisure, natural, parking, places) so a pond stays
visible on the park grass or forest it lies in, but below the rail bed and
road surfaces — roads, bridges and fords stay on top of rivers. Fountains
(`amenity=fountain` areas) sit above ground and road surfaces so fountains
stay visible on the park grass or plaza paving they stand on, below
buildings and markings.
Visible from
zoom: landuse/leisure/water areas >= 10, building >= 14, fountains >= 14
(like buildings), rail/railline >= 15,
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
surface patterns (asphalt, paving stone, sett, pebblestone, grass, scrub, rail bed, water)
plus the tree-canopy gradient on point features
above zoom 18 with full detail from zoom 20 (sett, paving stone and
pebblestone, whose thin joints/gaps alias earliest, from zoom 22); between 18 and the ramp end
the pattern is blended toward its static average color
(`pattern_detail(zoom, pattern)`, uniform `lod` in the pattern shader),
and at zoom 18 and below solid colors only — the pattern's static average
color (`Pattern::avg_factor`, mirrored in the WGSL shader), so high-frequency
pattern features neither alias nor flicker on camera moves at smaller zooms
and the pattern/solid switch is seamless. Buildings are always opaque and
draw above same-layer roads (see the z order above): a building covering a
road hides it, including a `tunnel=building_passage` at layer 0 under its
building. Explore/iso-drive dims a covering shape only when it sits on a
strictly higher OSM layer than the followed baseline (a bridge over a road,
or the cover above a negative-layer tunnel being followed). `surface` / `surface:colour` drive
pattern/color per object. `surface=grass_paver` renders as `surface=grass`
(same pattern); `surface=pebblestone` has its own pattern (small round
pebbles with thin joints, cell 0.15625 m, static average 0.801 — between
sett and paving stone). `concrete` and `concrete:plates` render like
asphalt (same pattern) with a brighter concrete base color. Service-class
roads and areas (`highway=service`, `area:highway=service`, incl. parking
lots styled as service via linked aisles) render like normal roads — same
asphalt base (reported bug: the service deck way/1128022238 stood out
brighter than the adjacent tertiary deck way/1128022239); `highway=track`
keeps a light gray base. `surface=dirt`
and `surface=compacted` (and `surface=unpaved` / `surface=ground`, which render the same) render as unpaved ground: a dirt-brown base
(0.55, 0.45, 0.34) with the fine asphalt grain (the concrete idiom — own
base color, asphalt pattern); the explicit surface tag wins over the class
base color, so an unpaved footway/cycleway/track reads as earth, not
pavement. Ground polygons (landuse/leisure/natural/place) keep their own
styling — a `surface` tag there only selects a pattern. The sett and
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
renders as a regular bridge structure. `natural=water` areas render as water: a muted blue base with the water
shader pattern (three interfering wind-wave trains with stretched,
meandering crests plus patchy specular glints — a choppy surface, not
soft blobs; all zero-mean around the base color, so the solid low-zoom
stand-in is the base color itself); a `surface:colour` tag overrides the base color. LOD:
`water=river|canal|lake` areas render like landuse (no per-shape min zoom —
the Water layer threshold, zoom 10, governs); all other water (untagged
`natural=water`, ponds, basins) renders like the small
`area:highway` areas — from zoom 15 on (see `layers::water_min_zoom`), so
small water does not clutter zoomed-out views. Water areas render on the
Water layer — after all ground polygons (landuse, leisure, natural, parking,
places), below the rail bed and road surfaces. `amenity=fountain` areas
render as water too, but like buildings: they sit on the Fountain layer
(above landuse, leisure and road surfaces, below road markings and buildings
alike — buildings sit above the markings, fountains below both)
so they draw on top of the plaza paving or park grass they stand on, and
they appear from zoom 14 on (the Fountain layer threshold). Water is NOT
drivable in drive mode — water ground patches are excluded from the drive
index, so water is a barrier like unmapped ground. A `cycleway` area with no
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
While an OSM file is being read and until the first scene is ready, a loading
indicator shows at the center of the window (animated spinner on native,
static text in a rounded frame styled like the mode-button strip on WASM,
which has no multi-threading — there it shows from app start, since the
inline parse blocks the main thread and no frame could render between the
file drop and the end of the parse); a smaller tile-generation
indicator in the top-left corner shows on native only after the first scene is
ready, while tiles are generated (queued or still wanted for the current view
— driving-mode data like building obstacles is generated with the tiles), and
on WASM as the static three dots while tiles are queued. Both render through
their own pixel-space overlay camera (order 8, layer 8, topmost) so they stay
visible on top of the 3D props in iso mode.

Screenshot hotkeys (`app::shot`, all modes): **S** saves a screenshot of the
current view as `{yyyymmdd}_{hhmmss}_{lon},{lat}_{zoom}_{rotation}.png`
(UTC timestamp, center lon/lat at 5 decimals, zoom at 2, rotation in degrees
at 1) in the working directory, plus a TOML scene config with the same stem
(`.toml`) that reproduces the scene — window size, center, zoom, rotation,
mode, car position/heading (driving), night mode (driving scenes only —
ignored for standard/explore scenes, and the S hotkey writes the current
night state regardless of mode), overlays (see
`src/scene.rs`; parsed with the `toml`/`serde` crates, root keys are defaults
and each `[[scene]]` entry is one screenshot, so one file can configure
several; the OSM file is NOT stored in the config). Output images are
`.png`/`.jpg`/`.jpeg` (the `image` crate's png+jpeg features are enabled for
the app, so bevy's screenshot `save_to_disk` picks the encoder from the
file extension; other extensions are rejected at config parse). **O** toggles all UI
overlays (overview map, compass, mode buttons, nav panel, controls hint, FPS
counter, spinners, explore highlight outline) via the `OverlaysOn` resource,
which gates the overlay cameras in `drive`/`overview` and the highlight
outline in `occlude`; hidden overlays capture no clicks. The headless
screenshot mode `maps screenshot <config-file> <file.osm.pbf>` (native; the
OSM file comes from the command line, not the config) runs the app
automated: it pins the window scale factor to 1.0 (image size = configured
size exactly), applies each scene in turn once the dataset is loaded —
resizing the window per scene (driving mode waits for the view to be fully
loaded, then places the car at the configured position/heading via
`ModeUi::place_car_at`; explore mode substitutes a synthetic cursor at the
window center so the overlay describes the object at the view center) —
waits for the explicit ready signal (dataset installed, no tiles queued,
in flight or still wanted for the view, and the current visual state
through a rendered frame — the `Dirty` generation counter acknowledged in
the `Last` schedule; no settle timer), saves the image and exits after the
last scene (120 s timeout per scene as a failure safeguard). It runs with
continuous update mode instead of render-on-change so the state machine
advances per frame. On WASM the S hotkey still captures and downloads the
PNG through the browser (bevy's `save_to_disk` wasm branch; no config file is
exported — `take_shot_wasm` in `app::shot`); the screenshot CLI,
`ModeUi::place_car_at` and the MAPS_AUTOSHOT plugin remain native-only. The MAPS_AUTOSHOT env hook
(`app::autoshot`) shoots on the same ready signal instead of after a fixed
delay, and exits.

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
the circle's diameter equals the radio group's height (the content scale is
derived from the mode-button strip height, so the two corner elements align) —
both overlay cameras blit with alpha blending and no target clear, so no
rectangular background is painted — pointing to screen-north (rotated by
`-cam.rot`); clicking it resets the rotation to north-up. Drags starting on
the minimap/compass are suppressed in the main pan/rotate handler
(`CursorState::suppress`).

Interaction modes (`app::drive`): three modes, chosen with radio-button icons
in a strip directly left of the compass (upper-right corner) — a cursor icon
(browse), a folded-map icon (explore) and a car icon
(isometric drive, see below; the icon is the mode's own 3D RC car model,
`prop::car_mesh`, seen top-down through the button camera); an orange ring
marks the active mode. The buttons are smaller than the compass (75% of its
side, strip vertically centered on it) while the icon content keeps its
compass-tied scale, so the rounded strip hugs the icons tighter. Browse (default) is the plain mouse-interactive map.
Explore and iso drive share the mode's implementations: the same `DriveIndex`
spatial index, the same point lookup and the same navigation overlay left of
the overview map, whose text both modes build through one shared formatter
and whose max-speed sign both modes position through one shared helper. The
panel layout is shared: the top row holds the current speed at the left
(iso drive only — explore leaves the top left empty) and the max-speed sign
at the right (both modes, whenever the looked-up object has a maxspeed);
below it the street name/ref line — names joined with "  ·  " normally, with
"/" in a junction — prefixed with "Junction: " when the
looked-up object is a junction area (an area deck carrying an OSM `junction`
tag — not merely any deck). Explore's overlay describes the object under the
MOUSE CURSOR that the highlight outline is on (the occlusion baseline:
cursor screen -> world through the camera mapping, then a single-cell query
over the polygon shapes; the topmost shape wins by draw order, with a sticky
OSM layer so following a road does not jump to a bridge above it), plus its
type tag and OSM ID below the street line; iso drive
shows the speed and the road under the CAR. In browse and explore mode the
cursor keys pan the map; in iso drive mode they drive the car.

Iso drive mode: activating places the 3D RC car on
the nearest drivable surface to the screen center. While active, the
navigation overlay shows the speed (km/h) at the top left, the max-speed sign
at the top right (when the road has a `maxspeed` tag) and the name/ref of the
road geometry under the car below — prefixed with "Junction: " on junction
areas (area decks carrying an OSM `junction` tag), which carry the name/ref
labels of ALL linked
highways. The map camera follows the car
and rotates so the car's front faces the top of the screen; the cursor keys
drive the car (up/down throttle/brake, left/right steer) instead of panning
the map. The car drives freely but is clamped to the drivable surfaces: a
`DriveIndex` spatial index (uniform 25 m grid over the emitted per-tile
geometry, fed from `ProcessedTile::road_surfaces` and the collision shapes as
tiles are processed) provides single-cell lookups per frame. `RoadSurface`
carries the linked highway `labels` (the road's own `name`/`ref`, or all
linked roads' name/ref labels for an area — RoadSurface -> Area ->
linked roads) for both the explore and the iso drive overlay.
ALL highway surfaces are drivable — vehicle roads and non-vehicle highways
(footway/cycleway/path/pedestrian/steps/..., incl. their area decks); excluded
are restriction markings (`prohibited`), traffic islands and railway
platforms. Off-road driving: ground polygons (landuse/leisure/natural/
parking/place, emitted with a `GroundSurface` class classified from their
tags) are drivable on their OSM layer; water (`natural=water`,
`amenity=fountain`) is NOT drivable — its patches are excluded from the
drive index, so water is a barrier like "no ground"; "no ground" (no mapped surface or
ground polygon covering the point at that layer) is a BARRIER — the car can
only drive on mapped geometry. Unsurfaced `place=square` polygons are
ignored entirely (see above), so they provide no drivable ground either.
Layer changes remain
possible ONLY via connected highways; moving between highway and non-highway
ground is possible whenever both share the car's layer, and a car on
non-highway ground (no highway surface under it) cannot change layer at all.
Surface speed penalties (looked up per frame under the car; highway surfaces
baseline, except traffic islands; factors live on `GroundSurface::accel_factor`/
`vmax_factor`): grass (`landuse=grass|meadow|...`, `leisure=park|garden|
pitch|...`, `surface=grass`) and dirt (`surface=dirt`) limit acceleration
(x0.5); sand (`surface=sand`) x0.25 acceleration and x0.5 top speed; scrub
(`natural=scrub`, `surface=scrub`) limits acceleration (x0.15) AND the top
speed most (x0.4, decaying toward the cap at 10 m/s^2 instead of clamping
instantly); paving stones (`surface=paving_stones|paved`, or built-up landuse
`residential|commercial|retail` without a surface tag) are a mild bump (x0.8
acceleration, x0.9 top speed); sett (`surface=sett`) limits acceleration
(x0.5, like grass/dirt); all other ground is baseline (asphalt). Traffic
islands (`area:highway=traffic_island`) are drivable with their own class —
an explicit `surface`/`landuse` tag classifies as that surface, without
either they default to sett (x0.5 acceleration, the render default) — and
win over the road or deck beneath them. Kerbs are
passable, but crossing one brakes the car (up to speed x0.7) and deflects its
heading toward the kerb direction (up to ~20 deg at VMAX) — both scaled by how
orthogonal the hit is and by speed; driving along a kerb triggers nothing).
The car stays on its OSM `layer`: surfaces of other
layers are drivable only along a connected road — source ways sharing OSM
nodes (layer change onto a bridge deck, off a bridge end, or into a tunnel),
never through overlapping or merely adjacent ones (passing under a bridge
keeps the lower layer; falling off a bridge deck onto an unconnected surface
below is not possible). Each `man_made=bridge` polygon additionally provides
a virtual drivable surface at the bridge's own layer in the drive index,
filling gaps between the bridge deck areas so the car cannot drop through
holes in the bridge-layer surface. Collision
targets of the car's layer: building footprints — `building:part` polygons
instead of the outline when the building has parts (matched globally at
index build, see below), holes respected (courtyards are drivable, the inner
walls collide) — EXCEPT elevated buildings/parts (`building:min_level` /
`min_height` > 0: open ground floor, the car drives underneath) and buildings
overlapping a same-layer VEHICLE surface or a building passage
(`tunnel=building_passage`; a plain footway does NOT exempt — a building
along a footway still blocks); tree/lamp/bollard point circles (a tree
standing ON a vehicle surface is ignored as a mapping error; trees on
footways still collide; manholes are flat and skipped); and fence segments.
Kerbs are NOT collision targets anywhere (cars drive over them, including on
bridge decks — off-deck points at layer 1 are simply not drivable, and the
virtual bridge surface ends at the bridge polygon); crossing one has the
brake/deflect effect described above. Point
features carry an emitted
`PointKind` (lamp/tree/bollard/manhole) on `ShapeKind::Point`, so the driving
index matches on the type, not on the render style. Steering rotates the car
around its FRONT WHEELS (`PIVOT_OFF` = 0.55 m ahead of the center, where the
car mesh's front axle sits), not around its center: the heading update moves
the center on an arc around the front axle (at a standstill the axle stays
fixed in world space and the center orbits it), so the rear swings wide in
turns. An FPS counter sits in a small panel directly below the compass
(top-right corner, iso drive only, off by default, F key toggles, listed in
the controls hint).

Iso drive rendering (`app::iso`, `app::prop`; third mode button, car
icon): the map camera tilts around its local X axis —
the tilt ramps in with the zoom (smoothstep zoom 15..20 up to 35°, top-down
below) and the camera pulls back along the view direction with dynamic
near/far. The whole 2D render path is reused (same shape entities, materials,
pattern shader). All flat map shapes render through the blend path in every
mode (`PatternMaterial::alpha_mode` and the solid `ColorMaterial`s always
`AlphaMode2d::Blend`): bevy sorts transparent 2D items by entity world z on
the CPU and blend items do not write depth, so no two flat shapes can
z-fight — their order is the exact draw order (OSM layer*1000 + layer z +
rank), the same order 2D uses. In 2D top-down this is identical to
depth-testing (depth is a pure monotonic function of z there). Under tilt the
depth buffer CANNOT resolve draw-order z gaps — the f32 view transform mixes
the km-scale world x/y into the depth with millimetre rounding noise, orders
of magnitude above any encodable gap — which caused z-fighting flicker when
opaque order came from the depth buffer. So iso mode re-encodes every shape
entity's z (`IsoEncoding`): a constant, strictly monotonic encoding of the
same order, a pure sort key with gaps sized only for f32 distinctness (total
spread ~5e-3 m — the encoded map stays physically at ground level, the car's
wheels clear it, parallax sub-pixel at every zoom; no camera-dependent
re-encoding). Real 3D geometry stays opaque and depth-tested (below). Input
math,
tile requests, spinners and the overview viewport indicator are tilt-aware
(cos(pitch) foreshortening); all other modes keep pitch 0 and unchanged
behavior. In iso mode the flat 2D buildings and point features (trees, lamps,
bollards — not manholes) are hidden (`LayerEntity::hide_in_iso`, applied by
the LOD system) and replaced by 3D props (`app::prop`): instanced low-poly
trees/lamps/bollards (shared meshes + one vertex-colored lambert-shaded
`PropMaterial`, batched by bevy's mesh2d batching), extruded buildings (walls
+ roof from `height`/`building:levels` ×3m, default 6m; `building:part`
ways/relations are kept at load and extruded with their own
`min_height`/`building:min_level` ×3m — parts replace their outline; heights
clamp to `H_MAX` = 128m). The outline/part matching is GLOBAL, computed once
at index build (`TileIndex::outlines_with_parts`, see
`process::collect::building_outlines_with_parts`): a part lies inside its
outline, so the outline is found via the tile fan-out of the part's nodes.
An outline is marked when it FULLY contains a part (all part nodes inside,
boundary nodes count as inside, so parts sharing nodes with their outline
match); only when no candidate fully contains the part does the any-node
rule apply (a part sticking out of its true outline still marks it) — a
mere partial overlap (a neighboring building's part clipping the outline,
or ground parts below an elevated outline) must not mark it, or the outline
would be replaced by foreign parts and vanish in iso/drive mode. Outlines
with parts anywhere in the dataset are flagged on their emitted shapes
(`Shape::building_has_parts`) and never extruded, in any tile.
Part geometry is tile-clipped at emit like every other shape (a
boundary-crossing part splits into per-tile pieces), so parts are not
double-extruded across tile borders and a 3D RC car with whip antenna. Props are opaque
with real z heights at ground-level entity z, so the depth buffer resolves
their occlusion per pixel against the map and each other under any rotation;
transparent buildings (over roads) and dimmed props draw as blend ghosts
above the map. Props dim together with their source 2D shape in the occlusion
transparency. Fence and point-feature props (lamps, trees, bollards) are
additionally culled when their source shape is occlusion-culled: the iso z
encoding keeps all flat shapes (including bridge decks) at ground level as a
pure sort key, so a flat deck cannot depth-occlude a 3D prop — a fence or
lamp on a bridge deck pokes through when driving underneath, and a
ground-level one pokes through the deck when driving on the bridge.
`app::occlude::update_occlusion` collects the culled shape IDs (higher-layer
occluders, lower-layer shapes covered by the baseline via `occluders_below`,
and cascade-dimmed shapes) into `OcclusionState::hidden_prop_ids`, and
`app::prop::update_props` hides those fence and point props entirely.
Bridges get no estimated ground height — they stay flat and
look wrong in iso mode, accepted. `MAPS_START_MODE=iso|explore` switches
the start mode once data is loaded (headless verification, like
`MAPS_AUTOSHOT`).

Night mode (`app::night`; N key while driving, listed in the controls hint;
`MAPS_NIGHT=1` switches it on once the drive mode is active, headless
verification): the whole scene is darkened by a full-window camera (order 1,
between the map camera 0 and the UI cameras — overview/compass renumbered to
orders 3/4, the drive-mode UI cameras to 5..7) whose intermediate texture is
cleared to a translucent dark blue and alpha-blitted over the frame — the
same mechanism as the nav panel background; the UI cameras render after it
and stay bright. A second camera (order 2) copies the map camera's transform
and projection every frame and renders ONLY the light cones (render layer 6,
`LightMaterial` + `light.wgsl`: a flat color whose alpha is shaped per
fragment from the cone UVs), blitted ADDITIVELY over the darkened frame, so
the cones read as light cutting through the darkness. Being a separate render
pass, cones are not depth-tested against buildings — light shines through
walls, accepted. The cones do follow the lamp's culling state: they inherit
the lamp prop's visibility through the hierarchy (zoom LOD, iso gating,
tunnel layer culling — props mirror the 2D shapes' tunnel rule in
`app::lod`) and `app::prop::update_props` hides them while the lamp is
occlusion-dimmed, so a lamp behind a bridge casts no light. Street lamps: each lamp prop rotates its arm toward the
nearest drivable surface (DriveIndex lookup at spawn time) and carries two
light children with their own materials — a beam cone whose walls run from
the lamp head at the top straight down to the ground (gradual falloff, so
the light visibly starts at the head and shines towards the ground), and a
pool disk on the ground under the head shading a radial gradient (steep
falloff; it keeps the pool visible in the top-down view where the beam
walls are edge-on, and the front/back walls accumulating additively give
the beam its soft horizontal profile). Headlights: two cones in the car's local frame
(front = +y) spawned as a child of the 3D car, so they follow its position
and heading and point forward. Tail lights: two short red cones behind the
car (rear = -y, also a child of the 3D car) whose material tint switches
from dim red to bright red while braking — the same brake state as the
car's brake-light boxes. Both cameras are inactive unless the iso
drive mode is active AND night mode is on, so all other modes render exactly
as before; the toggle state persists across mode switches.

Explore mode's overlay describes the HIGHLIGHTED object — the occlusion
baseline under the cursor (`app::occlude`, published via
`OcclusionState::baseline_meta`) — for every object that can be highlighted,
named or not. Object polygons carry their source object's display metadata on
the emitted shapes (`ShapeMeta`: name/ref `labels`, type tag, OSM ID,
`maxspeed`, junction flag, `layer`/`level`; `layer` is the raw tag value when
mapped, else the effective layer as a number — so the stacking stays visible
for untagged objects and for deck copies, whose layer comes from the bridge
polygon; set at emission
for road surfaces, area decks, buildings, ground polys and bridges, default
for generated shapes), copied
into the occlusion index. Hovering shows the object's name/ref
("Junction: "-prefixed only on junction areas) starting a bit higher than in
iso drive mode (the top left stays empty), then a margin line, the type and the
OSM ID (type and ID sit together as one metadata block below the margin),
the raw `layer=`/`level=` tag values when mapped, and its
max speed as the sign at the top right.

Occlusion transparency (`app::occlude`): in explore and iso drive mode, the
current object — the topmost polygon shape under the mouse cursor (explore)
or the road surface under the car (iso drive) — defines a baseline (its geometry
ring + OSM layer offset `z_off`). In iso drive mode the baseline is looked up
strictly on the car's own OSM layer — there is no fallback to other layers,
so the dimmed set cannot oscillate as the car moves across gaps in a layer's
occluder coverage (which caused transparency flicker in tunnels and on
bridge decks). Every shape on a **strictly higher OSM
layer** (`z_off`) whose geometry overlaps the baseline is drawn extra
transparent: its material is swapped to a pre-created dimmed variant with
alpha scaled by `DIM_FACTOR` (0.05), so opaque shapes (a bridge deck) become
clearly see-through (~0.05). Only the OSM layer is compared, not the
render-layer z — a road's own markings/kerbs share its OSM layer and stay
opaque (they are part of the baseline object, not occluders); same-layer
buildings keep their static 0.55 transparency. The whole occluding shape is
dimmed, not clipped — the road and all its features underneath stay visible.
The occluder lookup uses a third grid in `DriveIndex` (`occ_cells`, fed from
every processed tile's shapes via `TileDrive::occluders` — polygons use their
exact ring, quad strips like markings/kerbs/fences use their bbox, point
features use a small box; only polygons are `baseline_eligible` for the
explore-mode cursor lookup, so markings on a road don't become the baseline).
The connection-vs-occlusion distinction uses the source ways' node IDs:
when the baseline's source way and the occluder's source way share any node,
they are directly reachable via the centerline (the same road at two layers,
or a road transitioning onto a bridge) — a connection, NOT an occlusion —
and the occluder is skipped regardless of cursor position. Only objects NOT
sharing nodes (a bridge passing over a different road) occlude. This matches
the framing: driving OVER a bridge you see it (it is the baseline, or
connected to it); driving UNDER a bridge it is dimmed. The geometric overlap
test uses `polys_overlap` (any vertex strictly inside the other ring).
Shape entities carry an `Occludable` component (draw-order key +
original/dimmed material handles, both created at spawn time in
`handle_tile_msgs` with separate dimmed material caches) and are found via
the `ShapeEntities` map ((tile key, shape index) -> entity). The
`update_occlusion` system (after `drive_frame`) diffs the dimmed set each
frame and swaps materials only on change; browse mode restores everything.
Limitation: dimming is per tile-clipped shape — an occluder spanning multiple
tiles is only dimmed in the tiles overlapping the baseline.

**Cascade dimming**: when a shape is dimmed (e.g. a `man_made=bridge` area or
bridge deck), everything drawn on top of it is dimmed as well — the road
surface on the bridge, its markings, buildings on the bridge — even when
those do not directly overlap the baseline below the bridge. The cascade uses
`occluders_above` (full draw-order key comparison: strictly higher key +
ring overlap), one level deep. Since the key always increases, the baseline
itself and its own same-layer features are never caught by the cascade.

Explore mode uses a **sticky baseline**: while any baseline-eligible object
on the same OSM layer as the previous baseline is under the cursor, the
baseline stays on that layer (`topmost_occluder_at_layer`) — following a road
does not jump to a bridge crossing above it. Only when the cursor leaves all
objects on that layer does the baseline switch to the topmost object at any
layer. The sticky layer (`OcclusionState::sticky_z_off`) is cleared in
browse/iso-drive mode and on dataset reload. Connected layer transitions follow
the road in both directions: up onto a connected bridge deck from a
non-negative layer, and down into a connected NEGATIVE layer (a tunnel at a
shared portal node) — negative layers are followed like bridges. When the
cursor moves off the followed road onto an unconnected object on the same
layer (e.g. the building above a tunnel portal), a connected negative-layer
object under the cursor (tracked via `OcclusionState::sticky_nodes`) is
followed first. Up-transitions out of a negative layer are not taken (the
sticky layer clears when the cursor leaves the negative-layer object), so the
two directions cannot oscillate in a portal overlap region.

Tunnel reveal: shape entities on a NEGATIVE OSM layer (z_off < 0 — tunnel
road surfaces, area decks, markings, kerbs) are hidden by the LOD system
unless `OcclusionState::revealed_z_off` matches their z_off — set each frame
by `update_occlusion` to the baseline's z_off while the baseline itself is on
a negative layer (explore mode following a road into a tunnel, iso drive
inside one), None otherwise (browse mode has no baseline). Tunnels are
covered and must not render from the top; when followed, the whole tunnel at
that layer renders (area decks and centerlines share the z_off) and the cover
above dims as usual. `update_occlusion` runs before `update_lod` so the
reveal applies in the same frame. The headless rasterizer/SVG export keep
rendering tunnels (no occlusion mode there; inspection tools).

Explore-mode highlight: the current object under the cursor is outlined with
an orange ribbon (the UI accent color) tracing its outer ring and holes. The
outline width is zoom-adaptive (~2.5 px, clamped to 0.15–3.0 m) so it stays
visible at any zoom. The outline mesh is rebuilt when the hovered object
changes (tracked by `(tile key, shape index)`) or the width bucket changes
(zoom), swapping the `Mesh2d` handle on a dedicated `HighlightRoot` entity at
z 1.0e5 (above map content). Hidden in browse/iso-drive
mode and when the cursor is over empty space or UI.

## Tests
Inline unit tests. `tests/scenes.rs` are generic integration tests that need
no data file: each test stubs a minimal in-memory `OsmData` with
`tests/common/mod.rs` (`Scene`, nodes placed in ground meters around a fixed
scene origin) reproducing the geometry of a reported bug, plus a minimal
in-memory PBF writer (`Pbf`) that feeds the loader tests through
`load_pbf_bytes`. Run with `env -u LD_LIBRARY_PATH cargo test
--no-default-features` (core only, no bevy). The Berlin extract in
`~/Downloads` is only needed for scratch experiments with `mapstool`.
