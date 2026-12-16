# maps

An OpenStreetMap renderer in Rust (bevy) that shows what standard renderers don't: the details. Everything that makes a street a street, not just a line on a map. Browse it in 2D from above, or switch to the 3D drive mode and explore the mapped 3D features with a small RC model car.

**[Try the live demo](https://svenpilz.github.io/maps)** (drop any `.osm.pbf` onto the page)

Good test data: the [Berlin extract from Geofabrik](https://download.geofabrik.de/europe/germany/berlin-latest.osm.pbf), updated daily. Berlin has excellent detail coverage, kerbs, road markings, crossings and street furniture are mapped densely, which is what the screenshots below show.

---

Standard renderers draw a road as a gray line and stop there. But OSM knows so much more: where the kerbs run, how the lanes are marked, which way the turn arrows point, where the trees, street lamps, bollards and manholes stand. None of it shows up on standard maps.

This renderer renders the small stuff at street level, the way it exists in the data:

![Overview: a full junction with lane markings, kerbs, crossing islands and street trees](doc/1-overview.jpg)

*A large `area:highway=*` junction from above in 2D browse mode: `lanes=*` roads with dashed dividers and `turn:lanes=*` arrows, `footway=crossing` ways with `crossing:markings=*` across the arms, stop lines from `highway=traffic_signals` nodes, `area:highway=traffic_island` islands carrying `natural=tree` points, a `railway=rail` line on its `landuse=railway` bed, `surface=*` patterns on every ground polygon, and the `boundary=administrative` minimap in the corner.*

- **Roads**: `highway=*` with `lanes=*`, `lanes:forward`/`lanes:backward`, `width=*`, `oneway=*`, `layer=*`, `bridge=*`, `tunnel=*` and `maxspeed=*`; `name=*`/`ref=*` label the road under the car in drive mode
- **Turn lanes**: `turn:lanes=*`, `turn:lanes:forward` and `turn:lanes:backward`, rendered as turn arrows on every lane, plus stop lines and lane dividers
- **Crossings**: `footway=crossing`, `cycleway=crossing` and `path=crossing` ways with `crossing:markings=*` (zebra, ladder, ...), rendered with their mapped `surface=*`; `highway=crossing` nodes mark the crossing points
- **Road markings**: `road_marking=*` (restriction areas, hatched no-go zones), edge and lane lines
- **Traffic signals**: `highway=traffic_signals` nodes render as stop lines across the road, direction-aware via `traffic_signals:direction=*`
- **Buildings**: `building=*` and `building:part` with `building:levels=*`, `height=*`, `min_height=*` and `building:min_level=*`, extruded in 3D drive mode
- **Kerbs and surfaces**: `barrier=kerb`, and `surface=*` with `surface:colour=*` rendered as the actual pattern: asphalt, sett, paving stones, grass, gravel
- **Ground**: `landuse=*`, `leisure=*`, `natural=*` (incl. `natural=water` and `amenity=fountain` as rippling water), `amenity=parking` and `place=square` (with an explicit `surface=*`)
- **Street furniture**: `highway=street_lamp`, `natural=tree`, `barrier=bollard`, `barrier=fence` and `man_made=manhole` (sized by `diameter=*`), each as a point feature
- **Rail**: `railway=rail|tram|light_rail` tracks with `gauge=*`, and `railway=platform` areas
- **Area mapping**: `area:highway=*` junctions and traffic islands (with `junction=*`), assembled from ways and `type=multipolygon` relations
- **Overview map**: `boundary=administrative` relations as outlines in the corner minimap
- **Drive mode**: steer a small RC model car through the map in 3D. Kerbs brake you, grass slows you, buildings block you, and every mapped surface changes how the car drives.

![A residential junction: kerb lines, crossing markings and bollards at every corner](doc/2-residential-junction.jpg)

*A residential junction: `footway=crossing` ways with their `crossing:markings=*` across each arm, `barrier=kerb` lines around the corners, `surface=paving_stones` sidewalks, `natural=tree` canopies on the `landuse=grass` verges, `barrier=bollard` rows tracing the kerbs and `man_made=manhole` covers dotted on the asphalt.*

![A complex junction: turn arrows, stop lines and hatched restriction areas](doc/3-complex-junction.jpg)

*A complex junction: `turn:lanes=*` arrows in every lane, stop lines from `highway=traffic_signals` nodes, hatched `road_marking=restriction` no-go areas, and `area:highway=traffic_island` islands in `landuse=grass` and `surface=paving_stones`, all edged by `barrier=kerb` lines.*

![3D drive mode: the RC model car on Sponholzstraße, 30 km/h sign, extruded buildings](doc/4-drive-mode.jpg)

*3D drive mode in daylight: `building=*` footprints extruded by `building:levels=*` and `height=*`, `natural=tree` and `highway=street_lamp` points as 3D props along `surface=paving_stones` sidewalks, and the RC model car driving on the `highway=*` surface. The overlay shows the `maxspeed=*` sign (30 km/h) and the `name=*` of the road under the car.*

![3D drive mode at night: street lamps light the road](doc/5-drive-mode-night.jpg)

*The same junction in night mode: `highway=street_lamp` points casting warm light pools onto the road, and the car's headlights lighting the `surface=asphalt` ahead.*

---

Native desktop app and web/WASM build from one crate. Loads `.osm.pbf` files directly.

> **Note:** the web demo runs single-threaded (WASM has no rayon parallelism here), so tile processing is noticeably slower than the native build. For large extracts, run it locally.

## From Source

### Run locally (native)

```
cargo run --release -- path/to/file.osm.pbf [--center lon,lat] [--zoom N]
```

Without a file argument the app starts empty; drop a `.osm.pbf` onto the window.

### Screenshots

- **S** (any mode): save a screenshot of the current view as
  `yyyymmdd_hhmmss_lon,lat_zoom_rotation.png` in the working directory, plus a
  TOML scene config (`.toml`, same stem) that reproduces the exact scene.
- **O** (any mode): toggle all UI overlays (minimap, compass, mode buttons,
  info panels, spinners).
- **Headless reproduction**: `maps screenshot path/to/scene.toml path/to/file.osm.pbf`
  opens the app automated, applies the config (window size, center, zoom,
  rotation, mode, car position/heading, night mode, overlays) to the OSM file
  given on the command line, waits for the scene's ready signal (all tiles
  for the view loaded and the frame rendered — no fixed delay), saves the
  image and exits. The image size equals the configured size exactly, and
  the output format follows the file extension (`.png`, `.jpg`, `.jpeg`).
  One config can hold several screenshots: root keys are defaults for all
  scenes and each `[[scene]]` entry configures one (see the TOML example in
  `src/scene.rs`). The S hotkey writes a single-scene config next to every
  screenshot (the OSM file is passed on the command line, not stored in the
  config). On WASM the S hotkey downloads the PNG via the browser (no config
  file is exported); the `maps screenshot` CLI and the config export are
  native-only.

### Run in the browser (WASM)

```sh
rustup target add wasm32-unknown-unknown
cargo build --release --target wasm32-unknown-unknown
wasm-bindgen --target web --out-dir web --out-name maps target/wasm32-unknown-unknown/release/maps.wasm
gzip -k -9 web/maps_bg.wasm  # optional, smaller download
python3 web/gen_license.py   # regenerate web/license.html
python3 -m http.server -d web
```

Open <http://localhost:8000/> and drop a `.osm.pbf` anywhere on the page.
The `wasm-bindgen` CLI version must match the crate in `Cargo.lock`:
`cargo install wasm-bindgen-cli --locked --version 0.2.130`.
