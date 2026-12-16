# maps

2D OpenStreetMap renderer in Rust (bevy): native desktop app + web/WASM build.
Loads `.osm.pbf` files and renders roads, buildings, landuse, rail, markings.

Test it: https://svenpilz.github.io/maps

## From Source

### Run locally (native)

```
cargo run --release -- path/to/file.osm.pbf [--center lon,lat] [--zoom N]
```

Without a file argument the app starts empty; drop a `.osm.pbf` onto the window.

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
