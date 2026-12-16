//! mapstool — headless CLI for loading a .osm.pbf, processing tiles and
//! exporting stats / SVG snapshots. Used for testing against real extracts.
//!
//! Usage:
//!   mapstool <file.osm.pbf> [options]
//!     --bbox minlon,minlat,maxlon,maxlat   process tiles covering this bbox
//!     --center lon,lat --size <meters>    process tiles around a center
//!     --zoom <z>                           OSM zoom for the SVG LOD/pattern decision
//!     --svg <path.svg>                     write an SVG of the processed tiles
//!     --stats                              print aggregated per-tile stats
//!     --scale <svg units per meter>        SVG scale (default 1.0)

use maps::defaults::Country;
use maps::export::{view_for_tiles, write_svg};
use maps::mercator;
use maps::osm::load::load_pbf_file;
use maps::par;
use maps::process::process_tile;
use maps::tile::{TileIndex, TileKey};
use std::time::Instant;

/// Print `e` as an error and exit with `code`.
fn die(e: &str, code: i32) -> ! {
    eprintln!("error: {e}");
    std::process::exit(code);
}

/// Next CLI arg parsed as f64, with the flag name in the error.
fn next_num(args: &mut impl Iterator<Item = String>, flag: &str) -> Result<f64, String> {
    args.next()
        .ok_or_else(|| format!("{flag} needs value"))?
        .parse()
        .map_err(|e| format!("bad {flag}: {e}"))
}

/// Next CLI arg as a comma-separated list of exactly `n` f64s.
fn next_list(args: &mut impl Iterator<Item = String>, flag: &str, n: usize) -> Result<Vec<f64>, String> {
    let v = args.next().ok_or_else(|| format!("{flag} needs value"))?;
    let parts: Vec<f64> = v
        .split(',')
        .map(|s| s.trim().parse::<f64>())
        .collect::<Result<_, _>>()
        .map_err(|e| format!("bad {flag}: {e}"))?;
    if parts.len() != n {
        return Err(format!("{flag} needs {n} numbers"));
    }
    Ok(parts)
}

fn parse_args() -> Result<Opts, String> {
    let mut args = std::env::args().skip(1);
    let pbf = args.next().ok_or("missing pbf path")?;
    let mut o = Opts {
        pbf,
        bbox: None,
        center: None,
        size: 2000.0,
        zoom: 17.0,
        svg: None,
        stats: true,
        scale: 1.0,
    };
    while let Some(a) = args.next() {
        match a.as_str() {
            "--bbox" => {
                let p = next_list(&mut args, "--bbox", 4)?;
                o.bbox = Some((p[0], p[1], p[2], p[3]));
            }
            "--center" => {
                let p = next_list(&mut args, "--center", 2)?;
                o.center = Some((p[0], p[1]));
            }
            "--size" => o.size = next_num(&mut args, "--size")?,
            "--zoom" => o.zoom = next_num(&mut args, "--zoom")?,
            "--svg" => o.svg = Some(args.next().ok_or("--svg needs value")?),
            "--scale" => o.scale = next_num(&mut args, "--scale")?,
            "--no-stats" => o.stats = false,
            other => return Err(format!("unknown arg: {other}")),
        }
    }
    Ok(o)
}

struct Opts {
    pbf: String,
    bbox: Option<(f64, f64, f64, f64)>,
    center: Option<(f64, f64)>,
    size: f64,
    zoom: f64,
    svg: Option<String>,
    stats: bool,
    scale: f64,
}

fn main() {
    let o = parse_args().unwrap_or_else(|e| die(&e, 2));
    let t0 = Instant::now();
    eprintln!("loading {} ...", o.pbf);
    let data =
        load_pbf_file(std::path::Path::new(&o.pbf)).unwrap_or_else(|e| die(&e, 1));
    eprintln!(
        "loaded: {} nodes, {} ways, {} rels, {} tagged nodes, bounds {:?} in {:.1}s",
        data.nodes.len(),
        data.ways.len(),
        data.rels.len(),
        data.node_tags.len(),
        data.bounds,
        t0.elapsed().as_secs_f64()
    );
    let country = Country::from_bounds(data.bounds);
    eprintln!("country: {country:?}");

    let t1 = Instant::now();
    let index = TileIndex::build(&data);
    eprintln!(
        "index: {} way-tiles, {} rel-tiles, {} point-tiles, {} oversized ways in {:.1}s",
        index.ways.len(),
        index.rels.len(),
        index.points.len(),
        index.oversized_ways.len(),
        t1.elapsed().as_secs_f64()
    );

    // determine tiles
    let tiles: Vec<TileKey> = match (o.bbox, o.center) {
        (Some((minlon, minlat, maxlon, maxlat)), _) => {
            let x0 = mercator::lon_to_x(minlon);
            let y0 = mercator::lat_to_y(minlat);
            let x1 = mercator::lon_to_x(maxlon);
            let y1 = mercator::lat_to_y(maxlat);
            maps::tile::tiles_for_rect(x0.min(x1), y0.min(y1), x0.max(x1), y0.max(y1))
        }
        (None, Some((lon, lat))) => {
            let cx = mercator::lon_to_x(lon);
            let cy = mercator::lat_to_y(lat);
            let h = o.size / 2.0;
            maps::tile::tiles_for_rect(cx - h, cy - h, cx + h, cy + h)
        }
        (None, None) => vec![TileKey::from_lonlat(13.405, 52.52)],
    };
    eprintln!("processing {} tiles ...", tiles.len());
    let t2 = Instant::now();
    let processed = par::map_collect(tiles.clone(), |key| process_tile(&data, &index, key, country));
    let total_ms: f64 = processed.iter().map(|t| t.stats.ms).sum();
    eprintln!(
        "processed {} tiles in {:.1}s ({:.2} ms/tile avg, parallel)",
        processed.len(),
        t2.elapsed().as_secs_f64(),
        total_ms / processed.len().max(1) as f64
    );

    if o.stats {
        let mut agg = maps::process::TileStats::default();
        for t in &processed {
            agg += &t.stats;
        }
        println!("=== stats over {} tiles ===", processed.len());
        println!("{agg:#?}");
        let shapes: usize = processed.iter().map(|t| t.shapes.len()).sum();
        println!("total shapes: {shapes}");
    }

    if let Some(path) = &o.svg {
        let view = view_for_tiles(&tiles, o.scale, o.zoom);
        let mut svg = String::new();
        write_svg(&processed, view, &mut svg);
        std::fs::write(path, &svg).expect("write svg");
        eprintln!("wrote {path} ({} bytes)", svg.len());
    }
}
