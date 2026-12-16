// Surface patterns, generated procedurally in the fragment shader from the
// world position (uv = tile-local meters; the per-tile phase uniform keeps the
// pattern continuous across tile borders), so the pattern behaves as if it
// were part of the geometry.
//
// All pattern functions take `p` in cell units (1.0 = one pattern cell).

#import bevy_sprite::mesh2d_vertex_output::VertexOutput

@group(2) @binding(0) var<uniform> data: vec4<f32>; // phase.xy (cell units), cell (m), kind
@group(2) @binding(1) var<uniform> base_color: vec4<f32>;
@group(2) @binding(2) var<uniform> lod: vec4<f32>; // x: detail 0..1 (fades high-frequency pattern features at low zoom)

fn hash21(p: vec2<f32>) -> f32 {
    var p3 = fract(vec3<f32>(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}

fn vnoise(p: vec2<f32>) -> f32 {
    let i = floor(p);
    let f = fract(p);
    let u = f * f * (3.0 - 2.0 * f);
    let a = hash21(i);
    let b = hash21(i + vec2<f32>(1.0, 0.0));
    let c = hash21(i + vec2<f32>(0.0, 1.0));
    let d = hash21(i + vec2<f32>(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

// asphalt: dark gray with fine noise and occasional aggregate speckle
fn asphalt(p: vec2<f32>) -> vec3<f32> {
    let n = vnoise(p * 8.0) * 0.5 + vnoise(p * 23.0) * 0.5;
    let speck = step(0.985, hash21(floor(p * 8.0)));
    var c = base_color.rgb * (0.85 + 0.3 * n);
    c += speck * 0.08;
    return c;
}

// paving stones: rectangular slabs with joints
fn paving_stone(p: vec2<f32>) -> vec3<f32> {
    let id = floor(p);
    let f = fract(p);
    let joint = min(min(f.x, 1.0 - f.x), min(f.y, 1.0 - f.y));
    let shade = 0.82 + 0.36 * hash21(id);
    var c = base_color.rgb * shade * (0.9 + 0.2 * vnoise(p * 3.0));
    if joint < 0.07 {
        c *= 0.55; // joint line
    }
    return c;
}

// sett (cobblestone): small rounded stones in a grid — slightly brighter than
// before (avg shade 1.0, gaps 0.62), but its average stays below asphalt's
// so sett renders a bit darker than asphalt
fn sett(p: vec2<f32>) -> vec3<f32> {
    let id = floor(p);
    let f = fract(p) - 0.5;
    let jitter = (hash21(id + 7.0) - 0.5) * 0.25;
    let r = length(f + jitter);
    let shade = 0.85 + 0.30 * hash21(id);
    var c = base_color.rgb * shade;
    if r > 0.42 {
        c *= 0.62; // gap between stones
    } else {
        c *= 1.0 - 0.25 * smoothstep(0.25, 0.42, r);
    }
    return c;
}

// pebblestone: small round pebbles (~12 cm) packed tightly with thin dark
// joints — smaller and rounder than setts, with per-pebble size, position
// and shade variation
fn pebblestone(p: vec2<f32>) -> vec3<f32> {
    let id = floor(p);
    let f = fract(p) - 0.5;
    let jitter = (vec2<f32>(hash21(id + 7.0), hash21(id + 11.3)) - 0.5) * 0.16;
    let rad = 0.40 + 0.08 * hash21(id + 3.7);
    let r = length(f + jitter) / rad;
    let shade = 0.78 + 0.44 * hash21(id + 1.9);
    var c = base_color.rgb * shade * (0.90 + 0.20 * vnoise(p * 4.0));
    if r > 1.0 {
        c *= 0.55; // thin joint between pebbles
    } else {
        c *= 1.06 - 0.25 * smoothstep(0.55, 1.0, r); // rounded crown
    }
    return c;
}

// grass: green with blade noise
fn grass(p: vec2<f32>) -> vec3<f32> {
    let n = vnoise(p * 6.0) * 0.6 + vnoise(p * 31.0) * 0.4;
    var c = base_color.rgb * (0.75 + 0.5 * n);
    let blade = step(0.93, hash21(floor(p * 6.0) * 3.7));
    c = mix(c, c * vec3<f32>(0.75, 1.15, 0.7), blade * 0.6);
    return c;
}

// scrub: darker, patchy green-brown
fn scrub(p: vec2<f32>) -> vec3<f32> {
    let n = vnoise(p * 3.5);
    var c = mix(base_color.rgb * vec3<f32>(0.75, 0.85, 0.55), base_color.rgb * vec3<f32>(0.55, 0.62, 0.38), n);
    c *= 0.8 + 0.4 * vnoise(p * 17.0);
    return c;
}

// rail bed (landuse=rail): ballast gravel with scrub and dirt patches — a
// combination of gravel speckle, green-brown scrub clumps and brown dirt
fn rail_bed(p: vec2<f32>) -> vec3<f32> {
    let gravel = vnoise(p * 9.0);
    let dirt = vnoise(p * 2.2 + vec2<f32>(13.7, 3.1));
    let scrub = vnoise(p * 16.0 + vec2<f32>(7.3, 11.9));
    var c = base_color.rgb * (0.82 + 0.30 * gravel);
    c = mix(c, c * vec3<f32>(0.72, 0.82, 0.58), smoothstep(0.52, 0.72, scrub) * 0.65);
    c = mix(c, c * vec3<f32>(0.78, 0.66, 0.50), smoothstep(0.55, 0.80, dirt) * 0.55);
    return c;
}

// tree canopy (`natural=tree` points): a radial gradient simulating a
// sunlit crown — bright center, shaded rim, leaf noise. Unlike the surface
// patterns this is not anchored to the world grid: `uv` is the point's unit
// disk (0 at the tree center, 1 on the rim), set per-vertex in mesh.rs.
fn tree_canopy(uv: vec2<f32>) -> vec3<f32> {
    let r = length(uv);
    let n = vnoise(uv * 6.0) * 0.6 + vnoise(uv * 17.0) * 0.4;
    // crown shading: bright center fading to a darker rim
    var c = base_color.rgb * (1.20 - 0.45 * r * r);
    // sunlit highlight on one side of the crown
    let hl = 1.0 - smoothstep(0.0, 0.85, length(uv - vec2<f32>(-0.35, 0.35)));
    c = mix(c, c * vec3<f32>(1.12, 1.16, 0.90), hl * 0.5);
    // leaf noise
    c *= 0.88 + 0.24 * n;
    return c;
}

// One wind-wave train: a sine whose crests are stretched along one
// direction (anisotropic `along`/`across` scaling) and meander gently —
// the warp noise varies quickly ALONG the crest and slowly across it, so
// crest lines wave instead of running ruler-straight or blobbing.
fn wave_train(p: vec2<f32>, ca: f32, sa: f32, along: f32, across: f32, warp: f32, off: f32) -> f32 {
    let q = vec2<f32>((p.x * ca + p.y * sa) * along, (p.y * ca - p.x * sa) * across);
    let m = vnoise(vec2<f32>(q.x * 1.6 + off, q.y * 0.256 + off * 1.7)) - 0.5;
    return sin((q.y + q.x * 0.10 + m * warp) * 6.2831853 + off);
}

// water (`natural=water`, `amenity=fountain`): a choppy wind-ripple surface
// seen from above — three interfering wave trains plus patchy specular
// glints where the crests catch the light. No low-frequency brightness
// blobs (those read as smoke): every term is zero-mean around the base
// color — the sines average out over their period, the interference
// products of the independent trains average out, and the glint peak's
// mean (0.0424, measured numerically over the pattern domain, glitter
// mask included: 100M+ samples, E[pow(max(w0,0),8)] ≈ 0.1367 × E[mask] ≈
// 0.310, mask uncorrelated with the crests) is subtracted — so the
// pattern's static average IS the base color and the solid low-zoom
// stand-in matches seamlessly.
fn water(p: vec2<f32>) -> vec3<f32> {
    let w0 = wave_train(p, 1.0, 0.0, 0.8, 2.6, 0.55, 3.1);
    let w1 = wave_train(p, 0.5, 0.8660254, 0.7, 2.2, 0.45, 11.3);
    let w2 = wave_train(p, -0.5, 0.8660254, 0.9, 3.0, 0.5, 5.9);
    // interference chop of the three trains (zero-mean)
    let chop = w0 * w1 * 0.6 + w1 * w2 * 0.4;
    // patchy sun glitter: sharp peaks on the first train's crests, only
    // where the mask noise is high, mean subtracted (see above)
    let mk = clamp((vnoise(p * 3.2 + vec2<f32>(21.7, 4.3)) - 0.45) / 0.35, 0.0, 1.0);
    let mask = mk * mk * (3.0 - 2.0 * mk);
    let glint = pow(max(w0, 0.0), 8.0) * mask - 0.0424;
    var c = base_color.rgb * (1.0 + 0.10 * chop + 0.03 * w0);
    c += vec3<f32>(0.12, 0.125, 0.12) * glint;   // specular sparkle
    c += vec3<f32>(0.010, 0.004, -0.008) * w0;  // crests warmer, troughs deeper blue
    return c;
}

// Static average of each pattern over one cell (integrated numerically
// from the pattern functions above), as a multiplier on the base color plus a
// small additive term. Used for solid rendering when patterns are off (low
// zoom / 255+kind) and as the low-detail end of the zoom LOD fade, so the
// pattern <-> solid transition is seamless and subpixel patterns neither
// alias nor flicker. Keep in sync with Pattern::avg_factor / avg_add in
// src/layers/mod.rs. The tree canopy's "cell" is the point's unit disk.
const AVG_F: array<vec3<f32>, 9> = array<vec3<f32>, 9>(
    vec3<f32>(1.0, 1.0, 1.0),       // asphalt
    vec3<f32>(0.878, 0.878, 0.878),   // paving stone
    vec3<f32>(0.783, 0.783, 0.783),   // sett
    vec3<f32>(0.989, 1.006, 0.987),   // grass
    vec3<f32>(0.650, 0.735, 0.465),   // scrub
    vec3<f32>(0.886, 0.879, 0.798),   // rail bed
    vec3<f32>(0.993, 0.998, 0.970),   // tree canopy
    vec3<f32>(1.0, 1.0, 1.0),         // water (zero-mean by construction)
    vec3<f32>(0.801, 0.801, 0.801),   // pebblestone
);
const AVG_ADD: array<vec3<f32>, 9> = array<vec3<f32>, 9>(
    vec3<f32>(0.0012, 0.0012, 0.0012), // asphalt speckle
    vec3<f32>(0.0, 0.0, 0.0),
    vec3<f32>(0.0, 0.0, 0.0),
    vec3<f32>(0.0, 0.0, 0.0),
    vec3<f32>(0.0, 0.0, 0.0),
    vec3<f32>(0.0, 0.0, 0.0),
    vec3<f32>(0.0, 0.0, 0.0),
    vec3<f32>(0.0, 0.0, 0.0),
    vec3<f32>(0.0, 0.0, 0.0),
);

@fragment
fn fragment(in: VertexOutput) -> @location(0) vec4<f32> {
    let cell = data.z;
    var kind = u32(data.w + 0.5);
    // cell-space coordinates, continuous across tiles via the phase uniform
    let p = in.uv / cell + data.xy;
    var rgb: vec3<f32>;
    if kind >= 255u {
        // solid rendering (low zoom): the pattern's static average color
        let k = kind - 255u;
        rgb = base_color.rgb * AVG_F[k] + AVG_ADD[k];
    } else {
        switch kind {
            case 1u: { rgb = paving_stone(p); }
            case 2u: { rgb = sett(p); }
            case 3u: { rgb = grass(p); }
            case 4u: { rgb = scrub(p); }
            case 5u: { rgb = rail_bed(p); }
            case 6u: { rgb = tree_canopy(in.uv); }
            case 7u: { rgb = water(p); }
            case 8u: { rgb = pebblestone(p); }
            default: { rgb = asphalt(p); }
        }
        // zoom LOD: below the pattern's ramp end the high-frequency pattern
        // features alias when the viewport changes; fade them out toward the
        // pattern's static average so the surface stays stable. detail = 1
        // above the ramp end (zoom 20; sett/paving stone 22 — their thin
        // joints/gaps alias earliest), 0 at zoom 18 and below (where patterns
        // are off entirely and the solid path above runs).
        let detail = clamp(lod.x, 0.0, 1.0);
        let avg = base_color.rgb * AVG_F[kind] + AVG_ADD[kind];
        rgb = mix(avg, rgb, detail);
    }
    return vec4<f32>(rgb, base_color.a);
}
