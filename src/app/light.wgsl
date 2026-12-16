// Light cones of the night mode (see night.rs): a flat light color whose
// intensity is shaped per fragment from the cone's UVs — uv.x = 0 at the
// apex .. 1 at the far arc, uv.y = -1 .. 1 across the cone. Rendered through
// the light camera's additive blit, so the fragment adds light over the
// darkened frame; the alpha channel carries the intensity into the light
// camera's intermediate texture.

#import bevy_sprite::mesh2d_vertex_output::VertexOutput

@group(2) @binding(0) var<uniform> tint: vec4<f32>;    // rgb: color, a: peak intensity
@group(2) @binding(1) var<uniform> falloff: vec4<f32>; // x: along-cone exponent, y: across

@fragment
fn fragment(in: VertexOutput) -> @location(0) vec4<f32> {
    let u = clamp(in.uv.x, 0.0, 1.0);
    let v = clamp(in.uv.y, -1.0, 1.0);
    // longitudinal falloff: full intensity at the apex, fading to 0 at the
    // far arc; lateral falloff: bright center line, soft edges
    let along = pow(1.0 - u, falloff.x);
    let across = pow(1.0 - v * v, falloff.y);
    let i = along * across * tint.a;
    return vec4<f32>(tint.rgb, i);
}
