// Props (3D objects of the iso drive mode): vertex color x tint, lambert
// shaded with a fixed world-space light so the low-poly geometry reads as
// 3D under the tilted camera. The vertex stage is bevy's standard mesh2d
// one (positions, normals, colors from the mesh attributes).

#import bevy_sprite::mesh2d_vertex_output::VertexOutput

@group(2) @binding(0) var<uniform> tint: vec4<f32>;

@fragment
fn fragment(in: VertexOutput) -> @location(0) vec4<f32> {
    // fixed sun-like light from above, slightly front-left in world space
    let light = normalize(vec3<f32>(-0.35, -0.25, 0.90));
    let n = normalize(in.world_normal);
    // two-sided shading: back faces (seen from inside) keep ambient only
    let diff = max(dot(n, light), 0.0);
    let shade = 0.45 + 0.55 * diff;
    let c = in.color.rgb * tint.rgb * shade;
    return vec4<f32>(c, in.color.a * tint.a);
}
