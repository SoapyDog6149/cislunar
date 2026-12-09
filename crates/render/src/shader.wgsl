// Nova-C IM-3 look-dev shader (Phase 3).
// Camera-relative f32 positions; reversed-Z depth (clear 0, GreaterEqual).
// Alpha from albedo.a feathers the NAC patch over the LDEM/WAC globe.

struct FrameUniforms {
    view_proj: mat4x4<f32>,
    sun_dir_world: vec3<f32>,
    _pad0: f32,
    camera_pos_world_f32: vec3<f32>,
    _pad1: f32,
    ambient: f32,
    exposure: f32,
    _pad2: f32,
    _pad3: f32,
};

@group(0) @binding(0) var<uniform> frame: FrameUniforms;
@group(1) @binding(0) var albedo_tex: texture_2d<f32>;
@group(1) @binding(1) var albedo_samp: sampler;

struct VsIn {
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) uv: vec2<f32>,
};

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) normal: vec3<f32>,
    @location(1) uv: vec2<f32>,
};

@vertex
fn vs_main(in: VsIn) -> VsOut {
    var out: VsOut;
    out.clip_pos = frame.view_proj * vec4<f32>(in.position, 1.0);
    out.normal = in.normal;
    out.uv = in.uv;
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let n = normalize(in.normal);
    let tex = textureSample(albedo_tex, albedo_samp, in.uv);
    let albedo = tex.rgb;
    let ndotl = max(dot(n, normalize(frame.sun_dir_world)), 0.0);
    let lit = albedo * (frame.ambient + ndotl);
    let color = lit * frame.exposure;
    return vec4<f32>(color, tex.a);
}
