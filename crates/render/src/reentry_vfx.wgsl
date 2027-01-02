// Clean-room wind-frame reentry bow-shock plasma & wake shader (inspired by Firefly).
// Zero upstream code or textures. Strictly gated off during `llo` benchmark.
// Driven solely by Sutton-Graves + radiative flux, Mach, and density (no fake altitude ramp).

struct ReentryUniforms {
    view_proj: mat4x4<f32>,
    flow_dir_intensity: vec4<f32>, // xyz: incoming airflow unit dir, w: normalized heat flux [0..1]
    params: vec4<f32>,             // x: mach, y: char_progress [0..1], z: time_s, w: is_breakup
};

@group(0) @binding(0) var<uniform> rfx: ReentryUniforms;

struct VsIn {
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
};

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) local_pos: vec3<f32>,
    @location(1) local_nrm: vec3<f32>,
};

@vertex
fn vs_bow_shock(in: VsIn) -> VsOut {
    var out: VsOut;
    out.clip_pos = rfx.view_proj * vec4<f32>(in.position, 1.0);
    out.local_pos = in.position;
    out.local_nrm = normalize(in.normal);
    return out;
}

@fragment
fn fs_bow_shock(in: VsOut) -> @location(0) vec4<f32> {
    let inten = clamp(rfx.flow_dir_intensity.w, 0.0, 2.0);
    if (inten <= 0.001) {
        discard;
    }
    let flow = normalize(rfx.flow_dir_intensity.xyz);
    let windward = clamp(dot(in.local_nrm, -flow), 0.0, 1.0);
    // Supersonic bow-shock compression ripples along wake
    let ripple = 0.85 + 0.15 * sin(dot(in.local_pos, flow) * 14.0 - rfx.params.z * 28.0);
    // Physical plasma emission spectrum: incandescent white-orange stagnation core -> violet-blue ionized wake
    let core_col = vec3<f32>(1.6, 0.72, 0.24);
    let hot_col = vec3<f32>(2.4, 1.65, 0.95);
    let ion_wake = vec3<f32>(0.36, 0.30, 1.35);
    let col = mix(ion_wake, mix(core_col, hot_col, pow(windward, 2.2)), smoothstep(0.05, 0.55, windward));
    let breakup_boost = mix(1.0, 1.65, rfx.params.w);
    let alpha = clamp((0.18 + 0.72 * pow(windward, 1.4)) * min(inten, 1.0) * ripple, 0.0, 0.95);
    return vec4<f32>(col * inten * ripple * breakup_boost, alpha);
}
