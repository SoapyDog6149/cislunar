// Clean-room volumetric explosion fireball/soot/shock-ring vs vacuum flash shader
// (inspired by IshiakiZ/ksp-volumetric-explosions, CC BY 4.0 — reimplemented clean-room).
// Strictly gated off during `llo` benchmark.

struct BlastUniforms {
    view_proj: mat4x4<f32>,
    center_age: vec4<f32>,    // xyz: cam-rel center (m), w: age_s
    regime_scale: vec4<f32>,  // x: radius_m, y: rho_kg_m3 (0 = vacuum), z: energy_norm, w: seed
};

@group(0) @binding(0) var<uniform> b: BlastUniforms;

struct VsIn {
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
};

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) nrm: vec3<f32>,
    @location(1) world_off: vec3<f32>,
};

@vertex
fn vs_blast(in: VsIn) -> VsOut {
    var out: VsOut;
    let p = b.center_age.xyz + in.position * b.regime_scale.x;
    out.clip_pos = b.view_proj * vec4<f32>(p, 1.0);
    out.nrm = normalize(in.normal);
    out.world_off = in.position;
    return out;
}

fn blackbody_approx(temp_norm: f32) -> vec3<f32> {
    let t = clamp(temp_norm, 0.0, 1.0);
    let soot = vec3<f32>(0.06, 0.055, 0.05);
    let ember = vec3<f32>(1.8, 0.42, 0.08);
    let core = vec3<f32>(3.2, 2.2, 1.15);
    return mix(soot, mix(ember, core, smoothstep(0.35, 0.85, t)), smoothstep(0.08, 0.55, t));
}

@fragment
fn fs_blast(in: VsOut) -> @location(0) vec4<f32> {
    let age = b.center_age.w;
    let rho = b.regime_scale.y;
    let is_atmo = smoothstep(0.0001, 0.02, rho);
    let turb = 0.5 + 0.5 * sin(in.world_off.x * 6.0 + b.regime_scale.w)
        * cos(in.world_off.y * 7.0 - age * 2.5)
        * sin(in.world_off.z * 5.0 + age * 1.8);

    // Atmospheric regime: turbulent cooling fireball -> dense black soot smoke
    let temp_atmo = exp(-age * 0.55) * (0.45 + 0.75 * turb);
    let col_atmo = blackbody_approx(temp_atmo) * b.regime_scale.z;
    let alpha_atmo = clamp((1.0 - exp(-age * 6.0)) * exp(-age * 0.14) * (0.65 + 0.35 * turb), 0.0, 0.96);

    // Vacuum regime: crisp fast radial hot-gas flash, ZERO buoyant soot cloud
    let flash = exp(-age * 3.8);
    let col_vac = vec3<f32>(2.8, 2.1, 1.45) * flash * b.regime_scale.z;
    let alpha_vac = clamp(flash * 0.85, 0.0, 0.90);

    return vec4<f32>(mix(col_vac, col_atmo, is_atmo), mix(alpha_vac, alpha_atmo, is_atmo));
}
