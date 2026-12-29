// Visible 0.53-degree limb-darkened HDR solar disc aligned strictly to ephemeris L_sun.
// Drawn at reversed-Z depth 0.0 (infinity) after opaque Moon & spacecraft with GreaterEqual
// depth test so the lunar limb and Nova-C silhouette naturally occlude the solar disc per pixel.

struct SunUniforms {
    view_proj: mat4x4<f32>,
    // xyz = unit sun_dir_world, w = solar half-angle rad (0.004642 rad -> 0.532 deg diameter)
    sun_dir_half: vec4<f32>,
    // xyz = billboard right, w = quad half-angle rad
    quad_right: vec4<f32>,
    // xyz = billboard up, w = hdr radiance gain
    quad_up: vec4<f32>,
};

@group(0) @binding(0) var<uniform> u: SunUniforms;

struct VsIn {
    @location(0) corner: vec3<f32>,
    @location(1) _n: vec3<f32>,
    @location(2) uv: vec2<f32>,
};

struct VsOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) ray_dir: vec3<f32>,
};

@vertex
fn vs_sun(in: VsIn) -> VsOut {
    let sun_dir = normalize(u.sun_dir_half.xyz);
    let q_half = u.quad_right.w;
    let dir = normalize(
        sun_dir
            + u.quad_right.xyz * (in.corner.x * tan(q_half))
            + u.quad_up.xyz * (in.corner.y * tan(q_half)),
    );
    let far_m = 1.0e9;
    var clip = u.view_proj * vec4<f32>(dir * far_m, 1.0);
    // Reversed-Z infinity plane.
    clip.z = 0.0;
    var out: VsOut;
    out.clip = clip;
    out.ray_dir = dir;
    return out;
}

@fragment
fn fs_sun(in: VsOut) -> @location(0) vec4<f32> {
    let sun_dir = normalize(u.sun_dir_half.xyz);
    let d = normalize(in.ray_dir);
    let cos_th = clamp(dot(d, sun_dir), -1.0, 1.0);
    let th = acos(cos_th);
    let r_sun = max(u.sun_dir_half.w, 1e-4);
    let r_norm = th / r_sun;
    if (r_norm > 4.5) {
        discard;
    }

    // Crisp 0.53-deg photosphere with physical solar limb darkening (Eddington u = 0.6)
    // plus tight inner vacuum corona feeding the HDR optical bloom pass.
    let aa = max(fwidth(r_norm), 0.02);
    let disc_mask = 1.0 - smoothstep(1.0 - aa, 1.0 + aa, r_norm);
    let mu = sqrt(max(1.0 - min(r_norm * r_norm, 1.0), 0.0));
    let limb_dark = 0.40 + 0.60 * mu;
    let photosphere = vec3<f32>(1.00, 0.975, 0.935) * (42.0 * limb_dark * disc_mask);

    let corona_r = max(r_norm - 0.96, 0.0);
    let inner_corona = vec3<f32>(1.00, 0.96, 0.90) * (2.6 * exp(-corona_r * 3.2) * (1.0 - disc_mask * 0.7));
    let color = (photosphere + inner_corona) * u.quad_up.w;
    return vec4<f32>(color, 1.0);
}
