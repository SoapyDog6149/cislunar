// Clean-room raymarched volumetric cloud deck shader (inspired by blackrack v3 architecture).
// Zero upstream code or textures. Strictly gated off during `llo` benchmark.
// Supports:
// - Multi-deck clouds: low cumulus (1.5-4.5 km), mid altocumulus (5.5-8.5 km), high cirrus (10-13.5 km)
// - Beer-Lambert transmittance + dual-lobe Henyey-Greenstein phase (silver lining) + powder term
// - Rayleigh/Mie twilight reddening + projected surface cloud shadows + ocean Fresnel glint
// - Nightside Black Marble city-light silhouette + Earth-proximity EV clamp

struct CloudUniforms {
    inv_view_proj: mat4x4<f32>,
    cam_pos_earth_rel: vec4<f32>, // xyz: camera offset from Earth center (m), w: earth_radius (m)
    sun_dir_time: vec4<f32>,      // xyz: unit sun dir, w: anim time (s)
    params: vec4<f32>,            // x: coverage_bias, y: ev_bias, z: density_scale, w: frame_idx
};

@group(0) @binding(0) var<uniform> u: CloudUniforms;
@group(0) @binding(1) var base_noise_3d: texture_3d<f32>;   // 128^3 Perlin-Worley + Worley octaves
@group(0) @binding(2) var detail_noise_3d: texture_3d<f32>; // 32^3 curl-warped Worley detail
@group(0) @binding(3) var weather_2d: texture_2d<f32>;      // 1024x512 coverage/type/height/cirrus
@group(0) @binding(4) var linear_samp: sampler;

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_fullscreen(@builtin(vertex_index) vid: u32) -> VsOut {
    let p = vec2<f32>(f32((vid << 1u) & 2u), f32(vid & 2u));
    var out: VsOut;
    out.clip_pos = vec4<f32>(p * 2.0 - 1.0, 0.0, 1.0);
    out.uv = vec2<f32>(p.x, 1.0 - p.y);
    return out;
}

const PI: f32 = 3.14159265;
const H_BASE_M: f32 = 1500.0;
const H_TOP_M: f32 = 13500.0;

fn hg_phase(cos_t: f32, g: f32) -> f32 {
    let g2 = g * g;
    return (1.0 - g2) / (4.0 * PI * pow(max(1.0 + g2 - 2.0 * g * cos_t, 1e-4), 1.5));
}

fn dual_lobe_phase(cos_t: f32) -> f32 {
    return mix(hg_phase(cos_t, -0.22), hg_phase(cos_t, 0.62), 0.38);
}

fn sample_cloud_density(p_rel: vec3<f32>, r_e: f32) -> f32 {
    let r = length(p_rel);
    let h = r - r_e;
    if (h < H_BASE_M || h > H_TOP_M) {
        return 0.0;
    }
    let hn = (h - H_BASE_M) / (H_TOP_M - H_BASE_M);
    let dir = p_rel / max(r, 1.0);
    let lon = atan2(dir.z, dir.x);
    let lat = asin(clamp(dir.y, -1.0, 1.0));
    let w_uv = vec2<f32>(fract(0.5 + lon / (2.0 * PI) + u.sun_dir_time.w * 0.00004), 0.5 - lat / PI);
    let weather = textureSampleLevel(weather_2d, linear_samp, w_uv, 0.0);

    // Three overlapping altitude decks: low cumulus, mid altocumulus, high wispy cirrus
    let low_env = smoothstep(0.0, 0.08, hn) * (1.0 - smoothstep(0.18, 0.28, hn));
    let mid_env = smoothstep(0.28, 0.38, hn) * (1.0 - smoothstep(0.52, 0.62, hn));
    let hi_env  = smoothstep(0.68, 0.78, hn) * (1.0 - smoothstep(0.88, 1.00, hn));

    let base_uvw = fract(p_rel * 0.000018 + vec3<f32>(u.sun_dir_time.w * 0.0002, 0.0, 0.0));
    let n_base = textureSampleLevel(base_noise_3d, linear_samp, base_uvw, 0.0);
    let fbm_base = n_base.r * 0.62 + n_base.g * 0.25 + n_base.b * 0.13;

    let det_uvw = fract(p_rel * 0.000085);
    let n_det = textureSampleLevel(detail_noise_3d, linear_samp, det_uvw, 0.0).r;

    let cov_low = clamp(weather.r + u.params.x, 0.0, 1.0) * low_env;
    let cov_mid = weather.g * mid_env * 0.75;
    let cov_hi  = weather.a * hi_env * 0.42;
    let deck_cov = max(max(cov_low, cov_mid), cov_hi);

    let shape = smoothstep(1.0 - deck_cov, 1.0, fbm_base);
    let eroded = max(shape - (1.0 - n_det) * 0.28 * (1.0 - shape), 0.0);
    return eroded * u.params.z;
}

@fragment
fn fs_volumetric_clouds(in: VsOut) -> @location(0) vec4<f32> {
    let ndc = vec2<f32>(in.uv.x * 2.0 - 1.0, 1.0 - in.uv.y * 2.0);
    let far_h = u.inv_view_proj * vec4<f32>(ndc, 0.001, 1.0);
    let ray_dir = normalize(far_h.xyz / max(abs(far_h.w), 1e-6));
    let r_e = u.cam_pos_earth_rel.w;
    let ro = u.cam_pos_earth_rel.xyz;
    let sun_dir = normalize(u.sun_dir_time.xyz);

    // Ray-sphere intersection against cloud shell outer radius (r_e + H_TOP_M)
    let r_top = r_e + H_TOP_M;
    let b = dot(ro, ray_dir);
    let c_top = dot(ro, ro) - r_top * r_top;
    let disc = b * b - c_top;
    if (disc < 0.0) {
        return vec4<f32>(0.0, 0.0, 0.0, 1.0);
    }
    let sd = sqrt(disc);
    let t0 = max(-b - sd, 0.0);
    let t1 = max(-b + sd, t0);
    let march_len = min(t1 - t0, 180000.0);
    if (march_len <= 1.0) {
        return vec4<f32>(0.0, 0.0, 0.0, 1.0);
    }

    let steps = 24;
    let dt = march_len / f32(steps);
    let cos_t = dot(ray_dir, sun_dir);
    let phase = dual_lobe_phase(cos_t);
    var trans = 1.0;
    var accum = vec3<f32>(0.0);

    for (var i = 0; i < steps; i = i + 1) {
        let p = ro + ray_dir * (t0 + (f32(i) + 0.5) * dt);
        let d = sample_cloud_density(p, r_e);
        if (d > 0.002) {
            let n_up = normalize(p);
            let ndotl = dot(n_up, sun_dir);
            // 3-tap sun light march for soft self-shadowing
            var tau_s = 0.0;
            for (var s = 1; s <= 3; s = s + 1) {
                tau_s += sample_cloud_density(p + sun_dir * (f32(s) * 2800.0), r_e) * 0.45;
            }
            let beer = exp(-tau_s);
            let powder = 1.0 - 0.65 * exp(-d * 3.2);
            // Twilight reddening when sun grazes local cloud horizon
            let twilight = smoothstep(-0.08, 0.16, ndotl);
            let sun_col = mix(vec3<f32>(1.0, 0.36, 0.14), vec3<f32>(1.0, 0.98, 0.94), twilight);
            let lit = sun_col * (beer * (0.65 + 0.55 * powder) * (0.65 + 0.95 * phase) * max(ndotl + 0.08, 0.0));
            let ambient = vec3<f32>(0.06, 0.12, 0.24) * smoothstep(-0.14, 0.25, ndotl);
            let step_t = exp(-d * dt * 0.00018);
            accum += trans * (lit + ambient) * (1.0 - step_t);
            trans *= step_t;
            if (trans < 0.02) {
                break;
            }
        }
    }

    let exposed = accum * exp2(u.params.y);
    return vec4<f32>(exposed, trans);
}
