// Clean-room volumetric raymarched cloud pipeline (inspired by blackrack v3 architecture).
// Zero upstream code, shaders, or textures. Strictly gated OFF during lunar `llo` parity.
//
// Three live GPU render passes:
//   1. `fs_cloud_raymarch`  (half-res 960x540 -> Rgba16Float color+trans, R32Float cloud depth)
//      - 64 primary view-ray steps + 6 directional sun light-march steps + 1 macro tap
//      - Tileable 128^3 Perlin-Worley base volume + 32^3 curl/Worley detail volume
//      - Real 2048x1024 weather/coverage/type/cirrus map derived from NASA Blue Marble Clouds
//      - Multi-deck clouds: low cumulus (1.5-4.8 km), mid altocumulus (5.5-8.5 km), high cirrus (10.2-13.5 km)
//      - Beer-Lambert multi-scattering, powder effect, dual-lobe Henyey-Greenstein (g1=+0.70, g2=-0.25)
//      - Cancellation-free ray-sphere math from f64 CPU scalars + full-res scene depth termination
//   2. `fs_cloud_reproject` (half-res 960x540 ping-pong temporal accumulation + 3x3 variance clamp)
//   3. `fs_cloud_composite` (full-res 1920x1080 4-tap depth-aware bilateral upsample into HDR target)

struct CloudUniforms {
    inv_view_proj: mat4x4<f32>,
    prev_view_proj: mat4x4<f32>,
    // xyz: unit camera direction in Z-up ECEF, w: earth mean radius R_E (m)
    cam_dir_re: vec4<f32>,
    // xyz: unit radial up at camera (same as cam_dir), w: h_cam_m (f64-derived)
    up_cam_h: vec4<f32>,
    // xyz: unit camera forward in Z-up ECEF, w: r_cam = R_E + h_cam_m
    cam_fwd_rc: vec4<f32>,
    // xyz: unit sun dir in Z-up ECEF, w: anim time (s)
    sun_dir_time: vec4<f32>,
    // x: c_ground = h*(2R+h), y: c_base = (h-H_BASE)*(2R+h+H_BASE),
    // z: c_top = (h-H_TOP)*(2R+h+H_TOP), w: z_near (m)
    spheres: vec4<f32>,
    // x: coverage_bias, y: density_scale, z: frame_idx, w: max_march_len_m
    params0: vec4<f32>,
    // x: half_w, y: half_h, z: full_w, w: full_h
    params1: vec4<f32>,
    // xyz: camera position modulo base noise tile period (m), w: local_cumulus_boost (0..1)
    cam_mod_base: vec4<f32>,
    // xyz: camera position modulo detail noise tile period (m), w: ksc_lat_rad
    cam_mod_det: vec4<f32>,
    // x: ksc_lon_rad, y: cloud_alt_bias_m, z: ev_scale, w: reset_history (0/1)
    ksc_params: vec4<f32>,
};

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

const PI: f32 = 3.141592653589793;
const TAU: f32 = 6.283185307179586;
const H_BASE_M: f32 = 1500.0;
const H_TOP_M: f32 = 13500.0;
const PRIMARY_STEPS: i32 = 64;
const LIGHT_STEPS: i32 = 6;
const BASE_TILE_PERIOD_M: f32 = 220000.0;
const DET_TILE_PERIOD_M: f32 = 28000.0;

// ---- Group 0 bindings for Pass 1: Raymarch ----
@group(0) @binding(0) var<uniform> u: CloudUniforms;
@group(0) @binding(1) var base_noise_3d: texture_3d<f32>;
@group(0) @binding(2) var detail_noise_3d: texture_3d<f32>;
@group(0) @binding(3) var weather_2d: texture_2d<f32>;
@group(0) @binding(4) var scene_depth_tex: texture_depth_2d;
@group(0) @binding(5) var linear_samp: sampler;

// ---- Group 0 bindings for Pass 2: Temporal Reprojection ----
@group(0) @binding(0) var<uniform> u_rep: CloudUniforms;
@group(0) @binding(1) var cloud_cur_tex: texture_2d<f32>;
@group(0) @binding(2) var cloud_depth_cur_tex: texture_2d<f32>;
@group(0) @binding(3) var cloud_hist_tex: texture_2d<f32>;
@group(0) @binding(4) var cloud_hist_samp: sampler;

// ---- Group 0 bindings for Pass 3: Bilateral Upsample Composite ----
@group(0) @binding(0) var<uniform> u_cmp: CloudUniforms;
@group(0) @binding(1) var cloud_resolved_tex: texture_2d<f32>;
@group(0) @binding(2) var cloud_depth_res_tex: texture_2d<f32>;
@group(0) @binding(3) var full_scene_depth_tex: texture_depth_2d;
@group(0) @binding(4) var cmp_samp: sampler;

fn hg_phase(cos_t: f32, g: f32) -> f32 {
    let g2 = g * g;
    return (1.0 - g2) / (4.0 * PI * pow(max(1.0 + g2 - 2.0 * g * cos_t, 1e-4), 1.5));
}

fn dual_lobe_phase(cos_t: f32) -> f32 {
    return 0.62 * hg_phase(cos_t, 0.70) + 0.38 * hg_phase(cos_t, -0.25);
}

fn ign_jitter(pix: vec2<f32>, frame_idx: f32) -> f32 {
    let base = fract(52.9829189 * fract(dot(pix, vec2<f32>(0.06711056, 0.00583715))));
    return fract(base + frame_idx * 0.61803398875);
}

fn remap(v: f32, lo0: f32, hi0: f32, lo1: f32, hi1: f32) -> f32 {
    return lo1 + (clamp(v, lo0, hi0) - lo0) / max(hi0 - lo0, 1e-5) * (hi1 - lo1);
}

// Local fair-weather cumulus street field near KSC (matches earth.wgsl cloud shadow lookup!).
fn ksc_local_weather_override(lat: f32, lon: f32, base_w: vec4<f32>, ksc_lat: f32, ksc_lon: f32, boost: f32) -> vec4<f32> {
    if (boost <= 0.001) {
        return base_w;
    }
    let dlat = (lat - ksc_lat) * 111.32; // km
    let dlon = (lon - ksc_lon) * (111.32 * cos(ksc_lat)); // km
    let r_km = sqrt(dlat * dlat + dlon * dlon);
    let mask = (1.0 - smoothstep(40.0, 190.0, r_km)) * boost;
    if (mask <= 0.001) {
        return base_w;
    }
    // Separated sea-breeze cumulus towers with guaranteed clear-air camera bubble & sunlit KSC corridor.
    let u_b = dlon * 0.90 + dlat * 0.42;
    let v_b = -dlon * 0.42 + dlat * 0.90;
    let cam_clear = smoothstep(7.0, 14.0, length(vec2<f32>(dlat + 29.8, dlon + 13.3)));
    let ksc_win = smoothstep(8.0, 20.0, length(vec2<f32>((dlat + 5.0) * 0.85, (dlon + 1.5) * 1.15)));
    let f1 = sin(u_b * 0.21 + sin(v_b * 0.13) * 1.4) * cos(v_b * 0.19 - sin(u_b * 0.11) * 1.2);
    let f2 = sin(u_b * 0.43 - v_b * 0.37 + 1.3) * 0.5 + 0.5;
    let raw_cells = clamp(f1 * 0.55 + 0.45 + (f2 - 0.5) * 0.35, 0.0, 1.0);
    let cells = smoothstep(0.46, 0.84, raw_cells);
    let low_cov = clamp(cells * (0.28 + 0.72 * ksc_win) * cam_clear * 0.92, 0.0, 0.92);
    let mid_cov = smoothstep(0.62, 0.92, f2 * (0.5 + 0.5 * sin(v_b * 0.11 + 0.7))) * cam_clear * 0.40;
    let tower = smoothstep(0.55, 0.92, cells) * 0.88;
    let cirrus = smoothstep(0.48, 0.88, sin(v_b * 0.065 - u_b * 0.045 + 0.8) * 0.5 + 0.5) * 0.42;
    return mix(base_w, vec4<f32>(low_cov, mid_cov, tower, cirrus), mask);
}

fn dir_to_equirect_uv(dir: vec3<f32>, time_s: f32) -> vec2<f32> {
    let lon = atan2(dir.y, dir.x);
    let lat = asin(clamp(dir.z, -1.0, 1.0));
    return vec2<f32>(fract(0.5 + lon / TAU + time_s * 0.000018), clamp(0.5 - lat / PI, 0.001, 0.999));
}

// Evaluate height above R_E at ray distance t without f32 cancellation.
fn ray_alt_m(t: f32, b: f32, c_ground: f32, r_e: f32) -> f32 {
    let d2 = c_ground + t * (2.0 * b + t);
    let r = sqrt(max(r_e * r_e + d2, 1.0));
    return d2 / (r + r_e);
}

fn sample_cloud_density(p_rel: vec3<f32>, h_m: f32, w_dir: vec3<f32>, cheap: bool) -> f32 {
    let h_shifted = h_m - u.ksc_params.y;
    if (h_shifted < H_BASE_M || h_shifted > H_TOP_M) {
        return 0.0;
    }
    let hn = (h_shifted - H_BASE_M) / (H_TOP_M - H_BASE_M);
    let lat = asin(clamp(w_dir.z, -1.0, 1.0));
    let lon = atan2(w_dir.y, w_dir.x);
    let w_uv = dir_to_equirect_uv(w_dir, u.sun_dir_time.w);
    let weather_raw = textureSampleLevel(weather_2d, linear_samp, w_uv, 0.0);
    let weather = ksc_local_weather_override(
        lat, lon, weather_raw, u.cam_mod_det.w, u.ksc_params.x, u.cam_mod_base.w
    );

    // Three physically distinct altitude decks:
    //  - Low cumulus/stratocumulus (1.5 - 4.8 km, taller towers with weather.b)
    //  - Mid altocumulus (5.5 - 8.5 km)
    //  - High wispy cirrus (10.2 - 13.5 km)
    let low_top = mix(0.26, 0.44, weather.b);
    let low_env = smoothstep(0.0, 0.04, hn) * (1.0 - smoothstep(low_top * 0.55, low_top, hn));
    let mid_env = smoothstep(0.32, 0.40, hn) * (1.0 - smoothstep(0.50, 0.60, hn));
    let hi_env  = smoothstep(0.70, 0.78, hn) * (1.0 - smoothstep(0.88, 1.00, hn));

    let cov_low = clamp(weather.r + u.params0.x, 0.0, 1.0);
    let cov_mid = clamp(weather.g + u.params0.x * 0.45, 0.0, 1.0);
    let cov_hi  = clamp(weather.a, 0.0, 1.0);
    let max_env = max(cov_low * low_env, max(cov_mid * mid_env * 0.78, cov_hi * hi_env * 0.46));
    if (max_env < 0.015) {
        return 0.0;
    }

    // Precision-safe tileable 3D coordinates (wrapped on CPU in f64!).
    let drift_b = vec3<f32>(u.sun_dir_time.w * 12.0, u.sun_dir_time.w * 4.0, 0.0);
    let global_freq = mix(1.0 / BASE_TILE_PERIOD_M, 1.0 / 32000.0, u.cam_mod_base.w);
    let base_uvw = fract((u.cam_mod_base.xyz + p_rel + drift_b) * global_freq + vec3<f32>(0.0, 0.0, hn * 0.55));
    let n_base = textureSampleLevel(base_noise_3d, linear_samp, base_uvw, 0.0);

    // Combine Perlin-Worley base (R, mean ~0.25) with higher-octave Worley FBM (G/B/A, mean ~0.50)
    // and normalize the combined distribution into full [0..1] cloud sculpting range.
    let low_freq_fbm = n_base.g * 0.625 + n_base.b * 0.25 + n_base.a * 0.125;
    let raw_shape = mix(n_base.r, low_freq_fbm, 0.52);
    let base_cloud = clamp(remap(raw_shape, 0.18, 0.64, 0.0, 1.0), 0.0, 1.0);

    // Apply coverage threshold BEFORE vertical envelope so moderate coverage yields distinct puffy 3D clouds.
    let d_low = clamp(remap(base_cloud, 1.0 - cov_low * 0.90, 1.0, 0.0, 1.0), 0.0, 1.0)
        * smoothstep(0.10, 0.28, cov_low) * low_env;
    let d_mid = clamp(remap(base_cloud, 1.0 - cov_mid * 0.85, 1.0, 0.0, 1.0), 0.0, 1.0)
        * smoothstep(0.08, 0.24, cov_mid) * mid_env * 0.78;
    // Cirrus: stretched fibrous jet-stream streaks
    let cir_uvw = fract((u.cam_mod_base.xyz + p_rel) * vec3<f32>(0.000004, 0.000018, 0.000012));
    let cir_raw = textureSampleLevel(base_noise_3d, linear_samp, cir_uvw, 0.0).g;
    let cir_n = clamp(remap(cir_raw, 0.28, 0.72, 0.0, 1.0), 0.0, 1.0);
    let d_hi = clamp(remap(cir_n, 1.0 - cov_hi * 0.80, 1.0, 0.0, 1.0), 0.0, 1.0)
        * smoothstep(0.06, 0.22, cov_hi) * hi_env * 0.34;
    var density = max(max(d_low, d_mid), d_hi);

    if (!cheap && density > 0.002) {
        let det_freq = mix(1.0 / DET_TILE_PERIOD_M, 1.0 / 5600.0, u.cam_mod_base.w);
        let det_uvw = fract((u.cam_mod_det.xyz + p_rel + drift_b * 1.4) * det_freq);
        let n_det = textureSampleLevel(detail_noise_3d, linear_samp, det_uvw, 0.0);
        let det_fbm = n_det.r * 0.625 + n_det.g * 0.25 + n_det.b * 0.125;
        // Billowy cumulus tops erode more strongly near edges; crisp wisps near upper crowns.
        let det_mod = mix(det_fbm, 1.0 - det_fbm, clamp(hn * 2.5, 0.0, 1.0));
        density = clamp(remap(density, det_mod * 0.26 * (1.0 - density * 0.55), 1.0, 0.0, 1.0), 0.0, 1.0);
    }

    return density * u.params0.y;
}

// Compute ray entry/exit interval [t0, t1] against the concentric cloud shell [H_BASE_M, H_TOP_M].
fn cloud_shell_interval(b: f32, c_base: f32, c_top: f32, h_cam: f32, t_scene: f32) -> vec2<f32> {
    let disc_top = b * b - c_top;
    if (disc_top < 0.0) {
        return vec2<f32>(1.0, 0.0);
    }
    let s_top = sqrt(disc_top);
    let t_top0 = -b - s_top;
    let t_top1 = -b + s_top;
    if (t_top1 <= 0.0) {
        return vec2<f32>(1.0, 0.0);
    }

    let disc_base = b * b - c_base;
    var t0 = max(t_top0, 0.0);
    var t1 = t_top1;

    if (h_cam > H_TOP_M) {
        // Looking down from orbit: stop at inner cloud base (or solid Earth/terrain first).
        if (disc_base > 0.0) {
            let s_base = sqrt(disc_base);
            let t_base0 = -b - s_base;
            if (t_base0 > t0) {
                t1 = t_base0;
            }
        }
    } else if (h_cam < H_BASE_M) {
        // Looking up from below clouds: start at cloud base.
        if (disc_base > 0.0) {
            let s_base = sqrt(disc_base);
            let t_base1 = -b + s_base;
            if (t_base1 > 0.0) {
                t0 = max(t_base1, 0.0);
            }
        }
    } else {
        // Inside cloud deck (e.g. KSC 3.6 km fly-through!): march immediately from t=0,
        // clipping to lower cloud base if looking down toward terrain/ocean.
        t0 = 0.0;
        if (disc_base > 0.0) {
            let s_base = sqrt(disc_base);
            let t_base0 = -b - s_base;
            if (t_base0 > 0.0) {
                t1 = min(t1, t_base0);
            }
        }
    }

    t1 = min(t1, t_scene);
    t1 = min(t1, t0 + u.params0.w);
    return vec2<f32>(t0, t1);
}

struct RaymarchOut {
    @location(0) color_trans: vec4<f32>,
    @location(1) depth_m: f32,
};

@fragment
fn fs_cloud_raymarch(in: VsOut) -> RaymarchOut {
    let ndc = vec2<f32>(in.uv.x * 2.0 - 1.0, 1.0 - in.uv.y * 2.0);
    let far_h = u.inv_view_proj * vec4<f32>(ndc, 0.001, 1.0);
    let ray_dir = normalize(far_h.xyz / max(abs(far_h.w), 1e-6));
    let r_e = u.cam_dir_re.w;
    let r_cam = u.cam_fwd_rc.w;
    let h_cam = u.up_cam_h.w;
    let up_cam = u.up_cam_h.xyz;
    let cam_dir = u.cam_dir_re.xyz;
    let cam_fwd = u.cam_fwd_rc.xyz;
    let sun_dir = normalize(u.sun_dir_time.xyz);

    // Sample full-res reversed-Z scene depth (max across 2x2 footprint prevents missing thin horizons).
    let full_max = vec2<i32>(max(i32(u.params1.z) - 1, 0), max(i32(u.params1.w) - 1, 0));
    let fp = vec2<i32>(vec2<f32>(in.uv.x * u.params1.z, in.uv.y * u.params1.w));
    let d00 = textureLoad(scene_depth_tex, clamp(fp, vec2<i32>(0), full_max), 0);
    let d10 = textureLoad(scene_depth_tex, clamp(fp + vec2<i32>(1, 0), vec2<i32>(0), full_max), 0);
    let d01 = textureLoad(scene_depth_tex, clamp(fp + vec2<i32>(0, 1), vec2<i32>(0), full_max), 0);
    let d11 = textureLoad(scene_depth_tex, clamp(fp + vec2<i32>(1, 1), vec2<i32>(0), full_max), 0);
    let z_ndc = min(min(d00, d10), min(d01, d11));
    let view_cos = max(dot(ray_dir, cam_fwd), 1e-4);
    let t_scene = select(1.0e9, u.spheres.w / max(z_ndc * view_cos, 1e-7), z_ndc > 1e-6);

    let b = r_cam * dot(up_cam, ray_dir);
    let iv = cloud_shell_interval(b, u.spheres.y, u.spheres.z, h_cam, t_scene);
    let march_len = iv.y - iv.x;
    var out: RaymarchOut;
    if (march_len <= 1.0) {
        out.color_trans = vec4<f32>(0.0, 0.0, 0.0, 1.0);
        out.depth_m = 1.0e8;
        return out;
    }

    // 64 primary steps with golden-ratio animated IGN jitter for smooth temporal convergence.
    let dt = march_len / f32(PRIMARY_STEPS);
    let jitter = ign_jitter(in.clip_pos.xy, u.params0.z);
    let cos_t = dot(ray_dir, sun_dir);
    let phase = dual_lobe_phase(cos_t);
    let phase_ms = dual_lobe_phase(cos_t * 0.5);

    // Extinction scale tuned so LEO clouds read opaque & crisp while KSC close cumulus stays softly volumetric.
    let sigma_t = mix(0.00075, 0.00140, u.cam_mod_base.w);
    let light_step_m = mix(1400.0, 560.0, u.cam_mod_base.w);

    var trans = 1.0;
    var accum = vec3<f32>(0.0);
    var depth_w_sum = 0.0;
    var depth_num = 0.0;

    for (var i = 0; i < PRIMARY_STEPS; i = i + 1) {
        let t = iv.x + (f32(i) + jitter) * dt;
        let far_fade = smoothstep(u.params0.w, u.params0.w * 0.65, t - iv.x);
        let p_rel = ray_dir * t;
        let h_m = ray_alt_m(t, b, u.spheres.x, r_e);
        let w_dir = normalize(cam_dir * r_cam + p_rel);
        let d = sample_cloud_density(p_rel, h_m, w_dir, false) * far_fade;
        if (d > 0.002) {
            let ndotl = dot(w_dir, sun_dir);
            // 6-tap directional sun light march + 1 distant macro tap for deep anvil self-shadowing.
            var tau_s = 0.0;
            for (var s = 1; s <= LIGHT_STEPS; s = s + 1) {
                let s_dist = light_step_m * f32(s) * (0.7 + 0.18 * f32(s));
                let sp = p_rel + sun_dir * s_dist;
                let s_t = length(sp);
                let s_dir = normalize(cam_dir * r_cam + sp);
                let sh_m = h_m + dot(sun_dir * s_dist, w_dir) + (s_dist * s_dist) / (2.0 * r_e);
                let sd = sample_cloud_density(sp, sh_m, s_dir, s > 2);
                tau_s += sd * (light_step_m * (0.75 + 0.15 * f32(s))) * sigma_t * 1.85;
                let _unused = s_t;
            }
            // Distant macro shadow tap
            let mp = p_rel + sun_dir * (light_step_m * 11.0);
            let mh = h_m + dot(sun_dir * (light_step_m * 11.0), w_dir);
            tau_s += sample_cloud_density(mp, mh, normalize(cam_dir * r_cam + mp), true) * light_step_m * 3.0 * sigma_t;

            // Beer-Lambert 3-octave multi-scattering approximation (bright crowns + slate-blue undersides).
            let beer0 = exp(-tau_s);
            let beer1 = exp(-tau_s * 0.45) * 0.50;
            let beer2 = exp(-tau_s * 0.18) * 0.25;
            let multi_scat = beer0 * (0.95 + 0.85 * phase) + beer1 * (0.38 + 0.32 * phase_ms) + beer2 * 0.14;
            let powder = 1.0 - 0.58 * exp(-d * dt * sigma_t * 2.4);

            // Height-dependent warm twilight reddening when sun grazes the local cloud horizon.
            let horizon_sin = sqrt(max(1.0 - (r_e / (r_e + max(h_m, 100.0))) * (r_e / (r_e + max(h_m, 100.0))), 0.0));
            let elev_sin = ndotl + horizon_sin + 0.011;
            let sun_vis = smoothstep(-0.008, 0.018, elev_sin);
            let twi = smoothstep(-0.01, 0.20, ndotl);
            let sun_col = mix(vec3<f32>(1.00, 0.34, 0.12), vec3<f32>(1.00, 0.97, 0.92), twi) * sun_vis;

            let hn = clamp((h_m - u.ksc_params.y - H_BASE_M) / (H_TOP_M - H_BASE_M), 0.0, 1.0);
            let direct = sun_col * multi_scat * mix(0.68, 1.15, powder) * (0.16 + 0.84 * smoothstep(-0.02, 0.25, ndotl)) * 2.15;
            // Sky top Rayleigh ambient + faint bottom Earth/ocean bounce so shadowed cloud bases read cool slate-blue.
            let amb_top = vec3<f32>(0.24, 0.40, 0.68) * (0.35 + 0.65 * hn);
            let amb_bot = vec3<f32>(0.08, 0.14, 0.22) * (1.0 - 0.6 * hn);
            let day_amb = smoothstep(-0.10, 0.18, ndotl);
            let civil = smoothstep(-0.16, -0.02, ndotl) * (1.0 - smoothstep(0.0, 0.12, ndotl));
            let ambient = (amb_top + amb_bot) * day_amb * 0.42 + vec3<f32>(0.015, 0.036, 0.095) * civil;

            // Gentle aerial perspective fade for very distant horizon clouds (clean integration with limb/KSC haze!).
            let dist_haze = exp(-t / mix(260000.0, 140000.0, u.cam_mod_base.w));
            let haze_col = mix(vec3<f32>(0.04, 0.10, 0.26), vec3<f32>(0.42, 0.62, 0.95), twi) * smoothstep(-0.08, 0.20, ndotl) * 0.55;
            let sample_lit = mix(haze_col, direct + ambient, mix(0.45, 1.0, dist_haze));

            let step_t = exp(-d * dt * sigma_t);
            let alpha_s = 1.0 - step_t;
            accum += trans * sample_lit * alpha_s;
            depth_w_sum += trans * alpha_s;
            depth_num += trans * alpha_s * t;
            trans *= step_t;
            if (trans < 0.015) {
                break;
            }
        }
    }

    let t_cloud = select(1.0e8, depth_num / max(depth_w_sum, 1e-5), depth_w_sum > 1e-4);
    out.color_trans = vec4<f32>(accum * u.ksc_params.z, trans);
    out.depth_m = t_cloud;
    return out;
}

@fragment
fn fs_cloud_reproject(in: VsOut) -> @location(0) vec4<f32> {
    let cur = textureSampleLevel(cloud_cur_tex, cloud_hist_samp, in.uv, 0.0);
    if (u_rep.ksc_params.w > 0.5 || u_rep.params0.z < 0.5) {
        return cur;
    }

    let rep_max = vec2<i32>(max(i32(u_rep.params1.x) - 1, 0), max(i32(u_rep.params1.y) - 1, 0));
    let rep_ic = clamp(vec2<i32>(in.uv * vec2<f32>(u_rep.params1.x, u_rep.params1.y)), vec2<i32>(0), rep_max);
    let t_cloud = textureLoad(cloud_depth_cur_tex, rep_ic, 0).r;
    var hist_uv = in.uv;
    if (t_cloud < 5.0e7) {
        let ndc = vec2<f32>(in.uv.x * 2.0 - 1.0, 1.0 - in.uv.y * 2.0);
        let far_h = u_rep.inv_view_proj * vec4<f32>(ndc, 0.001, 1.0);
        let ray_dir = normalize(far_h.xyz / max(abs(far_h.w), 1e-6));
        let p_hit = ray_dir * t_cloud;
        let prev_clip = u_rep.prev_view_proj * vec4<f32>(p_hit, 1.0);
        if (prev_clip.w > 1e-4) {
            let pndc = prev_clip.xy / prev_clip.w;
            hist_uv = vec2<f32>(pndc.x * 0.5 + 0.5, 0.5 - pndc.y * 0.5);
        }
    }
    if (hist_uv.x < 0.0 || hist_uv.x > 1.0 || hist_uv.y < 0.0 || hist_uv.y > 1.0) {
        return cur;
    }

    // 3x3 neighborhood variance clamp prevents ghosting while letting static clouds converge smoothly.
    let tx = vec2<f32>(1.0 / max(u_rep.params1.x, 1.0), 1.0 / max(u_rep.params1.y, 1.0));
    var m1 = vec4<f32>(0.0);
    var m2 = vec4<f32>(0.0);
    for (var dy = -1; dy <= 1; dy = dy + 1) {
        for (var dx = -1; dx <= 1; dx = dx + 1) {
            let s = textureSampleLevel(cloud_cur_tex, cloud_hist_samp, in.uv + vec2<f32>(f32(dx), f32(dy)) * tx, 0.0);
            m1 += s;
            m2 += s * s;
        }
    }
    let mu = m1 / 9.0;
    let var_ = max(m2 / 9.0 - mu * mu, vec4<f32>(0.0));
    let sig = sqrt(var_);
    let lo = mu - sig * 1.65;
    let hi = mu + sig * 1.65;
    let hist = clamp(textureSampleLevel(cloud_hist_tex, cloud_hist_samp, hist_uv, 0.0), lo, hi);
    return mix(hist, cur, 0.10);
}

@fragment
fn fs_cloud_composite(in: VsOut) -> @location(0) vec4<f32> {
    let half_sz = vec2<f32>(max(u_cmp.params1.x, 1.0), max(u_cmp.params1.y, 1.0));
    let full_max = vec2<i32>(max(i32(u_cmp.params1.z) - 1, 0), max(i32(u_cmp.params1.w) - 1, 0));
    let fp = clamp(vec2<i32>(in.uv * vec2<f32>(u_cmp.params1.z, u_cmp.params1.w)), vec2<i32>(0), full_max);
    let z_full = textureLoad(full_scene_depth_tex, fp, 0);

    let ndc = vec2<f32>(in.uv.x * 2.0 - 1.0, 1.0 - in.uv.y * 2.0);
    let far_h = u_cmp.inv_view_proj * vec4<f32>(ndc, 0.001, 1.0);
    let ray_dir = normalize(far_h.xyz / max(abs(far_h.w), 1e-6));
    let view_cos = max(dot(ray_dir, u_cmp.cam_fwd_rc.xyz), 1e-4);
    let t_full = select(1.0e9, u_cmp.spheres.w / max(z_full * view_cos, 1e-7), z_full > 1e-6);

    // 4-tap depth-aware bilateral upsample from 960x540 -> 1920x1080.
    let fcoord = in.uv * half_sz - vec2<f32>(0.5);
    let base = floor(fcoord);
    let frac = fcoord - base;
    let h_max = vec2<i32>(i32(half_sz.x) - 1, i32(half_sz.y) - 1);

    var sum = vec4<f32>(0.0);
    var w_sum = 0.0;
    for (var oy = 0; oy <= 1; oy = oy + 1) {
        for (var ox = 0; ox <= 1; ox = ox + 1) {
            let ic = clamp(vec2<i32>(i32(base.x) + ox, i32(base.y) + oy), vec2<i32>(0), h_max);
            let col = textureLoad(cloud_resolved_tex, ic, 0);
            let tc = textureLoad(cloud_depth_res_tex, ic, 0).r;
            let bx = select(1.0 - frac.x, frac.x, ox == 1);
            let by = select(1.0 - frac.y, frac.y, oy == 1);
            let b_w = bx * by;
            // Attenuate samples whose cloud depth lies significantly behind solid foreground terrain ridges.
            let occ_w = select(1.0, 0.05, tc < 5.0e7 && t_full < 5.0e7 && tc > t_full * 1.12 + 250.0);
            let w = b_w * occ_w;
            sum += col * w;
            w_sum += w;
        }
    }
    let res = select(
        textureSampleLevel(cloud_resolved_tex, cmp_samp, in.uv, 0.0),
        sum / max(w_sum, 1e-5),
        w_sum > 1e-5
    );
    // Output premultiplied inscatter RGB and transmittance A (blend: One, SrcAlpha).
    return vec4<f32>(max(res.rgb, vec3<f32>(0.0)), clamp(res.a, 0.0, 1.0));
}
