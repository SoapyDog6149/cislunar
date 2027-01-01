// Nova-C look-dev shader (Phase 3 lighting / shading / plume pass).
// Camera-relative f32 positions; reversed-Z depth (clear 0, GreaterEqual).
// Linear HDR lighting, then restrained filmic tonemap into an sRGB target.
// Lander PBR: foil-safe dark met gate + white diffuse + cell toe; no dielectric expand.
// lighting_mode:
//   0 = lunar-Lambert / Lommel-Seeliger underlay
//   1 = NAC / surround albedo relit with lunar photometric law (NAC input is de-lit)
//   2 = spacecraft PBR (base color + metallic + roughness + OpenGL normal)
//   3 = vacuum methalox plume (barely visible short core)
//   4 = engine-bell glow (emission; must be tested before mode 3)
// When surround_half_extent_m > 0, detail_albedo_tex is a site-local surround
// sampled in world east/north over WAC.

struct FrameUniforms {
    view_proj: mat4x4<f32>,
    sun_dir_world: vec3<f32>,
    nac_normal_soften: f32,
    camera_pos_world_f32: vec3<f32>,
    diag_wireframe: f32,
    ambient: f32,
    exposure: f32,
    shadow_enabled: f32,
    shadow_bias: f32,
    light_view_proj: mat4x4<f32>,
    // >0: normal_tex is a site-local SLDEM height atlas (R16Float metres); analytical slopes.
    local_n_half_deg: f32,
    local_n_center_lat: f32,
    local_n_center_lon: f32,
    _pad_local_n: f32,
    // Step 9: Cascade 1 light matrix (mid-range 280 m) + CSM/VFX flags + ground impingement origin.
    light_view_proj_c1: mat4x4<f32>,
    // x = csm_enabled (1=2-cascade atlas), y = scour_strength, z = footpad_strength, w = hat_m
    csm_vfx_flags: vec4<f32>,
    // xyz = camera-relative ground impingement point under lander nozzle, w = scour_radius_m
    vfx_origin_cam: vec4<f32>,
    // Step 9b: x = ground impingement glow intensity, y = scour_pressure, z = footpad_load, w = hat_m
    pri_glow_params: vec4<f32>,
    // Global f64-wrapped cube-face detail origin [gx_mod_m, gy_mod_m, face_id, 0.0] (zero pad bias).
    global_detail_origin: vec4<f32>,
    // Analytical f64 Jacobian rows d(gx)/d(cam_rel) and d(gy)/d(cam_rel) at camera_pos for exact
    // 6-cube-face parity with sim::terrain_eval::dir_to_global_face_en_wrapped_f32.
    global_detail_du: vec4<f32>,
    global_detail_dv: vec4<f32>,
    // Unconditional lander frame for lit_pbr (altitude- & tilt-invariant):
    // xyz = camera-relative lander base-plane origin, w = 1.0 when valid.
    lander_origin_cam: vec4<f32>,
    // xyz = unit lander body +up vector (footpads -> antenna), w = 0.0.
    lander_body_up: vec4<f32>,
    // xyz = camera-relative anchor offset for cached GPU rock/pebble instances.
    rock_anchor_cam: vec4<f32>,
    // Per-(level, face_slot) 64-bit toroidal residency masks lo/hi: [h_slot0, h_slot1, a_slot0, a_slot1].
    tor_residency: array<vec4<u32>, 9>,
    tor_residency_hi: array<vec4<u32>, 9>,
    // Velocity-led toroidal cache focus point (xyz = world pos, w > 0.5 when active; else camera_pos_world_f32).
    tor_focus_world_f32: vec4<f32>,
    // Phase 8 dynamic impact crater (strictly zeroed when intact / llo parity):
    // center_cam.xyz = crater center camera-relative, w = 1.0 active else 0.0
    crash_crater_center_cam: vec4<f32>,
    // x = radius_m, y = depth_m, z = rim_height_m, w = scorch_strength
    crash_crater_params: vec4<f32>,
    // xyz = downrange horizontal unit impact velocity dir, w = asymmetry [0..1]
    crash_crater_dir: vec4<f32>,
};

struct MaterialUniforms {
    lighting_mode: f32,
    detail_strength: f32,
    detail_tiling: f32,
    detail_fade_start_m: f32,
    detail_fade_end_m: f32,
    surround_half_extent_m: f32,
    site_lat_deg: f32,
    site_lon_east_deg: f32,
    plume_throttle: f32,
    plume_length_m: f32,
    plume_exit_radius_m: f32,
    plume_tan_theta: f32,
    plume_origin_cam: vec3<f32>,
    plume_volumetric: f32,
    plume_axis_cam: vec3<f32>,
    _plume_pad: f32,
    // GPU anchor-relative offset (anchor_f64 - eye_f64) for cached globe/collar meshes.
    mesh_origin_cam: vec4<f32>,
    nozzle_temps: array<vec4<f32>, 6>,
    nozzle_inner_temps: array<vec4<f32>, 6>,
    nozzle_peaks: array<vec4<f32>, 6>,
};

@group(0) @binding(0) var<uniform> frame: FrameUniforms;
@group(0) @binding(1) var shadow_map: texture_depth_2d;
@group(0) @binding(2) var shadow_samp: sampler;
@group(0) @binding(3) var horizon_tex: texture_2d<f32>;

@group(1) @binding(0) var albedo_tex: texture_2d<f32>;
@group(1) @binding(1) var albedo_samp: sampler;
@group(1) @binding(2) var<uniform> material: MaterialUniforms;
@group(1) @binding(3) var detail_albedo_tex: texture_2d<f32>;
@group(1) @binding(4) var metallic_tex: texture_2d<f32>;
@group(1) @binding(5) var roughness_tex: texture_2d<f32>;
@group(1) @binding(6) var normal_tex: texture_2d<f32>;

struct GeoDetailUniforms {
    // x = hdr_mode (0 legacy LLO parity, 1 HDR+Hapke+GeoDetail), y = detail_strength,
    // z = micro_shadow_steps (2..6), w = negative_mip_bias (-0.45..0)
    params0: vec4<f32>,
    // x = bowl_bounce_strength, y = meso_disp_scale, z = moon_radius_m, w = lunar_shine_gain
    params1: vec4<f32>,
};

@group(2) @binding(0) var geo_normal_arr: texture_2d_array<f32>;
@group(2) @binding(1) var geo_height_ao_arr: texture_2d_array<f32>;
@group(2) @binding(2) var geo_albedo_rough_arr: texture_2d_array<f32>;
@group(2) @binding(3) var geo_detail_samp: sampler;
@group(2) @binding(4) var<uniform> geo: GeoDetailUniforms;

struct NacPatchUniforms {
    // x = enabled (0 or 1), y = center_lat_deg, z = center_lon_east_deg, w = half_extent_m
    params0: vec4<f32>,
    // x = feather_frac, y = dtm_width_f32, z = dtm_height_f32, w = wac_tint_strength (0..1)
    params1: vec4<f32>,
    // xyz = WAC multispectral chroma ratio (c_R, c_G, c_B), w = ortho_hf_strength (0..1)
    wac_chroma: vec4<f32>,
};

@group(2) @binding(5) var nac_delta_h_tex: texture_2d<f32>;
@group(2) @binding(6) var nac_ortho_bc4_tex: texture_2d<f32>;
@group(2) @binding(7) var nac_ortho_samp: sampler;
@group(2) @binding(8) var<uniform> nac: NacPatchUniforms;

// Phase 12 Stage 2: C² quintic radial feather matching CPU sim::terrain_eval::c2_quintic_feather_weight.
fn nac_c2_quintic_feather(r_norm: f32, feather_frac: f32) -> f32 {
    let f = clamp(feather_frac, 0.02, 0.50);
    let inner = 1.0 - f;
    if (r_norm <= inner) {
        return 1.0;
    }
    if (r_norm >= 1.0) {
        return 0.0;
    }
    let t = clamp((r_norm - inner) / f, 0.0, 1.0);
    let s = t * t * t * (t * (t * 6.0 - 15.0) + 10.0);
    return 1.0 - s;
}

fn nac_world_to_en(world: vec3<f32>) -> vec2<f32> {
    let r = max(length(world), 1.0);
    let lat = degrees(asin(clamp(world.y / r, -1.0, 1.0)));
    var lon = degrees(atan2(world.z, world.x));
    if (lon < 0.0) {
        lon += 360.0;
    }
    var clon = nac.params0.z;
    if (clon < 0.0) {
        clon += 360.0;
    }
    var dlon = lon - clon;
    if (dlon > 180.0) {
        dlon -= 360.0;
    } else if (dlon < -180.0) {
        dlon += 360.0;
    }
    let cos_lat0 = max(cos(radians(nac.params0.y)), 1e-6);
    let north_m = radians(lat - nac.params0.y) * MOON_RADIUS_M;
    let east_m = radians(dlon) * MOON_RADIUS_M * cos_lat0;
    return vec2<f32>(east_m, north_m);
}

// Exact f32 bilinear R32Float sample matching CPU NacHeightPatch::eval_delta_height_m bit-for-bit.
fn nac_eval_delta_height_en(en_m: vec2<f32>) -> vec2<f32> {
    if (nac.params0.x < 0.5) {
        return vec2<f32>(0.0, 0.0);
    }
    let half = max(nac.params0.w, 1.0);
    let r_norm = length(en_m) / half;
    if (r_norm >= 1.0) {
        return vec2<f32>(0.0, 0.0);
    }
    let w = nac_c2_quintic_feather(r_norm, nac.params1.x);
    if (w <= 0.0) {
        return vec2<f32>(0.0, 0.0);
    }
    let u = (en_m.x / half) * 0.5 + 0.5;
    let v = 0.5 - (en_m.y / half) * 0.5;
    let wf = max(nac.params1.y - 1.0, 1.0);
    let hf = max(nac.params1.z - 1.0, 1.0);
    let fx = clamp(u * wf, 0.0, wf);
    let fy = clamp(v * hf, 0.0, hf);
    let x0 = i32(floor(fx));
    let y0 = i32(floor(fy));
    let x1 = min(x0 + 1, i32(wf));
    let y1 = min(y0 + 1, i32(hf));
    let tx = fx - f32(x0);
    let ty = fy - f32(y0);
    let h00 = textureLoad(nac_delta_h_tex, vec2<i32>(x0, y0), 0).r;
    let h10 = textureLoad(nac_delta_h_tex, vec2<i32>(x1, y0), 0).r;
    let h01 = textureLoad(nac_delta_h_tex, vec2<i32>(x0, y1), 0).r;
    let h11 = textureLoad(nac_delta_h_tex, vec2<i32>(x1, y1), 0).r;
    let h0 = h00 + (h10 - h00) * tx;
    let h1 = h01 + (h11 - h01) * tx;
    let dh = h0 + (h1 - h0) * ty;
    return vec2<f32>(select(0.0, dh * w, is_finite_f32(dh)), w);
}


struct VsIn {
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) uv: vec2<f32>,
};

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) normal: vec3<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) cam_rel: vec3<f32>,
};

const MOON_RADIUS_M: f32 = 1737400.0;

// naga/wgpu here has no is_finite builtin — portable NaN/Inf checks.
fn is_finite_f32(x: f32) -> bool {
    return (x == x) && (abs(x) < 1e30);
}
fn is_finite_vec3(v: vec3<f32>) -> bool {
    return is_finite_f32(v.x) && is_finite_f32(v.y) && is_finite_f32(v.z);
}

const PI: f32 = 3.141592653589793;
// Look-dev sun scale: cancels Lambert/PI so sunlit albedo reads near the stills.
const SUN_IRRADIANCE: f32 = 9.0;

// ---- Step 6: Sparse, weathered 5-50 m crater bowls (exact f32 parity with sim::terrain_eval) ----
fn hash23_bowl_s6(p: vec2<f32>) -> vec3<f32> {
    var q = fract(vec3<f32>(p.x, p.y, p.x) * vec3<f32>(0.1031, 0.1030, 0.0973));
    q += dot(q, q.yzx + 33.33);
    return fract((q.xxy + q.yzz) * q.zyx);
}

fn eval_bowl_octave_s6(
    en_m: vec2<f32>,
    cell_m: f32,
    seed_off: vec2<f32>,
    occupancy: f32,
    r_min_m: f32,
    r_max_m: f32,
) -> f32 {
    let p = en_m / cell_m + seed_off;
    let ip = floor(p);
    let fp = p - ip;
    let per_i = max(i32(round(4032.0 / cell_m)), 1);
    let ip_i = vec2<i32>(i32(ip.x), i32(ip.y));
    var h_sum = 0.0;
    for (var dy = -1; dy <= 1; dy++) {
        for (var dx = -1; dx <= 1; dx++) {
            let ci = ip_i + vec2<i32>(dx, dy);
            let wi = ((ci % per_i) + vec2<i32>(per_i)) % per_i;
            let wcell = vec2<f32>(wi);
            let rnd = hash23_bowl_s6(wcell);
            if (rnd.x > occupancy) {
                continue;
            }
            let rnd2 = hash23_bowl_s6(wcell + vec2<f32>(41.3, -27.9));
            let ctr = vec2<f32>(f32(dx), f32(dy)) + vec2<f32>(0.18 + 0.64 * rnd.y, 0.18 + 0.64 * rnd.z);
            let v = (fp - ctr) * cell_m;
            let dist_m = length(v);
            let r_m = r_min_m + (r_max_m - r_min_m) * (rnd2.x * rnd2.x);
            if (dist_m > r_m * 1.65) {
                continue;
            }
            let q = dist_m / max(r_m, 0.5);
            let age = 0.65 + 0.35 * rnd2.y;
            let depth_m = (2.0 * r_m) * 0.11 * age;
            let rim_h_m = depth_m * 0.18;
            if (q < 1.0) {
                let bowl = (q * q - 1.0) * depth_m;
                let inner_lip = smoothstep(0.68, 1.0, q) * rim_h_m;
                h_sum += bowl + inner_lip;
            } else {
                let t = clamp((q - 1.0) / 0.65, 0.0, 1.0);
                let rim = (1.0 - t) * (1.0 - t) * rim_h_m;
                h_sum += rim;
            }
        }
    }
    return h_sum;
}

// Step 10 v4: organic, weathered variant of the rimmed bowl octave for the mid-altitude
// 448 / 168 / 84 m crater bridge (fragment normal/albedo only; vertex displacement and
// sim parity keep eval_bowl_octave_s6 unchanged).
// Analytical single-pass organic lunar crater octave:
// - Rotated Gaussian-integer lattice (a, b) periodic over 4032 m (incommensurate angles & scales, zero rows/diagonals)
// - Smooth low-frequency domain warp + patch density modulation (empty plains + natural secondary clusters)
// - Power-law size-frequency distribution (u^3) + wide age/degradation spectrum (crisp young bowls + eroded saucers)
// - Asymmetric profile: crisp inner bowl + very gentle outer ejecta backslope (< 2.5 deg, zero double-dark Cheerio arcs)
// - Exact analytical (dh/de, dh/dn) gradient + smooth analytical penumbra bowl shadow (1 call/octave vs 8!)
struct CraterOctaveOut {
    grad: vec2<f32>,
    bowl_m: f32,
    rim_m: f32,
    ej_m: f32,
    dir_shadow: f32,
};

fn eval_crater_octave_analytic(
    en_m: vec2<f32>,
    a: f32,
    b: f32,
    seed_off: vec2<f32>,
    occupancy: f32,
    r_min_m: f32,
    r_max_m: f32,
    sun_t_dir: vec2<f32>,
    sun_elev_tan: f32,
    sun_up: f32,
) -> CraterOctaveOut {
    let d_sq = a * a + b * b;
    let d_norm = sqrt(d_sq);
    let cell_m = 4032.0 / d_norm;
    let u_dir = vec2<f32>(a, -b) / d_norm;
    let v_dir = vec2<f32>(b, a) / d_norm;

    // Smooth low-frequency world-space domain warp (~900 m wavelength, exact 4032 m period)
    let wx = gnoise2_rot_periodic(en_m, 4.0, 2.0, seed_off + vec2<f32>(2.3, 5.1));
    let wy = gnoise2_rot_periodic(en_m, -2.0, 4.0, seed_off + vec2<f32>(-7.7, 1.9));
    let en_w = en_m + vec2<f32>(wx, wy) * (cell_m * 0.24);

    let p_norm = en_w / 4032.0;
    let q_lat = vec2<f32>(a * p_norm.x - b * p_norm.y, b * p_norm.x + a * p_norm.y) + seed_off;
    let ip = floor(q_lat);
    let fp = q_lat - ip;

    var out: CraterOctaveOut;
    out.grad = vec2<f32>(0.0, 0.0);
    out.bowl_m = 0.0;
    out.rim_m = 0.0;
    out.ej_m = 0.0;
    out.dir_shadow = 1.0;

    for (var dy = -1; dy <= 1; dy++) {
        for (var dx = -1; dx <= 1; dx++) {
            let cell = ip + vec2<f32>(f32(dx), f32(dy));
            let wcell = wrap_gauss(cell, a, b);
            let rnd = hash23_bowl_s6(wcell + seed_off * 0.37);
            // Smooth cell-anchored patch density modulation so plains have natural empty zones & clusters
            let cell_en = (u_dir * wcell.x + v_dir * wcell.y) * cell_m;
            let patch_n = gnoise2_rot_periodic(cell_en, 3.0, 5.0, seed_off + vec2<f32>(11.3, -6.7));
            let eff_occ = occupancy * (0.45 + 0.95 * smoothstep(-0.35, 0.55, patch_n));
            if (rnd.x > eff_occ) {
                continue;
            }
            let rnd2 = hash23_bowl_s6(wcell + vec2<f32>(41.3, -27.9));
            let ctr = vec2<f32>(f32(dx), f32(dy)) + vec2<f32>(0.15 + 0.70 * rnd.y, 0.15 + 0.70 * rnd.z);
            let dq = fp - ctr;
            let v_en = (u_dir * dq.x + v_dir * dq.y) * cell_m;
            let dist_m = length(v_en);
            // Power-law size-frequency distribution (u^3: many small craters, rare large ones)
            let u_sz = rnd2.x;
            let r_m = r_min_m + (r_max_m - r_min_m) * (u_sz * u_sz * u_sz);
            if (dist_m > r_m * 2.35) {
                continue;
            }
            let d = v_en / max(dist_m, 1e-3);
            let c2 = d.x * d.x - d.y * d.y;
            let s2 = 2.0 * d.x * d.y;
            let c3 = d.x * c2 - d.y * s2;
            let s3 = d.x * s2 + d.y * c2;
            let c4 = c2 * c2 - s2 * s2;
            let s4 = 2.0 * c2 * s2;
            let c5 = d.x * c4 - d.y * s4;
            let s5 = d.x * s4 + d.y * c4;
            let ph2 = rnd.y * 6.2831853;
            let ph3 = rnd.z * 6.2831853;
            let ph4 = rnd2.y * 6.2831853;
            let ph5 = rnd2.z * 6.2831853;
            let irr = 0.058 * (c2 * cos(ph2) + s2 * sin(ph2))
                + 0.036 * (c3 * cos(ph3) + s3 * sin(ph3))
                + 0.022 * (c4 * cos(ph4) + s4 * sin(ph4))
                + 0.014 * (c5 * cos(ph5) + s5 * sin(ph5));
            let r_eff = max(r_m * (1.0 + irr), 0.5);
            let q = dist_m / r_eff;
            if (q > 2.3) {
                continue;
            }
            // Wide degradation/age spectrum: crisp young bowls (fresh->1) to shallow eroded saucers (fresh->0.08)
            let fresh = 0.08 + 0.92 * (rnd2.y * rnd2.y);
            let depth_m = (2.0 * r_m) * (0.045 + 0.115 * fresh) * (0.82 + 0.36 * rnd.z);
            let rim_h_m = depth_m * (0.055 + 0.065 * fresh) * (0.80 + 0.40 * rnd2.z);

            // Inner bowl (q < 1.0): C1-smooth parabolic-cubic profile with subtle slumped terrace break
            var h_bowl = 0.0;
            var dh_bowl_dq = 0.0;
            if (q < 1.0) {
                let t = q * q;
                let s = t * t * (3.0 - 2.0 * t);
                let ds_dt = 6.0 * t * (1.0 - t);
                let slump = 0.032 * fresh * sin(q * 12.566 + ph3) * smoothstep(0.35, 0.72, q) * (1.0 - smoothstep(0.84, 0.99, q));
                let dslump_dq = 0.032 * fresh * 12.566 * cos(q * 12.566 + ph3) * smoothstep(0.35, 0.72, q) * (1.0 - smoothstep(0.84, 0.99, q));
                h_bowl = -depth_m * (1.0 - s - slump);
                dh_bowl_dq = depth_m * (ds_dt * 2.0 * q + dslump_dq);
            }

            // Asymmetric rim + gentle outer ejecta backslope (C1 at q=1.0; outer sigma=0.72 prevents self-shadowing)
            let sigma = select(0.24, 0.72, q > 1.0);
            let u_r = (q - 1.0) / sigma;
            let e_r = exp(-u_r * u_r);
            let h_rim = rim_h_m * e_r;
            let dh_rim_dq = -2.0 * rim_h_m * (u_r / sigma) * e_r;

            let dh_dr = (dh_bowl_dq + dh_rim_dq) / r_eff;
            out.grad += d * dh_dr;

            if (q < 1.0) {
                let b_w = (1.0 - smoothstep(0.15, 1.0, q)) * (0.45 + 0.55 * fresh);
                out.bowl_m = max(out.bowl_m, b_w);
                if (sun_up > 0.02 && q < 0.98) {
                    let b_proj = dot(v_en, sun_t_dir);
                    let c_term = max(r_eff * r_eff - dot(v_en, v_en), 0.0);
                    let s_rim = max(-b_proj + sqrt(b_proj * b_proj + c_term), 0.0);
                    let h_here = h_bowl + h_rim;
                    let h_ray = h_here + s_rim * sun_elev_tan;
                    let penumbra = max(depth_m * 0.45, 0.5);
                    let occ = smoothstep(-penumbra * 0.35, penumbra, rim_h_m - h_ray)
                        * (1.0 - smoothstep(0.76, 0.98, q));
                    let sh_max = 0.32 + 0.34 * fresh;
                    out.dir_shadow = min(out.dir_shadow, 1.0 - occ * sh_max);
                }
            } else {
                out.rim_m = max(out.rim_m, e_r * (0.40 + 0.60 * fresh));
                out.ej_m = max(out.ej_m, (1.0 - smoothstep(1.05, 2.2, q)) * smoothstep(0.92, 1.12, q) * fresh);
            }
        }
    }
    return out;
}

fn eval_step6_crater_bowls_en(en_m: vec2<f32>) -> f32 {
    // Globally uniform sparse weathered 5-50 m crater bowls (zero pad-centered flattening).
    let b1 = eval_bowl_octave_s6(en_m, 84.0, vec2<f32>(11.3, -19.7), 0.24, 9.0, 25.0);
    let b2 = eval_bowl_octave_s6(en_m, 36.0, vec2<f32>(-31.1, 23.4), 0.22, 2.8, 8.5);
    return b1 + b2;
}

// C1-smooth fragment-normal counterpart of eval_bowl_octave_s6 (same positions/radii, rounded rim).
fn eval_bowl_octave_s6_smooth(
    en_m: vec2<f32>,
    cell_m: f32,
    seed_off: vec2<f32>,
    occupancy: f32,
    r_min_m: f32,
    r_max_m: f32,
) -> f32 {
    let p = en_m / cell_m + seed_off;
    let ip = floor(p);
    let fp = p - ip;
    let per_i = max(i32(round(4032.0 / cell_m)), 1);
    let ip_i = vec2<i32>(i32(ip.x), i32(ip.y));
    var h_sum = 0.0;
    for (var dy = -1; dy <= 1; dy++) {
        for (var dx = -1; dx <= 1; dx++) {
            let ci = ip_i + vec2<i32>(dx, dy);
            let wi = ((ci % per_i) + vec2<i32>(per_i)) % per_i;
            let wcell = vec2<f32>(wi);
            let rnd = hash23_bowl_s6(wcell);
            if (rnd.x > occupancy) { continue; }
            let rnd2 = hash23_bowl_s6(wcell + vec2<f32>(41.3, -27.9));
            let ctr = vec2<f32>(f32(dx), f32(dy)) + vec2<f32>(0.18 + 0.64 * rnd.y, 0.18 + 0.64 * rnd.z);
            let v = (fp - ctr) * cell_m;
            let dist_m = length(v);
            let r_m = r_min_m + (r_max_m - r_min_m) * (rnd2.x * rnd2.x);
            if (dist_m > r_m * 1.95) { continue; }
            let q = dist_m / max(r_m, 0.5);
            let age = 0.55 + 0.45 * rnd2.y;
            let depth_m = (2.0 * r_m) * 0.085 * age;
            let rim_h_m = depth_m * 0.14;
            let bowl_s = 1.0 - smoothstep(0.0, 1.0, q * q);
            let rim = rim_h_m * exp(-pow((q - 1.02) / 0.42, 2.0));
            h_sum += -depth_m * bowl_s + rim;
        }
    }
    return h_sum;
}

fn eval_step6_crater_bowls_en_smooth(en_m: vec2<f32>) -> f32 {
    let b1 = eval_bowl_octave_s6_smooth(en_m, 84.0, vec2<f32>(11.3, -19.7), 0.24, 9.0, 25.0);
    let b2 = eval_bowl_octave_s6_smooth(en_m, 36.0, vec2<f32>(-31.1, 23.4), 0.22, 2.8, 8.5);
    return b1 + b2;
}

// Shared vertex displacement for both main pass and shadow pass (Step 6 bowls).
// Strictly inactive at >= 18 km (100 km LLO stays bit-unchanged).
fn displace_terrain_cam_rel(in_pos: vec3<f32>) -> vec3<f32> {
    var cam_rel = in_pos;
    if (material.lighting_mode < 0.5 && material._plume_pad > 0.5) {
        let cam_alt_m = max(length(frame.camera_pos_world_f32) - MOON_RADIUS_M, 0.0);
        if (cam_alt_m < 18000.0) {
            let world = cam_rel + frame.camera_pos_world_f32;
            let up_v = safe_normalize3(world, vec3<f32>(0.0, 1.0, 0.0));
            var dh = 0.0;

            // Fade procedural bowls smoothly before the L8 ring edge (do NOT inject a
            // toroidal tile-boundary (h_coarse - h_fine) vertex step onto the continuous
            // dyadic CPU collar, which caused straight diagonal seams at 13-14 km PDI).
            var l8_margin_fade = 1.0;
            if (frame.local_n_half_deg > 0.5) {
                let face = tor_face_of(world);
                let uv = tor_face_uv(face, world);
                let lvl = tor_height_level(world);
                if (lvl == 8) {
                    l8_margin_fade = 1.0 - tor_ring_margin_blend(lvl, face, uv);
                } else {
                    l8_margin_fade = 0.0;
                }
            }

            // Step 6: sparse 5-50 m weathered crater bowls, smoothly morphed at L8 ring margin.
            // Keep < 400 m touchdown radius identical to CPU terrain_eval; tighten above 400 m
            // so coarse mid-altitude vertices never alias bowls across ring edges.
            let bowl_w = 1.0 - smoothstep(2000.0, 18000.0, cam_alt_m);
            let dist_m = length(cam_rel);
            let bowl_fade_near = select(600.0, 450.0, cam_alt_m >= 400.0);
            let bowl_fade_far = select(2200.0, 1050.0, cam_alt_m >= 400.0);
            let ring_w = (1.0 - smoothstep(bowl_fade_near, bowl_fade_far, dist_m)) * l8_margin_fade;
            if (bowl_w * ring_w > 0.001) {
                let cam_en = frame.global_detail_origin.xy;
                let en_m = cam_en + vec2<f32>(
                    dot(cam_rel, frame.global_detail_du.xyz),
                    dot(cam_rel, frame.global_detail_dv.xyz),
                );
                dh += eval_step6_crater_bowls_en(en_m) * bowl_w * ring_w;
            }
            if (nac.params0.x > 0.5) {
                let nac_en = nac_world_to_en(world);
                dh += nac_eval_delta_height_en(nac_en).x;
            }
            cam_rel = cam_rel + up_v * dh;
        }
        // Subtle continuous world-space tectonic wrinkle-ridge & rim-chipping meso-displacement.
        // Strictly gated off in legacy LLO parity (geo.params0.x < 0.5) and below 350 m AGL so
        // touchdown physics & terrain_parity remain bit-identical.
        if (geo.params0.x > 0.5 && geo.params1.y > 0.01 && cam_alt_m > 350.0) {
            let world_m = cam_rel + frame.camera_pos_world_f32;
            let up_m = safe_normalize3(world_m, vec3<f32>(0.0, 1.0, 0.0));
            let meso_alt_w = smoothstep(350.0, 1100.0, cam_alt_m) * (1.0 - smoothstep(48000.0, 140000.0, cam_alt_m));
            if (meso_alt_w > 0.001) {
                let sp = up_m * 165.0;
                let warp = vec3<f32>(
                    sin(sp.y * 1.7 + sp.z * 1.3),
                    sin(sp.z * 1.9 - sp.x * 1.1),
                    sin(sp.x * 1.5 + sp.y * 1.6),
                ) * 0.45;
                let p1 = sp + warp;
                let r1 = 1.0 - abs(sin(p1.x * 2.1 + cos(p1.y * 1.9 + p1.z * 1.7)));
                let r2 = 1.0 - abs(sin(p1.y * 4.3 - sin(p1.z * 3.9 + p1.x * 3.5)));
                let ridge_m = ((r1 * r1 - 0.35) * 6.5 + (r2 * r2 - 0.35) * 2.4) * meso_alt_w * geo.params1.y;
                cam_rel = cam_rel + up_m * ridge_m;
            }
        }
    }
    // Phase 8 dynamic impact crater bowl + raised ejecta rim (strictly gated off when inactive / llo parity).
    if (frame.crash_crater_center_cam.w > 0.5 && material.lighting_mode < 1.5) {
        let cr_rad = frame.crash_crater_params.x;
        if (cr_rad > 0.05) {
            let world_c = cam_rel + frame.camera_pos_world_f32;
            let up_c = safe_normalize3(world_c, vec3<f32>(0.0, 1.0, 0.0));
            let d_c = cam_rel - frame.crash_crater_center_cam.xyz;
            let d_t = d_c - up_c * dot(d_c, up_c);
            let r_c = length(d_t);
            let u_c = r_c / cr_rad;
            if (u_c < 2.8) {
                var bowl = 0.0;
                if (u_c < 1.0) {
                    bowl = -frame.crash_crater_params.y * pow(max(1.0 - u_c * u_c, 0.0), 1.55);
                }
                let rim_d = (u_c - 1.06) / 0.42;
                let rim = frame.crash_crater_params.z * exp(-rim_d * rim_d);
                cam_rel = cam_rel + up_c * (bowl + rim);
            }
        }
    }
    return cam_rel;
}

@vertex
fn vs_main(in: VsIn) -> VsOut {
    var out: VsOut;
    let cam_rel = displace_terrain_cam_rel(in.position + material.mesh_origin_cam.xyz);
    out.clip_pos = frame.view_proj * vec4<f32>(cam_rel, 1.0);
    out.normal = in.normal;
    out.uv = in.uv;
    out.cam_rel = cam_rel;
    return out;
}

// Depth-only pass for the sun shadow map (shares terrain displacement so vs_shadow matches vs_main).
@vertex
fn vs_shadow(in: VsIn) -> @builtin(position) vec4<f32> {
    let cam_rel = displace_terrain_cam_rel(in.position + material.mesh_origin_cam.xyz);
    return frame.light_view_proj * vec4<f32>(cam_rel, 1.0);
}

@fragment
fn fs_shadow() {
}

fn world_to_east_north(world: vec3<f32>) -> vec2<f32> {
    let r = max(length(world), 1.0);
    let lat = degrees(asin(clamp(world.y / r, -1.0, 1.0)));
    let lon = degrees(atan2(world.z, world.x));
    var dlon = lon - material.site_lon_east_deg;
    if (dlon > 180.0) {
        dlon -= 360.0;
    } else if (dlon < -180.0) {
        dlon += 360.0;
    }
    let cos_lat0 = max(cos(radians(material.site_lat_deg)), 1e-6);
    let north_m = radians(lat - material.site_lat_deg) * MOON_RADIUS_M;
    let east_m = radians(dlon) * MOON_RADIUS_M * cos_lat0;
    return vec2<f32>(east_m, north_m);
}

fn mirror_repeat(x: f32) -> f32 {
    let t = fract(x * 0.5) * 2.0;
    return select(2.0 - t, t, t < 1.0);
}

fn sample_detail_channel(uv: vec2<f32>, channel: i32) -> f32 {
    let u = vec2<f32>(mirror_repeat(uv.x), mirror_repeat(uv.y));
    let s = textureSample(roughness_tex, albedo_samp, u);
    return select(s.r, s.g, channel != 0);
}

fn sample_surface_detail_band(world: vec3<f32>, n: vec3<f32>, tile_m: f32, channel: i32) -> f32 {
    let p = world / max(tile_m, 1.0);
    let bw = pow(abs(normalize(n)), vec3<f32>(4.0));
    let wsum = max(bw.x + bw.y + bw.z, 1e-4);
    let b = bw / wsum;
    let dx = sample_detail_channel(vec2<f32>(p.z, p.y), channel);
    let dy = sample_detail_channel(vec2<f32>(p.x, p.z), channel);
    let dz = sample_detail_channel(vec2<f32>(p.x, p.y), channel);
    return dx * b.x + dy * b.y + dz * b.z;
}

// Mid (~2048 m) + micro (~256 m) residuals, centred on 0.5.
// No hashed offsets: stochastic bombing produced large circular blotches.
fn sample_surface_detail(world: vec3<f32>, n: vec3<f32>, tile_m: f32) -> f32 {
    // Mid only — micro band was salt-and-pepper grain (Darren refs).
    return sample_surface_detail_band(world, n, tile_m, 0);
}

// Full inside ~150 km of the shaded point, gone by ~600 km (orbital stays off).
fn surface_detail_fade(dist_m: f32) -> f32 {
    return 1.0 - smoothstep(150000.0, 600000.0, dist_m);
}

fn apply_surface_detail(base_rgb: vec3<f32>, cam_rel: vec3<f32>, n: vec3<f32>, dist_m: f32) -> vec3<f32> {
    let strength = material.detail_strength;
    let tile_m = material.detail_tiling;
    if (strength < 0.001 || tile_m < 1.0) {
        return base_rgb;
    }
    let fade = surface_detail_fade(dist_m);
    if (fade <= 0.001) {
        return base_rgb;
    }
    let world = cam_rel + frame.camera_pos_world_f32;
    let detail = sample_surface_detail(world, n, tile_m);
    // Parallax influence idea: keep large-scale satellite albedo, add HF residual.
    // Light influence only — surround sharpen carries most of the NAC-like rim contrast.
    let modulated = base_rgb * mix(vec3<f32>(1.0), vec3<f32>(detail * 2.0), 0.12);
    return mix(base_rgb, modulated, strength * fade);
}

fn surface_detail_weight(dist_m: f32) -> f32 {
    let strength = material.detail_strength;
    let tile_m = material.detail_tiling;
    if (strength < 0.001 || tile_m < 1.0) {
        return 0.0;
    }
    return strength * surface_detail_fade(dist_m);
}

fn surface_detail_active(mode: f32) -> bool {
    // Globe + surround collar only. NAC already has 2 m ortho + DEM normals.
    return mode < 0.5 || material.surround_half_extent_m > 0.5;
}

// Mid-band slopes drive shading continuity with the NAC DEM look.
// Micro is excluded from the gradient so close views do not go speckled.
fn perturb_surface_detail_normal(n: vec3<f32>, cam_rel: vec3<f32>, dist_m: f32) -> vec3<f32> {
    let w = surface_detail_weight(dist_m);
    if (w <= 0.001) {
        return n;
    }
    let world = cam_rel + frame.camera_pos_world_f32;
    let tile = material.detail_tiling;
    let e = max(tile * 0.006, 6.0);
    let dx = sample_surface_detail_band(world + vec3<f32>(e, 0.0, 0.0), n, tile, 0)
        - sample_surface_detail_band(world - vec3<f32>(e, 0.0, 0.0), n, tile, 0);
    let dy = sample_surface_detail_band(world + vec3<f32>(0.0, e, 0.0), n, tile, 0)
        - sample_surface_detail_band(world - vec3<f32>(0.0, e, 0.0), n, tile, 0);
    let dz = sample_surface_detail_band(world + vec3<f32>(0.0, 0.0, e), n, tile, 0)
        - sample_surface_detail_band(world - vec3<f32>(0.0, 0.0, e), n, tile, 0);
    var grad = vec3<f32>(dx, dy, dz);
    grad = grad - n * dot(grad, n);
    return normalize(n - grad * (0.35 * w));
}

fn apply_detail(base_rgb: vec3<f32>, uv: vec2<f32>, dist_m: f32) -> vec3<f32> {
    let strength = material.detail_strength;
    if (strength < 0.001 || material.detail_tiling < 0.001) {
        return base_rgb;
    }
    let fade_span = max(material.detail_fade_end_m - material.detail_fade_start_m, 1.0);
    let fade = 1.0 - saturate((dist_m - material.detail_fade_start_m) / fade_span);
    if (fade <= 0.0) {
        return base_rgb;
    }
    let detail = textureSample(detail_albedo_tex, albedo_samp, uv * material.detail_tiling).rgb;
    return mix(base_rgb, base_rgb * (detail * 2.0), strength * fade);
}

fn apply_surround(wac_rgb: vec3<f32>, cam_rel: vec3<f32>) -> vec3<f32> {
    let half_ext = material.surround_half_extent_m;
    let cam_alt_s = max(length(frame.camera_pos_world_f32) - MOON_RADIUS_M, 0.0);
    if (half_ext < 1.0 || cam_alt_s > 180000.0) {
        return wac_rgb;
    }
    let world = cam_rel + frame.camera_pos_world_f32;
    let en = world_to_east_north(world);
    let ax = abs(en.x) / half_ext;
    let ay = abs(en.y) / half_ext;
    if (ax >= 1.0 || ay >= 1.0) {
        return wac_rgb;
    }
    let su = en.x / half_ext * 0.5 + 0.5;
    let sv = 0.5 - en.y / half_ext * 0.5;
    let sur = textureSample(detail_albedo_tex, albedo_samp, vec2<f32>(su, sv)).rgb;
    // Wide soft rim (~28% of half-extent) so the surround box is not a stamp.
    let rim = saturate(min(1.0 - ax, 1.0 - ay) / 0.28);
    let rim_s = rim * rim * (3.0 - 2.0 * rim);
    return mix(wac_rgb, sur, rim_s);
}

// Restrained ACES-style filmic tonemap (Narkowicz). Keeps sky black and
// shadow sides dark while allowing metal / bell highlights to go bright.
fn tonemap_filmic(x: vec3<f32>) -> vec3<f32> {
    let a = 2.51;
    let b = 0.03;
    let c = 2.43;
    let d = 0.59;
    let e = 0.14;
    return saturate((x * (a * x + b)) / (x * (c * x + d) + e));
}

fn sample_shadow_cascade_tile(
    light_vp: mat4x4<f32>,
    cam_rel: vec3<f32>,
    ndotl: f32,
    tile_x_off: i32,
    tile_w: i32,
    tile_h: i32,
    bias_scale: f32,
) -> vec2<f32> {
    let light_clip = light_vp * vec4<f32>(cam_rel, 1.0);
    let ndc = light_clip.xyz / max(light_clip.w, 1e-6);
    let uv = vec2<f32>(ndc.x * 0.5 + 0.5, -ndc.y * 0.5 + 0.5);
    if (uv.x < 0.0 || uv.x > 1.0 || uv.y < 0.0 || uv.y > 1.0 || ndc.z < 0.0 || ndc.z > 1.0) {
        return vec2<f32>(1.0, 0.0);
    }
    let up_geom = safe_normalize3(cam_rel + frame.camera_pos_world_f32, vec3<f32>(0.0, 1.0, 0.0));
    let nd_geom = clamp(min(ndotl, max(dot(up_geom, normalize(frame.sun_dir_world)), 0.05)), 0.05, 1.0);
    let tan_geom = sqrt(max(1.0 - nd_geom * nd_geom, 0.0)) / nd_geom;
    let dist_c = length(cam_rel);
    let slope_k = select(0.00032, 0.00005, dist_c < 10.0);
    let base_b = select(frame.shadow_bias, frame.shadow_bias * 0.25, dist_c < 10.0);
    let bias = (base_b + slope_k * min(tan_geom, 5.0)) * bias_scale;
    let recv = max(saturate(ndc.z) - bias, 0.0);
    let edge = min(min(uv.x, 1.0 - uv.x), min(uv.y, 1.0 - uv.y));
    // Crisp 2x2 bilinear depth compare (~0.5 deg lunar vacuum solar disc) on both cascades:
    // razor-clean leg struts & elongated boulder shadows without over-blurring or stair-stepping.
    let base_uv = vec2<f32>(uv.x * f32(tile_w) - 0.5, uv.y * f32(tile_h) - 0.5);
    let base_px = vec2<i32>(i32(floor(base_uv.x)), i32(floor(base_uv.y)));
    let f = fract(base_uv);
    let x0 = tile_x_off + clamp(base_px.x, 0, tile_w - 1);
    let x1 = tile_x_off + clamp(base_px.x + 1, 0, tile_w - 1);
    let y0 = clamp(base_px.y, 0, tile_h - 1);
    let y1 = clamp(base_px.y + 1, 0, tile_h - 1);
    let s00 = select(0.0, 1.0, textureLoad(shadow_map, vec2<i32>(x0, y0), 0) >= recv);
    let s10 = select(0.0, 1.0, textureLoad(shadow_map, vec2<i32>(x1, y0), 0) >= recv);
    let s01 = select(0.0, 1.0, textureLoad(shadow_map, vec2<i32>(x0, y1), 0) >= recv);
    let s11 = select(0.0, 1.0, textureLoad(shadow_map, vec2<i32>(x1, y1), 0) >= recv);
    let bil = mix(mix(s00, s10, f.x), mix(s01, s11, f.x), f.y);
    return vec2<f32>(bil, edge);
}

fn sample_shadow(cam_rel: vec3<f32>, ndotl: f32) -> f32 {
    // Shadow factor only; N·L already zeros the unlit hemisphere.
    if (frame.shadow_enabled < 0.5) {
        return 1.0;
    }
    if (ndotl <= 0.0) {
        return 0.0;
    }
    let dims_u = textureDimensions(shadow_map);
    // Step 9: Texel-snapped 2-cascade CSM (side-by-side 2*W x H atlas) on surface views.
    if (frame.csm_vfx_flags.x > 0.5) {
        let tile_w = i32(dims_u.x / 2u);
        let tile_h = i32(dims_u.y);
        let c0 = sample_shadow_cascade_tile(frame.light_view_proj, cam_rel, ndotl, 0, tile_w, tile_h, 1.0);
        if (c0.y > 0.14) {
            return c0.x;
        }
        let c1 = sample_shadow_cascade_tile(frame.light_view_proj_c1, cam_rel, ndotl, tile_w, tile_w, tile_h, 0.55);
        let c1_fade = smoothstep(0.0, 0.12, c1.y);
        let s1 = mix(1.0, c1.x, c1_fade);
        if (c0.y <= 0.0) {
            return s1;
        }
        let blend = smoothstep(0.02, 0.14, c0.y);
        return mix(s1, c0.x, blend);
    }

    // Legacy single-cascade path (keeps 100 km LLO bit-identical).
    let light_clip = frame.light_view_proj * vec4<f32>(cam_rel, 1.0);
    let ndc = light_clip.xyz / max(light_clip.w, 1e-6);
    let uv = vec2<f32>(ndc.x * 0.5 + 0.5, -ndc.y * 0.5 + 0.5);
    if (uv.x < 0.0 || uv.x > 1.0 || uv.y < 0.0 || uv.y > 1.0 || ndc.z < 0.0 || ndc.z > 1.0) {
        return 1.0;
    }
    let cam_alt_m = max(length(frame.camera_pos_world_f32) - MOON_RADIUS_M, 0.0);
    let nd = clamp(ndotl, 0.05, 1.0);
    let tan_theta = sqrt(max(1.0 - nd * nd, 0.0)) / nd;
    let dims = vec2<f32>(dims_u);
    var raw = 1.0;
    if (cam_alt_m < 250.0) {
        let up_geom = safe_normalize3(cam_rel + frame.camera_pos_world_f32, vec3<f32>(0.0, 1.0, 0.0));
        let nd_geom = clamp(min(ndotl, max(dot(up_geom, normalize(frame.sun_dir_world)), 0.05)), 0.05, 1.0);
        let tan_geom = sqrt(max(1.0 - nd_geom * nd_geom, 0.0)) / nd_geom;
        let bias = frame.shadow_bias + 0.00072 * min(tan_geom, 6.0);
        let recv = max(saturate(ndc.z) - bias, 0.0);
        var sum = 0.0;
        for (var yi = -1; yi <= 1; yi++) {
            for (var xi = -1; xi <= 1; xi++) {
                let px = vec2<i32>(uv * dims) + vec2<i32>(xi, yi);
                let closest = textureLoad(shadow_map, px, 0);
                sum += select(0.0, 1.0, closest >= recv);
            }
        }
        raw = sum / 9.0;
    } else {
        // High-altitude terrain shadow map (e.g. 2048² over 18 km = 8.8 m/texel): scale slope bias
        // cleanly at grazing sun angles (e.g. 6.8° on Nobile ridges) to eliminate diagonal acne combs.
        let bias = max(frame.shadow_bias, 0.0045) + 0.0055 * min(tan_theta, 8.0);
        let recv = max(saturate(ndc.z) - bias, 0.0);
        var sum = 0.0;
        for (var yi = -2; yi <= 2; yi++) {
            for (var xi = -2; xi <= 2; xi++) {
                let px = vec2<i32>(uv * dims) + vec2<i32>(xi, yi);
                let closest = textureLoad(shadow_map, px, 0);
                sum += select(0.0, 1.0, closest >= recv);
            }
        }
        raw = sum / 25.0;
    }
    let edge = min(min(uv.x, 1.0 - uv.x), min(uv.y, 1.0 - uv.y));
    let fade = smoothstep(0.0, 0.12, edge);
    return mix(1.0, raw, fade);
}

// Decoupled lander receiver shadow sampling (Cascade 0 when 2-cascade CSM is active):
// 0.085 m normal-offset bias keeps curved crinkled gold foil tanks 100% acne-free.
fn sample_shadow_lander(cam_rel: vec3<f32>, geom_n: vec3<f32>, ndotl: f32) -> f32 {
    if (frame.shadow_enabled < 0.5) {
        return 1.0;
    }
    if (ndotl <= 0.0) {
        return 0.0;
    }
    let cam_alt_m = max(length(frame.camera_pos_world_f32) - MOON_RADIUS_M, 0.0);
    let n_offset_m = select(0.25, 0.085, cam_alt_m < 250.0);
    let pos_biased = cam_rel + geom_n * n_offset_m;
    let light_clip = frame.light_view_proj * vec4<f32>(pos_biased, 1.0);
    let ndc = light_clip.xyz / max(light_clip.w, 1e-6);
    let uv = vec2<f32>(ndc.x * 0.5 + 0.5, -ndc.y * 0.5 + 0.5);
    if (uv.x < 0.0 || uv.x > 1.0 || uv.y < 0.0 || uv.y > 1.0 || ndc.z < 0.0 || ndc.z > 1.0) {
        return 1.0;
    }
    let nd = clamp(ndotl, 0.08, 1.0);
    let tan_theta = sqrt(max(1.0 - nd * nd, 0.0)) / nd;
    let bias = max(frame.shadow_bias, 0.0018) + 0.0014 * min(tan_theta, 4.0);
    let recv = max(saturate(ndc.z) - bias, 0.0);
    let dims_u = textureDimensions(shadow_map);
    let tile_w = select(i32(dims_u.x), i32(dims_u.x / 2u), frame.csm_vfx_flags.x > 0.5);
    let tile_h = i32(dims_u.y);
    let base_px = vec2<i32>(i32(uv.x * f32(tile_w)), i32(uv.y * f32(tile_h)));
    var sum = 0.0;
    for (var yi = -1; yi <= 1; yi++) {
        for (var xi = -1; xi <= 1; xi++) {
            let px = vec2<i32>(clamp(base_px.x + xi, 0, tile_w - 1), clamp(base_px.y + yi, 0, tile_h - 1));
            let closest = textureLoad(shadow_map, px, 0);
            sum += select(0.0, 1.0, closest >= recv);
        }
    }
    let raw = sum / 9.0;
    let edge = min(min(uv.x, 1.0 - uv.x), min(uv.y, 1.0 - uv.y));
    let fade = smoothstep(0.0, 0.12, edge);
    return mix(1.0, raw, fade);
}

// Bilinear-interpolated 5x5 PCF shadow sampling for the curved VR900 engine bell:
// eliminates C0 shadow-texel jagged diagonal staircases on the bell without affecting terrain/gold-foil passes.
fn sample_shadow_lander_bell(cam_rel: vec3<f32>, geom_n: vec3<f32>, ndotl: f32) -> f32 {
    if (frame.shadow_enabled < 0.5) {
        return 1.0;
    }
    if (ndotl <= 0.0) {
        return 0.0;
    }
    let pos_biased = cam_rel + geom_n * 0.016;
    let light_clip = frame.light_view_proj * vec4<f32>(pos_biased, 1.0);
    let ndc = light_clip.xyz / max(light_clip.w, 1e-6);
    let uv = vec2<f32>(ndc.x * 0.5 + 0.5, -ndc.y * 0.5 + 0.5);
    if (uv.x < 0.0 || uv.x > 1.0 || uv.y < 0.0 || uv.y > 1.0 || ndc.z < 0.0 || ndc.z > 1.0) {
        return 1.0;
    }
    let nd = clamp(ndotl, 0.08, 1.0);
    let tan_theta = sqrt(max(1.0 - nd * nd, 0.0)) / nd;
    let bias = max(frame.shadow_bias, 0.0022) + 0.0016 * min(tan_theta, 4.0);
    let recv = max(saturate(ndc.z) - bias, 0.0);
    let dims_u = textureDimensions(shadow_map);
    let tile_w = select(i32(dims_u.x), i32(dims_u.x / 2u), frame.csm_vfx_flags.x > 0.5);
    let tile_h = i32(dims_u.y);
    let fpx = vec2<f32>(uv.x * f32(tile_w) - 0.5, uv.y * f32(tile_h) - 0.5);
    let ipx = vec2<i32>(i32(floor(fpx.x)), i32(floor(fpx.y)));
    let frac = fract(fpx);
    var sum = 0.0;
    var wsum = 0.0;
    for (var yi = -2; yi <= 2; yi++) {
        for (var xi = -2; xi <= 2; xi++) {
            let p00 = vec2<i32>(clamp(ipx.x + xi, 0, tile_w - 1), clamp(ipx.y + yi, 0, tile_h - 1));
            let p10 = vec2<i32>(clamp(ipx.x + xi + 1, 0, tile_w - 1), clamp(ipx.y + yi, 0, tile_h - 1));
            let p01 = vec2<i32>(clamp(ipx.x + xi, 0, tile_w - 1), clamp(ipx.y + yi + 1, 0, tile_h - 1));
            let p11 = vec2<i32>(clamp(ipx.x + xi + 1, 0, tile_w - 1), clamp(ipx.y + yi + 1, 0, tile_h - 1));
            let s00 = select(0.0, 1.0, textureLoad(shadow_map, p00, 0) >= recv);
            let s10 = select(0.0, 1.0, textureLoad(shadow_map, p10, 0) >= recv);
            let s01 = select(0.0, 1.0, textureLoad(shadow_map, p01, 0) >= recv);
            let s11 = select(0.0, 1.0, textureLoad(shadow_map, p11, 0) >= recv);
            let bilerp = mix(mix(s00, s10, frac.x), mix(s01, s11, frac.x), frac.y);
            let w = exp(-0.35 * f32(xi * xi + yi * yi));
            sum += bilerp * w;
            wsum += w;
        }
    }
    let raw = sum / max(wsum, 1e-5);
    let edge = min(min(uv.x, 1.0 - uv.x), min(uv.y, 1.0 - uv.y));
    let fade = smoothstep(0.0, 0.12, edge);
    return mix(1.0, raw, fade);
}

fn distribution_ggx(n: vec3<f32>, h: vec3<f32>, roughness: f32) -> f32 {
    let a = roughness * roughness;
    let a2 = a * a;
    let nh = max(dot(n, h), 0.0);
    let nh2 = nh * nh;
    let denom = nh2 * (a2 - 1.0) + 1.0;
    return a2 / max(PI * denom * denom, 1e-6);
}

fn geometry_schlick_ggx(nv: f32, roughness: f32) -> f32 {
    let r = roughness + 1.0;
    let k = (r * r) / 8.0;
    return nv / max(nv * (1.0 - k) + k, 1e-6);
}

fn geometry_smith(n: vec3<f32>, v: vec3<f32>, l: vec3<f32>, roughness: f32) -> f32 {
    let nv = max(dot(n, v), 0.0);
    let nl = max(dot(n, l), 0.0);
    return geometry_schlick_ggx(nv, roughness) * geometry_schlick_ggx(nl, roughness);
}

fn fresnel_schlick(cos_theta: f32, f0: vec3<f32>) -> vec3<f32> {
    return f0 + (vec3<f32>(1.0) - f0) * pow(saturate(1.0 - cos_theta), 5.0);
}

// Perturb geometric normal with an OpenGL-tangent normal map via screen-space TBN.
// Guard zero-length / non-finite dpdx-dpdy tangents (grazing pad angles); fall back to geom_n.
fn safe_normalize3(v: vec3<f32>, fallback: vec3<f32>) -> vec3<f32> {
    let v2 = dot(v, v);
    if (!is_finite_f32(v2) || v2 < 1e-12) {
        return fallback;
    }
    let n = v * inverseSqrt(v2);
    if (!is_finite_vec3(n)) {
        return fallback;
    }
    return n;
}

fn apply_normal_map(geom_n: vec3<f32>, cam_rel: vec3<f32>, uv: vec2<f32>) -> vec3<f32> {
    let n_sample = textureSample(normal_tex, albedo_samp, uv).xyz * 2.0 - 1.0;
    // Flat 1x1 default is (0.5,0.5,1) → (0,0,1); skip TBN work.
    if (length(n_sample - vec3<f32>(0.0, 0.0, 1.0)) < 0.02) {
        return geom_n;
    }
    let dp1 = dpdx(cam_rel);
    let dp2 = dpdy(cam_rel);
    let duv1 = dpdx(uv);
    let duv2 = dpdy(uv);
    let n = safe_normalize3(geom_n, geom_n);
    var t = safe_normalize3(dp1 * duv2.y - dp2 * duv1.y, vec3<f32>(0.0));
    if (dot(t, t) < 1e-12) {
        return n; // degenerate screen-space tangent → geometric normal
    }
    t = safe_normalize3(t - n * dot(n, t), n);
    let b = cross(n, t);
    let tbn = mat3x3<f32>(t, b, n);
    return safe_normalize3(tbn * n_sample, n);
}

// Globe / collar grade (material._plume_pad == 1). Orbital and Earth-limb views
// draw only the global WAC/LDEM globe, which read darker and flatter than the
// gold full-disk still. NAC, surround-matched ground, and the lander are not
// flagged, so pad and close keep their exposure and mid-gray ground.
// Step 3: Hapke / Lommel–Seeliger diffuse with bounded opposition surge,
// ~120:1 direct-to-ambient (ambient set in lookdev), filmic via tonemap_filmic.
const GLOBE_LS_MIX: f32 = 0.42;
const GLOBE_LIGHT_GAIN: f32 = 1.70;
const GLOBE_CONTRAST: f32 = 1.22;
const GLOBE_PIVOT: f32 = 0.18;
// Opposition surge (Shoemaker–Hapke-style, bounded and tightly phase-gated near zero phase):
// peaks at 0° (<=1.35x) and smoothly gates to 0.0 by ~9.2° (0.16 rad) so 14.6° pad gets 1.00x.
const HAPKE_B0: f32 = 0.35;
const HAPKE_H: f32 = 0.06;

fn lunar_phase_angle(sun: vec3<f32>, view_dir: vec3<f32>) -> f32 {
    return acos(clamp(dot(sun, view_dir), -1.0, 1.0));
}

fn lunar_opposition_surge(phase: f32) -> f32 {
    // B(α) = B0 / (1 + tan(α/2) / h), strictly phase-gated to near-zero phase.
    let gate = 1.0 - smoothstep(0.03, 0.16, phase);
    let t = tan(min(phase * 0.5, 1.2));
    let b = (HAPKE_B0 / max(1.0 + t / HAPKE_H, 1e-3)) * gate;
    return 1.0 + clamp(b, 0.0, 0.35);
}


// Step 8: Sparse DEM horizon map lookup over active toroidal L4-L7 pyramid.
// Returns [0..1] direct-sun visibility (1.0 when dummy 1x1 texture is bound, keeping 100 km LLO bit-identical).
// Returns vec2(max_elev_rad, penumbra_rad) bilinearly interpolated from the Rgba32Float horizon map.
fn horizon_texel_level(level: i32, base_lvl: i32, face: i32, slot: vec2<i32>, local_px: vec2<f32>) -> vec2<f32> {
    let face_slot = max(tor_face_slot(face), 0);
    let ring = tor_ring();
    let tile_dim = 128;
    let level_px = ring * tile_dim;
    let li = clamp(level - base_lvl, 0, 3);
    let lx = li % 2;
    let ly = li / 2;
    let org = vec2<i32>(
        face_slot * 2 * level_px + lx * level_px + slot.x * tile_dim,
        ly * level_px + slot.y * tile_dim,
    );
    let xy = clamp(local_px * (128.0 / 256.0) - vec2<f32>(0.5), vec2<f32>(0.0), vec2<f32>(126.999));
    let base = vec2<i32>(i32(floor(xy.x)), i32(floor(xy.y)));
    let f = xy - vec2<f32>(base);
    let e00 = textureLoad(horizon_tex, org + base, 0).rg;
    let e10 = textureLoad(horizon_tex, org + base + vec2<i32>(1, 0), 0).rg;
    let e01 = textureLoad(horizon_tex, org + base + vec2<i32>(0, 1), 0).rg;
    let e11 = textureLoad(horizon_tex, org + base + vec2<i32>(1, 1), 0).rg;
    return mix(mix(e00, e10, f.x), mix(e01, e11, f.x), f.y);
}

// Returns vec2(direct_sun_vis [0..1], max_horizon_elev_rad).
// At 100 km LLO (dummy 1x1 texture), returns (1.0, -1.5) for 0-diff parity.
fn sample_horizon_info(world_p: vec3<f32>, sun: vec3<f32>) -> vec2<f32> {
    if (frame.local_n_half_deg < 0.5 || material.lighting_mode > 0.5) {
        return vec2<f32>(1.0, -1.5);
    }
    let hdims = textureDimensions(horizon_tex);
    if (hdims.x <= 1u || hdims.y <= 1u) {
        return vec2<f32>(1.0, -1.5);
    }
    let face = tor_face_of(world_p);
    if (tor_face_slot(face) < 0) {
        return vec2<f32>(1.0, -1.5);
    }
    let cam_alt_h = max(length(frame.camera_pos_world_f32) - MOON_RADIUS_M, 0.0);
    let base_lvl = select(4, 5, cam_alt_h < 40000.0);
    let uv = tor_face_uv(face, world_p);
    var h_val = vec2<f32>(-1.5, 0.0055);
    var found = false;
    for (var l = base_lvl + 3; l >= base_lvl; l--) {
        let loc = tor_locate(l, face, uv);
        if (loc.ok) {
            h_val = horizon_texel_level(l, base_lvl, face, loc.slot, loc.local);
            if (l > base_lvl) {
                let morph = tor_ring_margin_blend(l, face, uv);
                if (morph > 0.001) {
                    let loc_c = tor_locate(l - 1, face, uv);
                    if (loc_c.ok) {
                        let e_coarse = horizon_texel_level(l - 1, base_lvl, face, loc_c.slot, loc_c.local);
                        h_val = mix(h_val, e_coarse, morph);
                    }
                }
            }
            found = true;
            break;
        }
    }
    if (!found || h_val.x < -1.0) {
        return vec2<f32>(1.0, -1.5);
    }
    let up = safe_normalize3(world_p, vec3<f32>(0.0, 1.0, 0.0));
    let sun_elev = asin(clamp(dot(up, sun), -1.0, 1.0));
    let pen = max(h_val.y, 0.00465);
    let vis = 1.0 - smoothstep(sun_elev - pen, sun_elev + pen, h_val.x);
    return vec2<f32>(vis, h_val.x);
}

fn sample_horizon_shadow(world_p: vec3<f32>, sun: vec3<f32>) -> f32 {
    return sample_horizon_info(world_p, sun).x;
}

// Step 8b: C1-continuous physical sub-pixel terminator ramp over [-w, +w].
// Combines solar angular half-radius (~0.0046 rad) with modest sub-pixel macro-roughness slope variance
// scaling with pixel world footprint (0.0..0.055; strictly bypassed at >= 60 km so 100 km LLO is 0-diff).
fn soft_terminator_ndotl(raw_ndotl: f32, cam_rel: vec3<f32>) -> f32 {
    let cam_alt_m = max(length(frame.camera_pos_world_f32) - MOON_RADIUS_M, 0.0);
    if (cam_alt_m >= 60000.0) {
        return max(raw_ndotl, 0.0);
    }
    let px_foot = max(length(cam_rel) * 0.00105, 0.001);
    let macro_var = clamp(smoothstep(4.0, 48.0, px_foot) * 0.028, 0.0, 0.028);
    let w = 0.0046 + macro_var;
    if (raw_ndotl <= -w) {
        return 0.0;
    }
    if (raw_ndotl >= w) {
        return raw_ndotl;
    }
    let t = raw_ndotl + w;
    return (t * t) / (4.0 * w);
}

// Smooth macro-sphere terminator mask preventing perturbed crater normals from catching
// direct sunlight past the lunar horizon (allows grazing DEM peaks < 1-2 deg only).
// Strictly returns 1.0 when macro_ndotl >= 0.045 so 100 km LLO stays bit-identical.
fn macro_horizon_sun_mask(world_p: vec3<f32>, sun: vec3<f32>) -> vec2<f32> {
    let up_macro = safe_normalize3(world_p, vec3<f32>(0.0, 1.0, 0.0));
    let macro_ndotl = dot(up_macro, sun);
    if (macro_ndotl >= 0.045) {
        return vec2<f32>(1.0, 1.0);
    }
    let h_above_m = clamp(length(world_p) - MOON_RADIUS_M, 0.0, 6000.0);
    // Physical horizon dip for peak elevation h: sqrt(2h/R), capped to 0.022 rad (~1.26 deg)
    // so grazing rims catch sun within < 1.8 deg while deep nightside stays strictly dark.
    let peak_allow = min(sqrt(max(2.0 * h_above_m / MOON_RADIUS_M, 0.0)), 0.022);
    let direct_vis = smoothstep(-0.008 - peak_allow, 0.024, macro_ndotl);
    let amb_scale = mix(0.08, 1.0, smoothstep(-0.04, 0.02, macro_ndotl));
    return vec2<f32>(direct_vis, amb_scale);
}

// Analytical lunar sphere umbra + solar-disc penumbra visibility for spacecraft in orbit/descent.
// Returns 1.0 everywhere on the sunlit hemisphere (dot(world_pos, sun) >= 0) so sunlit views are unchanged.
fn lunar_eclipse_visibility(world_pos: vec3<f32>, sun_dir: vec3<f32>) -> f32 {
    let proj = dot(world_pos, sun_dir);
    if (proj >= 0.0) {
        return 1.0;
    }
    let perp = world_pos - sun_dir * proj;
    let d_perp = length(perp);
    let penumbra_half = max(-proj * 0.00465, 1.0);
    return smoothstep(MOON_RADIUS_M - penumbra_half, MOON_RADIUS_M + penumbra_half, d_perp);
}

// Crisp local heightfield shadow raymarch against resident toroidal L8/L7/L6 DEM (< 45 km only).
// Captures jagged rim-cast geometric shadows at 28 m .. 2.9 km that complement the 95 km horizon map.
// Strictly bypassed at >= 45 km (100 km LLO returns 1.0 bit-identically).
fn sample_near_heightfield_shadow(world_p: vec3<f32>, sun: vec3<f32>, dist_m: f32) -> f32 {
    if (frame.local_n_half_deg < 0.5 || material.lighting_mode > 0.5 || dist_m > 65000.0) {
        return 1.0;
    }
    let cam_alt_m = max(length(frame.camera_pos_world_f32) - MOON_RADIUS_M, 0.0);
    if (cam_alt_m >= 45000.0) {
        return 1.0;
    }
    let up = safe_normalize3(world_p, vec3<f32>(0.0, 1.0, 0.0));
    let sin_e = dot(up, sun);
    // Above ~38 deg sun elevation local crater walls rarely cast self-shadows; below -1.5 deg macro mask handles it.
    if (sin_e > 0.62 || sin_e < -0.026) {
        return 1.0;
    }
    let sun_h_raw = sun - up * sin_e;
    let sun_h_len = length(sun_h_raw);
    if (sun_h_len < 1e-4) {
        return 1.0;
    }
    let sun_h = sun_h_raw / sun_h_len;
    let sun_elev = asin(clamp(sin_e, -1.0, 1.0));

    let face0 = tor_face_of(world_p);
    let uv0 = tor_face_uv(face0, world_p);
    let lvl0 = tor_height_level(world_p);
    if (lvl0 < 5) {
        return 1.0;
    }
    let loc0 = tor_locate(lvl0, face0, uv0);
    if (!loc0.ok) {
        return 1.0;
    }
    let h0 = tor_height_bicubic(lvl0, face0, loc0);
    let steps_d = array<f32, 8>(32.0, 72.0, 150.0, 310.0, 620.0, 1180.0, 2150.0, 3600.0);
    var max_block_rad = -1.5;
    for (var i = 0; i < 8; i++) {
        let d = steps_d[i];
        let p_s = world_p + sun_h * d;
        let f_s = tor_face_of(p_s);
        let uv_s = tor_face_uv(f_s, p_s);
        var h_s = h0;
        var ok_s = false;
        // Prefer lvl0 for crisp near steps, falling back one level for outer steps.
        let l_try = select(lvl0, max(lvl0 - 1, 5), i >= 5);
        let loc_s = tor_locate(l_try, f_s, uv_s);
        if (loc_s.ok) {
            h_s = tor_height_bicubic(l_try, f_s, loc_s);
            ok_s = true;
        } else if (l_try > 5) {
            let loc_fb = tor_locate(l_try - 1, f_s, uv_s);
            if (loc_fb.ok) {
                h_s = tor_height_bicubic(l_try - 1, f_s, loc_fb);
                ok_s = true;
            }
        }
        if (ok_s) {
            // Account for lunar curvature drop along tangent step d.
            let curv_drop = (d * d) / (2.0 * MOON_RADIUS_M);
            let dh = (h_s - curv_drop) - h0;
            let self_clear = select(0.0, 0.0045, i == 0);
            let elev_rad = atan2(dh, d) - self_clear;
            max_block_rad = max(max_block_rad, elev_rad);
        }
    }
    let penumbra = 0.0095 + 0.0032 * smoothstep(2000.0, 35000.0, dist_m);
    let vis = 1.0 - smoothstep(sun_elev - penumbra, sun_elev + penumbra, max_block_rad);
    let fade = (1.0 - smoothstep(32000.0, 45000.0, cam_alt_m)) * (1.0 - smoothstep(45000.0, 65000.0, dist_m));
    return mix(1.0, vis, fade);
}

fn lit_lunar(albedo_in: vec3<f32>, n: vec3<f32>, sun: vec3<f32>, view_dir: vec3<f32>, cam_rel: vec3<f32>) -> vec3<f32> {
    let globe = material._plume_pad > 0.5;
    let cam_alt_m = max(length(frame.camera_pos_world_f32) - MOON_RADIUS_M, 0.0);
    var albedo = albedo_in;
    if (globe) {
        if (cam_alt_m < 60000.0) {
            let up_alb = safe_normalize3(cam_rel + frame.camera_pos_world_f32, vec3<f32>(0.0, 1.0, 0.0));
            let polar_w = smoothstep(0.84, 0.93, abs(up_alb.y));
            if (polar_w > 0.001) {
                let lum_raw = dot(albedo, vec3<f32>(0.2126, 0.7152, 0.0722));
                // LROC WAC polar mosaics contain baked-in permanent shadow black pixels (lum ~ 0).
                // Restore baked PSR voids to physical lunar polar highland reflectance (~0.155)
                // so real 3D DEM shadows + dayside bowl bounce drive contrast instead of baked #000.
                let psr_void = (1.0 - smoothstep(0.015, 0.085, lum_raw)) * polar_w;
                albedo = mix(albedo, vec3<f32>(0.124, 0.122, 0.118), psr_void);
            }
        }
        // Contrast around the local mare/highland mid level, luminance only,
        // so maria stay dark while highland and ray detail separates.
        let lum = dot(albedo, vec3<f32>(0.2126, 0.7152, 0.0722));
        let lum_c = GLOBE_PIVOT * pow(max(lum, 1e-5) / GLOBE_PIVOT, GLOBE_CONTRAST);
        albedo = albedo * (lum_c / max(lum, 1e-5));
        if (geo.params0.x > 0.5) {
            // Subtle warm-neutral lunar regolith tint across all altitudes (sunlit R-B ~ +7..+10 sRGB).
            albedo = albedo * vec3<f32>(1.048, 1.000, 0.922);
        } else if (cam_alt_m < 60000.0) {
            // Subtle warm-neutral lunar regolith tint matching Apollo/Nobile reference (~[143.7, 140.3, 135.1]).
            albedo = albedo * vec3<f32>(1.024, 1.000, 0.964);
        }
    }
    let raw_ndotl = dot(n, sun);
    let ndotl = soft_terminator_ndotl(raw_ndotl, cam_rel);
    let ndotv = max(dot(n, view_dir), 0.001);
    // Lommel–Seeliger + mild Lambert / Hapke macro-roughness. No grazing specular sheen on regolith.
    let ls = ndotl / max(ndotl + ndotv, 0.001);
    let ls_mix = select(0.90, GLOBE_LS_MIX, globe);
    var photo = mix(ndotl, ls, ls_mix);
    let phase = lunar_phase_angle(sun, view_dir);
    if (geo.params0.x > 0.5) {
        // Physically-based Hapke / Lommel-Seeliger + Oren-Nayar macro-roughness + retro-reflective opposition surge.
        let on_orb = oren_nayar_factor(n, sun, view_dir, 0.46);
        let hapke_ls = ndotl / max(ndotl + ndotv, 0.015);
        photo = mix(on_orb, hapke_ls * 1.15, 0.62);
        let opp_t = tan(min(phase * 0.5, 1.2));
        let opp = 1.0 + clamp(0.45 / max(1.0 + opp_t / 0.08, 1e-3), 0.0, 0.45) * (1.0 - smoothstep(0.05, 0.35, phase));
        // Smooth macro-sphere sunlit orbital limb grazing catch so bright sunlit limbs produce
        // a silky continuous optical halation onto black space (zero lumpy local bumps on 04d).
        let up_orb = safe_normalize3(cam_rel + frame.camera_pos_world_f32, n);
        let ndotv_orb = max(dot(up_orb, view_dir), 0.001);
        let ndotl_orb = max(dot(up_orb, sun), 0.0);
        let limb_graze = (1.0 - smoothstep(0.03, 0.22, ndotv_orb)) * smoothstep(0.10, 0.48, ndotl_orb) * smoothstep(25000.0, 75000.0, cam_alt_m);
        photo = photo * opp * mix(0.84, 1.0, pow(max(ndotl, 0.0), 0.14)) * (1.0 + 0.95 * limb_graze);
    } else {
        photo = photo * lunar_opposition_surge(phase);
        // Soft limb darkening at grazing incidence (dusty regolith, not plastic).
        let graze = pow(max(ndotl, 0.0), 0.15);
        photo = photo * mix(0.82, 1.0, graze);
    }
    let local_shadow = sample_shadow(cam_rel, max(raw_ndotl, 0.0));
    let world_p = cam_rel + frame.camera_pos_world_f32;
    let h_info = sample_horizon_info(world_p, sun);
    let horiz_shadow = h_info.x;
    let near_hf_shadow = sample_near_heightfield_shadow(world_p, sun, length(cam_rel));
    let term_mask = macro_horizon_sun_mask(world_p, sun);
    let geom_shadow = min(min(local_shadow, horiz_shadow), near_hf_shadow);
    let shadow = geom_shadow * term_mask.x;
    // Dayside-only crater-bowl indirect regolith bounce (< 60 km), strictly off on planetary nightside
    // and leaving 100 km LLO strictly at frame.ambient (0.0083).
    var eff_ambient = frame.ambient * term_mask.y;
    if (geo.params0.x > 0.5) {
        eff_ambient = min(eff_ambient, 0.0045 * term_mask.y);
    }
    if (cam_alt_m < 60000.0 && term_mask.x > 0.01) {
        let up_b = safe_normalize3(world_p, vec3<f32>(0.0, 1.0, 0.0));
        let sun_up_b = dot(up_b, sun);
        let sun_elev_b = asin(clamp(sun_up_b, -1.0, 1.0));
        let dayside_b = smoothstep(0.005, 0.06, sun_up_b);
        let sun_h_b = safe_normalize3(sun - up_b * sun_up_b, up_b);
        // Walls facing the sunlit opposite rim receive stronger indirect regolith bounce.
        let opp_wall = 0.55 + 0.45 * saturate(dot(n, -sun_h_b));
        let in_shadow = 1.0 - geom_shadow * smoothstep(0.0, 0.16, ndotl);
        let rim_concavity = smoothstep(0.025, 0.25, max(h_info.y, select(0.0, 0.18, near_hf_shadow < 0.85)));
        if (geo.params0.x > 0.5) {
            let sky_hemi = 0.35 + 0.65 * max(dot(n, up_b), 0.0);
            let bowl_bounce = rim_concavity * smoothstep(0.01, 0.18, sun_elev_b) * dayside_b * opp_wall * sky_hemi;
            eff_ambient = mix(eff_ambient, geo.params1.x, bowl_bounce * in_shadow);
        } else {
            let bowl_bounce = rim_concavity * smoothstep(0.01, 0.18, sun_elev_b) * dayside_b * opp_wall;
            eff_ambient = mix(eff_ambient, 0.088, bowl_bounce * in_shadow);
        }
    }
    // Pad exposure stays 2.70; scale lands sunlit ground near IM-3 mid-gray (~113).
    var gain = SUN_IRRADIANCE * 0.44;
    if (globe) {
        gain = gain * GLOBE_LIGHT_GAIN;
    }
    if (geo.params0.x > 0.5) {
        // Linear HDR lunar solar radiance calibrated so sunlit rolling terrain lands at
        // linear ~0.40-0.65 (sRGB p50 ~162-174 after AgX) and bright backlit rims > 1.25 drive bloom.
        gain = gain * 1.48;
    }
    // Direct-to-ambient contrast comes from frame.ambient (~1/120).
    var lit = albedo * (eff_ambient + (1.0 - eff_ambient) * photo * shadow) * gain / PI;
    if (globe && cam_alt_m < 60000.0 && geo.params0.x < 0.5) {
        // Legacy LDR shoulder (disabled in HDR mode so AgX handles roll-off cleanly).
        lit = lit / (vec3<f32>(1.0) + max(lit - vec3<f32>(0.34), vec3<f32>(0.0)) * 0.78);
    }
    return lit;
}

// Energy-preserving Oren–Nayar macroscopic roughness factor (sigma in radians, ~0.52 rad ≈ 30° dry regolith).
// Normalized by 1/A so mean sunlit diffuse reflectance does not suffer uncompensated 0.775x darkening.
fn oren_nayar_factor(n: vec3<f32>, l: vec3<f32>, v: vec3<f32>, sigma: f32) -> f32 {
    let ndotl = max(dot(n, l), 0.0);
    let ndotv = max(dot(n, v), 0.001);
    let s2 = sigma * sigma;
    let a = 1.0 - 0.5 * (s2 / (s2 + 0.33));
    let b = 0.45 * (s2 / (s2 + 0.09));
    let l_perp = l - n * ndotl;
    let v_perp = v - n * ndotv;
    let len_prod = sqrt(max(dot(l_perp, l_perp) * dot(v_perp, v_perp), 1e-10));
    let cos_dphi = max(dot(l_perp, v_perp) / len_prod, 0.0);
    let theta_i = acos(clamp(ndotl, 0.0, 1.0));
    let theta_r = acos(clamp(ndotv, 0.0, 1.0));
    let alpha = max(theta_i, theta_r);
    let beta = min(theta_i, theta_r);
    return ndotl * (1.0 + (b / max(a, 0.5)) * cos_dphi * sin(alpha) * tan(min(beta, 1.48)));
}

// Close-range dusty lunar regolith reflectance calibration (< 4 km smoothstep; 0 at >= 4 km,
// so mid-alt near_lowsun @ 12 km and orbital llo @ 100 km stay untouched).
fn close_regolith_lift_gain(micro_w: f32) -> f32 {
    let cam_alt_m = max(length(frame.camera_pos_world_f32) - MOON_RADIUS_M, 0.0);
    let close_w = (1.0 - smoothstep(1200.0, 4000.0, cam_alt_m)) * micro_w;
    // Mild sunlit highlight lift across 4-18 km mare/highland approach (0 at >= 22 km so LLO is untouched).
    let mid_alt_w = smoothstep(1800.0, 5000.0, cam_alt_m) * micro_w;
    return mix(mix(1.0, 1.18, mid_alt_w), 1.58, close_w);
}

// Step 4c: powdery dry lunar regolith BRDF with energy-preserving Oren-Nayar roughness,
// close-range dusty reflectance calibration, micro-shadowing, and crease-only cavity AO.
// Only called when micro_w > 0 (< 18 km); llo (100 km) never enters this function.
fn lit_lunar_micro(
    albedo_in: vec3<f32>,
    n: vec3<f32>,
    sun: vec3<f32>,
    view_dir: vec3<f32>,
    cam_rel: vec3<f32>,
    micro_w: f32,
    micro_shadow: f32,
    cavity_ao: f32,
) -> vec3<f32> {
    let globe = material._plume_pad > 0.5;
    var albedo = albedo_in;
    if (globe) {
        let up_alb_m = safe_normalize3(cam_rel + frame.camera_pos_world_f32, vec3<f32>(0.0, 1.0, 0.0));
        let polar_wm = smoothstep(0.84, 0.93, abs(up_alb_m.y));
        if (polar_wm > 0.001) {
            let lum_raw_m = dot(albedo, vec3<f32>(0.2126, 0.7152, 0.0722));
            let psr_void_m = (1.0 - smoothstep(0.015, 0.085, lum_raw_m)) * polar_wm;
            albedo = mix(albedo, vec3<f32>(0.124, 0.122, 0.118), psr_void_m);
        }
        let cam_alt_c = max(length(frame.camera_pos_world_f32) - MOON_RADIUS_M, 0.0);
        let close_c_w = (1.0 - smoothstep(1200.0, 4000.0, cam_alt_c)) * micro_w;
        let eff_contrast = mix(1.12, 1.08, close_c_w);
        let eff_pivot = mix(0.145, 0.14, close_c_w);
        let lum = dot(albedo, vec3<f32>(0.2126, 0.7152, 0.0722));
        let lum_c = eff_pivot * pow(max(lum, 1e-5) / eff_pivot, eff_contrast);
        let warm_tint = select(vec3<f32>(1.024, 1.000, 0.964), vec3<f32>(1.036, 1.000, 0.946), geo.params0.x > 0.5);
        albedo = albedo * (lum_c / max(lum, 1e-5)) * warm_tint;
    }
    let raw_ndotl = dot(n, sun);
    let ndotl = soft_terminator_ndotl(raw_ndotl, cam_rel);
    let ndotv = max(dot(n, view_dir), 0.001);
    let ls = ndotl / max(ndotl + ndotv, 0.001);
    let ls_mix = select(0.90, GLOBE_LS_MIX, globe);
    let on_diff = oren_nayar_factor(n, sun, view_dir, 0.52);
    let diff_term = mix(ndotl, on_diff, 0.78 * micro_w);
    var photo = mix(diff_term, ls, ls_mix);
    let phase = lunar_phase_angle(sun, view_dir);
    if (geo.params0.x > 0.5) {
        let hapke_ls = ndotl / max(ndotl + ndotv, 0.015);
        photo = mix(on_diff, hapke_ls * 1.15, 0.56);
        let opp_t = tan(min(phase * 0.5, 1.2));
        let opp = 1.0 + clamp(0.45 / max(1.0 + opp_t / 0.08, 1e-3), 0.0, 0.45) * (1.0 - smoothstep(0.05, 0.35, phase));
        photo = photo * opp * mix(0.84, 1.0, pow(max(ndotl, 0.0), 0.14));
    } else {
        photo = photo * lunar_opposition_surge(phase);
        let graze = pow(max(ndotl, 0.0), 0.15);
        photo = photo * mix(0.84, 1.0, graze);
    }
    let world_p = cam_rel + frame.camera_pos_world_f32;
    let up_terr_s = safe_normalize3(world_p, n);
    let dist_cam_m = length(cam_rel);
    // Close-up footpad: keep receiver offset sub-millimeter so cast shadow meets sole lip.
    let terr_min_off = select(0.024, select(0.007, 0.0003, dist_cam_m < 8.0), dist_cam_m < 18.0);
    let terr_n_off = up_terr_s * select(clamp(dist_cam_m * 0.0012, terr_min_off, 0.050), 0.0003, dist_cam_m < 8.0);
    let local_shadow_raw = sample_shadow(cam_rel + terr_n_off, max(raw_ndotl, 0.0));
    let local_shadow = mix(1.0, local_shadow_raw, smoothstep(0.0, 0.20, max(raw_ndotl, 0.0)));
    let h_info = sample_horizon_info(world_p, sun);
    let horiz_shadow = h_info.x;
    let near_hf_shadow = sample_near_heightfield_shadow(world_p, sun, dist_cam_m);
    let term_mask = macro_horizon_sun_mask(world_p, sun);
    let geom_shadow = min(min(local_shadow, horiz_shadow), near_hf_shadow);
    let shadow = geom_shadow * micro_shadow * term_mask.x;
    var eff_ambient = frame.ambient * term_mask.y;
    if (geo.params0.x > 0.5) {
        eff_ambient = min(eff_ambient, 0.0045 * term_mask.y);
    }
    let in_shadow_bowl = 1.0 - geom_shadow * smoothstep(0.0, 0.18, ndotl);
    // Dayside-only directional crater-bowl regolith bounce so steep inner walls & gullies stay
    // legible while planetary nightside stays dark.
    let sun_up_m = dot(up_terr_s, sun);
    let dayside_gate = smoothstep(0.005, 0.06, sun_up_m);
    let sun_h_m = safe_normalize3(sun - up_terr_s * sun_up_m, up_terr_s);
    let opp_wall_m = 0.55 + 0.45 * saturate(dot(n, -sun_h_m));
    let rim_concav_m = smoothstep(0.025, 0.25, max(h_info.y, select(0.0, 0.18, near_hf_shadow < 0.85)));
    if (geo.params0.x > 0.5) {
        // Modulate bowl bounce strictly by (opposite sunlit wall * cavity_ao) * (detail normal . sky hemisphere)
        // targeting Nobile shadow-to-sunlit ratio ~0.08-0.12 (sRGB p50 ~12-22) with visible shadowed rubble.
        let sky_hemi_m = 0.35 + 0.65 * max(dot(n, up_terr_s), 0.0);
        let mid_fill_w = smoothstep(250.0, 2600.0, dist_cam_m) * in_shadow_bowl * dayside_gate * opp_wall_m * sky_hemi_m;
        eff_ambient = mix(eff_ambient, geo.params1.x * 0.55, mid_fill_w * 0.70);
        if (rim_concav_m > 0.01 && dayside_gate > 0.01) {
            let sun_elev_b = asin(clamp(sun_up_m, -1.0, 1.0));
            let bowl_bounce = rim_concav_m * smoothstep(0.01, 0.18, sun_elev_b) * dayside_gate * opp_wall_m * sky_hemi_m;
            eff_ambient = max(eff_ambient, mix(eff_ambient, geo.params1.x, bowl_bounce * in_shadow_bowl));
        }
    } else {
        let mid_fill_w = smoothstep(250.0, 2600.0, dist_cam_m) * in_shadow_bowl * dayside_gate * opp_wall_m;
        eff_ambient = mix(eff_ambient, 0.036, mid_fill_w * 0.85);
        if (rim_concav_m > 0.01 && dayside_gate > 0.01) {
            let sun_elev_b = asin(clamp(sun_up_m, -1.0, 1.0));
            let bowl_bounce = rim_concav_m * smoothstep(0.01, 0.18, sun_elev_b) * dayside_gate * opp_wall_m;
            eff_ambient = max(eff_ambient, mix(eff_ambient, 0.078, bowl_bounce * in_shadow_bowl));
        }
    }
    var gain = SUN_IRRADIANCE * 0.44 * close_regolith_lift_gain(micro_w);
    if (globe) {
        gain = gain * GLOBE_LIGHT_GAIN;
    }
    if (geo.params0.x > 0.5) {
        gain = gain * 1.48;
    }
    // Crease-only cavity AO (~1.0 on flat soil); frame.ambient = 0.0083 keeps open shadows crisp.
    let direct_term = (1.0 - eff_ambient) * photo * shadow * cavity_ao;
    let amb_term = eff_ambient * select(mix(0.82, 1.0, cavity_ao), mix(0.55, 1.0, cavity_ao), geo.params0.x > 0.5);
    var lit = albedo * (amb_term + direct_term) * gain / PI;
    // Phase 13 Stage 3c: NAC shadow floor matches Baseline (zero artificial fill washout).
    if (globe && geo.params0.x < 0.5) {
        lit = lit / (vec3<f32>(1.0) + max(lit - vec3<f32>(0.34), vec3<f32>(0.0)) * 0.78);
    }
    return lit;
}

// Step 9: Spacecraft PBR parity vs docs/refs/im3_gold_front.png & im3_gold_side.png.
// - Canary-yellow tanks/brackets -> crinkled metallic Kapton gold foil with procedural crinkle facets.
// - Yellow footpads near base plane -> bright brushed silver/titanium metal.
// - White hull panels calibrated so seams, rivets, and NASA / Intuitive Machines logos stay crisp (<1% clip).
fn crinkle_foil_grad(p: vec3<f32>) -> vec3<f32> {
    let eps = 0.012;
    let f0 = abs(vnoise2(p.xy * 34.0 + p.z * 19.0)) * 0.60 + abs(vnoise2(p.yz * 76.0 - p.x * 41.0)) * 0.40;
    let fx = abs(vnoise2((p.xy + vec2<f32>(eps, 0.0)) * 34.0 + p.z * 19.0)) * 0.60 + abs(vnoise2(p.yz * 76.0 - (p.x + eps) * 41.0)) * 0.40;
    let fy = abs(vnoise2((p.xy + vec2<f32>(0.0, eps)) * 34.0 + p.z * 19.0)) * 0.60 + abs(vnoise2((p.yz + vec2<f32>(eps, 0.0)) * 76.0 - p.x * 41.0)) * 0.40;
    let fz = abs(vnoise2(p.xy * 34.0 + (p.z + eps) * 19.0)) * 0.60 + abs(vnoise2((p.yz + vec2<f32>(0.0, eps)) * 76.0 - p.x * 41.0)) * 0.40;
    return vec3<f32>(fx - f0, fy - f0, fz - f0) / eps;
}


fn vec4_at(v: vec4<f32>, c: u32) -> f32 {
    if (c == 0u) { return v.x; }
    if (c == 1u) { return v.y; }
    if (c == 2u) { return v.z; }
    return v.w;
}

fn mat_nozzle_ring(which: u32, idx: u32) -> f32 {
    let g = idx >> 2u;
    let c = idx & 3u;
    var v = vec4<f32>(0.0);
    if (which == 0u) {
        if (g == 0u) { v = material.nozzle_temps[0]; }
        else if (g == 1u) { v = material.nozzle_temps[1]; }
        else if (g == 2u) { v = material.nozzle_temps[2]; }
        else if (g == 3u) { v = material.nozzle_temps[3]; }
        else if (g == 4u) { v = material.nozzle_temps[4]; }
        else { v = material.nozzle_temps[5]; }
    } else if (which == 1u) {
        if (g == 0u) { v = material.nozzle_inner_temps[0]; }
        else if (g == 1u) { v = material.nozzle_inner_temps[1]; }
        else if (g == 2u) { v = material.nozzle_inner_temps[2]; }
        else if (g == 3u) { v = material.nozzle_inner_temps[3]; }
        else if (g == 4u) { v = material.nozzle_inner_temps[4]; }
        else { v = material.nozzle_inner_temps[5]; }
    } else {
        if (g == 0u) { v = material.nozzle_peaks[0]; }
        else if (g == 1u) { v = material.nozzle_peaks[1]; }
        else if (g == 2u) { v = material.nozzle_peaks[2]; }
        else if (g == 3u) { v = material.nozzle_peaks[3]; }
        else if (g == 4u) { v = material.nozzle_peaks[4]; }
        else { v = material.nozzle_peaks[5]; }
    }
    return vec4_at(v, c);
}

// Linearly sample a 24-ring 1D axial nozzle thermal array (which: 0=outer, 1=inner, 2=peak).
fn sample_nozzle_ring_24(which: u32, s_in: f32) -> f32 {
    let f = clamp(s_in, 0.0, 1.0) * 23.0;
    let i0 = u32(clamp(floor(f), 0.0, 23.0));
    let i1 = min(i0 + 1u, 23u);
    let t = fract(f);
    return mix(mat_nozzle_ring(which, i0), mat_nozzle_ring(which, i1), t);
}

// Physically based Planckian blackbody linear-sRGB chromaticity + Stefan-Boltzmann radiance.
// ~750 K faint cherry -> 1000 K dull red -> 1250 K red-orange -> 1500 K orange -> 1800+ K amber-yellow -> 2200+ K yellow-white.
// Physical visible-band RGB Planck blackbody radiance calibrated directly against sunlit lunar HDR
// exposure (SUN_IRRADIANCE = 9.0): evaluates B(lambda, T) at sRGB primaries (650, 540, 460 nm)
// so visible intensity drops exponentially with temperature (Wien's law), keeping lower-bell rings
// (< 1050 K) dark plum-grey/metallic in lunar daylight while upper-throat rings (1650-1900 K) glow
// bright orange-yellow-white.
fn planck_blackbody_hdr(temp_k: f32, eps: f32) -> vec3<f32> {
    if (temp_k < 650.0) {
        return vec3<f32>(0.0);
    }
    let t = clamp(temp_k, 650.0, 3200.0);
    let c2_over_lam = vec3<f32>(22135.0, 26644.0, 31278.0);
    let inv_t = 1.0 / t;
    let inv_tref = 1.0 / 1780.0;
    let rel_r = exp(clamp(c2_over_lam.x * (inv_tref - inv_t), -40.0, 8.0));
    let rel_g = exp(clamp(c2_over_lam.y * (inv_tref - inv_t), -40.0, 8.0)) * 0.42;
    let rel_b = exp(clamp(c2_over_lam.z * (inv_tref - inv_t), -40.0, 8.0)) * 0.12;
    let onset = smoothstep(650.0, 780.0, t);
    return vec3<f32>(rel_r, rel_g, rel_b) * (eps * 3.10 * onset);
}

// Persistent metallic temper / heat-tint oxidation from peak achieved wall temperature (K).
// Raw refractory alloy (<480 K) -> straw (~530 K) -> bronze (~610 K) -> violet-blue (~720 K) -> dark oxidized gunmetal (>900 K).
fn nozzle_heat_tint(base_albedo: vec3<f32>, peak_k: f32) -> vec3<f32> {
    if (peak_k < 470.0) {
        return base_albedo;
    }
    let straw  = vec3<f32>(0.24, 0.20, 0.12);
    let bronze = vec3<f32>(0.20, 0.12, 0.08);
    let violet = vec3<f32>(0.11, 0.12, 0.22);
    let gunmet = vec3<f32>(0.085, 0.090, 0.105);
    var tint = base_albedo;
    if (peak_k < 560.0) {
        tint = mix(base_albedo, straw, smoothstep(470.0, 560.0, peak_k) * 0.55);
    } else if (peak_k < 660.0) {
        tint = mix(straw, bronze, smoothstep(560.0, 660.0, peak_k)) * 0.65 + base_albedo * 0.35;
    } else if (peak_k < 820.0) {
        tint = mix(bronze, violet, smoothstep(660.0, 820.0, peak_k)) * 0.65 + base_albedo * 0.35;
    } else {
        tint = mix(violet, gunmet, smoothstep(820.0, 1150.0, peak_k)) * 0.72 + base_albedo * 0.28;
    }
    return tint;
}

fn lit_pbr(albedo_in: vec3<f32>, n: vec3<f32>, sun: vec3<f32>, view_dir: vec3<f32>, cam_rel: vec3<f32>, uv: vec2<f32>) -> vec4<f32> {
    let metallic_s = textureSample(metallic_tex, albedo_samp, uv).r;
    var roughness = clamp(textureSample(roughness_tex, albedo_samp, uv).r, 0.06, 1.0);
    let albedo_lum_in = dot(albedo_in, vec3<f32>(0.2126, 0.7152, 0.0722));
    var albedo = albedo_in;
    var metallic = metallic_s * smoothstep(0.015, 0.10, albedo_lum_in);
    var n_mapped = apply_normal_map(n, cam_rel, uv);

    let world_pbr = cam_rel + frame.camera_pos_world_f32;
    let up_pbr = safe_normalize3(world_pbr, vec3<f32>(0.0, 1.0, 0.0));
    // Altitude- and tilt-invariant lander body coordinates (footpad plane = 0 along body_up).
    let has_lander_frame = frame.lander_origin_cam.w > 0.5;
    let body_up = select(up_pbr, safe_normalize3(frame.lander_body_up.xyz, up_pbr), has_lander_frame);
    let p_local = select(
        cam_rel - frame.vfx_origin_cam.xyz,
        cam_rel - frame.lander_origin_cam.xyz,
        has_lander_frame,
    );
    let rel_h_m = select(
        dot(p_local, up_pbr) - frame.csm_vfx_flags.w,
        dot(p_local, body_up),
        has_lander_frame,
    );
    let r_body = length(p_local - body_up * dot(p_local, body_up));

    // Detect authored yellow-gold regions in M-1_A / M-1_B (tanks, upper brackets, footpads).
    let yellow_chroma = (albedo_in.r - albedo_in.b) * 0.65 + (albedo_in.g - albedo_in.b) * 0.35;
    let is_yellow_gold = smoothstep(0.12, 0.28, yellow_chroma) * smoothstep(0.16, 0.36, albedo_in.r) * smoothstep(0.12, 0.30, albedo_in.g);
    let footpad_rad_gate = select(1.0, smoothstep(0.45, 0.85, r_body), geo.params0.x > 0.5);
    let is_footpad_zone = (1.0 - smoothstep(0.26, 0.48, rel_h_m)) * smoothstep(-0.35, -0.05, rel_h_m) * footpad_rad_gate;
    let is_bus_panel_zone = (1.0 - smoothstep(0.98, 1.18, r_body)) * smoothstep(0.88, 1.12, rel_h_m);
    let is_dark_cell = (1.0 - smoothstep(0.03, 0.10, albedo_lum_in)) * smoothstep(0.50, 0.80, roughness);
    let is_red_accent = smoothstep(0.18, 0.34, albedo_in.r - max(albedo_in.g, albedo_in.b));
    let is_engine_bell = geo.params0.x > 0.5 && material.plume_length_m > 0.10;

    if (is_engine_bell) {
        // High-res procedural manufacturing-grain PBR for VR900 (zero blocky glTF texture):
        // fine spun/flow-formed/lathed concentric tool marks, DMLS micro-grain on regen throat (s < 0.28),
        // circumferential weld stiffening bands (s = 0.28, 0.66), and persistent peak-T heat-tint oxidation.
        let s_ax = clamp(uv.y, 0.0, 1.0);
        let theta = uv.x * 6.2831853;
        let bell_up_m = safe_normalize3(-material.plume_axis_cam, body_up);
        let dp_m = cam_rel - material.plume_origin_cam;
        let rad_m = dp_m - bell_up_m * dot(dp_m, bell_up_m);
        let r_hat_m = safe_normalize3(rad_m, vec3<f32>(1.0, 0.0, 0.0));
        let tang_circ = safe_normalize3(cross(bell_up_m, r_hat_m), vec3<f32>(0.0, 0.0, 1.0));
        n_mapped = n;
        let tang_ax = safe_normalize3(cross(tang_circ, n_mapped), bell_up_m);

        // Data-driven nozzle finish: material.plume_volumetric > 0.5 => monolithic DMLS additive finish
        // (isotropic powder-bed / bead-blasted micro-roughness, ZERO mid-bell weld ribs or lathe striations);
        // <= 0.5 => heritage spun/welded finish with concentric turning marks and weld seams.
        let is_dmls_finish = material.plume_volumetric > 0.5;
        let peak_t = sample_nozzle_ring_24(2u, s_ax);
        let is_in_m = smoothstep(0.05, -0.35, dot(n_mapped, r_hat_m));
        if (is_dmls_finish) {
            // Isotropic fine bead-blasted / powder-bed DMLS micro-grain (2 octaves, world-isotropic)
            let p_iso = vec2<f32>(theta * 145.0, s_ax * 420.0);
            let g1 = hash31_micro(vec3<f32>(floor(p_iso), 3.7)) - 0.5;
            let g2 = hash31_micro(vec3<f32>(floor(p_iso * 2.3), 9.1)) - 0.5;
            let dmls_iso = 0.65 * g1 + 0.35 * g2;
            let base_alloy = mix(vec3<f32>(0.128, 0.132, 0.142), vec3<f32>(0.114, 0.118, 0.128), s_ax);
            var noz_albedo = nozzle_heat_tint(base_alloy, peak_t);
            noz_albedo = noz_albedo * (1.0 + 0.025 * dmls_iso);
            noz_albedo = mix(noz_albedo, noz_albedo * 0.64, is_in_m);
            albedo = noz_albedo;
            metallic = clamp(0.84 - 0.12 * is_in_m, 0.55, 0.92);
            // Smooth monotonic axial roughness shift (slightly finer blast near exit) + fine isotropic grain
            roughness = clamp(0.39 - 0.05 * s_ax + 0.032 * dmls_iso + 0.09 * is_in_m, 0.24, 0.60);
            let n_pert = tang_ax * (0.014 * g1) + tang_circ * (0.014 * g2);
            n_mapped = safe_normalize3(n_mapped + n_pert, n_mapped);
        } else {
            // Heritage flow-formed / spun & welded bell finish
            let groove1 = sin(s_ax * 520.0 + 0.18 * sin(theta * 3.0));
            let groove2 = sin(s_ax * 1180.0 + 1.7);
            let lathe_h = 0.62 * groove1 + 0.38 * groove2;
            let lathe_w = smoothstep(0.24, 0.32, s_ax);
            let dmls_n = hash31_micro(vec3<f32>(theta * 38.0, s_ax * 140.0, 4.7));
            let dmls_w = 1.0 - lathe_w;
            let w1 = exp(-pow((s_ax - 0.28) / 0.015, 2.0));
            let w2 = exp(-pow((s_ax - 0.66) / 0.013, 2.0));
            let weld_w = clamp(w1 + w2, 0.0, 1.0);
            let haz_w = clamp(exp(-pow((s_ax - 0.28) / 0.042, 2.0)) + 0.7 * exp(-pow((s_ax - 0.66) / 0.036, 2.0)), 0.0, 1.0) * (1.0 - weld_w * 0.7);
            let base_alloy = mix(vec3<f32>(0.112, 0.116, 0.126), vec3<f32>(0.135, 0.138, 0.146), dmls_w);
            var noz_albedo = nozzle_heat_tint(base_alloy, peak_t);
            noz_albedo = noz_albedo * (1.0 + 0.07 * lathe_h * lathe_w - 0.09 * haz_w + 0.14 * weld_w);
            noz_albedo = mix(noz_albedo, noz_albedo * 0.62, is_in_m);
            albedo = noz_albedo;
            metallic = clamp(0.86 - 0.12 * is_in_m + 0.06 * weld_w, 0.55, 0.94);
            roughness = clamp(
                0.31 + 0.065 * lathe_h * lathe_w + 0.11 * dmls_w + 0.04 * (dmls_n - 0.5) * dmls_w - 0.08 * weld_w + 0.10 * is_in_m,
                0.18,
                0.62
            );
            let n_pert = tang_ax * (0.042 * lathe_h * lathe_w) + tang_circ * (0.022 * (dmls_n - 0.5) * dmls_w);
            n_mapped = safe_normalize3(n_mapped + n_pert, n_mapped);
        }
    } else if (is_footpad_zone > 0.02) {
        // Footpads -> anodized titanium/aluminum with solid silhouette contrast against bright lunar regolith.
        let pad_base = select(vec3<f32>(0.68, 0.70, 0.74), vec3<f32>(0.38, 0.40, 0.44), geo.params0.x > 0.5);
        let pad_met = select(0.78, 0.56, geo.params0.x > 0.5);
        let pad_rough = select(0.32, 0.38, geo.params0.x > 0.5);
        // Bevel/darken the lower pad rim underside so the sole lip doesn't bleed white into pale regolith
        // (closes the visual 5–9 px bright band above the cast-shadow core in ground-level close-ups).
        let sole_crease = (1.0 - smoothstep(-0.14, 0.04, rel_h_m)) * smoothstep(-0.42, -0.10, rel_h_m);
        let pad_shaded = pad_base * mix(1.0, 0.20, sole_crease);
        let pad_rough_sole = mix(pad_rough, 0.62, sole_crease);
        albedo = mix(albedo, pad_shaded, is_footpad_zone);
        metallic = mix(metallic, pad_met * mix(1.0, 0.55, sole_crease), is_footpad_zone);
        roughness = mix(roughness, pad_rough_sole, is_footpad_zone);
    } else if (is_yellow_gold > 0.01) {
        // Crinkled metallic Kapton gold foil on spherical tanks & upper gold brackets.
        let gold_foil_albedo = vec3<f32>(0.72, 0.46, 0.10);
        albedo = mix(albedo, gold_foil_albedo, is_yellow_gold);
        metallic = mix(metallic, 0.92, is_yellow_gold);
        roughness = mix(roughness, 0.28, is_yellow_gold);
        let cg = crinkle_foil_grad(p_local);
        let cg_t = cg - n_mapped * dot(cg, n_mapped);
        n_mapped = safe_normalize3(n_mapped + cg_t * (0.048 * is_yellow_gold), n_mapped);
    }

    // Keep neutral charcoal hexagonal bus panels dark faceted graphite/charcoal across ALL pitch
    // angles (0..90 deg) instead of flipping to blown-out white/silver when crossing the sun terminator.
    let chroma_in = max(albedo_in.r, max(albedo_in.g, albedo_in.b)) - min(albedo_in.r, min(albedo_in.g, albedo_in.b));
    let is_neutral_charcoal_panel = is_bus_panel_zone * (1.0 - is_yellow_gold) * (1.0 - is_red_accent)
        * (1.0 - smoothstep(0.012, 0.032, chroma_in))
        * (1.0 - smoothstep(0.025, 0.065, albedo_lum_in));
    if (is_neutral_charcoal_panel > 0.01) {
        let seam_shade = mix(0.45, 1.0, smoothstep(0.0025, 0.0075, albedo_lum_in));
        let charcoal_bus = vec3<f32>(0.085, 0.090, 0.098) * seam_shade;
        albedo = mix(albedo, charcoal_bus, is_neutral_charcoal_panel);
        metallic = mix(metallic, 0.14, is_neutral_charcoal_panel);
        roughness = mix(roughness, 0.58, is_neutral_charcoal_panel);
    }
    let white_hull_w = is_bus_panel_zone * (1.0 - is_yellow_gold) * (1.0 - is_red_accent) * (1.0 - is_neutral_charcoal_panel)
        * (1.0 - smoothstep(0.06, 0.14, chroma_in)) * smoothstep(0.06, 0.22, albedo_lum_in);
    if (white_hull_w > 0.01) {
        let restrained = clamp(albedo * 0.92, vec3<f32>(0.0), vec3<f32>(0.62));
        albedo = mix(albedo, restrained, white_hull_w * 0.70);
        metallic = mix(metallic, 0.04, white_hull_w);
        roughness = mix(roughness, 0.56, white_hull_w);
    }

    // Brushed-alloy landing leg struts outside the bus (crisp dark-vs-lit separation over regolith).
    let strut_w = select(1.0, 0.0, is_engine_bell) * (1.0 - is_bus_panel_zone) * (1.0 - is_yellow_gold) * (1.0 - is_footpad_zone) * smoothstep(0.28, 0.60, albedo_lum_in);
    if (strut_w > 0.01) {
        let strut_base = select(vec3<f32>(0.76, 0.78, 0.81), vec3<f32>(0.52, 0.55, 0.60), geo.params0.x > 0.5);
        let strut_met = select(0.80, 0.64, geo.params0.x > 0.5);
        let strut_rough = select(0.28, 0.34, geo.params0.x > 0.5);
        albedo = mix(albedo, strut_base, strut_w * 0.68);
        metallic = mix(metallic, strut_met, strut_w);
        roughness = mix(roughness, strut_rough, strut_w);
    }

    let albedo_lum = dot(albedo, vec3<f32>(0.2126, 0.7152, 0.0722));
    let l = sun;
    let v = view_dir;
    let h = normalize(v + l);
    let ndotl = max(dot(n_mapped, l), 0.0);
    let ndotv = max(dot(n_mapped, v), 0.001);
    let eclipse_vis = lunar_eclipse_visibility(world_pbr, l);
    // Use smooth bilinear 5x5 PCF with tight normal offset on engine bell, footpads, struts, and
    // lower octagonal skirt (h_body < 1.65 m) to eliminate C0 shadow checkerboard diamonds & pad gaps.
    let use_smooth_pcf = is_engine_bell || is_footpad_zone > 0.02 || is_yellow_gold < 0.01;
    let shadow_raw = select(
        sample_shadow_lander(cam_rel, n, ndotl),
        sample_shadow_lander_bell(cam_rel, n, ndotl),
        use_smooth_pcf
    );
    let shadow = shadow_raw * eclipse_vis;

    // Calibrated spacecraft irradiance: crisp sunlit white panels (~210-240 sRGB, < 2% clip).
    let hdr_sun_scale = select(1.0, 1.32, geo.params0.x > 0.5);
    let sun_diff = mix(SUN_IRRADIANCE * 0.10, SUN_IRRADIANCE * 0.44, smoothstep(0.06, 0.28, albedo_lum)) * hdr_sun_scale;
    let sun_spec = SUN_IRRADIANCE * 0.44 * hdr_sun_scale;
    let f0 = mix(vec3<f32>(0.04), albedo, metallic);
    let d = distribution_ggx(n_mapped, h, roughness);
    let g = geometry_smith(n_mapped, v, l, roughness);
    let f = fresnel_schlick(max(dot(h, v), 0.0), f0);
    let spec_raw = (d * g * f) / max(4.0 * ndotv * ndotl + 1e-4, 1e-4);
    // Soft highlight shoulder prevents metallic gold Kapton & bus facets from clipping to white at grazing tilt.
    // Stronger highlight shoulder + roughness floor under grazing sun kills beige/silver bus flash.
    let graze_sun = 1.0 - smoothstep(0.02, 0.22, ndotl);
    let rough_g = max(roughness, 0.22 + 0.35 * graze_sun * is_bus_panel_zone);
    let d_g = distribution_ggx(n_mapped, h, rough_g);
    let g_g = geometry_smith(n_mapped, v, l, rough_g);
    let spec_g = (d_g * g_g * f) / max(4.0 * ndotv * ndotl + 1e-4, 1e-4);
    let spec_use = mix(spec_raw, spec_g, graze_sun * is_bus_panel_zone);
    let specular = spec_use / (vec3<f32>(1.0) + spec_use * mix(0.18, 0.55, graze_sun));
    let kd = (vec3<f32>(1.0) - f) * (1.0 - metallic);
    let diffuse = kd * albedo / PI;
    let direct = (diffuse * sun_diff + specular * sun_spec) * ndotl * shadow;

    // Physically grounded lunar ground-bounce IBL & diffuse lunar-shine for Nova-C.
    let refl = reflect(-v, n_mapped);
    let raw_sun_up = dot(l, up_pbr);
    let sun_up_pbr = max(raw_sun_up, 0.0);
    let ground_mask = smoothstep(0.25, -0.35, dot(refl, up_pbr));
    let f_env = fresnel_schlick(ndotv, f0);
    var env_spec = vec3<f32>(0.0);
    var ambient_diff = vec3<f32>(0.0);
    if (geo.params0.x > 0.5) {
        // Dynamic dayside lunar-shine bounce: proportional to sunlit terrain below, lunar solid angle,
        // solar elevation, and downward-facing normal. Drops cleanly to near-black silhouette (p50 ~0-10)
        // on backlit limbs, planetary nightside, and lunar umbra eclipse.
        let r_craft = max(length(world_pbr), MOON_RADIUS_M);
        let sin_alpha = clamp(MOON_RADIUS_M / r_craft, 0.05, 1.0);
        let solid_angle_frac = 1.0 - sqrt(max(1.0 - sin_alpha * sin_alpha, 0.0));
        let nadir_day = smoothstep(-0.01, 0.24, raw_sun_up) * eclipse_vis;
        // Strongly suppress bounce when looking against the sun at a backlit limb silhouette.
        let backlit_sup = 1.0 - 0.72 * smoothstep(0.35, 0.85, dot(-v, l)) * (1.0 - smoothstep(0.05, 0.35, raw_sun_up));
        let down_hemi = smoothstep(0.35, -0.55, dot(n_mapped, up_pbr));
        let lunar_shine = nadir_day * solid_angle_frac * backlit_sup * geo.params1.w;
        let warm_bounce_tint = vec3<f32>(1.04, 1.00, 0.94);
        let lunar_diff_irrad = warm_bounce_tint * (0.20 * lunar_shine * (0.18 + 0.82 * down_hemi));
        ambient_diff = albedo * (1.0 - metallic) * (lunar_diff_irrad + vec3<f32>(0.0005 * eclipse_vis));
        let ground_env = warm_bounce_tint * (0.28 * lunar_shine * (0.20 + 0.80 * ground_mask)) + vec3<f32>(0.0008 * eclipse_vis);
        env_spec = f_env * ground_env * (1.0 - roughness * 0.50) * mix(0.18, 1.0, metallic);
    } else {
        var ground_env = vec3<f32>(0.008) + vec3<f32>(0.18) * ground_mask * (0.35 + 0.65 * sun_up_pbr);
        var amb_eclipse = 1.0;
        if (eclipse_vis < 0.999 || raw_sun_up < 0.02) {
            let ground_day = smoothstep(-0.02, 0.08, raw_sun_up) * eclipse_vis;
            ground_env *= mix(0.04, 1.0, ground_day);
            amb_eclipse = mix(0.18, 1.0, eclipse_vis);
        }
        env_spec = f_env * ground_env * (1.0 - roughness * 0.50) * mix(0.20, 1.0, metallic);
        ambient_diff = albedo * (frame.ambient + 0.002) * (1.0 - metallic) * amb_eclipse;
    }

    // Controlled sunlit metallic fill (crinkled gold foil & bright silver struts/footpads).
    let lit_fill = f0 * (0.18 * sun_spec) * ndotl * shadow * metallic * select(1.0, 0.35, is_engine_bell);

    // Step 9b: Subtle warm upward bounce from PRI ground impingement glow onto lower skirt & inner legs.
    var pri_bounce = vec3<f32>(0.0);
    if (frame.pri_glow_params.x > 0.001) {
        // Strictly lower skirt & inner legs (<1.25 m) and downward-facing normals so
        // the upper charcoal bus never flashes warm beige at pri_2m (HAT ~2.5 m).
        let down_facing = smoothstep(-0.05, 0.45, -dot(n_mapped, up_pbr));
        let h_fade = 1.0 - smoothstep(0.25, 1.25, max(rel_h_m, 0.0));
        pri_bounce = albedo * vec3<f32>(1.0, 0.82, 0.58) * (frame.pri_glow_params.x * 0.22 * down_facing * h_fade);
    }

    var lit = ambient_diff + env_spec + lit_fill + direct + pri_bounce;

    // Soft toe on dark dielectrics so solar cells stay near-black with crisp red borders & chevrons.
    let dark_d = (1.0 - metallic) * (1.0 - smoothstep(0.02, 0.22, albedo_lum));
    let cell_like = smoothstep(0.55, 0.85, roughness);
    let edge = fwidth(albedo_lum);
    let flat_paint = 1.0 - smoothstep(0.004, 0.020, edge);
    let lift = flat_paint * (1.0 - cell_like);
    let toe_mul = mix(0.20, 0.72, lift);
    lit *= mix(1.0, toe_mul, dark_d);
    if (geo.params0.x > 0.5) {
        // Compress non-emissive metallic/MLI highlights cleanly so white panels, struts, & footpads
        // stay crisp without white bloom clouds while true HDR emitters (bell bore) bloom cleanly.
        let lit_max = max(lit.r, max(lit.g, lit.b));
        if (lit_max > 0.22) {
            let compressed = 0.22 + 0.14 * (lit_max - 0.22) / (0.32 + (lit_max - 0.22));
            lit = lit * (compressed / lit_max);
        }
    }

    var bloom_weight = 0.08;
    // Phase 13 Stage 3d: Physically based 1D 24-ring Planckian blackbody HDR emission.
    // Strictly inactive on all non-bell meshes (where is_engine_bell == false).
    if (is_engine_bell) {
        let s_ax = clamp(uv.y, 0.0, 1.0);
        let t_out = sample_nozzle_ring_24(0u, s_ax);
        let t_in = sample_nozzle_ring_24(1u, s_ax);
        if (t_out > 650.0 || t_in > 650.0) {
            let bell_up = safe_normalize3(-material.plume_axis_cam, body_up);
            let dp = cam_rel - material.plume_origin_cam;
            let rad_v = dp - bell_up * dot(dp, bell_up);
            let r_bell = length(rad_v);
            let r_hat = select(vec3<f32>(0.0), rad_v / r_bell, r_bell > 1e-4);
            let inward_n = smoothstep(0.08, -0.32, dot(n, r_hat));
            let t_eff = mix(t_out, max(t_in, t_out), inward_n);
            let eps = clamp(0.76 + 0.00010 * (t_eff - 300.0), 0.40, 0.94);
            // Subtle circumferential/axial thermal micro-variation (spun grooves + cooling channels)
            let micro_mod = 0.96 + 0.04 * sin(uv.x * 150.796) * (0.6 + 0.4 * sin(s_ax * 42.0));
            let emit_tot = planck_blackbody_hdr(t_eff, eps) * micro_mod * mix(0.88, 1.18, inward_n);
            lit += emit_tot;
            let emit_l = dot(emit_tot, vec3<f32>(0.2126, 0.7152, 0.0722));
            bloom_weight = clamp(0.08 + emit_l * 2.4, 0.08, 1.0);
        }
    }
    return vec4<f32>(lit, bloom_weight);
}

// Raymarched volumetric plume inside the bounding cone (Medium/High).
// Short dense core near the nozzle only. No Mach diamonds.
fn raymarch_plume(frag_cam: vec3<f32>) -> f32 {
    let ro = vec3<f32>(0.0, 0.0, 0.0);
    let rd = normalize(frag_cam);
    let o = material.plume_origin_cam;
    let ax = normalize(material.plume_axis_cam);
    let len = material.plume_length_m;
    let r0 = material.plume_exit_radius_m;
    let k = material.plume_tan_theta;
    let steps = 24;
    let t_max = length(frag_cam) + len + r0 + 1.0;
    let dt = t_max / f32(steps);
    var sum = 0.0;
    for (var i = 0; i < steps; i++) {
        let t = (f32(i) + 0.5) * dt;
        let p = ro + rd * t;
        let rel = p - o;
        let x = dot(rel, ax);
        if (x >= 0.0 && x <= len) {
            let radial = length(rel - ax * x);
            let rb = r0 + x * k;
            if (radial < rb) {
                let u = x / len;
                let rr = radial / max(rb, 1e-4);
                // Visibility lives in a short near-nozzle core, not the full cone.
                let axial = exp(-u * 8.0) * pow(1.0 - u, 2.0);
                let radial_fall = exp(-5.0 * rr * rr);
                let core = exp(-x / max(r0 * 1.5, 0.05)) * exp(-8.0 * rr * rr);
                sum += (0.004 * axial * radial_fall + 0.010 * core) * dt;
            }
        }
    }
    return sum;
}


// --- Phase 2: analytical Catmull-Rom bicubic slopes from SLDEM height atlas ---
fn catmull_rom_1d(p0: f32, p1: f32, p2: f32, p3: f32, t: f32) -> f32 {
    let t2 = t * t;
    let t3 = t2 * t;
    return 0.5 * ((2.0 * p1)
        + (-p0 + p2) * t
        + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2
        + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3);
}

fn height_texel(coord: vec2<i32>, dims: vec2<i32>) -> f32 {
    let c = vec2<i32>(
        clamp(coord.x, 0, dims.x - 1),
        clamp(coord.y, 0, dims.y - 1),
    );
    return textureLoad(normal_tex, c, 0).r;
}

fn sample_height_bicubic(uv: vec2<f32>) -> f32 {
    let dims_u = textureDimensions(normal_tex);
    let dims = vec2<i32>(i32(dims_u.x), i32(dims_u.y));
    let xy = uv * vec2<f32>(f32(dims.x), f32(dims.y)) - vec2<f32>(0.5, 0.5);
    let base = vec2<i32>(i32(floor(xy.x)), i32(floor(xy.y)));
    let f = xy - vec2<f32>(f32(base.x), f32(base.y));
    var rows: array<f32, 4>;
    for (var j = 0; j < 4; j++) {
        let rr = base.y + j - 1;
        let p0 = height_texel(vec2<i32>(base.x - 1, rr), dims);
        let p1 = height_texel(vec2<i32>(base.x + 0, rr), dims);
        let p2 = height_texel(vec2<i32>(base.x + 1, rr), dims);
        let p3 = height_texel(vec2<i32>(base.x + 2, rr), dims);
        rows[j] = catmull_rom_1d(p0, p1, p2, p3, f.x);
    }
    return catmull_rom_1d(rows[0], rows[1], rows[2], rows[3], f.y);
}

// f32 analytical slopes from the bicubic height field; atlas texel pitch in degrees.
// --- t201 camera-centered toroidal clipmap rings ---
// normal_tex: height pages, RING x RING aproned 264 tiles per level, levels L0..L8 stacked vertically.
// albedo_tex: albedo pages, RING x RING tiles of 258 (256 + 1 px apron) per level, L0..L7 stacked.
// frame._pad_local_n = packed faces (0..2/3..5/6..8), count (9..11), ring (12..15).
// Default RING=8; dual-face atlases encode ring in _pad_local_n bits 12..15.
const TOR_RING_DEFAULT: i32 = 8;

fn tor_ring() -> i32 {
    let packed = u32(frame._pad_local_n);
    let r = i32((packed >> 12u) & 15u);
    if (r >= 1 && r <= 8) {
        return r;
    }
    return TOR_RING_DEFAULT;
}

fn tor_face_of(p: vec3<f32>) -> i32 {
    let ax = abs(p.x);
    let ay = abs(p.y);
    let az = abs(p.z);
    if (ax >= ay && ax >= az) {
        return select(1, 0, p.x > 0.0);
    }
    if (ay >= ax && ay >= az) {
        return select(3, 2, p.y > 0.0);
    }
    return select(5, 4, p.z > 0.0);
}

fn tor_face_uv(face: i32, p: vec3<f32>) -> vec2<f32> {
    let ax = max(abs(p.x), 1e-6);
    let ay = max(abs(p.y), 1e-6);
    let az = max(abs(p.z), 1e-6);
    var uc = 0.0;
    var vc = 0.0;
    switch face {
        case 0: { uc = -p.z / ax; vc = p.y / ax; }
        case 1: { uc = p.z / ax; vc = p.y / ax; }
        case 2: { uc = p.x / ay; vc = -p.z / ay; }
        case 3: { uc = p.x / ay; vc = p.z / ay; }
        case 4: { uc = p.x / az; vc = p.y / az; }
        default: { uc = -p.x / az; vc = p.y / az; }
    }
    return vec2<f32>((uc + 1.0) * 0.5, (1.0 - vc) * 0.5);
}

fn tor_origin(cam_tile: i32, n: i32) -> i32 {
    let ring = tor_ring();
    if (n <= ring) {
        return 0;
    }
    return clamp(cam_tile - ring / 2, 0, n - ring);
}

struct TorLoc {
    ok: bool,
    // texel coordinate inside the stored tile, relative to the tile interior origin
    local: vec2<f32>,
    slot: vec2<i32>,
}

// Resident face slot (0..) for a cube face, or -1 if that face was not streamed.
fn tor_face_slot(face: i32) -> i32 {
    let packed = u32(frame._pad_local_n);
    let count = i32((packed >> 9u) & 7u);
    for (var i = 0; i < count; i++) {
        let f = i32((packed >> u32(i * 3)) & 7u);
        if (f == face) {
            return i;
        }
    }
    return -1;
}

// Locate a face-uv sample at a level. ok=false when the tile is outside the camera window
// or the point lies on a cube face that was not streamed.
fn tor_locate(level: i32, face: i32, uv: vec2<f32>) -> TorLoc {
    var out: TorLoc;
    out.ok = false;
    out.local = vec2<f32>(0.0);
    out.slot = vec2<i32>(0);
    let face_slot = tor_face_slot(face);
    if (face_slot < 0) {
        return out;
    }
    let n = i32(1u << u32(level));
    let px = clamp(uv, vec2<f32>(0.0), vec2<f32>(0.999999)) * f32(n * 256);
    let tile = vec2<i32>(i32(floor(px.x / 256.0)), i32(floor(px.y / 256.0)));
    let cam = select(frame.camera_pos_world_f32, frame.tor_focus_world_f32.xyz, frame.tor_focus_world_f32.w > 0.5);
    // Window origin is recentred per resident face from the focus point's UV on that face.
    let cuv = tor_face_uv(face, cam);
    let ct = vec2<i32>(
        clamp(i32(cuv.x * f32(n)), 0, n - 1),
        clamp(i32(cuv.y * f32(n)), 0, n - 1),
    );
    let org = vec2<i32>(tor_origin(ct.x, n), tor_origin(ct.y, n));
    let ring = tor_ring();
    let span = min(ring, n);
    if (tile.x < org.x || tile.y < org.y || tile.x >= org.x + span || tile.y >= org.y + span) {
        return out;
    }
    let slot = vec2<i32>(tile.x % ring, tile.y % ring);
    if ((ring == 5 || ring == 8) && level >= 0 && level < 9 && face_slot >= 0 && face_slot < 2) {
        let bit_idx = u32(slot.y * ring + slot.x);
        let entry = select(frame.tor_residency_hi[u32(level)], frame.tor_residency[u32(level)], bit_idx < 32u);
        let mask = select(entry.y, entry.x, face_slot == 0);
        let bit = 1u << (bit_idx & 31u);
        if ((mask & bit) == 0u) {
            return out;
        }
    }
    out.ok = true;
    out.local = px - vec2<f32>(tile) * 256.0;
    out.slot = slot;
    return out;
}

fn tor_locate_albedo(level: i32, face: i32, uv: vec2<f32>) -> TorLoc {
    var out: TorLoc;
    out.ok = false;
    out.local = vec2<f32>(0.0);
    out.slot = vec2<i32>(0);
    let face_slot = tor_face_slot(face);
    if (face_slot < 0) {
        return out;
    }
    let n = i32(1u << u32(level));
    let px = clamp(uv, vec2<f32>(0.0), vec2<f32>(0.999999)) * f32(n * 256);
    let tile = vec2<i32>(i32(floor(px.x / 256.0)), i32(floor(px.y / 256.0)));
    let cam = select(frame.camera_pos_world_f32, frame.tor_focus_world_f32.xyz, frame.tor_focus_world_f32.w > 0.5);
    let cuv = tor_face_uv(face, cam);
    let ct = vec2<i32>(
        clamp(i32(cuv.x * f32(n)), 0, n - 1),
        clamp(i32(cuv.y * f32(n)), 0, n - 1),
    );
    let org = vec2<i32>(tor_origin(ct.x, n), tor_origin(ct.y, n));
    let ring = tor_ring();
    let span = min(ring, n);
    if (tile.x < org.x || tile.y < org.y || tile.x >= org.x + span || tile.y >= org.y + span) {
        return out;
    }
    let slot = vec2<i32>(tile.x % ring, tile.y % ring);
    if ((ring == 5 || ring == 8) && level >= 0 && level < 9 && face_slot >= 0 && face_slot < 2) {
        let bit_idx = u32(slot.y * ring + slot.x);
        let entry = select(frame.tor_residency_hi[u32(level)], frame.tor_residency[u32(level)], bit_idx < 32u);
        let mask = select(entry.w, entry.z, face_slot == 0);
        let bit = 1u << (bit_idx & 31u);
        if ((mask & bit) == 0u) {
            return out;
        }
    }
    out.ok = true;
    out.local = px - vec2<f32>(tile) * 256.0;
    out.slot = slot;
    return out;
}

fn tor_height_texel(level: i32, face: i32, slot: vec2<i32>, local_apron: vec2<i32>) -> f32 {
    let face_slot = max(tor_face_slot(face), 0);
    let ring = tor_ring();
    let level_w = 3 * ring * 264;
    let c = vec2<i32>(
        face_slot * level_w + (level % 3) * ring * 264 + slot.x * 264 + clamp(local_apron.x, 0, 263),
        (level / 3) * ring * 264 + slot.y * 264 + clamp(local_apron.y, 0, 263),
    );
    let rg = textureLoad(normal_tex, c, 0).rg;
    let u = round(rg.r * 255.0) + round(rg.g * 255.0) * 256.0;
    return u * (20000.0 / 65535.0) - 10000.0;
}

fn tor_height_bicubic(level: i32, face: i32, loc: TorLoc) -> f32 {
    // stored coordinate: interior starts at apron 4
    let xy = loc.local + vec2<f32>(4.0) - vec2<f32>(0.5);
    let base = vec2<i32>(i32(floor(xy.x)), i32(floor(xy.y)));
    let f = xy - vec2<f32>(base);
    var rows: array<f32, 4>;
    for (var j = 0; j < 4; j++) {
        let rr = base.y + j - 1;
        let p0 = tor_height_texel(level, face, loc.slot, vec2<i32>(base.x - 1, rr));
        let p1 = tor_height_texel(level, face, loc.slot, vec2<i32>(base.x + 0, rr));
        let p2 = tor_height_texel(level, face, loc.slot, vec2<i32>(base.x + 1, rr));
        let p3 = tor_height_texel(level, face, loc.slot, vec2<i32>(base.x + 2, rr));
        rows[j] = catmull_rom_1d(p0, p1, p2, p3, f.x);
    }
    return catmull_rom_1d(rows[0], rows[1], rows[2], rows[3], f.y);
}

fn tor_albedo_texel(level: i32, face: i32, slot: vec2<i32>, stored: vec2<i32>) -> vec3<f32> {
    let face_slot = max(tor_face_slot(face), 0);
    let ring = tor_ring();
    let level_w = 3 * ring * 258;
    let c = vec2<i32>(
        face_slot * level_w + (level % 3) * ring * 258 + slot.x * 258 + clamp(stored.x, 0, 257),
        (level / 3) * ring * 258 + slot.y * 258 + clamp(stored.y, 0, 257),
    );
    return textureLoad(albedo_tex, c, 0).rgb;
}

fn tor_albedo_bilinear(level: i32, face: i32, loc: TorLoc) -> vec3<f32> {
    // stored coordinate: interior starts at apron 1; texel centers at +0.5
    let xy = loc.local + vec2<f32>(1.0) - vec2<f32>(0.5);
    let base = vec2<i32>(i32(floor(xy.x)), i32(floor(xy.y)));
    let f = xy - vec2<f32>(base);
    let c00 = tor_albedo_texel(level, face, loc.slot, base);
    let c10 = tor_albedo_texel(level, face, loc.slot, base + vec2<i32>(1, 0));
    let c01 = tor_albedo_texel(level, face, loc.slot, base + vec2<i32>(0, 1));
    let c11 = tor_albedo_texel(level, face, loc.slot, base + vec2<i32>(1, 1));
    return mix(mix(c00, c10, f.x), mix(c01, c11, f.x), f.y);
}

fn clamp_finite_vec2(v: vec2<f32>, max_len: f32) -> vec2<f32> {
    if (!is_finite_f32(v.x) || !is_finite_f32(v.y)) {
        return vec2<f32>(0.0, 0.0);
    }
    let l2 = dot(v, v);
    if (!is_finite_f32(l2) || l2 <= max_len * max_len) {
        return v;
    }
    return v * (max_len * inverseSqrt(l2));
}

// Step 7A: Smooth [0..1] geomorph blend across the outer 14% margin of each clipmap ring.
// Strictly 0.0 inside the un-morphed inner 72% (preserves < 1 cm CPU terrain_eval parity).
fn tor_ring_margin_blend(level: i32, face: i32, uv: vec2<f32>) -> f32 {
    if (level <= 0) {
        return 0.0;
    }
    let n = i32(1u << u32(level));
    let ring = tor_ring();
    if (n <= ring) {
        return 0.0;
    }
    let span = min(ring, n);
    let cam = select(frame.camera_pos_world_f32, frame.tor_focus_world_f32.xyz, frame.tor_focus_world_f32.w > 0.5);
    let cuv = tor_face_uv(face, cam);
    let ct = vec2<i32>(
        clamp(i32(cuv.x * f32(n)), 0, n - 1),
        clamp(i32(cuv.y * f32(n)), 0, n - 1),
    );
    let org = vec2<i32>(tor_origin(ct.x, n), tor_origin(ct.y, n));
    let tf = clamp(uv, vec2<f32>(0.0), vec2<f32>(0.999999)) * f32(n);
    let d_lo_x = select(999.0, tf.x - f32(org.x), org.x > 0);
    let d_hi_x = select(999.0, f32(org.x + span) - tf.x, org.x + span < n);
    let d_lo_y = select(999.0, tf.y - f32(org.y), org.y > 0);
    let d_hi_y = select(999.0, f32(org.y + span) - tf.y, org.y + span < n);
    let edge_tiles = min(min(d_lo_x, d_hi_x), min(d_lo_y, d_hi_y));
    let margin_tiles = max(f32(span) * 0.22, 0.55);
    return 1.0 - smoothstep(0.0, margin_tiles, edge_tiles);
}

// Smooth [0..1] fade across the outer 18% margin of any tile whose neighbor at `level`
// is not yet resident (async streaming frontier) so tile-residency boundaries never form a seam.
fn tor_residency_border_blend(level: i32, face: i32, uv: vec2<f32>, is_albedo: bool) -> f32 {
    if (level <= 0) {
        return 0.0;
    }
    let n = f32(1u << u32(level));
    let tf = clamp(uv, vec2<f32>(0.0), vec2<f32>(0.999999)) * n;
    let f = fract(tf);
    let margin = 0.18;
    let step_tile = 1.0 / n;
    var b = 0.0;
    if (f.x < margin && uv.x > step_tile) {
        let nb_uv = vec2<f32>(uv.x - step_tile, uv.y);
        let ok = select(tor_locate(level, face, nb_uv).ok, tor_locate_albedo(level, face, nb_uv).ok, is_albedo);
        if (!ok) {
            b = max(b, 1.0 - smoothstep(0.0, margin, f.x));
        }
    } else if (f.x > 1.0 - margin && uv.x < 1.0 - step_tile) {
        let nb_uv = vec2<f32>(uv.x + step_tile, uv.y);
        let ok = select(tor_locate(level, face, nb_uv).ok, tor_locate_albedo(level, face, nb_uv).ok, is_albedo);
        if (!ok) {
            b = max(b, 1.0 - smoothstep(0.0, margin, 1.0 - f.x));
        }
    }
    if (f.y < margin && uv.y > step_tile) {
        let nb_uv = vec2<f32>(uv.x, uv.y - step_tile);
        let ok = select(tor_locate(level, face, nb_uv).ok, tor_locate_albedo(level, face, nb_uv).ok, is_albedo);
        if (!ok) {
            b = max(b, 1.0 - smoothstep(0.0, margin, f.y));
        }
    } else if (f.y > 1.0 - margin && uv.y < 1.0 - step_tile) {
        let nb_uv = vec2<f32>(uv.x, uv.y + step_tile);
        let ok = select(tor_locate(level, face, nb_uv).ok, tor_locate_albedo(level, face, nb_uv).ok, is_albedo);
        if (!ok) {
            b = max(b, 1.0 - smoothstep(0.0, margin, 1.0 - f.y));
        }
    }
    return b;
}

// Finest resident height level at world point p, or -1.
fn tor_height_level(p: vec3<f32>) -> i32 {
    let face = tor_face_of(p);
    let uv = tor_face_uv(face, p);
    for (var l = 8; l >= 0; l--) {
        if (tor_locate(l, face, uv).ok) {
            return l;
        }
    }
    return -1;
}

fn tor_sample_height_offset(level: i32, face: i32, uv: vec2<f32>, d: vec2<f32>, cross_face: bool) -> f32 {
    let raw = uv + d;
    if (cross_face && (raw.x < 0.0 || raw.x >= 1.0 || raw.y < 0.0 || raw.y >= 1.0)) {
        let dir2 = tor_uv_to_dir(face, raw);
        let f2 = tor_face_of(dir2);
        let uv2 = tor_face_uv(f2, dir2);
        let loc2 = tor_locate(level, f2, uv2);
        if (loc2.ok) {
            return tor_height_bicubic(level, f2, loc2);
        }
    }
    return tor_height_bicubic(level, face, tor_locate_offset(level, face, uv, d));
}

fn tor_normal_at_level(level: i32, face: i32, uv: vec2<f32>, up: vec3<f32>, cross_face: bool) -> vec3<f32> {
    let n_face = f32(256u << u32(level));
    let step = 1.0 / n_face;
    let h_e = tor_sample_height_offset(level, face, uv, vec2<f32>(step, 0.0), cross_face);
    let h_w = tor_sample_height_offset(level, face, uv, vec2<f32>(-step, 0.0), cross_face);
    let h_n = tor_sample_height_offset(level, face, uv, vec2<f32>(0.0, -step), cross_face);
    let h_s = tor_sample_height_offset(level, face, uv, vec2<f32>(0.0, step), cross_face);
    let texel_m = (3.14159265 * 0.5 * MOON_RADIUS_M) / n_face;
    let slope_e = clamp((h_e - h_w) / max(2.0 * texel_m, 1.0), -1.5, 1.5);
    let slope_n = clamp((h_n - h_s) / max(2.0 * texel_m, 1.0), -1.5, 1.5);
    let du = tor_du_world(face, uv, step);
    let dv = tor_dv_world(face, uv, step);
    var n = up - du * slope_e - dv * slope_n;
    let n2 = dot(n, n);
    if (!is_finite_f32(n2) || n2 < 1e-12) {
        return up;
    }
    n = n * inverseSqrt(n2);
    if (!is_finite_vec3(n)) {
        return up;
    }
    return n;
}

fn tor_normal(p: vec3<f32>, dist_m: f32) -> vec3<f32> {
    let up = normalize(p);
    let face = tor_face_of(p);
    let uv = tor_face_uv(face, p);
    let cam_alt_m = max(length(frame.camera_pos_world_f32) - MOON_RADIUS_M, 0.0);

    // High-altitude orbital (> 180 km, leaving 100 km LLO strictly bit-identical):
    // Select toroidal level by angular screen-space pixel footprint (SSE) instead of
    // hard camera-distance ring residency, and crossfade parent<->child smoothly to
    // eliminate concentric detail rings and sub-pixel normal aliasing at 1,000-5,000 km.
    if (cam_alt_m > 180000.0) {
        let px_m = max(dist_m * 0.00105, 1.0);
        let ideal_lvl = clamp(log2(10662.0 / max(px_m * 0.72, 1.0)), 0.0, 6.0);
        let l_cap = i32(ceil(ideal_lvl));
        var level = -1;
        for (var l = l_cap; l >= 0; l--) {
            if (tor_locate(l, face, uv).ok) {
                level = l;
                break;
            }
        }
        if (level < 0) {
            return up;
        }
        var n_out = tor_normal_at_level(level, face, uv, up, true);
        if (level > 0 && tor_locate(level - 1, face, uv).ok) {
            let sse_morph = select(0.0, clamp(f32(level) - ideal_lvl, 0.0, 1.0), level == l_cap);
            let ring_morph = max(
                tor_ring_margin_blend(level, face, uv),
                tor_residency_border_blend(level, face, uv, false),
            );
            let morph = max(sse_morph, ring_morph);
            if (morph > 0.001) {
                let n_coarse = tor_normal_at_level(level - 1, face, uv, up, true);
                n_out = safe_normalize3(mix(n_out, n_coarse, morph), n_out);
            }
        }
        // Normal-variance attenuation at orbital footprint (>350 m/px) suppresses micro-dimple shimmer.
        let n_atten = clamp(1.0 / (1.0 + pow(max(px_m - 350.0, 0.0) / 1500.0, 1.25)), 0.25, 1.0);
        return safe_normalize3(mix(up, n_out, n_atten), up);
    }

    let level = tor_height_level(p);
    if (level < 0) {
        return up;
    }
    let cross_face = cam_alt_m < 60000.0;
    let n_fine = tor_normal_at_level(level, face, uv, up, cross_face);
    // Geomorph normals across toroidal ring + residency borders below 60 km (100 km LLO stays bit-unchanged).
    if (cross_face && level > 0) {
        let morph = max(
            tor_ring_margin_blend(level, face, uv),
            tor_residency_border_blend(level, face, uv, false),
        );
        if (morph > 0.001 && tor_locate(level - 1, face, uv).ok) {
            let n_coarse = tor_normal_at_level(level - 1, face, uv, up, true);
            return safe_normalize3(mix(n_fine, n_coarse, morph), n_fine);
        }
    }
    return n_fine;
}

fn tor_locate_offset(level: i32, face: i32, uv: vec2<f32>, d: vec2<f32>) -> TorLoc {
    let uv2 = clamp(uv + d, vec2<f32>(0.0), vec2<f32>(0.999999));
    var loc = tor_locate(level, face, uv2);
    if (!loc.ok) {
        loc = tor_locate(level, face, uv);
    }
    return loc;
}

// World direction of increasing face u, projected to tangent. Approximate by sampling neighbour direction.
fn tor_uv_to_dir(face: i32, uv: vec2<f32>) -> vec3<f32> {
    let uc = uv.x * 2.0 - 1.0;
    let vc = 1.0 - uv.y * 2.0;
    var d = vec3<f32>(0.0);
    switch face {
        case 0: { d = vec3<f32>(1.0, vc, -uc); }
        case 1: { d = vec3<f32>(-1.0, vc, uc); }
        case 2: { d = vec3<f32>(uc, 1.0, -vc); }
        case 3: { d = vec3<f32>(uc, -1.0, vc); }
        case 4: { d = vec3<f32>(uc, vc, 1.0); }
        default: { d = vec3<f32>(-uc, vc, -1.0); }
    }
    return normalize(d);
}

fn tor_du_world(face: i32, uv: vec2<f32>, step: f32) -> vec3<f32> {
    let a = tor_uv_to_dir(face, uv + vec2<f32>(step, 0.0));
    let b = tor_uv_to_dir(face, uv - vec2<f32>(step, 0.0));
    let d = a - b;
    let up = tor_uv_to_dir(face, uv);
    let t = d - up * dot(d, up);
    let l = length(t);
    if (l < 1e-12) {
        return vec3<f32>(0.0);
    }
    // sign: increasing u. Slope is dh per metre along this direction; scale later cancels because
    // slope was computed per 2 texels and direction length corresponds to 2 texels.
    return t / l;
}

fn tor_dv_world(face: i32, uv: vec2<f32>, step: f32) -> vec3<f32> {
    // v increases downward, which is decreasing vc. North is opposite v.
    let a = tor_uv_to_dir(face, uv - vec2<f32>(0.0, step));
    let b = tor_uv_to_dir(face, uv + vec2<f32>(0.0, step));
    let d = a - b;
    let up = tor_uv_to_dir(face, uv);
    let t = d - up * dot(d, up);
    let l = length(t);
    if (l < 1e-12) {
        return vec3<f32>(0.0);
    }
    return t / l;
}

// Pre-Step-3: kill BC1 RGB565 green/magenta chroma drift at low altitude.
fn desaturate_bc1_albedo(albedo: vec3<f32>) -> vec3<f32> {
    let lum = dot(albedo, vec3<f32>(0.2126, 0.7152, 0.0722));
    return mix(vec3<f32>(lum), albedo, 0.12);
}

fn tor_albedo_aniso(
    level: i32,
    face: i32,
    loc: TorLoc,
    uv: vec2<f32>,
    ddx_cam_rel: vec3<f32>,
    ddy_cam_rel: vec3<f32>,
) -> vec3<f32> {
    let face_slot = max(tor_face_slot(face), 0);
    let ring = tor_ring();
    let level_w = 3 * ring * 258;
    let dims = vec2<f32>(textureDimensions(albedo_tex));
    let tile_org = vec2<f32>(
        f32(face_slot * level_w + (level % 3) * ring * 258 + loc.slot.x * 258),
        f32((level / 3) * ring * 258 + loc.slot.y * 258),
    );
    // Interior starts at apron 1; clamp safely inside [1.0, 257.0] so anisotropic taps stay inside the 1-px apron.
    let stored_px = tile_org + clamp(loc.local, vec2<f32>(0.0), vec2<f32>(256.0)) + vec2<f32>(1.0);
    let atlas_uv = stored_px / dims;

    let n_face = f32(256u << u32(level));
    let step = 1.0 / n_face;
    let du = tor_du_world(face, uv, step);
    let dv = tor_dv_world(face, uv, step);
    let texels_per_m = n_face / (3.14159265 * 0.5 * MOON_RADIUS_M);
    // Clamp derivatives to <= 0.45 texels in atlas UV so hardware aniso never crosses tile apron borders.
    // geo.params0.w is 0.0 in LLO parity (exp2(0.0) == 1.0, bit-exact) and negative in IVA cockpit for sharper mip selection.
    let mip_scale = exp2(geo.params0.w);
    let max_grad_px = 0.45;
    let dx_px = clamp_finite_vec2(vec2<f32>(dot(ddx_cam_rel, du), -dot(ddx_cam_rel, dv)) * texels_per_m, max_grad_px) * mip_scale;
    let dy_px = clamp_finite_vec2(vec2<f32>(dot(ddy_cam_rel, du), -dot(ddy_cam_rel, dv)) * texels_per_m, max_grad_px) * mip_scale;
    return textureSampleGrad(albedo_tex, albedo_samp, atlas_uv, dx_px / dims, dy_px / dims).rgb;
}

fn tor_albedo(p: vec3<f32>, dist_m: f32, ddx_cam_rel: vec3<f32>, ddy_cam_rel: vec3<f32>) -> vec4<f32> {
    let face = tor_face_of(p);
    let uv = tor_face_uv(face, p);
    let cam_alt_m = max(length(frame.camera_pos_world_f32) - MOON_RADIUS_M, 0.0);
    if (cam_alt_m > 180000.0) {
        let px_m = max(dist_m * 0.00105, 1.0);
        let ideal_lvl = clamp(log2(10662.0 / max(px_m * 0.72, 1.0)), 0.0, 6.0);
        let l_cap = i32(ceil(ideal_lvl));
        for (var l = l_cap; l >= 0; l--) {
            let loc = tor_locate_albedo(l, face, uv);
            if (loc.ok) {
                let c_fine = tor_albedo_bilinear(l, face, loc);
                if (l > 0) {
                    let sse_morph = select(0.0, clamp(f32(l) - ideal_lvl, 0.0, 1.0), l == l_cap);
                    let ring_morph = max(
                        tor_ring_margin_blend(l, face, uv),
                        tor_residency_border_blend(l, face, uv, true),
                    );
                    let morph = max(sse_morph, ring_morph);
                    if (morph > 0.001) {
                        let loc_c = tor_locate_albedo(l - 1, face, uv);
                        if (loc_c.ok) {
                            let c_coarse = tor_albedo_bilinear(l - 1, face, loc_c);
                            return vec4<f32>(mix(c_fine, c_coarse, morph), 1.0);
                        }
                    }
                }
                return vec4<f32>(c_fine, 1.0);
            }
        }
        return vec4<f32>(0.11, 0.11, 0.11, 1.0);
    }
    let use_aniso = cam_alt_m < 60000.0;
    for (var l = 7; l >= 0; l--) {
        let loc = tor_locate_albedo(l, face, uv);
        if (loc.ok) {
            if (!use_aniso) {
                return vec4<f32>(tor_albedo_bilinear(l, face, loc), 1.0);
            }
            let c_fine = tor_albedo_aniso(l, face, loc, uv, ddx_cam_rel, ddy_cam_rel);
            if (l > 0) {
                let morph = max(
                    tor_ring_margin_blend(l, face, uv),
                    tor_residency_border_blend(l, face, uv, true),
                );
                if (morph > 0.001) {
                    let loc_c = tor_locate_albedo(l - 1, face, uv);
                    if (loc_c.ok) {
                        let c_coarse = tor_albedo_aniso(l - 1, face, loc_c, uv, ddx_cam_rel, ddy_cam_rel);
                        return vec4<f32>(mix(c_fine, c_coarse, morph), 1.0);
                    }
                }
            }
            return vec4<f32>(c_fine, 1.0);
        }
    }
    // Phase 4D: realistic lunar mare linear albedo (~0.11) instead of 0.50 (which blew out cold frame 1 to white).
    return vec4<f32>(0.11, 0.11, 0.11, 1.0);
}

// ---- Step 4b: < 18 km composite regolith micro-heightfield, micro-shadows & cavity AO ----
// Strictly 0% at >= 18 km (100 km LLO stays 100% pure NASA DEM/WAC).
// Analytical pixel world-footprint (no unguarded dpdx/dpdy) prevents derivative-NaN traps.
fn micro_relief_altitude_weight() -> f32 {
    let cam_alt_m = max(length(frame.camera_pos_world_f32) - MOON_RADIUS_M, 0.0);
    // Keep micro grit alive through the 8-15 km band (was fading by 2-18 km).
    return 1.0 - smoothstep(8000.0, 22000.0, cam_alt_m);
}

// Footprint-driven macro detail envelope (30-50 km -> 4 km; strictly 0 at >= 62 km so 100 km LLO is untouched).
fn macro_relief_altitude_weight() -> f32 {
    let cam_alt_m = max(length(frame.camera_pos_world_f32) - MOON_RADIUS_M, 0.0);
    // Full macro/mid-frequency relief across 15-35 km; 0 at >= 62 km (LLO untouched).
    return 1.0 - smoothstep(35000.0, 62000.0, cam_alt_m);
}

fn hash31_micro(p: vec3<f32>) -> f32 {
    var q = fract(p * vec3<f32>(0.1031, 0.1030, 0.0973));
    q += dot(q, q.yxz + 33.33);
    return fract((q.x + q.y) * q.z);
}

fn hash23_micro(p: vec2<f32>) -> vec3<f32> {
    var p3 = fract(vec3<f32>(p.xyx) * vec3<f32>(0.1031, 0.1030, 0.0973));
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.xxy + p3.yzz) * p3.zyx);
}

// Wrap integer lattice indices into [0, period) so noise is exactly periodic over the
// GLOBAL_DETAIL_WRAP_M (4032 m) tile (period = lattice cells per tile; 0 = no wrapping).
fn wrap_lattice(i: vec2<f32>, period: vec2<f32>) -> vec2<f32> {
    if (period.x <= 0.0) {
        return i;
    }
    return i - floor(i / period) * period;
}

fn vnoise2_periodic(p: vec2<f32>, period: vec2<f32>) -> f32 {
    let i = floor(p);
    let f = fract(p);
    let u = f * f * (3.0 - 2.0 * f);
    let a = hash23_micro(wrap_lattice(i + vec2<f32>(0.0, 0.0), period)).x;
    let b = hash23_micro(wrap_lattice(i + vec2<f32>(1.0, 0.0), period)).x;
    let c = hash23_micro(wrap_lattice(i + vec2<f32>(0.0, 1.0), period)).x;
    let d = hash23_micro(wrap_lattice(i + vec2<f32>(1.0, 1.0), period)).x;
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y) * 2.0 - 1.0;
}

fn vnoise2(p: vec2<f32>) -> f32 {
    return vnoise2_periodic(p, vec2<f32>(0.0, 0.0));
}

// Band-limit an octave smoothly when octave_wavelength < ~2.5 * pixel_world_footprint.
fn micro_band_weight(wavelength_m: f32, px_m: f32) -> f32 {
    return 1.0 - smoothstep(wavelength_m * 0.25, wavelength_m * 0.55, px_m);
}

// Step 8b: Subtle meso-relief normal band (~20-250 m wavelength) for 1-40 km altitudes.
// Strictly 0.0 at 100 km LLO and smoothly fades out below ~1 km so it never double-counts pad regolith.
// Uses 3 octaves of footprint-band-limited ridged/domain-warped fBm (zero circular Voronoi pits).
fn meso_relief_altitude_weight() -> f32 {
    let cam_alt_m = max(length(frame.camera_pos_world_f32) - MOON_RADIUS_M, 0.0);
    return smoothstep(600.0, 2600.0, cam_alt_m) * (1.0 - smoothstep(32000.0, 48000.0, cam_alt_m));
}

// Gaussian-integer lattice wrap for rotated 4032m-periodic 2D quintic gradient noise.
// Fundamental period vectors are v1=(a,b), v2=(-b,a) so any shift of en_m by 4032 m
// maps identically back into the same lattice representative (zero seam pop, zero grid alignment).
fn wrap_gauss(i: vec2<f32>, a: f32, b: f32) -> vec2<f32> {
    let d = a * a + b * b;
    let c1 = floor((i.x * a + i.y * b) / d);
    let c2 = floor((-i.x * b + i.y * a) / d);
    return vec2<f32>(i.x - c1 * a + c2 * b, i.y - c1 * b - c2 * a);
}

fn grad2_dir(cell: vec2<f32>) -> vec2<f32> {
    let ang = hash23_micro(cell).x * 6.2831853;
    return vec2<f32>(cos(ang), sin(ang));
}

fn gnoise2_rot_periodic(en_m: vec2<f32>, a: f32, b: f32, seed: vec2<f32>) -> f32 {
    let p = en_m / 4032.0;
    let q = vec2<f32>(a * p.x - b * p.y, b * p.x + a * p.y) + seed;
    let i = floor(q);
    let f = fract(q);
    // C2-continuous quintic Hermite curve eliminates lattice crease artifacts.
    let u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
    let g00 = grad2_dir(wrap_gauss(i + vec2<f32>(0.0, 0.0), a, b));
    let g10 = grad2_dir(wrap_gauss(i + vec2<f32>(1.0, 0.0), a, b));
    let g01 = grad2_dir(wrap_gauss(i + vec2<f32>(0.0, 1.0), a, b));
    let g11 = grad2_dir(wrap_gauss(i + vec2<f32>(1.0, 1.0), a, b));
    let n00 = dot(g00, f - vec2<f32>(0.0, 0.0));
    let n10 = dot(g10, f - vec2<f32>(1.0, 0.0));
    let n01 = dot(g01, f - vec2<f32>(0.0, 1.0));
    let n11 = dot(g11, f - vec2<f32>(1.0, 1.0));
    return mix(mix(n00, n10, u.x), mix(n01, n11, u.x), u.y) * 1.4142135;
}

fn smooth_hummock(n: f32) -> f32 {
    // Crisp lunar wrinkle-ridge / fractured basalt profile (C1-smooth, zero C0 abs() creases).
    let soft_ridge = (1.0 - sqrt(n * n + 0.08)) * 1.85 - 0.62;
    return mix(n, soft_ridge, 0.58);
}

fn eval_meso_ridged_fbm(en_m: vec2<f32>, px_m: f32) -> f32 {
    var acc = 0.0;

    // Gentle organic domain warp (rotated 26.6 deg, ~450 m wavelength, exact 4032 m period)
    let wx = gnoise2_rot_periodic(en_m, 8.0, 4.0, vec2<f32>(3.1, 7.4));
    let wy = gnoise2_rot_periodic(en_m, 4.0, -8.0, vec2<f32>(19.7, -11.2));
    let en_w = en_m + vec2<f32>(wx, wy) * 38.0;

    // Octave 0: ~268.8 m organic highland/mare swells (rotated 36.9 deg; a=12, b=9)
    let w0 = micro_band_weight(268.0, px_m);
    if (w0 > 0.005) {
        let r0 = smooth_hummock(gnoise2_rot_periodic(en_w, 12.0, 9.0, vec2<f32>(1.7, -4.3)));
        acc += r0 * 0.52 * w0;
    }

    // Octave 1: ~103.4 m crater-ejecta hummocks (rotated 67.4 deg; a=15, b=36)
    let w1 = micro_band_weight(103.0, px_m);
    if (w1 > 0.005) {
        let r1 = smooth_hummock(gnoise2_rot_periodic(en_w, 15.0, 36.0, vec2<f32>(13.7, -21.3)));
        acc += r1 * 0.32 * w1;
    }

    // Octave 2: ~39.5 m rocky undulation (rotated 61.9 deg; a=48, b=90)
    let w2 = micro_band_weight(40.0, px_m);
    if (w2 > 0.005) {
        let r2 = smooth_hummock(gnoise2_rot_periodic(en_w, 48.0, 90.0, vec2<f32>(-31.4, 17.9)));
        acc += r2 * 0.16 * w2;
    }

    // Octave 3: ~18.7 m fine regolith undulations (rotated 33.7 deg; a=180, b=120)
    let w3 = micro_band_weight(19.0, px_m);
    if (w3 > 0.005) {
        let r3 = gnoise2_rot_periodic(en_m, 180.0, 120.0, vec2<f32>(5.9, 41.2));
        acc += r3 * 0.08 * w3;
    }

    // Step 10 v4 Octave 4: ~24.0 m sandy hummocks (rotated 44.5 deg; a=120, b=118)
    let w4 = micro_band_weight(24.0, px_m);
    if (w4 > 0.005) {
        let r4 = gnoise2_rot_periodic(en_m, 120.0, 118.0, vec2<f32>(-8.3, 27.6));
        acc += r4 * 0.085 * w4;
    }

    // Step 10 v4 Octave 5: ~11.0 m fine regolith grain (rotated 40.1 deg; a=280, b=236)
    let w5 = micro_band_weight(11.0, px_m);
    if (w5 > 0.005) {
        let r5 = gnoise2_rot_periodic(en_m, 280.0, 236.0, vec2<f32>(22.1, -3.8));
        acc += r5 * 0.040 * w5;
    }

    return acc;
}

// Step 10 v4: ~24 / ~11 / ~6.8 m rotated 4032 m-periodic relief for the 15-80 m bridge.
fn bridge_height(en_m: vec2<f32>, w24: f32, w11: f32, w7: f32) -> f32 {
    var acc = 0.0;
    if (w24 > 0.005) {
        acc += gnoise2_rot_periodic(en_m, 120.0, 118.0, vec2<f32>(-8.3, 27.6)) * 0.16 * w24;
    }
    if (w11 > 0.005) {
        acc += gnoise2_rot_periodic(en_m, 280.0, 236.0, vec2<f32>(22.1, -3.8)) * 0.070 * w11;
    }
    if (w7 > 0.005) {
        // ~6.8 m (4032/592.9; a=455, b=380)
        acc += gnoise2_rot_periodic(en_m, 455.0, 380.0, vec2<f32>(9.4, 15.2)) * 0.030 * w7;
    }
    return acc;
}

// Exact C2 analytical 2D quintic gradient noise (f = p - floor(p), zero finite-diff step strips on DX12/Vulkan).
fn hash22_grad(p: vec2<f32>) -> vec2<f32> {
    var p3 = fract(vec3<f32>(p.xyx) * vec3<f32>(0.1031, 0.1030, 0.0973));
    p3 += dot(p3, p3.yzx + 33.33);
    let ang = fract((p3.x + p3.y) * p3.z) * 6.2831853;
    return vec2<f32>(cos(ang), sin(ang));
}

fn gnoise2_grad(p: vec2<f32>) -> vec3<f32> {
    let i = floor(p);
    let f = p - i;
    let u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
    let du = 30.0 * f * f * (f * (f - 2.0) + 1.0);
    let g00 = hash22_grad(i + vec2<f32>(0.0, 0.0));
    let g10 = hash22_grad(i + vec2<f32>(1.0, 0.0));
    let g01 = hash22_grad(i + vec2<f32>(0.0, 1.0));
    let g11 = hash22_grad(i + vec2<f32>(1.0, 1.0));
    let v00 = dot(g00, f - vec2<f32>(0.0, 0.0));
    let v10 = dot(g10, f - vec2<f32>(1.0, 0.0));
    let v01 = dot(g01, f - vec2<f32>(0.0, 1.0));
    let v11 = dot(g11, f - vec2<f32>(1.0, 1.0));
    let k0 = v00;
    let k1 = v10 - v00;
    let k2 = v01 - v00;
    let k3 = v00 - v10 - v01 + v11;
    let val = k0 + k1 * u.x + k2 * u.y + k3 * u.x * u.y;
    let g_interp = g00 + (g10 - g00) * u.x + (g01 - g00) * u.y + (g00 - g10 - g01 + g11) * (u.x * u.y);
    let grad = g_interp + du * vec2<f32>(k1 + k3 * u.y, k2 + k3 * u.x);
    return vec3<f32>(val, grad.x, grad.y);
}

// True 3D quintic gradient noise for isotropic object-space rock micro-roughness (zero 2D extrusion striping).
fn hash33_rock(p: vec3<f32>) -> vec3<f32> {
    var q = fract(p * vec3<f32>(0.1031, 0.1030, 0.0973));
    q += dot(q, q.yxz + 33.33);
    return fract((q.xxy + q.yxx) * q.zyx) * 2.0 - 1.0;
}

fn gnoise3(p: vec3<f32>) -> f32 {
    let i = floor(p);
    let f = fract(p);
    let u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
    let n000 = dot(hash33_rock(i + vec3<f32>(0.0, 0.0, 0.0)), f - vec3<f32>(0.0, 0.0, 0.0));
    let n100 = dot(hash33_rock(i + vec3<f32>(1.0, 0.0, 0.0)), f - vec3<f32>(1.0, 0.0, 0.0));
    let n010 = dot(hash33_rock(i + vec3<f32>(0.0, 1.0, 0.0)), f - vec3<f32>(0.0, 1.0, 0.0));
    let n110 = dot(hash33_rock(i + vec3<f32>(1.0, 1.0, 0.0)), f - vec3<f32>(1.0, 1.0, 0.0));
    let n001 = dot(hash33_rock(i + vec3<f32>(0.0, 0.0, 1.0)), f - vec3<f32>(0.0, 0.0, 1.0));
    let n101 = dot(hash33_rock(i + vec3<f32>(1.0, 0.0, 1.0)), f - vec3<f32>(1.0, 0.0, 1.0));
    let n011 = dot(hash33_rock(i + vec3<f32>(0.0, 1.0, 1.0)), f - vec3<f32>(0.0, 1.0, 1.0));
    let n111 = dot(hash33_rock(i + vec3<f32>(1.0, 1.0, 1.0)), f - vec3<f32>(1.0, 1.0, 1.0));
    let nx00 = mix(n000, n100, u.x);
    let nx10 = mix(n010, n110, u.x);
    let nx01 = mix(n001, n101, u.x);
    let nx11 = mix(n011, n111, u.x);
    return mix(mix(nx00, nx10, u.y), mix(nx01, nx11, u.y), u.z);
}

// Step 4c: Dual-scale rotated stochastic hex-tiling over seamless 1024x1024 powdery lunar regolith maps.
// metallic_tex (binding 4 on terrain): R=height [0..1], G=cavity_ao [0.68..1], B=zero-mean albedo_mod (0.5=neutral), A=roughness
// roughness_tex (binding 5 on terrain): RGB=tangent-space normal map derived from exact periodic Scharr gradient.
// Uses analytical footprint gradients with finite clamped textureSampleGrad (ZERO dpdx/dpdy, ZERO derivative-NaN).

struct HexWeights {
    w: vec3<f32>,
    c0: vec2<f32>,
    c1: vec2<f32>,
    c2: vec2<f32>,
};

fn hex_grid_cells(uv: vec2<f32>) -> HexWeights {
    let skew = vec2<f32>(uv.x * 1.1547005, uv.y + uv.x * 0.57735027);
    let vx = floor(skew);
    let f = fract(skew);
    let z = 1.0 - f.x - f.y;
    var out: HexWeights;
    if (z > 0.0) {
        out.w = vec3<f32>(z, f.y, f.x);
        out.c0 = vx;
        out.c1 = vx + vec2<f32>(0.0, 1.0);
        out.c2 = vx + vec2<f32>(1.0, 0.0);
    } else {
        out.w = vec3<f32>(-z, 1.0 - f.x, 1.0 - f.y);
        out.c0 = vx + vec2<f32>(1.0, 1.0);
        out.c1 = vx + vec2<f32>(0.0, 1.0);
        out.c2 = vx + vec2<f32>(1.0, 0.0);
    }
    let pw = out.w * out.w * out.w;
    out.w = pw / max(pw.x + pw.y + pw.z, 1e-5);
    return out;
}

fn hex_cell_uv_rot(uv: vec2<f32>, cell: vec2<f32>) -> vec4<f32> {
    let h = hash23_micro(cell * 1.37 + vec2<f32>(19.1, 47.3));
    let ang = h.x * 6.2831853;
    let ca = cos(ang);
    let sa = sin(ang);
    let r = vec2<f32>(uv.x * ca - uv.y * sa, uv.x * sa + uv.y * ca) + h.yz;
    return vec4<f32>(fract(r), ca, sa);
}

struct RegolithMicroSample {
    height: f32,
    cavity_ao: f32,
    albedo_mod: f32,
    normal_ts: vec3<f32>,
};

fn sample_hex_regolith_layer(
    uv_m: vec2<f32>,
    tile_m: f32,
    duv_dx_m: vec2<f32>,
    duv_dy_m: vec2<f32>,
) -> RegolithMicroSample {
    let inv_tile = 1.0 / max(tile_m, 0.05);
    let uv = uv_m * inv_tile;
    let hx = hex_grid_cells(uv);
    // Finite, clamped anisotropic screen-space gradients rotated into each hex cell's local UV frame.
    let gx = clamp_finite_vec2(duv_dx_m * inv_tile, 0.25);
    let gy = clamp_finite_vec2(duv_dy_m * inv_tile, 0.25);

    let r0 = hex_cell_uv_rot(uv, hx.c0);
    let r1 = hex_cell_uv_rot(uv, hx.c1);
    let r2 = hex_cell_uv_rot(uv, hx.c2);

    let mip_s = exp2(geo.params0.w);
    let g0x = vec2<f32>(gx.x * r0.z - gx.y * r0.w, gx.x * r0.w + gx.y * r0.z) * mip_s;
    let g0y = vec2<f32>(gy.x * r0.z - gy.y * r0.w, gy.x * r0.w + gy.y * r0.z) * mip_s;
    let g1x = vec2<f32>(gx.x * r1.z - gx.y * r1.w, gx.x * r1.w + gx.y * r1.z) * mip_s;
    let g1y = vec2<f32>(gy.x * r1.z - gy.y * r1.w, gy.x * r1.w + gy.y * r1.z) * mip_s;
    let g2x = vec2<f32>(gx.x * r2.z - gx.y * r2.w, gx.x * r2.w + gx.y * r2.z) * mip_s;
    let g2y = vec2<f32>(gy.x * r2.z - gy.y * r2.w, gy.x * r2.w + gy.y * r2.z) * mip_s;

    let p0 = textureSampleGrad(metallic_tex, albedo_samp, r0.xy, g0x, g0y);
    let p1 = textureSampleGrad(metallic_tex, albedo_samp, r1.xy, g1x, g1y);
    let p2 = textureSampleGrad(metallic_tex, albedo_samp, r2.xy, g2x, g2y);
    let packed = p0 * hx.w.x + p1 * hx.w.y + p2 * hx.w.z;

    let n0_raw = textureSampleGrad(roughness_tex, albedo_samp, r0.xy, g0x, g0y).xyz * 2.0 - 1.0;
    let n1_raw = textureSampleGrad(roughness_tex, albedo_samp, r1.xy, g1x, g1y).xyz * 2.0 - 1.0;
    let n2_raw = textureSampleGrad(roughness_tex, albedo_samp, r2.xy, g2x, g2y).xyz * 2.0 - 1.0;

    let n0 = vec3<f32>(n0_raw.x * r0.z + n0_raw.y * r0.w, -n0_raw.x * r0.w + n0_raw.y * r0.z, n0_raw.z);
    let n1 = vec3<f32>(n1_raw.x * r1.z + n1_raw.y * r1.w, -n1_raw.x * r1.w + n1_raw.y * r1.z, n1_raw.z);
    let n2 = vec3<f32>(n2_raw.x * r2.z + n2_raw.y * r2.w, -n2_raw.x * r2.w + n2_raw.y * r2.z, n2_raw.z);
    let n_ts = safe_normalize3(n0 * hx.w.x + n1 * hx.w.y + n2 * hx.w.z, vec3<f32>(0.0, 0.0, 1.0));

    var out: RegolithMicroSample;
    out.height = packed.r;
    out.cavity_ao = packed.g;
    out.albedo_mod = (packed.b - 0.5) * 0.20;
    out.normal_ts = n_ts;
    return out;
}

fn sample_hex_height_only(uv_m: vec2<f32>, tile_m: f32, px_m: f32) -> f32 {
    let uv = uv_m / tile_m;
    let hx = hex_grid_cells(uv);
    let grad_step = clamp(px_m / max(tile_m, 0.05), 1e-5, 0.25);
    let ddx = vec2<f32>(grad_step, 0.0);
    let ddy = vec2<f32>(0.0, grad_step);
    let r0 = hex_cell_uv_rot(uv, hx.c0);
    let r1 = hex_cell_uv_rot(uv, hx.c1);
    let r2 = hex_cell_uv_rot(uv, hx.c2);
    let h0 = textureSampleGrad(metallic_tex, albedo_samp, r0.xy, ddx, ddy).r;
    let h1 = textureSampleGrad(metallic_tex, albedo_samp, r1.xy, ddx, ddy).r;
    let h2 = textureSampleGrad(metallic_tex, albedo_samp, r2.xy, ddx, ddy).r;
    return h0 * hx.w.x + h1 * hx.w.y + h2 * hx.w.z;
}

fn eval_regolith_micro_height_m(uv_m: vec2<f32>, px_m: f32, fine_w: f32) -> f32 {
    let h_macro = sample_hex_height_only(uv_m, 14.0, px_m) * 0.075;
    if (fine_w > 0.01) {
        let h_fine = sample_hex_height_only(uv_m + vec2<f32>(3.7, -5.1), 2.4, px_m) * 0.022;
        return h_macro + h_fine * fine_w;
    }
    return h_macro;
}

fn eval_micro_shadow_hex(
    uv_m: vec2<f32>,
    h0_m: f32,
    px_m: f32,
    fine_w: f32,
    sun_t: vec2<f32>,
    sun_elev_tan: f32,
    march_w: f32,
) -> f32 {
    let dir_len = length(sun_t);
    if (dir_len < 1e-4 || sun_elev_tan <= 0.015 || march_w <= 0.001) {
        return 1.0;
    }
    let dir = sun_t / dir_len;
    let base_step = max(px_m * 1.15, 0.03);
    var max_occ = 0.0;
    var dist = base_step;
    for (var i = 0; i < 5; i++) {
        let hs = eval_regolith_micro_height_m(uv_m + dir * dist, px_m, fine_w);
        let ray_h = h0_m + dist * sun_elev_tan;
        let diff = (hs - ray_h) / max(dist * 0.14 + 0.010, 0.010);
        max_occ = max(max_occ, clamp(diff, 0.0, 1.0));
        dist *= 2.05;
    }
    // Soft powdery lunar silt micro-self-shadowing (avoids wormy corduroy bands; boulder shadows stay crisp)
    return 1.0 - max_occ * 0.11 * march_w;
}

// ============================================================================
// Phase 4F Run 2: Baked Multi-Scale Geological Detail Textures (Bind Group 2)
// 3 seamless periodic archetypes (0 = Highland, 1 = Mare, 2 = Talus/Scree)
// sampled via 4-octave stochastic rotated hexagonal tiling + 16x aniso + Toksvig roughness.
// ============================================================================
struct GeoDetailSample {
    n_xy: vec2<f32>,
    height: f32,
    cavity_ao: f32,
    albedo_mod: f32,
    toksvig_rough: f32,
};

fn sample_geo_layer_hex(
    uv_m: vec2<f32>,
    tile_m: f32,
    duv_dx_m: vec2<f32>,
    duv_dy_m: vec2<f32>,
    layer: i32,
    mip_bias_scale: f32,
) -> GeoDetailSample {
    let inv_tile = 1.0 / max(tile_m, 0.25);
    let uv = uv_m * inv_tile;
    let hx = hex_grid_cells(uv);
    let gx = clamp_finite_vec2(duv_dx_m * (inv_tile * mip_bias_scale), 0.35);
    let gy = clamp_finite_vec2(duv_dy_m * (inv_tile * mip_bias_scale), 0.35);

    let r0 = hex_cell_uv_rot(uv, hx.c0);
    let r1 = hex_cell_uv_rot(uv, hx.c1);
    let r2 = hex_cell_uv_rot(uv, hx.c2);

    let mip_s = exp2(geo.params0.w);
    let g0x = vec2<f32>(gx.x * r0.z - gx.y * r0.w, gx.x * r0.w + gx.y * r0.z) * mip_s;
    let g0y = vec2<f32>(gy.x * r0.z - gy.y * r0.w, gy.x * r0.w + gy.y * r0.z) * mip_s;
    let g1x = vec2<f32>(gx.x * r1.z - gx.y * r1.w, gx.x * r1.w + gx.y * r1.z) * mip_s;
    let g1y = vec2<f32>(gy.x * r1.z - gy.y * r1.w, gy.x * r1.w + gy.y * r1.z) * mip_s;
    let g2x = vec2<f32>(gx.x * r2.z - gx.y * r2.w, gx.x * r2.w + gx.y * r2.z) * mip_s;
    let g2y = vec2<f32>(gy.x * r2.z - gy.y * r2.w, gy.x * r2.w + gy.y * r2.z) * mip_s;

    let n0_r = textureSampleGrad(geo_normal_arr, geo_detail_samp, r0.xy, layer, g0x, g0y).rg * 2.0 - 1.0;
    let n1_r = textureSampleGrad(geo_normal_arr, geo_detail_samp, r1.xy, layer, g1x, g1y).rg * 2.0 - 1.0;
    let n2_r = textureSampleGrad(geo_normal_arr, geo_detail_samp, r2.xy, layer, g2x, g2y).rg * 2.0 - 1.0;

    let n0 = vec2<f32>(n0_r.x * r0.z + n0_r.y * r0.w, -n0_r.x * r0.w + n0_r.y * r0.z);
    let n1 = vec2<f32>(n1_r.x * r1.z + n1_r.y * r1.w, -n1_r.x * r1.w + n1_r.y * r1.z);
    let n2 = vec2<f32>(n2_r.x * r2.z + n2_r.y * r2.w, -n2_r.x * r2.w + n2_r.y * r2.z);

    let ha0 = textureSampleGrad(geo_height_ao_arr, geo_detail_samp, r0.xy, layer, g0x, g0y).rg;
    let ha1 = textureSampleGrad(geo_height_ao_arr, geo_detail_samp, r1.xy, layer, g1x, g1y).rg;
    let ha2 = textureSampleGrad(geo_height_ao_arr, geo_detail_samp, r2.xy, layer, g2x, g2y).rg;

    let ar0 = textureSampleGrad(geo_albedo_rough_arr, geo_detail_samp, r0.xy, layer, g0x, g0y).rg;
    let ar1 = textureSampleGrad(geo_albedo_rough_arr, geo_detail_samp, r1.xy, layer, g1x, g1y).rg;
    let ar2 = textureSampleGrad(geo_albedo_rough_arr, geo_detail_samp, r2.xy, layer, g2x, g2y).rg;

    let ha = ha0 * hx.w.x + ha1 * hx.w.y + ha2 * hx.w.z;
    let ar = ar0 * hx.w.x + ar1 * hx.w.y + ar2 * hx.w.z;

    var out: GeoDetailSample;
    out.n_xy = n0 * hx.w.x + n1 * hx.w.y + n2 * hx.w.z;
    out.height = ha.r;
    out.cavity_ao = ha.g;
    out.albedo_mod = (ar.r - 0.5) * 0.28;
    out.toksvig_rough = ar.g;
    return out;
}

fn sample_geo_height_hex(uv_m: vec2<f32>, tile_m: f32, px_m: f32, layer: i32) -> f32 {
    let inv_tile = 1.0 / max(tile_m, 0.25);
    let uv = uv_m * inv_tile;
    let hx = hex_grid_cells(uv);
    let grad_step = clamp(px_m * inv_tile, 1e-5, 0.25);
    let ddx = vec2<f32>(grad_step, 0.0);
    let ddy = vec2<f32>(0.0, grad_step);
    let r0 = hex_cell_uv_rot(uv, hx.c0);
    let r1 = hex_cell_uv_rot(uv, hx.c1);
    let r2 = hex_cell_uv_rot(uv, hx.c2);
    let h0 = textureSampleGrad(geo_height_ao_arr, geo_detail_samp, r0.xy, layer, ddx, ddy).r;
    let h1 = textureSampleGrad(geo_height_ao_arr, geo_detail_samp, r1.xy, layer, ddx, ddy).r;
    let h2 = textureSampleGrad(geo_height_ao_arr, geo_detail_samp, r2.xy, layer, ddx, ddy).r;
    return h0 * hx.w.x + h1 * hx.w.y + h2 * hx.w.z;
}

fn sample_geo_blended_octave(
    uv_m: vec2<f32>,
    tile_m: f32,
    duv_dx_m: vec2<f32>,
    duv_dy_m: vec2<f32>,
    mare_w: f32,
    talus_w: f32,
    mip_bias_scale: f32,
) -> GeoDetailSample {
    let base_layer = select(0, 1, mare_w > 0.5);
    var s = sample_geo_layer_hex(uv_m, tile_m, duv_dx_m, duv_dy_m, base_layer, mip_bias_scale);
    let mix_mh = smoothstep(0.18, 0.82, mare_w);
    if (mix_mh > 0.04 && mix_mh < 0.96) {
        let other = sample_geo_layer_hex(uv_m, tile_m, duv_dx_m, duv_dy_m, 1 - base_layer, mip_bias_scale);
        let w_other = select(mix_mh, 1.0 - mix_mh, base_layer == 1);
        s.n_xy = mix(s.n_xy, other.n_xy, w_other);
        s.height = mix(s.height, other.height, w_other);
        s.cavity_ao = mix(s.cavity_ao, other.cavity_ao, w_other);
        s.albedo_mod = mix(s.albedo_mod, other.albedo_mod, w_other);
        s.toksvig_rough = mix(s.toksvig_rough, other.toksvig_rough, w_other);
    }
    if (talus_w > 0.03) {
        let tal = sample_geo_layer_hex(uv_m + vec2<f32>(17.3, -11.9), tile_m * 0.85, duv_dx_m, duv_dy_m, 2, mip_bias_scale);
        s.n_xy = mix(s.n_xy, tal.n_xy, talus_w);
        s.height = mix(s.height, tal.height, talus_w);
        s.cavity_ao = mix(s.cavity_ao, tal.cavity_ao, talus_w);
        s.albedo_mod = mix(s.albedo_mod, tal.albedo_mod, talus_w);
        s.toksvig_rough = mix(s.toksvig_rough, tal.toksvig_rough, talus_w);
    }
    return s;
}

// Short directional micro-shadowing over baked detail heightmaps along tangent-projected L_sun
// incorporating the 0.53-deg solar angular diameter penumbra.
fn eval_geo_detail_micro_shadow(
    uv_m: vec2<f32>,
    tile_m: f32,
    h0_norm: f32,
    relief_m: f32,
    px_m: f32,
    sun_t_dir: vec2<f32>,
    sun_elev_tan: f32,
    layer: i32,
    steps_i: i32,
) -> f32 {
    if (steps_i <= 0 || sun_elev_tan <= 0.012) {
        return 1.0;
    }
    let step0 = max(px_m * 1.4, tile_m * 0.008);
    var max_occ = 0.0;
    var dist = step0;
    // Solar disc half-angle tan(0.266 deg) ≈ 0.00465 plus generous grazing softness so
    // broad height undulations never snap into flat two-tone camouflage blotches.
    let penumbra_tan = 0.00465 + 0.068;
    for (var i = 0; i < 6; i++) {
        if (i >= steps_i) {
            break;
        }
        let hs = sample_geo_height_hex(uv_m + sun_t_dir * dist, tile_m, px_m, layer);
        let dh = (hs - h0_norm) * relief_m;
        let ray_h = dist * sun_elev_tan;
        let diff = max((dh - ray_h) / max(dist * penumbra_tan + relief_m * 0.14, 0.04), 0.0);
        max_occ = max(max_occ, diff);
        dist *= 1.85;
    }
    let soft_occ = 1.0 - exp(-max_occ * 0.85);
    return 1.0 - soft_occ * 0.24;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    // Uniform-control-flow screen-space derivatives hoisted before any branch.
    let ddx_uv = dpdx(in.uv);
    let ddy_uv = dpdy(in.uv);
    let ddx_cam_rel = dpdx(in.cam_rel);
    let ddy_cam_rel = dpdy(in.cam_rel);
    let fw_cam_rel = fwidth(in.cam_rel);
    // Guard vertex normal normalize (pad DEM-off / outside atlas uses geom_n).
    var geom_n = in.normal;
    {
        let g2 = dot(geom_n, geom_n);
        if (!is_finite_f32(g2) || g2 < 1e-12) {
            let wp = in.cam_rel + frame.camera_pos_world_f32;
            geom_n = normalize(wp);
        } else {
            geom_n = geom_n * inverseSqrt(g2);
        }
    }
    // Below 150 km the collar binds a site-centered atlas assembled from BC1
    // tiles (lat/lon square, not equirect). Sample it with the same site UV as
    // the height atlas. Outside the atlas keep the edge texel; never mesh UV,
    // which would read the site atlas as if it were the global equirect.
    var albedo_uv = in.uv;
    var site_albedo = false;
    if (frame.local_n_half_deg > 0.5 && material.lighting_mode < 0.5 && material._plume_pad > 0.5) {
        let wp = in.cam_rel + frame.camera_pos_world_f32;
        let rr = max(length(wp), 1.0);
        let lat_a = degrees(asin(clamp(wp.y / rr, -1.0, 1.0)));
        var lon_a = degrees(atan2(wp.z, wp.x));
        if (lon_a < 0.0) { lon_a += 360.0; }
        var dlon_a = lon_a - frame.local_n_center_lon;
        if (dlon_a > 180.0) { dlon_a -= 360.0; } else if (dlon_a < -180.0) { dlon_a += 360.0; }
        let half_a = frame.local_n_half_deg;
        albedo_uv = clamp(
            vec2<f32>((dlon_a + half_a) / (2.0 * half_a), (half_a - (lat_a - frame.local_n_center_lat)) / (2.0 * half_a)),
            vec2<f32>(0.0), vec2<f32>(1.0));
        site_albedo = true;
    }
    // Pre-Step-3: explicit clamped LOD from screen-space UV derivatives (avoids
    // NaN from implicit derivatives while allowing mipped orbital sampling).
    let albedo_dims = vec2<f32>(textureDimensions(albedo_tex));
    let max_mip = f32(max(textureNumLevels(albedo_tex), 1u) - 1u);
    let ddx_tex = ddx_uv * albedo_dims;
    let ddy_tex = ddy_uv * albedo_dims;
    let lod_raw = 0.5 * log2(max(max(dot(ddx_tex, ddx_tex), dot(ddy_tex, ddy_tex)), 1e-12));
    let lod = clamp(lod_raw, 0.0, max_mip);
    let cam_alt_albedo_m = max(length(frame.camera_pos_world_f32) - MOON_RADIUS_M, 0.0);
    var tex = textureSampleLevel(albedo_tex, albedo_samp, albedo_uv, lod);
    if (geo.params0.x > 0.5 && !(frame.local_n_half_deg > 0.5 && material.lighting_mode < 0.5 && material._plume_pad > 0.5)) {
        // Wrap-safe anisotropic sampling for global WAC orbital globe (no seam mip-pop across 0/360 lon).
        var w_ddx = clamp_finite_vec2(ddx_uv, 0.25);
        var w_ddy = clamp_finite_vec2(ddy_uv, 0.25);
        if (abs(w_ddx.x) > 0.20) { w_ddx.x = 0.0; }
        if (abs(w_ddy.x) > 0.20) { w_ddy.x = 0.0; }
        tex = textureSampleGrad(albedo_tex, albedo_samp, albedo_uv, w_ddx, w_ddy);
    } else if (cam_alt_albedo_m < 18000.0 && !(frame.local_n_half_deg > 0.5 && material.lighting_mode < 0.5 && material._plume_pad > 0.5)) {
        let s_ddx = clamp_finite_vec2(ddx_uv, 0.25);
        let s_ddy = clamp_finite_vec2(ddy_uv, 0.25);
        tex = textureSampleGrad(albedo_tex, albedo_samp, albedo_uv, s_ddx, s_ddy);
    }
    let dist_m = length(in.cam_rel);
    if (frame.local_n_half_deg > 0.5 && material.lighting_mode < 0.5 && material._plume_pad > 0.5) {
        tex = tor_albedo(in.cam_rel + frame.camera_pos_world_f32, dist_m, ddx_cam_rel, ddy_cam_rel);
    }
    var albedo = tex.rgb;
    // Pre-Step-3: Rec.709 desaturation on toroidal BC1 / site albedo paths.
    if (frame.local_n_half_deg > 0.5 && material.lighting_mode < 0.5) {
        albedo = desaturate_bc1_albedo(albedo);
    }
    // Phase 12 Stage 2: Single-channel BC4 LROC NAC normalized HF reflectance ratio + optional
    // WAC multispectral chroma pansharpening, strictly BEFORE lit_lunar warm-neutral Hapke tint.
    if (nac.params0.x > 0.5 && material.lighting_mode < 0.5 && material._plume_pad > 0.5) {
        let nac_world = in.cam_rel + frame.camera_pos_world_f32;
        let nac_en = nac_world_to_en(nac_world);
        let nac_half = max(nac.params0.w, 1.0);
        let nac_r = length(nac_en) / nac_half;
        if (nac_r < 1.0) {
            let nac_w = nac_c2_quintic_feather(nac_r, nac.params1.x);
            if (nac_w > 0.001) {
                let nac_uv = vec2<f32>(
                    clamp((nac_en.x / nac_half) * 0.5 + 0.5, 0.0, 1.0),
                    clamp(0.5 - (nac_en.y / nac_half) * 0.5, 0.0, 1.0),
                );
                let bc4_val = textureSampleLevel(nac_ortho_bc4_tex, nac_ortho_samp, nac_uv, 0.0).r;
                let hf_ratio = mix(1.0, 0.5 + bc4_val, nac_w * nac.wac_chroma.w);
                let chroma = mix(vec3<f32>(1.0), nac.wac_chroma.rgb, nac_w * nac.params1.w);
                albedo = albedo * hf_ratio * chroma;
            }
        }
    }
    let mode = material.lighting_mode;

    if (material.surround_half_extent_m > 0.5) {
        albedo = apply_surround(albedo, in.cam_rel);
    }
    // Globe + surround: dual-band residual once satellite imagery softens.
    // NAC patch keeps its own ortho + optional UV detail map.
    if (mode < 0.5 || material.surround_half_extent_m > 0.5) {
        albedo = apply_surface_detail(albedo, in.cam_rel, geom_n, dist_m);
    } else if (mode > 0.5 && mode < 1.5) {
        albedo = apply_detail(albedo, in.uv, dist_m);
    }

    let sun = normalize(frame.sun_dir_world);
    let view_dir = normalize(-in.cam_rel);

    // Globe / collar: _plume_pad == 1 enables DEM shading.
    // Phase 2: when local_n_half_deg > 0, normal_tex is an R16Float height atlas;
    // compute f32 Catmull-Rom bicubic slopes per pixel. Outside the atlas, keep
    // vertex normals (no equirect UV fallback into the height atlas — that was
    // the right-limb seam). When local_n_half_deg == 0, sample a world-space
    // normal map (orbital / legacy) via mesh UVs.
    var lunar_n = geom_n;
    if (material._plume_pad > 0.5 && mode < 1.5) {
        if (frame.local_n_half_deg > 0.5) {
            // t201: toroidal height rings replace the static site atlas.
            let world_p = in.cam_rel + frame.camera_pos_world_f32;
            lunar_n = tor_normal(world_p, dist_m);
        } else {
            let n_dims = textureDimensions(normal_tex);
            let wn = textureSampleGrad(normal_tex, albedo_samp, in.uv, ddx_uv, ddy_uv).xyz * 2.0 - 1.0;
            // In HDR mode, use actual texture dimension (> 4 px) instead of (0,0,1) dot sentinel
            // (which falsely rejected real normals near lat=0, lon=90 E).
            let has_world_nmap = select(
                length(wn - vec3<f32>(0.0, 0.0, 1.0)) > 0.04 && dot(wn, wn) > 0.25,
                n_dims.x > 4u && dot(wn, wn) > 0.25,
                geo.params0.x > 0.5,
            );
            if (has_world_nmap) {
                lunar_n = normalize(wn);
                if (cam_alt_albedo_m > 180000.0) {
                    let up_orb = safe_normalize3(in.cam_rel + frame.camera_pos_world_f32, geom_n);
                    let px_m = max(dist_m * 0.00105, 1.0);
                    let n_atten = clamp(1.0 / (1.0 + pow(max(px_m - 350.0, 0.0) / 1500.0, 1.25)), 0.25, 1.0);
                    lunar_n = safe_normalize3(mix(up_orb, lunar_n, n_atten), up_orb);
                }
            }
        }
    }
    // Mid-alt NAC only (no surround): ease 2 m DEM normals toward the radial so
    // crater lighting does not read as an overcontrasted rectangle next to LDEM.
    // Close/pad (dist < ~4 km) keep full NAC relief. Orbital has no NAC mesh.
    if (mode > 0.5 && mode < 1.5 && material.surround_half_extent_m < 0.5 && frame.nac_normal_soften > 0.5) {
        let world_p = in.cam_rel + frame.camera_pos_world_f32;
        let radial = normalize(world_p);
        let soften = smoothstep(2500.0, 11000.0, dist_m);
        lunar_n = normalize(mix(lunar_n, radial, soften * 0.88));
    }
    if (nac.params0.x > 0.5 && mode < 0.5 && material._plume_pad > 0.5) {
        let nac_world_n = in.cam_rel + frame.camera_pos_world_f32;
        let nac_en_n = nac_world_to_en(nac_world_n);
        let nac_half_n = max(nac.params0.w, 1.0);
        if (length(nac_en_n) < nac_half_n) {
            let step_m = max((2.0 * nac_half_n) / max(nac.params1.y, 1.0), 1.5);
            let he_p = nac_eval_delta_height_en(nac_en_n + vec2<f32>(step_m, 0.0)).x;
            let he_m = nac_eval_delta_height_en(nac_en_n - vec2<f32>(step_m, 0.0)).x;
            let hn_p = nac_eval_delta_height_en(nac_en_n + vec2<f32>(0.0, step_m)).x;
            let hn_m = nac_eval_delta_height_en(nac_en_n - vec2<f32>(0.0, step_m)).x;
            let dh_de = (he_p - he_m) / (2.0 * step_m);
            let dh_dn = (hn_p - hn_m) / (2.0 * step_m);
            let up_nac = safe_normalize3(nac_world_n, geom_n);
            let east_nac = safe_normalize3(vec3<f32>(-up_nac.z, 0.0, up_nac.x), vec3<f32>(1.0, 0.0, 0.0));
            let north_nac = safe_normalize3(cross(east_nac, up_nac), vec3<f32>(0.0, 1.0, 0.0));
            lunar_n = safe_normalize3(lunar_n - east_nac * dh_de - north_nac * dh_dn, lunar_n);
        }
    }
    if (surface_detail_active(mode)) {
        lunar_n = perturb_surface_detail_normal(lunar_n, in.cam_rel, dist_m);
    }

    // Step 4b: < 18 km composite regolith micro-heightfield, tangent micro-shadows & cavity AO.
    // Strictly 0% at >= 18 km (100 km LLO skips this block completely for 0-pixel-delta parity).
    var micro_w_active = 0.0;
    var micro_shadow = 1.0;
    var micro_cavity_ao = 1.0;
    if (mode < 1.5 && material._plume_pad > 0.5) {
        let micro_w = micro_relief_altitude_weight();
        let macro_w = macro_relief_altitude_weight();
        if (macro_w > 0.0005) {
            micro_w_active = micro_w;
            let world = in.cam_rel + frame.camera_pos_world_f32;
            let up_m = safe_normalize3(world, geom_n);
            let east_raw = vec3<f32>(-up_m.z, 0.0, up_m.x);
            let tang_e = safe_normalize3(east_raw, vec3<f32>(1.0, 0.0, 0.0));
            let tang_n = safe_normalize3(cross(tang_e, up_m), vec3<f32>(0.0, 1.0, 0.0));
            // Exact cube-face Jacobian tangent basis matching uv_m = cam_uv_m + (dot(cam_rel, du), dot(cam_rel, dv)).
            // Using du_world / dv_world guarantees recessed craters are never inverted into raised buttons on any cube face.
            let du_world = safe_normalize3(
                frame.global_detail_du.xyz - up_m * dot(frame.global_detail_du.xyz, up_m),
                tang_e,
            );
            let dv_world = safe_normalize3(
                frame.global_detail_dv.xyz - up_m * dot(frame.global_detail_dv.xyz, up_m),
                tang_n,
            );
            // Sub-millimeter precision: project camera-relative f32 position onto local tangent basis
            // instead of adding to 1.737e6 m world_f32 (which quantizes to 12.5 cm in f32).
            let cam_uv_m = frame.global_detail_origin.xy;
            let uv_m = cam_uv_m + vec2<f32>(
                dot(in.cam_rel, frame.global_detail_du.xyz),
                dot(in.cam_rel, frame.global_detail_dv.xyz),
            );
            let px_m = max(dist_m * 0.00105, 0.001);

            // Screen-space footprint & Toksvig-style normal variance damper (using uniform
            // ddx_cam_rel / ddy_cam_rel so sub-pixel bumps settle smoothly into powdery regolith
            // at grazing angles and mid-altitude instead of shimmering into sandpaper stipple or corduroy).
            let duv_dx_pre = clamp_finite_vec2(vec2<f32>(dot(ddx_cam_rel, du_world), dot(ddx_cam_rel, dv_world)), 48.0);
            let duv_dy_pre = clamp_finite_vec2(vec2<f32>(dot(ddy_cam_rel, du_world), dot(ddy_cam_rel, dv_world)), 48.0);
            let len_dx_pre = length(duv_dx_pre);
            let len_dy_pre = length(duv_dy_pre);
            let px_min_pre = max(min(len_dx_pre, len_dy_pre), max(dist_m * 0.00055, 0.001));
            let px_maj_pre = max(max(len_dx_pre, len_dy_pre), px_min_pre);
            let aniso_pre = clamp(px_maj_pre / max(px_min_pre, 1e-4), 1.0, 12.0);
            let footprint_damp = 1.0 / (1.0 + 0.32 * (aniso_pre - 1.0) + 0.045 * sqrt(px_maj_pre));

            // Grazing-safe damper for macro/meso craters & ridges (>15 m) so oblique views at
            // 1.3-15 km stay crisp toward the horizon while <10 m micro-grit keeps full footprint_damp.
            let crater_damp = 1.0 / (1.0 + 0.08 * (aniso_pre - 1.0) + 0.015 * sqrt(px_maj_pre));
            let mid_boost = smoothstep(1200.0, 2600.0, dist_m) * (1.0 - smoothstep(32000.0, 62000.0, dist_m));
            // Macro/meso wrinkle-ridge & fractured basalt normal breakup (1-25+ km, band-limited by px_m).
            let meso_w = macro_w * smoothstep(200.0, 900.0, dist_m) * (1.0 - smoothstep(45000.0, 82000.0, dist_m));
            if (meso_w > 0.002) {
                let meps = max(px_m * 1.4, 2.5);
                let mh0 = eval_meso_ridged_fbm(uv_m, px_m);
                let mhe = eval_meso_ridged_fbm(uv_m + vec2<f32>(meps, 0.0), px_m);
                let mhn = eval_meso_ridged_fbm(uv_m + vec2<f32>(0.0, meps), px_m);
                let mg_gain = (8.5 + 6.5 * mid_boost) * crater_damp;
                let mg_e = ((mhe - mh0) / meps) * mg_gain;
                let mg_n = ((mhn - mh0) / meps) * mg_gain;
                let mg = (du_world * mg_e + dv_world * mg_n) * meso_w;
                lunar_n = safe_normalize3(lunar_n - (mg - lunar_n * dot(mg, lunar_n)), lunar_n);
                albedo = albedo * (1.0 + clamp(mh0 * (0.07 + 0.08 * mid_boost) * meso_w, -0.14, 0.14));
            }
            // Legacy steep-wall gully striations (disabled in Run 2 HDR mode where baked organic
            // Talus/Scree geological detail replaces parallel combing).
            if (geo.params0.x < 0.5) {
                let slope_vec = up_m - lunar_n * dot(up_m, lunar_n);
                let slope_mag = length(slope_vec);
                let gully_w = macro_w * smoothstep(0.14, 0.42, slope_mag)
                    * (1.0 - smoothstep(18000.0, 52000.0, dist_m))
                    * micro_band_weight(14.0, px_m);
                if (gully_w > 0.004 && slope_mag > 0.05) {
                    let down_dir = slope_vec / slope_mag;
                    let across_dir = safe_normalize3(cross(up_m, down_dir), du_world);
                    let s_down = dot(world, down_dir);
                    let s_across = dot(world, across_dir);
                    // Two band-limited downslope-elongated octaves (5.5:1 aspect ratio)
                    let g1 = gnoise2_grad(vec2<f32>(s_across * 0.022, s_down * 0.0040));
                    let g2 = gnoise2_grad(vec2<f32>(s_across * 0.062 + 7.3, s_down * 0.011 - 4.1));
                    let w2 = micro_band_weight(5.0, px_m);
                    let gully_v = g1.x * 0.62 + g2.x * 0.38 * w2;
                    let gully_gx = (g1.y * 0.022 * 0.62 + g2.y * 0.062 * 0.38 * w2) * (5.2 * gully_w * crater_damp);
                    let gully_n = across_dir * gully_gx;
                    lunar_n = safe_normalize3(lunar_n - (gully_n - lunar_n * dot(gully_n, lunar_n)), lunar_n);
                    albedo = albedo * (1.0 + clamp(gully_v * 0.11 * gully_w, -0.11, 0.11));
                }
            }
            let sun_t_raw = vec2<f32>(dot(sun, du_world), dot(sun, dv_world));
            let sun_horiz_c = max(length(sun_t_raw), 1e-4);
            let sun_t_dir = sun_t_raw / sun_horiz_c;
            let sun_up_c = dot(sun, up_m);
            let sun_elev_tan_c = sun_up_c / sun_horiz_c;
            var crater_cav_ao = 1.0;
            var crater_dir_shadow = 1.0;

            // Subtle < 1 km contrast/AO calm so alt_167m / alt_556m stay crisp without blistered bowls.
            let near_crater_calm = mix(0.62, 1.0, smoothstep(250.0, 1400.0, dist_m));

            // Octave 0: Large orbital/PDI craters (rot 26.6 deg, ~902 m cell, 75-260 m radius) across 1.5-45 km.
            let xl_crater_w = macro_w * micro_band_weight(200.0, px_m) * smoothstep(1200.0, 3500.0, dist_m) * (1.0 - smoothstep(48000.0, 88000.0, dist_m));
            if (xl_crater_w > 0.002) {
                let x0 = eval_crater_octave_analytic(uv_m, 4.0, 2.0, vec2<f32>(31.4, -19.2), 0.25, 75.0, 260.0, sun_t_dir, sun_elev_tan_c, sun_up_c);
                let xg = (du_world * x0.grad.x + dv_world * x0.grad.y) * (xl_crater_w * 0.96 * crater_damp * near_crater_calm);
                lunar_n = safe_normalize3(lunar_n - (xg - lunar_n * dot(xg, lunar_n)), lunar_n);
                let x_sun = dot(x0.grad, sun_t_dir);
                let x_rim_hi = (0.09 * x0.rim_m + 0.03 * x0.ej_m) * smoothstep(-0.08, 0.32, -x_sun + 0.08);
                albedo = albedo * (1.0 + clamp(x_rim_hi - 0.035 * x0.bowl_m, -0.06, 0.13) * xl_crater_w * near_crater_calm);
                crater_cav_ao = min(crater_cav_ao, mix(1.0, 0.82, x0.bowl_m * xl_crater_w * near_crater_calm));
                crater_dir_shadow = min(crater_dir_shadow, mix(1.0, x0.dir_shadow, xl_crater_w * near_crater_calm));
            }
            // Octave 1: Macro-meso organic craters (rot 58.0 deg, ~427 m cell, 32-120 m radius) across 350 m -> 42 km.
            let macro_crater_w = macro_w * micro_band_weight(82.0, px_m) * smoothstep(350.0, 1100.0, dist_m) * (1.0 - smoothstep(42000.0, 78000.0, dist_m));
            if (macro_crater_w > 0.002) {
                let cm0 = eval_crater_octave_analytic(uv_m, 5.0, 8.0, vec2<f32>(-13.7, 29.1), 0.27, 32.0, 120.0, sun_t_dir, sun_elev_tan_c, sun_up_c);
                let cmg = (du_world * cm0.grad.x + dv_world * cm0.grad.y) * (macro_crater_w * 0.94 * crater_damp * near_crater_calm);
                lunar_n = safe_normalize3(lunar_n - (cmg - lunar_n * dot(cmg, lunar_n)), lunar_n);
                let cm_sun = dot(cm0.grad, sun_t_dir);
                let cm_rim_hi = (0.09 * cm0.rim_m + 0.03 * cm0.ej_m) * smoothstep(-0.08, 0.32, -cm_sun + 0.08);
                albedo = albedo * (1.0 + clamp(cm_rim_hi - 0.035 * cm0.bowl_m, -0.06, 0.13) * macro_crater_w * near_crater_calm);
                crater_cav_ao = min(crater_cav_ao, mix(1.0, 0.83, cm0.bowl_m * macro_crater_w * near_crater_calm));
                crater_dir_shadow = min(crater_dir_shadow, mix(1.0, cm0.dir_shadow, macro_crater_w * near_crater_calm));
            }
            // Octave 2: Mid-meso organic craters (rot 110.9 deg, ~179 m cell, 14-48 m radius) bridging 220 m -> 24 km.
            let meso_crater_w = macro_w * micro_band_weight(34.0, px_m) * smoothstep(200.0, 750.0, dist_m) * (1.0 - smoothstep(16000.0, 32000.0, dist_m));
            if (meso_crater_w > 0.002) {
                let c0 = eval_crater_octave_analytic(uv_m, -8.0, 21.0, vec2<f32>(7.1, 13.9), 0.28, 14.0, 48.0, sun_t_dir, sun_elev_tan_c, sun_up_c);
                let cg = (du_world * c0.grad.x + dv_world * c0.grad.y) * (meso_crater_w * 0.88 * crater_damp * near_crater_calm);
                lunar_n = safe_normalize3(lunar_n - (cg - lunar_n * dot(cg, lunar_n)), lunar_n);
                let c_sun = dot(c0.grad, sun_t_dir);
                let c_rim_hi = (0.08 * c0.rim_m + 0.025 * c0.ej_m) * smoothstep(-0.08, 0.32, -c_sun + 0.08);
                albedo = albedo * (1.0 + clamp(c_rim_hi - 0.03 * c0.bowl_m, -0.05, 0.11) * meso_crater_w * near_crater_calm);
                crater_cav_ao = min(crater_cav_ao, mix(1.0, 0.85, c0.bowl_m * meso_crater_w * near_crater_calm));
                crater_dir_shadow = min(crater_dir_shadow, mix(1.0, c0.dir_shadow, meso_crater_w * near_crater_calm));
            }
            // Octave 3: Fine-meso organic craters (rot 147.3 deg, ~87 m cell, 6.5-22 m radius) sharpening 250 m -> 14 km.
            let sub_meso_crater_w = macro_w * micro_band_weight(16.0, px_m) * smoothstep(220.0, 850.0, dist_m) * (1.0 - smoothstep(8500.0, 16000.0, dist_m));
            if (sub_meso_crater_w > 0.002) {
                let s0 = eval_crater_octave_analytic(uv_m, -39.0, 25.0, vec2<f32>(-23.4, -17.1), 0.27, 6.5, 22.0, sun_t_dir, sun_elev_tan_c, sun_up_c);
                let sg = (du_world * s0.grad.x + dv_world * s0.grad.y) * (sub_meso_crater_w * 0.80 * crater_damp * near_crater_calm);
                lunar_n = safe_normalize3(lunar_n - (sg - lunar_n * dot(sg, lunar_n)), lunar_n);
                let s_sun = dot(s0.grad, sun_t_dir);
                let s_rim_hi = (0.07 * s0.rim_m + 0.02 * s0.ej_m) * smoothstep(-0.08, 0.32, -s_sun + 0.08);
                albedo = albedo * (1.0 + clamp(s_rim_hi - 0.025 * s0.bowl_m, -0.04, 0.09) * sub_meso_crater_w * near_crater_calm);
                crater_cav_ao = min(crater_cav_ao, mix(1.0, 0.87, s0.bowl_m * sub_meso_crater_w * near_crater_calm));
                crater_dir_shadow = min(crater_dir_shadow, mix(1.0, s0.dir_shadow, sub_meso_crater_w * near_crater_calm * 0.85));
            }

            // 2) C1-smooth analytical normal slope of sparse 5-50 m crater bowls, blended out to 4.8 km.
            let bowl_ring_w = (1.0 - smoothstep(1400.0, 4800.0, dist_m)) * micro_w * micro_band_weight(8.0, px_m);
            if (bowl_ring_w > 0.002) {
                let beps = max(px_m * 0.6, 0.6);
                let bh_e = (eval_step6_crater_bowls_en_smooth(uv_m + vec2<f32>(beps, 0.0)) - eval_step6_crater_bowls_en_smooth(uv_m - vec2<f32>(beps, 0.0))) / (2.0 * beps);
                let bh_n = (eval_step6_crater_bowls_en_smooth(uv_m + vec2<f32>(0.0, beps)) - eval_step6_crater_bowls_en_smooth(uv_m - vec2<f32>(0.0, beps))) / (2.0 * beps);
                let bg = (du_world * bh_e + dv_world * bh_n) * (bowl_ring_w * 0.85 * footprint_damp);
                lunar_n = safe_normalize3(lunar_n - (bg - lunar_n * dot(bg, lunar_n)), lunar_n);
            }
            // True screen-space footprint gradients (no 1.35x under-filtering clamp, so HW 8x anisotropy
            // + mipmaps properly filter foreshortened grazing views without corduroy aliasing).
            let duv_dx_m = duv_dx_pre;
            let duv_dy_m = duv_dy_pre;
            let px_minor = px_min_pre;

            // Near/mid bridge (2.4 m -> ~7 m -> ~11 m -> ~24 m) with restrained amplitude.
            let bridge_w = micro_w * smoothstep(8.0, 24.0, dist_m) * (1.0 - smoothstep(260.0, 820.0, dist_m));
            if (bridge_w > 0.003) {
                let bw24 = micro_band_weight(24.0, px_m);
                let bw11 = micro_band_weight(11.0, px_m);
                let bw7 = micro_band_weight(6.8, px_m);
                let beps_b = max(px_m * 0.9, 0.45);
                let bh = bridge_height(uv_m, bw24, bw11, bw7);
                let bh_e = (bridge_height(uv_m + vec2<f32>(beps_b, 0.0), bw24, bw11, bw7) - bh) / beps_b;
                let bh_n = (bridge_height(uv_m + vec2<f32>(0.0, beps_b), bw24, bw11, bw7) - bh) / beps_b;
                let bg_b = (du_world * bh_e + dv_world * bh_n) * (bridge_w * 0.55 * footprint_damp);
                lunar_n = safe_normalize3(lunar_n - (bg_b - lunar_n * dot(bg_b, lunar_n)), lunar_n);
                albedo = albedo * (1.0 + clamp(bh * 0.03 * bridge_w, -0.03, 0.03));
            }

            // 3) Restrained 4-octave hex-tiled regolith cascade (168 m -> 48 m -> 14 m -> 2.4 m)
            //    paired with isotropic powdery silt noise at close range (kills wavy corduroy).
            let fine_w = micro_band_weight(0.65, px_minor) * (1.0 - smoothstep(140.0, 900.0, dist_m));
            let broad_w = smoothstep(8.0, 36.0, dist_m) * (1.0 - smoothstep(1800.0, 6000.0, dist_m)) * micro_band_weight(9.0, px_minor);
            let ultra_broad_w = macro_w * smoothstep(60.0, 320.0, dist_m) * (1.0 - smoothstep(16000.0, 38000.0, dist_m)) * micro_band_weight(30.0, px_m);
            let macro_s = sample_hex_regolith_layer(uv_m, 14.0, duv_dx_m, duv_dy_m);
            var n_ts = vec3<f32>(macro_s.normal_ts.xy * (0.16 * micro_w), mix(1.0, macro_s.normal_ts.z, micro_w));
            var cav = mix(1.0, macro_s.cavity_ao, micro_w);
            var alb_delta = macro_s.albedo_mod * (0.40 * micro_w);
            var h0_m = macro_s.height * (0.035 * micro_w);

            if (ultra_broad_w > 0.005) {
                let ub_s = sample_hex_regolith_layer(uv_m + vec2<f32>(43.1, -29.7), 168.0, duv_dx_m, duv_dy_m);
                n_ts = safe_normalize3(
                    vec3<f32>(n_ts.xy + ub_s.normal_ts.xy * (0.26 + 0.12 * mid_boost) * ultra_broad_w, n_ts.z * ub_s.normal_ts.z),
                    vec3<f32>(0.0, 0.0, 1.0),
                );
                alb_delta += ub_s.albedo_mod * 0.50 * ultra_broad_w;
            }
            let macro_hex_w = macro_w * smoothstep(380.0, 1400.0, dist_m) * (1.0 - smoothstep(32000.0, 62000.0, dist_m)) * micro_band_weight(85.0, px_m);
            if (macro_hex_w > 0.005) {
                let mh_s = sample_hex_regolith_layer(uv_m + vec2<f32>(-87.3, 61.4), 480.0, duv_dx_m, duv_dy_m);
                n_ts = safe_normalize3(
                    vec3<f32>(n_ts.xy + mh_s.normal_ts.xy * (0.28 + 0.10 * mid_boost) * macro_hex_w, n_ts.z * mh_s.normal_ts.z),
                    vec3<f32>(0.0, 0.0, 1.0),
                );
                alb_delta += mh_s.albedo_mod * 0.55 * macro_hex_w;
            }

            if (broad_w > 0.005) {
                let broad_s = sample_hex_regolith_layer(uv_m + vec2<f32>(-19.3, 11.7), 48.0, duv_dx_m, duv_dy_m);
                n_ts = safe_normalize3(
                    vec3<f32>(n_ts.xy + broad_s.normal_ts.xy * (0.22 + 0.08 * mid_boost) * broad_w, n_ts.z * broad_s.normal_ts.z),
                    vec3<f32>(0.0, 0.0, 1.0),
                );
                alb_delta += broad_s.albedo_mod * 0.36 * broad_w;
            }

            if (fine_w > 0.005) {
                let fine_s = sample_hex_regolith_layer(uv_m + vec2<f32>(3.7, -5.1), 2.4, duv_dx_m, duv_dy_m);
                n_ts = safe_normalize3(
                    vec3<f32>(n_ts.xy + fine_s.normal_ts.xy * 0.11 * fine_w, n_ts.z * fine_s.normal_ts.z),
                    vec3<f32>(0.0, 0.0, 1.0),
                );
                cav = mix(cav, min(cav, fine_s.cavity_ao), 0.22 * fine_w);
                alb_delta += fine_s.albedo_mod * 0.24 * fine_w;
                h0_m += fine_s.height * 0.010 * fine_w;
            }

            // Isotropic powdery grit + gentle micro-pitting at close range (analytical rotated gradient noise,
            // zero finite-difference step strips on DX12 and zero axis-aligned floor() clast squares).
            let silt_w = micro_w * (1.0 - smoothstep(18.0, 70.0, dist_m)) * micro_band_weight(0.35, px_maj_pre);
            if (silt_w > 0.005) {
                // Octave A (31 deg, ~0.29 m) + Octave B (73 deg, ~0.10 m) + Octave C (127 deg, ~0.048 m)
                let c1 = 0.8571673; let s1 = 0.5150381;
                let p1 = vec2<f32>(uv_m.x * c1 - uv_m.y * s1, uv_m.x * s1 + uv_m.y * c1) * 3.4;
                let n1 = gnoise2_grad(p1);
                let g1 = vec2<f32>(n1.y * c1 + n1.z * s1, -n1.y * s1 + n1.z * c1) * 3.4;

                let c2 = 0.2923717; let s2 = 0.9563048;
                let p2 = vec2<f32>(uv_m.x * c2 - uv_m.y * s2, uv_m.x * s2 + uv_m.y * c2) * 9.86 + vec2<f32>(13.1, -9.4);
                let n2 = gnoise2_grad(p2);
                let g2 = vec2<f32>(n2.y * c2 + n2.z * s2, -n2.y * s2 + n2.z * c2) * 9.86;

                let c3 = -0.6018150; let s3 = 0.7986355;
                let p3 = vec2<f32>(uv_m.x * c3 - uv_m.y * s3, uv_m.x * s3 + uv_m.y * c3) * 20.74 + vec2<f32>(-4.2, 8.7);
                let n3 = gnoise2_grad(p3);
                let g3 = vec2<f32>(n3.y * c3 + n3.z * s3, -n3.y * s3 + n3.z * c3) * 20.74;

                // Chain-rule gradient in uv_m space (scaled to match prior ~0.095/3.4 amplitude)
                let sg2 = (g1 * 0.55 + g2 * 0.30 + g3 * 0.15) * 0.294;
                n_ts = safe_normalize3(vec3<f32>(n_ts.xy - sg2 * (0.095 * silt_w), n_ts.z), vec3<f32>(0.0, 0.0, 1.0));
                // Sparse tiny round clast/pebble flecks in rotated jittered 0.14 m cells (zero square checkerboard).
                let fc_uv = vec2<f32>(uv_m.x * c1 - uv_m.y * s1, uv_m.x * s1 + uv_m.y * c1) * 7.1;
                let fc_cell = floor(fc_uv);
                let fc_f = fc_uv - fc_cell;
                let fc_jx = 0.22 + 0.56 * hash31_micro(vec3<f32>(fc_cell, 2.3));
                let fc_jy = 0.22 + 0.56 * hash31_micro(vec3<f32>(fc_cell, 6.1));
                let fc_dot = 1.0 - smoothstep(0.08, 0.26, length(fc_f - vec2<f32>(fc_jx, fc_jy)));
                let clast = hash31_micro(vec3<f32>(fc_cell, 5.3));
                alb_delta += select(0.0, (clast - 0.72) * 0.32, clast > 0.80) * fc_dot * silt_w;
            }

            // Lateral / mid-range isotropic regolith grit (rotated analytical 2D gradient noise, ~1.6 m & ~0.55 m).
            let grit_w = micro_w * smoothstep(4.0, 16.0, dist_m) * (1.0 - smoothstep(320.0, 800.0, dist_m));
            if (grit_w > 0.005) {
                let g1_band = micro_band_weight(1.6, px_maj_pre);
                let g2_band = micro_band_weight(0.55, px_maj_pre);
                let cg1 = 0.7986355; let sg1 = 0.6018150; // 37 deg
                let gp1 = vec2<f32>(uv_m.x * cg1 - uv_m.y * sg1, uv_m.x * sg1 + uv_m.y * cg1) / 1.6;
                let gn1 = gnoise2_grad(gp1);
                let gg1 = vec2<f32>(gn1.y * cg1 + gn1.z * sg1, -gn1.y * sg1 + gn1.z * cg1) / 1.6;

                let cg2 = -0.3583679; let sg2r = 0.9335804; // 111 deg
                let gp2 = vec2<f32>(uv_m.x * cg2 - uv_m.y * sg2r, uv_m.x * sg2r + uv_m.y * cg2) / 0.55 + vec2<f32>(5.2, 1.3);
                let gn2 = gnoise2_grad(gp2);
                let gg2 = vec2<f32>(gn2.y * cg2 + gn2.z * sg2r, -gn2.y * sg2r + gn2.z * cg2) / 0.55;

                let gh0 = gn1.x * 0.62 + gn2.x * 0.38 * g2_band;
                let gg = gg1 * 0.62 + gg2 * (0.38 * g2_band);
                let gw = grit_w * g1_band;
                n_ts = safe_normalize3(vec3<f32>(n_ts.xy - gg * (0.24 * gw), n_ts.z), vec3<f32>(0.0, 0.0, 1.0));
                alb_delta += gh0 * 0.18 * gw;
                // Sparse small round clasts / pits inside rotated jittered ~0.9 m cells (zero square grid).
                let c_uv = vec2<f32>(uv_m.x * cg1 - uv_m.y * sg1, uv_m.x * sg1 + uv_m.y * cg1) / 0.9;
                let cell = floor(c_uv);
                let cf = c_uv - cell;
                let jx = 0.22 + 0.56 * hash31_micro(vec3<f32>(cell, 1.7));
                let jy = 0.22 + 0.56 * hash31_micro(vec3<f32>(cell, 4.3));
                let d_dot = length(cf - vec2<f32>(jx, jy));
                let dot_w = 1.0 - smoothstep(0.06, 0.24, d_dot);
                let ch = hash31_micro(vec3<f32>(cell, 7.9));
                let pit = hash31_micro(vec3<f32>(cell, 3.1));
                alb_delta += (select(0.0, 0.26, ch > 0.82) - select(0.0, 0.22, pit < 0.14)) * dot_w * gw * micro_band_weight(0.45, px_maj_pre);
            }

            // Strong Toksvig-style grazing normal variance damping (powdery regolith, zero corduroy).
            // Grazing views keep most micro/meso normal contrast (floor 0.62 instead of 0.18):
            // the old floor flattened lateral terrain past the collar seam into featureless clay.
            let graze_view_w = smoothstep(0.04, 0.40, max(dot(geom_n, view_dir), 0.0));
            let sun_graze_w = smoothstep(-0.02, 0.32, dot(lunar_n, sun));
            // Close-range tactile relief boost (< 55 m dist & < 60 m alt) so cutoff/settled/closeup
            // regolith looks deeply dusty & sculpted while keeping footprint_damp active in live descent.
            let cam_alt_t = max(length(frame.camera_pos_world_f32) - MOON_RADIUS_M, 0.0);
            let close_tactile_w = (1.0 - smoothstep(18.0, 55.0, dist_m)) * (1.0 - smoothstep(15.0, 60.0, cam_alt_t));
            let tactile_boost = mix(1.0, 1.50, close_tactile_w);
            // Phase 13: at low altitude looking toward the horizon, keep far-field (150-900 m)
            // grazing micro/meso normal contrast alive so the plain past the boulder bubble
            // does not read as a featureless sheet (vacuum sky stays pitch-black; no fog).
            let far_grazing_w = smoothstep(120.0, 220.0, dist_m) * (1.0 - smoothstep(950.0, 1400.0, dist_m))
                * (1.0 - smoothstep(25.0, 80.0, cam_alt_t)) * (1.0 - graze_view_w);
            let far_relief_boost = mix(1.0, 1.28, far_grazing_w);
            let bump_att = mix(0.62, 1.0, graze_view_w) * mix(0.55, 1.0, sun_graze_w) * footprint_damp * tactile_boost * far_relief_boost;
            let n_ts_att = safe_normalize3(vec3<f32>(n_ts.xy * bump_att, max(n_ts.z, 0.18)), vec3<f32>(0.0, 0.0, 1.0));
            let micro_n_world = safe_normalize3(
                du_world * n_ts_att.x + dv_world * n_ts_att.y + lunar_n * max(n_ts_att.z, 0.18),
                lunar_n,
            );
            let detail_blend_w = max(micro_w, macro_w * 0.72);
            lunar_n = safe_normalize3(mix(lunar_n, micro_n_world, detail_blend_w), lunar_n);
            micro_cavity_ao = mix(1.0, clamp(cav, mix(0.90, 0.74, close_tactile_w), 1.0), mix(0.42, 0.78, close_tactile_w) * micro_w) * crater_cav_ao;
            let alb_mod = 1.0 + clamp(alb_delta * detail_blend_w * mix(1.0, 1.25, close_tactile_w), -0.16, 0.16);
            albedo = albedo * alb_mod;

            let march_w = (1.0 - smoothstep(85.0, 320.0, dist_m)) * micro_w;
            let sun_up = dot(sun, up_m);
            let march_graze_w = march_w * graze_view_w;
            if (march_graze_w > 0.002 && sun_up > 0.02) {
                let sun_t = vec2<f32>(dot(sun, tang_e), dot(sun, tang_n));
                let sun_horiz = max(length(sun_t), 1e-4);
                let sun_elev_tan = sun_up / sun_horiz;
                micro_shadow = eval_micro_shadow_hex(uv_m, h0_m, px_m, fine_w, sun_t, sun_elev_tan, march_graze_w);
            }
            micro_shadow = micro_shadow * crater_dir_shadow;

            // Step 9b: Organic domain-warped irregular radial scour footprint + footpad depression rims.
            // Completely replaces the painted straight-spoke pinwheel; strictly inactive when scour/foot == 0.
            let scour_s = frame.csm_vfx_flags.y;
            let foot_s = frame.csm_vfx_flags.z;
            if (scour_s > 0.001 || foot_s > 0.001) {
                let d_imp = in.cam_rel - frame.vfx_origin_cam.xyz;
                let imp_e = dot(d_imp, tang_e);
                let imp_n = dot(d_imp, tang_n);
                let p_imp = vec2<f32>(imp_e, imp_n);
                let r_imp = length(p_imp);
                if (scour_s > 0.001) {
                    let scour_r = max(frame.vfx_origin_cam.w, 2.5);
                    // Organic domain-warped fBm elongated softly along radial flow (ZERO geometric spokes).
                    let warp = vec2<f32>(
                        vnoise2(p_imp * 0.35 + vec2<f32>(4.1, -2.7)),
                        vnoise2(p_imp * 0.35 + vec2<f32>(-8.3, 6.2)),
                    ) * 1.45;
                    let pw = p_imp + warp;
                    let rw = length(pw);
                    let u_rad = pw / max(rw, 0.25);
                    // Anisotropic noise stretched radially (low radial freq, organic tangential variation)
                    let blotch = 0.5 + 0.5 * vnoise2(u_rad * 2.2 + pw * 0.18);
                    let fine_sweep = 0.5 + 0.5 * vnoise2(u_rad * 5.5 + pw * 0.42);
                    let inner_ring = (1.0 - smoothstep(0.4, scour_r * 0.55, rw)) * (0.55 + 0.45 * blotch);
                    let outer_sweep = smoothstep(scour_r * 0.25, scour_r * 0.65, rw) * (1.0 - smoothstep(scour_r * 0.65, scour_r * 1.35, rw)) * fine_sweep;
                    // Subtle compacted/darkened core + faintly brightened disturbed dust annulus
                    let sc_mod = 1.0 - 0.18 * inner_ring * scour_s + 0.05 * outer_sweep * scour_s;
                    albedo = albedo * sc_mod;
                    micro_cavity_ao = micro_cavity_ao * (1.0 - 0.08 * inner_ring * scour_s);
                }
                if (foot_s > 0.001 && r_imp < 3.5) {
                    // 6 Nova-C hexagonal footpad contact depressions (matched to glTF mesh, r ≈ 2.01 m)
                    var pads = array<vec2<f32>, 6>(
                        vec2<f32>( 2.0125,  0.0319),
                        vec2<f32>( 1.0058,  1.7745),
                        vec2<f32>(-1.0067,  1.7739),
                        vec2<f32>(-2.0125,  0.0308),
                        vec2<f32>(-1.0058, -1.7118),
                        vec2<f32>( 1.0067, -1.7112),
                    );
                    for (var pi = 0; pi < 6; pi++) {
                        let dp = vec2<f32>(imp_e, imp_n) - pads[pi];
                        let rp = length(dp);
                        if (rp < 0.50) {
                            // Irregular radial dust disturbance (kills clean water-ripple rings).
                            let ang = atan2(dp.y, dp.x);
                            let irreg = 0.04 * sin(ang * 3.0 + f32(pi) * 1.7)
                                + 0.025 * sin(ang * 7.0 - f32(pi) * 0.9)
                                + 0.02 * (hash31_micro(vec3<f32>(dp.x * 18.0, dp.y * 18.0, f32(pi) * 3.1)) - 0.5);
                            let rp_i = max(rp + irreg, 0.0);
                            let bowl = 1.0 - smoothstep(0.06, 0.30, rp_i);
                            // Soft blotchy apron instead of a concentric rim ring.
                            let apron = smoothstep(0.12, 0.34, rp_i) * (1.0 - smoothstep(0.34, 0.52, rp_i));
                            let blotch = 0.55 + 0.45 * hash31_micro(vec3<f32>(dp.x * 9.0, dp.y * 9.0, 2.3 + f32(pi)));
                            // Bekker-Wong regolith sinkage depression + subtle displaced dust berm outside settled pad rim (r_pad=0.235 m).
                            let berm_r = smoothstep(0.26, 0.33, rp_i) * (1.0 - smoothstep(0.33, 0.48, rp_i));
                            let berm_slope = (smoothstep(0.24, 0.32, rp_i) - smoothstep(0.33, 0.48, rp_i)) * (0.65 + 0.35 * blotch);
                            let dp_hat = dp / max(rp, 1e-4);
                            let berm_n = (tang_e * dp_hat.x + tang_n * dp_hat.y) * (0.13 * berm_slope * foot_s);
                            lunar_n = safe_normalize3(lunar_n + berm_n, lunar_n);
                            // Tight under-sole contact occlusion spanning true hexagonal dish radius (r_pad=0.235 m -> 1.0..1.25x r_pad)
                            // Uses unwarped rp inside dish footprint so sun-facing rim (pad_4) never loses contact occlusion.
                            let lip_ao = 1.0 - smoothstep(0.195, 0.295, rp);
                            albedo = albedo * max(1.0 - 0.72 * lip_ao * foot_s - 0.16 * bowl * foot_s - 0.07 * apron * blotch * foot_s + 0.04 * berm_r * blotch * foot_s, 0.10);
                            micro_cavity_ao = micro_cavity_ao * max(1.0 - 0.72 * lip_ao * foot_s - 0.18 * bowl * foot_s - 0.08 * berm_r * foot_s, 0.10);
                        }
                    }
                }
            }
            // Phase 8 dynamic impact crater bowl slope normal + overturned-regolith & asymmetric ray decal.
            // Strictly inactive whenever crash_crater_center_cam.w == 0 (zero effect on intact flight / llo).
            if (frame.crash_crater_center_cam.w > 0.5 && frame.crash_crater_params.x > 0.05) {
                let cr_r = frame.crash_crater_params.x;
                let cr_depth = frame.crash_crater_params.y;
                let cr_rim = frame.crash_crater_params.z;
                let cr_scorch = frame.crash_crater_params.w;
                let d_cr = in.cam_rel - frame.crash_crater_center_cam.xyz;
                let cr_t = d_cr - up_m * dot(d_cr, up_m);
                let r_cr = length(cr_t);
                let u_cr = r_cr / cr_r;
                if (u_cr < 3.6) {
                    let rad_dir = cr_t / max(r_cr, 1e-4);
                    // Exact derivative dh/dr of crater bowl + raised ejecta rim for crisp sunlit wall shading.
                    var dh_dr = 0.0;
                    if (u_cr < 0.995 && u_cr > 0.01) {
                        dh_dr += (cr_depth / cr_r) * 3.10 * u_cr * pow(max(1.0 - u_cr * u_cr, 1e-4), 0.55);
                    }
                    let rim_d = (u_cr - 1.06) / 0.42;
                    dh_dr += -(2.0 * rim_d / (0.42 * cr_r)) * cr_rim * exp(-rim_d * rim_d);
                    // Add rocky/hummocky rim micro-roughness so the crater rim looks geological, not smooth plastic.
                    let az = atan2(dot(rad_dir, tang_n), dot(rad_dir, tang_e));
                    let hummock = 0.5 + 0.5 * vnoise2(vec2<f32>(az * 4.5, u_cr * 3.2) + vec2<f32>(2.1, -1.7));
                    let cr_n = safe_normalize3(lunar_n - rad_dir * (dh_dr * (0.85 + 0.35 * hummock)), lunar_n);
                    let slope_w = 1.0 - smoothstep(2.1, 2.7, u_cr);
                    lunar_n = safe_normalize3(mix(lunar_n, cr_n, slope_w), lunar_n);

                    // Downrange oblique impact ray alignment (vel_dir_mci projected to tangent plane).
                    let vdir_t = safe_normalize3(frame.crash_crater_dir.xyz - up_m * dot(frame.crash_crater_dir.xyz, up_m), tang_e);
                    let downrange = clamp(dot(rad_dir, vdir_t), -1.0, 1.0);
                    let asym = frame.crash_crater_dir.w;
                    let dir_bias = 1.0 + asym * (0.65 * max(downrange, 0.0) - 0.32 * max(-downrange, 0.0));

                    // Crisp dark charred central bowl + overturned dark fresh regolith ejecta rays.
                    let bowl_mask = 1.0 - smoothstep(0.15, 1.02, u_cr);
                    let rim_mask = smoothstep(0.75, 1.08, u_cr) * (1.0 - smoothstep(1.10, 1.75, u_cr));
                    let ray_n1 = 0.5 + 0.5 * vnoise2(vec2<f32>(az * 9.0, u_cr * 0.65) + vec2<f32>(5.3, -3.1));
                    let ray_n2 = 0.5 + 0.5 * vnoise2(vec2<f32>(az * 17.0, u_cr * 1.10) + vec2<f32>(-4.7, 8.2));
                    let ray_streaks = pow(clamp(ray_n1 * 0.65 + ray_n2 * 0.35, 0.0, 1.0), 1.65);
                    let ray_env = smoothstep(0.65, 1.12, u_cr) * (1.0 - smoothstep(1.35, 3.45 * dir_bias, u_cr));
                    let ejecta_rays = ray_streaks * ray_env * dir_bias;

                    let darken = (0.48 * bowl_mask + 0.24 * rim_mask * (0.6 + 0.4 * hummock) + 0.26 * ejecta_rays) * cr_scorch;
                    albedo = albedo * clamp(1.0 - darken, 0.34, 1.0);
                    micro_cavity_ao = micro_cavity_ao * clamp(1.0 - 0.34 * bowl_mask * cr_scorch, 0.52, 1.0);
                }
            }
        }

        // Step 8c: Stucco ridged-value-noise meso-relief removed (caused axis-aligned C0 creases on 12 km slopes).
    }

    // Phase 4F Run 2: 4-octave stochastic rotated hexagonal sampling of baked multi-scale
    // geological detail textures (Highland / Mare / Talus) + Toksvig stability + directional micro-shadows.
    // Strictly inactive when geo.params0.x < 0.5 (legacy 100 km LLO parity).
    var geo_micro_shadow = 1.0;
    var geo_cavity_ao = 1.0;
    if (geo.params0.x > 0.5 && geo.params0.y > 0.01 && mode < 1.5 && material._plume_pad > 0.5) {
        let world_g = in.cam_rel + frame.camera_pos_world_f32;
        let up_g = safe_normalize3(world_g, geom_n);
        let cam_alt_g2 = max(length(frame.camera_pos_world_f32) - MOON_RADIUS_M, 0.0);
        // Dominant-axis seamless tangent coordinates for orbital scales (>= 40 km) and exact
        // Jacobian uv_m for local/descent scales (< 40 km) — zero polar pinch, zero seams.
        let use_local_uv = cam_alt_g2 < 45000.0 && dist_m < 95000.0;
        var g_du: vec3<f32>;
        var g_dv: vec3<f32>;
        var g_uv_m: vec2<f32>;
        if (use_local_uv) {
            let east_g = safe_normalize3(vec3<f32>(-up_g.z, 0.0, up_g.x), vec3<f32>(1.0, 0.0, 0.0));
            let north_g = safe_normalize3(cross(east_g, up_g), vec3<f32>(0.0, 1.0, 0.0));
            g_du = safe_normalize3(frame.global_detail_du.xyz - up_g * dot(frame.global_detail_du.xyz, up_g), east_g);
            g_dv = safe_normalize3(frame.global_detail_dv.xyz - up_g * dot(frame.global_detail_dv.xyz, up_g), north_g);
            g_uv_m = frame.global_detail_origin.xy + vec2<f32>(
                dot(in.cam_rel, frame.global_detail_du.xyz),
                dot(in.cam_rel, frame.global_detail_dv.xyz),
            );
        } else {
            // Smooth spherical octahedral/dominant-face tangent projection in world meters.
            let ax = abs(up_g.x);
            let ay = abs(up_g.y);
            let az = abs(up_g.z);
            if (ay >= ax && ay >= az) {
                g_du = safe_normalize3(vec3<f32>(1.0, 0.0, 0.0) - up_g * up_g.x, vec3<f32>(1.0, 0.0, 0.0));
                g_dv = safe_normalize3(cross(up_g, g_du), vec3<f32>(0.0, 0.0, 1.0));
                g_uv_m = vec2<f32>(world_g.x, world_g.z);
            } else if (ax >= ay && ax >= az) {
                g_du = safe_normalize3(vec3<f32>(0.0, 0.0, 1.0) - up_g * up_g.z, vec3<f32>(0.0, 0.0, 1.0));
                g_dv = safe_normalize3(cross(up_g, g_du), vec3<f32>(0.0, 1.0, 0.0));
                g_uv_m = vec2<f32>(world_g.z, world_g.y);
            } else {
                g_du = safe_normalize3(vec3<f32>(1.0, 0.0, 0.0) - up_g * up_g.x, vec3<f32>(1.0, 0.0, 0.0));
                g_dv = safe_normalize3(cross(up_g, g_du), vec3<f32>(0.0, 1.0, 0.0));
                g_uv_m = vec2<f32>(world_g.x, world_g.y);
            }
        }
        let g_duv_dx = vec2<f32>(dot(ddx_cam_rel, g_du), dot(ddx_cam_rel, g_dv));
        let g_duv_dy = vec2<f32>(dot(ddy_cam_rel, g_du), dot(ddy_cam_rel, g_dv));
        let px_g_m = max(min(length(g_duv_dx), length(g_duv_dy)), max(dist_m * 0.00075, 0.01));

        // Geological blend weights: mare-vs-highland albedo, slope-gated talus/scree, convex/concave curvature.
        let alb_lum_g = dot(albedo, vec3<f32>(0.2126, 0.7152, 0.0722));
        let mare_w = 1.0 - smoothstep(0.068, 0.132, alb_lum_g);
        let slope_g = length(up_g - lunar_n * dot(up_g, lunar_n));
        let curv_g = clamp(dot(geom_n - lunar_n, up_g) * 3.0, -0.4, 0.4);
        // Strictly slope-gated so flat plains and mid-slopes NEVER show steep talus scree.
        let talus_w = smoothstep(0.22, 0.50, slope_g) * (1.0 - smoothstep(140000.0, 420000.0, dist_m));
        let mip_scale = exp2(geo.params0.w);
        let det_str = geo.params0.y;

        // 4 nested world-space octaves (~24 km, ~2.8 km, ~280 m, ~22 m).
        let w_oct0 = smoothstep(4500.0, 18000.0, dist_m) * (1.0 - smoothstep(1800000.0, 4200000.0, dist_m));
        let w_oct1 = smoothstep(320.0, 1600.0, dist_m) * (1.0 - smoothstep(260000.0, 680000.0, dist_m));
        let w_oct2 = smoothstep(35.0, 220.0, dist_m) * (1.0 - smoothstep(32000.0, 88000.0, dist_m));
        let w_oct3 = (1.0 - smoothstep(2800.0, 9500.0, dist_m)) * micro_band_weight(1.8, px_g_m);

        var acc_n = vec2<f32>(0.0, 0.0);
        var acc_alb = 0.0;
        var acc_ao = 0.0;
        var acc_toksvig = 0.0;
        var acc_w = 0.0;
        var dom_h = 0.5;
        var dom_tile = 2800.0;
        var dom_relief = 6.5;
        var dom_w = 0.0;

        if (w_oct0 > 0.01) {
            let s0 = sample_geo_blended_octave(g_uv_m, 24000.0, g_duv_dx, g_duv_dy, mare_w, talus_w * 0.35, mip_scale);
            let k = w_oct0 * 0.56;
            acc_n += s0.n_xy * k;
            acc_alb += s0.albedo_mod * k * 0.62;
            acc_ao += s0.cavity_ao * k;
            acc_toksvig += s0.toksvig_rough * k;
            acc_w += k;
            if (k > dom_w) { dom_w = k; dom_h = s0.height; dom_tile = 24000.0; dom_relief = 30.0; }
        }
        if (w_oct1 > 0.01) {
            let s1 = sample_geo_blended_octave(g_uv_m + vec2<f32>(713.0, -419.0), 2800.0, g_duv_dx, g_duv_dy, mare_w, talus_w * 0.65, mip_scale);
            let k = w_oct1 * 0.70;
            acc_n += s1.n_xy * k;
            acc_alb += s1.albedo_mod * k * 0.72;
            acc_ao += s1.cavity_ao * k;
            acc_toksvig += s1.toksvig_rough * k;
            acc_w += k;
            if (k > dom_w) { dom_w = k; dom_h = s1.height; dom_tile = 2800.0; dom_relief = 8.0; }
        }
        if (w_oct2 > 0.01) {
            let s2 = sample_geo_blended_octave(g_uv_m + vec2<f32>(-193.0, 277.0), 280.0, g_duv_dx, g_duv_dy, mare_w, talus_w * 0.80, mip_scale);
            let k = w_oct2 * 0.64;
            acc_n += s2.n_xy * k;
            acc_alb += s2.albedo_mod * k * 0.68;
            acc_ao += s2.cavity_ao * k;
            acc_toksvig += s2.toksvig_rough * k;
            acc_w += k;
            if (k > dom_w) { dom_w = k; dom_h = s2.height; dom_tile = 280.0; dom_relief = 2.4; }
        }
        if (w_oct3 > 0.01) {
            let s3 = sample_geo_blended_octave(g_uv_m + vec2<f32>(37.0, -53.0), 22.0, g_duv_dx, g_duv_dy, mare_w, talus_w * 0.80, mip_scale);
            let k = w_oct3 * 0.50;
            acc_n += s3.n_xy * k;
            acc_alb += s3.albedo_mod * k * 0.55;
            acc_ao += s3.cavity_ao * k;
            acc_toksvig += s3.toksvig_rough * k;
            acc_w += k;
            if (k > dom_w) { dom_w = k; dom_h = s3.height; dom_tile = 22.0; dom_relief = 0.45; }
        }

        if (acc_w > 0.005) {
            let avg_toksvig = acc_toksvig / acc_w;
            let avg_ao = acc_ao / acc_w;
            // Toksvig variance stabilization: gently damp high-frequency tangent perturbation on foreshortened
            // horizons while keeping crisp oblique silhouette texture shimmer-free.
            let toksvig_damp = clamp(1.0 - avg_toksvig * 0.42, 0.48, 1.0);
            let rim_boost = 1.0 + clamp(curv_g * 0.32, -0.12, 0.18);
            // Attenuate perturbation slightly on steep grazing ridges to avoid diagonal comb striping.
            let steep_calm = 1.0 - 0.30 * smoothstep(0.26, 0.55, slope_g);
            let n_xy_eff = acc_n * (0.48 * det_str * toksvig_damp * rim_boost * steep_calm / max(acc_w, 0.65));
            let n_tang = g_du * n_xy_eff.x + g_dv * n_xy_eff.y;
            let n_proj = n_tang - lunar_n * dot(n_tang, lunar_n);
            lunar_n = safe_normalize3(lunar_n + n_proj, lunar_n);
            albedo = albedo * (1.0 + clamp(acc_alb * det_str * 0.62 / max(acc_w, 0.65), -0.14, 0.14));
            geo_cavity_ao = mix(1.0, clamp(avg_ao, 0.76, 1.0), det_str * 0.55);

            // Directional micro-shadowing along tangent-projected L_sun over dominant octave heightmap.
            let steps_i = i32(geo.params0.z + 0.5);
            let sun_up_g = dot(sun, up_g);
            if (steps_i > 0 && sun_up_g > 0.015 && dom_w > 0.05) {
                let sun_t_g = vec2<f32>(dot(sun, g_du), dot(sun, g_dv));
                let sun_h_g = max(length(sun_t_g), 1e-4);
                let sun_dir_g = sun_t_g / sun_h_g;
                let sun_tan_g = sun_up_g / sun_h_g;
                let dom_layer = select(0, 1, mare_w > 0.55);
                let ms_raw = eval_geo_detail_micro_shadow(
                    g_uv_m,
                    dom_tile,
                    dom_h,
                    dom_relief,
                    px_g_m,
                    sun_dir_g,
                    sun_tan_g,
                    dom_layer,
                    steps_i,
                );
                geo_micro_shadow = mix(1.0, ms_raw, clamp(dom_w * det_str * 0.72, 0.0, 0.75));
            }
        }
        micro_shadow = micro_shadow * geo_micro_shadow;
        micro_cavity_ao = micro_cavity_ao * geo_cavity_ao;
    }

    // Grazing-horizon guard (t190): when the shading normal turns away from the
    // view (dot(N, V) < 0.02), blend it toward smooth up so the horizon does not
    // go black. Only on the height-tile path (local_n_half_deg > 0).
    if (frame.local_n_half_deg > 0.5 && mode < 1.5) {
        let cam_alt_g = max(length(frame.camera_pos_world_f32) - MOON_RADIUS_M, 0.0);
        let ndv = dot(lunar_n, view_dir);
        if (cam_alt_g >= 60000.0) {
            // Keep 100 km LLO bit-identical.
            if (ndv < 0.02) {
                let wp_g = in.cam_rel + frame.camera_pos_world_f32;
                let up_g = normalize(wp_g);
                let w_g = clamp((0.02 - ndv) / 0.02, 0.0, 1.0);
                lunar_n = normalize(mix(lunar_n, up_g, w_g));
            }
        } else if (ndv < 0.10) {
            // Smooth tilt toward view_dir preserves sunlit slope azimuth (eliminates
            // sharp flat-grey rim specks on alt_8.5km / alt_4.0km & slope puddles).
            let push = max(0.04 - ndv, 0.0) * smoothstep(0.10, -0.02, ndv);
            lunar_n = safe_normalize3(lunar_n + view_dir * push, lunar_n);
        }
    }

    // Diagnostic: coverage (NOVA_DIAG_TERMS=5). Every terrain fragment writes magenta.
    if (frame.diag_wireframe > 4.5 && frame.diag_wireframe < 5.5 && mode < 1.5) {
        return vec4<f32>(1.0, 0.0, 1.0, 1.0);
    }
    // Diagnostic: unencoded terms (NOVA_DIAG_TERMS=6): R=N.L, G=N.V, B=shadow, raw [0,1] mapping of dots without 0.5 bias: store saturate.
    if (frame.diag_wireframe > 5.5 && frame.diag_wireframe < 6.5 && mode < 1.5) {
        return vec4<f32>(saturate(dot(lunar_n, sun)), saturate(dot(lunar_n, view_dir)), sample_shadow(in.cam_rel, max(dot(lunar_n, sun), 0.0)), 1.0);
    }

    // Diagnostic 7 (t196): shaded-path NaN / negative / alpha flags, evaluated before the return.
    // R = any NaN in lit or tonemapped colour, G = any negative lit component,
    // B = shaded output alpha (tex.a). Terrain only.
    if (frame.diag_wireframe > 6.5 && frame.diag_wireframe < 7.5 && mode < 1.5) {
        let lit_d = lit_lunar(albedo, lunar_n, sun, view_dir, in.cam_rel);
        let col_d = tonemap_filmic(lit_d * frame.exposure);
        let nan_any = !(is_finite_vec3(lit_d) && is_finite_vec3(col_d) && is_finite_f32(tex.a) && is_finite_vec3(albedo) && is_finite_vec3(lunar_n));
        let neg_any = lit_d.r < 0.0 || lit_d.g < 0.0 || lit_d.b < 0.0 || col_d.r < 0.0 || col_d.g < 0.0 || col_d.b < 0.0;
        return vec4<f32>(select(0.0, 1.0, nan_any), select(0.0, 1.0, neg_any), tex.a, 1.0);
    }
    // Diagnostic 8 (t196): shaded colour with output alpha forced to 1 (tests alpha blending).
    if (frame.diag_wireframe > 7.5 && frame.diag_wireframe < 8.5 && mode < 1.5) {
        let lit_o = lit_lunar(albedo, lunar_n, sun, view_dir, in.cam_rel);
        return vec4<f32>(tonemap_filmic(lit_o * frame.exposure), 1.0);
    }
    // Diagnostic 9 (t196): linear HDR lit colour x4, alpha 1 (before tonemap).
    if (frame.diag_wireframe > 8.5 && frame.diag_wireframe < 9.5 && mode < 1.5) {
        let lit_h = lit_lunar(albedo, lunar_n, sun, view_dir, in.cam_rel);
        return vec4<f32>(saturate(lit_h * 4.0), 1.0);
    }
    // Diagnostic 10 (t196): albedo as sampled (site atlas), alpha 1.
    if (frame.diag_wireframe > 9.5 && mode < 1.5) {
        return vec4<f32>(albedo, 1.0);
    }

    // Diagnostic 11 (t199): split non-finite sources. R = albedo not finite, G = lunar_n not finite,
    // B = lit not finite while albedo and lunar_n are finite. Alpha 1.
    if (frame.diag_wireframe > 10.5 && frame.diag_wireframe < 11.5 && mode < 1.5) {
        let lit_s = lit_lunar(albedo, lunar_n, sun, view_dir, in.cam_rel);
        let a_bad = !is_finite_vec3(albedo);
        let n_bad = !is_finite_vec3(lunar_n);
        let l_bad = !is_finite_vec3(lit_s) && !a_bad && !n_bad;
        return vec4<f32>(select(0.0, 1.0, a_bad), select(0.0, 1.0, n_bad), select(0.0, 1.0, l_bad), 1.0);
    }
    // Diagnostic 12 (t199): split more. R = tex.a not finite, G = view_dir or sun not finite,
    // B = raw tex.rgb not finite. Alpha 1.
    if (frame.diag_wireframe > 11.5 && mode < 1.5) {
        return vec4<f32>(select(0.0, 1.0, !is_finite_f32(tex.a)), select(0.0, 1.0, !(is_finite_vec3(view_dir) && is_finite_vec3(sun) && is_finite_vec3(in.cam_rel))), select(0.0, 1.0, !is_finite_vec3(tex.rgb)), 1.0);
    }

    // Diagnostic: post-normal lighting terms (NOVA_DIAG_TERMS=3).
    // R = N.L, G = N.V, B = shadow factor, A = albedo luminance. Raw, no tonemap.
    if (frame.diag_wireframe > 2.5 && frame.diag_wireframe < 3.5 && mode < 1.5) {
        let ndl = dot(lunar_n, sun);
        let ndv2 = dot(lunar_n, view_dir);
        let sh = sample_shadow(in.cam_rel, max(ndl, 0.0));
        let alb = dot(albedo, vec3<f32>(0.2126, 0.7152, 0.0722));
        return vec4<f32>(ndl * 0.5 + 0.5, ndv2 * 0.5 + 0.5, sh, alb);
    }
    // Diagnostic: geometric terms (NOVA_DIAG_TERMS=4).
    // R = geom face normal . V, G = up . V, B = geom face normal . L, A = final lit luminance proxy.
    if (frame.diag_wireframe > 3.5 && mode < 1.5) {
        var nf = normalize(cross(ddx_cam_rel, ddy_cam_rel));
        if (dot(nf, view_dir) < 0.0) { nf = -nf; }
        let wp = in.cam_rel + frame.camera_pos_world_f32;
        let up = normalize(wp);
        let lit = lit_lunar(albedo, lunar_n, sun, view_dir, in.cam_rel);
        let lum = dot(lit, vec3<f32>(0.2126, 0.7152, 0.0722));
        return vec4<f32>(dot(nf, view_dir) * 0.5 + 0.5, dot(up, view_dir) * 0.5 + 0.5, dot(nf, sun) * 0.5 + 0.5, clamp(lum, 0.0, 1.0));
    }

    // Diagnostic: interpolated vertex normal readback (NOVA_DIAG_VERTEX_NORMAL=1).
    // Outputs geom_n (= in.normal after finite/normalize guard) as color = n*0.5+0.5.
    // Does not sample equirect DEM normal_tex — this is the mesh attribute only.
    if (frame.diag_wireframe > 1.5 && mode < 1.5) {
        return vec4<f32>(geom_n * 0.5 + 0.5, 1.0);
    }

    // Diagnostic: triangle-density / LOD overlay (NOVA_DIAG_WIREFRAME=1).
    // Colours by screen-space footprint (coarse rings read warmer) and darkens
    // edges where geometric normal differs from shading normal.
    if (frame.diag_wireframe > 0.5 && frame.diag_wireframe < 1.5 && mode < 1.5) {
        let fw = fw_cam_rel;
        let tri_m = length(fw);
        let lod_t = saturate(log2(max(tri_m, 1.0)) / 8.0);
        let lod_rgb = mix(vec3<f32>(0.15, 0.55, 1.0), vec3<f32>(1.0, 0.35, 0.08), lod_t);
        let n_geo = normalize(cross(ddx_cam_rel, ddy_cam_rel));
        let facet = saturate(1.0 - max(dot(n_geo, lunar_n), 0.0));
        albedo = mix(albedo, lod_rgb, 0.55);
        albedo = mix(albedo, vec3<f32>(0.02, 0.9, 0.2), facet * 0.65);
    }

    // Mode 4 (incandescent engine-bell combustion chamber, inner thermal wall & exit-lip glow).
    if (mode > 3.5) {
        let heat = clamp(material.plume_throttle, 0.0, 1.0);
        if (heat < 0.004) {
            discard;
        }
        let cherry_rgb = vec3<f32>(0.90, 0.16, 0.04);
        let amber_rgb  = vec3<f32>(1.00, 0.52, 0.14);
        let core_rgb   = vec3<f32>(1.00, 0.94, 0.78);
        var g: f32;
        var out_rgb: vec3<f32>;
        if (in.normal.x < 1.5) {
            let d = length(in.uv * 2.0 - 1.0);
            let core_profile = pow(saturate(1.0 - d), 1.45) * 1.15 + exp(-d * d * 5.2) * 1.10;
            let t_local = saturate(heat * (1.0 - 0.42 * d));
            out_rgb = mix(mix(cherry_rgb, amber_rgb, smoothstep(0.08, 0.52, t_local)), core_rgb, smoothstep(0.55, 0.96, t_local));
            g = core_profile * pow(heat, 1.35);
        } else if (in.normal.x < 2.5) {
            let v_ax = saturate(in.uv.y);
            let wall_temp = saturate(heat * (0.92 - 0.65 * v_ax));
            out_rgb = mix(mix(cherry_rgb, amber_rgb, smoothstep(0.06, 0.50, wall_temp)), core_rgb, smoothstep(0.62, 0.98, wall_temp));
            let axial_intensity = mix(1.05, 0.28, pow(v_ax, 0.90));
            g = axial_intensity * pow(heat, 1.45);
        } else {
            let rim_fade = (1.0 - saturate(in.uv.y)) * smoothstep(0.0, 0.15, 1.0 - saturate(in.uv.y));
            let rim_temp = saturate(heat * 0.45);
            out_rgb = mix(cherry_rgb, amber_rgb, smoothstep(0.05, 0.65, rim_temp));
            g = rim_fade * 0.42 * pow(heat, 1.55);
        }
        if (geo.params0.x > 0.5) {
            // Physically calibrated linear HDR thermal roll-off for AgX (no flat-white LED disc):
            // compact incandescent pale yellow-white throat center -> rich golden-amber mid-wall ->
            // deep glowing cherry-orange outer liner with subtle radiative rib striations.
            let cherry_hdr = vec3<f32>(0.85, 0.11, 0.015);
            let amber_hdr  = vec3<f32>(1.00, 0.38, 0.045);
            let core_hdr   = vec3<f32>(1.00, 0.88, 0.52);
            if (in.normal.x < 1.5) {
                let p2 = in.uv * 2.0 - 1.0;
                let d = length(p2);
                let ang = atan2(p2.y, p2.x);
                let rib = 0.90 + 0.10 * sin(ang * 24.0) * smoothstep(0.18, 0.65, d);
                let t_c = saturate(heat * (1.0 - 0.82 * d));
                let col = mix(mix(cherry_hdr, amber_hdr, smoothstep(0.08, 0.48, t_c)), core_hdr, smoothstep(0.58, 0.94, t_c));
                let intensity = (exp(-d * d * 4.8) * 1.65 + pow(saturate(1.0 - d), 1.6) * 0.65) * pow(heat, 1.35) * rib;
                return vec4<f32>(col * intensity, 0.0);
            } else if (in.normal.x < 2.5) {
                let v_ax = saturate(in.uv.y);
                let rib = 0.88 + 0.12 * sin(in.uv.x * 150.796);
                let wall_t = saturate(heat * (0.85 - 0.72 * v_ax));
                let col = mix(mix(cherry_hdr, amber_hdr, smoothstep(0.06, 0.46, wall_t)), core_hdr, smoothstep(0.68, 0.98, wall_t));
                let intensity = mix(0.92, 0.18, pow(v_ax, 0.85)) * pow(heat, 1.45) * rib;
                return vec4<f32>(col * intensity, 0.0);
            } else {
                let rim_fade = (1.0 - saturate(in.uv.y)) * smoothstep(0.0, 0.18, 1.0 - saturate(in.uv.y));
                let col = mix(cherry_hdr, amber_hdr, smoothstep(0.08, 0.72, heat * 0.40));
                return vec4<f32>(col * (rim_fade * 0.32 * pow(heat, 1.55)), 0.0);
            }
        }
        return vec4<f32>(tonemap_filmic(out_rgb * g), 0.0);
    } else if (mode > 2.5) {
        // Phase 4C: Physically restrained vacuum methalox exhaust — very faint / barely visible shimmer.
        let throttle = clamp(material.plume_throttle, 0.0, 1.0);
        if (throttle < 0.005) {
            discard;
        }
        let along = saturate(in.uv.y);
        let t_flicker = material._plume_pad;
        let flicker = 1.0 + 0.05 * sin(t_flicker * 290.0 + along * 9.0) * cos(t_flicker * 470.0 - in.uv.x * 6.28318);
        let core_col = vec3<f32>(0.86, 0.91, 1.00);
        let outer_col = vec3<f32>(0.58, 0.70, 0.96);
        var a: f32;
        var plume_rgb: vec3<f32>;
        if (material.plume_volumetric > 0.5) {
            a = raymarch_plume(in.cam_rel) * throttle * flicker * 0.032;
            plume_rgb = mix(core_col, outer_col, saturate(along * 1.4));
        } else {
            let frac = clamp(in.normal.x, 0.0, 1.0);
            let lip_in = smoothstep(0.0, 0.06, along);
            let axial = exp(-along * (4.2 + 2.5 * (1.0 - throttle))) * pow(1.0 - along, 2.0) * lip_in;
            let shell = mix(0.18, 0.02, pow(frac, 0.9));
            let gn = normalize(cross(ddx_cam_rel, ddy_cam_rel));
            let facing = abs(dot(gn, normalize(-in.cam_rel)));
            let soft = smoothstep(0.12, 0.70, facing);
            let core = (1.0 - frac) * (1.0 - frac) * exp(-along * 9.0) * lip_in * 0.22;
            a = (shell * axial * soft + core * soft) * throttle * flicker * 0.055;
            plume_rgb = mix(core_col, outer_col, saturate(frac * 0.7 + along * 0.6));
        }
        a = clamp(a, 0.0, 0.065);
        if (a < 0.0006) {
            discard;
        }
        return vec4<f32>(plume_rgb * a, 0.0);
    } else if (mode > 0.5 && mode < 1.5) {
        // NAC / surround: relight from DEM normals with lunar photometric law.
        var lit: vec3<f32>;
        if (micro_w_active > 0.0001) {
            lit = lit_lunar_micro(albedo, lunar_n, sun, view_dir, in.cam_rel, micro_w_active, micro_shadow, micro_cavity_ao);
        } else {
            lit = lit_lunar(albedo, lunar_n, sun, view_dir, in.cam_rel) * geo_micro_shadow * geo_cavity_ao;
        }
        if (geo.params0.x > 0.5) {
            return vec4<f32>(max(lit, vec3<f32>(0.0)), tex.a);
        }
        let color = tonemap_filmic(lit * frame.exposure);
        return vec4<f32>(color, tex.a);
    } else if (mode < 0.5) {
        var lit: vec3<f32>;
        if (micro_w_active > 0.0001) {
            lit = lit_lunar_micro(albedo, lunar_n, sun, view_dir, in.cam_rel, micro_w_active, micro_shadow, micro_cavity_ao);
        } else {
            lit = lit_lunar(albedo, lunar_n, sun, view_dir, in.cam_rel) * geo_micro_shadow * geo_cavity_ao;
        }
        // Soft contact AO under the lander body / footpads (planted look, not hovering).
        if (frame.lander_origin_cam.w > 0.5) {
            let rel_l = in.cam_rel - frame.lander_origin_cam.xyz;
            let up_l = safe_normalize3(frame.lander_body_up.xyz, vec3<f32>(0.0, 1.0, 0.0));
            let along_up = dot(rel_l, up_l);
            let horiz = rel_l - up_l * along_up;
            let rh = length(horiz);
            let under_body = (1.0 - smoothstep(0.6, 3.8, rh)) * (1.0 - smoothstep(0.35, 2.8, abs(along_up)));
            // Soft contact AO directly beneath each of the 6 hexagonal footpads (matched to glTF mesh, r ≈ 2.01 m).
            var pad_ao = 0.0;
            if (rh < 3.2 && abs(along_up) < 1.2) {
                let te_l = safe_normalize3(cross(vec3<f32>(0.0, 1.0, 0.0), up_l), vec3<f32>(1.0, 0.0, 0.0));
                let tn_l = cross(up_l, te_l);
                let pe = dot(horiz, te_l);
                let pn = dot(horiz, tn_l);
                // Strictly scale contact AO by pad-to-ground distance; zero cleanly when airborne (> 0.28 m).
                let pad_hat = max(frame.csm_vfx_flags.w, 0.0);
                let vert_w = (1.0 - smoothstep(0.02, 0.28, pad_hat)) * (1.0 - smoothstep(0.16, 0.65, abs(along_up)));
                var pads_ao = array<vec2<f32>, 6>(
                    vec2<f32>( 2.0125,  0.0319),
                    vec2<f32>( 1.0058,  1.7745),
                    vec2<f32>(-1.0067,  1.7739),
                    vec2<f32>(-2.0125,  0.0308),
                    vec2<f32>(-1.0058, -1.7118),
                    vec2<f32>( 1.0067, -1.7112),
                );
                var min_d2 = 99.0;
                for (var pi = 0; pi < 6; pi++) {
                    let dp = vec2<f32>(pe, pn) - pads_ao[pi];
                    min_d2 = min(min_d2, dot(dp, dp));
                }
                let d_pad = sqrt(min_d2);
                let core_ao = 1.0 - smoothstep(0.14, 0.38, d_pad);
                let rim_ao = (1.0 - smoothstep(0.18, 0.52, d_pad)) * 0.45;
                pad_ao = clamp(core_ao + rim_ao, 0.0, 1.0) * vert_w;
            }
            let body_ao_w = 1.0 - smoothstep(0.25, 2.2, max(frame.csm_vfx_flags.w, 0.0));
            lit *= 1.0 - 0.26 * under_body * body_ao_w - 0.48 * pad_ao;
        }
        // Step 9b: Dynamic ground impingement glow pool beneath active thruster (< 40 m AGL).
        // Ground impingement glow: strictly < 40 m AGL, pool radius capped
        // (pri_glow_params.w is HAT; using it raw made a ~140 m white disk at 167 m).
        if (frame.pri_glow_params.x > 0.001 && frame.pri_glow_params.w < 40.0) {
            let d_g = in.cam_rel - frame.vfx_origin_cam.xyz;
            let r_g = length(d_g);
            let pool_r = clamp(3.2 + frame.pri_glow_params.w * 0.22, 3.2, 12.0);
            let atten = 1.0 / (1.0 + (r_g / pool_r) * (r_g / pool_r) * 2.2);
            let edge = 1.0 - smoothstep(pool_r * 0.85, pool_r * 1.35, r_g);
            let glow_col = vec3<f32>(1.0, 0.78, 0.54) * (frame.pri_glow_params.x * atten * edge * 0.10);
            lit += albedo * min(glow_col, vec3<f32>(0.015));
        }
        if (geo.params0.x > 0.5) {
            // Phase 8: Keep grazing sunlit lunar horizon peaks crisp without pinpoint white bloom beads
            // (passive lunar regolith carries restrained HDR bloom alpha while Sun/bell/plume stay 1.0).
            let graze_v = smoothstep(0.02, 0.24, max(dot(geom_n, view_dir), 0.0));
            let lit_clamped = max(lit, vec3<f32>(0.0));
            let lit_limb = mix(lit_clamped / (vec3<f32>(1.0) + lit_clamped * 0.42), lit_clamped, graze_v);
            let terrain_bloom_a = mix(0.08, 0.30, graze_v) * tex.a;
            return vec4<f32>(lit_limb, terrain_bloom_a);
        }
        let color = tonemap_filmic(lit * frame.exposure);
        return vec4<f32>(color, tex.a);
    } else {
        // Spacecraft PBR (mode 2).
        let lit_p = lit_pbr(albedo, geom_n, sun, view_dir, in.cam_rel, in.uv);
        if (geo.params0.x > 0.5) {
            return vec4<f32>(max(lit_p.rgb, vec3<f32>(0.0)), lit_p.a);
        }
        let color = tonemap_filmic(lit_p.rgb * frame.exposure);
        return vec4<f32>(color, tex.a);
    }
}

@fragment
fn fs_nac_stencil(in: VsOut) -> @location(0) vec4<f32> {
    let tex = textureSample(albedo_tex, albedo_samp, in.uv);
    if (tex.a < 0.98) {
        discard;
    }
    return vec4<f32>(0.0, 0.0, 0.0, 0.0);
}

// ---- Step 4: Deterministic GPU-instanced 3D faceted basalt rocks ----
struct RockInstIn {
    @location(3) pos_scale: vec4<f32>,
    @location(4) rot_quat: vec4<f32>,
    @location(5) tint_ao: vec4<f32>,
};

struct VsRockOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) normal: vec3<f32>,
    @location(1) cam_rel: vec3<f32>,
    @location(2) tint_ao: vec4<f32>,
    @location(3) local_y: f32,
    @location(4) local_pos: vec3<f32>,
};

fn quat_rotate(q: vec4<f32>, v: vec3<f32>) -> vec3<f32> {
    let t = 2.0 * cross(q.xyz, v);
    return v + q.w * t + cross(q.xyz, t);
}

@vertex
fn vs_rock(in: VsIn, inst: RockInstIn) -> VsRockOut {
    var out: VsRockOut;
    let world_local = quat_rotate(inst.rot_quat, in.position * inst.pos_scale.w);
    let cam_rel = inst.pos_scale.xyz + frame.rock_anchor_cam.xyz + world_local;
    out.clip_pos = frame.view_proj * vec4<f32>(cam_rel, 1.0);
    out.normal = safe_normalize3(quat_rotate(inst.rot_quat, in.normal), vec3<f32>(0.0, 1.0, 0.0));
    out.cam_rel = cam_rel;
    out.tint_ao = inst.tint_ao;
    out.local_y = in.uv.y;
    out.local_pos = in.position * inst.pos_scale.w;
    return out;
}

@vertex
fn vs_rock_shadow(in: VsIn, inst: RockInstIn) -> @builtin(position) vec4<f32> {
    let world_local = quat_rotate(inst.rot_quat, in.position * inst.pos_scale.w);
    let cam_rel = inst.pos_scale.xyz + frame.rock_anchor_cam.xyz + world_local;
    return frame.light_view_proj * vec4<f32>(cam_rel, 1.0);
}

@fragment
fn fs_rock(in: VsRockOut) -> @location(0) vec4<f32> {
    let base_n = safe_normalize3(in.normal, vec3<f32>(0.0, 1.0, 0.0));
    let sun = normalize(frame.sun_dir_world);
    let view_dir = normalize(-in.cam_rel);
    let world = in.cam_rel + frame.camera_pos_world_f32;
    let up_dir = safe_normalize3(world, vec3<f32>(0.0, 1.0, 0.0));

    // High-frequency rough stone micro-normal perturbation (band-limited by distance)
    let dist_m = max(length(in.cam_rel), 0.25);
    let stone_w = 1.0 - smoothstep(18.0, 110.0, dist_m);
    var n = base_n;
    if (stone_w > 0.01) {
        // True 3D object-space gradient noise (isotropic basalt pitting, zero 2D corduroy striping or camera swim).
        let p = in.local_pos * 10.0;
        let eps = 0.12;
        let n0 = gnoise3(p) + 0.45 * gnoise3(p * 2.35 + vec3<f32>(11.3, -7.1, 5.7));
        let nx = gnoise3(p + vec3<f32>(eps, 0.0, 0.0)) + 0.45 * gnoise3((p + vec3<f32>(eps, 0.0, 0.0)) * 2.35 + vec3<f32>(11.3, -7.1, 5.7));
        let ny = gnoise3(p + vec3<f32>(0.0, eps, 0.0)) + 0.45 * gnoise3((p + vec3<f32>(0.0, eps, 0.0)) * 2.35 + vec3<f32>(11.3, -7.1, 5.7));
        let nz = gnoise3(p + vec3<f32>(0.0, 0.0, eps)) + 0.45 * gnoise3((p + vec3<f32>(0.0, 0.0, eps)) * 2.35 + vec3<f32>(11.3, -7.1, 5.7));
        let g = vec3<f32>(nx - n0, ny - n0, nz - n0) / eps;
        let tang_g = g - base_n * dot(g, base_n);
        n = safe_normalize3(base_n - tang_g * (0.16 * stone_w), base_n);
    }

    // Step 7C: tight rock-to-regolith contact AO + lower embedded dust skirt + +up lunar dust coat.
    let contact_ao = mix(1.0 - in.tint_ao.w * 0.92, 1.0, smoothstep(-0.36, 0.24, in.local_y));
    let lower_skirt = (1.0 - smoothstep(-0.34, 0.18, in.local_y)) * 0.42;
    let top_dust = smoothstep(0.35, 0.88, dot(n, up_dir)) * 0.30;
    let dust_w = clamp(top_dust + lower_skirt, 0.0, 0.65);
    // Weathered mid-gray lunar basalt close to regolith dust luminance so front-lit rocks sit
    // anchored rather than chalky, while keeping crisp sunlit/shadow contrast under cross-light.
    let dust_albedo = vec3<f32>(0.072, 0.072, 0.072);
    var base_albedo = mix(in.tint_ao.rgb * 0.66, dust_albedo, dust_w);
    let r_lum = dot(base_albedo, vec3<f32>(0.2126, 0.7152, 0.0722));
    let r_lum_c = 0.14 * pow(max(r_lum, 1e-5) / 0.14, 1.08);
    base_albedo = base_albedo * (r_lum_c / max(r_lum, 1e-5));
    let albedo = base_albedo * contact_ao * select(vec3<f32>(1.0), vec3<f32>(1.032, 1.000, 0.952), geo.params0.x > 0.5);

    let ndotl = max(dot(n, sun), 0.0);
    let ndotv = max(dot(n, view_dir), 0.001);
    let ls = ndotl / max(ndotl + ndotv, 0.001);
    let on_diff = oren_nayar_factor(n, sun, view_dir, 0.56);
    var photo = mix(mix(ndotl, on_diff, 0.78), ls, GLOBE_LS_MIX * 0.85);
    let phase = lunar_phase_angle(sun, view_dir);
    photo = photo * lunar_opposition_surge(phase);
    let graze = pow(max(ndotl, 0.0), 0.15);
    photo = photo * mix(0.84, 1.0, graze);
    // Normal-offset shadow sample + smooth grazing terminator eliminates vertical faceted
    // self-shadowing striping on large foreground boulders.
    let rock_n_off = base_n * clamp(dist_m * 0.0035, 0.02, 0.09);
    let shadow_raw = sample_shadow(in.cam_rel + rock_n_off, ndotl);
    let shadow = mix(1.0, shadow_raw, smoothstep(0.02, 0.14, ndotl));
    var gain = SUN_IRRADIANCE * 0.44 * GLOBE_LIGHT_GAIN * close_regolith_lift_gain(1.0);
    if (geo.params0.x > 0.5) {
        gain = gain * 1.48;
    }
    // Subtle sunlit-regolith ground bounce softens pure-black shadow faces on 3D boulders.
    // Phase 13: geo.params0.x is the HDR flag (not NAC). NAC enable lives in nac.params0.x.
    // Raise HDR ambient fill, then add an extra warm lunar-bounce into shadowed faces when
    // the regional LROC NAC patch is active (NAC DTM deepens rock shadow-map occlusion).
    let face_up = mix(0.76, 1.0, clamp(-dot(n, up_dir) * 0.5 + 0.5, 0.0, 1.0));
    let rock_amb = select(
        max(frame.ambient, 0.115 * face_up),
        max(frame.ambient, 0.112 * face_up),
        geo.params0.x > 0.5,
    );
    // Phase 13 Stage 3c: Match rock shadow floor on NAC to Baseline (zero artificial fill washout).
    var lit = albedo * (rock_amb + (1.0 - rock_amb) * photo * shadow) * gain / PI;
    // Step 9b: Ground impingement glow pool illuminates pebbles & rocks beneath active thruster.
    if (frame.pri_glow_params.x > 0.001 && frame.pri_glow_params.w < 40.0) {
        let d_gr = in.cam_rel - frame.vfx_origin_cam.xyz;
        let r_gr = length(d_gr);
        let pool_r = clamp(3.2 + frame.pri_glow_params.w * 0.22, 3.2, 12.0);
        let atten = 1.0 / (1.0 + (r_gr / pool_r) * (r_gr / pool_r) * 2.2);
        let edge = 1.0 - smoothstep(pool_r * 0.85, pool_r * 1.35, r_gr);
        lit += albedo * min(vec3<f32>(1.0, 0.78, 0.54) * (frame.pri_glow_params.x * atten * edge * 0.10), vec3<f32>(0.015));
    }
    if (geo.params0.x > 0.5) {
        return vec4<f32>(max(lit, vec3<f32>(0.0)), 1.0);
    }
    let color = tonemap_filmic(lit * frame.exposure);
    return vec4<f32>(color, 1.0);
}
