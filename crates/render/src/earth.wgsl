// Earth in the lunar sky: analytic sphere impostor on a camera-facing quad.
// PLAN.md §25 + Phase 10 Apollo Optics:
//   - Cloud-free surface (albedo RGB + land/ocean mask in A)
//   - Separate synoptic cloud layer (R=alpha, G=cloud-top height, B=cirrus veil, A=nightlights)
//   - Analytic Rayleigh/Mie/ozone atmosphere over the disk + razor 1-3 px cyan-blue limb shell
//   - Soft physical cloud shadows (5-12% max attenuation, zero dark navy sea blotches)
//   - Bright cool-white sunlit cloud tops (p90 >= 230 sRGB under AgX) & vibrant cobalt oceans (B-R >= +60)
// Camera-relative positions (camera at origin). Reversed-Z depth written per pixel.
// Distances inside the atmosphere code are in Earth radii (Rg = 1).

struct EarthUniforms {
    view_proj: mat4x4<f32>,
    // xyz: camera-relative Earth centre (m); w: simulated days for clouds
    centre_cam: vec4<f32>,
    // Earth body axes in the Moon-fixed render frame.
    axis_x: vec4<f32>,
    axis_y: vec4<f32>,
    axis_z: vec4<f32>,
    // xyz: direction toward the Sun (ephemeris), w: radius (m)
    sun_radius: vec4<f32>,
    // x: exposure (< 0.0 => linear HDR for AgX post pass), y: sun irradiance scale,
    // z: quad half-extent / radius, w: limb shell integration steps
    params: vec4<f32>,
    // Billboard basis, camera-relative world axes.
    quad_right: vec4<f32>,
    quad_up: vec4<f32>,
};

@group(0) @binding(0) var<uniform> earth: EarthUniforms;
// RGB: sRGB albedo, A: linear land mask (0 = ocean, 1 = land).
@group(0) @binding(1) var surface_tex: texture_2d<f32>;
@group(0) @binding(2) var earth_samp: sampler;
// Linear weather & night pack: R = synoptic cloud alpha, G = cloud-top height,
// B = wispy cirrus veil, A = land nightside city lights intensity.
@group(0) @binding(3) var cloud_tex: texture_2d<f32>;

struct VsIn {
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) uv: vec2<f32>,
};

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) cam_rel: vec3<f32>,
};

@vertex
fn vs_earth(in: VsIn) -> VsOut {
    var out: VsOut;
    let half = earth.sun_radius.w * earth.params.z;
    let p = earth.centre_cam.xyz
        + earth.quad_right.xyz * in.position.x * half
        + earth.quad_up.xyz * in.position.y * half;
    out.clip_pos = earth.view_proj * vec4<f32>(p, 1.0);
    out.cam_rel = p;
    return out;
}

fn tonemap_filmic(x: vec3<f32>) -> vec3<f32> {
    let a = 2.51;
    let b = 0.03;
    let c = 2.43;
    let d = 0.59;
    let e = 0.14;
    return saturate((x * (a * x + b)) / (x * (c * x + d) + e));
}

const PI: f32 = 3.141592653589793;

// Atmosphere, radii in Earth radii; coefficients per Earth radius.
const RG: f32 = 1.0;
const RT: f32 = 1.015696; // 100 km above a 6371 km surface
const KM: f32 = 6371.0;
const CLOUD_HEIGHT_RADII: f32 = 10.0 / KM; // ~10 km cloud deck for physical shadow offset
const BETA_R: vec3<f32> = vec3<f32>(0.0058, 0.0135, 0.0331) * KM; // KSA Earth, 8 km scale height
const H_R: f32 = 8.0 / KM;
const BETA_M: f32 = 0.001576 * 1.1111 * KM; // KSA Mie, extinction, 1.8 km scale height
const H_M: f32 = 1.8 / KM;
const MIE_G: f32 = 0.83;
const BETA_O: vec3<f32> = vec3<f32>(0.0004766, 0.0011545, 0.0000501) * KM; // ozone near 20 km
const OZONE_ALT: f32 = 20.0 / KM;
const OZONE_HALF: f32 = 10.0 / KM;

const VIEW_STEPS: i32 = 8;
const SUN_STEPS: i32 = 6;

const SUN_E: f32 = 9.0;
const ATMO_GAIN: f32 = 1.0;
const CLOUD_ALBEDO: f32 = 0.92;
const CLOUD_SKY: f32 = 0.018;
const CLOUD_GAMMA: f32 = 1.25;
const MS_AMBIENT: f32 = 0.016;

struct Density {
    r: f32,
    m: f32,
    o: f32,
};

fn density_at(p: vec3<f32>, c: vec3<f32>) -> Density {
    let h = max(length(p - c) - RG, 0.0);
    var d: Density;
    d.r = exp(-h / H_R);
    d.m = exp(-h / H_M);
    d.o = max(0.0, 1.0 - abs(h - OZONE_ALT) / OZONE_HALF);
    return d;
}

fn ray_sphere(c: vec3<f32>, d: vec3<f32>, r: f32) -> vec3<f32> {
    let b = dot(c, d);
    let disc = b * b - (dot(c, c) - r * r);
    if (disc < 0.0) {
        return vec3<f32>(0.0, -1.0, -1.0);
    }
    let s = sqrt(disc);
    return vec3<f32>(1.0, b - s, b + s);
}

fn hits_ground(p: vec3<f32>, l: vec3<f32>, c: vec3<f32>) -> bool {
    let s = ray_sphere(c - p, l, RG);
    if (s.x < 0.5 || s.z <= 1e-6) {
        return false;
    }
    return s.y > 1e-6 || dot(p - c, l) < 0.0;
}

fn sun_optical_depth(p: vec3<f32>, l: vec3<f32>, c: vec3<f32>) -> vec3<f32> {
    if (hits_ground(p, l, c)) {
        return vec3<f32>(1e3);
    }
    let top = ray_sphere(c - p, l, RT);
    let len = max(top.z, 0.0);
    let ds = len / f32(SUN_STEPS);
    var od = vec3<f32>(0.0);
    for (var i = 0; i < SUN_STEPS; i = i + 1) {
        let q = p + l * (f32(i) + 0.5) * ds;
        let dn = density_at(q, c);
        od += (BETA_R * dn.r + vec3<f32>(BETA_M * dn.m) + BETA_O * dn.o) * ds;
    }
    return od;
}

struct Scatter {
    inscat: vec3<f32>,
    trans: vec3<f32>,
};

fn phase_rayleigh(mu: f32) -> f32 {
    return 3.0 / (16.0 * PI) * (1.0 + mu * mu);
}

fn phase_mie(mu: f32) -> f32 {
    let g2 = MIE_G * MIE_G;
    return 3.0 / (8.0 * PI) * ((1.0 - g2) * (1.0 + mu * mu)) / ((2.0 + g2) * pow(1.0 + g2 - 2.0 * MIE_G * mu, 1.5));
}

fn integrate(c: vec3<f32>, d: vec3<f32>, l: vec3<f32>, t0: f32, t1: f32, steps: i32) -> Scatter {
    let ds = (t1 - t0) / f32(steps);
    let mu = dot(d, l);
    let pr = phase_rayleigh(mu);
    let pm = phase_mie(mu);
    var od_view = vec3<f32>(0.0);
    var sum = vec3<f32>(0.0);
    for (var i = 0; i < steps; i = i + 1) {
        let p = d * (t0 + (f32(i) + 0.5) * ds);
        let dn = density_at(p, c);
        let ext = BETA_R * dn.r + vec3<f32>(BETA_M * dn.m) + BETA_O * dn.o;
        let tv = exp(-(od_view + ext * ds * 0.5));
        let ts = exp(-sun_optical_depth(p, l, c));
        sum += tv * ts * (BETA_R * dn.r * pr + vec3<f32>(BETA_M * dn.m * pm)) * ds;
        od_view += ext * ds;
    }
    var s: Scatter;
    s.inscat = sum * SUN_E * ATMO_GAIN;
    s.trans = exp(-od_view);
    return s;
}

fn sphere_uv(n: vec3<f32>) -> vec2<f32> {
    let bx = dot(n, earth.axis_x.xyz);
    let by = dot(n, earth.axis_y.xyz);
    let bz = dot(n, earth.axis_z.xyz);
    let lon = atan2(by, bx);
    let lat = asin(clamp(bz, -1.0, 1.0));
    return vec2<f32>(0.5 + lon / (2.0 * PI), 0.5 - lat / PI);
}

fn sample_cloud_pack(uv: vec2<f32>, dx: vec2<f32>, dy: vec2<f32>) -> vec4<f32> {
    var u = uv;
    u.x = fract(u.x);
    u.y = clamp(u.y, 0.0, 1.0);
    return textureSampleGrad(cloud_tex, earth_samp, u, dx, dy);
}

// 2D synoptic cloud layer with slow latitude-dependent zonal drift.
// Returns (alpha, height, cirrus_veil, nightlights).
fn evolved_cloud_pack(uv: vec2<f32>, dx: vec2<f32>, dy: vec2<f32>) -> vec4<f32> {
    let days = earth.centre_cam.w;
    let lat_n = 1.0 - 2.0 * uv.y;
    let zonal_per_day = 0.0075 + 0.0010 * cos(lat_n * 3.14159265);
    let drift_u = days * zonal_per_day;
    let drift_v = days * 0.00035;

    let uv_a = vec2<f32>(uv.x + drift_u, uv.y + drift_v);
    let base = sample_cloud_pack(uv_a, dx, dy);

    let osc = sin(days * 0.55);
    let uv_b = vec2<f32>(
        uv.x + drift_u * 0.35 + 0.012 * osc,
        uv.y - drift_v + 0.006 * cos(days * 0.37),
    );
    let detail = sample_cloud_pack(uv_b, dx, dy);
    let mix_w = 0.14 * (0.5 - 0.5 * cos(days * 0.42));
    var cov = mix(base.r, detail.r, mix_w);
    let hgt = mix(base.g, detail.g, mix_w);
    let cirrus = mix(base.b, detail.b, mix_w * 0.75);

    let lon = uv.x * 6.2831853;
    let evo = sin(lon * 2.0 + days * 0.31) * sin(lat_n * 2.4 - days * 0.17);
    cov = clamp(cov * (1.0 + 0.07 * evo * sin(days * 0.23)), 0.0, 1.0);
    // Nightlights are anchored to static surface UV (do not drift with clouds).
    let night = sample_cloud_pack(uv, dx, dy).a;
    return vec4<f32>(cov, hgt, cirrus, night);
}

struct FsOut {
    @location(0) color: vec4<f32>,
    @builtin(frag_depth) depth: f32,
};

@fragment
fn fs_earth(in: VsOut) -> FsOut {
    let radius = earth.sun_radius.w;
    let c = earth.centre_cam.xyz / radius;
    let dir = normalize(in.cam_rel);
    let l = normalize(earth.sun_radius.xyz);
    let exposure = earth.params.x;
    let sun_scale = earth.params.y; // 9 / PI

    let top = ray_sphere(c, dir, RT);
    if (top.x < 0.5 || top.z <= 0.0) {
        discard;
    }
    let b = dot(c, dir);
    let perp = length(c - dir * b);
    let w = max(fwidth(perp), 1e-6);
    let coverage = clamp((RT - perp) / w + 0.5, 0.0, 1.0);

    let ground = ray_sphere(c, dir, RG);
    let t_enter = max(top.y, 0.0);
    var out: FsOut;

    // Hoist surface UV and derivatives to uniform control flow (WGSL uniformity).
    let t_g = select(t_enter, ground.y, ground.x > 0.5 && ground.y > 0.0);
    let n_g = normalize(dir * t_g - c);
    let uv_g = sphere_uv(n_g);
    let dx_g = dpdx(uv_g);
    let dy_g = dpdy(uv_g);

    if (ground.x > 0.5 && ground.y > 0.0 && perp < RG) {
        let t = ground.y;
        let hit = dir * t;
        let n = n_g;
        var uv = uv_g;
        var dx = dx_g;
        var dy = dy_g;
        dx.x = dx.x - round(dx.x);
        dy.x = dy.x - round(dy.x);
        uv.x = fract(uv.x);

        let ndotl = dot(n, l);

        // 1. Surface albedo + Apollo cobalt/cerulean ocean grading (eliminating dark bathymetry blotches).
        let surf = textureSampleGrad(surface_tex, earth_samp, uv, dx, dy);
        let raw_albedo = surf.rgb;
        // surface_tex.a holds explicit land mask (1 = land, 0 = ocean); blend with hue guard.
        let land_mask = clamp(surf.a, 0.0, 1.0);
        let ocean_mask = 1.0 - land_mask;

        // Smooth bathymetry floor so deep trenches never render as dark navy fake-land blotches.
        let bathy_lum = clamp(dot(raw_albedo, vec3<f32>(0.2126, 0.7152, 0.0722)), 0.0, 0.45);
        let shallow_t = smoothstep(0.03, 0.24, bathy_lum);
        // Vibrant Apollo cobalt/cerulean mid-ocean -> turquoise coastal shelves.
        let ocean_cobalt = vec3<f32>(0.085, 0.225, 0.470);
        let ocean_shelf  = vec3<f32>(0.135, 0.340, 0.560);
        let ocean_base = mix(ocean_cobalt, ocean_shelf, shallow_t);
        let ocean_graded = mix(ocean_base, vec3<f32>(raw_albedo.r * 0.55 + 0.06, raw_albedo.g * 0.82 + 0.14, min(raw_albedo.b * 1.35 + 0.24, 0.72)), 0.28);
        let land_graded = raw_albedo * vec3<f32>(1.04, 1.02, 0.96);
        let albedo = mix(land_graded, ocean_graded, ocean_mask);

        // Restrained ocean specular sunglint (broad & subtle, never blinding).
        let half_vec = normalize(l - dir);
        let ndoth = max(dot(n, half_vec), 0.0);
        let glint = pow(ndoth, 44.0) * 0.22 * ocean_mask * smoothstep(0.02, 0.25, ndotl);

        // 2. Patchy synoptic clouds + feathery cirrus veil + soft physical cloud shadow (max 10% attenuation).
        let cpack = evolved_cloud_pack(uv, dx, dy);
        var cov_syn = smoothstep(0.24, 0.88, cpack.r);
        cov_syn = pow(cov_syn, CLOUD_GAMMA);
        let cov_cirrus = cpack.b * 0.30;
        let cov = clamp(cov_syn + cov_cirrus * (1.0 - cov_syn), 0.0, 1.0);

        // Physical cloud shadow offset along L_sun from ~10 km cloud deck (strictly 5-12% soft attenuation).
        let sun_tang = l - n * ndotl;
        let shadow_uv = sphere_uv(normalize(n + sun_tang * (CLOUD_HEIGHT_RADII / max(ndotl, 0.22))));
        let shadow_cov = smoothstep(0.32, 0.92, evolved_cloud_pack(shadow_uv, dx, dy).r);
        let cloud_shadow = 1.0 - 0.10 * shadow_cov * smoothstep(0.04, 0.22, ndotl);

        let day = smoothstep(-0.02, 0.06, ndotl) * max(ndotl, 0.0);
        let surface_lit = (albedo * day * cloud_shadow + vec3<f32>(glint * (1.0 - cov))) * sun_scale * SUN_E / 9.0;

        // Micro-bump cloud-top self-shading near the terminator.
        let eps_uv = vec2<f32>(0.0012, 0.0012);
        let h_u = evolved_cloud_pack(uv + vec2<f32>(eps_uv.x, 0.0), dx, dy).g;
        let h_v = evolved_cloud_pack(uv + vec2<f32>(0.0, eps_uv.y), dx, dy).g;
        let dh = vec2<f32>(h_u - cpack.g, h_v - cpack.g);
        let sun_east = dot(l, normalize(cross(earth.axis_z.xyz, n) + vec3<f32>(1e-5)));
        let sun_south = -dot(l, earth.axis_z.xyz);
        let bump_term = clamp(1.0 + (dh.x * sun_east + dh.y * sun_south) * 2.2 * (1.0 - smoothstep(0.15, 0.65, ndotl)), 0.78, 1.18);

        let cloud_term = smoothstep(-0.04, 0.05, ndotl);
        let lambert_cloud = max(ndotl, 0.0) * cloud_term;
        let sun_t = exp(-sun_optical_depth(hit + n * (4.0 / KM), l, c));
        let cloud_light = mix(0.18, lambert_cloud, 0.82) * cloud_term * bump_term;
        let sky = CLOUD_SKY * smoothstep(-0.10, 0.06, ndotl);
        // Subtle warm twilight tint near terminator, cool crisp white-blue on sunlit tops.
        let twilight = smoothstep(-0.03, 0.04, ndotl) * (1.0 - smoothstep(0.05, 0.22, ndotl));
        let cloud_tint = mix(vec3<f32>(0.97, 0.99, 1.04), vec3<f32>(1.08, 0.90, 0.74), twilight * 0.55);
        let cloud_lit = cloud_tint * CLOUD_ALBEDO * (cloud_light * sun_t + vec3<f32>(sky)) * sun_scale * 2.55;

        // 3. Faint warm golden-amber nightside city lights over land (attenuated by clouds).
        let night_mask = smoothstep(-0.01, -0.14, ndotl);
        let city_lights = vec3<f32>(1.00, 0.74, 0.36) * (cpack.a * land_mask * night_mask * (1.0 - 0.82 * cov) * 0.24);

        let combined = mix(surface_lit, cloud_lit, cov) + city_lights;

        // 4. Atmosphere over the disk: crisp vivid cyan-blue Rayleigh rim, minimal milky haze over mid-ocean.
        let sc = integrate(c, dir, l, t_enter, t, VIEW_STEPS);
        let view_cos = max(dot(n, -dir), 0.0);
        let rim_factor = pow(1.0 - view_cos, 3.0);
        let atmo_disc = sc.inscat * mix(0.22, 1.05, rim_factor) * vec3<f32>(0.42, 0.78, 1.32);
        let ms = BETA_R / (BETA_R + vec3<f32>(BETA_M)) * MS_AMBIENT * smoothstep(-0.2, 0.1, ndotl) * sun_scale;
        let lit = combined * sc.trans + atmo_disc + ms * (vec3<f32>(1.0) - sc.trans);

        let clip = earth.view_proj * vec4<f32>(hit * radius, 1.0);
        out.depth = clip.z / clip.w;
        // Phase 10 HDR: Earth pipeline_hdr uses separate alpha blend (dst_a = 0.0) so Earth is
        // bloom-ineligible (zero wide white bloom puff), allowing physically bright AgX cloud tops
        // (p90 >= 230 sRGB) and rich cobalt oceans without limb blowout.
        let hdr_raw = lit * (-exposure);
        let hdr_soft = hdr_raw / (vec3<f32>(1.0) + hdr_raw * 0.045);
        let out_c = select(tonemap_filmic(lit * exposure), min(hdr_soft, vec3<f32>(8.5)), exposure < 0.0);
        out.color = vec4<f32>(out_c * coverage, coverage);
        return out;
    }

    // ---- Limb shell: razor-sharp 1-3 px vivid cyan-blue Apollo Rayleigh scattering rim.
    let steps = i32(earth.params.w);
    let sc = integrate(c, dir, l, t_enter, top.z, steps);
    let limb_falloff = pow(clamp((RT - perp) / max(RT - RG, 1e-5), 0.0, 1.0), 3.4);
    let lit = sc.inscat * vec3<f32>(0.26, 0.68, 1.42) * limb_falloff * 1.15;
    let clip = earth.view_proj * vec4<f32>(dir * t_enter * radius, 1.0);
    out.depth = clip.z / clip.w;
    let hdr_l_raw = lit * (-exposure);
    let hdr_l_cap = min(hdr_l_raw / (vec3<f32>(1.0) + hdr_l_raw * 0.45), vec3<f32>(1.65));
    let out_l = select(tonemap_filmic(lit * exposure), hdr_l_cap, exposure < 0.0);
    out.color = vec4<f32>(out_l * coverage, coverage);
    return out;
}
