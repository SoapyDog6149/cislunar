// Earth in the lunar sky: analytic sphere impostor on a camera-facing quad.
// PLAN.md §25: cloud-free surface, separate white cloud layer, analytic
// Rayleigh/Mie/ozone atmosphere over the disk, thin limb shell to ~100 km.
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
    // x: exposure, y: sun irradiance scale, z: quad half-extent / radius,
    // w: limb shell integration steps
    params: vec4<f32>,
    // Billboard basis, camera-relative world axes.
    quad_right: vec4<f32>,
    quad_up: vec4<f32>,
};

@group(0) @binding(0) var<uniform> earth: EarthUniforms;
@group(0) @binding(1) var surface_tex: texture_2d<f32>;
@group(0) @binding(2) var earth_samp: sampler;
// Linear cloud coverage, 0..1.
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
const BETA_R: vec3<f32> = vec3<f32>(0.0058, 0.0135, 0.0331) * KM; // KSA Earth, 8 km scale height
const H_R: f32 = 8.0 / KM;
const BETA_M: f32 = 0.001576 * 1.1111 * KM; // KSA Mie, extinction, 1.8 km scale height
const H_M: f32 = 1.8 / KM;
const MIE_G: f32 = 0.83;
const BETA_O: vec3<f32> = vec3<f32>(0.0004766, 0.0011545, 0.0000501) * KM; // ozone near 20 km
const OZONE_ALT: f32 = 20.0 / KM;
const OZONE_HALF: f32 = 10.0 / KM; // tent half-width (extent 10 km)

const VIEW_STEPS: i32 = 8;
const SUN_STEPS: i32 = 6;

// Radiance scales. Tuned on software look-dev frames against docs/refs.
const SUN_E: f32 = 9.0;
const ATMO_GAIN: f32 = 1.0;
const CLOUD_ALBEDO: f32 = 0.78;
const CLOUD_SKY: f32 = 0.015;
const CLOUD_GAMMA: f32 = 1.55;
const MS_AMBIENT: f32 = 0.018;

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

// Ray (origin 0, direction d) vs sphere centred c. Returns (t_near, t_far);
// t_far < 0 or discriminant < 0 means miss.
fn ray_sphere(c: vec3<f32>, d: vec3<f32>, r: f32) -> vec3<f32> {
    let b = dot(c, d);
    let disc = b * b - (dot(c, c) - r * r);
    if (disc < 0.0) {
        return vec3<f32>(0.0, -1.0, -1.0);
    }
    let s = sqrt(disc);
    return vec3<f32>(1.0, b - s, b + s);
}

// True if the planet blocks the sun from p. A point on the night surface has
// its near intersection at or behind p, so test the forward far intersection
// together with whether the sun is below the local horizon.
fn hits_ground(p: vec3<f32>, l: vec3<f32>, c: vec3<f32>) -> bool {
    let s = ray_sphere(c - p, l, RG);
    if (s.x < 0.5 || s.z <= 1e-6) {
        return false;
    }
    return s.y > 1e-6 || dot(p - c, l) < 0.0;
}

// Optical depth from p toward the sun to the atmosphere top. Large if the
// planet blocks the sun.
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

// Single scattering along the view segment [t0, t1] of the ray d.
fn integrate(c: vec3<f32>, d: vec3<f32>, l: vec3<f32>, t0: f32, t1: f32, steps: i32) -> Scatter {
    let ds = (t1 - t0) / f32(steps);
    let mu = dot(d, l); // angle between view ray and sun direction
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


fn sample_cloud_coverage(uv: vec2<f32>, dx: vec2<f32>, dy: vec2<f32>) -> f32 {
    var u = uv;
    u.x = fract(u.x);
    u.y = clamp(u.y, 0.0, 1.0);
    return textureSampleGrad(cloud_tex, earth_samp, u, dx, dy).r;
}

// 2D cloud layer at lunar distance. NASA coverage stays the base.
// Slow latitude-dependent zonal drift plus a small band-limited evolution,
// both driven by simulated days (centre_cam.w). Identity at day 0 so the
// epoch frame matches the static map. Not a volumetric raymarch.
fn evolved_cloud_coverage(uv: vec2<f32>, dx: vec2<f32>, dy: vec2<f32>) -> f32 {
    let days = earth.centre_cam.w;
    // lat_n: +1 north pole, -1 south pole.
    let lat_n = 1.0 - 2.0 * uv.y;
    // Nearly uniform zonal drift. A strong latitude dependence shears the
    // NASA coverage into horizontal streaks after about a week.
    // 0.008 UV/day is about 12 m/s at the equator.
    let zonal_per_day = 0.0075 + 0.0010 * cos(lat_n * 3.14159265);
    let drift_u = days * zonal_per_day;
    let drift_v = days * 0.00035;

    let uv_a = vec2<f32>(uv.x + drift_u, uv.y + drift_v);
    let base = sample_cloud_coverage(uv_a, dx, dy);

    // Second sample of the same coverage, offset by a slow oscillation.
    // Low mix weight: large storm and band shapes stay recognizable.
    let osc = sin(days * 0.55);
    let uv_b = vec2<f32>(
        uv.x + drift_u * 0.35 + 0.012 * osc,
        uv.y - drift_v + 0.006 * cos(days * 0.37),
    );
    let detail = sample_cloud_coverage(uv_b, dx, dy);
    let mix_w = 0.14 * (0.5 - 0.5 * cos(days * 0.42));
    var cov = mix(base, detail, mix_w);

    // Band-limited coverage change: low spatial frequency, slow in time.
    let lon = uv.x * 6.2831853;
    let evo = sin(lon * 2.0 + days * 0.31) * sin(lat_n * 2.4 - days * 0.17);
    cov = cov * (1.0 + 0.07 * evo * sin(days * 0.23));
    cov = clamp(cov, 0.0, 1.0);
    return cov;
}

struct FsOut {
    @location(0) color: vec4<f32>,
    @builtin(frag_depth) depth: f32,
};

@fragment
fn fs_earth(in: VsOut) -> FsOut {
    let radius = earth.sun_radius.w;
    // Work in Earth radii.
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
    // Analytic coverage moved to the shell edge.
    let coverage = clamp((RT - perp) / w + 0.5, 0.0, 1.0);

    let ground = ray_sphere(c, dir, RG);
    let t_enter = max(top.y, 0.0);
    var out: FsOut;

    // Hoist surface UV and screen-space derivatives to uniform control flow
    // before the ground-hit branch (WGSL uniformity requirement).
    let t_g = select(t_enter, ground.y, ground.x > 0.5 && ground.y > 0.0);
    let n_g = normalize(dir * t_g - c);
    let uv_g = sphere_uv(n_g);
    let dx_g = dpdx(uv_g);
    let dy_g = dpdy(uv_g);

    if (ground.x > 0.5 && ground.y > 0.0 && perp < RG) {
        // ---- Disk: surface + clouds + atmosphere in front.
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
        // 1. Cloud-free surface with Apollo royal-blue ocean saturation & crisp dark twilight terminator.
        let raw_albedo = textureSampleGrad(surface_tex, earth_samp, uv, dx, dy).rgb;
        let ocean_mask = smoothstep(0.01, 0.08, raw_albedo.b - max(raw_albedo.r, raw_albedo.g * 0.92));
        let ocean_deep = vec3<f32>(raw_albedo.r * 0.42, raw_albedo.g * 0.72, min(raw_albedo.b * 1.45, 0.85));
        let albedo = mix(raw_albedo, ocean_deep, ocean_mask);
        let day = smoothstep(-0.02, 0.06, ndotl) * max(ndotl, 0.0);
        let surface_lit = albedo * day * sun_scale * SUN_E / 9.0;

        // 2. Patchy, broken alpha-masked Earth weather systems (~35-50% cover exposing deep oceans & continents).
        var cov = smoothstep(0.24, 0.88, evolved_cloud_coverage(uv, dx, dy));
        cov = pow(cov, CLOUD_GAMMA);
        let cloud_term = smoothstep(-0.04, 0.05, ndotl);
        let lambert_cloud = max(ndotl, 0.0) * cloud_term;
        let sun_t = exp(-sun_optical_depth(hit + n * (3.0 / KM), l, c));
        let cloud_light = mix(0.14, lambert_cloud, 0.86) * cloud_term;
        let sky = CLOUD_SKY * smoothstep(-0.10, 0.06, ndotl);
        let cloud_lit = vec3<f32>(CLOUD_ALBEDO) * (cloud_light * sun_t + vec3<f32>(sky)) * sun_scale;
        let combined = mix(surface_lit, cloud_lit, cov);

        // 3. Atmosphere over the disk: crisp Rayleigh blue rim, reduced milky veil over oceans.
        let sc = integrate(c, dir, l, t_enter, t, VIEW_STEPS);
        let view_cos = max(dot(n, -dir), 0.0);
        let rim_factor = pow(1.0 - view_cos, 2.6);
        let atmo_disc = sc.inscat * mix(0.32, 0.92, rim_factor) * vec3<f32>(0.72, 0.88, 1.18);
        let ms = BETA_R / (BETA_R + vec3<f32>(BETA_M)) * MS_AMBIENT * smoothstep(-0.2, 0.1, ndotl) * sun_scale;
        let lit = combined * sc.trans + atmo_disc + ms * (vec3<f32>(1.0) - sc.trans);

        let clip = earth.view_proj * vec4<f32>(hit * radius, 1.0);
        out.depth = clip.z / clip.w;
        // Phase 9: Soft-cap Earth HDR radiance strictly below Karis bloom knee (0.90) so Earth
        // exhibits a razor-sharp Apollo disc edge with zero wide white bloom blowout.
        let hdr_raw = lit * (-exposure);
        let hdr_max = max(hdr_raw.r, max(hdr_raw.g, hdr_raw.b));
        let hdr_cap = select(hdr_raw, hdr_raw * ((0.90 * (hdr_max / (hdr_max + 0.55))) / max(hdr_max, 1e-5)), hdr_max > 0.55);
        let out_c = select(tonemap_filmic(lit * exposure), min(hdr_cap, vec3<f32>(0.90)), exposure < 0.0);
        out.color = vec4<f32>(out_c * coverage, coverage);
        return out;
    }

    // ---- Limb shell: thin 1-2 px Apollo atmospheric blue Rayleigh rim (capped below bloom knee).
    let steps = i32(earth.params.w);
    let sc = integrate(c, dir, l, t_enter, top.z, steps);
    let limb_falloff = pow(clamp((RT - perp) / max(RT - RG, 1e-5), 0.0, 1.0), 1.8);
    let lit = sc.inscat * vec3<f32>(0.55, 0.82, 1.25) * limb_falloff;
    let clip = earth.view_proj * vec4<f32>(dir * t_enter * radius, 1.0);
    out.depth = clip.z / clip.w;
    let hdr_l_raw = lit * (-exposure);
    let hdr_l_cap = min(hdr_l_raw / (vec3<f32>(1.0) + hdr_l_raw * 0.85), vec3<f32>(0.85));
    let out_l = select(tonemap_filmic(lit * exposure), hdr_l_cap, exposure < 0.0);
    out.color = vec4<f32>(out_l * coverage, coverage);
    return out;
}
