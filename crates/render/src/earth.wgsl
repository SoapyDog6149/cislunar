// Earth in the lunar sky: analytic sphere impostor on a camera-facing quad.
// PLAN.md §25 + Phase 11 Photorealistic Apollo-Grade Earth v2:
//   - Real NASA Blue Marble Next Generation surface (albedo RGB + clean land/ocean mask in A)
//   - Multi-layer synoptic cloud deck (R = convective/cyclone density, G = turret height,
//     B = high wispy cirrus deck, A = nightside city lights)
//   - Physically based optical-depth Rayleigh + Mie + Ozone atmosphere shell (R_atmo = 1.018 * R_earth,
//     H_R = 8 km, H_M = 1.2 km, beta_R ~ lambda^-4) with seamless limb & aerial perspective
//   - Continuous Beer-Lambert volumetric clouds, dual-lobe HG scattering, 4-tap raymarched
//     cloud-top self-shadowing, and gentle (8-15%) projected cloud shadows onto ocean/land
//   - Deep Apollo cobalt/cerulean ocean absorption (post-tonemap B-R >= +80) + anisotropic GGX sunglint
//   - Shaded polar glaciological relief (Antarctica/Greenland) + smooth coastal shelf bathymetry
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
// Linear weather & night pack: R = synoptic cloud density, G = cloud-top height/turret,
// B = high wispy cirrus density, A = land nightside city lights intensity.
@group(0) @binding(3) var cloud_tex: texture_2d<f32>;
// Tangent-space land normal map (BC5 RG from NASA GEBCO_08 elevation; 0.5,0.5 = flat).
@group(0) @binding(4) var normal_tex: texture_2d<f32>;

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

// Atmosphere shell in Earth radii (R_earth = 6371 km).
const RG: f32 = 1.0;
const RT: f32 = 1.044; // ~280 km atmosphere shell (smooth 5-6 px Rayleigh outer-limb fade)
const KM: f32 = 6371.0;
const CLOUD_HEIGHT_RADII: f32 = 9.0 / KM; // ~9 km convective cloud deck for shadow projection
const CIRRUS_HEIGHT_RADII: f32 = 11.5 / KM; // ~11.5 km high cirrus layer for subtle parallax
// Physically based Rayleigh scattering coefficients (beta_R ~ lambda^-4, H_R = 8.0 km).
const BETA_R: vec3<f32> = vec3<f32>(0.0055, 0.0138, 0.0345) * KM;
const H_R: f32 = 8.0 / KM;
// Mie aerosol scattering & extinction (H_M = 1.2 km, forward-peaked).
const BETA_M_SCAT: f32 = 0.00125 * KM;
const BETA_M_EXT: f32 = 0.00140 * KM;
const H_M: f32 = 1.2 / KM;
const MIE_G: f32 = 0.78;
// Ozone Chappuis absorption band centered at 22 km.
const BETA_O: vec3<f32> = vec3<f32>(0.00048, 0.00115, 0.00005) * KM;
const OZONE_ALT: f32 = 22.0 / KM;
const OZONE_HALF: f32 = 11.0 / KM;

const VIEW_STEPS: i32 = 10;
const SUN_STEPS: i32 = 6;

const SUN_E: f32 = 7.2;
const ATMO_GAIN: f32 = 0.92;
const MS_AMBIENT: f32 = 0.014;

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
        od += (BETA_R * dn.r + vec3<f32>(BETA_M_EXT * dn.m) + BETA_O * dn.o) * ds;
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

fn phase_mie(mu: f32, g: f32) -> f32 {
    let g2 = g * g;
    return 3.0 / (8.0 * PI) * ((1.0 - g2) * (1.0 + mu * mu)) / ((2.0 + g2) * pow(max(1.0 + g2 - 2.0 * g * mu, 1e-4), 1.5));
}

fn phase_hg(mu: f32, g: f32) -> f32 {
    let g2 = g * g;
    return (1.0 - g2) / (4.0 * PI * pow(max(1.0 + g2 - 2.0 * g * mu, 1e-4), 1.5));
}

fn integrate(c: vec3<f32>, d: vec3<f32>, l: vec3<f32>, t0: f32, t1: f32, steps: i32) -> Scatter {
    let ds = (t1 - t0) / f32(steps);
    let mu = dot(d, l);
    let pr = phase_rayleigh(mu);
    let pm = phase_mie(mu, MIE_G);
    var od_view = vec3<f32>(0.0);
    var sum = vec3<f32>(0.0);
    for (var i = 0; i < steps; i = i + 1) {
        let p = d * (t0 + (f32(i) + 0.5) * ds);
        let dn = density_at(p, c);
        let ext = BETA_R * dn.r + vec3<f32>(BETA_M_EXT * dn.m) + BETA_O * dn.o;
        let tv = exp(-(od_view + ext * ds * 0.5));
        let ts = exp(-sun_optical_depth(p, l, c));
        sum += tv * ts * (BETA_R * dn.r * pr + vec3<f32>(BETA_M_SCAT * dn.m * pm)) * ds;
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
// Returns (convective_density, height_turret, cirrus_density, nightlights).
fn evolved_cloud_pack(uv: vec2<f32>, dx: vec2<f32>, dy: vec2<f32>) -> vec4<f32> {
    let days = earth.centre_cam.w;
    let lat_n = 1.0 - 2.0 * uv.y;
    let zonal_per_day = 0.0075 + 0.0010 * cos(lat_n * PI);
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
    cov = clamp(cov * (1.0 + 0.06 * evo * sin(days * 0.23)), 0.0, 1.0);
    // Nightlights are anchored to static surface UV (do not drift with clouds).
    let night = sample_cloud_pack(uv, dx, dy).a;
    return vec4<f32>(cov, hgt, cirrus, night);
}

// Fast deterministic 3D value noise for polar glaciological relief & micro-variation.
fn hash31(p: vec3<f32>) -> f32 {
    var q = fract(p * 0.1031);
    q += dot(q, q.yzx + 33.33);
    return fract((q.x + q.y) * q.z);
}

fn vnoise3(p: vec3<f32>) -> f32 {
    let i = floor(p);
    let f = fract(p);
    let u = f * f * (3.0 - 2.0 * f);
    let c000 = hash31(i + vec3<f32>(0.0, 0.0, 0.0));
    let c100 = hash31(i + vec3<f32>(1.0, 0.0, 0.0));
    let c010 = hash31(i + vec3<f32>(0.0, 1.0, 0.0));
    let c110 = hash31(i + vec3<f32>(1.0, 1.0, 0.0));
    let c001 = hash31(i + vec3<f32>(0.0, 0.0, 1.0));
    let c101 = hash31(i + vec3<f32>(1.0, 0.0, 1.0));
    let c011 = hash31(i + vec3<f32>(0.0, 1.0, 1.0));
    let c111 = hash31(i + vec3<f32>(1.0, 1.0, 1.0));
    let x00 = mix(c000, c100, u.x);
    let x10 = mix(c010, c110, u.x);
    let x01 = mix(c001, c101, u.x);
    let x11 = mix(c011, c111, u.x);
    return mix(mix(x00, x10, u.y), mix(x01, x11, u.y), u.z);
}

fn polar_ice_fbm(body_n: vec3<f32>) -> f32 {
    let a = vnoise3(body_n * 14.0);
    let b = vnoise3(body_n * 31.0 + vec3<f32>(7.1, 3.3, 5.7));
    let c = vnoise3(body_n * 67.0 + vec3<f32>(1.9, 11.4, 2.3));
    return a * 0.55 + b * 0.30 + c * 0.15;
}

// Anisotropic GGX microfacet specular for wind-roughened ocean sunglint.
fn ocean_ggx_sunglint(
    n: vec3<f32>,
    v: vec3<f32>,
    l: vec3<f32>,
    east: vec3<f32>,
    north: vec3<f32>,
    ax: f32,
    ay: f32,
) -> f32 {
    let ndotl = max(dot(n, l), 0.0);
    let ndotv = max(dot(n, v), 1e-4);
    if (ndotl <= 1e-4) {
        return 0.0;
    }
    let h = normalize(l + v);
    let ndoth = max(dot(n, h), 1e-4);
    let vdoth = max(dot(v, h), 0.0);
    let hx = dot(h, east) / ax;
    let hy = dot(h, north) / ay;
    let denom = hx * hx + hy * hy + ndoth * ndoth;
    let d_ggx = 1.0 / (PI * ax * ay * denom * denom);
    // Schlick Fresnel for seawater (IOR ~ 1.333 => F0 = 0.02).
    let fresnel = 0.02 + 0.98 * pow(1.0 - vdoth, 5.0);
    // Smith GGX visibility approximation.
    let a_avg = 0.5 * (ax + ay);
    let k = (a_avg + 1.0) * (a_avg + 1.0) * 0.125;
    let g_v = ndotv / (ndotv * (1.0 - k) + k);
    let g_l = ndotl / (ndotl * (1.0 - k) + k);
    return min((d_ggx * fresnel * g_v * g_l) / max(4.0 * ndotv * ndotl, 1e-3), 3.5) * ndotl;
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
    let v = -dir;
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
    let has_ground = ground.x > 0.5 && ground.y > 0.0;
    let t_g = select(t_enter, ground.y, has_ground);
    let n_g = normalize(dir * t_g - c);
    let uv_g = sphere_uv(n_g);
    let dx_g = dpdx(uv_g);
    let dy_g = dpdy(uv_g);

    // Smooth anti-aliased transition at perp == RG (eliminates any 1 px limb seam/outline).
    let ground_cov = select(0.0, clamp((RG - perp) / w + 0.5, 0.0, 1.0), has_ground);

    // Evaluate limb shell whenever pixel is outside or straddling the solid limb.
    var limb_lit = vec3<f32>(0.0);
    if (ground_cov < 0.999) {
        let steps = max(i32(earth.params.w), 8);
        let sc_l = integrate(c, dir, l, t_enter, top.z, steps);
        let limb_t = clamp((perp - RG) / (RT - RG), 0.0, 1.0);
        let edge_fade = smoothstep(1.0, 0.0, limb_t);
        // Sunlit phase factor at the limb point so the nightside limb stays pitch black.
        let n_limb = normalize(dir * b - c);
        let sun_limb = smoothstep(-0.14, 0.22, dot(n_limb, l));
        // Upper-atmosphere mesospheric Rayleigh multiple-scatter veil (~4-6 px smooth cyan-blue decay).
        let meso_veil = exp(-limb_t * 3.2) * edge_fade * sun_limb * vec3<f32>(0.045, 0.165, 0.420) * sun_scale * 0.28;
        limb_lit = sc_l.inscat * vec3<f32>(0.34, 0.86, 1.48) * edge_fade * 1.25 + meso_veil;
    }

    var disk_lit = vec3<f32>(0.0);
    var frag_depth_val = 0.0;
    if (ground_cov > 0.001) {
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
        let view_cos = max(dot(n, v), 0.0);
        // Local Earth body normal for polar glaciological relief & tangent frame.
        let body_n = vec3<f32>(
            dot(n, earth.axis_x.xyz),
            dot(n, earth.axis_y.xyz),
            dot(n, earth.axis_z.xyz),
        );
        let abs_lat = abs(asin(clamp(body_n.z, -1.0, 1.0)));
        let east = normalize(cross(earth.axis_z.xyz, n) + vec3<f32>(1e-5, 0.0, 0.0));
        let north = normalize(cross(n, east));

        // 1. Surface albedo: deep Apollo 8 cobalt/cerulean ocean + smooth coastal shelf + GEBCO_08 land relief.
        let surf = textureSampleGrad(surface_tex, earth_samp, uv, dx, dy);
        let raw_albedo = surf.rgb;
        // Clean coastline transition prevents dark mixed land/water pixels around tropical islands (PNG/Indonesia).
        let land_mask = smoothstep(0.28, 0.72, clamp(surf.a, 0.0, 1.0));
        let ocean_mask = 1.0 - land_mask;

        // Deep water strongly absorbs red (>600 nm), yielding Apollo 8 cobalt (post-AgX B-R ~95-105, S ~55%).
        let bathy_lum = clamp(dot(raw_albedo, vec3<f32>(0.2126, 0.7152, 0.0722)), 0.0, 0.40);
        let shallow_t = smoothstep(0.030, 0.17, bathy_lum);
        let ocean_deep  = vec3<f32>(0.0014, 0.038, 0.265);
        let ocean_shelf = vec3<f32>(0.0055, 0.100, 0.335);
        let ocean_base = mix(ocean_deep, ocean_shelf, shallow_t);
        let ocean_tex_hint = max(raw_albedo * vec3<f32>(0.10, 0.44, 0.92), ocean_deep);
        let ocean_albedo = mix(ocean_base, ocean_tex_hint, shallow_t * 0.18);

        // Real NASA GEBCO_08 tangent-space land normal + polar glaciological relief.
        let n_rg = textureSampleGrad(normal_tex, earth_samp, uv, dx, dy).rg * 2.0 - vec2<f32>(1.0);
        let n_z = sqrt(max(1.0 - dot(n_rg, n_rg), 0.0));
        let topo_n = normalize(east * (n_rg.x * 0.55) + north * (n_rg.y * 0.55) + n * n_z);

        let raw_min = min(raw_albedo.r, min(raw_albedo.g, raw_albedo.b));
        let polar_ice_mask = land_mask * smoothstep(0.88, 1.12, abs_lat) * smoothstep(0.35, 0.65, raw_min);
        let ice_h0 = polar_ice_fbm(body_n);
        let ice_hx = polar_ice_fbm(normalize(body_n + vec3<f32>(0.008, 0.0, 0.0)));
        let ice_hy = polar_ice_fbm(normalize(body_n + vec3<f32>(0.0, 0.008, 0.0)));
        let ice_hz = polar_ice_fbm(normalize(body_n + vec3<f32>(0.0, 0.0, 0.008)));
        let ice_grad = vec3<f32>(ice_hx - ice_h0, ice_hy - ice_h0, ice_hz - ice_h0);
        let ice_n_world = normalize(
            topo_n - (earth.axis_x.xyz * ice_grad.x + earth.axis_y.xyz * ice_grad.y + earth.axis_z.xyz * ice_grad.z) * 2.8
        );
        let land_n = normalize(mix(topo_n, ice_n_world, polar_ice_mask * 0.85));
        let n_surf = normalize(mix(n, land_n, land_mask));
        let ndotl_surf = dot(n_surf, l);
        let ice_albedo = vec3<f32>(0.50, 0.54, 0.60) * (0.80 + 0.36 * ice_h0);
        // Subtle tropical rainforest albedo floor + gentle Rayleigh blue-lift prevents dark ink-blot patches on PNG/Indonesia.
        let lifted_land = max(raw_albedo * vec3<f32>(0.90, 0.90, 0.84), vec3<f32>(0.036, 0.068, 0.042));
        let land_albedo = mix(lifted_land, ice_albedo, polar_ice_mask);
        let albedo = mix(land_albedo, ocean_albedo, ocean_mask);

        // Restrained wind-roughened anisotropic GGX sunglint + Fresnel sky sheen on open ocean.
        let trade_wind = 0.090 + 0.055 * cos(abs_lat * 2.0);
        let glint = ocean_ggx_sunglint(n, v, l, east, north, trade_wind * 1.35, trade_wind * 0.85) * 0.24 * ocean_mask;
        let fresnel_view = 0.02 + 0.98 * pow(1.0 - view_cos, 5.0);
        let ocean_sky_refl = vec3<f32>(0.008, 0.062, 0.235) * fresnel_view * ocean_mask * smoothstep(-0.06, 0.20, ndotl);

        // 2. Volumetric Multi-Layer Cloud Deck (continuous Beer-Lambert optical thickness tau).
        let cpack = evolved_cloud_pack(uv, dx, dy);
        // High cirrus layer slightly parallax-offset along view ray from ~11.5 km altitude.
        let view_tang = v - n * view_cos;
        let cirrus_uv = sphere_uv(normalize(n - view_tang * (CIRRUS_HEIGHT_RADII / max(view_cos, 0.30))));
        let cpack_hi = evolved_cloud_pack(cirrus_uv, dx, dy);

        // Continuous Beer-Lambert optical thickness tau (feathery edges, wispy cirrus, 38-48% open ocean).
        let d_low = max(cpack.r - 0.05, 0.0) / 0.95;
        let tau_low = pow(d_low, 1.24) * 3.15;
        let d_hi = max(cpack_hi.b - 0.16, 0.0) / 0.84;
        let tau_high = pow(d_hi, 1.30) * 0.44;
        let tau_total = tau_low + tau_high;
        let cloud_trans = exp(-tau_total);
        let cov = 1.0 - cloud_trans;

        // Gentle projected cloud shadow onto ocean/land (8-15% max attenuation from ~9 km altitude).
        let sun_tang = l - n * ndotl;
        let shadow_uv = sphere_uv(normalize(n + sun_tang * (CLOUD_HEIGHT_RADII / max(ndotl, 0.24))));
        let sh_pack = evolved_cloud_pack(shadow_uv, dx, dy);
        let sh_tau = pow(max(sh_pack.r - 0.06, 0.0) / 0.94, 1.25) * 2.0;
        let cloud_shadow = 1.0 - 0.12 * (1.0 - exp(-sh_tau)) * smoothstep(0.04, 0.24, ndotl);

        // Direct surface illumination attenuated by atmosphere transmittance along Sun ray.
        let sun_t_surf = exp(-sun_optical_depth(hit + n * (1.5 / KM), l, c));
        let day_surf = smoothstep(-0.02, 0.07, ndotl_surf) * max(ndotl_surf, 0.0);
        // Subtle blue Rayleigh sky fill on sunlit land & ocean (keeps ocean cobalt deep).
        let sky_fill = vec3<f32>(0.002, 0.026, 0.105) * smoothstep(-0.06, 0.18, ndotl);
        let surface_lit = (albedo * (day_surf * sun_t_surf * cloud_shadow + sky_fill)
            + vec3<f32>(glint) * sun_t_surf * cloud_trans
            + ocean_sky_refl) * sun_scale * 0.92;

        // Short 4-tap raymarched cloud-top self-shadowing along L_sun.
        let sun_east = dot(l, east);
        let sun_south = -dot(l, north);
        let step_dir = vec2<f32>(sun_east / max(cos(abs_lat), 0.30), sun_south) * 0.0014;
        let s1 = evolved_cloud_pack(uv + step_dir * 1.0, dx, dy);
        let s2 = evolved_cloud_pack(uv + step_dir * 2.2, dx, dy);
        let s3 = evolved_cloud_pack(uv + step_dir * 3.8, dx, dy);
        let s4 = evolved_cloud_pack(uv + step_dir * 5.8, dx, dy);
        let h_cur = cpack.g;
        let occ = max(s1.g - h_cur, 0.0) * 0.40
            + max(s2.g - h_cur * 0.96, 0.0) * 0.30
            + max(s3.g - h_cur * 0.90, 0.0) * 0.20
            + max(s4.g - h_cur * 0.82, 0.0) * 0.15;
        let tau_sun = occ * 2.6 + (s1.r * 0.22 + s2.r * 0.16) * (1.0 - smoothstep(0.18, 0.72, ndotl));
        // Beer-Powder multiple scattering inside cloud tops -> crisp billowing relief without flat clipping.
        let beer = exp(-tau_sun);
        let powder = 1.0 - 0.32 * exp(-tau_total * 2.2);
        let self_shade = mix(0.46, 1.08, clamp(beer * (0.78 + 0.34 * powder), 0.0, 1.15));

        // Dual-lobe Henyey-Greenstein scattering (forward silver-lining + soft back-scatter).
        let mu_sc = dot(dir, l);
        let hg_dual = mix(phase_hg(mu_sc, -0.22), phase_hg(mu_sc, 0.62), 0.35);
        let phase_boost = clamp(0.84 + hg_dual * 1.15, 0.80, 1.28);

        let cloud_term = smoothstep(-0.045, 0.06, ndotl);
        let lambert_cloud = pow(max(ndotl, 0.0), 0.86) * cloud_term;
        let sun_t_cloud = exp(-sun_optical_depth(hit + n * (6.5 / KM), l, c));
        // Direct sunlight + blue Rayleigh diffuse skylight keeps sunlit clouds crisp neutral-cool white (R-B ~ -3..-8).
        let direct_cloud = sun_t_cloud * vec3<f32>(0.93, 0.98, 1.10) * lambert_cloud * self_shade * phase_boost;
        let rayleigh_sky_cloud = vec3<f32>(0.11, 0.18, 0.34) * (0.20 + 0.42 * lambert_cloud) * cloud_term;
        // Delicate warm-to-cobalt twilight right on the terminator.
        let twilight = smoothstep(-0.035, 0.035, ndotl) * (1.0 - smoothstep(0.04, 0.18, ndotl));
        let twilight_tint = mix(vec3<f32>(1.0), vec3<f32>(1.14, 0.92, 0.78), twilight * 0.48);
        // Turret height modulation adds organic tonal relief across convective tops (p90 ~235-245, zero flat clipping).
        let turret_relief = 0.78 + 0.32 * cpack.g;
        let cloud_lit = (direct_cloud * vec3<f32>(0.96, 0.99, 1.04) + rayleigh_sky_cloud * vec3<f32>(0.72, 0.94, 1.22)) * twilight_tint * turret_relief * sun_scale * 1.38;

        // 3. Faint warm golden-amber nightside city lights over land (attenuated by clouds).
        let night_mask = smoothstep(-0.015, -0.15, ndotl);
        let city_lights = vec3<f32>(1.00, 0.72, 0.34) * (cpack.a * land_mask * night_mask * cloud_trans * 0.28);

        // 4. Seamless aerial perspective & Rayleigh/Mie atmosphere over the disk.
        let sc = integrate(c, dir, l, t_enter, t, VIEW_STEPS);
        // Clouds at ~9 km sit above ~68% of Rayleigh optical depth, so they only traverse the upper 32%
        // of the atmosphere along the view ray (eliminates warm cream tinting of sunlit cloud tops).
        let cloud_view_trans = pow(max(sc.trans, vec3<f32>(1e-4)), vec3<f32>(0.32));
        let grazing = pow(1.0 - view_cos, 2.0);
        let atmo_disc = sc.inscat * mix(0.22, 1.05, grazing) * vec3<f32>(0.22, 0.72, 1.50);
        let ms = BETA_R / (BETA_R + vec3<f32>(BETA_M_EXT)) * MS_AMBIENT * smoothstep(-0.18, 0.12, ndotl) * sun_scale;
        disk_lit = (surface_lit * cloud_trans + city_lights) * sc.trans
            + cloud_lit * cov * cloud_view_trans
            + atmo_disc * (1.0 - 0.55 * cov)
            + ms * (vec3<f32>(1.0) - sc.trans);

        let clip = earth.view_proj * vec4<f32>(hit * radius, 1.0);
        frag_depth_val = clip.z / clip.w;
    } else {
        let clip = earth.view_proj * vec4<f32>(dir * t_enter * radius, 1.0);
        frag_depth_val = clip.z / clip.w;
    }

    let lit = mix(limb_lit, disk_lit, ground_cov);
    out.depth = frag_depth_val;
    // HDR output for AgX post pass: calibrated to ~2.5x lunar regolith Bond albedo ratio,
    // bloom-ineligible (dst alpha = 0.0 via pipeline_hdr blend) so limb stays razor-crisp.
    let hdr_raw = lit * (-exposure);
    let out_c = select(tonemap_filmic(lit * exposure), min(hdr_raw, vec3<f32>(6.0)), exposure < 0.0);
    out.color = vec4<f32>(out_c * coverage, coverage);
    return out;
}
