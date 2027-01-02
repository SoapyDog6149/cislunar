// Earth in the lunar sky: analytic sphere impostor on a camera-facing quad.
// PLAN.md §25 + Phase 11d Photorealistic Apollo-Grade Earth v3:
//   - Real 8K NASA Blue Marble Next Generation surface (tamed shelf bathymetry + clean coastline mask)
//   - Seamless 8K NASA global cloud deck (scrubbed clear-land coastline bleed + softened edges)
//     + lightweight 1024^2 drifting upper-altitude cirrus parallax layer
//   - Physically based optical-depth Rayleigh + Mie + Ozone Chappuis solar transmittance exp(-tau_sun),
//     0.53 deg solar angular penumbra & ~0.65 deg grazing atmospheric refraction
//   - Altitude-offset twilight illumination for clouds (~7.5 km deck, ~12.5 km cirrus) staying softly
//     warm-lit ~3-4.5 deg past the darkened ocean/land terminator
//   - Raking 4-tap directional cloud-top self-shadowing along L_sun + elongated low-sun projected shadows
//   - Restrained wind-roughened anisotropic GGX ocean sunglint + Fresnel sheen
//   - Smooth 90-98 deg indigo civil twilight scatter + honest phase-dependent Black Marble nightlights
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
// RGB: sRGB 8K BMNG Topo+Bathy albedo (tamed continental shelf collars).
@group(0) @binding(1) var surface_tex: texture_2d<f32>;
@group(0) @binding(2) var earth_samp: sampler;
// 8K BC4 seamless global cloud optical density.
@group(0) @binding(3) var cloud_tex: texture_2d<f32>;
// Tangent-space land normal map (4K BC5 RG from pre-smoothed NASA GEBCO_08 elevation; 0.5,0.5 = flat).
@group(0) @binding(4) var normal_tex: texture_2d<f32>;
// Clean coastline land/water mask (4K BC4 R: 0 = ocean, 1 = land; gates specular/sunglint & nightlights).
@group(0) @binding(5) var mask_tex: texture_2d<f32>;
// NASA Black Marble 2016 nightside land city lights (2K BC4 R).
@group(0) @binding(6) var night_tex: texture_2d<f32>;
// Seamless 1024^2 drifting upper-altitude wispy cirrus parallax texture (R8Unorm).
@group(0) @binding(7) var cirrus_tex: texture_2d<f32>;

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
const RT: f32 = 1.044; // ~280 km atmosphere shell (smooth thin Rayleigh outer-limb fade)
const KM: f32 = 6371.0;
const CLOUD_HEIGHT_RADII: f32 = 7.5 / KM;  // ~7.5 km main convective cloud deck
const CIRRUS_HEIGHT_RADII: f32 = 12.5 / KM; // ~12.5 km upper-troposphere cirrus parallax layer
// Grazing atmospheric refraction (~0.65 deg) + 0.53 deg solar angular diameter (semi-diameter +/-0.265 deg).
const SOLAR_REFRACTION_SIN: f32 = 0.0113;
const SOLAR_PENUMBRA_HALF: f32 = 0.00465;

// Physically based Rayleigh scattering coefficients (beta_R ~ lambda^-4, H_R = 8.0 km).
const BETA_R: vec3<f32> = vec3<f32>(0.0055, 0.0138, 0.0345) * KM;
const H_R: f32 = 8.0 / KM;
// Mie aerosol scattering & extinction (H_M = 1.2 km, forward-peaked).
const BETA_M_SCAT: f32 = 0.00125 * KM;
const BETA_M_EXT: f32 = 0.00140 * KM;
const H_M: f32 = 1.2 / KM;
const MIE_G: f32 = 0.78;
// Ozone Chappuis absorption band (~500-650 nm, strongest in green-yellow, centered at 22 km).
const BETA_O: vec3<f32> = vec3<f32>(0.00065, 0.00188, 0.00008) * KM;
const OZONE_ALT: f32 = 22.0 / KM;
const OZONE_HALF: f32 = 11.0 / KM;

const VIEW_STEPS: i32 = 10;
const SUN_STEPS: i32 = 6;

const SUN_E: f32 = 7.2;
const ATMO_GAIN: f32 = 0.92;
const MS_AMBIENT: f32 = 0.012;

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

// Physical solar transmittance from an altitude-offset point (surface, ~7.5 km cloud deck, or ~12.5 km cirrus)
// through the Rayleigh + Mie + Ozone Chappuis shell, including:
//   - real geometric horizon depression at altitude h (keeps high clouds lit ~3-4.5 deg past surface terminator)
//   - ~0.65 deg grazing atmospheric refraction
//   - 0.53 deg solar angular penumbra (+/-0.265 deg smooth rolloff)
fn sun_transmittance_at_alt(n: vec3<f32>, l: vec3<f32>, c: vec3<f32>, alt_radii: f32) -> vec3<f32> {
    let r_alt = RG + alt_radii;
    let ratio = RG / r_alt;
    let horizon_sin = sqrt(max(0.0, 1.0 - ratio * ratio));
    let ndotl = dot(n, l);
    let elev_sin = ndotl + horizon_sin + SOLAR_REFRACTION_SIN;
    let penumbra = smoothstep(-SOLAR_PENUMBRA_HALF, SOLAR_PENUMBRA_HALF, elev_sin);
    if (penumbra <= 1e-4) {
        return vec3<f32>(0.0);
    }
    let p_alt = c + n * r_alt;
    let top = ray_sphere(c - p_alt, l, RT);
    let len = max(top.z, 0.0);
    let ds = len / f32(SUN_STEPS);
    var od = vec3<f32>(0.0);
    for (var i = 0; i < SUN_STEPS; i = i + 1) {
        let q = p_alt + l * (f32(i) + 0.5) * ds;
        let dn = density_at(q, c);
        od += (BETA_R * dn.r + vec3<f32>(BETA_M_EXT * dn.m) + BETA_O * dn.o) * ds;
    }
    // Slight grazing refraction airmass penalty when geometric ray dips slightly below tangent sphere.
    let sub_hor = max(-ndotl, 0.0);
    let extra_od = (BETA_R * 0.45 + vec3<f32>(BETA_M_EXT * 0.55) + BETA_O * 0.85) * (sub_hor * 0.14);
    return exp(-(od + extra_od)) * penumbra;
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

fn sample_cloud_density(uv: vec2<f32>, dx: vec2<f32>, dy: vec2<f32>) -> f32 {
    return textureSampleGrad(cloud_tex, earth_samp, vec2<f32>(fract(uv.x), clamp(uv.y, 0.001, 0.999)), dx, dy).r;
}

fn evolved_cloud_density(uv: vec2<f32>, dx: vec2<f32>, dy: vec2<f32>) -> f32 {
    let days = earth.centre_cam.w;
    let drift_u = fract(days * 0.0045);
    return sample_cloud_density(vec2<f32>(uv.x + drift_u, uv.y), dx, dy);
}

fn sample_drifting_cirrus(uv: vec2<f32>, abs_lat: f32, dx: vec2<f32>, dy: vec2<f32>) -> f32 {
    let days = earth.centre_cam.w;
    // Upper-troposphere jet stream drifts slightly faster eastward than main synoptic deck.
    let c_uv = vec2<f32>(fract(uv.x * 2.0 + days * 0.0095), fract(uv.y * 2.0));
    let raw = textureSampleGrad(cirrus_tex, earth_samp, c_uv, dx * 2.0, dy * 2.0).r;
    // Favor mid-latitude jet streams (22-62 deg) and tropical outflow belts; quiet over polar caps.
    let jet = 0.45 + 0.55 * exp(-pow((abs_lat - 0.68) / 0.34, 2.0));
    let polar_taper = 1.0 - smoothstep(1.18, 1.48, abs_lat);
    return raw * jet * polar_taper;
}

// Fast deterministic 3D value noise for wind-swell micro-variation.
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
    let a_avg = 0.5 * (ax + ay);
    let k = (a_avg + 1.0) * (a_avg + 1.0) * 0.125;
    let g_v = ndotv / (ndotv * (1.0 - k) + k);
    let g_l = ndotl / (ndotl * (1.0 - k) + k);
    return min((d_ggx * fresnel * g_v * g_l) / max(4.0 * ndotv * ndotl, 1e-3), 3.2) * ndotl;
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

    // Earth phase cosine: +1 = Full Earth (bright daylight EV), 0 = Quarter, -0.7 = thin Crescent (dark-hemisphere EV).
    let cam_from_earth = normalize(-c);
    let phase_cos = dot(cam_from_earth, l);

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

    // Smooth anti-aliased transition at perp == RG (zero 1 px limb seam/outline).
    let ground_cov = select(0.0, clamp((RG - perp) / w + 0.5, 0.0, 1.0), has_ground);

    // Evaluate thin, crisp cyan-blue Rayleigh outer limb (zero wide white bloom, zero fog over dark space).
    var limb_lit = vec3<f32>(0.0);
    if (ground_cov < 0.999) {
        let steps = max(i32(earth.params.w), 8);
        let sc_l = integrate(c, dir, l, t_enter, top.z, steps);
        let limb_t = clamp((perp - RG) / (RT - RG), 0.0, 1.0);
        let edge_fade = smoothstep(1.0, 0.0, limb_t);
        let n_limb = normalize(dir * b - c);
        let sun_limb = smoothstep(-0.10, 0.22, dot(n_limb, l));
        let meso_veil = exp(-limb_t * 3.4) * edge_fade * sun_limb * vec3<f32>(0.042, 0.160, 0.420) * sun_scale * 0.26;
        limb_lit = sc_l.inscat * vec3<f32>(0.34, 0.86, 1.48) * edge_fade * 1.24 + meso_veil;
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
        let body_n = vec3<f32>(
            dot(n, earth.axis_x.xyz),
            dot(n, earth.axis_y.xyz),
            dot(n, earth.axis_z.xyz),
        );
        let abs_lat = abs(asin(clamp(body_n.z, -1.0, 1.0)));
        let east = normalize(cross(earth.axis_z.xyz, n) + vec3<f32>(1e-5, 0.0, 0.0));
        let north = normalize(cross(n, east));

        // 1. Real 8K NASA BMNG surface albedo (tamed continental shelf collar + preserved reefs/bathymetry).
        let surf = textureSampleGrad(surface_tex, earth_samp, uv, dx, dy);
        let raw_albedo = surf.rgb;
        let mask_val = textureSampleGrad(mask_tex, earth_samp, uv, dx, dy).r;
        let land_mask = smoothstep(0.28, 0.72, clamp(mask_val, 0.0, 1.0));
        let ocean_mask = 1.0 - land_mask;

        // Physical orbital ocean reflectance (deep dark navy-sapphire + real BMNG bathymetry/reefs).
        let ocean_albedo = raw_albedo * vec3<f32>(0.42, 0.74, 1.24) + vec3<f32>(0.0003, 0.0018, 0.0092);

        // Pre-smoothed NASA GEBCO_08 tangent-space land normal (strictly zero over ocean, 0.14x over polar ice).
        let n_rg = textureSampleGrad(normal_tex, earth_samp, uv, dx, dy).rg * 2.0 - vec2<f32>(1.0);
        let n_z = sqrt(max(1.0 - dot(n_rg, n_rg), 0.0));
        let topo_n = normalize(east * (n_rg.x * 0.62) + north * (n_rg.y * 0.62) + n * n_z);

        let raw_min = min(raw_albedo.r, min(raw_albedo.g, raw_albedo.b));
        let polar_ice_mask = land_mask * smoothstep(0.92, 1.15, abs_lat) * smoothstep(0.32, 0.62, raw_min);
        let n_surf = normalize(mix(n, topo_n, land_mask));
        let ndotl_surf = dot(n_surf, l);
        let smooth_ice = mix(raw_albedo, vec3<f32>(0.62, 0.68, 0.76), 0.28);
        let land_albedo = mix(raw_albedo * vec3<f32>(0.96, 0.96, 0.92), smooth_ice, polar_ice_mask);
        let albedo = mix(land_albedo, ocean_albedo, ocean_mask);

        // Restrained wind-roughened anisotropic GGX ocean sunglint (strictly gated by ocean_mask & cloud_trans) + Fresnel sheen.
        let swell = vnoise3(body_n * 85.0) - 0.5;
        let trade_wind = 0.082 + 0.045 * cos(abs_lat * 2.0) + 0.014 * swell;
        let glint = ocean_ggx_sunglint(n, v, l, east, north, trade_wind * 1.28, trade_wind * 0.84) * 0.36 * ocean_mask;
        let fresnel_view = 0.02 + 0.98 * pow(1.0 - view_cos, 5.0);
        let ocean_sky_refl = vec3<f32>(0.0025, 0.020, 0.092) * fresnel_view * ocean_mask * smoothstep(-0.02, 0.22, ndotl);

        // 2. Volumetric Multi-Layer Cloud Deck (8K synoptic BC4 + 1024^2 drifting upper-altitude cirrus parallax layer).
        let c0 = evolved_cloud_density(uv, dx, dy);
        let view_tang = v - n * view_cos;
        let cirrus_uv = sphere_uv(normalize(n - view_tang * (CIRRUS_HEIGHT_RADII / max(view_cos, 0.28))));
        let c_cirrus_tex = sample_drifting_cirrus(cirrus_uv, abs_lat, dx, dy);
        let c_hi_syn = evolved_cloud_density(cirrus_uv, dx, dy);

        // Continuous Beer-Lambert optical depth tau for main deck (~7.5 km) and upper cirrus (~12.5 km).
        let tau_low = pow(clamp(c0, 0.0, 1.0), 1.48) * 2.75;
        // Independent wispy cirrus filaments + thin synoptic anvil outflow (attenuated where thick deck dominates).
        let cirrus_d = clamp(c_cirrus_tex * (0.28 + 0.55 * (1.0 - c0)) + max(c_hi_syn - 0.22, 0.0) * 0.35, 0.0, 1.0);
        let tau_cirrus = pow(cirrus_d, 1.75) * 0.34;
        let tau_total = tau_low + tau_cirrus;
        let cloud_trans = exp(-tau_total);
        let cov_low = 1.0 - exp(-tau_low);
        let cov_total = 1.0 - cloud_trans;

        // Projected cloud shadows onto ocean/land from ~7.5 km cloud altitude, naturally elongating in the low-sun belt.
        let sun_tang = l - n * ndotl;
        let shadow_reach = CLOUD_HEIGHT_RADII / max(ndotl, 0.14);
        let shadow_uv = sphere_uv(normalize(n + sun_tang * min(shadow_reach, 0.012)));
        let sh_c = evolved_cloud_density(shadow_uv, dx, dy);
        let sh_tau = pow(clamp(sh_c, 0.0, 1.0), 1.38) * 2.2;
        let low_sun_boost = mix(1.55, 1.0, smoothstep(0.05, 0.45, ndotl));
        let cloud_shadow = 1.0 - clamp(0.13 * low_sun_boost, 0.0, 0.24) * (1.0 - exp(-sh_tau)) * smoothstep(0.005, 0.14, ndotl);

        // Physical solar transmittance to surface (h = 0.5 km), main cloud deck (7.5 km), and cirrus (12.5 km)
        // via Rayleigh + Mie + Ozone Chappuis optical depth + 0.53 deg penumbra + ~0.65 deg grazing refraction.
        let sun_t_surf = sun_transmittance_at_alt(n, l, c, 0.5 / KM);
        let sun_t_cloud = sun_transmittance_at_alt(n, l, c, CLOUD_HEIGHT_RADII);
        let sun_t_cirrus = sun_transmittance_at_alt(n, l, c, CIRRUS_HEIGHT_RADII);

        // Tight, crisp surface terminator rolloff (no painted orange band; reddening comes strictly from sun_t_surf).
        let day_surf = max(ndotl_surf + 0.006, 0.0) * smoothstep(-0.016, 0.020, ndotl);
        // Smooth deep indigo-blue civil twilight scatter across 90-98 deg solar zenith angle (ndotl in [-0.14, +0.02]).
        let civil_twilight = smoothstep(-0.14, -0.025, ndotl) * (1.0 - smoothstep(0.0, 0.14, ndotl));
        let twilight_sky_fill = vec3<f32>(0.0010, 0.0048, 0.0240) * civil_twilight;
        let day_sky_fill = vec3<f32>(0.0004, 0.0055, 0.026) * smoothstep(-0.01, 0.22, ndotl);

        let surface_lit = (albedo * (day_surf * sun_t_surf * cloud_shadow + day_sky_fill + twilight_sky_fill)
            + vec3<f32>(glint) * sun_t_surf * cloud_trans
            + ocean_sky_refl) * sun_scale * 0.90;

        // Raking 4-tap directional cloud-top self-shadowing along L_sun (stronger relief in the low-sun belt).
        let sun_east = dot(l, east);
        let sun_south = -dot(l, north);
        let rake_scale = mix(1.65, 1.0, smoothstep(0.04, 0.52, ndotl));
        let step_dir = vec2<f32>(sun_east / max(cos(abs_lat), 0.30), sun_south) * (0.00125 * rake_scale);
        let s1 = evolved_cloud_density(uv + step_dir * 1.0, dx, dy);
        let s2 = evolved_cloud_density(uv + step_dir * 2.3, dx, dy);
        let s3 = evolved_cloud_density(uv + step_dir * 4.0, dx, dy);
        let s4 = evolved_cloud_density(uv + step_dir * 6.2, dx, dy);
        let occ = max(s1 - c0, 0.0) * 0.52
            + max(s2 - c0 * 0.95, 0.0) * 0.36
            + max(s3 - c0 * 0.88, 0.0) * 0.24
            + max(s4 - c0 * 0.80, 0.0) * 0.15;
        let tau_sun_cloud = occ * (3.6 * rake_scale) + (s1 * 0.26 + s2 * 0.18) * (1.0 - smoothstep(0.16, 0.70, ndotl));
        let beer = exp(-tau_sun_cloud);
        let powder = 1.0 - 0.38 * exp(-tau_low * 2.0);
        let self_shade = mix(0.24, 1.04, clamp(beer * (0.70 + 0.36 * powder), 0.0, 1.12));

        // Dual-lobe Henyey-Greenstein scattering (forward silver-lining + soft back-scatter).
        let mu_sc = dot(dir, l);
        let hg_dual = mix(phase_hg(mu_sc, -0.22), phase_hg(mu_sc, 0.62), 0.35);
        let phase_boost = clamp(0.82 + hg_dual * 1.10, 0.78, 1.24);

        // Main cloud deck lit at ~7.5 km altitude (stays warm-lit ~3.7 deg past surface terminator via sun_t_cloud!).
        let deck_elev = max(ndotl + 0.055, 0.0);
        let lambert_cloud = pow(clamp(deck_elev, 0.0, 1.0), 0.88);
        let direct_deck = sun_t_cloud * vec3<f32>(0.93, 0.97, 1.06) * lambert_cloud * self_shade * phase_boost;
        let rayleigh_sky_cloud = vec3<f32>(0.06, 0.12, 0.26) * (0.14 + 0.34 * max(ndotl, 0.0)) * smoothstep(-0.08, 0.12, ndotl)
            + vec3<f32>(0.008, 0.020, 0.068) * civil_twilight;
        let core_relief = 0.60 + 0.44 * pow(clamp(c0, 0.0, 1.0), 1.45);
        let deck_lit = (direct_deck + rayleigh_sky_cloud) * core_relief * sun_scale * 0.88;

        // Upper-altitude cirrus parallax layer lit at ~12.5 km (stays delicately warm-lit ~4.5 deg past terminator!).
        let cirrus_elev = max(ndotl + 0.072, 0.0);
        let direct_cirrus = sun_t_cirrus * vec3<f32>(0.94, 0.97, 1.05) * pow(clamp(cirrus_elev, 0.0, 1.0), 0.82) * phase_boost;
        let cirrus_lit = (direct_cirrus + vec3<f32>(0.010, 0.024, 0.072) * civil_twilight) * sun_scale * 0.78;

        let cloud_mix_w = clamp(tau_cirrus / max(tau_total, 1e-4), 0.0, 1.0);
        let cloud_lit = mix(deck_lit, cirrus_lit, cloud_mix_w * (1.0 - 0.65 * cov_low));

        // 3. Honest dynamic range for nightside city lights (NASA Black Marble 2016):
        //    Physically invisible at bright daylight exposure (phase_cos > -0.15); emerges naturally only
        //    when the dark hemisphere dominates exposure (thin crescent / New Earth).
        let night_mask = smoothstep(-0.025, -0.16, ndotl);
        let crescent_ev = smoothstep(-0.15, -0.78, phase_cos);
        let night_val = textureSampleGrad(night_tex, earth_samp, uv, dx, dy).r;
        // Strip Black Marble 2016's low-DN (~0.10-0.22) shaded-relief land background so ONLY true city clusters glow.
        let city_pins = pow(smoothstep(0.26, 0.90, night_val), 1.85);
        let city_lights = vec3<f32>(1.00, 0.74, 0.36) * (city_pins * land_mask * night_mask * cloud_trans * (0.001 + 0.55 * crescent_ev));

        // 4. Seamless aerial perspective & Rayleigh/Mie atmosphere over the disk.
        let sc = integrate(c, dir, l, t_enter, t, VIEW_STEPS);
        let cloud_view_trans = pow(max(sc.trans, vec3<f32>(1e-4)), vec3<f32>(0.32));
        let grazing = pow(1.0 - view_cos, 2.1);
        let atmo_disc = sc.inscat * mix(0.14, 0.98, grazing) * vec3<f32>(0.20, 0.68, 1.48);
        let ms = BETA_R / (BETA_R + vec3<f32>(BETA_M_EXT)) * MS_AMBIENT * smoothstep(-0.12, 0.14, ndotl) * sun_scale;
        disk_lit = (surface_lit * cloud_trans + city_lights) * sc.trans
            + cloud_lit * cov_total * cloud_view_trans
            + atmo_disc * (1.0 - 0.58 * cov_total)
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

// ============================================================================
// Phase 14b.1b: Earth-Proximity Globe, Atmosphere, Ocean, Night Lights & KSC 3D Mesh
// Uses @group(1) so vs_earth / fs_earth on @group(0) stay 100% untouched for `llo` parity.
// Standard right-handed Z-up ECEF: +X=(0N,0E), +Y=(0N,90E), +Z=North Pole.
// ============================================================================

struct EarthProxUniforms {
    view_proj: mat4x4<f32>,
    inv_view_proj: mat4x4<f32>,
    // xyz: unit camera direction in Z-up ECEF, w: R_E = 6_371_000.0
    cam_dir_re: vec4<f32>,
    // xyz: unit radial up at camera, w: h_cam_m (f64-derived)
    up_cam_h: vec4<f32>,
    // xyz: unit sun dir in Z-up ECEF, w: time_s
    sun_dir_time: vec4<f32>,
    // x: c_ground = h*(2R+h), y: c_atmo = (h-H_ATMO)*(2R+h+H_ATMO), z: r_cam, w: z_near
    spheres: vec4<f32>,
    // x: lat_min_rad, y: lat_max_rad, z: lon_min_rad, w: lon_max_rad
    ksc_bounds: vec4<f32>,
    // x: ksc_active (0/1), y: ksc_depth_bias, z: night_boost, w: coverage_bias
    params: vec4<f32>,
    // x: ksc_lat_rad, y: ksc_lon_rad, z: local_cumulus_boost, w: sun_scale
    ksc_extra: vec4<f32>,
};

@group(1) @binding(0) var<uniform> ep: EarthProxUniforms;
@group(1) @binding(1) var prox_albedo_tex: texture_2d<f32>;
@group(1) @binding(2) var prox_samp: sampler;
@group(1) @binding(3) var prox_normal_tex: texture_2d<f32>;
@group(1) @binding(4) var prox_mask_tex: texture_2d<f32>;
@group(1) @binding(5) var prox_night_tex: texture_2d<f32>;
@group(1) @binding(6) var prox_weather_tex: texture_2d<f32>;
@group(1) @binding(7) var prox_ksc_albedo_tex: texture_2d<f32>;
@group(1) @binding(8) var prox_ksc_mask_tex: texture_2d<f32>;
@group(1) @binding(9) var prox_clamp_samp: sampler;

const H_ATMO_PROX_M: f32 = 120000.0;
const H_R_PROX_M: f32 = 8000.0;
const H_M_PROX_M: f32 = 1200.0;
const OZONE_ALT_M: f32 = 22000.0;
const OZONE_HALF_M: f32 = 11000.0;
const BETA_R_M: vec3<f32> = vec3<f32>(5.8e-6, 13.5e-6, 33.1e-6);
const BETA_M_SCAT_M: f32 = 1.45e-6;
const BETA_M_EXT_M: f32 = 1.65e-6;
const BETA_O_M: vec3<f32> = vec3<f32>(0.65e-6, 1.88e-6, 0.08e-6);

struct ProxVsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_earth_prox_fullscreen(@builtin(vertex_index) vid: u32) -> ProxVsOut {
    let p = vec2<f32>(f32((vid << 1u) & 2u), f32(vid & 2u));
    var out: ProxVsOut;
    out.clip_pos = vec4<f32>(p * 2.0 - 1.0, 0.0, 1.0);
    out.uv = vec2<f32>(p.x, 1.0 - p.y);
    return out;
}

fn prox_alt_m(t: f32, b: f32, c_ground: f32, r_e: f32) -> f32 {
    let d2 = c_ground + t * (2.0 * b + t);
    let r = sqrt(max(r_e * r_e + d2, 1.0));
    return max(d2 / (r + r_e), 0.0);
}

fn prox_ecef_uv(n: vec3<f32>) -> vec2<f32> {
    let lon = atan2(n.y, n.x);
    let lat = asin(clamp(n.z, -1.0, 1.0));
    return vec2<f32>(0.5 + lon / (2.0 * PI), 0.5 - lat / PI);
}

fn prox_density(h_m: f32) -> Density {
    var d: Density;
    d.r = exp(-h_m / H_R_PROX_M);
    d.m = exp(-h_m / H_M_PROX_M);
    d.o = max(0.0, 1.0 - abs(h_m - OZONE_ALT_M) / OZONE_HALF_M);
    return d;
}

fn prox_sun_od(h_start_m: f32, n_up: vec3<f32>, l: vec3<f32>, r_e: f32) -> vec3<f32> {
    let r_p = r_e + h_start_m;
    let b = r_p * dot(n_up, l);
    let c_g = h_start_m * (2.0 * r_e + h_start_m);
    if (dot(n_up, l) < 0.0 && b * b - c_g > 0.0) {
        return vec3<f32>(1e3);
    }
    let c_a = (h_start_m - H_ATMO_PROX_M) * (2.0 * r_e + h_start_m + H_ATMO_PROX_M);
    let len = max(-b + sqrt(max(b * b - c_a, 0.0)), 0.0);
    let ds = len / 6.0;
    var od = vec3<f32>(0.0);
    for (var i = 0; i < 6; i = i + 1) {
        let s = (f32(i) + 0.5) * ds;
        let hs = prox_alt_m(s, b, c_g, r_e);
        let dn = prox_density(hs);
        od += (BETA_R_M * dn.r + vec3<f32>(BETA_M_EXT_M * dn.m) + BETA_O_M * dn.o) * ds;
    }
    return od;
}

fn prox_integrate(
    dir: vec3<f32>,
    l: vec3<f32>,
    t0: f32,
    t1: f32,
    b: f32,
    steps: i32,
) -> Scatter {
    let r_e = ep.cam_dir_re.w;
    let r_cam = ep.spheres.z;
    let cam_dir = ep.cam_dir_re.xyz;
    let c_g = ep.spheres.x;
    let ds = (t1 - t0) / f32(steps);
    let mu = dot(dir, l);
    let pr = phase_rayleigh(mu);
    let pm = phase_mie(mu, 0.78);
    var od_view = vec3<f32>(0.0);
    var sum = vec3<f32>(0.0);
    for (var i = 0; i < steps; i = i + 1) {
        let t = t0 + (f32(i) + 0.5) * ds;
        let h_m = prox_alt_m(t, b, c_g, r_e);
        let n_up = normalize(cam_dir * r_cam + dir * t);
        let dn = prox_density(h_m);
        let ext = BETA_R_M * dn.r + vec3<f32>(BETA_M_EXT_M * dn.m) + BETA_O_M * dn.o;
        let tv = exp(-(od_view + ext * ds * 0.5));
        let ts = exp(-prox_sun_od(h_m, n_up, l, r_e));
        sum += tv * ts * (BETA_R_M * dn.r * pr + vec3<f32>(BETA_M_SCAT_M * dn.m * pm)) * ds;
        od_view += ext * ds;
    }
    var out: Scatter;
    out.inscat = sum * ep.ksc_extra.w;
    out.trans = exp(-od_view);
    return out;
}

fn prox_ksc_local_shadow_cov(lat: f32, lon: f32, base_cov: f32) -> f32 {
    let boost = ep.ksc_extra.z;
    if (boost <= 0.001) {
        return base_cov;
    }
    let klat = ep.ksc_extra.x;
    let klon = ep.ksc_extra.y;
    let dlat = (lat - klat) * 111.32;
    let dlon = (lon - klon) * (111.32 * cos(klat));
    let r_km = sqrt(dlat * dlat + dlon * dlon);
    let mask = (1.0 - smoothstep(40.0, 190.0, r_km)) * boost;
    if (mask <= 0.001) {
        return base_cov;
    }
    let u_b = dlon * 0.90 + dlat * 0.42;
    let v_b = -dlon * 0.42 + dlat * 0.90;
    let cam_clear = smoothstep(7.0, 14.0, length(vec2<f32>(dlat + 29.8, dlon + 13.3)));
    let ksc_win = smoothstep(8.0, 20.0, length(vec2<f32>((dlat + 5.0) * 0.85, (dlon + 1.5) * 1.15)));
    let f1 = sin(u_b * 0.21 + sin(v_b * 0.13) * 1.4) * cos(v_b * 0.19 - sin(u_b * 0.11) * 1.2);
    let f2 = sin(u_b * 0.43 - v_b * 0.37 + 1.3) * 0.5 + 0.5;
    let raw_cells = clamp(f1 * 0.55 + 0.45 + (f2 - 0.5) * 0.35, 0.0, 1.0);
    let cells = smoothstep(0.46, 0.84, raw_cells);
    let local_c = clamp(cells * (0.28 + 0.72 * ksc_win) * cam_clear * 0.92, 0.0, 0.92);
    return mix(base_cov, local_c, mask);
}

fn prox_cloud_shadow(n: vec3<f32>, l: vec3<f32>, ndotl: f32) -> f32 {
    if (ndotl <= 0.005) {
        return 1.0;
    }
    let sun_tang = l - n * ndotl;
    let reach = min(4500.0 / max(ndotl, 0.14), 48000.0) / ep.cam_dir_re.w;
    let sn = normalize(n + sun_tang * reach);
    let suv = prox_ecef_uv(sn);
    let su = vec2<f32>(fract(suv.x + ep.sun_dir_time.w * 0.000018), clamp(suv.y, 0.001, 0.999));
    let w = textureSampleLevel(prox_weather_tex, prox_samp, su, 0.0);
    let base_cov = max(w.r + ep.params.w, max(w.g * 0.75, w.a * 0.35));
    let slat = asin(clamp(sn.z, -1.0, 1.0));
    let slon = atan2(sn.y, sn.x);
    let cov = clamp(prox_ksc_local_shadow_cov(slat, slon, base_cov), 0.0, 1.0);
    let sh = smoothstep(0.28, 0.85, cov);
    let low_sun = mix(1.25, 1.0, smoothstep(0.08, 0.45, ndotl));
    return 1.0 - clamp(0.54 * low_sun, 0.0, 0.68) * sh * smoothstep(0.005, 0.16, ndotl);
}

@fragment
fn fs_earth_proximity(in: ProxVsOut) -> FsOut {
    let ndc = vec2<f32>(in.uv.x * 2.0 - 1.0, 1.0 - in.uv.y * 2.0);
    let far_h = ep.inv_view_proj * vec4<f32>(ndc, 0.001, 1.0);
    let dir = normalize(far_h.xyz / max(abs(far_h.w), 1e-6));
    let v = -dir;
    let l = normalize(ep.sun_dir_time.xyz);
    let r_e = ep.cam_dir_re.w;
    let r_cam = ep.spheres.z;
    let h_cam = ep.up_cam_h.w;
    let cam_dir = ep.cam_dir_re.xyz;
    let b = r_cam * dot(ep.up_cam_h.xyz, dir);

    let disc_atmo = b * b - ep.spheres.y;
    let disc_gnd = b * b - ep.spheres.x;

    var out: FsOut;
    if (disc_atmo < 0.0) {
        out.color = vec4<f32>(0.0, 0.0, 0.0, 0.0);
        out.depth = 0.0;
        return out;
    }

    let s_a = sqrt(disc_atmo);
    let t_a0 = max(-b - s_a, 0.0);
    let t_a1 = -b + s_a;
    if (t_a1 <= 0.0) {
        out.color = vec4<f32>(0.0, 0.0, 0.0, 0.0);
        out.depth = 0.0;
        return out;
    }

    let has_g = disc_gnd >= 0.0 && (-b - sqrt(max(disc_gnd, 0.0))) > 0.0;
    let t_g = select(t_a1, -b - sqrt(max(disc_gnd, 0.0)), has_g);
    let n_g = normalize(cam_dir * r_cam + dir * t_g);
    let uv_raw = prox_ecef_uv(n_g);
    var dx = dpdx(uv_raw);
    var dy = dpdy(uv_raw);
    dx.x = dx.x - round(dx.x);
    dy.x = dy.x - round(dy.x);
    let uv = vec2<f32>(fract(uv_raw.x), clamp(uv_raw.y, 0.0005, 0.9995));

    if (!has_g) {
        // Outer crisp cyan-blue Rayleigh + Mie limb halo (zero bloom fog into space).
        let sc_l = prox_integrate(dir, l, t_a0, t_a1, b, 16);
        let d_min_2 = max(r_e * r_e + ep.spheres.x - b * b, r_e * r_e);
        let h_min = (d_min_2 - r_e * r_e) / (sqrt(d_min_2) + r_e);
        let limb_t = clamp(h_min / H_ATMO_PROX_M, 0.0, 1.0);
        let fade = smoothstep(1.0, 0.0, limb_t);
        let n_limb = normalize(cam_dir * r_cam + dir * max(-b, 0.0));
        let sun_limb = smoothstep(-0.18, 0.25, dot(n_limb, l));
        let haze_boost = exp(-limb_t * 3.8) * fade * sun_limb * vec3<f32>(0.028, 0.14, 0.44) * ep.ksc_extra.w * 0.20;
        let limb_col = sc_l.inscat * fade * 1.15 + haze_boost;
        out.color = vec4<f32>(min(limb_col, vec3<f32>(4.5)), 0.0);
        out.depth = 0.0;
        return out;
    }

    let n = n_g;
    let ndotl = dot(n, l);
    let view_cos = max(dot(n, v), 0.0);
    let abs_lat = abs(asin(clamp(n.z, -1.0, 1.0)));
    let east = normalize(vec3<f32>(-n.y, n.x, 0.0) + vec3<f32>(1e-5, 0.0, 0.0));
    let north = normalize(cross(n, east));

    // Real 8K BMNG albedo + sharp 8K ETOPO 2022 land/water mask + 4K GEBCO_08 land normal.
    let raw_albedo = textureSampleGrad(prox_albedo_tex, prox_samp, uv, dx, dy).rgb;
    let mask_val = textureSampleGrad(prox_mask_tex, prox_samp, uv, dx, dy).r;
    let land_mask = smoothstep(0.32, 0.68, clamp(mask_val, 0.0, 1.0));
    let ocean_mask = 1.0 - land_mask;

    let ocean_albedo = raw_albedo * vec3<f32>(0.24, 0.62, 1.18) + vec3<f32>(0.0008, 0.0045, 0.019);
    let n_rg = textureSampleGrad(prox_normal_tex, prox_samp, uv, dx, dy).rg * 2.0 - vec2<f32>(1.0);
    let n_z = sqrt(max(1.0 - dot(n_rg, n_rg), 0.0));
    let topo_n = normalize(east * (n_rg.x * 0.72) + north * (n_rg.y * 0.72) + n * n_z);
    let n_surf = normalize(mix(n, topo_n, land_mask));
    let ndotl_surf = dot(n_surf, l);

    // Subtle animated ocean ripples strictly on water (ocean_mask == 1).
    let w_p = n * 2400.0 + vec3<f32>(ep.sun_dir_time.w * 0.15, -ep.sun_dir_time.w * 0.11, 0.0);
    let wx = vnoise3(w_p) - 0.5;
    let wy = vnoise3(w_p + vec3<f32>(11.3, 4.7, 2.1)) - 0.5;
    let ocean_n = normalize(n + (east * wx + north * wy) * (0.045 * ocean_mask));
    let trade_wind = 0.068 + 0.032 * cos(abs_lat * 2.0);
    let glint = ocean_ggx_sunglint(ocean_n, v, l, east, north, trade_wind * 1.25, trade_wind * 0.85)
        * 0.55 * ocean_mask * smoothstep(0.0, 0.10, ndotl);
    let fresnel_v = 0.02 + 0.98 * pow(1.0 - view_cos, 5.0);
    let ocean_sky_refl = vec3<f32>(0.006, 0.028, 0.095) * fresnel_v * ocean_mask * smoothstep(-0.04, 0.20, ndotl);

    // Cloud shadows projected from real NASA weather map + KSC cumulus streets.
    let cloud_sh = prox_cloud_shadow(n, l, ndotl);
    // Sun transmittance at surface via Rayleigh + Mie + Ozone Chappuis.
    let sun_t = exp(-prox_sun_od(200.0, n, l, r_e));
    let penumbra = smoothstep(-0.014, 0.024, ndotl);
    let day_surf = max(ndotl_surf + 0.004, 0.0) * penumbra;
    let civil = smoothstep(-0.14, -0.02, ndotl) * (1.0 - smoothstep(0.0, 0.14, ndotl));
    let sky_fill = vec3<f32>(0.004, 0.012, 0.038) * smoothstep(-0.02, 0.24, ndotl)
        + vec3<f32>(0.002, 0.006, 0.024) * civil;

    let albedo = mix(raw_albedo * vec3<f32>(0.98, 0.97, 0.93), ocean_albedo, ocean_mask);
    let surf_lit = (albedo * (day_surf * sun_t * cloud_sh + sky_fill)
        + vec3<f32>(glint) * sun_t * cloud_sh
        + ocean_sky_refl) * ep.ksc_extra.w * 0.52;

    // Sharp 8K Black Marble city lights strictly masked to land + night side + cloud transmittance.
    let night_val = textureSampleGrad(prox_night_tex, prox_samp, uv, dx, dy).r;
    let city_raw = pow(smoothstep(0.08, 0.92, night_val), 1.60);
    let city_col = mix(vec3<f32>(1.00, 0.62, 0.22), vec3<f32>(1.00, 0.88, 0.66), smoothstep(0.35, 0.95, night_val));
    let w_here = textureSampleLevel(prox_weather_tex, prox_samp, vec2<f32>(fract(uv.x + ep.sun_dir_time.w * 0.000018), uv.y), 0.0);
    let local_cloud_occ = 1.0 - 0.82 * smoothstep(0.25, 0.88, max(w_here.r + ep.params.w, w_here.g * 0.65));
    let night_mask = smoothstep(0.035, -0.10, ndotl);
    let city_lights = city_col * (city_raw * land_mask * night_mask * local_cloud_occ * ep.params.z);

    // Physical Rayleigh + Mie + Ozone aerial perspective across the disk.
    let sc = prox_integrate(dir, l, t_a0, t_g, b, 12);
    let lit = (surf_lit + city_lights) * sc.trans + sc.inscat * mix(0.65, 1.05, pow(1.0 - view_cos, 1.8));

    let clip = ep.view_proj * vec4<f32>(dir * t_g, 1.0);
    var depth_val = clip.z / clip.w;
    if (ep.params.x > 0.5) {
        let lat = asin(clamp(n.z, -1.0, 1.0));
        let lon = atan2(n.y, n.x);
        if (lat >= ep.ksc_bounds.x && lat <= ep.ksc_bounds.y && lon >= ep.ksc_bounds.z && lon <= ep.ksc_bounds.w) {
            depth_val = max(depth_val - ep.params.y, 1e-6);
        }
    }
    let _unused_hcam = h_cam;
    out.color = vec4<f32>(min(lit, vec3<f32>(5.5)), 0.0);
    out.depth = depth_val;
    return out;
}

// ============================================================================
// Curved WGS84 KSC LC-39A 3D Terrain Mesh (513x513 L9 SRTM inner + 257x257 outer skirt)
// ============================================================================

struct KscVsIn {
    @location(0) pos_cam_rel: vec3<f32>,
    @location(1) normal_ecef: vec3<f32>,
    @location(2) uv: vec2<f32>,
    @location(3) elev_m: f32,
};

struct KscVsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) cam_rel: vec3<f32>,
    @location(1) normal_ecef: vec3<f32>,
    @location(2) uv: vec2<f32>,
    @location(3) elev_m: f32,
};

@vertex
fn vs_ksc_terrain(in: KscVsIn) -> KscVsOut {
    var out: KscVsOut;
    out.clip_pos = ep.view_proj * vec4<f32>(in.pos_cam_rel, 1.0);
    out.cam_rel = in.pos_cam_rel;
    out.normal_ecef = in.normal_ecef;
    out.uv = in.uv;
    out.elev_m = in.elev_m;
    return out;
}

@fragment
fn fs_ksc_terrain(in: KscVsOut) -> @location(0) vec4<f32> {
    let t_dist = max(length(in.cam_rel), 1.0);
    let dir = in.cam_rel / t_dist;
    let v = -dir;
    let l = normalize(ep.sun_dir_time.xyz);
    let r_e = ep.cam_dir_re.w;
    let r_cam = ep.spheres.z;
    let n_geo = normalize(in.normal_ecef);
    let n_up = normalize(ep.cam_dir_re.xyz * r_cam + in.cam_rel);
    let east = normalize(vec3<f32>(-n_up.y, n_up.x, 0.0) + vec3<f32>(1e-5, 0.0, 0.0));
    let north = normalize(cross(n_up, east));

    // UV is [0..1] inside the KSC L9 SRTM bounds (outside [0..1] = outer Florida/Atlantic skirt!).
    let in_inner = in.uv.x >= 0.0 && in.uv.x <= 1.0 && in.uv.y >= 0.0 && in.uv.y <= 1.0;
    let cuv = clamp(in.uv, vec2<f32>(0.001), vec2<f32>(0.999));
    let ksc_alb = textureSampleLevel(prox_ksc_albedo_tex, prox_clamp_samp, cuv, 0.0).rgb;
    let mt = 0.0011;
    let ksc_wcls = textureSampleLevel(prox_ksc_mask_tex, prox_clamp_samp, cuv, 0.0).r * 0.40
        + textureSampleLevel(prox_ksc_mask_tex, prox_clamp_samp, cuv + vec2<f32>( mt, 0.0), 0.0).r * 0.15
        + textureSampleLevel(prox_ksc_mask_tex, prox_clamp_samp, cuv + vec2<f32>(-mt, 0.0), 0.0).r * 0.15
        + textureSampleLevel(prox_ksc_mask_tex, prox_clamp_samp, cuv + vec2<f32>(0.0,  mt), 0.0).r * 0.15
        + textureSampleLevel(prox_ksc_mask_tex, prox_clamp_samp, cuv + vec2<f32>(0.0, -mt), 0.0).r * 0.15;

    let globe_uv_raw = prox_ecef_uv(n_up);
    let globe_uv = vec2<f32>(fract(globe_uv_raw.x), clamp(globe_uv_raw.y, 0.0005, 0.9995));
    let globe_alb = textureSampleLevel(prox_albedo_tex, prox_samp, globe_uv, 0.0).rgb;
    let globe_land = smoothstep(0.32, 0.68, textureSampleLevel(prox_mask_tex, prox_samp, globe_uv, 0.0).r);

    // Smooth edge blend from crisp SRTM KSC patch into the surrounding ETOPO globe skirt.
    let edge_d = min(min(in.uv.x, 1.0 - in.uv.x), min(in.uv.y, 1.0 - in.uv.y));
    let inner_blend = select(0.0, smoothstep(0.0, 0.045, edge_d), in_inner);

    let is_atlantic = mix(1.0 - globe_land, smoothstep(0.84, 0.96, ksc_wcls), inner_blend);
    let is_lagoon = select(0.0, smoothstep(0.48, 0.68, ksc_wcls) * (1.0 - smoothstep(0.76, 0.90, ksc_wcls)), in_inner) * inner_blend;
    let is_water = clamp(is_atlantic + is_lagoon, 0.0, 1.0);
    let is_land = 1.0 - is_water;

    // Micro-scale coastal wave / sandbar / marsh normal detail (eliminates smooth plastic look).
    let mp = in.cam_rel * 0.0038 + vec3<f32>(ep.sun_dir_time.w * 0.08, 0.0, 0.0);
    let m1 = vnoise3(mp) - 0.5;
    let m2 = vnoise3(mp * 2.7 + vec3<f32>(5.3, 1.7, 9.1)) - 0.5;
    let wave_n = normalize(n_up + (east * (m1 * 0.7 + m2 * 0.3) + north * (m2 * 0.8 - m1 * 0.2)) * mix(0.04, 0.14, is_atlantic));
    let land_micro = normalize(n_geo + (east * m1 + north * m2) * 0.06);
    let n_shade = normalize(mix(land_micro, wave_n, is_water));

    // Authentic Florida barrier island palette: lush Merritt Island scrub/wetland, bright Atlantic surf, turquoise lagoons.
    let base_land = mix(globe_alb, ksc_alb, inner_blend) * (0.90 + 0.22 * m1);
    let wet_green = vec3<f32>(0.08, 0.16, 0.09);
    let marsh_band = is_land * (1.0 - smoothstep(0.2, 2.2, abs(in.elev_m))) * smoothstep(0.15, 0.55, ksc_wcls);
    let sand_tint = vec3<f32>(0.62, 0.58, 0.45);
    let beach_band = is_land * (1.0 - smoothstep(0.4, 3.0, abs(in.elev_m))) * smoothstep(0.2, 0.6, in.uv.x);
    let land_col = mix(mix(base_land, wet_green, marsh_band * 0.55), sand_tint, beach_band * 0.22);

    // Subtle Atlantic coastal bathymetry tint + crisp shoreline surf foam.
    let atl_col = mix(vec3<f32>(0.020, 0.112, 0.195), vec3<f32>(0.008, 0.036, 0.115), smoothstep(0.0, 0.45, max(in.uv.x - 0.52, 0.0)));
    let lag_col = vec3<f32>(0.018, 0.082, 0.132);
    var water_col = mix(lag_col, atl_col, clamp(is_atlantic / max(is_water, 1e-4), 0.0, 1.0));
    let mask_l = textureSampleLevel(prox_ksc_mask_tex, prox_clamp_samp, cuv + vec2<f32>(-0.002, 0.0), 0.0).r;
    let mask_r = textureSampleLevel(prox_ksc_mask_tex, prox_clamp_samp, cuv + vec2<f32>( 0.002, 0.0), 0.0).r;
    let shore_grad = abs(mask_r - mask_l) * is_atlantic * inner_blend;
    let foam = smoothstep(0.18, 0.65, shore_grad);
    water_col = mix(water_col, vec3<f32>(0.62, 0.74, 0.82), foam * 0.55);

    let albedo = mix(land_col, water_col, is_water);
    let ndotl = dot(n_shade, l);
    let cloud_sh = prox_cloud_shadow(n_up, l, max(dot(n_up, l), 0.0));
    let sun_t = exp(-prox_sun_od(max(in.elev_m, 20.0), n_up, l, r_e));
    let glint = ocean_ggx_sunglint(wave_n, v, l, east, north, 0.075, 0.052) * 0.48 * is_water;
    let fresnel = 0.02 + 0.98 * pow(1.0 - max(dot(wave_n, v), 0.0), 5.0);
    let sky_refl = vec3<f32>(0.09, 0.24, 0.50) * fresnel * is_water;
    let sky_fill = vec3<f32>(0.032, 0.064, 0.132) * (0.4 + 0.6 * max(n_shade.z, 0.0));

    let local_lit = (albedo * (max(ndotl, 0.0) * sun_t * cloud_sh + sky_fill)
        + vec3<f32>(glint) * sun_t * cloud_sh
        + sky_refl) * ep.ksc_extra.w * 0.48;

    // Clean azure low-altitude Rayleigh aerial perspective toward the distant Atlantic horizon (zero olive tint).
    let haze_t = 1.0 - exp(-t_dist / 85000.0);
    let sun_h = smoothstep(-0.1, 0.3, dot(n_up, l));
    let sky_haze = vec3<f32>(0.24, 0.44, 0.76) * ep.ksc_extra.w * 0.26 * sun_h;
    let haze_col = mix(local_lit, sky_haze, clamp(haze_t * 0.78, 0.0, 0.85));
    let _unused_re = r_e;
    return vec4<f32>(min(haze_col, vec3<f32>(5.5)), 0.0);
}

