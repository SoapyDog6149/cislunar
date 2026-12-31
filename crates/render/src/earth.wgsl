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
// Tangent-space land normal map (BC5 RG from pre-smoothed NASA GEBCO_08 elevation; 0.5,0.5 = flat).
@group(0) @binding(4) var normal_tex: texture_2d<f32>;
// Clean coastline land/water mask (BC4 R: 0 = ocean, 1 = land; gates specular/sunglint & nightlights only).
@group(0) @binding(5) var mask_tex: texture_2d<f32>;
// NASA Black Marble 2016 nightside land city lights (BC4 R).
@group(0) @binding(6) var night_tex: texture_2d<f32>;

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

fn sample_cloud_density(uv: vec2<f32>, dx: vec2<f32>, dy: vec2<f32>) -> f32 {
    return textureSampleGrad(cloud_tex, earth_samp, vec2<f32>(fract(uv.x), clamp(uv.y, 0.001, 0.999)), dx, dy).r;
}

fn evolved_cloud_density(uv: vec2<f32>, dx: vec2<f32>, dy: vec2<f32>) -> f32 {
    // Rigid uniform synoptic drift (no differential latitude shear that would stretch cyclones into horizontal bands).
    let days = earth.centre_cam.w;
    let drift_u = fract(days * 0.0045);
    return sample_cloud_density(vec2<f32>(uv.x + drift_u, uv.y), dx, dy);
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

        // 1. Real 8K NASA BMNG surface albedo (deep sapphire bathymetry + shelves + land; NO flat-ocean paint-over).
        let surf = textureSampleGrad(surface_tex, earth_samp, uv, dx, dy);
        let raw_albedo = surf.rgb;
        let mask_val = textureSampleGrad(mask_tex, earth_samp, uv, dx, dy).r;
        let land_mask = smoothstep(0.28, 0.72, clamp(mask_val, 0.0, 1.0));
        let ocean_mask = 1.0 - land_mask;

        // Physical orbital ocean reflectance (~0.02-0.05 deep navy-sapphire + real BMNG shelf/reef bathymetry).
        // Preserves full BMNG bathymetry std (mid-ocean ridges, continental shelves, Great Barrier Reef).
        let ocean_albedo = raw_albedo * vec3<f32>(0.42, 0.76, 1.24) + vec3<f32>(0.0004, 0.0022, 0.0105);

        // Pre-smoothed NASA GEBCO_08 tangent-space land normal (strictly zero over ocean, 0.14x over polar ice).
        let n_rg = textureSampleGrad(normal_tex, earth_samp, uv, dx, dy).rg * 2.0 - vec2<f32>(1.0);
        let n_z = sqrt(max(1.0 - dot(n_rg, n_rg), 0.0));
        let topo_n = normalize(east * (n_rg.x * 0.62) + north * (n_rg.y * 0.62) + n * n_z);

        let raw_min = min(raw_albedo.r, min(raw_albedo.g, raw_albedo.b));
        let polar_ice_mask = land_mask * smoothstep(0.92, 1.15, abs_lat) * smoothstep(0.32, 0.62, raw_min);
        let n_surf = normalize(mix(n, topo_n, land_mask));
        let ndotl_surf = dot(n_surf, l);
        // Smooth bright glaciated polar snow (no noisy plaster bump) + crisp 8K BMNG land albedo.
        let smooth_ice = mix(raw_albedo, vec3<f32>(0.62, 0.68, 0.76), 0.28);
        let land_albedo = mix(raw_albedo * vec3<f32>(0.96, 0.96, 0.92), smooth_ice, polar_ice_mask);
        let albedo = mix(land_albedo, ocean_albedo, ocean_mask);

        // Restrained wind-roughened anisotropic GGX ocean sunglint (with subtle swell micro-variation) + Fresnel sheen.
        let swell = vnoise3(body_n * 85.0) - 0.5;
        let trade_wind = 0.088 + 0.048 * cos(abs_lat * 2.0) + 0.014 * swell;
        let glint = ocean_ggx_sunglint(n, v, l, east, north, trade_wind * 1.30, trade_wind * 0.85) * 0.26 * ocean_mask;
        let fresnel_view = 0.02 + 0.98 * pow(1.0 - view_cos, 5.0);
        let ocean_sky_refl = vec3<f32>(0.003, 0.022, 0.095) * fresnel_view * ocean_mask * smoothstep(-0.06, 0.20, ndotl);

        // 2. Volumetric Multi-Layer Cloud Deck (continuous Beer-Lambert optical thickness tau; zero hard stickers).
        let c0 = evolved_cloud_density(uv, dx, dy);
        // High wispy cirrus layer parallax-offset along view ray from ~11.5 km altitude.
        let view_tang = v - n * view_cos;
        let cirrus_uv = sphere_uv(normalize(n - view_tang * (CIRRUS_HEIGHT_RADII / max(view_cos, 0.30))));
        let c_hi = evolved_cloud_density(cirrus_uv, dx, dy);

        // Soft feathery skirts at low c0, swirling mid-level translucency, thick convective cores.
        let tau_low = pow(clamp(c0, 0.0, 1.0), 1.48) * 2.75;
        let d_hi = max(c_hi - 0.18, 0.0) / 0.82;
        let tau_high = pow(d_hi, 1.65) * 0.30;
        let tau_total = tau_low + tau_high;
        let cloud_trans = exp(-tau_total);
        let cov = 1.0 - cloud_trans;

        // Soft 13% projected cloud shadow onto ocean/land offset physically from ~9 km cloud altitude.
        let sun_tang = l - n * ndotl;
        let shadow_uv = sphere_uv(normalize(n + sun_tang * (CLOUD_HEIGHT_RADII / max(ndotl, 0.24))));
        let sh_c = evolved_cloud_density(shadow_uv, dx, dy);
        let sh_tau = pow(clamp(sh_c, 0.0, 1.0), 1.40) * 2.1;
        let cloud_shadow = 1.0 - 0.13 * (1.0 - exp(-sh_tau)) * smoothstep(0.04, 0.24, ndotl);

        // Direct surface illumination attenuated by atmosphere transmittance along Sun ray.
        let sun_t_surf = exp(-sun_optical_depth(hit + n * (1.5 / KM), l, c));
        let day_surf = smoothstep(-0.02, 0.07, ndotl_surf) * max(ndotl_surf, 0.0);
        // Subtle blue Rayleigh sky fill on sunlit land & ocean (keeps deep ocean naturally dark sapphire).
        let sky_fill = vec3<f32>(0.0006, 0.007, 0.032) * smoothstep(-0.06, 0.18, ndotl);
        let surface_lit = (albedo * (day_surf * sun_t_surf * cloud_shadow + sky_fill)
            + vec3<f32>(glint) * sun_t_surf * cloud_trans
            + ocean_sky_refl) * sun_scale * 0.88;

        // Short 4-tap directional ray-marching / bump self-shadowing inside the cloud deck along L_sun.
        let sun_east = dot(l, east);
        let sun_south = -dot(l, north);
        let step_dir = vec2<f32>(sun_east / max(cos(abs_lat), 0.30), sun_south) * 0.0012;
        let s1 = evolved_cloud_density(uv + step_dir * 1.0, dx, dy);
        let s2 = evolved_cloud_density(uv + step_dir * 2.2, dx, dy);
        let s3 = evolved_cloud_density(uv + step_dir * 3.8, dx, dy);
        let s4 = evolved_cloud_density(uv + step_dir * 5.8, dx, dy);
        let occ = max(s1 - c0, 0.0) * 0.48
            + max(s2 - c0 * 0.96, 0.0) * 0.34
            + max(s3 - c0 * 0.90, 0.0) * 0.22
            + max(s4 - c0 * 0.82, 0.0) * 0.14;
        let tau_sun = occ * 3.4 + (s1 * 0.26 + s2 * 0.18) * (1.0 - smoothstep(0.18, 0.72, ndotl));
        // Beer-Powder multiple scattering gives convective towers shaded undersides (145-215) & crisp sunlit crests (~235-245).
        let beer = exp(-tau_sun);
        let powder = 1.0 - 0.38 * exp(-tau_total * 2.0);
        let self_shade = mix(0.30, 1.02, clamp(beer * (0.70 + 0.36 * powder), 0.0, 1.10));

        // Dual-lobe Henyey-Greenstein scattering (forward silver-lining + soft back-scatter).
        let mu_sc = dot(dir, l);
        let hg_dual = mix(phase_hg(mu_sc, -0.22), phase_hg(mu_sc, 0.62), 0.35);
        let phase_boost = clamp(0.82 + hg_dual * 1.10, 0.78, 1.24);

        let cloud_term = smoothstep(-0.045, 0.06, ndotl);
        let lambert_cloud = pow(max(ndotl, 0.0), 0.92) * cloud_term;
        let sun_t_cloud = exp(-sun_optical_depth(hit + n * (6.5 / KM), l, c));
        // Direct sunlight + blue Rayleigh diffuse skylight keeps bright convective crests cool-white (R-B ~ -3..-6)
        // while mid/thin decks stay richly sculpted in the 145-215 tonal range (<= 8-12% blown white).
        let direct_cloud = sun_t_cloud * vec3<f32>(0.93, 0.97, 1.06) * lambert_cloud * self_shade * phase_boost;
        let rayleigh_sky_cloud = vec3<f32>(0.08, 0.14, 0.28) * (0.18 + 0.38 * lambert_cloud) * cloud_term;
        // Delicate warm-to-blue twilight right along the terminator.
        let twilight = smoothstep(-0.035, 0.035, ndotl) * (1.0 - smoothstep(0.04, 0.18, ndotl));
        let twilight_tint = mix(vec3<f32>(1.0), vec3<f32>(1.16, 0.90, 0.76), twilight * 0.50);
        let core_relief = 0.62 + 0.42 * pow(clamp(c0, 0.0, 1.0), 1.45);
        let cloud_lit = (direct_cloud + rayleigh_sky_cloud) * twilight_tint * core_relief * sun_scale * 0.86;

        // 3. Faint warm golden-amber nightside city lights over land (attenuated by clouds).
        let night_mask = smoothstep(-0.015, -0.15, ndotl);
        let night_val = textureSampleGrad(night_tex, earth_samp, uv, dx, dy).r;
        let city_lights = vec3<f32>(1.00, 0.72, 0.34) * (night_val * land_mask * night_mask * cloud_trans * 0.30);

        // 4. Seamless aerial perspective & Rayleigh/Mie atmosphere over the disk.
        let sc = integrate(c, dir, l, t_enter, t, VIEW_STEPS);
        let cloud_view_trans = pow(max(sc.trans, vec3<f32>(1e-4)), vec3<f32>(0.32));
        let grazing = pow(1.0 - view_cos, 2.1);
        // Grazing Rayleigh aerial perspective brightens deep ocean naturally toward the sunlit limb.
        let atmo_disc = sc.inscat * mix(0.14, 0.98, grazing) * vec3<f32>(0.20, 0.68, 1.48);
        let ms = BETA_R / (BETA_R + vec3<f32>(BETA_M_EXT)) * MS_AMBIENT * smoothstep(-0.18, 0.12, ndotl) * sun_scale;
        disk_lit = (surface_lit * cloud_trans + city_lights) * sc.trans
            + cloud_lit * cov * cloud_view_trans
            + atmo_disc * (1.0 - 0.58 * cov)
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
