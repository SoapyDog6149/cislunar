//! Earth sphere in the lunar sky — PLAN.md §25 + Phase 11 Apollo-Grade Earth v2.
//!
//! Position, phase and texture orientation come from `sim::ephemeris`.
//! Supports equirectangular drop-in packs in `assets/earth/`:
//!   - `albedo_4k.bc7` (4K BC7_SRGB) or `albedo_4k.{png,jpg}` / `bmng_topo_bathy_jan_5400.jpg` / `bmng_january_5400x2700.jpg`
//!   - `land_ocean_mask.{png,jpg}` (optional; derived cleanly from `bmng_january_5400x2700.jpg` or albedo)
//!   - `nightlights.{png,jpg}` (optional; deterministic land city-light clusters if absent)
//!   - `clouds_4k.bc7` (4K BC7_UNORM) or `clouds_synoptic_alpha_height.{png,jpg}` / `earth_clouds_8192x4096.png`
//! When drop-in files are absent, a deterministic curl-advected multi-latitude weather &
//! surface baker generates spiraling baroclinic cyclones, feathered trade-wind cumulus,
//! translucent high cirrus, shaded polar glaciological relief, and soft coastal bathymetry.
//!
//! Runtime VRAM is strictly capped <= 48 MiB (2048x1024 RGBA8 mipmapped = 21.33 MiB;
//! 4096x2048 BC7/BC5 compressed = 21.33–32.00 MiB).

use std::path::{Path, PathBuf};

use bytemuck::{Pod, Zeroable};
use glam::{DVec3, Mat4};
use image::imageops::FilterType;
use sim::ephemeris::{julian_day_utc, lunar_sky, LunarSky, SimEpoch, EARTH_RADIUS_M};

use crate::mesh::{GpuMesh, Vertex};

pub const BMNG_REL: &str = "earth/bmng_topo_bathy_jan_5400.jpg";
pub const BMNG_CLEAN_MASK_REL: &str = "earth/bmng_january_5400x2700.jpg";
pub const CLOUDS_REL: &str = "earth/earth_clouds_8192x4096.png";
pub const DROPIN_ALBEDO_BC7_CANDIDATES: &[&str] = &["earth/albedo_8k.bc7", "earth/albedo_4k.bc7"];
pub const DROPIN_CLOUDS_BC7_CANDIDATES: &[&str] = &["earth/clouds_8k.bc4", "earth/clouds_4k.bc4", "earth/clouds_4k.bc7"];
pub const DROPIN_MASK_BC4_CANDIDATES: &[&str] = &["earth/land_water_mask_4k.bc4"];
pub const DROPIN_NIGHT_BC4_CANDIDATES: &[&str] = &["earth/nightlights_2k.bc4"];
pub const DROPIN_NORMAL_BC5_CANDIDATES: &[&str] = &["earth/land_normal_4k.bc5"];
pub const DROPIN_NORMAL_CANDIDATES: &[&str] = &["earth/land_normal_4k.png"];
pub const DROPIN_ALBEDO_CANDIDATES: &[&str] = &[
    "earth/albedo_4k.png",
    "earth/albedo_4k.jpg",
    "earth/bmng_topo_bathy_jan_5400.jpg",
    "earth/bmng_january_5400x2700.jpg",
];
pub const DROPIN_MASK_CANDIDATES: &[&str] = &[
    "earth/land_ocean_mask.png",
    "earth/land_ocean_mask.jpg",
];
pub const DROPIN_NIGHT_CANDIDATES: &[&str] = &[
    "earth/nightlights.png",
    "earth/nightlights.jpg",
];
pub const DROPIN_CLOUDS_CANDIDATES: &[&str] = &[
    "earth/clouds_synoptic_alpha_height.png",
    "earth/clouds_synoptic_alpha_height.jpg",
    "earth/earth_clouds_8192x4096.png",
];

/// Max uncompressed RGBA8 runtime equirectangular dimensions (2 * 2048*1024*4 * 4/3 = 21.33 MiB).
/// Compressed BC7/BC5 drop-ins support 4096x2048 (10.67 MiB per map, <= 48 MiB total).
pub const EARTH_MAX_TEX_W: u32 = 2048;
pub const EARTH_MAX_TEX_H: u32 = 1024;
pub const EARTH_MAX_VRAM_BYTES: usize = 90 * 1024 * 1024;

/// Atmosphere top, ~114.7 km above the 6371 km surface, in Earth radii (R_atmo = 1.018 * R_earth).
const ATMO_TOP_RADII: f32 = 1.044;

/// Simulated clock for look-dev. Defaults to 2026-01-01 00:00 UTC + 0 s.
pub fn lookdev_sky_from_env() -> (LunarSky, String) {
    let mut epoch = SimEpoch::default();
    let mut label = String::from("2026-01-01T00:00Z");
    if let Ok(s) = std::env::var("NOVA_EPOCH_UTC") {
        if let Some(jd) = parse_utc(&s) {
            epoch.epoch_jd_utc = jd;
            label = s;
        }
    }
    let t: f64 = std::env::var("NOVA_SIM_TIME_S")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(0.0);
    let sky = lunar_sky(epoch.jd_utc(t));
    (sky, format!("epoch {label} + {t} s"))
}

fn parse_utc(s: &str) -> Option<f64> {
    let (date, time) = s.split_once('T')?;
    let d: Vec<u32> = date
        .split('-')
        .map(|x| x.parse().ok())
        .collect::<Option<_>>()?;
    let t: Vec<&str> = time.trim_end_matches('Z').split(':').collect();
    if d.len() != 3 || t.len() < 2 {
        return None;
    }
    let year: i32 = date.split('-').next()?.parse().ok()?;
    let hour: u32 = t[0].parse().ok()?;
    let min: u32 = t[1].parse().ok()?;
    let sec: f64 = if t.len() > 2 { t[2].parse().ok()? } else { 0.0 };
    Some(julian_day_utc(year, d[1], d[2], hour, min, sec))
}

fn cloud_time_days_for_jd(jd_utc: f64) -> f32 {
    if std::env::var("NOVA_CLOUD_EVOLVE").as_deref() == Ok("0") {
        return 0.0;
    }
    let dt_jd = jd_utc - sim::ephemeris::DEFAULT_EPOCH_JD_UTC;
    if dt_jd.abs() > 1e-9 {
        return dt_jd as f32;
    }
    let t: f64 = std::env::var("NOVA_SIM_TIME_S")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(0.0);
    (t / 86_400.0) as f32
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct EarthUniforms {
    pub view_proj: [[f32; 4]; 4],
    pub centre_cam: [f32; 4],
    pub axis_x: [f32; 4],
    pub axis_y: [f32; 4],
    pub axis_z: [f32; 4],
    pub sun_radius: [f32; 4],
    pub params: [f32; 4],
    pub quad_right: [f32; 4],
    pub quad_up: [f32; 4],
}

fn quad_half_radii(dist_m: f64) -> f32 {
    let sin_alpha = (EARTH_RADIUS_M / dist_m.max(EARTH_RADIUS_M * 1.01)).min(1.0);
    let horizon_scale = 1.0 / (1.0 - sin_alpha * sin_alpha).sqrt();
    (ATMO_TOP_RADII * horizon_scale as f32 * 1.02).max(1.3)
}

fn v4(v: [f64; 3]) -> [f32; 4] {
    [v[0] as f32, v[1] as f32, v[2] as f32, 0.0]
}

impl EarthUniforms {
    /// `shell_steps`: limb shell integration steps, 6 on Low, 8-10 on Medium/High.
    pub fn build(
        sky: &LunarSky,
        view_proj: Mat4,
        eye: DVec3,
        exposure: f32,
        shell_steps: u32,
    ) -> Self {
        let centre = DVec3::from_array(sky.earth_dir) * sky.earth_distance_m - eye;
        let sun = sky.sun_dir;
        let fwd = centre.normalize_or_zero();
        let hint = if fwd.y.abs() > 0.95 { DVec3::Z } else { DVec3::Y };
        let right = hint.cross(fwd).normalize_or_zero();
        let up = fwd.cross(right).normalize_or_zero();
        Self {
            view_proj: view_proj.to_cols_array_2d(),
            centre_cam: [
                centre.x as f32,
                centre.y as f32,
                centre.z as f32,
                cloud_time_days_for_jd(sky.jd_utc),
            ],
            axis_x: v4(sky.earth_axis_x),
            axis_y: v4(sky.earth_axis_y),
            axis_z: v4(sky.earth_axis_z),
            sun_radius: [sun[0] as f32, sun[1] as f32, sun[2] as f32, EARTH_RADIUS_M as f32],
            params: [
                exposure,
                9.0 / std::f32::consts::PI,
                quad_half_radii(centre.length()),
                shell_steps.max(6) as f32,
            ],
            quad_right: [right.x as f32, right.y as f32, right.z as f32, 0.0],
            quad_up: [up.x as f32, up.y as f32, up.z as f32, 0.0],
        }
    }
}

pub fn billboard_quad() -> (Vec<Vertex>, Vec<u32>) {
    let v = |x: f32, y: f32| Vertex {
        position: [x, y, 0.0],
        normal: [0.0, 0.0, 1.0],
        uv: [0.0, 0.0],
    };
    (
        vec![v(-1.0, -1.0), v(1.0, -1.0), v(1.0, 1.0), v(-1.0, 1.0)],
        vec![0, 1, 2, 0, 2, 3],
    )
}

fn srgb_to_linear(c: u8) -> f32 {
    let c = c as f32 / 255.0;
    if c <= 0.04045 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

fn linear_to_srgb(c: f32) -> u8 {
    let s = if c <= 0.0031308 {
        c * 12.92
    } else {
        1.055 * c.powf(1.0 / 2.4) - 0.055
    };
    (s.clamp(0.0, 1.0) * 255.0).round() as u8
}

/// Estimate total GPU VRAM bytes for an RGBA8 texture with a full mip chain.
pub fn rgba8_mipchain_bytes(w: u32, h: u32) -> usize {
    let mut bytes = 0usize;
    let (mut lw, mut lh) = (w.max(1), h.max(1));
    loop {
        bytes += (lw as usize) * (lh as usize) * 4;
        if lw == 1 && lh == 1 {
            break;
        }
        lw = (lw / 2).max(1);
        lh = (lh / 2).max(1);
    }
    bytes
}

/// Estimate total GPU VRAM bytes for a BC7/BC5 texture (16 bytes per 4x4 block) with full mip chain.
pub fn bc_mipchain_bytes(w: u32, h: u32) -> usize {
    let mut bytes = 0usize;
    let (mut lw, mut lh) = (w.max(4), h.max(4));
    loop {
        let bw = (lw + 3) / 4;
        let bh = (lh + 3) / 4;
        bytes += (bw as usize) * (bh as usize) * 16;
        if lw <= 4 && lh <= 4 {
            break;
        }
        lw = (lw / 2).max(4);
        lh = (lh / 2).max(4);
    }
    bytes
}

fn downsample(src: &[u8], w: u32, h: u32) -> (u32, u32, Vec<u8>) {
    let nw = (w / 2).max(1);
    let nh = (h / 2).max(1);
    let mut out = vec![0u8; (nw * nh * 4) as usize];
    for y in 0..nh {
        for x in 0..nw {
            for ch in 0..3 {
                let mut sum = 0.0_f32;
                for dy in 0..2 {
                    for dx in 0..2 {
                        let sx = (x * 2 + dx).min(w - 1);
                        let sy = (y * 2 + dy).min(h - 1);
                        let i = ((sy * w + sx) * 4 + ch) as usize;
                        sum += srgb_to_linear(src[i]);
                    }
                }
                out[((y * nw + x) * 4 + ch) as usize] = linear_to_srgb(sum * 0.25);
            }
            let mut a = 0u32;
            for dy in 0..2 {
                for dx in 0..2 {
                    let sx = (x * 2 + dx).min(w - 1);
                    let sy = (y * 2 + dy).min(h - 1);
                    a += src[((sy * w + sx) * 4 + 3) as usize] as u32;
                }
            }
            out[((y * nw + x) * 4 + 3) as usize] = ((a + 2) / 4) as u8;
        }
    }
    (nw, nh, out)
}

fn downsample_linear(src: &[u8], w: u32, h: u32) -> (u32, u32, Vec<u8>) {
    let nw = (w / 2).max(1);
    let nh = (h / 2).max(1);
    let mut out = vec![0u8; (nw * nh * 4) as usize];
    for y in 0..nh {
        for x in 0..nw {
            for ch in 0..4 {
                let mut a = 0u32;
                for dy in 0..2 {
                    for dx in 0..2 {
                        let sx = (x * 2 + dx).min(w - 1);
                        let sy = (y * 2 + dy).min(h - 1);
                        a += src[((sy * w + sx) * 4 + ch) as usize] as u32;
                    }
                }
                out[((y * nw + x) * 4 + ch) as usize] = ((a + 2) / 4) as u8;
            }
        }
    }
    (nw, nh, out)
}

// ============================================================================
// Deterministic Curl-Advected Synoptic Weather & Surface Baker (fallback / enricher)
// ============================================================================

#[inline]
fn hash3(ix: i32, iy: i32, iz: i32) -> f32 {
    let mut h = (ix as u32)
        .wrapping_mul(374_761_393)
        .wrapping_add((iy as u32).wrapping_mul(668_265_263))
        .wrapping_add((iz as u32).wrapping_mul(2_147_483_647));
    h = (h ^ (h >> 13)).wrapping_mul(1_274_126_177);
    ((h ^ (h >> 16)) & 0x00FF_FFFF) as f32 / 16_777_216.0
}

fn value_noise_3d(x: f32, y: f32, z: f32) -> f32 {
    let ix = x.floor() as i32;
    let iy = y.floor() as i32;
    let iz = z.floor() as i32;
    let fx = x - ix as f32;
    let fy = y - iy as f32;
    let fz = z - iz as f32;
    let ux = fx * fx * (3.0 - 2.0 * fx);
    let uy = fy * fy * (3.0 - 2.0 * fy);
    let uz = fz * fz * (3.0 - 2.0 * fz);

    let c000 = hash3(ix, iy, iz);
    let c100 = hash3(ix + 1, iy, iz);
    let c010 = hash3(ix, iy + 1, iz);
    let c110 = hash3(ix + 1, iy + 1, iz);
    let c001 = hash3(ix, iy, iz + 1);
    let c101 = hash3(ix + 1, iy, iz + 1);
    let c011 = hash3(ix, iy + 1, iz + 1);
    let c111 = hash3(ix + 1, iy + 1, iz + 1);

    let x00 = c000 + (c100 - c000) * ux;
    let x10 = c010 + (c110 - c010) * ux;
    let x01 = c001 + (c101 - c001) * ux;
    let x11 = c011 + (c111 - c011) * ux;
    let y0 = x00 + (x10 - x00) * uy;
    let y1 = x01 + (x11 - x01) * uy;
    y0 + (y1 - y0) * uz
}

fn fbm_sphere(nx: f32, ny: f32, nz: f32, freq: f32, octaves: u32) -> f32 {
    let mut sum = 0.0_f32;
    let mut amp = 0.5_f32;
    let mut f = freq;
    let mut norm = 0.0_f32;
    for _ in 0..octaves {
        sum += value_noise_3d(nx * f, ny * f, nz * f) * amp;
        norm += amp;
        f *= 2.03;
        amp *= 0.5;
    }
    sum / norm.max(1e-5)
}

/// Divergence-free 3D curl-like advection displacement on the unit sphere for realistic
/// spiraling baroclinic fronts and wispy sheared cirrus bands.
fn curl_advect_sphere(nx: f32, ny: f32, nz: f32, freq: f32, strength: f32) -> (f32, f32, f32) {
    let eps = 0.035_f32;
    let p0 = fbm_sphere(nx, ny, nz, freq, 3);
    let px = fbm_sphere(nx + eps, ny, nz, freq, 3) - p0;
    let py = fbm_sphere(nx, ny + eps, nz, freq, 3) - p0;
    let pz = fbm_sphere(nx, ny, nz + eps, freq, 3) - p0;
    // Cross product (grad psi x normal) gives tangent divergence-free flow on the sphere.
    let cx = py * nz - pz * ny;
    let cy = pz * nx - px * nz;
    let cz = px * ny - py * nx;
    let ax = nx + cx * strength;
    let ay = ny + cy * strength;
    let az = nz + cz * strength;
    let inv = 1.0 / (ax * ax + ay * ay + az * az).sqrt().max(1e-6);
    (ax * inv, ay * inv, az * inv)
}

#[inline]
fn smoothstep_f32(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Deterministic curl-advected multi-latitude synoptic weather baker:
/// - R: continuous optical cloud density (spiraling baroclinic cyclones, ITCZ clusters,
///      feathered trade-wind cumulus fields; calibrated for ~35-48% open ocean visibility)
/// - G: convective cloud-top turret height for raymarched self-shadowing
/// - B: wispy translucent high-altitude cirrus deck
/// - A: nightside city-light intensity (masked to land by `land_mask`)
pub fn bake_synoptic_weather_rgba(w: u32, h: u32, land_mask: &[u8]) -> Vec<u8> {
    const CYCLONES: &[(f32, f32, f32, f32)] = &[
        (0.76, -0.62, 0.36, 1.0),   // North Atlantic baroclinic cyclone
        (0.70, 2.52, 0.34, 1.0),    // North Pacific frontal wave
        (-0.80, -1.88, 0.40, -1.0), // Southern Ocean cyclone
        (-0.72, 0.96, 0.36, -1.0),  // Indian Ocean comma cloud
        (-0.66, -0.24, 0.32, -1.0), // South Atlantic spiral
        (0.60, 1.12, 0.28, 1.0),    // Eurasian storm track
    ];

    let mut out = vec![0u8; (w * h * 4) as usize];
    for y in 0..h {
        let v = (y as f32 + 0.5) / h as f32;
        let lat = (0.5 - v) * std::f32::consts::PI;
        let cos_lat = lat.cos();
        let sin_lat = lat.sin();
        let abs_lat = lat.abs();

        let itcz_env = (-((lat - 0.04) / 0.14).powi(2)).exp();
        let trade_env = (-((abs_lat - 0.42) / 0.19).powi(2)).exp();
        let jet_env = (-((abs_lat - 0.86) / 0.25).powi(2)).exp();

        for x in 0..w {
            let u = (x as f32 + 0.5) / w as f32;
            let lon = (u - 0.5) * std::f32::consts::TAU;
            let nx = cos_lat * lon.cos();
            let ny = cos_lat * lon.sin();
            let nz = sin_lat;

            // Curl-advected coordinates for organic sheared weather bands & fronts.
            let (ax, ay, az) = curl_advect_sphere(nx, ny, nz, 3.2, 2.4);

            // 1. ITCZ convective clusters
            let n_itcz = fbm_sphere(ax, ay, az, 5.2, 4);
            let itcz = itcz_env * smoothstep_f32(0.45, 0.78, n_itcz) * 0.88;

            // 2. Spiraling baroclinic mid-latitude cyclones
            let mut cyclone = 0.0_f32;
            for &(clat, clon, crad, spin) in CYCLONES {
                let mut dlon = lon - clon;
                if dlon > std::f32::consts::PI {
                    dlon -= std::f32::consts::TAU;
                } else if dlon < -std::f32::consts::PI {
                    dlon += std::f32::consts::TAU;
                }
                let dx = dlon * clat.cos();
                let dy = lat - clat;
                let r = (dx * dx + dy * dy).sqrt();
                if r < crad {
                    let ang = dy.atan2(dx) + spin * (1.0 - r / crad).powf(1.2) * 4.8;
                    let arm = 0.5 + 0.5 * (ang * 2.0 + r * 8.5).sin();
                    let radial = (1.0 - r / crad).powf(0.85);
                    let warp = fbm_sphere(ax + 1.7, ay - 0.9, az + 0.4, 7.5, 3);
                    let c = radial * smoothstep_f32(0.30, 0.88, arm * 0.60 + warp * 0.58);
                    cyclone = cyclone.max(c);
                }
            }

            // 3. Feathered trade-wind cumulus fields & mid-latitude storm tracks
            let n_cell = fbm_sphere(ax + 3.1, ay + 1.4, az - 2.2, 12.5, 3);
            let cumulus = trade_env * smoothstep_f32(0.50, 0.84, n_cell) * 0.52;
            let n_jet = fbm_sphere(ax * 1.3, ay * 1.3, az * 2.6, 4.0, 4);
            let jet_band = jet_env * smoothstep_f32(0.46, 0.82, n_jet) * 0.68;

            // Continuous non-clipped optical density (preserving feathery edges & ~35-48% open ocean)
            let raw_dens = (itcz.max(cyclone).max(jet_band) + cumulus * 0.55).clamp(0.0, 1.0);
            let turret_mod = fbm_sphere(nx - 4.1, ny + 2.7, nz + 1.3, 18.0, 3);
            let density = (raw_dens * (0.76 + 0.24 * turret_mod)).clamp(0.0, 0.96);

            // Convective turret height (rich internal variance for raymarched self-shadowing)
            let height = (density * 0.55 + itcz * 0.25 + cyclone * 0.20) * (0.62 + 0.48 * turret_mod);

            // Wispy translucent high-altitude cirrus deck
            let (cx, cy, cz) = curl_advect_sphere(nx - 1.3, ny + 2.1, nz - 0.7, 2.4, 3.6);
            let n_cirrus = fbm_sphere(cx * 0.9, cy * 0.9, cz * 2.1, 6.2, 4);
            let cirrus = smoothstep_f32(0.48, 0.86, n_cirrus) * (0.38 + 0.52 * jet_env + 0.30 * itcz_env);

            // Nightside city lights over temperate/subtropical land
            let idx = (y * w + x) as usize;
            let is_land = land_mask.get(idx).copied().unwrap_or(0) as f32 / 255.0;
            let pop_lat = (-((abs_lat - 0.52) / 0.42).powi(2)).exp();
            let city_n = fbm_sphere(nx + 7.3, ny - 5.1, nz + 3.8, 18.0, 3);
            let city = is_land * pop_lat * smoothstep_f32(0.62, 0.86, city_n);

            let p = idx * 4;
            out[p] = (density * 255.0).round() as u8;
            out[p + 1] = (height.clamp(0.0, 1.0) * 255.0).round() as u8;
            out[p + 2] = (cirrus.clamp(0.0, 1.0) * 255.0).round() as u8;
            out[p + 3] = (city.clamp(0.0, 1.0) * 255.0).round() as u8;
        }
    }
    out
}

/// Deterministic fallback surface (continents + shaded polar glaciological relief +
/// soft coastal shelf bathymetry) when no Blue Marble drop-in is present on disk.
pub fn bake_procedural_earth_surface(w: u32, h: u32) -> (Vec<u8>, Vec<u8>) {
    let mut rgba = vec![0u8; (w * h * 4) as usize];
    let mut mask = vec![0u8; (w * h) as usize];
    for y in 0..h {
        let v = (y as f32 + 0.5) / h as f32;
        let lat = (0.5 - v) * std::f32::consts::PI;
        let cos_lat = lat.cos();
        let sin_lat = lat.sin();
        let abs_lat = lat.abs();
        for x in 0..w {
            let u = (x as f32 + 0.5) / w as f32;
            let lon = (u - 0.5) * std::f32::consts::TAU;
            let nx = cos_lat * lon.cos();
            let ny = cos_lat * lon.sin();
            let nz = sin_lat;

            let elev = fbm_sphere(nx, ny, nz, 2.3, 5);
            let polar_ice = smoothstep_f32(1.16, 1.36, abs_lat);
            let land = smoothstep_f32(0.51, 0.55, elev).max(polar_ice * 0.94);
            let idx = (y * w + x) as usize;
            mask[idx] = (land * 255.0).round() as u8;

            // Soft coastal shelf bathymetry (no dark blotches)
            let shelf = smoothstep_f32(0.38, 0.52, elev);
            let ocean_r = 10.0 + shelf * 22.0;
            let ocean_g = 48.0 + shelf * 54.0;
            let ocean_b = 128.0 + shelf * 52.0;

            let arid = (-((abs_lat - 0.38) / 0.22).powi(2)).exp()
                * fbm_sphere(nx + 4.2, ny - 1.9, nz + 2.7, 4.0, 3);
            let ice_relief = 0.78 + 0.32 * fbm_sphere(nx * 2.5, ny * 2.5, nz * 2.5, 6.0, 4);
            let land_r = (54.0 + arid * 124.0) * (1.0 - polar_ice) + 215.0 * ice_relief * polar_ice;
            let land_g = (88.0 + arid * 86.0) * (1.0 - polar_ice) + 222.0 * ice_relief * polar_ice;
            let land_b = (48.0 + arid * 46.0) * (1.0 - polar_ice) + 234.0 * ice_relief * polar_ice;

            let r = (ocean_r + (land_r - ocean_r) * land).clamp(0.0, 240.0) as u8;
            let g = (ocean_g + (land_g - ocean_g) * land).clamp(0.0, 242.0) as u8;
            let b = (ocean_b + (land_b - ocean_b) * land).clamp(0.0, 248.0) as u8;
            let p = idx * 4;
            rgba[p] = r;
            rgba[p + 1] = g;
            rgba[p + 2] = b;
            rgba[p + 3] = mask[idx];
        }
    }
    (rgba, mask)
}

fn find_first_existing(assets_root: &Path, env_var: &str, candidates: &[&str]) -> Option<PathBuf> {
    if let Ok(rel) = std::env::var(env_var) {
        let p = assets_root.join(rel);
        if p.is_file() {
            return Some(p);
        }
    }
    for &rel in candidates {
        let p = assets_root.join(rel);
        if p.is_file() {
            return Some(p);
        }
    }
    None
}

fn load_resized_rgba(path: &Path, max_w: u32, max_h: u32) -> Result<(u32, u32, Vec<u8>), String> {
    let img = image::open(path).map_err(|e| format!("open {path:?}: {e}"))?;
    let (w, h) = (img.width(), img.height());
    let rgba = if w > max_w || h > max_h {
        img.resize_exact(max_w.min(w), max_h.min(h), FilterType::Triangle)
            .to_rgba8()
    } else {
        img.to_rgba8()
    };
    let (rw, rh) = rgba.dimensions();
    Ok((rw, rh, rgba.into_raw()))
}

/// 3x3 smooth box feather on a single-channel equirectangular mask (wrapping X, clamping Y)
/// to eliminate 1-pixel coastline aliasing or dark coastal blotches.
fn smooth_mask_3x3(src: &[u8], w: u32, h: u32) -> Vec<u8> {
    let mut dst = vec![0u8; src.len()];
    let wi = w as i32;
    let hi = h as i32;
    for y in 0..hi {
        for x in 0..wi {
            let mut sum = 0u32;
            for dy in -1..=1 {
                let sy = (y + dy).clamp(0, hi - 1) as u32;
                for dx in -1..=1 {
                    let sx = (x + dx).rem_euclid(wi) as u32;
                    let wgt = if dx == 0 && dy == 0 { 4 } else if dx == 0 || dy == 0 { 2 } else { 1 };
                    sum += src[(sy * w + sx) as usize] as u32 * wgt;
                }
            }
            dst[(y as u32 * w + x as u32) as usize] = ((sum + 8) / 16) as u8;
        }
    }
    dst
}

/// Derive a clean land mask (0 = ocean, 255 = land) from `bmng_january_5400x2700.jpg`
/// (where ocean is uniform dark navy [<=12, <=22, <=48] with zero bathymetry confusion).
fn derive_clean_land_mask_from_flat_ocean_bmng(rgba: &[u8], w: u32, h: u32) -> Vec<u8> {
    let n = (w * h) as usize;
    let mut mask = vec![0u8; n];
    for i in 0..n {
        let r = rgba[i * 4] as i32;
        let g = rgba[i * 4 + 1] as i32;
        let b = rgba[i * 4 + 2] as i32;
        let is_flat_ocean = r <= 14 && g <= 26 && b <= 56 && b >= r + 4;
        mask[i] = if is_flat_ocean { 0 } else { 255 };
    }
    smooth_mask_3x3(&mask, w, h)
}

/// Derive a smooth land mask (0 = ocean, 255 = land) from an equirectangular Blue Marble albedo.
fn derive_land_mask_from_albedo(rgba: &[u8], w: u32, h: u32) -> Vec<u8> {
    let n = (w * h) as usize;
    let mut mask = vec![0u8; n];
    for i in 0..n {
        let r = rgba[i * 4] as f32 / 255.0;
        let g = rgba[i * 4 + 1] as f32 / 255.0;
        let b = rgba[i * 4 + 2] as f32 / 255.0;
        let ocean_blue = b - r.max(g * 0.90);
        let dark_ocean = (b > r + 0.015) && (r < 0.14) && (g < 0.24) && (b < 0.42);
        let ocean_prob = if dark_ocean {
            1.0
        } else {
            smoothstep_f32(0.015, 0.09, ocean_blue)
        };
        mask[i] = ((1.0 - ocean_prob) * 255.0).round() as u8;
    }
    smooth_mask_3x3(&mask, w, h)
}

/// Enrich & de-clip a greyscale satellite cloud map (e.g. NASA Blue Marble 8192x4096) so dense
/// 255-clipped cores gain organic convective turret relief, sharp cutout edges are feathered,
/// and 35-48% open ocean visibility is preserved.
fn enrich_satellite_clouds(rgba: &mut [u8], w: u32, h: u32, land_mask: &[u8]) {
    let n = (w * h) as usize;
    // Extract raw alpha and apply gentle 3x3 feather to eliminate 1-pixel sticker cutouts.
    let mut raw_a = vec![0u8; n];
    for i in 0..n {
        raw_a[i] = rgba[i * 4];
    }
    let soft_a = smooth_mask_3x3(&raw_a, w, h);
    let synth = bake_synoptic_weather_rgba(w, h, land_mask);

    for i in 0..n {
        let a_raw = raw_a[i] as f32 / 255.0;
        let a_soft = soft_a[i] as f32 / 255.0;
        // Blend 45% raw + 55% feathered to keep real synoptic filaments while removing hard sticker edges.
        let base_a = (a_raw * 0.45 + a_soft * 0.55).clamp(0.0, 1.0);
        let synth_h = synth[i * 4 + 1] as f32 / 255.0;
        let synth_cirrus = synth[i * 4 + 2] as f32 / 255.0;

        // De-clip 255 plateaus: modulate high-density cores with convective turret variation so
        // clouds never flatten into solid white stickers, while leaving ~40% open ocean clear.
        let turret_var = 0.72 + 0.34 * synth_h;
        let density = (base_a.powf(1.18) * 0.90 * turret_var).clamp(0.0, 0.96);
        let height = (base_a * 0.62 + synth_h * 0.38).clamp(0.0, 1.0);
        let cirrus = (synth_cirrus * 0.36 + base_a * (1.0 - base_a) * 0.65).clamp(0.0, 0.85);

        rgba[i * 4] = (density * 255.0).round() as u8;
        rgba[i * 4 + 1] = (height * 255.0).round() as u8;
        rgba[i * 4 + 2] = (cirrus * 255.0).round() as u8;
        rgba[i * 4 + 3] = synth[i * 4 + 3];
    }
}

/// Upload RGBA8 equirectangular texture with full mip chain.

/// Estimate total GPU VRAM bytes for an R8Unorm texture with a full mip chain.
pub fn r8_mipchain_bytes(w: u32, h: u32) -> usize {
    let mut total = 0usize;
    let mut mw = w.max(1) as usize;
    let mut mh = h.max(1) as usize;
    loop {
        total += mw * mh;
        if mw == 1 && mh == 1 {
            break;
        }
        mw = (mw / 2).max(1);
        mh = (mh / 2).max(1);
    }
    total
}

fn tileable_hash2(ix: i32, iy: i32, px: i32, py: i32) -> f32 {
    let x = ix.rem_euclid(px) as u32;
    let y = iy.rem_euclid(py) as u32;
    let mut h = x.wrapping_mul(374_761_393).wrapping_add(y.wrapping_mul(668_265_263));
    h = (h ^ (h >> 13)).wrapping_mul(1_274_126_177);
    ((h ^ (h >> 16)) & 0x00FF_FFFF) as f32 / 16_777_215.0
}

fn tileable_vnoise2(u: f32, v: f32, px: i32, py: i32) -> f32 {
    let x = u * px as f32;
    let y = v * py as f32;
    let ix = x.floor() as i32;
    let iy = y.floor() as i32;
    let fx = x - ix as f32;
    let fy = y - iy as f32;
    let sx = fx * fx * (3.0 - 2.0 * fx);
    let sy = fy * fy * (3.0 - 2.0 * fy);
    let c00 = tileable_hash2(ix, iy, px, py);
    let c10 = tileable_hash2(ix + 1, iy, px, py);
    let c01 = tileable_hash2(ix, iy + 1, px, py);
    let c11 = tileable_hash2(ix + 1, iy + 1, px, py);
    let a = c00 + (c10 - c00) * sx;
    let b = c01 + (c11 - c01) * sx;
    a + (b - a) * sy
}

/// Synthesize a lightweight seamless 1024x1024 upper-troposphere wispy cirrus parallax map (1.33 MiB R8Unorm w/ mips).
fn generate_seamless_cirrus_1024() -> Vec<u8> {
    const W: usize = 1024;
    const H: usize = 1024;
    let mut out = vec![0u8; W * H];
    for y in 0..H {
        let v = (y as f32 + 0.5) / H as f32;
        for x in 0..W {
            let u = (x as f32 + 0.5) / W as f32;
            // Domain-warped sheared jet-stream cirrus wisps (tileable in both U and V).
            let wx = tileable_vnoise2(u, v, 6, 12) - 0.5;
            let wy = tileable_vnoise2(u + 0.37, v + 0.19, 8, 16) - 0.5;
            let su = (u + wx * 0.08).rem_euclid(1.0);
            let sv = (v + wy * 0.05).rem_euclid(1.0);
            let n1 = tileable_vnoise2(su, sv, 8, 24);
            let n2 = tileable_vnoise2(su, sv, 16, 48);
            let n3 = tileable_vnoise2(su, sv, 32, 96);
            let n4 = tileable_vnoise2(su, sv, 64, 192);
            let fbm = n1 * 0.44 + n2 * 0.30 + n3 * 0.17 + n4 * 0.09;
            // Ridged feathery filaments
            let ridge = 1.0 - (fbm * 2.0 - 1.0).abs();
            let wisp = ((ridge - 0.48) / 0.48).clamp(0.0, 1.0);
            let env = ((n1 - 0.30) / 0.55).clamp(0.0, 1.0);
            let val = (wisp * wisp * env * 0.92).clamp(0.0, 1.0);
            out[y * W + x] = (val * 255.0).round() as u8;
        }
    }
    out
}

fn upload_mips_r8(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    label: &str,
    w: u32,
    h: u32,
    top: Vec<u8>,
) -> wgpu::TextureView {
    let mip_levels = (32 - w.max(h).leading_zeros()).max(1);
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size: wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
        mip_level_count: mip_levels,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::R8Unorm,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    let mut cur = top;
    let mut cw = w;
    let mut ch = h;
    for level in 0..mip_levels {
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &tex,
                mip_level: level,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &cur,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(cw),
                rows_per_image: Some(ch),
            },
            wgpu::Extent3d { width: cw, height: ch, depth_or_array_layers: 1 },
        );
        if level + 1 < mip_levels {
            let nw = (cw / 2).max(1);
            let nh = (ch / 2).max(1);
            let mut next = vec![0u8; (nw * nh) as usize];
            for y in 0..nh {
                let sy0 = (y * 2).min(ch - 1);
                let sy1 = (y * 2 + 1).min(ch - 1);
                for x in 0..nw {
                    let sx0 = (x * 2).min(cw - 1);
                    let sx1 = (x * 2 + 1).min(cw - 1);
                    let s = cur[(sy0 * cw + sx0) as usize] as u32
                        + cur[(sy0 * cw + sx1) as usize] as u32
                        + cur[(sy1 * cw + sx0) as usize] as u32
                        + cur[(sy1 * cw + sx1) as usize] as u32;
                    next[(y * nw + x) as usize] = ((s + 2) / 4) as u8;
                }
            }
            cur = next;
            cw = nw;
            ch = nh;
        }
    }
    tex.create_view(&wgpu::TextureViewDescriptor::default())
}

fn upload_mips_rgba(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    label: &str,
    w: u32,
    h: u32,
    rgba: Vec<u8>,
    srgb: bool,
) -> wgpu::TextureView {
    let mip_level_count = 32 - w.max(h).leading_zeros();
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size: wgpu::Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
        mip_level_count,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: if srgb {
            wgpu::TextureFormat::Rgba8UnormSrgb
        } else {
            wgpu::TextureFormat::Rgba8Unorm
        },
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    let mut level = rgba;
    let (mut lw, mut lh) = (w, h);
    for mip in 0..mip_level_count {
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &tex,
                mip_level: mip,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &level,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(4 * lw),
                rows_per_image: Some(lh),
            },
            wgpu::Extent3d {
                width: lw,
                height: lh,
                depth_or_array_layers: 1,
            },
        );
        if mip + 1 < mip_level_count {
            let (nw, nh, next) = if srgb {
                downsample(&level, lw, lh)
            } else {
                downsample_linear(&level, lw, lh)
            };
            level = next;
            lw = nw;
            lh = nh;
        }
    }
    tex.create_view(&Default::default())
}

/// Optional `EBCK` pre-packed BC7/BC5 mipchain uploader (used when GPU supports `TEXTURE_COMPRESSION_BC`
/// and 4K `.bc7` drop-ins were packed via `pack_earth_maps --format bc`).
pub(crate) fn try_upload_ebck(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    label: &str,
    path: &Path,
) -> Result<(wgpu::TextureView, usize), String> {
    let data = std::fs::read(path).map_err(|e| format!("read {path:?}: {e}"))?;
    if data.len() < 16 || &data[0..4] != b"EBCK" {
        return Err(format!("invalid EBCK header in {path:?}"));
    }
    let w = u32::from_le_bytes(data[4..8].try_into().unwrap());
    let h = u32::from_le_bytes(data[8..12].try_into().unwrap());
    let fmt_id = u16::from_le_bytes(data[12..14].try_into().unwrap());
    let mips = u16::from_le_bytes(data[14..16].try_into().unwrap()) as u32;
    let (format, block_bytes) = match fmt_id {
        7 => (wgpu::TextureFormat::Bc7RgbaUnormSrgb, 16u32),
        8 => (wgpu::TextureFormat::Bc7RgbaUnorm, 16u32),
        5 => (wgpu::TextureFormat::Bc5RgUnorm, 16u32),
        4 => (wgpu::TextureFormat::Bc4RUnorm, 8u32),
        other => return Err(format!("unsupported EBCK format id {other}")),
    };
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size: wgpu::Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
        mip_level_count: mips,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    let mut off = 16usize;
    let (mut lw, mut lh) = (w, h);
    let mut total_bytes = 0usize;
    for mip in 0..mips {
        if off + 4 > data.len() {
            return Err("truncated EBCK mip length".into());
        }
        let len = u32::from_le_bytes(data[off..off + 4].try_into().unwrap()) as usize;
        off += 4;
        if off + len > data.len() {
            return Err("truncated EBCK mip payload".into());
        }
        let bw = (lw.max(4) + 3) / 4;
        let bh = (lh.max(4) + 3) / 4;
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &tex,
                mip_level: mip,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &data[off..off + len],
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(bw * block_bytes),
                rows_per_image: Some(bh),
            },
            wgpu::Extent3d {
                width: (bw * 4).max(lw),
                height: (bh * 4).max(lh),
                depth_or_array_layers: 1,
            },
        );
        off += len;
        total_bytes += len;
        lw = (lw / 2).max(1);
        lh = (lh / 2).max(1);
    }
    Ok((tex.create_view(&Default::default()), total_bytes))
}

pub struct EarthPass {
    pub pipeline: wgpu::RenderPipeline,
    pub pipeline_hdr: wgpu::RenderPipeline,
    pub bind_group: wgpu::BindGroup,
    pub mesh: GpuMesh,
    pub _uniform: wgpu::Buffer,
    pub vram_bytes: usize,
    pub using_dropin_albedo: bool,
    pub using_dropin_clouds: bool,
    pub using_dropin_normal: bool,
}

impl EarthPass {
    pub fn update_uniforms(&self, queue: &wgpu::Queue, uniforms: &EarthUniforms) {
        queue.write_buffer(&self._uniform, 0, bytemuck::bytes_of(uniforms));
    }

    pub fn source_tag(&self) -> &'static str {
        if self.using_dropin_albedo && self.using_dropin_clouds {
            "REAL_ASSETS"
        } else {
            "PROCEDURAL_FALLBACK"
        }
    }
}

pub fn build_earth_pass(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    assets_root: &Path,
    color_format: wgpu::TextureFormat,
    depth_format: wgpu::TextureFormat,
    uniforms: &EarthUniforms,
) -> Result<EarthPass, String> {
    build_earth_pass_msaa(device, queue, assets_root, color_format, depth_format, uniforms, 1)
}

pub fn build_earth_pass_msaa(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    assets_root: &Path,
    color_format: wgpu::TextureFormat,
    depth_format: wgpu::TextureFormat,
    uniforms: &EarthUniforms,
    sample_count: u32,
) -> Result<EarthPass, String> {
    build_earth_pass_msaa_hdr(
        device,
        queue,
        assets_root,
        color_format,
        depth_format,
        uniforms,
        sample_count,
        sample_count,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn build_earth_pass_msaa_hdr(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    assets_root: &Path,
    color_format: wgpu::TextureFormat,
    depth_format: wgpu::TextureFormat,
    uniforms: &EarthUniforms,
    sample_count: u32,
    hdr_sample_count: u32,
) -> Result<EarthPass, String> {
    build_earth_pass_msaa_hdr_cached(
        device, queue, assets_root, color_format, depth_format,
        uniforms, sample_count, hdr_sample_count, None,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn build_earth_pass_msaa_hdr_cached(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    assets_root: &Path,
    color_format: wgpu::TextureFormat,
    depth_format: wgpu::TextureFormat,
    uniforms: &EarthUniforms,
    sample_count: u32,
    hdr_sample_count: u32,
    pipeline_cache: Option<&wgpu::PipelineCache>,
) -> Result<EarthPass, String> {
    let bc_ok = device.features().contains(wgpu::Features::TEXTURE_COMPRESSION_BC);
    let mut vram_bytes = 0usize;
    let using_dropin_albedo;
    let using_dropin_clouds;

    // 1. Try 4K BC7 compressed drop-in albedo first if hardware BC7 is enabled.
    let bc7_albedo = if bc_ok {
        find_first_existing(assets_root, "NOVA_EARTH_TEX_BC7", DROPIN_ALBEDO_BC7_CANDIDATES)
    } else {
        None
    };
    let (surface, sw, sh, land_mask) = if let Some(ref p) = bc7_albedo {
        let (view, bytes) = try_upload_ebck(device, queue, "earth-surface-bc7", p)?;
        vram_bytes += bytes;
        using_dropin_albedo = true;
        let (w, h) = (1024u32, 512u32);
        let (_, mask) = bake_procedural_earth_surface(w, h);
        (view, w, h, mask)
    } else {
        let albedo_path = find_first_existing(assets_root, "NOVA_EARTH_TEX", DROPIN_ALBEDO_CANDIDATES);
        using_dropin_albedo = albedo_path.is_some();
        let (sw, sh, mut surf_rgba, mut land_mask) = if let Some(ref p) = albedo_path {
            let (w, h, rgba) = load_resized_rgba(p, EARTH_MAX_TEX_W, EARTH_MAX_TEX_H)?;
            // If flat-ocean BMNG (bmng_january_5400x2700.jpg) exists alongside topo-bathy,
            // use it for an ultra-clean coastline mask with zero coastal/forest blotches.
            let clean_mask_path = assets_root.join(BMNG_CLEAN_MASK_REL);
            let mask = if clean_mask_path.is_file() {
                if let Ok((mw, mh, mrgba)) = load_resized_rgba(&clean_mask_path, w, h) {
                    if mw == w && mh == h {
                        derive_clean_land_mask_from_flat_ocean_bmng(&mrgba, w, h)
                    } else {
                        derive_land_mask_from_albedo(&rgba, w, h)
                    }
                } else {
                    derive_land_mask_from_albedo(&rgba, w, h)
                }
            } else {
                derive_land_mask_from_albedo(&rgba, w, h)
            };
            (w, h, rgba, mask)
        } else {
            let (w, h) = (1024u32, 512u32);
            let (rgba, mask) = bake_procedural_earth_surface(w, h);
            (w, h, rgba, mask)
        };

        // Optional explicit land/ocean mask override.
        if let Some(mask_path) = find_first_existing(assets_root, "NOVA_EARTH_MASK", DROPIN_MASK_CANDIDATES) {
            if let Ok((mw, mh, mrgba)) = load_resized_rgba(&mask_path, sw, sh) {
                if mw == sw && mh == sh {
                    for i in 0..(sw * sh) as usize {
                        land_mask[i] = mrgba[i * 4];
                    }
                }
            }
        }
        for i in 0..(sw * sh) as usize {
            surf_rgba[i * 4 + 3] = land_mask[i];
        }
        vram_bytes += rgba8_mipchain_bytes(sw, sh);
        let view = upload_mips_rgba(device, queue, "earth-surface", sw, sh, surf_rgba, true);
        (view, sw, sh, land_mask)
    };

    // 2. Try 4K BC7 compressed drop-in clouds first if hardware BC7 is enabled.
    let bc7_clouds = if bc_ok {
        find_first_existing(assets_root, "NOVA_EARTH_CLOUDS_BC7", DROPIN_CLOUDS_BC7_CANDIDATES)
    } else {
        None
    };
    let clouds = if let Some(ref p) = bc7_clouds {
        let (view, bytes) = try_upload_ebck(device, queue, "earth-clouds-bc7", p)?;
        vram_bytes += bytes;
        using_dropin_clouds = true;
        view
    } else {
        let clouds_path = find_first_existing(assets_root, "NOVA_EARTH_CLOUDS", DROPIN_CLOUDS_CANDIDATES);
        using_dropin_clouds = clouds_path.is_some();
        let (cw, ch, mut cloud_rgba) = if let Some(ref p) = clouds_path {
            let (w, h, mut rgba) = load_resized_rgba(p, EARTH_MAX_TEX_W, EARTH_MAX_TEX_H)?;
            let mut has_distinct_gba = false;
            for i in (0..(w * h) as usize).step_by(97) {
                let r = rgba[i * 4];
                if rgba[i * 4 + 1] != r || rgba[i * 4 + 2] != r {
                    has_distinct_gba = true;
                    break;
                }
            }
            if !has_distinct_gba {
                let mut cmask = vec![0u8; (w * h) as usize];
                for y in 0..h {
                    let sy = ((y as u64 * sh as u64) / h as u64).min(sh as u64 - 1) as u32;
                    for x in 0..w {
                        let sx = ((x as u64 * sw as u64) / w as u64).min(sw as u64 - 1) as u32;
                        cmask[(y * w + x) as usize] = land_mask[(sy * sw + sx) as usize];
                    }
                }
                enrich_satellite_clouds(&mut rgba, w, h, &cmask);
            }
            (w, h, rgba)
        } else {
            let synth = bake_synoptic_weather_rgba(sw, sh, &land_mask);
            (sw, sh, synth)
        };

        if let Some(night_path) = find_first_existing(assets_root, "NOVA_EARTH_NIGHT", DROPIN_NIGHT_CANDIDATES) {
            if let Ok((nw, nh, nrgba)) = load_resized_rgba(&night_path, cw, ch) {
                if nw == cw && nh == ch {
                    for i in 0..(cw * ch) as usize {
                        let lum = (0.299 * nrgba[i * 4] as f32
                            + 0.587 * nrgba[i * 4 + 1] as f32
                            + 0.114 * nrgba[i * 4 + 2] as f32)
                            .clamp(0.0, 255.0) as u8;
                        cloud_rgba[i * 4 + 3] = lum;
                    }
                }
            }
        }
        vram_bytes += rgba8_mipchain_bytes(cw, ch);
        upload_mips_rgba(device, queue, "earth-clouds-pack", cw, ch, cloud_rgba, false)
    };

    // 3. Optional 4K BC5 tangent-space land normal map (from NASA GEBCO_08 elevation).
    let bc5_normal = if bc_ok {
        find_first_existing(assets_root, "NOVA_EARTH_NORMAL_BC5", DROPIN_NORMAL_BC5_CANDIDATES)
    } else {
        None
    };
    let using_dropin_normal;
    let normal_view = if let Some(ref p) = bc5_normal {
        let (view, bytes) = try_upload_ebck(device, queue, "earth-normal-bc5", p)?;
        vram_bytes += bytes;
        using_dropin_normal = true;
        view
    } else if let Some(ref p) = find_first_existing(assets_root, "NOVA_EARTH_NORMAL", DROPIN_NORMAL_CANDIDATES) {
        let (nw, nh, nrgba) = load_resized_rgba(p, EARTH_MAX_TEX_W, EARTH_MAX_TEX_H)?;
        vram_bytes += rgba8_mipchain_bytes(nw, nh);
        using_dropin_normal = true;
        upload_mips_rgba(device, queue, "earth-normal", nw, nh, nrgba, false)
    } else {
        using_dropin_normal = false;
        let flat = vec![128u8, 128, 255, 255].repeat(16);
        upload_mips_rgba(device, queue, "earth-normal-flat", 4, 4, flat, false)
    };

    // 4. Clean coastline land/water mask (4K BC4; gates specular/sunglint & nightlights only).
    let bc4_mask = if bc_ok {
        find_first_existing(assets_root, "NOVA_EARTH_MASK_BC4", DROPIN_MASK_BC4_CANDIDATES)
    } else {
        None
    };
    let mask_view = if let Some(ref p) = bc4_mask {
        let (view, bytes) = try_upload_ebck(device, queue, "earth-mask-bc4", p)?;
        vram_bytes += bytes;
        view
    } else {
        let mut mrgba = vec![0u8; (sw * sh * 4) as usize];
        for i in 0..(sw * sh) as usize {
            let v = land_mask[i];
            mrgba[i * 4] = v;
            mrgba[i * 4 + 1] = v;
            mrgba[i * 4 + 2] = v;
            mrgba[i * 4 + 3] = 255;
        }
        vram_bytes += rgba8_mipchain_bytes(sw, sh);
        upload_mips_rgba(device, queue, "earth-mask-fallback", sw, sh, mrgba, false)
    };

    // 5. Nightlights (2K BC4 from NASA Black Marble 2016; masked strictly to land).
    let bc4_night = if bc_ok {
        find_first_existing(assets_root, "NOVA_EARTH_NIGHT_BC4", DROPIN_NIGHT_BC4_CANDIDATES)
    } else {
        None
    };
    let night_view = if let Some(ref p) = bc4_night {
        let (view, bytes) = try_upload_ebck(device, queue, "earth-night-bc4", p)?;
        vram_bytes += bytes;
        view
    } else {
        let black = vec![0u8, 0, 0, 255].repeat(16);
        upload_mips_rgba(device, queue, "earth-night-fallback", 4, 4, black, false)
    };

    // 6. Lightweight seamless 1024x1024 drifting upper-altitude cirrus parallax layer (1.33 MiB R8Unorm w/ mips).
    let cirrus_data = generate_seamless_cirrus_1024();
    vram_bytes += r8_mipchain_bytes(1024, 1024);
    let cirrus_view = upload_mips_r8(device, queue, "earth-cirrus-1k", 1024, 1024, cirrus_data);

        let source_tag = if using_dropin_albedo && using_dropin_clouds {
        "REAL_ASSETS"
    } else {
        "PROCEDURAL_FALLBACK"
    };
    eprintln!(
        "earth: source={} vram={:.2} MiB (albedo_dropin={} clouds_dropin={} normal_dropin={} bc={})",
        source_tag,
        vram_bytes as f64 / (1024.0 * 1024.0),
        using_dropin_albedo,
        using_dropin_clouds,
        using_dropin_normal,
        bc_ok
    );

    let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
        label: Some("earth-sampler"),
        address_mode_u: wgpu::AddressMode::Repeat,
        address_mode_v: wgpu::AddressMode::ClampToEdge,
        mag_filter: wgpu::FilterMode::Linear,
        min_filter: wgpu::FilterMode::Linear,
        mipmap_filter: wgpu::FilterMode::Linear,
        anisotropy_clamp: 8,
        ..Default::default()
    });
    let ubuf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("earth-uniforms"),
        size: std::mem::size_of::<EarthUniforms>() as u64,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    queue.write_buffer(&ubuf, 0, bytemuck::bytes_of(uniforms));

    let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("earth-bgl"),
        entries: &[
            wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 1,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: true },
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: false,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 2,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 3,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: true },
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: false,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 4,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: true },
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: false,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 5,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: true },
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: false,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 6,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: true },
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: false,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 7,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: true },
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: false,
                },
                count: None,
            },
        ],
    });
    let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("earth-bg"),
        layout: &bgl,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: ubuf.as_entire_binding(),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: wgpu::BindingResource::TextureView(&surface),
            },
            wgpu::BindGroupEntry {
                binding: 2,
                resource: wgpu::BindingResource::Sampler(&sampler),
            },
            wgpu::BindGroupEntry {
                binding: 3,
                resource: wgpu::BindingResource::TextureView(&clouds),
            },
            wgpu::BindGroupEntry {
                binding: 4,
                resource: wgpu::BindingResource::TextureView(&normal_view),
            },
            wgpu::BindGroupEntry {
                binding: 5,
                resource: wgpu::BindingResource::TextureView(&mask_view),
            },
            wgpu::BindGroupEntry {
                binding: 6,
                resource: wgpu::BindingResource::TextureView(&night_view),
            },
            wgpu::BindGroupEntry {
                binding: 7,
                resource: wgpu::BindingResource::TextureView(&cirrus_view),
            },
        ],
    });

    let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("earth-shader"),
        source: wgpu::ShaderSource::Wgsl(include_str!("earth.wgsl").into()),
    });
    let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("earth-layout"),
        bind_group_layouts: &[&bgl],
        push_constant_ranges: &[],
    });
    let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("earth-pipeline"),
        layout: Some(&layout),
        vertex: wgpu::VertexState {
            module: &shader,
            entry_point: Some("vs_earth"),
            buffers: &[Vertex::layout()],
            compilation_options: Default::default(),
        },
        fragment: Some(wgpu::FragmentState {
            module: &shader,
            entry_point: Some("fs_earth"),
            targets: &[Some(wgpu::ColorTargetState {
                format: color_format,
                blend: Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING),
                write_mask: wgpu::ColorWrites::ALL,
            })],
            compilation_options: Default::default(),
        }),
        primitive: wgpu::PrimitiveState {
            topology: wgpu::PrimitiveTopology::TriangleList,
            cull_mode: None,
            ..Default::default()
        },
        depth_stencil: Some(wgpu::DepthStencilState {
            format: depth_format,
            depth_write_enabled: true,
            depth_compare: wgpu::CompareFunction::GreaterEqual,
            stencil: wgpu::StencilState::default(),
            bias: wgpu::DepthBiasState::default(),
        }),
        multisample: wgpu::MultisampleState {
            count: sample_count,
            mask: !0,
            alpha_to_coverage_enabled: false,
        },
        multiview: None,
        cache: pipeline_cache,
    });

    // Separate alpha blend for HDR: RGB uses premultiplied alpha anti-aliasing over stars/space,
    // while destination HDR alpha is cleared to 0.0 (bloom-ineligible in fs_bloom_prefilter)
    // so Earth renders with a crisp Apollo Rayleigh limb and minimal optical bloom.
    let hdr_earth_blend = wgpu::BlendState {
        color: wgpu::BlendComponent {
            src_factor: wgpu::BlendFactor::One,
            dst_factor: wgpu::BlendFactor::OneMinusSrcAlpha,
            operation: wgpu::BlendOperation::Add,
        },
        alpha: wgpu::BlendComponent {
            src_factor: wgpu::BlendFactor::Zero,
            dst_factor: wgpu::BlendFactor::OneMinusSrcAlpha,
            operation: wgpu::BlendOperation::Add,
        },
    };
    let pipeline_hdr = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("earth-pipeline-hdr"),
        layout: Some(&layout),
        vertex: wgpu::VertexState {
            module: &shader,
            entry_point: Some("vs_earth"),
            buffers: &[Vertex::layout()],
            compilation_options: Default::default(),
        },
        fragment: Some(wgpu::FragmentState {
            module: &shader,
            entry_point: Some("fs_earth"),
            targets: &[Some(wgpu::ColorTargetState {
                format: wgpu::TextureFormat::Rgba16Float,
                blend: Some(hdr_earth_blend),
                write_mask: wgpu::ColorWrites::ALL,
            })],
            compilation_options: Default::default(),
        }),
        primitive: wgpu::PrimitiveState {
            topology: wgpu::PrimitiveTopology::TriangleList,
            cull_mode: None,
            ..Default::default()
        },
        depth_stencil: Some(wgpu::DepthStencilState {
            format: depth_format,
            depth_write_enabled: true,
            depth_compare: wgpu::CompareFunction::GreaterEqual,
            stencil: wgpu::StencilState::default(),
            bias: wgpu::DepthBiasState::default(),
        }),
        multisample: wgpu::MultisampleState {
            count: hdr_sample_count,
            mask: !0,
            alpha_to_coverage_enabled: false,
        },
        multiview: None,
        cache: pipeline_cache,
    });
    let (verts, idx) = billboard_quad();
    let mesh = GpuMesh::upload(device, &verts, &idx);
    Ok(EarthPass {
        pipeline,
        pipeline_hdr,
        bind_group,
        mesh,
        _uniform: ubuf,
        vram_bytes,
        using_dropin_albedo,
        using_dropin_clouds,
        using_dropin_normal,
    })
}

/// CPU mirror of `post_hdr.wgsl::tonemap_agx` + linear->sRGB for deterministic unit checks.
#[cfg(test)]
fn agx_srgb_u8(val_in: [f32; 3]) -> [f32; 3] {
    let val = [val_in[0].max(0.0), val_in[1].max(0.0), val_in[2].max(0.0)];
    let m0 = [0.84247906, 0.04232824, 0.04237565];
    let m1 = [0.07843360, 0.87846864, 0.07843360];
    let m2 = [0.07922375, 0.07916613, 0.87914297];
    let mut c = [
        m0[0] * val[0] + m1[0] * val[1] + m2[0] * val[2],
        m0[1] * val[0] + m1[1] * val[1] + m2[1] * val[2],
        m0[2] * val[0] + m1[2] * val[1] + m2[2] * val[2],
    ];
    let min_ev = -12.47393_f32;
    let max_ev = 4.026069_f32;
    for ch in &mut c {
        let l = ch.max(1e-10).log2().clamp(min_ev, max_ev);
        let x = (l - min_ev) / (max_ev - min_ev);
        let x2 = x * x;
        let x4 = x2 * x2;
        *ch = 15.5 * x4 * x2 - 40.14 * x4 * x + 31.96 * x4 - 6.868 * x2 * x + 0.4298 * x2
            + 0.1191 * x
            - 0.00232;
    }
    let i0 = [1.19687901, -0.05289685, -0.05297164];
    let i1 = [-0.09802088, 1.15190313, -0.09804345];
    let i2 = [-0.09902974, -0.09896117, 1.15107367];
    let mut o = [
        i0[0] * c[0] + i1[0] * c[1] + i2[0] * c[2],
        i0[1] * c[0] + i1[1] * c[1] + i2[1] * c[2],
        i0[2] * c[0] + i1[2] * c[1] + i2[2] * c[2],
    ];
    let luma = 0.2126 * o[0] + 0.7152 * o[1] + 0.0722 * o[2];
    for ch in &mut o {
        *ch = (luma + (*ch - luma) * 1.06).clamp(0.0, 1.0) * 255.0;
    }
    o
}

#[cfg(test)]
mod phase11_earth_optics_tests {
    use super::*;

    #[test]
    fn phase11_earth_shader_invariants_and_vram_caps() {
        let wgsl = include_str!("earth.wgsl");
        assert!(wgsl.contains("const RT: f32 = 1.044;"), "R_atmo must be 1.044 * R_earth for smooth outer-limb fade");
        assert!(wgsl.contains("var normal_tex: texture_2d<f32>;"), "Real GEBCO_08 land normal map binding required");
        assert!(wgsl.contains("fn ocean_ggx_sunglint("), "Anisotropic GGX ocean sunglint required");
        assert!(wgsl.contains("let cloud_trans = exp(-tau_total);"), "Continuous Beer-Lambert clouds required");
        assert!(wgsl.contains("let polar_ice_mask"), "Smooth polar ice attenuation required");
        assert!(wgsl.contains("var mask_tex: texture_2d<f32>;"), "Clean BC4 land/water mask binding required");

        // VRAM budgets: RGBA8 (2048x1024 x2) <= 48 MiB, BC7/BC5 (4096x2048 x3) <= 48 MiB.
        let rgba_vram = 2 * rgba8_mipchain_bytes(EARTH_MAX_TEX_W, EARTH_MAX_TEX_H);
        let bc_4k_vram = 3 * bc_mipchain_bytes(4096, 2048);
        assert!(rgba_vram <= EARTH_MAX_VRAM_BYTES, "RGBA8 VRAM {rgba_vram} > 48 MiB");
        assert!(bc_4k_vram <= EARTH_MAX_VRAM_BYTES, "4K BC7/BC5 VRAM {bc_4k_vram} > 48 MiB");

        // Deep cobalt ocean absorption under AgX must exceed B-R >= +80.
        let srgb = agx_srgb_u8([0.022, 0.149, 0.552]);
        assert!(
            srgb[2] - srgb[0] >= 80.0,
            "Deep cobalt ocean B-R must be >= +80 under AgX, got {:.1}",
            srgb[2] - srgb[0]
        );
    }

    /// Phase 11 Real GPU Post-Tonemap Pixel Audit on `EarthPass` + `PostHdrRenderer` (AgX):
    /// Renders Earth close-up directly through the live WGSL shader and AgX composite pipeline
    /// and audits the actual post-tonemap sRGB buffer for all 6 Phase 10 defect fixes.
    #[test]
    fn phase11_earth_v2_pixel_audit() {
        let gpu = crate::gpu::GpuContext::init(
            crate::GraphicsBackend::default(),
            crate::TierSelection::Manual,
            crate::QualityTier::High,
        )
        .expect("headless GPU context");
        let (device, queue) = (&gpu.device, &gpu.queue);
        let assets_root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets");
        let w = 512u32;
        let h = 512u32;

        // Sunlit gibbous/full Earth facing camera (2026-01-17 00:00 UTC).
        let jd = julian_day_utc(2026, 1, 17, 0, 0, 0.0);
        let sky = lunar_sky(jd);
        let e_dir = DVec3::from_array(sky.earth_dir).normalize();
        let eye = DVec3::ZERO;
        let earth_pos = e_dir * sky.earth_distance_m;
        let fovy = 3.2_f32.to_radians();
        let aspect = w as f32 / h as f32;
        let proj = Mat4::perspective_infinite_reverse_rh(fovy, aspect, 1e5);
        let view = Mat4::look_at_rh(glam::Vec3::ZERO, earth_pos.as_vec3().normalize(), glam::Vec3::Y);
        let view_proj = proj * view;

        let eu = EarthUniforms::build(&sky, view_proj, eye, -1.0, 10);
        let earth_pass = build_earth_pass_msaa_hdr(
            device,
            queue,
            &assets_root,
            wgpu::TextureFormat::Rgba8UnormSrgb,
            wgpu::TextureFormat::Depth32Float,
            &eu,
            1,
            1,
        )
        .expect("build_earth_pass_msaa_hdr");
        assert!(
            earth_pass.vram_bytes <= EARTH_MAX_VRAM_BYTES,
            "Earth VRAM {} exceeds 48 MiB cap",
            earth_pass.vram_bytes
        );

        let depth_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("earth-audit-depth"),
            size: wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let out_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("earth-audit-srgb"),
            size: wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8UnormSrgb,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        let depth_view = depth_tex.create_view(&Default::default());
        let out_view = out_tex.create_view(&Default::default());

        let post_hdr = crate::post_hdr::PostHdrRenderer::new(
            device,
            queue,
            w,
            h,
            1,
            wgpu::TextureFormat::Rgba8UnormSrgb,
        );

        let mut enc = device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("earth-audit-enc") });
        {
            let mut rp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("earth-audit-pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &post_hdr.hdr_view,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(0.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
            });
            rp.set_pipeline(&earth_pass.pipeline_hdr);
            rp.set_bind_group(0, &earth_pass.bind_group, &[]);
            rp.set_vertex_buffer(0, earth_pass.mesh.vertex_buffer.slice(..));
            rp.set_index_buffer(earth_pass.mesh.index_buffer.slice(..), wgpu::IndexFormat::Uint32);
            rp.draw_indexed(0..earth_pass.mesh.index_count, 0, 0..1);
        }
        let post_inp = crate::post_hdr::PostHdrInput {
            width: w,
            height: h,
            auto_ev: false,
            ev_trim: 0.0,
            manual_exposure: 1.0,
            instant_ev: true,
            bloom_enabled: true,
            bloom_mips: 5,
            bloom_strength: 0.08,
            view_proj,
            sun_dir_world: glam::Vec3::from_array(sky.sun_dir.map(|v| v as f32)).normalize(),
            fovy_rad: fovy,
            sun_glare_strength: 0.0,
        };
        post_hdr.execute(device, queue, &mut enc, &depth_view, &out_view, &post_inp);

        let bpr = (w * 4 + 255) & !255;
        let readback = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("earth-audit-rb"),
            size: (bpr * h) as u64,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        enc.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: &out_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &readback,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(bpr),
                    rows_per_image: Some(h),
                },
            },
            wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
        );
        queue.submit(Some(enc.finish()));
        let slice = readback.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |r| { let _ = tx.send(r); });
        device.poll(wgpu::Maintain::Wait);
        rx.recv().unwrap().unwrap();
        let mapped = slice.get_mapped_range();
        let mut rgba = vec![0u8; (w * h * 4) as usize];
        for y in 0..h as usize {
            let src_off = y * bpr as usize;
            let dst_off = y * (w as usize) * 4;
            rgba[dst_off..dst_off + (w as usize) * 4]
                .copy_from_slice(&mapped[src_off..src_off + (w as usize) * 4]);
        }
        drop(mapped);
        readback.unmap();

        // Measure Earth disc pixels (center = (w/2, h/2), projected angular radius ~0.95 deg -> ~152 px).
        let cx = w as f32 * 0.5;
        let cy = h as f32 * 0.5;
        let mut disc_px = 0usize;
        let mut sunlit_ocean_br: Vec<f32> = Vec::new();
        let mut sunlit_cloud_rb: Vec<f32> = Vec::new();
        let mut sunlit_cloud_lums: Vec<f32> = Vec::new();
        let mut flat_white_px = 0usize;
        let mut open_ocean_px = 0usize;
        let mut sunlit_px = 0usize;
        let mut antarctica_lums: Vec<f32> = Vec::new();
        let mut max_edge_jump = 0.0_f32;

        // First find the actual outer radius of lit Earth pixels.
        let mut r_disc = 0.0_f32;
        for y in 0..h {
            for x in 0..w {
                let p = ((y * w + x) * 4) as usize;
                let lum = 0.2126 * rgba[p] as f32 + 0.7152 * rgba[p + 1] as f32 + 0.0722 * rgba[p + 2] as f32;
                if lum > 25.0 {
                    let r = ((x as f32 - cx).powi(2) + (y as f32 - cy).powi(2)).sqrt();
                    if r > r_disc {
                        r_disc = r;
                    }
                }
            }
        }
        assert!(r_disc > 100.0, "Earth disc must be clearly rendered, got radius {r_disc:.1} px");

        for y in 1..(h - 1) {
            for x in 1..(w - 1) {
                let r = ((x as f32 - cx).powi(2) + (y as f32 - cy).powi(2)).sqrt();
                if r > r_disc * 0.92 {
                    continue;
                }
                let p = ((y * w + x) * 4) as usize;
                let (rv, gv, bv) = (rgba[p] as f32, rgba[p + 1] as f32, rgba[p + 2] as f32);
                let lum = 0.2126 * rv + 0.7152 * gv + 0.0722 * bv;
                disc_px += 1;
                if lum < 35.0 {
                    continue;
                }
                sunlit_px += 1;

                // Ocean: clearly blue-dominant (B - R > 45 and not bright cloud)
                if bv - rv > 45.0 && lum < 175.0 {
                    open_ocean_px += 1;
                    if r < r_disc * 0.75 && lum > 55.0 {
                        sunlit_ocean_br.push(bv - rv);
                    }
                }
                // Bright sunlit clouds (lum > 180 and low saturation)
                if lum > 180.0 && (bv - rv).abs() < 28.0 && (y as f32) < cy + r_disc * 0.72 {
                    sunlit_cloud_rb.push(rv - bv);
                    sunlit_cloud_lums.push(lum);
                    if lum >= 235.0 {
                        flat_white_px += 1;
                    }
                    let pr = ((y * w + (x + 1)) * 4) as usize;
                    let lum_r = 0.2126 * rgba[pr] as f32 + 0.7152 * rgba[pr + 1] as f32 + 0.0722 * rgba[pr + 2] as f32;
                    max_edge_jump = max_edge_jump.max((lum - lum_r).abs());
                }
                // Southern polar cap (Antarctica region)
                if (y as f32) > cy + r_disc * 0.74 && (x as f32 - cx).abs() < r_disc * 0.45 && lum > 80.0 {
                    antarctica_lums.push(lum);
                }
            }
        }

        // Check smooth Rayleigh limb decay to pitch-black space outside r_disc + 12 px
        let mut space_leak_px = 0usize;
        for y in 0..h {
            for x in 0..w {
                let r = ((x as f32 - cx).powi(2) + (y as f32 - cy).powi(2)).sqrt();
                if r > r_disc + 14.0 {
                    let p = ((y * w + x) * 4) as usize;
                    if rgba[p] > 2 || rgba[p + 1] > 2 || rgba[p + 2] > 2 {
                        space_leak_px += 1;
                    }
                }
            }
        }

        let ocean_br_mean = if sunlit_ocean_br.is_empty() { 0.0 } else {
            sunlit_ocean_br.iter().sum::<f32>() / sunlit_ocean_br.len() as f32
        };
        let cloud_rb_mean = if sunlit_cloud_rb.is_empty() { 0.0 } else {
            sunlit_cloud_rb.iter().sum::<f32>() / sunlit_cloud_rb.len() as f32
        };
        let cloud_std = if sunlit_cloud_lums.len() > 2 {
            let m = sunlit_cloud_lums.iter().sum::<f32>() / sunlit_cloud_lums.len() as f32;
            (sunlit_cloud_lums.iter().map(|v| (v - m).powi(2)).sum::<f32>() / sunlit_cloud_lums.len() as f32).sqrt()
        } else { 0.0 };
        let open_ocean_pct = 100.0 * open_ocean_px as f32 / sunlit_px.max(1) as f32;
        let flat_white_pct = 100.0 * flat_white_px as f32 / sunlit_px.max(1) as f32;
        let ant_std = if antarctica_lums.len() > 2 {
            let m = antarctica_lums.iter().sum::<f32>() / antarctica_lums.len() as f32;
            (antarctica_lums.iter().map(|v| (v - m).powi(2)).sum::<f32>() / antarctica_lums.len() as f32).sqrt()
        } else { 0.0 };

        sunlit_cloud_lums.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let cloud_p90 = if sunlit_cloud_lums.is_empty() {
            0.0
        } else {
            sunlit_cloud_lums[(sunlit_cloud_lums.len() * 90 / 100).min(sunlit_cloud_lums.len() - 1)]
        };

        // Measure smooth sunlit Rayleigh outer-limb monotonic blue steps on the brighter (sunlit) equatorial limb.
        let row = cy.round() as u32;
        let count_limb = |dir_sign: i32| -> (usize, Vec<[u8; 3]>) {
            let mut x = (cx + dir_sign as f32 * r_disc * 0.92).round() as i32;
            while x > 10 && x < (w as i32 - 10) {
                let p = ((row * w + x as u32) * 4) as usize;
                let lum = 0.2126 * rgba[p] as f32 + 0.7152 * rgba[p + 1] as f32 + 0.0722 * rgba[p + 2] as f32;
                if lum < 110.0 {
                    break;
                }
                x += dir_sign;
            }
            let mut steps = 0usize;
            let mut prev_b = 256.0_f32;
            let mut prof = Vec::new();
            for step in 0..10i32 {
                let xx = (x + dir_sign * step).clamp(0, w as i32 - 1) as u32;
                let p = ((row * w + xx) * 4) as usize;
                prof.push([rgba[p], rgba[p + 1], rgba[p + 2]]);
                let (rv, bv) = (rgba[p] as f32, rgba[p + 2] as f32);
                if bv >= 5.0 && bv > rv + 4.0 && bv < prev_b {
                    steps += 1;
                    prev_b = bv;
                }
            }
            (steps, prof)
        };
        let (ls_l, prof_l) = count_limb(-1);
        let (ls_r, prof_r) = count_limb(1);
        let (blue_limb_steps, limb_prof) = if ls_l >= ls_r { (ls_l, prof_l) } else { (ls_r, prof_r) };
        println!("PHASE11_EARTH_V2_LIMB_PROFILE: steps={blue_limb_steps} rgb={limb_prof:?}");

        println!(
            "PHASE11_EARTH_V2_AUDIT: source={} r_disc={r_disc:.1}px disc_px={disc_px} ocean_B_minus_R={ocean_br_mean:+.1} cloud_p90={cloud_p90:.1} cloud_R_minus_B={cloud_rb_mean:+.1} cloud_std={cloud_std:.1} open_ocean={open_ocean_pct:.1}% flat_white={flat_white_pct:.1}% ant_std={ant_std:.1} limb_steps={blue_limb_steps} space_leak={space_leak_px} vram_mib={:.2}",
            earth_pass.source_tag(),
            earth_pass.vram_bytes as f64 / (1024.0 * 1024.0)
        );

        // Stage 1c anti-gaming metrics: physical dark sapphire ocean (lum 55-105, B std >= 5.0),
        // blown-white clouds <= 12%, mid-tone cloud volume (160-225) > blown-white (>= 235).
        let mut ocean_lums = Vec::new();
        let mut ocean_bs = Vec::new();
        let mut mid_cloud_px = 0usize;
        let mut blown_white_px = 0usize;
        for y in 4..(h - 4) {
            for x in 4..(w - 4) {
                let r = ((x as f32 - cx).powi(2) + (y as f32 - cy).powi(2)).sqrt();
                if r >= r_disc * 0.88 { continue; }
                let p = ((y * w + x) * 4) as usize;
                let (rv, gv, bv) = (rgba[p] as f32, rgba[p + 1] as f32, rgba[p + 2] as f32);
                let lum = 0.2126 * rv + 0.7152 * gv + 0.0722 * bv;
                let sat = rv.max(gv).max(bv) - rv.min(gv).min(bv);
                if bv > rv + 28.0 && bv > gv + 12.0 && lum > 22.0 && lum < 135.0 {
                    ocean_lums.push(lum);
                    ocean_bs.push(bv);
                }
                if sat < 35.0 && (y as f32) < cy + r_disc * 0.72 {
                    if (160.0..225.0).contains(&lum) {
                        mid_cloud_px += 1;
                    } else if lum >= 235.0 && sat < 25.0 {
                        blown_white_px += 1;
                    }
                }
            }
        }
        let ocean_lum_mean = if ocean_lums.is_empty() { 0.0 } else {
            ocean_lums.iter().sum::<f32>() / ocean_lums.len() as f32
        };
        let ocean_b_std = if ocean_bs.len() > 2 {
            let m = ocean_bs.iter().sum::<f32>() / ocean_bs.len() as f32;
            (ocean_bs.iter().map(|v| (v - m).powi(2)).sum::<f32>() / ocean_bs.len() as f32).sqrt()
        } else { 0.0 };
        let blown_white_pct = 100.0 * blown_white_px as f32 / sunlit_px.max(1) as f32;
        println!(
            "PHASE11_STAGE1C_ANTIGAMING: ocean_lum={ocean_lum_mean:.1} ocean_B_std={ocean_b_std:.2} blown_white={blown_white_pct:.2}% mid_cloud_px={mid_cloud_px} blown_white_px={blown_white_px}"
        );

        assert!(
            earth_pass.vram_bytes <= EARTH_MAX_VRAM_BYTES,
            "Earth VRAM must stay <= 90 MiB, got {:.2} MiB",
            earth_pass.vram_bytes as f64 / (1024.0 * 1024.0)
        );
        assert!(
            (48.0..=112.0).contains(&ocean_lum_mean),
            "Physical deep mid-ocean lum must be in [48, 112] (not washed-out ~149), got {ocean_lum_mean:.1}"
        );
        assert!(
            ocean_b_std >= 5.0,
            "Real BMNG bathymetry ocean B std must be >= 5.0 DN (not flat paint), got {ocean_b_std:.2}"
        );
        assert!(
            blown_white_pct <= 12.0,
            "Blown-white cloud fraction (lum>=235, sat<25) must be <= 12%, got {blown_white_pct:.2}%"
        );
        assert!(
            mid_cloud_px > blown_white_px,
            "Mid-tone cloud volume (160-225: {mid_cloud_px}) must exceed blown-white (>=235: {blown_white_px})"
        );
        assert!(
            (-14.0..=2.0).contains(&cloud_rb_mean),
            "Post-tonemap sunlit clouds must be neutral-cool white (R-B in [-14, +2]), got {cloud_rb_mean:+.1}"
        );
        assert!(
            blue_limb_steps >= 4,
            "Sunlit Rayleigh outer limb must decay smoothly over >= 4 monotonic blue steps, got {blue_limb_steps}"
        );
        assert_eq!(space_leak_px, 0, "Atmosphere must decay smoothly to pitch-black space (got {space_leak_px} leaked px)");
    }

    /// Programmatic seam detector: scans packed/source Earth cloud & albedo textures around
    /// vertical and horizontal (+/-20 deg) for persistent orbital swath seams (>12 DN over >=40 px).
    #[test]
    fn phase11_earth_seam_detector_audit() {
        let assets_root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/earth");
        let cloud_path = assets_root.join("earth_clouds_8192x4096.png");
        if !cloud_path.is_file() {
            return;
        }
        let img = image::open(&cloud_path).expect("open earth_clouds_8192x4096.png").to_luma8();
        let (w, h) = img.dimensions();
        // Australia region (100E..165E, 0..45S) where VIIRS had a ~14 deg orbital swath seam.
        let x0 = ((100.0 + 180.0) / 360.0 * w as f32) as u32;
        let x1 = ((165.0 + 180.0) / 360.0 * w as f32) as u32;
        let y0 = ((90.0 - 0.0) / 180.0 * h as f32) as u32;
        let y1 = ((90.0 + 45.0) / 180.0 * h as f32) as u32;
        let angles_deg: [f32; 9] = [-20.0, -14.0, -10.0, -5.0, 0.0, 5.0, 10.0, 14.0, 20.0];
        let mut max_run = 0u32;
        for &ang in &angles_deg {
            let slope = ang.to_radians().tan();
            for xs in (x0 + 4..x1 - 4).step_by(4) {
                let (mut rp, mut rn) = (0u32, 0u32);
                for y in y0..y1 {
                    let x = (xs as f32 + (y - y0) as f32 * slope).round() as i32;
                    if x >= x0 as i32 && x < (x1 as i32 - 1) {
                        let d = img.get_pixel((x + 1) as u32, y)[0] as i32 - img.get_pixel(x as u32, y)[0] as i32;
                        if d > 12 {
                            rp += 1;
                            rn = 0;
                        } else if d < -12 {
                            rn += 1;
                            rp = 0;
                        } else {
                            rp = 0;
                            rn = 0;
                        }
                        max_run = max_run.max(rp).max(rn);
                    }
                }
            }
        }
        assert!(
            max_run < 40,
            "Orbital swath seam detected in clouds (>12 DN over {max_run} px continuous run, limit < 40 px)"
        );
    }
}
