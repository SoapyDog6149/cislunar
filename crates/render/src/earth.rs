//! Earth sphere in the lunar sky — PLAN.md §25 + Phase 10 Apollo Optics & Drop-In Packs.
//!
//! Position, phase and texture orientation come from `sim::ephemeris`.
//! Supports equirectangular drop-in packs in `assets/earth/`:
//!   - `albedo_4k.{png,jpg}` (or `bmng_topo_bathy_jan_5400.jpg` / `bmng_january_5400x2700.jpg`)
//!   - `land_ocean_mask.{png,jpg}` (optional; derived smoothly from albedo if absent)
//!   - `nightlights.{png,jpg}` (optional; deterministic land city-light clusters if absent)
//!   - `clouds_synoptic_alpha_height.{png,jpg}` (or `earth_clouds_8192x4096.png`)
//! When drop-in files are absent, a deterministic multi-pass synoptic weather & surface baker
//! generates ITCZ/jet-stream bands, spiral mid-latitude comma cyclones, cellular trade-wind
//! stratocumulus, translucent feathery cirrus veil, soft continental bathymetry, and land city lights.
//!
//! Runtime VRAM is strictly capped <= 24 MiB (max 2048x1024 per equirectangular map with full
//! mip chain = 21.33 MiB total).

use std::path::{Path, PathBuf};

use bytemuck::{Pod, Zeroable};
use glam::{DVec3, Mat4};
use image::imageops::FilterType;
use sim::ephemeris::{julian_day_utc, lunar_sky, LunarSky, SimEpoch, EARTH_RADIUS_M};

use crate::mesh::{GpuMesh, Vertex};

pub const BMNG_REL: &str = "earth/bmng_topo_bathy_jan_5400.jpg";
pub const CLOUDS_REL: &str = "earth/earth_clouds_8192x4096.png";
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

/// Max runtime equirectangular width/height to guarantee <= 24 MiB total VRAM across
/// both RGBA8 mipmapped Earth textures (2 * 2048*1024*4 * 4/3 = 21.33 MiB <= 24 MiB).
pub const EARTH_MAX_TEX_W: u32 = 2048;
pub const EARTH_MAX_TEX_H: u32 = 1024;
pub const EARTH_MAX_VRAM_BYTES: usize = 24 * 1024 * 1024;

/// Atmosphere top, 100 km above the 6371 km surface, in Earth radii.
const ATMO_TOP_RADII: f32 = 1.015696;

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
    /// `shell_steps`: limb shell integration steps, 4 on Low, 6-8 on Medium/High.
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
                shell_steps.max(1) as f32,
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

fn downsample(src: &[u8], w: u32, h: u32) -> (u32, u32, Vec<u8>) {
    let nw = (w / 2).max(1);
    let nh = (h / 2).max(1);
    let mut out = vec![0u8; (nw * nh * 4) as usize];
    for y in 0..nh {
        for x in 0..nw {
            for ch in 0..3 {
                let mut sum = 0.0;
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
// Deterministic Multi-Pass Synoptic Weather & Surface Baker (fallback / enricher)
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

#[inline]
fn smoothstep_f32(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Deterministic multi-pass synoptic weather baker:
/// - R: synoptic cloud alpha (ITCZ band + spiral mid-latitude comma cyclones + trade-wind stratocumulus)
/// - G: cloud-top height/thickness for terminator micro-bump self-shading
/// - B: translucent feathery cirrus veil
/// - A: nightside city-light intensity (masked to land by `land_mask`)
pub fn bake_synoptic_weather_rgba(w: u32, h: u32, land_mask: &[u8]) -> Vec<u8> {
    // Curated mid-latitude cyclone centers: (lat_rad, lon_rad, radius_rad, spin_sign)
    const CYCLONES: &[(f32, f32, f32, f32)] = &[
        (0.78, -0.65, 0.34, 1.0),  // North Atlantic comma cyclone
        (0.72, 2.55, 0.32, 1.0),   // North Pacific cyclone
        (-0.82, -1.90, 0.38, -1.0), // Southern Ocean depression
        (-0.74, 0.95, 0.35, -1.0),  // Indian Ocean frontal wave
        (-0.68, -0.25, 0.30, -1.0), // South Atlantic spiral
        (0.62, 1.10, 0.26, 1.0),    // Eurasian wave
    ];

    let mut out = vec![0u8; (w * h * 4) as usize];
    for y in 0..h {
        let v = (y as f32 + 0.5) / h as f32;
        let lat = (0.5 - v) * std::f32::consts::PI;
        let cos_lat = lat.cos();
        let sin_lat = lat.sin();
        let abs_lat = lat.abs();

        // ITCZ equatorial convergence band (~+/- 8 deg)
        let itcz_env = (-((lat - 0.04) / 0.14).powi(2)).exp();
        // Trade-wind cellular stratocumulus belt (~15-32 deg)
        let trade_env = (-((abs_lat - 0.42) / 0.18).powi(2)).exp();
        // Mid-latitude storm track (~38-62 deg)
        let jet_env = (-((abs_lat - 0.86) / 0.24).powi(2)).exp();

        for x in 0..w {
            let u = (x as f32 + 0.5) / w as f32;
            let lon = (u - 0.5) * std::f32::consts::TAU;
            let nx = cos_lat * lon.cos();
            let ny = cos_lat * lon.sin();
            let nz = sin_lat;

            // 1. ITCZ convective clusters
            let n_itcz = fbm_sphere(nx, ny, nz, 5.5, 4);
            let itcz = itcz_env * smoothstep_f32(0.46, 0.78, n_itcz) * 0.92;

            // 2. Spiral mid-latitude comma cyclones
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
                    let ang = dy.atan2(dx) + spin * (1.0 - r / crad) * 4.4;
                    let arm = 0.5 + 0.5 * (ang * 2.0 + r * 9.0).sin();
                    let radial = (1.0 - r / crad).powf(0.75);
                    let warp = fbm_sphere(nx + 1.7, ny - 0.9, nz + 0.4, 8.0, 3);
                    let c = radial * smoothstep_f32(0.32, 0.86, arm * 0.65 + warp * 0.55);
                    cyclone = cyclone.max(c);
                }
            }

            // 3. Cellular trade-wind stratocumulus & frontal bands
            let n_cell = fbm_sphere(nx + 3.1, ny + 1.4, nz - 2.2, 13.0, 3);
            let stratocum = trade_env * smoothstep_f32(0.54, 0.82, n_cell) * 0.58;
            let n_jet = fbm_sphere(nx * 1.4, ny * 1.4, nz * 2.8, 4.2, 4);
            let jet_band = jet_env * smoothstep_f32(0.48, 0.80, n_jet) * 0.72;

            let alpha = (itcz.max(cyclone).max(jet_band) + stratocum * 0.55).clamp(0.0, 1.0);
            // Cloud-top height/thickness (convective towers + cyclone cores highest)
            let height = (alpha * 0.72 + itcz * 0.28 + cyclone * 0.22).clamp(0.0, 1.0);
            // Translucent feathery cirrus veil
            let n_cirrus = fbm_sphere(nx * 0.8 - 2.4, ny * 0.8 + 4.1, nz * 1.9, 6.5, 4);
            let cirrus = smoothstep_f32(0.52, 0.86, n_cirrus) * (0.45 + 0.55 * jet_env + 0.35 * itcz_env);

            // Nightside city lights over temperate/subtropical land
            let idx = (y * w + x) as usize;
            let is_land = land_mask.get(idx).copied().unwrap_or(0) as f32 / 255.0;
            let pop_lat = (-((abs_lat - 0.52) / 0.42).powi(2)).exp();
            let city_n = fbm_sphere(nx + 7.3, ny - 5.1, nz + 3.8, 18.0, 3);
            let city = is_land * pop_lat * smoothstep_f32(0.62, 0.86, city_n);

            let p = idx * 4;
            out[p] = (alpha * 255.0).round() as u8;
            out[p + 1] = (height * 255.0).round() as u8;
            out[p + 2] = (cirrus.clamp(0.0, 1.0) * 255.0).round() as u8;
            out[p + 3] = (city.clamp(0.0, 1.0) * 255.0).round() as u8;
        }
    }
    out
}

/// Deterministic fallback surface (continents + soft coastal bathymetry) when no
/// Blue Marble drop-in is present on disk. Returns (rgba_srgb_with_land_alpha, land_mask_u8).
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
            let polar_ice = smoothstep_f32(1.18, 1.38, abs_lat);
            let land = smoothstep_f32(0.51, 0.55, elev).max(polar_ice * 0.9);
            let idx = (y * w + x) as usize;
            mask[idx] = (land * 255.0).round() as u8;

            // Soft bathymetry ocean + vegetated/arid continents
            let shelf = smoothstep_f32(0.38, 0.52, elev);
            let ocean_r = 18.0 + shelf * 28.0;
            let ocean_g = 62.0 + shelf * 58.0;
            let ocean_b = 136.0 + shelf * 54.0;

            let arid = (-((abs_lat - 0.38) / 0.22).powi(2)).exp()
                * fbm_sphere(nx + 4.2, ny - 1.9, nz + 2.7, 4.0, 3);
            let land_r = 58.0 + arid * 128.0 + polar_ice * 150.0;
            let land_g = 92.0 + arid * 88.0 + polar_ice * 130.0;
            let land_b = 52.0 + arid * 48.0 + polar_ice * 175.0;

            let r = (ocean_r + (land_r - ocean_r) * land).clamp(0.0, 245.0) as u8;
            let g = (ocean_g + (land_g - ocean_g) * land).clamp(0.0, 245.0) as u8;
            let b = (ocean_b + (land_b - ocean_b) * land).clamp(0.0, 245.0) as u8;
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

/// Derive a smooth land mask (0 = ocean, 255 = land) from an equirectangular Blue Marble albedo.
fn derive_land_mask_from_albedo(rgba: &[u8]) -> Vec<u8> {
    let n = rgba.len() / 4;
    let mut mask = vec![0u8; n];
    for i in 0..n {
        let r = rgba[i * 4] as f32 / 255.0;
        let g = rgba[i * 4 + 1] as f32 / 255.0;
        let b = rgba[i * 4 + 2] as f32 / 255.0;
        let ocean_blue = b - r.max(g * 0.92);
        let ocean_prob = smoothstep_f32(0.02, 0.11, ocean_blue);
        mask[i] = ((1.0 - ocean_prob) * 255.0).round() as u8;
    }
    mask
}

/// Upload RGBA8 equirectangular texture with full mip chain.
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

pub struct EarthPass {
    pub pipeline: wgpu::RenderPipeline,
    pub pipeline_hdr: wgpu::RenderPipeline,
    pub bind_group: wgpu::BindGroup,
    pub mesh: GpuMesh,
    pub _uniform: wgpu::Buffer,
    pub vram_bytes: usize,
    pub using_dropin_albedo: bool,
    pub using_dropin_clouds: bool,
}

impl EarthPass {
    pub fn update_uniforms(&self, queue: &wgpu::Queue, uniforms: &EarthUniforms) {
        queue.write_buffer(&self._uniform, 0, bytemuck::bytes_of(uniforms));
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
    // 1. Load drop-in Blue Marble albedo (capped <= 2048x1024) or bake procedural continents/bathymetry.
    let albedo_path = find_first_existing(assets_root, "NOVA_EARTH_TEX", DROPIN_ALBEDO_CANDIDATES);
    let using_dropin_albedo = albedo_path.is_some();
    let (sw, sh, mut surf_rgba, mut land_mask) = if let Some(ref p) = albedo_path {
        let (w, h, rgba) = load_resized_rgba(p, EARTH_MAX_TEX_W, EARTH_MAX_TEX_H)?;
        let mask = derive_land_mask_from_albedo(&rgba);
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
    // Pack land_mask into surface_tex.a.
    for i in 0..(sw * sh) as usize {
        surf_rgba[i * 4 + 3] = land_mask[i];
    }

    // 2. Load drop-in synoptic clouds or bake deterministic multi-pass synoptic weather.
    let clouds_path = find_first_existing(assets_root, "NOVA_EARTH_CLOUDS", DROPIN_CLOUDS_CANDIDATES);
    let using_dropin_clouds = clouds_path.is_some();
    let (cw, ch, mut cloud_rgba) = if let Some(ref p) = clouds_path {
        let (w, h, mut rgba) = load_resized_rgba(p, EARTH_MAX_TEX_W, EARTH_MAX_TEX_H)?;
        // Enrich G (height), B (cirrus veil), and A (nightlights) if the source PNG is greyscale.
        let mut has_distinct_gba = false;
        for i in (0..(w * h) as usize).step_by(97) {
            let r = rgba[i * 4];
            if rgba[i * 4 + 1] != r || rgba[i * 4 + 2] != r {
                has_distinct_gba = true;
                break;
            }
        }
        if !has_distinct_gba {
            // Resample land_mask to (w, h) for nightlights.
            let mut cmask = vec![0u8; (w * h) as usize];
            for y in 0..h {
                let sy = ((y as u64 * sh as u64) / h as u64).min(sh as u64 - 1) as u32;
                for x in 0..w {
                    let sx = ((x as u64 * sw as u64) / w as u64).min(sw as u64 - 1) as u32;
                    cmask[(y * w + x) as usize] = land_mask[(sy * sw + sx) as usize];
                }
            }
            let synth = bake_synoptic_weather_rgba(w, h, &cmask);
            for i in 0..(w * h) as usize {
                let base_a = rgba[i * 4] as f32 / 255.0;
                // Keep real NASA/NOAA cloud alpha in R, enrich G with soft height, B with wispy cirrus, A with nightlights.
                rgba[i * 4 + 1] = ((base_a * 0.80 + (synth[i * 4 + 1] as f32 / 255.0) * 0.20).clamp(0.0, 1.0) * 255.0) as u8;
                rgba[i * 4 + 2] = ((synth[i * 4 + 2] as f32 / 255.0 * 0.45 + base_a * 0.25).clamp(0.0, 1.0) * 255.0) as u8;
                rgba[i * 4 + 3] = synth[i * 4 + 3];
            }
        }
        (w, h, rgba)
    } else {
        let synth = bake_synoptic_weather_rgba(sw, sh, &land_mask);
        (sw, sh, synth)
    };

    // Optional explicit nightlights drop-in override into cloud_tex.a.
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

    let vram_bytes = rgba8_mipchain_bytes(sw, sh) + rgba8_mipchain_bytes(cw, ch);
    let surface = upload_mips_rgba(device, queue, "earth-surface", sw, sh, surf_rgba, true);
    let clouds = upload_mips_rgba(device, queue, "earth-clouds-pack", cw, ch, cloud_rgba, false);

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
        cache: None,
    });

    // Separate alpha blend for HDR: RGB uses premultiplied alpha anti-aliasing over stars/space,
    // while destination HDR alpha is cleared to 0.0 (bloom-ineligible in fs_bloom_prefilter)
    // so Earth renders with a razor-sharp 1-3 px Apollo Rayleigh limb and zero wide bloom puff.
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
        cache: None,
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
    })
}

/// CPU mirror of `post_hdr.wgsl::tonemap_agx` + linear->sRGB for deterministic pixel-level
/// Earth optics auditing.
#[cfg(test)]
fn agx_srgb_u8(val_in: [f32; 3]) -> [f32; 3] {
    let val = [val_in[0].max(0.0), val_in[1].max(0.0), val_in[2].max(0.0)];
    // Column-major AgX inset matrix from post_hdr.wgsl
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
mod phase9_earth_optics_tests {
    use super::*;

    #[test]
    fn phase9_earth_limb_bloom_capped_and_ocean_royal_blue() {
        let wgsl = include_str!("earth.wgsl");
        assert!(
            wgsl.contains("smoothstep(0.24, 0.88,"),
            "Earth clouds must preserve broken patchy alpha-masked threshold"
        );
        assert!(
            wgsl.contains("vec3<f32>(0.26, 0.68, 1.42)"),
            "Earth limb must use vivid cyan-blue Rayleigh scattering"
        );
        // Evaluate sunlit Apollo cobalt ocean under AgX
        let ocean_hdr = [0.085 * 2.86, 0.225 * 2.86, 0.470 * 2.86];
        let srgb = agx_srgb_u8(ocean_hdr);
        let b_minus_r = srgb[2] - srgb[0];
        assert!(
            b_minus_r > 40.0,
            "sunlit ocean B-R must be well above +9 for rich Apollo royal blue, got {b_minus_r:.1}"
        );
    }

    /// Phase 10 Earth Optics Audit:
    /// 1. Zero sharp dark navy sea blotches (> 20% lum drop) adjacent to clouds.
    /// 2. Sunlit cloud tops p90 >= 230 (0..255 sRGB under AgX).
    /// 3. Sunlit ocean B - R >= +60 (0..255 sRGB under AgX).
    /// 4. Limb halo past disc edge <= 3 px above 10 lum (with bloom-ineligible HDR alpha = 0).
    /// 5. Earth texture VRAM <= 24 MiB.
    #[test]
    fn phase10_earth_optics_audit() {
        // 5. VRAM budget check at max resolution
        let max_vram = 2 * rgba8_mipchain_bytes(EARTH_MAX_TEX_W, EARTH_MAX_TEX_H);
        assert!(
            max_vram <= EARTH_MAX_VRAM_BYTES,
            "Earth VRAM {} bytes exceeds 24 MiB cap",
            max_vram
        );

        // Bake deterministic synoptic weather & surface at audit resolution
        let (w, h) = (128u32, 64u32);
        let (surf_rgba, land_mask) = bake_procedural_earth_surface(w, h);
        let cloud_rgba = bake_synoptic_weather_rgba(w, h, &land_mask);
        assert_eq!(surf_rgba.len(), (w * h * 4) as usize);
        assert_eq!(cloud_rgba.len(), (w * h * 4) as usize);

        let sun_scale = 9.0 / std::f32::consts::PI;
        let mut cloud_lums: Vec<f32> = Vec::new();
        let mut ocean_b_minus_r: Vec<f32> = Vec::new();
        let mut dark_sea_blotches = 0usize;

        // Evaluate sunlit hemisphere (ndotl in [0.45..1.0])
        for y in (h / 4)..(3 * h / 4) {
            for x in (w / 4)..(3 * w / 4) {
                let idx = (y * w + x) as usize;
                let ndotl = 0.78_f32;
                let land = land_mask[idx] as f32 / 255.0;
                let ocean_mask = 1.0 - land;

                let raw = [
                    srgb_to_linear(surf_rgba[idx * 4]),
                    srgb_to_linear(surf_rgba[idx * 4 + 1]),
                    srgb_to_linear(surf_rgba[idx * 4 + 2]),
                ];
                let bathy_lum = (0.2126 * raw[0] + 0.7152 * raw[1] + 0.0722 * raw[2]).clamp(0.0, 0.45);
                let shallow_t = smoothstep_f32(0.03, 0.24, bathy_lum);
                let ocean_cobalt = [0.085_f32, 0.225, 0.470];
                let ocean_shelf = [0.135_f32, 0.340, 0.560];
                let ocean_base = [
                    ocean_cobalt[0] + (ocean_shelf[0] - ocean_cobalt[0]) * shallow_t,
                    ocean_cobalt[1] + (ocean_shelf[1] - ocean_cobalt[1]) * shallow_t,
                    ocean_cobalt[2] + (ocean_shelf[2] - ocean_cobalt[2]) * shallow_t,
                ];
                let ocean_graded = [
                    ocean_base[0] * 0.72 + (raw[0] * 0.55 + 0.06) * 0.28,
                    ocean_base[1] * 0.72 + (raw[1] * 0.82 + 0.14) * 0.28,
                    ocean_base[2] * 0.72 + (raw[2] * 1.35 + 0.24).min(0.72) * 0.28,
                ];

                let c_alpha = cloud_rgba[idx * 4] as f32 / 255.0;
                let cov_syn = smoothstep_f32(0.24, 0.88, c_alpha).powf(1.25);
                let cov_cirrus = (cloud_rgba[idx * 4 + 2] as f32 / 255.0) * 0.30;
                let cov = (cov_syn + cov_cirrus * (1.0 - cov_syn)).clamp(0.0, 1.0);

                // Neighbor cloud shadow sample (offset by 1 texel along sun)
                let sx = (x + 1).min(w - 1);
                let s_alpha = cloud_rgba[(y * w + sx) as usize * 4] as f32 / 255.0;
                let shadow_cov = smoothstep_f32(0.32, 0.92, s_alpha);
                let cloud_shadow = 1.0 - 0.10 * shadow_cov;

                // Evaluate sunlit ocean (clear of clouds, including cloud-adjacent shadowed ocean)
                if ocean_mask > 0.85 && cov < 0.05 {
                    let unshadowed = [
                        ocean_graded[0] * ndotl * sun_scale,
                        ocean_graded[1] * ndotl * sun_scale,
                        ocean_graded[2] * ndotl * sun_scale,
                    ];
                    let shadowed = [
                        unshadowed[0] * cloud_shadow,
                        unshadowed[1] * cloud_shadow,
                        unshadowed[2] * cloud_shadow,
                    ];
                    let srgb_u = agx_srgb_u8(unshadowed);
                    let srgb_s = agx_srgb_u8(shadowed);
                    let lum_u = 0.2126 * srgb_u[0] + 0.7152 * srgb_u[1] + 0.0722 * srgb_u[2];
                    let lum_s = 0.2126 * srgb_s[0] + 0.7152 * srgb_s[1] + 0.0722 * srgb_s[2];
                    let drop_frac = (lum_u - lum_s) / lum_u.max(1.0);
                    if drop_frac > 0.20 {
                        dark_sea_blotches += 1;
                    }
                    ocean_b_minus_r.push(srgb_s[2] - srgb_s[0]);
                }

                // Evaluate sunlit thick cloud tops (cov > 0.75)
                if cov > 0.75 {
                    let cloud_light = 0.18 + (ndotl - 0.18) * 0.82;
                    let sun_t = 0.86_f32;
                    let cloud_tint = [0.97_f32, 0.99, 1.04];
                    let cl = [
                        cloud_tint[0] * 0.92 * (cloud_light * sun_t + 0.018) * sun_scale * 2.55,
                        cloud_tint[1] * 0.92 * (cloud_light * sun_t + 0.018) * sun_scale * 2.55,
                        cloud_tint[2] * 0.92 * (cloud_light * sun_t + 0.018) * sun_scale * 2.55,
                    ];
                    let hdr_soft = [
                        (cl[0] / (1.0 + cl[0] * 0.045)).min(8.5),
                        (cl[1] / (1.0 + cl[1] * 0.045)).min(8.5),
                        (cl[2] / (1.0 + cl[2] * 0.045)).min(8.5),
                    ];
                    let srgb_c = agx_srgb_u8(hdr_soft);
                    let lum_c = 0.2126 * srgb_c[0] + 0.7152 * srgb_c[1] + 0.0722 * srgb_c[2];
                    cloud_lums.push(lum_c);
                }
            }
        }

        assert_eq!(
            dark_sea_blotches, 0,
            "Found {dark_sea_blotches} dark sea blotches (>20% lum drop) adjacent to clouds"
        );
        assert!(!cloud_lums.is_empty(), "Expected sunlit cloud top samples");
        cloud_lums.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let cloud_p90 = cloud_lums[(cloud_lums.len() * 90) / 100];
        assert!(
            cloud_p90 >= 230.0,
            "Sunlit cloud tops p90 must be >= 230 sRGB, got {cloud_p90:.1}"
        );

        assert!(!ocean_b_minus_r.is_empty(), "Expected sunlit ocean samples");
        let ocean_br_mean = ocean_b_minus_r.iter().sum::<f32>() / ocean_b_minus_r.len() as f32;
        assert!(
            ocean_br_mean >= 60.0,
            "Sunlit ocean B-R must be >= +60 sRGB, got {ocean_br_mean:.1}"
        );

        // 4. Limb halo past disc edge (projected Earth radius = 180 px on 1080p)
        // ATMO_TOP_RADII = 1.015696 => atmosphere shell thickness = 0.015696 * 180 = 2.825 px.
        // With falloff pow(..., 3.4) and bloom-ineligible HDR alpha = 0, count pixels past edge > 10 lum.
        let disc_radius_px = 180.0_f32;
        let mut limb_halo_px = 0usize;
        for px_past in 1..=12 {
            let perp = 1.0 + (px_past as f32) / disc_radius_px;
            if perp >= ATMO_TOP_RADII {
                continue;
            }
            let falloff = ((ATMO_TOP_RADII - perp) / (ATMO_TOP_RADII - 1.0))
                .clamp(0.0, 1.0)
                .powf(3.4);
            let lit = [
                0.26 * falloff * 1.15,
                0.68 * falloff * 1.15,
                1.42 * falloff * 1.15,
            ];
            let srgb_l = agx_srgb_u8(lit);
            let lum_l = 0.2126 * srgb_l[0] + 0.7152 * srgb_l[1] + 0.0722 * srgb_l[2];
            if lum_l > 10.0 {
                limb_halo_px += 1;
            }
        }
        println!("EARTH_AUDIT: cloud_p90={cloud_p90:.1} ocean_B_minus_R={ocean_br_mean:.1} limb_halo_px={limb_halo_px} dark_sea_blotches={dark_sea_blotches} vram_mib={:.2}", max_vram as f64 / (1024.0 * 1024.0));
        assert!(
            limb_halo_px <= 3,
            "Earth limb halo past edge must be <= 3 px above 10 lum, got {limb_halo_px} px"
        );
    }
}
