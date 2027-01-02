//! Phase 14b Stage 5 / 14b.1b: Clean-room Earth Volumetric Clouds (`blackrack` v3-inspired),
//! Earth-Proximity Atmosphere/Ocean/Nightlights/KSC Terrain Mesh,
//! Reentry Bow-Shock Plasma (`Firefly`-inspired), Volumetric Explosions (`ksp-volumetric-explosions`-inspired),
//! and explicit `EarthVramBudget` accounting (`<= 1,024 MiB` hard cap).
//!
//! ALL passes in this module are strictly gated OFF when Earth proximity is inactive
//! (including the `llo` Vulkan parity benchmark: `0 / 921,600`, `max_abs = 0`).

use std::path::Path;
use std::sync::Arc;

use bytemuck::{Pod, Zeroable};
use glam::{DVec3, Vec3};
use wgpu::util::DeviceExt;

use crate::camera::{look_at_camera_relative, perspective_reversed_z};
use crate::earth::try_upload_ebck;
use crate::pak::{TileKey, TileKind, TilePakReader};
use crate::post_hdr::{PostHdrInput, PostHdrRenderer};

pub const CLOUD_BASE_NOISE_DIM: u32 = 128;
pub const CLOUD_DETAIL_NOISE_DIM: u32 = 32;
pub const CLOUD_WEATHER_W: u32 = 1024;
pub const CLOUD_WEATHER_H: u32 = 512;
pub const CLOUD_WEATHER_REAL_W: u32 = 2048;
pub const CLOUD_WEATHER_REAL_H: u32 = 1024;
pub const CLOUD_PRIMARY_STEPS: u32 = 64;
pub const CLOUD_LIGHT_STEPS: u32 = 6;
pub const MAX_BLAST_SLOTS: usize = 64;
pub const MAX_REENTRY_SPARKS: usize = 2_048;

pub const EARTH_STACK_VRAM_CAP_MIB: f64 = 1_024.0;
pub const TOTAL_RTX3060_VRAM_CAP_MIB: f64 = 5_120.0;

pub const EARTH_MEAN_RADIUS_M: f64 = 6_371_000.0;

// Exact-zero elevation quantization shared between `pack_earth_tiles` and `earth_volumetrics`.
// 0 -> -11,000.0 m, 35,200 -> 0.0 m EXACT, 65,535 -> +9,479.6875 m.
pub const EARTH_ELEV_ZERO_U16: u16 = 35_200;
pub const EARTH_ELEV_STEP_M: f64 = 0.3125;

#[inline]
pub fn quantize_earth_elev_m(h_m: f64) -> u16 {
    let q = (h_m / EARTH_ELEV_STEP_M).round() + EARTH_ELEV_ZERO_U16 as f64;
    q.clamp(0.0, 65_535.0) as u16
}

#[inline]
pub fn dequantize_earth_elev_m(q: u16) -> f64 {
    (q as f64 - EARTH_ELEV_ZERO_U16 as f64) * EARTH_ELEV_STEP_M
}

// Regional high-resolution Earth patch definitions (shared with `pack_earth_tiles.rs`).
pub const EARTH_KSC_FACE: u8 = 10;
pub const EARTH_KSC_CENTER_LAT_DEG: f64 = 28.608;
pub const EARTH_KSC_CENTER_LON_DEG: f64 = -80.604;
pub const EARTH_KSC_HALF_SPAN_DEG: f64 = 0.38;

pub const EARTH_PACIFIC_FACE: u8 = 11;
pub const EARTH_PACIFIC_CENTER_LAT_DEG: f64 = 13.3;
pub const EARTH_PACIFIC_CENTER_LON_DEG: f64 = -169.1;
pub const EARTH_PACIFIC_HALF_SPAN_DEG: f64 = 2.0;

pub const EARTH_ROCKIES_FACE: u8 = 12;
pub const EARTH_ROCKIES_CENTER_LAT_DEG: f64 = 39.6;
pub const EARTH_ROCKIES_CENTER_LON_DEG: f64 = -106.0;
pub const EARTH_ROCKIES_HALF_SPAN_DEG: f64 = 0.40;

pub const EARTH_NIGHTLIGHTS_FACE: u8 = 20;
pub const EARTH_LANDMASK_FACE: u8 = 21;
pub const EARTH_KSC_ALBEDO_FACE: u8 = 22;
pub const EARTH_ROCKIES_ALBEDO_FACE: u8 = 23;

pub const EARTH_GLOBAL_CUBE_MAX_LEVEL: u8 = 3;
pub const EARTH_KSC_MIN_LEVEL: u8 = 6;
pub const EARTH_KSC_MAX_LEVEL: u8 = 9;
pub const EARTH_PACIFIC_MIN_LEVEL: u8 = 6;
pub const EARTH_PACIFIC_MAX_LEVEL: u8 = 8;
pub const EARTH_ROCKIES_MIN_LEVEL: u8 = 6;
pub const EARTH_ROCKIES_MAX_LEVEL: u8 = 9;

const BASE_TILE_PERIOD_M: f64 = 220_000.0;
const DET_TILE_PERIOD_M: f64 = 28_000.0;
const H_CLOUD_BASE_M: f64 = 1_500.0;
const H_CLOUD_TOP_M: f64 = 13_500.0;
const H_ATMO_PROX_M: f64 = 120_000.0;

/// Explicit Earth environment GPU VRAM breakdown (MiB).
#[derive(Clone, Copy, Debug)]
pub struct EarthVramBudget {
    pub global_earth_maps_mib: f64,
    pub cirrus_parallax_mib: f64,
    pub regional_tiles_lru_cap_mib: f64,
    pub cloud_noise_3d_mib: f64,
    pub cloud_weather_2d_mib: f64,
    pub cloud_temporal_rts_mib: f64,
    pub reentry_vfx_pool_mib: f64,
    pub explosion_vfx_pool_mib: f64,
}

impl EarthVramBudget {
    /// Default Phase 14b `1920×1080` half-res cloud budget (`960×540` ping-pong).
    pub const fn default_1080p() -> Self {
        Self {
            global_earth_maps_mib: 125.33,    // 8K BC7 + 8K BC4 clouds + 4K BC5 + 8K BC4 mask + 8K BC4 night
            cirrus_parallax_mib: 1.33,        // 1024^2 R8Unorm mipmapped
            regional_tiles_lru_cap_mib: 128.0,// earth_tiles.pak LRU + KSC mesh cap
            cloud_noise_3d_mib: 8.13,         // 128^3 Rgba8 (8.00) + 32^3 Rgba8 (0.125)
            cloud_weather_2d_mib: 8.00,       // 2048x1024 Rgba8 from NASA clouds
            cloud_temporal_rts_mib: 16.59,    // 3x 960x540 Rgba16F + 960x540 R32F depth + upsample
            reentry_vfx_pool_mib: 16.00,      // bow-shock mesh + wake ribbon + 2048 sparks
            explosion_vfx_pool_mib: 16.00,    // 64 blast slots + soot/shock/ember pools
        }
    }

    pub fn total_earth_mib(&self) -> f64 {
        self.global_earth_maps_mib
            + self.cirrus_parallax_mib
            + self.regional_tiles_lru_cap_mib
            + self.cloud_noise_3d_mib
            + self.cloud_weather_2d_mib
            + self.cloud_temporal_rts_mib
            + self.reentry_vfx_pool_mib
            + self.explosion_vfx_pool_mib
    }

    pub fn print_report(&self) {
        let tot = self.total_earth_mib();
        println!("=== Phase 14b Earth Stack VRAM Budget (cap <= {EARTH_STACK_VRAM_CAP_MIB:.0} MiB) ===");
        println!("  Global Earth BC7/BC5/BC4 maps:  {:6.2} MiB", self.global_earth_maps_mib);
        println!("  Cirrus parallax R8 mipchain:    {:6.2} MiB", self.cirrus_parallax_mib);
        println!("  Regional earth_tiles.pak LRU:   {:6.2} MiB (cap)", self.regional_tiles_lru_cap_mib);
        println!("  Cloud 3D Perlin-Worley + curl:  {:6.2} MiB (128³ + 32³)", self.cloud_noise_3d_mib);
        println!("  Cloud 2D weather map (2048×1024):{:5.2} MiB", self.cloud_weather_2d_mib);
        println!("  Cloud half-res temporal RTs:    {:6.2} MiB (960×540 ping-pong)", self.cloud_temporal_rts_mib);
        println!("  Reentry plasma/wake/sparks:     {:6.2} MiB (2,048 sparks)", self.reentry_vfx_pool_mib);
        println!("  Volumetric explosion pool:      {:6.2} MiB (64 blast slots)", self.explosion_vfx_pool_mib);
        println!("  TOTAL EARTH STACK:              {:6.2} MiB (headroom: {:.2} MiB)", tot, EARTH_STACK_VRAM_CAP_MIB - tot);
    }
}

/// Earth-proximity exposure shift preserving sunlit cloud top detail (albedo ~0.82-0.90)
/// while keeping lunar `llo` exposure strictly untouched.
#[inline]
pub fn earth_proximity_ev_bias(earth_proximity_active: bool, alt_m: f64) -> f32 {
    if !earth_proximity_active || alt_m > 20_000_000.0 {
        return 0.0;
    }
    let t = (1.0 - (alt_m / 20_000_000.0).clamp(0.0, 1.0)) as f32;
    let s = t * t * (3.0 - 2.0 * t);
    -2.8 * s
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct CloudUniforms {
    pub inv_view_proj: [[f32; 4]; 4],
    pub cam_pos_earth_rel: [f32; 4],
    pub sun_dir_time: [f32; 4],
    pub params: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct CloudProxUniforms {
    pub inv_view_proj: [[f32; 4]; 4],
    pub prev_view_proj: [[f32; 4]; 4],
    pub cam_dir_re: [f32; 4],
    pub up_cam_h: [f32; 4],
    pub cam_fwd_rc: [f32; 4],
    pub sun_dir_time: [f32; 4],
    pub spheres: [f32; 4],
    pub params0: [f32; 4],
    pub params1: [f32; 4],
    pub cam_mod_base: [f32; 4],
    pub cam_mod_det: [f32; 4],
    pub ksc_params: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct EarthProxUniforms {
    pub view_proj: [[f32; 4]; 4],
    pub inv_view_proj: [[f32; 4]; 4],
    pub cam_dir_re: [f32; 4],
    pub up_cam_h: [f32; 4],
    pub sun_dir_time: [f32; 4],
    pub spheres: [f32; 4],
    pub ksc_bounds: [f32; 4],
    pub params: [f32; 4],
    pub ksc_extra: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct KscVertex {
    pub pos_cam_rel: [f32; 3],
    pub normal_ecef: [f32; 3],
    pub uv: [f32; 2],
    pub elev_m: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct ReentryUniforms {
    pub view_proj: [[f32; 4]; 4],
    pub flow_dir_intensity: [f32; 4],
    pub params: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct BlastUniforms {
    pub view_proj: [[f32; 4]; 4],
    pub center_age: [f32; 4],
    pub regime_scale: [f32; 4],
}

// ---------------------------------------------------------------------------
// Deterministic Tileable 3D Perlin-Worley + Curl Detail Noise Bakers
// ---------------------------------------------------------------------------

#[inline]
fn hash3(x: u32, y: u32, z: u32) -> f32 {
    let mut h = x.wrapping_mul(374_761_393)
        ^ y.wrapping_mul(668_265_263)
        ^ z.wrapping_mul(2_147_483_647);
    h = (h ^ (h >> 13)).wrapping_mul(1_274_126_177);
    ((h ^ (h >> 16)) & 0x00FF_FFFF) as f32 / 16_777_215.0
}

#[inline]
fn hash3_vec(ix: i32, iy: i32, iz: i32, seed: u32) -> [f32; 3] {
    let ux = ix as u32;
    let uy = iy as u32;
    let uz = iz as u32;
    let rx = hash3(ux.wrapping_add(seed), uy.wrapping_add(17), uz.wrapping_add(53));
    let ry = hash3(ux.wrapping_add(31), uy.wrapping_add(seed.wrapping_mul(3)), uz.wrapping_add(97));
    let rz = hash3(ux.wrapping_add(73), uy.wrapping_add(41), uz.wrapping_add(seed.wrapping_mul(7)));
    [rx, ry, rz]
}

#[inline]
fn fade(t: f32) -> f32 {
    t * t * t * (t * (t * 6.0 - 15.0) + 10.0)
}

#[inline]
fn lerp(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}

#[inline]
fn grad3_tileable(ix: i32, iy: i32, iz: i32, period: i32, seed: u32, dx: f32, dy: f32, dz: f32) -> f32 {
    let px = ix.rem_euclid(period);
    let py = iy.rem_euclid(period);
    let pz = iz.rem_euclid(period);
    let v = hash3_vec(px, py, pz, seed);
    let gx = v[0] * 2.0 - 1.0;
    let gy = v[1] * 2.0 - 1.0;
    let gz = v[2] * 2.0 - 1.0;
    let inv = 1.0 / (gx * gx + gy * gy + gz * gz).sqrt().max(1e-4);
    (gx * dx + gy * dy + gz * dz) * inv
}

fn perlin3_tileable(u: f32, v: f32, w: f32, freq: i32, seed: u32) -> f32 {
    let x = u * freq as f32;
    let y = v * freq as f32;
    let z = w * freq as f32;
    let x0 = x.floor() as i32;
    let y0 = y.floor() as i32;
    let z0 = z.floor() as i32;
    let fx = x - x0 as f32;
    let fy = y - y0 as f32;
    let fz = z - z0 as f32;
    let sx = fade(fx);
    let sy = fade(fy);
    let sz = fade(fz);

    let n000 = grad3_tileable(x0, y0, z0, freq, seed, fx, fy, fz);
    let n100 = grad3_tileable(x0 + 1, y0, z0, freq, seed, fx - 1.0, fy, fz);
    let n010 = grad3_tileable(x0, y0 + 1, z0, freq, seed, fx, fy - 1.0, fz);
    let n110 = grad3_tileable(x0 + 1, y0 + 1, z0, freq, seed, fx - 1.0, fy - 1.0, fz);
    let n001 = grad3_tileable(x0, y0, z0 + 1, freq, seed, fx, fy, fz - 1.0);
    let n101 = grad3_tileable(x0 + 1, y0, z0 + 1, freq, seed, fx - 1.0, fy, fz - 1.0);
    let n011 = grad3_tileable(x0, y0 + 1, z0 + 1, freq, seed, fx, fy - 1.0, fz - 1.0);
    let n111 = grad3_tileable(x0 + 1, y0 + 1, z0 + 1, freq, seed, fx - 1.0, fy - 1.0, fz - 1.0);

    let nx00 = lerp(n000, n100, sx);
    let nx10 = lerp(n010, n110, sx);
    let nx01 = lerp(n001, n101, sx);
    let nx11 = lerp(n011, n111, sx);
    let nxy0 = lerp(nx00, nx10, sy);
    let nxy1 = lerp(nx01, nx11, sy);
    (lerp(nxy0, nxy1, sz) * 0.5 + 0.5).clamp(0.0, 1.0)
}

fn worley3_tileable(u: f32, v: f32, w: f32, freq: i32, seed: u32) -> f32 {
    let x = u * freq as f32;
    let y = v * freq as f32;
    let z = w * freq as f32;
    let cx = x.floor() as i32;
    let cy = y.floor() as i32;
    let cz = z.floor() as i32;
    let mut min_d2 = 10.0_f32;
    for dz in -1..=1 {
        for dy in -1..=1 {
            for dx in -1..=1 {
                let nx = (cx + dx).rem_euclid(freq);
                let ny = (cy + dy).rem_euclid(freq);
                let nz = (cz + dz).rem_euclid(freq);
                let j = hash3_vec(nx, ny, nz, seed);
                let px = (cx + dx) as f32 + j[0] - x;
                let py = (cy + dy) as f32 + j[1] - y;
                let pz = (cz + dz) as f32 + j[2] - z;
                let d2 = px * px + py * py + pz * pz;
                if d2 < min_d2 {
                    min_d2 = d2;
                }
            }
        }
    }
    (1.0 - min_d2.sqrt().min(1.0)).clamp(0.0, 1.0)
}

fn perlin_fbm_tileable(u: f32, v: f32, w: f32, base_freq: i32) -> f32 {
    let mut sum = 0.0_f32;
    let mut norm = 0.0_f32;
    let mut amp = 1.0_f32;
    let mut f = base_freq;
    for oct in 0..4u32 {
        sum += amp * perlin3_tileable(u, v, w, f, 101 + oct * 37);
        norm += amp;
        amp *= 0.5;
        f *= 2;
    }
    sum / norm
}

fn worley_fbm_tileable(u: f32, v: f32, w: f32, base_freq: i32, seed: u32) -> f32 {
    let w0 = worley3_tileable(u, v, w, base_freq, seed);
    let w1 = worley3_tileable(u, v, w, base_freq * 2, seed + 19);
    let w2 = worley3_tileable(u, v, w, base_freq * 4, seed + 43);
    (w0 * 0.625 + w1 * 0.25 + w2 * 0.125).clamp(0.0, 1.0)
}

/// Deterministic zero-dependency tileable `128³` `Rgba8Unorm` Perlin–Worley 3D base volume.
/// - R: Perlin–Worley base shape
/// - G/B/A: Multi-octave Worley FBM at freqs 6/12/24 for crisp cloud-crown erosion
pub fn bake_perlin_worley_base_128() -> Vec<u8> {
    let dim = CLOUD_BASE_NOISE_DIM as usize;
    let slice_bytes = dim * dim * 4;
    let mut out = vec![0u8; dim * slice_bytes];
    let n_threads = std::thread::available_parallelism()
        .map(|n| n.get().clamp(1, 8))
        .unwrap_or(1);
    let chunk_z = (dim + n_threads - 1) / n_threads;

    std::thread::scope(|scope| {
        for (ti, buf_chunk) in out.chunks_mut(chunk_z * slice_bytes).enumerate() {
            let z_start = ti * chunk_z;
            scope.spawn(move || {
                let inv = 1.0 / dim as f32;
                let slices = buf_chunk.len() / slice_bytes;
                for lz in 0..slices {
                    let z = z_start + lz;
                    let w = z as f32 * inv;
                    for y in 0..dim {
                        let v = y as f32 * inv;
                        for x in 0..dim {
                            let u = x as f32 * inv;
                            let pf = perlin_fbm_tileable(u, v, w, 4);
                            let w4 = worley_fbm_tileable(u, v, w, 4, 211);
                            // Perlin-Worley remap produces puffy cumulus lobes separated by sharp clear breaks.
                            let pw = ((pf - (1.0 - w4) * 0.65) / (1.0 - (1.0 - w4) * 0.65).max(0.15))
                                .clamp(0.0, 1.0);
                            let wg = worley_fbm_tileable(u, v, w, 6, 307);
                            let wb = worley_fbm_tileable(u, v, w, 12, 401);
                            let wa = worley_fbm_tileable(u, v, w, 24, 509);
                            let idx = (lz * dim * dim + y * dim + x) * 4;
                            buf_chunk[idx] = (pw * 255.0).round() as u8;
                            buf_chunk[idx + 1] = (wg * 255.0).round() as u8;
                            buf_chunk[idx + 2] = (wb * 255.0).round() as u8;
                            buf_chunk[idx + 3] = (wa * 255.0).round() as u8;
                        }
                    }
                }
            });
        }
    });
    out
}

/// Deterministic tileable `32³` `Rgba8Unorm` Worley FBM + curl-noise detail erosion volume.
pub fn bake_worley_curl_detail_32() -> Vec<u8> {
    let dim = CLOUD_DETAIL_NOISE_DIM as usize;
    let inv = 1.0 / dim as f32;
    let eps = inv;
    let mut out = vec![0u8; dim * dim * dim * 4];
    for z in 0..dim {
        let w = z as f32 * inv;
        for y in 0..dim {
            let v = y as f32 * inv;
            for x in 0..dim {
                let u = x as f32 * inv;
                let r = worley_fbm_tileable(u, v, w, 4, 613);
                let g = worley_fbm_tileable(u, v, w, 8, 701);
                let b = worley_fbm_tileable(u, v, w, 12, 809);
                // Curl magnitude via central differences of 3 offset Perlin potentials.
                let px = |uu: f32, vv: f32, ww: f32| perlin3_tileable(uu.rem_euclid(1.0), vv.rem_euclid(1.0), ww.rem_euclid(1.0), 4, 911);
                let py = |uu: f32, vv: f32, ww: f32| perlin3_tileable(uu.rem_euclid(1.0), vv.rem_euclid(1.0), ww.rem_euclid(1.0), 4, 953);
                let pz = |uu: f32, vv: f32, ww: f32| perlin3_tileable(uu.rem_euclid(1.0), vv.rem_euclid(1.0), ww.rem_euclid(1.0), 4, 991);
                let dz_y = (pz(u, v + eps, w) - pz(u, v - eps, w)) * 0.5;
                let dy_z = (py(u, v, w + eps) - py(u, v, w - eps)) * 0.5;
                let dx_z = (px(u, v, w + eps) - px(u, v, w - eps)) * 0.5;
                let dz_x = (pz(u + eps, v, w) - pz(u - eps, v, w)) * 0.5;
                let dy_x = (py(u + eps, v, w) - py(u - eps, v, w)) * 0.5;
                let dx_y = (px(u, v + eps, w) - px(u, v - eps, w)) * 0.5;
                let cx = dz_y - dy_z;
                let cy = dx_z - dz_x;
                let cz = dy_x - dx_y;
                let curl_mag = ((cx * cx + cy * cy + cz * cz).sqrt() * 3.2).clamp(0.0, 1.0);
                let idx = ((z * dim + y) * dim + x) * 4;
                out[idx] = (r * 255.0).round() as u8;
                out[idx + 1] = (g * 255.0).round() as u8;
                out[idx + 2] = (b * 255.0).round() as u8;
                out[idx + 3] = (curl_mag * 255.0).round() as u8;
            }
        }
    }
    out
}

/// Legacy lightweight tileable 3D `Rgba8` Worley/FBM helper (preserved for backwards compat).
pub fn generate_cloud_noise_3d_rgba8(dim: u32) -> Vec<u8> {
    let mut out = vec![0u8; (dim * dim * dim * 4) as usize];
    for z in 0..dim {
        for y in 0..dim {
            for x in 0..dim {
                let u = x as f32 / dim as f32;
                let v = y as f32 / dim as f32;
                let w = z as f32 / dim as f32;
                let r = (0.5 + 0.5 * (u * core::f32::consts::TAU * 3.0).sin()
                    * (v * core::f32::consts::TAU * 3.0).cos()
                    * (w * core::f32::consts::TAU * 2.0).cos())
                    .mul_add(0.45, 0.55 * hash3(x / 4, y / 4, z / 4));
                let g = hash3(x / 2 + 11, y / 2 + 7, z / 2 + 3);
                let b = hash3(x + 29, y + 17, z + 5);
                let idx = (((z * dim + y) * dim + x) * 4) as usize;
                out[idx] = (r.clamp(0.0, 1.0) * 255.0) as u8;
                out[idx + 1] = (g.clamp(0.0, 1.0) * 255.0) as u8;
                out[idx + 2] = (b.clamp(0.0, 1.0) * 255.0) as u8;
                out[idx + 3] = 255;
            }
        }
    }
    out
}

/// Legacy synthetic 2D weather map helper (preserved for offline tests without PNG).
pub fn generate_weather_map_rgba8(w: u32, h: u32) -> Vec<u8> {
    let mut out = vec![0u8; (w * h * 4) as usize];
    for y in 0..h {
        let lat = (0.5 - (y as f32 + 0.5) / h as f32) * core::f32::consts::PI;
        let itcz = (-((lat - 0.05) / 0.16).powi(2)).exp();
        let mid = (-((lat.abs() - 0.72) / 0.28).powi(2)).exp();
        for x in 0..w {
            let lon = ((x as f32 + 0.5) / w as f32 - 0.5) * core::f32::consts::TAU;
            let n1 = (lon * 3.0 + lat * 2.0).sin() * 0.5 + 0.5;
            let n2 = (lon * 7.0 - lat * 5.0).cos() * 0.5 + 0.5;
            let low = (itcz * 0.72 + mid * 0.55 + n1 * 0.35 - 0.22).clamp(0.0, 1.0);
            let mid_cov = (mid * 0.8 + n2 * 0.45 - 0.25).clamp(0.0, 1.0);
            let cirrus = (n2 * 0.65 * (0.4 + 0.6 * mid)).clamp(0.0, 1.0);
            let idx = ((y * w + x) * 4) as usize;
            out[idx] = (low * 255.0) as u8;
            out[idx + 1] = (mid_cov * 255.0) as u8;
            out[idx + 2] = 128;
            out[idx + 3] = (cirrus * 255.0) as u8;
        }
    }
    out
}

/// Build the real `2048×1024` `Rgba8Unorm` global weather/coverage/cloud-type/cirrus map
/// directly from NASA's `assets/earth/earth_clouds_8192x4096.png` mosaic.
/// - R: low cumulus/stratocumulus coverage
/// - G: mid altocumulus/frontal coverage
/// - B: cloud type / vertical tower height (0 = shallow cumulus, 1 = deep convective/anvil)
/// - A: high wispy cirrus outflow coverage
pub fn build_weather_map_from_nasa_clouds(assets_root: &Path) -> Result<(u32, u32, Vec<u8>), String> {
    let path = assets_root.join("earth/earth_clouds_8192x4096.png");
    let mut reader = image::ImageReader::open(&path)
        .map_err(|e| format!("open {}: {e}", path.display()))?;
    reader.no_limits();
    let img = reader
        .decode()
        .map_err(|e| format!("decode {}: {e}", path.display()))?
        .to_luma8();
    let (sw, sh) = img.dimensions();
    let raw = img.as_raw();
    let tw = CLOUD_WEATHER_REAL_W;
    let th = CLOUD_WEATHER_REAL_H;

    // Area-averaged optical density at 2048x1024 (zero aliasing).
    let mut dens = vec![0.0_f32; (tw * th) as usize];
    for y in 0..th {
        let y0 = (y as u64 * sh as u64 / th as u64) as u32;
        let y1 = (((y + 1) as u64 * sh as u64 / th as u64) as u32).max(y0 + 1).min(sh);
        for x in 0..tw {
            let x0 = (x as u64 * sw as u64 / tw as u64) as u32;
            let x1 = (((x + 1) as u64 * sw as u64 / tw as u64) as u32).max(x0 + 1).min(sw);
            let mut sum = 0u64;
            let mut cnt = 0u64;
            for sy in y0..y1 {
                let row = sy as usize * sw as usize;
                for sx in x0..x1 {
                    sum += raw[row + sx as usize] as u64;
                    cnt += 1;
                }
            }
            dens[(y * tw + x) as usize] = (sum as f32 / (cnt.max(1) as f32 * 255.0)).clamp(0.0, 1.0);
        }
    }

    // Wide blurred density proxy identifies convective cores & anvil cirrus outflow halos.
    let mut wide = vec![0.0_f32; dens.len()];
    let mut tmp = vec![0.0_f32; dens.len()];
    for y in 0..th as usize {
        for x in 0..tw as usize {
            let mut s = 0.0_f32;
            for dx in [-4i32, -2, 0, 2, 4] {
                let sx = (x as i32 + dx).rem_euclid(tw as i32) as usize;
                s += dens[y * tw as usize + sx];
            }
            tmp[y * tw as usize + x] = s * 0.2;
        }
    }
    for y in 0..th as usize {
        for x in 0..tw as usize {
            let mut s = 0.0_f32;
            for dy in [-4i32, -2, 0, 2, 4] {
                let sy = (y as i32 + dy).clamp(0, th as i32 - 1) as usize;
                s += tmp[sy * tw as usize + x];
            }
            wide[y * tw as usize + x] = s * 0.2;
        }
    }

    let mut out = vec![0u8; (tw * th * 4) as usize];
    for y in 0..th {
        let lat_rad = (0.5 - (y as f32 + 0.5) / th as f32) * core::f32::consts::PI;
        let abs_lat = lat_rad.abs();
        let itcz = (-((lat_rad - 0.04) / 0.24).powi(2)).exp();
        let jet = (-((abs_lat - 0.72) / 0.28).powi(2)).exp();
        for x in 0..tw {
            let idx = (y * tw + x) as usize;
            let d = dens[idx];
            let m = wide[idx];
            // Keep crisp clear ocean/desert regions while amplifying synoptic storms cleanly.
            let low = ((d - 0.06) / 0.82).clamp(0.0, 1.0).powf(0.88);
            let mid = (((d - 0.22) / 0.68).clamp(0.0, 1.0) * (0.65 + 0.35 * m)).clamp(0.0, 1.0);
            let tower = (m * 0.70 + (d - 0.35).max(0.0) * 0.55) * (0.55 + 0.45 * itcz.max(jet));
            // Cirrus favors thin edge wisps + jet-stream outflow halos around dense cloud decks.
            let edge = ((m - d * 0.55).max(0.0) * 1.9).clamp(0.0, 1.0);
            let thin = ((d - 0.03) / 0.36).clamp(0.0, 1.0) * (1.0 - ((d - 0.42) / 0.40).clamp(0.0, 1.0));
            let cirrus = ((edge * 0.65 + thin * 0.55) * (0.45 + 0.55 * jet.max(itcz * 0.7))).clamp(0.0, 1.0);

            let o = idx * 4;
            out[o] = (low * 255.0).round() as u8;
            out[o + 1] = (mid * 255.0).round() as u8;
            out[o + 2] = (tower.clamp(0.0, 1.0) * 255.0).round() as u8;
            out[o + 3] = (cirrus * 255.0).round() as u8;
        }
    }
    Ok((tw, th, out))
}

// ---------------------------------------------------------------------------
// `earth_tiles.pak` GPU Upload & Curved WGS84 KSC 3D Mesh Builder
// ---------------------------------------------------------------------------

fn upload_strip_bc4_from_pak(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    pak: &TilePakReader,
    face: u8,
    label: &str,
) -> Result<(wgpu::TextureView, u32, u32, usize), String> {
    let w = 8192u32;
    let h = 4096u32;
    let strips = 4u32;
    let strip_h = h / strips;
    let mips = (32 - w.max(h).leading_zeros()).min(14);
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
        format: wgpu::TextureFormat::Bc4RUnorm,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });

    let mut total_bytes = 0usize;
    for si in 0..strips {
        let key = TileKey::new(TileKind::AlbedoBc1, 0, face, si, 0);
        let bytes = pak
            .read_and_decode(key)
            .map_err(|e| format!("decode {label} strip {si}: {e}"))?
            .ok_or_else(|| format!("missing {label} strip {si} (face={face}) in earth_tiles.pak"))?;
        let bw = w / 4;
        let bh = strip_h / 4;
        if bytes.len() != (bw * bh * 8) as usize {
            return Err(format!(
                "{label} strip {si} byte length {} != expected {}",
                bytes.len(),
                bw * bh * 8
            ));
        }
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &tex,
                mip_level: 0,
                origin: wgpu::Origin3d {
                    x: 0,
                    y: si * strip_h,
                    z: 0,
                },
                aspect: wgpu::TextureAspect::All,
            },
            &bytes,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(bw * 8),
                rows_per_image: Some(bh),
            },
            wgpu::Extent3d {
                width: w,
                height: strip_h,
                depth_or_array_layers: 1,
            },
        );
        total_bytes += bytes.len();
    }

    let (mut lw, mut lh) = ((w / 2).max(1), (h / 2).max(1));
    for m in 1..mips {
        let key = TileKey::new(TileKind::AlbedoBc1, m as u8, face, 0, 0);
        let bytes = pak
            .read_and_decode(key)
            .map_err(|e| format!("decode {label} mip {m}: {e}"))?
            .ok_or_else(|| format!("missing {label} mip {m} (face={face}) in earth_tiles.pak"))?;
        let bw = (lw.max(4) + 3) / 4;
        let bh = (lh.max(4) + 3) / 4;
        if bytes.len() != (bw * bh * 8) as usize {
            return Err(format!(
                "{label} mip {m} byte length {} != expected {}",
                bytes.len(),
                bw * bh * 8
            ));
        }
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &tex,
                mip_level: m,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &bytes,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(bw * 8),
                rows_per_image: Some(bh),
            },
            wgpu::Extent3d {
                width: (bw * 4).max(lw),
                height: (bh * 4).max(lh),
                depth_or_array_layers: 1,
            },
        );
        total_bytes += bytes.len();
        lw = (lw / 2).max(1);
        lh = (lh / 2).max(1);
    }

    Ok((tex.create_view(&Default::default()), w, h, total_bytes))
}

fn upload_ebck_bytes(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    label: &str,
    data: &[u8],
) -> Result<(wgpu::TextureView, u32, u32, usize), String> {
    if data.len() < 16 || &data[0..4] != b"EBCK" {
        return Err(format!("invalid EBCK header in {label}"));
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
    Ok((tex.create_view(&Default::default()), w, h, total_bytes))
}

#[inline]
pub fn lat_lon_to_ecef_dir(lat_rad: f64, lon_rad: f64) -> DVec3 {
    let cl = lat_rad.cos();
    DVec3::new(cl * lon_rad.cos(), cl * lon_rad.sin(), lat_rad.sin())
}

#[inline]
fn dir_to_cube_face_uv(d: DVec3) -> (u8, f64, f64) {
    let ax = d.x.abs();
    let ay = d.y.abs();
    let az = d.z.abs();
    let (face, sc, tc, ma) = if ax >= ay && ax >= az {
        if d.x >= 0.0 {
            (0u8, -d.z, -d.y, ax)
        } else {
            (1u8, d.z, -d.y, ax)
        }
    } else if ay >= ax && ay >= az {
        if d.y >= 0.0 {
            (2u8, d.x, d.z, ay)
        } else {
            (3u8, d.x, -d.z, ay)
        }
    } else if d.z >= 0.0 {
        (4u8, d.x, -d.y, az)
    } else {
        (5u8, -d.x, -d.y, az)
    };
    let u = (0.5 * (sc / ma + 1.0)).clamp(0.0, 1.0);
    let v = (0.5 * (tc / ma + 1.0)).clamp(0.0, 1.0);
    (face, u, v)
}

fn sample_pak_tile_u16(bytes: &[u8], ix: usize, iy: usize) -> f64 {
    let dim = crate::pak::HEIGHT_TILE_DIM;
    let cx = ix.min(dim - 1);
    let cy = iy.min(dim - 1);
    let off = (cy * dim + cx) * 2;
    let q = u16::from_le_bytes([bytes[off], bytes[off + 1]]);
    dequantize_earth_elev_m(q)
}

/// Build the curved WGS84 KSC `LC-39A` 3D terrain mesh from `earth_tiles.pak`:
/// - Inner `L9` SRTM patch: `513×513` vertices (`524,288` tris) spanning `±0.38°` around KSC
/// - Outer `L3` ETOPO skirt: `257×257` vertices (`131,072` tris) spanning `±1.80°` around KSC
/// Total: `655,360` triangles in camera-relative `f32` (subtracting `cam_pos_ecef` in `f64`).
pub fn build_ksc_terrain_mesh(
    pak: &TilePakReader,
    cam_pos_ecef: DVec3,
) -> Result<(Vec<KscVertex>, Vec<u32>, usize), String> {
    // 1. Decode KSC L9 8x8 tiles (264x264 with 4-texel overlap border).
    let n_tiles = 1usize << (EARTH_KSC_MAX_LEVEL - EARTH_KSC_MIN_LEVEL); // 8
    let mut ksc_tiles: Vec<Vec<u8>> = Vec::with_capacity(n_tiles * n_tiles);
    for tj in 0..n_tiles as u32 {
        for ti in 0..n_tiles as u32 {
            let key = TileKey::new(TileKind::HeightR16, EARTH_KSC_MAX_LEVEL, EARTH_KSC_FACE, ti, tj);
            let bytes = pak
                .read_and_decode(key)
                .map_err(|e| format!("decode KSC L9 ({ti},{tj}): {e}"))?
                .ok_or_else(|| format!("missing KSC L9 tile ({ti},{tj}) in earth_tiles.pak"))?;
            ksc_tiles.push(bytes);
        }
    }

    let sample_ksc_elev = |u: f64, v: f64| -> f64 {
        let uu = u.clamp(0.0, 1.0);
        let vv = v.clamp(0.0, 1.0);
        let fx = uu * n_tiles as f64;
        let fy = vv * n_tiles as f64;
        let ti = (fx.floor() as usize).min(n_tiles - 1);
        let tj = (fy.floor() as usize).min(n_tiles - 1);
        let lx = 4.0 + (fx - ti as f64) * 256.0;
        let ly = 4.0 + (fy - tj as f64) * 256.0;
        let ix = lx.floor().clamp(0.0, 262.0) as usize;
        let iy = ly.floor().clamp(0.0, 262.0) as usize;
        let tx = lx - ix as f64;
        let ty = ly - iy as f64;
        let tile = &ksc_tiles[tj * n_tiles + ti];
        let h00 = sample_pak_tile_u16(tile, ix, iy);
        let h10 = sample_pak_tile_u16(tile, ix + 1, iy);
        let h01 = sample_pak_tile_u16(tile, ix, iy + 1);
        let h11 = sample_pak_tile_u16(tile, ix + 1, iy + 1);
        let a = h00 + (h10 - h00) * tx;
        let b = h01 + (h11 - h01) * tx;
        a + (b - a) * ty
    };

    let lat_min_d = EARTH_KSC_CENTER_LAT_DEG - EARTH_KSC_HALF_SPAN_DEG;
    let lat_max_d = EARTH_KSC_CENTER_LAT_DEG + EARTH_KSC_HALF_SPAN_DEG;
    let lon_min_d = EARTH_KSC_CENTER_LON_DEG - EARTH_KSC_HALF_SPAN_DEG;
    let lon_max_d = EARTH_KSC_CENTER_LON_DEG + EARTH_KSC_HALF_SPAN_DEG;

    let inner_n = 513usize;
    let mut inner_h = vec![0.0_f64; inner_n * inner_n];
    for j in 0..inner_n {
        let v = j as f64 / (inner_n - 1) as f64;
        for i in 0..inner_n {
            let u = i as f64 / (inner_n - 1) as f64;
            // Clamp ocean vertices to sea level (h = 0.0 m) for crisp waterline while keeping land relief exact.
            inner_h[j * inner_n + i] = sample_ksc_elev(u, v).max(0.0);
        }
    }

    let mut verts: Vec<KscVertex> = Vec::with_capacity(inner_n * inner_n + 257 * 257);
    let mut indices: Vec<u32> = Vec::with_capacity((512 * 512 + 256 * 256) * 6);

    let dx_m = (EARTH_KSC_HALF_SPAN_DEG * 2.0).to_radians()
        * EARTH_MEAN_RADIUS_M
        * EARTH_KSC_CENTER_LAT_DEG.to_radians().cos()
        / (inner_n - 1) as f64;
    let dy_m = (EARTH_KSC_HALF_SPAN_DEG * 2.0).to_radians() * EARTH_MEAN_RADIUS_M / (inner_n - 1) as f64;

    for j in 0..inner_n {
        let v = j as f64 / (inner_n - 1) as f64;
        let lat_r = (lat_max_d - v * (lat_max_d - lat_min_d)).to_radians();
        for i in 0..inner_n {
            let u = i as f64 / (inner_n - 1) as f64;
            let lon_r = (lon_min_d + u * (lon_max_d - lon_min_d)).to_radians();
            let h = inner_h[j * inner_n + i];
            let up = lat_lon_to_ecef_dir(lat_r, lon_r);
            let east = DVec3::new(-up.y, up.x, 0.0).normalize();
            let north = up.cross(east).normalize();
            let il = i.saturating_sub(1);
            let ir = (i + 1).min(inner_n - 1);
            let jd = j.saturating_sub(1);
            let ju = (j + 1).min(inner_n - 1);
            let dh_dx = (inner_h[j * inner_n + ir] - inner_h[j * inner_n + il])
                / ((ir - il).max(1) as f64 * dx_m);
            let dh_dy = (inner_h[jd * inner_n + i] - inner_h[ju * inner_n + i])
                / ((ju - jd).max(1) as f64 * dy_m);
            // Slight vertical relief clarity on coastal dunes/ridges stays truthful (1.0x real elevation).
            let n_ecef = (up - east * dh_dx - north * dh_dy).normalize();
            let p_rel = up * (EARTH_MEAN_RADIUS_M + h) - cam_pos_ecef;
            verts.push(KscVertex {
                pos_cam_rel: [p_rel.x as f32, p_rel.y as f32, p_rel.z as f32],
                normal_ecef: [n_ecef.x as f32, n_ecef.y as f32, n_ecef.z as f32],
                uv: [u as f32, v as f32],
                elev_m: h as f32,
            });
        }
    }
    for j in 0..(inner_n - 1) {
        for i in 0..(inner_n - 1) {
            let i00 = (j * inner_n + i) as u32;
            let i10 = i00 + 1;
            let i01 = i00 + inner_n as u32;
            let i11 = i01 + 1;
            // Counter-clockwise outward winding (+east x +north = +up).
            indices.push(i00);
            indices.push(i01);
            indices.push(i10);
            indices.push(i10);
            indices.push(i01);
            indices.push(i11);
        }
    }

    // 2. Outer Florida/Atlantic ETOPO L3 skirt (257x257 = 131,072 tris, +/-1.80 deg).
    let outer_half_d = 1.80_f64;
    let olat_min = EARTH_KSC_CENTER_LAT_DEG - outer_half_d;
    let olat_max = EARTH_KSC_CENTER_LAT_DEG + outer_half_d;
    let olon_min = EARTH_KSC_CENTER_LON_DEG - outer_half_d;
    let olon_max = EARTH_KSC_CENTER_LON_DEG + outer_half_d;

    let mut cube_cache: std::collections::HashMap<(u8, u32, u32), Vec<u8>> =
        std::collections::HashMap::new();
    let global_n = 1u32 << EARTH_GLOBAL_CUBE_MAX_LEVEL; // 8

    let outer_base = verts.len() as u32;
    let outer_n = 257usize;
    for j in 0..outer_n {
        let ov = j as f64 / (outer_n - 1) as f64;
        let lat_d = olat_max - ov * (olat_max - olat_min);
        let lat_r = lat_d.to_radians();
        for i in 0..outer_n {
            let ou = i as f64 / (outer_n - 1) as f64;
            let lon_d = olon_min + ou * (olon_max - olon_min);
            let lon_r = lon_d.to_radians();
            let up = lat_lon_to_ecef_dir(lat_r, lon_r);
            let (face, fu, fv) = dir_to_cube_face_uv(up);
            let fx = fu * global_n as f64;
            let fy = fv * global_n as f64;
            let ti = (fx.floor() as u32).min(global_n - 1);
            let tj = (fy.floor() as u32).min(global_n - 1);
            let tile = cube_cache.entry((face, ti, tj)).or_insert_with(|| {
                let key = TileKey::new(TileKind::HeightR16, EARTH_GLOBAL_CUBE_MAX_LEVEL, face, ti, tj);
                pak.read_and_decode(key).ok().flatten().unwrap_or_default()
            });
            let mut h = if !tile.is_empty() {
                let ix = (4.0 + (fx - ti as f64) * 256.0).round().clamp(0.0, 263.0) as usize;
                let iy = (4.0 + (fy - tj as f64) * 256.0).round().clamp(0.0, 263.0) as usize;
                sample_pak_tile_u16(tile, ix, iy).max(0.0)
            } else {
                0.0
            };
            // Tuck outer skirt safely under inner L9 KSC patch inside inner bounds to guarantee zero Z-fighting.
            let iu = (lon_d - lon_min_d) / (lon_max_d - lon_min_d);
            let iv = (lat_max_d - lat_d) / (lat_max_d - lat_min_d);
            if iu > 0.01 && iu < 0.99 && iv > 0.01 && iv < 0.99 {
                h = -18.0;
            }
            let p_rel = up * (EARTH_MEAN_RADIUS_M + h) - cam_pos_ecef;
            verts.push(KscVertex {
                pos_cam_rel: [p_rel.x as f32, p_rel.y as f32, p_rel.z as f32],
                normal_ecef: [up.x as f32, up.y as f32, up.z as f32],
                uv: [iu as f32, iv as f32],
                elev_m: h as f32,
            });
        }
    }
    for j in 0..(outer_n - 1) {
        for i in 0..(outer_n - 1) {
            let i00 = outer_base + (j * outer_n + i) as u32;
            let i10 = i00 + 1;
            let i01 = i00 + outer_n as u32;
            let i11 = i01 + 1;
            indices.push(i00);
            indices.push(i01);
            indices.push(i10);
            indices.push(i10);
            indices.push(i01);
            indices.push(i11);
        }
    }

    let tris = indices.len() / 3;
    Ok((verts, indices, tris))
}

// ---------------------------------------------------------------------------
// Live `wgpu` Earth-Proximity + Volumetric Cloud + KSC Terrain Renderer
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
pub struct EarthProximityCamera {
    pub label: &'static str,
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_m: f64,
    pub target_ecef_dir: DVec3,
    pub target_alt_m: f64,
    pub up_hint: Option<DVec3>,
    pub sun_dir_ecef: Vec3,
    pub fovy_deg: f32,
    pub z_near: f32,
    pub coverage_bias: f32,
    pub density_scale: f32,
    pub sun_scale: f32,
    pub ev_scale: f32,
    pub manual_exposure: f32,
    pub bloom_enabled: bool,
    pub bloom_strength: f32,
    pub night_boost: f32,
    pub ksc_active: bool,
    pub ksc_local_cumulus_boost: f32,
    pub cloud_alt_bias_m: f32,
    pub max_march_len_m: f32,
    pub warmup_frames: u32,
    pub anim_time_s: f32,
}

#[derive(Clone, Debug)]
pub struct EarthGpuTelemetry {
    pub label: String,
    pub width: u32,
    pub height: u32,
    pub earth_albedo_dims: (u32, u32),
    pub earth_albedo_bytes: usize,
    pub nightlights_dims: (u32, u32),
    pub nightlights_bytes: usize,
    pub land_mask_dims: (u32, u32),
    pub land_mask_bytes: usize,
    pub cloud_3d_dims: (u32, u32, u32),
    pub detail_3d_dims: (u32, u32, u32),
    pub weather_map_dims: (u32, u32),
    pub cloud_rt_dims: (u32, u32),
    pub raymarch_steps: u32,
    pub light_steps: u32,
    pub temporal_warmup_frames: u32,
    pub ksc_mesh_tris: usize,
    pub raymarch_dispatches: u32,
    pub frame_vram_mib: f64,
    pub cloud_top_p99_lum: f32,
    pub p50_lum: f32,
    pub mean_rgb: [f32; 3],
    pub render_ms: f64,
}

impl EarthGpuTelemetry {
    pub fn print_stdout(&self) {
        println!(
            "[gpu-telemetry] {label} size={w}x{h} | earth_albedo={aw}x{ah}({ab}B) nightlights={nw}x{nh}({nb}B) land_mask={mw}x{mh}({mb}B) | cloud_3d={c0}x{c1}x{c2} detail_3d={d0}x{d1}x{d2} weather_map={ww}x{wh} cloud_rt={rw}x{rh} | raymarch_steps={rs} light_steps={ls} temporal_warmup_frames={wf} raymarch_dispatches={rd} | ksc_mesh_tris={kt} | frame_vram_mib={vm:.2} | cloud_top_p99_lum={p99:.1} p50_lum={p50:.1} mean_rgb=[{r:.1},{g:.1},{b:.1}] | ms={ms:.1}",
            label = self.label,
            w = self.width,
            h = self.height,
            aw = self.earth_albedo_dims.0,
            ah = self.earth_albedo_dims.1,
            ab = self.earth_albedo_bytes,
            nw = self.nightlights_dims.0,
            nh = self.nightlights_dims.1,
            nb = self.nightlights_bytes,
            mw = self.land_mask_dims.0,
            mh = self.land_mask_dims.1,
            mb = self.land_mask_bytes,
            c0 = self.cloud_3d_dims.0,
            c1 = self.cloud_3d_dims.1,
            c2 = self.cloud_3d_dims.2,
            d0 = self.detail_3d_dims.0,
            d1 = self.detail_3d_dims.1,
            d2 = self.detail_3d_dims.2,
            ww = self.weather_map_dims.0,
            wh = self.weather_map_dims.1,
            rw = self.cloud_rt_dims.0,
            rh = self.cloud_rt_dims.1,
            rs = self.raymarch_steps,
            ls = self.light_steps,
            wf = self.temporal_warmup_frames,
            rd = self.raymarch_dispatches,
            kt = self.ksc_mesh_tris,
            vm = self.frame_vram_mib,
            p99 = self.cloud_top_p99_lum,
            p50 = self.p50_lum,
            r = self.mean_rgb[0],
            g = self.mean_rgb[1],
            b = self.mean_rgb[2],
            ms = self.render_ms,
        );
    }
}

pub struct EarthProximityRenderer {
    device: Arc<wgpu::Device>,
    queue: Arc<wgpu::Queue>,
    width: u32,
    height: u32,
    half_w: u32,
    half_h: u32,

    pak: TilePakReader,
    earth_albedo_bytes: usize,
    earth_normal_bytes: usize,
    nightlights_bytes: usize,
    land_mask_bytes: usize,
    ksc_albedo_bytes: usize,
    ksc_mask_bytes: usize,
    weather_bytes: usize,
    noise_3d_bytes: usize,

    _earth_albedo_view: wgpu::TextureView,
    _earth_normal_view: wgpu::TextureView,
    _nightlights_view: wgpu::TextureView,
    _land_mask_view: wgpu::TextureView,
    _ksc_albedo_view: wgpu::TextureView,
    _ksc_mask_view: wgpu::TextureView,
    base_noise_view: wgpu::TextureView,
    detail_noise_view: wgpu::TextureView,
    weather_view: wgpu::TextureView,

    _depth_tex: wgpu::Texture,
    depth_view: wgpu::TextureView,
    out_tex: wgpu::Texture,
    out_view: wgpu::TextureView,
    cloud_cur_tex: wgpu::Texture,
    cloud_cur_view: wgpu::TextureView,
    cloud_depth_tex: wgpu::Texture,
    cloud_depth_view: wgpu::TextureView,
    cloud_hist_tex: [wgpu::Texture; 2],
    cloud_hist_views: [wgpu::TextureView; 2],

    post_hdr: PostHdrRenderer,

    prox_u_buf: wgpu::Buffer,
    cloud_u_buf: wgpu::Buffer,
    _empty_bg: wgpu::BindGroup,
    prox_bg: wgpu::BindGroup,
    globe_pl: wgpu::RenderPipeline,
    ksc_pl: wgpu::RenderPipeline,

    raymarch_bgl: wgpu::BindGroupLayout,
    raymarch_pl: wgpu::RenderPipeline,
    reproject_bgl: wgpu::BindGroupLayout,
    reproject_pl: wgpu::RenderPipeline,
    composite_bgl: wgpu::BindGroupLayout,
    composite_pl: wgpu::RenderPipeline,
    linear_samp: wgpu::Sampler,
    clamp_samp: wgpu::Sampler,
    ping: usize,
    frame_vram_mib: f64,
}

impl EarthProximityRenderer {
    pub fn new(
        device: Arc<wgpu::Device>,
        queue: Arc<wgpu::Queue>,
        assets_root: &Path,
        width: u32,
        height: u32,
    ) -> Result<Self, String> {
        let half_w = (width / 2).max(1);
        let half_h = (height / 2).max(1);

        let pak_path = assets_root.join("paks/earth_tiles.pak");
        let pak = TilePakReader::open(&pak_path)
            .map_err(|e| format!("open {}: {e}", pak_path.display()))?;

        // Reused real NASA assets from assets/earth/ (strictly read-only).
        let (earth_albedo_view, earth_albedo_bytes) = try_upload_ebck(
            &device,
            &queue,
            "earth-prox-albedo-8k",
            &assets_root.join("earth/albedo_8k.bc7"),
        )?;
        let (earth_normal_view, earth_normal_bytes) = try_upload_ebck(
            &device,
            &queue,
            "earth-prox-normal-4k",
            &assets_root.join("earth/land_normal_4k.bc5"),
        )?;

        // Real 8K ETOPO land/water mask & 8K Black Marble nightlights from earth_tiles.pak.
        let (nightlights_view, _, _, nightlights_bytes) = upload_strip_bc4_from_pak(
            &device,
            &queue,
            &pak,
            EARTH_NIGHTLIGHTS_FACE,
            "earth-prox-night-8k",
        )?;
        let (land_mask_view, _, _, land_mask_bytes) = upload_strip_bc4_from_pak(
            &device,
            &queue,
            &pak,
            EARTH_LANDMASK_FACE,
            "earth-prox-landmask-8k",
        )?;

        // Regional KSC 1024^2 BC7 albedo + R8 SRTM water/land mask from earth_tiles.pak.
        let ksc_ebck = pak
            .read_and_decode(TileKey::new(TileKind::AlbedoBc1, 0, EARTH_KSC_ALBEDO_FACE, 0, 0))
            .map_err(|e| format!("decode KSC albedo: {e}"))?
            .ok_or_else(|| "missing KSC albedo (0, 22, 0, 0) in earth_tiles.pak".to_string())?;
        let (ksc_albedo_view, _, _, ksc_albedo_bytes) =
            upload_ebck_bytes(&device, &queue, "earth-ksc-albedo-1k", &ksc_ebck)?;

        let ksc_mask_raw = pak
            .read_and_decode(TileKey::new(TileKind::AlbedoBc1, 1, EARTH_KSC_ALBEDO_FACE, 0, 0))
            .map_err(|e| format!("decode KSC mask: {e}"))?
            .ok_or_else(|| "missing KSC mask (1, 22, 0, 0) in earth_tiles.pak".to_string())?;
        let ksc_mask_bytes = ksc_mask_raw.len();
        let ksc_mask_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("earth-ksc-mask-1k"),
            size: wgpu::Extent3d {
                width: 1024,
                height: 1024,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::R8Unorm,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
        });
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &ksc_mask_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &ksc_mask_raw,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(1024),
                rows_per_image: Some(1024),
            },
            wgpu::Extent3d {
                width: 1024,
                height: 1024,
                depth_or_array_layers: 1,
            },
        );
        let ksc_mask_view = ksc_mask_tex.create_view(&Default::default());

        // Real tileable 3D Perlin-Worley (128^3) + Worley/curl detail (32^3) volumes.
        let t_noise = std::time::Instant::now();
        let base_noise = bake_perlin_worley_base_128();
        let detail_noise = bake_worley_curl_detail_32();
        let noise_3d_bytes = base_noise.len() + detail_noise.len();
        eprintln!(
            "[earth-volumetrics] baked 128³ Perlin-Worley + 32³ curl detail in {:.0} ms ({:.2} MiB)",
            t_noise.elapsed().as_secs_f64() * 1e3,
            noise_3d_bytes as f64 / (1024.0 * 1024.0)
        );
        let base_noise_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("cloud-base-noise-128"),
            size: wgpu::Extent3d {
                width: CLOUD_BASE_NOISE_DIM,
                height: CLOUD_BASE_NOISE_DIM,
                depth_or_array_layers: CLOUD_BASE_NOISE_DIM,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D3,
            format: wgpu::TextureFormat::Rgba8Unorm,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
        });
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &base_noise_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &base_noise,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(CLOUD_BASE_NOISE_DIM * 4),
                rows_per_image: Some(CLOUD_BASE_NOISE_DIM),
            },
            wgpu::Extent3d {
                width: CLOUD_BASE_NOISE_DIM,
                height: CLOUD_BASE_NOISE_DIM,
                depth_or_array_layers: CLOUD_BASE_NOISE_DIM,
            },
        );
        let base_noise_view = base_noise_tex.create_view(&Default::default());

        let detail_noise_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("cloud-detail-noise-32"),
            size: wgpu::Extent3d {
                width: CLOUD_DETAIL_NOISE_DIM,
                height: CLOUD_DETAIL_NOISE_DIM,
                depth_or_array_layers: CLOUD_DETAIL_NOISE_DIM,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D3,
            format: wgpu::TextureFormat::Rgba8Unorm,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
        });
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &detail_noise_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &detail_noise,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(CLOUD_DETAIL_NOISE_DIM * 4),
                rows_per_image: Some(CLOUD_DETAIL_NOISE_DIM),
            },
            wgpu::Extent3d {
                width: CLOUD_DETAIL_NOISE_DIM,
                height: CLOUD_DETAIL_NOISE_DIM,
                depth_or_array_layers: CLOUD_DETAIL_NOISE_DIM,
            },
        );
        let detail_noise_view = detail_noise_tex.create_view(&Default::default());

        // Real 2048x1024 weather map from NASA Blue Marble Clouds.
        let (ww, wh, weather_rgba) = build_weather_map_from_nasa_clouds(assets_root)?;
        let weather_bytes = weather_rgba.len();
        let weather_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("cloud-weather-2048"),
            size: wgpu::Extent3d {
                width: ww,
                height: wh,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8Unorm,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
        });
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &weather_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &weather_rgba,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(ww * 4),
                rows_per_image: Some(wh),
            },
            wgpu::Extent3d {
                width: ww,
                height: wh,
                depth_or_array_layers: 1,
            },
        );
        let weather_view = weather_tex.create_view(&Default::default());

        // Render targets & ping-pong cloud history.
        let depth_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("earth-prox-depth"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let depth_view = depth_tex.create_view(&Default::default());

        let out_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("earth-prox-out-srgb"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8UnormSrgb,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        let out_view = out_tex.create_view(&Default::default());

        let make_half = |label: &str, format: wgpu::TextureFormat| {
            let t = device.create_texture(&wgpu::TextureDescriptor {
                label: Some(label),
                size: wgpu::Extent3d {
                    width: half_w,
                    height: half_h,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            });
            let v = t.create_view(&Default::default());
            (t, v)
        };
        let (cloud_cur_tex, cloud_cur_view) = make_half("cloud-cur", wgpu::TextureFormat::Rgba16Float);
        let (cloud_depth_tex, cloud_depth_view) = make_half("cloud-depth", wgpu::TextureFormat::R32Float);
        let (h0_t, h0_v) = make_half("cloud-hist-0", wgpu::TextureFormat::Rgba16Float);
        let (h1_t, h1_v) = make_half("cloud-hist-1", wgpu::TextureFormat::Rgba16Float);

        let post_hdr = PostHdrRenderer::new(
            &device,
            &queue,
            width,
            height,
            1,
            wgpu::TextureFormat::Rgba8UnormSrgb,
        );

        let linear_samp = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("earth-prox-wrap-linear"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let clamp_samp = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("earth-prox-clamp-linear"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let noise_samp = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("cloud-3d-repeat-linear"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            address_mode_w: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });

        let prox_u_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("earth-prox-uniforms"),
            size: std::mem::size_of::<EarthProxUniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let cloud_u_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("cloud-prox-uniforms"),
            size: std::mem::size_of::<CloudProxUniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        // Pipelines: earth.wgsl uses @group(1) for Earth-proximity & KSC passes.
        let earth_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("earth.wgsl"),
            source: wgpu::ShaderSource::Wgsl(include_str!("earth.wgsl").into()),
        });
        let empty_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("earth-prox-empty-bgl"),
            entries: &[],
        });
        let empty_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("earth-prox-empty-bg"),
            layout: &empty_bgl,
            entries: &[],
        });
        let tex2d_entry = |binding: u32| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Texture {
                sample_type: wgpu::TextureSampleType::Float { filterable: true },
                view_dimension: wgpu::TextureViewDimension::D2,
                multisampled: false,
            },
            count: None,
        };
        let prox_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("earth-prox-bgl"),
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
                tex2d_entry(1),
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                tex2d_entry(3),
                tex2d_entry(4),
                tex2d_entry(5),
                tex2d_entry(6),
                tex2d_entry(7),
                tex2d_entry(8),
                wgpu::BindGroupLayoutEntry {
                    binding: 9,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let prox_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("earth-prox-bg"),
            layout: &prox_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: prox_u_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&earth_albedo_view),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::Sampler(&linear_samp),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: wgpu::BindingResource::TextureView(&earth_normal_view),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: wgpu::BindingResource::TextureView(&land_mask_view),
                },
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: wgpu::BindingResource::TextureView(&nightlights_view),
                },
                wgpu::BindGroupEntry {
                    binding: 6,
                    resource: wgpu::BindingResource::TextureView(&weather_view),
                },
                wgpu::BindGroupEntry {
                    binding: 7,
                    resource: wgpu::BindingResource::TextureView(&ksc_albedo_view),
                },
                wgpu::BindGroupEntry {
                    binding: 8,
                    resource: wgpu::BindingResource::TextureView(&ksc_mask_view),
                },
                wgpu::BindGroupEntry {
                    binding: 9,
                    resource: wgpu::BindingResource::Sampler(&clamp_samp),
                },
            ],
        });
        let prox_pl_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("earth-prox-pl-layout"),
            bind_group_layouts: &[&empty_bgl, &prox_bgl],
            push_constant_ranges: &[],
        });

        let globe_pl = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("earth-prox-globe-pl"),
            layout: Some(&prox_pl_layout),
            vertex: wgpu::VertexState {
                module: &earth_shader,
                entry_point: Some("vs_earth_prox_fullscreen"),
                buffers: &[],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &earth_shader,
                entry_point: Some("fs_earth_proximity"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: wgpu::TextureFormat::Rgba16Float,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::Always,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });

        let ksc_pl = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("earth-ksc-terrain-pl"),
            layout: Some(&prox_pl_layout),
            vertex: wgpu::VertexState {
                module: &earth_shader,
                entry_point: Some("vs_ksc_terrain"),
                buffers: &[wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<KscVertex>() as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &[
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32x3,
                            offset: 0,
                            shader_location: 0,
                        },
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32x3,
                            offset: 12,
                            shader_location: 1,
                        },
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32x2,
                            offset: 24,
                            shader_location: 2,
                        },
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32,
                            offset: 32,
                            shader_location: 3,
                        },
                    ],
                }],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &earth_shader,
                entry_point: Some("fs_ksc_terrain"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: wgpu::TextureFormat::Rgba16Float,
                    blend: None,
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
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::GreaterEqual,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });

        // Volumetric cloud shaders & 3 pipelines.
        let cloud_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("earth_clouds.wgsl"),
            source: wgpu::ShaderSource::Wgsl(EARTH_CLOUDS_WGSL.into()),
        });
        let tex3d_entry = |binding: u32| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Texture {
                sample_type: wgpu::TextureSampleType::Float { filterable: true },
                view_dimension: wgpu::TextureViewDimension::D3,
                multisampled: false,
            },
            count: None,
        };
        let depth_entry = |binding: u32| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Texture {
                sample_type: wgpu::TextureSampleType::Depth,
                view_dimension: wgpu::TextureViewDimension::D2,
                multisampled: false,
            },
            count: None,
        };
        let unfilt_tex2d_entry = |binding: u32| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Texture {
                sample_type: wgpu::TextureSampleType::Float { filterable: false },
                view_dimension: wgpu::TextureViewDimension::D2,
                multisampled: false,
            },
            count: None,
        };
        let ubo_entry = |binding: u32| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Uniform,
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        };
        let samp_entry = |binding: u32| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
            count: None,
        };

        let raymarch_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("cloud-raymarch-bgl"),
            entries: &[
                ubo_entry(0),
                tex3d_entry(1),
                tex3d_entry(2),
                tex2d_entry(3),
                depth_entry(4),
                samp_entry(5),
            ],
        });
        let raymarch_pl = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("cloud-raymarch-pl"),
            layout: Some(&device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some("cloud-raymarch-layout"),
                bind_group_layouts: &[&raymarch_bgl],
                push_constant_ranges: &[],
            })),
            vertex: wgpu::VertexState {
                module: &cloud_shader,
                entry_point: Some("vs_fullscreen"),
                buffers: &[],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &cloud_shader,
                entry_point: Some("fs_cloud_raymarch"),
                targets: &[
                    Some(wgpu::ColorTargetState {
                        format: wgpu::TextureFormat::Rgba16Float,
                        blend: None,
                        write_mask: wgpu::ColorWrites::ALL,
                    }),
                    Some(wgpu::ColorTargetState {
                        format: wgpu::TextureFormat::R32Float,
                        blend: None,
                        write_mask: wgpu::ColorWrites::ALL,
                    }),
                ],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });

        let reproject_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("cloud-reproject-bgl"),
            entries: &[
                ubo_entry(0),
                tex2d_entry(1),
                unfilt_tex2d_entry(2),
                tex2d_entry(3),
                samp_entry(4),
            ],
        });
        let reproject_pl = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("cloud-reproject-pl"),
            layout: Some(&device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some("cloud-reproject-layout"),
                bind_group_layouts: &[&reproject_bgl],
                push_constant_ranges: &[],
            })),
            vertex: wgpu::VertexState {
                module: &cloud_shader,
                entry_point: Some("vs_fullscreen"),
                buffers: &[],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &cloud_shader,
                entry_point: Some("fs_cloud_reproject"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: wgpu::TextureFormat::Rgba16Float,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });

        let composite_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("cloud-composite-bgl"),
            entries: &[
                ubo_entry(0),
                tex2d_entry(1),
                unfilt_tex2d_entry(2),
                depth_entry(3),
                samp_entry(4),
            ],
        });
        let composite_pl = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("cloud-composite-pl"),
            layout: Some(&device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some("cloud-composite-layout"),
                bind_group_layouts: &[&composite_bgl],
                push_constant_ranges: &[],
            })),
            vertex: wgpu::VertexState {
                module: &cloud_shader,
                entry_point: Some("vs_fullscreen"),
                buffers: &[],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &cloud_shader,
                entry_point: Some("fs_cloud_composite"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: wgpu::TextureFormat::Rgba16Float,
                    blend: Some(wgpu::BlendState {
                        color: wgpu::BlendComponent {
                            src_factor: wgpu::BlendFactor::One,
                            dst_factor: wgpu::BlendFactor::SrcAlpha,
                            operation: wgpu::BlendOperation::Add,
                        },
                        // Keep HDR bloom alpha at 0.0 for volumetric clouds so bright crowns stay sculptural.
                        alpha: wgpu::BlendComponent {
                            src_factor: wgpu::BlendFactor::Zero,
                            dst_factor: wgpu::BlendFactor::One,
                            operation: wgpu::BlendOperation::Add,
                        },
                    }),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });

        let rt_bytes = (width as usize * height as usize) * (8 + 4 + 4) // hdr + depth + out
            + (half_w as usize * half_h as usize) * (8 * 3 + 4); // cur + 2x hist + cloud_depth
        let total_tex_bytes = earth_albedo_bytes
            + earth_normal_bytes
            + nightlights_bytes
            + land_mask_bytes
            + ksc_albedo_bytes
            + ksc_mask_bytes
            + weather_bytes
            + noise_3d_bytes
            + rt_bytes;
        let frame_vram_mib = total_tex_bytes as f64 / (1024.0 * 1024.0);
        let _ = noise_samp;

        Ok(Self {
            device,
            queue,
            width,
            height,
            half_w,
            half_h,
            pak,
            earth_albedo_bytes,
            earth_normal_bytes,
            nightlights_bytes,
            land_mask_bytes,
            ksc_albedo_bytes,
            ksc_mask_bytes,
            weather_bytes,
            noise_3d_bytes,
            _earth_albedo_view: earth_albedo_view,
            _earth_normal_view: earth_normal_view,
            _nightlights_view: nightlights_view,
            _land_mask_view: land_mask_view,
            _ksc_albedo_view: ksc_albedo_view,
            _ksc_mask_view: ksc_mask_view,
            base_noise_view,
            detail_noise_view,
            weather_view,
            _depth_tex: depth_tex,
            depth_view,
            out_tex,
            out_view,
            cloud_cur_tex,
            cloud_cur_view,
            cloud_depth_tex,
            cloud_depth_view,
            cloud_hist_tex: [h0_t, h1_t],
            cloud_hist_views: [h0_v, h1_v],
            post_hdr,
            prox_u_buf,
            cloud_u_buf,
            _empty_bg: empty_bg,
            prox_bg,
            globe_pl,
            ksc_pl,
            raymarch_bgl,
            raymarch_pl,
            reproject_bgl,
            reproject_pl,
            composite_bgl,
            composite_pl,
            linear_samp,
            clamp_samp,
            ping: 0,
            frame_vram_mib,
        })
    }

    /// Render a single static camera view with `cam.warmup_frames` real GPU temporal cloud convergence passes.
    pub fn render_capture(
        &mut self,
        cam: &EarthProximityCamera,
    ) -> Result<(Vec<u8>, EarthGpuTelemetry), String> {
        let t0 = std::time::Instant::now();
        let cam_dir = lat_lon_to_ecef_dir(cam.lat_deg.to_radians(), cam.lon_deg.to_radians());
        let r_cam_f64 = EARTH_MEAN_RADIUS_M + cam.alt_m;
        let cam_pos = cam_dir * r_cam_f64;
        let target_pos = cam.target_ecef_dir.normalize() * (EARTH_MEAN_RADIUS_M + cam.target_alt_m);
        let up_hint = cam.up_hint.unwrap_or(cam_dir).normalize();
        let (view, _) = look_at_camera_relative(cam_pos, target_pos, up_hint);
        let fwd = (target_pos - cam_pos).normalize();
        let fovy_rad = cam.fovy_deg.to_radians();
        let proj = perspective_reversed_z(fovy_rad, self.width as f32 / self.height as f32, cam.z_near);
        let view_proj = proj * view;
        let inv_view_proj = view_proj.inverse();

        // Cancellation-free sphere constants computed in f64 on CPU!
        let h = cam.alt_m;
        let c_ground = h * (2.0 * EARTH_MEAN_RADIUS_M + h);
        let c_atmo = (h - H_ATMO_PROX_M) * (2.0 * EARTH_MEAN_RADIUS_M + h + H_ATMO_PROX_M);
        let c_base = (h - H_CLOUD_BASE_M) * (2.0 * EARTH_MEAN_RADIUS_M + h + H_CLOUD_BASE_M);
        let c_top = (h - H_CLOUD_TOP_M) * (2.0 * EARTH_MEAN_RADIUS_M + h + H_CLOUD_TOP_M);

        let ksc_bias_span_deg = 1.75_f64;
        let ksc_lat_min = (EARTH_KSC_CENTER_LAT_DEG - ksc_bias_span_deg).to_radians() as f32;
        let ksc_lat_max = (EARTH_KSC_CENTER_LAT_DEG + ksc_bias_span_deg).to_radians() as f32;
        let ksc_lon_min = (EARTH_KSC_CENTER_LON_DEG - ksc_bias_span_deg).to_radians() as f32;
        let ksc_lon_max = (EARTH_KSC_CENTER_LON_DEG + ksc_bias_span_deg).to_radians() as f32;

        let sun_dir = cam.sun_dir_ecef.normalize();
        let ep_u = EarthProxUniforms {
            view_proj: view_proj.to_cols_array_2d(),
            inv_view_proj: inv_view_proj.to_cols_array_2d(),
            cam_dir_re: [cam_dir.x as f32, cam_dir.y as f32, cam_dir.z as f32, EARTH_MEAN_RADIUS_M as f32],
            up_cam_h: [cam_dir.x as f32, cam_dir.y as f32, cam_dir.z as f32, h as f32],
            sun_dir_time: [sun_dir.x, sun_dir.y, sun_dir.z, cam.anim_time_s],
            spheres: [c_ground as f32, c_atmo as f32, r_cam_f64 as f32, cam.z_near],
            ksc_bounds: [ksc_lat_min, ksc_lat_max, ksc_lon_min, ksc_lon_max],
            params: [
                if cam.ksc_active { 1.0 } else { 0.0 },
                5.0e-6,
                cam.night_boost,
                cam.coverage_bias,
            ],
            ksc_extra: [
                EARTH_KSC_CENTER_LAT_DEG.to_radians() as f32,
                EARTH_KSC_CENTER_LON_DEG.to_radians() as f32,
                cam.ksc_local_cumulus_boost,
                cam.sun_scale,
            ],
        };
        self.queue.write_buffer(&self.prox_u_buf, 0, bytemuck::bytes_of(&ep_u));

        // Optional real curved WGS84 KSC 3D mesh (decoded directly from earth_tiles.pak).
        let ksc_gpu = if cam.ksc_active {
            let (verts, indices, tris) = build_ksc_terrain_mesh(&self.pak, cam_pos)?;
            let vb = self.device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("ksc-mesh-vb"),
                contents: bytemuck::cast_slice(&verts),
                usage: wgpu::BufferUsages::VERTEX,
            });
            let ib = self.device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("ksc-mesh-ib"),
                contents: bytemuck::cast_slice(&indices),
                usage: wgpu::BufferUsages::INDEX,
            });
            let mesh_bytes = verts.len() * std::mem::size_of::<KscVertex>() + indices.len() * 4;
            Some((vb, ib, indices.len() as u32, tris, mesh_bytes))
        } else {
            None
        };
        let ksc_tris = ksc_gpu.as_ref().map_or(0, |(_, _, _, t, _)| *t);
        let ksc_bytes = ksc_gpu.as_ref().map_or(0, |(_, _, _, _, b)| *b);

        // Wrap camera world coordinates modulo noise periods in f64 (sub-mm precision globally!).
        let period_b = if cam.ksc_local_cumulus_boost > 0.5 { 32_000.0 } else { BASE_TILE_PERIOD_M };
        let period_d = if cam.ksc_local_cumulus_boost > 0.5 { 5_600.0 } else { DET_TILE_PERIOD_M };
        let mod_b = [
            cam_pos.x.rem_euclid(period_b) as f32,
            cam_pos.y.rem_euclid(period_b) as f32,
            cam_pos.z.rem_euclid(period_b) as f32,
            cam.ksc_local_cumulus_boost,
        ];
        let mod_d = [
            cam_pos.x.rem_euclid(period_d) as f32,
            cam_pos.y.rem_euclid(period_d) as f32,
            cam_pos.z.rem_euclid(period_d) as f32,
            EARTH_KSC_CENTER_LAT_DEG.to_radians() as f32,
        ];

        // Render globe + KSC mesh once into hdr_view + depth_view for static temporal warmup.
        let mut enc0 = self.device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("earth-prox-base"),
        });
        {
            let mut rp = enc0.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("earth-prox-globe"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &self.post_hdr.hdr_view,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(0.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
            });
            rp.set_pipeline(&self.globe_pl);
            rp.set_bind_group(0, &self._empty_bg, &[]);
            rp.set_bind_group(1, &self.prox_bg, &[]);
            rp.draw(0..3, 0..1);
        }
        if let Some((vb, ib, idx_count, _, _)) = &ksc_gpu {
            let mut rp = enc0.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("earth-prox-ksc-mesh"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &self.post_hdr.hdr_view,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Load,
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Load,
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
            });
            rp.set_pipeline(&self.ksc_pl);
            rp.set_bind_group(0, &self._empty_bg, &[]);
            rp.set_bind_group(1, &self.prox_bg, &[]);
            rp.set_vertex_buffer(0, vb.slice(..));
            rp.set_index_buffer(ib.slice(..), wgpu::IndexFormat::Uint32);
            rp.draw_indexed(0..*idx_count, 0, 0..1);
        }
        self.queue.submit(Some(enc0.finish()));

        // Shared sampler for repeating 3D noise + weather during raymarch.
        let noise_samp = self.device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("cloud-raymarch-repeat"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            address_mode_w: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let raymarch_bg = self.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("cloud-raymarch-bg"),
            layout: &self.raymarch_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: self.cloud_u_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&self.base_noise_view),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::TextureView(&self.detail_noise_view),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: wgpu::BindingResource::TextureView(&self.weather_view),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: wgpu::BindingResource::TextureView(&self.depth_view),
                },
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: wgpu::BindingResource::Sampler(&noise_samp),
                },
            ],
        });

        let warmup = cam.warmup_frames.max(1);
        let mut dispatches = 0u32;
        for f in 0..warmup {
            let cu = CloudProxUniforms {
                inv_view_proj: inv_view_proj.to_cols_array_2d(),
                prev_view_proj: view_proj.to_cols_array_2d(),
                cam_dir_re: [cam_dir.x as f32, cam_dir.y as f32, cam_dir.z as f32, EARTH_MEAN_RADIUS_M as f32],
                up_cam_h: [cam_dir.x as f32, cam_dir.y as f32, cam_dir.z as f32, h as f32],
                cam_fwd_rc: [fwd.x as f32, fwd.y as f32, fwd.z as f32, r_cam_f64 as f32],
                sun_dir_time: [sun_dir.x, sun_dir.y, sun_dir.z, cam.anim_time_s],
                spheres: [c_ground as f32, c_base as f32, c_top as f32, cam.z_near],
                params0: [cam.coverage_bias, cam.density_scale, f as f32, cam.max_march_len_m],
                params1: [self.half_w as f32, self.half_h as f32, self.width as f32, self.height as f32],
                cam_mod_base: mod_b,
                cam_mod_det: mod_d,
                ksc_params: [
                    EARTH_KSC_CENTER_LON_DEG.to_radians() as f32,
                    cam.cloud_alt_bias_m,
                    cam.ev_scale,
                    if f == 0 { 1.0 } else { 0.0 },
                ],
            };
            self.queue.write_buffer(&self.cloud_u_buf, 0, bytemuck::bytes_of(&cu));

            let dst_idx = self.ping;
            let src_idx = 1 - self.ping;
            let rep_bg = self.device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("cloud-reproject-bg"),
                layout: &self.reproject_bgl,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: self.cloud_u_buf.as_entire_binding(),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::TextureView(&self.cloud_cur_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: wgpu::BindingResource::TextureView(&self.cloud_depth_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 3,
                        resource: wgpu::BindingResource::TextureView(&self.cloud_hist_views[src_idx]),
                    },
                    wgpu::BindGroupEntry {
                        binding: 4,
                        resource: wgpu::BindingResource::Sampler(&self.clamp_samp),
                    },
                ],
            });

            let mut enc = self.device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("cloud-warmup-frame"),
            });
            {
                let mut rp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("cloud-raymarch"),
                    color_attachments: &[
                        Some(wgpu::RenderPassColorAttachment {
                            view: &self.cloud_cur_view,
                            resolve_target: None,
                            ops: wgpu::Operations {
                                load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
                                store: wgpu::StoreOp::Store,
                            },
                        }),
                        Some(wgpu::RenderPassColorAttachment {
                            view: &self.cloud_depth_view,
                            resolve_target: None,
                            ops: wgpu::Operations {
                                load: wgpu::LoadOp::Clear(wgpu::Color {
                                    r: 1.0e8,
                                    g: 0.0,
                                    b: 0.0,
                                    a: 0.0,
                                }),
                                store: wgpu::StoreOp::Store,
                            },
                        }),
                    ],
                    depth_stencil_attachment: None,
                    timestamp_writes: None,
                    occlusion_query_set: None,
                });
                rp.set_pipeline(&self.raymarch_pl);
                rp.set_bind_group(0, &raymarch_bg, &[]);
                rp.draw(0..3, 0..1);
            }
            {
                let mut rp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("cloud-reproject"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: &self.cloud_hist_views[dst_idx],
                        resolve_target: None,
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
                            store: wgpu::StoreOp::Store,
                        },
                    })],
                    depth_stencil_attachment: None,
                    timestamp_writes: None,
                    occlusion_query_set: None,
                });
                rp.set_pipeline(&self.reproject_pl);
                rp.set_bind_group(0, &rep_bg, &[]);
                rp.draw(0..3, 0..1);
            }
            self.queue.submit(Some(enc.finish()));
            self.ping = 1 - self.ping;
            dispatches += 1;
        }

        // Composite resolved volumetric clouds + execute real AgX HDR post pass!
        let resolved_idx = 1 - self.ping;
        let cmp_bg = self.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("cloud-composite-bg"),
            layout: &self.composite_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: self.cloud_u_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&self.cloud_hist_views[resolved_idx]),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::TextureView(&self.cloud_depth_view),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: wgpu::BindingResource::TextureView(&self.depth_view),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: wgpu::BindingResource::Sampler(&self.clamp_samp),
                },
            ],
        });

        let mut enc_final = self.device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("earth-prox-final"),
        });
        {
            let mut rp = enc_final.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("cloud-composite"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &self.post_hdr.hdr_view,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Load,
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: None,
                timestamp_writes: None,
                occlusion_query_set: None,
            });
            rp.set_pipeline(&self.composite_pl);
            rp.set_bind_group(0, &cmp_bg, &[]);
            rp.draw(0..3, 0..1);
        }

        self.post_hdr.execute(
            &self.device,
            &self.queue,
            &mut enc_final,
            &self.depth_view,
            &self.out_view,
            &PostHdrInput {
                width: self.width,
                height: self.height,
                auto_ev: false,
                ev_trim: 0.0,
                manual_exposure: cam.manual_exposure,
                instant_ev: true,
                bloom_enabled: cam.bloom_enabled,
                bloom_mips: 5,
                bloom_strength: cam.bloom_strength,
                view_proj,
                sun_dir_world: sun_dir,
                fovy_rad,
                sun_glare_strength: 0.0,
            },
        );

        let bpr_unpadded = self.width * 4;
        let align = wgpu::COPY_BYTES_PER_ROW_ALIGNMENT;
        let bpr = (bpr_unpadded + align - 1) / align * align;
        let readback = self.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("earth-prox-readback"),
            size: bpr as u64 * self.height as u64,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        enc_final.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: &self.out_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &readback,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(bpr),
                    rows_per_image: Some(self.height),
                },
            },
            wgpu::Extent3d {
                width: self.width,
                height: self.height,
                depth_or_array_layers: 1,
            },
        );
        self.queue.submit(Some(enc_final.finish()));

        let slice = readback.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |r| {
            let _ = tx.send(r);
        });
        self.device.poll(wgpu::Maintain::Wait);
        rx.recv()
            .map_err(|e| format!("readback channel: {e}"))?
            .map_err(|e| format!("readback map: {e:?}"))?;

        let mapped = slice.get_mapped_range();
        let mut rgba = Vec::with_capacity((self.width * self.height * 4) as usize);
        for y in 0..self.height as usize {
            let start = y * bpr as usize;
            rgba.extend_from_slice(&mapped[start..start + bpr_unpadded as usize]);
        }
        drop(mapped);
        readback.unmap();

        let (p50_lum, p99_lum, mean_rgb) = compute_luma_stats(&rgba);
        let telem = EarthGpuTelemetry {
            label: cam.label.to_string(),
            width: self.width,
            height: self.height,
            earth_albedo_dims: (8192, 4096),
            earth_albedo_bytes: self.earth_albedo_bytes,
            nightlights_dims: (8192, 4096),
            nightlights_bytes: self.nightlights_bytes,
            land_mask_dims: (8192, 4096),
            land_mask_bytes: self.land_mask_bytes,
            cloud_3d_dims: (CLOUD_BASE_NOISE_DIM, CLOUD_BASE_NOISE_DIM, CLOUD_BASE_NOISE_DIM),
            detail_3d_dims: (CLOUD_DETAIL_NOISE_DIM, CLOUD_DETAIL_NOISE_DIM, CLOUD_DETAIL_NOISE_DIM),
            weather_map_dims: (CLOUD_WEATHER_REAL_W, CLOUD_WEATHER_REAL_H),
            cloud_rt_dims: (self.half_w, self.half_h),
            raymarch_steps: CLOUD_PRIMARY_STEPS,
            light_steps: CLOUD_LIGHT_STEPS,
            temporal_warmup_frames: warmup,
            ksc_mesh_tris: ksc_tris,
            raymarch_dispatches: dispatches,
            frame_vram_mib: self.frame_vram_mib + ksc_bytes as f64 / (1024.0 * 1024.0),
            cloud_top_p99_lum: p99_lum,
            p50_lum,
            mean_rgb,
            render_ms: t0.elapsed().as_secs_f64() * 1e3,
        };
        let _ = (
            self.earth_normal_bytes,
            self.ksc_albedo_bytes,
            self.ksc_mask_bytes,
            self.weather_bytes,
            self.noise_3d_bytes,
            &self._depth_tex,
            &self.cloud_cur_tex,
            &self.cloud_depth_tex,
            &self.cloud_hist_tex,
        );
        Ok((rgba, telem))
    }
}

fn compute_luma_stats(rgba: &[u8]) -> (f32, f32, [f32; 3]) {
    let px = (rgba.len() / 4).max(1);
    let mut lums = Vec::with_capacity(px / 16 + 1);
    let mut sum = [0.0_f64; 3];
    for (i, ch) in rgba.chunks_exact(4).enumerate() {
        sum[0] += ch[0] as f64;
        sum[1] += ch[1] as f64;
        sum[2] += ch[2] as f64;
        if i % 16 == 0 {
            let l = 0.2126 * ch[0] as f32 + 0.7152 * ch[1] as f32 + 0.0722 * ch[2] as f32;
            lums.push(l);
        }
    }
    lums.sort_by(|a, b| a.total_cmp(b));
    let p50 = lums[lums.len() / 2];
    let p99 = lums[(lums.len() * 99) / 100];
    let mean = [
        (sum[0] / px as f64) as f32,
        (sum[1] / px as f64) as f32,
        (sum[2] / px as f64) as f32,
    ];
    (p50, p99, mean)
}

/// WGSL shader sources (exposed for pipeline compilation & validation tests).
pub const EARTH_CLOUDS_WGSL: &str = include_str!("earth_clouds.wgsl");
pub const REENTRY_VFX_WGSL: &str = include_str!("reentry_vfx.wgsl");
pub const EXPLOSION_VFX_WGSL: &str = include_str!("explosion_vfx.wgsl");

/// Compile-time/runtime shader sanity validator using wgpu (verifies zero WGSL errors).
pub fn validate_phase14b_shaders(device: &wgpu::Device) {
    let _c = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("earth_clouds.wgsl"),
        source: wgpu::ShaderSource::Wgsl(EARTH_CLOUDS_WGSL.into()),
    });
    let _r = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("reentry_vfx.wgsl"),
        source: wgpu::ShaderSource::Wgsl(REENTRY_VFX_WGSL.into()),
    });
    let _e = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("explosion_vfx.wgsl"),
        source: wgpu::ShaderSource::Wgsl(EXPLOSION_VFX_WGSL.into()),
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn earth_elev_quantization_preserves_exact_zero() {
        assert_eq!(quantize_earth_elev_m(0.0), EARTH_ELEV_ZERO_U16);
        assert_eq!(dequantize_earth_elev_m(EARTH_ELEV_ZERO_U16), 0.0);
        assert!(dequantize_earth_elev_m(0) <= -10_999.0);
        assert!(dequantize_earth_elev_m(65_535) >= 9_000.0);
    }

    #[test]
    fn earth_vram_budget_under_1024_mib() {
        let b = EarthVramBudget::default_1080p();
        assert!(
            b.total_earth_mib() <= EARTH_STACK_VRAM_CAP_MIB,
            "earth VRAM {:.2} MiB exceeded cap {EARTH_STACK_VRAM_CAP_MIB}",
            b.total_earth_mib()
        );
    }

    #[test]
    fn perlin_worley_3d_noise_is_tileable_and_rich() {
        let det = bake_worley_curl_detail_32();
        let dim = CLOUD_DETAIL_NOISE_DIM as usize;
        assert_eq!(det.len(), dim * dim * dim * 4);
        let (mut min_r, mut max_r, mut min_a, mut max_a) = (255u8, 0u8, 255u8, 0u8);
        let mut seam_diff_sum = 0u64;
        for z in 0..dim {
            for y in 0..dim {
                let i0 = ((z * dim + y) * dim + 0) * 4;
                let i1 = ((z * dim + y) * dim + (dim - 1)) * 4;
                seam_diff_sum += (det[i0] as i32 - det[i1] as i32).unsigned_abs() as u64;
                for x in 0..dim {
                    let i = ((z * dim + y) * dim + x) * 4;
                    min_r = min_r.min(det[i]);
                    max_r = max_r.max(det[i]);
                    min_a = min_a.min(det[i + 3]);
                    max_a = max_a.max(det[i + 3]);
                }
            }
        }
        let avg_seam = seam_diff_sum as f64 / (dim * dim) as f64;
        assert!(max_r - min_r > 120, "Worley dynamic range too narrow: {min_r}..{max_r}");
        assert!(max_a - min_a > 100, "Curl dynamic range too narrow: {min_a}..{max_a}");
        assert!(avg_seam < 28.0, "Tileable seam discontinuity too high: {avg_seam:.2}");
    }

    #[test]
    fn earth_tiles_pak_real_dem_stats_when_present() {
        let pak_path = Path::new("../../assets/paks/earth_tiles.pak");
        if !pak_path.is_file() {
            return;
        }
        let pak = TilePakReader::open(pak_path).expect("open earth_tiles.pak");
        assert!(pak.file_bytes() > 5_000_000, "expected real multi-MB earth_tiles.pak, got {}", pak.file_bytes());
        assert!(pak.find(TileKey::new(TileKind::HeightR16, EARTH_KSC_MAX_LEVEL, EARTH_KSC_FACE, 0, 0)).is_some());
        assert!(pak.find(TileKey::new(TileKind::HeightR16, EARTH_ROCKIES_MAX_LEVEL, EARTH_ROCKIES_FACE, 0, 0)).is_some());
        assert!(pak.find(TileKey::new(TileKind::HeightR16, EARTH_PACIFIC_MAX_LEVEL, EARTH_PACIFIC_FACE, 0, 0)).is_some());
        assert!(pak.find(TileKey::new(TileKind::AlbedoBc1, 0, EARTH_NIGHTLIGHTS_FACE, 0, 0)).is_some());
        assert!(pak.find(TileKey::new(TileKind::AlbedoBc1, 0, EARTH_LANDMASK_FACE, 0, 0)).is_some());
        assert!(pak.find(TileKey::new(TileKind::AlbedoBc1, 0, EARTH_KSC_ALBEDO_FACE, 0, 0)).is_some());

        // Check real Pacific bathymetry is deep ocean (< -2000 m) and real Rockies crest > 3500 m.
        let pac = pak
            .read_and_decode(TileKey::new(TileKind::HeightR16, EARTH_PACIFIC_MIN_LEVEL, EARTH_PACIFIC_FACE, 0, 0))
            .unwrap()
            .unwrap();
        let mut pmin = f64::INFINITY;
        for ch in pac.chunks_exact(2) {
            pmin = pmin.min(dequantize_earth_elev_m(u16::from_le_bytes([ch[0], ch[1]])));
        }
        assert!(pmin < -2_000.0, "expected deep real Pacific bathymetry, got min={pmin}");

        let rock = pak
            .read_and_decode(TileKey::new(TileKind::HeightR16, EARTH_ROCKIES_MIN_LEVEL, EARTH_ROCKIES_FACE, 0, 0))
            .unwrap()
            .unwrap();
        let mut rmax = f64::NEG_INFINITY;
        for ch in rock.chunks_exact(2) {
            rmax = rmax.max(dequantize_earth_elev_m(u16::from_le_bytes([ch[0], ch[1]])));
        }
        assert!(rmax > 3_500.0, "expected real Rockies peaks >3500 m, got max={rmax}");
    }

    #[test]
    fn earth_proximity_gpu_render_smoke() {
        let assets = Path::new("../../assets");
        if !assets.join("paks/earth_tiles.pak").is_file() || !assets.join("earth/albedo_8k.bc7").is_file() {
            return;
        }
        let ctx = crate::GpuContext::init(
            crate::GraphicsBackend::VulkanDebugOnly,
            crate::TierSelection::Manual,
            crate::QualityTier::Medium,
        );
        let Ok(ctx) = ctx else { return };
        if !ctx.bc_supported {
            return;
        }
        let mut r = EarthProximityRenderer::new(
            Arc::new(ctx.device),
            Arc::new(ctx.queue),
            assets,
            320,
            180,
        )
        .expect("init EarthProximityRenderer");
        let cam = EarthProximityCamera {
            label: "smoke_leo",
            lat_deg: 26.0,
            lon_deg: -76.0,
            alt_m: 400_000.0,
            target_ecef_dir: lat_lon_to_ecef_dir(28.0_f64.to_radians(), -82.0_f64.to_radians()),
            target_alt_m: 0.0,
            up_hint: Some(DVec3::Z),
            sun_dir_ecef: Vec3::new(0.6, -0.5, 0.55).normalize(),
            fovy_deg: 50.0,
            z_near: 250.0,
            coverage_bias: 0.0,
            density_scale: 1.0,
            sun_scale: 3.2,
            ev_scale: 1.0,
            manual_exposure: 1.25,
            bloom_enabled: true,
            bloom_strength: 0.05,
            night_boost: 0.0,
            ksc_active: false,
            ksc_local_cumulus_boost: 0.0,
            cloud_alt_bias_m: 0.0,
            max_march_len_m: 240_000.0,
            warmup_frames: 2,
            anim_time_s: 0.0,
        };
        let (rgba, telem) = r.render_capture(&cam).expect("smoke render");
        assert_eq!(rgba.len(), 320 * 180 * 4);
        assert!(telem.raymarch_dispatches == 2);
        assert!(telem.cloud_top_p99_lum > 10.0, "expected lit pixels, got p99={}", telem.cloud_top_p99_lum);
        assert!(telem.frame_vram_mib < EARTH_STACK_VRAM_CAP_MIB);
    }
}
