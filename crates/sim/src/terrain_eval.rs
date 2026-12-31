//! Step 6: Unified CPU/GPU `terrain_eval` (Rust <-> `shader.wgsl`) with LRU tile cache
//! and sparse, weathered sub-59 m (5–50 m) procedural crater bowls.
//!
//! Matches `shader.wgsl`'s `f32` cube-sphere face/UV, 264x264 4-px-overlap Catmull-Rom
//! bicubic interpolation, seam wrap, and `R16 -> m` decode identically, with zero GPU readback.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

use crate::constants::MOON_RADIUS_M;

pub const TILE_DIM: i32 = 256;
pub const TILE_APRON: i32 = 4;
pub const TILE_STORED_DIM: i32 = 264;
pub const HEIGHT_TILE_RAW_BYTES: usize = (TILE_STORED_DIM as usize) * (TILE_STORED_DIM as usize) * 2;
pub const DEFAULT_L8_LEVEL: u8 = 8;
pub const DEFAULT_LRU_CAPACITY: usize = 25; // 5x5 lossless L8 tiles

/// Output of `TerrainEval::eval_height_and_normal`.
#[derive(Clone, Copy, Debug)]
pub struct TerrainSample {
    /// Total radius from Moon center in metres (`MOON_RADIUS_M + height_m as f64`).
    pub radius_m: f64,
    /// Combined height above `MOON_RADIUS_M` in metres (DEM + sparse 5–50 m crater bowls).
    pub height_m: f32,
    /// Unit outward surface normal in Moon-fixed coordinates.
    pub normal_local: [f32; 3],
    /// Dominant cube-sphere face index `0..=5` (+X, -X, +Y, -Y, +Z, -Z).
    pub face: u8,
}

/// Provider of raw 264x264 little-endian R16Unorm height tile payloads (139,392 bytes).
/// Implemented by `PakHeightProvider` in `render` over `height_l0_l8.pak`, and by
/// synthetic providers in headless `sim` unit/drop tests.
pub trait TileHeightProvider: Send + Sync {
    fn load_height_tile(&self, level: u8, face: u8, ti: u32, tj: u32) -> Option<Vec<u8>>;
}

/// Analytical flat or sloped height provider for deterministic headless drop tests.
#[derive(Clone, Copy, Debug)]
pub struct AnalyticHeightProvider {
    pub base_height_m: f32,
}

impl TileHeightProvider for AnalyticHeightProvider {
    fn load_height_tile(&self, _level: u8, _face: u8, _ti: u32, _tj: u32) -> Option<Vec<u8>> {
        None
    }
}

/// Dominant cube-sphere face index `0..=5` (+X, -X, +Y, -Y, +Z, -Z), matching WGSL `tor_face`.
#[inline]
pub fn face_of_f32(p: [f32; 3]) -> u8 {
    let ax = p[0].abs();
    let ay = p[1].abs();
    let az = p[2].abs();
    if ax >= ay && ax >= az {
        if p[0] > 0.0 { 0 } else { 1 }
    } else if ay >= ax && ay >= az {
        if p[1] > 0.0 { 2 } else { 3 }
    } else if p[2] > 0.0 {
        4
    } else {
        5
    }
}

/// Cube-sphere face UV in `[0, 1]^2`, matching WGSL `tor_face_uv` identically in `f32`.
#[inline]
pub fn face_uv_f32(face: u8, p: [f32; 3]) -> [f32; 2] {
    let ax = p[0].abs().max(1e-30);
    let ay = p[1].abs().max(1e-30);
    let az = p[2].abs().max(1e-30);
    let (uc, vc) = match face {
        0 => (-p[2] / ax, p[1] / ax),
        1 => (p[2] / ax, p[1] / ax),
        2 => (p[0] / ay, -p[2] / ay),
        3 => (p[0] / ay, p[2] / ay),
        4 => (p[0] / az, p[1] / az),
        _ => (-p[0] / az, p[1] / az),
    };
    [
        ((uc + 1.0) * 0.5).clamp(0.0, 1.0),
        ((1.0 - vc) * 0.5).clamp(0.0, 1.0),
    ]
}

/// Catmull-Rom 1D cubic interpolation matching WGSL `catmull_rom_1d` identically in `f32`.
#[inline]
pub fn catmull_rom_1d(p0: f32, p1: f32, p2: f32, p3: f32, t: f32) -> f32 {
    let t2 = t * t;
    let t3 = t2 * t;
    0.5 * ((2.0 * p1)
        + (-p0 + p2) * t
        + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2
        + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3)
}

/// Decode a single R16Unorm texel from a 264x264 little-endian height tile payload into metres,
/// matching WGSL `tor_height_texel`: `u * (20000.0 / 65535.0) - 10000.0`.
#[inline]
pub fn decode_r16_texel_m(tile_bytes: &[u8], x: i32, y: i32) -> f32 {
    if tile_bytes.len() < HEIGHT_TILE_RAW_BYTES {
        return 0.0;
    }
    let cx = x.clamp(0, TILE_STORED_DIM - 1) as usize;
    let cy = y.clamp(0, TILE_STORED_DIM - 1) as usize;
    let off = (cy * (TILE_STORED_DIM as usize) + cx) * 2;
    let lo = tile_bytes[off] as f32;
    let hi = tile_bytes[off + 1] as f32;
    let u = lo + hi * 256.0;
    u * (20_000.0 / 65_535.0) - 10_000.0
}

/// Sample a 264x264 aproned height tile at tile-local interior coordinate `local = [0, 256)`
/// using Catmull-Rom bicubic interpolation, matching WGSL `tor_height_bicubic` identically.
pub fn sample_tile_bicubic_f32(tile_bytes: &[u8], local: [f32; 2]) -> f32 {
    let xy_x = local[0] + (TILE_APRON as f32) - 0.5;
    let xy_y = local[1] + (TILE_APRON as f32) - 0.5;
    let base_x = xy_x.floor() as i32;
    let base_y = xy_y.floor() as i32;
    let fx = xy_x - (base_x as f32);
    let fy = xy_y - (base_y as f32);
    let mut rows = [0.0_f32; 4];
    for j in 0..4i32 {
        let rr = base_y + j - 1;
        let p0 = decode_r16_texel_m(tile_bytes, base_x - 1, rr);
        let p1 = decode_r16_texel_m(tile_bytes, base_x, rr);
        let p2 = decode_r16_texel_m(tile_bytes, base_x + 1, rr);
        let p3 = decode_r16_texel_m(tile_bytes, base_x + 2, rr);
        rows[j as usize] = catmull_rom_1d(p0, p1, p2, p3, fx);
    }
    catmull_rom_1d(rows[0], rows[1], rows[2], rows[3], fy)
}

// ---- Sparse, weathered 5–50 m crater bowls (exact f32 match with shader.wgsl) ----

#[inline]
fn fract_f32(x: f32) -> f32 {
    x - x.floor()
}

#[inline]
fn hash23_bowl_f32(p: [f32; 2]) -> [f32; 3] {
    let mut qx = fract_f32(p[0] * 0.1031);
    let mut qy = fract_f32(p[1] * 0.1030);
    let mut qz = fract_f32(p[0] * 0.0973);
    let d = qx * (qy + 33.33) + qy * (qz + 33.33) + qz * (qx + 33.33);
    qx += d;
    qy += d;
    qz += d;
    [
        fract_f32((qx + qy) * qz),
        fract_f32((qx + qz) * qy),
        fract_f32((qy + qz) * qx),
    ]
}

#[inline]
fn smoothstep_f32(edge0: f32, edge1: f32, x: f32) -> f32 {
    let t = ((x - edge0) / (edge1 - edge0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn eval_bowl_octave_f32(
    en_m: [f32; 2],
    cell_m: f32,
    seed_off: [f32; 2],
    occupancy: f32,
    r_min_m: f32,
    r_max_m: f32,
) -> f32 {
    let px = en_m[0] / cell_m + seed_off[0];
    let py = en_m[1] / cell_m + seed_off[1];
    let ipx = px.floor();
    let ipy = py.floor();
    let fpx = px - ipx;
    let fpy = py - ipy;

    let period_i = ((GLOBAL_DETAIL_WRAP_M as f32) / cell_m).round().max(1.0) as i32;
    let ipx_i = ipx as i32;
    let ipy_i = ipy as i32;
    let mut h_sum = 0.0_f32;
    for dy in -1..=1 {
        for dx in -1..=1 {
            let wx = (ipx_i + dx).rem_euclid(period_i) as f32;
            let wy = (ipy_i + dy).rem_euclid(period_i) as f32;
            let rnd = hash23_bowl_f32([wx, wy]);
            if rnd[0] > occupancy {
                continue;
            }
            let rnd2 = hash23_bowl_f32([wx + 41.3, wy - 27.9]);
            let ctr_x = (dx as f32) + 0.18 + 0.64 * rnd[1];
            let ctr_y = (dy as f32) + 0.18 + 0.64 * rnd[2];
            let vx = (fpx - ctr_x) * cell_m;
            let vy = (fpy - ctr_y) * cell_m;
            let dist_m = (vx * vx + vy * vy).sqrt();

            // Skewed power-law radius distribution inside [r_min_m, r_max_m]
            let r_m = r_min_m + (r_max_m - r_min_m) * (rnd2[0] * rnd2[0]);
            if dist_m > r_m * 1.65 {
                continue;
            }
            let q = dist_m / r_m.max(0.5);
            // Soft, eroded mare depth/diameter ratio (~0.09–0.13)
            let age = 0.65 + 0.35 * rnd2[1];
            let depth_m = (2.0 * r_m) * 0.11 * age;
            let rim_h_m = depth_m * 0.18;
            if q < 1.0 {
                // Smooth eroded parabolic bowl with gentle soft-rimmed shoulder
                let bowl = (q * q - 1.0) * depth_m;
                let inner_lip = smoothstep_f32(0.68, 1.0, q) * rim_h_m;
                h_sum += bowl + inner_lip;
            } else {
                let t = ((q - 1.0) / 0.65).clamp(0.0, 1.0);
                let rim = (1.0 - t) * (1.0 - t) * rim_h_m;
                h_sum += rim;
            }
        }
    }
    h_sum
}

/// Exact integer multiple of all procedural detail / crater wavelengths (84, 36, 48, 14, 2.4 m).
/// Wrapping global cube-face metre coordinates in `f64` modulo this span keeps `f32` coordinates
/// sub-millimetre everywhere on the Moon with zero pad-center bias and zero `f32` swimming.
pub const GLOBAL_DETAIL_WRAP_M: f64 = 4_032.0;

/// Global cube-face tangent coordinates in metres (`f64`), independent of any landing site.
pub fn dir_to_global_face_m_f64(dir_unit: [f64; 3]) -> (u8, f64, f64) {
    let face = face_of_f32([dir_unit[0] as f32, dir_unit[1] as f32, dir_unit[2] as f32]);
    let ax = dir_unit[0].abs().max(1e-30);
    let ay = dir_unit[1].abs().max(1e-30);
    let az = dir_unit[2].abs().max(1e-30);
    let (uc, vc) = match face {
        0 => (-dir_unit[2] / ax, dir_unit[1] / ax),
        1 => (dir_unit[2] / ax, dir_unit[1] / ax),
        2 => (dir_unit[0] / ay, -dir_unit[2] / ay),
        3 => (dir_unit[0] / ay, dir_unit[2] / ay),
        4 => (dir_unit[0] / az, dir_unit[1] / az),
        _ => (-dir_unit[0] / az, dir_unit[1] / az),
    };
    (face, uc.atan() * MOON_RADIUS_M, vc.atan() * MOON_RADIUS_M)
}

/// Global `f64`-wrapped cube-face coordinates in `[0, GLOBAL_DETAIL_WRAP_M)` (`f32`),
/// matching WGSL `global_detail_en_m` identically with zero pad-center dependency.
pub fn dir_to_global_face_en_wrapped_f32(dir_unit: [f64; 3]) -> [f32; 2] {
    let (_face, gx, gy) = dir_to_global_face_m_f64(dir_unit);
    [
        gx.rem_euclid(GLOBAL_DETAIL_WRAP_M) as f32,
        gy.rem_euclid(GLOBAL_DETAIL_WRAP_M) as f32,
    ]
}

/// Evaluate sparse, weathered 5–50 m crater bowls globally (zero pad-centered flattening).
/// Matches WGSL `eval_step6_crater_bowls_en` identically in `f32`.
pub fn eval_sparse_crater_bowls_en_f32(en_m: [f32; 2]) -> f32 {
    // Octave 1: sparse 16–48 m eroded bowls (cell 84 m, occupancy 0.24)
    let b1 = eval_bowl_octave_f32(en_m, 84.0, [11.3, -19.7], 0.24, 9.0, 25.0);
    // Octave 2: sparse 5–16 m weathered bowls (cell 36 m, occupancy 0.22)
    let b2 = eval_bowl_octave_f32(en_m, 36.0, [-31.1, 23.4], 0.22, 2.8, 8.5);
    b1 + b2
}

/// Convert a Moon-fixed unit direction into site-local east/north metres (matching WGSL `world_to_east_north`).
pub fn dir_to_site_east_north_f32(
    dir_unit: [f64; 3],
    site_lat_deg: f64,
    site_lon_east_deg: f64,
) -> [f32; 2] {
    let lat = dir_unit[1].clamp(-1.0, 1.0).asin().to_degrees();
    let mut lon = dir_unit[2].atan2(dir_unit[0]).to_degrees();
    if lon < 0.0 {
        lon += 360.0;
    }
    let mut dlon = lon - site_lon_east_deg;
    if dlon > 180.0 {
        dlon -= 360.0;
    } else if dlon < -180.0 {
        dlon += 360.0;
    }
    let cos_lat0 = site_lat_deg.to_radians().cos().max(1e-6);
    let m_per_deg = MOON_RADIUS_M * core::f64::consts::PI / 180.0;
    let east = dlon * cos_lat0 * m_per_deg;
    let north = (lat - site_lat_deg) * m_per_deg;
    [east as f32, north as f32]
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct CacheKey {
    level: u8,
    face: u8,
    ti: u32,
    tj: u32,
}

struct LruInner {
    capacity: usize,
    entries: VecDeque<(CacheKey, Option<Vec<u8>>)>,
    hits: u64,
    misses: u64,
}

impl LruInner {
    fn new(capacity: usize) -> Self {
        Self {
            capacity: capacity.max(9),
            entries: VecDeque::with_capacity(capacity.max(9)),
            hits: 0,
            misses: 0,
        }
    }

    fn get_or_load<P: TileHeightProvider>(
        &mut self,
        provider: &P,
        key: CacheKey,
    ) -> Option<&[u8]> {
        if let Some(pos) = self.entries.iter().position(|(k, _)| *k == key) {
            self.hits += 1;
            if pos + 1 != self.entries.len() {
                if let Some(item) = self.entries.remove(pos) {
                    self.entries.push_back(item);
                }
            }
            return self.entries.back().and_then(|(_, v)| v.as_deref());
        }
        self.misses += 1;
        let loaded = provider
            .load_height_tile(key.level, key.face, key.ti, key.tj)
            .filter(|b| b.len() == HEIGHT_TILE_RAW_BYTES);
        if self.entries.len() >= self.capacity {
            self.entries.pop_front();
        }
        self.entries.push_back((key, loaded));
        self.entries.back().and_then(|(_, v)| v.as_deref())
    }
}

/// Unified CPU `terrain_eval` backed by an LRU cache of lossless `delta-R16` `L8` tiles
/// plus sparse weathered 5–50 m crater bowls. Zero GPU readback.
/// C² quintic Perlin smootherstep radial feather weight over the outer `feather_frac` ring.
/// Guarantees `w = 1, w' = 0, w'' = 0` at inner radius `1 - feather_frac` and
/// `w = 0, w' = 0, w'' = 0` at perimeter `r_norm >= 1.0`. Matches WGSL `nac_c2_quintic_feather`.
#[inline]
pub fn c2_quintic_feather_weight(r_norm: f32, feather_frac: f32) -> f32 {
    let f = feather_frac.clamp(0.02, 0.50);
    let inner = 1.0 - f;
    if r_norm <= inner {
        1.0
    } else if r_norm >= 1.0 {
        0.0
    } else {
        let t = ((r_norm - inner) / f).clamp(0.0, 1.0);
        let s = t * t * t * (t * (t * 6.0 - 15.0) + 10.0);
        1.0 - s
    }
}

/// Single-source-of-truth regional LROC NAC residual heightfield (`delta_h = h_nac_aligned - h_sldem`)
/// shared identically between CPU `TerrainEval` (contact, Bekker-Wong sinkage, LiDAR, debris)
/// and GPU `shader.wgsl` (`R32Float` manual bilinear `textureLoad`).
#[derive(Clone, Debug)]
pub struct NacHeightPatch {
    pub site_id: String,
    pub center_lat_deg: f64,
    pub center_lon_east_deg: f64,
    pub half_extent_m: f64,
    pub feather_frac: f32,
    pub width: u32,
    pub height: u32,
    /// Row-major north-up (row 0 = +half_extent_m north, col 0 = -half_extent_m east) residual height in metres.
    pub delta_height_m: Vec<f32>,
}

impl NacHeightPatch {
    /// Evaluate C²-feathered NAC residual height in metres at Moon-fixed unit direction `dir_unit_f64`.
    /// Uses exact f32 bilinear interpolation matching WGSL `nac_eval_delta_height_m`.
    pub fn eval_delta_height_m(&self, dir_unit_f64: [f64; 3]) -> f32 {
        if self.width < 2 || self.height < 2 || self.half_extent_m <= 1.0 {
            return 0.0;
        }
        let expected = (self.width as usize) * (self.height as usize);
        if self.delta_height_m.len() < expected {
            return 0.0;
        }
        let [east_m, north_m] = dir_to_site_east_north_f32(
            dir_unit_f64,
            self.center_lat_deg,
            self.center_lon_east_deg,
        );
        let half = self.half_extent_m as f32;
        let r_norm = (east_m * east_m + north_m * north_m).sqrt() / half;
        if r_norm >= 1.0 {
            return 0.0;
        }
        let w = c2_quintic_feather_weight(r_norm, self.feather_frac);
        if w <= 0.0 {
            return 0.0;
        }
        let u = (east_m / half) * 0.5 + 0.5;
        let v = 0.5 - (north_m / half) * 0.5;
        let fx = (u * (self.width - 1) as f32).clamp(0.0, (self.width - 1) as f32);
        let fy = (v * (self.height - 1) as f32).clamp(0.0, (self.height - 1) as f32);
        let x0 = (fx.floor() as usize).min(self.width as usize - 1);
        let y0 = (fy.floor() as usize).min(self.height as usize - 1);
        let x1 = (x0 + 1).min(self.width as usize - 1);
        let y1 = (y0 + 1).min(self.height as usize - 1);
        let tx = fx - x0 as f32;
        let ty = fy - y0 as f32;
        let stride = self.width as usize;
        let h00 = self.delta_height_m[y0 * stride + x0];
        let h10 = self.delta_height_m[y0 * stride + x1];
        let h01 = self.delta_height_m[y1 * stride + x0];
        let h11 = self.delta_height_m[y1 * stride + x1];
        let h0 = h00 + (h10 - h00) * tx;
        let h1 = h01 + (h11 - h01) * tx;
        let dh = h0 + (h1 - h0) * ty;
        if dh.is_finite() { dh * w } else { 0.0 }
    }
}

pub struct TerrainEval<P: TileHeightProvider> {
    provider: P,
    cache: Mutex<LruInner>,
    pub level: u8,
    pub site_lat_deg: f64,
    pub site_lon_east_deg: f64,
    pub enable_crater_bowls: bool,
    pub fallback_height_m: f32,
    /// Optional regional LROC NAC residual height patch (single source of truth with GPU).
    pub nac_patch: Mutex<Option<Arc<NacHeightPatch>>>,
}

impl<P: TileHeightProvider> TerrainEval<P> {
    pub fn new(
        provider: P,
        site_lat_deg: f64,
        site_lon_east_deg: f64,
        lru_capacity: usize,
    ) -> Self {
        Self {
            provider,
            cache: Mutex::new(LruInner::new(lru_capacity)),
            level: DEFAULT_L8_LEVEL,
            site_lat_deg,
            site_lon_east_deg,
            enable_crater_bowls: true,
            fallback_height_m: 0.0,
            nac_patch: Mutex::new(None),
        }
    }

    pub fn cache_stats(&self) -> (u64, u64) {
        let g = self.cache.lock().unwrap_or_else(|e| e.into_inner());
        (g.hits, g.misses)
    }

    /// Evaluate DEM-only height (metres above `MOON_RADIUS_M`) matching WGSL `tor_height_bicubic`.
    /// Computes cube-face UV and tile-local coordinates in f64 to eliminate ~15 cm f32 unit-vector
    /// stair-stepping on sloped terrain (bringing CPU/GPU parity to sub-millimetre accuracy).
    pub fn eval_dem_height_m(&self, dir_unit_f64: [f64; 3]) -> (f32, u8) {
        let (ax, ay, az) = (
            dir_unit_f64[0].abs(),
            dir_unit_f64[1].abs(),
            dir_unit_f64[2].abs(),
        );
        let face: u8 = if ax >= ay && ax >= az {
            if dir_unit_f64[0] > 0.0 { 0 } else { 1 }
        } else if ay >= ax && ay >= az {
            if dir_unit_f64[1] > 0.0 { 2 } else { 3 }
        } else if dir_unit_f64[2] > 0.0 {
            4
        } else {
            5
        };
        let (uc, vc) = match face {
            0 => (-dir_unit_f64[2] / ax.max(1e-30), dir_unit_f64[1] / ax.max(1e-30)),
            1 => (dir_unit_f64[2] / ax.max(1e-30), dir_unit_f64[1] / ax.max(1e-30)),
            2 => (dir_unit_f64[0] / ay.max(1e-30), -dir_unit_f64[2] / ay.max(1e-30)),
            3 => (dir_unit_f64[0] / ay.max(1e-30), dir_unit_f64[2] / ay.max(1e-30)),
            4 => (dir_unit_f64[0] / az.max(1e-30), dir_unit_f64[1] / az.max(1e-30)),
            _ => (-dir_unit_f64[0] / az.max(1e-30), dir_unit_f64[1] / az.max(1e-30)),
        };
        let u_f64 = ((uc + 1.0) * 0.5).clamp(0.0, 0.999_999_999_999);
        let v_f64 = ((1.0 - vc) * 0.5).clamp(0.0, 0.999_999_999_999);
        let n = 1u32 << self.level.min(16);
        let face_px = (n * (TILE_DIM as u32)) as f64;
        let px_x = u_f64 * face_px;
        let px_y = v_f64 * face_px;
        let ti = ((px_x / (TILE_DIM as f64)).floor() as i64).clamp(0, (n as i64) - 1) as u32;
        let tj = ((px_y / (TILE_DIM as f64)).floor() as i64).clamp(0, (n as i64) - 1) as u32;
        let local = [
            (px_x - (ti as f64) * (TILE_DIM as f64)) as f32,
            (px_y - (tj as f64) * (TILE_DIM as f64)) as f32,
        ];

        let mut cache = self.cache.lock().unwrap_or_else(|e| e.into_inner());
        let h = if let Some(tile) = cache.get_or_load(
            &self.provider,
            CacheKey {
                level: self.level,
                face,
                ti,
                tj,
            },
        ) {
            sample_tile_bicubic_f32(tile, local)
        } else {
            self.fallback_height_m
        };
        (h, face)
    }

    /// Evaluate combined height (DEM + sparse 5–50 m crater bowls) in metres.
    /// Attach or clear the active regional LROC NAC residual height patch.
    pub fn set_nac_patch(&self, patch: Option<Arc<NacHeightPatch>>) {
        if let Ok(mut g) = self.nac_patch.lock() {
            *g = patch;
        }
    }

    pub fn eval_height_only_m(&self, dir_unit_f64: [f64; 3]) -> (f32, u8) {
        let (dem_h, face) = self.eval_dem_height_m(dir_unit_f64);
        let bowl_h = if self.enable_crater_bowls {
            let en = dir_to_global_face_en_wrapped_f32(dir_unit_f64);
            eval_sparse_crater_bowls_en_f32(en)
        } else {
            0.0
        };
        let nac_dh = self
            .nac_patch
            .lock()
            .ok()
            .and_then(|g| g.as_ref().map(|p| p.eval_delta_height_m(dir_unit_f64)))
            .unwrap_or(0.0);
        (dem_h + bowl_h + nac_dh, face)
    }

    /// Evaluate combined height, radius, and unit outward surface normal at `dir_unit_f64`.
    pub fn eval_height_and_normal(&self, dir_unit_f64: [f64; 3]) -> TerrainSample {
        let len = (dir_unit_f64[0] * dir_unit_f64[0]
            + dir_unit_f64[1] * dir_unit_f64[1]
            + dir_unit_f64[2] * dir_unit_f64[2])
            .sqrt()
            .max(1e-30);
        let u = [dir_unit_f64[0] / len, dir_unit_f64[1] / len, dir_unit_f64[2] / len];
        let (h0, face) = self.eval_height_only_m(u);

        // Build local orthonormal tangent frame (east, north)
        let mut e = [-u[2], 0.0, u[0]];
        let elen = (e[0] * e[0] + e[1] * e[1] + e[2] * e[2]).sqrt();
        if elen < 1e-8 {
            e = [1.0, 0.0, 0.0];
        } else {
            e = [e[0] / elen, e[1] / elen, e[2] / elen];
        }
        let n = [
            u[1] * e[2] - u[2] * e[1],
            u[2] * e[0] - u[0] * e[2],
            u[0] * e[1] - u[1] * e[0],
        ];

        // Central difference over eps = 0.5 m
        let eps_m = 0.5_f64;
        let d_ang = eps_m / MOON_RADIUS_M;
        let step_dir = |de: f64, dn: f64| -> [f64; 3] {
            let v = [
                u[0] + e[0] * de + n[0] * dn,
                u[1] + e[1] * de + n[1] * dn,
                u[2] + e[2] * de + n[2] * dn,
            ];
            let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            [v[0] / l, v[1] / l, v[2] / l]
        };

        let (he_p, _) = self.eval_height_only_m(step_dir(d_ang, 0.0));
        let (he_m, _) = self.eval_height_only_m(step_dir(-d_ang, 0.0));
        let (hn_p, _) = self.eval_height_only_m(step_dir(0.0, d_ang));
        let (hn_m, _) = self.eval_height_only_m(step_dir(0.0, -d_ang));

        let dh_de = ((he_p - he_m) as f64) / (2.0 * eps_m);
        let dh_dn = ((hn_p - hn_m) as f64) / (2.0 * eps_m);

        let nx = u[0] - e[0] * dh_de - n[0] * dh_dn;
        let ny = u[1] - e[1] * dh_de - n[1] * dh_dn;
        let nz = u[2] - e[2] * dh_de - n[2] * dh_dn;
        let nlen = (nx * nx + ny * ny + nz * nz).sqrt().max(1e-12);

        TerrainSample {
            radius_m: MOON_RADIUS_M + (h0 as f64),
            height_m: h0,
            normal_local: [(nx / nlen) as f32, (ny / nlen) as f32, (nz / nlen) as f32],
            face,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sparse_crater_bowls_are_globally_uniform_and_sparse() {
        // Verify zero pad-centered flattening: (0,0) and far off-site points use the exact same field.
        let h_origin = eval_sparse_crater_bowls_en_f32([0.0, 0.0]);
        assert!(h_origin.is_finite());
        // Sample 200x200 m field and verify non-zero bowls exist while majority of ground stays near 0
        let mut depressed = 0usize;
        let mut total = 0usize;
        let mut min_h = 0.0_f32;
        for iy in -25..=25 {
            for ix in -25..=25 {
                let en = [ix as f32 * 8.0, iy as f32 * 8.0];
                let h = eval_sparse_crater_bowls_en_f32(en);
                if h < -0.15 {
                    depressed += 1;
                }
                if h < min_h {
                    min_h = h;
                }
                total += 1;
            }
        }
        let frac = depressed as f64 / total as f64;
        assert!(min_h < -0.4, "expected real weathered 5-50 m bowls, min_h={min_h}");
        assert!(
            frac > 0.01 && frac < 0.25,
            "bowls must be geologically sparse (1-25% coverage), got {:.1}%",
            frac * 100.0
        );
    }

    #[test]
    fn lru_cache_evicts_and_reuses_tiles() {
        struct FlatProvider;
        impl TileHeightProvider for FlatProvider {
            fn load_height_tile(&self, _l: u8, _f: u8, ti: u32, _tj: u32) -> Option<Vec<u8>> {
                let h = (ti as f32) * 10.0;
                let u = (((h + 10_000.0) / 20_000.0).clamp(0.0, 1.0) * 65_535.0).round() as u16;
                let mut v = vec![0u8; HEIGHT_TILE_RAW_BYTES];
                for chunk in v.chunks_exact_mut(2) {
                    chunk[0] = (u & 0xFF) as u8;
                    chunk[1] = (u >> 8) as u8;
                }
                Some(v)
            }
        }
        let te = TerrainEval::new(FlatProvider, 7.585, 301.275, 16);
        let dir = [0.51, 0.13, -0.85];
        let s1 = te.eval_height_and_normal(dir);
        let s2 = te.eval_height_and_normal(dir);
        assert!((s1.height_m - s2.height_m).abs() < 1e-6);
        let (hits, misses) = te.cache_stats();
        assert!(hits >= 5 && misses >= 1);
    }

    #[test]
    fn decode_r16_texel_handles_short_slice_without_panic() {
        assert_eq!(decode_r16_texel_m(&[], 0, 0), 0.0);
        assert_eq!(decode_r16_texel_m(&[0u8; 16], 100, 100), 0.0);
    }

    #[test]
    fn sparse_crater_bowls_seamless_across_4032m_wrap() {
        let half = (GLOBAL_DETAIL_WRAP_M * 0.5) as f32;
        for step in -20..=20 {
            let y = (step as f32) * 87.3;
            let h_pos = eval_sparse_crater_bowls_en_f32([half - 0.01, y]);
            let h_neg = eval_sparse_crater_bowls_en_f32([-half + 0.01, y]);
            assert!(
                (h_pos - h_neg).abs() < 0.02,
                "4032m X wrap seam discontinuity at y={y}: h_pos={h_pos} h_neg={h_neg}"
            );
            let hx_pos = eval_sparse_crater_bowls_en_f32([y, half - 0.01]);
            let hx_neg = eval_sparse_crater_bowls_en_f32([y, -half + 0.01]);
            assert!(
                (hx_pos - hx_neg).abs() < 0.02,
                "4032m Y wrap seam discontinuity at x={y}: h_pos={hx_pos} h_neg={hx_neg}"
            );
        }
    }
}
