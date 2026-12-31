//! Deterministic baked multi-scale lunar geological detail textures.
//!
//! Generates 3 seamless periodic tileable archetypes:
//! - Layer 0 (`Highland`): heavily eroded overlapping irregular craters (power-law radii,
//!   chipped rims, raised ejecta aprons, age-graded slumping) + breccia micro-relief.
//! - Layer 1 (`Mare`): powdery fines broken by sinuous rilles, wrinkle ridges, fault scarps,
//!   and sparse clustered secondary pockmarks (zero regular lattice or uniform circles).
//! - Layer 2 (`Talus`): organically fractured rocky strata, short broken downslope slump chutes
//!   interrupted by cross-fractures, and rubble tracks (strictly slope-gated, zero parallel combing).
//!
//! Packs into 3 `texture_2d_array` resources with full periodic mip chains and Toksvig
//! normal-variance roughness per mip, compressed to `Bc5RgUnorm` when supported (~37.8 MiB at
//! 2048² High/Ultra, ~9.5 MiB at 1024² Low/Medium), cached on disk for instant subsequent startup.

use std::path::PathBuf;

use bytemuck::{Pod, Zeroable};

pub const GEO_DETAIL_LAYERS: u32 = 3;
const CACHE_MAGIC: &[u8; 8] = b"CLGDv005";

/// Optional regional high-resolution LROC NAC patch (`0.5–5 m/px`) around a curated landing site.
#[derive(Clone, Debug)]
pub struct RegionalNacPatch {
    pub site_id: String,
    pub center_lat_deg: f64,
    pub center_lon_east_deg: f64,
    pub half_extent_m: f64,
    pub meters_per_px: f32,
    pub width: u32,
    pub height: u32,
    pub height_m: Vec<f32>,
    pub albedo_u8: Vec<u8>,
}

/// Optional fallback hook for future `0.5–5 m/px` regional LROC NAC site patches.
pub trait RegionalNacProvider: Send + Sync {
    fn query_site_patch(&self, lat_deg: f64, lon_east_deg: f64) -> Option<RegionalNacPatch>;
}

/// Default provider when no external regional NAC patches are installed.
#[derive(Clone, Copy, Debug, Default)]
pub struct NoRegionalNacProvider;

impl RegionalNacProvider for NoRegionalNacProvider {
    fn query_site_patch(&self, _lat_deg: f64, _lon_east_deg: f64) -> Option<RegionalNacPatch> {
        None
    }
}

/// GPU uniform driving Bind Group 2 (`geo-detail-bgl`) in `shader.wgsl`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct GeoDetailUniforms {
    /// x = hdr_mode (0.0 legacy LLO parity, 1.0 Run 2 HDR+Hapke+GeoDetail),
    /// y = detail_strength (0.0..1.0),
    /// z = micro_shadow_steps (2..6),
    /// w = negative_mip_bias (-0.45..0.0).
    pub params0: [f32; 4],
    /// x = bowl_bounce_strength, y = meso_disp_scale, z = moon_radius_m, w = lunar_shine_gain.
    pub params1: [f32; 4],
}

impl Default for GeoDetailUniforms {
    fn default() -> Self {
        Self {
            params0: [0.0, 0.0, 0.0, 0.0],
            params1: [0.016, 1.0, 1_737_400.0, 1.0],
        }
    }
}

impl GeoDetailUniforms {
    pub fn legacy_llo_parity() -> Self {
        Self::default()
    }

    pub fn hdr_for_settings(settings: &crate::settings::RenderSettings) -> Self {
        let mip_bias = match settings.tier {
            crate::QualityTier::Low => 0.0,
            crate::QualityTier::Medium => -0.20,
            crate::QualityTier::High => -0.35,
            crate::QualityTier::Ultra => -0.42,
        };
        let detail_strength = match settings.tier {
            crate::QualityTier::Low => 0.72,
            crate::QualityTier::Medium => 0.88,
            crate::QualityTier::High => 1.00,
            crate::QualityTier::Ultra => 1.00,
        };
        Self {
            params0: [
                1.0,
                detail_strength,
                settings.micro_shadow_steps as f32,
                mip_bias,
            ],
            params1: [0.016, 1.0, 1_737_400.0, 1.0],
        }
    }
}

/// CPU-baked mip-chained geological detail asset ready for GPU upload.
pub struct BakedGeoDetail {
    pub size: u32,
    pub albedo_size: u32,
    pub compressed_bc5: bool,
    /// Per mip level (0..mip_count), concatenated across 3 layers: (nx, ny) encoded BC5 or RG8.
    pub normal_mips: Vec<Vec<u8>>,
    /// Per mip level, 3 layers: (height, cavity_ao).
    pub height_ao_mips: Vec<Vec<u8>>,
    /// Per mip level (half-res), 3 layers: (micro_albedo, toksvig_roughness).
    pub albedo_rough_mips: Vec<Vec<u8>>,
    pub vram_bytes: usize,
}

/// GPU texture arrays + sampler + uniform buffer for Bind Group 2.
/// GPU uniforms for the active regional LROC NAC patch (bound at @group(2) @binding(8)).
#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct NacPatchUniforms {
    /// x = enabled (0 or 1), y = center_lat_deg, z = center_lon_east_deg, w = half_extent_m
    pub params0: [f32; 4],
    /// x = feather_frac, y = dtm_width_f32, z = dtm_height_f32, w = wac_tint_strength (0..1)
    pub params1: [f32; 4],
    /// xyz = WAC multispectral chroma ratio (c_R, c_G, c_B), w = ortho_hf_strength (0..1)
    pub wac_chroma: [f32; 4],
}

impl Default for NacPatchUniforms {
    fn default() -> Self {
        Self {
            params0: [0.0, 0.0, 0.0, 1024.0],
            params1: [0.18, 1.0, 1.0, 0.0],
            wac_chroma: [1.0, 1.0, 1.0, 1.0],
        }
    }
}

pub struct GeoDetailGpu {
    pub normal_tex: wgpu::Texture,
    pub normal_view: wgpu::TextureView,
    pub height_ao_tex: wgpu::Texture,
    pub height_ao_view: wgpu::TextureView,
    pub albedo_rough_tex: wgpu::Texture,
    pub albedo_rough_view: wgpu::TextureView,
    pub sampler: wgpu::Sampler,
    pub ubuf: wgpu::Buffer,
    pub bgl: wgpu::BindGroupLayout,
    pub bg: wgpu::BindGroup,
    pub size: u32,
    pub vram_bytes: usize,
    pub bc_supported: bool,
    pub nac_delta_h_tex: wgpu::Texture,
    pub nac_delta_h_view: wgpu::TextureView,
    pub nac_ortho_tex: wgpu::Texture,
    pub nac_ortho_view: wgpu::TextureView,
    pub nac_ortho_samp: wgpu::Sampler,
    pub nac_ubuf: wgpu::Buffer,
    pub active_nac_site: Option<String>,
    pub nac_vram_bytes: usize,
}

#[inline]
fn hash_u32(mut x: u32) -> u32 {
    x ^= x >> 16;
    x = x.wrapping_mul(0x7feb_352d);
    x ^= x >> 15;
    x = x.wrapping_mul(0x846c_a68b);
    x ^ (x >> 16)
}

#[inline]
fn hash2_f32(x: i32, y: i32, period: i32, seed: u32) -> f32 {
    let wx = x.rem_euclid(period) as u32;
    let wy = y.rem_euclid(period) as u32;
    let h = hash_u32(wx.wrapping_mul(374_761_393) ^ wy.wrapping_mul(668_265_263) ^ seed);
    (h & 0x00ff_ffff) as f32 / 16_777_216.0
}

#[inline]
fn quintic(t: f32) -> f32 {
    t * t * t * (t * (t * 6.0 - 15.0) + 10.0)
}

fn periodic_value_noise(u: f32, v: f32, period: i32, seed: u32) -> f32 {
    let fx = u * period as f32;
    let fy = v * period as f32;
    let ix = fx.floor() as i32;
    let iy = fy.floor() as i32;
    let tx = quintic(fx - ix as f32);
    let ty = quintic(fy - iy as f32);
    let n00 = hash2_f32(ix, iy, period, seed);
    let n10 = hash2_f32(ix + 1, iy, period, seed);
    let n01 = hash2_f32(ix, iy + 1, period, seed);
    let n11 = hash2_f32(ix + 1, iy + 1, period, seed);
    let a = n00 + (n10 - n00) * tx;
    let b = n01 + (n11 - n01) * tx;
    a + (b - a) * ty
}

fn periodic_fbm(u: f32, v: f32, base_p: i32, octaves: u32, gain: f32, seed: u32) -> f32 {
    let mut sum = 0.0_f32;
    let mut amp = 1.0_f32;
    let mut norm = 0.0_f32;
    let mut p = base_p;
    for oct in 0..octaves {
        let n = periodic_value_noise(u, v, p, seed.wrapping_add(oct.wrapping_mul(0x9e37_79b9)));
        sum += (n * 2.0 - 1.0) * amp;
        norm += amp;
        amp *= gain;
        p *= 2;
    }
    sum / norm.max(1e-6)
}

fn periodic_ridged(u: f32, v: f32, base_p: i32, octaves: u32, gain: f32, seed: u32) -> f32 {
    let mut sum = 0.0_f32;
    let mut amp = 1.0_f32;
    let mut norm = 0.0_f32;
    let mut p = base_p;
    for oct in 0..octaves {
        let n = periodic_value_noise(u, v, p, seed.wrapping_add(oct.wrapping_mul(0x85eb_ca6b)));
        let r = 1.0 - (n * 2.0 - 1.0).abs();
        sum += r * r * amp;
        norm += amp;
        amp *= gain;
        p *= 2;
    }
    sum / norm.max(1e-6)
}

#[derive(Clone, Copy)]
struct CraterStamp {
    cx: f32,
    cy: f32,
    radius: f32,
    depth: f32,
    rim_h: f32,
    age: f32, // 0 = fresh crisp bowl, 1 = heavily degraded saucer
    phase2: f32,
    phase3: f32,
    phase5: f32,
    chip_amp: f32,
}

fn gen_crater_list(count: usize, r_min: f32, r_max: f32, clustered: bool, seed: u32) -> Vec<CraterStamp> {
    let mut out = Vec::with_capacity(count);
    let mut st = seed ^ 0xa5a5_5a5a;
    let mut next_f = || -> f32 {
        st = hash_u32(st.wrapping_add(0x9e37_79b9));
        (st & 0x00ff_ffff) as f32 / 16_777_216.0
    };
    let mut clusters = [(0.0_f32, 0.0_f32); 9];
    for c in &mut clusters {
        *c = (next_f(), next_f());
    }
    for i in 0..count {
        let (cx, cy) = if clustered && (i % 3 != 0) {
            let cl = clusters[i % clusters.len()];
            let ang = next_f() * std::f32::consts::TAU;
            let rad = 0.015 + 0.095 * next_f().powf(1.4);
            ((cl.0 + rad * ang.cos()).rem_euclid(1.0), (cl.1 + rad * ang.sin()).rem_euclid(1.0))
        } else {
            (next_f(), next_f())
        };
        // Power-law diameter distribution (more small craters than large).
        let u = next_f();
        let inv_a = r_min.powf(-1.85);
        let inv_b = r_max.powf(-1.85);
        let radius = (inv_a + u * (inv_b - inv_a)).powf(-1.0 / 1.85).clamp(r_min, r_max);
        let age = next_f().powf(1.15);
        let fresh = 1.0 - age;
        let depth = radius * (0.28 + 0.24 * fresh);
        let rim_h = depth * (0.14 + 0.16 * fresh);
        out.push(CraterStamp {
            cx,
            cy,
            radius,
            depth,
            rim_h,
            age,
            phase2: next_f() * std::f32::consts::TAU,
            phase3: next_f() * std::f32::consts::TAU,
            phase5: next_f() * std::f32::consts::TAU,
            chip_amp: 0.04 + 0.10 * next_f(),
        });
    }
    // Composite oldest/largest first so younger craters overprint older degraded rims naturally.
    out.sort_by(|a, b| b.age.total_cmp(&a.age));
    out
}

fn stamp_craters_periodic(height: &mut [f32], albedo: &mut [f32], n: usize, craters: &[CraterStamp]) {
    let nf = n as f32;
    for c in craters {
        let max_r = c.radius * 2.15;
        let half_px = (max_r * nf).ceil() as i32;
        let cx_px = (c.cx * nf).floor() as i32;
        let cy_px = (c.cy * nf).floor() as i32;
        let slumping = 1.0 - 0.52 * c.age;
        let floor_flat = 0.20 + 0.30 * c.age;
        for dy in -half_px..=half_px {
            let y = (cy_px + dy).rem_euclid(n as i32) as usize;
            let vy = (y as f32 + 0.5) / nf - c.cy;
            let wy = vy - vy.round();
            let row = y * n;
            for dx in -half_px..=half_px {
                let x = (cx_px + dx).rem_euclid(n as i32) as usize;
                let vx = (x as f32 + 0.5) / nf - c.cx;
                let wx = vx - vx.round();
                let d2 = wx * wx + wy * wy;
                if d2 >= max_r * max_r {
                    continue;
                }
                let dist = d2.sqrt();
                let ang = wy.atan2(wx);
                // Irregular polygon/rim chipping harmonics (m = 2, 3, 5) — zero uniform circles!
                let chip = 1.0
                    + c.chip_amp
                        * (0.50 * (2.0 * ang + c.phase2).cos()
                            + 0.32 * (3.0 * ang + c.phase3).cos()
                            + 0.18 * (5.0 * ang + c.phase5).cos());
                let rn = dist / (c.radius * chip).max(1e-5);
                if rn >= 2.15 {
                    continue;
                }
                let dh = if rn < 1.0 {
                    // Parabolic bowl with age-flattened floor and smooth rim inflection.
                    let t = ((rn - floor_flat) / (1.0 - floor_flat).max(0.1)).clamp(0.0, 1.0);
                    let bowl = -c.depth * slumping * (1.0 - t * t * (2.0 - t * t));
                    let inner_rim = c.rim_h * slumping * (rn * rn * rn);
                    bowl + inner_rim
                } else {
                    // Exponential raised ejecta apron fading cleanly to 0 by rn = 2.15.
                    let u = (rn - 1.0) / 1.15;
                    let fade = (1.0 - u).clamp(0.0, 1.0);
                    let ray = 1.0 + 0.18 * (3.0 * ang + c.phase3).sin() * (5.0 * ang + c.phase5).cos();
                    c.rim_h * slumping * (fade * fade * fade) * ray
                };
                let idx = row + x;
                // Older features partially softened underneath fresh impact melt/ejecta.
                let overprint = if rn < 1.0 { 0.35 + 0.45 * (1.0 - c.age) } else { 0.15 * (1.0 - c.age) };
                height[idx] = height[idx] * (1.0 - overprint * (1.0 - (rn / 2.15)).clamp(0.0, 1.0)) + dh;
                // Fresh ejecta rims are slightly brighter; degraded bowls slightly darker.
                if rn >= 0.85 && rn < 1.75 {
                    let ej = (1.0 - ((rn - 1.05).abs() / 0.70).clamp(0.0, 1.0)) * (1.0 - c.age);
                    albedo[idx] += 0.055 * ej;
                } else if rn < 0.75 {
                    albedo[idx] -= 0.025 * (1.0 - rn / 0.75) * (0.4 + 0.6 * c.age);
                }
            }
        }
    }
}

fn periodic_box_blur(src: &[f32], n: usize, radius: usize) -> Vec<f32> {
    if radius == 0 {
        return src.to_vec();
    }
    let mut tmp = vec![0.0_f32; n * n];
    let mut dst = vec![0.0_f32; n * n];
    let inv = 1.0 / (2 * radius + 1) as f32;
    for y in 0..n {
        let row = y * n;
        let mut acc = 0.0_f32;
        for dx in -(radius as isize)..=(radius as isize) {
            let x = (dx.rem_euclid(n as isize)) as usize;
            acc += src[row + x];
        }
        tmp[row] = acc * inv;
        for x in 1..n {
            let x_out = (x + n - 1 - radius) % n;
            let x_in = (x + radius) % n;
            acc += src[row + x_in] - src[row + x_out];
            tmp[row + x] = acc * inv;
        }
    }
    for x in 0..n {
        let mut acc = 0.0_f32;
        for dy in -(radius as isize)..=(radius as isize) {
            let y = (dy.rem_euclid(n as isize)) as usize;
            acc += tmp[y * n + x];
        }
        dst[x] = acc * inv;
        for y in 1..n {
            let y_out = (y + n - 1 - radius) % n;
            let y_in = (y + radius) % n;
            acc += tmp[y_in * n + x] - tmp[y_out * n + x];
            dst[y * n + x] = acc * inv;
        }
    }
    dst
}

struct RawLayer {
    height: Vec<f32>,  // [0..1]
    ao: Vec<f32>,      // [0.52..1.0]
    albedo: Vec<f32>,  // [0.30..0.70] centered ~0.50
    normals: Vec<[f32; 3]>,
}

fn bake_single_layer(layer_idx: u32, n: usize) -> RawLayer {
    let nf = n as f32;
    let mut h = vec![0.0_f32; n * n];
    let mut alb = vec![0.50_f32; n * n];

    match layer_idx {
        0 => {
            // Layer 0: Highland fractured regolith — domain-warped ridged bedrock + rich
            // overlapping power-law eroded craters + breccia rubble.
            for y in 0..n {
                let v = (y as f32 + 0.5) / nf;
                let row = y * n;
                for x in 0..n {
                    let u = (x as f32 + 0.5) / nf;
                    let wu = u + 0.032 * periodic_fbm(u, v, 4, 3, 0.52, 101);
                    let wv = v + 0.032 * periodic_fbm(u + 0.37, v + 0.19, 4, 3, 0.52, 202);
                    let macro_r = periodic_ridged(wu, wv, 5, 4, 0.55, 303);
                    let breccia = periodic_fbm(wu, wv, 24, 4, 0.56, 404);
                    let grit = periodic_fbm(u, v, 96, 3, 0.50, 505);
                    h[row + x] = 0.045 * macro_r + 0.018 * breccia + 0.006 * grit;
                    alb[row + x] = 0.50 + 0.065 * (macro_r - 0.5) + 0.045 * breccia;
                }
            }
            let craters = gen_crater_list(460, 0.0045, 0.095, false, 10_001);
            stamp_craters_periodic(&mut h, &mut alb, n, &craters);
            // Light regolith gardening/slumping blur on half-weight then crisp fine rubble re-inject.
            let sl = periodic_box_blur(&h, n, (n / 512).max(1));
            for i in 0..(n * n) {
                h[i] = 0.72 * h[i] + 0.28 * sl[i];
            }
        }
        1 => {
            // Layer 1: Mare regolith & tectonic breakup — smooth powdery fines broken by
            // meandering sinuous rilles, asymmetric wrinkle ridges, and sparse clustered pockmarks.
            for y in 0..n {
                let v = (y as f32 + 0.5) / nf;
                let row = y * n;
                for x in 0..n {
                    let u = (x as f32 + 0.5) / nf;
                    let wu = u + 0.048 * periodic_fbm(u, v, 3, 3, 0.50, 1101);
                    let wv = v + 0.048 * periodic_fbm(u + 0.61, v + 0.27, 3, 3, 0.50, 1202);
                    // Broken, organically gated tectonic wrinkle-ridge & subtle graben undulations
                    // (strictly masked so rilles never form continuous closed wormy contour rings).
                    let patch_mask = ((periodic_fbm(u + 0.13, v + 0.41, 2, 2, 0.50, 1255) - 0.05) / 0.35).clamp(0.0, 1.0);
                    let rille_field = periodic_fbm(wu, wv, 3, 3, 0.48, 1303).abs();
                    let rille = -0.015 * patch_mask * (1.0 - (rille_field / 0.085).clamp(0.0, 1.0)).powf(2.0);
                    // Asymmetric wrinkle ridge (broad arch with one steeper scarp flank).
                    let ridge_f = periodic_fbm(wu + 0.23, wv - 0.14, 4, 3, 0.52, 1404);
                    let ridge = 0.026 * (1.0 - (ridge_f - 0.15).abs().clamp(0.0, 0.28) / 0.28).powf(1.6);
                    let fines = periodic_fbm(u, v, 14, 4, 0.54, 1505);
                    let micro = periodic_fbm(u, v, 72, 3, 0.50, 1606);
                    h[row + x] = rille + ridge + 0.016 * fines + 0.006 * micro;
                    alb[row + x] = 0.50 + 0.036 * fines + 0.018 * ridge + 0.20 * rille;
                }
            }
            let craters = gen_crater_list(280, 0.0035, 0.056, true, 20_002);
            stamp_craters_periodic(&mut h, &mut alb, n, &craters);
        }
        _ => {
            // Layer 2: Steep-wall talus / scree / fractured rock strata — strictly periodic
            // isotropic rocky breccia and broken boulder pockets (zero parallel combing or seams).
            for y in 0..n {
                let v = (y as f32 + 0.5) / nf;
                let row = y * n;
                for x in 0..n {
                    let u = (x as f32 + 0.5) / nf;
                    let wu = u + 0.042 * periodic_fbm(u, v, 4, 3, 0.54, 2101);
                    let wv = v + 0.042 * periodic_fbm(u + 0.43, v + 0.71, 4, 3, 0.54, 2202);
                    // Strictly integer-periodic isotropic fBm + soft rounded breccia clasts.
                    let strata_a = periodic_fbm(wu, wv, 6, 4, 0.56, 2303);
                    let strata_b = periodic_fbm(wu + wv, wu - wv, 8, 4, 0.55, 2404);
                    let pocket_mask = (0.5 + 0.5 * periodic_fbm(u, v, 4, 2, 0.5, 2505)).clamp(0.0, 1.0);
                    let talus_blocks = periodic_ridged(wu + 0.19, wv - 0.31, 12, 3, 0.52, 2606) * pocket_mask;
                    let rubble = periodic_fbm(u, v, 56, 3, 0.54, 2707);
                    h[row + x] = 0.036 * strata_a + 0.028 * strata_b + 0.014 * talus_blocks + 0.012 * rubble;
                    alb[row + x] = 0.50 + 0.055 * strata_a + 0.040 * strata_b + 0.032 * rubble;
                }
            }
            let craters = gen_crater_list(190, 0.004, 0.040, true, 30_003);
            stamp_craters_periodic(&mut h, &mut alb, n, &craters);
        }
    }

    // Normalize height robustly to [0, 1] using mean ± 3.0 std so all 3 layers share consistent relief dynamic range.
    let inv_cnt = 1.0 / (n * n) as f64;
    let mean = h.iter().map(|&v| v as f64).sum::<f64>() * inv_cnt;
    let var = h.iter().map(|&v| (v as f64 - mean).powi(2)).sum::<f64>() * inv_cnt;
    let std = var.sqrt().max(1e-6);
    let lo = mean - 3.0 * std;
    let span = (6.0 * std).max(1e-6);
    for v in &mut h {
        *v = ((*v as f64 - lo) / span).clamp(0.0, 1.0) as f32;
    }

    // Smooth continuous periodic multi-scale cavity AO (no hard zero-clamp plateau creating flat blotches).
    let blur_s = periodic_box_blur(&h, n, (n / 128).max(2));
    let blur_l = periodic_box_blur(&h, n, (n / 32).max(6));
    let mut ao = vec![1.0_f32; n * n];
    for i in 0..(n * n) {
        let cav = 0.58 * (blur_s[i] - h[i]) + 0.42 * (blur_l[i] - h[i]);
        // Smooth C1 sigmoid mapping so both concave bowls and subtle micro-undulations shade smoothly.
        let s = 1.0 / (1.0 + (-cav * 7.5).exp());
        ao[i] = (1.0 - 0.36 * s).clamp(0.64, 1.0);
        alb[i] = alb[i].clamp(0.35, 0.65);
    }

    // Periodic Scharr normal map (calibrated so 2048^2 slopes stay sculpted without snapping to binary black/white combs).
    let slope_gain = match layer_idx {
        0 => 2.7_f32,
        1 => 2.2_f32,
        _ => 3.0_f32,
    } * (n as f32 / 1024.0);
    let mut normals = vec![[0.0_f32, 0.0, 1.0]; n * n];
    for y in 0..n {
        let ym = (y + n - 1) % n;
        let yp = (y + 1) % n;
        for x in 0..n {
            let xm = (x + n - 1) % n;
            let xp = (x + 1) % n;
            let gx = (3.0 * h[ym * n + xp] + 10.0 * h[y * n + xp] + 3.0 * h[yp * n + xp]
                - 3.0 * h[ym * n + xm] - 10.0 * h[y * n + xm] - 3.0 * h[yp * n + xm])
                / 32.0;
            let gy = (3.0 * h[yp * n + xm] + 10.0 * h[yp * n + x] + 3.0 * h[yp * n + xp]
                - 3.0 * h[ym * n + xm] - 10.0 * h[ym * n + x] - 3.0 * h[ym * n + xp])
                / 32.0;
            let nx = -gx * slope_gain;
            let ny = -gy * slope_gain;
            let nz = 1.0_f32;
            let len = (nx * nx + ny * ny + nz * nz).sqrt().max(1e-6);
            normals[y * n + x] = [nx / len, ny / len, nz / len];
        }
    }

    RawLayer {
        height: h,
        ao,
        albedo: alb,
        normals,
    }
}

/// Encode a single 4×4 channel block in BC4 (8 bytes: 2 endpoint bytes + 48-bit 3-bit index table).
#[inline]
fn encode_bc4_block(vals: &[u8; 16]) -> [u8; 8] {
    let mut lo = 255u8;
    let mut hi = 0u8;
    for &v in vals {
        if v < lo {
            lo = v;
        }
        if v > hi {
            hi = v;
        }
    }
    // Always use the 8-value interpolation mode (alpha0 > alpha1) when non-constant.
    let (a0, a1) = if hi == lo {
        (hi, lo)
    } else {
        (hi, lo)
    };
    let mut out = [0u8; 8];
    out[0] = a0;
    out[1] = a1;
    if a0 == a1 {
        return out;
    }
    let palette: [i32; 8] = [
        a0 as i32,
        a1 as i32,
        (6 * a0 as i32 + a1 as i32 + 3) / 7,
        (5 * a0 as i32 + 2 * a1 as i32 + 3) / 7,
        (4 * a0 as i32 + 3 * a1 as i32 + 3) / 7,
        (3 * a0 as i32 + 4 * a1 as i32 + 3) / 7,
        (2 * a0 as i32 + 5 * a1 as i32 + 3) / 7,
        (a0 as i32 + 6 * a1 as i32 + 3) / 7,
    ];
    let mut bits: u64 = 0;
    for (i, &v) in vals.iter().enumerate() {
        let vi = v as i32;
        let mut best_k = 0u64;
        let mut best_err = i32::MAX;
        for (k, &p) in palette.iter().enumerate() {
            let err = (vi - p).abs();
            if err < best_err {
                best_err = err;
                best_k = k as u64;
            }
        }
        bits |= best_k << (3 * i);
    }
    for b in 0..6 {
        out[2 + b] = ((bits >> (8 * b)) & 0xff) as u8;
    }
    out
}

/// Encode an interleaved RG8 slice (`w × h × 2`) into BC5 (`16 bytes` per 4×4 block).
pub fn encode_rg8_to_bc5(rg: &[u8], w: u32, h: u32) -> Vec<u8> {
    let bw = (w.max(1) + 3) / 4;
    let bh = (h.max(1) + 3) / 4;
    let mut out = Vec::with_capacity((bw * bh * 16) as usize);
    for by in 0..bh {
        for bx in 0..bw {
            let mut r_blk = [0u8; 16];
            let mut g_blk = [0u8; 16];
            for py in 0..4 {
                let y = (by * 4 + py).min(h - 1);
                for px in 0..4 {
                    let x = (bx * 4 + px).min(w - 1);
                    let idx = ((y * w + x) * 2) as usize;
                    let k = (py * 4 + px) as usize;
                    r_blk[k] = rg[idx];
                    g_blk[k] = rg[idx + 1];
                }
            }
            out.extend_from_slice(&encode_bc4_block(&r_blk));
            out.extend_from_slice(&encode_bc4_block(&g_blk));
        }
    }
    out
}

/// Decode BC5 back to RG8 (used by unit tests to verify compression accuracy).
#[cfg(test)]
pub fn decode_bc5_to_rg8(bc5: &[u8], w: u32, h: u32) -> Vec<u8> {
    let bw = (w.max(1) + 3) / 4;
    let bh = (h.max(1) + 3) / 4;
    let mut out = vec![0u8; (w * h * 2) as usize];
    let decode_bc4 = |blk: &[u8]| -> [u8; 16] {
        let a0 = blk[0] as i32;
        let a1 = blk[1] as i32;
        let pal: [i32; 8] = if a0 > a1 {
            [
                a0,
                a1,
                (6 * a0 + a1 + 3) / 7,
                (5 * a0 + 2 * a1 + 3) / 7,
                (4 * a0 + 3 * a1 + 3) / 7,
                (3 * a0 + 4 * a1 + 3) / 7,
                (2 * a0 + 5 * a1 + 3) / 7,
                (a0 + 6 * a1 + 3) / 7,
            ]
        } else {
            [a0, a1, (4 * a0 + a1) / 5, (3 * a0 + 2 * a1) / 5, (2 * a0 + 3 * a1) / 5, (a0 + 4 * a1) / 5, 0, 255]
        };
        let mut bits: u64 = 0;
        for b in 0..6 {
            bits |= (blk[2 + b] as u64) << (8 * b);
        }
        let mut res = [0u8; 16];
        for i in 0..16 {
            let k = ((bits >> (3 * i)) & 7) as usize;
            res[i] = pal[k].clamp(0, 255) as u8;
        }
        res
    };
    for by in 0..bh {
        for bx in 0..bw {
            let bo = ((by * bw + bx) * 16) as usize;
            let rb = decode_bc4(&bc5[bo..bo + 8]);
            let gb = decode_bc4(&bc5[bo + 8..bo + 16]);
            for py in 0..4 {
                let y = by * 4 + py;
                if y >= h {
                    continue;
                }
                for px in 0..4 {
                    let x = bx * 4 + px;
                    if x >= w {
                        continue;
                    }
                    let k = (py * 4 + px) as usize;
                    let idx = ((y * w + x) * 2) as usize;
                    out[idx] = rb[k];
                    out[idx + 1] = gb[k];
                }
            }
        }
    }
    out
}

fn cache_file_path(size: u32, bc5: bool) -> Option<PathBuf> {
    #[cfg(target_os = "windows")]
    let base = std::env::var_os("LOCALAPPDATA")
        .or_else(|| std::env::var_os("APPDATA"))
        .map(PathBuf::from)?;
    #[cfg(not(target_os = "windows"))]
    let base = std::env::var_os("XDG_CACHE_HOME")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".cache")))?;
    let fmt = if bc5 { "bc5" } else { "rg8" };
    Some(base.join("cislunar").join(format!("geo_detail_v3_{size}_{fmt}.bin")))
}

fn try_load_cache(size: u32, bc5: bool) -> Option<BakedGeoDetail> {
    let path = cache_file_path(size, bc5)?;
    let bytes = std::fs::read(&path).ok()?;
    if bytes.len() < 24 || &bytes[0..8] != CACHE_MAGIC {
        return None;
    }
    let mut cur = 8usize;
    let read_u32 = |c: &mut usize| -> Option<u32> {
        let v = u32::from_le_bytes(bytes.get(*c..*c + 4)?.try_into().ok()?);
        *c += 4;
        Some(v)
    };
    let c_size = read_u32(&mut cur)?;
    let c_alb = read_u32(&mut cur)?;
    let c_bc5 = read_u32(&mut cur)? != 0;
    if c_size != size || c_bc5 != bc5 {
        return None;
    }
    let read_vec_mips = |c: &mut usize| -> Option<Vec<Vec<u8>>> {
        let count = read_u32(c)? as usize;
        let mut mips = Vec::with_capacity(count);
        for _ in 0..count {
            let len = read_u32(c)? as usize;
            let sl = bytes.get(*c..*c + len)?;
            *c += len;
            mips.push(sl.to_vec());
        }
        Some(mips)
    };
    let normal_mips = read_vec_mips(&mut cur)?;
    let height_ao_mips = read_vec_mips(&mut cur)?;
    let albedo_rough_mips = read_vec_mips(&mut cur)?;
    let vram_bytes = normal_mips.iter().map(|v| v.len()).sum::<usize>()
        + height_ao_mips.iter().map(|v| v.len()).sum::<usize>()
        + albedo_rough_mips.iter().map(|v| v.len()).sum::<usize>();
    Some(BakedGeoDetail {
        size: c_size,
        albedo_size: c_alb,
        compressed_bc5: c_bc5,
        normal_mips,
        height_ao_mips,
        albedo_rough_mips,
        vram_bytes,
    })
}

fn save_cache(baked: &BakedGeoDetail) {
    let Some(path) = cache_file_path(baked.size, baked.compressed_bc5) else {
        return;
    };
    if let Some(parent) = path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    let mut out = Vec::with_capacity(baked.vram_bytes + 256);
    out.extend_from_slice(CACHE_MAGIC);
    out.extend_from_slice(&baked.size.to_le_bytes());
    out.extend_from_slice(&baked.albedo_size.to_le_bytes());
    out.extend_from_slice(&(baked.compressed_bc5 as u32).to_le_bytes());
    let write_mips = |dst: &mut Vec<u8>, mips: &[Vec<u8>]| {
        dst.extend_from_slice(&(mips.len() as u32).to_le_bytes());
        for m in mips {
            dst.extend_from_slice(&(m.len() as u32).to_le_bytes());
            dst.extend_from_slice(m);
        }
    };
    write_mips(&mut out, &baked.normal_mips);
    write_mips(&mut out, &baked.height_ao_mips);
    write_mips(&mut out, &baked.albedo_rough_mips);
    let tmp = path.with_extension("tmp");
    if std::fs::write(&tmp, &out).is_ok() {
        let _ = std::fs::rename(&tmp, &path);
    }
}

/// Bake or load from disk cache the 3 seamless tileable lunar geological detail texture arrays.
pub fn bake_or_load_geo_detail(size: u32, compressed_bc5: bool) -> BakedGeoDetail {
    let size = if size >= 1536 { 2048 } else { 1024 };
    if let Some(cached) = try_load_cache(size, compressed_bc5) {
        return cached;
    }
    let baked = bake_geo_detail_uncached(size, compressed_bc5);
    save_cache(&baked);
    baked
}

/// Deterministic uncached bake (used by tests and first-run cache generation).
pub fn bake_geo_detail_uncached(size: u32, compressed_bc5: bool) -> BakedGeoDetail {
    let n = size as usize;
    let layers: Vec<RawLayer> = std::thread::scope(|s| {
        let handles: Vec<_> = (0..GEO_DETAIL_LAYERS)
            .map(|li| s.spawn(move || bake_single_layer(li, n)))
            .collect();
        handles.into_iter().map(|h| h.join().expect("layer bake")).collect()
    });

    let mip_count = size.trailing_zeros() + 1;
    let albedo_size = (size / 2).max(1);
    let albedo_mip_count = albedo_size.trailing_zeros() + 1;

    let mut normal_mips = vec![Vec::new(); mip_count as usize];
    let mut height_ao_mips = vec![Vec::new(); mip_count as usize];
    let mut albedo_rough_mips = vec![Vec::new(); albedo_mip_count as usize];

    for layer in &layers {
        let mut cur_n = n;
        let mut cur_norm = layer.normals.clone();
        let mut cur_h = layer.height.clone();
        let mut cur_ao = layer.ao.clone();
        let mut cur_alb = layer.albedo.clone();

        for mip in 0..mip_count as usize {
            let mut norm_rg = Vec::with_capacity(cur_n * cur_n * 2);
            let mut hao_rg = Vec::with_capacity(cur_n * cur_n * 2);
            let mut toksvig_cur = Vec::with_capacity(cur_n * cur_n);
            for i in 0..(cur_n * cur_n) {
                let nv = cur_norm[i];
                let nlen = (nv[0] * nv[0] + nv[1] * nv[1] + nv[2] * nv[2]).sqrt().clamp(1e-4, 1.0);
                let u_nx = ((nv[0] / nlen) * 0.5 + 0.5).clamp(0.0, 1.0);
                let u_ny = ((nv[1] / nlen) * 0.5 + 0.5).clamp(0.0, 1.0);
                norm_rg.push((u_nx * 255.0).round() as u8);
                norm_rg.push((u_ny * 255.0).round() as u8);
                hao_rg.push((cur_h[i].clamp(0.0, 1.0) * 255.0).round() as u8);
                hao_rg.push((cur_ao[i].clamp(0.0, 1.0) * 255.0).round() as u8);
                // Toksvig normal-length variance roughness mapped cleanly into [0, 1].
                let tok = ((1.0 - nlen) / nlen.max(0.15)).clamp(0.0, 1.0);
                toksvig_cur.push(tok);
            }
            if compressed_bc5 {
                normal_mips[mip].extend_from_slice(&encode_rg8_to_bc5(&norm_rg, cur_n as u32, cur_n as u32));
                height_ao_mips[mip].extend_from_slice(&encode_rg8_to_bc5(&hao_rg, cur_n as u32, cur_n as u32));
            } else {
                normal_mips[mip].extend_from_slice(&norm_rg);
                height_ao_mips[mip].extend_from_slice(&hao_rg);
            }

            // Albedo+Toksvig array starts at mip 1 (half resolution) to stay lean in VRAM.
            if mip >= 1 && (mip - 1) < albedo_mip_count as usize {
                let mut ar_rg = Vec::with_capacity(cur_n * cur_n * 2);
                for i in 0..(cur_n * cur_n) {
                    ar_rg.push((cur_alb[i].clamp(0.0, 1.0) * 255.0).round() as u8);
                    ar_rg.push((toksvig_cur[i].clamp(0.0, 1.0) * 255.0).round() as u8);
                }
                if compressed_bc5 {
                    albedo_rough_mips[mip - 1].extend_from_slice(&encode_rg8_to_bc5(
                        &ar_rg,
                        cur_n as u32,
                        cur_n as u32,
                    ));
                } else {
                    albedo_rough_mips[mip - 1].extend_from_slice(&ar_rg);
                }
            }

            if cur_n == 1 {
                break;
            }
            let next_n = (cur_n / 2).max(1);
            let mut next_norm = vec![[0.0_f32; 3]; next_n * next_n];
            let mut next_h = vec![0.0_f32; next_n * next_n];
            let mut next_ao = vec![0.0_f32; next_n * next_n];
            let mut next_alb = vec![0.0_f32; next_n * next_n];
            for y in 0..next_n {
                let y0 = y * 2;
                let y1 = (y0 + 1) % cur_n;
                for x in 0..next_n {
                    let x0 = x * 2;
                    let x1 = (x0 + 1) % cur_n;
                    let i00 = y0 * cur_n + x0;
                    let i10 = y0 * cur_n + x1;
                    let i01 = y1 * cur_n + x0;
                    let i11 = y1 * cur_n + x1;
                    // Average UN-normalized normals to preserve Toksvig shortening down the mip chain!
                    let di = y * next_n + x;
                    for c in 0..3 {
                        next_norm[di][c] = 0.25 * (cur_norm[i00][c] + cur_norm[i10][c] + cur_norm[i01][c] + cur_norm[i11][c]);
                    }
                    next_h[di] = 0.25 * (cur_h[i00] + cur_h[i10] + cur_h[i01] + cur_h[i11]);
                    next_ao[di] = 0.25 * (cur_ao[i00] + cur_ao[i10] + cur_ao[i01] + cur_ao[i11]);
                    next_alb[di] = 0.25 * (cur_alb[i00] + cur_alb[i10] + cur_alb[i01] + cur_alb[i11]);
                }
            }
            cur_n = next_n;
            cur_norm = next_norm;
            cur_h = next_h;
            cur_ao = next_ao;
            cur_alb = next_alb;
        }
    }

    let vram_bytes = normal_mips.iter().map(|v| v.len()).sum::<usize>()
        + height_ao_mips.iter().map(|v| v.len()).sum::<usize>()
        + albedo_rough_mips.iter().map(|v| v.len()).sum::<usize>();

    BakedGeoDetail {
        size,
        albedo_size,
        compressed_bc5,
        normal_mips,
        height_ao_mips,
        albedo_rough_mips,
        vram_bytes,
    }
}

fn upload_array_mips(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    label: &str,
    size: u32,
    compressed_bc5: bool,
    mips: &[Vec<u8>],
) -> (wgpu::Texture, wgpu::TextureView) {
    let format = if compressed_bc5 {
        wgpu::TextureFormat::Bc5RgUnorm
    } else {
        wgpu::TextureFormat::Rg8Unorm
    };
    let mip_level_count = mips.len() as u32;
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size: wgpu::Extent3d {
            width: size,
            height: size,
            depth_or_array_layers: GEO_DETAIL_LAYERS,
        },
        mip_level_count,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    for (mip, data) in mips.iter().enumerate() {
        let mw = (size >> mip).max(1);
        let mh = (size >> mip).max(1);
        let (bytes_per_row, rows_per_image) = if compressed_bc5 {
            let bw = (mw + 3) / 4;
            let bh = (mh + 3) / 4;
            (bw * 16, bh)
        } else {
            (mw * 2, mh)
        };
        let copy_w = if compressed_bc5 { ((mw + 3) / 4) * 4 } else { mw };
        let copy_h = if compressed_bc5 { ((mh + 3) / 4) * 4 } else { mh };
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &tex,
                mip_level: mip as u32,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            data,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(bytes_per_row),
                rows_per_image: Some(rows_per_image),
            },
            wgpu::Extent3d {
                width: copy_w.min(mw.max(if compressed_bc5 { 4 } else { 1 })),
                height: copy_h.min(mh.max(if compressed_bc5 { 4 } else { 1 })),
                depth_or_array_layers: GEO_DETAIL_LAYERS,
            },
        );
    }
    let view = tex.create_view(&wgpu::TextureViewDescriptor {
        dimension: Some(wgpu::TextureViewDimension::D2Array),
        ..Default::default()
    });
    (tex, view)
}

impl GeoDetailGpu {
    pub fn build(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        size: u32,
        bc_supported: bool,
        aniso_clamp: u16,
    ) -> Self {
        let baked = bake_or_load_geo_detail(size, bc_supported);
        let (normal_tex, normal_view) = upload_array_mips(
            device,
            queue,
            "geo-detail-normal-arr",
            baked.size,
            baked.compressed_bc5,
            &baked.normal_mips,
        );
        let (height_ao_tex, height_ao_view) = upload_array_mips(
            device,
            queue,
            "geo-detail-height-ao-arr",
            baked.size,
            baked.compressed_bc5,
            &baked.height_ao_mips,
        );
        let (albedo_rough_tex, albedo_rough_view) = upload_array_mips(
            device,
            queue,
            "geo-detail-albedo-rough-arr",
            baked.albedo_size,
            baked.compressed_bc5,
            &baked.albedo_rough_mips,
        );
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("geo-detail-sampler"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Linear,
            anisotropy_clamp: aniso_clamp.clamp(1, 16),
            ..Default::default()
        });
        let ubuf = wgpu::util::DeviceExt::create_buffer_init(
            device,
            &wgpu::util::BufferInitDescriptor {
                label: Some("geo-detail-uniforms"),
                contents: bytemuck::bytes_of(&GeoDetailUniforms::default()),
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            },
        );
        let (nac_delta_h_tex, nac_delta_h_view) = create_nac_delta_h_tex(device, queue, 1, 1, &[0.0f32]);
        let neutral_bc4 = crate::nac_patch::encode_bc4_r_unorm(&[128u8; 16], 4, 4);
        let (nac_ortho_tex, nac_ortho_view) =
            create_nac_ortho_tex(device, queue, 4, 4, bc_supported, &neutral_bc4, &[128u8; 16]);
        let nac_ortho_samp = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("nac-ortho-sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Linear,
            anisotropy_clamp: aniso_clamp.clamp(1, 16),
            ..Default::default()
        });
        let nac_ubuf = wgpu::util::DeviceExt::create_buffer_init(
            device,
            &wgpu::util::BufferInitDescriptor {
                label: Some("nac-patch-uniforms"),
                contents: bytemuck::bytes_of(&NacPatchUniforms::default()),
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            },
        );
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("geo-detail-bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2Array,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2Array,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2Array,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 4,
                    visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 5,
                    visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: false },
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
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 8,
                    visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("geo-detail-bg"),
            layout: &bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&normal_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&height_ao_view),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::TextureView(&albedo_rough_view),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: wgpu::BindingResource::Sampler(&sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: ubuf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: wgpu::BindingResource::TextureView(&nac_delta_h_view),
                },
                wgpu::BindGroupEntry {
                    binding: 6,
                    resource: wgpu::BindingResource::TextureView(&nac_ortho_view),
                },
                wgpu::BindGroupEntry {
                    binding: 7,
                    resource: wgpu::BindingResource::Sampler(&nac_ortho_samp),
                },
                wgpu::BindGroupEntry {
                    binding: 8,
                    resource: nac_ubuf.as_entire_binding(),
                },
            ],
        });
        Self {
            normal_tex,
            normal_view,
            height_ao_tex,
            height_ao_view,
            albedo_rough_tex,
            albedo_rough_view,
            sampler,
            ubuf,
            bgl,
            bg,
            size: baked.size,
            vram_bytes: baked.vram_bytes,
            bc_supported,
            nac_delta_h_tex,
            nac_delta_h_view,
            nac_ortho_tex,
            nac_ortho_view,
            nac_ortho_samp,
            nac_ubuf,
            active_nac_site: None,
            nac_vram_bytes: 0,
        }
    }

    pub fn update_uniforms(&self, queue: &wgpu::Queue, u: &GeoDetailUniforms) {
        queue.write_buffer(&self.ubuf, 0, bytemuck::bytes_of(u));
    }

    /// Upload or clear the active regional LROC NAC patch on the GPU (R32Float residual DTM
    /// + single-channel BC4 normalized HF reflectance ratio). No-op if the same site is already bound.
    pub fn set_nac_patch(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        patch: Option<&crate::nac_patch::LoadedNacPatch>,
        wac_tint_enabled: bool,
    ) {
        let wanted = patch.map(|p| p.manifest.site_id.as_str());
        if self.active_nac_site.as_deref() == wanted {
            if let Some(p) = patch {
                let u = NacPatchUniforms {
                    params0: [
                        1.0,
                        p.manifest.center_lat_deg as f32,
                        p.manifest.center_lon_east_deg as f32,
                        p.manifest.half_extent_m as f32,
                    ],
                    params1: [
                        p.manifest.feather_frac,
                        p.dtm_width as f32,
                        p.dtm_height as f32,
                        if wac_tint_enabled { 1.0 } else { 0.0 },
                    ],
                    wac_chroma: [
                        p.manifest.wac_chroma_rgb[0],
                        p.manifest.wac_chroma_rgb[1],
                        p.manifest.wac_chroma_rgb[2],
                        1.0,
                    ],
                };
                queue.write_buffer(&self.nac_ubuf, 0, bytemuck::bytes_of(&u));
            } else {
                queue.write_buffer(&self.nac_ubuf, 0, bytemuck::bytes_of(&NacPatchUniforms::default()));
            }
            return;
        }
        if let Some(p) = patch {
            let (dh_tex, dh_view) = create_nac_delta_h_tex(
                device,
                queue,
                p.dtm_width,
                p.dtm_height,
                &p.dtm_m,
            );
            let (ort_tex, ort_view) = create_nac_ortho_tex(
                device,
                queue,
                p.ortho_width,
                p.ortho_height,
                self.bc_supported && !p.ortho_bc4.is_empty(),
                &p.ortho_bc4,
                &p.ortho_u8,
            );
            self.nac_delta_h_tex = dh_tex;
            self.nac_delta_h_view = dh_view;
            self.nac_ortho_tex = ort_tex;
            self.nac_ortho_view = ort_view;
            self.active_nac_site = Some(p.manifest.site_id.clone());
            self.nac_vram_bytes = p.vram_bytes;
            let u = NacPatchUniforms {
                params0: [
                    1.0,
                    p.manifest.center_lat_deg as f32,
                    p.manifest.center_lon_east_deg as f32,
                    p.manifest.half_extent_m as f32,
                ],
                params1: [
                    p.manifest.feather_frac,
                    p.dtm_width as f32,
                    p.dtm_height as f32,
                    if wac_tint_enabled { 1.0 } else { 0.0 },
                ],
                wac_chroma: [
                    p.manifest.wac_chroma_rgb[0],
                    p.manifest.wac_chroma_rgb[1],
                    p.manifest.wac_chroma_rgb[2],
                    1.0,
                ],
            };
            queue.write_buffer(&self.nac_ubuf, 0, bytemuck::bytes_of(&u));
        } else {
            let (dh_tex, dh_view) = create_nac_delta_h_tex(device, queue, 1, 1, &[0.0f32]);
            let neutral_bc4 = crate::nac_patch::encode_bc4_r_unorm(&[128u8; 16], 4, 4);
            let (ort_tex, ort_view) = create_nac_ortho_tex(
                device,
                queue,
                4,
                4,
                self.bc_supported,
                &neutral_bc4,
                &[128u8; 16],
            );
            self.nac_delta_h_tex = dh_tex;
            self.nac_delta_h_view = dh_view;
            self.nac_ortho_tex = ort_tex;
            self.nac_ortho_view = ort_view;
            self.active_nac_site = None;
            self.nac_vram_bytes = 0;
            queue.write_buffer(&self.nac_ubuf, 0, bytemuck::bytes_of(&NacPatchUniforms::default()));
        }
        self.bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("geo-detail-bg"),
            layout: &self.bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&self.normal_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&self.height_ao_view),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::TextureView(&self.albedo_rough_view),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: wgpu::BindingResource::Sampler(&self.sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: self.ubuf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: wgpu::BindingResource::TextureView(&self.nac_delta_h_view),
                },
                wgpu::BindGroupEntry {
                    binding: 6,
                    resource: wgpu::BindingResource::TextureView(&self.nac_ortho_view),
                },
                wgpu::BindGroupEntry {
                    binding: 7,
                    resource: wgpu::BindingResource::Sampler(&self.nac_ortho_samp),
                },
                wgpu::BindGroupEntry {
                    binding: 8,
                    resource: self.nac_ubuf.as_entire_binding(),
                },
            ],
        });
    }
}

fn create_nac_delta_h_tex(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    width: u32,
    height: u32,
    delta_h: &[f32],
) -> (wgpu::Texture, wgpu::TextureView) {
    let w = width.max(1);
    let h = height.max(1);
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("nac-delta-h-r32f"),
        size: wgpu::Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::R32Float,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    queue.write_texture(
        wgpu::TexelCopyTextureInfo {
            texture: &tex,
            mip_level: 0,
            origin: wgpu::Origin3d::ZERO,
            aspect: wgpu::TextureAspect::All,
        },
        bytemuck::cast_slice(delta_h),
        wgpu::TexelCopyBufferLayout {
            offset: 0,
            bytes_per_row: Some(w * 4),
            rows_per_image: Some(h),
        },
        wgpu::Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
    );
    let view = tex.create_view(&wgpu::TextureViewDescriptor::default());
    (tex, view)
}

fn create_nac_ortho_tex(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    width: u32,
    height: u32,
    use_bc4: bool,
    bc4_data: &[u8],
    u8_data: &[u8],
) -> (wgpu::Texture, wgpu::TextureView) {
    if use_bc4 && width >= 4 && height >= 4 && width % 4 == 0 && height % 4 == 0 {
        let tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("nac-ortho-hf-bc4"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Bc4RUnorm,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
        });
        let blocks_x = width / 4;
        let blocks_y = height / 4;
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            bc4_data,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(blocks_x * 8),
                rows_per_image: Some(blocks_y),
            },
            wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
        );
        let view = tex.create_view(&wgpu::TextureViewDescriptor::default());
        (tex, view)
    } else {
        let w = width.max(1);
        let h = height.max(1);
        let tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("nac-ortho-hf-r8"),
            size: wgpu::Extent3d {
                width: w,
                height: h,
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
                texture: &tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            u8_data,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(w),
                rows_per_image: Some(h),
            },
            wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            },
        );
        let view = tex.create_view(&wgpu::TextureViewDescriptor::default());
        (tex, view)
    }
}

/// CPU mirror of the shader's stochastic hexagonal tiling blend weights (used for unit tests).
pub fn stochastic_hex_weights(uv: [f32; 2]) -> ([f32; 3], [[i32; 2]; 3]) {
    let s = [
        uv[0] * 1.154_700_5,
        uv[0] * -0.577_350_26 + uv[1] * 1.0,
    ];
    let i = [s[0].floor() as i32, s[1].floor() as i32];
    let f = [s[0] - i[0] as f32, s[1] - i[1] as f32];
    let (v1, v2, v3, w1, w2, w3) = if f[0] > f[1] {
        (
            [i[0], i[1]],
            [i[0] + 1, i[1]],
            [i[0] + 1, i[1] + 1],
            1.0 - f[0],
            f[0] - f[1],
            f[1],
        )
    } else {
        (
            [i[0], i[1]],
            [i[0], i[1] + 1],
            [i[0] + 1, i[1] + 1],
            1.0 - f[1],
            f[1] - f[0],
            f[0],
        )
    };
    // Contrast-preserved normalized weights (sum strictly == 1.0, zero black borders).
    let p1 = w1.powf(1.35);
    let p2 = w2.powf(1.35);
    let p3 = w3.powf(1.35);
    let inv = 1.0 / (p1 + p2 + p3).max(1e-6);
    ([p1 * inv, p2 * inv, p3 * inv], [v1, v2, v3])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn detail_tiles_are_seamlessly_periodic_and_finite() {
        let n = 128usize;
        for layer_idx in 0..GEO_DETAIL_LAYERS {
            let l = bake_single_layer(layer_idx, n);
            let mut mean_h = 0.0_f64;
            let mut var_h = 0.0_f64;
            for i in 0..(n * n) {
                assert!(l.height[i].is_finite() && (0.0..=1.0).contains(&l.height[i]));
                assert!(l.ao[i].is_finite() && (0.50..=1.0).contains(&l.ao[i]));
                assert!(l.albedo[i].is_finite() && (0.25..=0.75).contains(&l.albedo[i]));
                let nv = l.normals[i];
                let nl = (nv[0] * nv[0] + nv[1] * nv[1] + nv[2] * nv[2]).sqrt();
                assert!((nl - 1.0).abs() < 1e-4, "layer {layer_idx} non-unit normal {nl}");
                mean_h += l.height[i] as f64;
            }
            mean_h /= (n * n) as f64;
            for &hv in &l.height {
                var_h += (hv as f64 - mean_h).powi(2);
            }
            let std_h = (var_h / (n * n) as f64).sqrt();
            assert!(std_h > 0.08, "layer {layer_idx} flat heightfield std={std_h}");

            // Check wrap-around continuity across both x=0/n-1 and y=0/n-1 borders vs interior gradient.
            let mut seam_dx = 0.0_f64;
            let mut int_dx = 0.0_f64;
            let mut seam_dy = 0.0_f64;
            let mut int_dy = 0.0_f64;
            for y in 0..n {
                seam_dx += (l.height[y * n] - l.height[y * n + (n - 1)]).abs() as f64;
                int_dx += (l.height[y * n + n / 2] - l.height[y * n + n / 2 - 1]).abs() as f64;
            }
            for x in 0..n {
                seam_dy += (l.height[x] - l.height[(n - 1) * n + x]).abs() as f64;
                int_dy += (l.height[(n / 2) * n + x] - l.height[(n / 2 - 1) * n + x]).abs() as f64;
            }
            assert!(
                seam_dx < int_dx * 2.5 + 0.02 * n as f64,
                "layer {layer_idx} X seam discontinuity: seam={seam_dx:.3} vs interior={int_dx:.3}"
            );
            assert!(
                seam_dy < int_dy * 2.5 + 0.02 * n as f64,
                "layer {layer_idx} Y seam discontinuity: seam={seam_dy:.3} vs interior={int_dy:.3}"
            );
        }

        // Verify BC5 round-trip RMSE < 0.015 on baked layer 0 height+AO.
        let l0 = bake_single_layer(0, 64);
        let mut rg = Vec::with_capacity(64 * 64 * 2);
        for i in 0..(64 * 64) {
            rg.push((l0.height[i] * 255.0).round() as u8);
            rg.push((l0.ao[i] * 255.0).round() as u8);
        }
        let bc5 = encode_rg8_to_bc5(&rg, 64, 64);
        let dec = decode_bc5_to_rg8(&bc5, 64, 64);
        let mse: f64 = rg
            .iter()
            .zip(dec.iter())
            .map(|(&a, &b)| ((a as f64 - b as f64) / 255.0).powi(2))
            .sum::<f64>()
            / rg.len() as f64;
        let rmse = mse.sqrt();
        assert!(rmse < 0.015, "BC5 round-trip RMSE too high: {rmse:.5}");
    }

    #[test]
    fn stochastic_hex_weights_sum_to_one_without_black_borders() {
        for iy in -25..=25 {
            for ix in -25..=25 {
                let u = ix as f32 * 0.173;
                let v = iy as f32 * 0.211;
                let (w, _) = stochastic_hex_weights([u, v]);
                let sum = w[0] + w[1] + w[2];
                assert!((sum - 1.0).abs() < 1e-5, "hex weights sum={sum} at ({u},{v})");
                assert!(w[0] >= 0.0 && w[1] >= 0.0 && w[2] >= 0.0);
                assert!(w[0].max(w[1]).max(w[2]) >= 0.33);
            }
        }
    }
}
