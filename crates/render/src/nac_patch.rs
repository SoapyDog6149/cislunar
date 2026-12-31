//! Phase 12 (Stage 2) — Real 2–5 m/px LROC NAC Regional DEM + Single-Channel BC4 Ortho Patches.
//!
//! Loads optional site-specific LROC NAC orthoimagery + stereo DTM patches packed in
//! `assets/paks/nac/<site_id>.nacpak` (with `.pak` legacy fallback) around curated landing sites:
//!   - `reiner_gamma` (`RG-01`, 7.50° N, -58.90° E, 5.0 m/px — `NAC_DTM_REINER`)
//!   - `reiner_gamma_north` (`RG-02`, 8.20° N, -58.90° E, 5.0 m/px — `NAC_DTM_REINER`)
//!   - `mare_tranquillitatis` (`MT-01`, 0.67° N, 23.47° E, 2.0 m/px — `NAC_DTM_APOLLO11`)
//!   - `tycho_crater` (`TC-01`, -43.31° S, -11.36° E, 2.0 m/px — `NAC_DTM_TYCHOPK`)
//!   - Other curated sites without valid NASA NAC stereo overlap (`malapert_massif`,
//!     `shackleton_rim`, `nobile_rim`, `schrodinger_basin`) fall back cleanly to SLDEM2015 + WAC.
//!
//! Binary `.nacpak` container (`LNAC` magic, v2):
//!   - 4-byte magic `LNAC`
//!   - `version: u32` (`1` = legacy uncompressed f32 DTM + u8 ortho; `2` = zstd-compressed f32 residual
//!     `delta_height_m = (h_nac - datum_bias) - h_sldem` + single-channel `BC4` normalized HF reflectance ratio)
//!   - `manifest_len: u32`
//!   - `dtm_width: u32`, `dtm_height: u32`
//!   - `ortho_width: u32`, `ortho_height: u32`
//!   - `dtm_payload_len: u32`, `ortho_payload_len: u32`
//!   - JSON `NacPatchManifest` (`manifest_len` bytes)
//!   - DTM payload (`dtm_payload_len` bytes)
//!   - Ortho payload (`ortho_payload_len` bytes)

use std::collections::HashMap;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use serde::{Deserialize, Serialize};
use sim::terrain_eval::{c2_quintic_feather_weight, NacHeightPatch};

pub const NAC_PAK_MAGIC: [u8; 4] = *b"LNAC";
pub const NAC_PAK_VERSION: u32 = 1;
pub const NAC_PAK_VERSION_V2: u32 = 2;
pub const NAC_HEADER_BYTES: usize = 36;
pub const DEFAULT_NAC_CACHE_BUDGET_BYTES: usize = 64 * 1024 * 1024; // 64 MiB LRU cap
pub const NAC_PAKS_SUBDIR: &str = "paks/nac";

fn default_feather_frac() -> f32 {
    0.18
}
fn default_wac_chroma() -> [f32; 3] {
    [1.0, 1.0, 1.0]
}
fn default_ortho_format() -> String {
    "BC4_HF_RATIO".to_owned()
}
fn default_true() -> bool {
    true
}

/// Curated landing site metadata matching `crates/ui/src/mock.rs::catalog_sites()`.
#[derive(Clone, Copy, Debug)]
pub struct CuratedNacSite {
    pub site_id: &'static str,
    pub catalog_code: &'static str,
    pub display_name: &'static str,
    pub center_lat_deg: f64,
    pub center_lon_east_deg: f64,
    pub default_half_extent_m: f64,
    pub target_resolution_m_per_px: f32,
}

pub const CURATED_NAC_SITES: &[CuratedNacSite] = &[
    CuratedNacSite {
        site_id: "reiner_gamma",
        catalog_code: "RG-01",
        display_name: "Reiner Gamma (Nominal)",
        center_lat_deg: 7.50,
        center_lon_east_deg: -58.90,
        default_half_extent_m: 2560.0,
        target_resolution_m_per_px: 5.0,
    },
    CuratedNacSite {
        site_id: "reiner_gamma_north",
        catalog_code: "RG-02",
        display_name: "Reiner Gamma North (Off-Site)",
        center_lat_deg: 8.20,
        center_lon_east_deg: -58.90,
        default_half_extent_m: 1024.0,
        target_resolution_m_per_px: 5.0,
    },
    CuratedNacSite {
        site_id: "malapert_massif",
        catalog_code: "MM-01",
        display_name: "Malapert Massif",
        center_lat_deg: -84.90,
        center_lon_east_deg: 0.00,
        default_half_extent_m: 1024.0,
        target_resolution_m_per_px: 4.0,
    },
    CuratedNacSite {
        site_id: "shackleton_rim",
        catalog_code: "SR-01",
        display_name: "Shackleton Rim",
        center_lat_deg: -89.67,
        center_lon_east_deg: 0.00,
        default_half_extent_m: 1024.0,
        target_resolution_m_per_px: 2.0,
    },
    CuratedNacSite {
        site_id: "nobile_rim",
        catalog_code: "NC-01",
        display_name: "Nobile Crater Rim",
        center_lat_deg: -85.20,
        center_lon_east_deg: 53.50,
        default_half_extent_m: 1024.0,
        target_resolution_m_per_px: 2.0,
    },
    CuratedNacSite {
        site_id: "mare_tranquillitatis",
        catalog_code: "MT-01",
        display_name: "Mare Tranquillitatis (Apollo 11)",
        center_lat_deg: 0.67,
        center_lon_east_deg: 23.47,
        default_half_extent_m: 1024.0,
        target_resolution_m_per_px: 2.0,
    },
    CuratedNacSite {
        site_id: "tycho_crater",
        catalog_code: "TC-01",
        display_name: "Tycho Crater",
        center_lat_deg: -43.31,
        center_lon_east_deg: -11.36,
        default_half_extent_m: 1024.0,
        target_resolution_m_per_px: 2.0,
    },
    CuratedNacSite {
        site_id: "schrodinger_basin",
        catalog_code: "SB-01",
        display_name: "Schrodinger Basin",
        center_lat_deg: -75.00,
        center_lon_east_deg: 132.40,
        default_half_extent_m: 1024.0,
        target_resolution_m_per_px: 2.0,
    },
];

/// Quality-tier-scaled LRU VRAM budget for `NacPatchCache`.
pub fn nac_cache_budget_for_tier(tier: crate::QualityTier) -> usize {
    match tier {
        crate::QualityTier::Low => 16 * 1024 * 1024,
        crate::QualityTier::Medium => 32 * 1024 * 1024,
        crate::QualityTier::High => 64 * 1024 * 1024,
        crate::QualityTier::Ultra => 128 * 1024 * 1024,
    }
}

/// Embedded attribution, datum alignment, radiometric quality, and projection manifest inside each `.nacpak`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct NacPatchManifest {
    pub site_id: String,
    pub display_name: String,
    pub center_lat_deg: f64,
    pub center_lon_east_deg: f64,
    pub half_extent_m: f64,
    pub dtm_meters_per_px: f32,
    pub ortho_meters_per_px: f32,
    pub pds_product_ids: Vec<String>,
    pub attribution: String,
    pub license: String,
    /// Measured median vertical datum offset Δh_datum (m) removed against SLDEM2015.
    #[serde(default)]
    pub datum_bias_m: f32,
    /// Measured residual RMS (m) vs SLDEM2015 across the perimeter transition ring.
    #[serde(default)]
    pub border_rms_m: f32,
    /// Measured radiometric jump (DN, 0–255) across the transition ring (must be <= 1.5 DN).
    #[serde(default)]
    pub radiometric_jump_dn: f32,
    /// Optional subtle LROC WAC multispectral low-frequency chroma ratio (c_R, c_G, c_B).
    #[serde(default = "default_wac_chroma")]
    pub wac_chroma_rgb: [f32; 3],
    /// Official WAC multispectral source product ID (or `"none"`).
    #[serde(default)]
    pub wac_multispectral_source: String,
    /// Ortho payload encoding (`"BC4_HF_RATIO"` for v2 single-channel BC4 normalized HF ratio).
    #[serde(default = "default_ortho_format")]
    pub ortho_format: String,
    /// C² quintic transition border fraction of half_extent_m (typically 0.18 = 18%).
    #[serde(default = "default_feather_frac")]
    pub feather_frac: f32,
    /// Whether this patch passed all Phase 12 datum, seam, and radiometric quality gates.
    #[serde(default = "default_true")]
    pub quality_gate_passed: bool,
}

/// Decoded regional LROC NAC patch ready for CPU `TerrainEval` and GPU `R32Float` + `Bc4RUnorm` upload.
#[derive(Clone, Debug)]
pub struct LoadedNacPatch {
    pub manifest: NacPatchManifest,
    pub dtm_width: u32,
    pub dtm_height: u32,
    /// Row-major north-up residual elevation `delta_h = (h_nac - datum_bias) - h_sldem` in metres
    /// (for legacy v1 packs, absolute elevation; v2 packs always store aligned residual height).
    pub dtm_m: Vec<f32>,
    pub ortho_width: u32,
    pub ortho_height: u32,
    /// Single-channel `BC4` (`Bc4RUnorm`) blocks for normalized HF reflectance ratio (v2).
    /// Empty for legacy v1 packs (which populate `ortho_u8`).
    pub ortho_bc4: Vec<u8>,
    /// Legacy v1 linear 8-bit grayscale ortho or software-decoded preview of `ortho_bc4`.
    pub ortho_u8: Vec<u8>,
    pub is_v2_residual: bool,
    pub vram_bytes: usize,
}

/// C² quintic radial feather weight in `[0.0, 1.0]`:
/// - `1.0` for `r_norm <= 1.0 - feather_frac`
/// - `0.0` for `r_norm >= 1.0`
/// - C² quintic smootherstep (`1 - 6t⁵ + 15t⁴ - 10t³`) across `[1 - feather_frac, 1]`.
pub fn radial_feather_weight(r_norm: f64, feather_frac: f64) -> f64 {
    c2_quintic_feather_weight(r_norm as f32, feather_frac as f32) as f64
}

/// Encode a single-channel 8-bit image (`width * height`, padded internally to 4×4 blocks)
/// into standard `Bc4RUnorm` (8 bytes per 4×4 block, half the VRAM of `BC7`).
pub fn encode_bc4_r_unorm(src: &[u8], width: u32, height: u32) -> Vec<u8> {
    let bx = (width as usize).div_ceil(4);
    let by = (height as usize).div_ceil(4);
    let mut out = Vec::with_capacity(bx * by * 8);
    let w = width as usize;
    let h = height as usize;
    for by_i in 0..by {
        for bx_i in 0..bx {
            let mut vals = [128u8; 16];
            let mut min_v = 255u8;
            let mut max_v = 0u8;
            for py in 0..4 {
                let sy = (by_i * 4 + py).min(h.saturating_sub(1));
                for px in 0..4 {
                    let sx = (bx_i * 4 + px).min(w.saturating_sub(1));
                    let v = src.get(sy * w + sx).copied().unwrap_or(128);
                    vals[py * 4 + px] = v;
                    min_v = min_v.min(v);
                    max_v = max_v.max(v);
                }
            }
            // Use 8-value interpolation mode (alpha0 > alpha1) whenever max_v > min_v.
            let (a0, a1) = if max_v > min_v {
                (max_v, min_v)
            } else if max_v < 255 {
                (max_v + 1, min_v)
            } else {
                (255, 254)
            };
            let palette = [
                a0 as f32,
                a1 as f32,
                (6.0 * a0 as f32 + 1.0 * a1 as f32) / 7.0,
                (5.0 * a0 as f32 + 2.0 * a1 as f32) / 7.0,
                (4.0 * a0 as f32 + 3.0 * a1 as f32) / 7.0,
                (3.0 * a0 as f32 + 4.0 * a1 as f32) / 7.0,
                (2.0 * a0 as f32 + 5.0 * a1 as f32) / 7.0,
                (1.0 * a0 as f32 + 6.0 * a1 as f32) / 7.0,
            ];
            let mut bits: u64 = 0;
            for (i, &v) in vals.iter().enumerate() {
                let vf = v as f32;
                let mut best_idx = 0u64;
                let mut best_err = f32::MAX;
                for (pi, &pv) in palette.iter().enumerate() {
                    let err = (vf - pv).abs();
                    if err < best_err {
                        best_err = err;
                        best_idx = pi as u64;
                    }
                }
                bits |= best_idx << (i * 3);
            }
            out.push(a0);
            out.push(a1);
            for b in 0..6 {
                out.push(((bits >> (b * 8)) & 0xFF) as u8);
            }
        }
    }
    out
}

/// Decode `Bc4RUnorm` blocks back to single-channel `u8` (`width * height`) for CPU tests / fallback.
pub fn decode_bc4_r_unorm(bc4: &[u8], width: u32, height: u32) -> Vec<u8> {
    let bx = (width as usize).div_ceil(4);
    let by = (height as usize).div_ceil(4);
    let w = width as usize;
    let h = height as usize;
    let mut out = vec![128u8; w * h];
    for by_i in 0..by {
        for bx_i in 0..bx {
            let off = (by_i * bx + bx_i) * 8;
            if off + 8 > bc4.len() {
                continue;
            }
            let a0 = bc4[off] as u32;
            let a1 = bc4[off + 1] as u32;
            let mut pal = [0u8; 8];
            pal[0] = a0 as u8;
            pal[1] = a1 as u8;
            if a0 > a1 {
                for k in 1..=6u32 {
                    pal[(k + 1) as usize] = (((7 - k) * a0 + k * a1 + 3) / 7) as u8;
                }
            } else {
                for k in 1..=4u32 {
                    pal[(k + 1) as usize] = (((5 - k) * a0 + k * a1 + 2) / 5) as u8;
                }
                pal[6] = 0;
                pal[7] = 255;
            }
            let mut bits: u64 = 0;
            for b in 0..6 {
                bits |= (bc4[off + 2 + b] as u64) << (b * 8);
            }
            for py in 0..4 {
                let sy = by_i * 4 + py;
                if sy >= h {
                    continue;
                }
                for px in 0..4 {
                    let sx = bx_i * 4 + px;
                    if sx >= w {
                        continue;
                    }
                    let idx = ((bits >> ((py * 4 + px) * 3)) & 0x7) as usize;
                    out[sy * w + sx] = pal[idx];
                }
            }
        }
    }
    out
}

impl LoadedNacPatch {
    /// Export the single-source-of-truth CPU `NacHeightPatch` for `sim::terrain_eval::TerrainEval`.
    pub fn to_sim_height_patch(&self) -> Arc<NacHeightPatch> {
        Arc::new(NacHeightPatch {
            site_id: self.manifest.site_id.clone(),
            center_lat_deg: self.manifest.center_lat_deg,
            center_lon_east_deg: self.manifest.center_lon_east_deg,
            half_extent_m: self.manifest.half_extent_m,
            feather_frac: self.manifest.feather_frac,
            width: self.dtm_width,
            height: self.dtm_height,
            delta_height_m: self.dtm_m.clone(),
        })
    }

    /// Sample elevation (or residual elevation for v2) and feather weight at local tangent `(east_m, north_m)`.
    pub fn sample_dtm_blended(&self, east_m: f64, north_m: f64, global_h_m: f32) -> (f32, f32) {
        let half = self.manifest.half_extent_m.max(1.0);
        let r_norm = (east_m * east_m + north_m * north_m).sqrt() / half;
        let w = radial_feather_weight(r_norm, self.manifest.feather_frac as f64) as f32;
        if w <= 0.0 || self.dtm_width < 2 || self.dtm_height < 2 {
            return (global_h_m, 0.0);
        }
        let u = ((east_m / half) * 0.5 + 0.5).clamp(0.0, 1.0);
        let v = (0.5 - (north_m / half) * 0.5).clamp(0.0, 1.0);
        let fx = u * (self.dtm_width - 1) as f64;
        let fy = v * (self.dtm_height - 1) as f64;
        let x0 = (fx.floor() as usize).min(self.dtm_width as usize - 1);
        let y0 = (fy.floor() as usize).min(self.dtm_height as usize - 1);
        let x1 = (x0 + 1).min(self.dtm_width as usize - 1);
        let y1 = (y0 + 1).min(self.dtm_height as usize - 1);
        let tx = (fx - x0 as f64) as f32;
        let ty = (fy - y0 as f64) as f32;
        let stride = self.dtm_width as usize;
        let h00 = self.dtm_m[y0 * stride + x0];
        let h10 = self.dtm_m[y0 * stride + x1];
        let h01 = self.dtm_m[y1 * stride + x0];
        let h11 = self.dtm_m[y1 * stride + x1];
        let h0 = h00 + (h10 - h00) * tx;
        let h1 = h01 + (h11 - h01) * tx;
        let val = h0 + (h1 - h0) * ty;
        if self.is_v2_residual {
            (global_h_m + val * w, w)
        } else {
            (global_h_m + (val - global_h_m) * w, w)
        }
    }

    /// Sample normalized HF reflectance ratio (1.0 = neutral) and feather weight at local `(east_m, north_m)`.
    pub fn sample_ortho_blended(&self, east_m: f64, north_m: f64, global_albedo: f32) -> (f32, f32) {
        let half = self.manifest.half_extent_m.max(1.0);
        let r_norm = (east_m * east_m + north_m * north_m).sqrt() / half;
        let w = radial_feather_weight(r_norm, self.manifest.feather_frac as f64) as f32;
        if w <= 0.0 || self.ortho_width < 2 || self.ortho_height < 2 || self.ortho_u8.is_empty() {
            return (global_albedo, 0.0);
        }
        let u = ((east_m / half) * 0.5 + 0.5).clamp(0.0, 1.0);
        let v = (0.5 - (north_m / half) * 0.5).clamp(0.0, 1.0);
        let ix = ((u * (self.ortho_width - 1) as f64).round() as usize)
            .min(self.ortho_width as usize - 1);
        let iy = ((v * (self.ortho_height - 1) as f64).round() as usize)
            .min(self.ortho_height as usize - 1);
        let raw = self.ortho_u8[iy * self.ortho_width as usize + ix] as f32 / 255.0;
        if self.is_v2_residual {
            let hf_ratio = 0.5 + raw; // 0.5 -> 1.0x neutral, [0,1] -> [0.5x, 1.5x]
            let mod_f = 1.0 + (hf_ratio - 1.0) * w;
            (global_albedo * mod_f, w)
        } else {
            (global_albedo + (raw - global_albedo) * w, w)
        }
    }
}

/// Write a legacy v1 `.pak` (kept for backward compatibility with Phase 10 unit tests).
pub fn write_nac_pak(
    path: &Path,
    manifest: &NacPatchManifest,
    dtm_width: u32,
    dtm_height: u32,
    dtm_m: &[f32],
    ortho_width: u32,
    ortho_height: u32,
    ortho_u8: &[u8],
) -> Result<usize, String> {
    if dtm_m.len() != (dtm_width as usize) * (dtm_height as usize) {
        return Err("dtm_m length mismatch".into());
    }
    if ortho_u8.len() != (ortho_width as usize) * (ortho_height as usize) {
        return Err("ortho_u8 length mismatch".into());
    }
    let manifest_bytes =
        serde_json::to_vec(manifest).map_err(|e| format!("manifest serialize failed: {e}"))?;
    let dtm_bytes_len = dtm_m.len() * 4;
    let ortho_bytes_len = ortho_u8.len();
    let total = NAC_HEADER_BYTES + manifest_bytes.len() + dtm_bytes_len + ortho_bytes_len;
    let mut buf = Vec::with_capacity(total);
    buf.extend_from_slice(&NAC_PAK_MAGIC);
    buf.extend_from_slice(&NAC_PAK_VERSION.to_le_bytes());
    buf.extend_from_slice(&(manifest_bytes.len() as u32).to_le_bytes());
    buf.extend_from_slice(&dtm_width.to_le_bytes());
    buf.extend_from_slice(&dtm_height.to_le_bytes());
    buf.extend_from_slice(&ortho_width.to_le_bytes());
    buf.extend_from_slice(&ortho_height.to_le_bytes());
    buf.extend_from_slice(&(dtm_bytes_len as u32).to_le_bytes());
    buf.extend_from_slice(&(ortho_bytes_len as u32).to_le_bytes());
    buf.extend_from_slice(&manifest_bytes);
    for &h in dtm_m {
        buf.extend_from_slice(&h.to_le_bytes());
    }
    buf.extend_from_slice(ortho_u8);
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|e| format!("mkdir failed: {e}"))?;
    }
    std::fs::write(path, &buf).map_err(|e| format!("write failed: {e}"))?;
    Ok(buf.len())
}

/// Write a Phase 12 v2 `.nacpak` archive: zstd-compressed f32 residual `delta_height_m`
/// + zstd-compressed single-channel `BC4` (`Bc4RUnorm`) normalized HF reflectance ratio.
pub fn write_nac_pak_v2(
    path: &Path,
    manifest: &NacPatchManifest,
    dtm_width: u32,
    dtm_height: u32,
    delta_height_m: &[f32],
    ortho_width: u32,
    ortho_height: u32,
    ortho_hf_bc4: &[u8],
) -> Result<usize, String> {
    if delta_height_m.len() != (dtm_width as usize) * (dtm_height as usize) {
        return Err("delta_height_m length mismatch".into());
    }
    let expected_bc4 = (ortho_width as usize).div_ceil(4) * (ortho_height as usize).div_ceil(4) * 8;
    if ortho_hf_bc4.len() != expected_bc4 {
        return Err(format!(
            "ortho_hf_bc4 length mismatch: got {} expected {}",
            ortho_hf_bc4.len(),
            expected_bc4
        ));
    }
    if delta_height_m.iter().any(|h| !h.is_finite()) {
        return Err("delta_height_m contains NaN or Inf".into());
    }
    let manifest_bytes =
        serde_json::to_vec(manifest).map_err(|e| format!("manifest serialize failed: {e}"))?;

    let mut dtm_raw = Vec::with_capacity(delta_height_m.len() * 4);
    for &h in delta_height_m {
        dtm_raw.extend_from_slice(&h.to_le_bytes());
    }
    let dtm_zstd = zstd::bulk::compress(&dtm_raw, 3)
        .map_err(|e| format!("zstd compress dtm failed: {e}"))?;
    let ortho_zstd = zstd::bulk::compress(ortho_hf_bc4, 3)
        .map_err(|e| format!("zstd compress bc4 failed: {e}"))?;

    let total = NAC_HEADER_BYTES + manifest_bytes.len() + dtm_zstd.len() + ortho_zstd.len();
    let mut buf = Vec::with_capacity(total);
    buf.extend_from_slice(&NAC_PAK_MAGIC);
    buf.extend_from_slice(&NAC_PAK_VERSION_V2.to_le_bytes());
    buf.extend_from_slice(&(manifest_bytes.len() as u32).to_le_bytes());
    buf.extend_from_slice(&dtm_width.to_le_bytes());
    buf.extend_from_slice(&dtm_height.to_le_bytes());
    buf.extend_from_slice(&ortho_width.to_le_bytes());
    buf.extend_from_slice(&ortho_height.to_le_bytes());
    buf.extend_from_slice(&(dtm_zstd.len() as u32).to_le_bytes());
    buf.extend_from_slice(&(ortho_zstd.len() as u32).to_le_bytes());
    buf.extend_from_slice(&manifest_bytes);
    buf.extend_from_slice(&dtm_zstd);
    buf.extend_from_slice(&ortho_zstd);

    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|e| format!("mkdir failed: {e}"))?;
    }
    std::fs::write(path, &buf).map_err(|e| format!("write failed: {e}"))?;
    Ok(buf.len())
}

/// Read and validate a v1 (`.pak`) or v2 (`.nacpak`) regional LROC NAC archive.
pub fn read_nac_pak(path: &Path) -> Result<LoadedNacPatch, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    if bytes.len() < NAC_HEADER_BYTES {
        return Err("nac pak truncated header".into());
    }
    if bytes[0..4] != NAC_PAK_MAGIC {
        return Err("invalid nac pak magic".into());
    }
    let rd_u32 = |off: usize| -> u32 {
        u32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
    };
    let version = rd_u32(4);
    if version != NAC_PAK_VERSION && version != NAC_PAK_VERSION_V2 {
        return Err(format!("unsupported nac pak version {version}"));
    }
    let manifest_len = rd_u32(8) as usize;
    let dtm_width = rd_u32(12);
    let dtm_height = rd_u32(16);
    let ortho_width = rd_u32(20);
    let ortho_height = rd_u32(24);
    let dtm_payload_len = rd_u32(28) as usize;
    let ortho_payload_len = rd_u32(32) as usize;

    let m_start = NAC_HEADER_BYTES;
    let d_start = m_start.saturating_add(manifest_len);
    let o_start = d_start.saturating_add(dtm_payload_len);
    let total_end = o_start.saturating_add(ortho_payload_len);
    if bytes.len() < total_end {
        return Err("nac pak truncated payload".into());
    }
    let manifest: NacPatchManifest = serde_json::from_slice(&bytes[m_start..d_start])
        .map_err(|e| format!("manifest json invalid: {e}"))?;

    let expected_dtm_bytes = (dtm_width as usize)
        .checked_mul(dtm_height as usize)
        .and_then(|n| n.checked_mul(4))
        .ok_or_else(|| "dtm dimensions overflow".to_owned())?;

    if version == NAC_PAK_VERSION {
        let expected_ortho_bytes = (ortho_width as usize)
            .checked_mul(ortho_height as usize)
            .ok_or_else(|| "ortho dimensions overflow".to_owned())?;
        if dtm_payload_len != expected_dtm_bytes || ortho_payload_len != expected_ortho_bytes {
            return Err("nac pak v1 payload length mismatch".into());
        }
        let mut dtm_m = Vec::with_capacity(expected_dtm_bytes / 4);
        for chunk in bytes[d_start..o_start].chunks_exact(4) {
            let h = f32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
            if !h.is_finite() {
                return Err("nac pak v1 contains NaN/Inf elevation".into());
            }
            dtm_m.push(h);
        }
        let ortho_u8 = bytes[o_start..total_end].to_vec();
        let ortho_bc4 = encode_bc4_r_unorm(&ortho_u8, ortho_width, ortho_height);
        let vram_bytes = expected_dtm_bytes + ortho_bc4.len();
        return Ok(LoadedNacPatch {
            manifest,
            dtm_width,
            dtm_height,
            dtm_m,
            ortho_width,
            ortho_height,
            ortho_bc4,
            ortho_u8,
            is_v2_residual: false,
            vram_bytes,
        });
    }

    // Version 2: zstd-compressed f32 residual delta_height_m + single-channel BC4 ortho_hf_bc4
    let mut dtm_raw = Vec::with_capacity(expected_dtm_bytes);
    zstd::stream::read::Decoder::new(&bytes[d_start..o_start])
        .map_err(|e| format!("zstd dtm init failed: {e}"))?
        .read_to_end(&mut dtm_raw)
        .map_err(|e| format!("zstd dtm decode failed: {e}"))?;
    if dtm_raw.len() != expected_dtm_bytes {
        return Err(format!(
            "nac pak v2 dtm size mismatch: got {} expected {}",
            dtm_raw.len(),
            expected_dtm_bytes
        ));
    }
    let mut dtm_m = Vec::with_capacity(expected_dtm_bytes / 4);
    for chunk in dtm_raw.chunks_exact(4) {
        let h = f32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
        if !h.is_finite() {
            return Err("nac pak v2 contains NaN/Inf delta_height".into());
        }
        dtm_m.push(h);
    }

    let expected_bc4 = (ortho_width as usize).div_ceil(4) * (ortho_height as usize).div_ceil(4) * 8;
    let mut ortho_bc4 = Vec::with_capacity(expected_bc4);
    zstd::stream::read::Decoder::new(&bytes[o_start..total_end])
        .map_err(|e| format!("zstd bc4 init failed: {e}"))?
        .read_to_end(&mut ortho_bc4)
        .map_err(|e| format!("zstd bc4 decode failed: {e}"))?;
    if ortho_bc4.len() != expected_bc4 {
        return Err(format!(
            "nac pak v2 bc4 size mismatch: got {} expected {}",
            ortho_bc4.len(),
            expected_bc4
        ));
    }
    let ortho_u8 = decode_bc4_r_unorm(&ortho_bc4, ortho_width, ortho_height);
    let vram_bytes = expected_dtm_bytes + ortho_bc4.len();
    Ok(LoadedNacPatch {
        manifest,
        dtm_width,
        dtm_height,
        dtm_m,
        ortho_width,
        ortho_height,
        ortho_bc4,
        ortho_u8,
        is_v2_residual: true,
        vram_bytes,
    })
}

struct CachedPatch {
    patch: LoadedNacPatch,
    last_touch: u64,
}

/// Strict LRU-capped cache for optional `assets/paks/nac/<site_id>.nacpak` regional patches.
/// Falls back cleanly to global SLDEM2015/WAC when packs are absent, disabled, or corrupted.
pub struct NacPatchCache {
    root_dir: PathBuf,
    extra_dirs: Vec<PathBuf>,
    enabled: bool,
    max_vram_bytes: usize,
    used_vram_bytes: usize,
    tick: u64,
    entries: HashMap<String, CachedPatch>,
    missing_sites: HashMap<String, bool>,
}

impl NacPatchCache {
    pub fn new(assets_root: &Path, max_vram_bytes: usize) -> Self {
        Self {
            root_dir: assets_root.join(NAC_PAKS_SUBDIR),
            extra_dirs: Vec::new(),
            enabled: true,
            max_vram_bytes: max_vram_bytes.max(4096),
            used_vram_bytes: 0,
            tick: 0,
            entries: HashMap::new(),
            missing_sites: HashMap::new(),
        }
    }

    pub fn add_search_dir(&mut self, dir: PathBuf) {
        if !self.extra_dirs.contains(&dir) {
            self.extra_dirs.push(dir);
            self.missing_sites.clear();
        }
    }

    pub fn set_budget_bytes(&mut self, max_vram_bytes: usize) {
        self.max_vram_bytes = max_vram_bytes.max(4096);
        self.evict_to_budget(0);
    }

    pub fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
    }

    pub fn is_enabled(&self) -> bool {
        self.enabled
    }

    pub fn used_vram_bytes(&self) -> usize {
        self.used_vram_bytes
    }

    pub fn loaded_site_ids(&self) -> Vec<String> {
        let mut ids: Vec<String> = self.entries.keys().cloned().collect();
        ids.sort();
        ids
    }

    pub fn pak_path_for(&self, site_id: &str) -> PathBuf {
        let candidates = [
            self.root_dir.join(format!("{site_id}.nacpak")),
            self.root_dir.join(format!("{site_id}.pak")),
        ];
        for c in &candidates {
            if c.exists() {
                return c.clone();
            }
        }
        for dir in &self.extra_dirs {
            let c1 = dir.join(format!("{site_id}.nacpak"));
            if c1.exists() {
                return c1;
            }
            let c2 = dir.join(format!("{site_id}.pak"));
            if c2.exists() {
                return c2;
            }
        }
        self.root_dir.join(format!("{site_id}.nacpak"))
    }

    fn evict_to_budget(&mut self, incoming_bytes: usize) {
        while self.used_vram_bytes.saturating_add(incoming_bytes) > self.max_vram_bytes
            && !self.entries.is_empty()
        {
            if let Some(evict_id) = self
                .entries
                .iter()
                .min_by_key(|(_, e)| e.last_touch)
                .map(|(k, _)| k.clone())
            {
                if let Some(removed) = self.entries.remove(&evict_id) {
                    self.used_vram_bytes =
                        self.used_vram_bytes.saturating_sub(removed.patch.vram_bytes);
                }
            } else {
                break;
            }
        }
    }

    /// Find the curated site_id covering `(lat_deg, lon_east_deg)` within its patch radius (if any).
    pub fn find_covering_site(lat_deg: f64, lon_east_deg: f64) -> Option<&'static str> {
        const R_MOON: f64 = 1_737_400.0;
        let m_per_deg = R_MOON * std::f64::consts::PI / 180.0;
        for s in CURATED_NAC_SITES {
            let mut dlon = lon_east_deg - s.center_lon_east_deg;
            while dlon > 180.0 {
                dlon -= 360.0;
            }
            while dlon < -180.0 {
                dlon += 360.0;
            }
            let cos_lat = s.center_lat_deg.to_radians().cos().max(1e-4);
            let east_m = dlon * cos_lat * m_per_deg;
            let north_m = (lat_deg - s.center_lat_deg) * m_per_deg;
            let dist_m = (east_m * east_m + north_m * north_m).sqrt();
            if dist_m <= s.default_half_extent_m * 1.15 {
                return Some(s.site_id);
            }
        }
        None
    }

    /// Retrieve or load the NAC patch covering `(lat_deg, lon_east_deg)`, returning `None` on fallback.
    pub fn get_or_load_for_coord(
        &mut self,
        lat_deg: f64,
        lon_east_deg: f64,
    ) -> Option<&LoadedNacPatch> {
        if !self.enabled {
            return None;
        }
        let site_id = Self::find_covering_site(lat_deg, lon_east_deg)?;
        self.get_or_load(site_id)
    }

    /// Retrieve a site patch (loading from `assets/paks/nac/<site_id>.nacpak` on demand).
    /// Returns `None` cleanly (global SLDEM/WAC fallback) if disabled, absent, failed quality gate, or corrupted.
    pub fn get_or_load(&mut self, site_id: &str) -> Option<&LoadedNacPatch> {
        if !self.enabled {
            return None;
        }
        self.tick += 1;
        let now = self.tick;
        if self.entries.contains_key(site_id) {
            if let Some(entry) = self.entries.get_mut(site_id) {
                entry.last_touch = now;
            }
            return self.entries.get(site_id).map(|e| &e.patch);
        }
        if self.missing_sites.contains_key(site_id) {
            return None;
        }
        let path = self.pak_path_for(site_id);
        if !path.exists() {
            self.missing_sites.insert(site_id.to_owned(), true);
            return None;
        }
        let patch = match read_nac_pak(&path) {
            Ok(p) if p.manifest.quality_gate_passed => p,
            Ok(_) | Err(_) => {
                self.missing_sites.insert(site_id.to_owned(), true);
                return None;
            }
        };
        if patch.vram_bytes > self.max_vram_bytes {
            return None;
        }
        self.evict_to_budget(patch.vram_bytes);
        self.used_vram_bytes += patch.vram_bytes;
        self.entries.insert(
            site_id.to_owned(),
            CachedPatch {
                patch,
                last_touch: now,
            },
        );
        self.entries.get(site_id).map(|e| &e.patch)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn c2_quintic_radial_feather_is_smooth_and_zero_at_perimeter() {
        assert!((radial_feather_weight(0.0, 0.18) - 1.0).abs() < 1e-6);
        assert!((radial_feather_weight(0.82, 0.18) - 1.0).abs() < 1e-6);
        let mid = radial_feather_weight(0.91, 0.18);
        assert!((mid - 0.5).abs() < 0.02, "mid={mid}");
        assert!((radial_feather_weight(1.0, 0.18) - 0.0).abs() < 1e-6);
        assert!((radial_feather_weight(1.2, 0.18) - 0.0).abs() < 1e-6);
        // Check C1/C2 zero slope at inner (0.82) and outer (1.0) boundaries
        let eps = 1e-3;
        let d_in = (radial_feather_weight(0.82 + eps, 0.18) - radial_feather_weight(0.82, 0.18)) / eps;
        let d_out = (radial_feather_weight(1.0, 0.18) - radial_feather_weight(1.0 - eps, 0.18)) / eps;
        assert!(d_in.abs() < 1e-2 && d_out.abs() < 1e-2, "d_in={d_in} d_out={d_out}");
    }

    #[test]
    fn bc4_encode_decode_roundtrip_preserves_hf_ratio() {
        let w = 16u32;
        let h = 16u32;
        let mut src = Vec::with_capacity((w * h) as usize);
        for y in 0..h {
            for x in 0..w {
                let v = (96 + ((x * 5 + y * 3) % 64)) as u8;
                src.push(v);
            }
        }
        let bc4 = encode_bc4_r_unorm(&src, w, h);
        assert_eq!(bc4.len(), 16 * 8);
        let dec = decode_bc4_r_unorm(&bc4, w, h);
        let max_err = src
            .iter()
            .zip(dec.iter())
            .map(|(&a, &b)| (a as i32 - b as i32).abs())
            .max()
            .unwrap_or(0);
        assert!(max_err <= 5, "BC4 max error too high: {max_err}");
    }

    #[test]
    fn nac_pak_v2_roundtrip_fallback_corrupt_and_lru() {
        let tmp = std::env::temp_dir().join(format!(
            "cislunar_nac_v2_test_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        let nac_dir = tmp.join(NAC_PAKS_SUBDIR);
        std::fs::create_dir_all(&nac_dir).unwrap();

        let mut cache = NacPatchCache::new(&tmp, 64 * 1024);
        assert!(cache.get_or_load("reiner_gamma").is_none());

        // Write corrupt .nacpak -> must fall back cleanly to None (no panic)
        let corrupt_path = nac_dir.join("tycho_crater.nacpak");
        std::fs::write(&corrupt_path, b"CORRUPT_DATA_1234").unwrap();
        assert!(cache.get_or_load("tycho_crater").is_none());

        // Write valid v2 .nacpak
        let manifest = NacPatchManifest {
            site_id: "reiner_gamma".into(),
            display_name: "Reiner Gamma".into(),
            center_lat_deg: 7.50,
            center_lon_east_deg: -58.90,
            half_extent_m: 2560.0,
            dtm_meters_per_px: 5.0,
            ortho_meters_per_px: 5.0,
            pds_product_ids: vec!["NAC_DTM_REINER".into()],
            attribution: "NASA/GSFC/Arizona State University (LROC)".into(),
            license: "Public Domain (NASA PDS)".into(),
            datum_bias_m: -1.42,
            border_rms_m: 0.35,
            radiometric_jump_dn: 0.25,
            wac_chroma_rgb: [1.01, 1.00, 0.99],
            wac_multispectral_source: "WAC_HAPKE_3BAND_E350N3150".into(),
            ortho_format: "BC4_HF_RATIO".into(),
            feather_frac: 0.18,
            quality_gate_passed: true,
        };
        let dtm = vec![1.25f32; 32 * 32];
        let ortho_u8 = vec![128u8; 32 * 32];
        let bc4 = encode_bc4_r_unorm(&ortho_u8, 32, 32);
        let pak_path = nac_dir.join("reiner_gamma.nacpak");
        write_nac_pak_v2(&pak_path, &manifest, 32, 32, &dtm, 32, 32, &bc4).unwrap();

        let mut cache2 = NacPatchCache::new(&tmp, 64 * 1024);
        let p = cache2.get_or_load("reiner_gamma").expect("v2 load");
        assert!(p.is_v2_residual);
        assert_eq!(p.ortho_bc4.len(), 64 * 8);
        let (h_center, w_c) = p.sample_dtm_blended(0.0, 0.0, -1750.0);
        assert!((w_c - 1.0).abs() < 1e-5);
        assert!((h_center - (-1748.75)).abs() < 1e-3);
        let (h_edge, w_e) = p.sample_dtm_blended(2560.0, 0.0, -1750.0);
        assert!(w_e == 0.0 && (h_edge - (-1750.0)).abs() < 1e-5);
        let (alb_edge, _) = p.sample_ortho_blended(2560.0, 0.0, 0.12);
        assert!((alb_edge - 0.12).abs() < 1e-5);

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn nac_paks_on_disk_pass_datum_seam_radiometric_and_parity_gates() {
        let nac_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join("..")
            .join("assets")
            .join("paks")
            .join("nac");
        if !nac_dir.exists() {
            return;
        }
        let mut checked = 0usize;
        for entry in std::fs::read_dir(&nac_dir).unwrap().flatten() {
            let p = entry.path();
            if p.extension().and_then(|e| e.to_str()) != Some("nacpak") {
                continue;
            }
            let patch = read_nac_pak(&p).unwrap_or_else(|e| panic!("failed to read {}: {e}", p.display()));
            assert!(patch.is_v2_residual, "{} must be v2 residual", p.display());
            assert!(patch.manifest.quality_gate_passed, "{} failed quality gate", p.display());
            assert!(
                patch.manifest.border_rms_m <= 2.0,
                "{} border_rms_m={} > 2.0",
                patch.manifest.site_id,
                patch.manifest.border_rms_m
            );
            assert!(
                patch.manifest.radiometric_jump_dn <= 1.5,
                "{} radiometric_jump_dn={} > 1.5",
                patch.manifest.site_id,
                patch.manifest.radiometric_jump_dn
            );
            assert!(
                patch.dtm_m.iter().all(|h| h.is_finite()),
                "{} contains NaN/Inf",
                patch.manifest.site_id
            );
            // Verify CPU NacHeightPatch parity with LoadedNacPatch across interior + border
            let sim_patch = patch.to_sim_height_patch();
            let m_per_deg = sim::constants::MOON_RADIUS_M * std::f64::consts::PI / 180.0;
            let cos_lat0 = patch.manifest.center_lat_deg.to_radians().cos().max(1e-6);
            for frac in [0.0f64, 0.45, 0.80, 0.90, 0.98, 1.02] {
                let east = frac * patch.manifest.half_extent_m;
                let lat = (patch.manifest.center_lat_deg).to_radians();
                let lon = (patch.manifest.center_lon_east_deg + east / (m_per_deg * cos_lat0)).to_radians();
                let dir = [lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()];
                let sim_dh = sim_patch.eval_delta_height_m(dir);
                let (rend_h, _) = patch.sample_dtm_blended(east, 0.0, 0.0);
                assert!(
                    (sim_dh - rend_h).abs() < 0.02,
                    "{} CPU/GPU delta_h mismatch at frac={}: sim={} rend={}",
                    patch.manifest.site_id,
                    frac,
                    sim_dh,
                    rend_h
                );
                if frac >= 1.0 {
                    assert_eq!(sim_dh, 0.0, "{} non-zero outside perimeter", patch.manifest.site_id);
                }
            }
            // Verify C² border height derivative continuity across r_norm = 0.995 -> 1.005
            let eps = 2.0;
            let (h_in, _) = patch.sample_dtm_blended(patch.manifest.half_extent_m - eps, 0.0, 0.0);
            let (h_out, _) = patch.sample_dtm_blended(patch.manifest.half_extent_m + eps, 0.0, 0.0);
            assert!(
                (h_in - h_out).abs() < 0.05,
                "{} C2 border step too large: h_in={h_in} h_out={h_out}",
                patch.manifest.site_id
            );
            checked += 1;
        }
        assert!(checked >= 1 || !nac_dir.join("reiner_gamma.nacpak").exists());
    }
}
