//! Phase 10 (Track 4) — Optional 0.5–2 m/px LROC NAC Regional DEM + Orthoimagery Patches.
//!
//! Loads optional site-specific LROC NAC orthoimagery + 2–5 m DTM patches packed in
//! `assets/paks/nac/<site_id>.pak` strictly around curated landing zones:
//!   - `reiner_gamma` (Reiner Gamma, 7.50° N, -58.90° E, 2.0 m/px)
//!   - `nobile_rim` (Nobile Crater Rim, -85.20° N, 31.00° E, 1.0 m/px)
//!   - `malapert_massif` (Malapert Massif, -84.90° N, 12.90° E, 1.0 m/px)
//!   - `shackleton_rim` (Shackleton Rim, -89.67° N, 129.20° E, 0.5 m/px)
//!
//! Container format (`LNAC` v1):
//! - Header (36 bytes LE):
//!   - `magic: [u8; 4]` = `b"LNAC"`
//!   - `version: u32` = `1`
//!   - `manifest_len: u32`
//!   - `dtm_width: u32`, `dtm_height: u32`
//!   - `ortho_width: u32`, `ortho_height: u32`
//!   - `dtm_zstd_len: u32`, `ortho_zstd_len: u32`
//! - JSON `NacPatchManifest` (`manifest_len` bytes)
//! - Zstd-compressed `f32` LE DTM elevation grid (`dtm_width * dtm_height * 4` raw bytes)
//! - Zstd-compressed `u8` grayscale orthoimagery grid (`ortho_width * ortho_height` raw bytes)
//!
//! Blending uses C² quintic radial feathering into global SLDEM2015/WAC so there is zero
//! hard seam step at the patch perimeter, and `NacPatchCache` enforces a strict LRU VRAM/RAM
//! budget with clean fallback when site packs are not installed.

use std::collections::HashMap;
use std::fs;
use std::io::{self, Write};
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::moon_globe::MOON_RADIUS_M;

pub const NAC_PAK_MAGIC: [u8; 4] = *b"LNAC";
pub const NAC_PAK_VERSION: u32 = 1;
pub const NAC_HEADER_BYTES: usize = 36;
pub const DEFAULT_NAC_CACHE_BUDGET_BYTES: usize = 64 * 1024 * 1024; // 64 MiB LRU cap
pub const NAC_PAKS_SUBDIR: &str = "paks/nac";

#[derive(Clone, Debug, PartialEq)]
pub struct CuratedNacSite {
    pub site_id: &'static str,
    pub display_name: &'static str,
    pub center_lat_deg: f64,
    pub center_lon_east_deg: f64,
    pub nominal_ortho_m_per_px: f32,
    pub nominal_dtm_m_per_px: f32,
}

pub const CURATED_NAC_SITES: &[CuratedNacSite] = &[
    CuratedNacSite {
        site_id: "reiner_gamma",
        display_name: "Reiner Gamma",
        center_lat_deg: 7.50,
        center_lon_east_deg: -58.90,
        nominal_ortho_m_per_px: 2.0,
        nominal_dtm_m_per_px: 2.0,
    },
    CuratedNacSite {
        site_id: "nobile_rim",
        display_name: "Nobile Crater Rim",
        center_lat_deg: -85.20,
        center_lon_east_deg: 31.00,
        nominal_ortho_m_per_px: 1.0,
        nominal_dtm_m_per_px: 3.0,
    },
    CuratedNacSite {
        site_id: "malapert_massif",
        display_name: "Malapert Massif",
        center_lat_deg: -84.90,
        center_lon_east_deg: 12.90,
        nominal_ortho_m_per_px: 1.0,
        nominal_dtm_m_per_px: 3.0,
    },
    CuratedNacSite {
        site_id: "shackleton_rim",
        display_name: "Shackleton Rim",
        center_lat_deg: -89.67,
        center_lon_east_deg: 129.20,
        nominal_ortho_m_per_px: 0.5,
        nominal_dtm_m_per_px: 2.0,
    },
];

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct NacPatchManifest {
    pub site_id: String,
    pub display_name: String,
    pub center_lat_deg: f64,
    pub center_lon_east_deg: f64,
    pub radius_m: f64,
    pub feather_fraction: f64,
    pub dtm_resolution_m: f32,
    pub ortho_resolution_m: f32,
    pub elevation_min_m: f32,
    pub elevation_max_m: f32,
    pub pds_product_ids: Vec<String>,
    pub credit: String,
    pub license: String,
}

#[derive(Clone, Debug)]
pub struct LoadedNacPatch {
    pub manifest: NacPatchManifest,
    pub dtm_width: u32,
    pub dtm_height: u32,
    pub dtm_m: Vec<f32>,
    pub ortho_width: u32,
    pub ortho_height: u32,
    pub ortho_u8: Vec<u8>,
    pub vram_bytes: usize,
}

/// C² quintic smooth radial feather weight:
/// - `r_norm <= 1.0 - feather_frac` => 1.0 (full NAC detail)
/// - `r_norm >= 1.0` => 0.0 (full global SLDEM2015/WAC)
/// - smooth C² transition across the perimeter band with zero hard edge step.
#[inline]
pub fn radial_feather_weight(r_norm: f64, feather_frac: f64) -> f64 {
    let f = feather_frac.clamp(0.05, 0.95);
    let inner = 1.0 - f;
    if r_norm <= inner {
        return 1.0;
    }
    if r_norm >= 1.0 {
        return 0.0;
    }
    let t = ((r_norm - inner) / f).clamp(0.0, 1.0);
    // Quintic smoothstep: 1 - (6 t^5 - 15 t^4 + 10 t^3)
    1.0 - (t * t * t * (t * (t * 6.0 - 15.0) + 10.0))
}

impl LoadedNacPatch {
    /// Local East/North offset in metres from patch center.
    pub fn local_en_m(&self, lat_deg: f64, lon_east_deg: f64) -> (f64, f64) {
        let dlat = (lat_deg - self.manifest.center_lat_deg).to_radians();
        let mut dlon_deg = lon_east_deg - self.manifest.center_lon_east_deg;
        if dlon_deg > 180.0 {
            dlon_deg -= 360.0;
        } else if dlon_deg < -180.0 {
            dlon_deg += 360.0;
        }
        let dlon = dlon_deg.to_radians();
        let cos_lat = self.manifest.center_lat_deg.to_radians().cos().abs().max(1e-4);
        let north_m = dlat * MOON_RADIUS_M;
        let east_m = dlon * MOON_RADIUS_M * cos_lat;
        (east_m, north_m)
    }

    fn bilinear_f32(grid: &[f32], w: u32, h: u32, u: f64, v: f64) -> f32 {
        let fx = (u.clamp(0.0, 1.0) * (w.saturating_sub(1)) as f64).clamp(0.0, (w - 1) as f64);
        let fy = (v.clamp(0.0, 1.0) * (h.saturating_sub(1)) as f64).clamp(0.0, (h - 1) as f64);
        let x0 = fx.floor() as usize;
        let y0 = fy.floor() as usize;
        let x1 = (x0 + 1).min(w as usize - 1);
        let y1 = (y0 + 1).min(h as usize - 1);
        let tx = (fx - x0 as f64) as f32;
        let ty = (fy - y0 as f64) as f32;
        let wu = w as usize;
        let v00 = grid[y0 * wu + x0];
        let v10 = grid[y0 * wu + x1];
        let v01 = grid[y1 * wu + x0];
        let v11 = grid[y1 * wu + x1];
        let a = v00 + (v10 - v00) * tx;
        let b = v01 + (v11 - v01) * tx;
        a + (b - a) * ty
    }

    fn bilinear_u8(grid: &[u8], w: u32, h: u32, u: f64, v: f64) -> f32 {
        let fx = (u.clamp(0.0, 1.0) * (w.saturating_sub(1)) as f64).clamp(0.0, (w - 1) as f64);
        let fy = (v.clamp(0.0, 1.0) * (h.saturating_sub(1)) as f64).clamp(0.0, (h - 1) as f64);
        let x0 = fx.floor() as usize;
        let y0 = fy.floor() as usize;
        let x1 = (x0 + 1).min(w as usize - 1);
        let y1 = (y0 + 1).min(h as usize - 1);
        let tx = (fx - x0 as f64) as f32;
        let ty = (fy - y0 as f64) as f32;
        let wu = w as usize;
        let v00 = grid[y0 * wu + x0] as f32 / 255.0;
        let v10 = grid[y0 * wu + x1] as f32 / 255.0;
        let v01 = grid[y1 * wu + x0] as f32 / 255.0;
        let v11 = grid[y1 * wu + x1] as f32 / 255.0;
        let a = v00 + (v10 - v00) * tx;
        let b = v01 + (v11 - v01) * tx;
        a + (b - a) * ty
    }

    /// Sample smoothly radial-feathered elevation (metres) blended into global SLDEM2015 height.
    pub fn sample_blended_elevation(&self, lat_deg: f64, lon_east_deg: f64, global_elev_m: f32) -> f32 {
        let r_max = self.manifest.radius_m.max(1.0);
        let (e, n) = self.local_en_m(lat_deg, lon_east_deg);
        let r_norm = (e * e + n * n).sqrt() / r_max;
        let w = radial_feather_weight(r_norm, self.manifest.feather_fraction) as f32;
        if w <= 0.0 || self.dtm_width == 0 || self.dtm_height == 0 {
            return global_elev_m;
        }
        let u = (e / (2.0 * r_max) + 0.5).clamp(0.0, 1.0);
        let v = (0.5 - n / (2.0 * r_max)).clamp(0.0, 1.0);
        let nac_h = Self::bilinear_f32(&self.dtm_m, self.dtm_width, self.dtm_height, u, v);
        global_elev_m + (nac_h - global_elev_m) * w
    }

    /// Sample smoothly radial-feathered albedo [0..1] blended into global WAC albedo.
    pub fn sample_blended_albedo(&self, lat_deg: f64, lon_east_deg: f64, global_albedo: f32) -> f32 {
        let r_max = self.manifest.radius_m.max(1.0);
        let (e, n) = self.local_en_m(lat_deg, lon_east_deg);
        let r_norm = (e * e + n * n).sqrt() / r_max;
        let w = radial_feather_weight(r_norm, self.manifest.feather_fraction) as f32;
        if w <= 0.0 || self.ortho_width == 0 || self.ortho_height == 0 {
            return global_albedo;
        }
        let u = (e / (2.0 * r_max) + 0.5).clamp(0.0, 1.0);
        let v = (0.5 - n / (2.0 * r_max)).clamp(0.0, 1.0);
        let nac_a = Self::bilinear_u8(&self.ortho_u8, self.ortho_width, self.ortho_height, u, v);
        global_albedo + (nac_a - global_albedo) * w
    }
}

/// Write a compressed `LNAC` v1 regional patch `.pak` file.
pub fn write_nac_pak(
    path: &Path,
    manifest: &NacPatchManifest,
    dtm_width: u32,
    dtm_height: u32,
    dtm_m: &[f32],
    ortho_width: u32,
    ortho_height: u32,
    ortho_u8: &[u8],
) -> io::Result<usize> {
    if dtm_m.len() != (dtm_width as usize) * (dtm_height as usize) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "DTM sample count does not match width * height",
        ));
    }
    if ortho_u8.len() != (ortho_width as usize) * (ortho_height as usize) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "Ortho sample count does not match width * height",
        ));
    }
    let manifest_bytes = serde_json::to_vec(manifest)
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
    let mut dtm_raw = Vec::with_capacity(dtm_m.len() * 4);
    for &h in dtm_m {
        dtm_raw.extend_from_slice(&h.to_le_bytes());
    }
    let dtm_zstd = zstd::bulk::compress(&dtm_raw, 3)
        .map_err(|e| io::Error::new(io::ErrorKind::Other, e))?;
    let ortho_zstd = zstd::bulk::compress(ortho_u8, 3)
        .map_err(|e| io::Error::new(io::ErrorKind::Other, e))?;

    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
    }
    let mut f = fs::File::create(path)?;
    f.write_all(&NAC_PAK_MAGIC)?;
    f.write_all(&NAC_PAK_VERSION.to_le_bytes())?;
    f.write_all(&(manifest_bytes.len() as u32).to_le_bytes())?;
    f.write_all(&dtm_width.to_le_bytes())?;
    f.write_all(&dtm_height.to_le_bytes())?;
    f.write_all(&ortho_width.to_le_bytes())?;
    f.write_all(&ortho_height.to_le_bytes())?;
    f.write_all(&(dtm_zstd.len() as u32).to_le_bytes())?;
    f.write_all(&(ortho_zstd.len() as u32).to_le_bytes())?;
    f.write_all(&manifest_bytes)?;
    f.write_all(&dtm_zstd)?;
    f.write_all(&ortho_zstd)?;
    Ok(NAC_HEADER_BYTES + manifest_bytes.len() + dtm_zstd.len() + ortho_zstd.len())
}

/// Read and decompress an `LNAC` v1 regional patch `.pak` file.
pub fn read_nac_pak(path: &Path) -> Result<LoadedNacPatch, String> {
    let bytes = fs::read(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    if bytes.len() < NAC_HEADER_BYTES {
        return Err("NAC pak truncated (< header size)".to_owned());
    }
    if bytes[0..4] != NAC_PAK_MAGIC {
        return Err("Invalid NAC pak magic (expected LNAC)".to_owned());
    }
    let u32_at = |off: usize| -> u32 {
        u32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
    };
    let version = u32_at(4);
    if version != NAC_PAK_VERSION {
        return Err(format!("Unsupported NAC pak version {version}"));
    }
    let manifest_len = u32_at(8) as usize;
    let dtm_width = u32_at(12);
    let dtm_height = u32_at(16);
    let ortho_width = u32_at(20);
    let ortho_height = u32_at(24);
    let dtm_zstd_len = u32_at(28) as usize;
    let ortho_zstd_len = u32_at(32) as usize;

    let expected = NAC_HEADER_BYTES
        .saturating_add(manifest_len)
        .saturating_add(dtm_zstd_len)
        .saturating_add(ortho_zstd_len);
    if bytes.len() < expected {
        return Err("NAC pak payload truncated".to_owned());
    }
    let m_start = NAC_HEADER_BYTES;
    let d_start = m_start + manifest_len;
    let o_start = d_start + dtm_zstd_len;

    let manifest: NacPatchManifest = serde_json::from_slice(&bytes[m_start..d_start])
        .map_err(|e| format!("manifest json: {e}"))?;

    let dtm_raw_bytes = (dtm_width as usize)
        .saturating_mul(dtm_height as usize)
        .saturating_mul(4);
    let ortho_raw_bytes = (ortho_width as usize).saturating_mul(ortho_height as usize);
    let dtm_raw = zstd::bulk::decompress(&bytes[d_start..o_start], dtm_raw_bytes.max(64))
        .map_err(|e| format!("decompress dtm: {e}"))?;
    if dtm_raw.len() != dtm_raw_bytes {
        return Err("DTM decompressed size mismatch".to_owned());
    }
    let mut dtm_m = Vec::with_capacity((dtm_width as usize) * (dtm_height as usize));
    for chunk in dtm_raw.chunks_exact(4) {
        dtm_m.push(f32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]));
    }

    let ortho_u8 = zstd::bulk::decompress(&bytes[o_start..expected], ortho_raw_bytes.max(64))
        .map_err(|e| format!("decompress ortho: {e}"))?;
    if ortho_u8.len() != ortho_raw_bytes {
        return Err("Ortho decompressed size mismatch".to_owned());
    }

    let vram_bytes = dtm_raw_bytes + ortho_raw_bytes;
    Ok(LoadedNacPatch {
        manifest,
        dtm_width,
        dtm_height,
        dtm_m,
        ortho_width,
        ortho_height,
        ortho_u8,
        vram_bytes,
    })
}

struct CachedPatch {
    patch: LoadedNacPatch,
    last_touch: u64,
}

/// Strict LRU-capped cache for optional `assets/paks/nac/<site_id>.pak` regional patches.
/// Falls back cleanly to global SLDEM2015/WAC when packs are absent or disabled.
pub struct NacPatchCache {
    root_dir: PathBuf,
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
            enabled: true,
            max_vram_bytes: max_vram_bytes.max(4096),
            used_vram_bytes: 0,
            tick: 0,
            entries: HashMap::new(),
            missing_sites: HashMap::new(),
        }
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
        self.root_dir.join(format!("{site_id}.pak"))
    }

    /// Retrieve a site patch (loading from `assets/paks/nac/<site_id>.pak` on demand).
    /// Returns `None` cleanly (global SLDEM/WAC fallback) if disabled or pack is absent.
    pub fn get_or_load(&mut self, site_id: &str) -> Option<&LoadedNacPatch> {
        if !self.enabled {
            return None;
        }
        self.tick += 1;
        let now = self.tick;
        if let Some(entry) = self.entries.get_mut(site_id) {
            entry.last_touch = now;
            return self.entries.get(site_id).map(|e| &e.patch);
        }
        if self.missing_sites.contains_key(site_id) {
            return None;
        }
        let path = self.pak_path_for(site_id);
        if !path.is_file() {
            self.missing_sites.insert(site_id.to_owned(), true);
            return None;
        }
        match read_nac_pak(&path) {
            Ok(patch) => {
                let needed = patch.vram_bytes;
                // Evict least-recently-used entries until within budget.
                while self.used_vram_bytes + needed > self.max_vram_bytes && !self.entries.is_empty() {
                    let lru_key = self
                        .entries
                        .iter()
                        .min_by_key(|(_, v)| v.last_touch)
                        .map(|(k, _)| k.clone());
                    if let Some(k) = lru_key {
                        if let Some(removed) = self.entries.remove(&k) {
                            self.used_vram_bytes =
                                self.used_vram_bytes.saturating_sub(removed.patch.vram_bytes);
                        }
                    } else {
                        break;
                    }
                }
                self.used_vram_bytes += needed;
                self.entries.insert(
                    site_id.to_owned(),
                    CachedPatch {
                        patch,
                        last_touch: now,
                    },
                );
                self.entries.get(site_id).map(|e| &e.patch)
            }
            Err(_) => {
                self.missing_sites.insert(site_id.to_owned(), true);
                None
            }
        }
    }

    /// Blend regional NAC elevation (if installed & enabled) into global SLDEM2015 height.
    pub fn sample_elevation_or_global(
        &mut self,
        site_id: &str,
        lat_deg: f64,
        lon_east_deg: f64,
        global_elev_m: f32,
    ) -> f32 {
        match self.get_or_load(site_id) {
            Some(p) => p.sample_blended_elevation(lat_deg, lon_east_deg, global_elev_m),
            None => global_elev_m,
        }
    }

    /// Blend regional NAC albedo (if installed & enabled) into global WAC albedo.
    pub fn sample_albedo_or_global(
        &mut self,
        site_id: &str,
        lat_deg: f64,
        lon_east_deg: f64,
        global_albedo: f32,
    ) -> f32 {
        match self.get_or_load(site_id) {
            Some(p) => p.sample_blended_albedo(lat_deg, lon_east_deg, global_albedo),
            None => global_albedo,
        }
    }
}

#[cfg(test)]
mod phase10_nac_tests {
    use super::*;

    #[test]
    fn phase10_nac_radial_feather_and_missing_fallback() {
        let tmp = std::env::temp_dir().join(format!(
            "cislunar_nac_test_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&tmp);
        fs::create_dir_all(tmp.join(NAC_PAKS_SUBDIR)).unwrap();

        // 1. Missing pack falls back seamlessly to global SLDEM2015 / WAC
        let mut cache = NacPatchCache::new(&tmp, 32 * 1024);
        assert!(cache.get_or_load("shackleton_rim").is_none());
        assert_eq!(
            cache.sample_elevation_or_global("shackleton_rim", -89.67, 129.20, -1420.5),
            -1420.5
        );
        assert_eq!(
            cache.sample_albedo_or_global("shackleton_rim", -89.67, 129.20, 0.14),
            0.14
        );

        // 2. Pack two synthetic curated sites and verify round-trip + C² radial feather + LRU eviction
        let make_site = |site_id: &str, lat: f64, lon: f64, h_val: f32, a_val: u8| {
            let (w, h) = (32u32, 32u32);
            let dtm = vec![h_val; (w * h) as usize];
            let ortho = vec![a_val; (w * h) as usize];
            let manifest = NacPatchManifest {
                site_id: site_id.to_owned(),
                display_name: site_id.to_owned(),
                center_lat_deg: lat,
                center_lon_east_deg: lon,
                radius_m: 1000.0,
                feather_fraction: 0.35,
                dtm_resolution_m: 2.0,
                ortho_resolution_m: 1.0,
                elevation_min_m: h_val - 5.0,
                elevation_max_m: h_val + 5.0,
                pds_product_ids: vec!["M119707452LE".to_owned()],
                credit: "NASA/GSFC/ASU LROC NAC".to_owned(),
                license: "Public Domain (NASA PDS)".to_owned(),
            };
            let pak_path = tmp.join(NAC_PAKS_SUBDIR).join(format!("{site_id}.pak"));
            write_nac_pak(&pak_path, &manifest, w, h, &dtm, w, h, &ortho).unwrap();
        };

        make_site("reiner_gamma", 7.50, -58.90, 250.0, 210);
        make_site("nobile_rim", -85.20, 31.00, 400.0, 180);

        // Verify smooth radial elevation & albedo feathering across r in [0.0..1.1] (0 hard edge step)
        let global_h = 100.0_f32;
        let global_a = 0.12_f32;
        let mut prev_h = cache.sample_elevation_or_global("reiner_gamma", 7.50, -58.90, global_h);
        let mut prev_a = cache.sample_albedo_or_global("reiner_gamma", 7.50, -58.90, global_a);
        assert!((prev_h - 250.0).abs() < 1e-3, "center must equal full NAC height");
        assert!((prev_a - 210.0 / 255.0).abs() < 1e-3, "center must equal full NAC albedo");

        let steps = 110;
        let mut max_dh = 0.0_f32;
        let mut max_da = 0.0_f32;
        for i in 1..=steps {
            let r_m = (i as f64 / steps as f64) * 1100.0;
            let lat = 7.50 + (r_m / MOON_RADIUS_M).to_degrees();
            let h = cache.sample_elevation_or_global("reiner_gamma", lat, -58.90, global_h);
            let a = cache.sample_albedo_or_global("reiner_gamma", lat, -58.90, global_a);
            max_dh = max_dh.max((h - prev_h).abs());
            max_da = max_da.max((a - prev_a).abs());
            prev_h = h;
            prev_a = a;
        }
        assert!(
            (prev_h - global_h).abs() < 1e-4,
            "beyond radius must match global SLDEM exactly, got {prev_h}"
        );
        assert!(
            (prev_a - global_a).abs() < 1e-4,
            "beyond radius must match global WAC exactly, got {prev_a}"
        );
        assert!(
            max_dh < 10.0,
            "radial elevation feather must have 0 hard edge step (max step {max_dh:.2} m)"
        );
        assert!(
            max_da < 0.05,
            "radial albedo feather must have 0 hard edge step (max step {max_da:.4})"
        );

        // 3. Strict LRU eviction check (each 32x32 patch is 5,120 bytes; cap at 6,000 bytes -> holds only 1)
        let mut tight_cache = NacPatchCache::new(&tmp, 6_000);
        assert!(tight_cache.get_or_load("reiner_gamma").is_some());
        assert_eq!(tight_cache.loaded_site_ids(), vec!["reiner_gamma"]);
        assert!(tight_cache.get_or_load("nobile_rim").is_some());
        assert_eq!(tight_cache.loaded_site_ids(), vec!["nobile_rim"]);
        assert!(tight_cache.used_vram_bytes() <= 6_000);

        let _ = fs::remove_dir_all(&tmp);
    }
}
