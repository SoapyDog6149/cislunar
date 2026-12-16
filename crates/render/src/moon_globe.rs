//! Whole-Moon sphere displaced by global LOLA elevation.
//!
//! Default: LDEM_64 (64 ppd), stored as GitHub-safe chunks under
//! assets/lunar/global/ldem_64/ and reassembled via ldem_64.manifest.json.
//! Fallback: LDEM_16 single-file grid (kept for smaller installs / CI mid-push).
//!
//! Near-field Reiner NAC 2 m heightfield remains in terrain.rs.

use std::path::{Path, PathBuf};

use serde_json::Value;
use sha2::{Digest, Sha256};

use crate::mesh::{CpuMesh, Vertex};

pub const MOON_RADIUS_M: f64 = 1_737_400.0;
pub const LDEM16_IMG_REL: &str = "lunar/global/ldem_16.img";
#[allow(dead_code)]
pub const LDEM16_META_NOTE: &str = "lunar/global/ldem_16.lbl";
pub const LDEM64_MANIFEST_REL: &str = "lunar/global/ldem_64.manifest.json";
pub const LDEM64_ASSEMBLED_REL: &str = "lunar/global/ldem_64.img";
pub const WAC_GLOBAL_ALBEDO_REL: &str = "lunar/global/wac_global_16ppd_0_360.png";

const SCALE_M: f64 = 0.5;

#[derive(Debug)]
pub enum MoonGlobeError {
    Missing(String),
    Decode(String),
}

impl std::fmt::Display for MoonGlobeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Missing(s) | Self::Decode(s) => write!(f, "{s}"),
        }
    }
}

impl std::error::Error for MoonGlobeError {}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GlobalDemKind {
    Ldem16,
    Ldem64,
}

#[derive(Clone, Debug)]
struct DemGridSpec {
    #[allow(dead_code)]
    kind: GlobalDemKind,
    cols: u32,
    rows: u32,
    ppd: f64,
    sample_offset: f64,
    line_offset: f64,
}

impl DemGridSpec {
    fn ldem16() -> Self {
        Self {
            kind: GlobalDemKind::Ldem16,
            cols: 5760,
            rows: 2880,
            ppd: 16.0,
            sample_offset: 2879.5,
            line_offset: 1439.5,
        }
    }

    fn ldem64() -> Self {
        Self {
            kind: GlobalDemKind::Ldem64,
            cols: 23040,
            rows: 11520,
            ppd: 64.0,
            sample_offset: 11519.5,
            line_offset: 5759.5,
        }
    }
}

fn sha256_hex(bytes: &[u8]) -> String {
    let mut h = Sha256::new();
    h.update(bytes);
    let out = h.finalize();
    let mut s = String::with_capacity(64);
    for b in out {
        s.push_str(&format!("{b:02x}"));
    }
    s
}

fn parse_i16_le(bytes: &[u8]) -> Result<Vec<i16>, MoonGlobeError> {
    if bytes.len() % 2 != 0 {
        return Err(MoonGlobeError::Decode("DEM byte length not even".into()));
    }
    let mut dn = Vec::with_capacity(bytes.len() / 2);
    for chunk in bytes.chunks_exact(2) {
        dn.push(i16::from_le_bytes([chunk[0], chunk[1]]));
    }
    Ok(dn)
}

/// Reassemble LDEM_64 from chunked parts; verify per-chunk and full SHA-256.
/// Caches the assembled blob at assets/lunar/global/ldem_64.img (gitignored).
pub fn assemble_ldem64(assets_root: &Path) -> Result<PathBuf, MoonGlobeError> {
    let manifest_path = assets_root.join(LDEM64_MANIFEST_REL);
    if !manifest_path.is_file() {
        return Err(MoonGlobeError::Missing(format!(
            "missing LDEM_64 manifest at {manifest_path:?}"
        )));
    }
    let text = std::fs::read_to_string(&manifest_path)
        .map_err(|e| MoonGlobeError::Missing(format!("read manifest: {e}")))?;
    let v: Value = serde_json::from_str(&text)
        .map_err(|e| MoonGlobeError::Decode(format!("manifest json: {e}")))?;

    let expected_len = v
        .get("assembled_byte_length")
        .and_then(|x| x.as_u64())
        .ok_or_else(|| MoonGlobeError::Decode("assembled_byte_length".into()))?
        as usize;
    let expected_sha = v
        .get("assembled_sha256")
        .and_then(|x| x.as_str())
        .ok_or_else(|| MoonGlobeError::Decode("assembled_sha256".into()))?
        .to_string();
    let chunks = v
        .get("chunks")
        .and_then(|x| x.as_array())
        .ok_or_else(|| MoonGlobeError::Decode("chunks array".into()))?;

    let assembled_path = assets_root.join(LDEM64_ASSEMBLED_REL);
    if assembled_path.is_file() {
        let existing = std::fs::read(&assembled_path)
            .map_err(|e| MoonGlobeError::Missing(format!("read assembled: {e}")))?;
        if existing.len() == expected_len && sha256_hex(&existing) == expected_sha {
            return Ok(assembled_path);
        }
    }

    let mut out = Vec::with_capacity(expected_len);
    for (i, c) in chunks.iter().enumerate() {
        let rel = c
            .get("file")
            .and_then(|x| x.as_str())
            .ok_or_else(|| MoonGlobeError::Decode(format!("chunk[{i}].file")))?;
        let want_len = c
            .get("byte_length")
            .and_then(|x| x.as_u64())
            .ok_or_else(|| MoonGlobeError::Decode(format!("chunk[{i}].byte_length")))?
            as usize;
        let want_sha = c
            .get("sha256")
            .and_then(|x| x.as_str())
            .ok_or_else(|| MoonGlobeError::Decode(format!("chunk[{i}].sha256")))?;
        // Chunk paths in the manifest are relative to assets/lunar/global/.
        let base = manifest_path
            .parent()
            .ok_or_else(|| MoonGlobeError::Decode("manifest has no parent".into()))?;
        let path = base.join(rel);
        if !path.is_file() {
            return Err(MoonGlobeError::Missing(format!(
                "missing LDEM_64 chunk {path:?}"
            )));
        }
        let part = std::fs::read(&path)
            .map_err(|e| MoonGlobeError::Missing(format!("read chunk {path:?}: {e}")))?;
        if part.len() != want_len {
            return Err(MoonGlobeError::Decode(format!(
                "chunk {rel} len {} != {want_len}",
                part.len()
            )));
        }
        let got = sha256_hex(&part);
        if got != want_sha {
            return Err(MoonGlobeError::Decode(format!(
                "chunk {rel} sha256 mismatch"
            )));
        }
        out.extend_from_slice(&part);
    }

    if out.len() != expected_len {
        return Err(MoonGlobeError::Decode(format!(
            "assembled len {} != {expected_len}",
            out.len()
        )));
    }
    let full = sha256_hex(&out);
    if full != expected_sha {
        return Err(MoonGlobeError::Decode(
            "assembled sha256 mismatch".into(),
        ));
    }

    if let Some(parent) = assembled_path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    std::fs::write(&assembled_path, &out)
        .map_err(|e| MoonGlobeError::Decode(format!("write assembled cache: {e}")))?;
    Ok(assembled_path)
}


/// Global LOLA height grid (metres relative to 1737.4 km).
pub struct GlobalLdem {
    pub kind: GlobalDemKind,
    pub path: PathBuf,
    pub dn: Vec<i16>,
    spec: DemGridSpec,
}

/// Back-compat alias.
pub type GlobalLdem16 = GlobalLdem;

impl GlobalLdem {
    pub fn load_ldem16(assets_root: &Path) -> Result<Self, MoonGlobeError> {
        let path = assets_root.join(LDEM16_IMG_REL);
        if !path.is_file() {
            return Err(MoonGlobeError::Missing(format!("missing {path:?}")));
        }
        let s = path.to_string_lossy();
        if s.contains("discarded-zip") || s.contains("Moon_Surface") {
            return Err(MoonGlobeError::Decode(
                "refusing zip lunar ground as global DEM".into(),
            ));
        }
        let bytes = std::fs::read(&path)
            .map_err(|e| MoonGlobeError::Missing(format!("read {path:?}: {e}")))?;
        let spec = DemGridSpec::ldem16();
        let expected = (spec.cols * spec.rows * 2) as usize;
        if bytes.len() != expected {
            return Err(MoonGlobeError::Decode(format!(
                "LDEM_16 size {} != expected {expected}",
                bytes.len()
            )));
        }
        Ok(Self {
            kind: GlobalDemKind::Ldem16,
            path,
            dn: parse_i16_le(&bytes)?,
            spec,
        })
    }

    pub fn load_ldem64(assets_root: &Path) -> Result<Self, MoonGlobeError> {
        let path = assemble_ldem64(assets_root)?;
        let bytes = std::fs::read(&path)
            .map_err(|e| MoonGlobeError::Missing(format!("read {path:?}: {e}")))?;
        let spec = DemGridSpec::ldem64();
        let expected = (spec.cols * spec.rows * 2) as usize;
        if bytes.len() != expected {
            return Err(MoonGlobeError::Decode(format!(
                "LDEM_64 size {} != expected {expected}",
                bytes.len()
            )));
        }
        Ok(Self {
            kind: GlobalDemKind::Ldem64,
            path,
            dn: parse_i16_le(&bytes)?,
            spec,
        })
    }

    /// Prefer LDEM_64 when all chunks are present; otherwise LDEM_16.
    pub fn load_preferred(assets_root: &Path) -> Result<Self, MoonGlobeError> {
        match Self::load_ldem64(assets_root) {
            Ok(g) => Ok(g),
            Err(MoonGlobeError::Missing(msg)) => {
                eprintln!("LDEM_64 unavailable ({msg}); falling back to LDEM_16");
                Self::load_ldem16(assets_root)
            }
            Err(e) => Err(e),
        }
    }

    pub fn height_m(&self, lon_east_deg: f64, lat_deg: f64) -> f32 {
        let lon = lon_east_deg.rem_euclid(360.0);
        let lat = lat_deg.clamp(-90.0, 90.0);
        let sample = self.spec.sample_offset + (lon - 180.0) * self.spec.ppd + 1.0;
        let line = self.spec.line_offset - lat * self.spec.ppd + 1.0;
        let x = (sample - 1.0).clamp(0.0, (self.spec.cols - 1) as f64);
        let y = (line - 1.0).clamp(0.0, (self.spec.rows - 1) as f64);
        let x0 = x.floor() as u32;
        let y0 = y.floor() as u32;
        let x1 = (x0 + 1).min(self.spec.cols - 1);
        let y1 = (y0 + 1).min(self.spec.rows - 1);
        let tx = (x - x0 as f64) as f32;
        let ty = (y - y0 as f64) as f32;
        let h00 = self.dn_height(x0, y0);
        let h10 = self.dn_height(x1, y0);
        let h01 = self.dn_height(x0, y1);
        let h11 = self.dn_height(x1, y1);
        let a = h00 * (1.0 - tx) + h10 * tx;
        let b = h01 * (1.0 - tx) + h11 * tx;
        a * (1.0 - ty) + b * ty
    }

    fn dn_height(&self, col: u32, row: u32) -> f32 {
        let dn = self.dn[(row * self.spec.cols + col) as usize] as f32;
        dn * SCALE_M as f32
    }

    pub fn radius_m(&self, lon_east_deg: f64, lat_deg: f64) -> f32 {
        MOON_RADIUS_M as f32 + self.height_m(lon_east_deg, lat_deg)
    }

    pub fn height_range_m(&self) -> (f32, f32) {
        let mut min_h = f32::INFINITY;
        let mut max_h = f32::NEG_INFINITY;
        for &d in &self.dn {
            let h = d as f32 * SCALE_M as f32;
            min_h = min_h.min(h);
            max_h = max_h.max(h);
        }
        (min_h, max_h)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct SphereMeshOptions {
    pub lon_segments: u32,
    pub lat_segments: u32,
}

impl Default for SphereMeshOptions {
    fn default() -> Self {
        Self {
            lon_segments: 720,
            lat_segments: 360,
        }
    }
}

pub fn latlon_to_unit(lat_deg: f64, lon_east_deg: f64) -> [f64; 3] {
    let lat = lat_deg.to_radians();
    let lon = lon_east_deg.to_radians();
    let cl = lat.cos();
    [cl * lon.cos(), lat.sin(), cl * lon.sin()]
}


/// Altitude above the lunar surface (metres) that drives globe mesh density.
///
/// Bands (documented in docs/phase3-lookdev.md):
/// - Orbital (>= ORBITAL_ALT_M): coarse full sphere. At full-disk scale LDEM_64
///   posts are far below one pixel, so extra verts cost performance for no gain.
/// The full-sphere base stays at the orbital coarse budget (whole-Moon LOD deferred).
/// Extra detail is a local LDEM collar around the look site only.
/// - Descent (NEAR_ALT_M .. ORBITAL_ALT_M): same coarse sphere + wider local collar.
/// - Near / High Gate (< NEAR_ALT_M): same coarse sphere + densest local collar.
pub const ORBITAL_ALT_M: f64 = 150_000.0;
pub const NEAR_ALT_M: f64 = 5_000.0;
/// Soft step width when interpolating segment counts across band edges.
pub const LOD_BLEND_ALT_M: f64 = 40_000.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GlobeLodBand {
    Orbital,
    Descent,
    Near,
}

#[derive(Clone, Copy, Debug)]
pub struct LocalDenseOpts {
    pub center_lat_deg: f64,
    pub center_lon_east_deg: f64,
    /// Half-width of the collar in degrees (lon and lat).
    pub half_extent_deg: f64,
    /// Target post spacing in degrees (LDEM_64 is ~1/64 deg).
    pub spacing_deg: f64,
}

#[derive(Clone, Debug)]
pub struct GlobeLod {
    pub band: GlobeLodBand,
    pub altitude_m: f64,
    pub coarse: SphereMeshOptions,
    pub local: Option<LocalDenseOpts>,
}


fn descend_blend(altitude_m: f64, hi: f64, width: f64) -> f64 {
    if altitude_m >= hi {
        return 0.0;
    }
    if altitude_m <= hi - width {
        return 1.0;
    }
    (hi - altitude_m) / width
}

/// Pick globe LOD from altitude above the surface and quality tier.
pub fn select_globe_lod(
    altitude_m: f64,
    tier: crate::QualityTier,
    center_lat_deg: f64,
    center_lon_east_deg: f64,
) -> GlobeLod {
    use crate::QualityTier;

    // Base sphere is always the orbital coarse budget — do not densify the far side.
    let (orb_lon, orb_lat, near_spacing, des_spacing, near_half, des_half) = match tier {
        QualityTier::Low => (360, 180, 0.03, 0.04, 3.0, 5.0),
        QualityTier::Medium => (720, 360, 0.015625, 0.022, 3.5, 6.5),
        QualityTier::High => (720, 360, 0.015625, 0.018, 4.0, 8.0),
    };

    let to_descent = descend_blend(altitude_m, ORBITAL_ALT_M, LOD_BLEND_ALT_M);
    let to_near = descend_blend(
        altitude_m,
        NEAR_ALT_M + LOD_BLEND_ALT_M * 0.35,
        LOD_BLEND_ALT_M * 0.35,
    );

    let spacing = des_spacing + (near_spacing - des_spacing) * to_near;
    let half_deg = des_half + (near_half - des_half) * to_near;

    let band = if altitude_m >= ORBITAL_ALT_M {
        GlobeLodBand::Orbital
    } else if altitude_m >= NEAR_ALT_M {
        GlobeLodBand::Descent
    } else {
        GlobeLodBand::Near
    };

    let local = if to_descent > 0.05 {
        Some(LocalDenseOpts {
            center_lat_deg,
            center_lon_east_deg,
            half_extent_deg: half_deg,
            spacing_deg: spacing,
        })
    } else {
        None
    };

    GlobeLod {
        band,
        altitude_m,
        coarse: SphereMeshOptions {
            lon_segments: orb_lon.max(8),
            lat_segments: orb_lat.max(4),
        },
        local,
    }

}

/// Local lat/lon LDEM collar around a site (denser than the coarse sphere).
pub fn build_ldem_local_patch(
    dem: &GlobalLdem,
    opts: LocalDenseOpts,
) -> Result<CpuMesh, MoonGlobeError> {
    let spacing = opts.spacing_deg.max(0.005);
    let half = opts.half_extent_deg.max(spacing);
    let n = ((2.0 * half / spacing).ceil() as u32).max(2);
    let posts = n + 1;

    let mut positions = Vec::with_capacity((posts * posts) as usize);
    let mut uvs = Vec::with_capacity(positions.capacity());

    for j in 0..posts {
        let v = j as f64 / n as f64;
        let lat = opts.center_lat_deg + half - v * 2.0 * half;
        for i in 0..posts {
            let u = i as f64 / n as f64;
            let lon = (opts.center_lon_east_deg - half + u * 2.0 * half).rem_euclid(360.0);
            let r = dem.radius_m(lon, lat) as f64;
            let dir = latlon_to_unit(lat, lon);
            positions.push([
                (dir[0] * r) as f32,
                (dir[1] * r) as f32,
                (dir[2] * r) as f32,
            ]);
            let uu = (lon / 360.0) as f32;
            let vv = ((90.0 - lat) / 180.0) as f32;
            uvs.push([uu, vv]);
        }
    }

    let idx = |x: u32, y: u32| -> usize { (y * posts + x) as usize };
    let mut normals = vec![[0.0_f32; 3]; positions.len()];
    for j in 0..posts {
        for i in 0..posts {
            let i0 = idx(i, j);
            let il = idx(i.saturating_sub(1), j);
            let ir = idx((i + 1).min(posts - 1), j);
            let id = idx(i, j.saturating_sub(1));
            let iu = idx(i, (j + 1).min(posts - 1));
            let p = positions[i0];
            let dx = [
                positions[ir][0] - positions[il][0],
                positions[ir][1] - positions[il][1],
                positions[ir][2] - positions[il][2],
            ];
            let dz = [
                positions[iu][0] - positions[id][0],
                positions[iu][1] - positions[id][1],
                positions[iu][2] - positions[id][2],
            ];
            let mut nrm = [
                dx[1] * dz[2] - dx[2] * dz[1],
                dx[2] * dz[0] - dx[0] * dz[2],
                dx[0] * dz[1] - dx[1] * dz[0],
            ];
            if nrm[0] * p[0] + nrm[1] * p[1] + nrm[2] * p[2] < 0.0 {
                nrm = [-nrm[0], -nrm[1], -nrm[2]];
            }
            let len = (nrm[0] * nrm[0] + nrm[1] * nrm[1] + nrm[2] * nrm[2])
                .sqrt()
                .max(1e-12);
            normals[i0] = [nrm[0] / len, nrm[1] / len, nrm[2] / len];
        }
    }

    let mut vertices = Vec::with_capacity(positions.len());
    for i in 0..positions.len() {
        vertices.push(Vertex {
            position: positions[i],
            normal: normals[i],
            uv: uvs[i],
        });
    }

    let mut indices = Vec::with_capacity((n * n * 6) as usize);
    for j in 0..n {
        for i in 0..n {
            let i0 = j * posts + i;
            let i1 = i0 + 1;
            let i2 = i0 + posts;
            let i3 = i2 + 1;
            indices.push(i0);
            indices.push(i2);
            indices.push(i1);
            indices.push(i1);
            indices.push(i2);
            indices.push(i3);
        }
    }

    Ok(CpuMesh {
        vertices,
        indices,
        material: "nasa_lunar_global".into(),
    })
}

pub fn load_moon_globe_with_lod(
    assets_root: &Path,
    lod: &GlobeLod,
) -> Result<(MoonGlobe, Option<CpuMesh>), MoonGlobeError> {
    let dem = GlobalLdem::load_preferred(assets_root)?;
    let (height_min_m, height_max_m) = dem.height_range_m();
    if height_max_m - height_min_m < 100.0 {
        return Err(MoonGlobeError::Decode(format!(
            "global DEM relief too small: {height_min_m}..{height_max_m}"
        )));
    }
    let albedo_path = assets_root.join(WAC_GLOBAL_ALBEDO_REL);
    if !albedo_path.is_file() {
        return Err(MoonGlobeError::Missing(format!(
            "missing global albedo {albedo_path:?}"
        )));
    }
    let dem_kind = dem.kind;
    let dem_path = dem.path.clone();
    let mesh = build_ldem_displaced_sphere(&dem, lod.coarse)?;
    let local = match lod.local {
        Some(opts) => Some(build_ldem_local_patch(&dem, opts)?),
        None => None,
    };
    Ok((
        MoonGlobe {
            mesh,
            albedo_path,
            dem_path,
            dem_kind,
            height_min_m,
            height_max_m,
        },
        local,
    ))
}

/// World-space normal map of the global LDEM, equirectangular in the same UV as
/// the globe mesh (u = lon_east / 360, v = (90 - lat) / 180).
///
/// The globe mesh is coarse (0.5 deg posts on Medium), so its vertex normals lose
/// crater-scale slopes and show the lat/lon grid. Sampling this map per pixel
/// restores DEM relief for shading without adding geometry. RGB8 encodes
/// n * 0.5 + 0.5. Central differences use a baseline of baseline_posts LDEM
/// posts so slopes are taken over roughly one output texel, not one noisy post.
pub fn build_ldem_world_normal_map(
    dem: &GlobalLdem,
    width: u32,
    height: u32,
    baseline_posts: f64,
) -> (u32, u32, Vec<u8>) {
    let post_deg = 1.0 / dem.spec.ppd;
    let base_deg = (baseline_posts * post_deg).max(post_deg);
    let r_m = MOON_RADIUS_M;
    let mut out = vec![0u8; (width * height * 4) as usize];
    for j in 0..height {
        let lat = 90.0 - (j as f64 + 0.5) / height as f64 * 180.0;
        let lat_c = lat.clamp(-89.9, 89.9);
        let cos_lat = lat_c.to_radians().cos().max(0.02);
        for i in 0..width {
            let lon = (i as f64 + 0.5) / width as f64 * 360.0;
            let h_e = dem.height_m(lon + base_deg, lat_c) as f64;
            let h_w = dem.height_m(lon - base_deg, lat_c) as f64;
            let lat_n = (lat_c + base_deg).min(90.0);
            let lat_s = (lat_c - base_deg).max(-90.0);
            let h_n = dem.height_m(lon, lat_n) as f64;
            let h_s = dem.height_m(lon, lat_s) as f64;
            let dx_e = 2.0 * base_deg.to_radians() * r_m * cos_lat;
            let dx_n = (lat_n - lat_s).to_radians() * r_m;
            let slope_e = (h_e - h_w) / dx_e;
            let slope_n = (h_n - h_s) / dx_n.max(1.0);

            let la = lat.to_radians();
            let lo = lon.to_radians();
            let up = [la.cos() * lo.cos(), la.sin(), la.cos() * lo.sin()];
            let east = [-lo.sin(), 0.0, lo.cos()];
            let north = [-la.sin() * lo.cos(), la.cos(), -la.sin() * lo.sin()];
            let mut n = [0.0f64; 3];
            for k in 0..3 {
                n[k] = up[k] - east[k] * slope_e - north[k] * slope_n;
            }
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-12);
            let o = ((j * width + i) * 4) as usize;
            for k in 0..3 {
                out[o + k] = (((n[k] / len) * 0.5 + 0.5) * 255.0).round().clamp(0.0, 255.0) as u8;
            }
            out[o + 3] = 255;
        }
    }
    (width, height, out)
}

/// DEM-displaced lat/lon sphere (not a spherical clipmap).
pub fn build_ldem_displaced_sphere(
    dem: &GlobalLdem,
    opts: SphereMeshOptions,
) -> Result<CpuMesh, MoonGlobeError> {
    let n_lon = opts.lon_segments.max(8);
    let n_lat = opts.lat_segments.max(4);

    let mut positions: Vec<[f32; 3]> = Vec::with_capacity(((n_lon + 1) * (n_lat + 1)) as usize);
    let mut uvs: Vec<[f32; 2]> = Vec::with_capacity(positions.capacity());

    for j in 0..=n_lat {
        let v = j as f64 / n_lat as f64;
        let lat = 90.0 - v * 180.0;
        for i in 0..=n_lon {
            let u = i as f64 / n_lon as f64;
            let lon = u * 360.0;
            let r = dem.radius_m(lon, lat);
            let dir = latlon_to_unit(lat, lon);
            positions.push([
                (dir[0] * r as f64) as f32,
                (dir[1] * r as f64) as f32,
                (dir[2] * r as f64) as f32,
            ]);
            uvs.push([u as f32, v as f32]);
        }
    }

    let idx = |i: u32, j: u32| -> u32 { j * (n_lon + 1) + i };
    let mut normals = vec![[0.0_f32; 3]; positions.len()];
    for j in 0..=n_lat {
        for i in 0..=n_lon {
            let i0 = idx(i, j) as usize;
            let il = idx(i.saturating_sub(1), j) as usize;
            let ir = idx((i + 1).min(n_lon), j) as usize;
            let jd = idx(i, j.saturating_sub(1)) as usize;
            let ju = idx(i, (j + 1).min(n_lat)) as usize;
            let p = positions[i0];
            let dx = [
                positions[ir][0] - positions[il][0],
                positions[ir][1] - positions[il][1],
                positions[ir][2] - positions[il][2],
            ];
            let dz = [
                positions[ju][0] - positions[jd][0],
                positions[ju][1] - positions[jd][1],
                positions[ju][2] - positions[jd][2],
            ];
            let mut n = [
                dx[1] * dz[2] - dx[2] * dz[1],
                dx[2] * dz[0] - dx[0] * dz[2],
                dx[0] * dz[1] - dx[1] * dz[0],
            ];
            if n[0] * p[0] + n[1] * p[1] + n[2] * p[2] < 0.0 {
                n = [-n[0], -n[1], -n[2]];
            }
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-12);
            normals[i0] = [n[0] / len, n[1] / len, n[2] / len];
        }
    }

    let mut vertices = Vec::with_capacity(positions.len());
    for i in 0..positions.len() {
        vertices.push(Vertex {
            position: positions[i],
            normal: normals[i],
            uv: uvs[i],
        });
    }

    let mut indices = Vec::with_capacity((n_lon * n_lat * 6) as usize);
    for j in 0..n_lat {
        for i in 0..n_lon {
            let i0 = idx(i, j);
            let i1 = idx(i + 1, j);
            let i2 = idx(i, j + 1);
            let i3 = idx(i + 1, j + 1);
            indices.push(i0);
            indices.push(i2);
            indices.push(i1);
            indices.push(i1);
            indices.push(i2);
            indices.push(i3);
        }
    }

    Ok(CpuMesh {
        vertices,
        indices,
        material: "nasa_lunar_global".into(),
    })
}

pub struct MoonGlobe {
    pub mesh: CpuMesh,
    pub albedo_path: PathBuf,
    pub dem_path: PathBuf,
    pub dem_kind: GlobalDemKind,
    pub height_min_m: f32,
    pub height_max_m: f32,
}

pub fn load_moon_globe(
    assets_root: &Path,
    opts: SphereMeshOptions,
) -> Result<MoonGlobe, MoonGlobeError> {
    let dem = GlobalLdem::load_preferred(assets_root)?;
    let (height_min_m, height_max_m) = dem.height_range_m();
    if height_max_m - height_min_m < 100.0 {
        return Err(MoonGlobeError::Decode(format!(
            "global DEM relief too small: {height_min_m}..{height_max_m}"
        )));
    }
    let albedo_path = assets_root.join(WAC_GLOBAL_ALBEDO_REL);
    if !albedo_path.is_file() {
        return Err(MoonGlobeError::Missing(format!(
            "missing global albedo {albedo_path:?}"
        )));
    }
    let dem_kind = dem.kind;
    let dem_path = dem.path.clone();
    let mesh = build_ldem_displaced_sphere(&dem, opts)?;
    Ok(MoonGlobe {
        mesh,
        albedo_path,
        dem_path,
        dem_kind,
        height_min_m,
        height_max_m,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assets_root() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets")
    }

    #[test]
    fn ldem16_is_nasa_not_zip_and_has_relief() {
        let dem = GlobalLdem::load_ldem16(&assets_root()).expect("LDEM_16");
        assert_eq!(dem.kind, GlobalDemKind::Ldem16);
        let s = dem.path.to_string_lossy();
        assert!(s.contains("ldem_16.img"));
        assert!(!s.contains("discarded-zip"));
        let (lo, hi) = dem.height_range_m();
        assert!(hi - lo > 1000.0, "expected km-scale LOLA relief, got {lo}..{hi}");
        let h = dem.height_m(301.275, 7.585);
        assert!(
            (h - (-1765.0)).abs() < 50.0,
            "Reiner LDEM16 height {h} not near ~-1765 m"
        );
    }

    #[test]
    fn ldem64_chunks_reassemble_and_match_manifest_when_present() {
        let root = assets_root();
        let manifest = root.join(LDEM64_MANIFEST_REL);
        if !manifest.is_file() {
            eprintln!("skip: no LDEM_64 manifest yet");
            return;
        }
        let text = std::fs::read_to_string(&manifest).unwrap();
        let v: Value = serde_json::from_str(&text).unwrap();
        let chunks = v["chunks"].as_array().unwrap();
        let base = manifest.parent().unwrap();
        for c in chunks {
            let rel = c["file"].as_str().unwrap();
            if !base.join(rel).is_file() {
                eprintln!("skip: missing chunk {rel}");
                return;
            }
        }
        let path = assemble_ldem64(&root).expect("assemble LDEM_64");
        assert!(path.is_file());
        let dem = GlobalLdem::load_ldem64(&root).expect("load LDEM_64");
        assert_eq!(dem.kind, GlobalDemKind::Ldem64);
        let (lo, hi) = dem.height_range_m();
        assert!(hi - lo > 1000.0, "LDEM_64 relief {lo}..{hi}");
        let h = dem.height_m(301.275, 7.585);
        assert!(
            (h - (-1765.0)).abs() < 80.0,
            "Reiner LDEM64 height {h} not near NAC/LOLA ~-1765 m"
        );
        assert!(!dem.path.to_string_lossy().contains("discarded-zip"));
    }

    #[test]
    fn displaced_sphere_is_not_constant_radius() {
        let dem = GlobalLdem::load_preferred(&assets_root()).expect("DEM");
        let mesh = build_ldem_displaced_sphere(
            &dem,
            SphereMeshOptions {
                lon_segments: 180,
                lat_segments: 90,
            },
        )
        .expect("sphere");
        let mut rmin = f32::INFINITY;
        let mut rmax = f32::NEG_INFINITY;
        for v in &mesh.vertices {
            let r = (v.position[0] * v.position[0]
                + v.position[1] * v.position[1]
                + v.position[2] * v.position[2])
                .sqrt();
            rmin = rmin.min(r);
            rmax = rmax.max(r);
        }
        assert!(
            rmax - rmin > 500.0,
            "sphere radius span too small for 3D Moon: {rmin}..{rmax}"
        );
        assert!(rmin > 1.7e6 && rmax < 1.76e6);
    }

    #[test]
    fn globe_lod_local_collar_not_full_sphere_at_descent() {
        use crate::QualityTier;
        let des = select_globe_lod(12_000.0, QualityTier::Medium, 7.585, 301.275);
        assert_eq!(des.band, GlobeLodBand::Descent);
        assert!(des.local.is_some(), "descent must add a local dense collar");
        let orb = select_globe_lod(2_000_000.0, QualityTier::Medium, 7.585, 301.275);
        assert_eq!(orb.band, GlobeLodBand::Orbital);
        assert!(orb.local.is_none(), "orbital must not build a local collar");
        assert_eq!(orb.coarse.lon_segments, 720);
        assert_eq!(orb.coarse.lat_segments, 360);
        assert_eq!(
            des.coarse.lon_segments, orb.coarse.lon_segments,
            "descent base sphere must stay at orbital coarseness"
        );
        assert_eq!(des.coarse.lat_segments, orb.coarse.lat_segments);
        let des_local = des.local.unwrap();
        assert!(des_local.half_extent_deg >= 2.0);
        assert!(des_local.spacing_deg <= 0.05);
        let near = select_globe_lod(1_500.0, QualityTier::Medium, 7.585, 301.275);
        assert_eq!(near.band, GlobeLodBand::Near);
        assert_eq!(near.coarse.lon_segments, orb.coarse.lon_segments);
        let near_sp = near.local.expect("near collar").spacing_deg;
        assert!(near_sp <= des_local.spacing_deg + 1e-9);
    }

    #[test]
    fn mid_alt_descent_includes_nac_patch() {
        assert!(
            crate::lookdev_includes_nac_for_band(GlobeLodBand::Descent),
            "mid-alt descent view must draw the Moon-centered NAC patch"
        );
        assert!(crate::lookdev_includes_nac_for_band(GlobeLodBand::Near));
        assert!(!crate::lookdev_includes_nac_for_band(GlobeLodBand::Orbital));
    }

}
