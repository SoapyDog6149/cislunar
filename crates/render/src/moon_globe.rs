//! Whole-Moon sphere displaced by global LOLA elevation.
//!
//! Default: LDEM_64 (64 ppd), stored as GitHub-safe chunks under
//! assets/lunar/global/ldem_64/ and reassembled via ldem_64.manifest.json.
//! Fallback: LDEM_16 single-file grid (kept for smaller installs / CI mid-push).
//!
//! Near-field Reiner NAC 2 m heightfield remains in terrain.rs.

use std::path::{Path, PathBuf};
use memmap2::Mmap;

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
        let cols_f = self.spec.cols as f64;
        let x = (sample - 1.0).rem_euclid(cols_f);
        let y = (line - 1.0).clamp(0.0, (self.spec.rows - 1) as f64);
        let x0 = (x.floor() as u32) % self.spec.cols;
        let y0 = y.floor() as u32;
        let x1 = (x0 + 1) % self.spec.cols;
        let y1 = (y0 + 1).min(self.spec.rows - 1);
        let tx = (x - x.floor()) as f32;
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



/// Separable Catmull-Rom cubic for one axis (t in [0,1] between p1 and p2).
#[inline]
fn catmull_rom(p0: f32, p1: f32, p2: f32, p3: f32, t: f32) -> f32 {
    let t2 = t * t;
    let t3 = t2 * t;
    0.5 * ((2.0 * p1)
        + (-p0 + p2) * t
        + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2
        + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3)
}

/// Separable Catmull-Rom bicubic height sample on a regular grid.
/// fetch(col, row) returns metres, or None for nodata. The bilinear core
/// post must be valid; missing taps fall back to that core height.
fn sample_height_bicubic<F>(x: f64, y: f64, cols: u32, rows: u32, mut fetch: F) -> Option<f32>
where
    F: FnMut(u32, u32) -> Option<f32>,
{
    if x < 0.0 || y < 0.0 || x > (cols - 1) as f64 || y > (rows - 1) as f64 {
        return None;
    }
    let x0 = x.floor() as i32;
    let y0 = y.floor() as i32;
    let tx = (x - x0 as f64) as f32;
    let ty = (y - y0 as f64) as f32;
    let cc = |c: i32| -> u32 { c.clamp(0, cols as i32 - 1) as u32 };
    let rr = |r: i32| -> u32 { r.clamp(0, rows as i32 - 1) as u32 };
    let core = fetch(cc(x0), rr(y0))?;
    let mut row_vals = [0.0_f32; 4];
    for j in 0..4 {
        let ry = rr(y0 - 1 + j as i32);
        let p0 = fetch(cc(x0 - 1), ry).unwrap_or(core);
        let p1 = fetch(cc(x0), ry).unwrap_or(core);
        let p2 = fetch(cc(x0 + 1), ry).unwrap_or(core);
        let p3 = fetch(cc(x0 + 2), ry).unwrap_or(core);
        row_vals[j] = catmull_rom(p0, p1, p2, p3, tx);
    }
    Some(catmull_rom(row_vals[0], row_vals[1], row_vals[2], row_vals[3], ty))
}

/// Regional SLDEM2015 crop (512 ppd) around a site. Loaded from lighting-pass
/// sidecar files outside git (raw i16le + JSON). Used for Descent/LLO collar
/// height/normals where LDEM_64 (~0.47 km/px) cannot recover small craters.
#[derive(Clone, Debug)]
pub struct RegionalSldem {
    pub path: PathBuf,
    pub dn: Vec<i16>,
    pub cols: u32,
    pub rows: u32,
    pub scale_m: f64,
    pub nodata: i16,
    /// West edge of column 0 (signed lon degrees, -180..180).
    pub lon_west_edge_deg: f64,
    /// North edge of row 0 (lat degrees).
    pub lat_north_edge_deg: f64,
    pub deg_per_px_lon: f64,
    pub deg_per_px_lat: f64,
}

impl RegionalSldem {
    /// Resolve crop path: NOVA_SLDEM_JSON, else lighting-pass default beside assets.
    pub fn resolve_json_path(assets_root: &Path) -> Option<PathBuf> {
        if let Ok(p) = std::env::var("NOVA_SLDEM_JSON") {
            let pb = PathBuf::from(p);
            if pb.is_file() {
                return Some(pb);
            }
        }
        let candidates = [
            assets_root
                .join("..")
                .join("..")
                .join("nova-c-im3-lighting-pass")
                .join("sldem")
                .join("reiner_sldem_512ppd_20deg.json"),
            assets_root.join("sldem").join("reiner_sldem_512ppd_20deg.json"),
        ];
        for c in candidates {
            if c.is_file() {
                return Some(c);
            }
        }
        None
    }

    pub fn load_optional(assets_root: &Path) -> Option<Self> {
        let json_path = Self::resolve_json_path(assets_root)?;
        match Self::load(&json_path) {
            Ok(s) => {
                eprintln!(
                    "SLDEM regional crop {}x{} from {:?} (ppd~{:.0})",
                    s.cols,
                    s.rows,
                    s.path,
                    1.0 / s.deg_per_px_lon
                );
                Some(s)
            }
            Err(e) => {
                eprintln!("SLDEM load skipped: {e}");
                None
            }
        }
    }

    pub fn load(json_path: &Path) -> Result<Self, MoonGlobeError> {
        let meta_txt = std::fs::read_to_string(json_path).map_err(|e| {
            MoonGlobeError::Missing(format!("read SLDEM json {json_path:?}: {e}"))
        })?;
        let meta: Value = serde_json::from_str(&meta_txt).map_err(|e| {
            MoonGlobeError::Decode(format!("parse SLDEM json: {e}"))
        })?;
        let cols = meta["cols"].as_u64().ok_or_else(|| MoonGlobeError::Decode("cols".into()))? as u32;
        let rows = meta["rows"].as_u64().ok_or_else(|| MoonGlobeError::Decode("rows".into()))? as u32;
        let scale_m = meta["scale_m"].as_f64().unwrap_or(0.5);
        let nodata = meta["nodata"].as_i64().unwrap_or(-32768) as i16;
        let lon_west_edge_deg = meta["lon_west_edge_deg"].as_f64().ok_or_else(|| {
            MoonGlobeError::Decode("lon_west_edge_deg".into())
        })?;
        let lat_north_edge_deg = meta["lat_north_edge_deg"].as_f64().ok_or_else(|| {
            MoonGlobeError::Decode("lat_north_edge_deg".into())
        })?;
        let deg_per_px_lon = meta["deg_per_px_lon"].as_f64().ok_or_else(|| {
            MoonGlobeError::Decode("deg_per_px_lon".into())
        })?;
        let deg_per_px_lat = meta["deg_per_px_lat"].as_f64().ok_or_else(|| {
            MoonGlobeError::Decode("deg_per_px_lat".into())
        })?;
        let raw_path = json_path.with_extension("i16");
        let bytes = std::fs::read(&raw_path).map_err(|e| {
            MoonGlobeError::Missing(format!("read SLDEM raw {raw_path:?}: {e}"))
        })?;
        let expected = (cols as usize)
            .checked_mul(rows as usize)
            .and_then(|n| n.checked_mul(2))
            .ok_or_else(|| MoonGlobeError::Decode("SLDEM global dimensions overflow".into()))?;
        if bytes.len() != expected {
            return Err(MoonGlobeError::Decode(format!(
                "SLDEM raw size {} != expected {expected}",
                bytes.len()
            )));
        }
        Ok(Self {
            path: raw_path,
            dn: parse_i16_le(&bytes)?,
            cols,
            rows,
            scale_m,
            nodata,
            lon_west_edge_deg,
            lat_north_edge_deg,
            deg_per_px_lon,
            deg_per_px_lat,
        })
    }

    /// Signed lon in -180..180 from east-positive 0..360.
    fn lon_signed(lon_east_deg: f64) -> f64 {
        let mut lon = lon_east_deg.rem_euclid(360.0);
        if lon > 180.0 {
            lon -= 360.0;
        }
        lon
    }

    pub fn contains(&self, lon_east_deg: f64, lat_deg: f64) -> bool {
        let lon = Self::lon_signed(lon_east_deg);
        let lat = lat_deg.clamp(-90.0, 90.0);
        let col = (lon - self.lon_west_edge_deg) / self.deg_per_px_lon;
        let row = (self.lat_north_edge_deg - lat) / self.deg_per_px_lat;
        col >= 0.0 && row >= 0.0 && col < self.cols as f64 && row < self.rows as f64
    }

    fn dn_at(&self, col: u32, row: u32) -> Option<f32> {
        let dn = self.dn[(row * self.cols + col) as usize];
        if dn == self.nodata {
            return None;
        }
        Some(dn as f32 * self.scale_m as f32)
    }

    /// Catmull-Rom bicubic height if inside crop; None if outside or nodata-dominated.
    pub fn try_height_m(&self, lon_east_deg: f64, lat_deg: f64) -> Option<f32> {
        let lon = Self::lon_signed(lon_east_deg);
        let lat = lat_deg.clamp(-90.0, 90.0);
        let x = (lon - self.lon_west_edge_deg) / self.deg_per_px_lon - 0.5;
        let y = (self.lat_north_edge_deg - lat) / self.deg_per_px_lat - 0.5;
        sample_height_bicubic(x, y, self.cols, self.rows, |c, r| self.dn_at(c, r))
    }

    pub fn height_or(&self, lon_east_deg: f64, lat_deg: f64, fallback: f32) -> f32 {
        self.try_height_m(lon_east_deg, lat_deg).unwrap_or(fallback)
    }
}


/// Full SLDEM2015 (±60° lat, 512 ppd). Memory-mapped; does not load 22 GB into RAM.
/// Outside ±60° callers must fall back to LDEM (poles).
#[derive(Debug)]
pub struct GlobalSldem {
    pub path: PathBuf,
    mmap: Mmap,
    pub cols: u32,
    pub rows: u32,
    pub scale_m: f64,
    pub nodata: i16,
    pub lon_west_edge_deg: f64,
    pub lat_north_edge_deg: f64,
    pub deg_per_px_lon: f64,
    pub deg_per_px_lat: f64,
    pub lat_min_deg: f64,
    pub lat_max_deg: f64,
}

impl GlobalSldem {
    pub fn resolve_json_path(assets_root: &Path) -> Option<PathBuf> {
        if let Ok(p) = std::env::var("NOVA_SLDEM_GLOBAL_JSON") {
            let pb = PathBuf::from(p);
            if pb.is_file() {
                return Some(pb);
            }
        }
        let candidates = [
            assets_root.join("sldem").join("sldem2015_512ppd_60n60s.json"),
            assets_root
                .join("..")
                .join("..")
                .join("nova-c-im3-lighting-pass")
                .join("sldem")
                .join("sldem2015_512ppd_60n60s.json"),
        ];
        for c in candidates {
            if c.is_file() {
                return Some(c);
            }
        }
        None
    }

    pub fn load_optional(assets_root: &Path) -> Option<Self> {
        let json_path = Self::resolve_json_path(assets_root)?;
        match Self::load(&json_path) {
            Ok(s) => {
                eprintln!(
                    "SLDEM GLOBAL mmap {}x{} ±{:.0}° from {:?} (ppd~{:.0})",
                    s.cols,
                    s.rows,
                    s.lat_max_deg,
                    s.path,
                    1.0 / s.deg_per_px_lon
                );
                Some(s)
            }
            Err(e) => {
                eprintln!("SLDEM global load skipped: {e}");
                None
            }
        }
    }

    pub fn load(json_path: &Path) -> Result<Self, MoonGlobeError> {
        let meta_txt = std::fs::read_to_string(json_path).map_err(|e| {
            MoonGlobeError::Missing(format!("read SLDEM global json {json_path:?}: {e}"))
        })?;
        let meta: Value = serde_json::from_str(&meta_txt).map_err(|e| {
            MoonGlobeError::Decode(format!("parse SLDEM global json: {e}"))
        })?;
        let cols = meta["cols"].as_u64().ok_or_else(|| MoonGlobeError::Decode("cols".into()))? as u32;
        let rows = meta["rows"].as_u64().ok_or_else(|| MoonGlobeError::Decode("rows".into()))? as u32;
        let scale_m = meta["scale_m"].as_f64().unwrap_or(0.5);
        let nodata = meta["nodata"].as_i64().unwrap_or(-32768) as i16;
        let lon_west_edge_deg = meta["lon_west_edge_deg"]
            .as_f64()
            .ok_or_else(|| MoonGlobeError::Decode("lon_west_edge_deg".into()))?;
        let lat_north_edge_deg = meta["lat_north_edge_deg"]
            .as_f64()
            .ok_or_else(|| MoonGlobeError::Decode("lat_north_edge_deg".into()))?;
        let deg_per_px_lon = meta["deg_per_px_lon"]
            .as_f64()
            .ok_or_else(|| MoonGlobeError::Decode("deg_per_px_lon".into()))?;
        let deg_per_px_lat = meta["deg_per_px_lat"]
            .as_f64()
            .ok_or_else(|| MoonGlobeError::Decode("deg_per_px_lat".into()))?;
        let lat_min_deg = meta["lat_min_deg"].as_f64().unwrap_or(-60.0);
        let lat_max_deg = meta["lat_max_deg"].as_f64().unwrap_or(60.0);
        let raw_path = json_path.with_extension("i16");
        let file = std::fs::File::open(&raw_path).map_err(|e| {
            MoonGlobeError::Missing(format!("open SLDEM global raw {raw_path:?}: {e}"))
        })?;
        let mmap = unsafe { Mmap::map(&file) }.map_err(|e| {
            MoonGlobeError::Decode(format!("mmap SLDEM global: {e}"))
        })?;
        let expected = (cols as usize) * (rows as usize) * 2;
        if mmap.len() != expected {
            return Err(MoonGlobeError::Decode(format!(
                "SLDEM global mmap len {} != expected {expected}",
                mmap.len()
            )));
        }
        Ok(Self {
            path: raw_path,
            mmap,
            cols,
            rows,
            scale_m,
            nodata,
            lon_west_edge_deg,
            lat_north_edge_deg,
            deg_per_px_lon,
            deg_per_px_lat,
            lat_min_deg,
            lat_max_deg,
        })
    }

    fn lon_signed(lon_east_deg: f64) -> f64 {
        let mut lon = lon_east_deg.rem_euclid(360.0);
        if lon > 180.0 {
            lon -= 360.0;
        }
        lon
    }

    fn dn_at(&self, col: u32, row: u32) -> Option<f32> {
        let off = ((row as usize) * (self.cols as usize) + (col as usize)) * 2;
        let dn = i16::from_le_bytes([self.mmap[off], self.mmap[off + 1]]);
        if dn == self.nodata {
            return None;
        }
        Some(dn as f32 * self.scale_m as f32)
    }

    /// Catmull-Rom bicubic height (phase-1 measured-data pass). C1 within cells.
    pub fn try_height_m(&self, lon_east_deg: f64, lat_deg: f64) -> Option<f32> {
        if lat_deg < self.lat_min_deg || lat_deg > self.lat_max_deg {
            return None;
        }
        let lon = Self::lon_signed(lon_east_deg);
        let lat = lat_deg.clamp(-90.0, 90.0);
        let x = (lon - self.lon_west_edge_deg) / self.deg_per_px_lon - 0.5;
        let y = (self.lat_north_edge_deg - lat) / self.deg_per_px_lat - 0.5;
        sample_height_bicubic(x, y, self.cols, self.rows, |c, r| self.dn_at(c, r))
    }
}

/// Prefer SLDEM crop height when the sample falls inside the regional window.
pub fn height_m_sldem_or_ldem(
    lon_east_deg: f64,
    lat_deg: f64,
    sldem: Option<&RegionalSldem>,
    ldem: &GlobalLdem,
) -> f32 {
    height_m_sldem_global_or_regional(lon_east_deg, lat_deg, None, sldem, ldem)
}

/// Prefer full SLDEM2015 (±60°), then regional crop, then LDEM (including poles).
pub fn height_m_sldem_global_or_regional(
    lon_east_deg: f64,
    lat_deg: f64,
    global: Option<&GlobalSldem>,
    regional: Option<&RegionalSldem>,
    ldem: &GlobalLdem,
) -> f32 {
    if let Some(g) = global {
        if let Some(h) = g.try_height_m(lon_east_deg, lat_deg) {
            return h;
        }
    }
    if let Some(s) = regional {
        if let Some(h) = s.try_height_m(lon_east_deg, lat_deg) {
            return h;
        }
    }
    // Poles (|lat|>60°) and any SLDEM gap: LDEM_64 / LDEM_16 already in assets.
    ldem.height_m(lon_east_deg, lat_deg)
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
    let orb_lon = crate::settings::RenderSettings::from_tier(tier).globe_lon_segs;
    let orb_lat = orb_lon / 2;
    let (near_spacing, des_spacing, near_half, des_half) = match tier {
        QualityTier::Low => (0.03, 0.04, 3.0, 5.0),
        QualityTier::Medium => (0.015625, 0.022, 3.5, 6.5),
        QualityTier::High => (0.015625, 0.018, 4.0, 8.0),
        QualityTier::Ultra => (0.0125, 0.015, 4.5, 9.0),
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
    build_ldem_local_patch_ex(dem, None, opts)
}

/// Local collar; when sldem is set, heights prefer the 512 ppd crop (fall back to LDEM).
pub fn build_ldem_local_patch_ex(
    dem: &GlobalLdem,
    sldem: Option<&RegionalSldem>,
    opts: LocalDenseOpts,
) -> Result<CpuMesh, MoonGlobeError> {
    build_ldem_local_patch_ex_f64(dem, sldem, opts).map(|(m, _)| m)
}

/// Local collar returning exact f64 Moon-centered vertex positions alongside the CpuMesh.
pub fn build_ldem_local_patch_ex_f64(
    dem: &GlobalLdem,
    sldem: Option<&RegionalSldem>,
    opts: LocalDenseOpts,
) -> Result<(CpuMesh, Vec<[f64; 3]>), MoonGlobeError> {
    // With SLDEM, allow denser posts so vertex normals carry sub-km crater shape.
    // Native SLDEM2015 is 512 ppd (~0.001953 deg / ~59 m). Allow that floor.
    let min_spacing = if sldem.is_some() { 1.0 / 512.0 } else { 0.005 };
    let spacing = opts.spacing_deg.max(min_spacing);
    let half = opts.half_extent_deg.max(spacing);
    let n = ((2.0 * half / spacing).ceil() as u32).max(2);
    let posts = n + 1;
    if sldem.is_some() {
        eprintln!(
            "collar: SLDEM heights posts={posts}x{posts} spacing_deg={spacing:.5} half_deg={half:.3}"
        );
    }

    let mut positions = Vec::with_capacity((posts * posts) as usize);
    let mut positions_f64 = Vec::with_capacity((posts * posts) as usize);
    let mut uvs = Vec::with_capacity(positions.capacity());

    for j in 0..posts {
        let v = j as f64 / n as f64;
        let lat = opts.center_lat_deg + half - v * 2.0 * half;
        for i in 0..posts {
            let u = i as f64 / n as f64;
            let lon = (opts.center_lon_east_deg - half + u * 2.0 * half).rem_euclid(360.0);
            let h = height_m_sldem_or_ldem(lon, lat, sldem, dem);
            let r = MOON_RADIUS_M + h as f64;
            let dir = latlon_to_unit(lat, lon);
            let p64 = [dir[0] * r, dir[1] * r, dir[2] * r];
            positions_f64.push(p64);
            positions.push([p64[0] as f32, p64[1] as f32, p64[2] as f32]);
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

    Ok((
        CpuMesh {
            vertices,
            indices,
            material: "nasa_lunar_global".into(),
        },
        positions_f64,
    ))
}


/// Camera/site-centered spherical clipmap: nested lat/lon rings so the viewed
/// surface hits SLDEM native spacing (~1/512 deg) without a 20M+ vert disk.
pub fn build_sldem_clipmap_ex(
    dem: &GlobalLdem,
    sldem_global: Option<&GlobalSldem>,
    sldem: Option<&RegionalSldem>,
    center_lat_deg: f64,
    center_lon_east_deg: f64,
) -> Result<CpuMesh, MoonGlobeError> {
    build_sldem_clipmap_ex_f64(dem, sldem_global, sldem, center_lat_deg, center_lon_east_deg, false)
        .map(|(m, _)| m)
}

/// Spherical clipmap returning exact f64 Moon-centered positions alongside the CpuMesh.
/// Includes sub-2 m (~1.23 m) and ~7.4 m near-field inner rings around the active site so
/// GPU triangle heights match CPU `sim::terrain_eval` (L8 .pak DEM + 5–50 m crater bowls)
/// within <= 2–5 mm with zero f32 Moon-radius quantization.
/// Altitude-gated landing collar ring tiers for live descent (< 18 km AGL).
/// Above 3 km AGL the coarse globe + toroidal L8 height/albedo atlas carries full
/// surface relief with zero CPU collar rebuild cost. Below 3 km, only the rings
/// needed for the current altitude are built, keeping total vertices <= ~86k.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CollarTier {
    /// >= 18,000 m AGL: skip CPU landing collar completely (0 verts, 0 ms; keeps 100 km LLO untouched).
    None,
    /// 3,000 m .. 18,000 m AGL: lightweight 946 m / 3.8 km high-alt rings (~20k verts, ±136 km)
    /// so 25-40 km craters (e.g. Reiner at RNG 206 km) never facet into 2 coarse-globe quads.
    High,
    /// 400 m .. 3,000 m AGL: 74 m / 325 m / 1.3 km rings (~23k verts).
    Mid,
    /// 80 m .. 400 m AGL: adds 0.62 m and 7.1 m inner rings (~46k verts).
    Low,
    /// < 80 m AGL: adds 0.23 m innermost pad ring (±10.9 m) for <= 0.5 mm seating (~55k verts).
    Touchdown,
}

impl CollarTier {
    pub const fn for_altitude_m(alt_m: f64) -> Self {
        if alt_m >= 40_000.0 {
            Self::None
        } else if alt_m >= 3_000.0 {
            Self::High
        } else if alt_m >= 400.0 {
            Self::Mid
        } else if alt_m >= 80.0 {
            Self::Low
        } else {
            Self::Touchdown
        }
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::High => "high",
            Self::Mid => "mid",
            Self::Low => "low",
            Self::Touchdown => "touchdown",
        }
    }

    /// Ring table: (spacing_deg, outer_half_extent_deg).
    /// Every descent tier uses strict 2:1 dyadic ring ratios where `N = 2 * outer / spacing`
    /// is a constant multiple of 4 across all rings, so `inner = outer_{k-1}` lands exactly on
    /// integer grid lines `N/4` and `3*N/4` of ring `k` with exact vertex sharing and conforming
    /// T-junction fans extending past the local lunar horizon.
    pub const fn levels(self) -> &'static [(f64, f64)] {
        // HIGH (3..40 km, N=96): ~237 m inner over ±11.4 km -> ±363.9 km (past 220..312 km horizon).
        const HIGH: [(f64, f64); 6] = [
            (4.0 / 512.0, 0.375),
            (8.0 / 512.0, 0.75),
            (16.0 / 512.0, 1.5),
            (32.0 / 512.0, 3.0),
            (64.0 / 512.0, 6.0),
            (128.0 / 512.0, 12.0),
        ];
        // MID (400..3000 m, N=80): ~29.6 m inner over ±1.18 km -> ±151.6 km (past 102 km horizon).
        const MID: [(f64, f64); 8] = [
            (0.5 / 512.0, 20.0 / 512.0),
            (1.0 / 512.0, 40.0 / 512.0),
            (2.0 / 512.0, 80.0 / 512.0),
            (4.0 / 512.0, 160.0 / 512.0),
            (8.0 / 512.0, 320.0 / 512.0),
            (16.0 / 512.0, 640.0 / 512.0),
            (32.0 / 512.0, 1280.0 / 512.0),
            (64.0 / 512.0, 2560.0 / 512.0),
        ];
        // LOW (80..400 m, N=64): ~0.93 m inner over ±15.2 m -> ±60.6 km (past 37 km horizon).
        const LOW: [(f64, f64); 12] = [
            (1.0 / (512.0 * 64.0), 32.0 / (512.0 * 64.0)),
            (2.0 / (512.0 * 64.0), 64.0 / (512.0 * 64.0)),
            (4.0 / (512.0 * 64.0), 128.0 / (512.0 * 64.0)),
            (8.0 / (512.0 * 64.0), 256.0 / (512.0 * 64.0)),
            (16.0 / (512.0 * 64.0), 512.0 / (512.0 * 64.0)),
            (32.0 / (512.0 * 64.0), 1024.0 / (512.0 * 64.0)),
            (64.0 / (512.0 * 64.0), 2048.0 / (512.0 * 64.0)),
            (128.0 / (512.0 * 64.0), 4096.0 / (512.0 * 64.0)),
            (256.0 / (512.0 * 64.0), 8192.0 / (512.0 * 64.0)),
            (512.0 / (512.0 * 64.0), 16384.0 / (512.0 * 64.0)),
            (1024.0 / (512.0 * 64.0), 32768.0 / (512.0 * 64.0)),
            (2048.0 / (512.0 * 64.0), 65536.0 / (512.0 * 64.0)),
        ];
        // TOUCHDOWN (< 80 m, N=72): ~0.23 m inner over ±8.33 m -> ±34.1 km (2x past 16.7 km horizon).
        const TOUCHDOWN: [(f64, f64); 13] = [
            (1.0 / (512.0 * 256.0), 36.0 / (512.0 * 256.0)),
            (2.0 / (512.0 * 256.0), 72.0 / (512.0 * 256.0)),
            (4.0 / (512.0 * 256.0), 144.0 / (512.0 * 256.0)),
            (8.0 / (512.0 * 256.0), 288.0 / (512.0 * 256.0)),
            (16.0 / (512.0 * 256.0), 576.0 / (512.0 * 256.0)),
            (32.0 / (512.0 * 256.0), 1152.0 / (512.0 * 256.0)),
            (64.0 / (512.0 * 256.0), 2304.0 / (512.0 * 256.0)),
            (128.0 / (512.0 * 256.0), 4608.0 / (512.0 * 256.0)),
            (256.0 / (512.0 * 256.0), 9216.0 / (512.0 * 256.0)),
            (512.0 / (512.0 * 256.0), 18432.0 / (512.0 * 256.0)),
            (1024.0 / (512.0 * 256.0), 36864.0 / (512.0 * 256.0)),
            (2048.0 / (512.0 * 256.0), 73728.0 / (512.0 * 256.0)),
            (4096.0 / (512.0 * 256.0), 147456.0 / (512.0 * 256.0)),
        ];
        match self {
            Self::None => &[],
            Self::High => &HIGH,
            Self::Mid => &MID,
            Self::Low => &LOW,
            Self::Touchdown => &TOUCHDOWN,
        }
    }

    /// Return ring levels scaled by `density_scale` while preserving strict 2:1 dyadic parity
    /// (constant grid dimension `N` divisible by 4 across all rings, zero T-junction cracks).
    pub fn scaled_levels(self, density_scale: f32) -> Vec<(f64, f64)> {
        let base = self.levels();
        if base.is_empty() {
            return Vec::new();
        }
        let s = density_scale.clamp(0.5, 1.75) as f64;
        if (s - 1.0).abs() < 0.02 {
            return base.to_vec();
        }
        let n0 = (2.0 * base[0].1 / base[0].0).round();
        let n_scaled = (((n0 * s) / 4.0).round() as i32 * 4).clamp(32, 144) as f64;
        base.iter()
            .map(|&(_sp, outer)| (2.0 * outer / n_scaled, outer))
            .collect()
    }

    /// (snap_quantum_deg, hysteresis_deg) proportional to altitude.
    /// Touchdown keeps the lander within ±3.6 m of the ±8.33 m 0.23 m pad ring.
    pub const fn snap_and_hysteresis_deg(self) -> (f64, f64) {
        match self {
            Self::None => (0.02, 0.0),
            Self::High => (0.25, 0.18),              // ~7.6 km snap, ~5.5 km hysteresis
            Self::Mid => (0.01, 0.007),              // ~303 m snap, ~212 m hysteresis
            Self::Low => (0.00025, 0.00018),         // ~7.6 m snap, ~5.5 m hysteresis
            Self::Touchdown => (0.00012, 0.000085),  // ~3.6 m snap, ~2.6 m hysteresis
        }
    }
}

/// Build the coarse MoonGlobe mesh from already-loaded DEMs (zero disk I/O, zero SHA-256).
pub fn build_moon_globe_from_loaded(
    assets_root: &Path,
    dem: &GlobalLdem,
    sldem_global: Option<&GlobalSldem>,
    coarse: SphereMeshOptions,
) -> Result<MoonGlobe, MoonGlobeError> {
    let albedo_path = assets_root.join(WAC_GLOBAL_ALBEDO_REL);
    if !albedo_path.is_file() {
        return Err(MoonGlobeError::Missing(format!(
            "missing global albedo {albedo_path:?}"
        )));
    }
    let mesh = build_ldem_displaced_sphere_ex(dem, sldem_global, coarse)?;
    Ok(MoonGlobe {
        mesh,
        albedo_path,
        dem_path: dem.path.clone(),
        dem_kind: dem.kind,
        height_min_m: -9_128.0,
        height_max_m: 10_786.0,
    })
}

/// Spherical clipmap returning exact f64 Moon-centered positions alongside the CpuMesh.
/// Includes sub-2 m (~0.23 m / ~0.46 m) near-field inner rings when `include_near_rings`
/// is true; `include_near_rings == false` preserves the exact legacy 4-ring orbital/LLO mesh.
pub fn build_sldem_clipmap_ex_f64(
    dem: &GlobalLdem,
    sldem_global: Option<&GlobalSldem>,
    sldem: Option<&RegionalSldem>,
    center_lat_deg: f64,
    center_lon_east_deg: f64,
    include_near_rings: bool,
) -> Result<(CpuMesh, Vec<[f64; 3]>), MoonGlobeError> {
    const FAR_LEVELS: [(f64, f64); 4] = [
        (1.0 / 512.0, 1.25),
        (2.0 / 512.0, 3.0),
        (4.0 / 512.0, 7.0),
        (16.0 / 512.0, 20.0),
    ];
    let levels: &[(f64, f64)] = if include_near_rings {
        CollarTier::Touchdown.levels()
    } else {
        &FAR_LEVELS
    };
    build_sldem_clipmap_levels_f64(
        dem,
        sldem_global,
        sldem,
        center_lat_deg,
        center_lon_east_deg,
        levels,
        false, // legacy FAR_LEVELS / LLO: bit-identical keep+no weld
    )
}

/// Append downward-extending skirts on every mesh boundary edge.
/// Boundary edges are those referenced by exactly one triangle. Skirt verts are
/// pushed toward the Moon center by a depth that scales with local edge length
/// so both the +/-10 m pad ring and the +/-60 km outer ring hide cracks at grazing
/// angles without introducing visible walls under nadir views.
/// Append downward-extending skirts on every open boundary edge of a collar CpuMesh.
/// MUST be called AFTER L8 height alignment (`align_collar_to_l8_fast`) so skirt
/// vertices stay tucked beneath the surface and never get pulled back up.
pub fn append_collar_edge_skirts_mesh(
    mesh: &mut CpuMesh,
    positions_f64: &mut Vec<[f64; 3]>,
) {
    if mesh.indices.len() < 3 || positions_f64.is_empty() || mesh.vertices.len() != positions_f64.len() {
        return;
    }
    // Zero-hash O(T) boundary edge extraction: each vertex u has <= 6 neighbors v > u
    // on a regular grid (rare spills go to overflow), avoiding SipHash over ~500k half-edges.
    let nv = positions_f64.len();
    #[derive(Clone, Copy)]
    struct VertEdges {
        nbr: [u32; 6],
        cnt: [u8; 6],
        dir: [u8; 6], // 1 if original directed edge was (u -> v), 0 if (v -> u)
        len: u8,
    }
    let mut table = vec![
        VertEdges {
            nbr: [0; 6],
            cnt: [0; 6],
            dir: [0; 6],
            len: 0,
        };
        nv
    ];
    let mut overflow: std::collections::HashMap<(u32, u32), (u8, bool)> =
        std::collections::HashMap::new();
    for tri in mesh.indices.chunks_exact(3) {
        let (a, b, c) = (tri[0], tri[1], tri[2]);
        for (i0, i1) in [(a, b), (b, c), (c, a)] {
            let (u, v, fwd) = if i0 < i1 { (i0, i1, true) } else { (i1, i0, false) };
            let ve = &mut table[u as usize];
            let l = ve.len as usize;
            let mut found = false;
            for k in 0..l {
                if ve.nbr[k] == v {
                    ve.cnt[k] = ve.cnt[k].saturating_add(1);
                    ve.dir[k] = fwd as u8;
                    found = true;
                    break;
                }
            }
            if !found {
                if l < 6 {
                    ve.nbr[l] = v;
                    ve.cnt[l] = 1;
                    ve.dir[l] = fwd as u8;
                    ve.len = (l + 1) as u8;
                } else {
                    let e = overflow.entry((u, v)).or_insert((0, fwd));
                    e.0 = e.0.saturating_add(1);
                    e.1 = fwd;
                }
            }
        }
    }
    let mut boundary: Vec<((u32, u32), (u32, u32))> = Vec::with_capacity(2048);
    for (u_idx, ve) in table.iter().enumerate() {
        let u = u_idx as u32;
        for k in 0..ve.len as usize {
            if ve.cnt[k] == 1 {
                let v = ve.nbr[k];
                let w = if ve.dir[k] != 0 { (u, v) } else { (v, u) };
                boundary.push(((u, v), w));
            }
        }
    }
    for ((u, v), (cnt, fwd)) in overflow {
        if cnt == 1 {
            let w = if fwd { (u, v) } else { (v, u) };
            boundary.push(((u, v), w));
        }
    }
    if boundary.is_empty() {
        return;
    }
    let mut skirt_of: std::collections::HashMap<u32, u32> = std::collections::HashMap::with_capacity(boundary.len());
    let mut next = positions_f64.len() as u32;
    let mut new_verts: Vec<Vertex> = Vec::new();
    let mut new_pos64: Vec<[f64; 3]> = Vec::new();
    let mut new_indices: Vec<u32> = Vec::with_capacity(boundary.len() * 6);
    for (_key, (i0, i1)) in boundary {
        let p0 = positions_f64[i0 as usize];
        let p1 = positions_f64[i1 as usize];
        let edge_len = ((p0[0] - p1[0]).hypot(p0[2] - p1[2])).hypot(p0[1] - p1[1]);
        let mut ensure = |vi: u32| -> u32 {
            if let Some(&s) = skirt_of.get(&vi) {
                return s;
            }
            let p = positions_f64[vi as usize];
            let r = (p[0].hypot(p[2])).hypot(p[1]).max(1.0);
            let depth = (24.0_f64)
                .max(edge_len * 0.65)
                .min(1200.0)
                .min(r * 0.0035);
            let scale = ((r - depth) / r).max(0.985);
            let p64 = [p[0] * scale, p[1] * scale, p[2] * scale];
            let sid = next;
            next += 1;
            let v_orig = mesh.vertices[vi as usize];
            new_pos64.push(p64);
            new_verts.push(Vertex {
                position: [p64[0] as f32, p64[1] as f32, p64[2] as f32],
                normal: v_orig.normal,
                uv: v_orig.uv,
            });
            skirt_of.insert(vi, sid);
            sid
        };
        let s0 = ensure(i0);
        let s1 = ensure(i1);
        new_indices.extend_from_slice(&[i0, i1, s1, i0, s1, s0]);
    }
    mesh.vertices.extend(new_verts);
    positions_f64.extend(new_pos64);
    mesh.indices.extend(new_indices);
}

/// Close the gap between each finer collar ring and the next coarser ring (descent only).
///
/// With the non-overlapping cut the coarse ring starts at its first grid line with
/// cheb >= inner, leaving a gap up to one coarse cell wide. Every open boundary edge of
/// the coarse ring that faces that gap is joined to the finer ring's outer boundary loop
/// by a triangle strip. The strip lies only inside the gap, so it never covers either
/// ring's top surface (no coplanar overlap), and both loops keep their own heights.
/// Midpoint angle of an edge, continuous across the +/-pi seam.
fn seam_safe_mid(a: f64, b: f64) -> f64 {
    let mut m = a + 0.5 * {
        let mut d = (b - a) % std::f64::consts::TAU;
        if d > std::f64::consts::PI {
            d -= std::f64::consts::TAU;
        } else if d < -std::f64::consts::PI {
            d += std::f64::consts::TAU;
        }
        d
    };
    if m > std::f64::consts::PI {
        m -= std::f64::consts::TAU;
    } else if m < -std::f64::consts::PI {
        m += std::f64::consts::TAU;
    }
    m
}

fn stitch_collar_ring_gaps(
    ring_ranges: &[(usize, usize, f64, f64)],
    ring_index_ranges: &[(usize, usize)],
    center_lat_deg: f64,
    center_lon_east_deg: f64,
    positions_f64: &[[f64; 3]],
    indices: &mut Vec<u32>,
) {
    use std::collections::HashMap;
    let two_pi = std::f64::consts::TAU;
    let polar = |vi: u32| -> (f64, f64) {
        let p = positions_f64[vi as usize];
        let r = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt().max(1.0);
        let lat = (p[1] / r).clamp(-1.0, 1.0).asin().to_degrees();
        let lon = p[2].atan2(p[0]).to_degrees().rem_euclid(360.0);
        let mut dlon = lon - center_lon_east_deg;
        if dlon > 180.0 {
            dlon -= 360.0;
        } else if dlon < -180.0 {
            dlon += 360.0;
        }
        let dlat = lat - center_lat_deg;
        (dlat.abs().max(dlon.abs()), dlat.atan2(dlon))
    };
    let ang_diff = |a: f64, b: f64| -> f64 {
        let mut d = (a - b) % two_pi;
        if d > std::f64::consts::PI {
            d -= two_pi;
        } else if d < -std::f64::consts::PI {
            d += two_pi;
        }
        d
    };
    // Only inspect triangles touching the boundary band around `target_cheb +/- band`,
    // cutting HashMap work by ~40x while preserving exact boundary-edge counts.
    let boundary_edges_band =
        |indices: &[u32], (i0, i1): (usize, usize), lo_cheb: f64, hi_cheb: f64| -> Vec<(u32, u32)> {
            let mut count: HashMap<(u32, u32), u32> = HashMap::new();
            let mut cand_tris: Vec<[u32; 3]> = Vec::new();
            for tri in indices[i0..i1].chunks_exact(3) {
                let (a, b, c) = (tri[0], tri[1], tri[2]);
                let ca = polar(a).0;
                let cb = polar(b).0;
                let cc = polar(c).0;
                if (ca >= lo_cheb && ca <= hi_cheb)
                    || (cb >= lo_cheb && cb <= hi_cheb)
                    || (cc >= lo_cheb && cc <= hi_cheb)
                {
                    cand_tris.push([a, b, c]);
                    for (u, v) in [(a, b), (b, c), (c, a)] {
                        *count.entry(if u < v { (u, v) } else { (v, u) }).or_insert(0) += 1;
                    }
                }
            }
            let mut out = Vec::new();
            for [a, b, c] in cand_tris {
                for (u, v) in [(a, b), (b, c), (c, a)] {
                    let key = if u < v { (u, v) } else { (v, u) };
                    if count[&key] == 1 {
                        out.push((u, v));
                    }
                }
            }
            out
        };

    for ri in 0..ring_ranges.len() - 1 {
        let (_f0, _f1, boundary, f_sp) = ring_ranges[ri];
        let (_c0, _c1, c_out, c_sp) = ring_ranges[ri + 1];

        let fine_edges: Vec<(u32, u32)> = boundary_edges_band(
            indices,
            ring_index_ranges[ri],
            boundary - f_sp * 4.0,
            boundary + f_sp * 4.0,
        )
            .into_iter()
            .filter(|&(a, b)| {
                (polar(a).0 - boundary).abs() <= f_sp * 1.5
                    && (polar(b).0 - boundary).abs() <= f_sp * 1.5
            })
            .collect();
        if fine_edges.len() < 4 {
            continue;
        }
        // Undirected adjacency: boundary-edge orientation follows triangle winding and is
        // not consistent on every ring, so walk neighbours rather than directed edges.
        let mut adj: HashMap<u32, Vec<u32>> = HashMap::new();
        for &(a, b) in &fine_edges {
            adj.entry(a).or_default().push(b);
            adj.entry(b).or_default().push(a);
        }
        let mut loop_v: Vec<u32> = Vec::with_capacity(fine_edges.len());
        if adj.values().all(|v| v.len() == 2) {
            let start = fine_edges[0].0;
            let mut prev = u32::MAX;
            let mut cur = start;
            loop {
                loop_v.push(cur);
                let nb = &adj[&cur];
                let next = if nb[0] != prev { nb[0] } else { nb[1] };
                prev = cur;
                cur = next;
                if cur == start || loop_v.len() > fine_edges.len() {
                    break;
                }
            }
        }
        if loop_v.len() != fine_edges.len() {
            continue;
        }
        let m = loop_v.len();
        let loop_ang: Vec<f64> = loop_v.iter().map(|&v| polar(v).1).collect();
        let mut turn = 0.0;
        for k in 0..m {
            turn += ang_diff(loop_ang[(k + 1) % m], loop_ang[k]);
        }
        let ccw = turn >= 0.0;
        // Loop vertex at or just before angle t along the loop direction.
        let locate = |t: f64| -> usize {
            for k in 0..m {
                let a = loop_ang[k];
                let b = loop_ang[(k + 1) % m];
                let span = if ccw { ang_diff(b, a) } else { ang_diff(a, b) };
                let rel = if ccw { ang_diff(t, a) } else { ang_diff(a, t) };
                if span > 1e-12 && rel >= -1e-9 && rel <= span + 1e-9 {
                    if rel > span - 1e-9 {
                        return (k + 1) % m;
                    }
                    return k;
                }
            }
            0
        };

        let coarse_edges: Vec<(u32, u32)> = boundary_edges_band(
            indices,
            ring_index_ranges[ri + 1],
            boundary - c_sp * 2.0,
            boundary + c_sp * 4.0,
        )
            .into_iter()
            .filter(|&(a, b)| {
                let ca = polar(a).0;
                let cb = polar(b).0;
                ca >= boundary - 1e-12
                    && cb >= boundary - 1e-12
                    && ca <= boundary + c_sp * 1.18
                    && cb <= boundary + c_sp * 1.18
                    && ca < c_out - c_sp * 0.5
                    && cb < c_out - c_sp * 0.5
            })
            .collect();

        let mut add: Vec<u32> = Vec::new();
        // Stitch in angle order: consecutive coarse boundary edges then share their
        // junction vertex on the fine loop, so the strip has no gaps or overlaps.
        let mut coarse_edges = coarse_edges;
        coarse_edges.sort_by(|&(p0, q0), &(p1, q1)| {
            let m0 = seam_safe_mid(polar(p0).1, polar(q0).1);
            let m1 = seam_safe_mid(polar(p1).1, polar(q1).1);
            m0.total_cmp(&m1)
        });
        // Fine-loop vertex reached at the end of the previous coarse edge.
        // The fine loop is counter-clockwise; coarse inner boundary edges run clockwise,
        // so visit coarse edges in decreasing angle and walk the loop forward.
        coarse_edges.reverse();
        let nce = coarse_edges.len();
        // Oriented so each edge runs p -> q with decreasing angle (opposite the ccw
        // fine loop). Consecutive edges in this order share a junction vertex, and the
        // chain runs from locate(p) backward along the loop to locate(q).
        let oriented: Vec<(u32, u32)> = coarse_edges
            .iter()
            .map(|&(p, q)| if ang_diff(polar(q).1, polar(p).1) <= 0.0 { (p, q) } else { (q, p) })
            .collect();
        for (_ei, &(p, q)) in oriented.iter().enumerate() {
            let kp = locate(polar(p).1);
            let kq = locate(polar(q).1);
            // Previous vertex along the loop is on the far side of p; step forward one if
            // locate landed on the near side... locate returns the vertex at or before t,
            // so kp is just past p when walking backward. Walk backward kp -> kq.
            let mut chain: Vec<usize> = vec![kp];
            let mut k = kp;
            let mut guard = 0;
            while k != kq && guard <= m {
                k = if ccw { (k + m - 1) % m } else { (k + 1) % m };
                chain.push(k);
                guard += 1;
            }
            let _ = nce;
            // Zipper polygon [p, chain vertices..., q]; fan from p.
            let mut poly: Vec<u32> = vec![p];
            for &kk in &chain {
                let v = loop_v[kk];
                if v != p && v != q && *poly.last().unwrap() != v {
                    poly.push(v);
                }
            }
            if *poly.last().unwrap() != q {
                poly.push(q);
            }
            for kk in 1..poly.len() - 1 {
                let (b, c) = (poly[kk], poly[kk + 1]);
                add.extend_from_slice(&[poly[0], c, b]);
            }
        }
        indices.extend(add);
    }
}

/// Returns true iff `levels` forms a strict 2:1 dyadic hierarchy with a constant
/// grid count `N >= 8` divisible by 4 across every ring.
pub fn is_strict_dyadic_levels(levels: &[(f64, f64)]) -> bool {
    if levels.is_empty() {
        return false;
    }
    let n0_f = 2.0 * levels[0].1 / levels[0].0;
    let n0 = n0_f.round();
    if (n0_f - n0).abs() > 1e-5 || n0 < 8.0 || (n0 as u32) % 4 != 0 {
        return false;
    }
    for k in 1..levels.len() {
        let (sp_prev, out_prev) = levels[k - 1];
        let (sp, out) = levels[k];
        let nk_f = 2.0 * out / sp;
        if (nk_f - n0).abs() > 1e-5 {
            return false;
        }
        if (sp - 2.0 * sp_prev).abs() > 1e-12 * sp.max(1.0)
            || (out - 2.0 * out_prev).abs() > 1e-12 * out.max(1.0)
        {
            return false;
        }
    }
    true
}

/// Snap every odd 2:1 T-junction boundary vertex `(mid, e0, e1)` to the exact linear
/// midpoint position and normalized average normal of its two adjacent coarse vertices.
pub fn resnap_collar_t_junctions(
    mesh: &mut CpuMesh,
    pos64: &mut [[f64; 3]],
    t_junctions: &[(u32, u32, u32)],
) {
    for &(mid, e0, e1) in t_junctions {
        let (mi, i0, i1) = (mid as usize, e0 as usize, e1 as usize);
        if mi >= pos64.len() || i0 >= pos64.len() || i1 >= pos64.len() {
            continue;
        }
        let p0 = pos64[i0];
        let p1 = pos64[i1];
        let pm = [
            0.5 * (p0[0] + p1[0]),
            0.5 * (p0[1] + p1[1]),
            0.5 * (p0[2] + p1[2]),
        ];
        pos64[mi] = pm;
        mesh.vertices[mi].position = [pm[0] as f32, pm[1] as f32, pm[2] as f32];

        let n0 = mesh.vertices[i0].normal;
        let n1 = mesh.vertices[i1].normal;
        let nx = n0[0] + n1[0];
        let ny = n0[1] + n1[1];
        let nz = n0[2] + n1[2];
        let nl = (nx * nx + ny * ny + nz * nz).sqrt();
        if nl > 1e-6 {
            mesh.vertices[mi].normal = [nx / nl, ny / nl, nz / nl];
        }
    }
}

/// Recompute smooth area-weighted surface normals in f64 from current `pos64` (MUST be
/// called BEFORE `append_collar_edge_skirts_mesh`) and re-snap all 2:1 T-junction midpoints
/// and normals so seam height error is 0.0 m and seam normals are continuous.
pub fn recompute_collar_normals_and_resnap(
    mesh: &mut CpuMesh,
    pos64: &mut [[f64; 3]],
    t_junctions: &[(u32, u32, u32)],
) {
    // Snap midpoint positions before accumulating face normals so zero-area sliver drift stays 0.
    for &(mid, e0, e1) in t_junctions {
        let (mi, i0, i1) = (mid as usize, e0 as usize, e1 as usize);
        if mi >= pos64.len() || i0 >= pos64.len() || i1 >= pos64.len() {
            continue;
        }
        let p0 = pos64[i0];
        let p1 = pos64[i1];
        let pm = [0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1]), 0.5 * (p0[2] + p1[2])];
        pos64[mi] = pm;
        mesh.vertices[mi].position = [pm[0] as f32, pm[1] as f32, pm[2] as f32];
    }
    let nv = pos64.len();
    let mut acc = vec![[0.0_f64; 3]; nv];
    for tri in mesh.indices.chunks_exact(3) {
        let (a, b, c) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if a >= nv || b >= nv || c >= nv {
            continue;
        }
        let p0 = pos64[a];
        let p1 = pos64[b];
        let p2 = pos64[c];
        let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
        let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
        let mut fn_v = [
            e1[1] * e2[2] - e1[2] * e2[1],
            e1[2] * e2[0] - e1[0] * e2[2],
            e1[0] * e2[1] - e1[1] * e2[0],
        ];
        if fn_v[0] * p0[0] + fn_v[1] * p0[1] + fn_v[2] * p0[2] < 0.0 {
            fn_v = [-fn_v[0], -fn_v[1], -fn_v[2]];
        }
        for idx in [a, b, c] {
            acc[idx][0] += fn_v[0];
            acc[idx][1] += fn_v[1];
            acc[idx][2] += fn_v[2];
        }
    }
    for (i, n_sum) in acc.iter().enumerate() {
        let len = (n_sum[0] * n_sum[0] + n_sum[1] * n_sum[1] + n_sum[2] * n_sum[2]).sqrt();
        if len > 1e-12 {
            mesh.vertices[i].normal = [
                (n_sum[0] / len) as f32,
                (n_sum[1] / len) as f32,
                (n_sum[2] / len) as f32,
            ];
        } else {
            let p = pos64[i];
            let r = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt().max(1.0);
            mesh.vertices[i].normal = [(p[0] / r) as f32, (p[1] / r) as f32, (p[2] / r) as f32];
        }
    }
    resnap_collar_t_junctions(mesh, pos64, t_junctions);
}

/// Build a strict 2:1 dyadic spherical collar with exact shared boundary vertices,
/// conforming 3-triangle T-junction fans (0 open interior edges, 0 duplicate seam vertices,
/// 0.0 m step across every ring transition), and singularity-free tangent-plane projection
/// for polar latitudes (`|center_lat_deg| > 60 deg`).
pub fn build_dyadic_collar_with_tjunctions(
    dem: &GlobalLdem,
    sldem_global: Option<&GlobalSldem>,
    sldem: Option<&RegionalSldem>,
    center_lat_deg: f64,
    center_lon_east_deg: f64,
    levels: &[(f64, f64)],
) -> Result<(CpuMesh, Vec<[f64; 3]>, Vec<(u32, u32, u32)>), MoonGlobeError> {
    let n = (2.0 * levels[0].1 / levels[0].0).round() as usize;
    let posts = n + 1;
    let lo = n / 4;
    let hi = (3 * n) / 4;

    let use_tangent = center_lat_deg.abs() > 60.0;
    let up = latlon_to_unit(center_lat_deg, center_lon_east_deg);
    let east_raw = [-up[2], 0.0, up[0]];
    let east_len = (east_raw[0] * east_raw[0] + east_raw[2] * east_raw[2]).sqrt();
    let east = if east_len > 1e-6 {
        [east_raw[0] / east_len, 0.0, east_raw[2] / east_len]
    } else {
        [1.0, 0.0, 0.0]
    };
    let north = [
        up[1] * east[2] - up[2] * east[1],
        up[2] * east[0] - up[0] * east[2],
        up[0] * east[1] - up[1] * east[0],
    ];

    let dir_and_latlon = |dlat_deg: f64, dlon_deg: f64| -> ([f64; 3], f64, f64) {
        if use_tangent {
            let ex = dlon_deg.to_radians();
            let ny = dlat_deg.to_radians();
            let vx = up[0] + east[0] * ex + north[0] * ny;
            let vy = up[1] + east[1] * ex + north[1] * ny;
            let vz = up[2] + east[2] * ex + north[2] * ny;
            let len = (vx * vx + vy * vy + vz * vz).sqrt().max(1e-12);
            let d = [vx / len, vy / len, vz / len];
            let lat = d[1].clamp(-1.0, 1.0).asin().to_degrees();
            let lon = d[2].atan2(d[0]).to_degrees().rem_euclid(360.0);
            (d, lat, lon)
        } else {
            let lat = (center_lat_deg + dlat_deg).clamp(-89.9, 89.9);
            let lon = (center_lon_east_deg + dlon_deg).rem_euclid(360.0);
            let (slat, clat) = lat.to_radians().sin_cos();
            let (slon, clon) = lon.to_radians().sin_cos();
            ([clat * clon, slat, clat * slon], lat, lon)
        }
    };

    let mut positions_f64: Vec<[f64; 3]> = Vec::new();
    let mut vertices: Vec<Vertex> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();
    let mut t_junctions: Vec<(u32, u32, u32)> = Vec::new();
    let mut prev_grid: Option<Vec<u32>> = None;

    for (ri, &(_spacing, outer)) in levels.iter().enumerate() {
        let mut cur_grid = vec![u32::MAX; posts * posts];
        let step_d = (2.0 * outer) / (n as f64);

        // Reuse exact even outer-perimeter vertex indices from ring ri - 1 on ring ri's inner hole edge.
        if let Some(ref pg) = prev_grid {
            // Top inner edge (j = lo, i = lo..=hi) -> fine top (j = 0, i = 2*(i-lo))
            for i in lo..=hi {
                let fi = 2 * (i - lo);
                cur_grid[lo * posts + i] = pg[fi];
                cur_grid[hi * posts + i] = pg[n * posts + fi];
            }
            // Left & right inner edges (i = lo / hi, j = lo..=hi) -> fine left/right
            for j in lo..=hi {
                let fj = 2 * (j - lo);
                cur_grid[j * posts + lo] = pg[fj * posts];
                cur_grid[j * posts + hi] = pg[fj * posts + n];
            }
            // Collect all odd T-junction triplets (mid, e0, e1) along ring ri - 1's outer perimeter.
            for i in lo..hi {
                let fi = 2 * (i - lo);
                t_junctions.push((pg[fi + 1], pg[fi], pg[fi + 2]));
                let bot = n * posts;
                t_junctions.push((pg[bot + fi + 1], pg[bot + fi], pg[bot + fi + 2]));
            }
            for j in lo..hi {
                let fj = 2 * (j - lo);
                t_junctions.push((pg[(fj + 1) * posts], pg[fj * posts], pg[(fj + 2) * posts]));
                t_junctions.push((
                    pg[(fj + 1) * posts + n],
                    pg[fj * posts + n],
                    pg[(fj + 2) * posts + n],
                ));
            }
        }

        // Allocate new vertices strictly outside the inner hole (and not already shared from prev_grid).
        for j in 0..posts {
            let dlat = outer - (j as f64) * step_d;
            for i in 0..posts {
                let in_hole = ri > 0 && i > lo && i < hi && j > lo && j < hi;
                if in_hole {
                    continue;
                }
                let cell = j * posts + i;
                if cur_grid[cell] != u32::MAX {
                    continue;
                }
                let dlon = -outer + (i as f64) * step_d;
                let (d, lat, lon) = dir_and_latlon(dlat, dlon);
                let h = height_m_sldem_global_or_regional(lon, lat, sldem_global, sldem, dem);
                let r = MOON_RADIUS_M + h as f64;
                let p64 = [d[0] * r, d[1] * r, d[2] * r];
                let id = positions_f64.len() as u32;
                positions_f64.push(p64);
                vertices.push(Vertex {
                    position: [p64[0] as f32, p64[1] as f32, p64[2] as f32],
                    normal: [d[0] as f32, d[1] as f32, d[2] as f32],
                    uv: [(lon / 360.0) as f32, ((90.0 - lat) / 180.0) as f32],
                });
                cur_grid[cell] = id;
            }
        }

        // Emit outward CCW triangles; use conforming 3-triangle 2:1 fans on the 4 strips touching the hole.
        for j in 0..n {
            for i in 0..n {
                if ri > 0 && i >= lo && i < hi && j >= lo && j < hi {
                    continue;
                }
                let i00 = cur_grid[j * posts + i];
                let i10 = cur_grid[j * posts + i + 1];
                let i01 = cur_grid[(j + 1) * posts + i];
                let i11 = cur_grid[(j + 1) * posts + i + 1];
                if let Some(ref pg) = prev_grid {
                    if j + 1 == lo && i >= lo && i < hi {
                        let m = pg[2 * (i - lo) + 1];
                        indices.extend_from_slice(&[i00, i01, m, i00, m, i10, i10, m, i11]);
                        continue;
                    }
                    if j == hi && i >= lo && i < hi {
                        let m = pg[n * posts + 2 * (i - lo) + 1];
                        indices.extend_from_slice(&[i00, i01, m, m, i01, i11, m, i11, i10]);
                        continue;
                    }
                    if i + 1 == lo && j >= lo && j < hi {
                        let m = pg[(2 * (j - lo) + 1) * posts];
                        indices.extend_from_slice(&[i00, i01, m, i00, m, i10, m, i01, i11]);
                        continue;
                    }
                    if i == hi && j >= lo && j < hi {
                        let m = pg[(2 * (j - lo) + 1) * posts + n];
                        indices.extend_from_slice(&[i00, m, i10, m, i11, i10, m, i01, i11]);
                        continue;
                    }
                }
                indices.extend_from_slice(&[i00, i01, i10, i10, i01, i11]);
            }
        }
        prev_grid = Some(cur_grid);
    }

    let mut mesh = CpuMesh {
        vertices,
        indices,
        material: "nasa_lunar_global".into(),
    };
    recompute_collar_normals_and_resnap(&mut mesh, &mut positions_f64, &t_junctions);
    Ok((mesh, positions_f64, t_junctions))
}

/// Build an altitude-gated spherical clipmap from an explicit ring table.
/// Uses exact 2:1 dyadic vertex sharing + conforming T-junction fans whenever `seam_weld`
/// is true and `levels` is strictly dyadic; falls back to legacy stitching otherwise.
pub fn build_sldem_clipmap_levels_f64(
    dem: &GlobalLdem,
    sldem_global: Option<&GlobalSldem>,
    sldem: Option<&RegionalSldem>,
    center_lat_deg: f64,
    center_lon_east_deg: f64,
    levels: &[(f64, f64)],
    seam_weld: bool,
) -> Result<(CpuMesh, Vec<[f64; 3]>), MoonGlobeError> {
    if seam_weld && is_strict_dyadic_levels(levels) {
        let (mesh, pos64, _tj) = build_dyadic_collar_with_tjunctions(
            dem,
            sldem_global,
            sldem,
            center_lat_deg,
            center_lon_east_deg,
            levels,
        )?;
        return Ok((mesh, pos64));
    }
    let mut positions: Vec<[f32; 3]> = Vec::new();
    let mut positions_f64: Vec<[f64; 3]> = Vec::new();
    let mut uvs: Vec<[f32; 2]> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();
    let mut inner = 0.0_f64;
    // (vert_start, vert_end, outer_half_extent_deg, spacing_deg) per ring for seam welding.
    let mut ring_ranges: Vec<(usize, usize, f64, f64)> = Vec::with_capacity(levels.len());
    // (index_start, index_end) per ring, parallel to ring_ranges.
    let mut ring_index_ranges: Vec<(usize, usize)> = Vec::with_capacity(levels.len());

    let n_threads = std::thread::available_parallelism()
        .map(|p| p.get().min(8))
        .unwrap_or(1);

    for &(spacing, outer) in levels {
        let spacing = spacing.max(1.0 / (512.0 * 256.0));
        let n = ((2.0 * outer / spacing).ceil() as u32).max(2);
        let posts = n + 1;
        let inv_n = 1.0 / (n as f64);
        let base = positions.len() as u32;
        let mut local_index = vec![u32::MAX; (posts * posts) as usize];

        // Pre-pass: assign compact indices for kept annulus posts (fast pure-math loop).
        let mut live = 0_u32;
        let mut row_counts = vec![0_u32; posts as usize];
        for j in 0..posts {
            let v = (j as f64) * inv_n;
            let dlat = outer - v * 2.0 * outer;
            let adlat = dlat.abs();
            let row_off = (j * posts) as usize;
            let mut rc = 0_u32;
            for i in 0..posts {
                let u = (i as f64) * inv_n;
                let dlon = -outer + u * 2.0 * outer;
                let cheb = adlat.max(dlon.abs());
                // Descent (seam_weld): exclusive annulus kills the ruler-edged
                // z-fight ribbon. Legacy LLO FAR_LEVELS keeps the historical
                // half-spacing overlap for 0-pixel parity.
                // Overlap outer ring by half a cell (same as FAR_LEVELS) so there is
                // NEVER a 1-cell empty gap between rings; inner-overlap verts tuck
                // cleanly under the finer ring via post-L8-align downward skirts.
                // Descent (seam_weld): keep only posts at cheb >= inner, so the coarse ring
                // never lies coplanar on top of the finer ring (the half-cell overlap drew
                // dashed z-fighting streaks). The <=1 coarse-cell gap that remains is closed
                // by stitch_collar_ring_gaps() with a non-overlapping strip to the fine
                // ring's outer edge. Legacy LLO FAR_LEVELS keeps the half-spacing overlap.
                let keep = if inner <= 0.0 {
                    cheb <= outer + 1e-9
                } else if seam_weld {
                    cheb <= outer + 1e-9 && cheb >= inner - 1e-12
                } else {
                    cheb <= outer + 1e-9 && cheb > inner - spacing * 0.5
                };
                if keep {
                    local_index[row_off + i as usize] = base + live;
                    live += 1;
                    rc += 1;
                }
            }
            row_counts[j as usize] = rc;
        }

        let live_usize = live as usize;
        positions.resize(base as usize + live_usize, [0.0; 3]);
        positions_f64.resize(base as usize + live_usize, [0.0; 3]);
        uvs.resize(base as usize + live_usize, [0.0; 2]);

        let pos_slice = &mut positions[base as usize..];
        let pos64_slice = &mut positions_f64[base as usize..];
        let uv_slice = &mut uvs[base as usize..];

        // Compute prefix offsets per row so rows can be filled independently in parallel.
        let mut row_starts = Vec::with_capacity(posts as usize);
        let mut acc = 0usize;
        for &rc in &row_counts {
            row_starts.push(acc);
            acc += rc as usize;
        }

        let fill_row = |j: u32,
                        out_p: &mut [[f32; 3]],
                        out_p64: &mut [[f64; 3]],
                        out_uv: &mut [[f32; 2]]| {
            let v = (j as f64) * inv_n;
            let dlat = outer - v * 2.0 * outer;
            let lat = (center_lat_deg + dlat).clamp(-89.9, 89.9);
            let lat_rad = lat.to_radians();
            let (slat, clat) = lat_rad.sin_cos();
            let uv_v = ((90.0 - lat) / 180.0) as f32;
            let row_off = (j * posts) as usize;
            let mut k = 0usize;
            for i in 0..posts {
                if local_index[row_off + i as usize] == u32::MAX {
                    continue;
                }
                let u = (i as f64) * inv_n;
                let dlon = -outer + u * 2.0 * outer;
                let lon = (center_lon_east_deg + dlon).rem_euclid(360.0);
                let h = height_m_sldem_global_or_regional(lon, lat, sldem_global, sldem, dem);
                let r = MOON_RADIUS_M + h as f64;
                let (slon, clon) = lon.to_radians().sin_cos();
                let p64 = [clat * clon * r, slat * r, clat * slon * r];
                out_p64[k] = p64;
                out_p[k] = [p64[0] as f32, p64[1] as f32, p64[2] as f32];
                out_uv[k] = [(lon / 360.0) as f32, uv_v];
                k += 1;
            }
        };

        if n_threads > 1 && live_usize >= 8_192 {
            let rows_per_chunk = (posts as usize).div_ceil(n_threads);
            let mut p_rem = pos_slice;
            let mut p64_rem = pos64_slice;
            let mut uv_rem = uv_slice;
            let mut chunks = Vec::with_capacity(n_threads);
            let mut r0 = 0usize;
            while r0 < posts as usize {
                let r1 = (r0 + rows_per_chunk).min(posts as usize);
                let start_v = row_starts[r0];
                let end_v = if r1 < posts as usize {
                    row_starts[r1]
                } else {
                    live_usize
                };
                let len = end_v - start_v;
                let (p_head, p_tail) = p_rem.split_at_mut(len);
                let (p64_head, p64_tail) = p64_rem.split_at_mut(len);
                let (uv_head, uv_tail) = uv_rem.split_at_mut(len);
                p_rem = p_tail;
                p64_rem = p64_tail;
                uv_rem = uv_tail;
                chunks.push((r0, r1, start_v, p_head, p64_head, uv_head));
                r0 = r1;
            }
            let row_starts_ref = &row_starts;
            let row_counts_ref = &row_counts;
            let local_index_ref = &local_index;
            std::thread::scope(|s| {
                for (r0, r1, chunk_base, p_ch, p64_ch, uv_ch) in chunks {
                    s.spawn(move || {
                        for j in r0..r1 {
                            let rc = row_counts_ref[j] as usize;
                            if rc == 0 {
                                continue;
                            }
                            let off = row_starts_ref[j] - chunk_base;
                            let v = (j as f64) * inv_n;
                            let dlat = outer - v * 2.0 * outer;
                            let lat = (center_lat_deg + dlat).clamp(-89.9, 89.9);
                            let (slat, clat) = lat.to_radians().sin_cos();
                            let uv_v = ((90.0 - lat) / 180.0) as f32;
                            let row_off = j * (posts as usize);
                            let mut k = 0usize;
                            for i in 0..posts {
                                if local_index_ref[row_off + i as usize] == u32::MAX {
                                    continue;
                                }
                                let u = (i as f64) * inv_n;
                                let dlon = -outer + u * 2.0 * outer;
                                let lon = (center_lon_east_deg + dlon).rem_euclid(360.0);
                                let h = height_m_sldem_global_or_regional(
                                    lon,
                                    lat,
                                    sldem_global,
                                    sldem,
                                    dem,
                                );
                                let r = MOON_RADIUS_M + h as f64;
                                let (slon, clon) = lon.to_radians().sin_cos();
                                let p64 = [clat * clon * r, slat * r, clat * slon * r];
                                p64_ch[off + k] = p64;
                                p_ch[off + k] = [p64[0] as f32, p64[1] as f32, p64[2] as f32];
                                uv_ch[off + k] = [(lon / 360.0) as f32, uv_v];
                                k += 1;
                            }
                        }
                    });
                }
            });
        } else {
            for j in 0..posts {
                let rc = row_counts[j as usize] as usize;
                if rc == 0 {
                    continue;
                }
                let off = row_starts[j as usize];
                fill_row(
                    j,
                    &mut pos_slice[off..off + rc],
                    &mut pos64_slice[off..off + rc],
                    &mut uv_slice[off..off + rc],
                );
            }
        }

        let ring_index_start = indices.len();
        indices.reserve(live_usize * 6);
        for j in 0..n {
            let r0 = (j * posts) as usize;
            let r1 = ((j + 1) * posts) as usize;
            for i in 0..n {
                let ii = i as usize;
                let i00 = local_index[r0 + ii];
                let i10 = local_index[r0 + ii + 1];
                let i01 = local_index[r1 + ii];
                let i11 = local_index[r1 + ii + 1];
                if i00 == u32::MAX || i10 == u32::MAX || i01 == u32::MAX || i11 == u32::MAX {
                    continue;
                }
                indices.push(i00);
                indices.push(i01);
                indices.push(i10);
                indices.push(i10);
                indices.push(i01);
                indices.push(i11);
            }
        }
        ring_ranges.push((base as usize, positions.len(), outer, spacing));
        ring_index_ranges.push((ring_index_start, indices.len()));
        inner = outer;
    }
    if positions.is_empty() {
        return Err(MoonGlobeError::Decode("clipmap produced no verts".into()));
    }

    // Weld coarse-ring verts just outside each Chebyshev boundary onto the finer
    // ring's outer-edge radius so T-junctions cannot bridge crater bowls as a
    // straight light-grey ribbon (CPU + GPU share the same welded positions).
    // Strictly off for legacy FAR_LEVELS / 100 km LLO (seam_weld=false).
    if seam_weld && ring_ranges.len() >= 2 {
        for ri in 0..ring_ranges.len() - 1 {
            let (f0, f1, boundary, f_sp) = ring_ranges[ri];
            let (c0, c1, _c_out, c_sp) = ring_ranges[ri + 1];
            let band = (c_sp * 1.05).max(1e-9);
            let mut fine_edge: Vec<([f64; 3], f64)> = Vec::new();
            for vi in f0..f1 {
                let uv = uvs[vi];
                let lon = (uv[0] as f64) * 360.0;
                let lat = 90.0 - (uv[1] as f64) * 180.0;
                let dlat = lat - center_lat_deg;
                let mut dlon = lon - center_lon_east_deg;
                if dlon > 180.0 {
                    dlon -= 360.0;
                } else if dlon < -180.0 {
                    dlon += 360.0;
                }
                let cheb = dlat.abs().max(dlon.abs());
                if (cheb - boundary).abs() <= f_sp * 0.75 + 1e-12 {
                    let r = (positions_f64[vi][0].hypot(positions_f64[vi][2])).hypot(positions_f64[vi][1]);
                    fine_edge.push((positions_f64[vi], r));
                }
            }
            if fine_edge.is_empty() {
                continue;
            }
            for vi in c0..c1 {
                let uv = uvs[vi];
                let lon = (uv[0] as f64) * 360.0;
                let lat = 90.0 - (uv[1] as f64) * 180.0;
                let dlat = lat - center_lat_deg;
                let mut dlon = lon - center_lon_east_deg;
                if dlon > 180.0 {
                    dlon -= 360.0;
                } else if dlon < -180.0 {
                    dlon += 360.0;
                }
                let cheb = dlat.abs().max(dlon.abs());
                if cheb > boundary - 1e-12 && cheb <= boundary + band {
                    let p = positions_f64[vi];
                    // Identical CPU height evaluation at this lon/lat (same fn as ring fill).
                    let h = height_m_sldem_global_or_regional(
                        lon, lat, sldem_global, sldem, dem,
                    ) as f64;
                    let target_r = MOON_RADIUS_M + h;
                    let mut best_r = target_r;
                    let mut best_d2 = f64::MAX;
                    for (fp, fr) in &fine_edge {
                        let dx = p[0] - fp[0];
                        let dy = p[1] - fp[1];
                        let dz = p[2] - fp[2];
                        let d2 = dx * dx + dy * dy + dz * dz;
                        if d2 < best_d2 {
                            best_d2 = d2;
                            best_r = *fr;
                        }
                    }
                    let spacing_m = c_sp * MOON_RADIUS_M * std::f64::consts::PI / 180.0;
                    let use_r = if best_d2 < (spacing_m * 0.35).powi(2) {
                        best_r
                    } else {
                        target_r
                    };
                    let len = (p[0].hypot(p[2])).hypot(p[1]).max(1.0);
                    let scale = use_r / len;
                    let p64 = [p[0] * scale, p[1] * scale, p[2] * scale];
                    positions_f64[vi] = p64;
                    positions[vi] = [p64[0] as f32, p64[1] as f32, p64[2] as f32];
                }
            }
        }
    }

    if seam_weld && ring_ranges.len() >= 2 {
        stitch_collar_ring_gaps(
            &ring_ranges,
            &ring_index_ranges,
            center_lat_deg,
            center_lon_east_deg,
            &positions_f64,
            &mut indices,
        );
    }

    // Note: downward edge skirts are appended AFTER align_collar_to_l8_fast in lookdev.rs
    // via append_collar_edge_skirts_mesh so L8 height alignment never pulls skirt verts
    // back up to the surface.

    // Analytical DEM normals on all clipmap verts (parallelized across CPU cores).
    let mut vertices = vec![
        Vertex {
            position: [0.0; 3],
            normal: [0.0; 3],
            uv: [0.0; 2],
        };
        positions.len()
    ];
    if n_threads > 1 && positions.len() >= 16_384 {
        let chunk_sz = positions.len().div_ceil(n_threads);
        let pos_ref = &positions;
        let uv_ref = &uvs;
        std::thread::scope(|s| {
            for (ci, v_chunk) in vertices.chunks_mut(chunk_sz).enumerate() {
                let start = ci * chunk_sz;
                s.spawn(move || {
                    for (k, vtx) in v_chunk.iter_mut().enumerate() {
                        let idx = start + k;
                        let uv = uv_ref[idx];
                        let lon = (uv[0] as f64) * 360.0;
                        let lat = 90.0 - (uv[1] as f64) * 180.0;
                        vtx.position = pos_ref[idx];
                        vtx.normal = analytical_sldem_normal(dem, sldem_global, lon, lat, 1.0);
                        vtx.uv = uv;
                    }
                });
            }
        });
    } else {
        for i in 0..positions.len() {
            let uv = uvs[i];
            let lon = (uv[0] as f64) * 360.0;
            let lat = 90.0 - (uv[1] as f64) * 180.0;
            vertices[i] = Vertex {
                position: positions[i],
                normal: analytical_sldem_normal(dem, sldem_global, lon, lat, 1.0),
                uv,
            };
        }
    }

    Ok((
        CpuMesh {
            vertices,
            indices,
            material: "nasa_lunar_global".into(),
        },
        positions_f64,
    ))
}

pub fn load_moon_globe_with_lod(
    assets_root: &Path,
    lod: &GlobeLod,
) -> Result<(MoonGlobe, Option<CpuMesh>), MoonGlobeError> {
    load_moon_globe_with_lod_f64(assets_root, lod, false)
        .map(|(g, local)| (g, local.map(|(m, _)| m)))
}

pub fn load_moon_globe_with_lod_f64(
    assets_root: &Path,
    lod: &GlobeLod,
    include_near_rings: bool,
) -> Result<(MoonGlobe, Option<(CpuMesh, Vec<[f64; 3]>)>), MoonGlobeError> {
    let dem = GlobalLdem::load_preferred(assets_root)?;
    // Full ±60° SLDEM2015 when converted; else regional crop; poles stay LDEM.
    let sldem_global = GlobalSldem::load_optional(assets_root);
    let sldem = if sldem_global.is_none() {
        RegionalSldem::load_optional(assets_root)
    } else {
        None
    };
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
    let mesh = build_ldem_displaced_sphere_ex(&dem, sldem_global.as_ref(), lod.coarse)?;
    // Descent/LLO: denser collar when SLDEM is present so mesh normals resolve
    // sub-km craters (LDEM_64 alone is too soft at 12-100 km).
    let local = match lod.local {
        Some(opts) => {
            if (sldem_global.is_some() || sldem.is_some())
                && matches!(lod.band, GlobeLodBand::Descent | GlobeLodBand::Near)
            {
                // t151/t152: whole visible surface at SLDEM detail via clipmap LOD.
                // Native 1/512 deg near the site; coarser rings out to 24 deg.
                Some(build_sldem_clipmap_ex_f64(
                    &dem,
                    sldem_global.as_ref(),
                    sldem.as_ref(),
                    opts.center_lat_deg,
                    opts.center_lon_east_deg,
                    include_near_rings,
                )?)
            } else {
                Some(build_ldem_local_patch_ex_f64(&dem, sldem.as_ref(), opts)?)
            }
        }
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

/// World-space normal map using SLDEM2015 where available (±60°), LDEM at poles.
pub fn build_sldem_world_normal_map(
    dem: &GlobalLdem,
    sldem_global: Option<&GlobalSldem>,
    width: u32,
    height: u32,
    baseline_posts: f64,
) -> (u32, u32, Vec<u8>) {
    let post_deg = 1.0 / 512.0;
    let base_deg = (baseline_posts * post_deg).max(post_deg);
    let r_m = MOON_RADIUS_M;
    let mut out = vec![0u8; (width * height * 4) as usize];
    for j in 0..height {
        let lat = 90.0 - (j as f64 + 0.5) / height as f64 * 180.0;
        let lat_c = lat.clamp(-89.9, 89.9);
        let cos_lat = lat_c.to_radians().cos().max(0.02);
        for i in 0..width {
            let lon = (i as f64 + 0.5) / width as f64 * 360.0;
            let h_e = height_m_sldem_global_or_regional(lon + base_deg, lat_c, sldem_global, None, dem) as f64;
            let h_w = height_m_sldem_global_or_regional(lon - base_deg, lat_c, sldem_global, None, dem) as f64;
            let lat_n = (lat_c + base_deg).min(90.0);
            let lat_s = (lat_c - base_deg).max(-90.0);
            let h_n = height_m_sldem_global_or_regional(lon, lat_n, sldem_global, None, dem) as f64;
            let h_s = height_m_sldem_global_or_regional(lon, lat_s, sldem_global, None, dem) as f64;
            let dx_e = 2.0 * base_deg.to_radians() * r_m * cos_lat;
            let dx_n = (lat_n - lat_s).to_radians() * r_m;
            let slope_e = (h_e - h_w) / dx_e.max(1.0);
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

/// World-space unit normal from Catmull-Rom SLDEM/LDEM heights (f64 slopes).
/// Prefer this over f32 triangle cross-products near grazing sun angles.
pub fn analytical_sldem_normal(
    dem: &GlobalLdem,
    sldem_global: Option<&GlobalSldem>,
    lon_east_deg: f64,
    lat_deg: f64,
    baseline_posts: f64,
) -> [f32; 3] {
    let post_deg = 1.0 / 512.0;
    let base_deg = (baseline_posts * post_deg).max(post_deg);
    let lat_c = lat_deg.clamp(-89.9, 89.9);
    let lon = lon_east_deg.rem_euclid(360.0);
    let cos_lat = lat_c.to_radians().cos().max(0.02);
    let h_e = height_m_sldem_global_or_regional(lon + base_deg, lat_c, sldem_global, None, dem) as f64;
    let h_w = height_m_sldem_global_or_regional(lon - base_deg, lat_c, sldem_global, None, dem) as f64;
    let lat_n = (lat_c + base_deg).min(90.0);
    let lat_s = (lat_c - base_deg).max(-90.0);
    let h_n = height_m_sldem_global_or_regional(lon, lat_n, sldem_global, None, dem) as f64;
    let h_s = height_m_sldem_global_or_regional(lon, lat_s, sldem_global, None, dem) as f64;
    let r_m = MOON_RADIUS_M;
    let dx_e = 2.0 * base_deg.to_radians() * r_m * cos_lat;
    let dx_n = (lat_n - lat_s).to_radians() * r_m;
    let slope_e = (h_e - h_w) / dx_e.max(1.0);
    let slope_n = (h_n - h_s) / dx_n.max(1.0);
    let la = lat_c.to_radians();
    let lo = lon.to_radians();
    let up = [la.cos() * lo.cos(), la.sin(), la.cos() * lo.sin()];
    let east = [-lo.sin(), 0.0, lo.cos()];
    let north = [-la.sin() * lo.cos(), la.cos(), -la.sin() * lo.sin()];
    let mut n = [0.0f64; 3];
    for k in 0..3 {
        n[k] = up[k] - east[k] * slope_e - north[k] * slope_n;
    }
    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-12);
    [(n[0] / len) as f32, (n[1] / len) as f32, (n[2] / len) as f32]
}

/// Site-centered SLDEM height atlas for fragment-rate analytical normals.
/// Heights are Catmull-Rom sampled from global SLDEM2015 (±60°, LDEM poles).
/// At size=8192 and half_extent=8° the texel pitch matches ~59 m/px (1/512°).
pub fn build_sldem_local_height_map(
    dem: &GlobalLdem,
    sldem_global: Option<&GlobalSldem>,
    center_lat_deg: f64,
    center_lon_east_deg: f64,
    half_extent_deg: f64,
    size: u32,
) -> (u32, u32, Vec<f32>) {
    let size = size.max(64);
    let half = half_extent_deg.max(0.1);
    let lon0 = center_lon_east_deg - half;
    let lat_north = center_lat_deg + half;
    let deg_per_px = (2.0 * half) / size as f64;
    let mut out = vec![0.0f32; (size * size) as usize];
    for j in 0..size {
        let lat = (lat_north - (j as f64 + 0.5) * deg_per_px).clamp(-89.9, 89.9);
        for i in 0..size {
            let lon = (lon0 + (i as f64 + 0.5) * deg_per_px).rem_euclid(360.0);
            out[(j * size + i) as usize] =
                height_m_sldem_global_or_regional(lon, lat, sldem_global, None, dem);
        }
    }
    (size, size, out)
}

pub fn build_ldem_displaced_sphere(
    dem: &GlobalLdem,
    opts: SphereMeshOptions,
) -> Result<CpuMesh, MoonGlobeError> {
    build_ldem_displaced_sphere_ex(dem, None, opts)
}

pub fn build_ldem_displaced_sphere_ex(
    dem: &GlobalLdem,
    sldem_global: Option<&GlobalSldem>,
    opts: SphereMeshOptions,
) -> Result<CpuMesh, MoonGlobeError> {
    let n_lon = opts.lon_segments.max(8);
    let n_lat = opts.lat_segments.max(4);
    if sldem_global.is_some() {
        eprintln!("coarse sphere: SLDEM2015 heights ±60° (LDEM poles)");
    }

    let mut positions: Vec<[f32; 3]> = Vec::with_capacity(((n_lon + 1) * (n_lat + 1)) as usize);
    let mut uvs: Vec<[f32; 2]> = Vec::with_capacity(positions.capacity());

    for j in 0..=n_lat {
        let v = j as f64 / n_lat as f64;
        let lat = 90.0 - v * 180.0;
        for i in 0..=n_lon {
            let u = i as f64 / n_lon as f64;
            let lon = u * 360.0;
            let h = height_m_sldem_global_or_regional(lon, lat, sldem_global, None, dem);
            let r = MOON_RADIUS_M + h as f64;
            let dir = latlon_to_unit(lat, lon);
            positions.push([
                (dir[0] * r) as f32,
                (dir[1] * r) as f32,
                (dir[2] * r) as f32,
            ]);
            uvs.push([u as f32, v as f32]);
        }
    }

    let idx = |i: u32, j: u32| -> u32 { j * (n_lon + 1) + i };
    let mut normals = vec![[0.0_f32; 3]; positions.len()];
    for j in 0..=n_lat {
        for i in 0..=n_lon {
            let i0 = idx(i, j) as usize;
            let i_wrap = i % n_lon;
            let il = idx((i_wrap + n_lon - 1) % n_lon, j) as usize;
            let ir = idx((i_wrap + 1) % n_lon, j) as usize;
            let jd = idx(i_wrap, j.saturating_sub(1)) as usize;
            let ju = idx(i_wrap, (j + 1).min(n_lat)) as usize;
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

#[derive(Clone)]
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
    let sldem_global = GlobalSldem::load_optional(assets_root);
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
    let mesh = build_ldem_displaced_sphere_ex(&dem, sldem_global.as_ref(), opts)?;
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
    fn lookdev_nac_patch_disabled_in_all_bands() {
        // 340caa3 / t157: Reiner Gamma NAC 2 m is no longer drawn. The continuous
        // SLDEM clipmap / globe is the lunar surface in every LOD band.
        assert!(!crate::lookdev_includes_nac_for_band(GlobeLodBand::Descent));
        assert!(!crate::lookdev_includes_nac_for_band(GlobeLodBand::Near));
        assert!(!crate::lookdev_includes_nac_for_band(GlobeLodBand::Orbital));
    }

    #[test]
    fn touchdown_collar_has_zero_unstitched_interior_edges() {
        use std::collections::HashMap;
        // Synthetic flat GlobalLdem so the test runs fast and deterministically without disk I/O.
        let dem = GlobalLdem {
            kind: GlobalDemKind::Ldem16,
            path: PathBuf::from("synthetic"),
            dn: vec![0i16; 5760 * 2880],
            spec: DemGridSpec::ldem16(),
        };
        let center_lat = 7.5_f64;
        let center_lon = 301.1_f64; // -58.9 E
        let (mesh, pos_f64) = build_sldem_clipmap_levels_f64(
            &dem,
            None,
            None,
            center_lat,
            center_lon,
            CollarTier::Touchdown.levels(),
            true,
        )
        .expect("build Touchdown collar");

        let mut edge_counts: HashMap<(u32, u32), u32> = HashMap::new();
        for tri in mesh.indices.chunks_exact(3) {
            for (u, v) in [(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])] {
                let key = if u < v { (u, v) } else { (v, u) };
                *edge_counts.entry(key).or_insert(0) += 1;
            }
        }
        let levels = CollarTier::Touchdown.levels();
        let outer_half = levels.last().unwrap().1;
        let outer_sp = levels.last().unwrap().0;
        let cheb = |vi: u32| -> f64 {
            let p = pos_f64[vi as usize];
            let r = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt().max(1.0);
            let lat = (p[1] / r).clamp(-1.0, 1.0).asin().to_degrees();
            let lon = p[2].atan2(p[0]).to_degrees().rem_euclid(360.0);
            let mut dlon = lon - center_lon;
            if dlon > 180.0 {
                dlon -= 360.0;
            } else if dlon < -180.0 {
                dlon += 360.0;
            }
            (lat - center_lat).abs().max(dlon.abs())
        };
        let mut interior_open = Vec::new();
        for (&(u, v), &cnt) in &edge_counts {
            if cnt == 1 {
                let cu = cheb(u);
                let cv = cheb(v);
                // Any open edge not on the outermost perimeter is an unstitched interior ring seam.
                if cu < outer_half - outer_sp * 1.5 || cv < outer_half - outer_sp * 1.5 {
                    interior_open.push((u, v, cu, cv));
                }
            }
        }
        assert!(
            interior_open.is_empty(),
            "CollarTier::Touchdown has {} unstitched interior edges (first 5: {:?})",
            interior_open.len(),
            &interior_open[..interior_open.len().min(5)]
        );
    }



    #[test]
    fn collar_ring_stitch_and_skirts_have_zero_interior_gaps() {
        let root = assets_root();
        let Ok(dem) = GlobalLdem::load_preferred(&root) else {
            return;
        };
        for tier in [CollarTier::High, CollarTier::Mid, CollarTier::Low] {
            let (mut mesh, mut pos64) = build_sldem_clipmap_levels_f64(
                &dem,
                None,
                None,
                7.5,
                301.1,
                tier.levels(),
                true,
            )
            .expect("build collar");
            let max_outer = tier.levels().last().unwrap().1;
            // Count open boundary edges strictly inside the outermost ring (ring seams).
            let mut edge_cnt: std::collections::HashMap<(u32, u32), u32> = std::collections::HashMap::new();
            for tri in mesh.indices.chunks_exact(3) {
                for (a, b) in [(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])] {
                    let k = if a < b { (a, b) } else { (b, a) };
                    *edge_cnt.entry(k).or_insert(0) += 1;
                }
            }
            let mut interior_open = 0usize;
            for (&(a, b), &cnt) in &edge_cnt {
                if cnt == 1 {
                    let cheb = |v: u32| -> f64 {
                        let p = pos64[v as usize];
                        let r = (p[0].hypot(p[2])).hypot(p[1]).max(1.0);
                        let lat = (p[1] / r).clamp(-1.0, 1.0).asin().to_degrees();
                        let lon = p[2].atan2(p[0]).to_degrees().rem_euclid(360.0);
                        let mut dlon = lon - 301.1;
                        if dlon > 180.0 { dlon -= 360.0; } else if dlon < -180.0 { dlon += 360.0; }
                        (lat - 7.5).abs().max(dlon.abs())
                    };
                    if cheb(a) < max_outer * 0.90 && cheb(b) < max_outer * 0.90 {
                        interior_open += 1;
                    }
                }
            }
            assert_eq!(
                interior_open, 0,
                "CollarTier::{:?} has {} unstitched interior ring-seam edges (causes horizontal terrain tears)",
                tier, interior_open
            );
            let before = mesh.indices.len();
            append_collar_edge_skirts_mesh(&mut mesh, &mut pos64);
            assert!(mesh.indices.len() > before, "outer skirts must be appended");
        }
    }

    #[test]
    fn dyadic_collar_tjunction_height_and_normal_continuity() {
        let root = assets_root();
        let Ok(dem) = GlobalLdem::load_preferred(&root) else {
            return;
        };
        let sites = [
            ("PDI_13_87km", 7.5, 316.6),      // ~472 km east of Reiner Gamma (HDG 268°)
            ("Nobile_SouthPole", -85.2, 53.5), // South Pole high-relief crater rim
        ];
        for (name, lat, lon) in sites {
            for tier in [
                CollarTier::High,
                CollarTier::Mid,
                CollarTier::Low,
                CollarTier::Touchdown,
            ] {
                let levels = tier.levels();
                assert!(
                    is_strict_dyadic_levels(levels),
                    "{name} CollarTier::{tier:?} is not strictly 2:1 dyadic"
                );
                for k in 1..levels.len() {
                    let ratio = levels[k].0 / levels[k - 1].0;
                    assert!(
                        ratio <= 2.0001,
                        "{name} CollarTier::{tier:?} ring ratio {ratio} > 2.0"
                    );
                }
                let (mesh, pos64, tj) =
                    build_dyadic_collar_with_tjunctions(&dem, None, None, lat, lon, levels)
                        .expect("build dyadic collar");
                assert!(!tj.is_empty(), "{name} {tier:?} must have T-junction triplets");
                let mut worst_h_err_m = 0.0_f64;
                let mut min_n_dot = 1.0_f32;
                for &(mid, e0, e1) in &tj {
                    let pm = pos64[mid as usize];
                    let p0 = pos64[e0 as usize];
                    let p1 = pos64[e1 as usize];
                    let mx = 0.5 * (p0[0] + p1[0]);
                    let my = 0.5 * (p0[1] + p1[1]);
                    let mz = 0.5 * (p0[2] + p1[2]);
                    let err = ((pm[0] - mx).powi(2) + (pm[1] - my).powi(2) + (pm[2] - mz).powi(2)).sqrt();
                    worst_h_err_m = worst_h_err_m.max(err);
                    let n0 = mesh.vertices[e0 as usize].normal;
                    let n1 = mesh.vertices[e1 as usize].normal;
                    let nx = n0[0] + n1[0];
                    let ny = n0[1] + n1[1];
                    let nz = n0[2] + n1[2];
                    let nl = (nx * nx + ny * ny + nz * nz).sqrt().max(1e-6);
                    let nm = mesh.vertices[mid as usize].normal;
                    let d = (nm[0] * nx + nm[1] * ny + nm[2] * nz) / nl;
                    min_n_dot = min_n_dot.min(d);
                }
                assert!(
                    worst_h_err_m < 1e-3,
                    "{name} {tier:?} T-junction height error {worst_h_err_m} m >= 1e-3 m"
                );
                assert!(
                    min_n_dot > 0.9999,
                    "{name} {tier:?} T-junction normal dot {min_n_dot} <= 0.9999"
                );

                // Verify zero open interior edges (strict manifoldness across every 2:1 boundary).
                let mut edge_cnt: std::collections::HashMap<(u32, u32), u32> =
                    std::collections::HashMap::new();
                for tri in mesh.indices.chunks_exact(3) {
                    for (a, b) in [(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])] {
                        let k = if a < b { (a, b) } else { (b, a) };
                        *edge_cnt.entry(k).or_insert(0) += 1;
                    }
                }
                let n = (2.0 * levels[0].1 / levels[0].0).round() as usize;
                let outer_ring_verts = 4 * n;
                let open_edges = edge_cnt.values().filter(|&&c| c == 1).count();
                assert_eq!(
                    open_edges, outer_ring_verts,
                    "{name} {tier:?} open_edges={open_edges} != outer perimeter {outer_ring_verts}"
                );
            }
        }
    }

    #[test]
    fn wac_deshade_eliminates_180_and_270_meridian_seams() {
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets");
        let wac_path = root.join(WAC_GLOBAL_ALBEDO_REL);
        if !wac_path.is_file() {
            return;
        }
        let Ok(dem) = GlobalLdem::load_ldem16(&root) else {
            return;
        };
        let img = image::open(&wac_path).expect("open WAC").to_rgba8();
        let (w, h) = img.dimensions();
        let mut buf = img.into_raw();

        let seam_corr_and_diff = |data: &[u8], x_seam: u32| -> (f64, f64) {
            let mut xs = Vec::new();
            let mut ys = Vec::new();
            let mut lsum = 0.0_f64;
            let mut rsum = 0.0_f64;
            let mut cnt = 0.0_f64;
            let y0 = (h as f64 * (30.0 / 180.0)) as u32;
            let y1 = (h as f64 * (150.0 / 180.0)) as u32;
            let xl = (x_seam + w - 1) % w;
            let xr = x_seam % w;
            for y in y0..y1 {
                let lv = data[((y * w + xl) * 4) as usize] as f64;
                let rv = data[((y * w + xr) * 4) as usize] as f64;
                xs.push(lv);
                ys.push(rv);
                for dx in 4..36 {
                    lsum += data[((y * w + (x_seam + w - dx) % w) * 4) as usize] as f64;
                    rsum += data[((y * w + (x_seam + dx) % w) * 4) as usize] as f64;
                    cnt += 1.0;
                }
            }
            let mx = xs.iter().sum::<f64>() / xs.len() as f64;
            let my = ys.iter().sum::<f64>() / ys.len() as f64;
            let mut num = 0.0_f64;
            let mut vx = 0.0_f64;
            let mut vy = 0.0_f64;
            for (&a, &b) in xs.iter().zip(ys.iter()) {
                num += (a - mx) * (b - my);
                vx += (a - mx).powi(2);
                vy += (b - my).powi(2);
            }
            let r = num / (vx * vy).sqrt().max(1e-9);
            (r, (rsum - lsum) / cnt.max(1.0))
        };

        let (r270_before, d270_before) = seam_corr_and_diff(&buf, (w * 3) / 4);
        let (r180_before, d180_before) = seam_corr_and_diff(&buf, w / 2);
        let (r300_before, d300_before) = seam_corr_and_diff(&buf, (w * 5) / 6);
        deshade_wac_global_albedo(&mut buf, w, h, &dem);
        let (r270_after, d270_after) = seam_corr_and_diff(&buf, (w * 3) / 4);
        let (r180_after, d180_after) = seam_corr_and_diff(&buf, w / 2);
        let (r300_after, d300_after) = seam_corr_and_diff(&buf, (w * 5) / 6);
        eprintln!(
            "WAC_DESHADE 270E: r {r270_before:.3} -> {r270_after:.3}, diff {d270_before:+.2} -> {d270_after:+.2} DN | 180E: r {r180_before:.3} -> {r180_after:.3}, diff {d180_before:+.2} -> {d180_after:+.2} DN | 300E: r {r300_before:.3} -> {r300_after:.3}, diff {d300_before:+.2} -> {d300_after:+.2} DN"
        );
        assert!(r270_after > 0.60, "270E seam correlation too low: {r270_after:.3}");
        assert!(r180_after > 0.60, "180E seam correlation too low: {r180_after:.3}");
        assert!(r300_after > 0.60, "300E seam correlation too low: {r300_after:.3}");
        assert!(d270_after.abs() < 1.5, "270E seam mean step too high: {d270_after:+.2} DN");
        assert!(d180_after.abs() < 1.5, "180E seam mean step too high: {d180_after:+.2} DN");
        assert!(d300_after.abs() < 1.5, "300E seam mean step too high: {d300_after:+.2} DN");

        // Regression check for 04c (lon=300E): assert consistent < 1.5 DN step across vertical strips
        // (checks 10 latitude strips across lat +55..-40 matching 04c y=80..1020).
        let x300 = (w * 5) / 6;
        let y_top = (h as f64 * (35.0 / 180.0)) as u32;
        let y_bot = (h as f64 * (130.0 / 180.0)) as u32;
        let strip_h = ((y_bot - y_top) / 10).max(1);
        let mut strip_steps = Vec::with_capacity(10);
        for k in 0..10 {
            let ya = y_top + k * strip_h;
            let yb = (ya + strip_h).min(y_bot);
            let mut lsum = 0.0_f64;
            let mut rsum = 0.0_f64;
            let mut cnt = 0.0_f64;
            for y in ya..yb {
                for dx in 1..=6u32 {
                    let xl = (x300 + w - dx) % w;
                    let xr = (x300 + dx - 1) % w;
                    lsum += buf[((y * w + xl) * 4) as usize] as f64;
                    rsum += buf[((y * w + xr) * 4) as usize] as f64;
                    cnt += 1.0;
                }
            }
            strip_steps.push((rsum - lsum) / cnt.max(1.0));
        }
        let mean_strip_step = strip_steps.iter().sum::<f64>() / strip_steps.len() as f64;
        assert!(
            mean_strip_step.abs() < 1.5,
            "04c 300E 10-strip mean step too high: {mean_strip_step:+.2} DN (strips={strip_steps:?})"
        );
    }
}

/// Remove the opposing 180-degree baked solar-azimuth shading zones (`[0..180]`, `[180..270]`,
/// `[270..360]` east longitude) and narrow vertical LROC WAC push-broom / 60-degree mosaic seams
/// (including `lon = 300E / 60W` visible in `04c`) from NASA's LROC WAC 100 m Global Morphology
/// Basemap using periodic east-west LDEM slope regression, coherent vertical-swath destriping,
/// and smooth cross-meridian gain equalization.
pub fn deshade_wac_global_albedo(wac_rgba: &mut [u8], w: u32, h: u32, ldem: &GlobalLdem) {
    let wu = w as usize;
    let hu = h as usize;
    if wu < 64 || hu < 32 || wac_rgba.len() < wu * hu * 4 {
        return;
    }
    let x180 = wu / 2;
    let x270 = (wu * 3) / 4;

    // 1. Precompute periodic east-west terrain slope sx = dh / dx_m from GlobalLdem.
    let mut sx = vec![0.0_f32; wu * hu];
    let deg_per_px = 360.0 / wu as f64;
    for y in 0..hu {
        let lat = 90.0 - ((y as f64 + 0.5) / hu as f64) * 180.0;
        let cos_lat = lat.to_radians().cos().abs().max(0.18);
        let dx_m = (2.0 * deg_per_px).to_radians() * MOON_RADIUS_M * cos_lat;
        let row_off = y * wu;
        for x in 0..wu {
            let lon_l = (((x + wu - 1) % wu) as f64 + 0.5) * deg_per_px;
            let lon_r = (((x + 1) % wu) as f64 + 0.5) * deg_per_px;
            let hl = ldem.height_m(lon_l, lat) as f64;
            let hr = ldem.height_m(lon_r, lat) as f64;
            sx[row_off + x] = ((hr - hl) / dx_m).clamp(-0.65, 0.65) as f32;
        }
    }

    // 2. Regress log(linear_lum) against sx independently per solar-azimuth zone over mid-latitudes.
    let zones = [(0usize, x180), (x180, x270), (x270, wu)];
    let mut k_zone = [0.0_f64; 3];
    let y_lo = (hu as f64 * (25.0 / 180.0)) as usize;
    let y_hi = (hu as f64 * (155.0 / 180.0)) as usize;
    for (zi, &(xa, xb)) in zones.iter().enumerate() {
        let mut s_sum = 0.0_f64;
        let mut y_sum = 0.0_f64;
        let mut ss_sum = 0.0_f64;
        let mut sy_sum = 0.0_f64;
        let mut n = 0.0_f64;
        for y in (y_lo..y_hi).step_by(2) {
            let row_off = y * wu;
            for x in (xa..xb).step_by(2) {
                let s = sx[row_off + x] as f64;
                if s.abs() > 0.35 {
                    continue;
                }
                let p = (row_off + x) * 4;
                let lum_srgb = (0.2126 * wac_rgba[p] as f64
                    + 0.7152 * wac_rgba[p + 1] as f64
                    + 0.0722 * wac_rgba[p + 2] as f64)
                    / 255.0;
                if lum_srgb < 0.04 || lum_srgb > 0.92 {
                    continue;
                }
                let ly = (lum_srgb.powf(2.2)).ln();
                s_sum += s;
                y_sum += ly;
                ss_sum += s * s;
                sy_sum += s * ly;
                n += 1.0;
            }
        }
        if n > 100.0 {
            let ms = s_sum / n;
            let my = y_sum / n;
            let var_s = (ss_sum / n - ms * ms).max(1e-9);
            let cov = sy_sum / n - ms * my;
            k_zone[zi] = (cov / var_s).clamp(-6.5, 6.5);
        }
    }

    // 3. Divide out the baked slope shading smoothly across each zone (attenuated near poles).
    let mut lin_buf = vec![0.0_f32; wu * hu * 3];
    for y in 0..hu {
        let lat = 90.0 - ((y as f64 + 0.5) / hu as f64) * 180.0;
        let polar_fade = ((78.0 - lat.abs()) / 18.0).clamp(0.0, 1.0);
        let row_off = y * wu;
        for x in 0..wu {
            let zi = if x < x180 {
                0
            } else if x < x270 {
                1
            } else {
                2
            };
            let s = (sx[row_off + x] as f64).clamp(-0.40, 0.40);
            let inv_shade = (-k_zone[zi] * s * polar_fade).clamp(-1.35, 1.35).exp() as f32;
            let p4 = (row_off + x) * 4;
            let p3 = (row_off + x) * 3;
            for c in 0..3 {
                let v = (wac_rgba[p4 + c] as f32 / 255.0).powf(2.2) * inv_shade;
                lin_buf[p3 + c] = v.clamp(0.0, 1.25);
            }
        }
    }

    // 4. Broad cross-meridian gain equalization across all major 60/90-deg LROC WAC mosaic seams
    //    (0, 60, 90, 120, 180, 240, 270, 300 E) matching regional tile brightness smoothly across ±96 px.
    let half_band = 96usize;
    let seam_xs = [
        0usize,
        wu / 6,
        wu / 4,
        wu / 3,
        x180,
        (wu * 2) / 3,
        x270,
        (wu * 5) / 6,
    ];
    for &xs in &seam_xs {
        let mut raw_log_ratio = vec![0.0_f32; hu];
        for y in 0..hu {
            let row_off = y * wu;
            let mut ls = 0.0_f32;
            let mut rs = 0.0_f32;
            for dx in 2..=36 {
                let xl = (xs + wu - dx) % wu;
                let xr = (xs + dx - 1) % wu;
                ls += lin_buf[(row_off + xl) * 3 + 1];
                rs += lin_buf[(row_off + xr) * 3 + 1];
            }
            if ls > 1e-4 && rs > 1e-4 {
                raw_log_ratio[y] = ((rs / ls).ln()).clamp(-0.55, 0.55);
            }
        }
        // Box-smooth vertically (±16 rows) so craters straddling the seam keep their true contrast.
        let mut sm_log = vec![0.0_f32; hu];
        for y in 0..hu {
            let ya = y.saturating_sub(16);
            let yb = (y + 16).min(hu - 1);
            let mut acc = 0.0_f32;
            for yy in ya..=yb {
                acc += raw_log_ratio[yy];
            }
            sm_log[y] = acc / (yb - ya + 1) as f32;
        }
        for y in 0..hu {
            let row_off = y * wu;
            let lr = sm_log[y];
            for dx in 0..half_band {
                let t = 1.0 - (dx as f32 + 0.5) / half_band as f32;
                let w_cos = 0.5 * (1.0 - (std::f32::consts::PI * t).cos());
                let g_left = (0.5 * lr * w_cos).exp();
                let g_right = (-0.5 * lr * w_cos).exp();
                let xl = (xs + wu - 1 - dx) % wu;
                let xr = (xs + dx) % wu;
                for c in 0..3 {
                    lin_buf[(row_off + xl) * 3 + c] *= g_left;
                    lin_buf[(row_off + xr) * 3 + c] *= g_right;
                }
            }
            // Gentle 2-px cross-seam anti-artifact filter right on the mosaic cut line.
            let xl1 = (xs + wu - 2) % wu;
            let xl0 = (xs + wu - 1) % wu;
            let xr0 = xs % wu;
            let xr1 = (xs + 1) % wu;
            for c in 0..3 {
                let a = lin_buf[(row_off + xl1) * 3 + c];
                let b = lin_buf[(row_off + xl0) * 3 + c];
                let d = lin_buf[(row_off + xr0) * 3 + c];
                let e = lin_buf[(row_off + xr1) * 3 + c];
                lin_buf[(row_off + xl0) * 3 + c] = 0.20 * a + 0.50 * b + 0.30 * d;
                lin_buf[(row_off + xr0) * 3 + c] = 0.30 * b + 0.50 * d + 0.20 * e;
            }
        }
    }

    // 5. Two-pass latitude-varying narrow vertical-swath destriping: remove persistent orbital
    //    push-broom stripes & immediate-seam ridges (such as the ~14 px dark swath + bright ridge
    //    at lon = 300E / 60W in 04c) without disturbing regional mare/highland contrast or craters.
    for _pass in 0..2 {
        let win_h = 36usize;
        let inv_win_h = 1.0 / (2 * win_h + 1) as f32;
        let mut h_resid = vec![0.0_f32; wu * hu];
        let mut row_log = vec![0.0_f32; wu];
        let mut pref = vec![0.0_f32; wu + 2 * win_h + 2];
        for y in 0..hu {
            let row_off = y * wu;
            for x in 0..wu {
                row_log[x] = lin_buf[(row_off + x) * 3 + 1].max(1e-4).ln();
            }
            pref[0] = 0.0;
            for i in 0..(wu + 2 * win_h) {
                let x = (i + wu - win_h) % wu;
                pref[i + 1] = pref[i] + row_log[x];
            }
            for x in 0..wu {
                let base = (pref[x + 2 * win_h + 1] - pref[x]) * inv_win_h;
                h_resid[row_off + x] = (row_log[x] - base).clamp(-0.28, 0.28);
            }
        }
        // Smooth h_resid vertically over ±140 rows (~17.5 deg latitude) per column.
        let win_v = 140usize;
        let mut col_pref = vec![0.0_f32; hu + 1];
        for x in 0..wu {
            col_pref[0] = 0.0;
            for y in 0..hu {
                col_pref[y + 1] = col_pref[y] + h_resid[y * wu + x];
            }
            for y in 0..hu {
                let lat = 90.0 - ((y as f64 + 0.5) / hu as f64) * 180.0;
                let pf = ((78.0 - lat.abs()) / 14.0).clamp(0.0, 1.0) as f32;
                if pf <= 0.001 {
                    continue;
                }
                let ya = y.saturating_sub(win_v);
                let yb = (y + win_v + 1).min(hu);
                let mean_r = (col_pref[yb] - col_pref[ya]) / (yb - ya).max(1) as f32;
                let mag = (mean_r.abs() - 0.002).max(0.0);
                let b = (mean_r.signum() * mag).clamp(-0.28, 0.28) * pf;
                if b.abs() > 1e-4 {
                    let g = (-b).exp();
                    let p3 = (y * wu + x) * 3;
                    lin_buf[p3] = (lin_buf[p3] * g).clamp(0.0, 1.25);
                    lin_buf[p3 + 1] = (lin_buf[p3 + 1] * g).clamp(0.0, 1.25);
                    lin_buf[p3 + 2] = (lin_buf[p3 + 2] * g).clamp(0.0, 1.25);
                }
            }
        }
    }

    // 6. Write back to sRGB RGBA8.
    for i in 0..(wu * hu) {
        for c in 0..3 {
            let srgb = lin_buf[i * 3 + c].clamp(0.0, 1.0).powf(1.0 / 2.2);
            wac_rgba[i * 4 + c] = (srgb * 255.0).round().clamp(0.0, 255.0) as u8;
        }
    }
}
