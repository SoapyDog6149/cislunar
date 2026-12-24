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
pub fn build_sldem_clipmap_ex_f64(
    dem: &GlobalLdem,
    sldem_global: Option<&GlobalSldem>,
    sldem: Option<&RegionalSldem>,
    center_lat_deg: f64,
    center_lon_east_deg: f64,
    include_near_rings: bool,
) -> Result<(CpuMesh, Vec<[f64; 3]>), MoonGlobeError> {
    // (spacing_deg, outer_half_extent_deg).
    // Budget: wgpu default max buffer size 256 MiB ⇒ ≲8.3M verts at 32 B/vert.
    let near_levels: [(f64, f64); 7] = [
        (1.0 / (512.0 * 256.0), 0.00036), // ~0.23 m spacing over ±10.9 m (~9k verts, <= 2.5 mm curved bowl parity)
        (1.0 / (512.0 * 128.0), 0.0014),  // ~0.46 m spacing over ±42 m (~32k verts)
        (1.0 / (512.0 * 12.0), 0.020),    // ~4.9 m spacing over ±606 m (~60k verts)
        (1.0 / 512.0, 1.25),
        (2.0 / 512.0, 3.0),
        (4.0 / 512.0, 7.0),
        (16.0 / 512.0, 20.0),
    ];
    let far_levels: [(f64, f64); 4] = [
        (1.0 / 512.0, 1.25),
        (2.0 / 512.0, 3.0),
        (4.0 / 512.0, 7.0),
        (16.0 / 512.0, 20.0),
    ];
    let levels: &[(f64, f64)] = if include_near_rings {
        &near_levels
    } else {
        &far_levels
    };
    let mut positions: Vec<[f32; 3]> = Vec::new();
    let mut positions_f64: Vec<[f64; 3]> = Vec::new();
    let mut uvs: Vec<[f32; 2]> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();
    let mut inner = 0.0_f64;
    for &(spacing, outer) in levels {
        let spacing = spacing.max(1.0 / (512.0 * 256.0));
        let n = ((2.0 * outer / spacing).ceil() as u32).max(2);
        let posts = n + 1;
        let base = positions.len() as u32;
        let mut local_index = vec![u32::MAX; (posts * posts) as usize];
        let mut live = 0_u32;
        for j in 0..posts {
            let v = j as f64 / n as f64;
            let dlat = outer - v * 2.0 * outer; // +outer..-outer
            for i in 0..posts {
                let u = i as f64 / n as f64;
                let dlon = -outer + u * 2.0 * outer;
                let cheb = dlat.abs().max(dlon.abs());
                // Annulus: keep posts in (inner, outer]; innermost includes center.
                let keep = if inner <= 0.0 {
                    cheb <= outer + 1e-9
                } else {
                    cheb <= outer + 1e-9 && cheb > inner - spacing * 0.5
                };
                if !keep {
                    continue;
                }
                let lat = (center_lat_deg + dlat).clamp(-89.9, 89.9);
                let lon = (center_lon_east_deg + dlon).rem_euclid(360.0);
                let h = height_m_sldem_global_or_regional(lon, lat, sldem_global, sldem, dem);
                let r = MOON_RADIUS_M + h as f64;
                let dir = latlon_to_unit(lat, lon);
                local_index[(j * posts + i) as usize] = base + live;
                live += 1;
                let p64 = [dir[0] * r, dir[1] * r, dir[2] * r];
                positions_f64.push(p64);
                positions.push([p64[0] as f32, p64[1] as f32, p64[2] as f32]);
                uvs.push([(lon / 360.0) as f32, ((90.0 - lat) / 180.0) as f32]);
            }
        }
        // Triangles for this level's grid where all 4 corners exist.
        for j in 0..n {
            for i in 0..n {
                let i00 = local_index[(j * posts + i) as usize];
                let i10 = local_index[(j * posts + i + 1) as usize];
                let i01 = local_index[((j + 1) * posts + i) as usize];
                let i11 = local_index[((j + 1) * posts + i + 1) as usize];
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
        eprintln!(
            "clipmap level spacing={spacing:.5} outer={outer:.2} live_verts={live}"
        );
        inner = outer;
    }
    if positions.is_empty() {
        return Err(MoonGlobeError::Decode("clipmap produced no verts".into()));
    }
    // Vertex normals: area-weighted cross products with a degeneracy guard, then
    // replace with analytical Catmull-Rom SLDEM slopes. f32 world positions at
    // lunar radius make skinny-triangle cross products unstable under the pad
    // key-light (sun ~1–2° below the local horizon), which produced isolated
    // ambient-only ground dots when DEM fragment normals were off.
    let mut normals = vec![[0.0_f32; 3]; positions.len()];
    let mut accum_len2 = vec![0.0_f32; positions.len()];
    let mut degenerate_tris = 0u32;
    for tri in indices.chunks_exact(6) {
        for (a, b, c) in [(tri[0], tri[1], tri[2]), (tri[3], tri[4], tri[5])] {
            let pa = positions[a as usize];
            let pb = positions[b as usize];
            let pc = positions[c as usize];
            let e1 = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
            let e2 = [pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]];
            let mut n = [
                e1[1] * e2[2] - e1[2] * e2[1],
                e1[2] * e2[0] - e1[0] * e2[2],
                e1[0] * e2[1] - e1[1] * e2[0],
            ];
            let nlen2 = n[0] * n[0] + n[1] * n[1] + n[2] * n[2];
            // Guard SLDEM-cell / T-junction degenerates: skip zero-area faces.
            if nlen2 < 1.0e-4 {
                degenerate_tris += 1;
                continue;
            }
            if n[0] * pa[0] + n[1] * pa[1] + n[2] * pa[2] < 0.0 {
                n = [-n[0], -n[1], -n[2]];
            }
            for idx in [a, b, c] {
                let i = idx as usize;
                normals[i][0] += n[0];
                normals[i][1] += n[1];
                normals[i][2] += n[2];
                accum_len2[i] += nlen2;
            }
        }
    }
    // Always publish analytical DEM normals on clipmap verts. Cross-product
    // pass above only measures degeneracy for the log; f32 mesh slopes are not
    // trusted under the pad key-light grazing geometry.
    let mut weak_cross = 0u32;
    for i in 0..positions.len() {
        let lon = (uvs[i][0] as f64) * 360.0;
        let lat = 90.0 - (uvs[i][1] as f64) * 180.0;
        if accum_len2[i] < 1.0e-4 {
            weak_cross += 1;
        }
        normals[i] = analytical_sldem_normal(dem, sldem_global, lon, lat, 1.0);
    }
    eprintln!(
        "clipmap normals: analytical={}/{} weak_cross_accum={} degenerate_tris_skipped={}",
        positions.len(),
        positions.len(),
        weak_cross,
        degenerate_tris
    );
    let mut vertices = Vec::with_capacity(positions.len());
    for i in 0..positions.len() {
        vertices.push(Vertex {
            position: positions[i],
            normal: normals[i],
            uv: uvs[i],
        });
    }
    eprintln!(
        "clipmap total verts={} tris~{} sldem={}",
        vertices.len(),
        indices.len() / 3,
        sldem.is_some()
    );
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

}
