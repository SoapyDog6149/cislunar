//! Whole-Moon sphere displaced by global LOLA LDEM_16 elevation.
//!
//! Near-field Reiner NAC 2 m heightfield remains in `terrain.rs`. This module
//! provides orbital-scale geometry: radius = R_moon + height(lon, lat).

use std::path::{Path, PathBuf};

use crate::mesh::{CpuMesh, Vertex};

pub const MOON_RADIUS_M: f64 = 1_737_400.0;
pub const LDEM16_IMG_REL: &str = "lunar/global/ldem_16.img";
#[allow(dead_code)]
pub const LDEM16_META_NOTE: &str = "lunar/global/ldem_16.lbl";
pub const WAC_GLOBAL_ALBEDO_REL: &str = "lunar/global/wac_global_16ppd_0_360.png";

const LDEM_COLS: u32 = 5760;
const LDEM_ROWS: u32 = 2880;
const LDEM_PPD: f64 = 16.0;
const LDEM_SCALE_M: f64 = 0.5;
const LDEM_SAMPLE_OFFSET: f64 = 2879.5;
const LDEM_LINE_OFFSET: f64 = 1439.5;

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

/// Global LOLA height grid (metres relative to 1737.4 km).
pub struct GlobalLdem16 {
    pub path: PathBuf,
    /// Row-major i16 DN values (HEIGHT = DN * 0.5).
    pub dn: Vec<i16>,
}

impl GlobalLdem16 {
    pub fn load(assets_root: &Path) -> Result<Self, MoonGlobeError> {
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
        let expected = (LDEM_COLS * LDEM_ROWS * 2) as usize;
        if bytes.len() != expected {
            return Err(MoonGlobeError::Decode(format!(
                "LDEM_16 size {} != expected {expected}",
                bytes.len()
            )));
        }
        let mut dn = Vec::with_capacity((LDEM_COLS * LDEM_ROWS) as usize);
        for chunk in bytes.chunks_exact(2) {
            dn.push(i16::from_le_bytes([chunk[0], chunk[1]]));
        }
        Ok(Self { path, dn })
    }

    /// Longitude east in [0, 360), latitude in [-90, 90].
    pub fn height_m(&self, lon_east_deg: f64, lat_deg: f64) -> f32 {
        let lon = lon_east_deg.rem_euclid(360.0);
        let lat = lat_deg.clamp(-90.0, 90.0);
        // PDS pixel-registered sample/line (1-based formula from label offsets).
        let sample = LDEM_SAMPLE_OFFSET + (lon - 180.0) * LDEM_PPD + 1.0;
        let line = LDEM_LINE_OFFSET - lat * LDEM_PPD + 1.0;
        let x = (sample - 1.0).clamp(0.0, (LDEM_COLS - 1) as f64);
        let y = (line - 1.0).clamp(0.0, (LDEM_ROWS - 1) as f64);
        let x0 = x.floor() as u32;
        let y0 = y.floor() as u32;
        let x1 = (x0 + 1).min(LDEM_COLS - 1);
        let y1 = (y0 + 1).min(LDEM_ROWS - 1);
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
        let dn = self.dn[(row * LDEM_COLS + col) as usize] as f32;
        dn * LDEM_SCALE_M as f32
    }

    pub fn radius_m(&self, lon_east_deg: f64, lat_deg: f64) -> f32 {
        MOON_RADIUS_M as f32 + self.height_m(lon_east_deg, lat_deg)
    }

    pub fn height_range_m(&self) -> (f32, f32) {
        let mut min_h = f32::INFINITY;
        let mut max_h = f32::NEG_INFINITY;
        for &d in &self.dn {
            let h = d as f32 * LDEM_SCALE_M as f32;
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
        // ~0.5° posts: enough for basins/highlands on LDEM_16 without huge buffers.
        Self {
            lon_segments: 720,
            lat_segments: 360,
        }
    }
}

fn latlon_to_unit(lat_deg: f64, lon_east_deg: f64) -> [f64; 3] {
    let lat = lat_deg.to_radians();
    let lon = lon_east_deg.to_radians();
    let cl = lat.cos();
    [cl * lon.cos(), lat.sin(), cl * lon.sin()]
}

/// Build a lat/lon sphere with radius = R_moon + LDEM height at each vertex.
///
/// Normals use finite differences on neighbouring radii (not flat radial only),
/// so low-sun lighting shows global topography. This is a DEM-displaced sphere,
/// not a spherical clipmap.
pub fn build_ldem_displaced_sphere(
    dem: &GlobalLdem16,
    opts: SphereMeshOptions,
) -> Result<CpuMesh, MoonGlobeError> {
    let n_lon = opts.lon_segments.max(8);
    let n_lat = opts.lat_segments.max(4);

    let mut positions: Vec<[f32; 3]> = Vec::with_capacity(((n_lon + 1) * (n_lat + 1)) as usize);
    let mut uvs: Vec<[f32; 2]> = Vec::with_capacity(positions.capacity());
    let mut radii: Vec<f32> = Vec::with_capacity(positions.capacity());

    for j in 0..=n_lat {
        let v = j as f64 / n_lat as f64;
        let lat = 90.0 - v * 180.0;
        for i in 0..=n_lon {
            let u = i as f64 / n_lon as f64;
            let lon = u * 360.0; // 0..360 E, matches LDEM_16 / rolled WAC
            let r = dem.radius_m(lon, lat);
            let dir = latlon_to_unit(lat, lon);
            positions.push([
                (dir[0] * r as f64) as f32,
                (dir[1] * r as f64) as f32,
                (dir[2] * r as f64) as f32,
            ]);
            // Albedo PNG: u=lon/360, v=0 at north.
            uvs.push([u as f32, v as f32]);
            radii.push(r);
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
            let mut dx = [
                positions[ir][0] - positions[il][0],
                positions[ir][1] - positions[il][1],
                positions[ir][2] - positions[il][2],
            ];
            let mut dz = [
                positions[ju][0] - positions[jd][0],
                positions[ju][1] - positions[jd][1],
                positions[ju][2] - positions[jd][2],
            ];
            // n = dx × dz (outward for increasing lon then southward lat? ju is more south)
            // lat decreases with j, so ju is south. For outward normal use dx × dy_north.
            // Prefer radial fallback blended with cross for stability at poles.
            let cx = dx[1] * dz[2] - dx[2] * dz[1];
            let cy = dx[2] * dz[0] - dx[0] * dz[2];
            let cz = dx[0] * dz[1] - dx[1] * dz[0];
            let mut n = [cx, cy, cz];
            // Flip if inward (dot with position < 0).
            if n[0] * p[0] + n[1] * p[1] + n[2] * p[2] < 0.0 {
                n = [-n[0], -n[1], -n[2]];
            }
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-12);
            normals[i0] = [n[0] / len, n[1] / len, n[2] / len];
            let _ = (&mut dx, &mut dz, il, ir, jd, ju);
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

    let _ = radii;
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
    pub height_min_m: f32,
    pub height_max_m: f32,
}

pub fn load_moon_globe(
    assets_root: &Path,
    opts: SphereMeshOptions,
) -> Result<MoonGlobe, MoonGlobeError> {
    let dem = GlobalLdem16::load(assets_root)?;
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
    let mesh = build_ldem_displaced_sphere(&dem, opts)?;
    Ok(MoonGlobe {
        mesh,
        albedo_path,
        dem_path: dem.path,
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
        let dem = GlobalLdem16::load(&assets_root()).expect("LDEM_16");
        let s = dem.path.to_string_lossy();
        assert!(s.contains("ldem_16.img"));
        assert!(!s.contains("discarded-zip"));
        let (lo, hi) = dem.height_range_m();
        assert!(hi - lo > 1000.0, "expected km-scale LOLA relief, got {lo}..{hi}");
        // Reiner Gamma should be near the NAC DTM reference (~-1763 m).
        let h = dem.height_m(301.275, 7.585);
        assert!(
            (h - (-1765.0)).abs() < 50.0,
            "Reiner LDEM height {h} not near NAC/LOLA ~-1765 m"
        );
    }

    #[test]
    fn displaced_sphere_is_not_constant_radius() {
        let dem = GlobalLdem16::load(&assets_root()).expect("LDEM_16");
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
}
