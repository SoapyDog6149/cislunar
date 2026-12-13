//! NASA LROC NAC Reiner Gamma terrain: heightfield from the 2 m DTM + co-registered albedo.
//!
//! The zip lunar ground (Moon_Moon_0 / Moon_Surface_*) is never used.
//! A flat textured plane remains available only as a development-only fallback.

use std::path::{Path, PathBuf};

use serde_json::Value;

use crate::mesh::{ground_plane, CpuMesh, Vertex};
use crate::moon_globe::{self, GlobalLdem, MOON_RADIUS_M};

/// Runtime albedo crop (same window as the height tile).
pub const NASA_REINER_ALBEDO_REL: &str =
    "lunar/reiner-gamma/nac_dtm_reiner_2m_albedo_2048.png";

/// 16-bit linear height PNG baked from NAC_DTM_REINER_2M.
pub const NASA_REINER_HEIGHT_PNG_REL: &str =
    "lunar/reiner-gamma/nac_dtm_reiner_2m_height_2048.png";

/// Sidecar with elevation_min/max and post spacing.
pub const NASA_REINER_HEIGHT_META_REL: &str =
    "lunar/reiner-gamma/nac_dtm_reiner_2m_height_2048.json";

/// Plan landing / Reiner Gamma reference (deg). Lon east = 360 - west.
pub const REINER_LAT_DEG: f64 = 7.585;
pub const REINER_LON_EAST_DEG: f64 = 301.275; // 58.725 W


#[derive(Debug)]
pub enum TerrainError {
    Missing(String),
    Decode(String),
}

impl std::fmt::Display for TerrainError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Missing(s) | Self::Decode(s) => write!(f, "{s}"),
        }
    }
}

impl std::error::Error for TerrainError {}

/// Metadata for the committed NASA height crop.
#[derive(Clone, Debug)]
pub struct HeightMeta {
    pub post_spacing_m: f32,
    pub cols: u32,
    pub rows: u32,
    pub elevation_min_m: f64,
    pub elevation_max_m: f64,
    pub source_product: String,
    pub source_url: String,
}

impl HeightMeta {
    pub fn load(path: &Path) -> Result<Self, TerrainError> {
        let text = std::fs::read_to_string(path)
            .map_err(|e| TerrainError::Missing(format!("read {path:?}: {e}")))?;
        let v: Value = serde_json::from_str(&text)
            .map_err(|e| TerrainError::Decode(format!("json {path:?}: {e}")))?;
        let f64_field = |k: &str| -> Result<f64, TerrainError> {
            v.get(k)
                .and_then(|x| x.as_f64())
                .ok_or_else(|| TerrainError::Decode(format!("missing f64 {k}")))
        };
        let u32_field = |k: &str| -> Result<u32, TerrainError> {
            v.get(k)
                .and_then(|x| x.as_u64())
                .map(|x| x as u32)
                .ok_or_else(|| TerrainError::Decode(format!("missing u32 {k}")))
        };
        let str_field = |k: &str| -> Result<String, TerrainError> {
            v.get(k)
                .and_then(|x| x.as_str())
                .map(|s| s.to_string())
                .ok_or_else(|| TerrainError::Decode(format!("missing str {k}")))
        };
        Ok(Self {
            post_spacing_m: f64_field("post_spacing_m")? as f32,
            cols: u32_field("cols")?,
            rows: u32_field("rows")?,
            elevation_min_m: f64_field("elevation_min_m")?,
            elevation_max_m: f64_field("elevation_max_m")?,
            source_product: str_field("source_product")?,
            source_url: str_field("source_url")?,
        })
    }

    pub fn decode_u16(&self, u: u16) -> f32 {
        let t = u as f64 / 65535.0;
        (self.elevation_min_m + t * (self.elevation_max_m - self.elevation_min_m)) as f32
    }

    pub fn relief_m(&self) -> f64 {
        self.elevation_max_m - self.elevation_min_m
    }
}

/// Decoded height grid in metres (absolute DTM elevation).
#[derive(Clone, Debug)]
pub struct HeightGrid {
    pub meta: HeightMeta,
    pub path: PathBuf,
    /// Row-major, rows*cols samples.
    pub height_m: Vec<f32>,
}

impl HeightGrid {
    pub fn load(assets_root: &Path) -> Result<Self, TerrainError> {
        let meta_path = assets_root.join(NASA_REINER_HEIGHT_META_REL);
        let png_path = assets_root.join(NASA_REINER_HEIGHT_PNG_REL);
        if !meta_path.is_file() {
            return Err(TerrainError::Missing(format!("missing {meta_path:?}")));
        }
        if !png_path.is_file() {
            return Err(TerrainError::Missing(format!("missing {png_path:?}")));
        }
        let path_str = png_path.to_string_lossy();
        if path_str.contains("discarded-zip-lunar-ground")
            || path_str.contains("Moon_Surface")
            || path_str.contains("Ground_opacity")
        {
            return Err(TerrainError::Decode(
                "refusing zip lunar ground path as height source".into(),
            ));
        }

        let meta = HeightMeta::load(&meta_path)?;
        if meta.source_product != "NAC_DTM_REINER_2M" {
            return Err(TerrainError::Decode(format!(
                "unexpected source_product {}",
                meta.source_product
            )));
        }
        if (meta.post_spacing_m - 2.0).abs() > 1e-3 {
            return Err(TerrainError::Decode(format!(
                "expected 2 m posts, got {}",
                meta.post_spacing_m
            )));
        }

        let img = image::open(&png_path)
            .map_err(|e| TerrainError::Decode(format!("open height png: {e}")))?
            .to_luma16();
        if img.width() != meta.cols || img.height() != meta.rows {
            return Err(TerrainError::Decode(format!(
                "png size {}x{} != meta {}x{}",
                img.width(),
                img.height(),
                meta.cols,
                meta.rows
            )));
        }

        let mut height_m = Vec::with_capacity((meta.cols * meta.rows) as usize);
        for y in 0..meta.rows {
            for x in 0..meta.cols {
                let u = img.get_pixel(x, y).0[0];
                height_m.push(meta.decode_u16(u));
            }
        }

        Ok(Self {
            meta,
            path: png_path,
            height_m,
        })
    }

    pub fn sample(&self, col: u32, row: u32) -> f32 {
        self.height_m[(row * self.meta.cols + col) as usize]
    }

    pub fn height_range_m(&self) -> (f32, f32) {
        let mut min_h = f32::INFINITY;
        let mut max_h = f32::NEG_INFINITY;
        for &h in &self.height_m {
            min_h = min_h.min(h);
            max_h = max_h.max(h);
        }
        (min_h, max_h)
    }
}

pub struct NasaTerrainPatch {
    pub mesh: CpuMesh,
    pub albedo_path: PathBuf,
    pub height_path: PathBuf,
    /// Half-extent of the patch in metres (true DTM scale).
    pub half_extent_m: f32,
    pub post_spacing_m: f32,
    /// Absolute DTM elevation subtracted so local Y is relative.
    pub reference_elevation_m: f32,
    /// Local Y of the surface at patch center (after reference subtract).
    pub center_height_local_m: f32,
    pub is_heightfield: bool,
    pub vertex_posts_x: u32,
    pub vertex_posts_z: u32,
    /// True when vertices are Moon-centered (radius ~ R_moon), not a local Y-up plane.
    pub moon_centered: bool,
    /// Mean vertex radius (m) when moon_centered; else 0.
    pub mean_radius_m: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct HeightfieldMeshOptions {
    /// Keep every Nth post. 1 = full 2 m grid.
    pub stride: u32,
}

impl Default for HeightfieldMeshOptions {
    fn default() -> Self {
        Self { stride: 1 }
    }
}

/// Build a displaced heightfield mesh at true horizontal scale (2 m * stride per post).
///
/// Y is DTM elevation minus the center-sample elevation, so the lander can sit near y = 0.
/// Normals are finite-differenced from the heightfield (not from the albedo).
pub fn build_heightfield_mesh(
    grid: &HeightGrid,
    opts: HeightfieldMeshOptions,
) -> Result<(CpuMesh, f32, f32), TerrainError> {
    let stride = opts.stride.max(1);
    let cols = grid.meta.cols;
    let rows = grid.meta.rows;
    if cols < 2 || rows < 2 {
        return Err(TerrainError::Decode("height grid too small".into()));
    }

    let posts_x = (cols - 1) / stride + 1;
    let posts_z = (rows - 1) / stride + 1;
    if posts_x < 2 || posts_z < 2 {
        return Err(TerrainError::Decode("stride leaves <2 posts".into()));
    }

    let spacing = grid.meta.post_spacing_m * stride as f32;
    let half_x = 0.5 * (posts_x - 1) as f32 * spacing;
    let half_z = 0.5 * (posts_z - 1) as f32 * spacing;

    let center_col = cols / 2;
    let center_row = rows / 2;
    let reference = grid.sample(center_col, center_row);

    // Sample heights on the strided lattice.
    let mut h = vec![0.0_f32; (posts_x * posts_z) as usize];
    for iz in 0..posts_z {
        let row = (iz * stride).min(rows - 1);
        for ix in 0..posts_x {
            let col = (ix * stride).min(cols - 1);
            h[(iz * posts_x + ix) as usize] = grid.sample(col, row) - reference;
        }
    }

    let idx = |x: u32, z: u32| -> usize { (z * posts_x + x) as usize };

    let mut vertices = Vec::with_capacity((posts_x * posts_z) as usize);
    for iz in 0..posts_z {
        for ix in 0..posts_x {
            let x = -half_x + ix as f32 * spacing;
            let z = -half_z + iz as f32 * spacing;
            let y = h[idx(ix, iz)];

            // Central differences for normal (up = +Y).
            let hl = h[idx(ix.saturating_sub(1), iz)];
            let hr = h[idx((ix + 1).min(posts_x - 1), iz)];
            let hd = h[idx(ix, iz.saturating_sub(1))];
            let hu = h[idx(ix, (iz + 1).min(posts_z - 1))];
            let dx = if ix == 0 || ix + 1 == posts_x {
                spacing
            } else {
                2.0 * spacing
            };
            let dz = if iz == 0 || iz + 1 == posts_z {
                spacing
            } else {
                2.0 * spacing
            };
            // n ~ (-dh/dx, 1, -dh/dz)
            let mut nx = -(hr - hl) / dx;
            let mut ny = 1.0_f32;
            let mut nz = -(hu - hd) / dz;
            let len = (nx * nx + ny * ny + nz * nz).sqrt().max(1e-8);
            nx /= len;
            ny /= len;
            nz /= len;

            let u = ix as f32 / (posts_x - 1) as f32;
            let v = iz as f32 / (posts_z - 1) as f32;
            vertices.push(Vertex {
                position: [x, y, z],
                normal: [nx, ny, nz],
                uv: [u, v],
            });
        }
    }

    let mut indices = Vec::with_capacity(((posts_x - 1) * (posts_z - 1) * 6) as usize);
    for iz in 0..posts_z - 1 {
        for ix in 0..posts_x - 1 {
            let i0 = iz * posts_x + ix;
            let i1 = i0 + 1;
            let i2 = i0 + posts_x;
            let i3 = i2 + 1;
            // CCW with +Y up, looking down from +Y: use (i0,i2,i1) / (i1,i2,i3) for +Y facing?
            // Grid grows +X and +Z; upward normal → CCW when viewed from above is i0,i1,i2? 
            // From +Y looking toward -Y (top-down), +X right +Z down in image space...
            // Use i0,i2,i1 and i1,i2,i3 so the cross product points +Y for a flat patch.
            // CCW from +Y: (+X then +Z) so flat-patch normals face up.
            indices.push(i0);
            indices.push(i1);
            indices.push(i2);
            indices.push(i1);
            indices.push(i3);
            indices.push(i2);
        }
    }

    let center_local = h[idx(posts_x / 2, posts_z / 2)];
    let mesh = CpuMesh {
        vertices,
        indices,
        material: "nasa_lunar".into(),
    };
    let _ = (half_x, half_z, center_local);
    Ok((mesh, reference, half_x.max(half_z)))
}

/// Load NASA heightfield terrain (displaced mesh) + co-registered albedo path.
pub fn load_nasa_reiner_heightfield(
    assets_root: &Path,
    opts: HeightfieldMeshOptions,
) -> Result<NasaTerrainPatch, TerrainError> {
    let grid = HeightGrid::load(assets_root)?;
    let albedo_path = assets_root.join(NASA_REINER_ALBEDO_REL);
    if !albedo_path.is_file() {
        return Err(TerrainError::Missing(format!(
            "missing co-registered albedo at {albedo_path:?}"
        )));
    }
    let (min_h, max_h) = grid.height_range_m();
    if max_h - min_h < 1.0 {
        return Err(TerrainError::Decode(format!(
            "DEM relief too small: min={min_h} max={max_h}"
        )));
    }

    let (mesh, reference, half_extent_m) = build_heightfield_mesh(&grid, opts)?;
    let center_height_local_m = 0.0; // reference chosen as center sample

    let stride = opts.stride.max(1);
    let posts_x = (grid.meta.cols - 1) / stride + 1;
    let posts_z = (grid.meta.rows - 1) / stride + 1;

    Ok(NasaTerrainPatch {
        mesh,
        albedo_path,
        height_path: grid.path.clone(),
        half_extent_m,
        post_spacing_m: grid.meta.post_spacing_m * stride as f32,
        reference_elevation_m: reference,
        center_height_local_m,
        is_heightfield: true,
        vertex_posts_x: posts_x,
        vertex_posts_z: posts_z,
        moon_centered: false,
        mean_radius_m: 0.0,
    })
}

/// Development-only flat plane (not the Phase 3 terrain result).
pub fn load_nasa_reiner_plane_dev_fallback(
    assets_root: &Path,
) -> Result<NasaTerrainPatch, TerrainError> {
    let albedo_path = assets_root.join(NASA_REINER_ALBEDO_REL);
    if !albedo_path.is_file() {
        return Err(TerrainError::Missing(format!(
            "missing NASA albedo crop at {albedo_path:?}"
        )));
    }
    let half_extent_m = 2048.0_f32;
    let mesh = ground_plane(half_extent_m, 0.0);
    Ok(NasaTerrainPatch {
        mesh,
        albedo_path,
        height_path: PathBuf::new(),
        half_extent_m,
        post_spacing_m: 0.0,
        reference_elevation_m: 0.0,
        center_height_local_m: 0.0,
        is_heightfield: false,
        vertex_posts_x: 2,
        vertex_posts_z: 2,
        moon_centered: false,
        mean_radius_m: 0.0,
    })
}

#[allow(dead_code)]
#[deprecated(note = "development-only flat plane; use load_nasa_reiner_heightfield")]
pub fn load_nasa_reiner_plane(assets_root: &Path) -> Result<NasaTerrainPatch, TerrainError> {
    load_nasa_reiner_plane_dev_fallback(assets_root)
}

/// Development-only helper: flat plane with arbitrary half-extent.
#[allow(dead_code)]
pub fn near_field_plane_dev_only(half_extent_m: f32) -> CpuMesh {
    let mut mesh = ground_plane(half_extent_m, 0.0);
    mesh.material = "nasa_lunar".into();
    mesh
}


/// Build the NAC heightfield on the Moon sphere (Moon-centered metres).
///
/// Horizontal posts keep true 2 m * stride spacing via local east/north
/// geodesic offsets about REINER_LAT/LON. Radius = R_moon + NAC elevation.
pub fn build_heightfield_mesh_moon_centered(
    grid: &HeightGrid,
    opts: HeightfieldMeshOptions,
) -> Result<(CpuMesh, f32, f32, f32), TerrainError> {
    let stride = opts.stride.max(1);
    let cols = grid.meta.cols;
    let rows = grid.meta.rows;
    if cols < 2 || rows < 2 {
        return Err(TerrainError::Decode("height grid too small".into()));
    }
    let posts_x = (cols - 1) / stride + 1;
    let posts_z = (rows - 1) / stride + 1;
    if posts_x < 2 || posts_z < 2 {
        return Err(TerrainError::Decode("stride leaves <2 posts".into()));
    }

    let spacing = grid.meta.post_spacing_m * stride as f32;
    let half_x = 0.5 * (posts_x - 1) as f32 * spacing;
    let half_z = 0.5 * (posts_z - 1) as f32 * spacing;
    let center_col = cols / 2;
    let center_row = rows / 2;
    let reference = grid.sample(center_col, center_row);

    let r_mean = MOON_RADIUS_M;
    let lat0 = REINER_LAT_DEG.to_radians();
    let cos_lat0 = lat0.cos().max(1e-6);

    let mut positions: Vec<[f32; 3]> = Vec::with_capacity((posts_x * posts_z) as usize);
    let mut uvs: Vec<[f32; 2]> = Vec::with_capacity(positions.capacity());
    let mut heights = vec![0.0_f32; (posts_x * posts_z) as usize];

    for iz in 0..posts_z {
        let row = (iz * stride).min(rows - 1);
        for ix in 0..posts_x {
            let col = (ix * stride).min(cols - 1);
            let east_m = -half_x + ix as f32 * spacing;
            // Row increases south in the GeoTIFF crop; +Z was south on the tangent plane.
            let south_m = -half_z + iz as f32 * spacing;
            let north_m = -south_m;

            let dlat = (north_m as f64) / r_mean;
            let dlon = (east_m as f64) / (r_mean * cos_lat0);
            let lat = REINER_LAT_DEG + dlat.to_degrees();
            let lon = REINER_LON_EAST_DEG + dlon.to_degrees();

            let h_abs = grid.sample(col, row);
            heights[(iz * posts_x + ix) as usize] = h_abs;
            let r = r_mean + h_abs as f64;
            let dir = moon_globe::latlon_to_unit(lat, lon);
            positions.push([
                (dir[0] * r) as f32,
                (dir[1] * r) as f32,
                (dir[2] * r) as f32,
            ]);
            let u = ix as f32 / (posts_x - 1) as f32;
            let v = iz as f32 / (posts_z - 1) as f32;
            uvs.push([u, v]);
        }
    }

    let idx = |x: u32, z: u32| -> usize { (z * posts_x + x) as usize };
    let mut normals = vec![[0.0_f32; 3]; positions.len()];
    for iz in 0..posts_z {
        for ix in 0..posts_x {
            let i0 = idx(ix, iz);
            let il = idx(ix.saturating_sub(1), iz);
            let ir = idx((ix + 1).min(posts_x - 1), iz);
            let id = idx(ix, iz.saturating_sub(1));
            let iu = idx(ix, (iz + 1).min(posts_z - 1));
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
            let mut n = [
                dx[1] * dz[2] - dx[2] * dz[1],
                dx[2] * dz[0] - dx[0] * dz[2],
                dx[0] * dz[1] - dx[1] * dz[0],
            ];
            // Outward (away from Moon center).
            if n[0] * p[0] + n[1] * p[1] + n[2] * p[2] < 0.0 {
                n = [-n[0], -n[1], -n[2]];
            }
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-12);
            normals[i0] = [n[0] / len, n[1] / len, n[2] / len];
        }
    }

    let mut vertices = Vec::with_capacity(positions.len());
    let mut radius_sum = 0.0_f64;
    for i in 0..positions.len() {
        let p = positions[i];
        radius_sum += ((p[0] as f64).powi(2) + (p[1] as f64).powi(2) + (p[2] as f64).powi(2)).sqrt();
        vertices.push(Vertex {
            position: p,
            normal: normals[i],
            uv: uvs[i],
        });
    }
    let mean_radius = (radius_sum / positions.len() as f64) as f32;

    let mut indices = Vec::with_capacity(((posts_x - 1) * (posts_z - 1) * 6) as usize);
    for iz in 0..posts_z - 1 {
        for ix in 0..posts_x - 1 {
            let i0 = iz * posts_x + ix;
            let i1 = i0 + 1;
            let i2 = i0 + posts_x;
            let i3 = i2 + 1;
            indices.push(i0);
            indices.push(i1);
            indices.push(i2);
            indices.push(i1);
            indices.push(i3);
            indices.push(i2);
        }
    }

    let _ = heights;
    Ok((
        CpuMesh {
            vertices,
            indices,
            material: "nasa_lunar".into(),
        },
        reference,
        half_x.max(half_z),
        mean_radius,
    ))
}

/// Elevation seam sample: NAC absolute height minus LOLA height at the same lon/lat.
#[derive(Clone, Debug)]
pub struct SeamSample {
    pub label: String,
    pub nac_height_m: f32,
    pub lola_height_m: f32,
    pub delta_m: f32,
}

pub fn measure_nac_lola_seam(
    grid: &HeightGrid,
    lola: &GlobalLdem,
) -> Vec<SeamSample> {
    let cols = grid.meta.cols;
    let rows = grid.meta.rows;
    let spacing = grid.meta.post_spacing_m;
    let half = 0.5 * (cols - 1) as f32 * spacing;
    let r_mean = MOON_RADIUS_M;
    let cos_lat0 = REINER_LAT_DEG.to_radians().cos().max(1e-6);

    let mut samples = Vec::new();
    let points: [(&str, u32, u32); 5] = [
        ("center", cols / 2, rows / 2),
        ("nw", 0, 0),
        ("ne", cols - 1, 0),
        ("sw", 0, rows - 1),
        ("se", cols - 1, rows - 1),
    ];
    for (label, col, row) in points {
        let east_m = -half + col as f32 * spacing;
        let south_m = -half + row as f32 * spacing;
        let north_m = -south_m;
        let dlat = (north_m as f64) / r_mean;
        let dlon = (east_m as f64) / (r_mean * cos_lat0);
        let lat = REINER_LAT_DEG + dlat.to_degrees();
        let lon = REINER_LON_EAST_DEG + dlon.to_degrees();
        let nac = grid.sample(col, row);
        let lola_h = lola.height_m(lon, lat);
        samples.push(SeamSample {
            label: label.into(),
            nac_height_m: nac,
            lola_height_m: lola_h,
            delta_m: nac - lola_h,
        });
    }
    samples
}

/// Moon-centered NAC patch (curved) for compositing with the global LDEM sphere.
pub fn load_nasa_reiner_heightfield_moon_centered(
    assets_root: &Path,
    opts: HeightfieldMeshOptions,
) -> Result<(NasaTerrainPatch, Vec<SeamSample>), TerrainError> {
    let grid = HeightGrid::load(assets_root)?;
    let albedo_path = assets_root.join(NASA_REINER_ALBEDO_REL);
    if !albedo_path.is_file() {
        return Err(TerrainError::Missing(format!(
            "missing co-registered albedo at {albedo_path:?}"
        )));
    }
    let (mesh, reference, half_extent_m, mean_radius_m) =
        build_heightfield_mesh_moon_centered(&grid, opts)?;
    let stride = opts.stride.max(1);
    let posts_x = (grid.meta.cols - 1) / stride + 1;
    let posts_z = (grid.meta.rows - 1) / stride + 1;

    let seam = match GlobalLdem::load_preferred(assets_root) {
        Ok(lola) => measure_nac_lola_seam(&grid, &lola),
        Err(e) => {
            eprintln!("seam measure skipped (no LOLA): {e}");
            Vec::new()
        }
    };

    Ok((
        NasaTerrainPatch {
            mesh,
            albedo_path,
            height_path: grid.path.clone(),
            half_extent_m,
            post_spacing_m: grid.meta.post_spacing_m * stride as f32,
            reference_elevation_m: reference,
            center_height_local_m: 0.0,
            is_heightfield: true,
            vertex_posts_x: posts_x,
            vertex_posts_z: posts_z,
            moon_centered: true,
            mean_radius_m,
        },
        seam,
    ))
}


/// Half-extent of the NAC 2 m crop along east/north (metres).
pub const NAC_HALF_EXTENT_M: f64 = 2047.0;

/// UV border width used by build_nac_albedo_matched_feathered.
pub const NAC_FEATHER_UV: f64 = 0.15;

/// Radial lift for z-fighting only where NAC overlaps the collar rim (metres).
/// Must stay a couple of metres — never a render slab like +130 m.
pub const NAC_ZFIGHT_BIAS_M: f64 = 2.0;

/// Half-extent of the hole punched under the opaque NAC core (collar uses this
/// with a centroid test so feather underlay stays).
pub fn nac_hole_half_extent_m() -> f64 {
    // Stay well inside the opaque UV core. Feather (alpha < 1) must keep collar
    // underlay; punching out to the opaque edge left clear-color blotches.
    let opaque = NAC_HALF_EXTENT_M * (1.0 - 2.0 * NAC_FEATHER_UV);
    (opaque - 200.0).max(NAC_HALF_EXTENT_M * 0.4)
}

pub fn moon_centered_to_east_north_m(pos: [f32; 3]) -> (f64, f64) {
    let x = pos[0] as f64;
    let y = pos[1] as f64;
    let z = pos[2] as f64;
    let r = (x * x + y * y + z * z).sqrt().max(1.0);
    let lat = (y / r).asin().to_degrees();
    let lon = z.atan2(x).to_degrees().rem_euclid(360.0);
    let cos_lat0 = REINER_LAT_DEG.to_radians().cos().max(1e-6);
    let dlat = (lat - REINER_LAT_DEG).to_radians();
    let mut dlon = lon - REINER_LON_EAST_DEG;
    if dlon > 180.0 {
        dlon -= 360.0;
    } else if dlon < -180.0 {
        dlon += 360.0;
    }
    let dlon = dlon.to_radians();
    let north_m = dlat * MOON_RADIUS_M;
    let east_m = dlon * MOON_RADIUS_M * cos_lat0;
    (east_m, north_m)
}


/// Site-local NAC mosaic surround bounds (metres east/north of Reiner Gamma).
/// Matches assets/lunar/reiner-gamma/surround_albedo_*.png world-space mapping.
#[derive(Clone, Copy, Debug)]
pub struct SurroundBounds {
    pub east_min_m: f64,
    pub east_max_m: f64,
    pub north_min_m: f64,
    pub north_max_m: f64,
}

impl SurroundBounds {
    /// Half-extent of the symmetric surround bake (metres).
    pub const REINER_HALF_EXTENT_M: f64 = 20480.0;

    /// Geo extent of the committed regional surround bake (site-local only).
    pub const REINER: Self = Self {
        east_min_m: -Self::REINER_HALF_EXTENT_M,
        east_max_m: Self::REINER_HALF_EXTENT_M,
        north_min_m: -Self::REINER_HALF_EXTENT_M,
        north_max_m: Self::REINER_HALF_EXTENT_M,
    };

    pub fn uv_for_east_north(self, east_m: f64, north_m: f64) -> Option<[f32; 2]> {
        if east_m < self.east_min_m
            || east_m > self.east_max_m
            || north_m < self.north_min_m
            || north_m > self.north_max_m
        {
            return None;
        }
        let u = (east_m - self.east_min_m) / (self.east_max_m - self.east_min_m);
        let v = (self.north_max_m - north_m) / (self.north_max_m - self.north_min_m);
        Some([u as f32, v as f32])
    }
}

#[derive(Clone, Copy, Debug)]
pub enum NacHoleTest {
    /// Drop when triangle centroid is inside the hole (dense collar).
    Centroid,
    /// Drop when triangle AABB overlaps the hole (coarse globe ~15 km tris).
    /// Kept for API completeness; lookdev no longer AABB-punches the globe.
    #[allow(dead_code)]
    Aabb,
}

/// Drop globe/collar triangles under the NAC footprint.
pub fn exclude_triangles_inside_nac_footprint(
    mesh: &mut crate::mesh::CpuMesh,
    hole_half_extent_m: f64,
    test: NacHoleTest,
) {
    if mesh.indices.len() < 3 {
        return;
    }
    let half = hole_half_extent_m;
    let mut kept = Vec::with_capacity(mesh.indices.len());
    for tri in mesh.indices.chunks_exact(3) {
        let i0 = tri[0] as usize;
        let i1 = tri[1] as usize;
        let i2 = tri[2] as usize;
        if i0 >= mesh.vertices.len() || i1 >= mesh.vertices.len() || i2 >= mesh.vertices.len() {
            continue;
        }
        let (e0, n0) = moon_centered_to_east_north_m(mesh.vertices[i0].position);
        let (e1, n1) = moon_centered_to_east_north_m(mesh.vertices[i1].position);
        let (e2, n2) = moon_centered_to_east_north_m(mesh.vertices[i2].position);
        let drop = match test {
            NacHoleTest::Centroid => {
                let ce = (e0 + e1 + e2) / 3.0;
                let cn = (n0 + n1 + n2) / 3.0;
                ce.abs() <= half && cn.abs() <= half
            }
            NacHoleTest::Aabb => {
                let emin = e0.min(e1).min(e2);
                let emax = e0.max(e1).max(e2);
                let nmin = n0.min(n1).min(n2);
                let nmax = n0.max(n1).max(n2);
                !(emax < -half || emin > half || nmax < -half || nmin > half)
            }
        };
        if drop {
            continue;
        }
        kept.push(tri[0]);
        kept.push(tri[1]);
        kept.push(tri[2]);
    }
    mesh.indices = kept;
}



/// Radiometrically match NAC orthophoto to local WAC and feather edges.
///
/// Cause of the bright mid-alt rectangle: NAC crop mean ~132 vs WAC at Reiner
/// ~47 (same exposure), with hard UV edges — a stamp, not a height cliff
/// (seam was only ~0..6 m). Output RGB is gain-matched; alpha feathers a thin
/// border so the patch blends over the LDEM/WAC globe without a hard rectangle.
/// A wide feather (0.42) previously wiped most of the interior toward flat WAC
/// gray (CloseField "gray blobs"); keep the dissolve to a ~6% UV border.
pub fn build_nac_albedo_matched_feathered(
    assets_root: &Path,
) -> Result<(u32, u32, Vec<u8>), TerrainError> {
    build_nac_albedo_matched_feathered_with_gain_boost(assets_root, 1.0)
}

/// Like build_nac_albedo_matched_feathered, with an optional mid-alt gain boost.
/// CloseField should pass 1.0; Descent/mid-alt may pass >1 to lift the opaque
/// core without brightening the close look-dev frame.
pub fn build_nac_albedo_matched_feathered_with_gain_boost(
    assets_root: &Path,
    gain_boost: f64,
) -> Result<(u32, u32, Vec<u8>), TerrainError> {
    let nac_path = assets_root.join(NASA_REINER_ALBEDO_REL);
    let wac_path = assets_root.join(crate::moon_globe::WAC_GLOBAL_ALBEDO_REL);
    let nac_img = image::open(&nac_path)
        .map_err(|e| TerrainError::Missing(format!("open NAC albedo {nac_path:?}: {e}")))?
        .to_rgba8();
    let wac_img = image::open(&wac_path)
        .map_err(|e| TerrainError::Missing(format!("open WAC albedo {wac_path:?}: {e}")))?
        .to_luma8();
    let (nw, nh) = nac_img.dimensions();
    let (ww, wh) = wac_img.dimensions();
    if nw < 8 || nh < 8 {
        return Err(TerrainError::Decode("NAC albedo too small".into()));
    }

    // Border mean of NAC (unmatched) vs local WAC around landing site.
    let mut border_sum = 0.0_f64;
    let mut border_n = 0_u32;
    let band = 8_u32;
    for y in 0..nh {
        for x in 0..nw {
            if x < band || y < band || x >= nw - band || y >= nh - band {
                let p = nac_img.get_pixel(x, y).0;
                border_sum += (p[0] as f64 + p[1] as f64 + p[2] as f64) / 3.0;
                border_n += 1;
            }
        }
    }
    let nac_border = border_sum / border_n.max(1) as f64;

    let sample_wac = |lon_east: f64, lat: f64| -> f64 {
        let lon = lon_east.rem_euclid(360.0);
        let u = lon / 360.0 * ww as f64;
        let v = ((90.0 - lat).clamp(0.0, 180.0) / 180.0) * wh as f64;
        let x = (u.floor() as i64).rem_euclid(ww as i64) as u32;
        let y = v.floor().clamp(0.0, (wh - 1) as f64) as u32;
        wac_img.get_pixel(x, y).0[0] as f64
    };

    // Prefer site-local surround mean (100m morphology + ROI) so the NAC patch
    // does not radiometrically stamp against the underlay. Fall back to WAC.
    let surround_path = assets_root.join("lunar/reiner-gamma/surround_albedo_2048.png");
    let wac_local = if let Ok(simg) = image::open(&surround_path) {
        let g = simg.to_luma8();
        let (sw, sh) = g.dimensions();
        let mut sum = 0.0_f64;
        let mut n = 0_u32;
        // Center 50% of surround ≈ near-site ROI/morphology, not outer rim.
        for y in (sh / 4)..(3 * sh / 4) {
            for x in (sw / 4)..(3 * sw / 4) {
                sum += g.get_pixel(x, y).0[0] as f64;
                n += 1;
            }
        }
        let m = sum / n.max(1) as f64;
        eprintln!("NAC gain target from surround center mean={m:.1}");
        m
    } else {
        let mut wac_sum = 0.0_f64;
        let mut wac_n = 0_u32;
        for dlat in -4..=4 {
            for dlon in -4..=4 {
                wac_sum += sample_wac(
                    REINER_LON_EAST_DEG + dlon as f64 * 0.02,
                    REINER_LAT_DEG + dlat as f64 * 0.02,
                );
                wac_n += 1;
            }
        }
        wac_sum / wac_n as f64
    };
    let gain_border = (wac_local / nac_border.max(1.0)).clamp(0.05, 2.0);
    // Mid-alt dark stamp: border-only gain leaves the opaque NAC core ~35 DN
    // darker than the WAC ring (f3dd649 was ~12 DN with wide feather hiding
    // the core). Blend toward matching the NAC full-crop mean to local WAC.
    let mut nac_mean = 0.0_f64;
    let mut nac_n = 0_u32;
    for y in (0..nh).step_by(8) {
        for x in (0..nw).step_by(8) {
            let px = nac_img.get_pixel(x, y).0;
            nac_mean += (px[0] as f64 + px[1] as f64 + px[2] as f64) / 3.0;
            nac_n += 1;
        }
    }
    let nac_mean = nac_mean / nac_n.max(1) as f64;
    let gain_mean = (wac_local / nac_mean.max(1.0)).clamp(0.05, 2.0);
    // Mild border/mean blend only — no large overshoot (a9eaed9 1.70 made close
    // too bright without cleaning the mid-alt stamp).
    let gain = ((0.55 * gain_border + 0.45 * gain_mean) * gain_boost.clamp(0.5, 2.0))
        .clamp(0.05, 2.0);

    // Thin UV border feather only. feather_uv=0.42 left an opaque core of ~16%
    // half-width (central ~3% of texels) and detail=a*a pushed most of the patch
    // toward flat WAC gray — that read as large gray blobs in CloseField.
    // Keep gain match (removed the bright mid-alt rectangle); dissolve only a
    // ~6% UV border so the interior stays opaque NAC crater texture.
    let feather_uv = NAC_FEATHER_UV;
    let r_mean = crate::moon_globe::MOON_RADIUS_M;
    let cos_lat0 = REINER_LAT_DEG.to_radians().cos().max(1e-6);
    // NAC crop is ~4 km: half extent in metres from meta spacing*1023.5 ≈ 2047.
    let half_m = 2047.0_f64;

    // Prefer site-local surround (20 m ROI + 2 m core) as the feather target so the
    // mid-alt NAC edge dissolves into real regional NASA texture, not coarse WAC.
    let surround_path = assets_root.join("lunar/reiner-gamma/surround_albedo_2048.png");
    let surround_img = image::open(&surround_path).ok().map(|i| i.to_luma8());
    let surround_half = SurroundBounds::REINER_HALF_EXTENT_M;
    let sample_surround_or_wac = |east_m: f64, north_m: f64, lon: f64, lat: f64| -> f64 {
        if let Some(ref simg) = surround_img {
            if let Some(uv) = SurroundBounds::REINER.uv_for_east_north(east_m, north_m) {
                let (sw, sh) = simg.dimensions();
                let sx = ((uv[0] as f64) * (sw - 1) as f64).round() as u32;
                let sy = ((uv[1] as f64) * (sh - 1) as f64).round() as u32;
                return simg.get_pixel(sx.min(sw - 1), sy.min(sh - 1)).0[0] as f64;
            }
            let _ = surround_half;
        }
        sample_wac(lon, lat)
    };

    let mut out = Vec::with_capacity((nw * nh * 4) as usize);
    for y in 0..nh {
        let v = y as f64 / (nh - 1) as f64;
        for x in 0..nw {
            let u = x as f64 / (nw - 1) as f64;
            let edge = (u.min(1.0 - u).min(v).min(1.0 - v) / feather_uv).clamp(0.0, 1.0);
            // Smoothstep — clean rectangular dissolve (not a torn silhouette).
            let a = edge * edge * (3.0 - 2.0 * edge);

            let p = nac_img.get_pixel(x, y).0;
            let mut r = p[0] as f64 * gain;
            let mut g = p[1] as f64 * gain;
            let mut b = p[2] as f64 * gain;

            let east_m = -half_m + u * 2.0 * half_m;
            let south_m = -half_m + v * 2.0 * half_m;
            let north_m = -south_m;
            let lat = REINER_LAT_DEG + (north_m / r_mean).to_degrees();
            let lon = REINER_LON_EAST_DEG + (east_m / (r_mean * cos_lat0)).to_degrees();
            let under = sample_surround_or_wac(east_m, north_m, lon, lat);
            // Interior (a≈1) keeps full NAC; border softens into surround/WAC.
            r = under + (r - under) * a;
            g = under + (g - under) * a;
            b = under + (b - under) * a;

            out.push(r.clamp(0.0, 255.0).round() as u8);
            out.push(g.clamp(0.0, 255.0).round() as u8);
            out.push(b.clamp(0.0, 255.0).round() as u8);
            out.push((a * 255.0).clamp(0.0, 255.0).round() as u8);
        }
    }

    eprintln!(
        "NAC albedo match: nac_border={nac_border:.1} nac_mean={nac_mean:.1} wac_local={wac_local:.1} gain_border={gain_border:.3} gain_mean={gain_mean:.3} gain_boost={gain_boost:.3} gain={gain:.3} feather_uv={feather_uv}"
    );
    Ok((nw, nh, out))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assets_root() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets")
    }

    #[test]
    fn height_source_is_nasa_dtm_not_zip() {
        let grid = HeightGrid::load(&assets_root()).expect("height grid");
        let s = grid.path.to_string_lossy();
        assert!(s.contains("nac_dtm_reiner_2m_height_2048.png"));
        assert!(!s.contains("discarded-zip-lunar-ground"));
        assert!(!s.contains("Moon_Surface"));
        assert_eq!(grid.meta.source_product, "NAC_DTM_REINER_2M");
        assert!(grid.meta.source_url.contains("NAC_DTM_REINER_2M"));
        assert!((grid.meta.post_spacing_m - 2.0).abs() < 1e-3);
    }

    #[test]
    fn heightfield_mesh_has_nonzero_dem_relief() {
        let grid = HeightGrid::load(&assets_root()).expect("height grid");
        let (min_h, max_h) = grid.height_range_m();
        let relief = max_h - min_h;
        assert!(
            relief > 50.0,
            "expected tens of metres of NAC DTM relief, got {relief} (min={min_h} max={max_h})"
        );
        assert!(grid.meta.relief_m() > 50.0);

        let patch = load_nasa_reiner_heightfield(
            &assets_root(),
            HeightfieldMeshOptions { stride: 8 },
        )
        .expect("heightfield");
        assert!(patch.is_heightfield);
        assert!(patch.post_spacing_m > 0.0);
        // True scale: stride 8 → 16 m posts over ~4 km extent.
        assert!(
            (patch.half_extent_m - 2048.0).abs() < 20.0,
            "half_extent should stay ~2048 m true scale, got {}",
            patch.half_extent_m
        );

        let mut ymin = f32::INFINITY;
        let mut ymax = f32::NEG_INFINITY;
        for v in &patch.mesh.vertices {
            ymin = ymin.min(v.position[1]);
            ymax = ymax.max(v.position[1]);
        }
        assert!(
            ymax - ymin > 20.0,
            "displaced mesh Y span too small: {ymin}..{ymax}"
        );

        // Normals should not all be exactly +Y on a cratered DEM.
        let non_up = patch
            .mesh
            .vertices
            .iter()
            .filter(|v| (v.normal[1] - 1.0).abs() > 1e-3)
            .count();
        assert!(
            non_up > patch.mesh.vertices.len() / 10,
            "expected heightfield normals to tilt; non_up={non_up}/{}"
            , patch.mesh.vertices.len()
        );

        let hs = patch.height_path.to_string_lossy();
        assert!(hs.contains("nac_dtm_reiner_2m_height"));
        assert!(!hs.contains("discarded-zip"));
    }

    #[test]
    fn albedo_crop_is_present_and_not_zip_ground() {
        let root = assets_root();
        let patch = load_nasa_reiner_heightfield(&root, HeightfieldMeshOptions { stride: 16 })
            .expect("patch");
        let s = patch.albedo_path.to_string_lossy();
        assert!(!s.contains("discarded-zip-lunar-ground"));
        assert!(!s.contains("Moon_Surface"));
        assert!(s.contains("nac_dtm_reiner_2m_albedo_2048.png"));
    }

    #[test]
    fn moon_centered_patch_vertices_near_lunar_radius() {
        let root = assets_root();
        let (patch, seam) = load_nasa_reiner_heightfield_moon_centered(
            &root,
            HeightfieldMeshOptions { stride: 8 },
        )
        .expect("moon-centered NAC");
        assert!(patch.moon_centered);
        assert!(patch.is_heightfield);
        assert!(
            (patch.mean_radius_m as f64 - MOON_RADIUS_M).abs() < 5_000.0,
            "mean radius {} far from Moon R",
            patch.mean_radius_m
        );
        for v in patch.mesh.vertices.iter().step_by(17) {
            let r = (v.position[0].powi(2) + v.position[1].powi(2) + v.position[2].powi(2))
                .sqrt();
            assert!(
                (r as f64) > 1.72e6 && (r as f64) < 1.76e6,
                "vertex radius {r} not near lunar radius (flat plane bug?)"
            );
        }
        // Must not be a local Y-up plane around origin.
        let near_origin = patch
            .mesh
            .vertices
            .iter()
            .filter(|v| v.position[0].abs() < 5000.0 && v.position[2].abs() < 5000.0)
            .count();
        assert!(
            near_origin < patch.mesh.vertices.len() / 10,
            "too many verts near origin; expected Moon-centered placement"
        );
        if !seam.is_empty() {
            eprintln!(
                "seam samples: {:?}",
                seam.iter().map(|s| format!("{}:{:.1}", s.label, s.delta_m)).collect::<Vec<_>>()
            );
        }
    }

    #[test]
    fn nac_feather_keeps_opaque_interior() {
        let root = assets_root();
        let (w, h, rgba) = build_nac_albedo_matched_feathered(&root).expect("matched nac");
        assert_eq!(w, 2048);
        assert_eq!(h, 2048);
        let mut opaque = 0u64;
        let mut total = 0u64;
        // Sample a coarse grid for speed.
        for y in (0..h).step_by(8) {
            for x in (0..w).step_by(8) {
                let a = rgba[((y * w + x) * 4 + 3) as usize];
                total += 1;
                if a >= 250 {
                    opaque += 1;
                }
            }
        }
        let frac = opaque as f64 / total as f64;
        assert!(
            frac > 0.45,
            "expected large opaque NAC core after thin feather, got frac={frac:.3} opaque={opaque}/{total}"
        );
        // Center texel must be fully opaque with NAC detail (not flat WAC).
        let cx = w / 2;
        let cy = h / 2;
        let i = ((cy * w + cx) * 4) as usize;
        assert_eq!(rgba[i + 3], 255, "center alpha");
    }

    #[test]
    fn punch_hole_drops_triangles_under_nac_footprint() {
        let lat0 = REINER_LAT_DEG.to_radians();
        let lon0 = REINER_LON_EAST_DEG.to_radians();
        let dir0 = [
            lat0.cos() * lon0.cos(),
            lat0.sin(),
            lat0.cos() * lon0.sin(),
        ];
        let r = MOON_RADIUS_M;
        let p0 = [(dir0[0] * r) as f32, (dir0[1] * r) as f32, (dir0[2] * r) as f32];
        let east_lon = (REINER_LON_EAST_DEG + (10_000.0 / (MOON_RADIUS_M * lat0.cos())).to_degrees())
            .rem_euclid(360.0)
            .to_radians();
        let dir1 = [lat0.cos() * east_lon.cos(), lat0.sin(), lat0.cos() * east_lon.sin()];
        let p1 = [(dir1[0] * r) as f32, (dir1[1] * r) as f32, (dir1[2] * r) as f32];
        let mut mesh = crate::mesh::CpuMesh {
            vertices: vec![
                crate::mesh::Vertex { position: p0, normal: [0.0, 1.0, 0.0], uv: [0.0, 0.0] },
                crate::mesh::Vertex {
                    position: [p0[0] + 10.0, p0[1], p0[2]],
                    normal: [0.0, 1.0, 0.0],
                    uv: [0.0, 0.0],
                },
                crate::mesh::Vertex {
                    position: [p0[0], p0[1], p0[2] + 10.0],
                    normal: [0.0, 1.0, 0.0],
                    uv: [0.0, 0.0],
                },
                crate::mesh::Vertex { position: p1, normal: [0.0, 1.0, 0.0], uv: [0.0, 0.0] },
                crate::mesh::Vertex {
                    position: [p1[0] + 10.0, p1[1], p1[2]],
                    normal: [0.0, 1.0, 0.0],
                    uv: [0.0, 0.0],
                },
                crate::mesh::Vertex {
                    position: [p1[0], p1[1], p1[2] + 10.0],
                    normal: [0.0, 1.0, 0.0],
                    uv: [0.0, 0.0],
                },
            ],
            indices: vec![0, 1, 2, 3, 4, 5],
            material: "nasa_lunar_global".into(),
        };
        exclude_triangles_inside_nac_footprint(&mut mesh, nac_hole_half_extent_m(), NacHoleTest::Centroid);
        assert_eq!(mesh.indices, vec![3, 4, 5], "only far triangle should remain");
        assert!(nac_hole_half_extent_m() < NAC_HALF_EXTENT_M);
        assert!(NAC_ZFIGHT_BIAS_M <= 3.0);
    }
}
