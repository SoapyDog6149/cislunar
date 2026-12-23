//! NASA LROC NAC Reiner Gamma terrain: heightfield from the 2 m DTM + co-registered albedo.
//!
//! The zip lunar ground (Moon_Moon_0 / Moon_Surface_*) is never used.
//! A flat textured plane remains available only as a development-only fallback.

use std::path::{Path, PathBuf};

use serde_json::Value;

use crate::mesh::{ground_plane, CpuMesh, Vertex};
use crate::moon_globe::{self, height_m_sldem_global_or_regional, GlobalDemKind, GlobalLdem, GlobalSldem, RegionalSldem, MOON_RADIUS_M};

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
    /// UV border over which NAC height eases into LDEM (0 = hard edge).
    /// Matches albedo feather so the DEM lighting rectangle dissolves with the crop.
    pub height_feather_uv: f64,
    /// Scale NAC−LDEM relief (1 = full 2 m DTM, 0 = pure LDEM). Mid-alt Descent
    /// uses <1 so crater self-shadows do not stamp an overcontrasted rectangle.
    pub height_relief_scale: f64,
    /// When true, replace NAC mesh normals with LDEM-frequency world normals.
    /// Do not enable for Descent/LLO: it erases 2 m crater relief (t148). Keep false;
    /// feather height into SLDEM/LDEM instead and shade with real mesh normals.
    pub shade_normals_from_ldem: bool,
}

impl Default for HeightfieldMeshOptions {
    fn default() -> Self {
        Self {
            stride: 1,
            height_feather_uv: 0.0,
            height_relief_scale: 1.0,
            shade_normals_from_ldem: false,
        }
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
    lola: Option<&GlobalLdem>,
    sldem: Option<&RegionalSldem>,
) -> Result<(CpuMesh, f32, f32, f32), TerrainError> {
    let assets_root = std::env::var("NOVA_ASSETS_ROOT").map(PathBuf::from).unwrap_or_else(|_| PathBuf::from("assets"));
    let sldem_global = GlobalSldem::load_optional(&assets_root);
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

            let nac_h = grid.sample(col, row);
            let u = ix as f32 / (posts_x - 1) as f32;
            let v = iz as f32 / (posts_z - 1) as f32;
            let feather = opts.height_feather_uv.clamp(0.0, 0.45);
            let relief = opts.height_relief_scale.clamp(0.0, 1.0);
            let h_abs = if let Some(dem) = lola {
                // Prefer SLDEM (~59 m) outside the opaque core so the NAC 2 m patch
                // feathers into regional height, not soft LDEM_64 (~0.47 km).
                let surround_h = height_m_sldem_global_or_regional(lon, lat, sldem_global.as_ref(), sldem, dem) as f64;
                let edge_a = if feather > 1e-6 {
                    let edge = (u.min(1.0 - u).min(v).min(1.0 - v) as f64 / feather).clamp(0.0, 1.0);
                    edge * edge * (3.0 - 2.0 * edge)
                } else {
                    1.0
                };
                // edge_a→0 at border (pure surround DEM); relief scales opaque-core NAC delta.
                (surround_h + (nac_h as f64 - surround_h) * edge_a * relief) as f32
            } else {
                nac_h
            };
            heights[(iz * posts_x + ix) as usize] = h_abs;
            let r = r_mean + h_abs as f64;
            let dir = moon_globe::latlon_to_unit(lat, lon);
            positions.push([
                (dir[0] * r) as f32,
                (dir[1] * r) as f32,
                (dir[2] * r) as f32,
            ]);
            uvs.push([u, v]);
        }
    }

    let idx = |x: u32, z: u32| -> usize { (z * posts_x + x) as usize };
    let mut normals = vec![[0.0_f32; 3]; positions.len()];
    let use_ldem_n = opts.shade_normals_from_ldem && lola.is_some();
    if use_ldem_n {
        let dem = lola.as_ref().unwrap();
        let base_deg = match dem.kind {
            GlobalDemKind::Ldem64 => 1.0 / 64.0,
            GlobalDemKind::Ldem16 => 1.0 / 16.0,
        };
        let r_m = MOON_RADIUS_M;
        for iz in 0..posts_z {
            for ix in 0..posts_x {
                let east_m = -half_x + ix as f32 * spacing;
                let south_m = -half_z + iz as f32 * spacing;
                let north_m = -south_m;
                let dlat = (north_m as f64) / r_m;
                let dlon = (east_m as f64) / (r_m * cos_lat0);
                let lat = REINER_LAT_DEG + dlat.to_degrees();
                let lon = REINER_LON_EAST_DEG + dlon.to_degrees();
                let lat_c = lat.clamp(-89.9, 89.9);
                let cos_lat = lat_c.to_radians().cos().max(0.02);
                let h_e = dem.height_m(lon + base_deg, lat_c) as f64;
                let h_w = dem.height_m(lon - base_deg, lat_c) as f64;
                let lat_n = (lat_c + base_deg).min(90.0);
                let lat_s = (lat_c - base_deg).max(-90.0);
                let h_n = dem.height_m(lon, lat_n) as f64;
                let h_s = dem.height_m(lon, lat_s) as f64;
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
                let i0 = idx(ix, iz);
                normals[i0] = [(n[0] / len) as f32, (n[1] / len) as f32, (n[2] / len) as f32];
            }
        }
        eprintln!(
            "NAC shade normals: LDEM frequency (base_deg={base_deg:.5}) — Sol/RSS continuous shading"
        );
    } else {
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
    let lola = match GlobalLdem::load_preferred(assets_root) {
        Ok(dem) => Some(dem),
        Err(e) => {
            eprintln!("seam/height-feather skipped (no LOLA): {e}");
            None
        }
    };
    let sldem = RegionalSldem::load_optional(assets_root);
    if opts.height_feather_uv > 1e-6 || opts.height_relief_scale < 0.999 {
        eprintln!(
            "NAC height feather_uv={:.3} relief_scale={:.3} sldem={}",
            opts.height_feather_uv,
            opts.height_relief_scale,
            sldem.is_some()
        );
    }
    let (mesh, reference, half_extent_m, mean_radius_m) =
        build_heightfield_mesh_moon_centered(&grid, opts, lola.as_ref(), sldem.as_ref())?;
    let stride = opts.stride.max(1);
    let posts_x = (grid.meta.cols - 1) / stride + 1;
    let posts_z = (grid.meta.rows - 1) / stride + 1;

    let seam = match lola.as_ref() {
        Some(dem) => measure_nac_lola_seam(&grid, dem),
        None => Vec::new(),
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
/// Soft edge so the 4 km NAC crop dissolves into the surround.
/// 0.32 ≈ 1.3 km dissolve each side — wide enough to hide the rectangle.
pub const NAC_FEATHER_UV: f64 = 0.36;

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




/// Acquisition-sun estimate for NAC_DTM_REINER_2M_MOSAIC_2M de-lighting.
///
/// The mosaic stacks several NAC stereo pairs with brightness equalization
/// (see NAC_DTM_REINER_2M_README), so a single SUB_SOLAR_AZIMUTH is not
/// published for the mosaic product. Azimuth/elevation below were fitted by
/// maximizing correlation between DEM shade and the 8-bit orthophoto
/// (az from north toward east, elevation above the local horizon).
pub const NAC_ACQ_SUN_AZIMUTH_DEG: f64 = 280.0;
pub const NAC_ACQ_SUN_ELEVATION_DEG: f64 = 25.0;
// Refit 16 Dec 2026: max corr(albedo, DEM shade) at az=280 el=25 (~0.154) vs
// el=52 (~0.149). Cast shadows remain ~0 on this 133 m relief DEM even at el=25.

/// Remove low-frequency baked illumination from the NAC orthophoto while
/// keeping high-frequency surface detail for later photometric relight.
///
/// Two passes:
/// 1. Divide by a heavily blurred luminance (retinex) — kills the broad dark
///    mosaic band and soft directional wash.
/// 2. On steep DEM slopes, divide by a soft shade from the fitted acquisition
///    sun — reduces crater-wall baked bright/dark that the blur leaves behind.
///
/// Does not invent texels outside the NAC crop. Does not use shaded-relief as
/// albedo. Output stays 8-bit display-referred for the existing gain/feather path.
fn delit_nac_orthophoto_rgb(
    rgb: &[u8],
    width: u32,
    height: u32,
    assets_root: &Path,
) -> Result<Vec<u8>, TerrainError> {
    let n = (width * height) as usize;
    let bpp = if rgb.len() >= n * 4 {
        4
    } else if rgb.len() >= n * 3 {
        3
    } else {
        return Err(TerrainError::Decode(format!(
            "delit: unexpected rgb len {} for {}x{}",
            rgb.len(),
            width,
            height
        )));
    };

    let mut luma = vec![0.0_f32; n];
    for i in 0..n {
        let o = i * bpp;
        luma[i] = (rgb[o] as f32 + rgb[o + 1] as f32 + rgb[o + 2] as f32) / 3.0;
    }

    // Low-frequency illumination via downsample → box blur → upsample.
    let lf = low_frequency_luma(&luma, width, height, 8, 5);
    let lf_med = median_f32(&lf).max(1.0);

    // DEM normals + acquisition shade (optional if height missing).
    let (dem_illum, slope) = match HeightGrid::load(assets_root) {
        Ok(grid) if grid.meta.cols == width && grid.meta.rows == height => {
            acquisition_dem_illum_and_slope(&grid)
        }
        Ok(grid) => {
            eprintln!(
                "NAC delit: height {}x{} != albedo {}x{}; DEM pass skipped",
                grid.meta.cols, grid.meta.rows, width, height
            );
            (vec![1.0_f32; n], vec![0.0_f32; n])
        }
        Err(e) => {
            eprintln!("NAC delit: height load failed ({e}); DEM pass skipped");
            (vec![1.0_f32; n], vec![0.0_f32; n])
        }
    };
    let dem_med = median_f32(&dem_illum).max(1e-3);

    let mut out_luma = vec![0.0_f32; n];
    let mut tmp = vec![0.0_f32; n];
    // Pass 1: retinex / LF divide. Slightly lower floor than terrain27 so more
    // of the broad acquisition wash leaves; still capped to avoid the terrain26
    // mid-gray stamp.
    for i in 0..n {
        // Stronger LF divide: acquisition wash is not DEM-cast (cast≈0 on this tile).
        let illum = (lf[i] / lf_med).clamp(0.30, 2.5);
        tmp[i] = luma[i] / illum;
    }
    let tmp_med = median_f32(&tmp).max(1e-3);
    let luma_med = median_f32(&luma).max(1.0);
    for i in 0..n {
        tmp[i] *= luma_med / tmp_med;
    }
    // Pass 2: slope-weighted DEM shade divide. Heavier on slopes so wall bake
    // can be replaced by simulated-sun shading (corr DEM↔albedo is only ~0.15).
    for i in 0..n {
        let w = (0.20 + 0.55 * (slope[i] * 3.0).clamp(0.0, 1.0)).clamp(0.0, 0.80);
        let dem_n = dem_illum[i] / dem_med;
        let illum2 = (1.0 - w) + w * dem_n;
        out_luma[i] = tmp[i] / illum2.max(0.28);
    }
    // Blend with source so real dark albedo (swirls) is not fully erased.
    // Stronger overall de-light so simulated-sun slope shading can dominate the
    // locked acquisition pattern (surface41 two-sun corr was ~0.95).
    const NAC_DELIT_STRENGTH_LIT: f32 = 0.88;
    const NAC_DELIT_STRENGTH_SHADOW: f32 = 0.94;
    for i in 0..n {
        let dem_n = dem_illum[i] / dem_med;
        let strength = if dem_n < 0.50 {
            NAC_DELIT_STRENGTH_SHADOW
        } else {
            NAC_DELIT_STRENGTH_LIT
        };
        out_luma[i] = luma[i] * (1.0 - strength) + out_luma[i] * strength;
    }
    let out_med = median_f32(&out_luma).max(1e-3);
    // Neutral mid before the surround/WAC gain match that follows.
    let target = 120.0_f32;
    let scale_l = target / out_med;

    let mut out = vec![0_u8; n * 3];
    for i in 0..n {
        let o = i * bpp;
        let src_l = luma[i].max(1.0);
        let factor = (out_luma[i] * scale_l) / src_l;
        for c in 0..3 {
            let v = (rgb[o + c] as f32 * factor).clamp(0.0, 255.0).round() as u8;
            out[i * 3 + c] = v;
        }
    }

    // Diagnostics: row-mean range before/after (broad band metric).
    let mut row_min_b = f32::INFINITY;
    let mut row_max_b = f32::NEG_INFINITY;
    let mut row_min_a = f32::INFINITY;
    let mut row_max_a = f32::NEG_INFINITY;
    for y in 0..height {
        let mut sb = 0.0_f32;
        let mut sa = 0.0_f32;
        for x in 0..width {
            let i = (y * width + x) as usize;
            sb += luma[i];
            sa += (out[i * 3] as f32 + out[i * 3 + 1] as f32 + out[i * 3 + 2] as f32) / 3.0;
        }
        let rb = sb / width as f32;
        let ra = sa / width as f32;
        row_min_b = row_min_b.min(rb);
        row_max_b = row_max_b.max(rb);
        row_min_a = row_min_a.min(ra);
        row_max_a = row_max_a.max(ra);
    }
    eprintln!(
        "NAC delit: acq sun az={NAC_ACQ_SUN_AZIMUTH_DEG:.0} el={NAC_ACQ_SUN_ELEVATION_DEG:.0} row_mean_before=[{row_min_b:.1},{row_max_b:.1}] after=[{row_min_a:.1},{row_max_a:.1}]"
    );
    Ok(out)
}

fn median_f32(v: &[f32]) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    let mut t = v.to_vec();
    let mid = t.len() / 2;
    t.select_nth_unstable_by(mid, |a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    t[mid]
}

/// Downsample by `factor`, blur `passes` times with a 5-tap box, bilinear upsample.
fn low_frequency_luma(luma: &[f32], width: u32, height: u32, factor: u32, passes: u32) -> Vec<f32> {
    let factor = factor.max(1);
    let sw = ((width + factor - 1) / factor).max(1);
    let sh = ((height + factor - 1) / factor).max(1);
    let mut small = vec![0.0_f32; (sw * sh) as usize];
    for sy in 0..sh {
        for sx in 0..sw {
            let x0 = sx * factor;
            let y0 = sy * factor;
            let x1 = ((sx + 1) * factor).min(width);
            let y1 = ((sy + 1) * factor).min(height);
            let mut sum = 0.0_f32;
            let mut count = 0_u32;
            for y in y0..y1 {
                for x in x0..x1 {
                    sum += luma[(y * width + x) as usize];
                    count += 1;
                }
            }
            small[(sy * sw + sx) as usize] = sum / count.max(1) as f32;
        }
    }
    let mut tmp = vec![0.0_f32; small.len()];
    for _ in 0..passes.max(1) {
        for y in 0..sh {
            for x in 0..sw {
                let mut s = 0.0_f32;
                for k in -2_i32..=2 {
                    let xx = (x as i32 + k).clamp(0, sw as i32 - 1) as u32;
                    s += small[(y * sw + xx) as usize];
                }
                tmp[(y * sw + x) as usize] = s / 5.0;
            }
        }
        for y in 0..sh {
            for x in 0..sw {
                let mut s = 0.0_f32;
                for k in -2_i32..=2 {
                    let yy = (y as i32 + k).clamp(0, sh as i32 - 1) as u32;
                    s += tmp[(yy * sw + x) as usize];
                }
                small[(y * sw + x) as usize] = s / 5.0;
            }
        }
    }
    let mut out = vec![0.0_f32; (width * height) as usize];
    let sx_scale = (sw - 1) as f32 / (width - 1).max(1) as f32;
    let sy_scale = (sh - 1) as f32 / (height - 1).max(1) as f32;
    for y in 0..height {
        let fy = y as f32 * sy_scale;
        let y0 = fy.floor() as u32;
        let y1 = (y0 + 1).min(sh - 1);
        let ty = fy - y0 as f32;
        for x in 0..width {
            let fx = x as f32 * sx_scale;
            let x0 = fx.floor() as u32;
            let x1 = (x0 + 1).min(sw - 1);
            let tx = fx - x0 as f32;
            let v00 = small[(y0 * sw + x0) as usize];
            let v10 = small[(y0 * sw + x1) as usize];
            let v01 = small[(y1 * sw + x0) as usize];
            let v11 = small[(y1 * sw + x1) as usize];
            let v0 = v00 + (v10 - v00) * tx;
            let v1 = v01 + (v11 - v01) * tx;
            out[(y * width + x) as usize] = v0 + (v1 - v0) * ty;
        }
    }
    out
}


/// Trace toward the acquisition sun across the 2 m DEM. Returns a per-texel
/// illumination factor: 1 = lit, ~0.16 = in a cast shadow from a crater rim.
/// Used only to identify acquisition-shadowed texels for de-lighting — not as albedo.
fn acquisition_cast_shadow_factor(grid: &HeightGrid) -> Vec<f32> {
    let w = grid.meta.cols as i32;
    let h = grid.meta.rows as i32;
    let n = (w * h) as usize;
    let spacing = grid.meta.post_spacing_m;
    let az = NAC_ACQ_SUN_AZIMUTH_DEG.to_radians();
    let el = NAC_ACQ_SUN_ELEVATION_DEG.to_radians();
    let sun_e = (az.sin() * el.cos()) as f32;
    let sun_n = (az.cos() * el.cos()) as f32;
    let sun_u = el.sin() as f32;
    let horiz = (sun_e * sun_e + sun_n * sun_n).sqrt().max(1e-6);
    // Grid: +col = east, +row = south (see acquisition_dem_illum_and_slope).
    // Step by 2 posts (~4 m) — enough for rim shadows, far cheaper than 1-post.
    let stride = 2.0_f32;
    let step_c = (sun_e / horiz) * stride;
    let step_r = (-sun_n / horiz) * stride;
    let step_up = (sun_u / horiz) * spacing * stride;
    // ~800 m is enough for typical NAC crater rim shadows at el=52 deg.
    let max_steps = ((800.0 / (spacing * stride)).ceil() as i32).clamp(4, 256);
    let mut factor = vec![1.0_f32; n];
    let mut n_shadow = 0_u32;
    for y in 0..h {
        for x in 0..w {
            let h0 = grid.sample(x as u32, y as u32);
            let mut shadowed = false;
            for s in 1..=max_steps {
                let fc = x as f32 + step_c * s as f32;
                let fr = y as f32 + step_r * s as f32;
                let ic = fc.round() as i32;
                let ir = fr.round() as i32;
                if ic < 0 || ir < 0 || ic >= w || ir >= h {
                    break;
                }
                // Small bias so the caster itself does not self-shadow.
                let ray_h = h0 + step_up * s as f32 + 1.0;
                if grid.sample(ic as u32, ir as u32) > ray_h {
                    shadowed = true;
                    break;
                }
            }
            if shadowed {
                factor[(y * w + x) as usize] = 0.16;
                n_shadow += 1;
            }
        }
    }
    let pct = 100.0 * n_shadow as f32 / n.max(1) as f32;
    eprintln!(
        "NAC delit cast-shadow: {n_shadow}/{n} texels ({pct:.2}%) az={NAC_ACQ_SUN_AZIMUTH_DEG:.0} el={NAC_ACQ_SUN_ELEVATION_DEG:.0}"
    );
    if pct < 0.05 {
        eprintln!(
            "NAC delit cast-shadow: INERT on this DEM (relief too gentle / sun too high for rim occlusion). Baked darks are not DEM cast shadows; relying on LF+slope de-light."
        );
    }
    factor
}

fn acquisition_dem_illum_and_slope(grid: &HeightGrid) -> (Vec<f32>, Vec<f32>) {
    let w = grid.meta.cols;
    let h = grid.meta.rows;
    let n = (w * h) as usize;
    let spacing = grid.meta.post_spacing_m;
    let az = NAC_ACQ_SUN_AZIMUTH_DEG.to_radians();
    let el = NAC_ACQ_SUN_ELEVATION_DEG.to_radians();
    let sun_e = (az.sin() * el.cos()) as f32;
    let sun_n = (az.cos() * el.cos()) as f32;
    let sun_u = el.sin() as f32;

    let mut illum = vec![1.0_f32; n];
    let mut slope = vec![0.0_f32; n];
    for y in 0..h {
        for x in 0..w {
            let i = (y * w + x) as usize;
            let xl = x.saturating_sub(1);
            let xr = (x + 1).min(w - 1);
            let yu = y.saturating_sub(1);
            let yd = (y + 1).min(h - 1);
            let dx = (xr - xl) as f32 * spacing;
            let dy = (yd - yu) as f32 * spacing;
            let dh_de = (grid.sample(xr, y) - grid.sample(xl, y)) / dx.max(1e-3);
            let dh_dn = -(grid.sample(x, yd) - grid.sample(x, yu)) / dy.max(1e-3);
            let mut nx = -dh_de;
            let mut ny = -dh_dn;
            let mut nz = 1.0_f32;
            let len = (nx * nx + ny * ny + nz * nz).sqrt().max(1e-6);
            nx /= len;
            ny /= len;
            nz /= len;
            let ndotl = (nx * sun_e + ny * sun_n + nz * sun_u).clamp(0.0, 1.0);
            let soft = 0.55 * ndotl + 0.45 * (ndotl / (ndotl + 0.35));
            illum[i] = 0.18 + 0.82 * soft;
            slope[i] = (nx * nx + ny * ny).sqrt();
        }
    }
    // Fold cast shadows into acquisition illumination (plan 4.4).
    let cast = acquisition_cast_shadow_factor(grid);
    for i in 0..n {
        illum[i] *= cast[i];
    }
    (illum, slope)
}



/// Low-frequency de-lit for site-local surround / ROI / WAC morphology mosaics.
///
/// Surround is a blend of NAC browse, 20 m ROI, and 100 m WAC morphology — all
/// acquisition-lit to some degree. No co-registered 2 m DEM spans the full
/// 40 km half-extent, so this is retinex-only (no DEM shade pass). Does not
/// invent texels outside the bake. Strength is higher than NAC because the
/// surround bake is milder LF and we need the NAC/surround seam to match after
/// NAC de-lit.
pub fn delit_vicinity_albedo_rgba(
    rgba: &[u8],
    width: u32,
    height: u32,
) -> Result<Vec<u8>, TerrainError> {
    let n = (width * height) as usize;
    if rgba.len() < n * 4 {
        return Err(TerrainError::Decode(format!(
            "vicinity delit: unexpected rgba len {} for {}x{}",
            rgba.len(),
            width,
            height
        )));
    }
    let mut luma = vec![0.0_f32; n];
    for i in 0..n {
        let o = i * 4;
        luma[i] = (rgba[o] as f32 + rgba[o + 1] as f32 + rgba[o + 2] as f32) / 3.0;
    }
    // Slightly wider LF than NAC (factor 8, more passes) — surround posts are ~20 m.
    let lf = low_frequency_luma(&luma, width, height, 8, 6);
    let lf_med = median_f32(&lf).max(1.0);
    const STRENGTH: f32 = 0.72;
    let mut out_luma = vec![0.0_f32; n];
    for i in 0..n {
        let illum = (lf[i] / lf_med).clamp(0.50, 1.9);
        let delit = luma[i] / illum;
        out_luma[i] = luma[i] * (1.0 - STRENGTH) + delit * STRENGTH;
    }
    // Preserve the center-half mean used as the NAC gain target, not only the
    // global median — otherwise vicinity delit pulls wac_local down and darkens
    // every descent/close/pad frame.
    let mut sum_b = 0.0_f32;
    let mut sum_a = 0.0_f32;
    let mut n_c = 0_u32;
    for y in (height / 4)..(3 * height / 4) {
        for x in (width / 4)..(3 * width / 4) {
            let i = (y * width + x) as usize;
            sum_b += luma[i];
            sum_a += out_luma[i];
            n_c += 1;
        }
    }
    let center_b = (sum_b / n_c.max(1) as f32).max(1.0);
    let center_a = (sum_a / n_c.max(1) as f32).max(1e-3);
    let scale = center_b / center_a;
    let mut out = vec![0_u8; n * 4];
    for i in 0..n {
        let o = i * 4;
        let src_l = luma[i].max(1.0);
        let factor = (out_luma[i] * scale) / src_l;
        for c in 0..3 {
            out[o + c] = (rgba[o + c] as f32 * factor).clamp(0.0, 255.0).round() as u8;
        }
        out[o + 3] = rgba[o + 3];
    }
    let mut row_min_b = f32::INFINITY;
    let mut row_max_b = f32::NEG_INFINITY;
    let mut row_min_a = f32::INFINITY;
    let mut row_max_a = f32::NEG_INFINITY;
    for y in 0..height {
        let mut sb = 0.0_f32;
        let mut sa = 0.0_f32;
        for x in 0..width {
            let i = (y * width + x) as usize;
            sb += luma[i];
            sa += (out[i * 4] as f32 + out[i * 4 + 1] as f32 + out[i * 4 + 2] as f32) / 3.0;
        }
        let rb = sb / width as f32;
        let ra = sa / width as f32;
        row_min_b = row_min_b.min(rb);
        row_max_b = row_max_b.max(rb);
        row_min_a = row_min_a.min(ra);
        row_max_a = row_max_a.max(ra);
    }
    eprintln!(
        "vicinity delit: {}x{} row_mean_before=[{row_min_b:.1},{row_max_b:.1}] after=[{row_min_a:.1},{row_max_a:.1}] strength={STRENGTH}",
        width, height
    );
    Ok(out)
}

/// Unsharp the surround's own crater rims (20 m ROI / 100 m WAC).
///
/// Parallax/KSA lesson: close terrain should look sharp from real data, not from
/// tiled orthophoto stamps. This restores high-frequency contrast already present
/// in the surround bake — it does not invent new craters (PLAN §18.1.21).
pub fn sharpen_vicinity_crater_edges(
    rgba: &[u8],
    width: u32,
    height: u32,
) -> Result<Vec<u8>, TerrainError> {
    let n = (width * height) as usize;
    if rgba.len() < n * 4 {
        return Err(TerrainError::Decode(format!(
            "vicinity sharpen: unexpected rgba len {} for {}x{}",
            rgba.len(),
            width,
            height
        )));
    }
    let mut luma = vec![0.0_f32; n];
    for i in 0..n {
        let o = i * 4;
        luma[i] = (rgba[o] as f32 + rgba[o + 1] as f32 + rgba[o + 2] as f32) / 3.0;
    }
    // Small LF: on 2048² / 40 km, radius 2 ≈ ~40 m — sharpens rim contrast, not bowls.
    let lf = low_frequency_luma(&luma, width, height, 2, 3);
    const AMOUNT: f32 = 0.0;
    let mut out = vec![0_u8; n * 4];
    for i in 0..n {
        let o = i * 4;
        let sharp = (luma[i] + AMOUNT * (luma[i] - lf[i])).clamp(0.0, 255.0);
        let src = luma[i].max(1.0);
        let factor = sharp / src;
        for c in 0..3 {
            out[o + c] = (rgba[o + c] as f32 * factor).clamp(0.0, 255.0).round() as u8;
        }
        out[o + 3] = rgba[o + 3];
    }
    eprintln!(
        "vicinity sharpen: {width}x{height} amount={AMOUNT} (own crater edges)"
    );
    Ok(out)
}

/// Box-blur RGBA (alpha preserved). Used to ease mid-alt NAC sharpness so the
/// 2 m crop does not sit as an over-sharp stamp on the 20 m surround.
pub fn blur_rgba_box(rgba: &[u8], width: u32, height: u32, radius: i32) -> Vec<u8> {
    let w = width as i32;
    let h = height as i32;
    let n = (width * height) as usize;
    let mut out = vec![0_u8; n * 4];
    let r = radius.max(0);
    if r == 0 {
        out.copy_from_slice(&rgba[..n * 4]);
        return out;
    }
    for y in 0..h {
        for x in 0..w {
            let mut sum = [0.0_f32; 3];
            let mut count = 0.0_f32;
            for dy in -r..=r {
                for dx in -r..=r {
                    let sx = (x + dx).clamp(0, w - 1);
                    let sy = (y + dy).clamp(0, h - 1);
                    let i = ((sy * w + sx) * 4) as usize;
                    sum[0] += rgba[i] as f32;
                    sum[1] += rgba[i + 1] as f32;
                    sum[2] += rgba[i + 2] as f32;
                    count += 1.0;
                }
            }
            let o = ((y * w + x) * 4) as usize;
            out[o] = (sum[0] / count).round().clamp(0.0, 255.0) as u8;
            out[o + 1] = (sum[1] / count).round().clamp(0.0, 255.0) as u8;
            out[o + 2] = (sum[2] / count).round().clamp(0.0, 255.0) as u8;
            out[o + 3] = rgba[o + 3];
        }
    }
    out
}


/// Descent / LLO (~5–150 km): NAC patch visible colour from site surround (LF),
/// not the 2 m orthophoto. Sol/RSS: one LF colour across footprint + surround.
/// Descent / LLO (~5–150 km): NAC elevation mesh keeps shape; visible colour is
/// global WAC (same map as the orbital globe), not the 2 m orthophoto and not
/// the site surround tile. Feather alpha only.
pub fn build_descent_nac_albedo_from_wac(
    assets_root: &Path,
    nac_size: u32,
    feather_uv: f64,
) -> Result<(u32, u32, Vec<u8>), TerrainError> {
    let wac_path = assets_root.join(crate::moon_globe::WAC_GLOBAL_ALBEDO_REL);
    let wac = image::open(&wac_path)
        .map_err(|e| TerrainError::Missing(format!("open WAC global {wac_path:?}: {e}")))?
        .to_rgba8();
    let (ww, wh) = wac.dimensions();
    let wac_px = wac.into_raw();
    // Bilinear: nearest WAC sampling looked blocky at LLO when stretched over the NAC UV.
    let sample_wac = |lon_east: f64, lat: f64| -> [u8; 3] {
        let lon = lon_east.rem_euclid(360.0);
        let la = lat.clamp(-90.0, 90.0);
        let uf = lon / 360.0 * ww as f64 - 0.5;
        let vf = (90.0 - la) / 180.0 * wh as f64 - 0.5;
        let x0 = uf.floor().clamp(0.0, (ww - 1) as f64) as u32;
        let y0 = vf.floor().clamp(0.0, (wh - 1) as f64) as u32;
        let x1 = (x0 + 1).min(ww - 1);
        let y1 = (y0 + 1).min(wh - 1);
        let tx = (uf - x0 as f64).clamp(0.0, 1.0) as f32;
        let ty = (vf - y0 as f64).clamp(0.0, 1.0) as f32;
        let pix = |x: u32, y: u32| -> [f32; 3] {
            let i = ((y * ww + x) * 4) as usize;
            [wac_px[i] as f32, wac_px[i + 1] as f32, wac_px[i + 2] as f32]
        };
        let p00 = pix(x0, y0);
        let p10 = pix(x1, y0);
        let p01 = pix(x0, y1);
        let p11 = pix(x1, y1);
        let mut out = [0_u8; 3];
        for k in 0..3 {
            let a = p00[k] * (1.0 - tx) + p10[k] * tx;
            let b = p01[k] * (1.0 - tx) + p11[k] * tx;
            out[k] = (a * (1.0 - ty) + b * ty).round().clamp(0.0, 255.0) as u8;
        }
        out
    };

    let nw = nac_size.max(2);
    let nh = nac_size.max(2);
    let nac_half = NAC_HALF_EXTENT_M;
    let feather = feather_uv.clamp(0.05, 0.45);
    let r_m = MOON_RADIUS_M;
    let cos_lat0 = REINER_LAT_DEG.to_radians().cos().max(1e-6);
    let mut nac = vec![0_u8; (nw * nh * 4) as usize];
    for y in 0..nh {
        let v = y as f64 / (nh - 1) as f64; // 0 = north, 1 = south
        let north_m = nac_half * (1.0 - 2.0 * v);
        for x in 0..nw {
            let u = x as f64 / (nw - 1) as f64;
            let east_m = nac_half * (2.0 * u - 1.0);
            let dlat = north_m / r_m;
            let dlon = east_m / (r_m * cos_lat0);
            let lat = REINER_LAT_DEG + dlat.to_degrees();
            let lon = REINER_LON_EAST_DEG + dlon.to_degrees();
            let rgb = sample_wac(lon, lat);
            let edge = u.min(1.0 - u).min(v).min(1.0 - v) / feather;
            let a = edge.clamp(0.0, 1.0);
            let a = a * a * (3.0 - 2.0 * a);
            let o = ((y * nw + x) * 4) as usize;
            nac[o] = rgb[0];
            nac[o + 1] = rgb[1];
            nac[o + 2] = rgb[2];
            nac[o + 3] = (a * 255.0).round().clamp(0.0, 255.0) as u8;
        }
    }
    eprintln!(
        "Descent NAC albedo: global WAC {ww}x{wh} -> {nw}x{nh} (ortho/surround off; feather_uv={feather:.3})"
    );
    Ok((nw, nh, nac))
}

/// Bake LDEM world-space normals into NAC UV (same footprint as the height mesh).
/// Gives per-pixel LDEM-frequency shading on the Descent NAC elevation mesh.
pub fn build_descent_nac_ldem_normal_rgba(
    assets_root: &Path,
    nac_size: u32,
) -> Result<(u32, u32, Vec<u8>), TerrainError> {
    let dem = GlobalLdem::load_preferred(assets_root).map_err(|e| {
        TerrainError::Missing(format!("LDEM for Descent NAC normals: {e}"))
    })?;
    let base_deg = match dem.kind {
        GlobalDemKind::Ldem64 => 1.0 / 64.0,
        GlobalDemKind::Ldem16 => 1.0 / 16.0,
    };
    let nw = nac_size.max(2);
    let nh = nac_size.max(2);
    let nac_half = NAC_HALF_EXTENT_M;
    let r_m = MOON_RADIUS_M;
    let cos_lat0 = REINER_LAT_DEG.to_radians().cos().max(1e-6);
    let mut out = vec![0_u8; (nw * nh * 4) as usize];
    for y in 0..nh {
        let v = y as f64 / (nh - 1) as f64;
        let north_m = nac_half * (1.0 - 2.0 * v);
        for x in 0..nw {
            let u = x as f64 / (nw - 1) as f64;
            let east_m = nac_half * (2.0 * u - 1.0);
            let dlat = north_m / r_m;
            let dlon = east_m / (r_m * cos_lat0);
            let lat = REINER_LAT_DEG + dlat.to_degrees();
            let lon = REINER_LON_EAST_DEG + dlon.to_degrees();
            let lat_c = lat.clamp(-89.9, 89.9);
            let cos_lat = lat_c.to_radians().cos().max(0.02);
            let h_e = dem.height_m(lon + base_deg, lat_c) as f64;
            let h_w = dem.height_m(lon - base_deg, lat_c) as f64;
            let lat_n = (lat_c + base_deg).min(90.0);
            let lat_s = (lat_c - base_deg).max(-90.0);
            let h_n = dem.height_m(lon, lat_n) as f64;
            let h_s = dem.height_m(lon, lat_s) as f64;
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
            let o = ((y * nw + x) * 4) as usize;
            for k in 0..3 {
                out[o + k] = (((n[k] / len) * 0.5 + 0.5) * 255.0).round().clamp(0.0, 255.0) as u8;
            }
            out[o + 3] = 255;
        }
    }
    eprintln!(
        "Descent NAC normals: LDEM world-space {nw}x{nh} (base_deg={base_deg:.5})"
    );
    Ok((nw, nh, out))
}

/// Load surround albedo PNG and apply vicinity de-lit (unless NOVA_SURROUND_DELIT=0).
/// Surround unsharp is frozen off (§4.1). Set NOVA_SURFACE_DETAIL=1 only to re-enable
/// the (currently zero-amount) sharpen path for experiments — do not retune upward.
pub fn load_surround_albedo_delit(
    assets_root: &Path,
    rel: &str,
) -> Result<(u32, u32, Vec<u8>), TerrainError> {
    let path = assets_root.join(rel);
    let img = image::open(&path)
        .map_err(|e| TerrainError::Missing(format!("open surround albedo {path:?}: {e}")))?
        .to_rgba8();
    let (w, h) = img.dimensions();
    let enabled = std::env::var("NOVA_SURROUND_DELIT")
        .map(|v| v != "0")
        .unwrap_or(true);
    let mut out = if !enabled {
        eprintln!("surround delit disabled (NOVA_SURROUND_DELIT=0)");
        img.into_raw()
    } else {
        delit_vicinity_albedo_rgba(img.as_raw(), w, h)?
    };
    // Default off. AMOUNT inside sharpen_vicinity_crater_edges is also 0.
    let sharpen = std::env::var("NOVA_SURFACE_DETAIL").map(|v| v == "1").unwrap_or(false);
    if sharpen {
        out = sharpen_vicinity_crater_edges(&out, w, h)?;
    } else {
        eprintln!("vicinity sharpen: skipped (frozen §4.1)");
    }
    Ok((w, h, out))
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
    build_nac_albedo_matched_feathered_ex(assets_root, gain_boost, NAC_FEATHER_UV, 0, false, 0)
}

/// `soft_blur_radius`: optional whole-patch blur (0 = none). Keep off for far-view.
/// `broad_albedo_radius`: far-view LF albedo only (Descent/LLO). 0 = keep photo HF.
/// Close/pad pass soft=0, broad=0, contrast=false.
pub fn build_nac_albedo_matched_feathered_ex(
    assets_root: &Path,
    gain_boost: f64,
    feather_uv_override: f64,
    soft_blur_radius: i32,
    contrast_match: bool,
    broad_albedo_radius: i32,
) -> Result<(u32, u32, Vec<u8>), TerrainError> {
    let nac_path = assets_root.join(NASA_REINER_ALBEDO_REL);
    let wac_path = assets_root.join(crate::moon_globe::WAC_GLOBAL_ALBEDO_REL);
    let nac_img_raw = image::open(&nac_path)
        .map_err(|e| TerrainError::Missing(format!("open NAC albedo {nac_path:?}: {e}")))?
        .to_rgba8();
    let (nw0, nh0) = nac_img_raw.dimensions();
    // De-lit baked reconnaissance lighting before gain-match / feather.
    // NOVA_NAC_DELIT=0 keeps the raw orthophoto (before/after look-dev compares).
    let delit_enabled = std::env::var("NOVA_NAC_DELIT").map(|v| v != "0").unwrap_or(true);
    let nac_img = if delit_enabled {
        let delit_rgb = delit_nac_orthophoto_rgb(nac_img_raw.as_raw(), nw0, nh0, assets_root)?;
        let mut img = image::RgbaImage::new(nw0, nh0);
        for y in 0..nh0 {
            for x in 0..nw0 {
                let i = ((y * nw0 + x) * 3) as usize;
                let a = nac_img_raw.get_pixel(x, y).0[3];
                img.put_pixel(
                    x,
                    y,
                    image::Rgba([delit_rgb[i], delit_rgb[i + 1], delit_rgb[i + 2], a]),
                );
            }
        }
        img
    } else {
        eprintln!("NAC delit disabled (NOVA_NAC_DELIT=0)");
        nac_img_raw
    };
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
    let surround_delit_cache: Option<(u32, u32, Vec<u8>)> =
        match load_surround_albedo_delit(assets_root, "lunar/reiner-gamma/surround_albedo_2048.png") {
            Ok(v) => Some(v),
            Err(e) => {
                eprintln!("NAC gain: surround delit unavailable ({e}); using raw/WAC");
                None
            }
        };
    let wac_local = if let Some((sw, sh, spix)) = surround_delit_cache.as_ref() {
        let mut sum = 0.0_f64;
        let mut n = 0_u32;
        // Center 50% of surround ≈ near-site ROI/morphology, not outer rim.
        for y in (*sh / 4)..(3 * *sh / 4) {
            for x in (*sw / 4)..(3 * *sw / 4) {
                let i = ((y * *sw + x) * 4) as usize;
                sum += (spix[i] as f64 + spix[i + 1] as f64 + spix[i + 2] as f64) / 3.0;
                n += 1;
            }
        }
        let m = sum / n.max(1) as f64;
        eprintln!("NAC gain target from de-lit surround center mean={m:.1}");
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

    // Mid-alt only: compress NAC local contrast toward the surround so the opaque
    // core does not read as an overcontrasted stamp (Darren). Close/pad keep full
    // contrast — prior compression + lowered gain darkened the pad ground.
    // 4.2 isolation: contrast_match is independent of soft_blur_radius.
    // NOVA_NAC_CONTRAST_MATCH=0 forces scale=1 even on Descent.
    let contrast_enabled = contrast_match
        && std::env::var("NOVA_NAC_CONTRAST_MATCH").map(|v| v != "0").unwrap_or(true);
    let contrast_scale = if contrast_enabled {
        let mut nac_var = 0.0_f64;
        let mut n_var = 0_u32;
        for y in (0..nh).step_by(8) {
            for x in (0..nw).step_by(8) {
                let px = nac_img.get_pixel(x, y).0;
                let l = (px[0] as f64 + px[1] as f64 + px[2] as f64) / 3.0;
                nac_var += (l * gain - wac_local) * (l * gain - wac_local);
                n_var += 1;
            }
        }
        let nac_std = (nac_var / n_var.max(1) as f64).sqrt().max(1.0);
        // Surround bake std is typically ~15–22; pull Descent NAC toward that.
        // §4.5: pull Descent NAC contrast down toward surround so the opaque core
        // is not an overcontrasted stamp beside soft collar.
        let target_std = 14.0_f64;
        let scale = (target_std / nac_std).clamp(0.22, 1.0);
        eprintln!(
            "NAC contrast match (Descent): nac_std={nac_std:.1} target_std={target_std:.1} contrast_scale={scale:.3}"
        );
        scale
    } else {
        eprintln!("NAC contrast match: skipped");
        1.0_f64
    };

    // Thin UV border feather only. feather_uv=0.42 left an opaque core of ~16%
    // half-width (central ~3% of texels) and detail=a*a pushed most of the patch
    // toward flat WAC gray — that read as large gray blobs in CloseField.
    // Keep gain match (removed the bright mid-alt rectangle); dissolve only a
    // ~6% UV border so the interior stays opaque NAC crater texture.
    let feather_uv = feather_uv_override.clamp(0.05, 0.45);
    let r_mean = crate::moon_globe::MOON_RADIUS_M;
    let cos_lat0 = REINER_LAT_DEG.to_radians().cos().max(1e-6);
    // NAC crop is ~4 km: half extent in metres from meta spacing*1023.5 ≈ 2047.
    let half_m = 2047.0_f64;

    // Prefer site-local de-lit surround as the feather target so the mid-alt NAC
    // edge dissolves into regional texture at the same lighting level as the
    // de-lit NAC core (not a gray stamp over baked surround).
    let sample_surround_or_wac = |east_m: f64, north_m: f64, lon: f64, lat: f64| -> f64 {
        if let Some((sw, sh, spix)) = surround_delit_cache.as_ref() {
            if let Some(uv) = SurroundBounds::REINER.uv_for_east_north(east_m, north_m) {
                let sx = ((uv[0] as f64) * (*sw - 1) as f64).round() as u32;
                let sy = ((uv[1] as f64) * (*sh - 1) as f64).round() as u32;
                let sx = sx.min(*sw - 1);
                let sy = sy.min(*sh - 1);
                let i = ((sy * *sw + sx) * 4) as usize;
                return (spix[i] as f64 + spix[i + 1] as f64 + spix[i + 2] as f64) / 3.0;
            }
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
            // Pull NAC toward local mean contrast before edge dissolve.
            r = wac_local + (r - wac_local) * contrast_scale;
            g = wac_local + (g - wac_local) * contrast_scale;
            b = wac_local + (b - wac_local) * contrast_scale;
            // Interior (a≈1) keeps matched NAC; border softens into surround/WAC.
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
        "NAC albedo match: nac_border={nac_border:.1} nac_mean={nac_mean:.1} wac_local={wac_local:.1} gain_border={gain_border:.3} gain_mean={gain_mean:.3} gain_boost={gain_boost:.3} gain={gain:.3} feather_uv={feather_uv} soft_blur={soft_blur_radius}"
    );
    // Optional whole-patch soft blur (off by default for 4.5). Edge continuity is
    // the albedo/height feather into surround/LDEM, not a blurred NASA core.
    let out = if soft_blur_radius > 0 {
        let blurred = blur_rgba_box(&out, nw, nh, soft_blur_radius);
        eprintln!("NAC mid-alt soft blur radius={soft_blur_radius}");
        blurred
    } else {
        out
    };
    // Far-view: keep broad albedo only; crater shape comes from DEM normals/lighting.
    let out = if broad_albedo_radius > 0 {
        let r = broad_albedo_radius.clamp(8, 96);
        let blurred = blur_rgba_box(&out, nw, nh, r);
        let mut mixed = out.clone();
        for i in (0..mixed.len()).step_by(4) {
            mixed[i] = blurred[i];
            mixed[i + 1] = blurred[i + 1];
            mixed[i + 2] = blurred[i + 2];
            // keep alpha from feathered path
        }
        eprintln!("NAC far-view broad albedo radius={r} (HF photo contrast removed; DEM carries craters)");
        mixed
    } else {
        out
    };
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
            HeightfieldMeshOptions { stride: 8, height_feather_uv: 0.0, height_relief_scale: 1.0, shade_normals_from_ldem: false },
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
        let patch = load_nasa_reiner_heightfield(&root, HeightfieldMeshOptions { stride: 16, height_feather_uv: 0.0, height_relief_scale: 1.0, shade_normals_from_ldem: false })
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
            HeightfieldMeshOptions { stride: 8, height_feather_uv: 0.0, height_relief_scale: 1.0, shade_normals_from_ldem: false },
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
    fn vicinity_delit_reduces_row_mean_span() {
        let root = assets_root();
        let (w, h, rgba) = load_surround_albedo_delit(
            &root,
            "lunar/reiner-gamma/surround_albedo_2048.png",
        )
        .expect("surround delit");
        assert_eq!(w, 2048);
        assert_eq!(h, 2048);
        let raw = image::open(root.join("lunar/reiner-gamma/surround_albedo_2048.png"))
            .expect("raw")
            .to_rgba8();
        let mut bmin = f64::INFINITY;
        let mut bmax = f64::NEG_INFINITY;
        let mut amin = f64::INFINITY;
        let mut amax = f64::NEG_INFINITY;
        for y in 0..h {
            let mut sb = 0.0_f64;
            let mut sa = 0.0_f64;
            for x in 0..w {
                let p = raw.get_pixel(x, y).0;
                sb += (p[0] as f64 + p[1] as f64 + p[2] as f64) / 3.0;
                let i = ((y * w + x) * 4) as usize;
                sa += (rgba[i] as f64 + rgba[i + 1] as f64 + rgba[i + 2] as f64) / 3.0;
            }
            let rb = sb / w as f64;
            let ra = sa / w as f64;
            bmin = bmin.min(rb);
            bmax = bmax.max(rb);
            amin = amin.min(ra);
            amax = amax.max(ra);
        }
        let before_span = bmax - bmin;
        let after_span = amax - amin;
        assert!(
            after_span < before_span * 0.85,
            "expected vicinity delit to shrink row-mean span; before={before_span:.1} after={after_span:.1}"
        );
    }

    #[test]
    fn nac_delit_flattens_row_mean_band() {
        let root = assets_root();
        let nac_path = root.join(NASA_REINER_ALBEDO_REL);
        let raw = image::open(&nac_path).expect("nac").to_rgba8();
        let (w, h) = raw.dimensions();
        let delit = delit_nac_orthophoto_rgb(raw.as_raw(), w, h, &root).expect("delit");
        // Row-mean dynamic range should shrink vs raw (broad dark band removed).
        let mut before_min = f64::INFINITY;
        let mut before_max = f64::NEG_INFINITY;
        let mut after_min = f64::INFINITY;
        let mut after_max = f64::NEG_INFINITY;
        for y in 0..h {
            let mut sb = 0.0_f64;
            let mut sa = 0.0_f64;
            for x in 0..w {
                let p = raw.get_pixel(x, y).0;
                sb += (p[0] as f64 + p[1] as f64 + p[2] as f64) / 3.0;
                let i = ((y * w + x) * 3) as usize;
                sa += (delit[i] as f64 + delit[i + 1] as f64 + delit[i + 2] as f64) / 3.0;
            }
            let rb = sb / w as f64;
            let ra = sa / w as f64;
            before_min = before_min.min(rb);
            before_max = before_max.max(rb);
            after_min = after_min.min(ra);
            after_max = after_max.max(ra);
        }
        let before_span = before_max - before_min;
        let after_span = after_max - after_min;
        assert!(
            after_span < before_span * 0.70,
            "expected delit to shrink row-mean span; before={before_span:.1} after={after_span:.1}"
        );
        // High-frequency energy should not collapse (detail kept).
        let mut hf_b = 0.0_f64;
        let mut hf_a = 0.0_f64;
        let mut n = 0_u64;
        for y in (1..h - 1).step_by(4) {
            for x in (1..w - 1).step_by(4) {
                let p = raw.get_pixel(x, y).0;
                let c = (p[0] as f64 + p[1] as f64 + p[2] as f64) / 3.0;
                let p2 = raw.get_pixel(x + 1, y).0;
                let c2 = (p2[0] as f64 + p2[1] as f64 + p2[2] as f64) / 3.0;
                hf_b += (c - c2).abs();
                let i = ((y * w + x) * 3) as usize;
                let i2 = ((y * w + x + 1) * 3) as usize;
                let a = (delit[i] as f64 + delit[i + 1] as f64 + delit[i + 2] as f64) / 3.0;
                let a2 = (delit[i2] as f64 + delit[i2 + 1] as f64 + delit[i2 + 2] as f64) / 3.0;
                hf_a += (a - a2).abs();
                n += 1;
            }
        }
        let ratio = (hf_a / n as f64) / (hf_b / n as f64).max(1e-6);
        assert!(
            ratio > 0.70,
            "delit removed too much high-frequency detail; hf_ratio={ratio:.3}"
        );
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
        // NAC_FEATHER_UV=0.36 dissolves ~1.3 km on each side of the 4 km crop.
        // The old >0.45 bar matched the earlier 0.15 thin feather; with the
        // current wide dissolve the opaque core is the smoothstep interior.
        let mut expected_opaque = 0u64;
        for y in (0..h).step_by(8) {
            let v = y as f64 / (h - 1) as f64;
            for x in (0..w).step_by(8) {
                let u = x as f64 / (w - 1) as f64;
                let edge = (u.min(1.0 - u).min(v).min(1.0 - v) / NAC_FEATHER_UV).clamp(0.0, 1.0);
                let a = edge * edge * (3.0 - 2.0 * edge);
                if (a * 255.0).clamp(0.0, 255.0).round() as u8 >= 250 {
                    expected_opaque += 1;
                }
            }
        }
        assert_eq!(
            opaque, expected_opaque,
            "opaque NAC core should follow feather_uv={NAC_FEATHER_UV}, got frac={frac:.3} opaque={opaque}/{total} expected={expected_opaque}"
        );
        assert!(
            opaque > 0,
            "expected a remaining opaque NAC core after the wide feather, got frac={frac:.3} opaque={opaque}/{total}"
        );
        // Center texel must be fully opaque with NAC detail (not flat WAC).
        let cx = w / 2;
        let cy = h / 2;
        let i = ((cy * w + cx) * 4) as usize;
        assert_eq!(rgba[i + 3], 255, "center alpha");
        // Crop corners sit in the dissolve band and must not stay opaque.
        for (x, y) in [(0, 0), (w - 1, 0), (0, h - 1), (w - 1, h - 1)] {
            let a = rgba[((y * w + x) * 4 + 3) as usize];
            assert_eq!(a, 0, "corner ({x},{y}) alpha");
        }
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
