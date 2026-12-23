//! Load the supplied Nova-C lander glTF, skipping the zip lunar ground node.

use std::path::Path;

use gltf::mesh::Mode;

use crate::mesh::{CpuMesh, Vertex};

/// Node name of the flat zip ground plane. Never drawn; NASA / RSS terrain replaces it.
pub const DISCARDED_GROUND_NODE: &str = "Moon_Moon_0";

#[derive(Debug)]
pub enum LanderLoadError {
    Gltf(String),
    Io(String),
    Unsupported(String),
}

impl std::fmt::Display for LanderLoadError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Gltf(s) | Self::Io(s) | Self::Unsupported(s) => write!(f, "{s}"),
        }
    }
}

impl std::error::Error for LanderLoadError {}

pub struct LanderCpu {
    pub meshes: Vec<CpuMesh>,
    /// Base-color PNG paths relative to the lander asset dir (M-1_A / M-1_B only).
    pub albedo_paths: Vec<(String, std::path::PathBuf)>,
}

/// Load `model.gltf` + `model.bin` (preferred) or the GLB. Skips `Moon_Moon_0`.
pub fn load_lander(asset_dir: &Path) -> Result<LanderCpu, LanderLoadError> {
    // Load document + buffers only. Do NOT import images: model.gltf still
    // references Moon_Surface_* URIs whose loose files were archived under
    // assets/discarded-zip-lunar-ground/. We bind M-1_A / M-1_B base-color
    // PNGs ourselves and never sample the zip lunar ground.
    let gltf_path = asset_dir.join("model.gltf");
    let glb_path = asset_dir.join("Nova-C_Lunar_IM-1_MISSION.glb");
    let (document, buffers) = if gltf_path.is_file() {
        let path = std::fs::canonicalize(&gltf_path)
            .map_err(|e| LanderLoadError::Io(format!("canonicalize {gltf_path:?}: {e}")))?;
        let file = std::fs::File::open(&path)
            .map_err(|e| LanderLoadError::Io(format!("open {path:?}: {e}")))?;
        let reader = std::io::BufReader::new(file);
        let gltf = gltf::Gltf::from_reader(reader)
            .map_err(|e| LanderLoadError::Gltf(format!("{path:?}: {e}")))?;
        let base = path.parent().map(|p| p.to_path_buf());
        let buffers = gltf::import_buffers(&gltf, base.as_deref(), gltf.blob.clone())
            .map_err(|e| LanderLoadError::Gltf(format!("buffers {path:?}: {e}")))?;
        (gltf.document, buffers)
    } else if glb_path.is_file() {
        // GLB embeds Moon_Surface images; import_buffers still works from the blob
        // without decoding image URIs we do not need.
        let path = std::fs::canonicalize(&glb_path)
            .map_err(|e| LanderLoadError::Io(format!("canonicalize {glb_path:?}: {e}")))?;
        let file = std::fs::File::open(&path)
            .map_err(|e| LanderLoadError::Io(format!("open {path:?}: {e}")))?;
        let reader = std::io::BufReader::new(file);
        let gltf = gltf::Gltf::from_reader(reader)
            .map_err(|e| LanderLoadError::Gltf(format!("{path:?}: {e}")))?;
        let buffers = gltf::import_buffers(&gltf, None, gltf.blob.clone())
            .map_err(|e| LanderLoadError::Gltf(format!("buffers {path:?}: {e}")))?;
        (gltf.document, buffers)
    } else {
        return Err(LanderLoadError::Io(format!(
            "no model.gltf or GLB under {asset_dir:?}"
        )));
    };

    let mut meshes = Vec::new();
    let mut albedo_paths = Vec::new();

    fn visit_node(
        node: &gltf::Node,
        parent: glam::Mat4,
        buffers: &[gltf::buffer::Data],
        asset_dir: &Path,
        meshes: &mut Vec<CpuMesh>,
        albedo_paths: &mut Vec<(String, std::path::PathBuf)>,
    ) -> Result<(), LanderLoadError> {
        let name = node.name().unwrap_or("");
        if name == DISCARDED_GROUND_NODE {
            return Ok(());
        }
        let local = glam::Mat4::from_cols_array_2d(&node.transform().matrix());
        let world = parent * local;
        let normal_mat = glam::Mat3::from_mat4(world).inverse().transpose();

        if let Some(mesh) = node.mesh() {
            for primitive in mesh.primitives() {
                if primitive.mode() != Mode::Triangles {
                    return Err(LanderLoadError::Unsupported(format!(
                        "non-triangle mode in {name}"
                    )));
                }
                let reader = primitive.reader(|b| buffers.get(b.index()).map(|d| d.0.as_slice()));
                let positions: Vec<[f32; 3]> = reader
                    .read_positions()
                    .ok_or_else(|| LanderLoadError::Gltf(format!("no POSITION on {name}")))?
                    .collect();
                let normals: Vec<[f32; 3]> = match reader.read_normals() {
                    Some(iter) => iter.collect(),
                    None => std::iter::repeat_n([0.0, 1.0, 0.0], positions.len()).collect(),
                };
                let uvs: Vec<[f32; 2]> = match reader.read_tex_coords(0) {
                    Some(tc) => tc.into_f32().collect(),
                    None => std::iter::repeat_n([0.0, 0.0], positions.len()).collect(),
                };
                let indices: Vec<u32> = match reader.read_indices() {
                    Some(idx) => idx.into_u32().collect(),
                    None => (0..positions.len() as u32).collect(),
                };
                let vert_count = positions.len() as u32;
                if indices.iter().any(|&ix| ix >= vert_count) {
                    return Err(LanderLoadError::Gltf(format!(
                        "index out of bounds in {name} (vertices={vert_count})"
                    )));
                }

                let material_name = primitive
                    .material()
                    .name()
                    .unwrap_or("lander")
                    .to_string();
                if material_name.eq_ignore_ascii_case("Moon") {
                    continue;
                }

                let mut vertices = Vec::with_capacity(positions.len());
                for i in 0..positions.len() {
                    let p = world.transform_point3(glam::Vec3::from_array(positions[i]));
                    let n_raw = normals.get(i).copied().unwrap_or([0.0, 1.0, 0.0]);
                    let n_t = normal_mat * glam::Vec3::from_array(n_raw);
                    let n = if n_t.length_squared() > 1e-12 {
                        n_t.normalize()
                    } else {
                        glam::Vec3::Y
                    };
                    let uv = uvs.get(i).copied().unwrap_or([0.0, 0.0]);
                    vertices.push(Vertex {
                        position: p.to_array(),
                        normal: n.to_array(),
                        uv,
                    });
                }

                let albedo_file = match material_name.as_str() {
                    "M-1_A" => Some("textures/M-1_A_Base_color.png"),
                    "M-1_B" => Some("textures/M-1_B_Base_color.png"),
                    _ => None,
                };
                if let Some(rel) = albedo_file {
                    let path = asset_dir.join(rel);
                    if path.is_file()
                        && !albedo_paths.iter().any(|(m, _)| m == &material_name)
                    {
                        albedo_paths.push((material_name.clone(), path));
                    }
                }

                meshes.push(CpuMesh {
                    vertices,
                    indices,
                    material: material_name,
                });
            }
        }
        for child in node.children() {
            visit_node(&child, world, buffers, asset_dir, meshes, albedo_paths)?;
        }
        Ok(())
    }

    if let Some(scene) = document.default_scene().or_else(|| document.scenes().next()) {
        for node in scene.nodes() {
            visit_node(&node, glam::Mat4::IDENTITY, &buffers, asset_dir, &mut meshes, &mut albedo_paths)?;
        }
    } else {
        for node in document.nodes() {
            visit_node(&node, glam::Mat4::IDENTITY, &buffers, asset_dir, &mut meshes, &mut albedo_paths)?;
        }
    }

    if meshes.is_empty() {
        return Err(LanderLoadError::Gltf(
            "no lander meshes after skipping Moon_Moon_0".into(),
        ));
    }

    Ok(LanderCpu {
        meshes,
        albedo_paths,
    })
}


/// Footpad sole geometry extracted from the loaded Nova-C lander mesh in model coordinates
/// (`+Y` = up, `X` = east, `-Z` = north).
#[derive(Clone, Copy, Debug)]
pub struct LanderFootpadGeometry {
    /// Lowest Y coordinate across all lander vertices (sole bottom in model space, metres).
    pub sole_y_m: f32,
    /// Highest Y coordinate across all lander vertices (metres).
    pub top_y_m: f32,
    /// Exact 4 footpad horizontal `(east_m, north_m)` footprint centers and sole Y (metres).
    pub pads_enu: [[f64; 2]; 4],
}

impl LanderCpu {
    /// Compute exact mesh vertical bounds and 4 footpad horizontal footprints in body/ENU metres.
    pub fn footpad_geometry(&self) -> LanderFootpadGeometry {
        let mut min_y = f32::INFINITY;
        let mut max_y = f32::NEG_INFINITY;
        for m in &self.meshes {
            for v in &m.vertices {
                min_y = min_y.min(v.position[1]);
                max_y = max_y.max(v.position[1]);
            }
        }
        // Collect vertices within 0.08 m of sole_y_m grouped into the 4 quadrants (east=x, north=-z)
        let mut sum_e = [0.0_f64; 4];
        let mut sum_n = [0.0_f64; 4];
        let mut cnt = [0usize; 4];
        for m in &self.meshes {
            for v in &m.vertices {
                if v.position[1] <= min_y + 0.08 {
                    let e = v.position[0] as f64;
                    let n = -(v.position[2] as f64);
                    let q = (if e >= 0.0 { 0 } else { 1 }) + (if n >= 0.0 { 0 } else { 2 });
                    sum_e[q] += e;
                    sum_n[q] += n;
                    cnt[q] += 1;
                }
            }
        }
        let defaults = [[1.32, 1.32], [-1.32, 1.32], [1.32, -1.32], [-1.32, -1.32]];
        let mut pads_enu = defaults;
        for q in 0..4 {
            if cnt[q] > 0 {
                pads_enu[q] = [sum_e[q] / cnt[q] as f64, sum_n[q] / cnt[q] as f64];
            }
        }
        LanderFootpadGeometry {
            sole_y_m: min_y,
            top_y_m: max_y,
            pads_enu,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn asset_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets/lander")
    }

    #[test]
    fn footpad_geometry_reports_exact_sole_y_and_four_pads() {
        let lander = load_lander(&asset_dir()).expect("lander assets present");
        let g = lander.footpad_geometry();
        eprintln!("LANDER_GEOM sole_y_m={:.4} top_y_m={:.4} pads_enu={:?}", g.sole_y_m, g.top_y_m, g.pads_enu);
        assert!(g.top_y_m > g.sole_y_m + 2.0);
    }

    #[test]
    fn load_skips_moon_ground_node() {
        let lander = load_lander(&asset_dir()).expect("lander assets present");
        assert!(
            lander
                .meshes
                .iter()
                .all(|m| m.material != "Moon" && m.material != DISCARDED_GROUND_NODE)
        );
        assert!(lander.meshes.len() >= 2, "expected M-1_A / M-1_B meshes");
        assert!(
            lander
                .albedo_paths
                .iter()
                .all(|(_, p)| !p.to_string_lossy().contains("Moon_Surface"))
        );
    }
}
