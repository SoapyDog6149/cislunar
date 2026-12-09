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

    for node in document.nodes() {
        let name = node.name().unwrap_or("");
        if name == DISCARDED_GROUND_NODE {
            continue;
        }
        let Some(mesh) = node.mesh() else { continue };
        for primitive in mesh.primitives() {
            if primitive.mode() != Mode::Triangles {
                return Err(LanderLoadError::Unsupported(format!(
                    "non-triangle mode in {name}"
                )));
            }
            let reader = primitive.reader(|b| Some(&buffers[b.index()]));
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

            let material_name = primitive
                .material()
                .name()
                .unwrap_or("lander")
                .to_string();
            // Skip any material that still points at Moon_Surface maps if a node slipped through.
            if material_name.eq_ignore_ascii_case("Moon") {
                continue;
            }

            let mut vertices = Vec::with_capacity(positions.len());
            for i in 0..positions.len() {
                vertices.push(Vertex {
                    position: positions[i],
                    normal: normals[i],
                    uv: uvs[i],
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

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn asset_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets/lander")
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
