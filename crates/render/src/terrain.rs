//! NASA lunar surface albedo for the Reiner Gamma look-dev patch.

use std::path::{Path, PathBuf};

use crate::mesh::{ground_plane, CpuMesh};

/// Runtime crop committed under assets/lunar/reiner-gamma/.
pub const NASA_REINER_ALBEDO_REL: &str =
    "lunar/reiner-gamma/nac_dtm_reiner_2m_albedo_2048.png";

#[derive(Debug)]
pub enum TerrainError {
    Missing(String),
}

impl std::fmt::Display for TerrainError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Missing(s) => write!(f, "{s}"),
        }
    }
}

impl std::error::Error for TerrainError {}

pub struct NasaTerrainPatch {
    pub mesh: CpuMesh,
    pub albedo_path: PathBuf,
    /// Half-extent of the plane in metres (crop is ~4096 m across).
    pub half_extent_m: f32,
}

/// Flat textured plane using the NASA LROC NAC Reiner 2 m orthophoto crop.
///
/// Does **not** load `Moon_Moon_0` or any `Moon_Surface_*` / `Ground_opacity.jpg`.
pub fn load_nasa_reiner_plane(assets_root: &Path) -> Result<NasaTerrainPatch, TerrainError> {
    let albedo_path = assets_root.join(NASA_REINER_ALBEDO_REL);
    if !albedo_path.is_file() {
        return Err(TerrainError::Missing(format!(
            "missing NASA albedo crop at {albedo_path:?}"
        )));
    }
    // Full crop is 2048 px * 2 m/px = 4096 m across. Clipmaps will use that
    // world scale later. For this look-dev close-up we expose a helper that
    // builds a smaller plane; the albedo file is still the NASA crop.
    let half_extent_m = 2048.0_f32;
    let mesh = ground_plane(half_extent_m, 0.0);
    Ok(NasaTerrainPatch {
        mesh,
        albedo_path,
        half_extent_m,
    })
}

/// Look-dev near-field plane: maps the full NASA albedo crop across half_extent_m.
/// World-scale clipmaps replace this in a later Phase 3 slice.
pub fn near_field_plane(half_extent_m: f32) -> CpuMesh {
    let mut mesh = ground_plane(half_extent_m, 0.0);
    mesh.material = "nasa_lunar".into();
    mesh
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nasa_crop_is_present_and_not_zip_ground() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets");
        let patch = load_nasa_reiner_plane(&root).expect("NASA crop");
        let s = patch.albedo_path.to_string_lossy();
        assert!(!s.contains("discarded-zip-lunar-ground"));
        assert!(!s.contains("Moon_Surface"));
        assert!(s.contains("nac_dtm_reiner_2m_albedo_2048.png"));
    }
}
