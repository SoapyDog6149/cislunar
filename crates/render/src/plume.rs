//! Vacuum main-engine plume (mesh path).
//!
//! Handoff Phase 3: Low tier uses a translucent mesh; Medium/High may later
//! switch to volumetric. This slice implements the **mesh** path only and
//! uses it for every tier until a volumetric path exists.
//!
//! Model space matches the Nova-C glTF / body map in
//! `docs/design-frame-torque-contracts.md`:
//! `(x,y,z)_model → (x, −z, y)_body`, so body `+z_B` (thrust) = model `+Y`.
//! Plume exhaust is opposite thrust → model `-Y`, starting near the feet
//! (engine bell at the low-`Y` end of the lander AABB).

use crate::mesh::{CpuMesh, Vertex};

/// Build a truncated cone along model `-Y` (exhaust).
///
/// `length_m` is how far the plume extends below the nozzle; `base_radius_m`
/// is the nozzle exit radius; `tip_radius_m` is the far-end radius (wider =
/// expanding vacuum plume).
pub fn mesh_vacuum_plume(
    length_m: f32,
    base_radius_m: f32,
    tip_radius_m: f32,
    segments: u32,
) -> CpuMesh {
    let segs = segments.max(6);
    let rings = 6_u32; // axial subdivisions for soft UV fade
    let nozzle_y = 0.05_f32; // just under lander feet (AABB ymin ≈ 0.02)

    let mut vertices = Vec::with_capacity(((rings + 1) * segs) as usize);
    let mut indices = Vec::new();

    for ri in 0..=rings {
        let t = ri as f32 / rings as f32;
        let y = nozzle_y - t * length_m;
        let radius = base_radius_m + (tip_radius_m - base_radius_m) * t;
        // UV.v = 0 at nozzle (opaque), 1 at tip (transparent in the shader).
        let v = t;
        for si in 0..segs {
            let a = (si as f32 / segs as f32) * std::f32::consts::TAU;
            let (s, c) = a.sin_cos();
            let x = c * radius;
            let z = s * radius;
            // Outward normal in XZ, slight −Y so the cone reads as a volume.
            let n = glam::Vec3::new(c, -0.25, s).normalize();
            vertices.push(Vertex {
                position: [x, y, z],
                normal: [n.x, n.y, n.z],
                uv: [si as f32 / segs as f32, v],
            });
        }
    }

    for ri in 0..rings {
        for si in 0..segs {
            let i0 = ri * segs + si;
            let i1 = ri * segs + (si + 1) % segs;
            let i2 = (ri + 1) * segs + si;
            let i3 = (ri + 1) * segs + (si + 1) % segs;
            indices.extend_from_slice(&[i0, i2, i1, i1, i2, i3]);
        }
    }

    CpuMesh {
        vertices,
        indices,
        material: "vacuum_plume".into(),
    }
}

/// Default look-dev plume: ~25 m exhaust, expanding vacuum cone.
pub fn lookdev_mesh_plume() -> CpuMesh {
    mesh_vacuum_plume(25.0, 0.35, 3.2, 20)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mesh_plume_has_triangles_and_fades_along_y() {
        let mesh = lookdev_mesh_plume();
        assert!(mesh.indices.len() >= 3 * 20 * 6);
        assert_eq!(mesh.indices.len() % 3, 0);
        assert!(mesh.vertices.len() > 20);
        let ys: Vec<f32> = mesh.vertices.iter().map(|v| v.position[1]).collect();
        let y_min = ys.iter().cloned().fold(f32::INFINITY, f32::min);
        let y_max = ys.iter().cloned().fold(f32::NEG_INFINITY, f32::max);
        assert!(y_max > -0.1, "nozzle near y=0, got max {y_max}");
        assert!(y_min < -20.0, "plume extends along -Y, got min {y_min}");
        // UV.v increases as Y decreases (toward tip).
        let mut tip_v = 0.0_f32;
        let mut base_v = 1.0_f32;
        for v in &mesh.vertices {
            if v.position[1] < y_min + 0.5 {
                tip_v = tip_v.max(v.uv[1]);
            }
            if v.position[1] > y_max - 0.5 {
                base_v = base_v.min(v.uv[1]);
            }
        }
        assert!(tip_v > 0.9, "tip uv.v should be ~1, got {tip_v}");
        assert!(base_v < 0.1, "base uv.v should be ~0, got {base_v}");
    }
}
