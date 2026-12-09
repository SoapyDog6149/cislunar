//! Camera-relative transforms and reversed-Z projection.
//!
//! Simulation state stays f64 / Moon-centered. Before upload we subtract the
//! camera position in f64 and cast to f32 so the lander (<1 m) and distant
//! terrain share a depth buffer without precision collapse.

use glam::{DVec3, Mat4, Vec3};

/// Infinite-far reversed-Z perspective for wgpu clip space (Z in [0, 1]).
///
/// Depth attachment: Depth32Float, clear 0.0, compare GreaterEqual.
/// Near-plane geometry maps near 1.0; infinity maps to 0.0.
pub fn perspective_reversed_z(fovy_rad: f32, aspect: f32, z_near: f32) -> Mat4 {
    assert!(aspect > 0.0 && fovy_rad > 0.0 && z_near > 0.0);
    let f = 1.0 / (fovy_rad * 0.5).tan();
    Mat4::from_cols(
        glam::Vec4::new(f / aspect, 0.0, 0.0, 0.0),
        glam::Vec4::new(0.0, f, 0.0, 0.0),
        glam::Vec4::new(0.0, 0.0, 0.0, -1.0),
        glam::Vec4::new(0.0, 0.0, z_near, 0.0),
    )
}

/// View matrix from an f64 eye / target / up, returning f32 view that already
/// treats the eye as the origin (camera-relative world).
pub fn look_at_camera_relative(eye: DVec3, target: DVec3, up: DVec3) -> (Mat4, DVec3) {
    let forward = (target - eye).normalize();
    let right = forward.cross(up).normalize();
    let cam_up = right.cross(forward);
    let view = Mat4::from_cols(
        Vec3::new(right.x as f32, cam_up.x as f32, -forward.x as f32).extend(0.0),
        Vec3::new(right.y as f32, cam_up.y as f32, -forward.y as f32).extend(0.0),
        Vec3::new(right.z as f32, cam_up.z as f32, -forward.z as f32).extend(0.0),
        glam::Vec4::new(0.0, 0.0, 0.0, 1.0),
    );
    (view, eye)
}

/// Translate object-space positions through an f64 world pose into camera-relative f32.
pub fn translate_positions_camera_relative(
    positions: &[[f32; 3]],
    eye: DVec3,
    world_translation: DVec3,
) -> Vec<[f32; 3]> {
    let origin = world_translation - eye;
    positions
        .iter()
        .map(|p| {
            [
                p[0] + origin.x as f32,
                p[1] + origin.y as f32,
                p[2] + origin.z as f32,
            ]
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reversed_z_maps_near_above_far() {
        let proj = perspective_reversed_z(std::f32::consts::FRAC_PI_3, 16.0 / 9.0, 0.1);
        let near = proj.project_point3(Vec3::new(0.0, 0.0, -0.1));
        let mid = proj.project_point3(Vec3::new(0.0, 0.0, -10.0));
        let farish = proj.project_point3(Vec3::new(0.0, 0.0, -1.0e4));
        assert!(near.z > mid.z, "near={near:?} mid={mid:?}");
        assert!(mid.z > farish.z, "mid={mid:?} far={farish:?}");
    }

    #[test]
    fn camera_relative_origin_is_zero() {
        let eye = DVec3::new(1.0e6, 2.0e6, 3.0e6);
        let (view, eye_out) = look_at_camera_relative(eye, eye + DVec3::NEG_Z, DVec3::Y);
        assert_eq!(eye_out, eye);
        let p = view.transform_point3(Vec3::ZERO);
        assert!(p.length() < 1e-5, "{p:?}");
    }
}
