//! Vacuum main-engine plume.
//!
//! PLAN.md §21 / lighting-shading-plume.md: methalox is technically not very
//! visible; Prandtl–Meyer is the expansion bound, not opacity. Any visible gas
//! is a short faint core at the nozzle. The engine bell glows while thrusting.
//! Low = nested translucent cones; Medium/High = one raymarched volume. Both
//! share the same visibility target. No Mach diamonds, no smoke, no orange flame.
//!
//! Model space: body +z_B (thrust) = model +Y (design-frame-torque-contracts).
//! Exhaust goes along model -Y, starting just under the lander feet.

use crate::mesh::{CpuMesh, Vertex};

/// Nozzle / exhaust assumptions. Not VR900 ICD values; none are in this repo.
#[derive(Clone, Copy, Debug)]
pub struct NozzleAssumptions {
    /// Ratio of specific heats. Plan §18 #13 quotes gamma = 1.4 (nu_inf ~ 130.45 deg).
    pub gamma: f64,
    /// Nozzle exit Mach number. Assumption.
    pub exit_mach: f64,
    /// Nozzle exit radius (m). Assumption; VR900 exit diameter not in repo.
    pub exit_radius_m: f32,
    /// Visible core length from the nozzle (m). Artistic visibility clamp
    /// (plan §21): short faint core, not a 12 m cone to the ground.
    pub visible_length_m: f32,
}

impl Default for NozzleAssumptions {
    fn default() -> Self {
        Self {
            gamma: 1.4,
            exit_mach: 4.0,
            exit_radius_m: 0.35,
            // Short core only — PM angle still bounds the (almost invisible) fan.
            visible_length_m: 1.6,
        }
    }
}

/// Prandtl-Meyer function nu(M), radians.
pub fn prandtl_meyer_nu(mach: f64, gamma: f64) -> f64 {
    debug_assert!(gamma > 1.0, "gamma must be > 1.0, got {gamma}");
    let g = gamma.max(1.0 + 1e-6);
    let m2_minus_1 = (mach * mach - 1.0).max(0.0);
    let a = ((g + 1.0) / (g - 1.0)).sqrt();
    a * (((g - 1.0) / (g + 1.0)) * m2_minus_1).sqrt().atan()
        - m2_minus_1.sqrt().atan()
}

/// nu_inf = (sqrt((gamma+1)/(gamma-1)) - 1) * pi/2, radians.
pub fn prandtl_meyer_nu_inf(gamma: f64) -> f64 {
    debug_assert!(gamma > 1.0, "gamma must be > 1.0, got {gamma}");
    let g = gamma.max(1.0 + 1e-6);
    (((g + 1.0) / (g - 1.0)).sqrt() - 1.0) * std::f64::consts::FRAC_PI_2
}

/// Vacuum jet-boundary turning angle theta = nu_inf - nu(M_exit), radians.
pub fn vacuum_boundary_angle(exit_mach: f64, gamma: f64) -> f64 {
    prandtl_meyer_nu_inf(gamma) - prandtl_meyer_nu(exit_mach, gamma)
}

/// Plume boundary radius at axial distance x from the exit plane.
pub fn boundary_radius_m(n: &NozzleAssumptions, x_m: f32) -> f32 {
    let theta = vacuum_boundary_angle(n.exit_mach, n.gamma) as f32;
    n.exit_radius_m + x_m * theta.tan()
}

/// Number of nested translucent cones in the Low mesh plume.
pub const NESTED_CONES: u32 = 7;

const NOZZLE_Y: f32 = 0.05;

fn cone_shell(
    radius_frac: f32,
    n: &NozzleAssumptions,
    segments: u32,
    rings: u32,
) -> (Vec<Vertex>, Vec<u32>) {
    let segs = segments.max(8);
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    for ri in 0..=rings {
        let t = ri as f32 / rings as f32;
        let x = t * n.visible_length_m;
        let y = NOZZLE_Y - x;
        let radius = boundary_radius_m(n, x) * radius_frac;
        for si in 0..=segs {
            let a = (si as f32 / segs as f32) * std::f32::consts::TAU;
            let (s, c) = a.sin_cos();
            vertices.push(Vertex {
                position: [c * radius, y, s * radius],
                // normal.x carries the shell radius fraction for the shader.
                normal: [radius_frac, 0.0, 0.0],
                uv: [si as f32 / segs as f32, t],
            });
        }
    }
    let stride = segs + 1;
    for ri in 0..rings {
        for si in 0..segs {
            let i0 = ri * stride + si;
            let i1 = i0 + 1;
            let i2 = i0 + stride;
            let i3 = i2 + 1;
            indices.extend_from_slice(&[i0, i2, i1, i1, i2, i3]);
        }
    }
    (vertices, indices)
}

/// Low-tier mesh plume: nested translucent cones; visibility is shader-side.
pub fn nested_mesh_plume(n: &NozzleAssumptions) -> CpuMesh {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    for k in 0..NESTED_CONES {
        let frac = 0.22 + (1.0 - 0.22) * (k as f32 / (NESTED_CONES - 1) as f32);
        let (v, i) = cone_shell(frac, n, 32, 8);
        let base = vertices.len() as u32;
        vertices.extend(v);
        indices.extend(i.into_iter().map(|x| x + base));
    }
    CpuMesh {
        vertices,
        indices,
        material: "vacuum_plume".into(),
    }
}

/// Bounding cone for the volumetric path (same short length / visibility target).
pub fn volumetric_bounds_cone(n: &NozzleAssumptions) -> CpuMesh {
    let (mut vertices, mut indices) = cone_shell(1.0, n, 40, 2);
    let segs = 40_u32;
    let y_end = NOZZLE_Y - n.visible_length_m;
    let r_end = boundary_radius_m(n, n.visible_length_m);
    let center = vertices.len() as u32;
    vertices.push(Vertex {
        position: [0.0, y_end, 0.0],
        normal: [1.0, 0.0, 0.0],
        uv: [0.0, 1.0],
    });
    let ring = vertices.len() as u32;
    for si in 0..=segs {
        let a = (si as f32 / segs as f32) * std::f32::consts::TAU;
        let (s, c) = a.sin_cos();
        vertices.push(Vertex {
            position: [c * r_end, y_end, s * r_end],
            normal: [1.0, 0.0, 0.0],
            uv: [0.0, 1.0],
        });
    }
    for si in 0..segs {
        indices.extend_from_slice(&[center, ring + si, ring + si + 1]);
    }
    CpuMesh {
        vertices,
        indices,
        material: "vacuum_plume_volume".into(),
    }
}

/// Engine-bell glow while thrusting (methalox: the bell glows, the plume barely shows).
/// Bell location from the Nova-C glTF: central nozzle under the body.
pub const BELL_CENTER: [f32; 3] = [0.0, 0.32, -0.03];
pub const BELL_RADIUS_M: f32 = 0.26;

/// Crossed quads through the bell. normal.x = 1 core, 2 soft halo.
/// Kept tight so the glow reads as heat on the bell, not hanging exhaust.
pub fn engine_glow_quads() -> CpuMesh {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    let c = BELL_CENTER;
    for (half, tag) in [(BELL_RADIUS_M * 0.95, 1.0_f32), (BELL_RADIUS_M * 1.55, 2.0_f32)] {
        let planes: [[[f32; 3]; 2]; 3] = [
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0]],
            [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
        ];
        for [u, v] in planes {
            let base = vertices.len() as u32;
            for (su, sv) in [(-1.0_f32, -1.0_f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                vertices.push(Vertex {
                    position: [
                        c[0] + (u[0] * su + v[0] * sv) * half,
                        c[1] + (u[1] * su + v[1] * sv) * half,
                        c[2] + (u[2] * su + v[2] * sv) * half,
                    ],
                    normal: [tag, 0.0, 0.0],
                    uv: [su * 0.5 + 0.5, sv * 0.5 + 0.5],
                });
            }
            indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
        }
    }
    CpuMesh {
        vertices,
        indices,
        material: "engine_glow".into(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn prandtl_meyer_matches_plan_gamma_1_4() {
        let ninf = prandtl_meyer_nu_inf(1.4).to_degrees();
        assert!((ninf - 130.45).abs() < 0.02, "nu_inf {ninf}");
        let n2 = prandtl_meyer_nu(2.0, 1.4).to_degrees();
        assert!((n2 - 26.38).abs() < 0.02, "nu(2) {n2}");
        let theta = vacuum_boundary_angle(4.0, 1.4).to_degrees();
        assert!((theta - 64.67).abs() < 0.05, "theta {theta}");
    }

    #[test]
    fn nested_plume_is_short_core_inside_pm_boundary() {
        let n = NozzleAssumptions::default();
        assert!(n.visible_length_m <= 2.5, "visible core must stay short");
        let mesh = nested_mesh_plume(&n);
        assert_eq!(mesh.indices.len() % 3, 0);
        let mut fracs: Vec<f32> = mesh.vertices.iter().map(|v| v.normal[0]).collect();
        fracs.sort_by(|a, b| a.partial_cmp(b).unwrap());
        fracs.dedup_by(|a, b| (*a - *b).abs() < 1e-4);
        assert_eq!(fracs.len(), NESTED_CONES as usize);
        for v in &mesh.vertices {
            let x = NOZZLE_Y - v.position[1];
            let r = (v.position[0].powi(2) + v.position[2].powi(2)).sqrt();
            assert!(r <= boundary_radius_m(&n, x) + 1e-3);
            assert!(x <= n.visible_length_m + 1e-3);
        }
    }

    #[test]
    fn volumetric_bounds_are_closed() {
        let mesh = volumetric_bounds_cone(&NozzleAssumptions::default());
        assert!(mesh.indices.len() > 40 * 3);
    }

    #[test]
    fn engine_glow_has_core_and_halo_quads() {
        let m = engine_glow_quads();
        assert_eq!(m.indices.len(), 6 * 6);
        assert!(m.vertices.iter().any(|v| v.normal[0] == 1.0));
        assert!(m.vertices.iter().any(|v| v.normal[0] == 2.0));
    }
}
