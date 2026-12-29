//! Approximate Nova-C RCS layout (Phase 1).
//!
//! **This layout is approximate, not measured from the flight vehicle.**
//!
//! Sources:
//! - LORS / public: cold-gas helium, two redundant branches, **4 quads** total
//!   (<https://github.com/Official-MoonDao/LORS/blob/main/landers/NOVA_C.MD>).
//! - Wikipedia / eoPortal: each helium RCS thruster produces **4.45 N (1 lbf)**.
//! - Model bounds (glTF, Y-up): `M-1_A` ≈ X±2.18, Y 0.02–4.38, Z±1.94;
//!   footpads in handoff body (±1.32, ±1.32, −1.92) m.
//! - Prototype abstract `maxRcsPitchYaw = 280 N·m` is **not** a thruster layout.
//!   With 4.45 N and deck height above CG ≈ 1.03 m, four same-sense nozzles
//!   yield |τ| ≈ 4 × 4.45 × 1.03 ≈ 18 N·m — far below that prototype clamp.
//!
//! ## Model → body axis map (assumption)
//!
//! glTF / Sketchfab export is Y-up. Body is Z-nose. Mapping that preserves
//! right-handedness:
//!
//! ```text
//! (x, y, z)_model  →  (x, −z, y)_body
//! model +Y (up)    →  body +Z (nose)
//! model +X         →  body +X (starboard)   [assumption]
//! model +Z         →  body −Y (ventral)     [assumption]
//! ```
//!
//! Horizontal starboard vs dorsal is not uniquely fixed by the footpad square;
//! the assumption above is recorded so later mesh work can correct it.
//!
//! Quads sit on the upper airframe near the four corners, body z ≈ +1.15 m
//! (above wet CG at +0.12 m), radial half-extent 0.95 m.

use crate::actuators::{RcsLayout, RcsThruster};
use crate::frames::{Body, Position, Vec3};

/// Documented public per-nozzle thrust (N). Approximate for sim; not an
/// Intuitive Machines delivered ICD value in this repo.
pub const RCS_THRUSTER_THRUST_N: f64 = 4.45;

/// Approximate quad corner half-extent in body x/y (m).
pub const RCS_QUAD_ARM_M: f64 = 0.95;

/// Approximate quad deck height in body z (m).
pub const RCS_QUAD_Z_M: f64 = 1.15;

const IDS: [&str; 16] = [
    "Q0_PX", "Q0_MX", "Q0_PY", "Q0_MY",
    "Q1_PX", "Q1_MX", "Q1_PY", "Q1_MY",
    "Q2_PX", "Q2_MX", "Q2_PY", "Q2_MY",
    "Q3_PX", "Q3_MX", "Q3_PY", "Q3_MY",
];

/// Build the approximate 4-quad × 4-nozzle layout (16 thrusters).
///
/// Each quad at `(±a, ±a, z)` has nozzles firing ±x and ±y in body.
pub fn approximate_nova_c_rcs_layout() -> RcsLayout {
    let a = RCS_QUAD_ARM_M;
    let z = RCS_QUAD_Z_M;
    let f = RCS_THRUSTER_THRUST_N;
    let corners: [[f64; 2]; 4] = [[a, a], [a, -a], [-a, a], [-a, -a]];
    let dirs: [Vec3<Body>; 4] = [
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(-1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, -1.0, 0.0),
    ];
    let mut thrusters = Vec::with_capacity(16);
    let mut i = 0usize;
    for xy in corners {
        for dir in dirs {
            thrusters.push(RcsThruster {
                position_body: Position(Vec3::new(xy[0], xy[1], z)),
                thrust_direction_body: dir,
                max_thrust_n: f,
                id: std::borrow::Cow::Borrowed(IDS[i]),
            });
            i += 1;
        }
    }
    RcsLayout { thrusters }
}

fn find_index(layout: &RcsLayout, id: &str) -> Option<usize> {
    layout.thrusters.iter().position(|t| t.id.as_ref() == id)
}

fn throttle_ids_or_axis(layout: &RcsLayout, ids: &[&str], axis: usize, sign: f64) -> Vec<f64> {
    let mut t = vec![0.0; layout.len()];
    let mut all_found = true;
    for id in ids {
        if let Some(idx) = find_index(layout, id) {
            t[idx] = 1.0;
        } else {
            all_found = false;
            break;
        }
    }
    if all_found {
        return t;
    }
    // Generic geometric fallback for non-Nova-C data-driven crafts:
    // fire thrusters producing positive torque about `sign * axis_hat` around the centroid.
    let mut out = vec![0.0; layout.len()];
    if layout.thrusters.is_empty() {
        return out;
    }
    let cg = Vec3::<Body>::new(0.0, 0.0, 0.0);
    for (i, th) in layout.thrusters.iter().enumerate() {
        let r = th.position_body.0 - cg;
        let f = th.thrust_direction_body.scale(th.max_thrust_n);
        let tau = r.cross(f);
        let comp = match axis {
            0 => tau.x,
            1 => tau.y,
            _ => tau.z,
        };
        if comp * sign > 0.05 {
            out[i] = 1.0;
        }
    }
    out
}

/// Couples for ±L / ±M / ±N body-torque sign tests (exact Nova-C IDs with geometric fallback).
///
/// With deck above CG (`z' = z_quad − z_cg > 0`):
/// - All MY (F = −ŷ) → +τ_x; all PY → −τ_x.
/// - All PX (F = +x̂) → +τ_y; all MX → −τ_y.
/// - Tangential CCW set → +τ_z; CW set → −τ_z.
pub mod couples {
    use super::*;

    pub fn plus_tau_x(layout: &RcsLayout) -> Vec<f64> {
        throttle_ids_or_axis(layout, &["Q0_MY", "Q1_MY", "Q2_MY", "Q3_MY"], 0, 1.0)
    }
    pub fn minus_tau_x(layout: &RcsLayout) -> Vec<f64> {
        throttle_ids_or_axis(layout, &["Q0_PY", "Q1_PY", "Q2_PY", "Q3_PY"], 0, -1.0)
    }
    pub fn plus_tau_y(layout: &RcsLayout) -> Vec<f64> {
        throttle_ids_or_axis(layout, &["Q0_PX", "Q1_PX", "Q2_PX", "Q3_PX"], 1, 1.0)
    }
    pub fn minus_tau_y(layout: &RcsLayout) -> Vec<f64> {
        throttle_ids_or_axis(layout, &["Q0_MX", "Q1_MX", "Q2_MX", "Q3_MX"], 1, -1.0)
    }
    pub fn plus_tau_z(layout: &RcsLayout) -> Vec<f64> {
        // Pure +τ_z: Q0_PY+Q3_MY cancel τ_x; Q1_PX+Q2_MX cancel τ_y.
        throttle_ids_or_axis(layout, &["Q0_PY", "Q3_MY", "Q1_PX", "Q2_MX"], 2, 1.0)
    }
    pub fn minus_tau_z(layout: &RcsLayout) -> Vec<f64> {
        throttle_ids_or_axis(layout, &["Q0_MY", "Q3_PY", "Q1_MX", "Q2_PX"], 2, -1.0)
    }
}
