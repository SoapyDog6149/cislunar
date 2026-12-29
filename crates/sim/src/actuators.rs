//! TVC and RCS plant actuators. No abstract yaw/pitch torque API.

use crate::frames::{torque_from, Body, Force, LeverArm, Position, Torque, Vec3};

/// Main-engine thrust vector control geometry, body frame.
///
/// Handoff: `r_gimbal = [0, 0, l_z]`, `l_z < 0`; gimbal pivot `z = -1.52 m`.
/// `l_z` is measured from the instantaneous CG, which migrates
/// `+0.12 m → -0.32 m` (wet → dry), so `l_z = z_pivot − z_cg`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TvcGeometry {
    /// Gimbal pivot location in body coordinates (m).
    pub pivot_body: Position<Body>,
}

impl TvcGeometry {
    pub const PIVOT_Z_M: f64 = -1.52;

    pub const fn handoff_nominal() -> Self {
        Self {
            pivot_body: Position(Vec3::new(0.0, 0.0, Self::PIVOT_Z_M)),
        }
    }

    /// Lever arm from the CG to the gimbal pivot.
    pub fn lever_arm_from_cg(&self, cg_body: Position<Body>) -> LeverArm<Body> {
        LeverArm(self.pivot_body.0 - cg_body.0)
    }
}

/// Gimbal deflection commands. Handoff sign rules:
/// `δ_p > 0 ⇒ F_x > 0` and `δ_y > 0 ⇒ F_y < 0`.
///
/// Labels stay as handoff subscripts: `δ_p` tilts thrust toward `+x_B` and
/// torques about `y_B` (pilot yaw axis); `δ_y` torques about `x_B` (pilot
/// pitch axis). Combined-angle rotation order is **provisional**.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GimbalAngles {
    pub delta_p_rad: f64,
    pub delta_y_rad: f64,
}

/// Thrust direction in body for gimbal angles (handoff signs).
/// Thrust is along `+z_B` at zero gimbal (exhaust goes `-z_B`).
pub fn tvc_thrust_body(thrust_n: f64, g: GimbalAngles) -> Force<Body> {
    let (sp, cp) = g.delta_p_rad.sin_cos();
    let (sy, cy) = g.delta_y_rad.sin_cos();
    // +δ_p tilts toward +x_B; +δ_y tilts toward −y_B.
    Force(Vec3::new(
        thrust_n * sp * cy,
        -thrust_n * sy,
        thrust_n * cp * cy,
    ))
}

/// `τ_TVC = r_gimbal × F` in body.
/// With `r = [0, 0, l_z]`: `τ = [−l_z F_y, +l_z F_x, 0]`.
pub fn tvc_torque_body(lever_arm: LeverArm<Body>, thrust: Force<Body>) -> Torque<Body> {
    torque_from(lever_arm, thrust)
}

/// One body-fixed cold-gas or monoprop/biprop RCS thruster.
#[derive(Clone, Debug, PartialEq)]
pub struct RcsThruster {
    /// Thruster location in body coordinates (m).
    pub position_body: Position<Body>,
    /// Unit thrust direction on the vehicle, body frame (plume opposite).
    pub thrust_direction_body: Vec3<Body>,
    /// Maximum thrust (N).
    pub max_thrust_n: f64,
    /// Stable id for logs / tests (e.g. `Q0_PX` or custom craft thruster ID).
    pub id: std::borrow::Cow<'static, str>,
}

/// The RCS layout: body-mounted pods only.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RcsLayout {
    pub thrusters: Vec<RcsThruster>,
}

impl RcsLayout {
    pub fn len(&self) -> usize {
        self.thrusters.len()
    }
}

/// Net RCS force and torque: `Σ F_i`, `Σ r_i × F_i`, lever arms from CG.
/// Per-thruster throttle in `[0, 1]`, same order as `layout.thrusters`.
pub fn rcs_force_torque_body(
    layout: &RcsLayout,
    throttle: &[f64],
    cg_body: Position<Body>,
) -> (Force<Body>, Torque<Body>) {
    assert_eq!(
        layout.thrusters.len(),
        throttle.len(),
        "one throttle per thruster"
    );
    let mut f_sum = Vec3::<Body>::ZERO;
    let mut t_sum = Vec3::<Body>::ZERO;
    for (t, &u) in layout.thrusters.iter().zip(throttle) {
        let u = u.clamp(0.0, 1.0);
        if u == 0.0 {
            continue;
        }
        let f = t.thrust_direction_body.scale(t.max_thrust_n * u);
        let r = LeverArm(t.position_body.0 - cg_body.0);
        f_sum = f_sum + f;
        t_sum = t_sum + torque_from(r, Force(f)).0;
    }
    (Force(f_sum), Torque(t_sum))
}

/// `τ_RCS = Σ r_i × F_i` only.
pub fn rcs_torque_body(
    layout: &RcsLayout,
    throttle: &[f64],
    cg_body: Position<Body>,
) -> Torque<Body> {
    rcs_force_torque_body(layout, throttle, cg_body).1
}
