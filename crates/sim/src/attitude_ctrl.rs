//! Closed-loop attitude control using body-mounted RCS (and optional TVC).
//!
//! Uses the Phase 1 locked pilot mapping:
//! - attitude error → body rate command about x/y/z
//! - RCS couples from `rcs_layout::couples` for ±τ_x, ±τ_y, ±τ_z

use crate::actuators::{GimbalAngles, RcsLayout};
use crate::dynamics::{ActuatorCommand, InertiaDiag, VehicleState};
use crate::frames::{attitude_from_body_z_x, Body, BodyAttitude, MoonCentered, Vec3};
use crate::rcs_layout::couples;

/// Pilot / autopilot mode (handoff §4.2 B). No UI — sim-level only.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PilotMode {
    /// Guidance selects burn attitude + throttle (AUTO PVG path).
    AutoPvg,
    /// Operator supplies rate/gimbal/throttle commands.
    Manual,
    /// Rate damping only (SAS).
    Sas,
    /// Direct RCS couple commands (normalized L/M/N in [-1, 1]).
    Rcs,
}

/// Attitude / rate controller gains. **ASSUMED** — not flight-tuned.
#[derive(Clone, Copy, Debug)]
pub struct AttitudeGains {
    /// Quaternion-vector gain → rate command (1/s).
    pub k_att: f64,
    /// Rate damping gain (N·m / (rad/s)).
    pub k_rate: f64,
    /// Max commanded body rate (rad/s).
    pub w_max: f64,
}

impl Default for AttitudeGains {
    fn default() -> Self {
        Self {
            k_att: 0.8,
            k_rate: 120.0,
            w_max: 0.15,
        }
    }
}

/// Commanded burn / hold attitude in MCI: body +z along `body_z_mci`, +x from hint.
#[derive(Clone, Copy, Debug)]
pub struct AttitudeCommand {
    pub body_z_mci: Vec3<MoonCentered>,
    pub body_x_hint_mci: Vec3<MoonCentered>,
}

impl AttitudeCommand {
    pub fn as_quaternion(self) -> BodyAttitude {
        attitude_from_body_z_x(self.body_z_mci, self.body_x_hint_mci)
    }

    /// Retrograde burn: +z_B = −v̂, +x_B along orbit normal.
    pub fn retrograde_from_state(state: &VehicleState) -> Self {
        let v = state.velocity_mci.0;
        let r = state.position_mci.0;
        let retro = -v.normalized();
        let normal = r.cross(v).normalized();
        Self {
            body_z_mci: retro,
            body_x_hint_mci: normal,
        }
    }
}

/// Manual rate / actuator inputs (sim-level, no window).
#[derive(Clone, Debug, Default)]
pub struct ManualCommand {
    /// Pilot pitch/yaw/roll rate commands (rad/s), using locked mapping signs.
    pub pitch_rate: f64,
    pub yaw_rate: f64,
    pub roll_rate: f64,
    pub main_throttle: f64,
    pub gimbal: GimbalAngles,
    /// Direct couple demands in [-1, 1] for RCS mode (L about x, M about y, N about z).
    pub couple_lmn: [f64; 3],
}

/// Quaternion error vector in body: imag(q_err) where q_err = q_cmd* ⊗ q_est,
/// with sign flip so the short path is taken. Maps to body rates via locked axes.
pub fn quat_error_body(q_est: BodyAttitude, q_cmd: BodyAttitude) -> Vec3<Body> {
    // q_err = q_cmd^{-1} ⊗ q_est  → rotates estimated body into commanded?
    // We want body rates that drive est → cmd, so error from est to cmd:
    // q_err = q_est^{-1} ⊗ q_cmd, use vector part in body.
    let qe = q_est.inverse().then_after(q_cmd);
    let mut v = Vec3::<Body>::new(qe.x, qe.y, qe.z);
    if qe.w < 0.0 {
        v = v.scale(-1.0);
    }
    v
}

/// PD attitude hold → desired body torque (N·m).
pub fn attitude_torque_cmd(
    state: &VehicleState,
    q_cmd: BodyAttitude,
    gains: AttitudeGains,
    inertia: InertiaDiag,
) -> Vec3<Body> {
    let q_err = quat_error_body(state.attitude, q_cmd);
    // Rate command in body: ω_cmd = +k_att * q_err_vec drives est → cmd
    // for q_err = q_est⁻¹ ⊗ q_cmd (vector part, short path).
    let mut w_cmd = q_err.scale(gains.k_att);
    let n = w_cmd.norm();
    if n > gains.w_max {
        w_cmd = w_cmd.scale(gains.w_max / n);
    }
    let w_err = state.omega_body.0 - w_cmd;
    // τ = −Kd ω_err − feedforward-ish I*0; proportional on rate error.
    let tau = w_err.scale(-gains.k_rate);
    // Soft clamp by available inertia scale (prevent windup to huge τ).
    let tau_max = 80.0; // N·m — above RCS authority (~18) so allocator saturates fairly
    let tn = tau.norm();
    let tau = if tn > tau_max {
        tau.scale(tau_max / tn)
    } else {
        tau
    };
    let _ = inertia;
    tau
}

/// Rate-damp only (SAS): τ = −Kd ω.
pub fn rate_damp_torque(state: &VehicleState, k_rate: f64) -> Vec3<Body> {
    state.omega_body.0.scale(-k_rate)
}

/// Allocate a body-torque demand onto RCS thruster throttles using the six
/// signed couples. Linear blend of ±L/±M/±N unit couples; saturates at 1.
pub fn allocate_rcs_torque(layout: &RcsLayout, tau_cmd: Vec3<Body>) -> Vec<f64> {
    // Measure unit-couple torque magnitudes at wet-ish CG z=0.12 for scaling.
    let cg = crate::frames::Position(Vec3::<Body>::new(0.0, 0.0, 0.12));
    let measure = |throttle: Vec<f64>| crate::actuators::rcs_torque_body(layout, &throttle, cg).0;

    let px = measure(couples::plus_tau_x(layout));
    let py = measure(couples::plus_tau_y(layout));
    let pz = measure(couples::plus_tau_z(layout));
    let ax = px.x.max(1e-9);
    let ay = py.y.max(1e-9);
    let az = pz.z.max(1e-9);

    let u_x = (tau_cmd.x / ax).clamp(-1.0, 1.0);
    let u_y = (tau_cmd.y / ay).clamp(-1.0, 1.0);
    let u_z = (tau_cmd.z / az).clamp(-1.0, 1.0);

    let mut out = vec![0.0; layout.len()];
    add_scaled_couple(&mut out, &signed_couple(layout, 0, u_x), u_x.abs());
    add_scaled_couple(&mut out, &signed_couple(layout, 1, u_y), u_y.abs());
    add_scaled_couple(&mut out, &signed_couple(layout, 2, u_z), u_z.abs());
    for t in &mut out {
        *t = t.clamp(0.0, 1.0);
    }
    out
}

fn signed_couple(layout: &RcsLayout, axis: usize, signed: f64) -> Vec<f64> {
    if signed >= 0.0 {
        match axis {
            0 => couples::plus_tau_x(layout),
            1 => couples::plus_tau_y(layout),
            2 => couples::plus_tau_z(layout),
            _ => vec![0.0; layout.len()],
        }
    } else {
        match axis {
            0 => couples::minus_tau_x(layout),
            1 => couples::minus_tau_y(layout),
            2 => couples::minus_tau_z(layout),
            _ => vec![0.0; layout.len()],
        }
    }
}

fn add_scaled_couple(out: &mut [f64], couple: &[f64], scale: f64) {
    for (o, &c) in out.iter_mut().zip(couple) {
        *o += c * scale;
    }
}

/// TVC assist: small gimbal to help track torque about pitch/yaw axes.
/// Handoff: δ_y torques about x (pitch axis), δ_p about y (yaw axis).
/// Signs chosen so positive τ demand → gimbal producing that torque when l_z<0.
pub fn tvc_assist_gimbal(tau_cmd: Vec3<Body>, thrust_n: f64, lever_z: f64) -> GimbalAngles {
    if thrust_n < 100.0 || lever_z.abs() < 1e-6 {
        return GimbalAngles::default();
    }
    // τ_x = −l_z F_y, F_y = −T sin δ_y ≈ −T δ_y  ⇒ τ_x ≈ l_z T δ_y  (l_z<0 ⇒ need δ_y sign)
    // τ_y = +l_z F_x, F_x = T sin δ_p ≈ T δ_p     ⇒ τ_y ≈ l_z T δ_p
    let delta_y = (tau_cmd.x / (lever_z * thrust_n)).clamp(-0.05, 0.05);
    let delta_p = (tau_cmd.y / (lever_z * thrust_n)).clamp(-0.05, 0.05);
    GimbalAngles {
        delta_p_rad: delta_p,
        delta_y_rad: delta_y,
    }
}

/// Build an `ActuatorCommand` for the selected pilot mode.
pub fn command_from_mode(
    mode: PilotMode,
    state: &VehicleState,
    layout: &RcsLayout,
    att_cmd: Option<AttitudeCommand>,
    manual: &ManualCommand,
    gains: AttitudeGains,
    main_throttle: f64,
    use_tvc_assist: bool,
) -> ActuatorCommand {
    let mp = state.mass_properties();
    match mode {
        PilotMode::Sas => {
            let tau = rate_damp_torque(state, gains.k_rate);
            let rcs = allocate_rcs_torque(layout, tau);
            ActuatorCommand {
                main_throttle: 0.0,
                gimbal: GimbalAngles::default(),
                rcs_throttle: rcs,
            }
        }
        PilotMode::Rcs => {
            let tau = Vec3::new(
                manual.couple_lmn[0] * 20.0,
                manual.couple_lmn[1] * 20.0,
                manual.couple_lmn[2] * 20.0,
            );
            ActuatorCommand {
                main_throttle: manual.main_throttle,
                gimbal: manual.gimbal,
                rcs_throttle: allocate_rcs_torque(layout, tau),
            }
        }
        PilotMode::Manual => {
            // Rate tracking with locked pilot signs.
            let w_cmd = Vec3::<Body>::new(
                -manual.pitch_rate, // positive pitch → negative ω_x
                manual.yaw_rate,
                manual.roll_rate,
            );
            let w_err = state.omega_body.0 - w_cmd;
            let tau = w_err.scale(-gains.k_rate);
            ActuatorCommand {
                main_throttle: manual.main_throttle,
                gimbal: manual.gimbal,
                rcs_throttle: allocate_rcs_torque(layout, tau),
            }
        }
        PilotMode::AutoPvg => {
            let q_cmd = att_cmd
                .map(|a| a.as_quaternion())
                .unwrap_or(state.attitude);
            let tau = attitude_torque_cmd(state, q_cmd, gains, mp.inertia);
            let rcs = allocate_rcs_torque(layout, tau);
            let thrust = if main_throttle > 0.0 {
                crate::dynamics::main_thrust_n(main_throttle)
            } else {
                0.0
            };
            let lever_z = -1.52 - mp.cg_body.0.z;
            let gimbal = if use_tvc_assist {
                tvc_assist_gimbal(tau, thrust, lever_z)
            } else {
                GimbalAngles::default()
            };
            ActuatorCommand {
                main_throttle,
                gimbal,
                rcs_throttle: rcs,
            }
        }
    }
}
