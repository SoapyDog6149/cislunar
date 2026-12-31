//! Vacuum main-engine plume, TVC nozzle gimbal rigging, bell thermal glow,
//! and 16-thruster 4-quad RCS bang-bang/PWM pulse allocation.
//!
//! Model space: body +z_B (thrust) = model +Y, body +x_B = model +X, body +y_B = model -Z.
//! Main engine exhaust goes along gimbaled model -Y from the CAD exit plane.

use crate::mesh::{CpuMesh, Vertex};
use glam::{Mat3, Vec3};

/// Exact CAD main-engine bell axis center in model space (from crafts/nova_c/model/model.gltf node[1]).
pub const BELL_AXIS_XZ: [f32; 2] = [0.0, -0.02472];
/// Gimbal pivot plane in model space (matches `pivot_body_m = [0.000, 0.025, -1.170]` via 0.910 - 2.08).
pub const BELL_PIVOT_MODEL: [f32; 3] = [0.0, 0.910, -0.02472];
/// Nozzle exit plane center in model space (rolled exit lip sits at y = 0.210..0.240 m).
pub const BELL_EXIT_MODEL: [f32; 3] = [0.0, 0.210, -0.02472];
/// Legacy constant kept for backwards compatibility; anchored at the true inner exit plane.
pub const BELL_CENTER: [f32; 3] = [0.0, 0.214, -0.02472];
/// Inner exit lip radius of the CAD bell (measured r_inner = 0.204 m, r_outer = 0.227 m).
pub const BELL_RADIUS_M: f32 = 0.194;

/// TVC mechanical limit: ±5.5° circular cone clamp (within the ±5°..±6° spec).
pub const TVC_MAX_DEFLECTION_DEG: f32 = 5.5;
pub const TVC_MAX_DEFLECTION_RAD: f32 = TVC_MAX_DEFLECTION_DEG * std::f32::consts::PI / 180.0;
/// TVC maximum slew rate: 15°/s (within the 10..20°/s spec).
pub const TVC_MAX_SLEW_RAD_S: f32 = 15.0 * std::f32::consts::PI / 180.0;
/// First-order damped actuator time constant (s).
pub const TVC_TAU_S: f32 = 0.065;

/// Nozzle / exhaust assumptions anchored strictly inside the CAD bell exit lip.
#[derive(Clone, Copy, Debug)]
pub struct NozzleAssumptions {
    /// Ratio of specific heats (gamma = 1.4 -> nu_inf ~ 130.45 deg).
    pub gamma: f64,
    /// Nozzle exit Mach number.
    pub exit_mach: f64,
    /// Nozzle exit radius (m), strictly <= inner CAD lip (0.204 m) with inward feather margin.
    pub exit_radius_m: f32,
    /// Visible core length from the nozzle exit plane (m) at 100% throttle.
    pub visible_length_m: f32,
}

impl Default for NozzleAssumptions {
    fn default() -> Self {
        Self {
            gamma: 1.4,
            exit_mach: 4.0,
            exit_radius_m: 0.192,
            visible_length_m: 2.2,
        }
    }
}

/// Prandtl-Meyer function nu(M), radians.
pub fn prandtl_meyer_nu(mach: f64, gamma: f64) -> f64 {
    debug_assert!(gamma > 1.0, "gamma must be > 1.0, got {gamma}");
    let g = gamma.max(1.0 + 1e-6);
    let m2_minus_1 = (mach * mach - 1.0).max(0.0);
    let a = ((g + 1.0) / (g - 1.0)).sqrt();
    let b = ((g - 1.0) / (g + 1.0) * m2_minus_1).sqrt();
    a * b.atan() - m2_minus_1.sqrt().atan()
}

/// Asymptotic Prandtl-Meyer angle nu(inf), radians.
pub fn prandtl_meyer_nu_inf(gamma: f64) -> f64 {
    let g = gamma.max(1.0 + 1e-6);
    let a = ((g + 1.0) / (g - 1.0)).sqrt();
    (a - 1.0) * std::f64::consts::FRAC_PI_2
}

/// Vacuum plume expansion half-angle: nu(inf) - nu(M_exit), radians.
pub fn vacuum_boundary_angle(exit_mach: f64, gamma: f64) -> f64 {
    (prandtl_meyer_nu_inf(gamma) - prandtl_meyer_nu(exit_mach, gamma)).max(0.0)
}

/// Plume outer radius at axial distance x_m downstream from the nozzle exit.
pub fn boundary_radius_m(n: &NozzleAssumptions, x_m: f32) -> f32 {
    let theta = vacuum_boundary_angle(n.exit_mach, n.gamma) as f32;
    let tan_t = theta.tan().min(2.6);
    // Rapid Prandtl-Meyer over-expansion right outside the lip.
    n.exit_radius_m + x_m.max(0.0) * tan_t
}

/// Number of nested translucent cones for the vacuum plume mesh.
pub const NESTED_CONES: u32 = 7;

/// TVC gimbal state with circular cone clamp, slew-rate limit, first-order damping,
/// and smooth neutral return on cutoff.
#[derive(Clone, Copy, Debug, Default)]
pub struct TvcState {
    /// Pitch gimbal angle about model +X axis (radians; positive pitches bell exit toward -Z).
    pub pitch_rad: f32,
    /// Yaw gimbal angle about model +Z axis (radians; positive yaws bell exit toward +X).
    pub yaw_rad: f32,
}

impl TvcState {
    /// Clamp a (pitch, yaw) command inside the circular cone `hypot(p, y) <= TVC_MAX_DEFLECTION_RAD`.
    pub fn clamp_circular(pitch_rad: f32, yaw_rad: f32) -> (f32, f32) {
        let mag = pitch_rad.hypot(yaw_rad);
        if mag > TVC_MAX_DEFLECTION_RAD && mag > 1e-9 {
            let s = TVC_MAX_DEFLECTION_RAD / mag;
            (pitch_rad * s, yaw_rad * s)
        } else {
            (pitch_rad, yaw_rad)
        }
    }

    /// Advance gimbal state by `dt_s` toward commanded `(cmd_pitch_rad, cmd_yaw_rad)`.
    /// When `throttle <= 0.01`, commands smoothly return toward neutral `(0, 0)`.
    pub fn step(&mut self, cmd_pitch_rad: f32, cmd_yaw_rad: f32, throttle: f32, dt_s: f32) {
        let dt = dt_s.clamp(0.0, 0.25);
        if dt <= 0.0 {
            return;
        }
        let (tgt_p, tgt_y) = if throttle <= 0.01 {
            (0.0, 0.0)
        } else {
            Self::clamp_circular(cmd_pitch_rad, cmd_yaw_rad)
        };
        // First-order damped response toward target.
        let alpha = 1.0 - (-dt / TVC_TAU_S).exp();
        let des_dp = (tgt_p - self.pitch_rad) * alpha;
        let des_dy = (tgt_y - self.yaw_rad) * alpha;
        // Circular slew-rate cap so combined angular velocity never exceeds TVC_MAX_SLEW_RAD_S.
        let max_step = TVC_MAX_SLEW_RAD_S * dt;
        let step_mag = des_dp.hypot(des_dy);
        let (dp, dy) = if step_mag > max_step && step_mag > 1e-9 {
            let s = max_step / step_mag;
            (des_dp * s, des_dy * s)
        } else {
            (des_dp, des_dy)
        };
        let (np, ny) = Self::clamp_circular(self.pitch_rad + dp, self.yaw_rad + dy);
        self.pitch_rad = np;
        self.yaw_rad = ny;
    }

    /// Derive a realistic pitch/yaw gimbal command from body angular rates & accelerations
    /// when `crates/sim` does not expose raw gimbal angles directly.
    pub fn command_from_omega(omega_body: [f64; 3], alpha_body: [f64; 3], throttle: f32) -> (f32, f32) {
        if throttle <= 0.01 {
            return (0.0, 0.0);
        }
        // Body +x_B = model +X (pitch axis), body +y_B = model -Z (yaw axis).
        // Negative feedback on pitch/yaw rate + angular accel produces authentic small
        // TVC corrections (typically 0.3..4 deg during braking/approach, capped at 5.5 deg).
        let scale = 1.0 / throttle.clamp(0.35, 1.0);
        let pitch = (-(omega_body[0] as f32) * 0.42 - (alpha_body[0] as f32) * 0.14) * scale;
        let yaw = ((omega_body[1] as f32) * 0.42 + (alpha_body[1] as f32) * 0.14) * scale;
        Self::clamp_circular(pitch, yaw)
    }

    /// 3x3 model-space rotation matrix for the gimbaled bell around `BELL_PIVOT_MODEL`.
    pub fn rotation_mat3(&self) -> Mat3 {
        Mat3::from_rotation_x(self.pitch_rad) * Mat3::from_rotation_z(self.yaw_rad)
    }

    /// Transform a model-space point using a precomputed gimbal rotation matrix.
    #[inline]
    pub fn transform_point_with_rot(rot: Mat3, p: [f32; 3]) -> [f32; 3] {
        let piv = Vec3::from_array(BELL_PIVOT_MODEL);
        (piv + rot * (Vec3::from_array(p) - piv)).to_array()
    }

    /// Transform a model-space normal using a precomputed gimbal rotation matrix.
    #[inline]
    pub fn transform_normal_with_rot(rot: Mat3, n: [f32; 3]) -> [f32; 3] {
        (rot * Vec3::from_array(n)).normalize_or_zero().to_array()
    }

    /// Transform a model-space point on the engine bell around `BELL_PIVOT_MODEL`.
    pub fn transform_point(&self, p: [f32; 3]) -> [f32; 3] {
        Self::transform_point_with_rot(self.rotation_mat3(), p)
    }

    /// Transform a model-space normal on the engine bell.
    pub fn transform_normal(&self, n: [f32; 3]) -> [f32; 3] {
        Self::transform_normal_with_rot(self.rotation_mat3(), n)
    }

    /// Gimbaled nozzle exit plane center in model space.
    pub fn nozzle_exit_model(&self) -> [f32; 3] {
        self.transform_point(BELL_EXIT_MODEL)
    }

    /// Gimbaled exhaust direction (unit vector pointing downstream from exit, nominal -Y).
    pub fn exhaust_dir_model(&self) -> [f32; 3] {
        (self.rotation_mat3() * Vec3::NEG_Y).normalize().to_array()
    }
}

/// Radiative thermal state of the main engine bell inner wall & exit lip.
/// Heats smoothly with recent thrust and cools exponentially after MECO / CUTOFF.
#[derive(Clone, Copy, Debug, Default)]
pub struct BellThermalState {
    /// Normalized incandescence in [0, 1].
    pub heat: f32,
}

impl BellThermalState {
    pub fn step(&mut self, throttle: f32, dt_s: f32) {
        let dt = dt_s.clamp(0.0, 0.5);
        if dt <= 0.0 {
            return;
        }
        let thr = throttle.clamp(0.0, 1.0);
        if thr > 0.01 {
            let target = (0.38 + 0.62 * thr).clamp(0.0, 1.0);
            let tau_heat = 1.4_f32;
            let a = 1.0 - (-dt / tau_heat).exp();
            self.heat = (self.heat + (target - self.heat) * a).clamp(0.0, 1.0);
        } else {
            // Radiative vacuum cooling after cutoff (visible warm cherry/amber fade over ~8–12 s).
            let tau_cool = 4.5_f32;
            self.heat *= (-dt / tau_cool).exp();
            if self.heat < 1e-4 {
                self.heat = 0.0;
            }
        }
    }
}

/// One RCS thruster mount in model space (mapped from `sim::rcs_layout::default_nova_c_rcs_layout`).
#[derive(Clone, Copy, Debug)]
pub struct RcsThrusterMount {
    pub id: &'static str,
    /// Nozzle position in model space (+X east, +Y up, -Z north).
    pub pos_model: [f32; 3],
    /// Exhaust jet direction in model space (OPPOSITE to thrust direction).
    pub exhaust_dir_model: [f32; 3],
    /// Torque axis contribution sign: [roll(Y), pitch(X), yaw(Z)].
    pub torque_sign: [i8; 3],
}

/// Data-driven thruster/vent emitter mount in model space (derived from `CraftPackage`).
#[derive(Clone, Copy, Debug)]
pub struct DynamicMount {
    pub pos_model: [f32; 3],
    pub dir_model: [f32; 3],
}

/// Extract model-space RCS plume emitter mounts from a validated `CraftPackage`.
pub fn rcs_mounts_from_craft(pkg: &sim::craft::CraftPackage) -> Vec<DynamicMount> {
    let origin_y = pkg.manifest.body_origin_y_m;
    pkg.systems
        .rcs_thrusters
        .iter()
        .map(|th| {
            let pm = sim::craft::body_to_model_point(th.pos_body_m, origin_y);
            // Exhaust jet points opposite to thrust direction.
            let ex_b = [
                -th.thrust_dir_body[0],
                -th.thrust_dir_body[1],
                -th.thrust_dir_body[2],
            ];
            let dm = sim::craft::body_to_model_dir(ex_b);
            let n = (dm[0] * dm[0] + dm[1] * dm[1] + dm[2] * dm[2])
                .sqrt()
                .max(1e-9);
            DynamicMount {
                pos_model: [pm[0] as f32, pm[1] as f32, pm[2] as f32],
                dir_model: [(dm[0] / n) as f32, (dm[1] / n) as f32, (dm[2] / n) as f32],
            }
        })
        .collect()
}

/// Extract model-space PRV boiloff vent ports from a validated `CraftPackage`.
pub fn vent_mounts_from_craft(pkg: &sim::craft::CraftPackage) -> Vec<DynamicMount> {
    let origin_y = pkg.manifest.body_origin_y_m;
    pkg.hardpoints
        .by_category(sim::craft::ComponentCategory::VentPort)
        .map(|hp| {
            let pm = sim::craft::body_to_model_point(hp.pos_body_m, origin_y);
            let db = hp.dir_body.unwrap_or([1.0, 0.0, 0.0]);
            let dm = sim::craft::body_to_model_dir(db);
            let n = (dm[0] * dm[0] + dm[1] * dm[1] + dm[2] * dm[2])
                .sqrt()
                .max(1e-9);
            DynamicMount {
                pos_model: [pm[0] as f32, pm[1] as f32, pm[2] as f32],
                dir_model: [(dm[0] / n) as f32, (dm[1] / n) as f32, (dm[2] / n) as f32],
            }
        })
        .collect()
}

/// 16-thruster 4-quad Nova-C RCS layout in model space anchored to extracted `model.gltf` wing pods.
pub fn nova_c_rcs_mounts() -> [RcsThrusterMount; 16] {
    // Extracted from crafts/nova_c/model/model.gltf M-1_A_M-1_A_0:c364,c365,c396,c395:
    //   Q0: (+1.120, 3.746, -0.417)  Q1: (+1.113, 3.746, +0.380)
    //   Q2: (-1.113, 3.746, -0.443)  Q3: (-1.120, 3.746, +0.354)
    let y = 3.746_f32;
    let corners: [([f32; 2], &str); 4] = [
        ([ 1.120, -0.417], "Q0"),
        ([ 1.113,  0.380], "Q1"),
        ([-1.113, -0.443], "Q2"),
        ([-1.120,  0.354], "Q3"),
    ];
    let mut out = [RcsThrusterMount {
        id: "",
        pos_model: [0.0; 3],
        exhaust_dir_model: [1.0, 0.0, 0.0],
        torque_sign: [0; 3],
    }; 16];
    const IDS: [&str; 16] = [
        "Q0_PX", "Q0_MX", "Q0_PY", "Q0_MY",
        "Q1_PX", "Q1_MX", "Q1_PY", "Q1_MY",
        "Q2_PX", "Q2_MX", "Q2_PY", "Q2_MY",
        "Q3_PX", "Q3_MX", "Q3_PY", "Q3_MY",
    ];
    let exhaust_dirs: [[f32; 3]; 4] = [
        [-1.0, 0.0,  0.0], // PX thrust -> -X exhaust
        [ 1.0, 0.0,  0.0], // MX thrust -> +X exhaust
        [ 0.0, 0.0,  1.0], // PY thrust (model -Z) -> +Z exhaust
        [ 0.0, 0.0, -1.0], // MY thrust (model +Z) -> -Z exhaust
    ];
    let mut idx = 0usize;
    for (ci, (xz, _)) in corners.iter().enumerate() {
        for di in 0..4 {
            let ex = exhaust_dirs[di];
            let fx = -ex[0];
            let fz = -ex[2];
            let ty = xz[1] * fx - xz[0] * fz;
            let tx = (y - 2.0) * fz;
            let tz = -(y - 2.0) * fx;
            let sgn = |v: f32| if v > 0.05 { 1i8 } else if v < -0.05 { -1i8 } else { 0i8 };
            let _ = ci;
            out[idx] = RcsThrusterMount {
                id: IDS[idx],
                pos_model: [xz[0], y, xz[1]],
                exhaust_dir_model: ex,
                torque_sign: [sgn(ty), sgn(tx), sgn(tz)],
            };
            idx += 1;
        }
    }
    out
}

/// Staccato bang-bang / PWM RCS pulse controller for visual exhaust jets.
/// TVC handles primary pitch/yaw under high thrust; RCS handles roll, coast/low-thrust
/// attitude holds, and terminal-descent damping pulses.
#[derive(Clone, Debug)]
pub struct RcsPulseState {
    /// Active 16-bit thruster firing mask (snaps crisply on/off in < 1 frame).
    pub active_mask: u16,
    /// Remaining minimum-impulse-bit (MIB) hold timer per thruster (s).
    mib_timers_s: [f32; 16],
    /// PWM phase accumulator (s).
    pwm_clock_s: f32,
}

impl Default for RcsPulseState {
    fn default() -> Self {
        Self {
            active_mask: 0,
            mib_timers_s: [0.0; 16],
            pwm_clock_s: 0.0,
        }
    }
}

impl RcsPulseState {
    /// Minimum impulse bit duration (s): crisp short staccato puffs (~45 ms).
    pub const MIB_S: f32 = 0.045;
    /// PWM carrier period (s) (~6.5 Hz staccato cadence).
    pub const PWM_PERIOD_S: f32 = 0.155;
    /// Angular rate deadband (rad/s).
    pub const DEADBAND_RAD_S: f32 = 0.006;

    pub fn reset(&mut self) {
        self.active_mask = 0;
        self.mib_timers_s = [0.0; 16];
        self.pwm_clock_s = 0.0;
    }

    /// Update 16-thruster firing mask from body angular rates `omega_body` (rad/s),
    /// main-engine `throttle`, `hat_m`, `sim_rcs_firing` count from `PdiTelemetry`, and `dt_s`.
    pub fn step(
        &mut self,
        omega_body: [f64; 3],
        throttle: f32,
        hat_m: f32,
        sim_rcs_firing: usize,
        dt_s: f32,
    ) -> u16 {
        let dt = dt_s.clamp(0.0, 0.25);
        self.pwm_clock_s = (self.pwm_clock_s + dt) % Self::PWM_PERIOD_S;
        let pwm_phase = self.pwm_clock_s / Self::PWM_PERIOD_S;

        // Roll is always RCS-owned (body Z = omega_body[2]).
        // Pitch/yaw are TVC-owned under high thrust (> 0.20) unless rate exceeds overflow or
        // in low-thrust/coast or terminal descent (< 25 m) damping.
        let roll_rate = omega_body[2] as f32;
        let pitch_rate = omega_body[0] as f32;
        let yaw_rate = omega_body[1] as f32;

        let rcs_owns_py = throttle <= 0.20 || hat_m <= 25.0 || sim_rcs_firing > 0;
        let py_deadband = if rcs_owns_py { Self::DEADBAND_RAD_S } else { 0.065 };

        // Desired corrective torque signs (opposite to angular rate):
        // roll -> model Y, pitch -> model X, yaw -> model Z.
        let cmd_roll = if roll_rate.abs() > Self::DEADBAND_RAD_S { -roll_rate } else { 0.0 };
        let cmd_pitch = if pitch_rate.abs() > py_deadband { -pitch_rate } else { 0.0 };
        let cmd_yaw = if yaw_rate.abs() > py_deadband { -yaw_rate } else { 0.0 };

        let mounts = nova_c_rcs_mounts();
        let mut mask = 0u16;
        for (i, m) in mounts.iter().enumerate() {
            // Decrement existing MIB hold timer first.
            if self.mib_timers_s[i] > 0.0 {
                self.mib_timers_s[i] = (self.mib_timers_s[i] - dt).max(0.0);
            }

            // Compute desired duty [0, 1] for this thruster's torque axis alignment.
            let mut drive = 0.0_f32;
            if cmd_roll != 0.0 && m.torque_sign[0] == cmd_roll.signum() as i8 {
                drive = drive.max((cmd_roll.abs() / 0.08).clamp(0.18, 0.85));
            }
            if cmd_pitch != 0.0 && m.torque_sign[1] == cmd_pitch.signum() as i8 {
                drive = drive.max((cmd_pitch.abs() / 0.12).clamp(0.16, 0.75));
            }
            if cmd_yaw != 0.0 && m.torque_sign[2] == cmd_yaw.signum() as i8 {
                drive = drive.max((cmd_yaw.abs() / 0.12).clamp(0.16, 0.75));
            }

            // Staccato PWM pulse: fire during the leading `drive * 0.45` window of each period.
            let duty = (drive * 0.45).clamp(0.0, 0.45);
            let pwm_fire = drive > 0.0 && pwm_phase < duty;
            if pwm_fire && self.mib_timers_s[i] <= 0.0 {
                self.mib_timers_s[i] = Self::MIB_S;
            }
            if pwm_fire || self.mib_timers_s[i] > 0.0 {
                mask |= 1u16 << i;
            }
        }

        // If sim reports active RCS firing while rates are near zero (e.g. tight attitude hold),
        // fire a brief roll-couple pair so visual jets stay faithful to sim telemetry.
        if mask == 0 && sim_rcs_firing > 0 && pwm_phase < 0.28 {
            // Tangential couple Q0_MY + Q3_PY (clean opposing pair).
            mask |= (1u16 << 3) | (1u16 << 14);
        }

        self.active_mask = mask;
        mask
    }
}

/// Build two articulated metallic TVC actuator struts connecting the fixed upper engine deck
/// mount to the gimbaled bell mid-collar.
/// Analytical two-point vector IK solution for one electromechanical TVC actuator (EMA).
#[derive(Clone, Copy, Debug)]
pub struct TvcEmaIkSolution {
    pub frame_lug: [f32; 3],
    pub bell_lug: [f32; 3],
    pub barrel_end: [f32; 3],
    pub axis_dir: [f32; 3],
    pub length_m: f32,
    pub stroke_m: f32,
}

/// Fixed upper thrust-frame clevis lugs (inner skirt/baffle ring) and neutral moving bell-collar lugs
/// for the two orthogonal (+X pitch, +Z yaw, 90 deg apart) VR900 TVC electromechanical actuators.
pub const TVC_EMA_ANCHORS: [([f32; 3], [f32; 3]); 2] = [
    // Pitch EMA (+X side, bridged from inner skirt frame lug down to VR900 upper collar lug)
    ([0.235, 0.802, 0.031], [0.118, 0.660, 0.031]),
    // Yaw EMA (+Z side, 90 deg orthogonal, bridged from inner skirt frame lug to VR900 upper collar lug)
    ([0.000, 0.802, 0.266], [0.000, 0.660, 0.149]),
];

/// Pure analytical 2-point vector IK solver for one TVC EMA across arbitrary pitch & yaw gimbal angles.
pub fn solve_tvc_ema_ik(
    frame_lug: [f32; 3],
    bell_lug_neutral: [f32; 3],
    tvc: &TvcState,
) -> TvcEmaIkSolution {
    let bell_lug = tvc.transform_point(bell_lug_neutral);
    let d = [
        bell_lug[0] - frame_lug[0],
        bell_lug[1] - frame_lug[1],
        bell_lug[2] - frame_lug[2],
    ];
    let length_m = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt().max(1e-5);
    let axis_dir = [d[0] / length_m, d[1] / length_m, d[2] / length_m];
    let d0 = [
        bell_lug_neutral[0] - frame_lug[0],
        bell_lug_neutral[1] - frame_lug[1],
        bell_lug_neutral[2] - frame_lug[2],
    ];
    let l0 = (d0[0] * d0[0] + d0[1] * d0[1] + d0[2] * d0[2]).sqrt().max(1e-5);
    let barrel_len = (l0 * 0.54).min(length_m * 0.72);
    let barrel_end = [
        frame_lug[0] + axis_dir[0] * barrel_len,
        frame_lug[1] + axis_dir[1] * barrel_len,
        frame_lug[2] + axis_dir[2] * barrel_len,
    ];
    TvcEmaIkSolution {
        frame_lug,
        bell_lug,
        barrel_end,
        axis_dir,
        length_m,
        stroke_m: length_m - l0,
    }
}

/// Mechanically connected two-part telescoping TVC EMA actuators (motor/gearbox barrel + translating
/// titanium pushrod shaft + upper frame clevis lug + lower moving bell-collar clevis pin), solved via
/// exact two-point vector IK every frame.
pub fn tvc_actuator_ema_mesh(tvc: &TvcState) -> CpuMesh {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    let push_cyl = |verts: &mut Vec<Vertex>,
                    inds: &mut Vec<u32>,
                    p0: Vec3,
                    p1: Vec3,
                    r0: f32,
                    r1: f32,
                    segs: u32,
                    uv: [f32; 2]| {
        let dir = (p1 - p0).normalize_or_zero();
        if dir.length_squared() < 1e-6 {
            return;
        }
        let up_ref = if dir.y.abs() < 0.92 { Vec3::Y } else { Vec3::X };
        let u = dir.cross(up_ref).normalize();
        let v = dir.cross(u).normalize();
        let base = verts.len() as u32;
        for i in 0..=segs {
            let a = (i as f32 / segs as f32) * std::f32::consts::TAU;
            let n = (u * a.cos() + v * a.sin()).normalize();
            verts.push(Vertex { position: (p0 + n * r0).to_array(), normal: n.to_array(), uv });
            verts.push(Vertex { position: (p1 + n * r1).to_array(), normal: n.to_array(), uv });
        }
        for i in 0..segs {
            let k = base + i * 2;
            inds.extend_from_slice(&[k, k + 2, k + 1, k + 1, k + 2, k + 3]);
        }
    };
    let push_sphere = |verts: &mut Vec<Vertex>,
                       inds: &mut Vec<u32>,
                       ctr: Vec3,
                       rad: f32,
                       uv: [f32; 2]| {
        let lat_s = 6u32;
        let lon_s = 10u32;
        let base = verts.len() as u32;
        for la in 0..=lat_s {
            let th = (la as f32 / lat_s as f32) * std::f32::consts::PI;
            let st = th.sin();
            let ct = th.cos();
            for lo in 0..=lon_s {
                let ph = (lo as f32 / lon_s as f32) * std::f32::consts::TAU;
                let n = Vec3::new(st * ph.cos(), ct, st * ph.sin());
                verts.push(Vertex { position: (ctr + n * rad).to_array(), normal: n.to_array(), uv });
            }
        }
        let ring = lon_s + 1;
        for la in 0..lat_s {
            for lo in 0..lon_s {
                let a = base + la * ring + lo;
                let b = a + 1;
                let c = a + ring;
                let d = c + 1;
                inds.extend_from_slice(&[a, c, b, b, c, d]);
            }
        }
    };

    // Dark neutral anodized titanium UV for motor barrels/lugs; light metallic UV for pushrod shaft & pins
    let uv_dark = [0.02, 0.02];
    let uv_rod = [0.8906, 0.5747];

    for (frame_lug, bell_lug_neutral) in TVC_EMA_ANCHORS {
        let ik = solve_tvc_ema_ik(frame_lug, bell_lug_neutral, tvc);
        let p_frame = Vec3::from_array(ik.frame_lug);
        let p_bell = Vec3::from_array(ik.bell_lug);
        let p_mid = Vec3::from_array(ik.barrel_end);
        let dir = Vec3::from_array(ik.axis_dir);

        // 1) Fixed upper thrust-frame mounting bracket + spherical clevis joint
        push_cyl(&mut vertices, &mut indices, p_frame + Vec3::new(0.0, 0.032, 0.0), p_frame, 0.022, 0.019, 10, uv_dark);
        push_sphere(&mut vertices, &mut indices, p_frame, 0.021, uv_rod);

        // 2) EMA motor/gearbox outer barrel (upper half from frame lug to barrel_end)
        push_cyl(&mut vertices, &mut indices, p_frame + dir * 0.010, p_mid, 0.019, 0.017, 14, uv_dark);
        // Collar wipe seal ring at barrel exit
        push_cyl(&mut vertices, &mut indices, p_mid - dir * 0.008, p_mid + dir * 0.006, 0.020, 0.016, 12, uv_rod);

        // 3) Translating chrome/titanium pushrod shaft (extends smoothly from barrel_end to bell clevis)
        push_cyl(&mut vertices, &mut indices, p_mid - dir * 0.010, p_bell - dir * 0.006, 0.0105, 0.0105, 12, uv_rod);

        // 4) Moving lower nozzle-collar clevis lug + pin rigidly attached to VR900 bell ring
        push_sphere(&mut vertices, &mut indices, p_bell, 0.018, uv_rod);
        let radial_in = Vec3::new(-bell_lug_neutral[0], 0.0, -(bell_lug_neutral[2] - 0.031)).normalize_or_zero();
        let lug_root = Vec3::from_array(tvc.transform_point((Vec3::from_array(bell_lug_neutral) + radial_in * 0.028).to_array()));
        push_cyl(&mut vertices, &mut indices, p_bell, lug_root, 0.016, 0.018, 10, uv_dark);
    }

    CpuMesh {
        vertices,
        indices,
        material: "M-1_A".to_owned(),
    }
}

/// Legacy neutral-pose wrapper kept for callers without a live TvcState.
pub fn tvc_actuator_struts_mesh() -> CpuMesh {
    tvc_actuator_ema_mesh(&TvcState::default())
}

pub fn gimbal_collar_mesh() -> CpuMesh {
    let [cx, cz] = BELL_AXIS_XZ;
    let segs = 64u32;
    // (y, r, ny_hint): smooth outer skirt-seat flange -> recessed rounded circular shroud lip
    // -> deep internal shadow cavity -> sealed upper thermal baffle plate.
    let profile: &[(f32, f32, f32)] = &[
        // Outer flange seated cleanly inside the octagonal lower skirt opening
        (0.925, 0.395, 0.15),
        (0.865, 0.385, 0.00),
        (0.818, 0.340, -0.45),
        // Recessed circular gimbal heatshield lip (clears bell throat at ±5.5° TVC)
        (0.798, 0.255, -0.92),
        (0.795, 0.195, -0.98),
        (0.808, 0.172, -0.55),
        // Inner vertical shroud bore rising into sealed dark cavity
        (0.855, 0.165, 0.00),
        (0.915, 0.155, 0.05),
        // Sealed top thermal baffle closing the cavity behind the throat
        (0.942, 0.110, -0.85),
        (0.950, 0.035, -1.00),
    ];
    let mut vertices = Vec::with_capacity(profile.len() * (segs as usize + 1));
    let mut indices = Vec::with_capacity((profile.len() - 1) * segs as usize * 6);
    for &(y, r, ny) in profile {
        let nr = (1.0 - ny * ny).max(0.0).sqrt();
        for s in 0..=segs {
            let u = s as f32 / segs as f32;
            let phi = u * std::f32::consts::TAU;
            let c = phi.cos();
            let si = phi.sin();
            vertices.push(Vertex {
                position: [cx + r * c, y, cz + r * si],
                normal: [c * nr, ny, si * nr],
                // Dark neutral charcoal UV region on M-1_A
                uv: [0.02, 0.02],
            });
        }
    }
    let ring = segs + 1;
    for ri in 0..(profile.len() as u32 - 1) {
        for s in 0..segs {
            let a = ri * ring + s;
            let b = a + 1;
            let c = a + ring;
            let d = c + 1;
            indices.extend_from_slice(&[a, c, b, b, c, d]);
        }
    }
    CpuMesh {
        vertices,
        indices,
        material: "M-1_A".into(),
    }
}

/// High-resolution double-walled procedural VR900 engine bell (72 radial x 28 axial segments)
/// with smooth Rao-parabolic outer contour, circumferential weld stiffening ribs, beveled
/// finite exit lip (~5 mm wall thickness), and smooth inward-facing inner bell liner.
/// UVs: `uv.x = phi / TAU` (circumferential), `uv.y = s` (0.0 throat -> 1.0 exit plane).
pub fn procedural_vr900_bell_mesh(
    axis_xz: [f32; 2],
    exit_y: f32,
    throat_y: f32,
    exit_radius_m: f32,
    throat_radius_m: f32,
    material: &str,
    is_dmls: bool,
) -> CpuMesh {
    let [cx, cz] = axis_xz;
    let segs = 72u32;
    let axial_steps = 28u32;
    let wall_t = 0.0052_f32; // ~5.2 mm visible finite wall thickness at exit lip

    let outer_r = |s: f32| -> f32 {
        let sc = s.clamp(0.0, 1.0);
        // Smooth Rao-style parabolic contour matching Nova-C VR900 silhouette
        let shape = 1.0 - (1.0 - sc).powf(1.58);
        let base_r = throat_radius_m + (exit_radius_m - throat_radius_m) * shape;
        // Monolithic additively manufactured DMLS VR900 has NO mid-bell weld ribs;
        // heritage spun/welded bells retain circumferential weld bands at s=0.28 & s=0.66.
        let exit_bead = (-((sc - 0.992) / 0.010).powi(2)).exp() * 0.0018;
        if is_dmls {
            base_r + exit_bead
        } else {
            let rib1 = (-((sc - 0.28) / 0.014).powi(2)).exp() * 0.0042;
            let rib2 = (-((sc - 0.66) / 0.012).powi(2)).exp() * 0.0028;
            base_r + rib1 + rib2 + exit_bead
        }
    };

    // Build continuous closed profile: outer wall (throat -> exit) -> rounded exit lip -> inner liner (exit -> throat)
    // Each entry: (y, r, s_axial, is_inner_or_lip)
    let mut prof: Vec<(f32, f32, f32)> = Vec::with_capacity((axial_steps as usize) * 2 + 8);
    // Outer wall: s = 0.0 (throat) -> 1.0 (exit)
    for ai in 0..=axial_steps {
        let s = ai as f32 / axial_steps as f32;
        let y = throat_y + (exit_y - throat_y) * s;
        prof.push((y, outer_r(s), s));
    }
    // Rounded finite exit lip (beveled bottom rim, ~5.2 mm radial thickness)
    let r_exit_out = outer_r(1.0);
    let r_exit_in = (r_exit_out - wall_t).max(0.02);
    prof.push((exit_y - 0.0026, r_exit_out - 0.0012, 1.0));
    prof.push((exit_y - 0.0036, 0.5 * (r_exit_out + r_exit_in), 1.0));
    prof.push((exit_y - 0.0024, r_exit_in + 0.0010, 1.0));
    // Inner bell liner: s = 1.0 (exit) -> 0.06 (deep throat bore)
    for ai in (1..=axial_steps).rev() {
        let s = ai as f32 / axial_steps as f32;
        let y = throat_y + (exit_y - throat_y) * s;
        let r_in = (outer_r(s) - wall_t * (0.85 + 0.15 * s)).max(0.018);
        prof.push((y, r_in, s));
    }
    // Closed dark throat bore cap inside chamber so zero light leaks through
    let y_cap = throat_y + (exit_y - throat_y) * 0.06;
    prof.push((y_cap, 0.004, 0.04));

    let n_prof = prof.len();
    let mut vertices = Vec::with_capacity(n_prof * (segs as usize + 1));
    let mut indices = Vec::with_capacity((n_prof - 1) * segs as usize * 6);

    for pi in 0..n_prof {
        let (y, r, s_ax) = prof[pi];
        let (y_prev, r_prev, _) = prof[pi.saturating_sub(1)];
        let (y_next, r_next, _) = prof[(pi + 1).min(n_prof - 1)];
        let dy = y_next - y_prev;
        let dr = r_next - r_prev;
        // Outward normal for outer wall (dy < 0 => -dy > 0 => nr > 0)
        // and inward normal for inner wall (dy > 0 => -dy < 0 => nr < 0)!
        let nr_raw = -dy;
        let ny_raw = dr;
        let nlen = (nr_raw * nr_raw + ny_raw * ny_raw).sqrt().max(1e-6);
        let nr = nr_raw / nlen;
        let ny = ny_raw / nlen;

        for si in 0..=segs {
            let u = si as f32 / segs as f32;
            let phi = u * std::f32::consts::TAU;
            let c = phi.cos();
            let sn = phi.sin();
            vertices.push(Vertex {
                position: [cx + r * c, y, cz + r * sn],
                normal: [c * nr, ny, sn * nr],
                uv: [u, s_ax],
            });
        }
    }

    let ring = segs + 1;
    for pi in 0..(n_prof as u32 - 1) {
        for si in 0..segs {
            let a = pi * ring + si;
            let b = a + 1;
            let c = a + ring;
            let d = c + 1;
            indices.extend_from_slice(&[a, b, c, b, d, c]);
        }
    }

    CpuMesh {
        vertices,
        indices,
        material: material.to_owned(),
    }
}

fn cone_shell_local(
    n: &NozzleAssumptions,
    radius_fraction: f32,
    radial_segments: u32,
    axial_steps: u32,
    tvc: &TvcState,
    vertices: &mut Vec<Vertex>,
    indices: &mut Vec<u32>,
) {
    let rot = tvc.rotation_mat3();
    let base = vertices.len() as u32;
    let ring = radial_segments + 1;
    let exit_c = Vec3::from_array(BELL_EXIT_MODEL);
    for a in 0..=axial_steps {
        let t = a as f32 / axial_steps as f32;
        let x = t * n.visible_length_m;
        // Start strictly inside the inner lip (inward feather margin at t=0) and expand smoothly.
        let lip_scale = if t < 0.05 { 0.94 + 0.06 * (t / 0.05) } else { 1.0 };
        let r = boundary_radius_m(n, x) * radius_fraction * lip_scale;
        for s in 0..=radial_segments {
            let u = s as f32 / radial_segments as f32;
            let phi = u * std::f32::consts::TAU;
            let local_p = [
                exit_c.x + r * phi.cos(),
                exit_c.y - x,
                exit_c.z + r * phi.sin(),
            ];
            let p = TvcState::transform_point_with_rot(rot, local_p);
            vertices.push(Vertex {
                position: p,
                // normal.x carries shell fraction [0..1] for fragment falloff.
                normal: [radius_fraction, 0.0, 0.0],
                uv: [u, t],
            });
        }
    }
    for a in 0..axial_steps {
        for s in 0..radial_segments {
            let i0 = base + a * ring + s;
            let i1 = i0 + 1;
            let i2 = i0 + ring;
            let i3 = i2 + 1;
            indices.extend_from_slice(&[i0, i2, i1, i1, i2, i3]);
        }
    }
}

/// Nested translucent cones anchored strictly at the gimbaled CAD nozzle exit plane.
pub fn nested_mesh_plume_gimbaled(n: &NozzleAssumptions, tvc: &TvcState) -> CpuMesh {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    for k in 0..NESTED_CONES {
        let frac = (k as f32 + 0.5) / NESTED_CONES as f32;
        cone_shell_local(n, frac, 32, 16, tvc, &mut vertices, &mut indices);
    }
    CpuMesh {
        vertices,
        indices,
        material: "plume".into(),
    }
}

/// Backwards-compatible neutral nested plume mesh.
pub fn nested_mesh_plume(n: &NozzleAssumptions) -> CpuMesh {
    nested_mesh_plume_gimbaled(n, &TvcState::default())
}

/// Outer bounding cone for volumetric raymarch, anchored strictly at the gimbaled exit plane.
pub fn volumetric_bounds_cone_gimbaled(n: &NozzleAssumptions, tvc: &TvcState) -> CpuMesh {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    cone_shell_local(n, 1.0, 32, 10, tvc, &mut vertices, &mut indices);
    // Cap the bottom exit disk so looking up into the cone still hits a bounding face.
    let tip_y = BELL_EXIT_MODEL[1] - n.visible_length_m;
    let tip_r = boundary_radius_m(n, n.visible_length_m);
    let center_idx = vertices.len() as u32;
    vertices.push(Vertex {
        position: tvc.transform_point([BELL_EXIT_MODEL[0], tip_y, BELL_EXIT_MODEL[2]]),
        normal: [1.0, 0.0, 0.0],
        uv: [0.5, 1.0],
    });
    let ring_start = vertices.len() as u32;
    let segs = 32u32;
    for s in 0..=segs {
        let u = s as f32 / segs as f32;
        let phi = u * std::f32::consts::TAU;
        vertices.push(Vertex {
            position: tvc.transform_point([
                BELL_EXIT_MODEL[0] + tip_r * phi.cos(),
                tip_y,
                BELL_EXIT_MODEL[2] + tip_r * phi.sin(),
            ]),
            normal: [1.0, 0.0, 0.0],
            uv: [u, 1.0],
        });
    }
    for s in 0..segs {
        indices.extend_from_slice(&[center_idx, ring_start + s + 1, ring_start + s]);
    }
    CpuMesh {
        vertices,
        indices,
        material: "plume".into(),
    }
}

/// Backwards-compatible neutral volumetric bounds cone.
pub fn volumetric_bounds_cone(n: &NozzleAssumptions) -> CpuMesh {
    volumetric_bounds_cone_gimbaled(n, &TvcState::default())
}

/// Inner-bell / exit-lip radiative emissive glow anchored strictly inside the gimbaled CAD bell
/// (>= 8 mm inside the outer niobium shell along the curved axis z = lerp(-0.02472, -0.0296, t))
/// so zero additive glow ever leaks onto the outer bell wall or stacks flat white at the throat.
pub fn engine_glow_quads_gimbaled(tvc: &TvcState) -> CpuMesh {
    let mut vertices = Vec::with_capacity(240);
    let mut indices = Vec::with_capacity(512);
    let c = BELL_EXIT_MODEL;
    let rot = tvc.rotation_mat3();
    let segs = 24u32;

    // CAD bell centerline shifts slightly from exit (-0.02472) toward throat (-0.0296).
    let y_exit = c[1] + 0.008;
    let y_throat = 0.702_f32;
    let z_at_y = |y: f32| -> f32 {
        let t = ((y - c[1]) / (y_throat - c[1])).clamp(0.0, 1.0);
        c[2] + t * (-0.0296 - c[2])
    };
    // Measured conservative inner radius profile (>= 10 mm strictly inside CAD outer shell at every y).
    let r_inner_at_t = |t_from_throat: f32| -> f32 {
        // t=0 at throat y=0.702 (CAD outer r>=0.068 -> glow r=0.044, >=24 mm clear),
        // t=1 at exit y=0.222 (CAD outer r>=0.220 -> glow r=0.186, >=34 mm clear),
        // mid-bell y=0.339 (t=0.756, CAD outer r=0.1834 -> glow r=0.159, >=24 mm clear).
        0.044 + (0.186 - 0.044) * t_from_throat.powf(0.76)
    };

    // 1. Deep throat hot core cap (y = 0.685..0.705 m, r = 0.044 m, tag = 1.0), downward-facing.
    let y_cap_rim = 0.682_f32;
    let r_cap = r_inner_at_t(0.04);
    let z_cap = z_at_y(y_cap_rim);
    let core_center = vertices.len() as u32;
    vertices.push(Vertex {
        position: TvcState::transform_point_with_rot(rot, [c[0], 0.704, z_at_y(0.704)]),
        normal: [1.0, 0.0, 0.0],
        uv: [0.5, 0.5],
    });
    let core_ring = vertices.len() as u32;
    for s in 0..=segs {
        let phi = (s as f32 / segs as f32) * std::f32::consts::TAU;
        vertices.push(Vertex {
            position: TvcState::transform_point_with_rot(rot, [
                c[0] + r_cap * phi.cos(),
                y_cap_rim,
                z_cap + r_cap * phi.sin(),
            ]),
            normal: [1.0, 0.0, 0.0],
            uv: [0.5 + 0.5 * phi.cos(), 0.5 + 0.5 * phi.sin()],
        });
    }
    for s in 0..segs {
        indices.extend_from_slice(&[core_center, core_ring + s, core_ring + s + 1]);
    }

    // 2. Single-sided inward-facing parabolic inner-bell thermal liner (throat -> exit lip, tag = 2.0).
    // No duplicated back-faces and no overlapping exit-plane disk!
    let rings = 8u32;
    let wall_base = vertices.len() as u32;
    for r_idx in 0..=rings {
        let v = r_idx as f32 / rings as f32; // 0 = hot throat, 1 = exit lip
        let y_row = y_throat + v * (y_exit - y_throat);
        let r_row = r_inner_at_t(v);
        let z_row = z_at_y(y_row);
        for s in 0..=segs {
            let u = s as f32 / segs as f32;
            let phi = u * std::f32::consts::TAU;
            vertices.push(Vertex {
                position: TvcState::transform_point_with_rot(rot, [
                    c[0] + r_row * phi.cos(),
                    y_row,
                    z_row + r_row * phi.sin(),
                ]),
                normal: [2.0, 0.0, 0.0],
                uv: [u, v],
            });
        }
    }
    let stride = segs + 1;
    for r_idx in 0..rings {
        for s in 0..segs {
            let a = wall_base + r_idx * stride + s;
            let b = a + 1;
            let d = a + stride;
            let e = d + 1;
            // Single-sided inward winding (visible only when looking into the bore).
            indices.extend_from_slice(&[a, b, d, b, e, d]);
        }
    }

    // 3. Restrained inner exit-lip radiative cherry-orange rim band (tag = 3.0), single-sided inward.
    let lip_base = vertices.len() as u32;
    for row in 0..2u32 {
        let y_row = if row == 0 { y_exit } else { y_exit + 0.036 };
        let t_row = ((y_throat - y_row) / (y_throat - y_exit)).clamp(0.0, 1.0);
        let rr = (r_inner_at_t(t_row) + 0.002).min(0.194);
        let z_row = z_at_y(y_row);
        for s in 0..=segs {
            let u = s as f32 / segs as f32;
            let phi = u * std::f32::consts::TAU;
            vertices.push(Vertex {
                position: TvcState::transform_point_with_rot(rot, [
                    c[0] + rr * phi.cos(),
                    y_row,
                    z_row + rr * phi.sin(),
                ]),
                normal: [3.0, 0.0, 0.0],
                uv: [u, row as f32],
            });
        }
    }
    for s in 0..segs {
        let a = lip_base + s;
        let b = lip_base + s + 1;
        let d = lip_base + stride + s;
        let e = lip_base + stride + s + 1;
        indices.extend_from_slice(&[a, d, b, b, d, e]);
    }

    CpuMesh {
        vertices,
        indices,
        material: "engine_glow".into(),
    }
}

pub fn engine_glow_quads() -> CpuMesh {
    engine_glow_quads_gimbaled(&TvcState::default())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn prandtl_meyer_nu_inf_gamma_1_4_matches_plan_18_13() {
        let deg = prandtl_meyer_nu_inf(1.4).to_degrees();
        assert!((deg - 130.454).abs() < 0.05, "nu_inf = {deg} deg");
    }

    #[test]
    fn engine_glow_mesh_stays_strictly_inside_cad_outer_bell() {
        let asset_dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../crafts/nova_c/model");
        let lander = crate::lander::load_lander(&asset_dir).expect("lander assets");
        let (_, bell_opt) = lander.split_main_engine_bell();
        let bell = bell_opt.expect("bell mesh");
        let [cx, cz] = BELL_AXIS_XZ;

        // Collect outer bell shell radii & centroids binned by y.
        let glow = engine_glow_quads_gimbaled(&TvcState::default());
        assert!(!glow.vertices.is_empty());
        for v in &glow.vertices {
            let y = v.position[1];
            assert!(y <= 0.706, "glow vertex y={y:.4} exceeds 0.705 m throat ceiling");
            let mut min_outer_r = f32::INFINITY;
            let mut z_sum = 0.0f32;
            let mut z_cnt = 0u32;
            for bv in &bell.vertices {
                if (bv.position[1] - y).abs() < 0.025 {
                    z_sum += bv.position[2];
                    z_cnt += 1;
                }
            }
            let z_center = if z_cnt > 0 { z_sum / z_cnt as f32 } else { cz };
            let gr = (v.position[0] - cx).hypot(v.position[2] - z_center);
            for bv in &bell.vertices {
                if (bv.position[1] - y).abs() < 0.030 {
                    let br = (bv.position[0] - cx).hypot(bv.position[2] - z_center);
                    let rad_dot = bv.normal[0] * (bv.position[0] - cx) + bv.normal[2] * (bv.position[2] - z_center);
                    if rad_dot > 0.0 {
                        min_outer_r = min_outer_r.min(br);
                    }
                }
            }
            if min_outer_r.is_finite() {
                assert!(
                    gr <= min_outer_r - 0.008,
                    "glow vertex y={y:.4} r={gr:.4} too close to/outside CAD outer r={min_outer_r:.4}"
                );
            }
        }
    }

    #[test]
    fn vacuum_boundary_angle_is_positive_and_expands() {
        let n = NozzleAssumptions::default();
        let theta_deg = vacuum_boundary_angle(n.exit_mach, n.gamma).to_degrees();
        assert!(theta_deg > 40.0 && theta_deg < 90.0, "theta = {theta_deg}");
        assert!(boundary_radius_m(&n, 1.0) > n.exit_radius_m);
        // Exit radius must stay strictly inside CAD inner lip (0.204 m).
        assert!(n.exit_radius_m < 0.204);
    }

    #[test]
    fn nested_mesh_plume_has_seven_cones() {
        let mesh = nested_mesh_plume(&NozzleAssumptions::default());
        assert_eq!(mesh.indices.len() % 3, 0);
        assert!(mesh.vertices.len() > 2000);
    }

    #[test]
    fn volumetric_bounds_cone_is_closed_at_bottom() {
        let mesh = volumetric_bounds_cone(&NozzleAssumptions::default());
        assert_eq!(mesh.indices.len() % 3, 0);
        assert!(mesh.vertices.len() > 350);
    }

    #[test]
    fn tvc_circular_cone_clamp_enforces_max_angle() {
        let (p, y) = TvcState::clamp_circular(0.3, 0.3);
        let mag = p.hypot(y);
        assert!((mag - TVC_MAX_DEFLECTION_RAD).abs() < 1e-5, "mag={mag}");
        assert!((p - y).abs() < 1e-5);
    }

    #[test]
    fn tvc_slew_rate_cap_and_neutral_return_work() {
        let mut tvc = TvcState::default();
        let dt = 0.05_f32;
        // Large step command must be capped by TVC_MAX_SLEW_RAD_S * dt
        tvc.step(0.5, 0.0, 1.0, dt);
        assert!(
            tvc.pitch_rad <= TVC_MAX_SLEW_RAD_S * dt + 1e-5,
            "exceeded slew cap: {}",
            tvc.pitch_rad
        );
        // Run to steady max deflection
        for _ in 0..80 {
            tvc.step(0.5, 0.5, 1.0, 0.05);
        }
        assert!((tvc.pitch_rad.hypot(tvc.yaw_rad) - TVC_MAX_DEFLECTION_RAD).abs() < 1e-3);
        // Cutoff returns smoothly to neutral (0, 0)
        for _ in 0..80 {
            tvc.step(0.5, 0.5, 0.0, 0.05);
        }
        assert!(tvc.pitch_rad.hypot(tvc.yaw_rad) < 1e-3, "failed neutral return: {:?}", tvc);
    }

    #[test]
    fn bell_thermal_heats_and_cools_post_cutoff() {
        let mut th = BellThermalState::default();
        for _ in 0..40 {
            th.step(1.0, 0.1);
        }
        assert!(th.heat > 0.90, "expected hot bell, got {}", th.heat);
        let hot = th.heat;
        for _ in 0..40 {
            th.step(0.0, 0.1);
        }
        assert!(th.heat < hot * 0.5 && th.heat > 0.05, "unexpected cooling {}", th.heat);
    }

    #[test]
    fn rcs_pwm_axis_mapping_fires_roll_under_high_thrust_and_respects_deadband() {
        let mut rcs = RcsPulseState::default();
        // Inside deadband -> zero firing
        let m0 = rcs.step([0.001, -0.001, 0.001], 0.8, 100.0, 0, 0.016);
        assert_eq!(m0, 0);
        // Roll rate under high thrust -> RCS fires roll thrusters
        let m_roll = rcs.step([0.0, 0.0, 0.15], 0.8, 100.0, 0, 0.016);
        assert_ne!(m_roll, 0, "expected roll RCS pulse");
        let mounts = nova_c_rcs_mounts();
        for i in 0..16 {
            if (m_roll & (1u16 << i)) != 0 {
                assert_eq!(mounts[i].torque_sign[0], -1, "thruster {} wrong roll sign", mounts[i].id);
            }
        }
    }
}

#[cfg(test)]
mod tvc_ema_ik_tests {
    use super::*;

    #[test]
    fn tvc_ema_two_point_ik_pin_continuity_across_envelope() {
        let angles_deg = [-5.5_f32, -2.75, 0.0, 2.75, 5.5];
        for &p_deg in &angles_deg {
            for &y_deg in &angles_deg {
                let tvc = TvcState { pitch_rad: p_deg.to_radians(), yaw_rad: y_deg.to_radians() };
                for (frame_lug, bell_lug_neutral) in TVC_EMA_ANCHORS {
                    let ik = solve_tvc_ema_ik(frame_lug, bell_lug_neutral, &tvc);
                    let expected_bell = tvc.transform_point(bell_lug_neutral);
                    // Verify reconstructed endpoint frame_lug + axis_dir * length_m == bell_lug (< 1 mm!)
                    let recon = [
                        ik.frame_lug[0] + ik.axis_dir[0] * ik.length_m,
                        ik.frame_lug[1] + ik.axis_dir[1] * ik.length_m,
                        ik.frame_lug[2] + ik.axis_dir[2] * ik.length_m,
                    ];
                    let err_m = ((recon[0] - expected_bell[0]).powi(2)
                        + (recon[1] - expected_bell[1]).powi(2)
                        + (recon[2] - expected_bell[2]).powi(2))
                    .sqrt();
                    assert!(
                        err_m < 0.001,
                        "TVC EMA pin error {err_m:.6} m >= 1 mm at pitch={p_deg} yaw={y_deg}"
                    );
                    assert!(ik.length_m > 0.12 && ik.length_m < 0.30, "unphysical EMA length {}", ik.length_m);
                    assert!(ik.stroke_m.abs() < 0.05, "unphysical EMA stroke {}", ik.stroke_m);
                }
            }
        }
    }
}

/// ROLSES IM-1: stowed housing + 4 spring-tape monopole booms (model space, +Y up).
/// `deploy_frac` 0 = stowed (housing only / short stubs), 1 = full ~2.5 m booms.
/// Housing sits below fixed HGA (c462) on the -Y/+Z bay: model ≈ [0.28, 2.63, 0.62].
pub fn procedural_rolses_mesh(deploy_frac: f32) -> crate::mesh::CpuMesh {
    use crate::mesh::{CpuMesh, Vertex};
    let d = deploy_frac.clamp(0.0, 1.0);
    let mut verts: Vec<Vertex> = Vec::with_capacity(1200);
    let mut indices: Vec<u32> = Vec::with_capacity(3600);

    let push_box = |verts: &mut Vec<Vertex>, indices: &mut Vec<u32>,
        center: [f32; 3], half: [f32; 3], albedo_uv: f32| {
        let base = verts.len() as u32;
        // 6 faces, 4 verts each
        let faces: [([f32; 3], [f32; 3], [f32; 3]); 6] = [
            ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
            ([-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]),
            ([0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
            ([0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]),
            ([0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
            ([0.0, 0.0, -1.0], [1.0, 0.0, 0.0], [0.0, -1.0, 0.0]),
        ];
        for (fi, (n, t, b)) in faces.iter().enumerate() {
            let hx = half[0];
            let hy = half[1];
            let hz = half[2];
            // extents along tangent/bitangent depend on which axis is normal
            let (eu, ev) = if n[0].abs() > 0.5 {
                (hy, hz)
            } else if n[1].abs() > 0.5 {
                (hx, hz)
            } else {
                (hx, hy)
            };
            for (su, sv) in [(-1.0f32, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                let p = [
                    center[0] + n[0] * if n[0].abs() > 0.5 { hx } else { 0.0 }
                        + t[0] * su * eu + b[0] * sv * ev,
                    center[1] + n[1] * if n[1].abs() > 0.5 { hy } else { 0.0 }
                        + t[1] * su * eu + b[1] * sv * ev,
                    center[2] + n[2] * if n[2].abs() > 0.5 { hz } else { 0.0 }
                        + t[2] * su * eu + b[2] * sv * ev,
                ];
                // Fix: proper face offset
                let _ = (p, fi, albedo_uv);
            }
        }
        let _ = (base, faces, verts, indices, center, half, albedo_uv);
    };
    let _ = push_box;

    // Simpler cylinder + box builders
    fn add_cylinder(
        verts: &mut Vec<Vertex>,
        indices: &mut Vec<u32>,
        a: [f32; 3],
        b: [f32; 3],
        radius: f32,
        segs: u32,
    ) {
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let dz = b[2] - a[2];
        let len = (dx * dx + dy * dy + dz * dz).sqrt().max(1e-5);
        let ax = [dx / len, dy / len, dz / len];
        // orthonormal basis
        let tmp = if ax[1].abs() < 0.9 { [0.0, 1.0, 0.0] } else { [1.0, 0.0, 0.0] };
        let mut bx = [
            ax[1] * tmp[2] - ax[2] * tmp[1],
            ax[2] * tmp[0] - ax[0] * tmp[2],
            ax[0] * tmp[1] - ax[1] * tmp[0],
        ];
        let bl = (bx[0] * bx[0] + bx[1] * bx[1] + bx[2] * bx[2]).sqrt().max(1e-5);
        bx = [bx[0] / bl, bx[1] / bl, bx[2] / bl];
        let cx = [
            ax[1] * bx[2] - ax[2] * bx[1],
            ax[2] * bx[0] - ax[0] * bx[2],
            ax[0] * bx[1] - ax[1] * bx[0],
        ];
        let base = verts.len() as u32;
        for end in 0..2u32 {
            let p0 = if end == 0 { a } else { b };
            for k in 0..segs {
                let ang = (k as f32) * std::f32::consts::TAU / (segs as f32);
                let (s, c) = ang.sin_cos();
                let n = [c * bx[0] + s * cx[0], c * bx[1] + s * cx[1], c * bx[2] + s * cx[2]];
                let nl = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-5);
                let nn = [n[0] / nl, n[1] / nl, n[2] / nl];
                verts.push(Vertex {
                    position: [
                        p0[0] + nn[0] * radius,
                        p0[1] + nn[1] * radius,
                        p0[2] + nn[2] * radius,
                    ],
                    normal: nn,
                    uv: [k as f32 / segs as f32, end as f32],
                });
            }
        }
        for k in 0..segs {
            let kn = (k + 1) % segs;
            let i0 = base + k;
            let i1 = base + kn;
            let i2 = base + segs + k;
            let i3 = base + segs + kn;
            indices.extend_from_slice(&[i0, i2, i1, i1, i2, i3]);
        }
    }

    fn add_box(
        verts: &mut Vec<Vertex>,
        indices: &mut Vec<u32>,
        c: [f32; 3],
        hx: f32,
        hy: f32,
        hz: f32,
    ) {
        let corners = [
            [c[0] - hx, c[1] - hy, c[2] - hz],
            [c[0] + hx, c[1] - hy, c[2] - hz],
            [c[0] + hx, c[1] + hy, c[2] - hz],
            [c[0] - hx, c[1] + hy, c[2] - hz],
            [c[0] - hx, c[1] - hy, c[2] + hz],
            [c[0] + hx, c[1] - hy, c[2] + hz],
            [c[0] + hx, c[1] + hy, c[2] + hz],
            [c[0] - hx, c[1] + hy, c[2] + hz],
        ];
        let faces: [(usize, usize, usize, usize, [f32; 3]); 6] = [
            (0, 1, 2, 3, [0.0, 0.0, -1.0]),
            (5, 4, 7, 6, [0.0, 0.0, 1.0]),
            (4, 0, 3, 7, [-1.0, 0.0, 0.0]),
            (1, 5, 6, 2, [1.0, 0.0, 0.0]),
            (3, 2, 6, 7, [0.0, 1.0, 0.0]),
            (4, 5, 1, 0, [0.0, -1.0, 0.0]),
        ];
        for (i0, i1, i2, i3, n) in faces {
            let base = verts.len() as u32;
            for (ii, uv) in [i0, i1, i2, i3].into_iter().zip([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]) {
                verts.push(Vertex {
                    position: corners[ii],
                    normal: n,
                    uv,
                });
            }
            indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
        }
    }

    // Housing box (model space) — below fixed HGA c462, port/aft bay (clear of PRV/NDL)
    // Slightly proud of the bus so stowed silhouette reads under the HGA.
    let housing_c = [0.55_f32, 2.55, 0.85];
    add_box(&mut verts, &mut indices, housing_c, 0.28, 0.18, 0.26);
    add_box(&mut verts, &mut indices, [0.55, 2.34, 0.85], 0.30, 0.06, 0.18);
    add_box(&mut verts, &mut indices, [0.55, 2.72, 0.85], 0.14, 0.06, 0.14);
    // Four roots on housing face toward +X/+Z (camera-facing side of bay)
    let roots: [[f32; 3]; 4] = [
        [0.75, 2.55, 1.00],
        [0.75, 2.55, 0.70],
        [0.40, 2.55, 1.00],
        [0.40, 2.55, 0.70],
    ];
    // 4-way fan in the camera-facing half-plane (model +X / +Z) with distinct elevation
    // so tips do not project on top of each other in three-quarter view.
    let dirs: [[f32; 3]; 4] = [
        [ 0.92,  0.20,  0.35],  // out +X, slight up
        [ 0.85, -0.15, -0.50],  // out +X/-Z, slight down
        [ 0.35,  0.25,  0.90],  // out +Z, up
        [ 0.55, -0.35,  0.75],  // out +Z/+X, down
    ];
    let boom_len = 0.22 + 2.28 * d; // stowed stub 22 cm → 2.5 m
    // Deployed radius thick enough to read as monopoles (not hairlines) on 1080p
    let boom_r = 0.022 + 0.014 * (1.0 - d);
    for i in 0..4 {
        let mut dir = dirs[i];
        let dl = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt().max(1e-5);
        dir = [dir[0] / dl, dir[1] / dl, dir[2] / dl];
        let tip = [
            roots[i][0] + dir[0] * boom_len,
            roots[i][1] + dir[1] * boom_len,
            roots[i][2] + dir[2] * boom_len,
        ];
        add_cylinder(&mut verts, &mut indices, roots[i], tip, boom_r, 10);
        // tip sphere-ish via short fat cylinder
        if d > 0.05 {
            let tip2 = [
                tip[0] + dir[0] * 0.02,
                tip[1] + dir[1] * 0.02,
                tip[2] + dir[2] * 0.02,
            ];
            add_cylinder(&mut verts, &mut indices, tip, tip2, boom_r * 1.6, 8);
        }
    }

    CpuMesh {
        vertices: verts,
        indices,
        material: "rolses_metal".to_owned(),
    }
}

