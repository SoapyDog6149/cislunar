//! Fixed-step RK4 6-DOF rigid-body dynamics (Phase 1).
//!
//! - 200 Hz, dt = 5 ms, decoupled from render.
//! - State in f64, Moon-centered inertial.
//! - Point-mass lunar gravity. Spherical Moon radius for altitude.
//! - Main-engine mass depletion via Isp; RCS helium Isp is TBD (not depleted).

use crate::actuators::{
    rcs_force_torque_body, tvc_thrust_body, tvc_torque_body, GimbalAngles, RcsLayout, TvcGeometry,
};
use crate::constants::{
    self, CG_Z_WET_DRY_M, DRY_MASS_KG, G0_M_S2, IXX_WET_DRY, IYY_WET_DRY, IZZ_WET_DRY,
    MAIN_PROP_INITIAL_KG, MOON_MU_M3_S2, MOON_RADIUS_M, PHYSICS_DT_S, RCS_HE_INITIAL_KG,
    VR900_ISP_S, VR900_MAX_THRUST_N, VR900_THROTTLE_MAX, VR900_THROTTLE_MIN, WET_MASS_KG,
};
use crate::frames::{
    AngularRate, Body, BodyAttitude, Force, MoonCentered, Position, Torque, Vec3, Velocity,
};
use crate::gravity::GravityModel;
use crate::rcs_layout::approximate_nova_c_rcs_layout;

/// Body-frame inertia (kg·m²). Off-diagonals default to 0 for the legacy
/// wet↔dry diagonal lerp path; live MassLedger fills I_xy/I_xz/I_yz.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InertiaDiag {
    pub ixx: f64,
    pub iyy: f64,
    pub izz: f64,
    pub ixy: f64,
    pub ixz: f64,
    pub iyz: f64,
}

impl InertiaDiag {
    pub fn diagonal(ixx: f64, iyy: f64, izz: f64) -> Self {
        Self { ixx, iyy, izz, ixy: 0.0, ixz: 0.0, iyz: 0.0 }
    }

    pub fn from_tensor(t: crate::mass_properties::InertiaTensor3) -> Self {
        Self {
            ixx: t.ixx,
            iyy: t.iyy,
            izz: t.izz,
            ixy: t.ixy,
            ixz: t.ixz,
            iyz: t.iyz,
        }
    }

    pub fn apply(&self, w: Vec3<Body>) -> Vec3<Body> {
        let h = crate::mass_properties::InertiaTensor3 {
            ixx: self.ixx, iyy: self.iyy, izz: self.izz,
            ixy: self.ixy, ixz: self.ixz, iyz: self.iyz,
        }
        .apply(w.x, w.y, w.z);
        Vec3::new(h[0], h[1], h[2])
    }

    pub fn inverse_apply(&self, h: Vec3<Body>) -> Vec3<Body> {
        let a = crate::mass_properties::InertiaTensor3 {
            ixx: self.ixx, iyy: self.iyy, izz: self.izz,
            ixy: self.ixy, ixz: self.ixz, iyz: self.iyz,
        }
        .inverse_apply(h.x, h.y, h.z);
        Vec3::new(a[0], a[1], a[2])
    }
}

/// Propellant-dependent mass properties (linear wet→dry blend on main prop fraction).
#[derive(Clone, Copy, Debug)]
pub struct MassProperties {
    pub mass_kg: f64,
    pub cg_body: Position<Body>,
    pub inertia: InertiaDiag,
}

fn lerp(a: f64, b: f64, t: f64) -> f64 {
    a + (b - a) * t
}

/// `prop_remaining / MAIN_PROP_INITIAL`: 1 = wet, 0 = dry main tanks.
pub fn mass_properties(main_prop_kg: f64, he_kg: f64) -> MassProperties {
    let prop = main_prop_kg.clamp(0.0, MAIN_PROP_INITIAL_KG);
    let t_dry = 1.0 - prop / MAIN_PROP_INITIAL_KG; // 0 wet → 1 dry
    let mass = DRY_MASS_KG + prop + he_kg;
    let cg_z = lerp(CG_Z_WET_DRY_M.0, CG_Z_WET_DRY_M.1, t_dry);
    MassProperties {
        mass_kg: mass,
        cg_body: Position(Vec3::new(0.0, 0.0, cg_z)),
        inertia: InertiaDiag::diagonal(
            lerp(IXX_WET_DRY.0, IXX_WET_DRY.1, t_dry),
            lerp(IYY_WET_DRY.0, IYY_WET_DRY.1, t_dry),
            lerp(IZZ_WET_DRY.0, IZZ_WET_DRY.1, t_dry),
        ),
    }
}

/// Actuator commands for one physics step.
#[derive(Clone, Debug)]
pub struct ActuatorCommand {
    /// Main-engine throttle in [0, 1] (plant clamps to the 40–100% band when > 0).
    pub main_throttle: f64,
    pub gimbal: GimbalAngles,
    /// One entry per RCS thruster in the vehicle layout.
    pub rcs_throttle: Vec<f64>,
}

impl ActuatorCommand {
    pub fn idle(n_rcs: usize) -> Self {
        Self {
            main_throttle: 0.0,
            gimbal: GimbalAngles::default(),
            rcs_throttle: vec![0.0; n_rcs],
        }
    }
}

/// Full 6-DOF vehicle state.
#[derive(Clone, Debug)]
pub struct VehicleState {
    pub t_s: f64,
    pub position_mci: Position<MoonCentered>,
    pub velocity_mci: Velocity<MoonCentered>,
    pub attitude: BodyAttitude,
    pub omega_body: AngularRate<Body>,
    pub main_prop_kg: f64,
    /// Helium RCS propellant (kg). Isp TBD — not depleted in Phase 1.
    pub he_kg: f64,
}

impl VehicleState {
    pub fn wet_circular_100km() -> Self {
        let r = MOON_RADIUS_M + 100_000.0;
        let v = (MOON_MU_M3_S2 / r).sqrt();
        // Orbit in MCI X–Y plane, position on +X, velocity +Y.
        Self {
            t_s: 0.0,
            position_mci: Position(Vec3::new(r, 0.0, 0.0)),
            velocity_mci: Velocity(Vec3::new(0.0, v, 0.0)),
            attitude: BodyAttitude::IDENTITY,
            omega_body: AngularRate(Vec3::ZERO),
            main_prop_kg: MAIN_PROP_INITIAL_KG,
            he_kg: RCS_HE_INITIAL_KG,
        }
    }

    pub fn mass_properties(&self) -> MassProperties {
        mass_properties(self.main_prop_kg, self.he_kg)
    }

    pub fn altitude_m(&self) -> f64 {
        self.position_mci.0.norm() - MOON_RADIUS_M
    }

    pub fn radial_rate_m_s(&self) -> f64 {
        let r = self.position_mci.0;
        let n = r.norm();
        if n == 0.0 {
            return 0.0;
        }
        r.dot(self.velocity_mci.0) / n
    }
}

/// Vehicle plant: layout, TVC geometry, fixed step.
#[derive(Clone, Debug)]
pub struct Vehicle {
    pub rcs: RcsLayout,
    pub tvc: TvcGeometry,
    pub dt_s: f64,
}

impl Default for Vehicle {
    fn default() -> Self {
        Self {
            rcs: approximate_nova_c_rcs_layout(),
            tvc: TvcGeometry::handoff_nominal(),
            dt_s: PHYSICS_DT_S,
        }
    }
}

impl Vehicle {
    pub fn n_rcs(&self) -> usize {
        self.rcs.len()
    }
}

#[derive(Clone, Copy, Debug)]
struct TranslationalDeriv {
    v: Vec3<MoonCentered>,
    a: Vec3<MoonCentered>,
}

#[derive(Clone, Copy, Debug)]
struct AttitudeDeriv {
    /// Quaternion derivative (w,x,y,z) of Body→MCI.
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    /// ω̇ body.
    alpha: Vec3<Body>,
}

fn clamp_main_throttle(cmd: f64) -> f64 {
    if cmd <= 0.0 {
        0.0
    } else {
        cmd.clamp(VR900_THROTTLE_MIN, VR900_THROTTLE_MAX)
    }
}

/// Effective thrust (N) from throttle command.
pub fn main_thrust_n(throttle_cmd: f64) -> f64 {
    clamp_main_throttle(throttle_cmd) * VR900_MAX_THRUST_N
}

fn quat_deriv(q: BodyAttitude, w: Vec3<Body>) -> (f64, f64, f64, f64) {
    // q̇ = 0.5 * q ⊗ ω_body (ω as pure quaternion).
    let (qw, qx, qy, qz) = (q.w, q.x, q.y, q.z);
    let (wx, wy, wz) = (w.x, w.y, w.z);
    (
        0.5 * (-qx * wx - qy * wy - qz * wz),
        0.5 * (qw * wx + qy * wz - qz * wy),
        0.5 * (qw * wy + qz * wx - qx * wz),
        0.5 * (qw * wz + qx * wy - qy * wx),
    )
}

fn euler_alpha(inertia: InertiaDiag, w: Vec3<Body>, tau: Vec3<Body>) -> Vec3<Body> {
    // I α + ω × (I ω) = τ  ⇒  α = I^{-1} (τ − ω × Iω)
    let h = inertia.apply(w);
    let gyro = w.cross(h);
    inertia.inverse_apply(tau - gyro)
}

fn forces_torques(
    vehicle: &Vehicle,
    state: &VehicleState,
    cmd: &ActuatorCommand,
    mp: &MassProperties,
    burn_scale: f64,
) -> (Force<MoonCentered>, Torque<Body>, f64) {
    let (thrust_n, mdot) = if state.main_prop_kg > 0.0 && burn_scale > 0.0 {
        let raw_thrust = main_thrust_n(cmd.main_throttle) * burn_scale;
        let raw_mdot = if raw_thrust > 0.0 {
            raw_thrust / (VR900_ISP_S * G0_M_S2)
        } else {
            0.0
        };
        (raw_thrust, raw_mdot)
    } else {
        (0.0, 0.0)
    };
    let f_body_tvc = tvc_thrust_body(thrust_n, cmd.gimbal);
    let lever = vehicle.tvc.lever_arm_from_cg(mp.cg_body);
    let tau_tvc = tvc_torque_body(lever, f_body_tvc);

    let (f_rcs_body, tau_rcs) =
        rcs_force_torque_body(&vehicle.rcs, &cmd.rcs_throttle, mp.cg_body);

    let f_body = f_body_tvc.0 + f_rcs_body.0;
    let tau_body = tau_tvc.0 + tau_rcs.0;

    let f_mci = Force(state.attitude.rotate(f_body));
    (f_mci, Torque(tau_body), mdot)
}

fn step_burn_scale(state: &VehicleState, cmd: &ActuatorCommand, dt: f64) -> (f64, bool) {
    if state.main_prop_kg <= 0.0 {
        return (0.0, false);
    }
    let raw_thrust = main_thrust_n(cmd.main_throttle);
    if raw_thrust <= 0.0 || dt <= 0.0 {
        return (1.0, false);
    }
    let raw_mdot = raw_thrust / (VR900_ISP_S * G0_M_S2);
    if raw_mdot * dt >= state.main_prop_kg {
        ((state.main_prop_kg / (raw_mdot * dt)).clamp(0.0, 1.0), true)
    } else {
        (1.0, false)
    }
}

fn translational_deriv(
    vehicle: &Vehicle,
    state: &VehicleState,
    cmd: &ActuatorCommand,
    gravity: &GravityModel,
    burn_scale: f64,
) -> (TranslationalDeriv, f64, Torque<Body>, MassProperties) {
    let mp = state.mass_properties();
    let (f_mci, tau, mdot) = forces_torques(vehicle, state, cmd, &mp, burn_scale);
    let g = gravity.acceleration(state.position_mci.0, state.t_s);
    let a = g + f_mci.0.scale(1.0 / mp.mass_kg);
    (
        TranslationalDeriv {
            v: state.velocity_mci.0,
            a,
        },
        mdot,
        tau,
        mp,
    )
}

fn attitude_deriv(state: &VehicleState, mp: &MassProperties, tau: Torque<Body>) -> AttitudeDeriv {
    let (qw, qx, qy, qz) = quat_deriv(state.attitude, state.omega_body.0);
    let alpha = euler_alpha(mp.inertia, state.omega_body.0, tau.0);
    AttitudeDeriv {
        qw,
        qx,
        qy,
        qz,
        alpha,
    }
}

/// Advance one fixed physics step with classical RK4 on translation + attitude.
///
/// Actuator commands are held constant over the step. Optional servo lag is
/// applied by the caller via `servo::ActuatorLagState` before invoking `step`.
pub fn step(
    vehicle: &Vehicle,
    state: &mut VehicleState,
    cmd: &ActuatorCommand,
    gravity: &GravityModel,
) {
    let dt = vehicle.dt_s;
    let s0 = state.clone();

    let (burn_scale, depletes_this_step) = step_burn_scale(&s0, cmd, dt);

    // k1
    let (tr1, mdot1, tau1, mp1) = translational_deriv(vehicle, state, cmd, gravity, burn_scale);
    let at1 = attitude_deriv(state, &mp1, tau1);

    // k2 at midpoint with Euler half-step from k1
    let mut s2 = s0.clone();
    apply_euler(&mut s2, &tr1, &at1, mdot1, 0.5 * dt);
    let (tr2, mdot2, tau2, mp2) = translational_deriv(vehicle, &s2, cmd, gravity, burn_scale);
    let at2 = attitude_deriv(&s2, &mp2, tau2);

    // k3
    let mut s3 = s0.clone();
    apply_euler(&mut s3, &tr2, &at2, mdot2, 0.5 * dt);
    let (tr3, mdot3, tau3, mp3) = translational_deriv(vehicle, &s3, cmd, gravity, burn_scale);
    let at3 = attitude_deriv(&s3, &mp3, tau3);

    // k4
    let mut s4 = s0.clone();
    apply_euler(&mut s4, &tr3, &at3, mdot3, dt);
    if depletes_this_step {
        s4.main_prop_kg = s4.main_prop_kg.max(1e-12);
    }
    let (tr4, mdot4, tau4, mp4) = translational_deriv(vehicle, &s4, cmd, gravity, burn_scale);
    let at4 = attitude_deriv(&s4, &mp4, tau4);

    // Combine
    let v = s0.velocity_mci.0;
    let r = s0.position_mci.0;
    let a_sum = tr1.a + tr2.a.scale(2.0) + tr3.a.scale(2.0) + tr4.a;
    let v_sum = tr1.v + tr2.v.scale(2.0) + tr3.v.scale(2.0) + tr4.v;
    state.position_mci = Position(r + v_sum.scale(dt / 6.0));
    state.velocity_mci = Velocity(v + a_sum.scale(dt / 6.0));

    let qw = s0.attitude.w
        + (at1.qw + 2.0 * at2.qw + 2.0 * at3.qw + at4.qw) * (dt / 6.0);
    let qx = s0.attitude.x
        + (at1.qx + 2.0 * at2.qx + 2.0 * at3.qx + at4.qx) * (dt / 6.0);
    let qy = s0.attitude.y
        + (at1.qy + 2.0 * at2.qy + 2.0 * at3.qy + at4.qy) * (dt / 6.0);
    let qz = s0.attitude.z
        + (at1.qz + 2.0 * at2.qz + 2.0 * at3.qz + at4.qz) * (dt / 6.0);
    state.attitude.w = qw;
    state.attitude.x = qx;
    state.attitude.y = qy;
    state.attitude.z = qz;
    state.attitude.renormalize();

    let w = s0.omega_body.0;
    let alpha_sum = at1.alpha + at2.alpha.scale(2.0) + at3.alpha.scale(2.0) + at4.alpha;
    state.omega_body = AngularRate(w + alpha_sum.scale(dt / 6.0));

    let mdot = (mdot1 + 2.0 * mdot2 + 2.0 * mdot3 + mdot4) / 6.0;
    state.main_prop_kg = if depletes_this_step {
        0.0
    } else {
        (state.main_prop_kg - mdot * dt).max(0.0)
    };
    // Helium Isp TBD — do not invent depletion.
    let _ = (WET_MASS_KG, constants::PHYSICS_HZ);
    state.t_s += dt;
}

fn apply_euler(
    s: &mut VehicleState,
    tr: &TranslationalDeriv,
    at: &AttitudeDeriv,
    mdot: f64,
    h: f64,
) {
    s.position_mci = Position(s.position_mci.0 + tr.v.scale(h));
    s.velocity_mci = Velocity(s.velocity_mci.0 + tr.a.scale(h));
    s.attitude.w += at.qw * h;
    s.attitude.x += at.qx * h;
    s.attitude.y += at.qy * h;
    s.attitude.z += at.qz * h;
    s.attitude.renormalize();
    s.omega_body = AngularRate(s.omega_body.0 + at.alpha.scale(h));
    s.main_prop_kg = (s.main_prop_kg - mdot * h).max(0.0);
    s.t_s += h;
}

/// Inertial angular momentum `R(q) (I ω)` in MCI.
pub fn angular_momentum_mci(state: &VehicleState) -> Vec3<MoonCentered> {
    let mp = state.mass_properties();
    let h_body = mp.inertia.apply(state.omega_body.0);
    state.attitude.rotate(h_body)
}

/// Apply a pure body torque for tests by injecting via a one-shot override.
/// Prefer RCS for plant-level tests; this helper exists for analytic slews.
pub fn step_with_external_torque(
    vehicle: &Vehicle,
    state: &mut VehicleState,
    cmd: &ActuatorCommand,
    tau_extra_body: Vec3<Body>,
    gravity: &GravityModel,
) {
    // Temporarily wrap by augmenting RCS-free torque: run a custom step.
    // Simplest approach: add an equal-and-opposite pair is hard; instead do a
    // specialized RK4 that adds tau_extra. Duplicated lightly for clarity.
    let dt = vehicle.dt_s;
    let s0 = state.clone();

    let (burn_scale, depletes_this_step) = step_burn_scale(&s0, cmd, dt);
    let deriv = |s: &VehicleState| {
        let mp = s.mass_properties();
        let (f_mci, tau, mdot) = forces_torques(vehicle, s, cmd, &mp, burn_scale);
        let tau = Torque(tau.0 + tau_extra_body);
        let g = gravity.acceleration(s.position_mci.0, s.t_s);
        let a = g + f_mci.0.scale(1.0 / mp.mass_kg);
        let tr = TranslationalDeriv {
            v: s.velocity_mci.0,
            a,
        };
        let at = attitude_deriv(s, &mp, tau);
        (tr, at, mdot)
    };

    let (tr1, at1, mdot1) = deriv(&s0);
    let mut s2 = s0.clone();
    apply_euler(&mut s2, &tr1, &at1, mdot1, 0.5 * dt);
    let (tr2, at2, mdot2) = deriv(&s2);
    let mut s3 = s0.clone();
    apply_euler(&mut s3, &tr2, &at2, mdot2, 0.5 * dt);
    let (tr3, at3, mdot3) = deriv(&s3);
    let mut s4 = s0.clone();
    apply_euler(&mut s4, &tr3, &at3, mdot3, dt);
    if depletes_this_step {
        s4.main_prop_kg = s4.main_prop_kg.max(1e-12);
    }
    let (tr4, at4, mdot4) = deriv(&s4);

    let v = s0.velocity_mci.0;
    let r = s0.position_mci.0;
    let a_sum = tr1.a + tr2.a.scale(2.0) + tr3.a.scale(2.0) + tr4.a;
    let v_sum = tr1.v + tr2.v.scale(2.0) + tr3.v.scale(2.0) + tr4.v;
    state.position_mci = Position(r + v_sum.scale(dt / 6.0));
    state.velocity_mci = Velocity(v + a_sum.scale(dt / 6.0));
    state.attitude.w =
        s0.attitude.w + (at1.qw + 2.0 * at2.qw + 2.0 * at3.qw + at4.qw) * (dt / 6.0);
    state.attitude.x =
        s0.attitude.x + (at1.qx + 2.0 * at2.qx + 2.0 * at3.qx + at4.qx) * (dt / 6.0);
    state.attitude.y =
        s0.attitude.y + (at1.qy + 2.0 * at2.qy + 2.0 * at3.qy + at4.qy) * (dt / 6.0);
    state.attitude.z =
        s0.attitude.z + (at1.qz + 2.0 * at2.qz + 2.0 * at3.qz + at4.qz) * (dt / 6.0);
    state.attitude.renormalize();
    let alpha_sum = at1.alpha + at2.alpha.scale(2.0) + at3.alpha.scale(2.0) + at4.alpha;
    state.omega_body = AngularRate(s0.omega_body.0 + alpha_sum.scale(dt / 6.0));
    let mdot = (mdot1 + 2.0 * mdot2 + 2.0 * mdot3 + mdot4) / 6.0;
    state.main_prop_kg = (state.main_prop_kg - mdot * dt).max(0.0);
    state.t_s += dt;
}

/// Opt-in 6-DOF RK4 step driven by an external auditable `MassProperties` ledger
/// (live mass, `r_com`, and inertia tensor) plus parasitic body forces/torques (e.g. PRV venting).
/// Legacy `dynamics::step()` stays completely untouched for benchmark bit-identity.
pub fn step_with_mass_props(
    vehicle: &Vehicle,
    state: &mut VehicleState,
    cmd: &ActuatorCommand,
    gravity: &GravityModel,
    mp: MassProperties,
    f_extra_body: Vec3<Body>,
    tau_extra_body: Vec3<Body>,
) {
    let dt = vehicle.dt_s;
    let s0 = state.clone();
    let (burn_scale, _) = step_burn_scale(&s0, cmd, dt);

    let deriv = |s: &VehicleState| {
        let (f_mci, tau, mdot) = forces_torques(vehicle, s, cmd, &mp, burn_scale);
        let f_tot = f_mci.0 + s.attitude.rotate(f_extra_body);
        let tau_tot = Torque(tau.0 + tau_extra_body);
        let g = gravity.acceleration(s.position_mci.0, s.t_s);
        let a = g + f_tot.scale(1.0 / mp.mass_kg.max(1.0));
        let tr = TranslationalDeriv {
            v: s.velocity_mci.0,
            a,
        };
        let at = attitude_deriv(s, &mp, tau_tot);
        (tr, at, mdot)
    };

    let (tr1, at1, mdot1) = deriv(&s0);
    let mut s2 = s0.clone();
    apply_euler(&mut s2, &tr1, &at1, mdot1, 0.5 * dt);
    let (tr2, at2, mdot2) = deriv(&s2);
    let mut s3 = s0.clone();
    apply_euler(&mut s3, &tr2, &at2, mdot2, 0.5 * dt);
    let (tr3, at3, mdot3) = deriv(&s3);
    let mut s4 = s0.clone();
    apply_euler(&mut s4, &tr3, &at3, mdot3, dt);
    let (tr4, at4, _) = deriv(&s4);

    let a_sum = tr1.a + tr2.a.scale(2.0) + tr3.a.scale(2.0) + tr4.a;
    let v_sum = tr1.v + tr2.v.scale(2.0) + tr3.v.scale(2.0) + tr4.v;
    state.position_mci = Position(s0.position_mci.0 + v_sum.scale(dt / 6.0));
    state.velocity_mci = Velocity(s0.velocity_mci.0 + a_sum.scale(dt / 6.0));
    state.attitude.w =
        s0.attitude.w + (at1.qw + 2.0 * at2.qw + 2.0 * at3.qw + at4.qw) * (dt / 6.0);
    state.attitude.x =
        s0.attitude.x + (at1.qx + 2.0 * at2.qx + 2.0 * at3.qx + at4.qx) * (dt / 6.0);
    state.attitude.y =
        s0.attitude.y + (at1.qy + 2.0 * at2.qy + 2.0 * at3.qy + at4.qy) * (dt / 6.0);
    state.attitude.z =
        s0.attitude.z + (at1.qz + 2.0 * at2.qz + 2.0 * at3.qz + at4.qz) * (dt / 6.0);
    state.attitude.renormalize();
    let alpha_sum = at1.alpha + at2.alpha.scale(2.0) + at3.alpha.scale(2.0) + at4.alpha;
    state.omega_body = AngularRate(s0.omega_body.0 + alpha_sum.scale(dt / 6.0));
    state.t_s += dt;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gravity::GravityModel;

    #[test]
    fn empty_tank_produces_zero_thrust_and_clamps_burnout() {
        let vehicle = Vehicle::default();
        let gravity = GravityModel::point_mass();
        let mut cmd = ActuatorCommand::idle(vehicle.n_rcs());
        cmd.main_throttle = 1.0;
        let idle = ActuatorCommand::idle(vehicle.n_rcs());

        // 1. Completely empty tank: velocity change equals pure gravity, prop stays 0.
        let mut s_empty = VehicleState::wet_circular_100km();
        s_empty.main_prop_kg = 0.0;
        let mut s_coast = s_empty.clone();
        step(&vehicle, &mut s_empty, &cmd, &gravity);
        step(&vehicle, &mut s_coast, &idle, &gravity);
        assert_eq!(s_empty.main_prop_kg, 0.0);
        assert!(
            (s_empty.velocity_mci.0 - s_coast.velocity_mci.0).norm() < 1e-12,
            "empty tank must not produce thrust"
        );

        // 2. Tiny propellant sliver: impulse must not exceed Isp * g0 * avail_prop / mass.
        let tiny_prop = 1e-4; // kg, far less than full-throttle burn in one dt
        let mut s_tiny = VehicleState::wet_circular_100km();
        s_tiny.main_prop_kg = tiny_prop;
        let mass_dry = s_tiny.mass_properties().mass_kg;
        let mut s_ref = s_tiny.clone();
        step(&vehicle, &mut s_tiny, &cmd, &gravity);
        step(&vehicle, &mut s_ref, &idle, &gravity);
        assert_eq!(s_tiny.main_prop_kg, 0.0);
        let dv_actual = (s_tiny.velocity_mci.0 - s_ref.velocity_mci.0).norm();
        let dv_max = (VR900_ISP_S * G0_M_S2 * tiny_prop) / mass_dry;
        assert!(
            dv_actual > 0.0 && dv_actual <= dv_max * 1.05,
            "clamped burnout dv {dv_actual} out of expected (0, {dv_max}]"
        );
    }
}

/// Propagate torque-free rigid-body rotation (`I * dω/dt + ω × (I * ω) = 0`, `dq/dt = 0.5 * q ⊗ [0, ω]`)
/// over `dt_s` using adaptive-substep RK4 so both principal-axis spins and asymmetric tumbling
/// conserve angular momentum `|L| = |Iω|` (< 1e-8) and rotational kinetic energy `0.5 ωᵀ I ω` (< 1e-8)
/// across high on-rails warp steps (up to 1000x) with zero blowup.
pub fn propagate_torque_free_rotation(
    mut q: BodyAttitude,
    mut omega: Vec3<Body>,
    inertia_diag: [f64; 3],
    dt_s: f64,
) -> (BodyAttitude, Vec3<Body>) {
    if !dt_s.is_finite() || dt_s.abs() < 1e-12 {
        return (q, omega);
    }
    let ix = inertia_diag[0].max(1e-3);
    let iy = inertia_diag[1].max(1e-3);
    let iz = inertia_diag[2].max(1e-3);
    let omega_norm = omega.norm();
    if omega_norm < 1e-12 {
        return (q, omega);
    }

    // Substep size bounded by both 0.05 s and ~0.04 rad per step for high accuracy at 1000x warp.
    let max_h = (0.04 / omega_norm).clamp(1e-4, 0.05);
    let n_steps = (dt_s.abs() / max_h).ceil().clamp(1.0, 200_000.0) as usize;
    let h = dt_s / (n_steps as f64);

    let euler_deriv = |w: Vec3<Body>| -> Vec3<Body> {
        Vec3::new(
            ((iy - iz) / ix) * w.y * w.z,
            ((iz - ix) / iy) * w.z * w.x,
            ((ix - iy) / iz) * w.x * w.y,
        )
    };
    let quat_deriv = |qq: BodyAttitude, w: Vec3<Body>| -> [f64; 4] {
        [
            0.5 * (-qq.x * w.x - qq.y * w.y - qq.z * w.z),
            0.5 * (qq.w * w.x + qq.y * w.z - qq.z * w.y),
            0.5 * (qq.w * w.y - qq.x * w.z + qq.z * w.x),
            0.5 * (qq.w * w.z + qq.x * w.y - qq.y * w.x),
        ]
    };
    let add_q = |mut qq: BodyAttitude, dq: [f64; 4], s: f64| -> BodyAttitude {
        qq.w += dq[0] * s;
        qq.x += dq[1] * s;
        qq.y += dq[2] * s;
        qq.z += dq[3] * s;
        qq
    };

    for _ in 0..n_steps {
        let kw1 = euler_deriv(omega);
        let kq1 = quat_deriv(q, omega);

        let w2 = omega + kw1.scale(0.5 * h);
        let q2 = add_q(q, kq1, 0.5 * h);
        let kw2 = euler_deriv(w2);
        let kq2 = quat_deriv(q2, w2);

        let w3 = omega + kw2.scale(0.5 * h);
        let q3 = add_q(q, kq2, 0.5 * h);
        let kw3 = euler_deriv(w3);
        let kq3 = quat_deriv(q3, w3);

        let w4 = omega + kw3.scale(h);
        let q4 = add_q(q, kq3, h);
        let kw4 = euler_deriv(w4);
        let kq4 = quat_deriv(q4, w4);

        omega = omega + (kw1 + kw2.scale(2.0) + kw3.scale(2.0) + kw4).scale(h / 6.0);
        q.w += (kq1[0] + 2.0 * kq2[0] + 2.0 * kq3[0] + kq4[0]) * (h / 6.0);
        q.x += (kq1[1] + 2.0 * kq2[1] + 2.0 * kq3[1] + kq4[1]) * (h / 6.0);
        q.y += (kq1[2] + 2.0 * kq2[2] + 2.0 * kq3[2] + kq4[2]) * (h / 6.0);
        q.z += (kq1[3] + 2.0 * kq2[3] + 2.0 * kq3[3] + kq4[3]) * (h / 6.0);
        q.renormalize();
    }

    (q, omega)
}
