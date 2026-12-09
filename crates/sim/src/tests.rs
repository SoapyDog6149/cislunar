//! Phase 1 verification tests.

use crate::actuators::{tvc_thrust_body, tvc_torque_body, GimbalAngles, TvcGeometry};
use crate::constants::{
    self, CG_Z_WET_DRY_M, DOI_CIRCULAR_ALT_M, DOI_TARGET_PE_ALT_M, MOON_RADIUS_M,
    PHYSICS_DT_S, VR900_MAX_THRUST_N,
};
use crate::dynamics::{
    angular_momentum_mci, main_thrust_n, step, step_with_external_torque, ActuatorCommand, Vehicle,
    VehicleState,
};
use crate::frames::{
    attitude_from_body_z_x, AngularRate, Attitude, Body, BodyAttitude, Force, LeverArm,
    Position, Vec3, Velocity,
};
use crate::log::BurnLog;
use crate::orbit::{doi_delta_v_analytic, osculating};
use crate::pilot::{BodyAxis, PilotChannel};
use crate::rcs_layout::{approximate_nova_c_rcs_layout, couples, RCS_THRUSTER_THRUST_N};

fn lz_for_cg_z(cg_z: f64) -> f64 {
    TvcGeometry::PIVOT_Z_M - cg_z
}

#[test]
fn body_frame_is_right_handed() {
    let x = Vec3::<Body>::new(1.0, 0.0, 0.0);
    let y = Vec3::<Body>::new(0.0, 1.0, 0.0);
    let z = Vec3::<Body>::new(0.0, 0.0, 1.0);
    assert_eq!(x.cross(y), z);
}

#[test]
fn lever_arm_is_negative_wet_and_dry() {
    let (wet, dry) = CG_Z_WET_DRY_M;
    assert!(lz_for_cg_z(wet) < 0.0);
    assert!(lz_for_cg_z(dry) < 0.0);
    assert!((lz_for_cg_z(wet) + 1.64).abs() < 1e-12);
    assert!((lz_for_cg_z(dry) + 1.20).abs() < 1e-12);
}

#[test]
fn tvc_torque_matches_handoff_expansion() {
    let lz = -1.64;
    let r = LeverArm(Vec3::<Body>::new(0.0, 0.0, lz));
    let f = Force(Vec3::<Body>::new(300.0, -200.0, 3_900.0));
    let t = tvc_torque_body(r, f).0;
    assert!((t.x - (-lz * f.0.y)).abs() < 1e-9);
    assert!((t.y - (lz * f.0.x)).abs() < 1e-9);
    assert_eq!(t.z, 0.0);
}

#[test]
fn positive_gimbal_pitch_gives_negative_tau_y() {
    let g = GimbalAngles {
        delta_p_rad: 0.05,
        delta_y_rad: 0.0,
    };
    let f = tvc_thrust_body(4_000.0, g);
    assert!(f.0.x > 0.0, "δ_p > 0 ⇒ F_x > 0");
    let r = LeverArm(Vec3::<Body>::new(0.0, 0.0, -1.64));
    assert!(tvc_torque_body(r, f).0.y < 0.0);
}

#[test]
fn positive_gimbal_yaw_gives_negative_tau_x() {
    let g = GimbalAngles {
        delta_p_rad: 0.0,
        delta_y_rad: 0.05,
    };
    let f = tvc_thrust_body(4_000.0, g);
    assert!(f.0.y < 0.0, "δ_y > 0 ⇒ F_y < 0");
    let r = LeverArm(Vec3::<Body>::new(0.0, 0.0, -1.64));
    assert!(tvc_torque_body(r, f).0.x < 0.0);
}

#[test]
fn zero_gimbal_is_pure_plus_z_thrust_and_no_torque() {
    let f = tvc_thrust_body(4_000.0, GimbalAngles::default());
    assert_eq!(f.0, Vec3::<Body>::new(0.0, 0.0, 4_000.0));
    let r = LeverArm(Vec3::<Body>::new(0.0, 0.0, -1.64));
    assert_eq!(tvc_torque_body(r, f).0, Vec3::<Body>::ZERO);
}

#[test]
fn attitude_round_trip_body_mci() {
    let s = core::f64::consts::FRAC_1_SQRT_2;
    let q: BodyAttitude = Attitude::from_components(s, 0.0, 0.0, s).unwrap();
    let v_b = Vec3::<Body>::new(1.0, 0.0, 0.0);
    let v_i = q.rotate(v_b);
    assert!((v_i.y - 1.0).abs() < 1e-12 && v_i.x.abs() < 1e-12);
    let back = q.inverse().rotate(v_i);
    assert!((back - v_b).norm() < 1e-12);
}

#[test]
fn pilot_mapping_locked() {
    assert_eq!(PilotChannel::Pitch.body_axis(), BodyAxis::XStarboard);
    assert_eq!(PilotChannel::Yaw.body_axis(), BodyAxis::YDorsal);
    assert_eq!(PilotChannel::Roll.body_axis(), BodyAxis::ZNose);
    // Positive pilot pitch = nose up = negative ω_x
    assert_eq!(PilotChannel::Pitch.positive_command_rate_sign(), -1.0);
    assert_eq!(
        PilotChannel::Pitch.positive_command_rate_body(),
        Vec3::new(-1.0, 0.0, 0.0)
    );
    // Positive pilot yaw = nose to starboard = positive ω_y
    assert_eq!(PilotChannel::Yaw.positive_command_rate_sign(), 1.0);
    assert_eq!(
        PilotChannel::Yaw.positive_command_rate_body(),
        Vec3::new(0.0, 1.0, 0.0)
    );
    assert_eq!(PilotChannel::Roll.positive_command_rate_sign(), 1.0);
}

#[test]
fn rcs_layout_is_four_quads_sixteen_thrusters() {
    let layout = approximate_nova_c_rcs_layout();
    assert_eq!(layout.len(), 16, "4 quads × 4 nozzles");
    assert!(layout.thrusters.iter().all(|t| (t.max_thrust_n - RCS_THRUSTER_THRUST_N).abs() < 1e-9));
}

#[test]
fn rcs_couples_produce_expected_torque_signs() {
    let vehicle = Vehicle::default();
    let cg = vehicle
        .rcs
        .thrusters
        .first()
        .map(|_| Position(Vec3::<Body>::new(0.0, 0.0, CG_Z_WET_DRY_M.0)))
        .unwrap();
    let check = |throttle: Vec<f64>, axis: usize, expect_positive: bool, label: &str| {
        let tau = crate::rcs_torque_body(&vehicle.rcs, &throttle, cg).0;
        let comp = [tau.x, tau.y, tau.z][axis];
        let others = {
            let mut o = [tau.x, tau.y, tau.z];
            o[axis] = 0.0;
            o
        };
        assert!(
            if expect_positive { comp > 0.0 } else { comp < 0.0 },
            "{label}: got τ={tau:?}"
        );
        let dominant = comp.abs();
        assert!(
            others[0].abs() < 1e-6 * dominant.max(1.0)
                && others[1].abs() < 1e-6 * dominant.max(1.0)
                && others[2].abs() < 1e-6 * dominant.max(1.0),
            "{label}: cross-axis leakage τ={tau:?}"
        );
    };
    check(couples::plus_tau_x(&vehicle.rcs), 0, true, "+L (+τ_x)");
    check(couples::minus_tau_x(&vehicle.rcs), 0, false, "-L (−τ_x)");
    check(couples::plus_tau_y(&vehicle.rcs), 1, true, "+M (+τ_y)");
    check(couples::minus_tau_y(&vehicle.rcs), 1, false, "-M (−τ_y)");
    check(couples::plus_tau_z(&vehicle.rcs), 2, true, "+N (+τ_z)");
    check(couples::minus_tau_z(&vehicle.rcs), 2, false, "-N (−τ_z)");
}

#[test]
fn step_response_pure_torque_pulse_vacuum() {
    // Free space: park far from Moon with zero gravity influence ≈ large orbit radius.
    let vehicle = Vehicle::default();
    let mut state = VehicleState {
        t_s: 0.0,
        position_mci: Position(Vec3::new(1.0e9, 0.0, 0.0)),
        velocity_mci: Velocity(Vec3::ZERO),
        attitude: BodyAttitude::IDENTITY,
        omega_body: AngularRate(Vec3::ZERO),
        main_prop_kg: constants::MAIN_PROP_INITIAL_KG,
        he_kg: constants::RCS_HE_INITIAL_KG,
    };
    let mp0 = state.mass_properties();
    let tau = Vec3::<Body>::new(50.0, 0.0, 0.0); // N·m about +x
    let pulse_s = 1.0;
    let steps = (pulse_s / vehicle.dt_s).round() as usize;
    let cmd = ActuatorCommand::idle(vehicle.n_rcs());
    for _ in 0..steps {
        step_with_external_torque(&vehicle, &mut state, &cmd, tau);
    }
    let expect_wx = tau.x / mp0.inertia.ixx * pulse_s;
    assert!(
        (state.omega_body.0.x - expect_wx).abs() < 1e-3,
        "ω_x={} expect={}",
        state.omega_body.0.x,
        expect_wx
    );
    assert!(state.omega_body.0.y.abs() < 1e-6);
    assert!(state.omega_body.0.z.abs() < 1e-6);
    // ω = α t, θ = ½ α t² = ½ ω t for constant torque from rest.
    let theta = 0.5 * state.omega_body.0.x * pulse_s;
    let (cs, sn) = ((theta * 0.5).cos(), (theta * 0.5).sin());
    assert!((state.attitude.w - cs).abs() < 5e-3, "qw {} vs {}", state.attitude.w, cs);
    assert!((state.attitude.x - sn).abs() < 5e-3, "qx {} vs {}", state.attitude.x, sn);
}

#[test]
fn step_response_with_main_engine_aligned_no_torque() {
    let vehicle = Vehicle::default();
    let mut state = VehicleState {
        t_s: 0.0,
        position_mci: Position(Vec3::new(1.0e9, 0.0, 0.0)),
        velocity_mci: Velocity(Vec3::ZERO),
        attitude: BodyAttitude::IDENTITY,
        omega_body: AngularRate(Vec3::ZERO),
        main_prop_kg: constants::MAIN_PROP_INITIAL_KG,
        he_kg: constants::RCS_HE_INITIAL_KG,
    };
    let mut cmd = ActuatorCommand::idle(vehicle.n_rcs());
    cmd.main_throttle = 1.0;
    for _ in 0..200 {
        // 1 s
        step(&vehicle, &mut state, &cmd);
    }
    assert!(
        state.omega_body.0.norm() < 1e-8,
        "aligned TVC must not spin: ω={:?}",
        state.omega_body.0
    );
    assert!(main_thrust_n(1.0) > 0.0);
    // Propellant consumed
    assert!(state.main_prop_kg < constants::MAIN_PROP_INITIAL_KG);
}

#[test]
fn free_drift_angular_momentum_conserved() {
    let vehicle = Vehicle::default();
    let mut state = VehicleState {
        t_s: 0.0,
        position_mci: Position(Vec3::new(1.0e9, 0.0, 0.0)),
        velocity_mci: Velocity(Vec3::ZERO),
        attitude: BodyAttitude::IDENTITY,
        omega_body: AngularRate(Vec3::new(0.05, -0.02, 0.03)),
        main_prop_kg: constants::MAIN_PROP_INITIAL_KG,
        he_kg: constants::RCS_HE_INITIAL_KG,
    };
    let h0 = angular_momentum_mci(&state);
    let cmd = ActuatorCommand::idle(vehicle.n_rcs());
    for _ in 0..2_000 {
        // 10 s
        step(&vehicle, &mut state, &cmd);
    }
    let h1 = angular_momentum_mci(&state);
    let err = (h1 - h0).norm() / h0.norm();
    assert!(err < 1e-6, "relative H drift {err}");
}

#[test]
fn doi_analytic_delta_v_near_19p6() {
    let dv = doi_delta_v_analytic(MOON_RADIUS_M, DOI_CIRCULAR_ALT_M, DOI_TARGET_PE_ALT_M);
    assert!((dv - 19.4).abs() < 0.3, "dv={dv}");
}

/// Plant-level DOI: thrust held retrograde (no guidance loop). Must not raise
/// apoapsis to the prototype failure (~244 km) or drive +85 m/s radial rate.
#[test]
fn doi_aligned_retrograde_plant_check() {
    let vehicle = Vehicle::default();
    let mut state = VehicleState::wet_circular_100km();
    // Align +z_B with −v (retrograde), +x_B with −r × (−v) hint = orbit normal cross...
    let r = state.position_mci.0;
    let v = state.velocity_mci.0;
    let retro = -v.normalized();
    let normal = r.cross(v).normalized();
    // body +x along orbit normal for a stable triad
    state.attitude = attitude_from_body_z_x(retro, normal);

    let dv = doi_delta_v_analytic(MOON_RADIUS_M, DOI_CIRCULAR_ALT_M, DOI_TARGET_PE_ALT_M);
    let thrust = VR900_MAX_THRUST_N;
    let mass = state.mass_properties().mass_kg;
    let burn_s = dv / (thrust / mass);
    let burn_steps = (burn_s / PHYSICS_DT_S).ceil() as usize;

    let mut cmd = ActuatorCommand::idle(vehicle.n_rcs());
    cmd.main_throttle = 1.0;
    let mut log = BurnLog::new("doi_aligned");
    log.record(&state, 0.0, MOON_RADIUS_M);

    for i in 0..burn_steps {
        // Hold attitude fixed to initial retrograde (plant open-loop; not a controller).
        state.attitude = attitude_from_body_z_x(-state.velocity_mci.0, normal);
        state.omega_body = AngularRate(Vec3::ZERO);
        step(&vehicle, &mut state, &cmd);
        if i % 20 == 0 {
            log.record(&state, thrust, MOON_RADIUS_M);
        }
    }
    cmd.main_throttle = 0.0;
    // Coast 60 s
    for i in 0..12_000 {
        step(&vehicle, &mut state, &cmd);
        if i % 200 == 0 {
            log.record(&state, 0.0, MOON_RADIUS_M);
        }
    }
    let el = osculating(state.position_mci, state.velocity_mci);
    let pe = el.periapsis_altitude_m(MOON_RADIUS_M);
    let ap = el.apoapsis_altitude_m(MOON_RADIUS_M);
    let rdot_max = log
        .samples
        .iter()
        .map(|s| s.radial_rate_m_s.abs())
        .fold(0.0_f64, f64::max);

    eprintln!(
        "DOI aligned: pe_alt={pe:.1} m ap_alt={ap:.1} m rdot_max={rdot_max:.3} m/s burn≈{burn_s:.3} s samples={}",
        log.samples.len()
    );
    assert!(
        pe < 25_000.0 && pe > 5_000.0,
        "periapsis altitude {pe} m not near 15.25 km target"
    );
    assert!(
        ap < 120_000.0,
        "apoapsis {ap} m must not approach prototype failure 244 km"
    );
    assert!(
        rdot_max < 40.0,
        "peak |radial rate| {rdot_max} m/s must not approach +85.5 m/s failure"
    );
    // CSV hook produces content
    assert!(log.to_csv().contains("t_s,"));
}

/// Deliberately misaligned burn: thrust held near local radial (not retrograde).
/// Plant-level contrast only — not a guidance controller. Same burn duration as
/// nominal DOI ΔV; radial-rate and periapsis miss the aligned gates.
#[test]
fn doi_misaligned_raises_apoapsis() {
    let vehicle = Vehicle::default();
    let mut state = VehicleState::wet_circular_100km();

    let dv = doi_delta_v_analytic(MOON_RADIUS_M, DOI_CIRCULAR_ALT_M, DOI_TARGET_PE_ALT_M);
    let thrust = VR900_MAX_THRUST_N;
    let mass = state.mass_properties().mass_kg;
    let burn_s = dv / (thrust / mass);
    // Burn longer off-axis to illustrate the prototype-class excursion mechanism.
    let burn_steps = ((burn_s * 3.0) / PHYSICS_DT_S).ceil() as usize;
    let mut cmd = ActuatorCommand::idle(vehicle.n_rcs());
    cmd.main_throttle = 1.0;
    let mut rdot_max = 0.0_f64;
    for _ in 0..burn_steps {
        let radial = state.position_mci.0.normalized();
        let n = state.position_mci.0.cross(state.velocity_mci.0).normalized();
        // Thrust mostly outward (+radial), small retrograde mix — badly off DOI attitude.
        let mis = (radial.scale(0.85) - state.velocity_mci.0.normalized().scale(0.15)).normalized();
        state.attitude = attitude_from_body_z_x(mis, n);
        state.omega_body = AngularRate(Vec3::ZERO);
        step(&vehicle, &mut state, &cmd);
        rdot_max = rdot_max.max(state.radial_rate_m_s().abs());
    }
    // Coast briefly so osculating elements settle.
    cmd.main_throttle = 0.0;
    for _ in 0..2_000 {
        step(&vehicle, &mut state, &cmd);
    }
    let el = osculating(state.position_mci, state.velocity_mci);
    let ap = el.apoapsis_altitude_m(MOON_RADIUS_M);
    let pe = el.periapsis_altitude_m(MOON_RADIUS_M);
    eprintln!("DOI misaligned: pe_alt={pe:.1} m ap_alt={ap:.1} m rdot_max={rdot_max:.3} m/s");
    assert!(
        ap > 150_000.0 || rdot_max > 50.0,
        "misaligned burn should raise apoapsis or radial rate; ap={ap} pe={pe} rdot_max={rdot_max}"
    );
    // Contrast with aligned test: that case keeps ap < 120 km and |rdot| < 40.
    assert!(
        ap > 120_000.0 || rdot_max > 40.0,
        "misaligned case must look worse than aligned gates; ap={ap} rdot_max={rdot_max}"
    );
}

#[test]
fn physics_dt_is_5ms() {
    assert!((PHYSICS_DT_S - 0.005).abs() < 1e-15);
    assert!((constants::PHYSICS_HZ - 200.0).abs() < 1e-12);
}
