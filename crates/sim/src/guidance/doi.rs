//! Closed-loop DOI burn: RCS/TVC hold retrograde, cutoff at periapsis gate.

use crate::attitude_ctrl::{
    command_from_mode, AttitudeCommand, AttitudeGains, ManualCommand, PilotMode,
};
use crate::config::GateConditions;
use crate::constants::{
    DOI_CIRCULAR_ALT_M, DOI_TARGET_PE_ALT_M, MOON_RADIUS_M, PHYSICS_DT_S, VR900_MAX_THRUST_N,
};
use crate::dynamics::{step, ActuatorCommand, Vehicle, VehicleState};
use crate::gravity::GravityModel;
use crate::log::BurnLog;
use crate::orbit::{doi_delta_v_analytic, osculating};
use crate::servo::ActuatorLagState;

#[derive(Clone, Debug)]
pub struct DoiBurnResult {
    pub pe_alt_m: f64,
    pub ap_alt_m: f64,
    pub rdot_max_m_s: f64,
    pub burn_time_s: f64,
    pub prop_used_kg: f64,
    pub log: BurnLog,
}

/// Closed-loop DOI from a wet 100×100 km circular state.
///
/// Attitude loop tracks retrograde (`+z_B = −v̂`) with RCS (+ optional TVC assist).
/// Main engine at full throttle until osculating periapsis ≤ gate (default 15.25 km),
/// with a time cap of ~3× the analytic burn so a stuck controller cannot run forever.
pub fn run_doi_closed_loop(
    vehicle: &Vehicle,
    gravity: &GravityModel,
    gates: &GateConditions,
    actuator_lag: bool,
    use_tvc_assist: bool,
) -> DoiBurnResult {
    let mut state = VehicleState::wet_circular_100km();
    // Seed near retrograde so the controller is not asked for a 180° slew under thrust.
    let att = AttitudeCommand::retrograde_from_state(&state);
    state.attitude = att.as_quaternion();

    let mut lag = ActuatorLagState::new(vehicle.n_rcs());
    let gains = AttitudeGains::default();
    let manual = ManualCommand::default();

    let dv = doi_delta_v_analytic(MOON_RADIUS_M, DOI_CIRCULAR_ALT_M, DOI_TARGET_PE_ALT_M);
    let mass = state.mass_properties().mass_kg;
    let t_analytic = dv / (VR900_MAX_THRUST_N / mass);
    let max_burn_s = (3.0 * t_analytic).max(30.0);
    let max_steps = (max_burn_s / PHYSICS_DT_S).ceil() as usize;

    let prop0 = state.main_prop_kg;
    let mut log = BurnLog::new("doi_closed_loop");
    log.record(&state, 0.0, MOON_RADIUS_M);
    let mut rdot_max = 0.0_f64;
    let mut burned_s = 0.0;

    for i in 0..max_steps {
        let att_cmd = AttitudeCommand::retrograde_from_state(&state);
        let cmd_raw = command_from_mode(
            PilotMode::AutoPvg,
            &state,
            &vehicle.rcs,
            Some(att_cmd),
            &manual,
            gains,
            1.0,
            use_tvc_assist,
        );
        let (gimbal, rcs) =
            lag.step(cmd_raw.gimbal, &cmd_raw.rcs_throttle, vehicle.dt_s, actuator_lag);
        let cmd = ActuatorCommand {
            main_throttle: cmd_raw.main_throttle,
            gimbal,
            rcs_throttle: rcs,
        };
        step(vehicle, &mut state, &cmd, gravity);
        burned_s = state.t_s;
        rdot_max = rdot_max.max(state.radial_rate_m_s().abs());
        if i % 20 == 0 {
            log.record(&state, VR900_MAX_THRUST_N, MOON_RADIUS_M);
        }
        let el = osculating(state.position_mci, state.velocity_mci);
        let pe = el.periapsis_altitude_m(MOON_RADIUS_M);
        if pe <= gates.doi_periapsis_alt_m {
            break;
        }
    }

    // Coast 60 s with rate damp / idle main
    let coast_steps = (60.0 / PHYSICS_DT_S) as usize;
    for i in 0..coast_steps {
        let cmd_raw = command_from_mode(
            PilotMode::Sas,
            &state,
            &vehicle.rcs,
            None,
            &manual,
            gains,
            0.0,
            false,
        );
        let (gimbal, rcs) =
            lag.step(cmd_raw.gimbal, &cmd_raw.rcs_throttle, vehicle.dt_s, actuator_lag);
        let cmd = ActuatorCommand {
            main_throttle: 0.0,
            gimbal,
            rcs_throttle: rcs,
        };
        step(vehicle, &mut state, &cmd, gravity);
        rdot_max = rdot_max.max(state.radial_rate_m_s().abs());
        if i % 200 == 0 {
            log.record(&state, 0.0, MOON_RADIUS_M);
        }
    }

    let el = osculating(state.position_mci, state.velocity_mci);
    DoiBurnResult {
        pe_alt_m: el.periapsis_altitude_m(MOON_RADIUS_M),
        ap_alt_m: el.apoapsis_altitude_m(MOON_RADIUS_M),
        rdot_max_m_s: rdot_max,
        burn_time_s: burned_s,
        prop_used_kg: prop0 - state.main_prop_kg,
        log,
    }
}
