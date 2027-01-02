//! Phase 14b Stage 4: Apollo CM Entry Bank Guidance & Parachute Recovery Sequence.
//!
//! Zero-alloc state machine covering:
//! - 12× CM RCS bank-angle modulation (`bank_cmd_rad`) regulating lift vector during lunar-return
//!   entry (`γ_EI ∈ [-7.5°, -5.0°]`, nominal peak `~6–7 g`)
//! - Pyro forward apex-cover jettison (`alt <= 7,600 m` & `M < 0.7`, real IMU pyroshock spike + debris)
//! - `2×` mortar drogue chutes (`alt <= 7,300 m`)
//! - `3×` reefed/disreefed main ring-sail chutes (`alt <= 3,050 m`, `~8–10 m/s` splashdown)

use serde::{Deserialize, Serialize};

use crate::constants::G0_M_S2;
use crate::earth_env::{AtmoSample, DebrisPool};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum RecoveryStage {
    BallisticOrLiftingEntry,
    ApexCoverJettisoned,
    DroguesDeployed,
    MainsReefed,
    MainsFull,
    Splashdown,
}

impl RecoveryStage {
    pub const fn label(self) -> &'static str {
        match self {
            RecoveryStage::BallisticOrLiftingEntry => "ENTRY",
            RecoveryStage::ApexCoverJettisoned => "APEX SEP",
            RecoveryStage::DroguesDeployed => "2x DROGUE",
            RecoveryStage::MainsReefed => "3x MAIN (REEF)",
            RecoveryStage::MainsFull => "3x MAIN (FULL)",
            RecoveryStage::Splashdown => "SPLASHDOWN",
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct EntryRecoveryState {
    pub stage: RecoveryStage,
    pub apex_cover_jettisoned: bool,
    pub apex_cover_sep_t_s: f64,
    pub pyroshock_g: f64,
    pub drogue_deployed: bool,
    pub mains_deployed: bool,
    pub mains_timer_s: f64,
    pub bank_cmd_rad: f64,
    pub bank_angle_rad: f64,
    pub rcs_bank_torque_nm: f64,
    pub chute_cd_s_m2: f64,
    pub peak_g_load: f64,
    pub peak_snatch_g: f64,
    pub pendulum_tilt_rad: f64,
    pub pendulum_rate_rad_s: f64,
}

impl Default for EntryRecoveryState {
    fn default() -> Self {
        Self::new()
    }
}

impl EntryRecoveryState {
    pub const fn new() -> Self {
        Self {
            stage: RecoveryStage::BallisticOrLiftingEntry,
            apex_cover_jettisoned: false,
            apex_cover_sep_t_s: 0.0,
            pyroshock_g: 0.0,
            drogue_deployed: false,
            mains_deployed: false,
            mains_timer_s: 0.0,
            bank_cmd_rad: 0.0,
            bank_angle_rad: 0.0,
            rcs_bank_torque_nm: 0.0,
            chute_cd_s_m2: 0.0,
            peak_g_load: 0.0,
            peak_snatch_g: 0.0,
            pendulum_tilt_rad: 0.0,
            pendulum_rate_rad_s: 0.0,
        }
    }
}

/// Step Apollo CM bank-angle guidance + pyro apex sep + 2× drogue + 3× reefed/full main chutes.
/// Returns `(extra_drag_n, bank_lift_cos)` and optionally spawns the jettisoned apex cover in `debris`.
#[allow(clippy::too_many_arguments)]
pub fn step_entry_recovery(
    st: &mut EntryRecoveryState,
    atmo: &AtmoSample,
    flight_path_angle_rad: f64,
    accel_g_inst: f64,
    mass_kg: f64,
    pos_eci_m: [f64; 3],
    vel_eci_mps: [f64; 3],
    debris: &mut DebrisPool,
    t_s: f64,
    dt_s: f64,
) -> (f64, f64) {
    st.peak_g_load = st.peak_g_load.max(accel_g_inst);
    // Decay pyroshock IMU transient rapidly (tau ~0.06 s)
    st.pyroshock_g *= (-dt_s / 0.06).exp();

    // 1. Bank-angle lift modulation (12× 411 N CM RCS roll/bank authority)
    let target_g = 4.2;
    let fpa_deg = flight_path_angle_rad.to_degrees();
    let bank_cmd_deg: f64 = if !st.drogue_deployed {
        if accel_g_inst > 6.2 {
            0.0 // lift full up to arrest g-load
        } else if fpa_deg > -1.0 && atmo.alt_m < 68_000.0 && atmo.mach > 12.0 {
            135.0 // roll lift down to prevent skip-out on shallow lunar return
        } else if accel_g_inst < target_g && atmo.alt_m < 60_000.0 && atmo.mach > 8.0 {
            65.0
        } else {
            25.0
        }
    } else {
        0.0
    };
    st.bank_cmd_rad = bank_cmd_deg.to_radians();
    let max_roll_rate = 0.35; // ~20 deg/s via 12x 411 N CM RCS
    let bank_err = st.bank_cmd_rad - st.bank_angle_rad;
    let max_step = max_roll_rate * dt_s;
    st.bank_angle_rad += bank_err.clamp(-max_step, max_step);
    st.rcs_bank_torque_nm = (bank_err * 900.0).clamp(-1_600.0, 1_600.0);

    // 2. Pyro Forward Apex-Cover Jettison (alt <= 7,600 m & M < 0.75)
    if !st.apex_cover_jettisoned && atmo.alt_m <= 7_600.0 && atmo.mach < 0.75 {
        st.apex_cover_jettisoned = true;
        st.apex_cover_sep_t_s = t_s;
        st.pyroshock_g = 18.5; // real mortar/pyro ring shock transient
        st.stage = RecoveryStage::ApexCoverJettisoned;
        // Spawn apex cover debris fragment (260.68 kg forward heatshield)
        let sep_vel = [vel_eci_mps[0] + 4.0, vel_eci_mps[1] + 2.0, vel_eci_mps[2] + 6.0];
        debris.spawn(101, pos_eci_m, sep_vel, 260.68, 0.95, 1.15, 340.0, 240.0, false);
    }

    // 3. 2× Mortar Drogue Chutes (alt <= 7,300 m, ~16.5 ft dia each -> C_D*S ≈ 36 m² total)
    if st.apex_cover_jettisoned && !st.drogue_deployed && atmo.alt_m <= 7_300.0 {
        st.drogue_deployed = true;
        st.stage = RecoveryStage::DroguesDeployed;
        st.pyroshock_g = st.pyroshock_g.max(8.0);
    }

    // 4. 3× Main Ring-Sail Chutes (alt <= 3,050 m: reefed 10% for 6 s -> full 100%, 3× 25.4 m dia)
    if st.drogue_deployed && !st.mains_deployed && atmo.alt_m <= 3_050.0 {
        st.mains_deployed = true;
        st.mains_timer_s = 0.0;
        st.stage = RecoveryStage::MainsReefed;
    }

    let mut target_cd_s = 0.0;
    if st.mains_deployed {
        st.mains_timer_s += dt_s;
        // Total 3× main ring-sail C_D*S ≈ 1,180 m² -> terminal descent ≈ 8.5–9.5 m/s for 5,560 kg CM
        if st.mains_timer_s < 6.0 {
            let inflate = (st.mains_timer_s / 1.5).clamp(0.0, 1.0);
            target_cd_s = 36.0 + (140.0 - 36.0) * inflate;
            st.stage = RecoveryStage::MainsReefed;
        } else {
            let disreef = ((st.mains_timer_s - 6.0) / 2.5).clamp(0.0, 1.0);
            target_cd_s = 140.0 + (1_180.0 - 140.0) * disreef;
            st.stage = RecoveryStage::MainsFull;
        }
        // Simple damped pendulum swing under risers
        let omega_p = 0.48_f64;
        let accel_p = -omega_p * omega_p * st.pendulum_tilt_rad - 0.35 * st.pendulum_rate_rad_s;
        st.pendulum_rate_rad_s += accel_p * dt_s;
        st.pendulum_tilt_rad += st.pendulum_rate_rad_s * dt_s;
    } else if st.drogue_deployed {
        target_cd_s = 36.0;
    }

    // Smooth chute inflation lag to prevent numerical snatch spikes
    st.chute_cd_s_m2 += (target_cd_s - st.chute_cd_s_m2) * (dt_s * 3.5).min(1.0);
    let drag_n = atmo.q_dyn_pa * st.chute_cd_s_m2;
    let snatch_g = drag_n / (mass_kg.max(100.0) * G0_M_S2);
    if st.drogue_deployed || st.mains_deployed {
        st.peak_snatch_g = st.peak_snatch_g.max(snatch_g);
    }

    (drag_n, st.bank_angle_rad.cos())
}
