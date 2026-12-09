//! Actuator lag models (TVC servo 45 ms, simple RCS lag).
//!
//! Enabled by `AssumptionToggles::actuator_lag`. When off, commands pass through.

use crate::actuators::GimbalAngles;
use crate::constants::{PHYSICS_DT_S, TVC_GIMBAL_LIMIT_RAD, TVC_SERVO_TIME_CONSTANT_S};

/// First-order lag state for TVC gimbals and per-thruster RCS.
#[derive(Clone, Debug)]
pub struct ActuatorLagState {
    pub gimbal: GimbalAngles,
    pub rcs: Vec<f64>,
    /// RCS first-order time constant (s). **ASSUMED** 20 ms — handoff names RCS
    /// lag as a toggle but does not give a number. TVC uses the handoff 45 ms.
    pub rcs_tau_s: f64,
}

impl ActuatorLagState {
    pub const ASSUMED_RCS_TAU_S: f64 = 0.020;

    pub fn new(n_rcs: usize) -> Self {
        Self {
            gimbal: GimbalAngles::default(),
            rcs: vec![0.0; n_rcs],
            rcs_tau_s: Self::ASSUMED_RCS_TAU_S,
        }
    }

    /// Advance filters toward `cmd_gimbal` / `cmd_rcs` over `dt`.
    pub fn step(
        &mut self,
        cmd_gimbal: GimbalAngles,
        cmd_rcs: &[f64],
        dt: f64,
        enabled: bool,
    ) -> (GimbalAngles, Vec<f64>) {
        assert_eq!(self.rcs.len(), cmd_rcs.len());
        if !enabled {
            self.gimbal = clamp_gimbal(cmd_gimbal);
            for (s, &c) in self.rcs.iter_mut().zip(cmd_rcs) {
                *s = c.clamp(0.0, 1.0);
            }
            return (self.gimbal, self.rcs.clone());
        }
        let a_tvc = 1.0 - (-dt / TVC_SERVO_TIME_CONSTANT_S).exp();
        self.gimbal.delta_p_rad += a_tvc * (cmd_gimbal.delta_p_rad - self.gimbal.delta_p_rad);
        self.gimbal.delta_y_rad += a_tvc * (cmd_gimbal.delta_y_rad - self.gimbal.delta_y_rad);
        self.gimbal = clamp_gimbal(self.gimbal);

        let a_rcs = 1.0 - (-dt / self.rcs_tau_s).exp();
        for (s, &c) in self.rcs.iter_mut().zip(cmd_rcs) {
            *s += a_rcs * (c.clamp(0.0, 1.0) - *s);
        }
        (self.gimbal, self.rcs.clone())
    }
}

fn clamp_gimbal(g: GimbalAngles) -> GimbalAngles {
    GimbalAngles {
        delta_p_rad: g.delta_p_rad.clamp(-TVC_GIMBAL_LIMIT_RAD, TVC_GIMBAL_LIMIT_RAD),
        delta_y_rad: g.delta_y_rad.clamp(-TVC_GIMBAL_LIMIT_RAD, TVC_GIMBAL_LIMIT_RAD),
    }
}

/// Discrete α for the TVC servo at the physics step (diagnostic).
pub fn tvc_step_alpha() -> f64 {
    1.0 - (-PHYSICS_DT_S / TVC_SERVO_TIME_CONSTANT_S).exp()
}
