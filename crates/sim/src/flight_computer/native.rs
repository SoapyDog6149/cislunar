//! Native Rust autopilot / RCAH backend evaluating craft-configured Situation rules.

use serde::{Deserialize, Serialize};

use crate::flight_computer::{FlightTelemetryFrame, SituationRule};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct NativeAutopilotState {
    pub loop_rate_hz: f64,
    pub guidance_mode: String,
    pub active_situation: String,
    pub ticks: u64,
}

impl Default for NativeAutopilotState {
    fn default() -> Self {
        Self {
            loop_rate_hz: 200.0,
            guidance_mode: "RCAH".to_owned(),
            active_situation: "ORBIT".to_owned(),
            ticks: 0,
        }
    }
}

impl NativeAutopilotState {
    pub fn evaluate_situations(rules: &[SituationRule], frame: &FlightTelemetryFrame) -> String {
        for r in rules {
            if frame.crashed && r.match_phase.eq_ignore_ascii_case("crashed") {
                return r.label.clone();
            }
            if r.match_phase.eq_ignore_ascii_case("any") || r.match_phase.eq_ignore_ascii_case(&frame.phase_tag) {
                let alt_ok = r.max_hat_m.map_or(true, |m| frame.hat_m <= m)
                    && r.min_hat_m.map_or(true, |m| frame.hat_m >= m);
                let thr_ok = r.min_throttle.map_or(true, |t| frame.throttle >= t);
                let v_ok = r.max_abs_vs_mps.map_or(true, |v| frame.v_vert_mps.abs() <= v);
                if alt_ok && thr_ok && v_ok {
                    return r.label.clone();
                }
            }
        }
        if frame.crashed {
            "DESTROYED".to_owned()
        } else {
            frame.phase_tag.to_uppercase()
        }
    }

    pub fn step(&mut self, rules: &[SituationRule], frame: &FlightTelemetryFrame) {
        self.ticks = self.ticks.saturating_add(1);
        self.active_situation = Self::evaluate_situations(rules, frame);
        self.guidance_mode = if frame.throttle > 0.01 {
            "POWERED".to_owned()
        } else if frame.hat_m < 1.0 && frame.v_vert_mps.abs() < 0.2 {
            "SAFE-IDLE".to_owned()
        } else {
            "RCAH".to_owned()
        };
    }
}
