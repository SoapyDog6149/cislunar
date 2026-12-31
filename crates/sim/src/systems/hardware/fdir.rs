//! Per-craft declarative Fault Detection, Isolation & Recovery (FDIR) engine (`fdir.toml`).
//!
//! Compiles into flat SoA vectors at craft-load time and runs at 200 Hz inside
//! `HardwareGraphState::step()` with **zero heap allocations**.

use serde::{Deserialize, Serialize};

use super::buses::{BusesSoa, CanBusState, ConnectorsSoa};
use super::faults::{HardwareAnomalyCode, HardwareAnomalyQueue};
use super::power_timing::PowerTimingSoa;
use super::schema::{FdirAction, FdirCondition, FdirFile, FdirSeverity};
use super::valves_fluid::ValvesFluidSoa;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct FdirTriggerEvent {
    pub rule_idx: u16,
    pub severity: FdirSeverity,
    pub action: FdirAction,
}

impl Default for FdirTriggerEvent {
    fn default() -> Self {
        Self {
            rule_idx: 0,
            severity: FdirSeverity::Info,
            action: FdirAction::CanAutoRecover,
        }
    }
}

/// Fixed-size zero-allocation queue for FDIR actions fired in the current step.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct FdirEventQueue {
    pub entries: [FdirTriggerEvent; 16],
    pub len: u8,
}

impl Default for FdirEventQueue {
    fn default() -> Self {
        Self {
            entries: [FdirTriggerEvent::default(); 16],
            len: 0,
        }
    }
}

impl FdirEventQueue {
    #[inline]
    pub fn push(&mut self, rule_idx: u16, severity: FdirSeverity, action: FdirAction) {
        let n = self.len as usize;
        if n < self.entries.len() {
            self.entries[n] = FdirTriggerEvent {
                rule_idx,
                severity,
                action,
            };
            self.len += 1;
        }
    }

    #[inline]
    pub fn clear(&mut self) {
        self.len = 0;
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct FdirSoa {
    pub ids: Vec<String>,
    pub names: Vec<String>,
    pub enabled: Vec<bool>,
    pub armed: Vec<bool>,
    pub inhibited: Vec<bool>,
    pub severity: Vec<FdirSeverity>,
    pub debounce_s: Vec<f64>,
    pub cooldown_s: Vec<f64>,
    pub condition: Vec<FdirCondition>,
    pub target_idx: Vec<i16>,
    pub threshold: Vec<f64>,
    pub action: Vec<FdirAction>,
    pub action_target_idx: Vec<i16>,

    // Live runtime state
    pub debounce_accum_s: Vec<f64>,
    pub cooldown_rem_s: Vec<f64>,
    pub condition_active: Vec<bool>,
    pub trip_count: Vec<u32>,
    pub fcc_failover_active: bool,
    pub bus_tie_shed_active: bool,
    pub event_queue: FdirEventQueue,
}

impl FdirSoa {
    pub fn compile(
        file: &FdirFile,
        buses: &BusesSoa,
        connectors: &ConnectorsSoa,
        power: &PowerTimingSoa,
        valves: &ValvesFluidSoa,
    ) -> Self {
        let mut s = Self::default();
        let find_in = |list: &[String], id: &str| -> i16 {
            if id.is_empty() || id == "*" {
                -1
            } else {
                list.iter().position(|x| x == id).map(|i| i as i16).unwrap_or(-1)
            }
        };

        for r in &file.rules {
            let t_idx = match r.condition {
                FdirCondition::CanBusOff | FdirCondition::I2cStuckSda => {
                    find_in(&buses.ids, &r.target_id)
                }
                FdirCondition::SelHighCurrent | FdirCondition::BusVoltageDroop => {
                    find_in(&power.rail_ids, &r.target_id)
                }
                FdirCondition::WatchdogTimeout => find_in(&power.sup_ids, &r.target_id),
                FdirCondition::RcsValveStuckOpen | FdirCondition::MicroswitchMismatch => {
                    find_in(&valves.valve_ids, &r.target_id)
                }
                FdirCondition::OverTemp => find_in(&power.rail_ids, &r.target_id),
                FdirCondition::ConnectorFretting => find_in(&connectors.ids, &r.target_id),
            };
            let act_id = if r.action_target_id.is_empty() {
                r.target_id.as_str()
            } else {
                r.action_target_id.as_str()
            };
            let a_idx = match r.action {
                FdirAction::CanAutoRecover | FdirAction::I2cNineClockClear => {
                    find_in(&buses.ids, act_id)
                }
                FdirAction::PowerCycleBranch => find_in(&power.rail_ids, act_id),
                FdirAction::BusTieLoadShed | FdirAction::CutSspc => find_in(&power.sspc_ids, act_id),
                FdirAction::FccFailover => -1,
                FdirAction::IsolateValve => find_in(&valves.valve_ids, act_id),
            };

            s.ids.push(r.id.clone());
            s.names.push(if r.name.is_empty() { r.id.clone() } else { r.name.clone() });
            s.enabled.push(r.enabled);
            s.armed.push(r.armed);
            s.inhibited.push(r.inhibited);
            s.severity.push(r.severity);
            s.debounce_s.push(r.debounce_s.max(0.0));
            s.cooldown_s.push(r.cooldown_s.max(0.05));
            s.condition.push(r.condition);
            s.target_idx.push(t_idx);
            s.threshold.push(r.threshold);
            s.action.push(r.action);
            s.action_target_idx.push(a_idx);

            s.debounce_accum_s.push(0.0);
            s.cooldown_rem_s.push(0.0);
            s.condition_active.push(false);
            s.trip_count.push(0);
        }

        s
    }

    /// Evaluate all FDIR rules at 200 Hz and execute recovery actions. Zero heap allocations.
    #[allow(clippy::too_many_arguments)]
    pub fn step_200hz(
        &mut self,
        dt_s: f64,
        main_bus_v: f64,
        buses: &mut BusesSoa,
        connectors: &ConnectorsSoa,
        power: &mut PowerTimingSoa,
        valves: &mut ValvesFluidSoa,
        anomalies: &mut HardwareAnomalyQueue,
    ) {
        self.event_queue.clear();
        if dt_s <= 0.0 {
            return;
        }

        for i in 0..self.ids.len() {
            if self.cooldown_rem_s[i] > 0.0 {
                self.cooldown_rem_s[i] = (self.cooldown_rem_s[i] - dt_s).max(0.0);
            }
            if !self.enabled[i] || !self.armed[i] || self.inhibited[i] {
                self.debounce_accum_s[i] = 0.0;
                self.condition_active[i] = false;
                continue;
            }

            let t_idx = self.target_idx[i];
            let thresh = self.threshold[i];
            let cond_met = match self.condition[i] {
                FdirCondition::CanBusOff => {
                    if t_idx >= 0 && (t_idx as usize) < buses.can_state.len() {
                        buses.can_state[t_idx as usize] == CanBusState::BusOff
                    } else {
                        buses.can_state.iter().any(|&st| st == CanBusState::BusOff)
                    }
                }
                FdirCondition::I2cStuckSda => {
                    if t_idx >= 0 && (t_idx as usize) < buses.i2c_sda_stuck.len() {
                        buses.i2c_sda_stuck[t_idx as usize]
                    } else {
                        buses.i2c_sda_stuck.iter().any(|&v| v)
                    }
                }
                FdirCondition::SelHighCurrent => {
                    if t_idx >= 0 && (t_idx as usize) < power.rail_sel_latched.len() {
                        power.rail_sel_latched[t_idx as usize]
                            || (thresh > 0.0 && power.rail_i_out_a[t_idx as usize] >= thresh)
                    } else {
                        power.rail_sel_latched.iter().any(|&v| v)
                    }
                }
                FdirCondition::BusVoltageDroop => {
                    let lim = if thresh > 0.0 { thresh } else { 22.0 };
                    main_bus_v < lim
                }
                FdirCondition::WatchdogTimeout => {
                    if t_idx >= 0 && (t_idx as usize) < power.sup_reset_asserted.len() {
                        power.sup_reset_asserted[t_idx as usize]
                    } else {
                        power.sup_reset_asserted.iter().any(|&v| v)
                    }
                }
                FdirCondition::RcsValveStuckOpen => {
                    if t_idx >= 0 && (t_idx as usize) < valves.valve_pintle_pos.len() {
                        let vi = t_idx as usize;
                        valves.valve_pintle_pos[vi] > 0.5 && valves.valve_cmd_open[vi] < 0.5
                    } else {
                        false
                    }
                }
                FdirCondition::OverTemp => {
                    let lim = if thresh > 0.0 { thresh } else { 375.0 };
                    if t_idx >= 0 && (t_idx as usize) < power.rail_temp_k.len() {
                        power.rail_temp_k[t_idx as usize] >= lim
                    } else {
                        power.rail_temp_k.iter().any(|&t| t >= lim)
                    }
                }
                FdirCondition::MicroswitchMismatch => {
                    if t_idx >= 0 && (t_idx as usize) < valves.valve_mismatch_active.len() {
                        valves.valve_mismatch_active[t_idx as usize]
                    } else {
                        valves.valve_mismatch_active.iter().any(|&v| v)
                    }
                }
                FdirCondition::ConnectorFretting => {
                    if t_idx >= 0 && (t_idx as usize) < connectors.intermittent_open.len() {
                        connectors.intermittent_open[t_idx as usize]
                    } else {
                        connectors.intermittent_open.iter().any(|&v| v)
                    }
                }
            };

            self.condition_active[i] = cond_met;
            if cond_met {
                self.debounce_accum_s[i] += dt_s;
                if self.debounce_accum_s[i] >= self.debounce_s[i] && self.cooldown_rem_s[i] <= 0.0 {
                    // Execute FDIR recovery action
                    let a_idx = self.action_target_idx[i];
                    match self.action[i] {
                        FdirAction::CanAutoRecover => {
                            if a_idx >= 0 {
                                buses.trigger_can_bus_off_recovery(a_idx as usize);
                            } else {
                                for bi in 0..buses.ids.len() {
                                    if buses.can_state[bi] == CanBusState::BusOff {
                                        buses.trigger_can_bus_off_recovery(bi);
                                    }
                                }
                            }
                        }
                        FdirAction::I2cNineClockClear => {
                            if a_idx >= 0 {
                                buses.trigger_i2c_nine_clock_recovery(a_idx as usize);
                            } else {
                                for bi in 0..buses.ids.len() {
                                    if buses.i2c_sda_stuck[bi] {
                                        buses.trigger_i2c_nine_clock_recovery(bi);
                                    }
                                }
                            }
                        }
                        FdirAction::PowerCycleBranch => {
                            if a_idx >= 0 {
                                power.power_cycle_rail(a_idx as usize, 0.05);
                            } else {
                                for ri in 0..power.rail_ids.len() {
                                    if power.rail_sel_latched[ri] {
                                        power.power_cycle_rail(ri, 0.05);
                                    }
                                }
                            }
                        }
                        FdirAction::BusTieLoadShed => {
                            self.bus_tie_shed_active = true;
                            if a_idx >= 0 && (a_idx as usize) < power.sspc_cmd_closed.len() {
                                power.sspc_cmd_closed[a_idx as usize] = false;
                            }
                        }
                        FdirAction::FccFailover => {
                            self.fcc_failover_active = true;
                        }
                        FdirAction::IsolateValve => {
                            if a_idx >= 0 && (a_idx as usize) < valves.valve_cmd_open.len() {
                                valves.valve_cmd_open[a_idx as usize] = 0.0;
                            }
                        }
                        FdirAction::CutSspc => {
                            if a_idx >= 0 && (a_idx as usize) < power.sspc_cmd_closed.len() {
                                power.sspc_cmd_closed[a_idx as usize] = false;
                            }
                        }
                    }

                    self.trip_count[i] = self.trip_count[i].saturating_add(1);
                    self.debounce_accum_s[i] = 0.0;
                    self.cooldown_rem_s[i] = self.cooldown_s[i];
                    self.event_queue.push(i as u16, self.severity[i], self.action[i]);
                    anomalies.push(HardwareAnomalyCode::FdirTriggered, i as u16);
                }
            } else {
                self.debounce_accum_s[i] = 0.0;
            }
        }
    }
}
