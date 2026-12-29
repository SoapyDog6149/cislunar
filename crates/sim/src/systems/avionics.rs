//! Avionics redundancy (dual FCC-A/B with CPU load & watchdog recovery), voltage-coupled
//! actuator slew limits, optional per-craft reaction wheels, deployable mechanisms,
//! and SPE/micrometeoroid environmental event hooks.

use serde::{Deserialize, Serialize};

use crate::craft::{AvionicsDef, DeployableDef, ReactionWheelDef};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FccStringState {
    pub id: String,
    pub powered: bool,
    pub healthy: bool,
    pub active_master: bool,
    pub cpu_load_pct: f64,
    pub watchdog_reboot_timer_s: f64,
    pub seu_count: u32,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ReactionWheelState {
    pub id: String,
    pub hardpoint_id: String,
    pub axis_body: [f64; 3],
    pub max_torque_nm: f64,
    pub max_momentum_nms: f64,
    pub momentum_nms: f64,
    pub commanded_torque_nm: f64,
    pub power_idle_w: f64,
    pub power_max_w: f64,
    pub power_w: f64,
    pub bearing_wear: f64,
    pub saturated: bool,
    pub healthy: bool,
}

impl ReactionWheelState {
    pub fn from_def(d: &ReactionWheelDef) -> Self {
        let a = d.axis_body;
        let n = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt().max(1e-9);
        Self {
            id: d.id.clone(),
            hardpoint_id: d.hardpoint_id.clone(),
            axis_body: [a[0] / n, a[1] / n, a[2] / n],
            max_torque_nm: d.max_torque_nm.max(0.0),
            max_momentum_nms: d.max_momentum_nms.max(0.01),
            momentum_nms: 0.0,
            commanded_torque_nm: 0.0,
            power_idle_w: d.power_idle_w.max(0.0),
            power_max_w: d.power_max_w.max(d.power_idle_w.max(0.0)),
            power_w: d.power_idle_w.max(0.0),
            bearing_wear: 0.0,
            saturated: false,
            healthy: true,
        }
    }

    pub fn saturation_frac(&self) -> f64 {
        (self.momentum_nms.abs() / self.max_momentum_nms.max(1e-6)).clamp(0.0, 1.0)
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DeployableState {
    pub id: String,
    pub name: String,
    pub hardpoint_id: String,
    pub deployed: bool,
    pub deploy_progress: f64,
    pub deploying: bool,
    pub deploy_time_s: f64,
    pub motor_power_w: f64,
    pub active_power_w: f64,
    pub stuck: bool,
}

impl DeployableState {
    pub fn from_def(d: &DeployableDef) -> Self {
        Self {
            id: d.id.clone(),
            name: d.name.clone(),
            hardpoint_id: d.hardpoint_id.clone(),
            deployed: d.initially_deployed,
            deploy_progress: if d.initially_deployed { 1.0 } else { 0.0 },
            deploying: false,
            deploy_time_s: d.deploy_time_s.max(0.5),
            motor_power_w: d.motor_power_w.max(0.0),
            active_power_w: 0.0,
            stuck: false,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PyroChannel {
    pub id: String,
    pub label: String,
    pub fired: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PyroOrdnanceBus {
    pub armed: bool,
    pub capacitor_charge_pct: f64,
    pub channels: Vec<PyroChannel>,
}

impl Default for PyroOrdnanceBus {
    fn default() -> Self {
        Self {
            armed: false,
            capacitor_charge_pct: 100.0,
            channels: vec![
                PyroChannel { id: "pyro_leg_release".into(), label: "Landing Leg Pin Puller".into(), fired: true },
                PyroChannel { id: "pyro_he_iso".into(), label: "COPV He Pyro Valve".into(), fired: false },
                PyroChannel { id: "pyro_hga_release".into(), label: "HGA Frangibolt".into(), fired: true },
                PyroChannel { id: "pyro_sep_ring".into(), label: "Stage Sep Ring".into(), fired: true },
            ],
        }
    }
}

impl PyroOrdnanceBus {
    pub fn fire_channel(&mut self, id: &str) -> bool {
        if !self.armed || self.capacitor_charge_pct < 60.0 {
            return false;
        }
        if let Some(ch) = self.channels.iter_mut().find(|c| c.id == id) {
            if !ch.fired {
                ch.fired = true;
                self.capacitor_charge_pct = (self.capacitor_charge_pct - 45.0).max(0.0);
                return true;
            }
        }
        false
    }

    pub fn remaining_count(&self) -> usize {
        self.channels.iter().filter(|c| !c.fired).count()
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AvionicsState {
    pub fcc_strings: Vec<FccStringState>,
    pub base_power_w: f64,
    pub actuator_slew_scale: f64,
    pub actuator_brownout: bool,
    pub reaction_wheels: Vec<ReactionWheelState>,
    pub rw_power_w: f64,
    pub deployables: Vec<DeployableState>,
    pub deployable_power_w: f64,
    pub spe_dose_rad: f64,
    pub micrometeoroid_hits: u32,
    #[serde(default)]
    pub pyro_bus: PyroOrdnanceBus,
}

impl Default for AvionicsState {
    fn default() -> Self {
        Self {
            fcc_strings: vec![
                FccStringState {
                    id: "FCC-A".into(),
                    powered: true,
                    healthy: true,
                    active_master: true,
                    cpu_load_pct: 34.0,
                    watchdog_reboot_timer_s: 0.0,
                    seu_count: 0,
                },
                FccStringState {
                    id: "FCC-B".into(),
                    powered: true,
                    healthy: true,
                    active_master: false,
                    cpu_load_pct: 18.0,
                    watchdog_reboot_timer_s: 0.0,
                    seu_count: 0,
                },
            ],
            base_power_w: 80.0,
            actuator_slew_scale: 1.0,
            actuator_brownout: false,
            reaction_wheels: Vec::new(),
            rw_power_w: 0.0,
            deployables: Vec::new(),
            deployable_power_w: 0.0,
            spe_dose_rad: 0.0,
            micrometeoroid_hits: 0,
            pyro_bus: PyroOrdnanceBus::default(),
        }
    }
}

impl AvionicsState {
    pub fn from_defs(
        av: &AvionicsDef,
        rws: &[ReactionWheelDef],
        deps: &[DeployableDef],
    ) -> Self {
        let count = av.fcc_strings.max(1) as usize;
        let labels = ["FCC-A", "FCC-B", "FCC-C", "FCC-D"];
        let fcc_strings = (0..count)
            .map(|i| FccStringState {
                id: labels.get(i).copied().unwrap_or("FCC").to_owned(),
                powered: true,
                healthy: true,
                active_master: i == 0,
                cpu_load_pct: if i == 0 { 34.0 } else { 18.0 },
                watchdog_reboot_timer_s: 0.0,
                seu_count: 0,
            })
            .collect();
        Self {
            fcc_strings,
            base_power_w: av.base_power_w.max(5.0),
            actuator_slew_scale: 1.0,
            actuator_brownout: false,
            reaction_wheels: rws.iter().map(ReactionWheelState::from_def).collect(),
            rw_power_w: 0.0,
            deployables: deps.iter().map(DeployableState::from_def).collect(),
            deployable_power_w: 0.0,
            spe_dose_rad: 0.0,
            micrometeoroid_hits: 0,
            pyro_bus: PyroOrdnanceBus::default(),
        }
    }

    /// Bus-voltage-coupled actuator slew scale (nominal >= 26.0 V -> 1.0, sags down to 0.25 at 22 V).
    pub fn update_voltage_coupling(&mut self, bus_voltage_v: f64, bus_blackout: bool) {
        if bus_blackout {
            self.actuator_slew_scale = 0.0;
            self.actuator_brownout = true;
            return;
        }
        let frac = ((bus_voltage_v - 21.5) / 4.5).clamp(0.25, 1.0);
        self.actuator_slew_scale = frac;
        self.actuator_brownout = bus_voltage_v < 23.8;
    }

    /// Command a requested reaction torque `tau_req_body` through available reaction wheels.
    /// Returns `(actual_body_torque_nm, total_rw_power_w)`.
    pub fn apply_reaction_wheels(
        &mut self,
        tau_req_body: [f64; 3],
        dt_s: f64,
        powered: bool,
    ) -> ([f64; 3], f64) {
        if self.reaction_wheels.is_empty() {
            self.rw_power_w = 0.0;
            return ([0.0; 3], 0.0);
        }
        let mut tau_out = [0.0; 3];
        let mut pwr = 0.0;
        let dt = dt_s.max(0.0);
        for rw in &mut self.reaction_wheels {
            if !powered || !rw.healthy {
                rw.commanded_torque_nm = 0.0;
                rw.power_w = 0.0;
                continue;
            }
            let proj = tau_req_body[0] * rw.axis_body[0]
                + tau_req_body[1] * rw.axis_body[1]
                + tau_req_body[2] * rw.axis_body[2];
            let mut cmd = proj.clamp(-rw.max_torque_nm, rw.max_torque_nm) * self.actuator_slew_scale;
            // Prevent accelerating further into momentum saturation limit.
            if (rw.momentum_nms >= rw.max_momentum_nms && cmd > 0.0)
                || (rw.momentum_nms <= -rw.max_momentum_nms && cmd < 0.0)
            {
                cmd = 0.0;
                rw.saturated = true;
            } else {
                rw.saturated = rw.saturation_frac() > 0.96;
            }
            let dh = cmd * dt;
            rw.momentum_nms = (rw.momentum_nms + dh).clamp(-rw.max_momentum_nms, rw.max_momentum_nms);
            rw.commanded_torque_nm = cmd;
            let load_frac = if rw.max_torque_nm > 1e-6 {
                (cmd.abs() / rw.max_torque_nm).clamp(0.0, 1.0)
            } else {
                0.0
            };
            rw.power_w = rw.power_idle_w + (rw.power_max_w - rw.power_idle_w) * load_frac;
            rw.bearing_wear += (load_frac * 1e-7) * dt;
            pwr += rw.power_w;
            for k in 0..3 {
                tau_out[k] += rw.axis_body[k] * cmd;
            }
        }
        self.rw_power_w = pwr;
        (tau_out, pwr)
    }

    pub fn desaturate_wheel(&mut self, id: &str, dt_s: f64, rate_nms_s: f64) -> f64 {
        let mut removed = 0.0;
        for rw in &mut self.reaction_wheels {
            if rw.id == id && rw.momentum_nms.abs() > 1e-6 {
                let d = (rate_nms_s * dt_s.max(0.0)).min(rw.momentum_nms.abs());
                rw.momentum_nms -= d * rw.momentum_nms.signum();
                rw.saturated = rw.saturation_frac() > 0.96;
                removed = d;
            }
        }
        removed
    }

    pub fn command_deploy(&mut self, id: &str, deploy: bool) -> bool {
        if let Some(d) = self.deployables.iter_mut().find(|x| x.id == id) {
            if d.stuck {
                return false;
            }
            if deploy && !d.deployed {
                d.deploying = true;
            } else if !deploy {
                d.deploying = false;
            }
            true
        } else {
            false
        }
    }

    pub fn is_deployed(&self, id: &str) -> bool {
        self.deployables
            .iter()
            .find(|d| d.id == id)
            .map(|d| d.deployed)
            .unwrap_or(true)
    }

    pub fn is_hga_deployable_ready(&self) -> bool {
        self.deployables
            .iter()
            .filter(|d| d.id.contains("hga"))
            .all(|d| d.deployed)
    }

    pub fn step(&mut self, dt_s: f64, powered: bool, bus_voltage_v: f64, high_guidance_load: bool) {
        let dt = dt_s.max(0.0);
        self.update_voltage_coupling(bus_voltage_v, !powered);

        // 1. FCC redundancy, watchdog reboot countdown & dynamic CPU load
        let mut any_master = false;
        for f in &mut self.fcc_strings {
            f.powered = powered;
            if !powered {
                f.cpu_load_pct = 0.0;
                continue;
            }
            if f.watchdog_reboot_timer_s > 0.0 {
                f.watchdog_reboot_timer_s = (f.watchdog_reboot_timer_s - dt).max(0.0);
                f.active_master = false;
                f.cpu_load_pct = 95.0;
                if f.watchdog_reboot_timer_s == 0.0 {
                    f.healthy = true;
                }
            } else if f.healthy {
                let target = if f.active_master {
                    if high_guidance_load { 62.0 } else { 34.0 }
                } else {
                    18.0
                };
                f.cpu_load_pct = target;
                if f.active_master {
                    any_master = true;
                }
            }
        }
        if powered && !any_master {
            if let Some(f) = self
                .fcc_strings
                .iter_mut()
                .find(|x| x.healthy && x.watchdog_reboot_timer_s <= 0.0)
            {
                f.active_master = true;
            }
        }

        // 2. Deployables progress & motor draw
        let mut dep_pwr = 0.0;
        for d in &mut self.deployables {
            if d.deploying && !d.stuck && powered {
                let rate = self.actuator_slew_scale / d.deploy_time_s.max(0.5);
                d.deploy_progress = (d.deploy_progress + rate * dt).clamp(0.0, 1.0);
                d.active_power_w = d.motor_power_w;
                dep_pwr += d.active_power_w;
                if d.deploy_progress >= 1.0 {
                    d.deployed = true;
                    d.deploying = false;
                    d.active_power_w = 0.0;
                }
            } else {
                d.active_power_w = 0.0;
            }
        }
        self.deployable_power_w = dep_pwr;
    }

    pub fn any_fcc_healthy(&self) -> bool {
        self.fcc_strings
            .iter()
            .any(|f| f.healthy && f.watchdog_reboot_timer_s <= 0.0)
    }

    pub fn active_fcc_id(&self) -> &str {
        self.fcc_strings
            .iter()
            .find(|f| f.active_master && f.powered && f.healthy)
            .or_else(|| self.fcc_strings.iter().find(|f| f.powered && f.healthy))
            .map(|f| f.id.as_str())
            .unwrap_or("OFFLINE")
    }

    pub fn trigger_deploy(&mut self, idx: usize) -> bool {
        if let Some(d) = self.deployables.get_mut(idx) {
            if !d.stuck && !d.deployed {
                d.deploying = true;
                return true;
            }
        }
        false
    }

    /// Trigger a Solar Particle Event Single-Event Upset on the active FCC string (recovers via watchdog).
    pub fn inject_spe_seu(&mut self) -> Option<String> {
        self.spe_dose_rad += 0.35;
        let idx = self
            .fcc_strings
            .iter()
            .position(|x| x.active_master)
            .or_else(|| (!self.fcc_strings.is_empty()).then_some(0))?;
        let f = &mut self.fcc_strings[idx];
        f.seu_count += 1;
        f.watchdog_reboot_timer_s = 3.5;
        f.active_master = false;
        let id = f.id.clone();
        // Fail over to redundant FCC string immediately.
        if let Some(backup) = self
            .fcc_strings
            .iter_mut()
            .find(|x| x.id != id && x.healthy && x.watchdog_reboot_timer_s <= 0.0)
        {
            backup.active_master = true;
        }
        Some(id)
    }

    pub fn inject_micrometeoroid_hit(&mut self) {
        self.micrometeoroid_hits += 1;
    }
}
