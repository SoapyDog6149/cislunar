//! Flat SoA valves, regulators, burst discs, check valves, PRVs, filters, PMDs, and regen HX (200 Hz).
//! Phase 13 Stage 2:
//! - Hydraulic water-hammer ΔP = ρ c Δv on rapid valve slams
//! - Check-valve chatter near crack pressure band
//! - Two-phase bubbly flow / gas ingestion void fraction
//! - Trace-heated valve seats & cold freeze-lock on heater branch trip
//! - PMD screen retention efficiency under lateral slosh

use serde::{Deserialize, Serialize};

use super::faults::{HardwareAnomalyCode, HardwareAnomalyQueue};
use super::schema::{parse_thermal_node_idx, ValveKind, ValvesFile};

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ValvesFluidSoa {
    // Individual Valves
    pub valve_ids: Vec<String>,
    pub valve_kind: Vec<ValveKind>,
    pub valve_coil_r_20c: Vec<f64>,
    pub valve_pull_in_a: Vec<f64>,
    pub valve_hold_a: Vec<f64>,
    pub valve_ramp_rate: Vec<f64>,
    pub valve_seat_leak_kg_s: Vec<f64>,
    pub valve_rail_idx: Vec<i16>,
    pub valve_bus_idx: Vec<i16>,
    pub valve_thermal_node: Vec<u8>,
    #[serde(default)]
    pub valve_trace_heater_w: Vec<f64>,
    #[serde(default)]
    pub valve_freeze_temp_k: Vec<f64>,
    #[serde(default)]
    pub valve_heater_rail_idx: Vec<i16>,
    #[serde(default)]
    pub valve_fluid_rho: Vec<f64>,
    #[serde(default)]
    pub valve_acoustic_c: Vec<f64>,
    #[serde(default)]
    pub valve_orifice_area_m2: Vec<f64>,
    // Live valve state
    pub valve_cmd_open: Vec<f64>,
    pub valve_pintle_pos: Vec<f64>,
    pub valve_coil_current_a: Vec<f64>,
    pub valve_coil_temp_k: Vec<f64>,
    pub valve_microswitch_open: Vec<bool>,
    pub valve_microswitch_lie: Vec<bool>,
    pub valve_microswitch_forced_open: Vec<bool>,
    pub valve_jammed: Vec<bool>,
    pub valve_mismatch_active: Vec<bool>,
    #[serde(default)]
    pub valve_heater_tripped: Vec<bool>,
    #[serde(default)]
    pub valve_seat_temp_k: Vec<f64>,
    #[serde(default)]
    pub valve_frozen: Vec<bool>,
    #[serde(default)]
    pub valve_water_hammer_bar: Vec<f64>,
    #[serde(default)]
    pub valve_prev_pos: Vec<f64>,

    // Mechanical Regulators
    pub reg_ids: Vec<String>,
    pub reg_p_set_bar: Vec<f64>,
    pub reg_droop_bar_per_kg_s: Vec<f64>,
    pub reg_lockup_bar: Vec<f64>,
    pub reg_seat_creep_bar_s: Vec<f64>,
    pub reg_water_hammer_gain: Vec<f64>,
    pub reg_p_out_bar: Vec<f64>,
    pub reg_water_hammer_bar: Vec<f64>,
    pub reg_prev_mdot: Vec<f64>,

    // One-Shot Burst Discs
    pub bd_ids: Vec<String>,
    pub bd_burst_p_bar: Vec<f64>,
    pub bd_last_p_bar: Vec<f64>,
    pub bd_ruptured: Vec<bool>,

    // Check Valves
    pub cv_ids: Vec<String>,
    pub cv_crack_dp_bar: Vec<f64>,
    pub cv_reverse_leak_kg_s: Vec<f64>,
    #[serde(default)]
    pub cv_chatter_band_bar: Vec<f64>,
    pub cv_open: Vec<bool>,
    #[serde(default)]
    pub cv_chatter_fault: Vec<bool>,
    #[serde(default)]
    pub cv_chatter_active: Vec<bool>,
    #[serde(default)]
    pub cv_chatter_hz: Vec<f64>,

    // PRVs
    pub prv_ids: Vec<String>,
    pub prv_crack_bar: Vec<f64>,
    pub prv_reseat_bar: Vec<f64>,
    pub prv_max_vent_kg_s: Vec<f64>,
    pub prv_open: Vec<bool>,
    pub prv_vent_mdot_kg_s: Vec<f64>,

    // Filters
    pub flt_ids: Vec<String>,
    pub flt_clean_k: Vec<f64>,
    pub flt_clog_rate: Vec<f64>,
    pub flt_clog_factor: Vec<f64>,
    pub flt_dp_bar: Vec<f64>,

    // PMD Screens
    pub pmd_ids: Vec<String>,
    pub pmd_bubble_point_bar: Vec<f64>,
    #[serde(default)]
    pub pmd_slosh_coeff: Vec<f64>,
    pub pmd_wetted: Vec<bool>,
    pub pmd_vapor_ingested: Vec<bool>,
    #[serde(default)]
    pub pmd_retention_eff: Vec<f64>,

    // Two-phase bubbly flow / gas ingestion aggregate
    #[serde(default)]
    pub two_phase_void_frac: f64,
    #[serde(default)]
    pub two_phase_flow_scale: f64,

    // Regen Cooling / HX Channels
    pub hx_ids: Vec<String>,
    pub hx_ua_w_k: Vec<f64>,
    pub hx_nom_dp_bar: Vec<f64>,
    pub hx_thermal_node: Vec<u8>,
    pub hx_t_coolant_out_k: Vec<f64>,
    pub hx_q_transfer_w: Vec<f64>,
    pub hx_dp_bar: Vec<f64>,
}

impl ValvesFluidSoa {
    pub fn compile(
        file: &ValvesFile,
        find_rail: impl Fn(Option<&str>) -> i16,
        find_bus: impl Fn(Option<&str>) -> i16,
    ) -> Self {
        let mut s = Self::default();
        s.two_phase_flow_scale = 1.0;

        for v in &file.valves {
            let init = if v.initially_open { 1.0 } else { 0.0 };
            s.valve_ids.push(v.id.clone());
            s.valve_kind.push(v.kind);
            s.valve_coil_r_20c.push(v.coil_r_20c_ohm.max(0.5));
            s.valve_pull_in_a.push(v.pull_in_a.max(0.1));
            s.valve_hold_a.push(v.hold_a.max(0.05));
            s.valve_ramp_rate.push(v.ramp_rate_per_s.max(1.0));
            s.valve_seat_leak_kg_s.push(v.seat_leak_kg_s.max(0.0));
            s.valve_rail_idx.push(find_rail(v.rail_id.as_deref()));
            s.valve_bus_idx.push(find_bus(v.bus_id.as_deref()));
            s.valve_thermal_node.push(parse_thermal_node_idx(&v.thermal_node));
            s.valve_trace_heater_w.push(v.trace_heater_w.max(0.0));
            s.valve_freeze_temp_k.push(v.freeze_temp_k.max(40.0));
            s.valve_heater_rail_idx.push(find_rail(v.heater_rail_id.as_deref()));
            s.valve_fluid_rho.push(v.fluid_density_kg_m3.max(10.0));
            s.valve_acoustic_c.push(v.acoustic_speed_m_s.max(50.0));
            s.valve_orifice_area_m2.push(v.orifice_area_m2.max(1e-6));

            s.valve_cmd_open.push(init);
            s.valve_pintle_pos.push(init);
            s.valve_coil_current_a.push(0.0);
            s.valve_coil_temp_k.push(280.0);
            s.valve_microswitch_open.push(v.initially_open);
            s.valve_microswitch_lie.push(false);
            s.valve_microswitch_forced_open.push(v.initially_open);
            s.valve_jammed.push(false);
            s.valve_mismatch_active.push(false);
            s.valve_heater_tripped.push(false);
            s.valve_seat_temp_k.push(260.0);
            s.valve_frozen.push(false);
            s.valve_water_hammer_bar.push(0.0);
            s.valve_prev_pos.push(init);
        }

        for r in &file.regulators {
            s.reg_ids.push(r.id.clone());
            s.reg_p_set_bar.push(r.p_set_bar.max(0.1));
            s.reg_droop_bar_per_kg_s.push(r.droop_bar_per_kg_s.max(0.0));
            s.reg_lockup_bar.push(r.lockup_bar.max(0.0));
            s.reg_seat_creep_bar_s.push(r.seat_creep_bar_s.max(0.0));
            s.reg_water_hammer_gain.push(r.water_hammer_gain_bar_s_kg.max(0.0));
            s.reg_p_out_bar.push(r.p_set_bar.max(0.1));
            s.reg_water_hammer_bar.push(0.0);
            s.reg_prev_mdot.push(0.0);
        }

        for b in &file.burst_discs {
            s.bd_ids.push(b.id.clone());
            s.bd_burst_p_bar.push(b.burst_p_bar.max(1.0));
            s.bd_last_p_bar.push(0.0);
            s.bd_ruptured.push(false);
        }

        for c in &file.check_valves {
            s.cv_ids.push(c.id.clone());
            s.cv_crack_dp_bar.push(c.crack_dp_bar.max(0.01));
            s.cv_reverse_leak_kg_s.push(c.reverse_leak_kg_s.max(0.0));
            s.cv_chatter_band_bar.push(c.chatter_band_bar.max(0.01));
            s.cv_open.push(false);
            s.cv_chatter_fault.push(false);
            s.cv_chatter_active.push(false);
            s.cv_chatter_hz.push(0.0);
        }

        for p in &file.prvs {
            s.prv_ids.push(p.id.clone());
            s.prv_crack_bar.push(p.crack_bar.max(1.0));
            s.prv_reseat_bar.push(p.reseat_bar.max(0.5));
            s.prv_max_vent_kg_s.push(p.max_vent_kg_s.max(0.001));
            s.prv_open.push(false);
            s.prv_vent_mdot_kg_s.push(0.0);
        }

        for f in &file.filters {
            s.flt_ids.push(f.id.clone());
            s.flt_clean_k.push(f.clean_k_bar_per_kg2s2.max(0.001));
            s.flt_clog_rate.push(f.clog_rate_per_kg.max(0.0));
            s.flt_clog_factor.push(1.0);
            s.flt_dp_bar.push(0.0);
        }

        for pmd in &file.pmds {
            s.pmd_ids.push(pmd.id.clone());
            s.pmd_bubble_point_bar.push(pmd.bubble_point_bar.max(0.001));
            s.pmd_slosh_coeff.push(pmd.slosh_retention_coeff.clamp(0.1, 1.0));
            s.pmd_wetted.push(true);
            s.pmd_vapor_ingested.push(false);
            s.pmd_retention_eff.push(1.0);
        }

        for hx in &file.heat_exchangers {
            s.hx_ids.push(hx.id.clone());
            s.hx_ua_w_k.push(hx.ua_w_k.max(1.0));
            s.hx_nom_dp_bar.push(hx.nominal_dp_bar.max(0.01));
            s.hx_thermal_node.push(parse_thermal_node_idx(&hx.thermal_node));
            s.hx_t_coolant_out_k.push(120.0);
            s.hx_q_transfer_w.push(0.0);
            s.hx_dp_bar.push(0.0);
        }

        s
    }

    /// 200 Hz valve, regulator, burst disc, check valve, PRV, filter, PMD & HX step. Zero heap allocations.
    #[allow(clippy::too_many_arguments)]
    pub fn step_200hz(
        &mut self,
        dt_s: f64,
        main_bus_v: f64,
        rail_v: &[f64],
        rail_pgood: &[bool],
        copv_bar: f64,
        tank_p_bar: f64,
        main_mdot_kg_s: f64,
        settled: bool,
        axial_accel_m_s2: f64,
        lateral_accel_m_s2: f64,
        coolant_in_temp_k: f64,
        thermal_node_temps_k: &[f64; 12],
        node_heat_out_w: &mut [f64; 12],
        anomalies: &mut HardwareAnomalyQueue,
    ) {
        if dt_s <= 0.0 {
            return;
        }

        // 1. Individual Valves (trace-heated seats, freeze-lock, water-hammer ΔP = ρ c Δv)
        for i in 0..self.valve_ids.len() {
            let ridx = self.valve_rail_idx[i];
            let v_sup = if ridx >= 0 && (ridx as usize) < rail_v.len() {
                if rail_pgood[ridx as usize] { rail_v[ridx as usize] } else { 0.0 }
            } else {
                main_bus_v
            };
            let tn = (self.valve_thermal_node[i] as usize).min(11);
            let amb_t = thermal_node_temps_k[tn].clamp(50.0, 600.0);

            // Trace heater thermal balance on valve seat
            let h_ridx = self.valve_heater_rail_idx[i];
            let h_rail_ok = if h_ridx >= 0 && (h_ridx as usize) < rail_pgood.len() {
                rail_pgood[h_ridx as usize]
            } else {
                main_bus_v >= 16.0
            };
            let heater_on = self.valve_trace_heater_w[i] > 0.0
                && h_rail_ok
                && !self.valve_heater_tripped[i];
            let q_heater = if heater_on { self.valve_trace_heater_w[i] } else { 0.0 };
            if q_heater > 0.0 {
                node_heat_out_w[tn] += q_heater;
            }
            // Seat temperature relaxes toward amb_t + heater lift
            let seat_target = amb_t + q_heater * 14.0;
            let tau_seat = 3.0;
            self.valve_seat_temp_k[i] +=
                (seat_target - self.valve_seat_temp_k[i]) * (dt_s / tau_seat).min(1.0);
            let was_frozen = self.valve_frozen[i];
            if self.valve_trace_heater_w[i] > 0.0 {
                self.valve_frozen[i] = self.valve_seat_temp_k[i] < self.valve_freeze_temp_k[i];
                if self.valve_frozen[i] && !was_frozen {
                    anomalies.push(HardwareAnomalyCode::ValveFreezeLock, i as u16);
                }
            } else {
                self.valve_frozen[i] = false;
            }

            let r_coil = (self.valve_coil_r_20c[i]
                * (1.0 + 0.00393 * (self.valve_coil_temp_k[i] - 293.15)))
            .max(0.5);

            let cmd = self.valve_cmd_open[i].clamp(0.0, 1.0);
            let target = match self.valve_kind[i] {
                ValveKind::SolenoidLatch => {
                    if v_sup > 10.0 {
                        if cmd > 0.5 { 1.0 } else { 0.0 }
                    } else {
                        self.valve_pintle_pos[i]
                    }
                }
                ValveKind::SpringReturnThruster => {
                    if v_sup > 10.0 && cmd > 0.5 { 1.0 } else { 0.0 }
                }
                ValveKind::ProportionalStepper => {
                    if v_sup > 10.0 { cmd } else { self.valve_pintle_pos[i] }
                }
            };

            let immobilized = self.valve_jammed[i] || self.valve_frozen[i];
            let moving = (target - self.valve_pintle_pos[i]).abs() > 0.01 && !immobilized;
            let cur = if v_sup < 10.0 {
                0.0
            } else if moving {
                (v_sup / r_coil).min(self.valve_pull_in_a[i])
            } else if self.valve_kind[i] == ValveKind::SpringReturnThruster && target > 0.5 {
                self.valve_hold_a[i]
            } else {
                0.0
            };
            self.valve_coil_current_a[i] = cur;
            let p_coil = (cur * cur * r_coil).clamp(0.0, 80.0);
            self.valve_coil_temp_k[i] = (self.valve_coil_temp_k[i]
                + ((p_coil - 0.35 * (self.valve_coil_temp_k[i] - amb_t)) / 15.0) * dt_s)
                .clamp(60.0, 500.0);
            node_heat_out_w[tn] += p_coil;

            let prev_pos = self.valve_pintle_pos[i];
            if !immobilized {
                let max_step = self.valve_ramp_rate[i] * dt_s;
                let diff = target - prev_pos;
                self.valve_pintle_pos[i] =
                    (prev_pos + diff.clamp(-max_step, max_step)).clamp(0.0, 1.0);
            }

            // Water-hammer ΔP = ρ * c * Δv on rapid valve slam closing while flowing
            let dpos = self.valve_pintle_pos[i] - prev_pos;
            self.valve_prev_pos[i] = prev_pos;
            let decay = (-dt_s / 0.06).exp();
            self.valve_water_hammer_bar[i] *= decay;
            if dpos < -0.05 && main_mdot_kg_s > 0.05 {
                let rho = self.valve_fluid_rho[i];
                let c = self.valve_acoustic_c[i];
                let area = self.valve_orifice_area_m2[i];
                let v_flow = main_mdot_kg_s / (rho * area);
                let dv = v_flow * (-dpos).min(1.0);
                let dp_pa = rho * c * dv;
                let dp_bar = (dp_pa * 1e-5).min(80.0);
                self.valve_water_hammer_bar[i] = self.valve_water_hammer_bar[i].max(dp_bar);
                if dp_bar > 1.5 {
                    anomalies.push(HardwareAnomalyCode::WaterHammerSpike, i as u16);
                }
            }

            let actual_open = self.valve_pintle_pos[i] > 0.5;
            let msw = if self.valve_microswitch_lie[i] {
                self.valve_microswitch_forced_open[i]
            } else {
                actual_open
            };
            self.valve_microswitch_open[i] = msw;
            let mismatch = msw != actual_open;
            if mismatch && !self.valve_mismatch_active[i] {
                anomalies.push(HardwareAnomalyCode::ValveMicroswitchMismatch, i as u16);
            }
            self.valve_mismatch_active[i] = mismatch;
        }

        // 2. Mechanical Regulators (droop, lock-up, water hammer)
        for i in 0..self.reg_ids.len() {
            let dmdot = (main_mdot_kg_s - self.reg_prev_mdot[i]) / dt_s.max(1e-4);
            self.reg_prev_mdot[i] = main_mdot_kg_s;
            let hammer_impulse = if dmdot < -20.0 {
                (-dmdot * 0.005 * self.reg_water_hammer_gain[i]).min(25.0)
            } else {
                0.0
            };
            self.reg_water_hammer_bar[i] =
                (self.reg_water_hammer_bar[i] * (-dt_s / 0.08).exp()) + hammer_impulse;
            let lockup = if main_mdot_kg_s < 1e-4 { self.reg_lockup_bar[i] } else { 0.0 };
            let droop = self.reg_droop_bar_per_kg_s[i] * main_mdot_kg_s;
            let p_out = (self.reg_p_set_bar[i] + lockup - droop + self.reg_water_hammer_bar[i])
                .clamp(0.0, copv_bar.max(1.0));
            self.reg_p_out_bar[i] = p_out;
        }

        // 3. One-Shot Burst Discs
        for i in 0..self.bd_ids.len() {
            self.bd_last_p_bar[i] = tank_p_bar;
            if !self.bd_ruptured[i] && tank_p_bar >= self.bd_burst_p_bar[i] {
                self.bd_ruptured[i] = true;
                anomalies.push(HardwareAnomalyCode::BurstDiscRupture, i as u16);
            }
        }

        // 4. Check Valves (+ chatter near crack pressure band)
        let reg_p = self.reg_p_out_bar.first().copied().unwrap_or(tank_p_bar);
        let dp_line = reg_p - tank_p_bar;
        for i in 0..self.cv_ids.len() {
            let crack = self.cv_crack_dp_bar[i];
            let band = self.cv_chatter_band_bar[i];
            let in_band = dp_line >= crack * 0.85 && dp_line <= crack + band;
            self.cv_chatter_active[i] = self.cv_chatter_fault[i] || in_band;
            self.cv_chatter_hz[i] = if self.cv_chatter_active[i] { 42.0 } else { 0.0 };
            self.cv_open[i] = dp_line > crack;
        }

        // 5. PRVs (hysteresis crack/reseat)
        for i in 0..self.prv_ids.len() {
            if !self.prv_open[i] && tank_p_bar >= self.prv_crack_bar[i] {
                self.prv_open[i] = true;
            } else if self.prv_open[i] && tank_p_bar <= self.prv_reseat_bar[i] {
                self.prv_open[i] = false;
            }
            self.prv_vent_mdot_kg_s[i] = if self.prv_open[i] {
                let frac = ((tank_p_bar - self.prv_reseat_bar[i])
                    / (self.prv_crack_bar[i] - self.prv_reseat_bar[i]).max(0.2))
                .clamp(0.1, 1.0);
                self.prv_max_vent_kg_s[i] * frac
            } else {
                0.0
            };
        }

        // 6. Filters (Delta-P ~ K * mdot^2 * clog)
        for i in 0..self.flt_ids.len() {
            self.flt_clog_factor[i] =
                (self.flt_clog_factor[i] + self.flt_clog_rate[i] * main_mdot_kg_s * dt_s).min(10.0);
            self.flt_dp_bar[i] =
                self.flt_clean_k[i] * main_mdot_kg_s * main_mdot_kg_s * self.flt_clog_factor[i];
        }

        // 7. PMD Screens (bubble point & lateral slosh retention) + two-phase void fraction
        let mut any_vapor = false;
        let mut min_ret = 1.0f64;
        for i in 0..self.pmd_ids.len() {
            let dp_hydro_bar = (axial_accel_m_s2.abs() * 1140.0 * 0.4) * 1e-5;
            let dp_slosh_bar = (lateral_accel_m_s2.abs() * 1140.0 * 0.35) * 1e-5;
            let ret = (1.0
                - (dp_slosh_bar / self.pmd_bubble_point_bar[i].max(0.001))
                    * (1.0 - self.pmd_slosh_coeff[i] * 0.5))
            .clamp(0.0, 1.0);
            self.pmd_retention_eff[i] = ret;
            if ret < min_ret {
                min_ret = ret;
            }
            self.pmd_wetted[i] = settled || dp_hydro_bar < self.pmd_bubble_point_bar[i];
            self.pmd_vapor_ingested[i] =
                (!settled && main_mdot_kg_s > 0.05) || (ret < 0.35 && main_mdot_kg_s > 0.05);
            if self.pmd_vapor_ingested[i] {
                any_vapor = true;
            }
        }
        self.two_phase_void_frac = if any_vapor {
            (0.35 + 0.5 * (1.0 - min_ret)).clamp(0.0, 0.85)
        } else {
            ((1.0 - min_ret) * 0.15).clamp(0.0, 0.25)
        };
        self.two_phase_flow_scale = (1.0 - 0.65 * self.two_phase_void_frac).clamp(0.25, 1.0);

        // 8. Regen Cooling / HX Channels
        for i in 0..self.hx_ids.len() {
            let tn = (self.hx_thermal_node[i] as usize).min(11);
            let t_wall = thermal_node_temps_k[tn];
            let dt_k = (t_wall - coolant_in_temp_k).max(0.0);
            let q = if main_mdot_kg_s > 0.01 {
                (self.hx_ua_w_k[i] * dt_k).min(main_mdot_kg_s * 3500.0 * dt_k)
            } else {
                0.0
            };
            self.hx_q_transfer_w[i] = q;
            self.hx_t_coolant_out_k[i] = if main_mdot_kg_s > 0.01 {
                coolant_in_temp_k + q / (main_mdot_kg_s * 3500.0)
            } else {
                coolant_in_temp_k
            };
            self.hx_dp_bar[i] = self.hx_nom_dp_bar[i] * (main_mdot_kg_s / 1.0).powi(2);
        }
    }
}
