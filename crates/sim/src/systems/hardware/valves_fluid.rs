//! Flat SoA individual valves, mechanical regulators, burst discs, check valves, PRVs,
//! particulate filters, PMD/ullage screens, and regen cooling / heat-exchanger channels.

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

    // Spring-Loaded Mechanical Regulators
    pub reg_ids: Vec<String>,
    pub reg_p_set_bar: Vec<f64>,
    pub reg_droop_bar_per_kg_s: Vec<f64>,
    pub reg_lockup_bar: Vec<f64>,
    pub reg_seat_creep_bar_s: Vec<f64>,
    pub reg_wh_gain: Vec<f64>,
    pub reg_p_in_bar: Vec<f64>,
    pub reg_p_out_bar: Vec<f64>,
    pub reg_mdot_kg_s: Vec<f64>,
    pub reg_prev_mdot_kg_s: Vec<f64>,
    pub reg_water_hammer_bar: Vec<f64>,
    pub reg_creep_accum_bar: Vec<f64>,

    // One-Shot Burst Discs
    pub bd_ids: Vec<String>,
    pub bd_burst_p_bar: Vec<f64>,
    pub bd_ruptured: Vec<bool>,
    pub bd_last_p_bar: Vec<f64>,

    // Check Valves
    pub cv_ids: Vec<String>,
    pub cv_crack_dp_bar: Vec<f64>,
    pub cv_reverse_leak_kg_s: Vec<f64>,
    pub cv_open: Vec<bool>,
    pub cv_flow_kg_s: Vec<f64>,

    // Pressure Relief Valves (PRVs with crack/reseat hysteresis)
    pub prv_ids: Vec<String>,
    pub prv_crack_bar: Vec<f64>,
    pub prv_reseat_bar: Vec<f64>,
    pub prv_max_vent_kg_s: Vec<f64>,
    pub prv_open: Vec<bool>,
    pub prv_vent_kg_s: Vec<f64>,

    // Particulate Filters
    pub flt_ids: Vec<String>,
    pub flt_clean_k: Vec<f64>,
    pub flt_clog_rate: Vec<f64>,
    pub flt_clog_frac: Vec<f64>,
    pub flt_dp_bar: Vec<f64>,
    pub flt_cum_mass_kg: Vec<f64>,

    // PMD / Ullage Screens
    pub pmd_ids: Vec<String>,
    pub pmd_bubble_point_bar: Vec<f64>,
    pub pmd_wetted: Vec<bool>,
    pub pmd_vapor_ingested: Vec<bool>,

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
            s.valve_cmd_open.push(init);
            s.valve_pintle_pos.push(init);
            s.valve_coil_current_a.push(0.0);
            s.valve_coil_temp_k.push(280.0);
            s.valve_microswitch_open.push(v.initially_open);
            s.valve_microswitch_lie.push(false);
            s.valve_microswitch_forced_open.push(v.initially_open);
            s.valve_jammed.push(false);
            s.valve_mismatch_active.push(false);
        }

        for r in &file.regulators {
            s.reg_ids.push(r.id.clone());
            s.reg_p_set_bar.push(r.p_set_bar.max(0.1));
            s.reg_droop_bar_per_kg_s.push(r.droop_bar_per_kg_s.max(0.0));
            s.reg_lockup_bar.push(r.lockup_bar.max(0.0));
            s.reg_seat_creep_bar_s.push(r.seat_creep_bar_s.max(0.0));
            s.reg_wh_gain.push(r.water_hammer_gain_bar_s_kg.max(0.0));
            s.reg_p_in_bar.push(r.p_set_bar * 2.0);
            s.reg_p_out_bar.push(r.p_set_bar);
            s.reg_mdot_kg_s.push(0.0);
            s.reg_prev_mdot_kg_s.push(0.0);
            s.reg_water_hammer_bar.push(0.0);
            s.reg_creep_accum_bar.push(0.0);
        }

        for bd in &file.burst_discs {
            s.bd_ids.push(bd.id.clone());
            s.bd_burst_p_bar.push(bd.burst_p_bar.max(1.0));
            s.bd_ruptured.push(false);
            s.bd_last_p_bar.push(0.0);
        }

        for cv in &file.check_valves {
            s.cv_ids.push(cv.id.clone());
            s.cv_crack_dp_bar.push(cv.crack_dp_bar.max(0.01));
            s.cv_reverse_leak_kg_s.push(cv.reverse_leak_kg_s.max(0.0));
            s.cv_open.push(false);
            s.cv_flow_kg_s.push(0.0);
        }

        for prv in &file.prvs {
            s.prv_ids.push(prv.id.clone());
            s.prv_crack_bar.push(prv.crack_bar.max(1.0));
            s.prv_reseat_bar.push(prv.reseat_bar.min(prv.crack_bar).max(0.5));
            s.prv_max_vent_kg_s.push(prv.max_vent_kg_s.max(0.001));
            s.prv_open.push(false);
            s.prv_vent_kg_s.push(0.0);
        }

        for flt in &file.filters {
            s.flt_ids.push(flt.id.clone());
            s.flt_clean_k.push(flt.clean_k_bar_per_kg2s2.max(0.001));
            s.flt_clog_rate.push(flt.clog_rate_per_kg.max(0.0));
            s.flt_clog_frac.push(0.0);
            s.flt_dp_bar.push(0.0);
            s.flt_cum_mass_kg.push(0.0);
        }

        for pmd in &file.pmds {
            s.pmd_ids.push(pmd.id.clone());
            s.pmd_bubble_point_bar.push(pmd.bubble_point_bar.max(0.005));
            s.pmd_wetted.push(true);
            s.pmd_vapor_ingested.push(false);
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
        coolant_in_temp_k: f64,
        thermal_node_temps_k: &[f64; 12],
        node_heat_out_w: &mut [f64; 12],
        anomalies: &mut HardwareAnomalyQueue,
    ) {
        if dt_s <= 0.0 {
            return;
        }

        // 1. Individual Valves
        for i in 0..self.valve_ids.len() {
            let ridx = self.valve_rail_idx[i];
            let v_sup = if ridx >= 0 && (ridx as usize) < rail_v.len() {
                if rail_pgood[ridx as usize] { rail_v[ridx as usize] } else { 0.0 }
            } else {
                main_bus_v
            };
            let tn = (self.valve_thermal_node[i] as usize).min(11);
            let amb_t = thermal_node_temps_k[tn].clamp(50.0, 600.0);
            let r_coil = (self.valve_coil_r_20c[i] * (1.0 + 0.00393 * (self.valve_coil_temp_k[i] - 293.15))).max(0.5);

            let cmd = self.valve_cmd_open[i].clamp(0.0, 1.0);
            let target = match self.valve_kind[i] {
                ValveKind::SolenoidLatch => {
                    // Latch holds its position when unpowered; transitions only if powered
                    if v_sup > 10.0 { if cmd > 0.5 { 1.0 } else { 0.0 } } else { self.valve_pintle_pos[i] }
                }
                ValveKind::SpringReturnThruster => {
                    // Fails closed via spring return when unpowered
                    if v_sup > 10.0 && cmd > 0.5 { 1.0 } else { 0.0 }
                }
                ValveKind::ProportionalStepper => {
                    if v_sup > 10.0 { cmd } else { self.valve_pintle_pos[i] }
                }
            };

            let moving = (target - self.valve_pintle_pos[i]).abs() > 0.01 && !self.valve_jammed[i];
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

            if !self.valve_jammed[i] {
                let max_step = self.valve_ramp_rate[i] * dt_s;
                let diff = target - self.valve_pintle_pos[i];
                self.valve_pintle_pos[i] =
                    (self.valve_pintle_pos[i] + diff.clamp(-max_step, max_step)).clamp(0.0, 1.0);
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

        // 2. Spring-Loaded Mechanical Regulators (droop, lockup, seat creep, water-hammer)
        for i in 0..self.reg_ids.len() {
            let p_in = self.reg_p_in_bar[i].max(copv_bar);
            let mdot = self.reg_mdot_kg_s[i].max(main_mdot_kg_s * 0.08).max(0.0);
            let d_mdot = (self.reg_prev_mdot_kg_s[i] - mdot).max(0.0); // sudden closure -> positive spike
            let wh_spike = (d_mdot / dt_s.max(1e-4)) * self.reg_wh_gain[i] * 0.01;
            self.reg_water_hammer_bar[i] =
                (self.reg_water_hammer_bar[i] * (-dt_s * 12.0).exp() + wh_spike).min(40.0);
            self.reg_prev_mdot_kg_s[i] = mdot;

            if mdot < 1e-4 {
                self.reg_creep_accum_bar[i] =
                    (self.reg_creep_accum_bar[i] + self.reg_seat_creep_bar_s[i] * dt_s).min(self.reg_lockup_bar[i]);
            } else {
                self.reg_creep_accum_bar[i] *= (-dt_s * 8.0).exp();
            }

            let p_nom = if mdot < 1e-4 {
                self.reg_p_set_bar[i] + self.reg_lockup_bar[i] * 0.5 + self.reg_creep_accum_bar[i]
            } else {
                (self.reg_p_set_bar[i] - self.reg_droop_bar_per_kg_s[i] * mdot).max(0.5)
            };
            self.reg_p_out_bar[i] = (p_nom + self.reg_water_hammer_bar[i]).min(p_in);
        }

        // 3. One-Shot Burst Discs (irreversible rupture!)
        for i in 0..self.bd_ids.len() {
            let p_up = self.bd_last_p_bar[i].max(tank_p_bar);
            self.bd_last_p_bar[i] = p_up;
            if !self.bd_ruptured[i] && p_up >= self.bd_burst_p_bar[i] {
                self.bd_ruptured[i] = true;
                anomalies.push(HardwareAnomalyCode::BurstDiscRupture, i as u16);
            }
        }

        // 4. Check Valves (cracking dP & reverse leak)
        for i in 0..self.cv_ids.len() {
            let dp = copv_bar - tank_p_bar;
            if dp >= self.cv_crack_dp_bar[i] {
                self.cv_open[i] = true;
                self.cv_flow_kg_s[i] = (dp * 0.015).min(0.8);
            } else {
                self.cv_open[i] = false;
                self.cv_flow_kg_s[i] = if dp < 0.0 { -self.cv_reverse_leak_kg_s[i] } else { 0.0 };
            }
        }

        // 5. PRVs (crack / reseat hysteresis)
        for i in 0..self.prv_ids.len() {
            if !self.prv_open[i] && tank_p_bar >= self.prv_crack_bar[i] {
                self.prv_open[i] = true;
            } else if self.prv_open[i] && tank_p_bar <= self.prv_reseat_bar[i] {
                self.prv_open[i] = false;
            }
            self.prv_vent_kg_s[i] = if self.prv_open[i] {
                let excess = ((tank_p_bar - self.prv_reseat_bar[i]) / 1.0).clamp(0.1, 1.0);
                self.prv_max_vent_kg_s[i] * excess
            } else {
                0.0
            };
        }

        // 6. Particulate Filters (cumulative clogging dP)
        for i in 0..self.flt_ids.len() {
            let mdot = main_mdot_kg_s.max(0.0);
            self.flt_cum_mass_kg[i] += mdot * dt_s;
            self.flt_clog_frac[i] =
                (self.flt_clog_frac[i] + self.flt_clog_rate[i] * mdot * dt_s).clamp(0.0, 0.95);
            let mult = 1.0 / (1.0 - self.flt_clog_frac[i]).powi(2);
            self.flt_dp_bar[i] = (self.flt_clean_k[i] * mdot * mdot * mult).min(25.0);
        }

        // 7. PMD / Ullage Screens
        for i in 0..self.pmd_ids.len() {
            let hydro_dp = (axial_accel_m_s2.abs() * 0.002).min(0.2);
            self.pmd_wetted[i] = settled || hydro_dp < self.pmd_bubble_point_bar[i];
            self.pmd_vapor_ingested[i] = !settled && main_mdot_kg_s > 0.05;
        }

        // 8. Regen Cooling / HX Channels
        for i in 0..self.hx_ids.len() {
            let tn = (self.hx_thermal_node[i] as usize).min(11);
            let t_wall = thermal_node_temps_k[tn].clamp(80.0, 2000.0);
            let mdot = main_mdot_kg_s.max(0.0);
            if mdot > 0.01 {
                let q = (self.hx_ua_w_k[i] * (t_wall - coolant_in_temp_k).max(0.0)).min(250_000.0);
                let cp = 3500.0; // J/(kg K) approx LCH4/LOX
                self.hx_q_transfer_w[i] = q;
                self.hx_t_coolant_out_k[i] = (coolant_in_temp_k + q / (mdot * cp)).clamp(70.0, 900.0);
                self.hx_dp_bar[i] = self.hx_nom_dp_bar[i] * (mdot / 1.5).powi(2);
            } else {
                self.hx_q_transfer_w[i] = 0.0;
                self.hx_t_coolant_out_k[i] = coolant_in_temp_k;
                self.hx_dp_bar[i] = 0.0;
            }
        }
    }
}
