//! Flat SoA power electronics, signal conditioning, radiation (SEL/SET/TID), and timing:
//! - PV solar cell strings with bypass & blocking diodes, I(V) curve, T_c tempcos, MPPT/DET
//! - Per-cell-group Li-Ion BMS (N_s x N_p), balancing bleed, pre-charge inrush contactor, short isolation
//! - DC-DC buck/boost & PoL LDOs (switching ripple, core loss, MOSFET R_ds(on)(T), UVLO, TVS, PGOOD)
//! - SSPCs / MOSFET load switches / eFuses (inrush soft-start, I^2 t trip, latching vs auto-retry)
//! - ADCs / DACs / Muxes (12/16/24-bit quantization, V_ref(T) drift, TID offset, SET transient)
//! - TCXO / OCXO clocks (ppm(T) + aging drift, 1PPS / PLL sync lock) & window watchdog supervisors
//!
//! Zero heap allocations occur inside `step_power_substep` or `step_10hz`.

use serde::{Deserialize, Serialize};

use super::faults::{HardwareAnomalyCode, HardwareAnomalyQueue};
use super::schema::{
    parse_thermal_node_idx, ChargerTopology, ClockKind, ElectronicsFile, RadiationConfig,
    RailTopology,
};

/// Main battery contactor state for pre-charge inrush limiting.
pub const CONTACTOR_OPEN: u8 = 0;
pub const CONTACTOR_PRECHARGING: u8 = 1;
pub const CONTACTOR_CLOSED: u8 = 2;

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PowerTimingSoa {
    // Chargers (MPPT / DET)
    pub chg_ids: Vec<String>,
    pub chg_topology: Vec<ChargerTopology>,
    pub chg_peak_eff: Vec<f64>,
    pub chg_ripple_v: Vec<f64>,
    pub chg_max_shunt_w: Vec<f64>,
    pub chg_thermal_node: Vec<u8>,
    pub chg_eff_live: Vec<f64>,
    pub chg_shunt_heat_w: Vec<f64>,
    pub chg_out_w: Vec<f64>,

    // PV Solar Cell Strings (series x parallel with bypass & blocking diodes)
    #[serde(default)]
    pub pv_ids: Vec<String>,
    #[serde(default)]
    pub pv_series_cells: Vec<u16>,
    #[serde(default)]
    pub pv_parallel_strings: Vec<u8>,
    #[serde(default)]
    pub pv_bypass_substrings: Vec<u8>,
    #[serde(default)]
    pub pv_voc_cell_v: Vec<f64>,
    #[serde(default)]
    pub pv_isc_cell_a: Vec<f64>,
    #[serde(default)]
    pub pv_voc_tempco: Vec<f64>,
    #[serde(default)]
    pub pv_isc_tempco: Vec<f64>,
    #[serde(default)]
    pub pv_blocking_vf: Vec<f64>,
    #[serde(default)]
    pub pv_bypass_vf: Vec<f64>,
    #[serde(default)]
    pub pv_thermal_node: Vec<u8>,
    #[serde(default)]
    pub pv_sub_illum: Vec<[f64; 8]>,
    #[serde(default)]
    pub pv_dust_obscuration: Vec<f64>,
    #[serde(default)]
    pub pv_bypass_active_mask: Vec<u8>,
    #[serde(default)]
    pub pv_v_mppt: Vec<f64>,
    #[serde(default)]
    pub pv_i_mppt: Vec<f64>,
    #[serde(default)]
    pub pv_power_w: Vec<f64>,

    // Li-Ion BMS Per-Cell-Group (N_s x N_p)
    #[serde(default)]
    pub batt_ids: Vec<String>,
    #[serde(default)]
    pub batt_n_series: Vec<u8>,
    #[serde(default)]
    pub batt_n_parallel: Vec<u8>,
    #[serde(default)]
    pub batt_cap_ah: Vec<f64>,
    #[serde(default)]
    pub batt_nom_v: Vec<f64>,
    #[serde(default)]
    pub batt_esr_20c: Vec<f64>,
    #[serde(default)]
    pub batt_bleed_ohm: Vec<f64>,
    #[serde(default)]
    pub batt_precharge_r_ohm: Vec<f64>,
    #[serde(default)]
    pub batt_contactor_coil_a: Vec<f64>,
    #[serde(default)]
    pub batt_thermal_node: Vec<u8>,
    #[serde(default)]
    pub batt_soc: Vec<f64>,
    #[serde(default)]
    pub batt_ntc_temp_k: Vec<f64>,
    #[serde(default)]
    pub batt_esr_live_ohm: Vec<f64>,
    #[serde(default)]
    pub batt_v_group: Vec<f64>,
    #[serde(default)]
    pub batt_bleed_active: Vec<bool>,
    #[serde(default)]
    pub batt_bleed_heat_w: Vec<f64>,
    #[serde(default)]
    pub batt_short_fault: Vec<bool>,
    #[serde(default)]
    pub batt_isolated: Vec<bool>,
    #[serde(default)]
    pub batt_contactor_state: Vec<u8>,
    #[serde(default)]
    pub batt_bus_cap_v: Vec<f64>,
    #[serde(default)]
    pub batt_inrush_a: Vec<f64>,
    #[serde(default)]
    pub batt_peak_inrush_a: Vec<f64>,

    // Power Rails (DC-DC Buck/Boost & PoL LDO)
    pub rail_ids: Vec<String>,
    pub rail_topology: Vec<RailTopology>,
    pub rail_parent_idx: Vec<i16>,
    pub rail_v_in_nom: Vec<f64>,
    pub rail_v_out_nom: Vec<f64>,
    pub rail_v_dropout: Vec<f64>,
    pub rail_pgood_min_frac: Vec<f64>,
    pub rail_i_max_a: Vec<f64>,
    pub rail_nom_eff: Vec<f64>,
    pub rail_base_load_a: Vec<f64>,
    pub rail_shutdown_k: Vec<f64>,
    pub rail_feeds_fcc: Vec<bool>,
    pub rail_thermal_node: Vec<u8>,
    #[serde(default)]
    pub rail_f_sw_khz: Vec<f64>,
    #[serde(default)]
    pub rail_ripple_mv_pp: Vec<f64>,
    #[serde(default)]
    pub rail_core_loss_w: Vec<f64>,
    #[serde(default)]
    pub rail_mosfet_r_ds_20c: Vec<f64>,
    #[serde(default)]
    pub rail_uvlo_v: Vec<f64>,
    #[serde(default)]
    pub rail_tvs_clamp_v: Vec<f64>,
    // Live rail state
    pub rail_v_in: Vec<f64>,
    pub rail_v_out: Vec<f64>,
    pub rail_i_out_a: Vec<f64>,
    pub rail_eff_live: Vec<f64>,
    pub rail_waste_w: Vec<f64>,
    pub rail_temp_k: Vec<f64>,
    pub rail_pgood: Vec<bool>,
    pub rail_pgood_reset_count: Vec<u32>,
    pub rail_thermal_tripped: Vec<bool>,
    pub rail_short_to_gnd: Vec<bool>,
    #[serde(default)]
    pub rail_uvlo_tripped: Vec<bool>,
    #[serde(default)]
    pub rail_ripple_live_mv: Vec<f64>,
    #[serde(default)]
    pub rail_tvs_clamps: Vec<u32>,
    #[serde(default)]
    pub rail_sel_latched: Vec<bool>,
    #[serde(default)]
    pub rail_sel_current_a: Vec<f64>,
    #[serde(default)]
    pub rail_power_cycle_rem_s: Vec<f64>,

    // SSPCs / eFuses
    pub sspc_ids: Vec<String>,
    pub sspc_rail_idx: Vec<i16>,
    pub sspc_i_rated_a: Vec<f64>,
    pub sspc_i2t_trip: Vec<f64>,
    pub sspc_soft_start_s: Vec<f64>,
    pub sspc_latching: Vec<bool>,
    pub sspc_retry_delay_s: Vec<f64>,
    pub sspc_r_ds_on: Vec<f64>,
    pub sspc_thermal_node: Vec<u8>,
    // Live SSPC state
    pub sspc_cmd_closed: Vec<bool>,
    pub sspc_closed: Vec<bool>,
    pub sspc_tripped: Vec<bool>,
    pub sspc_inrush_frac: Vec<f64>,
    pub sspc_current_a: Vec<f64>,
    pub sspc_i2t_accum: Vec<f64>,
    pub sspc_retry_timer_s: Vec<f64>,
    pub sspc_remote_telem_a: Vec<f64>,
    pub sspc_short_to_gnd: Vec<bool>,

    // ADCs / DACs / Muxes
    pub adc_ids: Vec<String>,
    pub adc_bits: Vec<u8>,
    pub adc_v_ref_nom: Vec<f64>,
    pub adc_v_ref_tempco_ppm_k: Vec<f64>,
    pub adc_sh_tau_s: Vec<f64>,
    pub adc_mux_channels: Vec<u8>,
    pub adc_rail_idx: Vec<i16>,
    pub adc_v_ref_live: Vec<f64>,

    // TCXO / OCXO Clocks
    pub clk_ids: Vec<String>,
    pub clk_kind: Vec<ClockKind>,
    pub clk_freq_hz: Vec<f64>,
    pub clk_ppm_per_k: Vec<f64>,
    pub clk_ref_temp_k: Vec<f64>,
    pub clk_pll_pull_ppm: Vec<f64>,
    pub clk_rail_idx: Vec<i16>,
    #[serde(default)]
    pub clk_aging_ppm_per_year: Vec<f64>,
    #[serde(default)]
    pub clk_elapsed_s: Vec<f64>,
    pub clk_drift_ppm: Vec<f64>,
    pub clk_phase_err_us: Vec<f64>,
    pub clk_pps_locked: Vec<bool>,
    pub clk_pll_locked: Vec<bool>,

    // FCC Supervisors / Window Watchdog / FPGA glue
    pub sup_ids: Vec<String>,
    pub sup_rail_idx: Vec<i16>,
    pub sup_watchdog_ms: Vec<f64>,
    #[serde(default)]
    pub sup_window_min_ms: Vec<f64>,
    #[serde(default)]
    pub sup_reset_pulse_ms: Vec<f64>,
    pub sup_fpga_glue: Vec<bool>,
    pub sup_reset_asserted: Vec<bool>,
    pub sup_reset_count: Vec<u32>,
    #[serde(default)]
    pub sup_reset_pulse_rem_s: Vec<f64>,

    // Radiation Effects (SEL / SET / TID)
    #[serde(default)]
    pub rad_cfg: RadiationConfig,
    #[serde(default)]
    pub rad_rng_state: u64,
    #[serde(default)]
    pub tid_krad: f64,
    #[serde(default)]
    pub tid_adc_offset_mv: f64,
    #[serde(default)]
    pub tid_mosfet_leak_ma: f64,
    #[serde(default)]
    pub sel_event_count: u32,
    #[serde(default)]
    pub set_event_count: u32,
    #[serde(default)]
    pub set_glitch_active: bool,
    #[serde(default)]
    pub set_glitch_mv: f64,
    #[serde(default)]
    pub set_glitch_rem_s: f64,
}

impl PowerTimingSoa {
    pub fn compile(file: &ElectronicsFile) -> Self {
        let mut s = Self::default();
        s.rad_cfg = file.radiation.clone();
        s.rad_rng_state = if file.radiation.seed == 0 {
            0xC151_0A13_5EED_0001
        } else {
            file.radiation.seed
        };

        for c in &file.chargers {
            s.chg_ids.push(c.id.clone());
            s.chg_topology.push(c.topology);
            s.chg_peak_eff.push(c.peak_efficiency.clamp(0.5, 0.99));
            s.chg_ripple_v.push(c.tracking_ripple_v.max(0.0));
            s.chg_max_shunt_w.push(c.max_shunt_w.max(0.0));
            s.chg_thermal_node.push(parse_thermal_node_idx(&c.thermal_node));
            s.chg_eff_live.push(c.peak_efficiency.clamp(0.5, 0.99));
            s.chg_shunt_heat_w.push(0.0);
            s.chg_out_w.push(0.0);
        }

        for p in &file.pv_strings {
            s.pv_ids.push(p.id.clone());
            s.pv_series_cells.push(p.series_cells.max(1));
            s.pv_parallel_strings.push(p.parallel_strings.max(1));
            s.pv_bypass_substrings.push(p.bypass_substrings.clamp(1, 8));
            s.pv_voc_cell_v.push(p.voc_cell_v.max(0.4));
            s.pv_isc_cell_a.push(p.isc_cell_a.max(0.05));
            s.pv_voc_tempco.push(p.voc_tempco_v_k);
            s.pv_isc_tempco.push(p.isc_tempco_a_k);
            s.pv_blocking_vf.push(p.blocking_diode_vf_v.max(0.0));
            s.pv_bypass_vf.push(p.bypass_diode_vf_v.max(0.0));
            s.pv_thermal_node.push(parse_thermal_node_idx(&p.thermal_node));
            s.pv_sub_illum.push([1.0; 8]);
            s.pv_dust_obscuration.push(0.0);
            s.pv_bypass_active_mask.push(0);
            s.pv_v_mppt.push(0.0);
            s.pv_i_mppt.push(0.0);
            s.pv_power_w.push(0.0);
        }

        for b in &file.battery_groups {
            s.batt_ids.push(b.id.clone());
            s.batt_n_series.push(b.n_series.max(1));
            s.batt_n_parallel.push(b.n_parallel.max(1));
            s.batt_cap_ah.push(b.capacity_ah.max(0.5));
            s.batt_nom_v.push(b.nom_v.max(3.0));
            s.batt_esr_20c.push(b.esr_20c_ohm.max(0.002));
            s.batt_bleed_ohm.push(b.balance_bleed_ohm.max(2.0));
            s.batt_precharge_r_ohm.push(b.precharge_r_ohm.max(0.5));
            s.batt_contactor_coil_a.push(b.contactor_coil_a.max(0.01));
            s.batt_thermal_node.push(parse_thermal_node_idx(&b.thermal_node));
            s.batt_soc.push(0.85);
            s.batt_ntc_temp_k.push(293.15);
            s.batt_esr_live_ohm.push(b.esr_20c_ohm.max(0.002));
            s.batt_v_group.push(b.nom_v.max(3.0));
            s.batt_bleed_active.push(false);
            s.batt_bleed_heat_w.push(0.0);
            s.batt_short_fault.push(false);
            s.batt_isolated.push(false);
            s.batt_contactor_state.push(CONTACTOR_CLOSED);
            s.batt_bus_cap_v.push(b.nom_v.max(3.0));
            s.batt_inrush_a.push(0.0);
            s.batt_peak_inrush_a.push(0.0);
        }

        for r in &file.regulators {
            let parent_idx = r
                .parent_rail
                .as_deref()
                .and_then(|pid| file.regulators.iter().position(|x| x.id == pid))
                .map(|i| i as i16)
                .unwrap_or(-1);
            let uvlo = if r.uvlo_v > 0.0 {
                r.uvlo_v
            } else {
                r.v_out_nom.abs() + r.v_dropout.max(0.05) * 0.5
            };
            let tvs = if r.tvs_clamp_v > 0.0 {
                r.tvs_clamp_v
            } else {
                r.v_out_nom.abs() * 1.35
            };
            s.rail_ids.push(r.id.clone());
            s.rail_topology.push(r.topology);
            s.rail_parent_idx.push(parent_idx);
            s.rail_v_in_nom.push(r.v_in_nom.max(1.0));
            s.rail_v_out_nom.push(r.v_out_nom);
            s.rail_v_dropout.push(r.v_dropout.max(0.05));
            s.rail_pgood_min_frac.push(r.pgood_min_frac.clamp(0.5, 0.98));
            s.rail_i_max_a.push(r.i_max_a.max(0.1));
            s.rail_nom_eff.push(r.nominal_efficiency.clamp(0.3, 0.98));
            s.rail_base_load_a.push(r.base_load_a.max(0.0));
            s.rail_shutdown_k.push(r.thermal_shutdown_k.max(330.0));
            s.rail_feeds_fcc.push(r.feeds_fcc);
            s.rail_thermal_node.push(parse_thermal_node_idx(&r.thermal_node));
            s.rail_f_sw_khz.push(r.f_sw_khz.max(20.0));
            s.rail_ripple_mv_pp.push(r.ripple_mv_pp.max(0.5));
            s.rail_core_loss_w.push(r.inductor_core_loss_w.max(0.0));
            s.rail_mosfet_r_ds_20c.push(r.mosfet_r_ds_on_20c_ohm.max(0.001));
            s.rail_uvlo_v.push(uvlo);
            s.rail_tvs_clamp_v.push(tvs);
            s.rail_v_in.push(r.v_in_nom);
            s.rail_v_out.push(r.v_out_nom);
            s.rail_i_out_a.push(r.base_load_a);
            s.rail_eff_live.push(r.nominal_efficiency.clamp(0.3, 0.98));
            s.rail_waste_w.push(0.0);
            s.rail_temp_k.push(298.15);
            s.rail_pgood.push(true);
            s.rail_pgood_reset_count.push(0);
            s.rail_thermal_tripped.push(false);
            s.rail_short_to_gnd.push(false);
            s.rail_uvlo_tripped.push(false);
            s.rail_ripple_live_mv.push(r.ripple_mv_pp.max(0.5));
            s.rail_tvs_clamps.push(0);
            s.rail_sel_latched.push(false);
            s.rail_sel_current_a.push(0.0);
            s.rail_power_cycle_rem_s.push(0.0);
        }

        let find_rail = |id: Option<&str>| -> i16 {
            id.and_then(|rid| s.rail_ids.iter().position(|x| x == rid))
                .map(|i| i as i16)
                .unwrap_or(-1)
        };

        for sp in &file.sspcs {
            s.sspc_ids.push(sp.id.clone());
            s.sspc_rail_idx.push(find_rail(sp.rail_id.as_deref()));
            s.sspc_i_rated_a.push(sp.i_rated_a.max(0.2));
            s.sspc_i2t_trip.push(sp.i2t_trip_a2s.max(0.5));
            s.sspc_soft_start_s.push(sp.soft_start_s.max(0.001));
            s.sspc_latching.push(sp.latching);
            s.sspc_retry_delay_s.push(sp.retry_delay_s.max(0.1));
            s.sspc_r_ds_on.push(sp.r_ds_on_ohm.max(0.001));
            s.sspc_thermal_node.push(parse_thermal_node_idx(&sp.thermal_node));
            s.sspc_cmd_closed.push(true);
            s.sspc_closed.push(true);
            s.sspc_tripped.push(false);
            s.sspc_inrush_frac.push(1.0);
            s.sspc_current_a.push(0.0);
            s.sspc_i2t_accum.push(0.0);
            s.sspc_retry_timer_s.push(0.0);
            s.sspc_remote_telem_a.push(0.0);
            s.sspc_short_to_gnd.push(false);
        }

        for a in &file.converters {
            s.adc_ids.push(a.id.clone());
            s.adc_bits.push(a.bits.clamp(8, 24));
            s.adc_v_ref_nom.push(a.v_ref_v.max(0.5));
            s.adc_v_ref_tempco_ppm_k.push(a.v_ref_tempco_ppm_k);
            s.adc_sh_tau_s.push(a.sample_hold_tau_s.max(1e-6));
            s.adc_mux_channels.push(a.mux_channels.max(1));
            s.adc_rail_idx.push(find_rail(a.rail_id.as_deref()));
            s.adc_v_ref_live.push(a.v_ref_v.max(0.5));
        }

        for cl in &file.clocks {
            s.clk_ids.push(cl.id.clone());
            s.clk_kind.push(cl.kind);
            s.clk_freq_hz.push(cl.freq_hz.max(1_000.0));
            s.clk_ppm_per_k.push(cl.ppm_per_k);
            s.clk_ref_temp_k.push(cl.ref_temp_k);
            s.clk_pll_pull_ppm.push(cl.pll_pull_range_ppm.max(1.0));
            s.clk_rail_idx.push(find_rail(cl.rail_id.as_deref()));
            s.clk_aging_ppm_per_year.push(cl.aging_ppm_per_year.max(0.0));
            s.clk_elapsed_s.push(0.0);
            s.clk_drift_ppm.push(0.0);
            s.clk_phase_err_us.push(0.0);
            s.clk_pps_locked.push(true);
            s.clk_pll_locked.push(true);
        }

        for sup in &file.supervisors {
            s.sup_ids.push(sup.id.clone());
            s.sup_rail_idx.push(find_rail(Some(sup.monitored_rail.as_str())));
            s.sup_watchdog_ms.push(sup.watchdog_ms.max(10.0));
            s.sup_window_min_ms.push(sup.window_min_ms.max(0.0));
            s.sup_reset_pulse_ms.push(sup.reset_pulse_ms.max(10.0));
            s.sup_fpga_glue.push(sup.fpga_glue);
            s.sup_reset_asserted.push(false);
            s.sup_reset_count.push(0);
            s.sup_reset_pulse_rem_s.push(0.0);
        }

        s
    }

    /// Initiate a controlled power-cycle on a rail (clears SEL latch-up).
    #[inline]
    pub fn power_cycle_rail(&mut self, rail_idx: usize, off_duration_s: f64) {
        if rail_idx < self.rail_ids.len() {
            self.rail_power_cycle_rem_s[rail_idx] = off_duration_s.max(0.02);
            self.rail_sel_latched[rail_idx] = false;
            self.rail_sel_current_a[rail_idx] = 0.0;
        }
    }

    /// Start pre-charge contactor closing sequence for a battery group.
    #[inline]
    pub fn begin_battery_precharge(&mut self, group_idx: usize, initial_bus_cap_v: f64) {
        if group_idx < self.batt_ids.len() {
            self.batt_bus_cap_v[group_idx] = initial_bus_cap_v.max(0.0);
            self.batt_contactor_state[group_idx] = CONTACTOR_PRECHARGING;
            self.batt_peak_inrush_a[group_idx] = 0.0;
        }
    }

    #[inline]
    fn next_u64(&mut self) -> u64 {
        let mut x = self.rad_rng_state;
        if x == 0 {
            x = 0x9E37_79B9_7F4A_7C15;
        }
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.rad_rng_state = x;
        x
    }

    /// Step solar PV strings, Li-Ion BMS, chargers, rails, SSPCs, supervisors & radiation at 1 kHz.
    #[allow(clippy::too_many_arguments)]
    pub fn step_power_substep(
        &mut self,
        dt_s: f64,
        main_bus_v: f64,
        solar_in_w: f64,
        battery_soc: f64,
        thermal_node_temps_k: &[f64; 12],
        node_heat_w: &mut [f64; 12],
        anomalies: &mut HardwareAnomalyQueue,
    ) {
        // 0a. PV Solar Cell Strings with bypass & blocking diodes (I-V curve)
        let mut total_pv_w = 0.0;
        for i in 0..self.pv_ids.len() {
            let tnode = (self.pv_thermal_node[i] as usize).min(11);
            let t_cell = thermal_node_temps_k[tnode];
            let dt_k = t_cell - 298.15;
            let n_sub = self.pv_bypass_substrings[i].clamp(1, 8) as usize;
            let cells_per_sub = (self.pv_series_cells[i] as f64) / (n_sub as f64);
            let v_oc_sub = (cells_per_sub * (self.pv_voc_cell_v[i] + self.pv_voc_tempco[i] * dt_k))
                .max(0.1);
            let v_mp_sub = 0.84 * v_oc_sub;
            let i_sc_full = (self.pv_parallel_strings[i] as f64)
                * (self.pv_isc_cell_a[i] + self.pv_isc_tempco[i] * dt_k).max(0.01);
            let dust_scale = (1.0 - self.pv_dust_obscuration[i].clamp(0.0, 0.95)).max(0.05);

            // Compute each sub-string's short-circuit current
            let mut isc_sub = [0.0f64; 8];
            for j in 0..n_sub {
                isc_sub[j] = i_sc_full * self.pv_sub_illum[i][j].clamp(0.0, 1.0) * dust_scale;
            }

            // Evaluate candidate MPPT operating currents at each sub-string knee (zero alloc)
            let mut best_p = 0.0;
            let mut best_v = 0.0;
            let mut best_i = 0.0;
            let mut best_mask: u8 = 0;

            for k in 0..n_sub {
                let i_op = 0.90 * isc_sub[k];
                if i_op <= 1e-6 {
                    continue;
                }
                let mut v_sum = 0.0;
                let mut mask: u8 = 0;
                for j in 0..n_sub {
                    if isc_sub[j] + 1e-6 >= i_op {
                        v_sum += v_mp_sub;
                    } else {
                        // Shaded sub-string bypassed by its bypass diode (-V_f)
                        v_sum -= self.pv_bypass_vf[i];
                        mask |= 1u8 << j;
                    }
                }
                let v_net = (v_sum - self.pv_blocking_vf[i]).max(0.0);
                let p_cand = v_net * i_op;
                if p_cand > best_p {
                    best_p = p_cand;
                    best_v = v_net;
                    best_i = i_op;
                    best_mask = mask;
                }
            }

            self.pv_v_mppt[i] = best_v;
            self.pv_i_mppt[i] = best_i;
            self.pv_power_w[i] = best_p;
            self.pv_bypass_active_mask[i] = best_mask;
            total_pv_w += best_p;

            // Bypass diode conduction heat into solar node
            if best_mask != 0 {
                let n_byp = best_mask.count_ones() as f64;
                node_heat_w[tnode] += n_byp * self.pv_bypass_vf[i] * best_i;
            }
        }

        // 0b. Li-Ion BMS per-cell-group (balancing bleed, pre-charge inrush, short isolation)
        let n_batt = self.batt_ids.len();
        if n_batt > 0 {
            let mut min_soc = 1.0f64;
            for i in 0..n_batt {
                if !self.batt_isolated[i] && self.batt_soc[i] < min_soc {
                    min_soc = self.batt_soc[i];
                }
            }
            for i in 0..n_batt {
                let tnode = (self.batt_thermal_node[i] as usize).min(11);
                let t_k = thermal_node_temps_k[tnode];
                self.batt_ntc_temp_k[i] = t_k;
                // Cold-temperature + TID ESR increase
                let cold_mult = 1.0 + ((293.15 - t_k).max(0.0) * 0.018);
                let esr = self.batt_esr_20c[i] * cold_mult * (1.0 + 0.01 * self.tid_krad);
                self.batt_esr_live_ohm[i] = esr;

                if self.batt_short_fault[i] && !self.batt_isolated[i] {
                    self.batt_isolated[i] = true;
                    self.batt_contactor_state[i] = CONTACTOR_OPEN;
                    anomalies.push(HardwareAnomalyCode::CellGroupIsolated, i as u16);
                }

                if self.batt_isolated[i] {
                    self.batt_v_group[i] = 0.0;
                    self.batt_bleed_active[i] = false;
                    self.batt_bleed_heat_w[i] = 0.0;
                    self.batt_inrush_a[i] = 0.0;
                    continue;
                }

                let soc = self.batt_soc[i].clamp(0.0, 1.0);
                let v_oc = self.batt_nom_v[i] * (0.86 + 0.24 * soc);
                self.batt_v_group[i] = v_oc;

                // Passive balancing bleed if above pack minimum by > 1.5% SoC
                if soc > min_soc + 0.015 {
                    self.batt_bleed_active[i] = true;
                    let i_bleed = v_oc / self.batt_bleed_ohm[i];
                    let p_bleed = i_bleed * v_oc;
                    self.batt_bleed_heat_w[i] = p_bleed;
                    let d_ah = (i_bleed * dt_s) / 3600.0;
                    self.batt_soc[i] = (soc - d_ah / self.batt_cap_ah[i]).max(0.0);
                    node_heat_w[tnode] += p_bleed;
                } else {
                    self.batt_bleed_active[i] = false;
                    self.batt_bleed_heat_w[i] = 0.0;
                }

                // Main latching contactor + pre-charge inrush resistor (C_bus = 4 mF)
                match self.batt_contactor_state[i] {
                    CONTACTOR_PRECHARGING => {
                        let dv = (v_oc - self.batt_bus_cap_v[i]).max(0.0);
                        let i_in = dv / (self.batt_precharge_r_ohm[i] + esr);
                        self.batt_inrush_a[i] = i_in;
                        if i_in > self.batt_peak_inrush_a[i] {
                            self.batt_peak_inrush_a[i] = i_in;
                        }
                        let c_bus_f = 0.004;
                        self.batt_bus_cap_v[i] =
                            (self.batt_bus_cap_v[i] + (i_in / c_bus_f) * dt_s).min(v_oc);
                        node_heat_w[tnode] += i_in * i_in * self.batt_precharge_r_ohm[i];
                        if self.batt_bus_cap_v[i] >= 0.95 * v_oc {
                            self.batt_contactor_state[i] = CONTACTOR_CLOSED;
                            self.batt_inrush_a[i] = 0.0;
                        }
                    }
                    CONTACTOR_CLOSED => {
                        self.batt_bus_cap_v[i] = v_oc;
                        self.batt_inrush_a[i] = 0.0;
                    }
                    _ => {
                        self.batt_inrush_a[i] = 0.0;
                    }
                }
            }
        }

        // 0c. Radiation: SET transient pulse decay + TID monotonic accumulation
        if self.set_glitch_rem_s > 0.0 {
            self.set_glitch_rem_s = (self.set_glitch_rem_s - dt_s).max(0.0);
            if self.set_glitch_rem_s <= 0.0 {
                self.set_glitch_active = false;
                self.set_glitch_mv = 0.0;
            }
        }
        let tid_rate_s =
            (self.rad_cfg.tid_krad_per_day * self.rad_cfg.spe_flux_mult.max(0.0)) / 86_400.0;
        if tid_rate_s > 0.0 && dt_s > 0.0 {
            self.tid_krad += tid_rate_s * dt_s;
        }
        self.tid_adc_offset_mv = 0.85 * self.tid_krad;
        self.tid_mosfet_leak_ma = 0.12 * self.tid_krad;

        // 1. Chargers (MPPT vs DET)
        let eff_solar_w = if total_pv_w > 0.0 {
            solar_in_w.min(total_pv_w.max(solar_in_w))
        } else {
            solar_in_w
        };
        let n_chg = self.chg_ids.len().max(1) as f64;
        for i in 0..self.chg_ids.len() {
            let p_in = (eff_solar_w / n_chg).max(0.0);
            let tnode = (self.chg_thermal_node[i] as usize).min(11);
            match self.chg_topology[i] {
                ChargerTopology::Mppt => {
                    let load_frac = (p_in / 200.0).clamp(0.05, 1.0);
                    let eff = self.chg_peak_eff[i] * (0.94 + 0.06 * load_frac);
                    let p_out = p_in * eff;
                    let waste = p_in - p_out;
                    let shunt = if battery_soc > 0.985 {
                        (p_out * 0.6).min(self.chg_max_shunt_w[i])
                    } else {
                        0.0
                    };
                    self.chg_eff_live[i] = eff;
                    self.chg_out_w[i] = p_out - shunt;
                    self.chg_shunt_heat_w[i] = shunt;
                    node_heat_w[tnode] += waste + shunt;
                }
                ChargerTopology::Det => {
                    let eff = self.chg_peak_eff[i] * 0.91;
                    let p_out = p_in * eff;
                    let shunt = if battery_soc > 0.96 {
                        (p_out * 0.75).min(self.chg_max_shunt_w[i])
                    } else {
                        0.0
                    };
                    self.chg_eff_live[i] = eff;
                    self.chg_out_w[i] = p_out - shunt;
                    self.chg_shunt_heat_w[i] = shunt;
                    node_heat_w[tnode] += (p_in - p_out) + shunt;
                }
            }
        }

        // 2. Power Rails (DC-DC Buck/Boost & PoL LDO + MOSFET R_ds(on)(T), UVLO, TVS, SEL)
        let tid_rds_mult = 1.0 + 0.015 * self.tid_krad;
        for i in 0..self.rail_ids.len() {
            let p_idx = self.rail_parent_idx[i];
            let v_in = if p_idx >= 0 && (p_idx as usize) < self.rail_v_out.len() {
                self.rail_v_out[p_idx as usize].abs()
            } else {
                main_bus_v.max(0.0)
            };
            self.rail_v_in[i] = v_in;

            // Active power-cycle off window (e.g. triggered by FDIR to clear SEL)
            if self.rail_power_cycle_rem_s[i] > 0.0 {
                self.rail_power_cycle_rem_s[i] = (self.rail_power_cycle_rem_s[i] - dt_s).max(0.0);
                self.rail_v_out[i] = 0.0;
                self.rail_i_out_a[i] = 0.0;
                self.rail_pgood[i] = false;
                self.rail_waste_w[i] = 0.0;
                continue;
            }

            let tnode = (self.rail_thermal_node[i] as usize).min(11);
            let t_amb = thermal_node_temps_k[tnode];
            let t_reg = self.rail_temp_k[i];

            if t_reg >= self.rail_shutdown_k[i] {
                self.rail_thermal_tripped[i] = true;
            } else if t_reg < self.rail_shutdown_k[i] - 15.0 {
                self.rail_thermal_tripped[i] = false;
            }

            let v_nom_abs = self.rail_v_out_nom[i].abs();
            let sign = if self.rail_v_out_nom[i] < 0.0 { -1.0 } else { 1.0 };

            // Gate-driver UVLO check
            let uvlo_hit = v_in < self.rail_uvlo_v[i] * 0.85;
            self.rail_uvlo_tripped[i] = uvlo_hit;

            let (mut v_out_abs, i_out, eff, waste_w) =
                if self.rail_short_to_gnd[i] || self.rail_thermal_tripped[i] || uvlo_hit {
                    (0.0, 0.0, 0.0, 0.0)
                } else {
                    let sel_extra = if self.rail_sel_latched[i] {
                        self.rail_sel_current_a[i] = 6.5;
                        6.5
                    } else {
                        self.rail_sel_current_a[i] = 0.0;
                        0.0
                    };
                    let i_load =
                        (self.rail_base_load_a[i] + sel_extra + self.tid_mosfet_leak_ma * 1e-3)
                            .min(self.rail_i_max_a[i] * 1.5);
                    let r_mos = self.rail_mosfet_r_ds_20c[i]
                        * (1.0 + 0.005 * (t_reg - 293.15).max(-40.0))
                        * tid_rds_mult;
                    match self.rail_topology[i] {
                        RailTopology::PolLdo => {
                            let v_avail = (v_in - self.rail_v_dropout[i]).max(0.0);
                            let v_o = v_avail.min(v_nom_abs);
                            let p_out = v_o * i_load;
                            let p_in = v_in * i_load;
                            let eff = if p_in > 1e-6 { (p_out / p_in).clamp(0.0, 0.99) } else { 0.0 };
                            let waste = (p_in - p_out).max(0.0);
                            (v_o, i_load, eff, waste)
                        }
                        RailTopology::DcDcBuck => {
                            let v_avail = (v_in - self.rail_v_dropout[i]).max(0.0);
                            let v_o = v_avail.min(v_nom_abs);
                            let eff = self.rail_nom_eff[i];
                            let p_out = v_o * i_load;
                            let mos_loss = i_load * i_load * r_mos;
                            let core_loss = self.rail_core_loss_w[i];
                            let waste = if eff > 0.05 {
                                (p_out * (1.0 - eff) / eff).max(0.0) + mos_loss + core_loss
                            } else {
                                mos_loss + core_loss
                            };
                            (v_o, i_load, eff, waste)
                        }
                        RailTopology::DcDcBoost => {
                            let v_o = if v_in >= 3.0 { v_nom_abs } else { 0.0 };
                            let eff = self.rail_nom_eff[i];
                            let p_out = v_o * i_load;
                            let mos_loss = i_load * i_load * r_mos;
                            let core_loss = self.rail_core_loss_w[i];
                            let waste = if eff > 0.05 {
                                (p_out * (1.0 - eff) / eff).max(0.0) + mos_loss + core_loss
                            } else {
                                mos_loss + core_loss
                            };
                            (v_o, i_load, eff, waste)
                        }
                    }
                };

            // TVS / ESD transient clamping if output exceeds clamp threshold
            if v_out_abs > self.rail_tvs_clamp_v[i] && self.rail_tvs_clamp_v[i] > 0.0 {
                v_out_abs = self.rail_tvs_clamp_v[i];
                self.rail_tvs_clamps[i] = self.rail_tvs_clamps[i].saturating_add(1);
            }

            // Switching ripple amplitude scales with load & inversely with f_sw
            let ripple_mv = match self.rail_topology[i] {
                RailTopology::PolLdo => self.rail_ripple_mv_pp[i] * 0.15,
                _ => {
                    self.rail_ripple_mv_pp[i]
                        * (0.5 + 0.5 * (i_out / self.rail_i_max_a[i].max(0.1)).min(1.5))
                        * (250.0 / self.rail_f_sw_khz[i].max(20.0))
                }
            };
            self.rail_ripple_live_mv[i] = ripple_mv;

            let pgood = v_out_abs >= v_nom_abs * self.rail_pgood_min_frac[i];
            let was_pgood = self.rail_pgood[i];
            self.rail_v_out[i] = sign * v_out_abs;
            self.rail_i_out_a[i] = i_out;
            self.rail_eff_live[i] = eff;
            self.rail_waste_w[i] = waste_w;
            self.rail_pgood[i] = pgood;

            // Self-heating of regulator IC
            let d_t = (waste_w - (t_reg - t_amb) * 0.15) * (dt_s / 8.0);
            self.rail_temp_k[i] = (t_reg + d_t).clamp(100.0, 500.0);
            node_heat_w[tnode] += waste_w;

            if self.rail_sel_latched[i] {
                anomalies.push(HardwareAnomalyCode::SelLatchUp, i as u16);
            }

            if was_pgood && !pgood {
                self.rail_pgood_reset_count[i] = self.rail_pgood_reset_count[i].saturating_add(1);
                anomalies.push(HardwareAnomalyCode::LdoDropoutPgoodReset, i as u16);
            }
        }

        // 3. SSPCs / MOSFET load switches / eFuses
        for i in 0..self.sspc_ids.len() {
            let r_idx = self.sspc_rail_idx[i];
            let upstream_ok = if r_idx >= 0 && (r_idx as usize) < self.rail_pgood.len() {
                self.rail_pgood[r_idx as usize]
            } else {
                main_bus_v >= 16.0
            };

            if self.sspc_tripped[i] {
                self.sspc_closed[i] = false;
                self.sspc_inrush_frac[i] = 0.0;
                self.sspc_current_a[i] = 0.0;
                if !self.sspc_latching[i] && self.sspc_cmd_closed[i] && upstream_ok {
                    self.sspc_retry_timer_s[i] += dt_s;
                    if self.sspc_retry_timer_s[i] >= self.sspc_retry_delay_s[i] {
                        self.sspc_tripped[i] = false;
                        self.sspc_i2t_accum[i] = 0.0;
                        self.sspc_retry_timer_s[i] = 0.0;
                    }
                }
                self.sspc_remote_telem_a[i] = 0.0;
                continue;
            }

            if !self.sspc_cmd_closed[i] || !upstream_ok {
                self.sspc_closed[i] = false;
                self.sspc_inrush_frac[i] = 0.0;
                self.sspc_current_a[i] = 0.0;
                self.sspc_remote_telem_a[i] = 0.0;
                self.sspc_i2t_accum[i] = (self.sspc_i2t_accum[i] - 4.0 * dt_s).max(0.0);
                continue;
            }

            self.sspc_closed[i] = true;
            self.sspc_inrush_frac[i] =
                (self.sspc_inrush_frac[i] + dt_s / self.sspc_soft_start_s[i]).min(1.0);

            let i_actual = if self.sspc_short_to_gnd[i] {
                self.sspc_i_rated_a[i] * 8.0
            } else {
                let inrush_bump = if self.sspc_inrush_frac[i] < 1.0 { 1.35 } else { 1.0 };
                (self.sspc_current_a[i].max(self.sspc_i_rated_a[i] * 0.15)) * inrush_bump
            };
            self.sspc_current_a[i] = i_actual;
            self.sspc_remote_telem_a[i] = i_actual;

            let over = (i_actual - self.sspc_i_rated_a[i]).max(0.0);
            if over > 0.0 {
                self.sspc_i2t_accum[i] += over * over * dt_s;
                if self.sspc_i2t_accum[i] >= self.sspc_i2t_trip[i] {
                    self.sspc_tripped[i] = true;
                    self.sspc_closed[i] = false;
                    self.sspc_retry_timer_s[i] = 0.0;
                    anomalies.push(HardwareAnomalyCode::SspcTrip, i as u16);
                }
            } else {
                self.sspc_i2t_accum[i] = (self.sspc_i2t_accum[i] - 3.0 * dt_s).max(0.0);
            }

            let tnode = (self.sspc_thermal_node[i] as usize).min(11);
            let r_live = self.sspc_r_ds_on[i] * tid_rds_mult;
            node_heat_w[tnode] += i_actual * i_actual * r_live;
        }

        // 4. Window Watchdog Supervisors (with reset-pulse stretching)
        for i in 0..self.sup_ids.len() {
            let r_idx = self.sup_rail_idx[i];
            let ok = if r_idx >= 0 && (r_idx as usize) < self.rail_pgood.len() {
                self.rail_pgood[r_idx as usize]
            } else {
                main_bus_v >= 16.0
            };
            if !ok {
                if !self.sup_reset_asserted[i] {
                    self.sup_reset_count[i] = self.sup_reset_count[i].saturating_add(1);
                }
                self.sup_reset_asserted[i] = true;
                self.sup_reset_pulse_rem_s[i] = self.sup_reset_pulse_ms[i] * 1e-3;
            } else if self.sup_reset_pulse_rem_s[i] > 0.0 {
                self.sup_reset_pulse_rem_s[i] = (self.sup_reset_pulse_rem_s[i] - dt_s).max(0.0);
                self.sup_reset_asserted[i] = self.sup_reset_pulse_rem_s[i] > 0.0;
            } else {
                self.sup_reset_asserted[i] = false;
            }
        }
    }

    /// 10 Hz clock thermal + aging drift, ADC V_ref(T), and low-rate stochastic SEE checks.
    pub fn step_10hz(
        &mut self,
        dt_s: f64,
        avionics_temp_k: f64,
        anomalies: &mut HardwareAnomalyQueue,
    ) {
        // ADC V_ref(T) thermal drift
        for i in 0..self.adc_ids.len() {
            let dt_k = avionics_temp_k - 298.15;
            let scale = 1.0 + (self.adc_v_ref_tempco_ppm_k[i] * 1e-6) * dt_k;
            self.adc_v_ref_live[i] = (self.adc_v_ref_nom[i] * scale).max(0.1);
        }

        // TCXO / OCXO clock ppm(T) + aging drift & PLL lock
        for i in 0..self.clk_ids.len() {
            self.clk_elapsed_s[i] += dt_s.max(0.0);
            let years = self.clk_elapsed_s[i] / 31_557_600.0;
            let dt_k = avionics_temp_k - self.clk_ref_temp_k[i];
            let thermal_ppm = match self.clk_kind[i] {
                ClockKind::Ocxo => self.clk_ppm_per_k[i] * dt_k * 0.08,
                ClockKind::Tcxo => self.clk_ppm_per_k[i] * dt_k,
            };
            let ppm = thermal_ppm + self.clk_aging_ppm_per_year[i] * years;
            self.clk_drift_ppm[i] = ppm;
            self.clk_phase_err_us[i] += ppm * dt_s;
            let locked = ppm.abs() <= self.clk_pll_pull_ppm[i];
            if self.clk_pll_locked[i] && !locked {
                anomalies.push(HardwareAnomalyCode::ClockPllUnlock, i as u16);
            }
            self.clk_pll_locked[i] = locked;
            self.clk_pps_locked[i] = locked;
        }

        // Rare seeded stochastic SET / SEL driven by SPE / cosmic-ray flux
        let flux = self.rad_cfg.spe_flux_mult.max(0.0);
        if flux > 0.0 && dt_s > 0.0 {
            let p_set = (self.rad_cfg.set_rate_per_day * flux * dt_s / 86_400.0).min(0.25);
            let u1 = (self.next_u64() as f64) / (u64::MAX as f64);
            if u1 < p_set && !self.set_glitch_active {
                self.set_glitch_active = true;
                self.set_glitch_mv = 45.0;
                self.set_glitch_rem_s = 0.015;
                self.set_event_count = self.set_event_count.saturating_add(1);
                anomalies.push(HardwareAnomalyCode::SetGlitch, 0);
            }
            let p_sel = (self.rad_cfg.sel_rate_per_day * flux * dt_s / 86_400.0).min(0.05);
            let u2 = (self.next_u64() as f64) / (u64::MAX as f64);
            if u2 < p_sel && !self.rail_ids.is_empty() {
                let idx = (self.next_u64() as usize) % self.rail_ids.len();
                if !self.rail_sel_latched[idx] {
                    self.rail_sel_latched[idx] = true;
                    self.rail_sel_current_a[idx] = 6.5;
                    self.sel_event_count = self.sel_event_count.saturating_add(1);
                    anomalies.push(HardwareAnomalyCode::SelLatchUp, idx as u16);
                }
            }
        }
    }

    /// Quantize an analog voltage through a configured ADC (includes TID offset + active SET pulse).
    #[inline]
    pub fn quantize_adc(&self, adc_idx: i16, v_in: f64) -> (u32, f64) {
        if adc_idx < 0 || (adc_idx as usize) >= self.adc_ids.len() {
            return (0, v_in);
        }
        let i = adc_idx as usize;
        let bits = self.adc_bits[i].clamp(8, 24);
        let max_code = (1u64 << bits) - 1;
        let v_ref = self.adc_v_ref_live[i].max(0.1);
        let v_eff = v_in
            + self.tid_adc_offset_mv * 1e-3
            + if self.set_glitch_active {
                self.set_glitch_mv * 1e-3
            } else {
                0.0
            };
        let norm = (v_eff / v_ref).clamp(0.0, 1.0);
        let code = (norm * (max_code as f64)).round() as u32;
        let v_quant = (code as f64 / max_code as f64) * v_ref;
        (code, v_quant)
    }

    /// Returns true if any FCC-feeding rail has lost PGOOD.
    #[inline]
    pub fn any_fcc_rail_reset(&self) -> bool {
        for i in 0..self.rail_ids.len() {
            if self.rail_feeds_fcc[i] && !self.rail_pgood[i] {
                return true;
            }
        }
        false
    }
}
