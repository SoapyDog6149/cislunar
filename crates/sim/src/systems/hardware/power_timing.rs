//! Flat SoA power electronics, signal conditioning, and timing:
//! - MPPT / DET solar chargers (efficiency curve, tracking ripple, shunt dump heat)
//! - DC-DC buck/boost & PoL LDOs (sag dropout, thermal shutdown, PGOOD reset lines)
//! - SSPCs / MOSFET load switches / eFuses (inrush soft-start, I^2 t trip, latching vs auto-retry)
//! - ADCs / DACs / Muxes (12/16/24-bit quantization, V_ref(T) drift, S&H lag)
//! - TCXO / OCXO clocks (ppm(T) drift, 1PPS / PLL sync lock)

use serde::{Deserialize, Serialize};

use super::faults::{HardwareAnomalyCode, HardwareAnomalyQueue};
use super::schema::{
    parse_thermal_node_idx, ChargerTopology, ClockKind, ElectronicsFile, RailTopology,
};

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
    pub clk_drift_ppm: Vec<f64>,
    pub clk_phase_err_us: Vec<f64>,
    pub clk_pps_locked: Vec<bool>,
    pub clk_pll_locked: Vec<bool>,

    // FCC Supervisors / FPGA glue
    pub sup_ids: Vec<String>,
    pub sup_rail_idx: Vec<i16>,
    pub sup_watchdog_ms: Vec<f64>,
    pub sup_fpga_glue: Vec<bool>,
    pub sup_reset_asserted: Vec<bool>,
    pub sup_reset_count: Vec<u32>,
}

impl PowerTimingSoa {
    pub fn compile(file: &ElectronicsFile) -> Self {
        let mut s = Self::default();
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

        for r in &file.regulators {
            let parent_idx = r
                .parent_rail
                .as_deref()
                .and_then(|pid| file.regulators.iter().position(|x| x.id == pid))
                .map(|i| i as i16)
                .unwrap_or(-1);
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
        }

        let find_rail = |id: Option<&str>| -> i16 {
            id.and_then(|rid| s.rail_ids.iter().position(|x| x == rid))
                .map(|i| i as i16)
                .unwrap_or(-1)
        };

        for sp in &file.sspcs {
            s.sspc_ids.push(sp.id.clone());
            s.sspc_rail_idx.push(find_rail(sp.rail_id.as_deref()));
            s.sspc_i_rated_a.push(sp.i_rated_a.max(0.1));
            s.sspc_i2t_trip.push(sp.i2t_trip_a2s.max(0.05));
            s.sspc_soft_start_s.push(sp.soft_start_s.max(0.001));
            s.sspc_latching.push(sp.latching);
            s.sspc_retry_delay_s.push(sp.retry_delay_s.max(0.05));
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

        for adc in &file.converters {
            s.adc_ids.push(adc.id.clone());
            s.adc_bits.push(adc.bits.clamp(8, 24));
            s.adc_v_ref_nom.push(adc.v_ref_v.max(0.5));
            s.adc_v_ref_tempco_ppm_k.push(adc.v_ref_tempco_ppm_k);
            s.adc_sh_tau_s.push(adc.sample_hold_tau_s.max(1e-6));
            s.adc_mux_channels.push(adc.mux_channels.max(1));
            s.adc_rail_idx.push(find_rail(adc.rail_id.as_deref()));
            s.adc_v_ref_live.push(adc.v_ref_v.max(0.5));
        }

        for clk in &file.clocks {
            s.clk_ids.push(clk.id.clone());
            s.clk_kind.push(clk.kind);
            s.clk_freq_hz.push(clk.freq_hz.max(1e3));
            s.clk_ppm_per_k.push(clk.ppm_per_k);
            s.clk_ref_temp_k.push(clk.ref_temp_k);
            s.clk_pll_pull_ppm.push(clk.pll_pull_range_ppm.max(1.0));
            s.clk_rail_idx.push(find_rail(clk.rail_id.as_deref()));
            s.clk_drift_ppm.push(0.0);
            s.clk_phase_err_us.push(0.0);
            s.clk_pps_locked.push(true);
            s.clk_pll_locked.push(true);
        }

        for sup in &file.supervisors {
            s.sup_ids.push(sup.id.clone());
            s.sup_rail_idx.push(find_rail(Some(sup.monitored_rail.as_str())));
            s.sup_watchdog_ms.push(sup.watchdog_ms.max(10.0));
            s.sup_fpga_glue.push(sup.fpga_glue);
            s.sup_reset_asserted.push(false);
            s.sup_reset_count.push(0);
        }

        s
    }

    /// 1 kHz (or average-mode) power rails + SSPC substep. Zero heap allocations.
    pub fn step_power_substep(
        &mut self,
        dt_s: f64,
        main_bus_v: f64,
        solar_in_w: f64,
        battery_soc: f64,
        thermal_node_temps_k: &[f64; 12],
        node_heat_out_w: &mut [f64; 12],
        anomalies: &mut HardwareAnomalyQueue,
    ) {
        if dt_s <= 0.0 {
            return;
        }

        // 1. Solar Chargers (MPPT / DET)
        let n_chg = self.chg_ids.len();
        if n_chg > 0 {
            let per_chg_w = solar_in_w.max(0.0) / (n_chg as f64);
            for i in 0..n_chg {
                let load_frac = (per_chg_w / 250.0).clamp(0.05, 1.0);
                // Efficiency rolls off slightly at very light load
                let eff = (self.chg_peak_eff[i] * (0.92 + 0.08 * load_frac.sqrt())).clamp(0.5, 0.99);
                self.chg_eff_live[i] = eff;
                let shunt_w = if battery_soc > 0.985 && self.chg_topology[i] == ChargerTopology::Det {
                    (per_chg_w * 0.65).min(self.chg_max_shunt_w[i])
                } else if battery_soc > 0.995 {
                    (per_chg_w * 0.35).min(self.chg_max_shunt_w[i])
                } else {
                    0.0
                };
                let conv_loss = per_chg_w * (1.0 - eff);
                self.chg_shunt_heat_w[i] = shunt_w + conv_loss;
                self.chg_out_w[i] = (per_chg_w * eff - shunt_w).max(0.0);
                let tn = (self.chg_thermal_node[i] as usize).min(11);
                node_heat_out_w[tn] += self.chg_shunt_heat_w[i];
            }
        }

        // 2. Power Rails (DC-DC Buck/Boost & PoL LDO) in topological order
        for i in 0..self.rail_ids.len() {
            let pidx = self.rail_parent_idx[i];
            let v_in = if pidx >= 0 && (pidx as usize) < self.rail_v_out.len() {
                if self.rail_pgood[pidx as usize] {
                    self.rail_v_out[pidx as usize]
                } else {
                    self.rail_v_out[pidx as usize] * 0.5
                }
            } else {
                main_bus_v
            };
            self.rail_v_in[i] = v_in;

            let tn = (self.rail_thermal_node[i] as usize).min(11);
            let amb_t = thermal_node_temps_k[tn].clamp(50.0, 600.0);

            if self.rail_temp_k[i] >= self.rail_shutdown_k[i] {
                self.rail_thermal_tripped[i] = true;
            } else if self.rail_temp_k[i] < self.rail_shutdown_k[i] - 15.0 && !self.rail_short_to_gnd[i] {
                // Auto-clear thermal trip only when cooled unless latched via explicit fault
            }

            let prev_pgood = self.rail_pgood[i];
            let v_nom_abs = self.rail_v_out_nom[i].abs().max(0.5);
            let sign = if self.rail_v_out_nom[i] < 0.0 { -1.0 } else { 1.0 };

            let (v_out_abs, i_out, p_waste, eff_live) =
                if self.rail_short_to_gnd[i] || self.rail_thermal_tripped[i] {
                    let i_sc = if self.rail_short_to_gnd[i] {
                        self.rail_i_max_a[i] * 1.5
                    } else {
                        0.0
                    };
                    (0.0, i_sc, (v_in * i_sc * 0.35).min(80.0), 0.0)
                } else {
                    let i_load = self.rail_i_out_a[i].max(self.rail_base_load_a[i]).min(self.rail_i_max_a[i]);
                    match self.rail_topology[i] {
                        RailTopology::PolLdo => {
                            // LDO sag dropout: if v_in < v_out_nom + v_dropout, output tracks v_in - v_dropout
                            let v_avail = (v_in - self.rail_v_dropout[i]).max(0.0);
                            let v_o = v_avail.min(v_nom_abs);
                            let p_loss = ((v_in - v_o).max(0.0) * i_load).clamp(0.0, 120.0);
                            let eff = if v_in > 0.1 { (v_o / v_in).clamp(0.0, 0.98) } else { 0.0 };
                            (v_o, i_load, p_loss, eff)
                        }
                        RailTopology::DcDcBuck => {
                            let v_avail = (v_in - self.rail_v_dropout[i]).max(0.0);
                            let v_o = v_avail.min(v_nom_abs);
                            let lf = (i_load / self.rail_i_max_a[i]).clamp(0.05, 1.0);
                            let eff = (self.rail_nom_eff[i] * (0.86 + 0.14 * lf.sqrt())).clamp(0.4, 0.97);
                            let p_out = v_o * i_load;
                            let p_loss = (p_out * (1.0 / eff - 1.0)).clamp(0.0, 150.0);
                            (v_o, i_load, p_loss, eff)
                        }
                        RailTopology::DcDcBoost => {
                            let v_o = if v_in < 3.0 { 0.0 } else { v_nom_abs };
                            let eff = self.rail_nom_eff[i].clamp(0.5, 0.96);
                            let p_out = v_o * i_load;
                            let p_loss = (p_out * (1.0 / eff - 1.0)).clamp(0.0, 150.0);
                            (v_o, i_load, p_loss, eff)
                        }
                    }
                };

            self.rail_v_out[i] = sign * v_out_abs;
            self.rail_i_out_a[i] = i_out;
            self.rail_eff_live[i] = eff_live;
            self.rail_waste_w[i] = p_waste;

            // Local thermal RC node for the regulator die
            let dt_reg = ((p_waste - 0.35 * (self.rail_temp_k[i] - amb_t)) / 8.0) * dt_s;
            self.rail_temp_k[i] = (self.rail_temp_k[i] + dt_reg).clamp(60.0, 520.0);
            node_heat_out_w[tn] += p_waste;

            let pgood = !self.rail_thermal_tripped[i]
                && !self.rail_short_to_gnd[i]
                && (v_out_abs >= v_nom_abs * self.rail_pgood_min_frac[i]);
            self.rail_pgood[i] = pgood;
            if prev_pgood && !pgood {
                self.rail_pgood_reset_count[i] = self.rail_pgood_reset_count[i].saturating_add(1);
                anomalies.push(HardwareAnomalyCode::LdoDropoutPgoodReset, i as u16);
            }
        }

        // 3. SSPCs / MOSFET load switches / eFuses
        for i in 0..self.sspc_ids.len() {
            let ridx = self.sspc_rail_idx[i];
            let rail_ok = if ridx >= 0 && (ridx as usize) < self.rail_pgood.len() {
                self.rail_pgood[ridx as usize]
            } else {
                main_bus_v > 14.0
            };

            if self.sspc_tripped[i] {
                self.sspc_closed[i] = false;
                self.sspc_inrush_frac[i] = 0.0;
                self.sspc_current_a[i] = 0.0;
                if !self.sspc_latching[i] && self.sspc_cmd_closed[i] && rail_ok {
                    self.sspc_retry_timer_s[i] += dt_s;
                    if self.sspc_retry_timer_s[i] >= self.sspc_retry_delay_s[i] {
                        self.sspc_tripped[i] = false;
                        self.sspc_i2t_accum[i] = 0.0;
                        self.sspc_retry_timer_s[i] = 0.0;
                    }
                }
            } else if !self.sspc_cmd_closed[i] || !rail_ok {
                self.sspc_closed[i] = false;
                self.sspc_inrush_frac[i] = 0.0;
                self.sspc_current_a[i] = 0.0;
            } else {
                self.sspc_closed[i] = true;
                self.sspc_inrush_frac[i] =
                    (self.sspc_inrush_frac[i] + dt_s / self.sspc_soft_start_s[i]).min(1.0);
                let cur = if self.sspc_short_to_gnd[i] {
                    self.sspc_i_rated_a[i] * 6.0
                } else {
                    self.sspc_current_a[i].abs()
                };
                self.sspc_current_a[i] = cur;
                let excess = (cur - self.sspc_i_rated_a[i]).max(0.0);
                if excess > 0.0 {
                    self.sspc_i2t_accum[i] += excess * excess * dt_s;
                    if self.sspc_i2t_accum[i] >= self.sspc_i2t_trip[i] {
                        self.sspc_tripped[i] = true;
                        self.sspc_closed[i] = false;
                        self.sspc_retry_timer_s[i] = 0.0;
                        anomalies.push(HardwareAnomalyCode::SspcTrip, i as u16);
                    }
                } else {
                    self.sspc_i2t_accum[i] = (self.sspc_i2t_accum[i] * (-dt_s * 1.5).exp()).max(0.0);
                }
                let p_loss = (cur * cur * self.sspc_r_ds_on[i]).clamp(0.0, 60.0);
                let tn = (self.sspc_thermal_node[i] as usize).min(11);
                node_heat_out_w[tn] += p_loss;
            }
            self.sspc_remote_telem_a[i] = self.sspc_current_a[i];
        }

        // 4. FCC Supervisors
        for i in 0..self.sup_ids.len() {
            let ridx = self.sup_rail_idx[i];
            let pgood = if ridx >= 0 && (ridx as usize) < self.rail_pgood.len() {
                self.rail_pgood[ridx as usize]
            } else {
                true
            };
            let prev_rst = self.sup_reset_asserted[i];
            self.sup_reset_asserted[i] = !pgood;
            if !prev_rst && self.sup_reset_asserted[i] {
                self.sup_reset_count[i] = self.sup_reset_count[i].saturating_add(1);
            }
        }
    }

    /// 10 Hz clock drift & ADC V_ref(T) update. Zero heap allocations.
    pub fn step_10hz(
        &mut self,
        dt_s: f64,
        avionics_temp_k: f64,
        anomalies: &mut HardwareAnomalyQueue,
    ) {
        let dt_ref = avionics_temp_k - 293.15;
        for i in 0..self.adc_ids.len() {
            let drift_frac = (self.adc_v_ref_tempco_ppm_k[i] * 1e-6) * dt_ref;
            self.adc_v_ref_live[i] = (self.adc_v_ref_nom[i] * (1.0 + drift_frac)).max(0.1);
        }

        for i in 0..self.clk_ids.len() {
            let ridx = self.clk_rail_idx[i];
            let powered = if ridx >= 0 && (ridx as usize) < self.rail_pgood.len() {
                self.rail_pgood[ridx as usize]
            } else {
                true
            };
            let d_t = avionics_temp_k - self.clk_ref_temp_k[i];
            let drift_ppm = match self.clk_kind[i] {
                ClockKind::Ocxo => self.clk_ppm_per_k[i] * d_t * 0.15,
                ClockKind::Tcxo => self.clk_ppm_per_k[i] * d_t,
            };
            self.clk_drift_ppm[i] = drift_ppm;
            self.clk_phase_err_us[i] += drift_ppm * dt_s;
            let prev_pll = self.clk_pll_locked[i];
            let pll_ok = powered && drift_ppm.abs() <= self.clk_pll_pull_ppm[i];
            self.clk_pll_locked[i] = pll_ok;
            self.clk_pps_locked[i] = pll_ok;
            if prev_pll && !pll_ok {
                anomalies.push(HardwareAnomalyCode::ClockPllUnlock, i as u16);
            }
        }
    }

    /// Quantize an input voltage on ADC `adc_idx` with live `V_ref(T)`.
    #[inline]
    pub fn quantize_adc(&self, adc_idx: i16, v_in: f64) -> (u32, f64) {
        if adc_idx < 0 || (adc_idx as usize) >= self.adc_ids.len() {
            return (0, v_in);
        }
        let i = adc_idx as usize;
        let v_ref = self.adc_v_ref_live[i].max(0.1);
        let max_code = ((1u64 << self.adc_bits[i]) - 1) as u32;
        let frac = (v_in / v_ref).clamp(0.0, 1.0);
        let code = (frac * max_code as f64).round() as u32;
        let v_quant = (code as f64 / max_code as f64) * v_ref;
        (code, v_quant)
    }

    /// Returns true if any FCC-feeding power rail has lost PGOOD.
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
