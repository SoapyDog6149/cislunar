//! Flat SoA RF Front-End (SSPA/TWTA, LNA NF(T), waveguide loss, RF switch matrix, Doppler rate)
//! and Pyro Ordnance Bus (bridgewire continuity test, arming/safe-plug relays, dual-string A/B
//! firing capacitor bank 1/2 C V^2 charge/discharge curve).

use serde::{Deserialize, Serialize};

use super::faults::{HardwareAnomalyCode, HardwareAnomalyQueue};
use super::schema::{parse_thermal_node_idx, RfAmpKind, RfPyroFile};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum PyroContinuity {
    Healthy,
    Open,
    Short,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RfPyroSoa {
    // RF Power Amplifiers (SSPA / TWTA)
    pub amp_ids: Vec<String>,
    pub amp_kind: Vec<RfAmpKind>,
    pub amp_p_rf_max_w: Vec<f64>,
    pub amp_backoff_db: Vec<f64>,
    pub amp_pae_max: Vec<f64>,
    pub amp_rail_idx: Vec<i16>,
    pub amp_thermal_node: Vec<u8>,
    pub amp_enabled: Vec<bool>,
    pub amp_pae_live: Vec<f64>,
    pub amp_p_rf_out_w: Vec<f64>,
    pub amp_p_dc_in_w: Vec<f64>,
    pub amp_waste_heat_w: Vec<f64>,

    // LNAs
    pub lna_ids: Vec<String>,
    pub lna_nf_ref_db: Vec<f64>,
    pub lna_gain_db: Vec<f64>,
    pub lna_thermal_node: Vec<u8>,
    pub lna_nf_live_db: Vec<f64>,

    // Waveguides / Coax
    pub wg_ids: Vec<String>,
    pub wg_loss_db_per_m: Vec<f64>,
    pub wg_length_m: Vec<f64>,
    pub wg_total_loss_db: Vec<f64>,

    // RF Switch Matrix & Doppler Tracking
    pub sw_ids: Vec<String>,
    pub sw_insertion_loss_db: Vec<f64>,
    pub sw_selected_antenna: Vec<u8>,
    pub sw_doppler_hz: Vec<f64>,
    pub sw_doppler_rate_hz_s: Vec<f64>,
    pub sw_carrier_locked: Vec<bool>,

    // Dual-String A/B Pyro Capacitor Banks
    pub bank_ids: Vec<String>,
    pub bank_string_id: Vec<u8>,
    pub bank_cap_f: Vec<f64>,
    pub bank_v_target_v: Vec<f64>,
    pub bank_r_charge_ohm: Vec<f64>,
    pub bank_r_discharge_ohm: Vec<f64>,
    pub bank_rail_idx: Vec<i16>,
    pub bank_safe_plug_removed: Vec<bool>,
    pub bank_armed: Vec<bool>,
    pub bank_firing: Vec<bool>,
    pub bank_v_cap_v: Vec<f64>,
    pub bank_energy_j: Vec<f64>,

    // Pyro Initiators (Bridgewire continuity & firing)
    pub init_ids: Vec<String>,
    pub init_bank_idx: Vec<i16>,
    pub init_bw_nom_ohm: Vec<f64>,
    pub init_bw_live_ohm: Vec<f64>,
    pub init_fire_energy_req_j: Vec<f64>,
    pub init_continuity: Vec<PyroContinuity>,
    pub init_fired: Vec<bool>,
    pub init_fire_cmd: Vec<bool>,
}

impl RfPyroSoa {
    pub fn compile(file: &RfPyroFile, find_rail: impl Fn(Option<&str>) -> i16) -> Self {
        let mut s = Self::default();
        for a in &file.rf_amps {
            s.amp_ids.push(a.id.clone());
            s.amp_kind.push(a.kind);
            s.amp_p_rf_max_w.push(a.p_rf_max_w.max(0.5));
            s.amp_backoff_db.push(a.backoff_db.max(0.0));
            s.amp_pae_max.push(a.pae_max.clamp(0.1, 0.75));
            s.amp_rail_idx.push(find_rail(a.rail_id.as_deref()));
            s.amp_thermal_node.push(parse_thermal_node_idx(&a.thermal_node));
            s.amp_enabled.push(true);
            s.amp_pae_live.push(a.pae_max.clamp(0.1, 0.75));
            s.amp_p_rf_out_w.push(0.0);
            s.amp_p_dc_in_w.push(0.0);
            s.amp_waste_heat_w.push(0.0);
        }

        for l in &file.lnas {
            s.lna_ids.push(l.id.clone());
            s.lna_nf_ref_db.push(l.nf_ref_db.max(0.2));
            s.lna_gain_db.push(l.gain_db);
            s.lna_thermal_node.push(parse_thermal_node_idx(&l.thermal_node));
            s.lna_nf_live_db.push(l.nf_ref_db.max(0.2));
        }

        for w in &file.waveguides {
            s.wg_ids.push(w.id.clone());
            s.wg_loss_db_per_m.push(w.loss_db_per_m.max(0.0));
            s.wg_length_m.push(w.length_m.max(0.05));
            s.wg_total_loss_db.push(w.loss_db_per_m.max(0.0) * w.length_m.max(0.05));
        }

        for sw in &file.rf_switches {
            s.sw_ids.push(sw.id.clone());
            s.sw_insertion_loss_db.push(sw.insertion_loss_db.max(0.0));
            s.sw_selected_antenna.push(sw.default_antenna);
            s.sw_doppler_hz.push(0.0);
            s.sw_doppler_rate_hz_s.push(0.0);
            s.sw_carrier_locked.push(true);
        }

        for b in &file.pyro_banks {
            s.bank_ids.push(b.id.clone());
            s.bank_string_id.push(b.string_id);
            s.bank_cap_f.push(b.capacitance_f.max(1e-5));
            s.bank_v_target_v.push(b.v_charge_target_v.max(5.0));
            s.bank_r_charge_ohm.push(b.r_charge_ohm.max(0.5));
            s.bank_r_discharge_ohm.push(b.r_discharge_ohm.max(0.1));
            s.bank_rail_idx.push(find_rail(b.rail_id.as_deref()));
            s.bank_safe_plug_removed.push(b.safe_plug_removed);
            s.bank_armed.push(false);
            s.bank_firing.push(false);
            s.bank_v_cap_v.push(0.0);
            s.bank_energy_j.push(0.0);
        }

        for p in &file.pyro_initiators {
            let bidx = file
                .pyro_banks
                .iter()
                .position(|b| b.id == p.bank_id)
                .map(|i| i as i16)
                .unwrap_or(-1);
            s.init_ids.push(p.id.clone());
            s.init_bank_idx.push(bidx);
            s.init_bw_nom_ohm.push(p.bridgewire_nom_ohm.max(0.2));
            s.init_bw_live_ohm.push(p.bridgewire_nom_ohm.max(0.2));
            s.init_fire_energy_req_j.push(p.fire_energy_req_j.max(0.02));
            s.init_continuity.push(PyroContinuity::Healthy);
            s.init_fired.push(false);
            s.init_fire_cmd.push(false);
        }

        s
    }

    /// 1 kHz (or average-mode) pyro firing capacitor bank 1/2 C V^2 charge/discharge & continuity test.
    pub fn step_pyro_substep(
        &mut self,
        dt_s: f64,
        main_bus_v: f64,
        rail_v: &[f64],
        rail_pgood: &[bool],
        anomalies: &mut HardwareAnomalyQueue,
    ) {
        if dt_s <= 0.0 {
            return;
        }

        // Update continuity check on each bridgewire
        for i in 0..self.init_ids.len() {
            let r = self.init_bw_live_ohm[i];
            let prev = self.init_continuity[i];
            let cont = if r > 100.0 || !r.is_finite() {
                PyroContinuity::Open
            } else if r < 0.15 {
                PyroContinuity::Short
            } else {
                PyroContinuity::Healthy
            };
            self.init_continuity[i] = cont;
            if prev == PyroContinuity::Healthy && cont != PyroContinuity::Healthy && !self.init_fired[i] {
                anomalies.push(HardwareAnomalyCode::PyroContinuityFault, i as u16);
            }
        }

        // Charge / discharge pyro capacitor banks
        for b in 0..self.bank_ids.len() {
            let ridx = self.bank_rail_idx[b];
            let v_sup = if ridx >= 0 && (ridx as usize) < rail_v.len() {
                if rail_pgood[ridx as usize] { rail_v[ridx as usize] } else { 0.0 }
            } else {
                main_bus_v
            };

            let c = self.bank_cap_f[b];
            if self.bank_firing[b] {
                // Exponential RC discharge through bridgewire + discharge impedance
                let tau_dis = (self.bank_r_discharge_ohm[b] * c).max(1e-4);
                let v_prev = self.bank_v_cap_v[b];
                let v_new = v_prev * (-dt_s / tau_dis).exp();
                let e_prev = 0.5 * c * v_prev * v_prev;
                let e_new = 0.5 * c * v_new * v_new;
                let e_delivered = (e_prev - e_new).max(0.0);
                self.bank_v_cap_v[b] = v_new;
                self.bank_energy_j[b] = e_new;

                // Check if any commanded initiator on this bank fires
                for p in 0..self.init_ids.len() {
                    if self.init_bank_idx[p] == b as i16
                        && self.init_fire_cmd[p]
                        && !self.init_fired[p]
                        && self.init_continuity[p] == PyroContinuity::Healthy
                        && e_delivered + e_prev >= self.init_fire_energy_req_j[p]
                    {
                        self.init_fired[p] = true;
                        self.init_fire_cmd[p] = false;
                        // Post-fire bridgewire opens cleanly
                        self.init_bw_live_ohm[p] = 1.0e6;
                        self.init_continuity[p] = PyroContinuity::Open;
                    }
                }
                if v_new < 1.0 {
                    self.bank_firing[b] = false;
                }
            } else if self.bank_armed[b] && self.bank_safe_plug_removed[b] && v_sup > 5.0 {
                let v_tgt = self.bank_v_target_v[b].min(v_sup);
                let tau_chg = (self.bank_r_charge_ohm[b] * c).max(1e-3);
                let alpha = 1.0 - (-dt_s / tau_chg).exp();
                self.bank_v_cap_v[b] += alpha * (v_tgt - self.bank_v_cap_v[b]);
                self.bank_energy_j[b] = 0.5 * c * self.bank_v_cap_v[b] * self.bank_v_cap_v[b];

                // Trigger discharge if any healthy initiator on this bank is commanded
                for p in 0..self.init_ids.len() {
                    if self.init_bank_idx[p] == b as i16
                        && self.init_fire_cmd[p]
                        && !self.init_fired[p]
                        && self.init_continuity[p] == PyroContinuity::Healthy
                        && self.bank_energy_j[b] >= self.init_fire_energy_req_j[p]
                    {
                        self.bank_firing[b] = true;
                    }
                }
            } else {
                // Bleed resistor slow discharge when disarmed
                let tau_bleed = (2000.0 * c).max(0.5);
                self.bank_v_cap_v[b] *= (-dt_s / tau_bleed).exp();
                self.bank_energy_j[b] = 0.5 * c * self.bank_v_cap_v[b] * self.bank_v_cap_v[b];
            }
        }
    }

    /// 10 Hz RF front-end (SSPA/TWTA PAE & waste heat, LNA NF(T), Doppler tracking). Zero heap allocations.
    pub fn step_rf_10hz(
        &mut self,
        tx_active: bool,
        rail_pgood: &[bool],
        radial_vel_mps: f64,
        radial_accel_mps2: f64,
        thermal_node_temps_k: &[f64; 12],
        node_heat_out_w: &mut [f64; 12],
    ) {
        // SSPA / TWTA
        for i in 0..self.amp_ids.len() {
            let ridx = self.amp_rail_idx[i];
            let powered = if ridx >= 0 && (ridx as usize) < rail_pgood.len() {
                rail_pgood[ridx as usize]
            } else {
                true
            };
            if tx_active && self.amp_enabled[i] && powered {
                let bo = self.amp_backoff_db[i];
                let p_rf = self.amp_p_rf_max_w[i] * 10.0_f64.powf(-bo / 10.0);
                // PAE drops with output back-off (~sqrt power ratio for class AB / TWTA)
                let pae = (self.amp_pae_max[i] * 10.0_f64.powf(-bo / 20.0)).clamp(0.05, 0.75);
                let p_dc = p_rf / pae;
                let waste = (p_dc - p_rf).max(0.0);
                self.amp_pae_live[i] = pae;
                self.amp_p_rf_out_w[i] = p_rf;
                self.amp_p_dc_in_w[i] = p_dc;
                self.amp_waste_heat_w[i] = waste;
                let tn = (self.amp_thermal_node[i] as usize).min(11);
                node_heat_out_w[tn] += waste;
            } else {
                self.amp_p_rf_out_w[i] = 0.0;
                self.amp_p_dc_in_w[i] = 0.0;
                self.amp_waste_heat_w[i] = 0.0;
            }
        }

        // LNA NF(T): Noise figure scales with physical temperature vs 290 K
        for i in 0..self.lna_ids.len() {
            let tn = (self.lna_thermal_node[i] as usize).min(11);
            let t_k = thermal_node_temps_k[tn].clamp(50.0, 450.0);
            let f_ref = 10.0_f64.powf(self.lna_nf_ref_db[i] / 10.0);
            let f_live = 1.0 + (f_ref - 1.0) * (t_k / 290.0);
            self.lna_nf_live_db[i] = 10.0 * f_live.max(1.01).log10();
        }

        // RF Switch Matrix & X-band (8.4 GHz) Doppler rate tracking
        const F_CARRIER_HZ: f64 = 8.4e9;
        const C_MPS: f64 = 299_792_458.0;
        let dopp = -(radial_vel_mps / C_MPS) * F_CARRIER_HZ;
        let dopp_rate = -(radial_accel_mps2 / C_MPS) * F_CARRIER_HZ;
        for i in 0..self.sw_ids.len() {
            self.sw_doppler_hz[i] = dopp;
            self.sw_doppler_rate_hz_s[i] = dopp_rate;
            self.sw_carrier_locked[i] = dopp_rate.abs() < 450.0;
        }
    }
}
