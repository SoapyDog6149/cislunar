//! Flat SoA RF front-end (10 Hz) and dual-string pyro ordnance cap-banks & bridgewires (1 kHz).
//! Phase 13 Stage 2:
//! - Lunar-surface low-elevation multipath fading (< 500 m HAT)
//! - Carrier-loop lock/pull-in dynamics
//! - SSPA P1dB compression & IM3 intermodulation back-off

use serde::{Deserialize, Serialize};

use super::faults::{HardwareAnomalyCode, HardwareAnomalyQueue};
use super::schema::{parse_thermal_node_idx, RfAmpKind, RfPyroFile};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum PyroContinuity {
    Healthy,
    Open,
    Short,
    Fired,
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
    #[serde(default)]
    pub amp_p1db_w: Vec<f64>,
    #[serde(default)]
    pub amp_im3_backoff_db: Vec<f64>,
    pub amp_p_rf_out_w: Vec<f64>,
    pub amp_p_dc_in_w: Vec<f64>,
    pub amp_waste_heat_w: Vec<f64>,
    #[serde(default)]
    pub amp_in_compression: Vec<bool>,
    #[serde(default)]
    pub amp_im3_dbc: Vec<f64>,

    // LNAs
    pub lna_ids: Vec<String>,
    pub lna_nf_ref_db: Vec<f64>,
    pub lna_gain_db: Vec<f64>,
    pub lna_thermal_node: Vec<u8>,
    #[serde(default)]
    pub lna_carrier_pull_in_hz: Vec<f64>,
    pub lna_nf_live_db: Vec<f64>,
    pub lna_t_sys_k: Vec<f64>,
    #[serde(default)]
    pub lna_carrier_locked: Vec<bool>,
    #[serde(default)]
    pub lna_carrier_phase_err_rad: Vec<f64>,

    // Waveguides & Switches
    pub wg_total_loss_db: f64,
    pub sw_insertion_loss_db: f64,
    pub sw_active_antenna: u8,
    pub doppler_shift_hz: f64,
    pub doppler_rate_hz_s: f64,
    #[serde(default)]
    pub multipath_fade_db: f64,

    // Pyro Capacitor Banks
    pub bank_ids: Vec<String>,
    pub bank_string_id: Vec<u8>,
    pub bank_cap_f: Vec<f64>,
    pub bank_v_target: Vec<f64>,
    pub bank_r_charge: Vec<f64>,
    pub bank_r_discharge: Vec<f64>,
    pub bank_safe_plug_removed: Vec<bool>,
    pub bank_rail_idx: Vec<i16>,
    pub bank_armed: Vec<bool>,
    pub bank_v_cap_v: Vec<f64>,
    pub bank_energy_j: Vec<f64>,

    // Pyro Initiators (Bridgewires)
    pub init_ids: Vec<String>,
    pub init_bank_idx: Vec<i16>,
    pub init_bw_nom_ohm: Vec<f64>,
    pub init_fire_energy_req_j: Vec<f64>,
    pub init_bw_live_ohm: Vec<f64>,
    pub init_continuity: Vec<PyroContinuity>,
    pub init_fire_cmd: Vec<bool>,
    pub init_fired: Vec<bool>,
    pub init_energy_delivered_j: Vec<f64>,
    pub init_fault_open: Vec<bool>,
    pub init_fault_short: Vec<bool>,
}

impl RfPyroSoa {
    pub fn compile(file: &RfPyroFile, find_rail: impl Fn(Option<&str>) -> i16) -> Self {
        let mut s = Self::default();
        for a in &file.rf_amps {
            let p_max = a.p_rf_max_w.max(0.5);
            let p1db = if a.p1db_compression_w > 0.0 {
                a.p1db_compression_w
            } else {
                p_max * 0.85
            };
            s.amp_ids.push(a.id.clone());
            s.amp_kind.push(a.kind);
            s.amp_p_rf_max_w.push(p_max);
            s.amp_backoff_db.push(a.backoff_db.max(0.0));
            s.amp_pae_max.push(a.pae_max.clamp(0.1, 0.85));
            s.amp_rail_idx.push(find_rail(a.rail_id.as_deref()));
            s.amp_thermal_node.push(parse_thermal_node_idx(&a.thermal_node));
            s.amp_p1db_w.push(p1db);
            s.amp_im3_backoff_db.push(a.im3_backoff_db.max(0.0));
            s.amp_p_rf_out_w.push(0.0);
            s.amp_p_dc_in_w.push(0.0);
            s.amp_waste_heat_w.push(0.0);
            s.amp_in_compression.push(false);
            s.amp_im3_dbc.push(-30.0);
        }

        for l in &file.lnas {
            s.lna_ids.push(l.id.clone());
            s.lna_nf_ref_db.push(l.nf_ref_db.max(0.2));
            s.lna_gain_db.push(l.gain_db.max(1.0));
            s.lna_thermal_node.push(parse_thermal_node_idx(&l.thermal_node));
            s.lna_carrier_pull_in_hz.push(l.carrier_pull_in_hz.max(100.0));
            s.lna_nf_live_db.push(l.nf_ref_db.max(0.2));
            s.lna_t_sys_k.push(150.0);
            s.lna_carrier_locked.push(true);
            s.lna_carrier_phase_err_rad.push(0.0);
        }

        s.wg_total_loss_db = file
            .waveguides
            .iter()
            .map(|w| w.loss_db_per_m.max(0.0) * w.length_m.max(0.0))
            .sum();
        if let Some(sw) = file.rf_switches.first() {
            s.sw_insertion_loss_db = sw.insertion_loss_db.max(0.0);
            s.sw_active_antenna = sw.default_antenna;
        }

        for b in &file.pyro_banks {
            s.bank_ids.push(b.id.clone());
            s.bank_string_id.push(b.string_id);
            s.bank_cap_f.push(b.capacitance_f.max(1e-5));
            s.bank_v_target.push(b.v_charge_target_v.max(5.0));
            s.bank_r_charge.push(b.r_charge_ohm.max(1.0));
            s.bank_r_discharge.push(b.r_discharge_ohm.max(0.05));
            s.bank_safe_plug_removed.push(b.safe_plug_removed);
            s.bank_rail_idx.push(find_rail(b.rail_id.as_deref()));
            s.bank_armed.push(false);
            s.bank_v_cap_v.push(0.0);
            s.bank_energy_j.push(0.0);
        }

        for init in &file.pyro_initiators {
            let bidx = file
                .pyro_banks
                .iter()
                .position(|b| b.id == init.bank_id)
                .map(|i| i as i16)
                .unwrap_or(-1);
            s.init_ids.push(init.id.clone());
            s.init_bank_idx.push(bidx);
            s.init_bw_nom_ohm.push(init.bridgewire_nom_ohm.max(0.2));
            s.init_fire_energy_req_j.push(init.fire_energy_req_j.max(0.005));
            s.init_bw_live_ohm.push(init.bridgewire_nom_ohm.max(0.2));
            s.init_continuity.push(PyroContinuity::Healthy);
            s.init_fire_cmd.push(false);
            s.init_fired.push(false);
            s.init_energy_delivered_j.push(0.0);
            s.init_fault_open.push(false);
            s.init_fault_short.push(false);
        }

        s
    }

    /// 1 kHz pyro capacitor bank charge/discharge & bridgewire continuity/firing step.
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
        for i in 0..self.bank_ids.len() {
            let ridx = self.bank_rail_idx[i];
            let v_sup = if ridx >= 0 && (ridx as usize) < rail_v.len() {
                if rail_pgood[ridx as usize] { rail_v[ridx as usize] } else { 0.0 }
            } else {
                main_bus_v
            };
            let c = self.bank_cap_f[i];
            let v_prev = self.bank_v_cap_v[i];
            let v_new = if self.bank_armed[i] && self.bank_safe_plug_removed[i] && v_sup > 4.0 {
                let target = self.bank_v_target[i].min(v_sup);
                let tau = (self.bank_r_charge[i] * c).max(1e-4);
                v_prev + (target - v_prev) * (1.0 - (-dt_s / tau).exp())
            } else {
                let tau_bleed = (500.0 * c).max(0.05);
                v_prev * (-dt_s / tau_bleed).exp()
            };
            self.bank_v_cap_v[i] = v_new.max(0.0);
            self.bank_energy_j[i] = 0.5 * c * v_new * v_new;
        }

        for i in 0..self.init_ids.len() {
            if self.init_fired[i] {
                self.init_continuity[i] = PyroContinuity::Fired;
                self.init_bw_live_ohm[i] = 1.0e6;
                continue;
            }
            if self.init_fault_open[i] {
                self.init_bw_live_ohm[i] = 1.0e6;
                if self.init_continuity[i] != PyroContinuity::Open {
                    anomalies.push(HardwareAnomalyCode::PyroContinuityFault, i as u16);
                }
                self.init_continuity[i] = PyroContinuity::Open;
                continue;
            }
            if self.init_fault_short[i] {
                self.init_bw_live_ohm[i] = 0.02;
                if self.init_continuity[i] != PyroContinuity::Short {
                    anomalies.push(HardwareAnomalyCode::PyroContinuityFault, i as u16);
                }
                self.init_continuity[i] = PyroContinuity::Short;
                continue;
            }
            self.init_bw_live_ohm[i] = self.init_bw_nom_ohm[i];
            self.init_continuity[i] = PyroContinuity::Healthy;

            if self.init_fire_cmd[i] {
                let bidx = self.init_bank_idx[i];
                if bidx >= 0 && (bidx as usize) < self.bank_ids.len() {
                    let bi = bidx as usize;
                    if self.bank_armed[bi] && self.bank_safe_plug_removed[bi] && self.bank_v_cap_v[bi] > 2.0 {
                        let r_tot = self.bank_r_discharge[bi] + self.init_bw_live_ohm[i];
                        let i_fire = self.bank_v_cap_v[bi] / r_tot;
                        let p_bw = i_fire * i_fire * self.init_bw_live_ohm[i];
                        self.init_energy_delivered_j[i] += p_bw * dt_s;
                        let dv = (i_fire * dt_s) / self.bank_cap_f[bi];
                        self.bank_v_cap_v[bi] = (self.bank_v_cap_v[bi] - dv).max(0.0);
                        self.bank_energy_j[bi] =
                            0.5 * self.bank_cap_f[bi] * self.bank_v_cap_v[bi] * self.bank_v_cap_v[bi];
                        if self.init_energy_delivered_j[i] >= self.init_fire_energy_req_j[i] {
                            self.init_fired[i] = true;
                            self.init_fire_cmd[i] = false;
                            self.init_continuity[i] = PyroContinuity::Fired;
                            // SCR dumps remaining cap bank charge through bridgewire pulse
                            self.bank_v_cap_v[bi] *= 0.12;
                            self.bank_energy_j[bi] = 0.5 * self.bank_cap_f[bi] * self.bank_v_cap_v[bi] * self.bank_v_cap_v[bi];
                        }
                    }
                }
            }
        }
    }

    /// 10 Hz RF front-end (SSPA/TWTA P1dB compression & IM3, LNA NF(T), carrier-loop lock,
    /// lunar-surface multipath fading < 500 m HAT, Doppler).
    #[allow(clippy::too_many_arguments)]
    pub fn step_rf_10hz(
        &mut self,
        tx_active: bool,
        rail_pgood: &[bool],
        radial_vel_mps: f64,
        radial_accel_mps2: f64,
        hat_m: f64,
        thermal_node_temps_k: &[f64; 12],
        node_heat_out_w: &mut [f64; 12],
    ) {
        let f_carrier_hz = 2.25e9; // S-band 2.25 GHz
        let c_mps = 299_792_458.0;
        self.doppler_shift_hz = -(radial_vel_mps / c_mps) * f_carrier_hz;
        self.doppler_rate_hz_s = -(radial_accel_mps2 / c_mps) * f_carrier_hz;

        // Low-elevation lunar surface multipath fading (< 500 m HAT)
        self.multipath_fade_db = if hat_m >= 0.0 && hat_m < 500.0 {
            let prox = 1.0 - (hat_m / 500.0);
            let lobe = (hat_m * 0.28).sin().abs();
            (prox * (1.2 + 3.8 * lobe)).clamp(0.0, 6.0)
        } else {
            0.0
        };

        for i in 0..self.amp_ids.len() {
            let ridx = self.amp_rail_idx[i];
            let powered = if ridx >= 0 && (ridx as usize) < rail_pgood.len() {
                rail_pgood[ridx as usize]
            } else {
                true
            };
            if tx_active && powered {
                let bo_lin = 10.0_f64.powf(-self.amp_backoff_db[i] / 10.0);
                let p_raw = self.amp_p_rf_max_w[i] * bo_lin;
                let p1db = self.amp_p1db_w[i].max(0.5);
                // Soft compression above P1dB + IM3 intermodulation products
                let in_comp = p_raw > p1db;
                self.amp_in_compression[i] = in_comp;
                let p_out = if in_comp {
                    p1db + (p_raw - p1db) * 0.35
                } else {
                    p_raw
                };
                self.amp_im3_dbc[i] = if in_comp {
                    -18.0 + 2.0 * (p_raw / p1db - 1.0).min(4.0)
                } else {
                    -30.0 - self.amp_im3_backoff_db[i] * 2.0
                };
                let pae_eff = (self.amp_pae_max[i] * bo_lin.sqrt()).clamp(0.08, self.amp_pae_max[i]);
                let p_dc = p_out / pae_eff;
                let waste = (p_dc - p_out).max(0.0);
                self.amp_p_rf_out_w[i] = p_out;
                self.amp_p_dc_in_w[i] = p_dc;
                self.amp_waste_heat_w[i] = waste;
                let tn = (self.amp_thermal_node[i] as usize).min(11);
                node_heat_out_w[tn] += waste;
            } else {
                self.amp_p_rf_out_w[i] = 0.0;
                self.amp_p_dc_in_w[i] = 0.0;
                self.amp_waste_heat_w[i] = 0.0;
                self.amp_in_compression[i] = false;
            }
        }

        for i in 0..self.lna_ids.len() {
            let tn = (self.lna_thermal_node[i] as usize).min(11);
            let t_phys = thermal_node_temps_k[tn].clamp(60.0, 420.0);
            let nf_db = (self.lna_nf_ref_db[i] + 0.0045 * (t_phys - 290.0)).max(0.2);
            self.lna_nf_live_db[i] = nf_db;
            let f_lin = 10.0_f64.powf(nf_db / 10.0);
            self.lna_t_sys_k[i] = 290.0 * (f_lin - 1.0) + 45.0;

            // Carrier-loop lock/pull-in dynamics under Doppler rate & multipath fade
            let pull_in = self.lna_carrier_pull_in_hz[i];
            let effective_err_hz = self.doppler_rate_hz_s.abs() * 0.8 + self.multipath_fade_db * 45.0;
            let locked = effective_err_hz <= pull_in;
            self.lna_carrier_locked[i] = locked;
            self.lna_carrier_phase_err_rad[i] = (effective_err_hz / pull_in).clamp(0.0, 1.5);
        }
    }
}
