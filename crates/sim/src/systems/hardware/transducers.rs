//! Flat SoA physical transducers (200 Hz) routed through ADC quantization + virtual buses.
//! Phase 13 Stage 2:
//! - 4-wire RTD (PT100) lead-resistance compensation (open sense wire shifts reading by +2*R_lead)
//! - Wheatstone bridge excitation-voltage drift & imbalance on strain gauges
//! - Thermocouple cold-junction compensation (CJC) drift
//! - SET transient glitch & TID offset passed through PowerTimingSoa::quantize_adc

use serde::{Deserialize, Serialize};

use super::actuators::ActuatorsSoa;
use super::buses::BusesSoa;
use super::power_timing::PowerTimingSoa;
use super::schema::{PhysicalSignalSource, TransducerKind, TransducersFile};

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct BusRoutedTelemetry {
    pub has_bus_voltage: bool,
    pub bus_voltage_v: f64,
    pub has_chamber_p: bool,
    pub chamber_p_bar: f64,
    pub has_lox_temp: bool,
    pub lox_temp_k: f64,
    pub has_lch4_temp: bool,
    pub lch4_temp_k: f64,
    pub lox_level_wet: bool,
    pub lch4_level_wet: bool,
    pub has_feedline_temp: bool,
    pub feedline_temp_k: f64,
    pub has_lox_ullage_p: bool,
    pub lox_ullage_bar: f64,
    pub has_lch4_ullage_p: bool,
    pub lch4_ullage_bar: f64,
    pub ndl_slant_m: [f64; 3],
    pub ndl_slant_valid: [bool; 3],
    pub has_imu_coning: bool,
    pub imu_coning_sculling_rad: f64,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct TransducersSoa {
    pub ids: Vec<String>,
    pub kind: Vec<TransducerKind>,
    pub source: Vec<PhysicalSignalSource>,
    pub source_index: Vec<u16>,
    pub excitation_a: Vec<f64>,
    pub dissipation_mw_k: Vec<f64>,
    pub range_min: Vec<f64>,
    pub range_max: Vec<f64>,
    pub adc_idx: Vec<i16>,
    pub bus_idx: Vec<i16>,
    pub rail_idx: Vec<i16>,
    #[serde(default)]
    pub lead_r_ohm: Vec<f64>,
    #[serde(default)]
    pub bridge_exc_v: Vec<f64>,
    #[serde(default)]
    pub cjc_temp_k: Vec<f64>,

    // Live readings & fault flags
    pub true_val: Vec<f64>,
    pub self_heat_dt_k: Vec<f64>,
    pub sh_filtered_v: Vec<f64>,
    pub adc_code: Vec<u32>,
    pub routed_val: Vec<f64>,
    pub diode_wet: Vec<bool>,
    pub stale: Vec<bool>,
    pub short_to_gnd: Vec<bool>,
    pub open_circuit: Vec<bool>,
    #[serde(default)]
    pub rtd_open_sense: Vec<bool>,
    #[serde(default)]
    pub bridge_exc_scale: Vec<f64>,
    #[serde(default)]
    pub bridge_imbalance_mv: Vec<f64>,
    #[serde(default)]
    pub cjc_drift_k: Vec<f64>,
}

impl TransducersSoa {
    pub fn compile(
        file: &TransducersFile,
        find_adc: impl Fn(Option<&str>) -> i16,
        find_bus: impl Fn(Option<&str>) -> i16,
        find_rail: impl Fn(Option<&str>) -> i16,
    ) -> Self {
        let mut s = Self::default();
        for t in &file.transducers {
            s.ids.push(t.id.clone());
            s.kind.push(t.kind);
            s.source.push(t.source);
            s.source_index.push(t.source_index);
            s.excitation_a.push(t.excitation_a.max(0.0));
            s.dissipation_mw_k.push(t.dissipation_mw_k.max(0.1));
            s.range_min.push(t.range_min);
            s.range_max.push(t.range_max.max(t.range_min + 1e-3));
            s.adc_idx.push(find_adc(t.adc_id.as_deref()));
            s.bus_idx.push(find_bus(t.bus_id.as_deref()));
            s.rail_idx.push(find_rail(t.rail_id.as_deref()));
            s.lead_r_ohm.push(t.lead_r_ohm.max(0.0));
            s.bridge_exc_v.push(t.bridge_exc_v.max(0.5));
            s.cjc_temp_k.push(t.cjc_temp_k.max(100.0));

            s.true_val.push(0.0);
            s.self_heat_dt_k.push(0.0);
            s.sh_filtered_v.push(0.0);
            s.adc_code.push(0);
            s.routed_val.push(0.0);
            s.diode_wet.push(true);
            s.stale.push(false);
            s.short_to_gnd.push(false);
            s.open_circuit.push(false);
            s.rtd_open_sense.push(false);
            s.bridge_exc_scale.push(1.0);
            s.bridge_imbalance_mv.push(0.0);
            s.cjc_drift_k.push(0.0);
        }
        s
    }

    /// 200 Hz transducer sampling, RTD 4-wire/2-wire lead shift, Wheatstone excitation drift,
    /// thermocouple CJC drift, ADC quantization, and bus-routed telemetry. Zero heap allocations.
    #[allow(clippy::too_many_arguments)]
    pub fn step_200hz(
        &mut self,
        dt_s: f64,
        lox_temp_k: f64,
        lch4_temp_k: f64,
        avionics_temp_k: f64,
        battery_temp_k: f64,
        chamber_p_bar: f64,
        lox_p_bar: f64,
        lch4_p_bar: f64,
        copv_bar: f64,
        main_mdot_kg_s: f64,
        lox_liquid_frac: f64,
        lch4_liquid_frac: f64,
        main_bus_v: f64,
        settled: bool,
        feedline_temp_k: f64,
        ndl_slant_m: [f64; 3],
        ndl_slant_valid: [bool; 3],
        imu_coning_sculling_rad: f64,
        actuators: &ActuatorsSoa,
        power: &PowerTimingSoa,
        buses: &BusesSoa,
    ) -> BusRoutedTelemetry {
        let mut telem = BusRoutedTelemetry::default();
        if dt_s <= 0.0 {
            return telem;
        }

        for i in 0..self.ids.len() {
            let ridx = self.rail_idx[i];
            let powered = if ridx >= 0 && (ridx as usize) < power.rail_pgood.len() {
                power.rail_pgood[ridx as usize]
            } else {
                main_bus_v >= 10.0
            };
            let bus_ok = buses.is_route_healthy(self.bus_idx[i]);

            let phys = match self.source[i] {
                PhysicalSignalSource::LoxTempK => lox_temp_k,
                PhysicalSignalSource::Lch4TempK => lch4_temp_k,
                PhysicalSignalSource::AvionicsTempK => avionics_temp_k,
                PhysicalSignalSource::BatteryTempK => battery_temp_k,
                PhysicalSignalSource::ChamberPressureBar => chamber_p_bar,
                PhysicalSignalSource::LoxPressureBar => lox_p_bar,
                PhysicalSignalSource::Lch4PressureBar => lch4_p_bar,
                PhysicalSignalSource::CopvPressureBar => copv_bar,
                PhysicalSignalSource::MainMassFlowKgS => main_mdot_kg_s,
                PhysicalSignalSource::LoxLiquidFrac => lox_liquid_frac,
                PhysicalSignalSource::Lch4LiquidFrac => lch4_liquid_frac,
                PhysicalSignalSource::BusVoltageV => main_bus_v,
                PhysicalSignalSource::ActuatorAngleRad => {
                    let aidx = self.source_index[i] as usize;
                    actuators.encoder_pos_rad.get(aidx).copied().unwrap_or(0.0)
                }
                PhysicalSignalSource::FeedlineTempK => feedline_temp_k,
                PhysicalSignalSource::NdlSlantM => {
                    let b = self.source_index[i] as usize;
                    if b < 3 && ndl_slant_valid[b] {
                        ndl_slant_m[b]
                    } else {
                        0.0
                    }
                }
                PhysicalSignalSource::ImuConingScullingRad => imu_coning_sculling_rad,
            };
            self.true_val[i] = phys;

            if !powered || !bus_ok {
                self.stale[i] = true;
                continue;
            }
            self.stale[i] = false;

            let sensed = if self.short_to_gnd[i] {
                self.range_min[i]
            } else if self.open_circuit[i] {
                self.range_max[i]
            } else {
                match self.kind[i] {
                    TransducerKind::Pt100 => {
                        // PT100 resistance R(T) ~ 100 * (1 + 0.00385 * (T - 273.15))
                        let r_pt = (100.0 * (1.0 + 0.00385 * (phys - 273.15))).max(15.0);
                        let p_mw = self.excitation_a[i] * self.excitation_a[i] * r_pt * 1000.0;
                        let dt_self = p_mw / self.dissipation_mw_k[i];
                        self.self_heat_dt_k[i] = dt_self;
                        // 4-wire RTD cancels lead_r_ohm; open sense wire degrades to 2-wire (+2*R_lead)
                        let dt_lead = if self.rtd_open_sense[i] {
                            (2.0 * self.lead_r_ohm[i]) / 0.385
                        } else {
                            0.0
                        };
                        phys + dt_self + dt_lead
                    }
                    TransducerKind::Ntc => {
                        let p_mw = self.excitation_a[i] * self.excitation_a[i] * 5000.0 * 1000.0;
                        let dt_self = (p_mw / self.dissipation_mw_k[i]).min(5.0);
                        self.self_heat_dt_k[i] = dt_self;
                        phys + dt_self
                    }
                    TransducerKind::Thermocouple => {
                        // Cold-junction compensation (CJC) drift shifts apparent temperature
                        self.self_heat_dt_k[i] = 0.0;
                        phys + self.cjc_drift_k[i]
                    }
                    TransducerKind::StrainGaugeP => {
                        // Wheatstone bridge excitation-voltage drift & imbalance
                        self.self_heat_dt_k[i] = 0.0;
                        let scale = self.bridge_exc_scale[i].clamp(0.1, 2.0);
                        let span = (self.range_max[i] - self.range_min[i]).max(1e-3);
                        let imb_bar = (self.bridge_imbalance_mv[i] / (self.bridge_exc_v[i] * 2.0)) * span * 0.05;
                        phys * scale + imb_bar
                    }
                    TransducerKind::SiliconDiodeLevel => {
                        // Zero-g unsettled slosh causes false-empty readings even with liquid present
                        let wet = settled && phys > 0.12;
                        self.diode_wet[i] = wet;
                        if wet { 1.0 } else { 0.0 }
                    }
                    TransducerKind::Flowmeter | TransducerKind::Encoder => {
                        self.self_heat_dt_k[i] = 0.0;
                        phys
                    }
                }
            };

            let aidx = self.adc_idx[i];
            let v_ref_nom = if aidx >= 0 && (aidx as usize) < power.adc_v_ref_nom.len() {
                power.adc_v_ref_nom[aidx as usize]
            } else {
                2.5
            };
            let span = (self.range_max[i] - self.range_min[i]).max(1e-6);
            let norm = ((sensed - self.range_min[i]) / span).clamp(0.0, 1.0);
            let v_raw = norm * v_ref_nom;

            let tau_sh = if aidx >= 0 && (aidx as usize) < power.adc_sh_tau_s.len() {
                power.adc_sh_tau_s[aidx as usize]
            } else {
                0.0005
            };
            let alpha_sh = 1.0 - (-dt_s / tau_sh).exp();
            self.sh_filtered_v[i] += alpha_sh * (v_raw - self.sh_filtered_v[i]);

            let (code, v_q) = power.quantize_adc(aidx, self.sh_filtered_v[i]);
            self.adc_code[i] = code;
            let routed = self.range_min[i] + (v_q / v_ref_nom) * span;
            self.routed_val[i] = routed;

            match self.source[i] {
                PhysicalSignalSource::BusVoltageV => {
                    telem.has_bus_voltage = true;
                    telem.bus_voltage_v = routed;
                }
                PhysicalSignalSource::ChamberPressureBar => {
                    telem.has_chamber_p = true;
                    telem.chamber_p_bar = routed;
                }
                PhysicalSignalSource::LoxTempK => {
                    telem.has_lox_temp = true;
                    telem.lox_temp_k = routed;
                }
                PhysicalSignalSource::Lch4TempK => {
                    telem.has_lch4_temp = true;
                    telem.lch4_temp_k = routed;
                }
                PhysicalSignalSource::LoxLiquidFrac => {
                    telem.lox_level_wet = self.diode_wet[i];
                }
                PhysicalSignalSource::Lch4LiquidFrac => {
                    telem.lch4_level_wet = self.diode_wet[i];
                }
                PhysicalSignalSource::FeedlineTempK => {
                    telem.has_feedline_temp = true;
                    telem.feedline_temp_k = routed;
                }
                PhysicalSignalSource::LoxPressureBar => {
                    telem.has_lox_ullage_p = true;
                    telem.lox_ullage_bar = routed;
                }
                PhysicalSignalSource::Lch4PressureBar => {
                    telem.has_lch4_ullage_p = true;
                    telem.lch4_ullage_bar = routed;
                }
                PhysicalSignalSource::NdlSlantM => {
                    let b = self.source_index[i] as usize;
                    if b < 3 {
                        telem.ndl_slant_m[b] = routed;
                        telem.ndl_slant_valid[b] = ndl_slant_valid[b] && !self.stale[i];
                    }
                }
                PhysicalSignalSource::ImuConingScullingRad => {
                    telem.has_imu_coning = true;
                    telem.imu_coning_sculling_rad = routed;
                }
                _ => {}
            }
        }

        telem
    }
}
