//! Flat SoA physical transducers (PT100/NTC thermistors with self-heating, strain-gauge P,
//! flowmeters, liquid-level silicon-diode probes with zero-g unsettled slosh false-empty,
//! and encoders) routed through ADCs and avionics buses into `BusRoutedTelemetry`.

use serde::{Deserialize, Serialize};

use super::actuators::ActuatorsSoa;
use super::buses::BusesSoa;
use super::power_timing::PowerTimingSoa;
use super::schema::{PhysicalSignalSource, TransducerDef, TransducerKind};

/// Zero-allocation bus-routed telemetry snapshot consumed by FSW (cislunar-fswd / Native / yaAGC)
/// when `RealismPreset::Realistic` is active.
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
    pub any_stale: bool,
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

    // Live states
    pub true_val: Vec<f64>,
    pub self_heat_dt_k: Vec<f64>,
    pub sh_filtered_v: Vec<f64>,
    pub adc_code: Vec<u32>,
    pub routed_val: Vec<f64>,
    pub diode_wet: Vec<bool>,
    pub stale: Vec<bool>,
    pub short_to_gnd: Vec<bool>,
    pub open_circuit: Vec<bool>,
}

impl TransducersSoa {
    pub fn compile(
        defs: &[TransducerDef],
        find_adc: impl Fn(Option<&str>) -> i16,
        find_bus: impl Fn(Option<&str>) -> i16,
        find_rail: impl Fn(Option<&str>) -> i16,
    ) -> Self {
        let mut s = Self::default();
        for d in defs {
            s.ids.push(d.id.clone());
            s.kind.push(d.kind);
            s.source.push(d.source);
            s.source_index.push(d.source_index);
            s.excitation_a.push(d.excitation_a.max(0.0));
            s.dissipation_mw_k.push(d.dissipation_mw_k.max(0.05));
            s.range_min.push(d.range_min);
            s.range_max.push(if d.range_max > d.range_min { d.range_max } else { d.range_min + 1.0 });
            s.adc_idx.push(find_adc(d.adc_id.as_deref()));
            s.bus_idx.push(find_bus(d.bus_id.as_deref()));
            s.rail_idx.push(find_rail(d.rail_id.as_deref()));

            s.true_val.push(0.0);
            s.self_heat_dt_k.push(0.0);
            s.sh_filtered_v.push(0.0);
            s.adc_code.push(0);
            s.routed_val.push(0.0);
            s.diode_wet.push(true);
            s.stale.push(false);
            s.short_to_gnd.push(false);
            s.open_circuit.push(false);
        }
        s
    }

    /// 200 Hz transducer sampling -> ADC quantization -> bus-routed telemetry. Zero heap allocations.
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
        copv_p_bar: f64,
        main_mdot_kg_s: f64,
        lox_liquid_frac: f64,
        lch4_liquid_frac: f64,
        bus_voltage_v: f64,
        settled: bool,
        actuators: &ActuatorsSoa,
        power: &PowerTimingSoa,
        buses: &BusesSoa,
    ) -> BusRoutedTelemetry {
        let mut telem = BusRoutedTelemetry {
            lox_level_wet: true,
            lch4_level_wet: true,
            ..Default::default()
        };

        for i in 0..self.ids.len() {
            let raw_phys = match self.source[i] {
                PhysicalSignalSource::LoxTempK => lox_temp_k,
                PhysicalSignalSource::Lch4TempK => lch4_temp_k,
                PhysicalSignalSource::AvionicsTempK => avionics_temp_k,
                PhysicalSignalSource::BatteryTempK => battery_temp_k,
                PhysicalSignalSource::ChamberPressureBar => chamber_p_bar,
                PhysicalSignalSource::LoxPressureBar => lox_p_bar,
                PhysicalSignalSource::Lch4PressureBar => lch4_p_bar,
                PhysicalSignalSource::CopvPressureBar => copv_p_bar,
                PhysicalSignalSource::MainMassFlowKgS => main_mdot_kg_s,
                PhysicalSignalSource::LoxLiquidFrac => lox_liquid_frac,
                PhysicalSignalSource::Lch4LiquidFrac => lch4_liquid_frac,
                PhysicalSignalSource::BusVoltageV => bus_voltage_v,
                PhysicalSignalSource::ActuatorAngleRad => {
                    let aidx = self.source_index[i] as usize;
                    if aidx < actuators.encoder_pos_rad.len() {
                        actuators.encoder_pos_rad[aidx]
                    } else {
                        0.0
                    }
                }
            };
            self.true_val[i] = raw_phys;

            // Check rail PGOOD and bus health
            let ridx = self.rail_idx[i];
            let rail_ok = if ridx >= 0 && (ridx as usize) < power.rail_pgood.len() {
                power.rail_pgood[ridx as usize]
            } else {
                true
            };
            let bus_ok = buses.is_route_healthy(self.bus_idx[i]);
            if !rail_ok || !bus_ok {
                self.stale[i] = true;
                telem.any_stale = true;
                continue;
            }
            self.stale[i] = false;

            // Sensor-specific physics
            let sensed = if self.short_to_gnd[i] {
                self.range_min[i]
            } else if self.open_circuit[i] {
                self.range_max[i]
            } else {
                match self.kind[i] {
                    TransducerKind::Pt100 => {
                        // Callendar-Van Dusen linear approx: R(T) = 100 * (1 + 0.00385 * (T - 273.15))
                        let r_t = (100.0 * (1.0 + 0.00385 * (raw_phys - 273.15))).max(18.0);
                        let p_mw = self.excitation_a[i] * self.excitation_a[i] * r_t * 1000.0;
                        let dt_self = p_mw / self.dissipation_mw_k[i];
                        self.self_heat_dt_k[i] = dt_self;
                        raw_phys + dt_self
                    }
                    TransducerKind::Ntc => {
                        // Steinhart-Hart / Beta model around 10 kOhm @ 298.15 K
                        let t = raw_phys.clamp(60.0, 500.0);
                        let r_t = 10_000.0 * (3950.0 * (1.0 / t - 1.0 / 298.15)).exp();
                        let p_mw = (self.excitation_a[i] * self.excitation_a[i] * r_t * 1000.0).min(50.0);
                        let dt_self = p_mw / self.dissipation_mw_k[i];
                        self.self_heat_dt_k[i] = dt_self;
                        raw_phys + dt_self
                    }
                    TransducerKind::StrainGaugeP => {
                        // Slight thermal zero drift (~0.001 bar/K)
                        let zero_drift = (avionics_temp_k - 293.15) * 0.001;
                        (raw_phys + zero_drift).max(0.0)
                    }
                    TransducerKind::Flowmeter => raw_phys.max(0.0),
                    TransducerKind::SiliconDiodeLevel => {
                        // Silicon-diode liquid-level probe: falsely reads EMPTY (0.0) under unsettled zero-g slosh
                        // when liquid fraction is below 0.92 (vapor pocket surrounds the diode!)
                        let wet = if settled {
                            raw_phys > 0.03
                        } else {
                            raw_phys > 0.92
                        };
                        self.diode_wet[i] = wet;
                        if wet { 1.0 } else { 0.0 }
                    }
                    TransducerKind::Encoder => raw_phys,
                }
            };

            // Map sensed value onto ADC voltage [0, V_ref_nom] + S&H lag + quantization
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
                _ => {}
            }
        }

        telem
    }
}
