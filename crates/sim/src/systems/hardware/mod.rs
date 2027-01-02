//! Phase 11 & Phase 13 Stage 2: Per-craft component-level electronics, radiation (SEL/SET/TID),
//! heterogeneous multi-protocol buses & connector pinouts, actuators & motor drivers,
//! valves & fluid transients, RF front-end & pyro ordnance, physical transducers, and
//! declarative per-craft FDIR compiled into a flat, cache-friendly multi-rate SoA schedule.
//!
//! Rates:
//! - 1 kHz: PV strings, Li-Ion BMS, electrical / PWM / coil / H-bridge / power rails / SSPCs / harnesses / EMI / pyro
//! - 200 Hz: heterogeneous virtual buses, connector fretting, valves/fluid transients, transducers, FDIR engine
//! - 10 Hz: RF front-end (SSPA P1dB/IM3, LNA NF(T), multipath, Doppler), TCXO/OCXO clock drift, ADC V_ref(T), SEE
//!
//! Zero heap allocations occur inside `HardwareGraphState::step()`.

pub mod actuators;
pub mod buses;
pub mod faults;
pub mod fdir;
pub mod power_timing;
pub mod rf_pyro;
pub mod schema;
pub mod transducers;
pub mod valves_fluid;
pub mod vbus_v2;

#[cfg(test)]
mod tests;

use std::time::Instant;

use serde::{Deserialize, Serialize};

pub use actuators::{
    ActuatorsSoa, FAULT_ENCODER_SLIP, FAULT_FET_SHORT, FAULT_JAMMED_GEAR, FAULT_OPEN_CIRCUIT,
    FAULT_OPEN_PHASE, FAULT_SHORT_GND, FAULT_THERMAL_TRIP,
};
pub use buses::{
    awg_ohm_per_m_20c, AnalogLinesSoa, BusesSoa, CanBusState, ConnectorsSoa, HarnessesSoa,
    SpwLinkState,
};
pub use faults::{
    HardwareAnomalyCode, HardwareAnomalyQueue, HardwareTargetKind, PendingHardwareAnomaly,
    PinFaultCommand, PinFaultKind,
};
pub use fdir::{FdirEventQueue, FdirSoa, FdirTriggerEvent};
pub use power_timing::{
    PowerTimingSoa, CONTACTOR_CLOSED, CONTACTOR_OPEN, CONTACTOR_PRECHARGING,
};
pub use rf_pyro::{PyroContinuity, RfPyroSoa};
pub use schema::*;
pub use transducers::{BusRoutedTelemetry, TransducersSoa};
pub use valves_fluid::ValvesFluidSoa;
pub use vbus_v2::{apply_v2_command, build_peripheral_manifest, pack_v2_frames};

#[derive(Clone, Copy, Debug)]
pub struct HardwareStepInput {
    pub main_bus_v: f64,
    pub main_bus_current_a: f64,
    pub solar_in_w: f64,
    pub battery_soc: f64,
    pub thermal_node_temps_k: [f64; 12],
    pub copv_bar: f64,
    pub tank_p_bar: f64,
    pub chamber_p_bar: f64,
    pub lox_p_bar: f64,
    pub lch4_p_bar: f64,
    pub lox_temp_k: f64,
    pub lch4_temp_k: f64,
    pub lox_liquid_frac: f64,
    pub lch4_liquid_frac: f64,
    pub main_mdot_kg_s: f64,
    pub settled: bool,
    pub axial_accel_m_s2: f64,
    pub tx_active: bool,
    pub radial_vel_mps: f64,
    pub radial_accel_mps2: f64,
    pub gimbal_activity: f64,
    pub active_rcs_mask: u16,
    pub ignition_pulse: bool,
    pub hat_m: f64,
    pub lateral_accel_m_s2: f64,
    pub vibration_g: f64,
    pub feedline_temp_k: f64,
    pub ndl_slant_m: [f64; 3],
    pub ndl_slant_valid: [bool; 3],
    pub imu_coning_sculling_rad: f64,
}

impl Default for HardwareStepInput {
    fn default() -> Self {
        Self {
            main_bus_v: 28.0,
            main_bus_current_a: 4.5,
            solar_in_w: 180.0,
            battery_soc: 0.85,
            thermal_node_temps_k: [293.15; 12],
            copv_bar: 280.0,
            tank_p_bar: 18.0,
            chamber_p_bar: 0.0,
            lox_p_bar: 18.0,
            lch4_p_bar: 18.0,
            lox_temp_k: 92.0,
            lch4_temp_k: 112.0,
            lox_liquid_frac: 0.85,
            lch4_liquid_frac: 0.85,
            main_mdot_kg_s: 0.0,
            settled: true,
            axial_accel_m_s2: 1.62,
            tx_active: true,
            radial_vel_mps: 0.0,
            radial_accel_mps2: 0.0,
            gimbal_activity: 0.0,
            active_rcs_mask: 0,
            ignition_pulse: false,
            hat_m: 15_000.0,
            lateral_accel_m_s2: 0.0,
            vibration_g: 0.05,
            feedline_temp_k: 225.0,
            ndl_slant_m: [0.0; 3],
            ndl_slant_valid: [false; 3],
            imu_coning_sculling_rad: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct HardwareStepOutput {
    pub node_heat_w: [f64; 12],
    pub fcc_pgood_reset: bool,
    pub bus_telem: BusRoutedTelemetry,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct HardwareGraphState {
    pub enabled: bool,
    pub buses: BusesSoa,
    pub harnesses: HarnessesSoa,
    #[serde(default)]
    pub connectors: ConnectorsSoa,
    pub analog_lines: AnalogLinesSoa,
    pub power: PowerTimingSoa,
    pub actuators: ActuatorsSoa,
    pub valves: ValvesFluidSoa,
    pub rf_pyro: RfPyroSoa,
    pub transducers: TransducersSoa,
    #[serde(default)]
    pub fdir: FdirSoa,

    // Multi-rate scheduler accumulators
    pub accum_200hz_s: f64,
    pub accum_10hz_s: f64,
    pub tick_200hz: u64,

    // Cached bus-routed telemetry from most recent 200 Hz tick
    pub last_bus_telem: BusRoutedTelemetry,

    // Zero-allocation anomaly queue flushed by VehicleSystemsState
    pub anomaly_queue: HardwareAnomalyQueue,

    // Measured CPU timings (microseconds) for Stage 3 profiling plot
    #[serde(skip)]
    pub last_step_us_1khz: f64,
    #[serde(skip)]
    pub last_step_us_200hz: f64,
    #[serde(skip)]
    pub last_step_us_10hz: f64,
    #[serde(skip)]
    pub last_step_us_total: f64,
}

impl PartialEq for HardwareGraphState {
    fn eq(&self, other: &Self) -> bool {
        self.enabled == other.enabled
            && self.buses == other.buses
            && self.harnesses == other.harnesses
            && self.connectors == other.connectors
            && self.analog_lines == other.analog_lines
            && self.power == other.power
            && self.actuators == other.actuators
            && self.valves == other.valves
            && self.rf_pyro == other.rf_pyro
            && self.transducers == other.transducers
            && self.fdir == other.fdir
            && self.accum_200hz_s == other.accum_200hz_s
            && self.accum_10hz_s == other.accum_10hz_s
            && self.tick_200hz == other.tick_200hz
            && self.last_bus_telem == other.last_bus_telem
            && self.anomaly_queue == other.anomaly_queue
    }
}

impl HardwareGraphState {
    /// Compile all per-craft TOML hardware files into flat, zero-allocation SoA arrays.
    pub fn compile(files: &CraftHardwareFiles) -> Self {
        if files.is_empty() {
            return Self::default();
        }
        let power = PowerTimingSoa::compile(&files.electronics);
        let find_rail = |id: Option<&str>| -> i16 {
            id.and_then(|rid| power.rail_ids.iter().position(|x| x == rid))
                .map(|i| i as i16)
                .unwrap_or(-1)
        };
        let find_sspc = |id: Option<&str>| -> i16 {
            id.and_then(|sid| power.sspc_ids.iter().position(|x| x == sid))
                .map(|i| i as i16)
                .unwrap_or(-1)
        };
        let find_adc = |id: Option<&str>| -> i16 {
            id.and_then(|aid| power.adc_ids.iter().position(|x| x == aid))
                .map(|i| i as i16)
                .unwrap_or(-1)
        };

        let buses = BusesSoa::compile(&files.buses.buses, find_rail);
        let find_bus = |id: Option<&str>| -> i16 {
            id.and_then(|bid| buses.ids.iter().position(|x| x == bid))
                .map(|i| i as i16)
                .unwrap_or(-1)
        };

        let harnesses = HarnessesSoa::compile(&files.buses.harnesses);
        let connectors = ConnectorsSoa::compile(&files.buses.connectors);
        let analog_lines = AnalogLinesSoa::compile(&files.buses.analog_lines);
        let actuators = ActuatorsSoa::compile(&files.actuators.actuators, find_rail, find_sspc, find_bus);
        let valves = ValvesFluidSoa::compile(&files.valves, find_rail, find_bus);
        let rf_pyro = RfPyroSoa::compile(&files.rf_pyro, find_rail);
        let transducers = TransducersSoa::compile(&files.transducers, find_adc, find_bus, find_rail);
        let fdir = FdirSoa::compile(&files.fdir, &buses, &connectors, &power, &valves);

        Self {
            enabled: true,
            buses,
            harnesses,
            connectors,
            analog_lines,
            power,
            actuators,
            valves,
            rf_pyro,
            transducers,
            fdir,
            accum_200hz_s: 0.0,
            accum_10hz_s: 0.0,
            tick_200hz: 0,
            last_bus_telem: BusRoutedTelemetry::default(),
            anomaly_queue: HardwareAnomalyQueue::default(),
            last_step_us_1khz: 0.0,
            last_step_us_200hz: 0.0,
            last_step_us_10hz: 0.0,
            last_step_us_total: 0.0,
        }
    }

    /// Multi-rate SoA step. Zero heap allocations inside this function.
    pub fn step(&mut self, dt_s: f64, inp: &HardwareStepInput) -> HardwareStepOutput {
        if !self.enabled || dt_s <= 0.0 {
            return HardwareStepOutput::default();
        }
        let t_total_start = Instant::now();
        self.anomaly_queue.clear();
        let mut node_heat_w = [0.0f64; 12];

        // ---- 1 kHz Power / Actuators / Harnesses / EMI / Pyro (capped to 8 substeps for 1000x warp) ----
        let t_1khz_start = Instant::now();
        let n_sub = ((dt_s * 1000.0).ceil() as usize).clamp(1, 8);
        let sub_dt = dt_s / (n_sub as f64);
        let mut heat_1khz_accum = [0.0f64; 12];

        for _ in 0..n_sub {
            let mut sub_heat = [0.0f64; 12];
            self.power.step_power_substep(
                sub_dt,
                inp.main_bus_v,
                inp.solar_in_w,
                inp.battery_soc,
                &inp.thermal_node_temps_k,
                &mut sub_heat,
                &mut self.anomaly_queue,
            );
            self.actuators.step_substep(
                sub_dt,
                inp.main_bus_v,
                &self.power.rail_v_out,
                &self.power.rail_pgood,
                &self.power.sspc_closed,
                &inp.thermal_node_temps_k,
                &mut sub_heat,
                &mut self.anomaly_queue,
            );
            self.rf_pyro.step_pyro_substep(
                sub_dt,
                inp.main_bus_v,
                &self.power.rail_v_out,
                &self.power.rail_pgood,
                &mut self.anomaly_queue,
            );

            let mut emi_sum = 0.0;
            for i in 0..self.actuators.emi_di_dt_a_s.len() {
                emi_sum += self.actuators.emi_di_dt_a_s[i];
            }
            self.harnesses.step_1khz(
                inp.main_bus_current_a,
                &inp.thermal_node_temps_k,
                &mut sub_heat,
            );
            self.analog_lines.step_1khz(emi_sum, inp.ignition_pulse);

            for k in 0..12 {
                heat_1khz_accum[k] += sub_heat[k];
            }
        }
        let inv_n = 1.0 / (n_sub as f64);
        for k in 0..12 {
            node_heat_w[k] += heat_1khz_accum[k] * inv_n;
        }
        let us_1khz = t_1khz_start.elapsed().as_secs_f64() * 1e6;

        // ---- 200 Hz Buses / Connectors / Valves & Fluid / Transducers / FDIR ----
        let t_200hz_start = Instant::now();
        self.accum_200hz_s += dt_s;
        if self.accum_200hz_s >= 0.00499 {
            let dt_200 = self.accum_200hz_s;
            self.accum_200hz_s = 0.0;
            self.tick_200hz = self.tick_200hz.wrapping_add(1);

            self.buses.step_200hz(
                dt_200,
                self.tick_200hz,
                &self.power.rail_pgood,
                &mut self.anomaly_queue,
            );
            self.connectors.step_200hz(
                dt_200,
                self.tick_200hz,
                inp.vibration_g,
                &mut self.anomaly_queue,
            );
            self.valves.step_200hz(
                dt_200,
                inp.main_bus_v,
                &self.power.rail_v_out,
                &self.power.rail_pgood,
                inp.copv_bar,
                inp.tank_p_bar,
                inp.main_mdot_kg_s,
                inp.settled,
                inp.axial_accel_m_s2,
                inp.lateral_accel_m_s2,
                inp.lch4_temp_k,
                &inp.thermal_node_temps_k,
                &mut node_heat_w,
                &mut self.anomaly_queue,
            );
            self.last_bus_telem = self.transducers.step_200hz(
                dt_200,
                inp.lox_temp_k,
                inp.lch4_temp_k,
                inp.thermal_node_temps_k[2],
                inp.thermal_node_temps_k[3],
                inp.chamber_p_bar,
                inp.lox_p_bar,
                inp.lch4_p_bar,
                inp.copv_bar,
                inp.main_mdot_kg_s,
                inp.lox_liquid_frac,
                inp.lch4_liquid_frac,
                inp.main_bus_v,
                inp.settled,
                inp.feedline_temp_k,
                inp.ndl_slant_m,
                inp.ndl_slant_valid,
                inp.imu_coning_sculling_rad,
                &self.actuators,
                &self.power,
                &self.buses,
            );
            self.fdir.step_200hz(
                dt_200,
                inp.main_bus_v,
                &mut self.buses,
                &self.connectors,
                &mut self.power,
                &mut self.valves,
                &mut self.anomaly_queue,
            );
        }
        let us_200hz = t_200hz_start.elapsed().as_secs_f64() * 1e6;

        // ---- 10 Hz RF Front-End / Clock Drift / ADC V_ref(T) / SEE ----
        let t_10hz_start = Instant::now();
        self.accum_10hz_s += dt_s;
        if self.accum_10hz_s >= 0.0999 {
            let dt_10 = self.accum_10hz_s;
            self.accum_10hz_s = 0.0;

            self.power.step_10hz(
                dt_10,
                inp.thermal_node_temps_k[2],
                &mut self.anomaly_queue,
            );
            self.rf_pyro.step_rf_10hz(
                inp.tx_active,
                &self.power.rail_pgood,
                inp.radial_vel_mps,
                inp.radial_accel_mps2,
                inp.hat_m,
                &inp.thermal_node_temps_k,
                &mut node_heat_w,
            );
        }
        let us_10hz = t_10hz_start.elapsed().as_secs_f64() * 1e6;
        let us_total = t_total_start.elapsed().as_secs_f64() * 1e6;

        self.last_step_us_1khz = us_1khz;
        self.last_step_us_200hz = us_200hz;
        self.last_step_us_10hz = us_10hz;
        self.last_step_us_total = us_total;

        HardwareStepOutput {
            node_heat_w,
            fcc_pgood_reset: self.power.any_fcc_rail_reset(),
            bus_telem: self.last_bus_telem,
        }
    }

    fn resolve_idx(ids: &[String], cmd: &PinFaultCommand) -> Option<usize> {
        if let Some(idx) = cmd.target_index {
            if idx < ids.len() {
                return Some(idx);
            }
        }
        if let Some(ref id) = cmd.target_id {
            return ids.iter().position(|x| x == id);
        }
        None
    }

    /// Pin-level fault injection API (drives every fault for tests and Component Inspector).
    pub fn inject_fault(&mut self, cmd: &PinFaultCommand) -> bool {
        if matches!(cmd.fault, PinFaultKind::ResetAll) {
            self.reset_all_faults();
            return true;
        }
        match cmd.target_kind {
            HardwareTargetKind::Bus => {
                let Some(i) = Self::resolve_idx(&self.buses.ids, cmd) else { return false };
                match cmd.fault {
                    PinFaultKind::Missing120OhmTerm => self.buses.terminated_120_ohm[i] = false,
                    PinFaultKind::I2cStuckSda => {
                        self.buses.i2c_sda_stuck[i] = true;
                        self.buses.i2c_hard_short_gnd[i] = false;
                        self.buses.i2c_recovery_clocks[i] = 0;
                    }
                    PinFaultKind::I2cAddrCollision => self.buses.i2c_addr_collision_fault[i] = true,
                    PinFaultKind::SpiCsConflict => self.buses.spi_cs_conflict_fault[i] = true,
                    PinFaultKind::SpiModeMismatch => self.buses.spi_mode_mismatch_fault[i] = true,
                    PinFaultKind::SpwCreditStarve => self.buses.spw_credit_starve_fault[i] = true,
                    PinFaultKind::ShortToGnd => {
                        self.buses.i2c_sda_stuck[i] = true;
                        self.buses.i2c_hard_short_gnd[i] = true;
                        self.buses.forced_bus_off[i] = true;
                    }
                    PinFaultKind::BusOff => {
                        self.buses.forced_bus_off[i] = true;
                        self.buses.can_state[i] = CanBusState::BusOff;
                        self.buses.tec[i] = 256;
                        self.buses.bus_healthy[i] = false;
                    }
                    PinFaultKind::Rs422ParityBurst => {
                        self.buses.rs422_parity_fault[i] = true;
                        self.buses.mil1553_no_response_fault[i] = true;
                    }
                    PinFaultKind::Repair => {
                        self.buses.terminated_120_ohm[i] = true;
                        self.buses.i2c_sda_stuck[i] = false;
                        self.buses.i2c_hard_short_gnd[i] = false;
                        self.buses.i2c_addr_collision_fault[i] = false;
                        self.buses.spi_cs_conflict_fault[i] = false;
                        self.buses.spi_mode_mismatch_fault[i] = false;
                        self.buses.spw_credit_starve_fault[i] = false;
                        self.buses.spw_credit_starved[i] = false;
                        self.buses.spw_credits[i] = self.buses.max_credits[i];
                        self.buses.spw_link_state[i] = SpwLinkState::Run;
                        self.buses.mil1553_no_response_fault[i] = false;
                        self.buses.forced_bus_off[i] = false;
                        self.buses.rs422_parity_fault[i] = false;
                        self.buses.tec[i] = 0;
                        self.buses.rec[i] = 0;
                        self.buses.can_state[i] = CanBusState::ErrorActive;
                        self.buses.bus_healthy[i] = true;
                    }
                    _ => return false,
                }
                true
            }
            HardwareTargetKind::Harness => {
                let Some(i) = Self::resolve_idx(&self.harnesses.ids, cmd) else { return false };
                match cmd.fault {
                    PinFaultKind::ShortToGnd => self.harnesses.short_to_gnd[i] = true,
                    PinFaultKind::OpenCircuit => self.harnesses.open_circuit[i] = true,
                    PinFaultKind::Repair => {
                        self.harnesses.short_to_gnd[i] = false;
                        self.harnesses.open_circuit[i] = false;
                    }
                    _ => return false,
                }
                true
            }
            HardwareTargetKind::Connector => {
                let Some(i) = Self::resolve_idx(&self.connectors.ids, cmd) else { return false };
                match cmd.fault {
                    PinFaultKind::ConnectorFretting => self.connectors.fretting_fault[i] = true,
                    PinFaultKind::Repair => {
                        self.connectors.fretting_fault[i] = false;
                        self.connectors.fretting_wear[i] = 0.0;
                        self.connectors.intermittent_open[i] = false;
                    }
                    _ => return false,
                }
                true
            }
            HardwareTargetKind::AnalogLine => {
                let Some(i) = Self::resolve_idx(&self.analog_lines.ids, cmd) else { return false };
                match cmd.fault {
                    PinFaultKind::ShortToGnd => self.analog_lines.short_to_gnd[i] = true,
                    PinFaultKind::OpenCircuit => self.analog_lines.open_circuit[i] = true,
                    PinFaultKind::Repair => {
                        self.analog_lines.short_to_gnd[i] = false;
                        self.analog_lines.open_circuit[i] = false;
                    }
                    _ => return false,
                }
                true
            }
            HardwareTargetKind::PvString => {
                let Some(i) = Self::resolve_idx(&self.power.pv_ids, cmd) else { return false };
                match cmd.fault {
                    PinFaultKind::PvShadow { substring_mask, illum } => {
                        for j in 0..8 {
                            if (substring_mask & (1u8 << j)) != 0 {
                                self.power.pv_sub_illum[i][j] = illum.clamp(0.0, 1.0);
                            }
                        }
                    }
                    PinFaultKind::Repair => {
                        self.power.pv_sub_illum[i] = [1.0; 8];
                        self.power.pv_dust_obscuration[i] = 0.0;
                    }
                    _ => return false,
                }
                true
            }
            HardwareTargetKind::BatteryGroup => {
                let Some(i) = Self::resolve_idx(&self.power.batt_ids, cmd) else { return false };
                match cmd.fault {
                    PinFaultKind::CellShort => self.power.batt_short_fault[i] = true,
                    PinFaultKind::Repair => {
                        self.power.batt_short_fault[i] = false;
                        self.power.batt_isolated[i] = false;
                        self.power.batt_contactor_state[i] = CONTACTOR_CLOSED;
                    }
                    _ => return false,
                }
                true
            }
            HardwareTargetKind::PowerRail => {
                let Some(i) = Self::resolve_idx(&self.power.rail_ids, cmd) else { return false };
                match cmd.fault {
                    PinFaultKind::ShortToGnd => self.power.rail_short_to_gnd[i] = true,
                    PinFaultKind::LdoThermalTrip => {
                        self.power.rail_thermal_tripped[i] = true;
                        self.power.rail_temp_k[i] = self.power.rail_shutdown_k[i] + 5.0;
                    }
                    PinFaultKind::SelLatchUp => {
                        self.power.rail_sel_latched[i] = true;
                        self.power.rail_sel_current_a[i] = 6.5;
                        self.power.sel_event_count = self.power.sel_event_count.saturating_add(1);
                    }
                    PinFaultKind::PowerCycle => {
                        self.power.power_cycle_rail(i, 0.05);
                    }
                    PinFaultKind::TidDose { krad } => {
                        self.power.tid_krad += krad.max(0.0);
                    }
                    PinFaultKind::Repair => {
                        self.power.rail_short_to_gnd[i] = false;
                        self.power.rail_thermal_tripped[i] = false;
                        self.power.rail_sel_latched[i] = false;
                        self.power.rail_sel_current_a[i] = 0.0;
                        self.power.rail_power_cycle_rem_s[i] = 0.0;
                        self.power.rail_temp_k[i] = 298.15;
                    }
                    _ => return false,
                }
                true
            }
            HardwareTargetKind::DataConverter => {
                match cmd.fault {
                    PinFaultKind::SetGlitch { mv } => {
                        self.power.set_glitch_active = true;
                        self.power.set_glitch_mv = mv;
                        self.power.set_glitch_rem_s = 0.025;
                        self.power.set_event_count = self.power.set_event_count.saturating_add(1);
                    }
                    PinFaultKind::TidDose { krad } => {
                        self.power.tid_krad += krad.max(0.0);
                    }
                    PinFaultKind::Repair => {
                        self.power.set_glitch_active = false;
                        self.power.set_glitch_mv = 0.0;
                        self.power.set_glitch_rem_s = 0.0;
                    }
                    _ => return false,
                }
                true
            }
            HardwareTargetKind::Sspc => {
                let Some(i) = Self::resolve_idx(&self.power.sspc_ids, cmd) else { return false };
                match cmd.fault {
                    PinFaultKind::ShortToGnd => self.power.sspc_short_to_gnd[i] = true,
                    PinFaultKind::OpenCircuit => self.power.sspc_cmd_closed[i] = false,
                    PinFaultKind::Repair => {
                        self.power.sspc_short_to_gnd[i] = false;
                        self.power.sspc_tripped[i] = false;
                        self.power.sspc_i2t_accum[i] = 0.0;
                        self.power.sspc_cmd_closed[i] = true;
                    }
                    _ => return false,
                }
                true
            }
            HardwareTargetKind::Actuator => {
                let Some(i) = Self::resolve_idx(&self.actuators.ids, cmd) else { return false };
                match cmd.fault {
                    PinFaultKind::FetShort => self.actuators.fault_flags[i] |= FAULT_FET_SHORT,
                    PinFaultKind::OpenPhase => self.actuators.fault_flags[i] |= FAULT_OPEN_PHASE,
                    PinFaultKind::LdoThermalTrip => {
                        self.actuators.fault_flags[i] |= FAULT_THERMAL_TRIP;
                        self.actuators.driver_temp_k[i] = self.actuators.driver_trip_temp_k[i] + 5.0;
                    }
                    PinFaultKind::EncoderSlip { slip_deg } => {
                        self.actuators.fault_flags[i] |= FAULT_ENCODER_SLIP;
                        self.actuators.encoder_slip_rad[i] = slip_deg.to_radians();
                    }
                    PinFaultKind::JammedGear => self.actuators.fault_flags[i] |= FAULT_JAMMED_GEAR,
                    PinFaultKind::ShortToGnd => self.actuators.fault_flags[i] |= FAULT_SHORT_GND,
                    PinFaultKind::OpenCircuit => self.actuators.fault_flags[i] |= FAULT_OPEN_CIRCUIT,
                    PinFaultKind::Repair => {
                        self.actuators.fault_flags[i] = 0;
                        self.actuators.encoder_slip_rad[i] = 0.0;
                        self.actuators.i2t_accum[i] = 0.0;
                        self.actuators.i2t_foldback_scale[i] = 1.0;
                        self.actuators.driver_temp_k[i] = 293.15;
                    }
                    _ => return false,
                }
                true
            }
            HardwareTargetKind::Valve => {
                let Some(i) = Self::resolve_idx(&self.valves.valve_ids, cmd) else { return false };
                match cmd.fault {
                    PinFaultKind::ValveMicroswitchLie { forced_open } => {
                        self.valves.valve_microswitch_lie[i] = true;
                        self.valves.valve_microswitch_forced_open[i] = forced_open;
                    }
                    PinFaultKind::ValveJammed => self.valves.valve_jammed[i] = true,
                    PinFaultKind::TraceHeaterTrip => self.valves.valve_heater_tripped[i] = true,
                    PinFaultKind::Repair => {
                        self.valves.valve_microswitch_lie[i] = false;
                        self.valves.valve_jammed[i] = false;
                        self.valves.valve_mismatch_active[i] = false;
                        self.valves.valve_heater_tripped[i] = false;
                        self.valves.valve_frozen[i] = false;
                    }
                    _ => return false,
                }
                true
            }
            HardwareTargetKind::CheckValve => {
                let Some(i) = Self::resolve_idx(&self.valves.cv_ids, cmd) else { return false };
                match cmd.fault {
                    PinFaultKind::CheckValveChatter => self.valves.cv_chatter_fault[i] = true,
                    PinFaultKind::Repair => self.valves.cv_chatter_fault[i] = false,
                    _ => return false,
                }
                true
            }
            HardwareTargetKind::BurstDisc => {
                let Some(i) = Self::resolve_idx(&self.valves.bd_ids, cmd) else { return false };
                match cmd.fault {
                    PinFaultKind::BurstDiscPop => self.valves.bd_ruptured[i] = true,
                    PinFaultKind::Repair => self.valves.bd_ruptured[i] = false,
                    _ => return false,
                }
                true
            }
            HardwareTargetKind::PyroInitiator => {
                let Some(i) = Self::resolve_idx(&self.rf_pyro.init_ids, cmd) else { return false };
                match cmd.fault {
                    PinFaultKind::PyroBridgewireOpen => {
                        self.rf_pyro.init_fault_open[i] = true;
                        self.rf_pyro.init_bw_live_ohm[i] = 1.0e6;
                        self.rf_pyro.init_continuity[i] = PyroContinuity::Open;
                    }
                    PinFaultKind::PyroBridgewireShort => {
                        self.rf_pyro.init_fault_short[i] = true;
                        self.rf_pyro.init_bw_live_ohm[i] = 0.02;
                        self.rf_pyro.init_continuity[i] = PyroContinuity::Short;
                    }
                    PinFaultKind::Repair => {
                        self.rf_pyro.init_fault_open[i] = false;
                        self.rf_pyro.init_fault_short[i] = false;
                        self.rf_pyro.init_bw_live_ohm[i] = self.rf_pyro.init_bw_nom_ohm[i];
                        self.rf_pyro.init_continuity[i] = PyroContinuity::Healthy;
                        self.rf_pyro.init_fired[i] = false;
                    }
                    _ => return false,
                }
                true
            }
            HardwareTargetKind::Transducer => {
                let Some(i) = Self::resolve_idx(&self.transducers.ids, cmd) else { return false };
                match cmd.fault {
                    PinFaultKind::ShortToGnd => self.transducers.short_to_gnd[i] = true,
                    PinFaultKind::OpenCircuit => self.transducers.open_circuit[i] = true,
                    PinFaultKind::RtdOpenSense => self.transducers.rtd_open_sense[i] = true,
                    PinFaultKind::CjcDrift { delta_k } => self.transducers.cjc_drift_k[i] = delta_k,
                    PinFaultKind::BridgeExcitationDrift { scale } => {
                        self.transducers.bridge_exc_scale[i] = scale;
                    }
                    PinFaultKind::Repair => {
                        self.transducers.short_to_gnd[i] = false;
                        self.transducers.open_circuit[i] = false;
                        self.transducers.rtd_open_sense[i] = false;
                        self.transducers.cjc_drift_k[i] = 0.0;
                        self.transducers.bridge_exc_scale[i] = 1.0;
                    }
                    _ => return false,
                }
                true
            }
            HardwareTargetKind::FdirRule => {
                let Some(i) = Self::resolve_idx(&self.fdir.ids, cmd) else { return false };
                match cmd.fault {
                    PinFaultKind::FdirInhibit => self.fdir.inhibited[i] = true,
                    PinFaultKind::FdirArm => {
                        self.fdir.inhibited[i] = false;
                        self.fdir.armed[i] = true;
                        self.fdir.enabled[i] = true;
                    }
                    PinFaultKind::Repair => {
                        self.fdir.inhibited[i] = false;
                        self.fdir.debounce_accum_s[i] = 0.0;
                        self.fdir.cooldown_rem_s[i] = 0.0;
                    }
                    _ => return false,
                }
                true
            }
            _ => false,
        }
    }

    pub fn reset_all_faults(&mut self) {
        for i in 0..self.buses.ids.len() {
            self.buses.terminated_120_ohm[i] = true;
            self.buses.i2c_sda_stuck[i] = false;
            self.buses.i2c_hard_short_gnd[i] = false;
            self.buses.i2c_addr_collision_fault[i] = false;
            self.buses.spi_cs_conflict_fault[i] = false;
            self.buses.spi_mode_mismatch_fault[i] = false;
            self.buses.spw_credit_starve_fault[i] = false;
            self.buses.spw_credit_starved[i] = false;
            self.buses.spw_credits[i] = self.buses.max_credits[i];
            self.buses.spw_link_state[i] = SpwLinkState::Run;
            self.buses.mil1553_no_response_fault[i] = false;
            self.buses.forced_bus_off[i] = false;
            self.buses.rs422_parity_fault[i] = false;
            self.buses.tec[i] = 0;
            self.buses.rec[i] = 0;
            self.buses.can_state[i] = CanBusState::ErrorActive;
            self.buses.bus_healthy[i] = true;
        }
        for i in 0..self.harnesses.ids.len() {
            self.harnesses.short_to_gnd[i] = false;
            self.harnesses.open_circuit[i] = false;
        }
        for i in 0..self.connectors.ids.len() {
            self.connectors.fretting_fault[i] = false;
            self.connectors.fretting_wear[i] = 0.0;
            self.connectors.intermittent_open[i] = false;
        }
        for i in 0..self.analog_lines.ids.len() {
            self.analog_lines.short_to_gnd[i] = false;
            self.analog_lines.open_circuit[i] = false;
        }
        for i in 0..self.power.pv_ids.len() {
            self.power.pv_sub_illum[i] = [1.0; 8];
            self.power.pv_dust_obscuration[i] = 0.0;
        }
        for i in 0..self.power.batt_ids.len() {
            self.power.batt_short_fault[i] = false;
            self.power.batt_isolated[i] = false;
            self.power.batt_contactor_state[i] = CONTACTOR_CLOSED;
        }
        for i in 0..self.power.rail_ids.len() {
            self.power.rail_short_to_gnd[i] = false;
            self.power.rail_thermal_tripped[i] = false;
            self.power.rail_sel_latched[i] = false;
            self.power.rail_sel_current_a[i] = 0.0;
            self.power.rail_power_cycle_rem_s[i] = 0.0;
            self.power.rail_temp_k[i] = 298.15;
            self.power.rail_pgood[i] = true;
        }
        for i in 0..self.power.sspc_ids.len() {
            self.power.sspc_short_to_gnd[i] = false;
            self.power.sspc_tripped[i] = false;
            self.power.sspc_i2t_accum[i] = 0.0;
            self.power.sspc_cmd_closed[i] = true;
        }
        self.power.set_glitch_active = false;
        self.power.set_glitch_mv = 0.0;
        self.power.set_glitch_rem_s = 0.0;
        for i in 0..self.actuators.ids.len() {
            self.actuators.fault_flags[i] = 0;
            self.actuators.encoder_slip_rad[i] = 0.0;
            self.actuators.i2t_accum[i] = 0.0;
            self.actuators.i2t_foldback_scale[i] = 1.0;
            self.actuators.driver_temp_k[i] = 293.15;
        }
        for i in 0..self.valves.valve_ids.len() {
            self.valves.valve_microswitch_lie[i] = false;
            self.valves.valve_jammed[i] = false;
            self.valves.valve_mismatch_active[i] = false;
            self.valves.valve_heater_tripped[i] = false;
            self.valves.valve_frozen[i] = false;
        }
        for i in 0..self.valves.cv_ids.len() {
            self.valves.cv_chatter_fault[i] = false;
        }
        for i in 0..self.valves.bd_ids.len() {
            self.valves.bd_ruptured[i] = false;
        }
        for i in 0..self.rf_pyro.init_ids.len() {
            self.rf_pyro.init_fault_open[i] = false;
            self.rf_pyro.init_fault_short[i] = false;
            self.rf_pyro.init_bw_live_ohm[i] = self.rf_pyro.init_bw_nom_ohm[i];
            self.rf_pyro.init_continuity[i] = PyroContinuity::Healthy;
            self.rf_pyro.init_fired[i] = false;
        }
        for i in 0..self.transducers.ids.len() {
            self.transducers.short_to_gnd[i] = false;
            self.transducers.open_circuit[i] = false;
            self.transducers.rtd_open_sense[i] = false;
            self.transducers.cjc_drift_k[i] = 0.0;
            self.transducers.bridge_exc_scale[i] = 1.0;
        }
    }

    /// Check that every floating-point SoA channel is finite (zero NaN/Inf).
    pub fn all_finite(&self) -> bool {
        let ok = |v: &[f64]| v.iter().all(|x| x.is_finite());
        ok(&self.buses.util_pct)
            && ok(&self.buses.can_arb_latency_us)
            && ok(&self.harnesses.v_drop_v)
            && ok(&self.harnesses.joule_heat_w)
            && ok(&self.connectors.live_contact_r_mohm)
            && ok(&self.analog_lines.measured_val)
            && ok(&self.power.pv_power_w)
            && ok(&self.power.batt_v_group)
            && ok(&self.power.rail_v_out)
            && ok(&self.power.rail_temp_k)
            && ok(&self.power.sspc_current_a)
            && ok(&self.power.clk_drift_ppm)
            && ok(&self.actuators.current_a)
            && ok(&self.actuators.pos_rad)
            && ok(&self.actuators.driver_temp_k)
            && ok(&self.actuators.coil_temp_k)
            && ok(&self.valves.valve_pintle_pos)
            && ok(&self.valves.valve_water_hammer_bar)
            && ok(&self.valves.reg_p_out_bar)
            && ok(&self.valves.flt_dp_bar)
            && ok(&self.rf_pyro.amp_waste_heat_w)
            && ok(&self.rf_pyro.lna_nf_live_db)
            && ok(&self.rf_pyro.bank_v_cap_v)
            && ok(&self.rf_pyro.bank_energy_j)
            && ok(&self.transducers.routed_val)
    }

    /// Couple dipole Van Allen radiation belt flux directly into existing `TID`/`SET`/`SEL` counters.
    /// Zero heap allocations.
    pub fn apply_van_allen_radiation(&mut self, sample: crate::earth_env::VanAllenSample, dt_s: f64) {
        if dt_s <= 0.0 {
            return;
        }
        let tid_delta = (sample.tid_krad_per_day / 86_400.0) * dt_s;
        if tid_delta > 0.0 {
            self.power.tid_krad += tid_delta;
            self.power.tid_adc_offset_mv = 0.85 * self.power.tid_krad;
            self.power.tid_mosfet_leak_ma = 0.12 * self.power.tid_krad;
        }
        // Deterministic LCG draw for SET/SEL elevated rate inside Van Allen belts
        self.power.rad_rng_state = self
            .power
            .rad_rng_state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let u_set = ((self.power.rad_rng_state >> 11) as f64) / ((1u64 << 53) as f64);
        let p_set = ((sample.set_rate_mult - 1.0).max(0.0) * 1.5e-5 * dt_s).min(0.25);
        if u_set < p_set {
            self.power.set_event_count = self.power.set_event_count.saturating_add(1);
            self.power.set_glitch_active = true;
            self.power.set_glitch_mv = 18.0;
            self.power.set_glitch_rem_s = 0.025;
        }
        self.power.rad_rng_state = self
            .power
            .rad_rng_state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let u_sel = ((self.power.rad_rng_state >> 11) as f64) / ((1u64 << 53) as f64);
        let p_sel = ((sample.sel_rate_mult - 1.0).max(0.0) * 3.0e-6 * dt_s).min(0.10);
        if u_sel < p_sel {
            self.power.sel_event_count = self.power.sel_event_count.saturating_add(1);
        }
    }
}
