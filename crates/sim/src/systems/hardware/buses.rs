//! Flat SoA heterogeneous virtual buses & physical wire harnesses (200 Hz buses / 1 kHz EMI & I^2R).
//!
//! Protocols:
//! - CAN / CAN-FD: 11/29-bit priority arbitration, bit-stuffing overhead, TEC/REC error counters,
//!   error-passive & bus-off auto-recovery, dual-redundant CAN-A/CAN-B, missing 120 Ohm termination ringing.
//! - MIL-STD-1553B: Bus Controller -> Remote Terminals -> Bus Monitor, 1 Mbps 20-bit word scheduling.
//! - SpaceWire / Ethernet-TSN: high-bandwidth frames with credit-based flow control and link retry.
//! - SPI, I2C (stuck-SDA bus hang + 9-clock SCL recovery), RS-422/UART (parity errors).
//! - Harnesses: AWG gauge copper R(T), connector contact resistance, I^2 R drop & Joule heating.
//! - Discrete Analog Lines: 4-20 mA / 0-5 V / 0-10 V with EMI crosstalk spikes from PWM/ignition.

use serde::{Deserialize, Serialize};

use super::faults::{HardwareAnomalyCode, HardwareAnomalyQueue};
use super::schema::{
    parse_thermal_node_idx, AnalogLineDef, AnalogLineKind, BusDef, BusProtocol, HarnessDef,
};

/// Standard solid-copper wire resistance per meter at 20 C (Ohm/m) by AWG gauge.
#[inline]
pub fn awg_ohm_per_m_20c(awg: u8) -> f64 {
    match awg {
        8 => 0.00206,
        10 => 0.00328,
        12 => 0.00521,
        14 => 0.00829,
        16 => 0.01318,
        18 => 0.02095,
        20 => 0.03331,
        22 => 0.05296,
        24 => 0.08422,
        26 => 0.1339,
        28 => 0.2129,
        _ => 0.00328 * 1.261_f64.powi((awg as i32) - 10),
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum CanBusState {
    ErrorActive,
    ErrorPassive,
    BusOff,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct BusesSoa {
    pub ids: Vec<String>,
    pub protocol: Vec<BusProtocol>,
    pub bitrate_bps: Vec<u32>,
    pub extended_id: Vec<bool>,
    pub redundant_partner_idx: Vec<i16>,
    pub terminated_120_ohm: Vec<bool>,
    pub rt_count: Vec<u8>,
    pub max_credits: Vec<u16>,
    pub rail_idx: Vec<i16>,
    pub node_counts: Vec<u8>,

    // Live per-bus state
    pub frames_tx: Vec<u64>,
    pub frames_rx: Vec<u64>,
    pub error_frames: Vec<u64>,
    pub util_pct: Vec<f64>,
    pub last_winning_arb_id: Vec<u32>,
    pub bit_stuff_overhead_pct: Vec<f64>,
    pub tec: Vec<u16>,
    pub rec: Vec<u16>,
    pub can_state: Vec<CanBusState>,
    pub bus_off_recovery_ticks: Vec<u16>,
    pub active_redundant: Vec<bool>,
    // 1553B word schedule counters
    pub mil1553_bc_words: Vec<u64>,
    pub mil1553_rt_words: Vec<u64>,
    pub mil1553_bm_words: Vec<u64>,
    pub mil1553_active_rt: Vec<u8>,
    // SpaceWire / TSN credit-based flow control
    pub spw_credits: Vec<u16>,
    pub spw_retries: Vec<u64>,
    // I2C stuck-SDA + 9-clock recovery
    pub i2c_sda_stuck: Vec<bool>,
    pub i2c_hard_short_gnd: Vec<bool>,
    pub i2c_recovery_clocks: Vec<u8>,
    pub i2c_recoveries_completed: Vec<u32>,
    // RS-422 parity errors
    pub rs422_parity_errors: Vec<u64>,
    pub rs422_parity_fault: Vec<bool>,
    // General bus availability
    pub bus_healthy: Vec<bool>,
    pub forced_bus_off: Vec<bool>,
}

impl BusesSoa {
    pub fn compile(defs: &[BusDef], find_rail: impl Fn(Option<&str>) -> i16) -> Self {
        let mut s = Self::default();
        for d in defs {
            let partner_idx = d
                .redundant_partner
                .as_deref()
                .and_then(|pid| defs.iter().position(|x| x.id == pid))
                .map(|i| i as i16)
                .unwrap_or(-1);
            s.ids.push(d.id.clone());
            s.protocol.push(d.protocol);
            s.bitrate_bps.push(d.bitrate_bps.max(9_600));
            s.extended_id.push(d.extended_id);
            s.redundant_partner_idx.push(partner_idx);
            s.terminated_120_ohm.push(d.terminated_120_ohm);
            s.rt_count.push(d.rt_count.clamp(1, 31));
            s.max_credits.push(d.max_credits.max(1));
            s.rail_idx.push(find_rail(d.rail_id.as_deref()));
            s.node_counts.push(d.nodes.len().min(255) as u8);

            s.frames_tx.push(0);
            s.frames_rx.push(0);
            s.error_frames.push(0);
            s.util_pct.push(0.0);
            s.last_winning_arb_id.push(0);
            s.bit_stuff_overhead_pct.push(0.0);
            s.tec.push(0);
            s.rec.push(0);
            s.can_state.push(CanBusState::ErrorActive);
            s.bus_off_recovery_ticks.push(0);
            s.active_redundant.push(true);
            s.mil1553_bc_words.push(0);
            s.mil1553_rt_words.push(0);
            s.mil1553_bm_words.push(0);
            s.mil1553_active_rt.push(1);
            s.spw_credits.push(d.max_credits.max(1));
            s.spw_retries.push(0);
            s.i2c_sda_stuck.push(false);
            s.i2c_hard_short_gnd.push(false);
            s.i2c_recovery_clocks.push(0);
            s.i2c_recoveries_completed.push(0);
            s.rs422_parity_errors.push(0);
            s.rs422_parity_fault.push(false);
            s.bus_healthy.push(true);
            s.forced_bus_off.push(false);
        }
        s
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.ids.len()
    }

    /// Deterministic CAN arbitration helper: lowest numeric arbitration ID wins.
    #[inline]
    pub fn arbitrate_can(candidates: &[u32]) -> u32 {
        let mut best = u32::MAX;
        for &id in candidates {
            if id < best {
                best = id;
            }
        }
        best
    }

    /// 200 Hz bus scheduling step. Zero heap allocations.
    pub fn step_200hz(
        &mut self,
        dt_s: f64,
        tick_index: u64,
        rail_pgood: &[bool],
        anomalies: &mut HardwareAnomalyQueue,
    ) {
        let n = self.ids.len();
        if n == 0 || dt_s <= 0.0 {
            return;
        }
        let ticks_equiv = (dt_s * 200.0).round().clamp(1.0, 200.0) as u64;

        for i in 0..n {
            let ridx = self.rail_idx[i];
            let powered = if ridx >= 0 && (ridx as usize) < rail_pgood.len() {
                rail_pgood[ridx as usize]
            } else {
                true
            };
            if !powered {
                self.bus_healthy[i] = false;
                self.util_pct[i] = 0.0;
                continue;
            }

            match self.protocol[i] {
                BusProtocol::Can | BusProtocol::CanFd => {
                    // Priority arbitration among contending frame IDs (GNC 0x101, IMU 0x120, EPS 0x240)
                    let ids = if self.extended_id[i] {
                        [0x0010_0101u32, 0x0010_0120, 0x0018_0240]
                    } else {
                        [0x101u32, 0x120, 0x240]
                    };
                    self.last_winning_arb_id[i] = Self::arbitrate_can(&ids);

                    // Bit-stuffing overhead (CAN 2.0 ~111 base bits + ~16% stuffing; CAN-FD ~240 bits + ~12%)
                    let (base_bits, stuff_frac) = if self.protocol[i] == BusProtocol::CanFd {
                        (240.0, 0.12)
                    } else if self.extended_id[i] {
                        (131.0, 0.16)
                    } else {
                        (111.0, 0.16)
                    };
                    self.bit_stuff_overhead_pct[i] = stuff_frac * 100.0;
                    let stuffed_bits = base_bits * (1.0 + stuff_frac);

                    if self.forced_bus_off[i] {
                        self.tec[i] = 256;
                        self.can_state[i] = CanBusState::BusOff;
                        self.bus_healthy[i] = false;
                        self.util_pct[i] = 0.0;
                        anomalies.push(HardwareAnomalyCode::BusOff, i as u16);
                        continue;
                    }

                    match self.can_state[i] {
                        CanBusState::BusOff => {
                            self.bus_healthy[i] = false;
                            self.util_pct[i] = 0.0;
                            // Auto-recovery once 120 Ohm termination is restored: 128 x 11 recessive bits (~10 ticks)
                            if self.terminated_120_ohm[i] {
                                self.bus_off_recovery_ticks[i] =
                                    self.bus_off_recovery_ticks[i].saturating_add(ticks_equiv as u16);
                                if self.bus_off_recovery_ticks[i] >= 10 {
                                    self.tec[i] = 0;
                                    self.rec[i] = 0;
                                    self.bus_off_recovery_ticks[i] = 0;
                                    self.can_state[i] = CanBusState::ErrorActive;
                                    self.bus_healthy[i] = true;
                                }
                            } else {
                                self.bus_off_recovery_ticks[i] = 0;
                            }
                        }
                        CanBusState::ErrorActive | CanBusState::ErrorPassive => {
                            if !self.terminated_120_ohm[i] {
                                // Missing 120 Ohm termination causes reflection ringing -> rapid TEC climb (+8 per error frame)
                                let err_inc = 8u16.saturating_mul(ticks_equiv.min(16) as u16);
                                self.tec[i] = self.tec[i].saturating_add(err_inc);
                                self.rec[i] = self.rec[i].saturating_add(err_inc / 2);
                                self.error_frames[i] += ticks_equiv;
                                if self.tec[i] >= 256 {
                                    self.can_state[i] = CanBusState::BusOff;
                                    self.bus_healthy[i] = false;
                                    self.bus_off_recovery_ticks[i] = 0;
                                    anomalies.push(HardwareAnomalyCode::BusOff, i as u16);
                                } else if self.tec[i] >= 128 || self.rec[i] >= 128 {
                                    self.can_state[i] = CanBusState::ErrorPassive;
                                    self.bus_healthy[i] = true;
                                }
                            } else {
                                // Healthy frames decrement TEC/REC by 1 per successful frame
                                let frames = (self.node_counts[i].max(2) as u64) * ticks_equiv;
                                self.frames_tx[i] += frames;
                                self.frames_rx[i] += frames;
                                self.tec[i] = self.tec[i].saturating_sub(ticks_equiv.min(255) as u16);
                                self.rec[i] = self.rec[i].saturating_sub(ticks_equiv.min(255) as u16);
                                if self.tec[i] < 128 && self.rec[i] < 128 {
                                    self.can_state[i] = CanBusState::ErrorActive;
                                }
                                self.bus_healthy[i] = true;
                                let bps_used = (frames as f64 / dt_s) * stuffed_bits;
                                self.util_pct[i] =
                                    ((bps_used / self.bitrate_bps[i] as f64) * 100.0).clamp(0.0, 100.0);
                            }
                        }
                    }
                }
                BusProtocol::MilStd1553B => {
                    if self.forced_bus_off[i] {
                        self.bus_healthy[i] = false;
                        self.util_pct[i] = 0.0;
                        anomalies.push(HardwareAnomalyCode::BusOff, i as u16);
                        continue;
                    }
                    // 1 Mbps fixed 20-bit word schedule: 1 Command + 1 Status + 4 Data words per RT poll
                    let rts = self.rt_count[i].max(1) as u64;
                    let bc_w = rts * ticks_equiv;
                    let rt_w = (rts * 5) * ticks_equiv; // 1 status + 4 data words per RT
                    let bm_w = bc_w + rt_w;
                    self.mil1553_bc_words[i] += bc_w;
                    self.mil1553_rt_words[i] += rt_w;
                    self.mil1553_bm_words[i] += bm_w;
                    self.mil1553_active_rt[i] = ((tick_index % rts) as u8) + 1;
                    self.frames_tx[i] += bc_w;
                    self.frames_rx[i] += rt_w;
                    self.bus_healthy[i] = true;
                    // Each 20-bit word = 20 us + 8 us response gap at 1 Mbps
                    let bits_used = (bm_w as f64) * 24.0;
                    self.util_pct[i] =
                        (((bits_used / dt_s) / self.bitrate_bps[i] as f64) * 100.0).clamp(0.0, 100.0);
                }
                BusProtocol::SpaceWire | BusProtocol::EthernetTsn => {
                    if self.forced_bus_off[i] {
                        self.bus_healthy[i] = false;
                        self.util_pct[i] = 0.0;
                        anomalies.push(HardwareAnomalyCode::BusOff, i as u16);
                        continue;
                    }
                    // Credit-based FCT flow control
                    let tx_req = (4 * ticks_equiv).min(self.max_credits[i] as u64) as u16;
                    if self.spw_credits[i] >= tx_req {
                        self.spw_credits[i] -= tx_req;
                        self.frames_tx[i] += tx_req as u64;
                        self.frames_rx[i] += tx_req as u64;
                        // Replenish FCT credits from receiver
                        self.spw_credits[i] = (self.spw_credits[i] + tx_req).min(self.max_credits[i]);
                    } else {
                        self.spw_retries[i] += 1;
                        self.spw_credits[i] = self.max_credits[i];
                    }
                    self.bus_healthy[i] = true;
                    let bits_used = (tx_req as f64) * 1024.0 * 10.0; // 1 KB packets, 10b/B
                    self.util_pct[i] =
                        (((bits_used / dt_s) / self.bitrate_bps[i] as f64) * 100.0).clamp(0.0, 100.0);
                }
                BusProtocol::I2c => {
                    if self.i2c_sda_stuck[i] {
                        self.bus_healthy[i] = false;
                        self.util_pct[i] = 0.0;
                        anomalies.push(HardwareAnomalyCode::I2cStuckSda, i as u16);
                        // Automated 9-clock SCL recovery routine (1 SCL recovery pulse per 200 Hz tick)
                        let step_clks = ticks_equiv.min(9) as u8;
                        self.i2c_recovery_clocks[i] = self.i2c_recovery_clocks[i].saturating_add(step_clks);
                        if self.i2c_recovery_clocks[i] >= 9 {
                            self.i2c_recovery_clocks[i] = 0;
                            if !self.i2c_hard_short_gnd[i] {
                                // Slave released SDA after 9 SCL pulses + STOP condition
                                self.i2c_sda_stuck[i] = false;
                                self.i2c_recoveries_completed[i] += 1;
                                self.bus_healthy[i] = true;
                            } else {
                                self.error_frames[i] += 1;
                            }
                        }
                    } else {
                        let tx = 2 * ticks_equiv;
                        self.frames_tx[i] += tx;
                        self.frames_rx[i] += tx;
                        self.bus_healthy[i] = true;
                        let bits_used = (tx as f64) * 29.0; // addr + 2 data bytes + ACK/STOP
                        self.util_pct[i] =
                            (((bits_used / dt_s) / self.bitrate_bps[i] as f64) * 100.0).clamp(0.0, 100.0);
                    }
                }
                BusProtocol::Rs422 => {
                    if self.forced_bus_off[i] {
                        self.bus_healthy[i] = false;
                        self.util_pct[i] = 0.0;
                        continue;
                    }
                    let tx = 3 * ticks_equiv;
                    self.frames_tx[i] += tx;
                    if self.rs422_parity_fault[i] {
                        self.rs422_parity_errors[i] += ticks_equiv;
                        self.error_frames[i] += ticks_equiv;
                        self.bus_healthy[i] = false;
                    } else {
                        self.frames_rx[i] += tx;
                        self.bus_healthy[i] = true;
                    }
                    let bits_used = (tx as f64) * 88.0; // 8 bytes x 11b (start/8/parity/stop)
                    self.util_pct[i] =
                        (((bits_used / dt_s) / self.bitrate_bps[i] as f64) * 100.0).clamp(0.0, 100.0);
                }
                BusProtocol::Spi => {
                    let tx = 4 * ticks_equiv;
                    self.frames_tx[i] += tx;
                    self.frames_rx[i] += tx;
                    self.bus_healthy[i] = !self.forced_bus_off[i];
                    let bits_used = (tx as f64) * 32.0;
                    self.util_pct[i] =
                        (((bits_used / dt_s) / self.bitrate_bps[i] as f64) * 100.0).clamp(0.0, 100.0);
                }
            }
        }
    }

    /// Check if a bus OR its redundant partner is healthy.
    #[inline]
    pub fn is_route_healthy(&self, bus_idx: i16) -> bool {
        if bus_idx < 0 || (bus_idx as usize) >= self.bus_healthy.len() {
            return true;
        }
        let idx = bus_idx as usize;
        if self.bus_healthy[idx] {
            return true;
        }
        let p = self.redundant_partner_idx[idx];
        if p >= 0 && (p as usize) < self.bus_healthy.len() {
            return self.bus_healthy[p as usize];
        }
        false
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct HarnessesSoa {
    pub ids: Vec<String>,
    pub awg: Vec<u8>,
    pub length_m: Vec<f64>,
    pub r_20c_ohm_per_m: Vec<f64>,
    pub connector_r_ohm: Vec<f64>,
    pub thermal_node_idx: Vec<u8>,

    pub temp_k: Vec<f64>,
    pub current_a: Vec<f64>,
    pub r_total_ohm: Vec<f64>,
    pub v_drop_v: Vec<f64>,
    pub joule_heat_w: Vec<f64>,
    pub short_to_gnd: Vec<bool>,
    pub open_circuit: Vec<bool>,
}

impl HarnessesSoa {
    pub fn compile(defs: &[HarnessDef]) -> Self {
        let mut s = Self::default();
        for d in defs {
            let r_m = awg_ohm_per_m_20c(d.awg);
            let r_tot = r_m * d.length_m.max(0.05) + d.connector_r_ohm.max(0.0);
            s.ids.push(d.id.clone());
            s.awg.push(d.awg);
            s.length_m.push(d.length_m.max(0.05));
            s.r_20c_ohm_per_m.push(r_m);
            s.connector_r_ohm.push(d.connector_r_ohm.max(0.0));
            s.thermal_node_idx.push(parse_thermal_node_idx(&d.thermal_node));
            s.temp_k.push(293.15);
            s.current_a.push(0.0);
            s.r_total_ohm.push(r_tot);
            s.v_drop_v.push(0.0);
            s.joule_heat_w.push(0.0);
            s.short_to_gnd.push(false);
            s.open_circuit.push(false);
        }
        s
    }

    pub fn step_1khz(
        &mut self,
        total_bus_current_a: f64,
        thermal_node_temps_k: &[f64; 12],
        node_heat_out_w: &mut [f64; 12],
    ) {
        let n = self.ids.len();
        if n == 0 {
            return;
        }
        let share_a = total_bus_current_a.abs() / (n as f64);
        for i in 0..n {
            let tnode = (self.thermal_node_idx[i] as usize).min(11);
            let t_k = thermal_node_temps_k[tnode].clamp(50.0, 600.0);
            self.temp_k[i] = t_k;
            let r_wire = self.r_20c_ohm_per_m[i]
                * self.length_m[i]
                * (1.0 + 0.00393 * (t_k - 293.15)).max(0.2);
            let r_tot = r_wire + self.connector_r_ohm[i];
            self.r_total_ohm[i] = r_tot;

            let cur = if self.open_circuit[i] {
                0.0
            } else if self.short_to_gnd[i] {
                (28.0 / r_tot.max(0.05)).min(120.0)
            } else {
                share_a
            };
            self.current_a[i] = cur;
            self.v_drop_v[i] = cur * r_tot;
            let p_j = (cur * cur * r_tot).clamp(0.0, 500.0);
            self.joule_heat_w[i] = p_j;
            node_heat_out_w[tnode] += p_j;
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct AnalogLinesSoa {
    pub ids: Vec<String>,
    pub kind: Vec<AnalogLineKind>,
    pub nominal_val: Vec<f64>,
    pub shield_factor: Vec<f64>,
    pub measured_val: Vec<f64>,
    pub emi_spike_val: Vec<f64>,
    pub short_to_gnd: Vec<bool>,
    pub open_circuit: Vec<bool>,
}

impl AnalogLinesSoa {
    pub fn compile(defs: &[AnalogLineDef]) -> Self {
        let mut s = Self::default();
        for d in defs {
            s.ids.push(d.id.clone());
            s.kind.push(d.kind);
            s.nominal_val.push(d.nominal_val);
            s.shield_factor.push(d.shield_factor.clamp(0.0, 0.99));
            s.measured_val.push(d.nominal_val);
            s.emi_spike_val.push(0.0);
            s.short_to_gnd.push(false);
            s.open_circuit.push(false);
        }
        s
    }

    pub fn step_1khz(&mut self, emi_di_dt_sum: f64, ignition_pulse: bool) {
        let n = self.ids.len();
        if n == 0 {
            return;
        }
        // Mutual inductance M ~ 0.15 uH scaled by (1 - shield_factor)
        let ign_v = if ignition_pulse { 1.25 } else { 0.0 };
        for i in 0..n {
            if self.short_to_gnd[i] || self.open_circuit[i] {
                self.measured_val[i] = 0.0;
                self.emi_spike_val[i] = 0.0;
                continue;
            }
            let unshielded = 1.0 - self.shield_factor[i];
            let spike = ((emi_di_dt_sum * 1.5e-7 + ign_v) * unshielded).clamp(0.0, 3.5);
            self.emi_spike_val[i] = spike;
            let (lo, hi) = match self.kind[i] {
                AnalogLineKind::Ma4To20 => (0.0, 24.0),
                AnalogLineKind::V0To5 => (0.0, 5.5),
                AnalogLineKind::V0To10 => (0.0, 11.0),
            };
            self.measured_val[i] = (self.nominal_val[i] + spike).clamp(lo, hi);
        }
    }
}
