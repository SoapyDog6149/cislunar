//! Flat SoA heterogeneous virtual buses, connector pinouts & physical wire harnesses
//! (200 Hz buses / 1 kHz EMI, connector fretting & I^2R).
//!
//! Protocols:
//! - CAN / CAN-FD: 11/29-bit priority arbitration, payload DLC/byte arbitration, per-ID contention,
//!   arbitration-loss latency histograms, bit-stuffing overhead, TEC/REC error counters,
//!   error-passive & bus-off auto-recovery, dual-redundant CAN-A/CAN-B, missing 120 Ohm termination ringing.
//! - MIL-STD-1553B: Explicit minor/major frame sync (BC -> RT -> BM), mode codes, Bus A/B retry on parity/no-response.
//! - SpaceWire / Ethernet-TSN: RMAP read/write transactions, flow-control credit starvation, link state machine.
//! - SPI (CS contention & CPOL/CPHA mismatch), I2C (address collision, clock stretching, stuck-SDA + 9-clock recovery),
//!   RS-422/UART (failsafe bias, differential noise margin, parity errors).
//! - Harnesses & Connectors: AWG gauge copper R(T), connector pin contact resistance, vibration fretting & intermittent open.
//! - Discrete Analog Lines: 4-20 mA / 0-5 V / 0-10 V with EMI crosstalk spikes from PWM/ignition.

use serde::{Deserialize, Serialize};

use super::faults::{HardwareAnomalyCode, HardwareAnomalyQueue};
use super::schema::{
    parse_thermal_node_idx, AnalogLineDef, AnalogLineKind, BusDef, BusProtocol, ConnectorPinDef,
    HarnessDef,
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

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SpwLinkState {
    ErrorReset,
    Started,
    Connecting,
    Run,
}

impl Default for SpwLinkState {
    fn default() -> Self {
        Self::Run
    }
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
    #[serde(default)]
    pub cpol_cpha_mode: Vec<u8>,
    #[serde(default)]
    pub i2c_addr_count: Vec<u8>,
    #[serde(default)]
    pub spw_rmap_enabled: Vec<bool>,

    // Live per-bus state
    pub frames_tx: Vec<u64>,
    pub frames_rx: Vec<u64>,
    pub error_frames: Vec<u64>,
    pub util_pct: Vec<f64>,
    pub last_winning_arb_id: Vec<u32>,
    #[serde(default)]
    pub last_dlc: Vec<u8>,
    #[serde(default)]
    pub can_arb_latency_us: Vec<f64>,
    /// Fixed 8-bucket latency histogram (<50, <100, <200, <400, <800, <1600, <3200, >=3200 us).
    #[serde(default)]
    pub can_arb_latency_hist: Vec<[u32; 8]>,
    #[serde(default)]
    pub can_retransmits: Vec<u64>,
    pub bit_stuff_overhead_pct: Vec<f64>,
    pub tec: Vec<u16>,
    pub rec: Vec<u16>,
    pub can_state: Vec<CanBusState>,
    pub bus_off_recovery_ticks: Vec<u16>,
    pub active_redundant: Vec<bool>,

    // 1553B minor/major frame sync, mode codes & Bus A/B retry
    pub mil1553_bc_words: Vec<u64>,
    pub mil1553_rt_words: Vec<u64>,
    pub mil1553_bm_words: Vec<u64>,
    pub mil1553_active_rt: Vec<u8>,
    #[serde(default)]
    pub mil1553_minor_frame: Vec<u32>,
    #[serde(default)]
    pub mil1553_major_frame: Vec<u32>,
    #[serde(default)]
    pub mil1553_last_mode_code: Vec<u8>,
    #[serde(default)]
    pub mil1553_bus_b_retries: Vec<u64>,
    #[serde(default)]
    pub mil1553_no_response_fault: Vec<bool>,

    // SpaceWire / TSN RMAP, credit starvation & link state machine
    pub spw_credits: Vec<u16>,
    pub spw_retries: Vec<u64>,
    #[serde(default)]
    pub spw_rmap_txns: Vec<u64>,
    #[serde(default)]
    pub spw_credit_starved: Vec<bool>,
    #[serde(default)]
    pub spw_credit_starve_fault: Vec<bool>,
    #[serde(default)]
    pub spw_link_state: Vec<SpwLinkState>,

    // SPI CS contention & CPOL/CPHA mismatch
    #[serde(default)]
    pub spi_cs_errors: Vec<u64>,
    #[serde(default)]
    pub spi_mode_errors: Vec<u64>,
    #[serde(default)]
    pub spi_cs_conflict_fault: Vec<bool>,
    #[serde(default)]
    pub spi_mode_mismatch_fault: Vec<bool>,

    // I2C address collisions, clock stretching, stuck-SDA + 9-clock recovery
    pub i2c_sda_stuck: Vec<bool>,
    pub i2c_hard_short_gnd: Vec<bool>,
    pub i2c_recovery_clocks: Vec<u8>,
    pub i2c_recoveries_completed: Vec<u32>,
    #[serde(default)]
    pub i2c_addr_collisions: Vec<u64>,
    #[serde(default)]
    pub i2c_addr_collision_fault: Vec<bool>,
    #[serde(default)]
    pub i2c_clock_stretch_us: Vec<f64>,

    // RS-422 failsafe bias / differential noise margin & parity errors
    pub rs422_parity_errors: Vec<u64>,
    pub rs422_parity_fault: Vec<bool>,
    #[serde(default)]
    pub rs422_diff_margin_mv: Vec<f64>,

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
            s.cpol_cpha_mode.push(d.cpol_cpha_mode & 0x03);
            s.i2c_addr_count.push(d.i2c_addr_count.max(1));
            s.spw_rmap_enabled.push(d.spw_rmap_enabled);

            s.frames_tx.push(0);
            s.frames_rx.push(0);
            s.error_frames.push(0);
            s.util_pct.push(0.0);
            s.last_winning_arb_id.push(0);
            s.last_dlc.push(8);
            s.can_arb_latency_us.push(0.0);
            s.can_arb_latency_hist.push([0; 8]);
            s.can_retransmits.push(0);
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
            s.mil1553_minor_frame.push(0);
            s.mil1553_major_frame.push(0);
            s.mil1553_last_mode_code.push(0);
            s.mil1553_bus_b_retries.push(0);
            s.mil1553_no_response_fault.push(false);

            s.spw_credits.push(d.max_credits.max(1));
            s.spw_retries.push(0);
            s.spw_rmap_txns.push(0);
            s.spw_credit_starved.push(false);
            s.spw_credit_starve_fault.push(false);
            s.spw_link_state.push(SpwLinkState::Run);

            s.spi_cs_errors.push(0);
            s.spi_mode_errors.push(0);
            s.spi_cs_conflict_fault.push(false);
            s.spi_mode_mismatch_fault.push(false);

            s.i2c_sda_stuck.push(false);
            s.i2c_hard_short_gnd.push(false);
            s.i2c_recovery_clocks.push(0);
            s.i2c_recoveries_completed.push(0);
            s.i2c_addr_collisions.push(0);
            s.i2c_addr_collision_fault.push(false);
            s.i2c_clock_stretch_us.push(0.0);

            s.rs422_parity_errors.push(0);
            s.rs422_parity_fault.push(false);
            s.rs422_diff_margin_mv.push(2200.0);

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

    /// Trigger one explicit I2C 9-clock recovery cycle (callable from FDIR or vbus-proto v2).
    #[inline]
    pub fn trigger_i2c_nine_clock_recovery(&mut self, idx: usize) -> bool {
        if idx >= self.ids.len() || self.protocol[idx] != BusProtocol::I2c {
            return false;
        }
        if !self.i2c_sda_stuck[idx] || self.i2c_hard_short_gnd[idx] {
            return false;
        }
        self.i2c_recovery_clocks[idx] = 9;
        self.i2c_sda_stuck[idx] = false;
        self.i2c_recoveries_completed[idx] = self.i2c_recoveries_completed[idx].saturating_add(1);
        self.bus_healthy[idx] = true;
        true
    }

    /// Trigger CAN Bus-Off recovery (callable from FDIR or vbus-proto v2).
    #[inline]
    pub fn trigger_can_bus_off_recovery(&mut self, idx: usize) -> bool {
        if idx >= self.ids.len()
            || !matches!(self.protocol[idx], BusProtocol::Can | BusProtocol::CanFd)
        {
            return false;
        }
        if !self.terminated_120_ohm[idx] || self.forced_bus_off[idx] {
            return false;
        }
        self.tec[idx] = 0;
        self.rec[idx] = 0;
        self.can_state[idx] = CanBusState::ErrorActive;
        self.bus_off_recovery_ticks[idx] = 0;
        self.bus_healthy[idx] = true;
        true
    }

    #[inline]
    fn latency_bucket(us: f64) -> usize {
        if us < 50.0 {
            0
        } else if us < 100.0 {
            1
        } else if us < 200.0 {
            2
        } else if us < 400.0 {
            3
        } else if us < 800.0 {
            4
        } else if us < 1600.0 {
            5
        } else if us < 3200.0 {
            6
        } else {
            7
        }
    }

    /// Step all configured buses at 200 Hz (zero heap allocations).
    pub fn step_200hz(
        &mut self,
        dt_s: f64,
        tick_index: u64,
        rail_pgood: &[bool],
        anomalies: &mut HardwareAnomalyQueue,
    ) {
        let n = self.ids.len();
        for i in 0..n {
            let r_idx = self.rail_idx[i];
            let powered = if r_idx >= 0 && (r_idx as usize) < rail_pgood.len() {
                rail_pgood[r_idx as usize]
            } else {
                true
            };
            if !powered {
                self.bus_healthy[i] = false;
                self.util_pct[i] = 0.0;
                continue;
            }

            let nodes = self.node_counts[i].max(1) as u64;
            match self.protocol[i] {
                BusProtocol::Can | BusProtocol::CanFd => {
                    let is_fd = self.protocol[i] == BusProtocol::CanFd;
                    let dlc: u8 = if is_fd {
                        match (tick_index as usize + i) & 3 {
                            0 => 8,
                            1 => 16,
                            2 => 32,
                            _ => 64,
                        }
                    } else {
                        8
                    };
                    self.last_dlc[i] = dlc;

                    // Deterministic multi-node CAN arbitration + arbitration-loss latency
                    let base = ((tick_index as u32) & 0x0F) << 4;
                    let cands = [0x100 + base, 0x180 + base, 0x200 + base, 0x280 + base];
                    self.last_winning_arb_id[i] = Self::arbitrate_can(&cands);

                    let overhead_bits: f64 = if self.extended_id[i] { 67.0 } else { 47.0 };
                    let payload_bits: f64 = (dlc as f64) * 8.0;
                    let stuff_pct = 8.0 + ((tick_index.wrapping_mul(17) + i as u64) % 9) as f64;
                    self.bit_stuff_overhead_pct[i] = stuff_pct;
                    let frame_bits = (overhead_bits + payload_bits) * (1.0 + stuff_pct * 0.01);
                    let frame_time_us = (frame_bits / (self.bitrate_bps[i].max(9_600) as f64)) * 1e6;

                    // Contending lower-priority nodes wait behind higher-priority frames
                    let contenders = nodes.saturating_sub(1).max(1) as f64;
                    let arb_lat_us = frame_time_us * (0.5 + 0.35 * contenders);
                    self.can_arb_latency_us[i] = arb_lat_us;
                    let bkt = Self::latency_bucket(arb_lat_us);
                    self.can_arb_latency_hist[i][bkt] =
                        self.can_arb_latency_hist[i][bkt].saturating_add(1);

                    // Missing 120 Ohm termination causes reflections -> error frames & TEC climb
                    if !self.terminated_120_ohm[i] || self.forced_bus_off[i] {
                        self.error_frames[i] = self.error_frames[i].saturating_add(2);
                        self.can_retransmits[i] = self.can_retransmits[i].saturating_add(2);
                        self.tec[i] = self.tec[i].saturating_add(16).min(264);
                        self.rec[i] = self.rec[i].saturating_add(8).min(255);
                    } else if self.can_state[i] == CanBusState::BusOff {
                        self.bus_off_recovery_ticks[i] =
                            self.bus_off_recovery_ticks[i].saturating_add(1);
                        if self.bus_off_recovery_ticks[i] >= 10 {
                            self.tec[i] = 0;
                            self.rec[i] = 0;
                            self.bus_off_recovery_ticks[i] = 0;
                            self.can_state[i] = CanBusState::ErrorActive;
                        }
                    } else {
                        self.tec[i] = self.tec[i].saturating_sub(1);
                        self.rec[i] = self.rec[i].saturating_sub(1);
                        self.frames_tx[i] = self.frames_tx[i].saturating_add(nodes);
                        self.frames_rx[i] = self.frames_rx[i].saturating_add(nodes);
                    }

                    let prev = self.can_state[i];
                    self.can_state[i] = if self.tec[i] >= 256 || self.forced_bus_off[i] {
                        CanBusState::BusOff
                    } else if self.tec[i] >= 128 || self.rec[i] >= 128 {
                        CanBusState::ErrorPassive
                    } else {
                        CanBusState::ErrorActive
                    };

                    if self.can_state[i] == CanBusState::BusOff {
                        self.bus_healthy[i] = false;
                        if prev != CanBusState::BusOff {
                            anomalies.push(HardwareAnomalyCode::BusOff, i as u16);
                        }
                    } else {
                        self.bus_healthy[i] = true;
                    }

                    let bits_this_step = (nodes as f64) * frame_bits;
                    let cap_bits = (self.bitrate_bps[i] as f64) * dt_s.max(1e-4);
                    self.util_pct[i] = ((bits_this_step / cap_bits) * 100.0).clamp(0.0, 100.0);
                }

                BusProtocol::MilStd1553B => {
                    // Explicit minor/major frame sync (8 minor frames per major frame @ 200 Hz)
                    let minor = (tick_index % 8) as u32;
                    self.mil1553_minor_frame[i] = minor;
                    self.mil1553_major_frame[i] = (tick_index / 8) as u32;
                    // Mode codes: 0x01 Synchronize, 0x02 Transmit Status Word, 0x10 Transmit Vector Word
                    self.mil1553_last_mode_code[i] = match minor {
                        0 => 0x01,
                        4 => 0x02,
                        _ => 0x10,
                    };

                    let rts = self.rt_count[i].max(1) as u64;
                    if self.mil1553_no_response_fault[i] {
                        // Bus A parity/no-response triggers automatic Bus B retry
                        self.error_frames[i] = self.error_frames[i].saturating_add(1);
                        self.mil1553_bus_b_retries[i] =
                            self.mil1553_bus_b_retries[i].saturating_add(1);
                    }
                    let bc_w = rts;
                    let rt_w = rts * 5;
                    self.mil1553_bc_words[i] = self.mil1553_bc_words[i].saturating_add(bc_w);
                    self.mil1553_rt_words[i] = self.mil1553_rt_words[i].saturating_add(rt_w);
                    self.mil1553_bm_words[i] = self.mil1553_bm_words[i].saturating_add(bc_w + rt_w);
                    self.mil1553_active_rt[i] = ((tick_index % rts) as u8) + 1;
                    self.frames_tx[i] = self.frames_tx[i].saturating_add(rts);
                    self.frames_rx[i] = self.frames_rx[i].saturating_add(rts);
                    self.bus_healthy[i] = !self.forced_bus_off[i];
                    let cap_bits = (self.bitrate_bps[i] as f64) * dt_s.max(1e-4);
                    self.util_pct[i] =
                        ((((bc_w + rt_w) * 20) as f64 / cap_bits) * 100.0).clamp(0.0, 100.0);
                }

                BusProtocol::SpaceWire | BusProtocol::EthernetTsn => {
                    if self.forced_bus_off[i] {
                        self.spw_link_state[i] = SpwLinkState::ErrorReset;
                        self.bus_healthy[i] = false;
                        self.util_pct[i] = 0.0;
                    } else if self.spw_link_state[i] != SpwLinkState::Run {
                        // SpaceWire disconnect/reconnect state machine progression
                        self.spw_link_state[i] = match self.spw_link_state[i] {
                            SpwLinkState::ErrorReset => SpwLinkState::Started,
                            SpwLinkState::Started => SpwLinkState::Connecting,
                            SpwLinkState::Connecting => SpwLinkState::Run,
                            SpwLinkState::Run => SpwLinkState::Run,
                        };
                        self.spw_retries[i] = self.spw_retries[i].saturating_add(1);
                        self.bus_healthy[i] = self.spw_link_state[i] == SpwLinkState::Run;
                    } else if self.spw_credit_starve_fault[i] {
                        // Flow-control credit starvation drains FCT credits to 0 and stalls RMAP
                        self.spw_credits[i] = self.spw_credits[i].saturating_sub(8);
                        if self.spw_credits[i] == 0 {
                            self.spw_credit_starved[i] = true;
                            self.spw_retries[i] = self.spw_retries[i].saturating_add(1);
                            self.bus_healthy[i] = false;
                        }
                    } else {
                        self.spw_credit_starved[i] = false;
                        let max_c = self.max_credits[i].max(1);
                        let needed = (nodes as u16).min(max_c);
                        if self.spw_credits[i] < needed {
                            self.spw_retries[i] = self.spw_retries[i].saturating_add(1);
                            self.spw_credits[i] = (self.spw_credits[i] + 4).min(max_c);
                        } else {
                            self.spw_credits[i] =
                                self.spw_credits[i].saturating_sub(needed) + needed.min(max_c);
                            self.frames_tx[i] = self.frames_tx[i].saturating_add(nodes * 2);
                            self.frames_rx[i] = self.frames_rx[i].saturating_add(nodes * 2);
                            if self.spw_rmap_enabled[i] {
                                self.spw_rmap_txns[i] = self.spw_rmap_txns[i].saturating_add(nodes);
                            }
                        }
                        self.bus_healthy[i] = true;
                        let bits = (nodes as f64) * 4096.0;
                        let cap_bits = (self.bitrate_bps[i] as f64) * dt_s.max(1e-4);
                        self.util_pct[i] = ((bits / cap_bits) * 100.0).clamp(0.0, 100.0);
                    }
                }

                BusProtocol::I2c => {
                    self.i2c_clock_stretch_us[i] = 12.0 + 4.0 * (nodes as f64);
                    if self.i2c_addr_collision_fault[i] {
                        self.i2c_addr_collisions[i] =
                            self.i2c_addr_collisions[i].saturating_add(1);
                        self.error_frames[i] = self.error_frames[i].saturating_add(1);
                    }
                    if self.i2c_sda_stuck[i] {
                        self.bus_healthy[i] = false;
                        self.error_frames[i] = self.error_frames[i].saturating_add(1);
                        if self.i2c_recovery_clocks[i] == 0 {
                            anomalies.push(HardwareAnomalyCode::I2cStuckSda, i as u16);
                        }
                        // Host-level 9-clock SCL recovery routine
                        if !self.i2c_hard_short_gnd[i] {
                            self.i2c_recovery_clocks[i] =
                                self.i2c_recovery_clocks[i].saturating_add(1);
                            if self.i2c_recovery_clocks[i] >= 9 {
                                self.i2c_sda_stuck[i] = false;
                                self.i2c_recovery_clocks[i] = 0;
                                self.i2c_recoveries_completed[i] =
                                    self.i2c_recoveries_completed[i].saturating_add(1);
                                self.bus_healthy[i] = true;
                            }
                        }
                    } else {
                        self.bus_healthy[i] = !self.forced_bus_off[i] && !self.i2c_addr_collision_fault[i];
                        self.frames_tx[i] = self.frames_tx[i].saturating_add(nodes);
                        self.frames_rx[i] = self.frames_rx[i].saturating_add(nodes);
                        let cap_bits = (self.bitrate_bps[i] as f64) * dt_s.max(1e-4);
                        self.util_pct[i] =
                            (((nodes as f64) * 36.0 / cap_bits) * 100.0).clamp(0.0, 100.0);
                    }
                }

                BusProtocol::Spi => {
                    if self.spi_cs_conflict_fault[i] {
                        self.spi_cs_errors[i] = self.spi_cs_errors[i].saturating_add(1);
                        self.error_frames[i] = self.error_frames[i].saturating_add(1);
                    }
                    if self.spi_mode_mismatch_fault[i] {
                        self.spi_mode_errors[i] = self.spi_mode_errors[i].saturating_add(1);
                        self.error_frames[i] = self.error_frames[i].saturating_add(1);
                    }
                    self.bus_healthy[i] = !self.forced_bus_off[i]
                        && !self.spi_cs_conflict_fault[i]
                        && !self.spi_mode_mismatch_fault[i];
                    if self.bus_healthy[i] {
                        self.frames_tx[i] = self.frames_tx[i].saturating_add(nodes * 2);
                        self.frames_rx[i] = self.frames_rx[i].saturating_add(nodes * 2);
                    }
                    let cap_bits = (self.bitrate_bps[i] as f64) * dt_s.max(1e-4);
                    self.util_pct[i] =
                        (((nodes as f64) * 64.0 / cap_bits) * 100.0).clamp(0.0, 100.0);
                }

                BusProtocol::Rs422 => {
                    if self.rs422_parity_fault[i] {
                        self.rs422_parity_errors[i] = self.rs422_parity_errors[i].saturating_add(1);
                        self.error_frames[i] = self.error_frames[i].saturating_add(1);
                        self.rs422_diff_margin_mv[i] = 140.0; // degraded near 200 mV failsafe threshold
                    } else {
                        self.rs422_diff_margin_mv[i] = 2200.0;
                    }
                    self.bus_healthy[i] = !self.forced_bus_off[i];
                    self.frames_tx[i] = self.frames_tx[i].saturating_add(nodes);
                    self.frames_rx[i] = self.frames_rx[i].saturating_add(nodes);
                    let cap_bits = (self.bitrate_bps[i] as f64) * dt_s.max(1e-4);
                    self.util_pct[i] =
                        (((nodes as f64) * 110.0 / cap_bits) * 100.0).clamp(0.0, 100.0);
                }
            }
        }
    }

    /// True if either the given bus or its redundant partner is currently healthy.
    #[inline]
    pub fn is_route_healthy(&self, bus_idx: i16) -> bool {
        if bus_idx < 0 || (bus_idx as usize) >= self.bus_healthy.len() {
            return true;
        }
        let i = bus_idx as usize;
        if self.bus_healthy[i] {
            return true;
        }
        let p = self.redundant_partner_idx[i];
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
    pub connector_r_ohm: Vec<f64>,
    pub thermal_node_idx: Vec<u8>,
    pub r_live_ohm: Vec<f64>,
    pub current_a: Vec<f64>,
    pub v_drop_v: Vec<f64>,
    pub joule_heat_w: Vec<f64>,
    pub short_to_gnd: Vec<bool>,
    pub open_circuit: Vec<bool>,
}

impl HarnessesSoa {
    pub fn compile(defs: &[HarnessDef]) -> Self {
        let mut s = Self::default();
        for d in defs {
            s.ids.push(d.id.clone());
            s.awg.push(d.awg);
            s.length_m.push(d.length_m.max(0.05));
            s.connector_r_ohm.push(d.connector_r_ohm.max(0.0));
            s.thermal_node_idx.push(parse_thermal_node_idx(&d.thermal_node));
            let r20 = awg_ohm_per_m_20c(d.awg) * d.length_m.max(0.05) * 2.0 + d.connector_r_ohm;
            s.r_live_ohm.push(r20);
            s.current_a.push(0.0);
            s.v_drop_v.push(0.0);
            s.joule_heat_w.push(0.0);
            s.short_to_gnd.push(false);
            s.open_circuit.push(false);
        }
        s
    }

    pub fn step_1khz(
        &mut self,
        main_bus_current_a: f64,
        thermal_node_temps_k: &[f64; 12],
        node_heat_w: &mut [f64; 12],
    ) {
        let n = self.ids.len();
        let share = if n > 0 { main_bus_current_a / (n as f64) } else { 0.0 };
        for i in 0..n {
            let tnode = (self.thermal_node_idx[i] as usize).min(11);
            let t_k = thermal_node_temps_k[tnode];
            let r_cu = awg_ohm_per_m_20c(self.awg[i])
                * self.length_m[i]
                * 2.0
                * (1.0 + 0.00393 * (t_k - 293.15)).max(0.1);
            let r_tot = if self.open_circuit[i] {
                1.0e6
            } else {
                r_cu + self.connector_r_ohm[i]
            };
            self.r_live_ohm[i] = r_tot;
            let i_a = if self.open_circuit[i] {
                0.0
            } else if self.short_to_gnd[i] {
                45.0
            } else {
                share.max(0.2)
            };
            self.current_a[i] = i_a;
            self.v_drop_v[i] = i_a * r_tot;
            let p_w = (i_a * i_a * r_tot).min(500.0);
            self.joule_heat_w[i] = p_w;
            node_heat_w[tnode] += p_w;
        }
    }
}

/// Per-harness connector pinouts with contact resistance, vibration fretting, and intermittent open.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ConnectorsSoa {
    pub ids: Vec<String>,
    pub harness_ids: Vec<String>,
    pub pin_count: Vec<u16>,
    pub nom_contact_r_mohm: Vec<f64>,
    pub fretting_g_thresh: Vec<f64>,
    pub thermal_node_idx: Vec<u8>,
    pub live_contact_r_mohm: Vec<f64>,
    pub fretting_wear: Vec<f64>,
    pub fretting_fault: Vec<bool>,
    pub intermittent_open: Vec<bool>,
    pub open_events: Vec<u32>,
}

impl ConnectorsSoa {
    pub fn compile(defs: &[ConnectorPinDef]) -> Self {
        let mut s = Self::default();
        for d in defs {
            s.ids.push(d.id.clone());
            s.harness_ids.push(d.harness_id.clone());
            s.pin_count.push(d.pin_count.max(1));
            s.nom_contact_r_mohm.push(d.contact_r_mohm.max(0.5));
            s.fretting_g_thresh.push(d.fretting_g_thresh.max(0.5));
            s.thermal_node_idx.push(parse_thermal_node_idx(&d.thermal_node));
            s.live_contact_r_mohm.push(d.contact_r_mohm.max(0.5));
            s.fretting_wear.push(0.0);
            s.fretting_fault.push(false);
            s.intermittent_open.push(false);
            s.open_events.push(0);
        }
        s
    }

    pub fn step_200hz(
        &mut self,
        dt_s: f64,
        tick_index: u64,
        vib_g: f64,
        anomalies: &mut HardwareAnomalyQueue,
    ) {
        for i in 0..self.ids.len() {
            let excess_g = (vib_g - self.fretting_g_thresh[i]).max(0.0);
            if excess_g > 0.0 {
                self.fretting_wear[i] = (self.fretting_wear[i] + excess_g * dt_s * 0.08).min(1.0);
            }
            let active = self.fretting_fault[i] || self.fretting_wear[i] >= 0.4;
            if active {
                // Deterministic intermittent open-pin dropout under vibration / fretting
                let drop_now = ((tick_index.wrapping_add(i as u64 * 7)) % 5) == 0;
                self.intermittent_open[i] = drop_now;
                if drop_now {
                    self.live_contact_r_mohm[i] = 1.0e6;
                    self.open_events[i] = self.open_events[i].saturating_add(1);
                    anomalies.push(HardwareAnomalyCode::ConnectorFretting, i as u16);
                } else {
                    self.live_contact_r_mohm[i] =
                        self.nom_contact_r_mohm[i] * (4.0 + 18.0 * self.fretting_wear[i].max(0.5));
                }
            } else {
                self.intermittent_open[i] = false;
                self.live_contact_r_mohm[i] =
                    self.nom_contact_r_mohm[i] * (1.0 + 2.5 * self.fretting_wear[i]);
            }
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
        let ign_boost = if ignition_pulse { 1.8 } else { 0.0 };
        for i in 0..self.ids.len() {
            if self.open_circuit[i] || self.short_to_gnd[i] {
                self.measured_val[i] = 0.0;
                self.emi_spike_val[i] = 0.0;
                continue;
            }
            let coupling = 1.0 - self.shield_factor[i];
            let spike = coupling * (emi_di_dt_sum * 1.5e-3 + ign_boost);
            self.emi_spike_val[i] = spike;
            let base = self.nominal_val[i];
            self.measured_val[i] = match self.kind[i] {
                AnalogLineKind::Ma4To20 => (base + spike).clamp(0.0, 24.0),
                AnalogLineKind::V0To5 => (base + spike * 0.4).clamp(0.0, 5.5),
                AnalogLineKind::V0To10 => (base + spike * 0.8).clamp(0.0, 11.0),
            };
        }
    }
}
