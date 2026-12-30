//! Virtual Avionics Bus connecting Flight Computer (FCC-A/B) to sensors, actuators,
//! EPS PDU, SSR, and plumbing with deterministic packet rate, latency, bandwidth, CRC errors,
//! SEU dropouts, and failover.

use serde::{Deserialize, Serialize};


/// ECC/SECDED memory scrubbing state on FCC RAM / SSR.
/// Single-bit Correctable Errors (CE) scrub silently; Double-bit Uncorrectable Errors (UE)
/// trigger FCC panic / failover / reboot.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct EdacState {
    pub ce_count: u32,
    pub ue_count: u32,
    pub scrub_cycles: u64,
    pub reboot_count: u32,
    pub pending_reboot: bool,
    pub last_event: String,
    scrub_accum_s: f64,
}

impl EdacState {
    /// Inject a single-bit Correctable Error (CE): scrubbed silently without reboot.
    pub fn inject_ce(&mut self) {
        self.ce_count = self.ce_count.saturating_add(1);
        self.last_event = format!("EDAC CE #{} scrubbed (1-bit ECC)", self.ce_count);
    }

    /// Inject a double-bit Uncorrectable Error (UE): triggers FCC panic / failover / reboot.
    pub fn inject_ue(&mut self) {
        self.ue_count = self.ue_count.saturating_add(1);
        self.reboot_count = self.reboot_count.saturating_add(1);
        self.pending_reboot = true;
        self.last_event = format!("EDAC UE #{} PANIC -> FCC failover/reboot", self.ue_count);
    }

    /// Periodic background memory scrub (default 10 Hz scrub sweep).
    pub fn step_scrub(&mut self, dt_s: f64) {
        if dt_s <= 0.0 {
            return;
        }
        self.scrub_accum_s += dt_s;
        if self.scrub_accum_s >= 0.1 {
            let cycles = (self.scrub_accum_s / 0.1).floor() as u64;
            self.scrub_cycles = self.scrub_cycles.saturating_add(cycles);
            self.scrub_accum_s -= cycles as f64 * 0.1;
        }
    }

    pub fn take_pending_reboot(&mut self) -> bool {
        let r = self.pending_reboot;
        self.pending_reboot = false;
        r
    }
}

/// Virtual avionics bus arbitration priority (CAN / SpaceWire style).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum BusPriority {
    Critical = 0,
    Sensor = 1,
    Telemetry = 2,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct VirtualBusConfig {
    #[serde(default = "default_bus_hz")]
    pub packet_rate_hz: f64,
    #[serde(default = "default_bus_lat_ms")]
    pub base_latency_ms: f64,
    #[serde(default = "default_bus_bw_kbps")]
    pub bandwidth_kbps: f64,
    #[serde(default = "default_seu_prob")]
    pub seu_crc_prob_per_s: f64,
}

fn default_bus_hz() -> f64 {
    200.0
}
fn default_bus_lat_ms() -> f64 {
    2.4
}
fn default_bus_bw_kbps() -> f64 {
    1024.0
}
fn default_seu_prob() -> f64 {
    0.0
}

impl Default for VirtualBusConfig {
    fn default() -> Self {
        Self {
            packet_rate_hz: 200.0,
            base_latency_ms: 2.4,
            bandwidth_kbps: 1024.0,
            seu_crc_prob_per_s: 0.0,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct VirtualBusState {
    pub config: VirtualBusConfig,
    pub packets_tx: u64,
    pub packets_rx: u64,
    pub crc_errors: u64,
    pub dropped_packets: u64,
    pub last_latency_ms: f64,
    pub bandwidth_util_pct: f64,
    pub brownout_fault: bool,
    pub pending_seu_inject: bool,
    pub active_fcc: u8,
    pub failover_count: u32,
    pub packet_accum: f64,
    pub device_status_mask: u16,
    rng_state: u64,
    #[serde(default)]
    pub edac: EdacState,
    #[serde(default)]
    pub queue_depth: u16,
    #[serde(default)]
    pub framing_jitter_ms: f64,
}

impl Default for VirtualBusState {
    fn default() -> Self {
        Self::new(VirtualBusConfig::default())
    }
}

impl VirtualBusState {
    pub fn new(config: VirtualBusConfig) -> Self {
        Self {
            config,
            packets_tx: 0,
            packets_rx: 0,
            crc_errors: 0,
            dropped_packets: 0,
            last_latency_ms: 2.4,
            bandwidth_util_pct: 18.0,
            brownout_fault: false,
            pending_seu_inject: false,
            active_fcc: 0,
            failover_count: 0,
            packet_accum: 0.0,
            device_status_mask: 0b0011_1111, // imu0, lidar0, rcs0, tvc0, eps0, plumbing0
            rng_state: 0xC151_0A27_CAFE_BABE,
            edac: EdacState::default(),
            queue_depth: 0,
            framing_jitter_ms: 0.12,
        }
    }

    pub fn inject_seu(&mut self) {
        self.pending_seu_inject = true;
    }

    pub fn inject_edac_ce(&mut self) {
        self.edac.inject_ce();
    }

    pub fn inject_edac_ue(&mut self) {
        self.edac.inject_ue();
        self.trigger_failover();
    }

    /// Arbitrate an incoming CAN/SpaceWire frame and return effective delivery latency (ms).
    pub fn arbitrate_frame(&mut self, priority: BusPriority) -> f64 {
        let prio_delay = match priority {
            BusPriority::Critical => 0.0,
            BusPriority::Sensor => 0.35,
            BusPriority::Telemetry => 1.10,
        };
        self.queue_depth = self.queue_depth.saturating_add(1).min(32);
        let jitter = 0.08 * (self.queue_depth as f64) + prio_delay;
        self.framing_jitter_ms = jitter;
        self.config.base_latency_ms + jitter
    }

    pub fn trigger_failover(&mut self) {
        self.active_fcc = 1 - (self.active_fcc & 1);
        self.failover_count = self.failover_count.saturating_add(1);
    }

    fn next_unit_f64(&mut self) -> f64 {
        let mut x = self.rng_state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.rng_state = x;
        ((x >> 11) as f64) * (1.0 / ((1u64 << 53) as f64))
    }

    pub fn step(&mut self, dt_s: f64, bus_voltage_v: f64, min_bus_v: f64, load_factor: f64) {
        if dt_s <= 0.0 {
            return;
        }
        self.brownout_fault = bus_voltage_v < min_bus_v;
        if self.brownout_fault {
            self.dropped_packets += 1;
            self.bandwidth_util_pct = 0.0;
            self.last_latency_ms = 0.0;
            return;
        }

        let rate = self.config.packet_rate_hz.clamp(1.0, 1000.0);
        self.packet_accum += rate * dt_s.min(60.0);
        let n_pkts = self.packet_accum.floor() as u64;
        self.packet_accum -= n_pkts as f64;
        if n_pkts > 0 {
            self.packets_tx += n_pkts;
            let bytes_per_pkt = 64.0 * load_factor.clamp(0.5, 3.0);
            let used_kbps = (rate * bytes_per_pkt * 8.0) / 1000.0;
            self.bandwidth_util_pct =
                ((used_kbps / self.config.bandwidth_kbps.max(32.0)) * 100.0).clamp(1.0, 100.0);
            self.last_latency_ms = self.config.base_latency_ms
                * (1.0 + 0.008 * self.bandwidth_util_pct);

            let mut errs = 0u64;
            if self.pending_seu_inject {
                errs += 1;
                self.pending_seu_inject = false;
                self.trigger_failover();
            } else if self.config.seu_crc_prob_per_s > 0.0 {
                let p = (self.config.seu_crc_prob_per_s * dt_s.min(1.0)).clamp(0.0, 0.5);
                if self.next_unit_f64() < p {
                    errs += 1;
                }
            }
            self.crc_errors += errs;
            self.packets_rx += n_pkts.saturating_sub(errs);
            self.dropped_packets += errs;
        }
    }
}
