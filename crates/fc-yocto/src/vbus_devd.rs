//! Virtual peripheral mapper daemon (`vbus-devd` / `cislunar-vbus-muxd`) for Yocto Linux
//! (`YOCTO-QEMU`) and host-loopback (`YOCTO-COMPAT`).
//!
//! Maps craft-configured peripherals from `VBusPeripheralManifest` onto Linux-authentic device
//! paths under `<dev_dir>` (`can0`/`can1`, `i2c-0`, `spidev0.0`, `iio/<id>`, `gpio/<id>_sw`,
//! `pwm/<id>`) while transparently distinguishing loopback emulation from live QEMU kernel
//! `vcan0` / `i2c-stub` / `spidev` backends.

use serde::{Deserialize, Serialize};

use crate::protocol::{
    VBusBusStatus, VBusBusStatusFrame, VBusGpioPowerFrame, VBusIioFrame, VBusIioSample,
    VBusPeripheralCmd, VBusPeripheralManifest, VBusPwmFrame, VBusPwmState, BUS_PROTO_1553B,
    BUS_PROTO_CAN, BUS_PROTO_CAN_FD, BUS_PROTO_ETH_TSN, BUS_PROTO_I2C, BUS_PROTO_RS422,
    BUS_PROTO_SPACEWIRE, BUS_PROTO_SPI,
};

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct VBusDevd {
    pub live_qemu: bool,
    pub dev_dir: String,
    pub manifest: VBusPeripheralManifest,
    pub last_iio: Vec<VBusIioSample>,
    pub last_gpio: VBusGpioPowerFrame,
    pub last_pwm: Vec<VBusPwmState>,
    pub last_buses: Vec<VBusBusStatus>,
    pub i2c_recoveries_issued: u32,
    pub can_recoveries_issued: u32,
    pub valve_mismatch_count: u32,
}

impl VBusDevd {
    pub fn new(dev_dir: impl Into<String>, live_qemu: bool) -> Self {
        Self {
            live_qemu,
            dev_dir: dev_dir.into(),
            ..Default::default()
        }
    }

    /// Transparent backend badge: NEVER claims real kernel SocketCAN when running loopback.
    pub fn backend_label(&self) -> &'static str {
        if self.live_qemu {
            "YOCTO-QEMU (kernel vcan0/i2c-stub/spidev)"
        } else {
            "YOCTO-COMPAT (loopback vbus-devd)"
        }
    }

    pub fn apply_manifest(&mut self, m: VBusPeripheralManifest) {
        self.manifest = m;
        self.last_iio.clear();
        self.last_pwm.clear();
        self.last_buses.clear();
    }

    /// List all Linux-authentic device nodes exposed under `<dev_dir>`.
    pub fn device_paths(&self) -> Vec<String> {
        let mut out = Vec::new();
        for b in &self.manifest.buses {
            out.push(format!("{}/{}", self.dev_dir, b.dev_name));
        }
        for s in &self.manifest.iio_nodes {
            out.push(format!("{}/iio/{}", self.dev_dir, s.id));
        }
        for v in &self.manifest.valves {
            out.push(format!("{}/gpio/{}_sw", self.dev_dir, v.id));
        }
        for sp in &self.manifest.sspcs {
            out.push(format!("{}/gpio/{}", self.dev_dir, sp.id));
        }
        for p in &self.manifest.pwm_nodes {
            out.push(format!("{}/pwm/{}", self.dev_dir, p.id));
        }
        out
    }

    pub fn update_iio(&mut self, frame: VBusIioFrame) {
        self.last_iio = frame.samples;
    }

    /// Update GPIO/power rail state. Returns `(fcc_alive, timed_out_pwm_ids, mismatched_valve_ids)`.
    pub fn update_gpio_power(&mut self, frame: VBusGpioPowerFrame) -> (bool, Vec<String>, Vec<String>) {
        self.last_gpio = frame;
        let fcc_pgood_ok = if frame.rail_fcc_mask == 0 {
            true
        } else {
            (frame.rail_pgood_mask & frame.rail_fcc_mask) == frame.rail_fcc_mask
        };
        let fcc_sel_hit = (frame.rail_sel_mask & frame.rail_fcc_mask) != 0;
        let fcc_alive = fcc_pgood_ok && !fcc_sel_hit;

        let mut timed_out = Vec::new();
        for (idx, pwm) in self.manifest.pwm_nodes.iter().enumerate() {
            let rail_ok = if pwm.rail_idx >= 0 && (pwm.rail_idx as u32) < 32 {
                (frame.rail_pgood_mask & (1u32 << (pwm.rail_idx as u32))) != 0
            } else {
                true
            };
            if !rail_ok {
                timed_out.push(pwm.id.clone());
                if let Some(st) = self.last_pwm.iter_mut().find(|n| n.node_idx as usize == idx) {
                    st.online = false;
                }
            }
        }

        let mut mismatches = Vec::new();
        for (idx, v) in self.manifest.valves.iter().enumerate() {
            if idx < 32 {
                let cmd_open = (frame.valve_cmd_mask & (1u32 << idx)) != 0;
                let sw_open = (frame.valve_sw_mask & (1u32 << idx)) != 0;
                if cmd_open != sw_open {
                    mismatches.push(v.id.clone());
                }
            }
        }
        if !mismatches.is_empty() {
            self.valve_mismatch_count = self.valve_mismatch_count.saturating_add(1);
        }

        (fcc_alive, timed_out, mismatches)
    }

    pub fn update_pwm(&mut self, frame: VBusPwmFrame) {
        self.last_pwm = frame.nodes;
        // Enforce per-rail power gating onto PWM online flag
        for st in &mut self.last_pwm {
            if let Some(desc) = self.manifest.pwm_nodes.get(st.node_idx as usize) {
                if desc.rail_idx >= 0 && (desc.rail_idx as u32) < 32 {
                    let rail_ok = (self.last_gpio.rail_pgood_mask & (1u32 << (desc.rail_idx as u32))) != 0;
                    if !rail_ok {
                        st.online = false;
                    }
                }
            }
        }
    }

    /// Update bus statuses and return any autonomous recovery commands (e.g., I2C 9-clock clear).
    pub fn update_buses(&mut self, frame: VBusBusStatusFrame) -> Vec<VBusPeripheralCmd> {
        self.last_buses = frame.buses;
        let mut cmds = Vec::new();
        for b in &self.last_buses {
            if b.protocol == BUS_PROTO_I2C && b.i2c_sda_stuck {
                self.i2c_recoveries_issued = self.i2c_recoveries_issued.saturating_add(1);
                cmds.push(VBusPeripheralCmd::BusI2cNineClockRecover { bus_idx: b.bus_idx });
            } else if (b.protocol == BUS_PROTO_CAN || b.protocol == BUS_PROTO_CAN_FD) && b.bus_off {
                self.can_recoveries_issued = self.can_recoveries_issued.saturating_add(1);
                cmds.push(VBusPeripheralCmd::BusCanRecover { bus_idx: b.bus_idx });
            }
        }
        cmds
    }

    pub fn timed_out_actuators(&self) -> Vec<String> {
        let mut out = Vec::new();
        for (idx, desc) in self.manifest.pwm_nodes.iter().enumerate() {
            let rail_ok = if desc.rail_idx >= 0 && (desc.rail_idx as u32) < 32 {
                (self.last_gpio.rail_pgood_mask & (1u32 << (desc.rail_idx as u32))) != 0
            } else {
                true
            };
            let state_online = self
                .last_pwm
                .iter()
                .find(|s| s.node_idx as usize == idx)
                .map(|s| s.online)
                .unwrap_or(true);
            if !rail_ok || !state_online {
                out.push(desc.id.clone());
            }
        }
        out
    }

    pub fn valve_mismatches(&self) -> Vec<String> {
        let mut out = Vec::new();
        for (idx, v) in self.manifest.valves.iter().enumerate() {
            if idx < 32 {
                let cmd = (self.last_gpio.valve_cmd_mask & (1u32 << idx)) != 0;
                let sw = (self.last_gpio.valve_sw_mask & (1u32 << idx)) != 0;
                if cmd != sw {
                    out.push(v.id.clone());
                }
            }
        }
        out
    }

    /// Format `fswctl bus` output.
    pub fn format_bus(&self) -> Vec<String> {
        let mut lines = vec![format!("vbus-devd backend: {}", self.backend_label())];
        if self.last_buses.is_empty() {
            lines.push("(no bus status frames received yet)".to_owned());
            return lines;
        }
        for b in &self.last_buses {
            let (id, dev) = self
                .manifest
                .buses
                .get(b.bus_idx as usize)
                .map(|d| (d.id.as_str(), d.dev_name.as_str()))
                .unwrap_or(("bus?", "bus?"));
            let proto = match b.protocol {
                BUS_PROTO_CAN => "CAN",
                BUS_PROTO_CAN_FD => "CAN-FD",
                BUS_PROTO_1553B => "1553B",
                BUS_PROTO_SPACEWIRE => "SpW",
                BUS_PROTO_ETH_TSN => "TSN",
                BUS_PROTO_SPI => "SPI",
                BUS_PROTO_I2C => "I2C",
                BUS_PROTO_RS422 => "RS-422",
                _ => "UNK",
            };
            lines.push(format!(
                "{dev:<10} ({id:<16} {proto:<6}) id=0x{:03X} dlc={:<2} tec={:<3} rec={:<3} bus_off={} sda_stuck={} spi_cs_err={} rs422_par={}",
                b.frame_id, b.dlc, b.tec, b.rec, b.bus_off, b.i2c_sda_stuck, b.spi_cs_err, b.rs422_parity_err
            ));
        }
        lines
    }

    /// Format `fswctl gpio` output (rails, SSPCs, valve cmd vs microswitch, pyros).
    pub fn format_gpio(&self) -> Vec<String> {
        let mut lines = vec![format!("vbus-devd GPIO/Power ({})", self.backend_label())];
        for (i, r) in self.manifest.rails.iter().enumerate() {
            if i < 32 {
                let pgood = (self.last_gpio.rail_pgood_mask & (1u32 << i)) != 0;
                let sel = (self.last_gpio.rail_sel_mask & (1u32 << i)) != 0;
                lines.push(format!(
                    "rail/{:<14} pgood={} fcc={} sel={}",
                    r.id, pgood, r.feeds_fcc, sel
                ));
            }
        }
        for (i, sp) in self.manifest.sspcs.iter().enumerate() {
            if i < 32 {
                let closed = (self.last_gpio.sspc_closed_mask & (1u32 << i)) != 0;
                let tripped = (self.last_gpio.sspc_tripped_mask & (1u32 << i)) != 0;
                lines.push(format!("gpio/{:<14} closed={} tripped={}", sp.id, closed, tripped));
            }
        }
        for (i, v) in self.manifest.valves.iter().enumerate() {
            if i < 32 {
                let cmd = (self.last_gpio.valve_cmd_mask & (1u32 << i)) != 0;
                let sw = (self.last_gpio.valve_sw_mask & (1u32 << i)) != 0;
                let tag = if cmd != sw { " [MISMATCH]" } else { "" };
                lines.push(format!(
                    "gpio/{}_sw cmd={} gpio_sw={}{tag}",
                    v.id,
                    if cmd { "OPEN" } else { "CLOSED" },
                    if sw { "OPEN" } else { "CLOSED" }
                ));
            }
        }
        lines
    }

    /// Format `fswctl pwm` output (actuators, encoder counts, temp, online/TIMEOUT).
    pub fn format_pwm(&self) -> Vec<String> {
        let mut lines = vec![format!("vbus-devd PWM/Actuators ({})", self.backend_label())];
        for (idx, desc) in self.manifest.pwm_nodes.iter().enumerate() {
            if let Some(st) = self.last_pwm.iter().find(|n| n.node_idx as usize == idx) {
                let status = if st.online { "ONLINE" } else { "TIMEOUT" };
                lines.push(format!(
                    "pwm/{:<14} {status:<7} en={} duty_q15={:<6} enc={:<7} temp={:.1}K fault=0x{:04X}",
                    desc.id,
                    st.enable,
                    st.duty_q15,
                    st.encoder_counts,
                    (st.driver_temp_dk as f64) * 0.1,
                    st.fault_flags
                ));
            } else {
                lines.push(format!("pwm/{:<14} NO_DATA", desc.id));
            }
        }
        lines
    }

    /// Format `fswctl iio` output (raw quantized ADC counts + SET glitch flag).
    pub fn format_iio(&self) -> Vec<String> {
        let mut lines = vec![format!("vbus-devd IIO/ADCs ({})", self.backend_label())];
        for s in &self.last_iio {
            let (id, kind) = self
                .manifest
                .iio_nodes
                .get(s.node_idx as usize)
                .map(|d| (d.id.as_str(), d.kind.as_str()))
                .unwrap_or(("iio?", "?"));
            lines.push(format!(
                "iio/{:<16} ({kind:<12}) raw={} ({}b) set_glitch={} stale={} fault=0x{:04X}",
                id, s.raw_counts, s.bits, s.set_glitch, s.stale, s.fault_flags
            ));
        }
        lines
    }
}
