//! Out-of-process IPC adapter for the open-source VirtualAGC `yaAGC` Apollo Guidance Computer
//! (Block II / Luminary) emulator.
//!
//! Keeping `yaAGC` strictly out-of-process over its standard TCP channel protocol preserves
//! clean license separation (upstream VirtualAGC `yaAGC` is GPLv2; see `CREDITS.md` & `docs/yaagc.md`).
//! No copyrighted or unverified ROM binaries are embedded or shipped in this crate.

use serde::{Deserialize, Serialize};
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::path::Path;
use std::time::Duration;

/// Authentic AGC Block II I/O channel numbers (octal).
pub mod channels {
    /// RCS Jet Control Group A (pitch/yaw/roll quads).
    pub const CH_RCS_A: u16 = 0o005;
    /// RCS Jet Control Group B (secondary quads).
    pub const CH_RCS_B: u16 = 0o006;
    /// DSKY relay display word output.
    pub const CH_DSKY_OUT: u16 = 0o010;
    /// DSKY annunciator / DPS engine on/off discrete flags.
    pub const CH_DPS_DISCRETE: u16 = 0o011;
    /// DPS throttle DAC / TVC trim command word.
    pub const CH_DPS_THROTTLE: u16 = 0o012;
    /// DSKY main keycode input.
    pub const CH_DSKY_KEY_IN: u16 = 0o015;
    /// IMU CDU X / Y / Z incremental pulse counters.
    pub const CH_IMU_CDU_X: u16 = 0o032;
    pub const CH_IMU_CDU_Y: u16 = 0o033;
    pub const CH_IMU_CDU_Z: u16 = 0o034;
    /// Landing Radar (LR) altitude & velocity hook channel.
    pub const CH_RADAR_ALT: u16 = 0o035;
}

/// Configuration for launching or attaching to an external `yaAGC` process.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct YaAgcConfig {
    /// Path to locally installed `yaAGC` binary (optional; falls back to PATH lookup).
    pub binary_path: Option<String>,
    /// Path to user-supplied Luminary Block II core rope ROM (e.g. `Luminary099.bin`).
    pub rom_path: Option<String>,
    /// Localhost TCP port used by `yaAGC --port=<port>`.
    pub port: u16,
}

impl Default for YaAgcConfig {
    fn default() -> Self {
        Self {
            binary_path: None,
            rom_path: None,
            port: 19697,
        }
    }
}

/// Runtime status of the `yaAGC` IPC adapter.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum YaAgcStatus {
    Connected,
    MissingBinary(String),
    MissingRom(String),
    Disconnected(String),
}

impl YaAgcStatus {
    pub fn short_badge(&self) -> &'static str {
        match self {
            Self::Connected => "yaAGC-LIVE",
            Self::MissingBinary(_) => "yaAGC-NO-BIN",
            Self::MissingRom(_) => "yaAGC-NO-ROM",
            Self::Disconnected(_) => "yaAGC-OFFLINE",
        }
    }
}

/// Live Apollo DSKY display state decoded from AGC channel 0o010 / 0o011.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct DskyDisplayState {
    pub prog: String,
    pub verb: String,
    pub noun: String,
    pub r1: String,
    pub r2: String,
    pub r3: String,
    pub comp_acty: bool,
    pub prog_alarm: bool,
    pub alt_light: bool,
    pub vel_light: bool,
    pub no_att: bool,
}

impl Default for DskyDisplayState {
    fn default() -> Self {
        Self {
            prog: "63".to_owned(),
            verb: "06".to_owned(),
            noun: "68".to_owned(),
            r1: "+01500".to_owned(),
            r2: "-00042".to_owned(),
            r3: "+00120".to_owned(),
            comp_acty: false,
            prog_alarm: false,
            alt_light: false,
            vel_light: false,
            no_att: false,
        }
    }
}

/// Decoded AGC actuator outputs for the Apollo LM Descent Stage.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AgcActuatorOutputs {
    /// 16-bit RCS jet bitmask (channels 0o005 & 0o006).
    pub rcs_jets_a: u16,
    pub rcs_jets_b: u16,
    /// DPS engine ignition discrete (from channel 0o011).
    pub dps_ignition: bool,
    /// DPS normalized throttle [0.0..1.0] (10%..100% LM descent engine).
    pub dps_throttle: f64,
}

/// Encode a 4-byte VirtualAGC I/O channel packet (channel 0..511, 15-bit value).
/// Follows the VirtualAGC socket wire format:
/// byte0 = 0x00 | ((chan >> 3) & 0x3F), byte1 = 0x40 | ((chan & 7) << 3) | ((val >> 12) & 7),
/// byte2 = 0x80 | ((val >> 6) & 0x3F), byte3 = 0xC0 | (val & 0x3F).
pub fn encode_io_packet(channel: u16, value: u16) -> [u8; 4] {
    let ch = channel & 0x01FF;
    let v = value & 0x7FFF;
    [
        ((ch >> 3) & 0x3F) as u8,
        0x40 | (((ch & 0x07) << 3) as u8) | (((v >> 12) & 0x07) as u8),
        0x80 | (((v >> 6) & 0x3F) as u8),
        0xC0 | ((v & 0x3F) as u8),
    ]
}

/// Decode a 4-byte VirtualAGC I/O channel packet into `(channel, value)`.
pub fn decode_io_packet(pkt: [u8; 4]) -> Option<(u16, u16)> {
    if (pkt[0] & 0xC0) != 0x00
        || (pkt[1] & 0xC0) != 0x40
        || (pkt[2] & 0xC0) != 0x80
        || (pkt[3] & 0xC0) != 0xC0
    {
        return None;
    }
    let ch = (((pkt[0] & 0x3F) as u16) << 3) | (((pkt[1] >> 3) & 0x07) as u16);
    let val = (((pkt[1] & 0x07) as u16) << 12)
        | (((pkt[2] & 0x3F) as u16) << 6)
        | ((pkt[3] & 0x3F) as u16);
    Some((ch, val))
}

/// Out-of-process `yaAGC` IPC client with graceful missing-binary / missing-ROM fallback.
pub struct YaAgcAdapter {
    pub config: YaAgcConfig,
    pub status: YaAgcStatus,
    pub dsky: DskyDisplayState,
    pub outputs: AgcActuatorOutputs,
    stream: Option<TcpStream>,
    pub packets_tx: u64,
    pub packets_rx: u64,
}

impl YaAgcAdapter {
    /// Probe local binary/ROM availability and attempt localhost IPC connection if running.
    pub fn connect_or_fallback(config: YaAgcConfig) -> Self {
        let mut adapter = Self {
            config: config.clone(),
            status: YaAgcStatus::Disconnected("not initialized".to_owned()),
            dsky: DskyDisplayState::default(),
            outputs: AgcActuatorOutputs::default(),
            stream: None,
            packets_tx: 0,
            packets_rx: 0,
        };

        // Try attaching to an already-running local yaAGC daemon first
        let addr: SocketAddr = ([127, 0, 0, 1], config.port).into();
        if let Ok(s) = TcpStream::connect_timeout(&addr, Duration::from_millis(80)) {
            let _ = s.set_nonblocking(true);
            adapter.stream = Some(s);
            adapter.status = YaAgcStatus::Connected;
            return adapter;
        }

        // Otherwise check whether local binary & ROM are supplied so UI gives a clear actionable status
        let has_bin = config
            .binary_path
            .as_deref()
            .map(|p| Path::new(p).is_file())
            .unwrap_or(false)
            || find_in_path("yaAGC").is_some();
        if !has_bin {
            adapter.status = YaAgcStatus::MissingBinary(
                "yaAGC binary not installed locally (see docs/yaagc.md; using fallback DSKY)".to_owned(),
            );
            return adapter;
        }
        let has_rom = config
            .rom_path
            .as_deref()
            .map(|p| Path::new(p).is_file())
            .unwrap_or(false);
        if !has_rom {
            adapter.status = YaAgcStatus::MissingRom(
                "Luminary Block II ROM not supplied locally (see docs/yaagc.md; no ROM bundled)".to_owned(),
            );
            return adapter;
        }
        adapter.status = YaAgcStatus::Disconnected(format!(
            "yaAGC binary & ROM found; start 'yaAGC --port={}' to attach live IPC",
            config.port
        ));
        adapter
    }

    /// Push IMU CDU pulses and Landing Radar altitude to the connected `yaAGC` process.
    pub fn send_sensors(&mut self, cdu_xyz: [u16; 3], radar_alt_m: f64) {
        let alt_word = (radar_alt_m.clamp(0.0, 32_767.0) as u16) & 0x7FFF;
        let packets = [
            encode_io_packet(channels::CH_IMU_CDU_X, cdu_xyz[0]),
            encode_io_packet(channels::CH_IMU_CDU_Y, cdu_xyz[1]),
            encode_io_packet(channels::CH_IMU_CDU_Z, cdu_xyz[2]),
            encode_io_packet(channels::CH_RADAR_ALT, alt_word),
        ];
        if let Some(s) = self.stream.as_mut() {
            for p in packets {
                if s.write_all(&p).is_ok() {
                    self.packets_tx = self.packets_tx.saturating_add(1);
                }
            }
        }
    }

    /// Send a DSKY keycode press (e.g., VERB=0o21, NOUN=0o37, PRO=0o32, ENTR=0o34).
    pub fn send_dsky_key(&mut self, keycode: u16) {
        let pkt = encode_io_packet(channels::CH_DSKY_KEY_IN, keycode);
        if let Some(s) = self.stream.as_mut() {
            if s.write_all(&pkt).is_ok() {
                self.packets_tx = self.packets_tx.saturating_add(1);
            }
        }
    }

    /// Non-blocking poll of incoming AGC channel packets.
    pub fn poll_outputs(&mut self) {
        let mut buf = [0u8; 64];
        let n = match self.stream.as_mut() {
            Some(s) => match s.read(&mut buf) {
                Ok(n) => n,
                Err(_) => 0,
            },
            None => 0,
        };
        let mut i = 0;
        while i + 4 <= n {
            if let Some((ch, val)) = decode_io_packet([buf[i], buf[i + 1], buf[i + 2], buf[i + 3]]) {
                self.packets_rx = self.packets_rx.saturating_add(1);
                match ch {
                    channels::CH_RCS_A => self.outputs.rcs_jets_a = val,
                    channels::CH_RCS_B => self.outputs.rcs_jets_b = val,
                    channels::CH_DPS_DISCRETE => {
                        self.outputs.dps_ignition = (val & 0x0001) != 0;
                        self.dsky.comp_acty = (val & 0x0002) != 0;
                        self.dsky.prog_alarm = (val & 0x0004) != 0;
                    }
                    channels::CH_DPS_THROTTLE => {
                        self.outputs.dps_throttle = (val as f64 / 32_767.0).clamp(0.0, 1.0);
                    }
                    _ => {}
                }
            }
            i += 4;
        }
    }

    /// Update fallback DSKY readouts from live sim telemetry when running without live `yaAGC`.
    pub fn update_fallback_dsky(&mut self, alt_m: f64, vs_mps: f64, h_speed_mps: f64, prog: &str) {
        self.dsky.prog = prog.to_owned();
        self.dsky.r1 = format!("{:+06}", (alt_m.round() as i64).clamp(-99_999, 99_999));
        self.dsky.r2 = format!("{:+06}", ((vs_mps * 10.0).round() as i64).clamp(-99_999, 99_999));
        self.dsky.r3 = format!("{:+06}", ((h_speed_mps * 10.0).round() as i64).clamp(-99_999, 99_999));
    }
}

fn find_in_path(bin: &str) -> Option<String> {
    std::env::var("PATH").ok()?.split(':').find_map(|dir| {
        let p = Path::new(dir).join(bin);
        if p.is_file() {
            Some(p.to_string_lossy().into_owned())
        } else {
            None
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wire_packet_roundtrip() {
        for &(ch, val) in &[
            (channels::CH_RCS_A, 0x1234),
            (channels::CH_DPS_THROTTLE, 0x7FFF),
            (channels::CH_IMU_CDU_X, 0x0000),
            (channels::CH_RADAR_ALT, 15_000),
        ] {
            let pkt = encode_io_packet(ch, val);
            let dec = decode_io_packet(pkt).expect("valid packet");
            assert_eq!(dec, (ch, val));
        }
        assert!(decode_io_packet([0xFF, 0xFF, 0xFF, 0xFF]).is_none());
    }

    #[test]
    fn graceful_fallback_when_binary_or_rom_absent() {
        let cfg = YaAgcConfig {
            binary_path: Some("/tmp/nonexistent_yaagc_bin".to_owned()),
            rom_path: Some("/tmp/nonexistent_luminary.bin".to_owned()),
            port: 19699,
        };
        let mut adapter = YaAgcAdapter::connect_or_fallback(cfg);
        assert!(
            matches!(adapter.status, YaAgcStatus::MissingBinary(_) | YaAgcStatus::MissingRom(_)),
            "expected graceful missing binary/ROM fallback, got {:?}",
            adapter.status
        );
        adapter.update_fallback_dsky(1250.0, -18.5, 42.0, "64");
        assert_eq!(adapter.dsky.prog, "64");
        assert_eq!(adapter.dsky.r1, "+01250");
    }
}
