//! `cislunar-vbus-proto` — Canonical framed binary wire protocol between Cislunar host
//! (`VirtualBus`) and the Yocto Linux flight-software daemon (`cislunar-fswd`).
//!
//! Wire layout (little-endian):
//! ```text
//! [0..4]   magic       = b"CSLV" (0x43534C56)
//! [4]      version     = 1
//! [5]      kind        = MsgKind as u8
//! [6..10]  seq         = u32
//! [10..18] timestamp_ms= u64
//! [18..20] payload_len = u16 (<= 4096)
//! [20..20+N] payload   = N bytes
//! [20+N..24+N] crc32   = IEEE 802.3 CRC-32 over bytes [0..20+N]
//! ```

use std::io::{Read, Write};

use serde::{Deserialize, Serialize};

pub const VBUS_MAGIC: [u8; 4] = *b"CSLV";
pub const VBUS_VERSION: u8 = 1;
pub const VBUS_HEADER_LEN: usize = 20;
pub const VBUS_CRC_LEN: usize = 4;
pub const VBUS_MAX_PAYLOAD: usize = 4096;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum MsgKind {
    SensorFrame = 1,
    ActuatorCmd = 2,
    ConsoleInput = 3,
    ConsoleOutput = 4,
    Heartbeat = 5,
    PowerRailEvent = 6,
    SeuFaultEvent = 7,
}

impl MsgKind {
    pub fn from_u8(v: u8) -> Option<Self> {
        match v {
            1 => Some(Self::SensorFrame),
            2 => Some(Self::ActuatorCmd),
            3 => Some(Self::ConsoleInput),
            4 => Some(Self::ConsoleOutput),
            5 => Some(Self::Heartbeat),
            6 => Some(Self::PowerRailEvent),
            7 => Some(Self::SeuFaultEvent),
            _ => None,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FrameError {
    TooShort,
    BadMagic([u8; 4]),
    UnsupportedVersion(u8),
    UnknownKind(u8),
    PayloadTooLarge(usize),
    Truncated { expected: usize, actual: usize },
    CrcMismatch { expected: u32, actual: u32 },
    DecodePayload(String),
}

impl std::fmt::Display for FrameError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::TooShort => write!(f, "vbus frame shorter than 24-byte minimum"),
            Self::BadMagic(m) => write!(f, "bad vbus magic {m:?}"),
            Self::UnsupportedVersion(v) => write!(f, "unsupported vbus protocol version {v}"),
            Self::UnknownKind(k) => write!(f, "unknown vbus message kind {k}"),
            Self::PayloadTooLarge(n) => write!(f, "vbus payload {n} > {VBUS_MAX_PAYLOAD}"),
            Self::Truncated { expected, actual } => {
                write!(f, "truncated vbus frame: expected {expected} bytes, got {actual}")
            }
            Self::CrcMismatch { expected, actual } => {
                write!(f, "vbus CRC-32 mismatch: expected 0x{expected:08X}, got 0x{actual:08X}")
            }
            Self::DecodePayload(s) => write!(f, "vbus payload decode error: {s}"),
        }
    }
}

impl std::error::Error for FrameError {}

/// IEEE 802.3 CRC-32 (polynomial `0xEDB88320`).
pub fn ieee_crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFF_u32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

/// Flip a deterministic bit in an encoded wire frame (simulates a radiation SEU on the bus).
pub fn inject_bitflip(wire: &mut [u8], byte_offset: usize, bit: u8) {
    if !wire.is_empty() {
        let idx = byte_offset % wire.len();
        wire[idx] ^= 1u8 << (bit & 7);
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct VBusFrame {
    pub kind: MsgKind,
    pub seq: u32,
    pub timestamp_ms: u64,
    pub payload: Vec<u8>,
}

pub fn encode_frame(frame: &VBusFrame) -> Result<Vec<u8>, FrameError> {
    if frame.payload.len() > VBUS_MAX_PAYLOAD {
        return Err(FrameError::PayloadTooLarge(frame.payload.len()));
    }
    let mut out = Vec::with_capacity(VBUS_HEADER_LEN + frame.payload.len() + VBUS_CRC_LEN);
    out.extend_from_slice(&VBUS_MAGIC);
    out.push(VBUS_VERSION);
    out.push(frame.kind as u8);
    out.extend_from_slice(&frame.seq.to_le_bytes());
    out.extend_from_slice(&frame.timestamp_ms.to_le_bytes());
    out.extend_from_slice(&(frame.payload.len() as u16).to_le_bytes());
    out.extend_from_slice(&frame.payload);
    let crc = ieee_crc32(&out);
    out.extend_from_slice(&crc.to_le_bytes());
    Ok(out)
}

pub fn decode_frame(buf: &[u8]) -> Result<(VBusFrame, usize), FrameError> {
    if buf.len() < VBUS_HEADER_LEN + VBUS_CRC_LEN {
        return Err(FrameError::TooShort);
    }
    let magic = [buf[0], buf[1], buf[2], buf[3]];
    if magic != VBUS_MAGIC {
        return Err(FrameError::BadMagic(magic));
    }
    let ver = buf[4];
    if ver != VBUS_VERSION {
        return Err(FrameError::UnsupportedVersion(ver));
    }
    let kind = MsgKind::from_u8(buf[5]).ok_or(FrameError::UnknownKind(buf[5]))?;
    let seq = u32::from_le_bytes([buf[6], buf[7], buf[8], buf[9]]);
    let timestamp_ms = u64::from_le_bytes([
        buf[10], buf[11], buf[12], buf[13], buf[14], buf[15], buf[16], buf[17],
    ]);
    let payload_len = u16::from_le_bytes([buf[18], buf[19]]) as usize;
    if payload_len > VBUS_MAX_PAYLOAD {
        return Err(FrameError::PayloadTooLarge(payload_len));
    }
    let total = VBUS_HEADER_LEN + payload_len + VBUS_CRC_LEN;
    if buf.len() < total {
        return Err(FrameError::Truncated {
            expected: total,
            actual: buf.len(),
        });
    }
    let body_end = VBUS_HEADER_LEN + payload_len;
    let actual_crc = ieee_crc32(&buf[..body_end]);
    let expected_crc = u32::from_le_bytes([
        buf[body_end],
        buf[body_end + 1],
        buf[body_end + 2],
        buf[body_end + 3],
    ]);
    if actual_crc != expected_crc {
        return Err(FrameError::CrcMismatch {
            expected: expected_crc,
            actual: actual_crc,
        });
    }
    Ok((
        VBusFrame {
            kind,
            seq,
            timestamp_ms,
            payload: buf[VBUS_HEADER_LEN..body_end].to_vec(),
        },
        total,
    ))
}

/// Write one framed packet to any stream (TCP, Unix socket, or `/dev/virtio-ports/vport0p1`).
pub fn write_frame<W: Write>(w: &mut W, frame: &VBusFrame) -> std::io::Result<()> {
    let wire = encode_frame(frame)
        .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e.to_string()))?;
    w.write_all(&wire)?;
    w.flush()
}

/// Read one framed packet from a blocking/timeout stream, validating magic, length, and CRC-32.
pub fn read_frame<R: Read>(r: &mut R) -> Result<VBusFrame, std::io::Error> {
    let mut hdr = [0u8; VBUS_HEADER_LEN];
    r.read_exact(&mut hdr)?;
    if hdr[0..4] != VBUS_MAGIC {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            format!("bad vbus magic {:?}", &hdr[0..4]),
        ));
    }
    let payload_len = u16::from_le_bytes([hdr[18], hdr[19]]) as usize;
    if payload_len > VBUS_MAX_PAYLOAD {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            format!("vbus payload {payload_len} exceeds max"),
        ));
    }
    let mut full = vec![0u8; VBUS_HEADER_LEN + payload_len + VBUS_CRC_LEN];
    full[..VBUS_HEADER_LEN].copy_from_slice(&hdr);
    r.read_exact(&mut full[VBUS_HEADER_LEN..])?;
    let (frame, _) = decode_frame(&full)
        .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e.to_string()))?;
    Ok(frame)
}

/// Compact binary sensor frame sent host → Yocto Linux `cislunar-fswd` (fixed 84 bytes).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct VBusSensorFrame {
    pub sim_time_s: f64,
    pub phase_code: u8,
    pub crashed: bool,
    pub powered: bool,
    pub hat_m: f64,
    pub v_vert_mps: f64,
    pub v_horiz_mps: f64,
    pub throttle_meas: f64,
    pub omega_body: [f64; 3],
    pub bus_voltage_v: f64,
    pub battery_soc: f64,
    pub pc_bar: f64,
    pub of_ratio: f64,
    pub rcs_mask: u16,
}

impl VBusSensorFrame {
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut b = Vec::with_capacity(96);
        b.extend_from_slice(&self.sim_time_s.to_le_bytes());
        b.push(self.phase_code);
        b.push(if self.crashed { 1 } else { 0 } | if self.powered { 2 } else { 0 });
        b.extend_from_slice(&self.rcs_mask.to_le_bytes());
        for v in [
            self.hat_m,
            self.v_vert_mps,
            self.v_horiz_mps,
            self.throttle_meas,
            self.omega_body[0],
            self.omega_body[1],
            self.omega_body[2],
            self.bus_voltage_v,
            self.battery_soc,
            self.pc_bar,
            self.of_ratio,
        ] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        b
    }

    pub fn from_bytes(b: &[u8]) -> Result<Self, FrameError> {
        if b.len() < 12 + 11 * 8 {
            return Err(FrameError::DecodePayload("sensor frame too short".into()));
        }
        let rf = |off: usize| -> f64 {
            f64::from_le_bytes(b[off..off + 8].try_into().unwrap())
        };
        let flags = b[9];
        Ok(Self {
            sim_time_s: rf(0),
            phase_code: b[8],
            crashed: (flags & 1) != 0,
            powered: (flags & 2) != 0,
            rcs_mask: u16::from_le_bytes([b[10], b[11]]),
            hat_m: rf(12),
            v_vert_mps: rf(20),
            v_horiz_mps: rf(28),
            throttle_meas: rf(36),
            omega_body: [rf(44), rf(52), rf(60)],
            bus_voltage_v: rf(68),
            battery_soc: rf(76),
            pc_bar: rf(84),
            of_ratio: rf(92),
        })
    }
}

/// Actuator command + flight status returned Yocto Linux `cislunar-fswd` → host.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct VBusActuatorCmd {
    pub seq_ack: u32,
    pub throttle_cmd: f32,
    pub tvc_pitch_rad: f32,
    pub tvc_yaw_rad: f32,
    pub rcs_torque_cmd: [f32; 3],
    pub cpu_load_pct: f32,
    pub uptime_s: f32,
    pub watchdog_ok: bool,
    pub situation: String,
}

impl VBusActuatorCmd {
    pub fn to_bytes(&self) -> Vec<u8> {
        let sb = self.situation.as_bytes();
        let slen = sb.len().min(64) as u8;
        let mut b = Vec::with_capacity(38 + slen as usize);
        b.extend_from_slice(&self.seq_ack.to_le_bytes());
        for v in [
            self.throttle_cmd,
            self.tvc_pitch_rad,
            self.tvc_yaw_rad,
            self.rcs_torque_cmd[0],
            self.rcs_torque_cmd[1],
            self.rcs_torque_cmd[2],
            self.cpu_load_pct,
            self.uptime_s,
        ] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        b.push(if self.watchdog_ok { 1 } else { 0 });
        b.push(slen);
        b.extend_from_slice(&sb[..slen as usize]);
        b
    }

    pub fn from_bytes(b: &[u8]) -> Result<Self, FrameError> {
        if b.len() < 38 {
            return Err(FrameError::DecodePayload("actuator cmd too short".into()));
        }
        let rf = |off: usize| -> f32 {
            f32::from_le_bytes(b[off..off + 4].try_into().unwrap())
        };
        let slen = b[37] as usize;
        if b.len() < 38 + slen {
            return Err(FrameError::DecodePayload("actuator situation truncated".into()));
        }
        let situation = String::from_utf8_lossy(&b[38..38 + slen]).into_owned();
        Ok(Self {
            seq_ack: u32::from_le_bytes(b[0..4].try_into().unwrap()),
            throttle_cmd: rf(4),
            tvc_pitch_rad: rf(8),
            tvc_yaw_rad: rf(12),
            rcs_torque_cmd: [rf(16), rf(20), rf(24)],
            cpu_load_pct: rf(28),
            uptime_s: rf(32),
            watchdog_ok: b[36] != 0,
            situation,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct VBusPowerRail {
    pub powered: bool,
    pub bus_mv: u16,
}

impl VBusPowerRail {
    pub fn to_bytes(self) -> Vec<u8> {
        let mut b = Vec::with_capacity(3);
        b.push(if self.powered { 1 } else { 0 });
        b.extend_from_slice(&self.bus_mv.to_le_bytes());
        b
    }

    pub fn from_bytes(b: &[u8]) -> Result<Self, FrameError> {
        if b.len() < 3 {
            return Err(FrameError::DecodePayload("power rail payload too short".into()));
        }
        Ok(Self {
            powered: b[0] != 0,
            bus_mv: u16::from_le_bytes([b[1], b[2]]),
        })
    }
}

/// Phase code mapping shared between `sim` and `cislunar-fswd`.
pub const PHASE_ORBIT: u8 = 0;
pub const PHASE_PDI_BRAKING: u8 = 1;
pub const PHASE_APPROACH: u8 = 2;
pub const PHASE_TERMINAL: u8 = 3;
pub const PHASE_TOUCHDOWN: u8 = 4;
pub const PHASE_LANDED: u8 = 5;
pub const PHASE_CRASHED: u8 = 6;
