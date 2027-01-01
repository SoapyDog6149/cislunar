//! `cislunar-vbus-proto` v2 — Canonical framed binary wire protocol between Cislunar host
//! (`VirtualBus` + `HardwareGraphState`) and the Yocto Linux flight-software daemon (`cislunar-fswd`).
//!
//! Wire layout (little-endian):
//! ```text
//! [0..4]   magic       = b"CSLV" (0x43534C56)
//! [4]      version     = 1 (legacy) or 2 (Phase 13 per-node peripherals)
//! [5]      kind        = MsgKind as u8
//! [6..10]  seq         = u32
//! [10..18] timestamp_ms= u64
//! [18..20] payload_len = u16 (<= 8192)
//! [20..20+N] payload   = N bytes
//! [20+N..24+N] crc32   = IEEE 802.3 CRC-32 over bytes [0..20+N]
//! ```

use std::io::{Read, Write};

use serde::{Deserialize, Serialize};

pub const VBUS_MAGIC: [u8; 4] = *b"CSLV";
pub const VBUS_VERSION_V1: u8 = 1;
pub const VBUS_VERSION_V2: u8 = 2;
pub const VBUS_VERSION: u8 = VBUS_VERSION_V2;
pub const VBUS_HEADER_LEN: usize = 20;
pub const VBUS_CRC_LEN: usize = 4;
pub const VBUS_MAX_PAYLOAD: usize = 8192;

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
    // v2 per-node peripheral descriptors & hardware-in-the-loop frames
    PeripheralManifest = 8,
    IioSampleFrame = 9,
    GpioPowerFrame = 10,
    PwmActuatorFrame = 11,
    BusStatusFrame = 12,
    PeripheralCommand = 13,
    /// Stage 4 env / RF / charging / NPSH telemetry (live-inertia path only).
    Stage4TelemFrame = 14,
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
            8 => Some(Self::PeripheralManifest),
            9 => Some(Self::IioSampleFrame),
            10 => Some(Self::GpioPowerFrame),
            11 => Some(Self::PwmActuatorFrame),
            12 => Some(Self::BusStatusFrame),
            13 => Some(Self::PeripheralCommand),
            14 => Some(Self::Stage4TelemFrame),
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

/// Decode one frame from the front of `buf`, returning `(frame, bytes_consumed)`.
/// Accepts both protocol v1 (legacy) and v2 (Phase 13 per-node peripherals).
pub fn decode_frame(buf: &[u8]) -> Result<(VBusFrame, usize), FrameError> {
    if buf.len() < VBUS_HEADER_LEN + VBUS_CRC_LEN {
        return Err(FrameError::TooShort);
    }
    let magic: [u8; 4] = [buf[0], buf[1], buf[2], buf[3]];
    if magic != VBUS_MAGIC {
        return Err(FrameError::BadMagic(magic));
    }
    let ver = buf[4];
    if ver != VBUS_VERSION_V1 && ver != VBUS_VERSION_V2 {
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

/// Compact binary sensor frame sent host -> Yocto Linux `cislunar-fswd` (v1/v2 compatible).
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
        let mut b = Vec::with_capacity(100);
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

/// Compact actuator command frame sent Yocto Linux `cislunar-fswd` -> host.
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
        let sit = self.situation.as_bytes();
        let sit_len = sit.len().min(64);
        let mut b = Vec::with_capacity(38 + sit_len);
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
        b.push(sit_len as u8);
        b.extend_from_slice(&sit[..sit_len]);
        b
    }

    pub fn from_bytes(b: &[u8]) -> Result<Self, FrameError> {
        if b.len() < 38 {
            return Err(FrameError::DecodePayload("actuator cmd too short".into()));
        }
        let rf = |off: usize| -> f32 {
            f32::from_le_bytes(b[off..off + 4].try_into().unwrap())
        };
        let sit_len = b[37] as usize;
        if b.len() < 38 + sit_len {
            return Err(FrameError::DecodePayload("actuator situation truncated".into()));
        }
        let situation = String::from_utf8_lossy(&b[38..38 + sit_len]).into_owned();
        Ok(Self {
            seq_ack: u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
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
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut b = Vec::with_capacity(3);
        b.push(if self.powered { 1 } else { 0 });
        b.extend_from_slice(&self.bus_mv.to_le_bytes());
        b
    }

    pub fn from_bytes(b: &[u8]) -> Result<Self, FrameError> {
        if b.len() < 3 {
            return Err(FrameError::DecodePayload("power rail frame too short".into()));
        }
        Ok(Self {
            powered: b[0] != 0,
            bus_mv: u16::from_le_bytes([b[1], b[2]]),
        })
    }
}

// ============================================================================
// cislunar-vbus-proto v2: Per-Node Peripheral Descriptors & HIL Payloads
// ============================================================================

pub const BUS_PROTO_CAN: u8 = 0;
pub const BUS_PROTO_CAN_FD: u8 = 1;
pub const BUS_PROTO_1553B: u8 = 2;
pub const BUS_PROTO_SPACEWIRE: u8 = 3;
pub const BUS_PROTO_ETH_TSN: u8 = 4;
pub const BUS_PROTO_SPI: u8 = 5;
pub const BUS_PROTO_I2C: u8 = 6;
pub const BUS_PROTO_RS422: u8 = 7;

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct VBusRailDesc {
    pub id: String,
    pub feeds_fcc: bool,
    pub v_nom_mv: i32,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct VBusSspcDesc {
    pub id: String,
    pub rail_idx: i16,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct VBusBusDesc {
    pub id: String,
    pub dev_name: String,
    pub protocol: u8,
    pub rail_idx: i16,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct VBusIioDesc {
    pub id: String,
    pub kind: String,
    pub bits: u8,
    pub rail_idx: i16,
    pub bus_idx: i16,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct VBusValveDesc {
    pub id: String,
    pub rail_idx: i16,
    pub bus_idx: i16,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct VBusPwmDesc {
    pub id: String,
    pub rail_idx: i16,
    pub sspc_idx: i16,
    pub bus_idx: i16,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct VBusPyroDesc {
    pub id: String,
    pub bank_id: String,
}

/// Typed per-node peripheral manifest generated from the craft's TOMLs.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct VBusPeripheralManifest {
    pub craft_id: String,
    pub rails: Vec<VBusRailDesc>,
    pub sspcs: Vec<VBusSspcDesc>,
    pub buses: Vec<VBusBusDesc>,
    pub iio_nodes: Vec<VBusIioDesc>,
    pub valves: Vec<VBusValveDesc>,
    pub pwm_nodes: Vec<VBusPwmDesc>,
    pub pyros: Vec<VBusPyroDesc>,
}

impl VBusPeripheralManifest {
    fn write_str(b: &mut Vec<u8>, s: &str) {
        let bytes = s.as_bytes();
        let n = bytes.len().min(255);
        b.push(n as u8);
        b.extend_from_slice(&bytes[..n]);
    }

    fn read_str(b: &[u8], o: &mut usize) -> Result<String, FrameError> {
        if *o >= b.len() {
            return Err(FrameError::DecodePayload("manifest str len eof".into()));
        }
        let n = b[*o] as usize;
        *o += 1;
        if *o + n > b.len() {
            return Err(FrameError::DecodePayload("manifest str body eof".into()));
        }
        let s = String::from_utf8_lossy(&b[*o..*o + n]).into_owned();
        *o += n;
        Ok(s)
    }

    fn read_u8(b: &[u8], o: &mut usize) -> Result<u8, FrameError> {
        if *o >= b.len() { return Err(FrameError::DecodePayload("manifest u8 eof".into())); }
        let v = b[*o]; *o += 1; Ok(v)
    }

    fn read_i16(b: &[u8], o: &mut usize) -> Result<i16, FrameError> {
        if *o + 2 > b.len() { return Err(FrameError::DecodePayload("manifest i16 eof".into())); }
        let v = i16::from_le_bytes([b[*o], b[*o + 1]]); *o += 2; Ok(v)
    }

    fn read_i32(b: &[u8], o: &mut usize) -> Result<i32, FrameError> {
        if *o + 4 > b.len() { return Err(FrameError::DecodePayload("manifest i32 eof".into())); }
        let v = i32::from_le_bytes([b[*o], b[*o + 1], b[*o + 2], b[*o + 3]]); *o += 4; Ok(v)
    }

    pub fn to_bytes(&self) -> Result<Vec<u8>, FrameError> {
        let mut b = Vec::with_capacity(512);
        Self::write_str(&mut b, &self.craft_id);
        b.push(self.rails.len().min(32) as u8);
        for r in self.rails.iter().take(32) {
            Self::write_str(&mut b, &r.id);
            b.push(if r.feeds_fcc { 1 } else { 0 });
            b.extend_from_slice(&r.v_nom_mv.to_le_bytes());
        }
        b.push(self.sspcs.len().min(32) as u8);
        for s in self.sspcs.iter().take(32) {
            Self::write_str(&mut b, &s.id);
            b.extend_from_slice(&s.rail_idx.to_le_bytes());
        }
        b.push(self.buses.len().min(32) as u8);
        for bus in self.buses.iter().take(32) {
            Self::write_str(&mut b, &bus.id);
            Self::write_str(&mut b, &bus.dev_name);
            b.push(bus.protocol);
            b.extend_from_slice(&bus.rail_idx.to_le_bytes());
        }
        b.push(self.iio_nodes.len().min(64) as u8);
        for n in self.iio_nodes.iter().take(64) {
            Self::write_str(&mut b, &n.id);
            Self::write_str(&mut b, &n.kind);
            b.push(n.bits);
            b.extend_from_slice(&n.rail_idx.to_le_bytes());
            b.extend_from_slice(&n.bus_idx.to_le_bytes());
        }
        b.push(self.valves.len().min(32) as u8);
        for v in self.valves.iter().take(32) {
            Self::write_str(&mut b, &v.id);
            b.extend_from_slice(&v.rail_idx.to_le_bytes());
            b.extend_from_slice(&v.bus_idx.to_le_bytes());
        }
        b.push(self.pwm_nodes.len().min(32) as u8);
        for p in self.pwm_nodes.iter().take(32) {
            Self::write_str(&mut b, &p.id);
            b.extend_from_slice(&p.rail_idx.to_le_bytes());
            b.extend_from_slice(&p.sspc_idx.to_le_bytes());
            b.extend_from_slice(&p.bus_idx.to_le_bytes());
        }
        b.push(self.pyros.len().min(16) as u8);
        for py in self.pyros.iter().take(16) {
            Self::write_str(&mut b, &py.id);
            Self::write_str(&mut b, &py.bank_id);
        }
        Ok(b)
    }

    pub fn from_bytes(b: &[u8]) -> Result<Self, FrameError> {
        let mut o = 0usize;
        let craft_id = Self::read_str(b, &mut o)?;
        let n_rails = Self::read_u8(b, &mut o)? as usize;
        let mut rails = Vec::with_capacity(n_rails);
        for _ in 0..n_rails {
            let id = Self::read_str(b, &mut o)?;
            let feeds_fcc = Self::read_u8(b, &mut o)? != 0;
            let v_nom_mv = Self::read_i32(b, &mut o)?;
            rails.push(VBusRailDesc { id, feeds_fcc, v_nom_mv });
        }
        let n_sspcs = Self::read_u8(b, &mut o)? as usize;
        let mut sspcs = Vec::with_capacity(n_sspcs);
        for _ in 0..n_sspcs {
            let id = Self::read_str(b, &mut o)?;
            let rail_idx = Self::read_i16(b, &mut o)?;
            sspcs.push(VBusSspcDesc { id, rail_idx });
        }
        let n_buses = Self::read_u8(b, &mut o)? as usize;
        let mut buses = Vec::with_capacity(n_buses);
        for _ in 0..n_buses {
            let id = Self::read_str(b, &mut o)?;
            let dev_name = Self::read_str(b, &mut o)?;
            let protocol = Self::read_u8(b, &mut o)?;
            let rail_idx = Self::read_i16(b, &mut o)?;
            buses.push(VBusBusDesc { id, dev_name, protocol, rail_idx });
        }
        let n_iio = Self::read_u8(b, &mut o)? as usize;
        let mut iio_nodes = Vec::with_capacity(n_iio);
        for _ in 0..n_iio {
            let id = Self::read_str(b, &mut o)?;
            let kind = Self::read_str(b, &mut o)?;
            let bits = Self::read_u8(b, &mut o)?;
            let rail_idx = Self::read_i16(b, &mut o)?;
            let bus_idx = Self::read_i16(b, &mut o)?;
            iio_nodes.push(VBusIioDesc { id, kind, bits, rail_idx, bus_idx });
        }
        let n_valves = Self::read_u8(b, &mut o)? as usize;
        let mut valves = Vec::with_capacity(n_valves);
        for _ in 0..n_valves {
            let id = Self::read_str(b, &mut o)?;
            let rail_idx = Self::read_i16(b, &mut o)?;
            let bus_idx = Self::read_i16(b, &mut o)?;
            valves.push(VBusValveDesc { id, rail_idx, bus_idx });
        }
        let n_pwm = Self::read_u8(b, &mut o)? as usize;
        let mut pwm_nodes = Vec::with_capacity(n_pwm);
        for _ in 0..n_pwm {
            let id = Self::read_str(b, &mut o)?;
            let rail_idx = Self::read_i16(b, &mut o)?;
            let sspc_idx = Self::read_i16(b, &mut o)?;
            let bus_idx = Self::read_i16(b, &mut o)?;
            pwm_nodes.push(VBusPwmDesc { id, rail_idx, sspc_idx, bus_idx });
        }
        let n_pyro = Self::read_u8(b, &mut o)? as usize;
        let mut pyros = Vec::with_capacity(n_pyro);
        for _ in 0..n_pyro {
            let id = Self::read_str(b, &mut o)?;
            let bank_id = Self::read_str(b, &mut o)?;
            pyros.push(VBusPyroDesc { id, bank_id });
        }
        Ok(Self { craft_id, rails, sspcs, buses, iio_nodes, valves, pwm_nodes, pyros })
    }
}

/// Raw quantized IIO-style ADC/sensor sample (NOT pre-cleaned sim float).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct VBusIioSample {
    pub node_idx: u16,
    pub raw_counts: u32,
    pub bits: u8,
    pub set_glitch: bool,
    pub stale: bool,
    pub fault_flags: u16,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct VBusIioFrame {
    pub samples: Vec<VBusIioSample>,
}

impl VBusIioFrame {
    pub fn to_bytes(&self) -> Vec<u8> {
        let n = self.samples.len().min(64);
        let mut b = Vec::with_capacity(2 + n * 11);
        b.extend_from_slice(&(n as u16).to_le_bytes());
        for s in &self.samples[..n] {
            b.extend_from_slice(&s.node_idx.to_le_bytes());
            b.extend_from_slice(&s.raw_counts.to_le_bytes());
            b.push(s.bits);
            b.push((if s.set_glitch { 1 } else { 0 }) | (if s.stale { 2 } else { 0 }));
            b.extend_from_slice(&s.fault_flags.to_le_bytes());
            b.push(0);
        }
        b
    }

    pub fn from_bytes(b: &[u8]) -> Result<Self, FrameError> {
        if b.len() < 2 {
            return Err(FrameError::DecodePayload("iio frame too short".into()));
        }
        let n = u16::from_le_bytes([b[0], b[1]]) as usize;
        if b.len() < 2 + n * 11 {
            return Err(FrameError::DecodePayload("iio samples truncated".into()));
        }
        let mut samples = Vec::with_capacity(n);
        for k in 0..n {
            let o = 2 + k * 11;
            let flags = b[o + 7];
            samples.push(VBusIioSample {
                node_idx: u16::from_le_bytes([b[o], b[o + 1]]),
                raw_counts: u32::from_le_bytes([b[o + 2], b[o + 3], b[o + 4], b[o + 5]]),
                bits: b[o + 6],
                set_glitch: (flags & 1) != 0,
                stale: (flags & 2) != 0,
                fault_flags: u16::from_le_bytes([b[o + 8], b[o + 9]]),
            });
        }
        Ok(Self { samples })
    }
}

/// Digital I/O & Power rail GPIO/sysfs frame (per-rail PGOOD/SEL, SSPC, valve cmd vs microswitch, pyro).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct VBusGpioPowerFrame {
    pub rail_pgood_mask: u32,
    pub rail_fcc_mask: u32,
    pub rail_sel_mask: u32,
    pub sspc_closed_mask: u32,
    pub sspc_tripped_mask: u32,
    pub valve_cmd_mask: u32,
    pub valve_sw_mask: u32,
    pub pyro_cont_mask: u16,
    pub pyro_arm_mask: u16,
}

impl VBusGpioPowerFrame {
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut b = Vec::with_capacity(32);
        for v in [
            self.rail_pgood_mask,
            self.rail_fcc_mask,
            self.rail_sel_mask,
            self.sspc_closed_mask,
            self.sspc_tripped_mask,
            self.valve_cmd_mask,
            self.valve_sw_mask,
        ] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        b.extend_from_slice(&self.pyro_cont_mask.to_le_bytes());
        b.extend_from_slice(&self.pyro_arm_mask.to_le_bytes());
        b
    }

    pub fn from_bytes(b: &[u8]) -> Result<Self, FrameError> {
        if b.len() < 32 {
            return Err(FrameError::DecodePayload("gpio power frame too short".into()));
        }
        let ru = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
        Ok(Self {
            rail_pgood_mask: ru(0),
            rail_fcc_mask: ru(4),
            rail_sel_mask: ru(8),
            sspc_closed_mask: ru(12),
            sspc_tripped_mask: ru(16),
            valve_cmd_mask: ru(20),
            valve_sw_mask: ru(24),
            pyro_cont_mask: u16::from_le_bytes([b[28], b[29]]),
            pyro_arm_mask: u16::from_le_bytes([b[30], b[31]]),
        })
    }
}

/// PWM / register-style actuator state & encoder/driver readback.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct VBusPwmState {
    pub node_idx: u16,
    pub duty_q15: i16,
    pub enable: bool,
    pub online: bool,
    pub encoder_counts: i32,
    pub driver_temp_dk: u16,
    pub fault_flags: u16,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct VBusPwmFrame {
    pub nodes: Vec<VBusPwmState>,
}

impl VBusPwmFrame {
    pub fn to_bytes(&self) -> Vec<u8> {
        let n = self.nodes.len().min(32);
        let mut b = Vec::with_capacity(2 + n * 14);
        b.extend_from_slice(&(n as u16).to_le_bytes());
        for s in &self.nodes[..n] {
            b.extend_from_slice(&s.node_idx.to_le_bytes());
            b.extend_from_slice(&s.duty_q15.to_le_bytes());
            b.push((if s.enable { 1 } else { 0 }) | (if s.online { 2 } else { 0 }));
            b.push(0);
            b.extend_from_slice(&s.encoder_counts.to_le_bytes());
            b.extend_from_slice(&s.driver_temp_dk.to_le_bytes());
            b.extend_from_slice(&s.fault_flags.to_le_bytes());
        }
        b
    }

    pub fn from_bytes(b: &[u8]) -> Result<Self, FrameError> {
        if b.len() < 2 {
            return Err(FrameError::DecodePayload("pwm frame too short".into()));
        }
        let n = u16::from_le_bytes([b[0], b[1]]) as usize;
        if b.len() < 2 + n * 14 {
            return Err(FrameError::DecodePayload("pwm nodes truncated".into()));
        }
        let mut nodes = Vec::with_capacity(n);
        for k in 0..n {
            let o = 2 + k * 14;
            let flags = b[o + 4];
            nodes.push(VBusPwmState {
                node_idx: u16::from_le_bytes([b[o], b[o + 1]]),
                duty_q15: i16::from_le_bytes([b[o + 2], b[o + 3]]),
                enable: (flags & 1) != 0,
                online: (flags & 2) != 0,
                encoder_counts: i32::from_le_bytes([b[o + 6], b[o + 7], b[o + 8], b[o + 9]]),
                driver_temp_dk: u16::from_le_bytes([b[o + 10], b[o + 11]]),
                fault_flags: u16::from_le_bytes([b[o + 12], b[o + 13]]),
            });
        }
        Ok(Self { nodes })
    }
}

/// Protocol-level bus status frame (CAN-FD ID/DLC/TEC/REC/bus-off, I2C stuck-SDA, SPI CS, RS-422 parity).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct VBusBusStatus {
    pub bus_idx: u16,
    pub protocol: u8,
    pub dlc: u8,
    pub frame_id: u32,
    pub tec: u16,
    pub rec: u16,
    pub bus_off: bool,
    pub i2c_sda_stuck: bool,
    pub spi_cs_err: u16,
    pub rs422_parity_err: u16,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct VBusBusStatusFrame {
    pub buses: Vec<VBusBusStatus>,
}

impl VBusBusStatusFrame {
    pub fn to_bytes(&self) -> Vec<u8> {
        let n = self.buses.len().min(32);
        let mut b = Vec::with_capacity(2 + n * 18);
        b.extend_from_slice(&(n as u16).to_le_bytes());
        for s in &self.buses[..n] {
            b.extend_from_slice(&s.bus_idx.to_le_bytes());
            b.push(s.protocol);
            b.push(s.dlc);
            b.extend_from_slice(&s.frame_id.to_le_bytes());
            b.extend_from_slice(&s.tec.to_le_bytes());
            b.extend_from_slice(&s.rec.to_le_bytes());
            b.push((if s.bus_off { 1 } else { 0 }) | (if s.i2c_sda_stuck { 2 } else { 0 }));
            b.push(0);
            b.extend_from_slice(&s.spi_cs_err.to_le_bytes());
            b.extend_from_slice(&s.rs422_parity_err.to_le_bytes());
        }
        b
    }

    pub fn from_bytes(b: &[u8]) -> Result<Self, FrameError> {
        if b.len() < 2 {
            return Err(FrameError::DecodePayload("bus status frame too short".into()));
        }
        let n = u16::from_le_bytes([b[0], b[1]]) as usize;
        if b.len() < 2 + n * 18 {
            return Err(FrameError::DecodePayload("bus status truncated".into()));
        }
        let mut buses = Vec::with_capacity(n);
        for k in 0..n {
            let o = 2 + k * 18;
            let flags = b[o + 12];
            buses.push(VBusBusStatus {
                bus_idx: u16::from_le_bytes([b[o], b[o + 1]]),
                protocol: b[o + 2],
                dlc: b[o + 3],
                frame_id: u32::from_le_bytes([b[o + 4], b[o + 5], b[o + 6], b[o + 7]]),
                tec: u16::from_le_bytes([b[o + 8], b[o + 9]]),
                rec: u16::from_le_bytes([b[o + 10], b[o + 11]]),
                bus_off: (flags & 1) != 0,
                i2c_sda_stuck: (flags & 2) != 0,
                spi_cs_err: u16::from_le_bytes([b[o + 14], b[o + 15]]),
                rs422_parity_err: u16::from_le_bytes([b[o + 16], b[o + 17]]),
            });
        }
        Ok(Self { buses })
    }
}

/// Guest (`cislunar-fswd`) -> Host (`HardwareGraphState`) hardware control & FDIR command.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum VBusPeripheralCmd {
    GpioSetSspc { sspc_idx: u16, closed: bool },
    GpioSetValve { valve_idx: u16, open: bool },
    PwmSetActuator { node_idx: u16, duty_q15: i16, enable: bool },
    BusI2cNineClockRecover { bus_idx: u16 },
    BusCanRecover { bus_idx: u16 },
    PowerCycleRail { rail_idx: u16 },
}

impl VBusPeripheralCmd {
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut b = Vec::with_capacity(8);
        match *self {
            Self::GpioSetSspc { sspc_idx, closed } => {
                b.push(1);
                b.extend_from_slice(&sspc_idx.to_le_bytes());
                b.push(if closed { 1 } else { 0 });
            }
            Self::GpioSetValve { valve_idx, open } => {
                b.push(2);
                b.extend_from_slice(&valve_idx.to_le_bytes());
                b.push(if open { 1 } else { 0 });
            }
            Self::PwmSetActuator { node_idx, duty_q15, enable } => {
                b.push(3);
                b.extend_from_slice(&node_idx.to_le_bytes());
                b.extend_from_slice(&duty_q15.to_le_bytes());
                b.push(if enable { 1 } else { 0 });
            }
            Self::BusI2cNineClockRecover { bus_idx } => {
                b.push(4);
                b.extend_from_slice(&bus_idx.to_le_bytes());
            }
            Self::BusCanRecover { bus_idx } => {
                b.push(5);
                b.extend_from_slice(&bus_idx.to_le_bytes());
            }
            Self::PowerCycleRail { rail_idx } => {
                b.push(6);
                b.extend_from_slice(&rail_idx.to_le_bytes());
            }
        }
        b
    }

    pub fn from_bytes(b: &[u8]) -> Result<Self, FrameError> {
        if b.len() < 3 {
            return Err(FrameError::DecodePayload("peripheral cmd too short".into()));
        }
        let idx = u16::from_le_bytes([b[1], b[2]]);
        match b[0] {
            1 if b.len() >= 4 => Ok(Self::GpioSetSspc { sspc_idx: idx, closed: b[3] != 0 }),
            2 if b.len() >= 4 => Ok(Self::GpioSetValve { valve_idx: idx, open: b[3] != 0 }),
            3 if b.len() >= 6 => Ok(Self::PwmSetActuator {
                node_idx: idx,
                duty_q15: i16::from_le_bytes([b[3], b[4]]),
                enable: b[5] != 0,
            }),
            4 => Ok(Self::BusI2cNineClockRecover { bus_idx: idx }),
            5 => Ok(Self::BusCanRecover { bus_idx: idx }),
            6 => Ok(Self::PowerCycleRail { rail_idx: idx }),
            _ => Err(FrameError::DecodePayload("unknown peripheral cmd tag".into())),
        }
    }
}

pub const PHASE_ORBIT: u8 = 0;
pub const PHASE_PDI_BRAKING: u8 = 1;
pub const PHASE_APPROACH: u8 = 2;
pub const PHASE_TERMINAL: u8 = 3;
pub const PHASE_TOUCHDOWN: u8 = 4;
pub const PHASE_LANDED: u8 = 5;
pub const PHASE_CRASHED: u8 = 6;


/// Stage 4 end-to-end telemetry (surface charging, RF helpers, NPSH/chug/dribble).
/// Gated on host live-inertia path; legacy \`systems=None\` never emits this frame.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct VBusStage4TelemFrame {
    pub surface_potential_v: f64,
    pub esd_clamp: bool,
    pub pol_loss_db: f64,
    pub fec_ber: f64,
    pub npsh_margin_m: f64,
    pub chug_thrust_frac: f64,
    pub dribble_impulse_ns: f64,
    pub feedline_temp_k: f64,
    pub lox_ullage_bar: f64,
    pub lch4_ullage_bar: f64,
    pub ndl_slant_m: [f64; 3],
    pub imu_coning_sculling_rad: f64,
    // Stage 4i raw hardware registers: Helium/COPV blowdown & negative-JT warming
    pub copv_temp_k: f64,
    pub copv_pressure_bar: f64,
    pub copv_reg_outlet_temp_k: f64,
    pub copv_he_mass_kg: f64,
    // Stage 4i raw hardware registers: Li-ion BMS cold-soak lockout
    pub bms_charge_inhibit: bool,
    pub bms_min_cell_temp_k: f64,
    pub bms_plating_events: u32,
    // Stage 4i raw hardware registers: Pyroshock hold-down sensor
    pub pyroshock_peak_g: f64,
    pub pyroshock_event_count: u32,
}

impl VBusStage4TelemFrame {
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut b = Vec::with_capacity(19 * 8 + 2 + 8);
        for v in [
            self.surface_potential_v,
            self.pol_loss_db,
            self.fec_ber,
            self.npsh_margin_m,
            self.chug_thrust_frac,
            self.dribble_impulse_ns,
            self.feedline_temp_k,
            self.lox_ullage_bar,
            self.lch4_ullage_bar,
            self.ndl_slant_m[0],
            self.ndl_slant_m[1],
            self.ndl_slant_m[2],
            self.imu_coning_sculling_rad,
            self.copv_temp_k,
            self.copv_pressure_bar,
            self.copv_reg_outlet_temp_k,
            self.copv_he_mass_kg,
            self.bms_min_cell_temp_k,
            self.pyroshock_peak_g,
        ] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        b.push(if self.esd_clamp { 1 } else { 0 });
        b.push(if self.bms_charge_inhibit { 1 } else { 0 });
        b.extend_from_slice(&self.bms_plating_events.to_le_bytes());
        b.extend_from_slice(&self.pyroshock_event_count.to_le_bytes());
        b
    }

    pub fn from_bytes(b: &[u8]) -> Result<Self, FrameError> {
        if b.len() < 19 * 8 + 10 {
            return Err(FrameError::DecodePayload("stage4 telem too short".into()));
        }
        let mut vals = [0.0_f64; 19];
        for i in 0..19 {
            let o = i * 8;
            vals[i] = f64::from_le_bytes(b[o..o + 8].try_into().unwrap());
        }
        let base = 19 * 8;
        let bms_plating_events = u32::from_le_bytes(b[base + 2..base + 6].try_into().unwrap());
        let pyroshock_event_count = u32::from_le_bytes(b[base + 6..base + 10].try_into().unwrap());
        Ok(Self {
            surface_potential_v: vals[0],
            pol_loss_db: vals[1],
            fec_ber: vals[2],
            npsh_margin_m: vals[3],
            chug_thrust_frac: vals[4],
            dribble_impulse_ns: vals[5],
            feedline_temp_k: vals[6],
            lox_ullage_bar: vals[7],
            lch4_ullage_bar: vals[8],
            ndl_slant_m: [vals[9], vals[10], vals[11]],
            imu_coning_sculling_rad: vals[12],
            copv_temp_k: vals[13],
            copv_pressure_bar: vals[14],
            copv_reg_outlet_temp_k: vals[15],
            copv_he_mass_kg: vals[16],
            bms_min_cell_temp_k: vals[17],
            pyroshock_peak_g: vals[18],
            esd_clamp: b[base] != 0,
            bms_charge_inhibit: b[base + 1] != 0,
            bms_plating_events,
            pyroshock_event_count,
        })
    }
}

