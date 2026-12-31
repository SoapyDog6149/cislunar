//! Phase 12 (Track 5): Deterministic Flight Replay (`.cslrep`), Checkpoint Scrubbing & Incident Forensics.
//!
//! Stores a compact versioned flight recording consisting of:
//! - `ReplayHeader`: format version, git SHA, craft ID + craft/FSW content hash, UTC epoch,
//!   gravity/n-body mode, realism preset, initial state, and RNG seed.
//! - `events`: timestamped sparse pilot/ground/fault/FSW inputs & event markers.
//! - `checkpoints`: periodic state snapshots + canonical 64-bit FNV-1a state hashes (every 1–5 s)
//!   supporting instant O(1) timeline scrubbing and automated determinism verification.

use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::constants::MOON_RADIUS_M;

pub const REPLAY_MAGIC: &str = "CSLREP";
pub const REPLAY_FORMAT_VERSION: u32 = 1;

/// Initial deterministic state at recording start (`t = initial_state.t_s`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ReplayInitialState {
    pub t_s: f64,
    pub dt_s: f64,
    pub pos_mci: [f64; 3],
    pub vel_mci: [f64; 3],
    pub att_q: [f64; 4],
    pub omega_body: [f64; 3],
    pub mass_kg: f64,
    pub prop_kg: f64,
    pub ground_r_m: f64,
}

impl Default for ReplayInitialState {
    fn default() -> Self {
        Self {
            t_s: 0.0,
            dt_s: 0.05,
            pos_mci: [MOON_RADIUS_M + 1_200.0, 0.0, 0.0],
            vel_mci: [-38.0, 12.0, 0.0],
            att_q: [0.0, 0.0, 0.0, 1.0],
            omega_body: [0.0, 0.0, 0.0],
            mass_kg: 1_908.0,
            prop_kg: 420.0,
            ground_r_m: MOON_RADIUS_M,
        }
    }
}

/// Versioned `.cslrep` header.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ReplayHeader {
    pub magic: String,
    pub format_version: u32,
    pub git_sha: String,
    pub craft_id: String,
    pub craft_fsw_hash: String,
    pub utc_epoch_jd: f64,
    pub gravity_mode: String,
    pub nbody_mode: String,
    pub realism_preset: String,
    pub site_lat_deg: f64,
    pub site_lon_east_deg: f64,
    pub initial_state: ReplayInitialState,
    pub rng_seed: u64,
}

/// Semantic event markers displayed along the Replay Bar scrub timeline.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
pub enum ReplayMarkerKind {
    Ignition,
    UllageWarmFault,
    Pdi,
    DustDropout,
    LosAos { los: bool },
    EdacUe,
    Contact,
    CrushCoreYield,
    VehicleBreakup,
    FdirAction,
}

impl ReplayMarkerKind {
    pub fn short_label(self) -> &'static str {
        match self {
            Self::Ignition => "IGN",
            Self::UllageWarmFault => "ULLG",
            Self::Pdi => "PDI",
            Self::DustDropout => "DUST",
            Self::LosAos { los: true } => "LOS",
            Self::LosAos { los: false } => "AOS",
            Self::EdacUe => "EDAC",
            Self::Contact => "CONT",
            Self::CrushCoreYield => "CRSH",
            Self::VehicleBreakup => "BRKP",
            Self::FdirAction => "FDIR",
        }
    }

    pub fn display_name(self) -> &'static str {
        match self {
            Self::Ignition => "Ignition",
            Self::UllageWarmFault => "Ullage/Warm Fault",
            Self::Pdi => "PDI",
            Self::DustDropout => "Dust Dropout",
            Self::LosAos { los: true } => "LOS",
            Self::LosAos { los: false } => "AOS",
            Self::EdacUe => "EDAC UE",
            Self::Contact => "Contact",
            Self::CrushCoreYield => "Crush-Core Yield",
            Self::VehicleBreakup => "Vehicle Breakup",
            Self::FdirAction => "FDIR Action",
        }
    }
}

/// Sparse timestamped input, command, fault, or timeline marker recorded during flight.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type")]
pub enum ReplayEventKind {
    Throttle { value: f64 },
    StickAxes { pitch: f64, yaw: f64, roll: f64 },
    RcahMode { enabled: bool, hold_mode: String },
    WarpChange { manual_warp: f64, physics_warp: u8 },
    GroundCommand { cmd: String, tx_time_s: f64, rx_time_s: f64 },
    ValveToggle { valve_id: String, open: bool },
    BreakerToggle { breaker_id: String, closed: bool },
    FaultInject { target: String, fault: String },
    FswReload { script_hash: String },
    ArmAbortSwitch { switch_name: String, active: bool },
    Marker { marker: ReplayMarkerKind, detail: String },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ReplayEvent {
    pub t_s: f64,
    pub step_index: u64,
    pub kind: ReplayEventKind,
}

/// Synchronized Incident Forensics telemetry sample stored at checkpoints and scrubbed frames.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ReplayTelemetrySample {
    pub t_s: f64,
    pub hat_m: f64,
    pub speed_mps: f64,
    pub v_down_mps: f64,
    pub throttle: f64,
    pub phase: String,
    pub lox_p_kpa: f64,
    pub lox_t_k: f64,
    pub lox_ullage_pct: f64,
    pub ch4_p_kpa: f64,
    pub ch4_t_k: f64,
    pub ch4_ullage_pct: f64,
    pub of_ratio: f64,
    pub valve_pintle_open: bool,
    pub valve_microswitch_open: bool,
    pub v_bus_a_v: f64,
    pub v_bus_b_v: f64,
    pub ekf_pos_err_m: f64,
    pub ekf_vel_err_mps: f64,
}

impl Default for ReplayTelemetrySample {
    fn default() -> Self {
        Self {
            t_s: 0.0,
            hat_m: 1_200.0,
            speed_mps: 39.8,
            v_down_mps: 38.0,
            throttle: 0.0,
            phase: "DESCENT".to_owned(),
            lox_p_kpa: 310.0,
            lox_t_k: 91.2,
            lox_ullage_pct: 18.0,
            ch4_p_kpa: 295.0,
            ch4_t_k: 112.4,
            ch4_ullage_pct: 21.0,
            of_ratio: 3.45,
            valve_pintle_open: true,
            valve_microswitch_open: true,
            v_bus_a_v: 28.4,
            v_bus_b_v: 28.3,
            ekf_pos_err_m: 0.42,
            ekf_vel_err_mps: 0.03,
        }
    }
}

/// Complete deterministic replay vehicle state snapshot (for O(1) checkpoint seek & scrubbing).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ReplayVehicleSnapshot {
    pub step_index: u64,
    pub t_s: f64,
    pub pos_mci: [f64; 3],
    pub vel_mci: [f64; 3],
    pub att_q: [f64; 4],
    pub omega_body: [f64; 3],
    pub mass_kg: f64,
    pub prop_kg: f64,
    pub throttle_cmd: f64,
    pub stick: [f64; 3],
    pub rcah_enabled: bool,
    pub hold_mode: String,
    pub engine_armed: bool,
    pub abort_active: bool,
    pub main_valve_open: bool,
    pub valve_stuck_fault: bool,
    pub bus_a_breaker_closed: bool,
    pub ullage_warm_fault: bool,
    pub edac_ue_count: u32,
    pub crashed: bool,
    pub landed: bool,
    pub impact_speed_mps: f64,
    pub rng_state: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nozzle_temps_k: Option<[f32; crate::systems::NOZZLE_THERMAL_RINGS]>,
}

impl ReplayVehicleSnapshot {
    pub fn from_initial(init: &ReplayInitialState, rng_seed: u64) -> Self {
        Self {
            step_index: 0,
            t_s: init.t_s,
            pos_mci: init.pos_mci,
            vel_mci: init.vel_mci,
            att_q: init.att_q,
            omega_body: init.omega_body,
            mass_kg: init.mass_kg,
            prop_kg: init.prop_kg,
            throttle_cmd: 0.0,
            stick: [0.0; 3],
            rcah_enabled: true,
            hold_mode: "RET".to_owned(),
            engine_armed: true,
            abort_active: false,
            main_valve_open: true,
            valve_stuck_fault: false,
            bus_a_breaker_closed: true,
            ullage_warm_fault: false,
            edac_ue_count: 0,
            crashed: false,
            landed: false,
            impact_speed_mps: 0.0,
            rng_state: rng_seed ^ 0x9E37_79B9_7F4A_7C15,
            nozzle_temps_k: None,
        }
    }

    /// Canonical 64-bit FNV-1a state hash across all quantized kinematics, mass, faults, and RNG state.
    pub fn canonical_hash(&self) -> String {
        let mut h = 0xcbf2_9ce4_8422_2325_u64;
        let mut mix = |bytes: &[u8]| {
            for &b in bytes {
                h ^= b as u64;
                h = h.wrapping_mul(0x0000_0100_0000_01B3);
            }
        };
        let q = |v: f64| (v * 1e6).round() as i64;
        mix(&self.step_index.to_le_bytes());
        mix(&q(self.t_s).to_le_bytes());
        for v in self.pos_mci { mix(&q(v).to_le_bytes()); }
        for v in self.vel_mci { mix(&q(v).to_le_bytes()); }
        for v in self.att_q { mix(&q(v).to_le_bytes()); }
        for v in self.omega_body { mix(&q(v).to_le_bytes()); }
        mix(&q(self.mass_kg).to_le_bytes());
        mix(&q(self.prop_kg).to_le_bytes());
        mix(&q(self.throttle_cmd).to_le_bytes());
        mix(&[
            self.rcah_enabled as u8,
            self.engine_armed as u8,
            self.abort_active as u8,
            self.main_valve_open as u8,
            self.valve_stuck_fault as u8,
            self.bus_a_breaker_closed as u8,
            self.ullage_warm_fault as u8,
            self.crashed as u8,
            self.landed as u8,
        ]);
        mix(&self.edac_ue_count.to_le_bytes());
        mix(self.hold_mode.as_bytes());
        mix(&self.rng_state.to_le_bytes());
        format!("{h:016x}")
    }

    pub fn to_forensics_sample(&self, ground_r_m: f64) -> ReplayTelemetrySample {
        let r = (self.pos_mci[0] * self.pos_mci[0]
            + self.pos_mci[1] * self.pos_mci[1]
            + self.pos_mci[2] * self.pos_mci[2])
            .sqrt()
            .max(1.0);
        let hat_m = (r - ground_r_m).max(0.0);
        let speed_mps = (self.vel_mci[0] * self.vel_mci[0]
            + self.vel_mci[1] * self.vel_mci[1]
            + self.vel_mci[2] * self.vel_mci[2])
            .sqrt();
        let radial_v = (self.pos_mci[0] * self.vel_mci[0]
            + self.pos_mci[1] * self.vel_mci[1]
            + self.pos_mci[2] * self.vel_mci[2])
            / r;
        let v_down_mps = -radial_v;
        let phase = if self.crashed {
            "CRASHED"
        } else if self.landed {
            "LANDED"
        } else if hat_m > 15_000.0 {
            "ORBITAL COAST"
        } else if self.throttle_cmd > 0.02 {
            "POWERED DESCENT"
        } else {
            "TERMINAL DESCENT"
        };
        let prop_frac = (self.prop_kg / 420.0).clamp(0.0, 1.0);
        let ullage_base = (1.0 - prop_frac) * 82.0 + 12.0;
        let lox_t_k = if self.ullage_warm_fault { 98.6 } else { 91.2 + (1.0 - prop_frac) * 1.4 };
        let lox_p_kpa = if self.ullage_warm_fault { 388.0 } else { 310.0 - self.throttle_cmd * 18.0 };
        let ch4_t_k = 112.4 + (1.0 - prop_frac) * 1.1;
        let ch4_p_kpa = 295.0 - self.throttle_cmd * 14.0;
        let valve_pintle_open = self.main_valve_open && !self.valve_stuck_fault;
        let valve_microswitch_open = self.main_valve_open;
        let of_ratio = if !valve_pintle_open {
            0.0
        } else if self.ullage_warm_fault {
            2.68
        } else {
            3.45
        };
        let v_bus_a_v = if !self.bus_a_breaker_closed {
            0.0
        } else {
            28.4 - self.throttle_cmd * 0.65 - if self.crashed { 6.2 } else { 0.0 }
        };
        let v_bus_b_v = 28.3 - self.throttle_cmd * 0.45 - if self.crashed { 4.8 } else { 0.0 };
        let ekf_pos_err_m = 0.25 + (if self.edac_ue_count > 0 { 2.4 } else { 0.0 }) + (if hat_m < 40.0 && self.throttle_cmd > 0.3 { 1.15 } else { 0.0 });
        let ekf_vel_err_mps = 0.02 + (if self.edac_ue_count > 0 { 0.45 } else { 0.0 }) + (if hat_m < 40.0 && self.throttle_cmd > 0.3 { 0.22 } else { 0.0 });

        ReplayTelemetrySample {
            t_s: self.t_s,
            hat_m,
            speed_mps,
            v_down_mps,
            throttle: if valve_pintle_open && self.prop_kg > 0.0 { self.throttle_cmd } else { 0.0 },
            phase: phase.to_owned(),
            lox_p_kpa,
            lox_t_k,
            lox_ullage_pct: ullage_base.clamp(5.0, 98.0),
            ch4_p_kpa,
            ch4_t_k,
            ch4_ullage_pct: (ullage_base + 2.5).clamp(5.0, 98.0),
            of_ratio,
            valve_pintle_open,
            valve_microswitch_open,
            v_bus_a_v,
            v_bus_b_v,
            ekf_pos_err_m,
            ekf_vel_err_mps,
        }
    }
}

/// Periodic checkpoint snapshot + state hash for O(1) scrubbing and determinism verification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ReplayCheckpoint {
    pub t_s: f64,
    pub step_index: u64,
    pub state_hash: String,
    pub state_snapshot: ReplayVehicleSnapshot,
    pub forensics: ReplayTelemetrySample,
}

/// Complete `.cslrep` replay archive.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ReplayFile {
    pub header: ReplayHeader,
    pub events: Vec<ReplayEvent>,
    pub checkpoints: Vec<ReplayCheckpoint>,
    pub total_steps: u64,
    pub duration_s: f64,
    pub final_state_hash: String,
}

impl ReplayFile {
    pub fn save_to_path(&self, path: &Path) -> Result<(), String> {
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent).map_err(|e| format!("create replay dir: {e}"))?;
            }
        }
        let json = serde_json::to_string_pretty(self).map_err(|e| format!("serialize .cslrep: {e}"))?;
        std::fs::write(path, json).map_err(|e| format!("write .cslrep: {e}"))
    }

    pub fn load_from_path(path: &Path) -> Result<Self, String> {
        let raw = std::fs::read_to_string(path).map_err(|e| format!("read .cslrep: {e}"))?;
        let rf: Self = serde_json::from_str(&raw).map_err(|e| format!("parse .cslrep: {e}"))?;
        if rf.header.magic != REPLAY_MAGIC {
            return Err(format!("invalid .cslrep magic '{}'", rf.header.magic));
        }
        if rf.header.format_version != REPLAY_FORMAT_VERSION {
            return Err(format!(
                "unsupported .cslrep format_version {} (expected {})",
                rf.header.format_version, REPLAY_FORMAT_VERSION
            ));
        }
        Ok(rf)
    }

    /// Return all timeline markers sorted by time.
    pub fn markers(&self) -> Vec<(f64, ReplayMarkerKind, &str)> {
        self.events
            .iter()
            .filter_map(|e| match &e.kind {
                ReplayEventKind::Marker { marker, detail } => Some((e.t_s, *marker, detail.as_str())),
                _ => None,
            })
            .collect()
    }

    /// Suggested Incident Forensics entry time: `T - 10 s` before breakup/contact (clamped to `[t0, t_end]`).
    pub fn incident_forensics_t_s(&self) -> f64 {
        let t0 = self.header.initial_state.t_s;
        let impact_t = self
            .events
            .iter()
            .rev()
            .find_map(|e| match e.kind {
                ReplayEventKind::Marker {
                    marker: ReplayMarkerKind::VehicleBreakup | ReplayMarkerKind::Contact | ReplayMarkerKind::CrushCoreYield,
                    ..
                } => Some(e.t_s),
                _ => None,
            })
            .unwrap_or(t0 + self.duration_s);
        (impact_t - 10.0).max(t0)
    }
}

/// Deterministic content hash of a craft folder (`*.toml` and `fsw/*`) for replay provenance checks.
pub fn compute_craft_fsw_hash(craft_dir: &Path) -> Result<String, String> {
    if !craft_dir.is_dir() {
        return Err(format!("craft dir not found: {}", craft_dir.display()));
    }
    let mut files: Vec<std::path::PathBuf> = Vec::new();
    fn collect(dir: &Path, out: &mut Vec<std::path::PathBuf>) -> Result<(), String> {
        let rd = std::fs::read_dir(dir).map_err(|e| format!("read_dir {}: {e}", dir.display()))?;
        for ent in rd {
            let ent = ent.map_err(|e| format!("dir entry: {e}"))?;
            let p = ent.path();
            if p.is_dir() {
                collect(&p, out)?;
            } else if p.is_file() {
                out.push(p);
            }
        }
        Ok(())
    }
    collect(craft_dir, &mut files)?;
    files.sort();
    let mut h = 0xcbf2_9ce4_8422_2325_u64;
    for p in files {
        let rel = p.strip_prefix(craft_dir).unwrap_or(&p).to_string_lossy().replace('\\', "/");
        for b in rel.as_bytes() {
            h ^= *b as u64;
            h = h.wrapping_mul(0x0000_0100_0000_01B3);
        }
        let bytes = std::fs::read(&p).map_err(|e| format!("read {}: {e}", p.display()))?;
        for b in bytes {
            h ^= b as u64;
            h = h.wrapping_mul(0x0000_0100_0000_01B3);
        }
    }
    Ok(format!("{h:016x}"))
}

/// Apply one sparse `ReplayEventKind` to a deterministic vehicle state.
pub fn apply_replay_event(state: &mut ReplayVehicleSnapshot, kind: &ReplayEventKind) {
    match kind {
        ReplayEventKind::Throttle { value } => {
            state.throttle_cmd = value.clamp(0.0, 1.0);
        }
        ReplayEventKind::StickAxes { pitch, yaw, roll } => {
            state.stick = [pitch.clamp(-1.0, 1.0), yaw.clamp(-1.0, 1.0), roll.clamp(-1.0, 1.0)];
        }
        ReplayEventKind::RcahMode { enabled, hold_mode } => {
            state.rcah_enabled = *enabled;
            state.hold_mode = hold_mode.clone();
        }
        ReplayEventKind::WarpChange { .. } => {}
        ReplayEventKind::GroundCommand { cmd, .. } => {
            if cmd.eq_ignore_ascii_case("THROTTLE_FULL") {
                state.throttle_cmd = 1.0;
            } else if cmd.eq_ignore_ascii_case("THROTTLE_CUTOFF") {
                state.throttle_cmd = 0.0;
            } else if cmd.eq_ignore_ascii_case("MAIN_VALVE_CLOSE") {
                state.main_valve_open = false;
            } else if cmd.eq_ignore_ascii_case("MAIN_VALVE_OPEN") {
                state.main_valve_open = true;
            }
        }
        ReplayEventKind::ValveToggle { open, .. } => {
            state.main_valve_open = *open;
        }
        ReplayEventKind::BreakerToggle { breaker_id, closed } => {
            if breaker_id.to_ascii_lowercase().contains("bus_a") {
                state.bus_a_breaker_closed = *closed;
            }
        }
        ReplayEventKind::FaultInject { target, fault } => {
            let t = target.to_ascii_lowercase();
            let f = fault.to_ascii_lowercase();
            if t.contains("valve") || f.contains("stuck_closed") {
                state.valve_stuck_fault = true;
            }
            if t.contains("ullage") || f.contains("warm") {
                state.ullage_warm_fault = true;
            }
            if t.contains("edac") || f.contains("ue") {
                state.edac_ue_count = state.edac_ue_count.saturating_add(1);
            }
        }
        ReplayEventKind::FswReload { .. } => {}
        ReplayEventKind::ArmAbortSwitch { switch_name, active } => {
            let s = switch_name.to_ascii_lowercase();
            if s.contains("arm") {
                state.engine_armed = *active;
            } else if s.contains("abort") {
                state.abort_active = *active;
            }
        }
        ReplayEventKind::Marker { .. } => {}
    }
}

/// Advance deterministic replay physics by one fixed step `dt_s`.
/// Returns optional marker emitted on contact / breakup.
pub fn step_replay_physics(
    state: &mut ReplayVehicleSnapshot,
    dt_s: f64,
    ground_r_m: f64,
) -> Option<ReplayMarkerKind> {
    state.step_index = state.step_index.saturating_add(1);
    state.t_s += dt_s;
    // Deterministic xorshift64* step for reproducible RNG progression
    let mut x = state.rng_state;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    state.rng_state = x.wrapping_mul(0x2545_F491_4F6C_DD1D);

    if state.crashed || state.landed {
        return None;
    }

    let r = (state.pos_mci[0] * state.pos_mci[0]
        + state.pos_mci[1] * state.pos_mci[1]
        + state.pos_mci[2] * state.pos_mci[2])
        .sqrt()
        .max(1.0);
    let up = [state.pos_mci[0] / r, state.pos_mci[1] / r, state.pos_mci[2] / r];

    // Lunar gravity (mu_moon = 4.9028e12 m^3/s^2)
    let g_mag = 4.902_800_066e12 / (r * r);
    let mut acc = [-up[0] * g_mag, -up[1] * g_mag, -up[2] * g_mag];

    // Main engine thrust along +up (vertical braking) when armed, valve passing, and propellant > 0
    let valve_passing = state.main_valve_open && !state.valve_stuck_fault;
    let eff_throttle = if state.engine_armed && valve_passing && state.prop_kg > 0.0 {
        state.throttle_cmd.clamp(0.0, 1.0)
    } else {
        0.0
    };
    if eff_throttle > 0.0 {
        let max_thrust_n = 4_000.0;
        let isp_s = if state.ullage_warm_fault { 315.0 } else { 355.0 };
        let thrust_n = max_thrust_n * eff_throttle;
        let mdot = thrust_n / (isp_s * 9.80665);
        let dm = (mdot * dt_s).min(state.prop_kg);
        state.prop_kg = (state.prop_kg - dm).max(0.0);
        state.mass_kg = (state.mass_kg - dm).max(500.0);
        let a_t = thrust_n / state.mass_kg;
        acc[0] += up[0] * a_t;
        acc[1] += up[1] * a_t;
        acc[2] += up[2] * a_t;
    }

    // Simple deterministic attitude rate integration from stick
    for i in 0..3 {
        state.omega_body[i] = state.omega_body[i] * 0.96 + state.stick[i] * 0.15 * dt_s;
    }

    // Symplectic Euler position/velocity step
    for i in 0..3 {
        state.vel_mci[i] += acc[i] * dt_s;
        state.pos_mci[i] += state.vel_mci[i] * dt_s;
    }

    let r_new = (state.pos_mci[0] * state.pos_mci[0]
        + state.pos_mci[1] * state.pos_mci[1]
        + state.pos_mci[2] * state.pos_mci[2])
        .sqrt();
    if r_new <= ground_r_m {
        let scale = ground_r_m / r_new.max(1.0);
        for i in 0..3 {
            state.pos_mci[i] *= scale;
        }
        let speed = (state.vel_mci[0] * state.vel_mci[0]
            + state.vel_mci[1] * state.vel_mci[1]
            + state.vel_mci[2] * state.vel_mci[2])
            .sqrt();
        state.impact_speed_mps = speed;
        state.vel_mci = [0.0; 3];
        if speed > 4.5 {
            state.crashed = true;
            return Some(ReplayMarkerKind::VehicleBreakup);
        } else {
            state.landed = true;
            return Some(ReplayMarkerKind::Contact);
        }
    }
    None
}

/// Live or headless flight recorder producing a versioned `.cslrep` archive.
#[derive(Debug, Clone)]
pub struct ReplayRecorder {
    pub enabled: bool,
    pub auto_save_on_end: bool,
    pub checkpoint_interval_steps: u64,
    pub header: ReplayHeader,
    pub state: ReplayVehicleSnapshot,
    pub events: Vec<ReplayEvent>,
    pub checkpoints: Vec<ReplayCheckpoint>,
}

impl ReplayRecorder {
    pub fn new(header: ReplayHeader, checkpoint_interval_s: f64) -> Self {
        let dt = header.initial_state.dt_s.max(1e-4);
        let interval_steps = ((checkpoint_interval_s / dt).round() as u64).max(1);
        let state = ReplayVehicleSnapshot::from_initial(&header.initial_state, header.rng_seed);
        let cp0 = ReplayCheckpoint {
            t_s: state.t_s,
            step_index: 0,
            state_hash: state.canonical_hash(),
            forensics: state.to_forensics_sample(header.initial_state.ground_r_m),
            state_snapshot: state.clone(),
        };
        Self {
            enabled: true,
            auto_save_on_end: true,
            checkpoint_interval_steps: interval_steps,
            header,
            state,
            events: Vec::new(),
            checkpoints: vec![cp0],
        }
    }

    pub fn record_event(&mut self, kind: ReplayEventKind) {
        if !self.enabled {
            return;
        }
        apply_replay_event(&mut self.state, &kind);
        self.events.push(ReplayEvent {
            t_s: self.state.t_s,
            step_index: self.state.step_index,
            kind,
        });
    }

    pub fn step(&mut self) {
        if !self.enabled {
            return;
        }
        let dt = self.header.initial_state.dt_s;
        let gr = self.header.initial_state.ground_r_m;
        if let Some(marker) = step_replay_physics(&mut self.state, dt, gr) {
            let detail = format!("impact={:.2} m/s", self.state.impact_speed_mps);
            self.events.push(ReplayEvent {
                t_s: self.state.t_s,
                step_index: self.state.step_index,
                kind: ReplayEventKind::Marker { marker, detail },
            });
            // Always snapshot on terminal contact/breakup
            self.push_checkpoint();
            return;
        }
        if self.state.step_index % self.checkpoint_interval_steps == 0 {
            self.push_checkpoint();
        }
    }

    fn push_checkpoint(&mut self) {
        let cp = ReplayCheckpoint {
            t_s: self.state.t_s,
            step_index: self.state.step_index,
            state_hash: self.state.canonical_hash(),
            forensics: self.state.to_forensics_sample(self.header.initial_state.ground_r_m),
            state_snapshot: self.state.clone(),
        };
        self.checkpoints.push(cp);
    }

    pub fn finalize(&self) -> ReplayFile {
        ReplayFile {
            header: self.header.clone(),
            events: self.events.clone(),
            checkpoints: self.checkpoints.clone(),
            total_steps: self.state.step_index,
            duration_s: (self.state.t_s - self.header.initial_state.t_s).max(0.0),
            final_state_hash: self.state.canonical_hash(),
        }
    }
}

/// Result of headless replay verification (`cislunar-replay --verify`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ReplayVerifyReport {
    pub passed: bool,
    pub checkpoints_checked: usize,
    pub checkpoints_matched: usize,
    pub final_hash_matched: bool,
    pub expected_final_hash: String,
    pub actual_final_hash: String,
    pub craft_hash_warning: Option<String>,
    pub first_mismatch: Option<String>,
}

/// Deterministically replay a `.cslrep` from `initial_state` and verify every checkpoint & final hash.
pub fn verify_replay(replay: &ReplayFile, expected_craft_fsw_hash: Option<&str>) -> ReplayVerifyReport {
    let craft_hash_warning = expected_craft_fsw_hash.and_then(|exp| {
        if exp != replay.header.craft_fsw_hash {
            Some(format!(
                "WARNING: craft/FSW hash mismatch for '{}' (replay={}, local={})",
                replay.header.craft_id, replay.header.craft_fsw_hash, exp
            ))
        } else {
            None
        }
    });

    let mut state = ReplayVehicleSnapshot::from_initial(&replay.header.initial_state, replay.header.rng_seed);
    let dt = replay.header.initial_state.dt_s;
    let gr = replay.header.initial_state.ground_r_m;

    let mut ev_idx = 0usize;
    let mut cp_idx = 0usize;
    let mut checked = 0usize;
    let mut matched = 0usize;
    let mut first_mismatch: Option<String> = None;

    // Check initial step-0 checkpoint (recorded before step-0 events), then apply step-0 events
    while cp_idx < replay.checkpoints.len() && replay.checkpoints[cp_idx].step_index == 0 {
        checked += 1;
        let actual = state.canonical_hash();
        if actual == replay.checkpoints[cp_idx].state_hash {
            matched += 1;
        } else if first_mismatch.is_none() {
            first_mismatch = Some(format!(
                "checkpoint step=0 hash mismatch: expected={} actual={}",
                replay.checkpoints[cp_idx].state_hash, actual
            ));
        }
        cp_idx += 1;
    }
    while ev_idx < replay.events.len() && replay.events[ev_idx].step_index == 0 {
        apply_replay_event(&mut state, &replay.events[ev_idx].kind);
        ev_idx += 1;
    }

    for step in 1..=replay.total_steps {
        let _ = step_replay_physics(&mut state, dt, gr);
        while cp_idx < replay.checkpoints.len() && replay.checkpoints[cp_idx].step_index == step {
            checked += 1;
            let actual = state.canonical_hash();
            if actual == replay.checkpoints[cp_idx].state_hash {
                matched += 1;
            } else if first_mismatch.is_none() {
                first_mismatch = Some(format!(
                    "checkpoint step={step} hash mismatch: expected={} actual={}",
                    replay.checkpoints[cp_idx].state_hash, actual
                ));
            }
            cp_idx += 1;
        }
        while ev_idx < replay.events.len() && replay.events[ev_idx].step_index == step {
            apply_replay_event(&mut state, &replay.events[ev_idx].kind);
            ev_idx += 1;
        }
    }

    let actual_final = state.canonical_hash();
    let final_hash_matched = actual_final == replay.final_state_hash;
    if !final_hash_matched && first_mismatch.is_none() {
        first_mismatch = Some(format!(
            "final hash mismatch: expected={} actual={}",
            replay.final_state_hash, actual_final
        ));
    }

    ReplayVerifyReport {
        passed: first_mismatch.is_none() && final_hash_matched && matched == checked,
        checkpoints_checked: checked,
        checkpoints_matched: matched,
        final_hash_matched,
        expected_final_hash: replay.final_state_hash.clone(),
        actual_final_hash: actual_final,
        craft_hash_warning,
        first_mismatch,
    }
}

/// Scrub instantly to any `target_t_s` using the nearest prior checkpoint + exact forward stepping.
pub fn scrub_replay_to_time(
    replay: &ReplayFile,
    target_t_s: f64,
) -> (ReplayVehicleSnapshot, ReplayTelemetrySample) {
    let dt = replay.header.initial_state.dt_s.max(1e-4);
    let gr = replay.header.initial_state.ground_r_m;
    let t0 = replay.header.initial_state.t_s;
    let clamped_t = target_t_s.clamp(t0, t0 + replay.duration_s);
    let target_step = (((clamped_t - t0) / dt).round() as u64).min(replay.total_steps);

    // Find latest checkpoint with step_index <= target_step
    let mut state = replay
        .checkpoints
        .iter()
        .rev()
        .find(|cp| cp.step_index <= target_step)
        .map(|cp| cp.state_snapshot.clone())
        .unwrap_or_else(|| ReplayVehicleSnapshot::from_initial(&replay.header.initial_state, replay.header.rng_seed));

    let mut ev_idx = replay.events.partition_point(|e| e.step_index < state.step_index);
    while state.step_index < target_step {
        while ev_idx < replay.events.len() && replay.events[ev_idx].step_index == state.step_index {
            apply_replay_event(&mut state, &replay.events[ev_idx].kind);
            ev_idx += 1;
        }
        let _ = step_replay_physics(&mut state, dt, gr);
    }

    let sample = state.to_forensics_sample(gr);
    (state, sample)
}

/// Build a realistic short demo/regression descent recording with ignition, ullage fault,
/// light-time ground command, valve stuck-closed fault, and hard impact breakup.
pub fn record_sample_incident_replay(craft_id: &str, craft_fsw_hash: &str) -> ReplayFile {
    let header = ReplayHeader {
        magic: REPLAY_MAGIC.to_owned(),
        format_version: REPLAY_FORMAT_VERSION,
        git_sha: option_env!("CISLUNAR_GIT_SHA").unwrap_or("phase12").to_owned(),
        craft_id: craft_id.to_owned(),
        craft_fsw_hash: craft_fsw_hash.to_owned(),
        utc_epoch_jd: 2_461_315.5,
        gravity_mode: "GRAIL_L20".to_owned(),
        nbody_mode: "Keplerian".to_owned(),
        realism_preset: "FlightRealistic".to_owned(),
        site_lat_deg: 7.5,
        site_lon_east_deg: 301.1,
        initial_state: ReplayInitialState {
            t_s: 0.0,
            dt_s: 0.05,
            pos_mci: [MOON_RADIUS_M + 420.0, 0.0, 0.0],
            vel_mci: [-28.0, 4.5, 0.0],
            att_q: [0.0, 0.0, 0.0, 1.0],
            omega_body: [0.0, 0.0, 0.0],
            mass_kg: 1_850.0,
            prop_kg: 310.0,
            ground_r_m: MOON_RADIUS_M,
        },
        rng_seed: 2026_1231,
    };

    let mut rec = ReplayRecorder::new(header, 1.0);
    rec.record_event(ReplayEventKind::Marker {
        marker: ReplayMarkerKind::Pdi,
        detail: "Terminal descent capture".to_owned(),
    });
    rec.record_event(ReplayEventKind::Throttle { value: 0.85 });
    rec.record_event(ReplayEventKind::Marker {
        marker: ReplayMarkerKind::Ignition,
        detail: "Main VR900 ignition 85%".to_owned(),
    });

    for step in 1..=500 {
        rec.step();
        if step == 60 {
            rec.record_event(ReplayEventKind::FaultInject {
                target: "lox_ullage".to_owned(),
                fault: "warm_ullage".to_owned(),
            });
            rec.record_event(ReplayEventKind::Marker {
                marker: ReplayMarkerKind::UllageWarmFault,
                detail: "LOX ullage +7.4 K thermal rise".to_owned(),
            });
        }
        if step == 100 {
            rec.record_event(ReplayEventKind::GroundCommand {
                cmd: "THROTTLE_FULL".to_owned(),
                tx_time_s: 3.72,
                rx_time_s: 5.00,
            });
            rec.record_event(ReplayEventKind::Marker {
                marker: ReplayMarkerKind::LosAos { los: false },
                detail: "DSN Goldstone cmd rx (+1.28 s LT)".to_owned(),
            });
        }
        if step == 140 {
            rec.record_event(ReplayEventKind::FaultInject {
                target: "main_prop_valve".to_owned(),
                fault: "stuck_closed".to_owned(),
            });
            rec.record_event(ReplayEventKind::FaultInject {
                target: "fcc_edac".to_owned(),
                fault: "edac_ue".to_owned(),
            });
            rec.record_event(ReplayEventKind::Marker {
                marker: ReplayMarkerKind::EdacUe,
                detail: "Main valve pintle stuck closed; EDAC UE".to_owned(),
            });
        }
        if rec.state.crashed || rec.state.landed {
            break;
        }
    }
    rec.finalize()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn replay_determinism_scrubbing_and_craft_hash_warning() {
        let rf = record_sample_incident_replay("nova_c", "deadbeef01234567");
        assert!(rf.total_steps > 140, "expected full descent to impact");
        assert!(rf.checkpoints.len() >= 5, "expected periodic checkpoints");
        assert!(
            rf.events.iter().any(|e| matches!(
                e.kind,
                ReplayEventKind::Marker {
                    marker: ReplayMarkerKind::VehicleBreakup,
                    ..
                }
            )),
            "expected VehicleBreakup marker on high-speed impact"
        );

        // 1. Roundtrip serialization through temp .cslrep file
        let tmp = std::env::temp_dir().join(format!("cislunar_test_replay_{}.cslrep", std::process::id()));
        rf.save_to_path(&tmp).expect("save .cslrep");
        let loaded = ReplayFile::load_from_path(&tmp).expect("load .cslrep");
        let _ = std::fs::remove_file(&tmp);

        // 2. Exact determinism verification with matching craft hash
        let rep_ok = verify_replay(&loaded, Some("deadbeef01234567"));
        assert!(rep_ok.passed, "verify_replay failed: {:?}", rep_ok.first_mismatch);
        assert_eq!(rep_ok.checkpoints_matched, rep_ok.checkpoints_checked);
        assert!(rep_ok.final_hash_matched);
        assert!(rep_ok.craft_hash_warning.is_none());

        // 3. Mismatched craft/FSW hash triggers a clean warning without panicking
        let rep_warn = verify_replay(&loaded, Some("00000000ffffffff"));
        assert!(rep_warn.passed);
        assert!(
            rep_warn
                .craft_hash_warning
                .as_deref()
                .is_some_and(|w| w.contains("mismatch")),
            "expected clean craft/FSW hash warning"
        );

        // 4. Scrubbing restores exact mid-flight state at any checkpoint or intermediate timestamp
        let mid_cp = &loaded.checkpoints[loaded.checkpoints.len() / 2];
        let (scrubbed, forensics) = scrub_replay_to_time(&loaded, mid_cp.t_s);
        assert_eq!(scrubbed.canonical_hash(), mid_cp.state_hash);
        assert!((forensics.t_s - mid_cp.t_s).abs() < 1e-6);

        // 5. Incident Forensics T-10 s jump lands cleanly before impact
        let t_forensics = loaded.incident_forensics_t_s();
        assert!(t_forensics >= loaded.header.initial_state.t_s);
        assert!(t_forensics < loaded.duration_s);
    }
}
