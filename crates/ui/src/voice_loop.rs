//! Phase 10 (Track 4) — Earth–Moon Radio Voice-Loop Callouts With Live 1.28 s / RTT Delay.
//!
//! Plugs into `AudioEngine` and live `sim::systems::comms::CommsState` (`one_way_light_time_s`,
//! `rtt_s`, `snr_db`, `link_state`, `earth_occulted`).
//!
//! Features:
//! - Live flight event triggers: AOS, LOS, PDI ignition, altitude gates
//!   (10 km / 3 km / 1 km / 300 m / 100 m / 30 m / 10 m), contact light, engine stop,
//!   and master-caution anomalies.
//! - Ground/CapCom responses delayed by live `rtt_s` (~2.56 s nominal, 1.28 s one-way).
//! - `LinkState::Occulted` / `earth_occulted` silences ground replies cleanly and emits
//!   a realistic bandpass-filtered static squelch burst on LOS transition.
//! - Optional drop-in WAV lookup in `assets/audio/voice/<event_key>.wav` with seamless
//!   fallback to procedural Apollo/Artemis radio synthesis (Quindar 2525/2475 Hz tones,
//!   formant-cadence syllable bursts, 300–3,000 Hz bandpass filter, SNR-scaled carrier hiss).

use std::collections::VecDeque;
use std::f32::consts::TAU;
use std::path::{Path, PathBuf};

use sim::pdi_sim::PdiPhase;
use sim::systems::comms::{CommsState, LinkState};

/// Altitude callout gates during powered descent (metres HAT, strictly descending).
pub const ALTITUDE_GATES_M: &[u32] = &[10_000, 3_000, 1_000, 300, 100, 30, 10];

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum VoiceCalloutEvent {
    Aos,
    Los,
    PdiIgnition,
    AltitudeGate(u32),
    ContactLight,
    EngineStop,
    MasterCaution(String),
}

impl VoiceCalloutEvent {
    pub fn asset_key(&self) -> String {
        match self {
            Self::Aos => "aos".to_owned(),
            Self::Los => "los".to_owned(),
            Self::PdiIgnition => "pdi_ignition".to_owned(),
            Self::AltitudeGate(m) => format!("alt_{m}m"),
            Self::ContactLight => "contact_light".to_owned(),
            Self::EngineStop => "engine_stop".to_owned(),
            Self::MasterCaution(_) => "master_caution".to_owned(),
        }
    }

    pub fn transcript(&self) -> String {
        match self {
            Self::Aos => "CAPCOM: Acquisition of signal — DSN on the loop, standing by.".to_owned(),
            Self::Los => "CAPCOM: [CARRIER LOST — LUNAR OCCULTATION]".to_owned(),
            Self::PdiIgnition => "CAPCOM: Roger PDI ignition, VR900 looking good on thrust.".to_owned(),
            Self::AltitudeGate(10_000) => "CAPCOM: Ten kilometres, trajectory nominal.".to_owned(),
            Self::AltitudeGate(3_000) => "CAPCOM: Three kilometres, pitchover nominal.".to_owned(),
            Self::AltitudeGate(1_000) => "CAPCOM: One kilometre, you are go for landing.".to_owned(),
            Self::AltitudeGate(300) => "CAPCOM: Three hundred metres, rate looks good.".to_owned(),
            Self::AltitudeGate(100) => "CAPCOM: One hundred metres, picking up some dust.".to_owned(),
            Self::AltitudeGate(30) => "CAPCOM: Thirty metres, standing by for contact.".to_owned(),
            Self::AltitudeGate(10) => "CAPCOM: Ten metres, steady descent.".to_owned(),
            Self::AltitudeGate(m) => format!("CAPCOM: Altitude gate {m} metres."),
            Self::ContactLight => "CAPCOM: Roger contact light! Good touchdown.".to_owned(),
            Self::EngineStop => "CAPCOM: Engine stop confirmed — welcome to the Moon.".to_owned(),
            Self::MasterCaution(msg) => format!("CAPCOM: Master caution — {msg}."),
        }
    }

    /// Deterministic syllable cadence & fundamental pitch seed per event.
    fn cadence_spec(&self) -> (u8, f32, u32) {
        match self {
            Self::Aos => (5, 165.0, 0x101),
            Self::Los => (0, 0.0, 0x202), // static squelch burst only
            Self::PdiIgnition => (6, 175.0, 0x303),
            Self::AltitudeGate(m) => (4, 155.0 + ((*m % 7) as f32) * 8.0, 0x400 + *m),
            Self::ContactLight => (4, 190.0, 0x505),
            Self::EngineStop => (5, 170.0, 0x606),
            Self::MasterCaution(_) => (6, 210.0, 0x707),
        }
    }
}

#[derive(Clone, Debug)]
pub struct PendingGroundCallout {
    pub event: VoiceCalloutEvent,
    pub triggered_at_s: f64,
    pub deliver_at_s: f64,
    pub rtt_s: f64,
}

#[derive(Clone, Debug)]
pub struct DeliveredCalloutRecord {
    pub sim_time_s: f64,
    pub text: String,
    pub snr_db: f64,
    pub is_static_burst: bool,
}

/// Snapshot of live flight state fed to `VoiceLoopController::step`.
#[derive(Clone, Debug)]
pub struct VoiceFlightSnapshot {
    pub sim_time_s: f64,
    pub hat_m: f64,
    pub throttle: f32,
    pub phase: PdiPhase,
    pub master_caution_active: bool,
    pub master_caution_label: String,
    pub paused: bool,
}

/// Earth–Moon radio voice-loop controller managing live RTT delay, occultation gating,
/// flight-event edge detection, and Apollo/Artemis bandpass PCM synthesis.
pub struct VoiceLoopController {
    voice_pack_dir: PathBuf,
    sample_rate_hz: f32,
    pub muted: bool,
    pending: VecDeque<PendingGroundCallout>,
    pub recent_log: VecDeque<DeliveredCalloutRecord>,
    pub delivered_count: usize,
    pub silenced_occulted_count: usize,
    pub static_burst_count: usize,
    // Edge-detection trackers
    prev_link_state: Option<LinkState>,
    pdi_announced: bool,
    contact_announced: bool,
    engine_stop_announced: bool,
    prev_master_caution: bool,
    prev_hat_m: Option<f64>,
    crossed_gates_mask: u16,
}

impl VoiceLoopController {
    pub fn new(assets_root: &Path, sample_rate_hz: f32) -> Self {
        Self {
            voice_pack_dir: assets_root.join("audio").join("voice"),
            sample_rate_hz: sample_rate_hz.max(8_000.0),
            muted: false,
            pending: VecDeque::new(),
            recent_log: VecDeque::new(),
            delivered_count: 0,
            silenced_occulted_count: 0,
            static_burst_count: 0,
            prev_link_state: None,
            pdi_announced: false,
            contact_announced: false,
            engine_stop_announced: false,
            prev_master_caution: false,
            prev_hat_m: None,
            crossed_gates_mask: 0,
        }
    }

    pub fn reset_flight_triggers(&mut self) {
        self.pending.clear();
        self.prev_link_state = None;
        self.pdi_announced = false;
        self.contact_announced = false;
        self.engine_stop_announced = false;
        self.prev_master_caution = false;
        self.prev_hat_m = None;
        self.crossed_gates_mask = 0;
    }

    pub fn pending_count(&self) -> usize {
        self.pending.len()
    }

    /// Manually enqueue a flight event for delayed CapCom/Ground response (delay = live `comms.rtt_s`).
    pub fn enqueue_ground_reply(&mut self, event: VoiceCalloutEvent, sim_time_s: f64, comms: &CommsState) {
        let rtt = if comms.rtt_s.is_finite() && comms.rtt_s > 0.05 {
            comms.rtt_s
        } else {
            2.0 * comms.one_way_light_time_s.max(1.282)
        };
        self.pending.push_back(PendingGroundCallout {
            event,
            triggered_at_s: sim_time_s,
            deliver_at_s: sim_time_s + rtt,
            rtt_s: rtt,
        });
    }

    fn is_link_blocked(comms: &CommsState) -> bool {
        comms.earth_occulted
            || matches!(
                comms.link_state,
                LinkState::Occulted | LinkState::NoPower | LinkState::PlasmaBlackout
            )
    }

    fn push_log(&mut self, rec: DeliveredCalloutRecord) {
        self.recent_log.push_back(rec);
        while self.recent_log.len() > 24 {
            self.recent_log.pop_front();
        }
    }

    /// Step edge detection + RTT delay queue; returns newly synthesized mono PCM samples
    /// (empty if nothing fired or if `self.muted` is true).
    pub fn step(&mut self, snap: &VoiceFlightSnapshot, comms: &CommsState) -> Vec<f32> {
        let mut pcm_out: Vec<f32> = Vec::new();
        if snap.paused {
            return pcm_out;
        }

        // 1. AOS / LOS link-state transition detection
        let now_blocked = Self::is_link_blocked(comms);
        if let Some(prev) = self.prev_link_state {
            let was_blocked = matches!(
                prev,
                LinkState::Occulted | LinkState::NoPower | LinkState::PlasmaBlackout
            );
            if !was_blocked && now_blocked {
                // Immediate LOS carrier drop + static squelch burst!
                self.static_burst_count += 1;
                self.push_log(DeliveredCalloutRecord {
                    sim_time_s: snap.sim_time_s,
                    text: VoiceCalloutEvent::Los.transcript(),
                    snr_db: comms.snr_db,
                    is_static_burst: true,
                });
                if !self.muted {
                    pcm_out.extend(synthesize_static_squelch_burst(self.sample_rate_hz, 0.35));
                }
            } else if was_blocked && !now_blocked {
                // AOS ground cue arrives after one-way light time (~1.28 s)
                let owlt = comms.one_way_light_time_s.max(1.282);
                self.pending.push_back(PendingGroundCallout {
                    event: VoiceCalloutEvent::Aos,
                    triggered_at_s: snap.sim_time_s,
                    deliver_at_s: snap.sim_time_s + owlt,
                    rtt_s: owlt,
                });
            }
        }
        self.prev_link_state = Some(comms.link_state);

        // 2. Flight event triggers (PDI, altitude gates, contact light, engine stop, master caution)
        if !self.pdi_announced
            && snap.throttle > 0.15
            && matches!(snap.phase, PdiPhase::PdiBraking | PdiPhase::Approach | PdiPhase::TerminalDescent)
        {
            self.pdi_announced = true;
            self.enqueue_ground_reply(VoiceCalloutEvent::PdiIgnition, snap.sim_time_s, comms);
        }

        if let Some(prev_hat) = self.prev_hat_m {
            if prev_hat > snap.hat_m && snap.hat_m > 0.5 {
                for (i, &gate_m) in ALTITUDE_GATES_M.iter().enumerate() {
                    let bit = 1u16 << i;
                    if (self.crossed_gates_mask & bit) == 0
                        && prev_hat > gate_m as f64
                        && snap.hat_m <= gate_m as f64
                    {
                        self.crossed_gates_mask |= bit;
                        self.enqueue_ground_reply(
                            VoiceCalloutEvent::AltitudeGate(gate_m),
                            snap.sim_time_s,
                            comms,
                        );
                    }
                }
            }
        }
        self.prev_hat_m = Some(snap.hat_m);

        if !self.contact_announced && matches!(snap.phase, PdiPhase::TouchdownSettle | PdiPhase::LandedRest) {
            self.contact_announced = true;
            self.enqueue_ground_reply(VoiceCalloutEvent::ContactLight, snap.sim_time_s, comms);
        }
        if self.contact_announced && !self.engine_stop_announced && snap.throttle < 0.01 {
            self.engine_stop_announced = true;
            self.enqueue_ground_reply(VoiceCalloutEvent::EngineStop, snap.sim_time_s, comms);
        }
        if snap.master_caution_active && !self.prev_master_caution {
            let label = if snap.master_caution_label.is_empty() {
                "subsystem anomaly".to_owned()
            } else {
                snap.master_caution_label.clone()
            };
            self.enqueue_ground_reply(VoiceCalloutEvent::MasterCaution(label), snap.sim_time_s, comms);
        }
        self.prev_master_caution = snap.master_caution_active;

        // 3. Deliver due ground responses (strictly gated by live occultation / link state)
        while let Some(front) = self.pending.front() {
            if snap.sim_time_s + 1e-6 < front.deliver_at_s {
                break;
            }
            let item = self.pending.pop_front().unwrap();
            if now_blocked {
                // Far-side blackout / occultation: ground reply is silenced!
                self.silenced_occulted_count += 1;
                continue;
            }
            self.delivered_count += 1;
            self.push_log(DeliveredCalloutRecord {
                sim_time_s: snap.sim_time_s,
                text: item.event.transcript(),
                snr_db: comms.snr_db,
                is_static_burst: false,
            });
            if !self.muted {
                let clip = self
                    .try_load_dropin_wav(&item.event)
                    .unwrap_or_else(|| {
                        synthesize_radio_callout(&item.event, self.sample_rate_hz, comms.snr_db as f32)
                    });
                pcm_out.extend(clip);
            }
        }

        pcm_out
    }

    /// Optional drop-in PCM WAV loader (`assets/audio/voice/<event_key>.wav`), graceful `None` if absent.
    fn try_load_dropin_wav(&self, event: &VoiceCalloutEvent) -> Option<Vec<f32>> {
        let path = self.voice_pack_dir.join(format!("{}.wav", event.asset_key()));
        let bytes = std::fs::read(&path).ok()?;
        // Minimal 16-bit PCM WAV parser (RIFF/WAVE, fmt chunk, data chunk)
        if bytes.len() < 44 || &bytes[0..4] != b"RIFF" || &bytes[8..12] != b"WAVE" {
            return None;
        }
        let channels = u16::from_le_bytes([bytes[22], bytes[23]]) as usize;
        let bits = u16::from_le_bytes([bytes[34], bytes[35]]);
        if bits != 16 || channels == 0 {
            return None;
        }
        let mut off = 12usize;
        while off + 8 <= bytes.len() {
            let chunk_id = &bytes[off..off + 4];
            let chunk_len = u32::from_le_bytes([
                bytes[off + 4],
                bytes[off + 5],
                bytes[off + 6],
                bytes[off + 7],
            ]) as usize;
            off += 8;
            if chunk_id == b"data" && off + chunk_len <= bytes.len() {
                let data = &bytes[off..off + chunk_len];
                let mut mono = Vec::with_capacity(data.len() / (2 * channels));
                for frame in data.chunks_exact(2 * channels) {
                    let s0 = i16::from_le_bytes([frame[0], frame[1]]) as f32 / 32768.0;
                    mono.push(s0);
                }
                return Some(apply_radio_bandpass(&mono, self.sample_rate_hz));
            }
            off = off.saturating_add(chunk_len);
        }
        None
    }
}

/// Deterministic xorshift32 noise generator for carrier hiss & squelch bursts.
struct VoiceRng(u32);
impl VoiceRng {
    fn new(seed: u32) -> Self {
        Self(seed.max(1))
    }
    fn next_signed(&mut self) -> f32 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.0 = x;
        ((x & 0x00FF_FFFF) as f32 / 8_388_608.0) - 1.0
    }
}

/// 300–3,000 Hz Apollo/Artemis voice-band filter (cascaded 1-pole HPF @ 300 Hz + LPF @ 3,000 Hz)
/// with soft radio AGC limiting.
pub fn apply_radio_bandpass(input: &[f32], sample_rate_hz: f32) -> Vec<f32> {
    let dt = 1.0 / sample_rate_hz.max(8_000.0);
    let rc_hp = 1.0 / (TAU * 300.0);
    let a_hp = rc_hp / (rc_hp + dt);
    let rc_lp = 1.0 / (TAU * 3_000.0);
    let a_lp = dt / (rc_lp + dt);

    let mut out = Vec::with_capacity(input.len());
    let (mut hp1, mut prev_in1) = (0.0_f32, 0.0_f32);
    let (mut hp2, mut prev_in2) = (0.0_f32, 0.0_f32);
    let (mut lp1, mut lp2) = (0.0_f32, 0.0_f32);

    for &x in input {
        hp1 = a_hp * (hp1 + x - prev_in1);
        prev_in1 = x;
        hp2 = a_hp * (hp2 + hp1 - prev_in2);
        prev_in2 = hp1;
        lp1 += a_lp * (hp2 - lp1);
        lp2 += a_lp * (lp1 - lp2);
        out.push((lp2 * 1.35).tanh() * 0.45);
    }
    out
}

/// Synthesize a bandpass-filtered LOS radio static squelch burst.
pub fn synthesize_static_squelch_burst(sample_rate_hz: f32, duration_s: f32) -> Vec<f32> {
    let n = ((sample_rate_hz * duration_s.clamp(0.1, 1.5)) as usize).max(1);
    let mut rng = VoiceRng::new(0x57A7_1C01);
    let mut raw = Vec::with_capacity(n);
    for i in 0..n {
        let t = i as f32 / n as f32;
        let env = (t / 0.06).min(1.0) * ((1.0 - t) / 0.25).min(1.0);
        // Carrier drop click + white static hiss
        let click = if i < 24 { 0.7 * (1.0 - i as f32 / 24.0) } else { 0.0 };
        raw.push((rng.next_signed() * 0.65 + click) * env);
    }
    apply_radio_bandpass(&raw, sample_rate_hz)
}

/// Synthesize a procedural Apollo/Artemis-style radio callout:
/// Quindar intro beep (2,525 Hz) -> formant-modulated speech cadence -> Quindar outro beep (2,475 Hz),
/// mixed with SNR-scaled carrier hiss and 300–3,000 Hz voice-band filtering.
pub fn synthesize_radio_callout(
    event: &VoiceCalloutEvent,
    sample_rate_hz: f32,
    snr_db: f32,
) -> Vec<f32> {
    let (syllables, f0, seed) = event.cadence_spec();
    if syllables == 0 {
        return synthesize_static_squelch_burst(sample_rate_hz, 0.35);
    }

    let quindar_s = 0.14_f32;
    let body_s = (syllables as f32) * 0.11_f32;
    let total_s = quindar_s + 0.04 + body_s + 0.04 + quindar_s;
    let n = ((sample_rate_hz * total_s) as usize).max(1);
    let mut rng = VoiceRng::new(seed);

    // Dynamic carrier hiss scaled inversely by SNR dB (clean at >= 20 dB, noisy near 0 dB)
    let hiss_gain = (0.025 + ((18.0 - snr_db).clamp(0.0, 24.0) / 24.0) * 0.28).clamp(0.02, 0.34);

    let mut raw = Vec::with_capacity(n);
    for i in 0..n {
        let t = i as f32 / sample_rate_hz;
        let mut s = rng.next_signed() * hiss_gain;

        if t < quindar_s {
            // Quindar intro PTT tone: 2,525 Hz
            let env = (t / 0.008).min(1.0) * ((quindar_s - t) / 0.010).min(1.0);
            s += (TAU * 2_525.0 * t).sin() * 0.38 * env;
        } else if t >= quindar_s + 0.04 && t < quindar_s + 0.04 + body_s {
            // Formant-modulated speech-cadence syllable bursts
            let tb = t - (quindar_s + 0.04);
            let syl_pos = tb / 0.11;
            let syl_idx = syl_pos.floor() as u32;
            let syl_frac = syl_pos - syl_idx as f32;
            let syl_env = (syl_frac / 0.15).min(1.0) * ((1.0 - syl_frac) / 0.22).min(1.0);
            let pitch = f0 * (1.0 + 0.08 * ((syl_idx as f32) * 1.7).sin());
            let f1 = 580.0 + 180.0 * ((syl_idx as f32) * 2.1).sin();
            let f2 = 1_520.0 + 340.0 * ((syl_idx as f32) * 1.3).cos();
            let glottal = (TAU * pitch * tb).sin() * 0.45 + (TAU * pitch * 2.0 * tb).sin() * 0.25;
            let formants = (TAU * f1 * tb).sin() * 0.35 + (TAU * f2 * tb).sin() * 0.22;
            s += (glottal * 0.55 + formants * 0.45) * syl_env * 0.55;
        } else if t >= total_s - quindar_s {
            // Quindar outro PTT tone: 2,475 Hz
            let to = t - (total_s - quindar_s);
            let env = (to / 0.008).min(1.0) * ((quindar_s - to) / 0.010).min(1.0);
            s += (TAU * 2_475.0 * to).sin() * 0.34 * env;
        }
        raw.push(s);
    }

    apply_radio_bandpass(&raw, sample_rate_hz)
}

#[cfg(test)]
mod phase10_voice_loop_tests {
    use super::*;

    #[test]
    fn phase10_voice_loop_rtt_delay_and_occulted_silence() {
        let mut vc = VoiceLoopController::new(Path::new("/tmp/nonexistent_voice_assets"), 48_000.0);
        let mut comms = CommsState::default();
        comms.link_state = LinkState::HgaLock;
        comms.earth_occulted = false;
        comms.one_way_light_time_s = 1.282;
        comms.rtt_s = 2.564;
        comms.snr_db = 14.5;

        // Prime initial link state at t = 10.0 s (in orbit, 15 km)
        let mut snap = VoiceFlightSnapshot {
            sim_time_s: 10.0,
            hat_m: 15_000.0,
            throttle: 0.0,
            phase: PdiPhase::Orbit,
            master_caution_active: false,
            master_caution_label: String::new(),
            paused: false,
        };
        assert!(vc.step(&snap, &comms).is_empty());

        // Trigger PDI ignition at t = 11.0 s -> ground reply scheduled at 11.0 + 2.564 = 13.564 s
        snap.sim_time_s = 11.0;
        snap.throttle = 0.85;
        snap.phase = PdiPhase::PdiBraking;
        assert!(vc.step(&snap, &comms).is_empty(), "Ground reply must NOT arrive instantaneously");
        assert_eq!(vc.pending_count(), 1);

        // At t = 12.2 s (< 13.564 s), still in flight!
        snap.sim_time_s = 12.2;
        assert!(vc.step(&snap, &comms).is_empty(), "Ground reply must NOT arrive before RTT");
        assert_eq!(vc.delivered_count, 0);

        // At t = 13.58 s (> 13.564 s), ground reply arrives with non-zero filtered PCM!
        snap.sim_time_s = 13.58;
        let pcm = vc.step(&snap, &comms);
        assert_eq!(vc.delivered_count, 1);
        assert!(!pcm.is_empty(), "Expected procedural radio callout PCM samples");
        let peak = pcm.iter().fold(0.0_f32, |acc, &x| acc.max(x.abs()));
        assert!(peak > 0.05 && peak <= 1.0, "Bandpass radio peak out of range: {peak}");

        // Cross 10 km altitude gate at t = 15.0 s -> scheduled for t = 17.564 s
        snap.sim_time_s = 15.0;
        snap.hat_m = 9_950.0;
        assert!(vc.step(&snap, &comms).is_empty());
        assert_eq!(vc.pending_count(), 1);

        // Enter lunar occultation at t = 16.0 s -> immediate LOS static squelch burst
        comms.link_state = LinkState::Occulted;
        comms.earth_occulted = true;
        snap.sim_time_s = 16.0;
        let los_pcm = vc.step(&snap, &comms);
        assert_eq!(vc.static_burst_count, 1, "LOS transition must emit static squelch burst");
        assert!(!los_pcm.is_empty(), "LOS static burst must produce PCM samples");

        // At t = 17.60 s while still OCCULTED, pending 10 km ground reply is silenced!
        snap.sim_time_s = 17.60;
        let occ_pcm = vc.step(&snap, &comms);
        assert!(occ_pcm.is_empty(), "Ground replies must be silenced during lunar occultation");
        assert_eq!(vc.delivered_count, 1, "Delivered count must not increment while occulted");
        assert_eq!(vc.silenced_occulted_count, 1);

        // Restore link & verify mute toggle silences PCM cleanly
        comms.link_state = LinkState::HgaLock;
        comms.earth_occulted = false;
        vc.muted = true;
        snap.sim_time_s = 20.0;
        vc.enqueue_ground_reply(VoiceCalloutEvent::ContactLight, 20.0, &comms);
        snap.sim_time_s = 23.0;
        let muted_pcm = vc.step(&snap, &comms);
        assert!(muted_pcm.is_empty(), "Muted voice loop must emit zero PCM");
    }
}
