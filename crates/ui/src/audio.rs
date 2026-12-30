//! Phase 4F Run 3 — Fail-Safe Orbital Music & Vacuum Spacecraft Propulsion Audio Engine.
//!
//! Architecture & Safety Guarantees:
//! - Strictly optional & fail-safe: `AudioEngine::try_init()` catches missing audio devices,
//!   driver errors, or panics and falls back to silent/null mode with zero panics, hangs, or
//!   frame-time spikes on headless CI/benchmark machines.
//! - Lock-free real-time DSP mixer callback (48 kHz / device native rate stereo):
//!   1. **Orbital Background Music:** Streams verified Kevin MacLeod CC-BY orbital/space tracks
//!      from `assets/audio/music/` (explicitly filtering out VAB/SPH editor filenames) with
//!      smooth orbital-coast <-> descent/surface crossfading.
//!   2. **RCS Solenoid + Structure-Borne Vacuum Thruster SFX:** Per-jet rising/falling edge
//!      detection on the 16-bit `rcs_mask` triggers 12–22 ms electromagnetic metallic open/close
//!      solenoid clicks + valve-body resonance (~1.35 kHz & ~3.15 kHz) with subtle deterministic
//!      micro-jitter (preventing synthetic PWM buzz), paired with muted bandpass-filtered
//!      pressurized gas hiss/rumble, summed and soft-limited (`tanh`) across all active jets.
//!   3. **VR900 Main Engine SFX:** Continuous throttle-scaled hull-transmitted 30–120 Hz
//!      sub-bass chamber rumble, filtered combustion roar, ignition/shutdown purge transients,
//!      faint throttle-scaled turbopump whine (680–1850 Hz), and subtle metallic resonance.

use std::collections::VecDeque;
use std::f32::consts::TAU;
use std::fs::File;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use sim::pdi_sim::PdiPhase;

/// Live mixer settings pushed from `LiveSimSettings` every frame via lock-free atomics.
#[derive(Debug, Clone, Copy)]
pub struct AudioMixerConfig {
    pub master: f32,
    pub music: f32,
    pub sfx: f32,
    pub muted: bool,
}

impl Default for AudioMixerConfig {
    fn default() -> Self {
        Self {
            master: 0.80,
            music: 0.70,
            sfx: 0.85,
            muted: false,
        }
    }
}

/// Live flight audio telemetry snapshot pushed every frame via lock-free atomics.
#[derive(Debug, Clone, Copy)]
pub struct FlightAudioTelemetry {
    pub throttle: f32,
    pub rcs_mask: u16,
    pub hat_m: f32,
    pub in_orbit_coast: bool,
    pub paused: bool,
    pub in_flight: bool,
}

impl Default for FlightAudioTelemetry {
    fn default() -> Self {
        Self {
            throttle: 0.0,
            rcs_mask: 0,
            hat_m: 100_000.0,
            in_orbit_coast: true,
            paused: false,
            in_flight: false,
        }
    }
}

impl FlightAudioTelemetry {
    pub fn from_flight(
        throttle: f32,
        rcs_mask: u16,
        hat_m: f64,
        phase: PdiPhase,
        paused: bool,
    ) -> Self {
        let in_orbit_coast = matches!(phase, PdiPhase::Orbit) || (hat_m > 18_000.0 && throttle < 0.02);
        Self {
            throttle: throttle.clamp(0.0, 1.0),
            rcs_mask,
            hat_m: hat_m.max(0.0) as f32,
            in_orbit_coast,
            paused,
            in_flight: true,
        }
    }
}

struct SharedAudioAtomics {
    master_bits: AtomicU32,
    music_bits: AtomicU32,
    sfx_bits: AtomicU32,
    muted: AtomicBool,
    voice_muted: AtomicBool,
    throttle_bits: AtomicU32,
    rcs_mask: AtomicU32,
    music_target_gain_bits: AtomicU32,
    paused: AtomicBool,
    in_flight: AtomicBool,
    shutdown: AtomicBool,
}

impl SharedAudioAtomics {
    fn new() -> Self {
        Self {
            master_bits: AtomicU32::new(0.80_f32.to_bits()),
            music_bits: AtomicU32::new(0.70_f32.to_bits()),
            sfx_bits: AtomicU32::new(0.85_f32.to_bits()),
            muted: AtomicBool::new(false),
            voice_muted: AtomicBool::new(false),
            throttle_bits: AtomicU32::new(0.0_f32.to_bits()),
            rcs_mask: AtomicU32::new(0),
            music_target_gain_bits: AtomicU32::new(0.35_f32.to_bits()),
            paused: AtomicBool::new(false),
            in_flight: AtomicBool::new(false),
            shutdown: AtomicBool::new(false),
        }
    }

    fn load_f32(a: &AtomicU32) -> f32 {
        f32::from_bits(a.load(Ordering::Relaxed))
    }

    fn store_f32(a: &AtomicU32, v: f32) {
        a.store(v.to_bits(), Ordering::Relaxed);
    }
}

/// Decoded interleaved stereo f32 PCM track ready for gapless streaming/looping.
#[derive(Clone)]
struct DecodedMusicTrack {
    #[allow(dead_code)]
    title: String,
    samples_lr: Arc<Vec<f32>>,
}

/// Explicitly exclude KSP VAB/SPH editor tracks from orbital playback.
pub fn is_excluded_editor_track(path: &Path) -> bool {
    let lower = path
        .file_name()
        .map(|s| s.to_string_lossy().to_lowercase())
        .unwrap_or_default();
    lower.contains("brittle")
        || lower.contains("groove")
        || lower.contains("sneaky")
        || lower.contains("vab")
        || lower.contains("sph")
        || lower.contains("editor")
}

/// Discover sorted orbital music track paths in `assets/audio/music/` (strictly excluding VAB/SPH).
pub fn discover_orbital_music_tracks(music_dir: &Path) -> Vec<PathBuf> {
    let Ok(entries) = std::fs::read_dir(music_dir) else {
        return Vec::new();
    };
    let mut tracks: Vec<PathBuf> = entries
        .filter_map(|e| e.ok().map(|de| de.path()))
        .filter(|p| {
            if !p.is_file() || is_excluded_editor_track(p) {
                return false;
            }
            matches!(
                p.extension()
                    .and_then(|e| e.to_str())
                    .map(|s| s.to_ascii_lowercase())
                    .as_deref(),
                Some("mp3" | "ogg" | "wav")
            )
        })
        .collect();
    tracks.sort();
    tracks
}

/// Decode an audio file (`.mp3`/`.ogg`/`.wav`) via Symphonia into stereo f32 PCM resampled
/// linearly to `target_rate` Hz. Returns `None` cleanly on any decode error.
fn decode_track_stereo(path: &Path, target_rate: u32) -> Option<DecodedMusicTrack> {
    use symphonia::core::audio::SampleBuffer;
    use symphonia::core::codecs::DecoderOptions;
    use symphonia::core::errors::Error;
    use symphonia::core::formats::FormatOptions;
    use symphonia::core::io::MediaSourceStream;
    use symphonia::core::meta::MetadataOptions;
    use symphonia::core::probe::Hint;

    let file = File::open(path).ok()?;
    let mss = MediaSourceStream::new(Box::new(file), Default::default());
    let mut hint = Hint::new();
    if let Some(ext) = path.extension().and_then(|s| s.to_str()) {
        hint.with_extension(ext);
    }
    let probed = symphonia::default::get_probe()
        .format(&hint, mss, &FormatOptions::default(), &MetadataOptions::default())
        .ok()?;
    let mut format = probed.format;
    let track = format.default_track()?;
    let track_id = track.id;
    let src_rate = track.codec_params.sample_rate.unwrap_or(target_rate).max(8_000);
    let mut decoder = symphonia::default::get_codecs()
        .make(&track.codec_params, &DecoderOptions::default())
        .ok()?;

    let mut raw_stereo: Vec<f32> = Vec::with_capacity(src_rate as usize * 60 * 2);
    loop {
        let packet = match format.next_packet() {
            Ok(p) => p,
            Err(Error::IoError(_)) | Err(Error::ResetRequired) => break,
            Err(_) => break,
        };
        if packet.track_id() != track_id {
            continue;
        }
        let decoded = match decoder.decode(&packet) {
            Ok(d) => d,
            Err(Error::DecodeError(_)) => continue,
            Err(_) => break,
        };
        let spec = *decoded.spec();
        let ch = spec.channels.count().max(1);
        let mut sbuf = SampleBuffer::<f32>::new(decoded.capacity() as u64, spec);
        sbuf.copy_interleaved_ref(decoded);
        let samples = sbuf.samples();
        if ch == 1 {
            for &s in samples {
                raw_stereo.push(s);
                raw_stereo.push(s);
            }
        } else {
            for frame in samples.chunks_exact(ch) {
                raw_stereo.push(frame[0]);
                raw_stereo.push(frame[1]);
            }
        }
    }
    if raw_stereo.len() < 128 {
        return None;
    }

    let out_samples = if src_rate == target_rate {
        raw_stereo
    } else {
        let src_frames = raw_stereo.len() / 2;
        let ratio = src_rate as f64 / target_rate.max(8_000) as f64;
        let dst_frames = ((src_frames as f64) / ratio).floor().max(1.0) as usize;
        let mut resampled = Vec::with_capacity(dst_frames * 2);
        for i in 0..dst_frames {
            let pos = i as f64 * ratio;
            let idx0 = (pos.floor() as usize).min(src_frames - 1);
            let idx1 = (idx0 + 1).min(src_frames - 1);
            let frac = (pos - idx0 as f64) as f32;
            let l = raw_stereo[idx0 * 2] * (1.0 - frac) + raw_stereo[idx1 * 2] * frac;
            let r = raw_stereo[idx0 * 2 + 1] * (1.0 - frac) + raw_stereo[idx1 * 2 + 1] * frac;
            resampled.push(l);
            resampled.push(r);
        }
        resampled
    };

    let title = path
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "Orbital Track".to_owned());

    Some(DecodedMusicTrack {
        title,
        samples_lr: Arc::new(out_samples),
    })
}

/// Deterministic fast PRNG for real-time audio callback (zero allocations, zero syscalls).
#[derive(Clone)]
struct XorShift32(u32);

impl XorShift32 {
    fn new(seed: u32) -> Self {
        Self(seed.max(1))
    }

    #[inline]
    fn next_u32(&mut self) -> u32 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.0 = x;
        x
    }

    #[inline]
    fn next_signed(&mut self) -> f32 {
        (self.next_u32() as f32 / u32::MAX as f32) * 2.0 - 1.0
    }
}

/// Active electromagnetic RCS solenoid valve click transient (10–25 ms).
#[derive(Clone, Copy, Default)]
struct SolenoidVoice {
    age_s: f32,
    duration_s: f32,
    f_body_hz: f32,
    f_latch_hz: f32,
    gain: f32,
    pan: f32,
    active: bool,
}

/// Pure-Rust real-time DSP synthesizer & music mixer (testable headless without audio hardware).
pub struct SpacecraftAudioDsp {
    sample_rate: f32,
    rng: XorShift32,

    // Music playlist + smooth crossfade
    playlist: Vec<DecodedMusicTrack>,
    track_idx: usize,
    track_frame: usize,
    music_env: f32,
    track_fade_in_s: f32,

    // RCS solenoid & structure-borne gas flow state
    prev_rcs_mask: u16,
    solenoids: [SolenoidVoice; 12],
    next_solenoid_slot: usize,
    rcs_hiss_lp1: f32,
    rcs_hiss_lp2: f32,
    rcs_hiss_hp: f32,
    rcs_hiss_prev_in: f32,
    rcs_flow_env: f32,

    // VR900 main engine state
    prev_throttle: f32,
    smooth_throttle: f32,
    ignition_env: f32,
    shutdown_env: f32,
    sub_phase_a: f32,
    sub_phase_b: f32,
    pump_phase: f32,
    bell_res_phase: f32,
    rumble_lp1: f32,
    rumble_lp2: f32,
    roar_lp: f32,
    roar_hp: f32,
    roar_prev_in: f32,

    // Earth-Moon radio voice-loop PCM queue
    voice_pcm: VecDeque<f32>,
}

impl SpacecraftAudioDsp {
    pub fn new(sample_rate: f32) -> Self {
        Self {
            sample_rate: sample_rate.max(8_000.0),
            rng: XorShift32::new(0xC151_0A23),
            playlist: Vec::new(),
            track_idx: 0,
            track_frame: 0,
            music_env: 0.0,
            track_fade_in_s: 0.0,
            prev_rcs_mask: 0,
            solenoids: [SolenoidVoice::default(); 12],
            next_solenoid_slot: 0,
            rcs_hiss_lp1: 0.0,
            rcs_hiss_lp2: 0.0,
            rcs_hiss_hp: 0.0,
            rcs_hiss_prev_in: 0.0,
            rcs_flow_env: 0.0,
            prev_throttle: 0.0,
            smooth_throttle: 0.0,
            ignition_env: 0.0,
            shutdown_env: 0.0,
            sub_phase_a: 0.0,
            sub_phase_b: 0.0,
            pump_phase: 0.0,
            bell_res_phase: 0.0,
            rumble_lp1: 0.0,
            rumble_lp2: 0.0,
            roar_lp: 0.0,
            roar_hp: 0.0,
            roar_prev_in: 0.0,
            voice_pcm: VecDeque::new(),
        }
    }

    pub fn push_voice_pcm(&mut self, samples: &[f32]) {
        // Cap buffer at ~10 seconds at 48 kHz to stay bounded
        while self.voice_pcm.len() + samples.len() > 480_000 {
            self.voice_pcm.pop_front();
        }
        self.voice_pcm.extend(samples.iter().copied());
    }

    fn push_tracks(&mut self, mut tracks: Vec<DecodedMusicTrack>) {
        if !tracks.is_empty() {
            self.playlist.append(&mut tracks);
        }
    }

    fn trigger_solenoid(&mut self, jet_idx: usize, opening: bool) {
        // Subtle deterministic micro-jitter prevents repetitive PWM buzz during tight attitude hold.
        let jitter_f = 1.0 + self.rng.next_signed() * 0.045;
        let jitter_d = 1.0 + self.rng.next_signed() * 0.14;
        let slot = self.next_solenoid_slot % self.solenoids.len();
        self.next_solenoid_slot = self.next_solenoid_slot.wrapping_add(1);
        let pan = ((jet_idx % 4) as f32 - 1.5) * 0.18;
        self.solenoids[slot] = SolenoidVoice {
            age_s: 0.0,
            duration_s: (if opening { 0.019 } else { 0.013 }) * jitter_d,
            f_body_hz: (if opening { 1_360.0 } else { 1_120.0 }) * jitter_f,
            f_latch_hz: (if opening { 3_180.0 } else { 2_640.0 }) * jitter_f,
            gain: if opening { 0.34 } else { 0.24 },
            pan,
            active: true,
        };
    }

    /// Synthesize one stereo `(left, right)` sample pair at `self.sample_rate`.
    #[allow(clippy::too_many_arguments)]
    pub fn next_stereo_sample(
        &mut self,
        mixer: AudioMixerConfig,
        throttle: f32,
        rcs_mask: u16,
        music_target_gain: f32,
        paused: bool,
        in_flight: bool,
    ) -> (f32, f32) {
        let dt = 1.0 / self.sample_rate;
        if mixer.muted || mixer.master <= 1e-4 {
            return (0.0, 0.0);
        }

        // 1. Orbital background music with smooth crossfade between orbital coast & descent/surface.
        let env_rate = (dt * 0.65).min(1.0); // ~1.5 s smooth crossfade time constant
        self.music_env += (music_target_gain.clamp(0.0, 1.0) - self.music_env) * env_rate;

        let (mut mus_l, mut mus_r) = (0.0_f32, 0.0_f32);
        if !self.playlist.is_empty() && self.music_env > 1e-4 && mixer.music > 1e-4 {
            let track = &self.playlist[self.track_idx % self.playlist.len()];
            let total_frames = track.samples_lr.len() / 2;
            if total_frames > 0 {
                if self.track_frame >= total_frames {
                    self.track_frame = 0;
                    self.track_idx = (self.track_idx + 1) % self.playlist.len();
                    self.track_fade_in_s = 0.0;
                }
                let track = &self.playlist[self.track_idx % self.playlist.len()];
                let tf = track.samples_lr.len() / 2;
                let f_idx = self.track_frame.min(tf.saturating_sub(1));
                let raw_l = track.samples_lr[f_idx * 2];
                let raw_r = track.samples_lr[f_idx * 2 + 1];
                self.track_frame += 1;
                self.track_fade_in_s = (self.track_fade_in_s + dt).min(3.0);

                // Smooth 2.0 s fade-in and 2.5 s fade-out around track boundaries.
                let fade_in = (self.track_fade_in_s / 2.0).clamp(0.0, 1.0);
                let rem_s = (tf.saturating_sub(f_idx)) as f32 * dt;
                let fade_out = (rem_s / 2.5).clamp(0.0, 1.0);
                let mg = self.music_env * mixer.music * fade_in * fade_out * 0.48;
                mus_l = raw_l * mg;
                mus_r = raw_r * mg;
            }
        }

        // 2. Spacecraft vacuum SFX (paused or menu silences thruster/engine SFX cleanly).
        let (mut sfx_l, mut sfx_r) = (0.0_f32, 0.0_f32);
        if in_flight && !paused && mixer.sfx > 1e-4 {
            // ── 2a. RCS solenoid clicks (rising/falling edges) + hull-transmitted gas hiss ──
            let changed = rcs_mask ^ self.prev_rcs_mask;
            if changed != 0 {
                for bit in 0..16 {
                    let b = 1u16 << bit;
                    if (changed & b) != 0 {
                        let opening = (rcs_mask & b) != 0;
                        self.trigger_solenoid(bit, opening);
                    }
                }
                self.prev_rcs_mask = rcs_mask;
            }

            let mut sol_l = 0.0_f32;
            let mut sol_r = 0.0_f32;
            for v in &mut self.solenoids {
                if !v.active {
                    continue;
                }
                if v.age_s >= v.duration_s {
                    v.active = false;
                    continue;
                }
                let t = v.age_s;
                let env_click = (-t * 280.0).exp();
                let env_res = (-t * 145.0).exp();
                let impulse = if t < 0.0012 { (1.0 - t / 0.0012) * 0.65 } else { 0.0 };
                let body = (TAU * v.f_body_hz * t).sin() * env_res * 0.60;
                let latch = (TAU * v.f_latch_hz * t).sin() * env_click * 0.45;
                let s = (impulse + body + latch) * v.gain;
                sol_l += s * (1.0 - v.pan).clamp(0.5, 1.3);
                sol_r += s * (1.0 + v.pan).clamp(0.5, 1.3);
                v.age_s += dt;
            }

            let active_jets = rcs_mask.count_ones() as f32;
            let flow_target = (active_jets / 4.0).clamp(0.0, 1.8);
            let flow_alpha = if flow_target > self.rcs_flow_env {
                (dt * 120.0).min(1.0)
            } else {
                (dt * 45.0).min(1.0)
            };
            self.rcs_flow_env += (flow_target - self.rcs_flow_env) * flow_alpha;

            let white = self.rng.next_signed();
            // Hull-transmitted bandpass (~180 Hz..1.6 kHz) pressurized propellant hiss/rumble
            self.rcs_hiss_lp1 += (white - self.rcs_hiss_lp1) * (dt * 2_600.0).min(1.0);
            self.rcs_hiss_lp2 += (self.rcs_hiss_lp1 - self.rcs_hiss_lp2) * (dt * 1_900.0).min(1.0);
            let hp_a = 0.965_f32;
            self.rcs_hiss_hp = hp_a * (self.rcs_hiss_hp + self.rcs_hiss_lp2 - self.rcs_hiss_prev_in);
            self.rcs_hiss_prev_in = self.rcs_hiss_lp2;
            let rcs_hiss = self.rcs_hiss_hp * self.rcs_flow_env * 0.22;

            // Sum & soft-limit across all active jets
            let rcs_l = (sol_l + rcs_hiss).tanh() * 0.62;
            let rcs_r = (sol_r + rcs_hiss * 0.96).tanh() * 0.62;

            // ── 2b. VR900 main engine: ignition/shutdown purge + 30–120 Hz rumble + roar + turbopump ──
            let thr = throttle.clamp(0.0, 1.0);
            if thr > 0.015 && self.prev_throttle <= 0.015 {
                self.ignition_env = 1.0;
            } else if thr <= 0.015 && self.prev_throttle > 0.015 {
                self.shutdown_env = 1.0;
            }
            self.prev_throttle = thr;
            self.smooth_throttle += (thr - self.smooth_throttle) * (dt * 16.0).min(1.0);
            self.ignition_env *= (-dt * 4.8).exp();
            self.shutdown_env *= (-dt * 3.6).exp();

            let n_eng = self.rng.next_signed();
            // Hull-transmitted 30–120 Hz sub-bass chamber rumble (cascaded low-pass brown noise + sub tones)
            self.rumble_lp1 += (n_eng - self.rumble_lp1) * (dt * 320.0).min(1.0);
            self.rumble_lp2 += (self.rumble_lp1 - self.rumble_lp2) * (dt * 190.0).min(1.0);
            let sub_f_a = 42.0 + 34.0 * self.smooth_throttle;
            let sub_f_b = 76.0 + 42.0 * self.smooth_throttle;
            self.sub_phase_a = (self.sub_phase_a + TAU * sub_f_a * dt) % TAU;
            self.sub_phase_b = (self.sub_phase_b + TAU * sub_f_b * dt) % TAU;
            let sub_rumble = (self.rumble_lp2 * 2.2
                + self.sub_phase_a.sin() * 0.24
                + self.sub_phase_b.sin() * 0.16)
                * self.smooth_throttle.powf(0.75);

            // Filtered combustion roar (~140..1100 Hz)
            self.roar_lp += (n_eng - self.roar_lp) * (dt * (1_100.0 + 1_200.0 * self.smooth_throttle)).min(1.0);
            self.roar_hp = 0.975 * (self.roar_hp + self.roar_lp - self.roar_prev_in);
            self.roar_prev_in = self.roar_lp;
            let comb_roar = self.roar_hp * self.smooth_throttle * 0.42;

            // Faint throttle-scaled turbopump whine (~680..1850 Hz) + subtle metallic airframe ring
            let pump_hz = 680.0 + 1_170.0 * self.smooth_throttle;
            self.pump_phase = (self.pump_phase + TAU * pump_hz * dt) % TAU;
            let bell_hz = 315.0 + 48.0 * self.smooth_throttle;
            self.bell_res_phase = (self.bell_res_phase + TAU * bell_hz * dt) % TAU;
            let turbopump = self.pump_phase.sin() * 0.032 * self.smooth_throttle.powf(1.25);
            let metallic = self.bell_res_phase.sin() * 0.025 * self.smooth_throttle;

            // Ignition thump + shutdown purge hiss transient
            let ign_burst = (self.rumble_lp1 * 1.4 + self.sub_phase_a.sin() * 0.45) * self.ignition_env * 0.52;
            let shut_purge = self.roar_hp * self.shutdown_env * 0.34;

            let vr900 = (sub_rumble * 0.56 + comb_roar + turbopump + metallic + ign_burst + shut_purge).tanh() * 0.72;

            sfx_l = (rcs_l + vr900) * mixer.sfx;
            sfx_r = (rcs_r + vr900) * mixer.sfx;
        } else {
            self.prev_rcs_mask = rcs_mask;
            self.smooth_throttle *= (-dt * 12.0).exp();
        }

        let voice_s = self.voice_pcm.pop_front().unwrap_or(0.0) * mixer.sfx;
        let out_l = ((mus_l + sfx_l + voice_s) * mixer.master).tanh();
        let out_r = ((mus_r + sfx_r + voice_s) * mixer.master).tanh();
        (out_l, out_r)
    }
}

/// Optional, strictly fail-safe audio engine owned by `CislunarUiApp`.
pub struct AudioEngine {
    shared: Arc<SharedAudioAtomics>,
    pending_voice: Arc<Mutex<VecDeque<f32>>>,
    _stream: Option<cpal::Stream>,
    _loader_thread: Option<JoinHandle<()>>,
    pub backend_active: bool,
    pub backend_status: String,
    pub discovered_tracks: usize,
}

impl AudioEngine {
    /// Initialize audio hardware cleanly if available; otherwise enter silent fail-safe mode.
    /// Never panics, hangs, or blocks frame rendering.
    pub fn try_init(assets_root: &Path) -> Self {
        let shared = Arc::new(SharedAudioAtomics::new());
        let pending_voice: Arc<Mutex<VecDeque<f32>>> = Arc::new(Mutex::new(VecDeque::new()));
        let music_dir = assets_root.join("audio").join("music");
        let track_paths = discover_orbital_music_tracks(&music_dir);
        let discovered_tracks = track_paths.len();

        // Allow explicit headless disable via env var (zero ALSA probing in headless benches).
        if std::env::var("CISLUNAR_HEADLESS_AUDIO").as_deref() == Ok("0")
            || std::env::var("CISLUNAR_NO_AUDIO").as_deref() == Ok("1")
        {
            return Self {
                shared,
                pending_voice,
                _stream: None,
                _loader_thread: None,
                backend_active: false,
                backend_status: "Silent (disabled by env)".to_owned(),
                discovered_tracks,
            };
        }

        let init_res = std::panic::catch_unwind(|| {
            let host = cpal::default_host();
            let device = host.default_output_device().ok_or_else(|| "no audio output device".to_owned())?;
            let config = device
                .default_output_config()
                .map_err(|e| format!("no default output config: {e}"))?;
            let sample_rate = config.sample_rate().0;
            let channels = config.channels() as usize;
            let stream_cfg: cpal::StreamConfig = config.into();
            Ok::<_, String>((device, stream_cfg, sample_rate, channels))
        });

        let (device, stream_cfg, sample_rate, channels) = match init_res {
            Ok(Ok(v)) => v,
            Ok(Err(msg)) => {
                return Self {
                    shared,
                    pending_voice,
                    _stream: None,
                    _loader_thread: None,
                    backend_active: false,
                    backend_status: format!("Silent fallback ({msg})"),
                    discovered_tracks,
                };
            }
            Err(_) => {
                return Self {
                    shared,
                    pending_voice,
                    _stream: None,
                    _loader_thread: None,
                    backend_active: false,
                    backend_status: "Silent fallback (audio host unavailable)".to_owned(),
                    discovered_tracks,
                };
            }
        };

        let pending_tracks: Arc<Mutex<Vec<DecodedMusicTrack>>> = Arc::new(Mutex::new(Vec::new()));
        let loader_thread = if !track_paths.is_empty() {
            let pending_bg = Arc::clone(&pending_tracks);
            let shared_bg = Arc::clone(&shared);
            thread::Builder::new()
                .name("cislunar-music-loader".into())
                .spawn(move || {
                    for path in track_paths {
                        if shared_bg.shutdown.load(Ordering::Relaxed) {
                            break;
                        }
                        if let Some(track) = decode_track_stereo(&path, sample_rate) {
                            if let Ok(mut q) = pending_bg.lock() {
                                q.push(track);
                            }
                        }
                    }
                })
                .ok()
        } else {
            None
        };

        let shared_cb = Arc::clone(&shared);
        let pending_cb = Arc::clone(&pending_tracks);
        let pending_voice_cb = Arc::clone(&pending_voice);
        let mut dsp = SpacecraftAudioDsp::new(sample_rate as f32);

        let stream_res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let stream = device
                .build_output_stream(
                    &stream_cfg,
                    move |data: &mut [f32], _| {
                        // Non-blocking try_lock drains freshly decoded orbital tracks without stalling audio!
                        if let Ok(mut q) = pending_cb.try_lock() {
                            if !q.is_empty() {
                                let drained: Vec<DecodedMusicTrack> = q.drain(..).collect();
                                dsp.push_tracks(drained);
                            }
                        }
                        if let Ok(mut vq) = pending_voice_cb.try_lock() {
                            if !vq.is_empty() {
                                let vmuted = shared_cb.voice_muted.load(Ordering::Relaxed);
                                if vmuted {
                                    vq.clear();
                                } else {
                                    let drained: Vec<f32> = vq.drain(..).collect();
                                    dsp.push_voice_pcm(&drained);
                                }
                            }
                        }
                        let mixer = AudioMixerConfig {
                            master: SharedAudioAtomics::load_f32(&shared_cb.master_bits),
                            music: SharedAudioAtomics::load_f32(&shared_cb.music_bits),
                            sfx: SharedAudioAtomics::load_f32(&shared_cb.sfx_bits),
                            muted: shared_cb.muted.load(Ordering::Relaxed),
                        };
                        let throttle = SharedAudioAtomics::load_f32(&shared_cb.throttle_bits);
                        let rcs_mask = shared_cb.rcs_mask.load(Ordering::Relaxed) as u16;
                        let music_target = SharedAudioAtomics::load_f32(&shared_cb.music_target_gain_bits);
                        let paused = shared_cb.paused.load(Ordering::Relaxed);
                        let in_flight = shared_cb.in_flight.load(Ordering::Relaxed);

                        let ch = channels.max(1);
                        for frame in data.chunks_mut(ch) {
                            let (l, r) = dsp.next_stereo_sample(
                                mixer,
                                throttle,
                                rcs_mask,
                                music_target,
                                paused,
                                in_flight,
                            );
                            if ch == 1 {
                                frame[0] = 0.5 * (l + r);
                            } else {
                                frame[0] = l;
                                frame[1] = r;
                                for extra in frame.iter_mut().skip(2) {
                                    *extra = 0.0;
                                }
                            }
                        }
                    },
                    |_err| {},
                    None,
                )
                .map_err(|e| format!("build stream failed: {e}"))?;
            stream.play().map_err(|e| format!("stream play failed: {e}"))?;
            Ok::<cpal::Stream, String>(stream)
        }));

        match stream_res {
            Ok(Ok(stream)) => Self {
                shared,
                pending_voice,
                _stream: Some(stream),
                _loader_thread: loader_thread,
                backend_active: true,
                backend_status: format!("Live ({sample_rate} Hz · {discovered_tracks} orbital tracks)"),
                discovered_tracks,
            },
            Ok(Err(msg)) => {
                shared.shutdown.store(true, Ordering::Relaxed);
                Self {
                    shared,
                    pending_voice,
                    _stream: None,
                    _loader_thread: None,
                    backend_active: false,
                    backend_status: format!("Silent fallback ({msg})"),
                    discovered_tracks,
                }
            }
            Err(_) => {
                shared.shutdown.store(true, Ordering::Relaxed);
                Self {
                    shared,
                    pending_voice,
                    _stream: None,
                    _loader_thread: None,
                    backend_active: false,
                    backend_status: "Silent fallback (stream init unavailable)".to_owned(),
                    discovered_tracks,
                }
            }
        }
    }

    /// Explicit zero-device no-op constructor for deterministic headless tests & benchmarks.
    pub fn headless_noop() -> Self {
        Self {
            shared: Arc::new(SharedAudioAtomics::new()),
            pending_voice: Arc::new(Mutex::new(VecDeque::new())),
            _stream: None,
            _loader_thread: None,
            backend_active: false,
            backend_status: "Headless silent mode".to_owned(),
            discovered_tracks: 0,
        }
    }

    /// Enqueue synthesized Earth-Moon radio voice-loop PCM samples (non-blocking fail-safe).
    pub fn push_voice_pcm(&self, samples: &[f32]) {
        if samples.is_empty() || self.shared.voice_muted.load(Ordering::Relaxed) {
            return;
        }
        if let Ok(mut q) = self.pending_voice.try_lock() {
            while q.len() + samples.len() > 480_000 {
                q.pop_front();
            }
            q.extend(samples.iter().copied());
        }
    }

    pub fn set_voice_muted(&self, muted: bool) {
        self.shared.voice_muted.store(muted, Ordering::Relaxed);
    }

    /// Push persisted/live mixer settings & flight telemetry to the audio callback (lock-free).
    pub fn update(&self, mixer: AudioMixerConfig, telem: FlightAudioTelemetry) {
        SharedAudioAtomics::store_f32(&self.shared.master_bits, mixer.master.clamp(0.0, 1.0));
        SharedAudioAtomics::store_f32(&self.shared.music_bits, mixer.music.clamp(0.0, 1.0));
        SharedAudioAtomics::store_f32(&self.shared.sfx_bits, mixer.sfx.clamp(0.0, 1.0));
        self.shared.muted.store(mixer.muted, Ordering::Relaxed);

        SharedAudioAtomics::store_f32(&self.shared.throttle_bits, telem.throttle.clamp(0.0, 1.0));
        self.shared.rcs_mask.store(telem.rcs_mask as u32, Ordering::Relaxed);
        self.shared.paused.store(telem.paused, Ordering::Relaxed);
        self.shared.in_flight.store(telem.in_flight, Ordering::Relaxed);

        // Smoothly crossfade orbital music: full presence in orbital coast, gently ducked on powered descent/surface.
        let music_target = if !telem.in_flight {
            0.35_f32
        } else if telem.paused {
            0.22_f32
        } else if telem.in_orbit_coast {
            1.0_f32
        } else {
            // Smooth altitude-based crossfade from orbital coast down toward descent/surface
            let alt_fade = ((telem.hat_m - 1_500.0) / 16_500.0).clamp(0.0, 1.0);
            let thrust_duck = 1.0 - 0.55 * telem.throttle.clamp(0.0, 1.0);
            (0.18 + 0.82 * alt_fade) * thrust_duck
        };
        SharedAudioAtomics::store_f32(&self.shared.music_target_gain_bits, music_target);
    }
}

impl Drop for AudioEngine {
    fn drop(&mut self) {
        self.shared.shutdown.store(true, Ordering::Relaxed);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn headless_audio_init_is_strictly_fail_safe() {
        let engine = AudioEngine::try_init(Path::new("assets"));
        // Must never panic or hang regardless of whether an audio device exists.
        engine.update(
            AudioMixerConfig {
                master: 0.8,
                music: 0.7,
                sfx: 0.85,
                muted: false,
            },
            FlightAudioTelemetry::default(),
        );
        let noop = AudioEngine::headless_noop();
        assert!(!noop.backend_active);
    }

    #[test]
    fn editor_vab_sph_tracks_are_strictly_excluded() {
        assert!(is_excluded_editor_track(Path::new("Brittle Rille.mp3")));
        assert!(is_excluded_editor_track(Path::new("Groove Grove.mp3")));
        assert!(is_excluded_editor_track(Path::new("Sneaky Adventure.mp3")));
        assert!(is_excluded_editor_track(Path::new("VAB_SPH_loop.ogg")));
        assert!(!is_excluded_editor_track(Path::new("Arcadia.mp3")));
        assert!(!is_excluded_editor_track(Path::new("Frost Waltz.mp3")));
        assert!(!is_excluded_editor_track(Path::new("Frozen Star.mp3")));
        assert!(!is_excluded_editor_track(Path::new("Dreamy Flashback.mp3")));
    }

    #[test]
    fn rcs_solenoid_and_vr900_dsp_produce_bounded_clean_audio_and_respect_mute() {
        let mut dsp = SpacecraftAudioDsp::new(48_000.0);
        let mixer = AudioMixerConfig::default();

        // 1. RCS valve opening triggers crisp solenoid transient + bounded flow across all 16 jets.
        let mut peak_rcs = 0.0_f32;
        for _ in 0..2048 {
            let (l, r) = dsp.next_stereo_sample(mixer, 0.0, 0xFFFF, 0.0, false, true);
            assert!(l.is_finite() && r.is_finite());
            assert!(l.abs() <= 1.0 && r.abs() <= 1.0, "soft limiter must cap output <= 1.0");
            peak_rcs = peak_rcs.max(l.abs()).max(r.abs());
        }
        assert!(peak_rcs > 0.05, "RCS solenoid + flow must produce audible signal, peak={peak_rcs}");

        // 2. VR900 ignition & full throttle produces bounded sub-bass rumble + roar.
        let mut peak_vr900 = 0.0_f32;
        for _ in 0..4096 {
            let (l, r) = dsp.next_stereo_sample(mixer, 1.0, 0, 0.0, false, true);
            assert!(l.is_finite() && r.is_finite());
            assert!(l.abs() <= 1.0 && r.abs() <= 1.0);
            peak_vr900 = peak_vr900.max(l.abs()).max(r.abs());
        }
        assert!(peak_vr900 > 0.08, "VR900 full thrust must produce audible signal, peak={peak_vr900}");

        // 3. Mute guarantees exact silence.
        let muted = AudioMixerConfig { muted: true, ..mixer };
        let (ml, mr) = dsp.next_stereo_sample(muted, 1.0, 0xFFFF, 1.0, false, true);
        assert_eq!(ml, 0.0);
        assert_eq!(mr, 0.0);
    }
}
