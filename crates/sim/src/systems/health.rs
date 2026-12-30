//! Subsystem health tracking, wear counters, irreversible per-leg landing gear crush-core
//! compression, and deterministic fault-injection commands.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::systems::campaign_contract::ResourceId;
use crate::systems::sensors::SensorKind;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum SubsystemId {
    MainEngine,
    CryoLox,
    CryoLch4,
    Pressurization,
    RcsQuad0,
    RcsQuad1,
    RcsQuad2,
    RcsQuad3,
    EpsBattery,
    ThermalRadiator,
    CommsHga,
    SensorImu,
    SensorStarTracker,
    SensorTrn,
    LandingGear,
}

impl SubsystemId {
    pub const ALL: [SubsystemId; 15] = [
        SubsystemId::MainEngine,
        SubsystemId::CryoLox,
        SubsystemId::CryoLch4,
        SubsystemId::Pressurization,
        SubsystemId::RcsQuad0,
        SubsystemId::RcsQuad1,
        SubsystemId::RcsQuad2,
        SubsystemId::RcsQuad3,
        SubsystemId::EpsBattery,
        SubsystemId::ThermalRadiator,
        SubsystemId::CommsHga,
        SubsystemId::SensorImu,
        SubsystemId::SensorStarTracker,
        SubsystemId::SensorTrn,
        SubsystemId::LandingGear,
    ];

    pub const fn short_label(self) -> &'static str {
        match self {
            SubsystemId::MainEngine => "VR900",
            SubsystemId::CryoLox => "LOX",
            SubsystemId::CryoLch4 => "LCH4",
            SubsystemId::Pressurization => "COPV He",
            SubsystemId::RcsQuad0 => "RCS Q0",
            SubsystemId::RcsQuad1 => "RCS Q1",
            SubsystemId::RcsQuad2 => "RCS Q2",
            SubsystemId::RcsQuad3 => "RCS Q3",
            SubsystemId::EpsBattery => "Battery",
            SubsystemId::ThermalRadiator => "Radiator",
            SubsystemId::CommsHga => "HGA",
            SubsystemId::SensorImu => "IMU",
            SubsystemId::SensorStarTracker => "StarTrk",
            SubsystemId::SensorTrn => "TRN",
            SubsystemId::LandingGear => "Gear",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SubsystemHealth {
    Nominal,
    Degraded,
    Failed,
    Isolated,
}

impl SubsystemHealth {
    pub const fn short_label(self) -> &'static str {
        match self {
            SubsystemHealth::Nominal => "NOM",
            SubsystemHealth::Degraded => "DEG",
            SubsystemHealth::Failed => "FAIL",
            SubsystemHealth::Isolated => "ISOL",
        }
    }
}

/// Irreversible plastic crush-core stroke across all 6 hexagonal Nova-C landing legs.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CrushCoreState {
    /// Permanent plastic compression fraction `[0.0, 1.0]` per leg.
    pub stroke_frac: [f64; 6],
    /// Historical peak normal force (N) per leg.
    pub peak_leg_force_n: [f64; 6],
    pub peak_g_load: f64,
    pub hull_stress: f64,
    /// Yield threshold (N) above which crush-core honeycomb compresses permanently.
    pub yield_force_n: f64,
    /// Full available crush stroke length (m).
    pub max_stroke_m: f64,
}

impl Default for CrushCoreState {
    fn default() -> Self {
        Self {
            stroke_frac: [0.0; 6],
            peak_leg_force_n: [0.0; 6],
            peak_g_load: 0.0,
            hull_stress: 0.0,
            yield_force_n: 6_500.0,
            max_stroke_m: 0.25,
        }
    }
}

impl CrushCoreState {
    /// Update irreversible plastic stroke from instantaneous 400 Hz footpad contact forces.
    /// Returns true if any leg yielded during this step.
    pub fn record_contact(&mut self, leg_forces_n: [f64; 6], dt_s: f64) -> bool {
        let mut yielded = false;
        let mut total_f = 0.0;
        for i in 0..6 {
            let f = leg_forces_n[i].max(0.0);
            total_f += f;
            self.peak_leg_force_n[i] = self.peak_leg_force_n[i].max(f);
            if f > self.yield_force_n && self.stroke_frac[i] < 1.0 {
                // Plastic crushing rate scales smoothly with excess overload above yield.
                let overload = (f - self.yield_force_n) / self.yield_force_n;
                let ds = (overload * 0.45 * dt_s.max(0.0025)).min(0.35);
                if ds > 1e-6 {
                    self.stroke_frac[i] = (self.stroke_frac[i] + ds).min(1.0);
                    self.hull_stress = (self.hull_stress + ds * 0.25).min(1.0);
                    yielded = true;
                }
            }
        }
        let approx_g = total_f / (940.0 * 9.80665);
        self.peak_g_load = self.peak_g_load.max(approx_g);
        yielded
    }

    pub fn from_legs(legs: &[crate::craft::LandingLegDef]) -> Self {
        let mut s = Self::default();
        if let Some(first) = legs.first() {
            s.yield_force_n = first.yield_force_n.max(100.0);
            s.max_stroke_m = first.max_stroke_m.max(0.02);
        }
        s
    }

    pub fn max_stroke_frac(&self) -> f64 {
        self.stroke_frac.iter().copied().fold(0.0_f64, f64::max)
    }

    pub fn leg_shortening_m(&self) -> [f64; 6] {
        let mut out = [0.0; 6];
        for i in 0..6 {
            out[i] = self.stroke_frac[i] * self.max_stroke_m;
        }
        out
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct WearCounters {
    pub battery_cycles: f64,
    pub engine_ignitions: u32,
    pub rcs_pulses: u64,
    pub thermal_cycles: u32,
    pub hard_landings: u32,
    pub prv_vents: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum FaultCommand {
    RcsQuadStuckOpen(u8),
    RcsQuadStuckClosed(u8),
    BatteryStringDrop,
    RadiatorDamage(f64),
    StuckPrvOpen(ResourceId),
    HgaGimbalJam,
    SensorDropout(SensorKind),
    LatchValveLeak(u8),
    FccSeu,
    MicrometeoroidHit,
    PlumbingSegmentLeak(usize),
    DeployableJam(usize),
    ReactionWheelFail(usize),
    ClearAll,
}

/// Cumulative plume-lofted lunar dust contamination degrading optics, PV arrays, and radiators.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DustContaminationState {
    /// Cumulative surface dust deposition (g/m^2).
    pub cumulative_dust_g_m2: f64,
    /// Optical camera / LiDAR transmission factor [0.35..1.0].
    pub optical_transmission: f64,
    /// Solar PV output factor [0.45..1.0].
    pub pv_output_factor: f64,
    /// Radiator effective emissivity/absorptivity degradation factor [0.65..1.0].
    pub radiator_eff_factor: f64,
}

impl Default for DustContaminationState {
    fn default() -> Self {
        Self {
            cumulative_dust_g_m2: 0.0,
            optical_transmission: 1.0,
            pv_output_factor: 1.0,
            radiator_eff_factor: 1.0,
        }
    }
}

impl DustContaminationState {
    /// Accumulate plume-impingement dust when firing main engine below 35 m AGL.
    pub fn step_plume_dust(&mut self, alt_agl_m: f64, thrust_n: f64, dt_s: f64) {
        if dt_s <= 0.0 || thrust_n <= 50.0 || alt_agl_m > 35.0 {
            return;
        }
        let h_eff = alt_agl_m.max(1.2);
        let intensity = (thrust_n / 3_500.0) * (12.0 / h_eff).powi(2).min(12.0);
        let rate_g_m2_s = 0.045 * intensity;
        self.cumulative_dust_g_m2 = (self.cumulative_dust_g_m2 + rate_g_m2_s * dt_s).clamp(0.0, 250.0);
        let d = self.cumulative_dust_g_m2;
        self.optical_transmission = (1.0 - 0.0045 * d).clamp(0.35, 1.0);
        self.pv_output_factor = (1.0 - 0.0032 * d).clamp(0.45, 1.0);
        self.radiator_eff_factor = (1.0 - 0.0022 * d).clamp(0.65, 1.0);
    }
}

/// Lunar Earthshine flux and dynamic Solar Particle Event (SPE) / cosmic-ray SEU driver.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SpaceEnvironmentState {
    /// Incident Earthshine thermal/optical flux on lunar nightside & craft (W/m^2, 0..0.38).
    pub earthshine_flux_w_m2: f64,
    /// True during an active Solar Particle Event (SPE).
    pub spe_active: bool,
    /// Proton flux (>10 MeV) in Particle Flux Units (pfu). Quiet ~ 0.5, SPE ~ 1,000-10,000.
    pub spe_flux_pfu: f64,
    /// Instantaneous SEU rate on FCC RAM / SSR (events/s).
    pub seu_rate_per_s: f64,
    /// Deterministic PRNG state for seeded stochastic SEU generation.
    pub rng_state: u64,
    pub total_seu_events: u32,
}

impl Default for SpaceEnvironmentState {
    fn default() -> Self {
        Self {
            earthshine_flux_w_m2: 0.14,
            spe_active: false,
            spe_flux_pfu: 0.5,
            seu_rate_per_s: 1.0e-5,
            rng_state: 0xC151_0A2A_2026_0001,
            total_seu_events: 0,
        }
    }
}

impl SpaceEnvironmentState {
    /// Update Earthshine flux (from Earth phase illumination in [0,1] and Earth-visible flag)
    /// and draw a deterministic seeded SEU event for step `dt_s`.
    pub fn step(&mut self, earth_visible: bool, earth_phase_illum: f64, dt_s: f64) -> bool {
        self.earthshine_flux_w_m2 = if earth_visible {
            0.34 * earth_phase_illum.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.seu_rate_per_s = if self.spe_active {
            (1.0e-5 + 2.5e-6 * self.spe_flux_pfu.max(0.0)).min(0.25)
        } else {
            1.0e-5
        };
        if dt_s <= 0.0 {
            return false;
        }
        // SplitMix64 step
        self.rng_state = self.rng_state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.rng_state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        let u = ((z ^ (z >> 31)) >> 11) as f64 * (1.0 / ((1u64 << 53) as f64));
        let p_event = 1.0 - (-self.seu_rate_per_s * dt_s).exp();
        if u < p_event {
            self.total_seu_events = self.total_seu_events.saturating_add(1);
            true
        } else {
            false
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HealthState {
    pub status: BTreeMap<SubsystemId, SubsystemHealth>,
    pub crush_core: CrushCoreState,
    pub wear: WearCounters,
    #[serde(default)]
    pub dust: DustContaminationState,
    #[serde(default)]
    pub space_env: SpaceEnvironmentState,
}

impl Default for HealthState {
    fn default() -> Self {
        let mut status = BTreeMap::new();
        for id in SubsystemId::ALL {
            status.insert(id, SubsystemHealth::Nominal);
        }
        Self {
            status,
            crush_core: CrushCoreState::default(),
            wear: WearCounters::default(),
            dust: DustContaminationState::default(),
            space_env: SpaceEnvironmentState::default(),
        }
    }
}

impl HealthState {
    pub fn get(&self, id: SubsystemId) -> SubsystemHealth {
        self.status.get(&id).copied().unwrap_or(SubsystemHealth::Nominal)
    }

    pub fn set(&mut self, id: SubsystemId, st: SubsystemHealth) {
        self.status.insert(id, st);
    }
}
