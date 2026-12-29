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

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HealthState {
    pub status: BTreeMap<SubsystemId, SubsystemHealth>,
    pub crush_core: CrushCoreState,
    pub wear: WearCounters,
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
