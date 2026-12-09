//! Assumption toggles, presets, and editable gate conditions (plan §13).
//!
//! Data/config only — no UI in Phase 2.

use crate::constants::{DOI_TARGET_PE_ALT_M, MOON_RADIUS_M};

/// Gravity field selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GravityMode {
    /// Inverse-square point mass at Moon centre.
    PointMass,
    /// GRAIL GRGM1200A low-degree terms: C20, C30, C22, S22 (see `gravity`).
    GrailLowDegree,
    /// Low-degree GRAIL plus three mascons. **Mascon positions/masses TBD** —
    /// currently identical to `GrailLowDegree` and flagged in
    /// [`GravityModel::mascons_available`].
    GrailPlusMascons,
}

/// Sensor / navigation mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SensorMode {
    /// Perfect state available to guidance (no MEKF).
    Ideal,
    /// 15-state MEKF; measurement noise is labelled ASSUMED when enabled.
    MekfWithNoise,
}

/// Selectable guidance law (same plant). Do not invent a third law.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GuidanceLawKind {
    /// 3D Lawden primer / PEG: linear primer, 4-pt Gauss–Legendre, damped NR, H(tf)=0.
    Pvg3d,
    /// Planar bilinear-tangent baseline (uniform-gravity optimal). Out-of-plane command = 0.
    Bilinear2dPlanar,
}

/// Named assumption presets. Changing any toggle after applying a preset → `Custom`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PresetKind {
    Ideal,
    Nominal,
    /// +22 km out-of-plane crossrange dogleg + sensor dropouts (handoff).
    Stress,
    Custom,
}

/// Independent assumption toggles (plan §13).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AssumptionToggles {
    pub gravity: GravityMode,
    pub lunar_sidereal_rotation: bool,
    /// Propellant slosh. Parameters not in handoff → forced off; see `slosh_modelled`.
    pub propellant_slosh: bool,
    /// TVC first-order servo (45 ms) and a simple RCS lag.
    pub actuator_lag: bool,
    pub sensors: SensorMode,
}

impl AssumptionToggles {
    pub const fn ideal() -> Self {
        Self {
            gravity: GravityMode::PointMass,
            lunar_sidereal_rotation: false,
            propellant_slosh: false,
            actuator_lag: false,
            sensors: SensorMode::Ideal,
        }
    }

    pub const fn nominal() -> Self {
        Self {
            gravity: GravityMode::GrailLowDegree,
            lunar_sidereal_rotation: true,
            propellant_slosh: false, // TBD — no pendulum lengths in handoff
            actuator_lag: true,
            sensors: SensorMode::Ideal,
        }
    }

    pub const fn stress() -> Self {
        Self {
            gravity: GravityMode::GrailPlusMascons,
            lunar_sidereal_rotation: true,
            propellant_slosh: false, // still TBD
            actuator_lag: true,
            sensors: SensorMode::MekfWithNoise,
        }
    }

    /// Slosh is never physically modelled in Phase 2 (parameters TBD).
    pub const fn slosh_modelled(self) -> bool {
        false
    }
}

/// Editable gate conditions; defaults from the handoff.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GateConditions {
    /// DOI cutoff: osculating periapsis altitude (m).
    pub doi_periapsis_alt_m: f64,
    /// PDI braking: ground-relative range vs R_stop (m uprange).
    pub pdi_r_stop_m: f64,
    /// PDI altitude band centre (m).
    pub pdi_altitude_m: f64,
    /// High Gate altitude (m).
    pub high_gate_alt_m: f64,
    /// High Gate ground range (m).
    pub high_gate_range_m: f64,
    /// Hazard Detection and Avoidance scan altitude AGL (m).
    pub hda_alt_m: f64,
    /// Main Engine Cut Off altitude AGL (m).
    pub meco_alt_m: f64,
    /// Touchdown vertical sink limit (m/s, positive down).
    pub touchdown_sink_max_m_s: f64,
    /// Terminal glideslope minimum (rad).
    pub glideslope_min_rad: f64,
}

impl Default for GateConditions {
    fn default() -> Self {
        Self {
            doi_periapsis_alt_m: DOI_TARGET_PE_ALT_M, // 15_250
            pdi_r_stop_m: 525_000.0,                  // mid of 510–540 km
            pdi_altitude_m: DOI_TARGET_PE_ALT_M,
            high_gate_alt_m: 2_200.0,
            high_gate_range_m: 4_600.0,
            hda_alt_m: 450.0,
            meco_alt_m: 1.25,
            touchdown_sink_max_m_s: 1.5,
            glideslope_min_rad: 16.0_f64.to_radians(),
        }
    }
}

/// Reiner Gamma landing site (handoff).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LandingSite {
    pub lat_deg: f64,
    pub lon_deg: f64,
}

impl LandingSite {
    pub const REINER_GAMMA: Self = Self {
        lat_deg: 7.585,
        lon_deg: -58.725, // 58.725° W
    };

    /// Unit radial in a Moon-fixed frame with +Z = north pole, lon=0 on +X.
    pub fn unit_radius_moon_fixed(self) -> [f64; 3] {
        let lat = self.lat_deg.to_radians();
        let lon = self.lon_deg.to_radians();
        let (s_lat, c_lat) = lat.sin_cos();
        let (s_lon, c_lon) = lon.sin_cos();
        [c_lat * c_lon, c_lat * s_lon, s_lat]
    }

    pub fn position_moon_fixed_m(self, radius_m: f64) -> [f64; 3] {
        let u = self.unit_radius_moon_fixed();
        [u[0] * radius_m, u[1] * radius_m, u[2] * radius_m]
    }
}

/// Full run configuration.
#[derive(Clone, Debug, PartialEq)]
pub struct RunConfig {
    pub preset: PresetKind,
    pub toggles: AssumptionToggles,
    pub gates: GateConditions,
    pub guidance_law: GuidanceLawKind,
    pub landing_site: LandingSite,
    /// STRESS dogleg: extra out-of-plane crossrange (m). Zero unless Stress.
    pub stress_crossrange_m: f64,
    /// STRESS: enable synthetic sensor dropouts in MEKF updates.
    pub stress_sensor_dropouts: bool,
}

impl RunConfig {
    pub fn from_preset(kind: PresetKind) -> Self {
        let (toggles, cross, dropouts) = match kind {
            PresetKind::Ideal => (AssumptionToggles::ideal(), 0.0, false),
            PresetKind::Nominal => (AssumptionToggles::nominal(), 0.0, false),
            PresetKind::Stress => (AssumptionToggles::stress(), 22_000.0, true),
            PresetKind::Custom => (AssumptionToggles::nominal(), 0.0, false),
        };
        Self {
            preset: kind,
            toggles,
            gates: GateConditions::default(),
            guidance_law: GuidanceLawKind::Pvg3d,
            landing_site: LandingSite::REINER_GAMMA,
            stress_crossrange_m: cross,
            stress_sensor_dropouts: dropouts,
        }
    }

    /// Apply a toggle change and mark the preset `Custom`.
    pub fn set_gravity(&mut self, g: GravityMode) {
        self.toggles.gravity = g;
        self.preset = PresetKind::Custom;
    }
    pub fn set_lunar_rotation(&mut self, on: bool) {
        self.toggles.lunar_sidereal_rotation = on;
        self.preset = PresetKind::Custom;
    }
    pub fn set_slosh(&mut self, on: bool) {
        // Accepted into the toggle bit, but not modelled.
        self.toggles.propellant_slosh = on;
        self.preset = PresetKind::Custom;
    }
    pub fn set_actuator_lag(&mut self, on: bool) {
        self.toggles.actuator_lag = on;
        self.preset = PresetKind::Custom;
    }
    pub fn set_sensors(&mut self, s: SensorMode) {
        self.toggles.sensors = s;
        self.preset = PresetKind::Custom;
    }
    pub fn set_guidance_law(&mut self, law: GuidanceLawKind) {
        self.guidance_law = law;
        // Law swap alone does not force CUSTOM; presets are about assumptions.
        let _ = MOON_RADIUS_M;
    }
}
