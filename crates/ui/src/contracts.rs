//! Decoupled data contracts between the Cislunar UI shell and future
//! `sim`/`render` integrations.

use serde::{Deserialize, Serialize};

/// Persisted user configuration stub (`config/settings.toml`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Settings {
    pub schema_version: u32,
    pub quality_tier: QualityTier,
    pub graphics: GraphicsSettings,
    pub audio: AudioSettings,
    pub physical: PhysicalSettings,
    pub input: InputSettings,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            schema_version: 1,
            quality_tier: QualityTier::Medium,
            graphics: GraphicsSettings::default(),
            audio: AudioSettings::default(),
            physical: PhysicalSettings::default(),
            input: InputSettings::default(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum QualityTier {
    Low,
    #[default]
    Medium,
    High,
    Ultra,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GraphicsSettings {
    pub clipmap_ring_size: u32,
    pub earth_atmosphere_steps: u32,
    pub shadow_cascades: u32,
    pub plume_enabled: bool,
}

impl Default for GraphicsSettings {
    fn default() -> Self {
        Self {
            clipmap_ring_size: 256,
            earth_atmosphere_steps: 8,
            shadow_cascades: 2,
            plume_enabled: true,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AudioSettings {
    pub master_volume: f32,
    pub engine_volume: f32,
    pub rcs_volume: f32,
    pub ui_volume: f32,
}

impl Default for AudioSettings {
    fn default() -> Self {
        Self {
            master_volume: 0.8,
            engine_volume: 0.9,
            rcs_volume: 0.7,
            ui_volume: 0.6,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PhysicalSettings {
    pub preset: String,
    pub pvg_enabled: bool,
    pub zem_zev_enabled: bool,
    pub mekf_enabled: bool,
    pub gravity_mode: String,
}

impl Default for PhysicalSettings {
    fn default() -> Self {
        Self {
            preset: "NOMINAL".to_owned(),
            pvg_enabled: true,
            zem_zev_enabled: true,
            mekf_enabled: true,
            gravity_mode: "spherical_harmonics".to_owned(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InputSettings {
    pub sensitivity: f32,
    pub deadzone: f32,
}

impl Default for InputSettings {
    fn default() -> Self {
        Self {
            sensitivity: 1.0,
            deadzone: 0.08,
        }
    }
}

/// Manifest-driven vehicle definition (e.g., Nova-C IM-3 as vehicle #1).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VehicleManifest {
    pub id: String,
    pub display_name: String,
    pub agency_or_operator: String,
    pub dry_mass_kg: f64,
    pub propellant_mass_kg: f64,
    pub payload_mass_kg: f64,
    pub main_engine_thrust_n: f64,
    pub nozzle_isp_s: f64,
    pub summary: String,
}

/// Manifest-driven landing scenario definition.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ScenarioManifest {
    pub id: String,
    pub display_name: String,
    pub target_site: String,
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    pub epoch_utc: String,
    #[serde(default)]
    pub epoch_jd_utc: Option<f64>,
    #[serde(default)]
    pub illum_manual_override: bool,
    #[serde(default)]
    pub solar_elevation_deg: f64,
    pub starting_altitude_km: f64,
    pub lighting_summary: String,
    #[serde(default)]
    pub start_phase_id: String,
    #[serde(default)]
    pub apoapsis_alt_km: f64,
    #[serde(default)]
    pub periapsis_alt_km: f64,
    #[serde(default)]
    pub inclination_deg: f64,
}

/// Individual step inside a boot or scenario load sequence.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LoaderStage {
    pub label: String,
    pub completed: bool,
    pub active: bool,
}

/// Snapshot of asynchronous loading progress consumed by UI screens.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LoaderProgress {
    /// Normalized completion ratio in `[0.0, 1.0]`.
    pub fraction: f32,
    /// Human-readable caption for the active stage.
    pub stage_caption: String,
    /// Ordered stage checklist for secondary loading screens.
    pub stages: Vec<LoaderStage>,
    /// True once all required assets/pipelines are ready.
    pub finished: bool,
}

/// Metadata for a single public-domain NASA Apollo splash photograph.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SplashSlide {
    pub photo_id: String,
    pub mission: String,
    pub title: String,
    pub description: String,
    pub credit: String,
    pub official_url: String,
    pub local_path: String,
    /// RGB accent tint used by the prototype backdrop until real textures load.
    pub backdrop_rgb: [u8; 3],
    /// Secondary highlight RGB tint used for subtle gradient framing.
    pub accent_rgb: [u8; 3],
}

/// Abstract loader interface implemented by mock generators today and real
/// async asset/pipeline loaders in later Phase 4 slices.
pub trait LoaderHandle {
    /// Advance loader state by `dt_s` seconds of wall-clock time.
    fn tick(&mut self, dt_s: f32);
    /// Return the current progress snapshot.
    fn progress(&self) -> LoaderProgress;
    /// Reset the loader back to `0%`.
    fn reset(&mut self);
}
