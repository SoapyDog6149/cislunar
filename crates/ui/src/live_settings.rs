//! Real, live-applied and OS-persisted simulator settings & floating HUD layout.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
pub enum NbodySetting {
    #[default]
    Keplerian,
    Cr3bp,
    EphemerisNbody,
}

impl NbodySetting {
    pub const ALL: [NbodySetting; 3] = [
        NbodySetting::Keplerian,
        NbodySetting::Cr3bp,
        NbodySetting::EphemerisNbody,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            NbodySetting::Keplerian => "Keplerian (Legacy Parity)",
            NbodySetting::Cr3bp => "Earth-Moon CR3BP",
            NbodySetting::EphemerisNbody => "Earth-Moon-Sun N-Body + SRP",
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
#[serde(default)]
pub struct FloatingWindowState {
    pub open: bool,
    pub collapsed: bool,
    pub pos: Option<[f32; 2]>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct LiveSimSettings {
    pub quality_tier: crate::contracts::QualityTier,
    pub borderless_fullscreen: bool,
    pub render_scale: f32,
    pub terrain_lod_scale: f32,
    pub vsync: bool,
    pub fps_cap: u32,
    pub hud_scale: f32,
    pub glass_opacity: f32,
    pub camera_fov_deg: f32,
    pub mouse_sensitivity: f32,
    pub invert_y: bool,
    pub fx_psi_dust: bool,
    pub fx_shadows: bool,
    pub fx_bloom: bool,
    pub auto_ev: bool,
    pub ev_trim: f32,
    pub clock_default_utc: bool,
    /// Audio mixer fields persisted for Run 3 audio playback backend.
    pub audio_master: f32,
    pub audio_music: f32,
    pub audio_sfx: f32,
    pub audio_muted: bool,
    #[serde(default)]
    pub audio_voice_muted: bool,
    #[serde(default = "default_true")]
    pub nac_patches_enabled: bool,
    /// Phase 10: Lunar spherical harmonics degree/order (0 = Keplerian parity, 2, 8, 20).
    #[serde(default)]
    pub gravity_harmonics_degree: u8,
    /// Phase 10: Orbital propagation model (Keplerian / CR3BP / Ephemeris N-Body).
    #[serde(default)]
    pub nbody_mode: NbodySetting,
    /// Phase 10: Opt-in localhost HIL TCP/NDJSON bridge (disabled by default).
    #[serde(default)]
    pub hil_bridge_enabled: bool,
    /// Phase 10: Allow 3D Virtual Cockpit (C key) even on uncrewed craft.
    #[serde(default)]
    pub virtual_cockpit_override: bool,
    pub realism_preset: sim::systems::RealismPreset,
    #[serde(default = "default_selected_craft_id")]
    pub selected_craft_id: String,
    #[serde(default)]
    pub show_hardpoint_gizmos: bool,
    /// Phase 12: Record deterministic .cslrep flight replay.
    #[serde(default)]
    pub record_flight: bool,
    /// Phase 12: Auto-save .cslrep to replays/ on touchdown or crash.
    #[serde(default = "default_true")]
    pub auto_save_replay: bool,
    pub windows: BTreeMap<String, FloatingWindowState>,
}

fn default_true() -> bool {
    true
}

fn default_selected_craft_id() -> String {
    "nova_c".to_owned()
}

impl Default for LiveSimSettings {
    fn default() -> Self {
        Self {
            quality_tier: crate::contracts::QualityTier::Medium,
            borderless_fullscreen: true,
            render_scale: 1.0,
            terrain_lod_scale: 1.0,
            vsync: true,
            fps_cap: 60,
            hud_scale: 1.0,
            glass_opacity: 0.90,
            camera_fov_deg: 44.0,
            mouse_sensitivity: 1.0,
            invert_y: true,
            fx_psi_dust: true,
            fx_shadows: true,
            fx_bloom: true,
            auto_ev: true,
            ev_trim: 0.0,
            clock_default_utc: false,
            audio_master: 0.80,
            audio_music: 0.70,
            audio_sfx: 0.85,
            audio_muted: false,
            audio_voice_muted: false,
            nac_patches_enabled: true,
            gravity_harmonics_degree: 0,
            nbody_mode: NbodySetting::Keplerian,
            hil_bridge_enabled: false,
            virtual_cockpit_override: false,
            realism_preset: sim::systems::RealismPreset::Realistic,
            selected_craft_id: default_selected_craft_id(),
            show_hardpoint_gizmos: false,
            record_flight: false,
            auto_save_replay: true,
            windows: BTreeMap::new(),
        }
    }
}

impl LiveSimSettings {
    /// Stable per-user OS config path:
    /// - Windows: `%APPDATA%\Cislunar\config.toml`
    /// - Linux / Unix: `$XDG_CONFIG_HOME/cislunar/config.toml` or `$HOME/.config/cislunar/config.toml`
    pub fn config_path() -> PathBuf {
        #[cfg(target_os = "windows")]
        {
            if let Some(appdata) = std::env::var_os("APPDATA") {
                return PathBuf::from(appdata).join("Cislunar").join("config.toml");
            }
            if let Some(home) = std::env::var_os("USERPROFILE") {
                return PathBuf::from(home)
                    .join("AppData")
                    .join("Roaming")
                    .join("Cislunar")
                    .join("config.toml");
            }
        }
        #[cfg(not(target_os = "windows"))]
        {
            if let Some(xdg) = std::env::var_os("XDG_CONFIG_HOME") {
                if !xdg.is_empty() {
                    return PathBuf::from(xdg).join("cislunar").join("config.toml");
                }
            }
            if let Some(home) = std::env::var_os("HOME") {
                return PathBuf::from(home)
                    .join(".config")
                    .join("cislunar")
                    .join("config.toml");
            }
        }
        PathBuf::from("cislunar_config.toml")
    }

    pub fn load_from_path(path: &Path) -> Self {
        if let Ok(raw) = std::fs::read_to_string(path) {
            if let Ok(parsed) = toml::from_str::<Self>(&raw) {
                return parsed.clamped();
            }
        }
        Self::default()
    }

    pub fn load_from_disk() -> Self {
        Self::load_from_path(&Self::config_path())
    }

    /// Atomic save (write sibling `.tmp` + rename) so config survives crashes and restarts.
    pub fn save_to_path(&self, path: &Path) -> Result<PathBuf, String> {
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
            }
        }
        let text = toml::to_string_pretty(&self.clamped()).map_err(|e| e.to_string())?;
        let tmp = path.with_extension("toml.tmp");
        std::fs::write(&tmp, text).map_err(|e| e.to_string())?;
        std::fs::rename(&tmp, path).or_else(|_| {
            let _ = std::fs::remove_file(path);
            std::fs::rename(&tmp, path)
        }).map_err(|e| e.to_string())?;
        Ok(path.to_path_buf())
    }

    pub fn save_to_disk(&self) -> Result<PathBuf, String> {
        self.save_to_path(&Self::config_path())
    }

    pub fn clamped(&self) -> Self {
        let mut s = self.clone();
        s.render_scale = s.render_scale.clamp(0.50, 1.25);
        s.terrain_lod_scale = s.terrain_lod_scale.clamp(0.50, 1.50);
        s.hud_scale = s.hud_scale.clamp(0.80, 1.25);
        s.glass_opacity = s.glass_opacity.clamp(0.45, 0.95);
        s.camera_fov_deg = s.camera_fov_deg.clamp(30.0, 75.0);
        s.mouse_sensitivity = s.mouse_sensitivity.clamp(0.30, 2.50);
        s.ev_trim = s.ev_trim.clamp(-2.0, 2.0);
        s.audio_master = s.audio_master.clamp(0.0, 1.0);
        s.audio_music = s.audio_music.clamp(0.0, 1.0);
        s.audio_sfx = s.audio_sfx.clamp(0.0, 1.0);
        s.gravity_harmonics_degree = match s.gravity_harmonics_degree {
            0 | 2 | 8 | 20 => s.gravity_harmonics_degree,
            d if d < 2 => 0,
            d if d < 8 => 2,
            d if d < 20 => 8,
            _ => 20,
        };
        if s.selected_craft_id.trim().is_empty() {
            s.selected_craft_id = "nova_c".to_owned();
        } else {
            s.selected_craft_id = sim::craft::migrate_craft_id(&s.selected_craft_id).to_owned();
        }
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn live_settings_and_window_layout_os_roundtrip() {
        let mut s = LiveSimSettings::default();
        s.camera_fov_deg = 52.0;
        s.glass_opacity = 0.68;
        s.clock_default_utc = true;
        s.invert_y = true;
        s.realism_preset = sim::systems::RealismPreset::Standard;
        s.selected_craft_id = "nova_c".to_owned();
        s.show_hardpoint_gizmos = true;
        s.windows.insert(
            "delta_v".into(),
            FloatingWindowState {
                open: true,
                collapsed: false,
                pos: Some([124.5, 210.0]),
            },
        );
        s.windows.insert(
            "gnc_orbital".into(),
            FloatingWindowState {
                open: true,
                collapsed: true,
                pos: Some([980.0, 145.25]),
            },
        );
        for (idx, key) in ["prop_cryo", "eps_power", "thermal_tcs", "comms_sys"]
            .into_iter()
            .enumerate()
        {
            s.windows.insert(
                key.into(),
                FloatingWindowState {
                    open: true,
                    collapsed: idx % 2 == 1,
                    pos: Some([20.0 + idx as f32 * 220.0, 80.0]),
                },
            );
        }
        let tmp_dir = std::env::temp_dir().join(format!("cislunar_cfg_test_{}", std::process::id()));
        let cfg_path = tmp_dir.join("config.toml");
        s.save_to_path(&cfg_path).expect("atomic save");
        let decoded = LiveSimSettings::load_from_path(&cfg_path);
        let _ = std::fs::remove_dir_all(&tmp_dir);
        assert_eq!(s, decoded);
        let path_str = LiveSimSettings::config_path().to_string_lossy().to_lowercase();
        assert!(path_str.contains("cislunar") && path_str.ends_with("config.toml"));
    }
}

#[cfg(test)]
mod stage1_craft_migration_tests {
    use super::*;

    #[test]
    fn legacy_craft_ids_migrate_cleanly_on_load() {
        let tmp = std::env::temp_dir().join(format!("cislunar_cfg_mig_{}.toml", std::process::id()));
        std::fs::write(&tmp, "selected_craft_id = \"nova_c_im3\"\n").unwrap();
        let loaded = LiveSimSettings::load_from_path(&tmp);
        assert_eq!(loaded.selected_craft_id, "nova_c");

        std::fs::write(&tmp, "selected_craft_id = \"nova_c_im3_yocto\"\n").unwrap();
        let loaded_y = LiveSimSettings::load_from_path(&tmp);
        assert_eq!(loaded_y.selected_craft_id, "nova_c_yocto");
        let _ = std::fs::remove_file(&tmp);
    }
}
