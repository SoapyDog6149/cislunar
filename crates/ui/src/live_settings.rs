//! Real, live-applied and disk-persisted simulator settings (`cislunar_settings.toml`).

use serde::{Deserialize, Serialize};
use std::path::PathBuf;

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct LiveSimSettings {
    pub borderless_fullscreen: bool,
    pub render_scale: f32,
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
    pub clock_default_utc: bool,
}

impl Default for LiveSimSettings {
    fn default() -> Self {
        Self {
            borderless_fullscreen: true,
            render_scale: 1.0,
            vsync: true,
            fps_cap: 60,
            hud_scale: 1.0,
            glass_opacity: 0.78,
            camera_fov_deg: 44.0,
            mouse_sensitivity: 1.0,
            invert_y: false,
            fx_psi_dust: true,
            fx_shadows: true,
            fx_bloom: true,
            clock_default_utc: false,
        }
    }
}

impl LiveSimSettings {
    pub fn config_path() -> PathBuf {
        if let Ok(exe) = std::env::current_exe() {
            if let Some(dir) = exe.parent() {
                return dir.join("cislunar_settings.toml");
            }
        }
        PathBuf::from("cislunar_settings.toml")
    }

    pub fn load_from_disk() -> Self {
        let path = Self::config_path();
        if let Ok(raw) = std::fs::read_to_string(&path) {
            if let Ok(parsed) = toml::from_str::<Self>(&raw) {
                return parsed.clamped();
            }
        }
        Self::default()
    }

    pub fn save_to_disk(&self) -> Result<PathBuf, String> {
        let path = Self::config_path();
        let text = toml::to_string_pretty(&self.clamped()).map_err(|e| e.to_string())?;
        std::fs::write(&path, text).map_err(|e| e.to_string())?;
        Ok(path)
    }

    pub fn clamped(&self) -> Self {
        let mut s = self.clone();
        s.render_scale = s.render_scale.clamp(0.50, 1.25);
        s.hud_scale = s.hud_scale.clamp(0.80, 1.25);
        s.glass_opacity = s.glass_opacity.clamp(0.45, 0.95);
        s.camera_fov_deg = s.camera_fov_deg.clamp(30.0, 75.0);
        s.mouse_sensitivity = s.mouse_sensitivity.clamp(0.30, 2.50);
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn live_settings_roundtrip_toml() {
        let mut s = LiveSimSettings::default();
        s.camera_fov_deg = 52.0;
        s.glass_opacity = 0.68;
        s.clock_default_utc = true;
        s.invert_y = true;
        let encoded = toml::to_string_pretty(&s).expect("encode toml");
        let decoded: LiveSimSettings = toml::from_str(&encoded).expect("decode toml");
        assert_eq!(s, decoded);
    }
}
