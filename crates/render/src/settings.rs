//! Render-only settings derived from QualityTier.
//!
//! Physics / guidance / frames are never read from these values.

use crate::QualityTier;

/// Knobs that change with the graphics tier. All fields are render-only.
#[derive(Clone, Debug, PartialEq)]
pub struct RenderSettings {
    pub tier: QualityTier,
    /// Anisotropic filtering max. Low 4, Medium 8, High 16.
    pub aniso_max: u8,
    /// Color MSAA sample count. Low 1, Medium 4, High 4.
    pub msaa_samples: u32,
    /// Shadow cascade count placeholder (not implemented in this slice).
    pub shadow_cascades: u32,
    /// Clipmap level budget placeholder (not implemented in this slice).
    pub clipmap_levels: u32,
    /// Whether ray tracing extras are requested (High only; not implemented yet).
    pub ray_tracing: bool,
    /// Plume path: mesh on Low, volumetric later on Medium/High.
    pub plume_mode: PlumeMode,
    /// Distance-faded detail-map strength on the NAC patch (0 = off).
    pub detail_strength: f32,
    /// Detail UV tiling across the NAC patch.
    pub detail_tiling: f32,
    /// Detail full-strength until this camera distance (metres).
    pub detail_fade_start_m: f32,
    /// Detail fully faded by this camera distance (metres).
    pub detail_fade_end_m: f32,
    /// Site-local surround albedo edge length in pixels (1024 Low / 2048 Med+High).
    pub surround_tex_size: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlumeMode {
    Mesh,
    Volumetric,
}

impl RenderSettings {
    pub fn from_tier(tier: QualityTier) -> Self {
        match tier {
            QualityTier::Low => Self {
                tier,
                aniso_max: 4,
                msaa_samples: 1,
                shadow_cascades: 1,
                clipmap_levels: 4,
                ray_tracing: false,
                plume_mode: PlumeMode::Mesh,
                // Adreno / Surface Laptop 7: skip detail maps; smaller surround.
                detail_strength: 0.0,
                detail_tiling: 0.0,
                detail_fade_start_m: 400.0,
                detail_fade_end_m: 1_200.0,
                surround_tex_size: 1024,
            },
            QualityTier::Medium => Self {
                tier,
                aniso_max: 8,
                msaa_samples: 4,
                shadow_cascades: 3,
                clipmap_levels: 6,
                ray_tracing: false,
                plume_mode: PlumeMode::Volumetric,
                detail_strength: 0.40,
                detail_tiling: 8.0,
                detail_fade_start_m: 600.0,
                detail_fade_end_m: 2_500.0,
                surround_tex_size: 2048,
            },
            QualityTier::High => Self {
                tier,
                aniso_max: 16,
                msaa_samples: 4,
                shadow_cascades: 4,
                clipmap_levels: 8,
                ray_tracing: true,
                plume_mode: PlumeMode::Volumetric,
                detail_strength: 0.65,
                detail_tiling: 12.0,
                detail_fade_start_m: 800.0,
                detail_fade_end_m: 3_500.0,
                surround_tex_size: 2048,
            },
        }
    }

    /// Sampler anisotropy clamped to what the device reports.
    pub fn aniso_for_device(&self, device_max: f32) -> f32 {
        (self.aniso_max as f32).min(device_max).max(1.0)
    }

    /// MSAA sample count clamped to what this slice uses (1 or 4).
    pub fn msaa_for_device(&self, supported_4x: bool) -> u32 {
        if self.msaa_samples >= 4 && supported_4x {
            4
        } else {
            1
        }
    }

    /// Relative path under assets/ for the site-local surround albedo.
    pub fn surround_albedo_rel(&self) -> &'static str {
        if self.surround_tex_size <= 1024 {
            "lunar/reiner-gamma/surround_albedo_1024.png"
        } else {
            "lunar/reiner-gamma/surround_albedo_2048.png"
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tier_settings_are_ordered() {
        let low = RenderSettings::from_tier(QualityTier::Low);
        let med = RenderSettings::from_tier(QualityTier::Medium);
        let high = RenderSettings::from_tier(QualityTier::High);
        assert!(low.aniso_max < med.aniso_max);
        assert!(med.aniso_max <= high.aniso_max);
        assert_eq!(low.plume_mode, PlumeMode::Mesh);
        assert_eq!(med.plume_mode, PlumeMode::Volumetric);
        assert!(high.ray_tracing);
        assert!(!med.ray_tracing);
        assert!(low.detail_strength < med.detail_strength);
        assert!(med.detail_strength < high.detail_strength);
        assert_eq!(low.surround_tex_size, 1024);
        assert_eq!(med.surround_tex_size, 2048);
        assert_eq!(high.surround_tex_size, 2048);
    }
}
