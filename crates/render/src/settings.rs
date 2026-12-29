//! Render-only settings derived from QualityTier.
//!
//! Physics / guidance / frames are never read from these values.

use crate::QualityTier;

/// Configurable toroidal streaming budget per PLAN.md §4 tiers (Low / Medium / High).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StreamingPreset {
    /// Toroidal ring grid size per level (e.g. 7 Low, 9 Medium, 15 High).
    pub ring_grid_size: i32,
    /// Maximum resident cube faces streamed concurrently (1–2 Low, 2–3 Medium, 3–6 High).
    pub max_resident_faces: usize,
    /// Maximum tile uploads per frame from background decode queue (6–8 Low, 12–16 Med, 32–64+ High).
    pub max_tile_uploads_per_frame: usize,
}

impl StreamingPreset {
    pub const fn from_tier(tier: QualityTier) -> Self {
        match tier {
            QualityTier::Low => Self {
                ring_grid_size: 7,
                max_resident_faces: 2,
                max_tile_uploads_per_frame: 8,
            },
            QualityTier::Medium => Self {
                ring_grid_size: 9,
                max_resident_faces: 3,
                max_tile_uploads_per_frame: 16,
            },
            QualityTier::High => Self {
                ring_grid_size: 13,
                max_resident_faces: 4,
                max_tile_uploads_per_frame: 32,
            },
            QualityTier::Ultra => Self {
                ring_grid_size: 15,
                max_resident_faces: 6,
                max_tile_uploads_per_frame: 64,
            },
        }
    }
}

/// Knobs that change with the graphics tier. All fields are render-only.
#[derive(Clone, Debug, PartialEq)]
pub struct RenderSettings {
    pub tier: QualityTier,
    /// Anisotropic filtering max. Low 4, Medium 8, High 16, Ultra 16.
    pub aniso_max: u8,
    /// Color MSAA sample count. Low 1, Medium 4, High 4, Ultra 4.
    pub msaa_samples: u32,
    /// Shadow cascade count (1 Low, 2 Med/High/Ultra).
    pub shadow_cascades: u32,
    /// Clipmap level budget.
    pub clipmap_levels: u32,
    /// Whether ray tracing extras are requested (Ultra only; optional).
    pub ray_tracing: bool,
    /// Plume path: mesh on Low, volumetric on Medium/High/Ultra.
    pub plume_mode: PlumeMode,
    /// Distance-faded detail-map strength on the NAC patch (0 = off).
    pub detail_strength: f32,
    /// Detail UV tiling across the NAC patch.
    pub detail_tiling: f32,
    /// Detail full-strength until this camera distance (metres).
    pub detail_fade_start_m: f32,
    /// Detail fully faded by this camera distance (metres).
    pub detail_fade_end_m: f32,
    /// Site-local surround albedo edge length in pixels (1024 Low / 2048 Med+High+Ultra).
    pub surround_tex_size: u32,
    /// Toroidal streaming tier preset.
    pub streaming: StreamingPreset,
    /// Default render resolution scale.
    pub default_render_scale: f32,
    /// Baked geological detail texture edge length (1024 Low/Med, 2048 High/Ultra).
    pub detail_tex_res: u32,
    /// Dyadic terrain collar mesh density multiplier.
    pub collar_density_scale: f32,
    /// Coarse Moon globe longitude segments (lat = lon / 2).
    pub globe_lon_segs: u32,
    /// Per-cascade shadow map resolution for 2-cascade CSM (< 300 m).
    pub shadow_res_csm: u32,
    /// High-altitude macro shadow map resolution.
    pub shadow_res_macro: u32,
    /// Radial march steps for GPU sparse DEM horizon map.
    pub horizon_steps: u32,
    /// Directional detail heightmap micro-shadow march steps.
    pub micro_shadow_steps: u32,
    /// Optical HDR bloom mip count (0 = disabled on Low).
    pub bloom_mips: u32,
    /// PRI/ejecta dust particle count multiplier.
    pub dust_particle_scale: f32,
    /// Surface pebble scatter cap.
    pub pebble_cap: usize,
    /// Earth limb atmosphere shell integration steps.
    pub earth_shell_steps: u32,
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
                detail_strength: 0.0,
                detail_tiling: 0.0,
                detail_fade_start_m: 400.0,
                detail_fade_end_m: 1_200.0,
                surround_tex_size: 1024,
                streaming: StreamingPreset::from_tier(QualityTier::Low),
                default_render_scale: 0.75,
                detail_tex_res: 1024,
                collar_density_scale: 0.75,
                globe_lon_segs: 360,
                shadow_res_csm: 1024,
                shadow_res_macro: 1024,
                horizon_steps: 12,
                micro_shadow_steps: 2,
                bloom_mips: 0,
                dust_particle_scale: 0.40,
                pebble_cap: 1500,
                earth_shell_steps: 4,
            },
            QualityTier::Medium => Self {
                tier,
                aniso_max: 8,
                msaa_samples: 4,
                shadow_cascades: 2,
                clipmap_levels: 6,
                ray_tracing: false,
                plume_mode: PlumeMode::Volumetric,
                detail_strength: 0.40,
                detail_tiling: 8.0,
                detail_fade_start_m: 600.0,
                detail_fade_end_m: 2_500.0,
                surround_tex_size: 2048,
                streaming: StreamingPreset::from_tier(QualityTier::Medium),
                default_render_scale: 1.00,
                detail_tex_res: 1024,
                collar_density_scale: 1.00,
                globe_lon_segs: 720,
                shadow_res_csm: 2048,
                shadow_res_macro: 2048,
                horizon_steps: 24,
                micro_shadow_steps: 4,
                bloom_mips: 4,
                dust_particle_scale: 0.75,
                pebble_cap: 3500,
                earth_shell_steps: 8,
            },
            QualityTier::High => Self {
                tier,
                aniso_max: 16,
                msaa_samples: 4,
                shadow_cascades: 2,
                clipmap_levels: 8,
                ray_tracing: false,
                plume_mode: PlumeMode::Volumetric,
                detail_strength: 0.65,
                detail_tiling: 12.0,
                detail_fade_start_m: 800.0,
                detail_fade_end_m: 3_500.0,
                surround_tex_size: 2048,
                streaming: StreamingPreset::from_tier(QualityTier::High),
                default_render_scale: 1.00,
                detail_tex_res: 2048,
                collar_density_scale: 1.20,
                globe_lon_segs: 1024,
                shadow_res_csm: 3072,
                shadow_res_macro: 4096,
                horizon_steps: 28,
                micro_shadow_steps: 6,
                bloom_mips: 5,
                dust_particle_scale: 1.00,
                pebble_cap: 5500,
                earth_shell_steps: 8,
            },
            QualityTier::Ultra => Self {
                tier,
                aniso_max: 16,
                msaa_samples: 4,
                shadow_cascades: 2,
                clipmap_levels: 9,
                ray_tracing: true,
                plume_mode: PlumeMode::Volumetric,
                detail_strength: 0.75,
                detail_tiling: 14.0,
                detail_fade_start_m: 1_000.0,
                detail_fade_end_m: 4_500.0,
                surround_tex_size: 2048,
                streaming: StreamingPreset::from_tier(QualityTier::Ultra),
                default_render_scale: 1.00,
                detail_tex_res: 2048,
                collar_density_scale: 1.35,
                globe_lon_segs: 1280,
                shadow_res_csm: 4096,
                shadow_res_macro: 4096,
                horizon_steps: 32,
                micro_shadow_steps: 6,
                bloom_mips: 5,
                dust_particle_scale: 1.00,
                pebble_cap: 8000,
                earth_shell_steps: 12,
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
        let ultra = RenderSettings::from_tier(QualityTier::Ultra);
        assert!(low.aniso_max < med.aniso_max);
        assert!(med.aniso_max < high.aniso_max);
        assert_eq!(high.aniso_max, ultra.aniso_max);
        assert_eq!(low.plume_mode, PlumeMode::Mesh);
        assert_eq!(med.plume_mode, PlumeMode::Volumetric);
        assert!(ultra.ray_tracing);
        assert!(!high.ray_tracing);
        assert!(low.detail_strength < med.detail_strength);
        assert!(med.detail_strength < high.detail_strength);
        assert!(high.detail_strength < ultra.detail_strength);
        assert!(low.detail_tex_res <= med.detail_tex_res);
        assert!(med.detail_tex_res < high.detail_tex_res);
        assert!(low.shadow_res_csm < med.shadow_res_csm);
        assert!(med.shadow_res_csm < high.shadow_res_csm);
        assert!(high.shadow_res_csm < ultra.shadow_res_csm);
        assert!(low.globe_lon_segs < med.globe_lon_segs);
        assert!(med.globe_lon_segs < high.globe_lon_segs);
        assert!(high.globe_lon_segs < ultra.globe_lon_segs);
        assert!(low.horizon_steps < med.horizon_steps);
        assert!(med.horizon_steps < high.horizon_steps);
        assert!(high.horizon_steps < ultra.horizon_steps);
        assert!(low.pebble_cap < med.pebble_cap);
        assert!(med.pebble_cap < high.pebble_cap);
        assert!(high.pebble_cap < ultra.pebble_cap);
        assert!(low.streaming.ring_grid_size < med.streaming.ring_grid_size);
        assert!(med.streaming.ring_grid_size < high.streaming.ring_grid_size);
        assert!(high.streaming.ring_grid_size < ultra.streaming.ring_grid_size);
        assert!(low.streaming.max_tile_uploads_per_frame < ultra.streaming.max_tile_uploads_per_frame);
    }
}
