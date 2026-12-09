//! Nova-C IM-3 render crate.
//!
//! Phase 0 scope: quality-tier contract only. No wgpu dependency yet.
//! Later: wgpu with DirectX 12 forced on Windows, camera-relative f32
//! transforms from an f64 Moon-centered simulation state, reversed-Z
//! `Depth32Float` depth (clear 0.0, compare GreaterEqual).
//! See `docs/settings-quality-tiers.md` and `config/settings.example.toml`.

/// Graphics quality tier. Affects **rendering only**.
///
/// Physics, guidance, coordinate frames and the lunar photometric law are
/// never gated on tier; physics must be bit-identical across tiers.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum QualityTier {
    /// Surface Laptop 7 (Qualcomm Adreno, Windows-on-ARM).
    Low,
    /// RTX 3060 laptop. Default.
    #[default]
    Medium,
    /// RTX 5080 desktop.
    High,
}

impl QualityTier {
    pub const ALL: [QualityTier; 3] = [QualityTier::Low, QualityTier::Medium, QualityTier::High];

    pub const fn as_str(self) -> &'static str {
        match self {
            QualityTier::Low => "low",
            QualityTier::Medium => "medium",
            QualityTier::High => "high",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "low" => Some(QualityTier::Low),
            "medium" => Some(QualityTier::Medium),
            "high" => Some(QualityTier::High),
            _ => None,
        }
    }

    /// Reference machine the tier is tuned for.
    pub const fn reference_hardware(self) -> &'static str {
        match self {
            QualityTier::Low => "Surface Laptop 7 (Snapdragon X, Adreno)",
            QualityTier::Medium => "RTX 3060 laptop",
            QualityTier::High => "RTX 5080 desktop",
        }
    }
}

/// How the tier is chosen at startup.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TierSelection {
    /// Detect from the GPU adapter (Phase 3). Falls back to Medium.
    #[default]
    Auto,
    /// Use the tier written in settings.
    Manual,
}

/// Graphics backend preference. Windows production backend is DX12.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum GraphicsBackend {
    #[default]
    Dx12,
    /// NVIDIA debugging only; never the default on Windows-on-ARM.
    VulkanDebugOnly,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_tier_is_medium() {
        assert_eq!(QualityTier::default(), QualityTier::Medium);
        assert_eq!(TierSelection::default(), TierSelection::Auto);
        assert_eq!(GraphicsBackend::default(), GraphicsBackend::Dx12);
    }

    #[test]
    fn tier_round_trips_through_strings() {
        for t in QualityTier::ALL {
            assert_eq!(QualityTier::parse(t.as_str()), Some(t));
        }
        assert_eq!(QualityTier::parse("ultra"), None);
    }
}
