//! Nova-C render crate.
//!
//! Phase 3: wgpu look-dev (DX12 on Windows, Vulkan elsewhere), camera-relative
//! f32 transforms, reversed-Z Depth32Float, Nova-C lander without the zip ground
//! node, NASA LROC NAC Reiner Gamma **heightfield** (2 m DTM) near-field plus a
//! whole-Moon sphere displaced by preferred LOLA (LDEM_64 when chunks exist) + WAC albedo,
//! black sky. Near-field NAC is Moon-centered on that sphere. Flat plane is development-only.
//!
//! Physics stays untouched. See docs/settings-quality-tiers.md.

mod camera;
mod earth;
pub mod earth_volumetrics;
mod gpu;
pub mod horizon_map;
pub mod pri_dust;
pub mod vfx;
pub mod geo_detail;
pub mod post_hdr;
pub mod sun;
mod lander;
mod lookdev;
mod descent_path;
mod telem_overlay;
mod mesh;
mod moon_globe;
pub mod nac_patch;
pub mod pak;
pub mod terrain_parity;
mod plume;
pub mod rocks;
mod settings;
mod stars;
mod terrain;
mod toroidal;

pub use camera::{look_at_camera_relative, perspective_reversed_z};
pub use gpu::{GpuContext, GpuInitError};
pub use lander::{apply_rigging_pose, load_craft_model, load_lander, DISCARDED_GROUND_NODE};
pub use lookdev::{
    compute_camera_view_proj, CompletedReadback, CrashRenderState, FrameStageTimings,
    LiveFrameResult, LiveSimLanderPose, lookdev_includes_nac_for_band, render_lookdev_frame,
    render_lookdev_png, LookdevCameraPose, LookdevError, LookdevFrame, LookdevRequest,
    LookdevRuntimeSettings, LookdevSession, LookdevView,
};
pub use descent_path::{recommended_bake_frames, sample_descent, sample_descent_at, DescentSite, DescentTelemetry};
pub use telem_overlay::{burn_pdi_telemetry, burn_telemetry, render_legacy_hud_box, render_pdi_hud_box};
pub use moon_globe::{
    assemble_ldem64, deshade_wac_global_albedo, load_moon_globe, load_moon_globe_with_lod,
    select_globe_lod, GlobalDemKind, GlobalLdem, GlobalLdem16, GlobeLod, GlobeLodBand,
    LocalDenseOpts, SphereMeshOptions, LDEM16_IMG_REL, LDEM64_MANIFEST_REL, MOON_RADIUS_M,
    NEAR_ALT_M, ORBITAL_ALT_M,
};
pub use rocks::{
    collider_rocks_in_bubble, generate_world_rocks, micro_relief_altitude_weight,
    DemRockHeightSource, RockHeightSource, WorldRock, COLLIDER_BUBBLE_RADIUS_M,
    COLLIDER_MIN_HEIGHT_M, ROCK_SCATTER_MAX_RADIUS_M,
};
pub use plume::{
    engine_glow_quads, engine_glow_quads_gimbaled, nested_mesh_plume, nested_mesh_plume_gimbaled,
    nova_c_rcs_mounts, rcs_mounts_from_craft, tvc_actuator_struts_mesh, vent_mounts_from_craft,
    volumetric_bounds_cone, volumetric_bounds_cone_gimbaled, BellThermalState, DynamicMount,
    NozzleAssumptions, RcsPulseState, RcsThrusterMount, TvcState, BELL_EXIT_MODEL,
    BELL_PIVOT_MODEL, TVC_MAX_DEFLECTION_DEG, TVC_MAX_DEFLECTION_RAD, TVC_MAX_SLEW_RAD_S,
};
pub use settings::{PlumeMode, RenderSettings, StreamingPreset};
pub use terrain::{
    load_nasa_reiner_heightfield, build_nac_albedo_matched_feathered, load_nasa_reiner_heightfield_moon_centered,
    load_nasa_reiner_plane_dev_fallback, HeightGrid, HeightMeta, HeightfieldMeshOptions,
    SeamSample, NASA_REINER_ALBEDO_REL, NASA_REINER_HEIGHT_META_REL, NASA_REINER_HEIGHT_PNG_REL,
    REINER_LAT_DEG, REINER_LON_EAST_DEG,
};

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
    /// High fidelity (RTX 3060+ / desktop GPU).
    High,
    /// Ultra fidelity (RTX 5080 / high-VRAM desktop GPU).
    Ultra,
}

impl QualityTier {
    pub const ALL: [QualityTier; 4] = [
        QualityTier::Low,
        QualityTier::Medium,
        QualityTier::High,
        QualityTier::Ultra,
    ];

    pub const fn as_str(self) -> &'static str {
        match self {
            QualityTier::Low => "low",
            QualityTier::Medium => "medium",
            QualityTier::High => "high",
            QualityTier::Ultra => "ultra",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "low" => Some(QualityTier::Low),
            "medium" => Some(QualityTier::Medium),
            "high" => Some(QualityTier::High),
            "ultra" => Some(QualityTier::Ultra),
            _ => None,
        }
    }

    /// Reference machine the tier is tuned for.
    pub const fn reference_hardware(self) -> &'static str {
        match self {
            QualityTier::Low => "Surface Laptop 7 (Snapdragon X, Adreno)",
            QualityTier::Medium => "RTX 3060 laptop",
            QualityTier::High => "RTX 3060–4080 desktop / laptop",
            QualityTier::Ultra => "RTX 5080 desktop",
        }
    }
}

/// How the tier is chosen at startup.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TierSelection {
    /// Detect from the GPU adapter. Falls back to Medium (Low for software adapters).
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
    /// Also used for Vulkan look-dev on this Linux box (lavapipe).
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
        assert_eq!(QualityTier::parse("ultra"), Some(QualityTier::Ultra));
        assert_eq!(QualityTier::parse("invalid"), None);
    }

    #[test]
    fn lookdev_orbital_smoke_or_skip_without_adapter() {
        let assets = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets");
        let out = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/lookdev_orbital_test_frame.png");
        let req = LookdevRequest {
            assets_root: &assets,
            out_png: Some(&out),
            width: 640,
            height: 360,
            backend: GraphicsBackend::Dx12,
            tier_selection: TierSelection::Manual,
            manual_tier: QualityTier::Low,
            terrain_stride: 4,
            view: LookdevView::Orbital,
        camera_override: None,
            live_sim_pose: None,
        };
        match render_lookdev_png(req) {
            Ok(_) => {
                assert!(out.is_file());
                assert!(std::fs::metadata(&out).unwrap().len() > 1000);
            }
            Err(e) if e.is_no_adapter() => eprintln!("orbital lookdev skipped: {e}"),
            Err(e) => panic!("orbital lookdev failed: {e}"),
        }
    }

    #[test]
    fn lookdev_offscreen_smoke_or_skip_without_adapter() {
        let assets = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets");
        let out = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/lookdev_test_frame.png");
        let req = LookdevRequest {
            assets_root: &assets,
            out_png: Some(&out),
            width: 640,
            height: 360,
            backend: GraphicsBackend::Dx12, // resolves to Vulkan off Windows
            tier_selection: TierSelection::Manual,
            manual_tier: QualityTier::Low,
            // Stride 4 => 8 m posts over the full 4 km extent (still true-scale patch).
            terrain_stride: 4,
            view: LookdevView::NearField,
        camera_override: None,
            live_sim_pose: None,
        };
        match render_lookdev_png(req) {
            Ok(settings) => {
                assert_eq!(settings.tier, QualityTier::Low);
                assert!(out.is_file(), "expected PNG at {out:?}");
                let bytes = std::fs::metadata(&out).unwrap().len();
                assert!(bytes > 1000, "PNG too small: {bytes}");
            }
            Err(e) if e.is_no_adapter() => {
                eprintln!("lookdev skipped (no adapter): {e}");
            }
            Err(e) => panic!("lookdev failed: {e}"),
        }
    }
}
