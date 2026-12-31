//! Offscreen look-dev frame: black lunar sky + real BSC5 stars, one sun, NASA ground, Nova-C lander.

use std::path::Path;

use bytemuck::{Pod, Zeroable};
use glam::{DVec3, Mat4, Vec3};
use image::RgbaImage;
use wgpu::util::DeviceExt;

use crate::camera::{
    look_at_camera_relative, perspective_reversed_z, translate_positions_camera_relative,
};
use crate::gpu::{GpuContext, GpuInitError};
use crate::lander::{self, LanderLoadError};
use crate::mesh::{GpuMesh, Vertex};
use crate::plume;
use crate::settings::{PlumeMode, RenderSettings};
use crate::moon_globe::{self, GlobeLodBand, MoonGlobeError, SphereMeshOptions, MOON_RADIUS_M};
use crate::terrain::{self, HeightfieldMeshOptions, TerrainError};
use crate::{GraphicsBackend, QualityTier, TierSelection};

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct FrameUniforms {
    view_proj: [[f32; 4]; 4],
    sun_dir_world: [f32; 3],
    /// 1 = Descent mid-alt NAC normal soften toward radial; 0 = full DEM normals.
    nac_normal_soften: f32,
    camera_pos_world_f32: [f32; 3],
    /// 1 = wireframe / LOD-density diagnostic overlay (NOVA_DIAG_WIREFRAME=1).
    diag_wireframe: f32,
    ambient: f32,
    exposure: f32,
    shadow_enabled: f32,
    shadow_bias: f32,
    light_view_proj: [[f32; 4]; 4],
    /// >0: normal_tex is a site-local SLDEM height atlas (R16Float metres; degrees half-extent).
    local_n_half_deg: f32,
    local_n_center_lat: f32,
    local_n_center_lon: f32,
    _pad_local_n: f32,
    light_view_proj_c1: [[f32; 4]; 4],
    csm_vfx_flags: [f32; 4],
    vfx_origin_cam: [f32; 4],
    pri_glow_params: [f32; 4],
    global_detail_origin: [f32; 4],
    global_detail_du: [f32; 4],
    global_detail_dv: [f32; 4],
    lander_origin_cam: [f32; 4],
    lander_body_up: [f32; 4],
    rock_anchor_cam: [f32; 4],
    /// Per-(level, face_slot) 64-bit toroidal slot residency masks lo/hi (9 levels x [h0, h1, a0, a1]).
    tor_residency: [[u32; 4]; 9],
    tor_residency_hi: [[u32; 4]; 9],
    /// Velocity-led toroidal cache focus point (xyz = world pos, w = 1.0 when active; else camera).
    tor_focus_world_f32: [f32; 4],
    /// Phase 8 dynamic impact crater (all zero when intact / llo parity).
    crash_crater_center_cam: [f32; 4],
    crash_crater_params: [f32; 4],
    crash_crater_dir: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct MaterialUniforms {
    /// 0 = lunar underlay, 1 = NAC/surround relit, 2 = lander PBR, 3 = plume, 4 = bell glow
    lighting_mode: f32,
    detail_strength: f32,
    detail_tiling: f32,
    detail_fade_start_m: f32,
    detail_fade_end_m: f32,
    /// >0: detail tex is site-local RGBA surround (world east/north sample).
    surround_half_extent_m: f32,
    site_lat_deg: f32,
    site_lon_east_deg: f32,
    /// Plume throttle 0..1 (look-dev; VR900 deep-throttle band is 0.40..1.00).
    plume_throttle: f32,
    /// Plume visible length (m), from nozzle assumptions.
    plume_length_m: f32,
    /// Nozzle exit radius (m).
    plume_exit_radius_m: f32,
    /// tan(theta), theta = Prandtl-Meyer vacuum boundary angle.
    plume_tan_theta: f32,
    /// Camera-relative plume origin (nozzle), world axes.
    plume_origin_cam: [f32; 3],
    /// 1 = volumetric raymarch, 0 = nested mesh shells.
    plume_volumetric: f32,
    /// Camera-relative unit exhaust direction (local -up), world axes.
    plume_axis_cam: [f32; 3],
    _plume_pad: f32,
    mesh_origin_cam: [f32; 4],
    /// 24-ring 1D axial nozzle outer-wall temperatures (K), packed as 6x vec4. All zero on non-bell draws.
    nozzle_temps: [[f32; 4]; 6],
    /// 24-ring 1D axial nozzle inner-liner temperatures (K), packed as 6x vec4.
    nozzle_inner_temps: [[f32; 4]; 6],
    /// 24-ring persistent peak achieved wall temperatures (K) for metallic heat-tint oxidation.
    nozzle_peaks: [[f32; 4]; 6],
}

impl MaterialUniforms {
    fn underlay(settings: &RenderSettings) -> Self {
        Self {
            lighting_mode: 0.0,
            detail_strength: 0.0,
            detail_tiling: 0.0,
            detail_fade_start_m: settings.detail_fade_start_m,
            detail_fade_end_m: settings.detail_fade_end_m,
            surround_half_extent_m: 0.0,
            site_lat_deg: terrain::REINER_LAT_DEG as f32,
            site_lon_east_deg: terrain::REINER_LON_EAST_DEG as f32,
            plume_throttle: 0.0,
            plume_length_m: 0.0,
            plume_exit_radius_m: 0.0,
            plume_tan_theta: 0.0,
            plume_origin_cam: [0.0; 3],
            plume_volumetric: 0.0,
            plume_axis_cam: [0.0, -1.0, 0.0],
            _plume_pad: 0.0,
            mesh_origin_cam: [0.0; 4],
            nozzle_temps: [[0.0; 4]; 6],
            nozzle_inner_temps: [[0.0; 4]; 6],
            nozzle_peaks: [[0.0; 4]; 6],
        }
    }

    fn underlay_with_surround(settings: &RenderSettings, half_extent_m: f32) -> Self {
        Self {
            // Relit with lunar photometric law (mode 1). Surround albedo still samples
            // the site-local mosaic; lighting comes from the scene sun + DEM normals.
            lighting_mode: 1.0,
            detail_strength: 0.0,
            detail_tiling: 0.0,
            detail_fade_start_m: settings.detail_fade_start_m,
            detail_fade_end_m: settings.detail_fade_end_m,
            surround_half_extent_m: half_extent_m,
            site_lat_deg: terrain::REINER_LAT_DEG as f32,
            site_lon_east_deg: terrain::REINER_LON_EAST_DEG as f32,
            plume_throttle: 0.0,
            plume_length_m: 0.0,
            plume_exit_radius_m: 0.0,
            plume_tan_theta: 0.0,
            plume_origin_cam: [0.0; 3],
            plume_volumetric: 0.0,
            plume_axis_cam: [0.0, -1.0, 0.0],
            _plume_pad: 0.0,
            mesh_origin_cam: [0.0; 4],
            nozzle_temps: [[0.0; 4]; 6],
            nozzle_inner_temps: [[0.0; 4]; 6],
            nozzle_peaks: [[0.0; 4]; 6],
        }
    }

    fn nac_prelit(settings: &RenderSettings) -> Self {
        // Name is historical: mode 1 relights de-lit NAC with the lunar photometric law.
        Self {
            lighting_mode: 1.0,
            detail_strength: settings.detail_strength,
            detail_tiling: settings.detail_tiling,
            detail_fade_start_m: settings.detail_fade_start_m,
            detail_fade_end_m: settings.detail_fade_end_m,
            surround_half_extent_m: 0.0,
            site_lat_deg: terrain::REINER_LAT_DEG as f32,
            site_lon_east_deg: terrain::REINER_LON_EAST_DEG as f32,
            plume_throttle: 0.0,
            plume_length_m: 0.0,
            plume_exit_radius_m: 0.0,
            plume_tan_theta: 0.0,
            plume_origin_cam: [0.0; 3],
            plume_volumetric: 0.0,
            plume_axis_cam: [0.0, -1.0, 0.0],
            _plume_pad: 0.0,
            mesh_origin_cam: [0.0; 4],
            nozzle_temps: [[0.0; 4]; 6],
            nozzle_inner_temps: [[0.0; 4]; 6],
            nozzle_peaks: [[0.0; 4]; 6],
        }
    }

    fn lander() -> Self {
        Self {
            lighting_mode: 2.0,
            detail_strength: 0.0,
            detail_tiling: 0.0,
            detail_fade_start_m: 1.0,
            detail_fade_end_m: 2.0,
            surround_half_extent_m: 0.0,
            site_lat_deg: 0.0,
            site_lon_east_deg: 0.0,
            plume_throttle: 0.0,
            plume_length_m: 0.0,
            plume_exit_radius_m: 0.0,
            plume_tan_theta: 0.0,
            plume_origin_cam: [0.0; 3],
            plume_volumetric: 0.0,
            plume_axis_cam: [0.0, -1.0, 0.0],
            _plume_pad: 0.0,
            mesh_origin_cam: [0.0; 4],
            nozzle_temps: [[0.0; 4]; 6],
            nozzle_inner_temps: [[0.0; 4]; 6],
            nozzle_peaks: [[0.0; 4]; 6],
        }
    }

    fn plume() -> Self {
        Self {
            lighting_mode: 3.0,
            detail_strength: 0.0,
            detail_tiling: 0.0,
            detail_fade_start_m: 1.0,
            detail_fade_end_m: 2.0,
            surround_half_extent_m: 0.0,
            site_lat_deg: 0.0,
            site_lon_east_deg: 0.0,
            plume_throttle: 0.0,
            plume_length_m: 0.0,
            plume_exit_radius_m: 0.0,
            plume_tan_theta: 0.0,
            plume_origin_cam: [0.0; 3],
            plume_volumetric: 0.0,
            plume_axis_cam: [0.0, -1.0, 0.0],
            _plume_pad: 0.0,
            mesh_origin_cam: [0.0; 4],
            nozzle_temps: [[0.0; 4]; 6],
            nozzle_inner_temps: [[0.0; 4]; 6],
            nozzle_peaks: [[0.0; 4]; 6],
        }
    }
}

#[derive(Debug)]
pub enum LookdevError {
    Gpu(GpuInitError),
    Lander(LanderLoadError),
    Terrain(TerrainError),
    Globe(MoonGlobeError),
    Image(String),
    Io(String),
}

impl std::fmt::Display for LookdevError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Gpu(e) => write!(f, "{e}"),
            Self::Lander(e) => write!(f, "{e}"),
            Self::Terrain(e) => write!(f, "{e}"),
            Self::Globe(e) => write!(f, "{e}"),
            Self::Image(s) | Self::Io(s) => write!(f, "{s}"),
        }
    }
}

impl std::error::Error for LookdevError {}

impl LookdevError {
    pub fn is_no_adapter(&self) -> bool {
        matches!(self, Self::Gpu(GpuInitError::NoAdapter(_)))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LookdevView {
    /// Mid-altitude Reiner (~12 km): Moon-centered NAC 2 m + coarse globe + local collar.
    NearField,
    /// Mid-altitude (~12 km) verification view with 15° low-elevation sun for hard-shadow / micro-relief checks.
    NearFieldLowSun,
    /// Step 8c: 0°-roll upright ~12 km diagnostic view (horizon horizontal, 10° cross-lit sun) so crater shadows read without hollow-face illusion.
    NearFieldLowSunUpright,
    /// Judgment-only low lunar orbit (~100 km) over Reiner, oblique. Not the accepted globe.
    LowLunarOrbit,
    /// Step 8: 100 km orbital/limb view at 10 deg grazing sun to exercise L4-L7 horizon self-shadowing.
    LowSunLimb,
    /// Close approach below High Gate (~2.5 km): NAC 2 m relief fills more of the frame.
    CloseField,
    /// Tight pad view (~35 m from lander) to verify mesh vacuum plume + lander shading.
    /// Does **not** replace accepted surface look-dev frames.
    LanderPad,
    /// Cross-lit pad verification view: same camera/framing as LanderPad, sun at 15° elev / 90° azimuth.
    LanderPadCrosslit,
    /// Low-angle cross-lit boulder cluster view matching docs/refs/gold_boulder_surface.png.
    BoulderField,
    /// Step 9: < 30 m AGL powered descent VFX view (10 m HAT, 65% throttle, blast scour + dust sheet).
    DescentVfx,
    /// Step 9b: ~10 m AGL active thrust PRI view (expanding vacuum plume + glow pool + grazing dust veil + streaks).
    DescentPri10m,
    /// Step 9b: ~2 m AGL heavy radial PRI blowout view (dense forward-scattered veil + upward bounce + irregular scour).
    DescentPri2m,
    /// Step 9c: Post-touchdown engine cutoff sanity view (throttle=0, t_cutoff=2.5s -> clear sky/ground, scour+footpads only).
    DescentPriCutoff,
    /// Low-angle close-up under all 4 footpads at rest to verify >= 0 mm terrain contact clearance.
    FootpadCloseup,
    /// Whole Moon displaced by preferred LOLA (LDEM_64 when chunks exist).
    Orbital,
    /// Look-dev camera beside the Moon aimed between the limb and Earth, so the
    /// lunar limb and the ephemeris Earth share the frame. Sun is the ephemeris sun.
    EarthLimb,
}

/// t157: the Reiner Gamma NAC 2 m patch is no longer drawn in any band. The
/// continuous global SLDEM clipmap / globe underneath is the lunar surface.

fn lookdev_verbose() -> bool {
    matches!(
        std::env::var("NOVA_LOOKDEV_VERBOSE").as_deref(),
        Ok("1") | Ok("true") | Ok("TRUE")
    )
}

fn lookdev_profile() -> bool {
    matches!(
        std::env::var("NOVA_LOOKDEV_PROFILE").as_deref(),
        Ok("1") | Ok("true") | Ok("TRUE")
    )
}

/// Height-above-terrain (AGL) from camera radius and local ground height (m).
/// Do NOT use `eye.length() - MOON_RADIUS_M` alone: mare sites sit ~1–2 km below the
/// mean sphere, which clamps radial altitude to 0 and wrongly forces Touchdown collar.
fn camera_agl_m(eye: DVec3, ground_h_m: f64) -> f64 {
    (eye.length() - (MOON_RADIUS_M + ground_h_m)).max(0.0)
}

fn exclude_rocks_near_lander(
    rocks: Vec<crate::rocks::WorldRock>,
    live: Option<&LiveSimLanderPose>,
) -> Vec<crate::rocks::WorldRock> {
    let Some(sp) = live else { return rocks };
    let lo = DVec3::from_array(sp.lander_origin_mci);
    let up_l = lo.normalize();
    rocks
        .into_iter()
        .filter(|r| {
            let d = r.world_pos - lo;
            (d - up_l * d.dot(up_l)).length() >= 3.0
        })
        .collect()
}

pub fn lookdev_includes_nac_for_band(_band: GlobeLodBand) -> bool {
    false
}

/// Look-dev site (lat, lon_east) in degrees. Default Reiner Gamma.
/// t157: NOVA_LOOKDEV_SITE="lat,lon_east" aims the camera and the SLDEM clipmap
/// at another site (e.g. Copernicus "9.62,339.92").
pub(crate) fn lookdev_site_deg() -> (f64, f64) {
    if let Ok(v) = std::env::var("NOVA_LOOKDEV_SITE") {
        let parts: Vec<&str> = v.split(',').map(str::trim).collect();
        if parts.len() == 2 {
            if let (Ok(lat), Ok(lon)) = (parts[0].parse::<f64>(), parts[1].parse::<f64>()) {
                if lat.abs() <= 89.0 {
                    eprintln!("lookdev site override: lat={lat} lon_east={lon} (NOVA_LOOKDEV_SITE)");
                    return (lat, lon.rem_euclid(360.0));
                }
            }
        }
        eprintln!("ignoring NOVA_LOOKDEV_SITE={v:?}; expected \"lat,lon_east\"");
    }
    (terrain::REINER_LAT_DEG, terrain::REINER_LON_EAST_DEG)
}

/// Optional world-space camera override for continuous descent replay.
/// When set, replaces the view's baked eye/target/near/fovy (and optionally sun/ambient/exposure).
#[derive(Clone, Copy, Debug)]
pub struct LookdevCameraPose {
    pub eye: glam::DVec3,
    pub target: glam::DVec3,
    /// Optional explicit world-space camera up vector (e.g. local lunar radial-up so the horizon stays horizontal).
    pub up: Option<glam::DVec3>,
    pub z_near: f32,
    pub fovy_deg: f32,
    pub sun_dir: Option<glam::Vec3>,
    pub ambient: Option<f32>,
    pub exposure: Option<f32>,
}

/// Exact camera-relative `view_proj` (`proj * view`) and `eye_mci` matching `LookdevSession::render_frame`.
/// Used by UI 3D component picking and the `Hardpoints & Gizmos` overlay for 1:1 pixel registration.
pub fn compute_camera_view_proj(
    pose: LookdevCameraPose,
    width: u32,
    height: u32,
) -> ([[f32; 4]; 4], [f64; 3]) {
    let cam_up = pose.up.map(|u| u.normalize()).unwrap_or(DVec3::Y);
    let (view, eye_out) = look_at_camera_relative(pose.eye, pose.target, cam_up);
    let aspect = width.max(1) as f32 / height.max(1) as f32;
    let proj = perspective_reversed_z(pose.fovy_deg.to_radians(), aspect, pose.z_near);
    let view_proj = proj * view;
    (view_proj.to_cols_array_2d(), [eye_out.x, eye_out.y, eye_out.z])
}

/// Live 6-DOF lander state from `sim::pdi_sim::PdiDescentSim`.
#[derive(Clone, Debug)]
pub struct LiveSimLanderPose {
    /// Moon-centered footpad-sole origin in meters.
    pub lander_origin_mci: [f64; 3],
    /// Lander mesh +X (local body east / right) unit vector in MCI.
    pub body_east_mci: [f64; 3],
    /// Lander mesh +Z (local body north / forward) unit vector in MCI.
    pub body_north_mci: [f64; 3],
    /// Lander mesh +Y (local body thrust/up axis) unit vector in MCI.
    pub body_up_mci: [f64; 3],
    /// Live height above terrain (m) from sim::terrain_eval.
    pub hat_m: f64,
    /// Live main engine throttle [0, 1].
    pub throttle: f32,
    /// Accumulated dynamic plume scour [0, 1].
    pub scour_accum: f32,
    /// Footpad regolith imprint [0, 1].
    pub footpad_imprint: f32,
    /// Local ground radius under lander (MOON_RADIUS_M + ground_h_m).
    pub ground_r_m: f64,
    /// Time since MECO (s), 0 while thrusting.
    pub time_since_cutoff_s: f32,
    /// Total footpad contact load (N).
    pub pad_contact_load_n: f32,
    /// TVC pitch gimbal angle (rad, about model +X).
    pub tvc_pitch_rad: f32,
    /// TVC yaw gimbal angle (rad, about model +Z).
    pub tvc_yaw_rad: f32,
    /// Radiative inner-bell thermal glow in [0, 1] (heats with thrust, cools post-CUTOFF).
    pub bell_heat: f32,
    /// Active 16-bit RCS thruster firing mask (Nova-C 4-quad layout).
    pub rcs_mask: u16,
    /// Simulation clock (s) for ballistic PSI advection & subtle chamber flicker.
    pub sim_time_s: f32,
    /// Active cryogenic PRV boiloff vent wisp intensity [0, 1].
    pub prv_vent_intensity: f32,
    /// EPS bus power multiplier [0, 1] (dims exterior status beacon during brownout/blackout).
    pub bus_power_level: f32,
    /// Whether the exterior status beacon is enabled (false in parity/legacy shots).
    pub beacon_enabled: bool,
    /// IM-1 ROLSES payload enabled (procedural housing + booms).
    pub rolses_enabled: bool,
    /// ROLSES boom deploy fraction 0..1 (post-landing).
    pub rolses_deploy_frac: f32,
}

pub struct LookdevRequest<'a> {
    pub assets_root: &'a Path,
    /// When Some, write the PNG. When None, only return RGBA via render_lookdev_frame.
    pub out_png: Option<&'a Path>,
    pub width: u32,
    pub height: u32,
    pub backend: GraphicsBackend,
    pub tier_selection: TierSelection,
    pub manual_tier: QualityTier,
    /// Heightfield post stride. 1 = full 2 m NAC grid; tests may use 4–8.
    pub terrain_stride: u32,
    pub view: LookdevView,
    /// Continuous descent / animation camera. None keeps the view baked camera.
    pub camera_override: Option<LookdevCameraPose>,
    /// Optional live 6-DOF simulation lander pose, throttle, and VFX state.
    pub live_sim_pose: Option<LiveSimLanderPose>,
}

/// Offscreen look-dev frame result (RGBA8 + adapter metadata).
pub struct LookdevFrame {
    pub rgba: Vec<u8>,
    pub width: u32,
    pub height: u32,
    pub settings: RenderSettings,
    pub adapter_name: String,
    pub backend_name: String,
}

/// Runtime render settings applied live by `LookdevSession` (wired from UI Settings / CLI flags).
#[derive(Clone, Copy, Debug)]
pub struct LookdevRuntimeSettings {
    pub fx_shadows: bool,
    pub fx_bloom: bool,
    pub fx_psi_dust: bool,
    pub auto_ev: bool,
    pub ev_trim: f32,
    pub terrain_lod_scale: f32,
    pub epoch_jd_utc: Option<f64>,
    pub sun_glare_strength: f32,
    /// When true, Auto-EV adapts immediately in 1 frame (ideal for single-shot lookdev captures).
    pub instant_ev: bool,
}

impl Default for LookdevRuntimeSettings {
    fn default() -> Self {
        Self {
            fx_shadows: true,
            fx_bloom: true,
            fx_psi_dust: true,
            auto_ev: true,
            ev_trim: 0.0,
            terrain_lod_scale: 1.0,
            epoch_jd_utc: None,
            sun_glare_strength: 1.0,
            instant_ev: false,
        }
    }
}



#[derive(Clone, Copy, PartialEq, Eq)]
enum DrawRole {
    /// Globe / local collar. Stencil-tested so opaque NAC coverage hides it.
    Underlay,
    /// Moon-centered NAC 2 m mesh (color pass and stencil coverage prepass).
    Nac,
    /// Lander and anything else that should ignore the NAC stencil.
    Other,
    /// Translucent mesh vacuum plume: blended, depth-tested, no depth write.
    Plume,
}

struct DrawItem {
    mesh: GpuMesh,
    bind_group: wgpu::BindGroup,
    role: DrawRole,
}

fn load_rgba8(path: &Path) -> Result<(u32, u32, Vec<u8>), LookdevError> {
    let img = image::open(path)
        .map_err(|e| LookdevError::Image(format!("open {path:?}: {e}")))?
        .to_rgba8();
    let (w, h) = img.dimensions();
    Ok((w, h, img.into_raw()))
}

fn upload_rgba_texture(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    width: u32,
    height: u32,
    pixels: &[u8],
    label: &str,
) -> Result<wgpu::TextureView, LookdevError> {
    if pixels.len() != (width * height * 4) as usize {
        return Err(LookdevError::Image(format!(
            "rgba size mismatch for {label}: got {} want {}",
            pixels.len(),
            width * height * 4
        )));
    }
    let size = wgpu::Extent3d {
        width,
        height,
        depth_or_array_layers: 1,
    };
    let texture = device.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size,
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8UnormSrgb,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    queue.write_texture(
        wgpu::TexelCopyTextureInfo {
            texture: &texture,
            mip_level: 0,
            origin: wgpu::Origin3d::ZERO,
            aspect: wgpu::TextureAspect::All,
        },
        pixels,
        wgpu::TexelCopyBufferLayout {
            offset: 0,
            bytes_per_row: Some(4 * width),
            rows_per_image: Some(height),
        },
        size,
    );
    Ok(texture.create_view(&wgpu::TextureViewDescriptor::default()))
}

/// Data maps (metallic / roughness / OpenGL normals) must stay linear.
fn upload_rgba_texture_linear(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    width: u32,
    height: u32,
    pixels: &[u8],
    label: &str,
) -> Result<wgpu::TextureView, LookdevError> {
    if pixels.len() != (width * height * 4) as usize {
        return Err(LookdevError::Image(format!(
            "rgba size mismatch for {label}: got {} want {}",
            pixels.len(),
            width * height * 4
        )));
    }
    let size = wgpu::Extent3d {
        width,
        height,
        depth_or_array_layers: 1,
    };
    let texture = device.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size,
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8Unorm,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    queue.write_texture(
        wgpu::TexelCopyTextureInfo {
            texture: &texture,
            mip_level: 0,
            origin: wgpu::Origin3d::ZERO,
            aspect: wgpu::TextureAspect::All,
        },
        pixels,
        wgpu::TexelCopyBufferLayout {
            offset: 0,
            bytes_per_row: Some(4 * width),
            rows_per_image: Some(height),
        },
        size,
    );
    Ok(texture.create_view(&wgpu::TextureViewDescriptor::default()))
}

/// IEEE754 binary16 bits for height uploads (no extra crate).
fn f32_to_f16_bits(v: f32) -> u16 {
    let bits = v.to_bits();
    let sign = ((bits >> 16) & 0x8000) as u16;
    let mut exp = (((bits >> 23) & 0xff) as i32) - 127 + 15;
    let mant = bits & 0x7f_ffff;
    if exp <= 0 {
        if exp < -10 {
            return sign;
        }
        let mant = (mant | 0x800000) >> (1 - exp);
        let half = (mant >> 13) + if (mant & 0x1fff) != 0 { 1 } else { 0 };
        return sign | half as u16;
    }
    if exp >= 0x1f {
        return sign | 0x7c00;
    }
    let half_mant = (mant >> 13) + if (mant & 0x1fff) != 0 { 1 } else { 0 };
    if half_mant > 0x3ff {
        exp += 1;
        if exp >= 0x1f {
            return sign | 0x7c00;
        }
        return sign | ((exp as u16) << 10);
    }
    sign | ((exp as u16) << 10) | (half_mant as u16)
}

/// Site-local SLDEM height atlas as filterable R16Float (metres).
fn upload_r16float_heights(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    width: u32,
    height: u32,
    heights_m: &[f32],
    label: &str,
) -> Result<wgpu::TextureView, LookdevError> {
    if heights_m.len() != (width * height) as usize {
        return Err(LookdevError::Image(format!(
            "r16 height size mismatch for {label}: got {} want {}",
            heights_m.len(),
            width * height
        )));
    }
    let mut bytes = vec![0u8; heights_m.len() * 2];
    for (i, &h) in heights_m.iter().enumerate() {
        let bits = f32_to_f16_bits(h);
        bytes[i * 2] = (bits & 0xff) as u8;
        bytes[i * 2 + 1] = (bits >> 8) as u8;
    }
    let size = wgpu::Extent3d {
        width,
        height,
        depth_or_array_layers: 1,
    };
    let texture = device.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size,
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::R16Float,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    queue.write_texture(
        wgpu::TexelCopyTextureInfo {
            texture: &texture,
            mip_level: 0,
            origin: wgpu::Origin3d::ZERO,
            aspect: wgpu::TextureAspect::All,
        },
        &bytes,
        wgpu::TexelCopyBufferLayout {
            offset: 0,
            bytes_per_row: Some(2 * width),
            rows_per_image: Some(height),
        },
        size,
    );
    Ok(texture.create_view(&wgpu::TextureViewDescriptor::default()))
}



/// Load a site-centered height atlas assembled from R16Unorm clipmap tiles
/// (assemble_height_atlas_from_tiles.py -> .f32 + .json). Heights are metres.
fn clipmap_albedo_atlas_path() -> Option<std::path::PathBuf> {
    let prefix = std::env::var("NOVA_ALBEDO_TILE_ATLAS")
        .unwrap_or_else(|_| "assets/clipmap_albedo_atlas".into());
    let png = std::path::PathBuf::from(format!("{prefix}.png"));
    if png.is_file() {
        Some(png)
    } else {
        None
    }
}

fn load_height_tile_atlas_view(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
) -> Option<(wgpu::TextureView, f32, f32, f32)> {
    let prefix = std::env::var("NOVA_HEIGHT_TILE_ATLAS")
        .unwrap_or_else(|_| "assets/clipmap_height_atlas".into());
    let f32_path = std::path::PathBuf::from(format!("{prefix}.f32"));
    let json_path = std::path::PathBuf::from(format!("{prefix}.json"));
    if !f32_path.is_file() || !json_path.is_file() {
        eprintln!("height-tile atlas missing at {prefix}.f32");
        return None;
    }
    let meta_txt = std::fs::read_to_string(&json_path).ok()?;
    let find_num = |key: &str| -> Option<f64> {
        let marker = format!("\"{}\":", key);
        let rest = meta_txt.split(&marker).nth(1)?;
        let token = rest.split(',').next()?.split('}').next()?.trim();
        token.parse::<f64>().ok()
    };
    let size = find_num("size")? as u32;
    let half = find_num("half_deg")? as f32;
    let lat0 = find_num("lat0")? as f32;
    let lon0 = find_num("lon0")? as f32;
    let bytes = std::fs::read(&f32_path).ok()?;
    let want = (size as usize) * (size as usize) * 4;
    if bytes.len() != want {
        eprintln!("height-tile atlas size mismatch: file {} want {want} (size={size})", bytes.len());
        return None;
    }
    let mut heights = vec![0.0f32; (size * size) as usize];
    for (i, chunk) in bytes.chunks_exact(4).enumerate() {
        heights[i] = f32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
    }
    let view = upload_r16float_heights(device, queue, size, size, &heights, "height_tile_atlas").ok()?;
    eprintln!(
        "height-tile atlas bound {size}x{size} half_deg={half} center=({lat0},{lon0}) from {prefix} (bicubic slopes)"
    );
    Some((view, half, lat0, lon0))
}


fn make_material_bind_group(
    device: &wgpu::Device,
    _queue: &wgpu::Queue,
    layout: &wgpu::BindGroupLayout,
    sampler: &wgpu::Sampler,
    albedo_view: &wgpu::TextureView,
    detail_view: &wgpu::TextureView,
    metallic_view: &wgpu::TextureView,
    roughness_view: &wgpu::TextureView,
    normal_view: &wgpu::TextureView,
    material: MaterialUniforms,
    label: &str,
) -> wgpu::BindGroup {
    let mat_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some(&format!("{label}-mat")),
        contents: bytemuck::bytes_of(&material),
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
    });
    device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some(label),
        layout,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::TextureView(albedo_view),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: wgpu::BindingResource::Sampler(sampler),
            },
            wgpu::BindGroupEntry {
                binding: 2,
                resource: mat_buf.as_entire_binding(),
            },
            wgpu::BindGroupEntry {
                binding: 3,
                resource: wgpu::BindingResource::TextureView(detail_view),
            },
            wgpu::BindGroupEntry {
                binding: 4,
                resource: wgpu::BindingResource::TextureView(metallic_view),
            },
            wgpu::BindGroupEntry {
                binding: 5,
                resource: wgpu::BindingResource::TextureView(roughness_view),
            },
            wgpu::BindGroupEntry {
                binding: 6,
                resource: wgpu::BindingResource::TextureView(normal_view),
            },
        ],
    })
}

fn make_albedo_bind_group(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    layout: &wgpu::BindGroupLayout,
    sampler: &wgpu::Sampler,
    path: &Path,
    detail_view: &wgpu::TextureView,
    metallic_view: &wgpu::TextureView,
    roughness_view: &wgpu::TextureView,
    normal_view: &wgpu::TextureView,
    material: MaterialUniforms,
    label: &str,
) -> Result<wgpu::BindGroup, LookdevError> {
    let (w, h, pixels) = load_rgba8(path)?;
    let view = upload_rgba_texture(device, queue, w, h, &pixels, label)?;
    Ok(make_material_bind_group(
        device,
        queue,
        layout,
        sampler,
        &view,
        detail_view,
        metallic_view,
        roughness_view,
        normal_view,
        material,
        label,
    ))
}

fn make_albedo_bind_group_rgba(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    layout: &wgpu::BindGroupLayout,
    sampler: &wgpu::Sampler,
    width: u32,
    height: u32,
    pixels: &[u8],
    detail_view: &wgpu::TextureView,
    metallic_view: &wgpu::TextureView,
    roughness_view: &wgpu::TextureView,
    normal_view: &wgpu::TextureView,
    material: MaterialUniforms,
    label: &str,
) -> Result<wgpu::BindGroup, LookdevError> {
    let view = upload_rgba_texture(device, queue, width, height, pixels, label)?;
    Ok(make_material_bind_group(
        device,
        queue,
        layout,
        sampler,
        &view,
        detail_view,
        metallic_view,
        roughness_view,
        normal_view,
        material,
        label,
    ))
}

fn upload_rgba_texture_linear_mipmapped(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    w: u32,
    h: u32,
    pixels: &[u8],
    is_normal_map: bool,
    label: &str,
) -> Result<wgpu::TextureView, LookdevError> {
    let mip_levels = (w.max(h) as f32).log2().floor() as u32 + 1;
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size: wgpu::Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
        mip_level_count: mip_levels,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8Unorm,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    let mut cur_w = w;
    let mut cur_h = h;
    let mut cur_px = pixels.to_vec();
    for mip in 0..mip_levels {
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &tex,
                mip_level: mip,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &cur_px,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(cur_w * 4),
                rows_per_image: Some(cur_h),
            },
            wgpu::Extent3d {
                width: cur_w,
                height: cur_h,
                depth_or_array_layers: 1,
            },
        );
        if mip + 1 == mip_levels {
            break;
        }
        let next_w = (cur_w / 2).max(1);
        let next_h = (cur_h / 2).max(1);
        let mut next_px = vec![0u8; (next_w * next_h * 4) as usize];
        for y in 0..next_h {
            for x in 0..next_w {
                let x0 = (x * 2).min(cur_w - 1);
                let x1 = (x * 2 + 1).min(cur_w - 1);
                let y0 = (y * 2).min(cur_h - 1);
                let y1 = (y * 2 + 1).min(cur_h - 1);
                let idxs = [
                    ((y0 * cur_w + x0) * 4) as usize,
                    ((y0 * cur_w + x1) * 4) as usize,
                    ((y1 * cur_w + x0) * 4) as usize,
                    ((y1 * cur_w + x1) * 4) as usize,
                ];
                let dst = ((y * next_w + x) * 4) as usize;
                if is_normal_map {
                    let mut nx = 0.0_f32;
                    let mut ny = 0.0_f32;
                    let mut nz = 0.0_f32;
                    for &i in &idxs {
                        nx += cur_px[i] as f32 / 255.0 * 2.0 - 1.0;
                        ny += cur_px[i + 1] as f32 / 255.0 * 2.0 - 1.0;
                        nz += cur_px[i + 2] as f32 / 255.0 * 2.0 - 1.0;
                    }
                    let len = (nx * nx + ny * ny + nz * nz).sqrt().max(1e-5);
                    next_px[dst] = ((nx / len * 0.5 + 0.5).clamp(0.0, 1.0) * 255.0).round() as u8;
                    next_px[dst + 1] = ((ny / len * 0.5 + 0.5).clamp(0.0, 1.0) * 255.0).round() as u8;
                    next_px[dst + 2] = ((nz / len * 0.5 + 0.5).clamp(0.0, 1.0) * 255.0).round() as u8;
                    next_px[dst + 3] = 255;
                } else {
                    for c in 0..4 {
                        let sum: u32 = idxs.iter().map(|&i| cur_px[i + c] as u32).sum();
                        next_px[dst + c] = ((sum + 2) / 4) as u8;
                    }
                }
            }
        }
        cur_w = next_w;
        cur_h = next_h;
        cur_px = next_px;
    }
    Ok(tex.create_view(&wgpu::TextureViewDescriptor::default()))
}

fn srgb_u8_to_linear(v: u8) -> f32 {
    let s = v as f32 / 255.0;
    if s <= 0.04045 {
        s / 12.92
    } else {
        ((s + 0.055) / 1.055).powf(2.4)
    }
}

fn linear_to_srgb_u8(l: f32) -> u8 {
    let c = l.clamp(0.0, 1.0);
    let s = if c <= 0.003_130_8 {
        c * 12.92
    } else {
        1.055 * c.powf(1.0 / 2.4) - 0.055
    };
    (s * 255.0).round().clamp(0.0, 255.0) as u8
}

fn upload_rgba_texture_srgb_mipmapped(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    w: u32,
    h: u32,
    pixels: &[u8],
    label: &str,
) -> Result<wgpu::TextureView, LookdevError> {
    let mip_levels = (w.max(h) as f32).log2().floor() as u32 + 1;
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size: wgpu::Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
        mip_level_count: mip_levels,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8UnormSrgb,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    let mut cur_w = w;
    let mut cur_h = h;
    let mut cur_px = pixels.to_vec();
    for mip in 0..mip_levels {
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &tex,
                mip_level: mip,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &cur_px,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(cur_w * 4),
                rows_per_image: Some(cur_h),
            },
            wgpu::Extent3d {
                width: cur_w,
                height: cur_h,
                depth_or_array_layers: 1,
            },
        );
        if mip + 1 == mip_levels {
            break;
        }
        let next_w = (cur_w / 2).max(1);
        let next_h = (cur_h / 2).max(1);
        let mut next_px = vec![0u8; (next_w * next_h * 4) as usize];
        for y in 0..next_h {
            for x in 0..next_w {
                let x0 = (x * 2).min(cur_w - 1);
                let x1 = (x * 2 + 1).min(cur_w - 1);
                let y0 = (y * 2).min(cur_h - 1);
                let y1 = (y * 2 + 1).min(cur_h - 1);
                let idxs = [
                    ((y0 * cur_w + x0) * 4) as usize,
                    ((y0 * cur_w + x1) * 4) as usize,
                    ((y1 * cur_w + x0) * 4) as usize,
                    ((y1 * cur_w + x1) * 4) as usize,
                ];
                let dst = ((y * next_w + x) * 4) as usize;
                for c in 0..3 {
                    let sum: f32 = idxs.iter().map(|&i| srgb_u8_to_linear(cur_px[i + c])).sum();
                    next_px[dst + c] = linear_to_srgb_u8(sum * 0.25);
                }
                let a_sum: u32 = idxs.iter().map(|&i| cur_px[i + 3] as u32).sum();
                next_px[dst + 3] = ((a_sum + 2) / 4) as u8;
            }
        }
        cur_w = next_w;
        cur_h = next_h;
        cur_px = next_px;
    }
    Ok(tex.create_view(&wgpu::TextureViewDescriptor::default()))
}

fn make_solid_detail_view(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
) -> Result<wgpu::TextureView, LookdevError> {
    // Mid-gray so detail*2 leaves base albedo unchanged when strength>0 but no map.
    upload_rgba_texture(device, queue, 1, 1, &[128, 128, 128, 255], "detail-neutral")
}

fn make_solid_rgba_view(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    rgba: [u8; 4],
    label: &str,
) -> Result<wgpu::TextureView, LookdevError> {
    upload_rgba_texture_linear(device, queue, 1, 1, &rgba, label)
}

/// Orthographic light matrix in camera-relative space (standard Z, near=0 far=1).
fn sun_ortho_light_matrix(
    sun_dir: Vec3,
    center_cam: Vec3,
    half_extent_m: f32,
    depth_slack_m: f32,
) -> Mat4 {
    let forward = (-sun_dir).normalize();
    let up = if forward.y.abs() > 0.9 {
        Vec3::X
    } else {
        Vec3::Y
    };
    // Center the ortho depth range on the shadow volume rather than 0.5 .. 3*half.
    // NAC relief is ~133 m; a multi-kilometre far plane wasted depth precision and
    // softened crater self-shadow.
    let depth_center = half_extent_m * 1.5;
    let slack = depth_slack_m.max(20.0);
    let eye = center_cam - forward * depth_center;
    let view = Mat4::look_at_rh(eye, center_cam, up);
    let h = half_extent_m;
    let near = (depth_center - slack).max(0.25);
    let far = depth_center + slack;
    let proj = Mat4::orthographic_rh(-h, h, -h, h, near, far);
    proj * view
}


/// Map Nova-C model metres into Moon-centered world using the body contract:
/// `(x,y,z)_model → (x, −z, y)_body`, then body → local ENU (`+x` east, `+y` north, `+z` up).
fn model_to_camera_relative_pad(
    model: [f32; 3],
    east: DVec3,
    north: DVec3,
    up: DVec3,
    origin: DVec3,
    eye: DVec3,
) -> [f32; 3] {
    let x = model[0] as f64;
    let y = model[1] as f64;
    let z = model[2] as f64;
    // Subtract the eye in f64: f32 world coords near 1.7e6 m quantize to ~0.125 m.
    let rel = origin + east * x + north * (-z) + up * y - eye;
    [rel.x as f32, rel.y as f32, rel.z as f32]
}

/// Pad look-dev hover height (m) above the NAC surface + z-fight bias.
const PAD_HOVER_M: f64 = 14.0;

fn model_normal_to_world(model_n: [f32; 3], east: DVec3, north: DVec3, up: DVec3) -> [f32; 3] {
    let x = model_n[0] as f64;
    let y = model_n[1] as f64;
    let z = model_n[2] as f64;
    let n = (east * x + north * (-z) + up * y).normalize();
    [n.x as f32, n.y as f32, n.z as f32]
}


/// Global LDEM world-normal map for globe / collar shading (16 ppd, 5760x2880).
/// Returns None if the DEM cannot be loaded; callers then keep mesh normals.

/// When NOVA_DIAG_FLAT_ALBEDO=1, replace RGB with mid-gray so frames show
/// terrain shape (DEM lighting) without satellite brightness cues.
fn diag_flat_albedo_rgba(rgba: &mut [u8], label: &str) {
    if std::env::var("NOVA_DIAG_FLAT_ALBEDO").as_deref() != Ok("1") {
        return;
    }
    let g = 128_u8;
    for i in (0..rgba.len()).step_by(4) {
        rgba[i] = g;
        rgba[i + 1] = g;
        rgba[i + 2] = g;
        // keep alpha
    }
    eprintln!("DIAG flat albedo: {label} RGB -> gray {g} (alpha kept; mesh/DEM unchanged)");
}

fn load_globe_normal_view(

    device: &wgpu::Device,
    queue: &wgpu::Queue,
    assets_root: &Path,
) -> Option<wgpu::TextureView> {
    let dem = match moon_globe::GlobalLdem::load_preferred(assets_root) {
        Ok(d) => d,
        Err(e) => {
            eprintln!("globe normal map skipped: {e}");
            return None;
        }
    };
    let sldem_global = moon_globe::GlobalSldem::load_optional(assets_root);
    let t0 = std::time::Instant::now();
    let (w, h, px) = if sldem_global.is_some() {
        // SLDEM2015 slopes ±60°; LDEM at poles. Baseline 2 SLDEM posts.
        moon_globe::build_sldem_world_normal_map(&dem, sldem_global.as_ref(), 5760, 2880, 2.0)
    } else {
        // Match 2-post baseline to the 16-ppd output grid to eliminate sub-texel orbital aliasing.
        moon_globe::build_ldem_world_normal_map(&dem, 5760, 2880, 2.0)
    };
    eprintln!(
        "globe DEM normal map {w}x{h} sldem_global={} ldem={:?} (mipmapped) in {:.2}s",
        sldem_global.is_some(),
        dem.kind,
        t0.elapsed().as_secs_f64()
    );
    upload_rgba_texture_linear_mipmapped(device, queue, w, h, &px, true, "ldem_world_normal").ok()
}

/// Render one look-dev PNG. Soft-fails with `is_no_adapter` when no Vulkan/DX12 device exists.
pub fn render_lookdev_png(req: LookdevRequest<'_>) -> Result<RenderSettings, LookdevError> {
    Ok(render_lookdev_frame(req)?.settings)
}


/// Per-stage CPU/GPU timing breakdown (ms) for live Step 10 profiling.
#[derive(Clone, Copy, Debug, Default)]
pub struct FrameStageTimings {
    pub toroidal_ms: f64,
    pub horizon_ms: f64,
    pub collar_ms: f64,
    pub camrel_ms: f64,
    pub rocks_ms: f64,
    pub lander_ms: f64,
    pub prep_ms: f64,
    pub enc_ms: f64,
    pub hud_ms: f64,
    pub acq_ms: f64,
    pub gpu_submit_ms: f64,
    pub present_ms: f64,
    pub readback_wait_ms: f64,
    pub poll_ms: f64,
    pub total_ms: f64,
}

/// Completed async GPU->CPU readback frame from the 3-slot staging ring.
pub struct CompletedReadback {
    pub frame_index: usize,
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
}

/// Result of LookdevSession::render_frame_live (swapchain present + async readback).
pub struct LiveFrameResult {
    pub adapter_name: String,
    pub backend_name: String,
    pub tier: QualityTier,
    pub timings: FrameStageTimings,
    pub completed: Vec<CompletedReadback>,
}

const BLIT_HUD_WGSL: &str = r#"
@group(0) @binding(0) var src_tex: texture_2d<f32>;
@group(0) @binding(1) var src_samp: sampler;

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
}

@vertex
fn vs_full(@builtin(vertex_index) vi: u32) -> VsOut {
    var p = array<vec2<f32>, 3>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>( 3.0, -1.0),
        vec2<f32>(-1.0,  3.0),
    );
    var out: VsOut;
    let xy = p[vi];
    out.pos = vec4<f32>(xy, 0.0, 1.0);
    out.uv = vec2<f32>(xy.x * 0.5 + 0.5, 0.5 - xy.y * 0.5);
    return out;
}

@fragment
fn fs_blit(in: VsOut) -> @location(0) vec4<f32> {
    return textureSample(src_tex, src_samp, in.uv);
}

struct HudRect {
    rect_ndc: vec4<f32>,
}
@group(0) @binding(2) var<uniform> hud_rect: HudRect;

@vertex
fn vs_hud(@builtin(vertex_index) vi: u32) -> VsOut {
    let r = hud_rect.rect_ndc;
    var pos = array<vec2<f32>, 6>(
        vec2<f32>(r.x, r.y),
        vec2<f32>(r.z, r.y),
        vec2<f32>(r.x, r.w),
        vec2<f32>(r.z, r.y),
        vec2<f32>(r.z, r.w),
        vec2<f32>(r.x, r.w),
    );
    var uv = array<vec2<f32>, 6>(
        vec2<f32>(0.0, 0.0),
        vec2<f32>(1.0, 0.0),
        vec2<f32>(0.0, 1.0),
        vec2<f32>(1.0, 0.0),
        vec2<f32>(1.0, 1.0),
        vec2<f32>(0.0, 1.0),
    );
    var out: VsOut;
    out.pos = vec4<f32>(pos[vi], 0.0, 1.0);
    out.uv = uv[vi];
    return out;
}

@fragment
fn fs_hud(in: VsOut) -> @location(0) vec4<f32> {
    return textureSample(src_tex, src_samp, in.uv);
}
"#;

struct BlitHudResources {
    shader: wgpu::ShaderModule,
    blit_bgl: wgpu::BindGroupLayout,
    blit_sampler: wgpu::Sampler,
    swapchain_pipeline: Option<(wgpu::TextureFormat, wgpu::RenderPipeline)>,
    hud_bgl: wgpu::BindGroupLayout,
    hud_pipeline: wgpu::RenderPipeline,
    hud_rect_buf: wgpu::Buffer,
    hud_tex_cache: Option<(u32, u32, wgpu::Texture, wgpu::BindGroup)>,
}

impl BlitHudResources {
    fn new(device: &wgpu::Device, color_format: wgpu::TextureFormat) -> Self {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("lookdev-blit-hud-wgsl"),
            source: wgpu::ShaderSource::Wgsl(BLIT_HUD_WGSL.into()),
        });
        let blit_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("lookdev-blit-sampler"),
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Nearest,
            ..Default::default()
        });
        let blit_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("lookdev-blit-bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let hud_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("lookdev-hud-bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::VERTEX,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let hud_pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("lookdev-hud-pl"),
            bind_group_layouts: &[&hud_bgl],
            push_constant_ranges: &[],
        });
        let hud_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("lookdev-hud-pipeline"),
            layout: Some(&hud_pl),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_hud"),
                buffers: &[],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_hud"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: color_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: None,
        });
        let hud_rect_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("lookdev-hud-rect"),
            contents: bytemuck::cast_slice(&[0.0f32; 4]),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });
        Self {
            shader,
            blit_bgl,
            blit_sampler,
            swapchain_pipeline: None,
            hud_bgl,
            hud_pipeline,
            hud_rect_buf,
            hud_tex_cache: None,
        }
    }

    fn ensure_swapchain_pipeline(
        &mut self,
        device: &wgpu::Device,
        format: wgpu::TextureFormat,
    ) -> &wgpu::RenderPipeline {
        let needs = self.swapchain_pipeline.as_ref().is_none_or(|(f, _)| *f != format);
        if needs {
            let pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some("lookdev-blit-pl"),
                bind_group_layouts: &[&self.blit_bgl],
                push_constant_ranges: &[],
            });
            let pipe = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("lookdev-blit-pipeline"),
                layout: Some(&pl),
                vertex: wgpu::VertexState {
                    module: &self.shader,
                    entry_point: Some("vs_full"),
                    buffers: &[],
                    compilation_options: Default::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &self.shader,
                    entry_point: Some("fs_blit"),
                    targets: &[Some(wgpu::ColorTargetState {
                        format,
                        blend: None,
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                    compilation_options: Default::default(),
                }),
                primitive: wgpu::PrimitiveState::default(),
                depth_stencil: None,
                multisample: wgpu::MultisampleState::default(),
                multiview: None,
                cache: None,
            });
            self.swapchain_pipeline = Some((format, pipe));
        }
        &self.swapchain_pipeline.as_ref().unwrap().1
    }

    fn bind_blit_source(&self, device: &wgpu::Device, src_view: &wgpu::TextureView) -> wgpu::BindGroup {
        device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("lookdev-blit-bg"),
            layout: &self.blit_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(src_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&self.blit_sampler),
                },
            ],
        })
    }

    fn upload_hud(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        hud_w: u32,
        hud_h: u32,
        rgba: &[u8],
        frame_w: u32,
        frame_h: u32,
    ) -> &wgpu::BindGroup {
        let needs = self.hud_tex_cache.as_ref().is_none_or(|(w, h, _, _)| *w != hud_w || *h != hud_h);
        if needs {
            let tex = device.create_texture(&wgpu::TextureDescriptor {
                label: Some("lookdev-hud-tex"),
                size: wgpu::Extent3d { width: hud_w, height: hud_h, depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: wgpu::TextureFormat::Rgba8UnormSrgb,
                usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
                view_formats: &[],
            });
            let view = tex.create_view(&Default::default());
            let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("lookdev-hud-bg"),
                layout: &self.hud_bgl,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: wgpu::BindingResource::TextureView(&view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::Sampler(&self.blit_sampler),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: self.hud_rect_buf.as_entire_binding(),
                    },
                ],
            });
            self.hud_tex_cache = Some((hud_w, hud_h, tex, bg));
        }
        let (_, _, tex, bg) = self.hud_tex_cache.as_ref().unwrap();
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            rgba,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(hud_w * 4),
                rows_per_image: Some(hud_h),
            },
            wgpu::Extent3d { width: hud_w, height: hud_h, depth_or_array_layers: 1 },
        );
        let pad = (frame_h as f32 * 0.012).clamp(8.0, 24.0);
        let x0 = (pad / frame_w as f32) * 2.0 - 1.0;
        let x1 = ((pad + hud_w as f32) / frame_w as f32) * 2.0 - 1.0;
        let y0 = 1.0 - (pad / frame_h as f32) * 2.0;
        let y1 = 1.0 - ((pad + hud_h as f32) / frame_h as f32) * 2.0;
        queue.write_buffer(&self.hud_rect_buf, 0, bytemuck::cast_slice(&[x0, y0, x1, y1]));
        bg
    }
}

const READBACK_RING_LEN: usize = 3;

struct PendingReadback {
    frame_index: usize,
    rx: std::sync::mpsc::Receiver<Result<(), wgpu::BufferAsyncError>>,
}

struct ReadbackSlot {
    buffer: wgpu::Buffer,
    pending: Option<PendingReadback>,
}

struct OffscreenTargets {
    width: u32,
    height: u32,
    sample_count: u32,
    hdr_sample_count: u32,
    color_tex: wgpu::Texture,
    color_view: wgpu::TextureView,
    blit_bg: wgpu::BindGroup,
    scene_tex: wgpu::Texture,
    scene_view: wgpu::TextureView,
    msaa_color_tex: Option<wgpu::Texture>,
    msaa_color_view: Option<wgpu::TextureView>,
    depth_tex: wgpu::Texture,
    depth_view: wgpu::TextureView,
    hdr_depth_tex: wgpu::Texture,
    hdr_depth_view: wgpu::TextureView,
    post_aa_bg: wgpu::BindGroup,
    readback_ring: Vec<ReadbackSlot>,
    ring_cursor: usize,
    padded_bytes_per_row: u32,
}

impl OffscreenTargets {
    #[allow(clippy::too_many_arguments)]
    fn new(
        device: &wgpu::Device,
        post_aa: &crate::vfx::PostAaRenderer,
        blit_hud: &BlitHudResources,
        width: u32,
        height: u32,
        sample_count: u32,
        hdr_sample_count: u32,
        color_format: wgpu::TextureFormat,
        depth_format: wgpu::TextureFormat,
    ) -> Self {
        let color_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("lookdev-color-cached"),
            size: wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: color_format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let color_view = color_tex.create_view(&Default::default());
        let blit_bg = blit_hud.bind_blit_source(device, &color_view);
        let scene_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("lookdev-scene-pre-aa-cached"),
            size: wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: color_format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let scene_view = scene_tex.create_view(&Default::default());
        let post_aa_bg = post_aa.bind_source(device, &scene_view);
        let (msaa_color_tex, msaa_color_view) = if sample_count > 1 {
            let t = device.create_texture(&wgpu::TextureDescriptor {
                label: Some("lookdev-msaa-color-cached"),
                size: wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count,
                dimension: wgpu::TextureDimension::D2,
                format: color_format,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
                view_formats: &[],
            });
            let v = t.create_view(&Default::default());
            (Some(t), Some(v))
        } else {
            (None, None)
        };
        let depth_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("lookdev-depth-cached"),
            size: wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count,
            dimension: wgpu::TextureDimension::D2,
            format: depth_format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });
        let depth_view = depth_tex.create_view(&Default::default());
        let hdr_depth_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("lookdev-hdr-depth-cached"),
            size: wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: hdr_sample_count,
            dimension: wgpu::TextureDimension::D2,
            format: depth_format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let hdr_depth_view = hdr_depth_tex.create_view(&Default::default());
        let align = wgpu::COPY_BYTES_PER_ROW_ALIGNMENT;
        let unpadded = width * 4;
        let padded = (unpadded + align - 1) / align * align;
        let mut readback_ring = Vec::with_capacity(READBACK_RING_LEN);
        for s in 0..READBACK_RING_LEN {
            let buffer = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(&format!("lookdev-readback-ring-{s}")),
                size: (padded * height) as u64,
                usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                mapped_at_creation: false,
            });
            readback_ring.push(ReadbackSlot { buffer, pending: None });
        }
        Self {
            width,
            height,
            sample_count,
            hdr_sample_count,
            color_tex,
            color_view,
            blit_bg,
            scene_tex,
            scene_view,
            msaa_color_tex,
            msaa_color_view,
            depth_tex,
            depth_view,
            hdr_depth_tex,
            hdr_depth_view,
            post_aa_bg,
            readback_ring,
            ring_cursor: 0,
            padded_bytes_per_row: padded,
        }
    }

    fn read_slot_blocking(&mut self, device: &wgpu::Device, slot_idx: usize) -> Result<Option<CompletedReadback>, LookdevError> {
        let Some(pend) = self.readback_ring[slot_idx].pending.take() else {
            return Ok(None);
        };
        device.poll(wgpu::Maintain::Wait);
        pend.rx
            .recv()
            .map_err(|e| LookdevError::Io(format!("map_async channel: {e}")))?
            .map_err(|e| LookdevError::Io(format!("map_async: {e:?}")))?;
        let slice = self.readback_ring[slot_idx].buffer.slice(..);
        let data = slice.get_mapped_range();
        let unpadded = (self.width * 4) as usize;
        let padded = self.padded_bytes_per_row as usize;
        let mut rgba = Vec::with_capacity((self.width * self.height * 4) as usize);
        for row in 0..self.height as usize {
            let start = row * padded;
            rgba.extend_from_slice(&data[start..start + unpadded]);
        }
        drop(data);
        self.readback_ring[slot_idx].buffer.unmap();
        Ok(Some(CompletedReadback {
            frame_index: pend.frame_index,
            width: self.width,
            height: self.height,
            rgba,
        }))
    }

    fn try_pop_ready(&mut self, device: &wgpu::Device) -> Result<Vec<CompletedReadback>, LookdevError> {
        device.poll(wgpu::Maintain::Poll);
        let mut out = Vec::new();
        for offset in 0..self.readback_ring.len() {
            let idx = (self.ring_cursor + offset) % self.readback_ring.len();
            let ready = match self.readback_ring[idx].pending.as_ref() {
                Some(p) => match p.rx.try_recv() {
                    Ok(Ok(())) => Some(Ok(())),
                    Ok(Err(e)) => Some(Err(e)),
                    Err(std::sync::mpsc::TryRecvError::Empty) => break,
                    Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                        return Err(LookdevError::Io("map_async channel disconnected".into()));
                    }
                },
                None => continue,
            };
            if let Some(res) = ready {
                let pend = self.readback_ring[idx].pending.take().unwrap();
                res.map_err(|e| LookdevError::Io(format!("map_async: {e:?}")))?;
                let slice = self.readback_ring[idx].buffer.slice(..);
                let data = slice.get_mapped_range();
                let unpadded = (self.width * 4) as usize;
                let padded = self.padded_bytes_per_row as usize;
                let mut rgba = Vec::with_capacity((self.width * self.height * 4) as usize);
                for row in 0..self.height as usize {
                    let start = row * padded;
                    rgba.extend_from_slice(&data[start..start + unpadded]);
                }
                drop(data);
                self.readback_ring[idx].buffer.unmap();
                out.push(CompletedReadback {
                    frame_index: pend.frame_index,
                    width: self.width,
                    height: self.height,
                    rgba,
                });
            }
        }
        Ok(out)
    }

    fn drain_all(&mut self, device: &wgpu::Device) -> Result<Vec<CompletedReadback>, LookdevError> {
        let mut out = Vec::new();
        for offset in 0..self.readback_ring.len() {
            let idx = (self.ring_cursor + offset) % self.readback_ring.len();
            if let Some(done) = self.read_slot_blocking(device, idx)? {
                out.push(done);
            }
        }
        Ok(out)
    }
}

/// Persistent GPU + asset session for Step 10 multi-frame lookdev rendering.
/// Initializes `GpuContext`, both `.pak` archives, the `5760x2880` globe DEM normal map,
/// BSC5 star catalog, Earth pass, lander PBR textures, micro-regolith textures, and ALL
/// render/compute pipelines ONCE, then updates only per-frame state in `render_frame`.
pub struct LookdevSession {
    pub gpu: GpuContext,
    pub aniso_active: u16,
    pub sample_count: u32,
    pub hdr_sample_count: u32,
    hide_exterior_mesh: bool,
    lander: lander::LanderCpu,
    uniform_buffer: wgpu::Buffer,
    frame_bgl: wgpu::BindGroupLayout,
    tex_bgl: wgpu::BindGroupLayout,
    shadow_res: u32,
    shadow_res_csm: u32,
    shadow_res_high_alt: u32,
    _shadow_tex_single: wgpu::Texture,
    shadow_view_single: wgpu::TextureView,
    _shadow_tex_csm: wgpu::Texture,
    shadow_view_csm: wgpu::TextureView,
    _shadow_tex_high_alt: wgpu::Texture,
    shadow_view_high_alt: wgpu::TextureView,
    shadow_samp: wgpu::Sampler,
    shadow_dummy_view: wgpu::TextureView,
    horizon_dummy_view: wgpu::TextureView,
    sampler: wgpu::Sampler,
    globe_sampler: wgpu::Sampler,
    terrain_repeat_sampler: wgpu::Sampler,
    detail_neutral: wgpu::TextureView,
    metallic_zero: wgpu::TextureView,
    roughness_half: wgpu::TextureView,
    normal_flat: wgpu::TextureView,
    micro_regolith_packed_view: wgpu::TextureView,
    surface_detail_view: wgpu::TextureView,
    globe_normal: Option<wgpu::TextureView>,
    base_material_bgs: std::collections::HashMap<String, wgpu::BindGroup>,
    plume_albedo_view: wgpu::TextureView,
    shader: wgpu::ShaderModule,
    pipeline_layout: wgpu::PipelineLayout,
    legacy_srgb_pipelines: Option<(wgpu::RenderPipeline, wgpu::RenderPipeline, wgpu::RenderPipeline)>,
    pipeline_hdr: wgpu::RenderPipeline,
    stencil_mask_pipeline_hdr: wgpu::RenderPipeline,
    plume_pipeline_hdr: wgpu::RenderPipeline,
    shadow_pipeline: wgpu::RenderPipeline,
    geo_detail: crate::geo_detail::GeoDetailGpu,
    sun_renderer: crate::sun::SunRenderer,
    post_hdr: crate::post_hdr::PostHdrRenderer,
    earth_pass: Option<crate::earth::EarthPass>,
    star_renderer: Option<crate::stars::StarRenderer>,
    star_catalog: Option<Vec<crate::stars::CatalogStar>>,
    last_star_jd_utc: f64,
    rock_renderer: crate::rocks::RockRenderer,
    pri_dust_renderer: crate::pri_dust::PriDustRenderer,
    post_aa_renderer: crate::vfx::PostAaRenderer,
    blit_hud: BlitHudResources,
    toroidal_cache: crate::toroidal::ToroidalCache,
    pak_terrain_eval: Option<std::sync::Arc<sim::terrain_eval::TerrainEval<crate::terrain_parity::PakHeightProvider>>>,
    horizon_runner: crate::horizon_map::HorizonMapRunner,
    global_ldem: Option<std::sync::Arc<moon_globe::GlobalLdem>>,
    global_sldem: Option<std::sync::Arc<moon_globe::GlobalSldem>>,
    /// Optional LRU-capped LROC NAC 0.5-2 m/px regional patch cache (bypassed in llo parity).
    pub nac_patches: crate::nac_patch::NacPatchCache,
    offscreen: Option<OffscreenTargets>,
    color_format: wgpu::TextureFormat,
    depth_format: wgpu::TextureFormat,
    /// Decoupled coarse Moon globe cache (built once per coarse grid size, never rebuilt on collar moves).
    coarse_globe_cache: Option<((u32, u32), moon_globe::MoonGlobe)>,
    globe_gpu_cache: Option<((u32, u32), GpuMesh)>,
    /// Cached Moon-centered static globe mesh for GPU anchor-offset live frames (zero CPU vertex rewrite).
    globe_gpu_static_cache: Option<((u32, u32), GpuMesh)>,
    /// Decoupled local landing collar cache (altitude-gated + snap/hysteresis).
    local_collar_cache: Option<LocalCollarCache>,
    /// Off-thread collar rebuild worker receiver (eliminates synchronous 11-66 ms col hitches in live descent).
    collar_worker_rx: Option<std::sync::mpsc::Receiver<LocalCollarCache>>,
    /// Key currently being built by the background collar worker.
    collar_worker_in_flight_key: Option<LocalCollarKey>,
    collar_gpu_cache: Option<(LocalCollarKey, DVec3, GpuMesh)>,
    /// Lock-free decoded `.pak` pyramid (`L8..L4`) height tile cache for fast collar alignment.
    l8_tile_cache: std::collections::HashMap<(u8, u8, u32, u32), Option<std::sync::Arc<Vec<u8>>>>,
    collar_cache_hits: u64,
    collar_cache_misses: u64,
    collar_cache_skipped: u64,
    /// Cached 5760x2880 WAC albedo GPU view (decode+upload once, not every frame).
    wac_global_albedo_view: Option<wgpu::TextureView>,
    /// De-shaded global WAC albedo with 180/270-deg baked-shadow meridian seams removed (HDR mode).
    wac_global_albedo_deshaded_view: Option<wgpu::TextureView>,
    /// Cached displaced orbital Moon globe mesh for instant interactive Map View (`M`) orbiting.
    orbital_globe_cache: Option<(u32, u32, moon_globe::MoonGlobe)>,
    /// Cached 1x1 flat-gray albedo for DIAG paths.
    flat_gray_albedo_view: Option<wgpu::TextureView>,
    /// Cached surround albedo (path + view) for Near-band collar detail.
    surround_albedo_cache: Option<(std::path::PathBuf, wgpu::TextureView)>,
    /// World-space rock scatter cache (DEM sample once per snapped cell).
    rock_world_cache: Option<RockWorldCache>,
    /// Off-thread rock scatter worker receiver (eliminates synchronous 25-29 ms rk spikes in live descent).
    rock_worker_rx: Option<std::sync::mpsc::Receiver<RockWorldCache>>,
    /// Quantized center currently being built by the background rock worker.
    rock_worker_in_flight_q: Option<(i64, i64)>,
    /// Previous frame camera world position for high-speed PDI velocity-lead toroidal prefetch.
    prev_eye_world: Option<DVec3>,
    /// Cached anchor-relative GPU rock+pebble instance buffers (rebuilt only on cell/altitude/drift threshold).
    rock_gpu_cache: Option<((i64, i64), bool, DVec3, Option<crate::rocks::RockFrameDraws>)>,
    /// CPU copy of the rock+pebble instances uploaded for `rock_gpu_cache` (baseline DEM grounding,
    /// anchor = upload eye) plus the NAC-enabled flag they were uploaded with. Lets a Baseline/NAC
    /// toggle re-ground the exact same rocks on the NAC surface without re-scattering.
    rock_cpu_cache: Option<(DVec3, bool, Vec<Vec<crate::rocks::RockInstance>>)>,
    /// Reusable lander GPU meshes (in-place vertex updates).
    lander_gpu_meshes: Vec<Option<GpuMesh>>,
    bell_gpu_mesh: Option<GpuMesh>,
    gimbal_collar_gpu_mesh: Option<GpuMesh>,
    tvc_struts_gpu_mesh: Option<GpuMesh>,
    rolses_gpu_mesh: Option<GpuMesh>,
    cached_lander_split: Option<(Vec<crate::mesh::CpuMesh>, Vec<String>, Option<crate::mesh::CpuMesh>)>,
    cached_debris_meshes: Option<Vec<crate::lander::DebrisMeshGroup>>,
    craft_debris_groups: Vec<sim::craft::DebrisGroupDef>,
    craft_body_origin_y_m: f64,
    craft_model_config: sim::craft::CraftModelConfig,
    craft_rigging: sim::craft::CraftRiggingFile,
    active_craft_id: String,
    rigging_joint_values: Vec<(String, f32)>,
    leg_compression_m: [f32; 6],
    static_fire_cutaway: bool,
    nozzle_thermal_override: Option<([f32; 24], [f32; 24], [f32; 24])>,
    glow_gpu_mesh: Option<GpuMesh>,
    plume_gpu_mesh: Option<GpuMesh>,
    glow_mat_ubuf: wgpu::Buffer,
    glow_mat_bg: wgpu::BindGroup,
    plume_mat_ubuf: wgpu::Buffer,
    plume_mat_bg: wgpu::BindGroup,
    bell_mat_ubuf: wgpu::Buffer,
    bell_mat_bg: wgpu::BindGroup,
    active_collar_tier: Option<moon_globe::CollarTier>,
    active_globe_band: Option<GlobeLodBand>,
    craft_rcs_mounts: Vec<plume::DynamicMount>,
    craft_prv_vents: Vec<plume::DynamicMount>,
    crash_render: Option<CrashRenderState>,
    pub runtime_settings: LookdevRuntimeSettings,
}

/// Optional post-impact crash debris / vacuum flash state (always `None` in intact flight & `llo`).
#[derive(Clone, Debug)]
pub struct CrashRenderState {
    pub field: sim::crash::CrashDebrisField,
}

struct RockWorldCache {
    /// Quantized site center (lat, lon) in micro-degrees (static lookdev path).
    center_q: (i64, i64),
    /// Exact center used for live distance hysteresis.
    center_lat_deg: f64,
    center_lon_east_deg: f64,
    world_rocks: Vec<crate::rocks::WorldRock>,
}

struct LocalCollarCache {
    key: LocalCollarKey,
    center_lat_deg: f64,
    center_lon_east_deg: f64,
    collar: (crate::mesh::CpuMesh, Vec<[f64; 3]>),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct LocalCollarKey {
    /// None = legacy >= 18 km orbital/LLO collar; Some = altitude-gated descent tier (< 18 km).
    tier: Option<moon_globe::CollarTier>,
    /// Quantized collar center (lat, lon) in micro-degrees (or legacy key bits).
    center_q: (i64, i64),
    /// Legacy half_extent/spacing bits for >= 18 km path.
    legacy_opts: (u64, u64),
    aligned: bool,
}

/// Lock-free, hoisted-tile `.pak` pyramid (`L8..L4`) DEM height alignment across the ENTIRE
/// collar mesh (not just 4..6 km around `site_dir`). Near the collar center (`<= 16 km`) it
/// samples `L8` identically to `TerrainEval::eval_dem_height_m`; further out it steps cleanly
/// to `L7..L4`, and across the outermost 15% of `max_outer_deg` (beyond the horizon) it fades
/// smoothly back onto the base global DEM radius so zero seam step ever appears.
fn align_collar_to_pyramid_fast(
    collar: &mut crate::mesh::CpuMesh,
    pos64: &mut [[f64; 3]],
    center_dir: DVec3,
    max_outer_deg: f64,
    pak_reader: &crate::pak::TilePakReader,
    tile_cache: &mut std::collections::HashMap<(u8, u8, u32, u32), Option<std::sync::Arc<Vec<u8>>>>,
) -> usize {
    use sim::terrain_eval::{
        sample_tile_bicubic_f32, DEFAULT_L8_LEVEL, HEIGHT_TILE_RAW_BYTES, TILE_DIM,
    };
    let tile_dim_f = TILE_DIM as f64;
    let fade_start_deg = (max_outer_deg * 0.85).max(0.05);
    let fade_span_deg = (max_outer_deg - fade_start_deg).max(0.02);

    let mut aligned = 0usize;
    let mut last_key: (u8, u8, u32, u32) = (255, 255, u32::MAX, u32::MAX);
    let mut last_tile: Option<std::sync::Arc<Vec<u8>>> = None;

    for (vtx, p64) in collar.vertices.iter_mut().zip(pos64.iter_mut()) {
        let v = DVec3::from_array(*p64);
        let r_old = v.length();
        let u = v / r_old.max(1.0);
        let ang_rad = u.dot(center_dir).clamp(-1.0, 1.0).acos();
        let ang_deg = ang_rad.to_degrees();
        let d_m = ang_rad * MOON_RADIUS_M;

        let w = if ang_deg <= fade_start_deg {
            1.0
        } else if ang_deg >= max_outer_deg {
            continue;
        } else {
            let t = ((ang_deg - fade_start_deg) / fade_span_deg).clamp(0.0, 1.0);
            1.0 - t * t * (3.0 - 2.0 * t)
        };

        // Pick pyramid level matching local collar post density with smooth radial crossfades
        // so PDI aligns cleanly across ±364 km with zero radial step (<= 12 km stays pure L8 for touchdown parity).
        let mut sample_lvl = |lvl: u8| -> Option<f64> {
            let n = 1u32 << lvl.min(16);
            let face_px = (n * (TILE_DIM as u32)) as f64;
            let (ax, ay, az) = (u.x.abs(), u.y.abs(), u.z.abs());
            let face: u8 = if ax >= ay && ax >= az {
                if u.x > 0.0 { 0 } else { 1 }
            } else if ay >= ax && ay >= az {
                if u.y > 0.0 { 2 } else { 3 }
            } else if u.z > 0.0 {
                4
            } else {
                5
            };
            let (uc, vc) = match face {
                0 => (-u.z / ax.max(1e-30), u.y / ax.max(1e-30)),
                1 => (u.z / ax.max(1e-30), u.y / ax.max(1e-30)),
                2 => (u.x / ay.max(1e-30), -u.z / ay.max(1e-30)),
                3 => (u.x / ay.max(1e-30), u.z / ay.max(1e-30)),
                4 => (u.x / az.max(1e-30), u.y / az.max(1e-30)),
                _ => (-u.x / az.max(1e-30), u.y / az.max(1e-30)),
            };
            let u_f64 = ((uc + 1.0) * 0.5).clamp(0.0, 0.999_999_999_999);
            let v_f64 = ((1.0 - vc) * 0.5).clamp(0.0, 0.999_999_999_999);
            let px_x = u_f64 * face_px;
            let px_y = v_f64 * face_px;
            let ti = ((px_x / tile_dim_f).floor() as i64).clamp(0, (n as i64) - 1) as u32;
            let tj = ((px_y / tile_dim_f).floor() as i64).clamp(0, (n as i64) - 1) as u32;
            let local = [
                (px_x - (ti as f64) * tile_dim_f) as f32,
                (px_y - (tj as f64) * tile_dim_f) as f32,
            ];
            let tkey = (lvl, face, ti, tj);
            if tkey != last_key {
                last_key = tkey;
                last_tile = tile_cache
                    .entry(tkey)
                    .or_insert_with(|| {
                        let key = crate::pak::TileKey::new(
                            crate::pak::TileKind::HeightR16,
                            lvl,
                            face,
                            ti,
                            tj,
                        );
                        pak_reader
                            .read_and_decode(key)
                            .ok()
                            .flatten()
                            .filter(|b| b.len() == HEIGHT_TILE_RAW_BYTES)
                            .map(std::sync::Arc::new)
                    })
                    .clone();
            }
            last_tile
                .as_deref()
                .map(|tile| sample_tile_bicubic_f32(tile, local) as f64)
        };

        let (lvl_a, lvl_b, blend_b): (u8, u8, f64) = if d_m <= 12_000.0 {
            (DEFAULT_L8_LEVEL, DEFAULT_L8_LEVEL, 0.0)
        } else if d_m < 16_000.0 {
            let t = (d_m - 12_000.0) / 4_000.0;
            (DEFAULT_L8_LEVEL, 7, t * t * (3.0 - 2.0 * t))
        } else if d_m <= 32_000.0 {
            (7, 7, 0.0)
        } else if d_m < 42_000.0 {
            let t = (d_m - 32_000.0) / 10_000.0;
            (7, 6, t * t * (3.0 - 2.0 * t))
        } else if d_m <= 75_000.0 {
            (6, 6, 0.0)
        } else if d_m < 95_000.0 {
            let t = (d_m - 75_000.0) / 20_000.0;
            (6, 5, t * t * (3.0 - 2.0 * t))
        } else if d_m <= 155_000.0 {
            (5, 5, 0.0)
        } else if d_m < 190_000.0 {
            let t = (d_m - 155_000.0) / 35_000.0;
            (5, 4, t * t * (3.0 - 2.0 * t))
        } else {
            (4, 4, 0.0)
        };

        let h_dem = if blend_b <= 0.0 {
            match sample_lvl(lvl_a) {
                Some(h) => h,
                None => continue,
            }
        } else {
            match (sample_lvl(lvl_a), sample_lvl(lvl_b)) {
                (Some(ha), Some(hb)) => ha + (hb - ha) * blend_b,
                (Some(ha), None) => ha,
                (None, Some(hb)) => hb,
                (None, None) => continue,
            }
        };
        let r_new = r_old + (MOON_RADIUS_M + h_dem - r_old) * w;
        *p64 = [u.x * r_new, u.y * r_new, u.z * r_new];
        vtx.position = [p64[0] as f32, p64[1] as f32, p64[2] as f32];
        aligned += 1;
    }
    aligned
}

/// Radius (m) around the active site inside which collar vertices are fully aligned to
/// the L8 .pak DEM; alignment fades to zero at COLLAR_ALIGN_FADE_END_M.
const COLLAR_ALIGN_FULL_M: f64 = 4_000.0;
const COLLAR_ALIGN_FADE_END_M: f64 = 6_000.0;

/// Exact f64 ray-triangle intersection against the GPU-displaced `local_collar` mesh
/// (vertex positions + `eval_sparse_crater_bowls_en_f32` matching `displace_terrain_cam_rel` in
/// `shader.wgsl`). Returns the exact rendered GPU surface radius along `dir_unit`.
/// Compute global f64-wrapped cube-face detail origin plus analytical f64 Jacobian rows
/// `d(gx)/d(cam_rel)` and `d(gy)/d(cam_rel)` at `eye_out` for exact 6-cube-face parity
/// between WGSL `eval_step6_crater_bowls_en` and `sim::terrain_eval::dir_to_global_face_en_wrapped_f32`.
fn global_detail_origin_and_jacobian(eye_out: DVec3) -> ([f32; 4], [f32; 4], [f32; 4]) {
    let d = eye_out.normalize();
    let (face, gx0, gy0) = sim::terrain_eval::dir_to_global_face_m_f64([d.x, d.y, d.z]);
    let origin = [
        gx0.rem_euclid(sim::terrain_eval::GLOBAL_DETAIL_WRAP_M) as f32,
        gy0.rem_euclid(sim::terrain_eval::GLOBAL_DETAIL_WRAP_M) as f32,
        face as f32,
        0.0,
    ];
    // Evaluate exact directional derivatives of cube-face (gx, gy) on the same face at eye_out.
    let eval_on_face = |p: DVec3| -> (f64, f64) {
        let u = p.normalize();
        let ax = u.x.abs().max(1e-30);
        let ay = u.y.abs().max(1e-30);
        let az = u.z.abs().max(1e-30);
        let (uc, vc) = match face {
            0 => (-u.z / ax, u.y / ax),
            1 => (u.z / ax, u.y / ax),
            2 => (u.x / ay, -u.z / ay),
            3 => (u.x / ay, u.z / ay),
            4 => (u.x / az, u.y / az),
            _ => (-u.x / az, u.y / az),
        };
        (uc.atan() * MOON_RADIUS_M, vc.atan() * MOON_RADIUS_M)
    };
    let eps = 1.0_f64; // 1 m central difference at R = 1.737e6 m
    let mut du = [0.0_f32; 4];
    let mut dv = [0.0_f32; 4];
    let axes = [DVec3::X, DVec3::Y, DVec3::Z];
    for i in 0..3 {
        let (gxp, gyp) = eval_on_face(eye_out + axes[i] * eps);
        let (gxm, gym) = eval_on_face(eye_out - axes[i] * eps);
        du[i] = ((gxp - gxm) / (2.0 * eps)) as f32;
        dv[i] = ((gyp - gym) / (2.0 * eps)) as f32;
    }
    (origin, du, dv)
}

fn rendered_collar_surface_radius_at_dir(
    positions_f64: &[[f64; 3]],
    indices: &[u32],
    dir_unit: DVec3,
    eye_out: DVec3,
    cam_alt_m: f64,
) -> Option<f64> {
    let bowl_w = if cam_alt_m < 18_000.0 {
        let t = ((cam_alt_m - 2000.0) / (18_000.0 - 2000.0)).clamp(0.0, 1.0);
        1.0 - t * t * (3.0 - 2.0 * t)
    } else {
        0.0
    };
    let disp_vert = |p_arr: [f64; 3]| -> DVec3 {
        let p = DVec3::from_array(p_arr);
        if bowl_w <= 1e-4 {
            return p;
        }
        let dist_m = (p - eye_out).length();
        let rt = ((dist_m - 600.0) / (2200.0 - 600.0)).clamp(0.0, 1.0);
        let ring_w = 1.0 - rt * rt * (3.0 - 2.0 * rt);
        let w = bowl_w * ring_w;
        if w <= 1e-4 {
            return p;
        }
        let u = p.normalize();
        let en = sim::terrain_eval::dir_to_global_face_en_wrapped_f32([u.x, u.y, u.z]);
        let dh = sim::terrain_eval::eval_sparse_crater_bowls_en_f32(en) as f64 * w;
        p + u * dh
    };

    // Fast angular reject: only test triangles whose first vertex is within ~0.5 deg (~15 km) of dir_unit.
    let cos_thresh = 0.99996_f64;
    let mut best_r: Option<f64> = None;
    for tri in indices.chunks_exact(3) {
        let p0_raw = positions_f64[tri[0] as usize];
        let v0_approx = DVec3::from_array(p0_raw);
        if v0_approx.normalize().dot(dir_unit) < cos_thresh {
            continue;
        }
        let near = |i: u32| -> bool {
            let p = positions_f64[i as usize];
            DVec3::from_array(p).normalize().dot(dir_unit) >= 0.999_998_4
        };
        if !(near(tri[0]) || near(tri[1]) || near(tri[2])) {
            continue;
        }
        let v0 = disp_vert(p0_raw);
        let v1 = disp_vert(positions_f64[tri[1] as usize]);
        let v2 = disp_vert(positions_f64[tri[2] as usize]);
        // Möller–Trumbore for ray O=0, D=dir_unit
        let e1 = v1 - v0;
        let e2 = v2 - v0;
        let h = dir_unit.cross(e2);
        let a = e1.dot(h);
        if a.abs() < 1e-12 {
            continue;
        }
        let f = 1.0 / a;
        let s = -v0;
        let u = f * s.dot(h);
        if !(-1e-6..=1.0 + 1e-6).contains(&u) {
            continue;
        }
        let q = s.cross(e1);
        let v = f * dir_unit.dot(q);
        if v < -1e-6 || u + v > 1.0 + 1e-6 {
            continue;
        }
        let t = f * e2.dot(q);
        if t > 0.0 {
            best_r = Some(best_r.map_or(t, |cur| cur.max(t)));
        }
    }
    best_r
}

impl LookdevSession {
    pub fn new(
        assets_root: &Path,
        backend: GraphicsBackend,
        tier_selection: TierSelection,
        manual_tier: QualityTier,
    ) -> Result<Self, LookdevError> {
        Self::new_with_msaa(assets_root, backend, tier_selection, manual_tier, 1)
    }

    pub fn new_with_msaa(
        assets_root: &Path,
        backend: GraphicsBackend,
        tier_selection: TierSelection,
        manual_tier: QualityTier,
        requested_msaa: u32,
    ) -> Result<Self, LookdevError> {
        let t_init = std::time::Instant::now();
        let gpu = GpuContext::init(backend, tier_selection, manual_tier)
            .map_err(LookdevError::Gpu)?;
        let device = &gpu.device;
        let queue = &gpu.queue;
        let settings = gpu.settings.clone();

        let default_craft_dir = assets_root
            .parent()
            .unwrap_or(assets_root)
            .join("crafts/nova_c");
        let default_craft_pkg = sim::craft::CraftPackage::load_from_dir(&default_craft_dir)
            .ok()
            .or_else(|| {
                sim::craft::CraftRegistry::discover_default()
                    .ok()
                    .and_then(|r| r.default_craft().cloned())
            });
        let (lander, init_model_cfg, init_rigging, init_craft_id, init_debris_groups, init_body_y) =
            if let Some(ref pkg) = default_craft_pkg {
                let l = lander::load_craft_model(pkg).map_err(LookdevError::Lander)?;
                (
                    l,
                    pkg.model_config.clone(),
                    pkg.rigging.clone(),
                    pkg.manifest.id.clone(),
                    pkg.manifest.debris_groups.clone(),
                    pkg.manifest.body_origin_y_m,
                )
            } else {
                let l = lander::load_lander(&default_craft_dir.join("model"))
                    .map_err(LookdevError::Lander)?;
                (
                    l,
                    sim::craft::CraftModelConfig::default(),
                    sim::craft::CraftRiggingFile::default(),
                    "nova_c".to_owned(),
                    Vec::new(),
                    2.08,
                )
            };

        let uniform_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("frame-uniforms"),
            size: std::mem::size_of::<FrameUniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        let frame_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("frame-bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Depth,
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::NonFiltering),
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: false },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
            ],
        });

        let shadow_res: u32 = match settings.tier {
            crate::QualityTier::Low => 1024,
            crate::QualityTier::Medium => 2048,
            crate::QualityTier::High => 2048,
            crate::QualityTier::Ultra => 3072,
        };
        let shadow_res_csm: u32 = settings.shadow_res_csm;
        let shadow_res_high_alt: u32 = settings.shadow_res_macro;
        let shadow_tex_single = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("lookdev-shadow-single"),
            size: wgpu::Extent3d { width: shadow_res, height: shadow_res, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let shadow_view_single = shadow_tex_single.create_view(&Default::default());
        let shadow_tex_csm = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("lookdev-shadow-csm"),
            size: wgpu::Extent3d { width: shadow_res_csm * 2, height: shadow_res_csm, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let shadow_view_csm = shadow_tex_csm.create_view(&Default::default());
        let shadow_tex_high_alt = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("lookdev-shadow-high-alt"),
            size: wgpu::Extent3d { width: shadow_res_high_alt, height: shadow_res_high_alt, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let shadow_view_high_alt = shadow_tex_high_alt.create_view(&Default::default());
        let shadow_samp = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("shadow-nearest"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Nearest,
            min_filter: wgpu::FilterMode::Nearest,
            mipmap_filter: wgpu::FilterMode::Nearest,
            compare: None,
            ..Default::default()
        });
        let shadow_dummy = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("shadow-dummy"),
            size: wgpu::Extent3d { width: 1, height: 1, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });
        let shadow_dummy_view = shadow_dummy.create_view(&Default::default());
        let horizon_dummy_view = crate::horizon_map::create_dummy_horizon_view(device, queue);

        let tex_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("tex-bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 4,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 5,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 6,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
            ],
        });

        let downlevel_caps = gpu.adapter.get_downlevel_capabilities();
        let adapter_max_aniso = if downlevel_caps
            .flags
            .contains(wgpu::DownlevelFlags::ANISOTROPIC_FILTERING)
        {
            16.0_f32
        } else {
            1.0_f32
        };
        let aniso = settings.aniso_for_device(adapter_max_aniso).clamp(1.0, 16.0);
        let aniso_u16 = (aniso.round() as u16).clamp(1, 16);
        eprintln!(
            "sampler anisotropy: tier={} requested={}x adapter_cap={}x active={}x",
            settings.tier.as_str(),
            settings.aniso_max,
            adapter_max_aniso as u16,
            aniso_u16
        );
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("albedo-sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Linear,
            anisotropy_clamp: aniso_u16,
            ..Default::default()
        });
        let globe_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("globe-equirect-sampler"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Linear,
            anisotropy_clamp: aniso_u16,
            ..Default::default()
        });
        let terrain_repeat_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("terrain-repeat-aniso-sampler"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Linear,
            anisotropy_clamp: aniso_u16,
            ..Default::default()
        });

        let detail_neutral = make_solid_detail_view(device, queue)?;
        let metallic_zero = make_solid_rgba_view(device, queue, [0, 0, 0, 255], "metallic-zero")?;
        let roughness_half = make_solid_rgba_view(device, queue, [128, 128, 128, 255], "roughness-half")?;
        let normal_flat = make_solid_rgba_view(device, queue, [128, 128, 255, 255], "normal-flat")?;

        let (micro_regolith_packed_view, surface_detail_view) = {
            let dir = assets_root.join("lunar/micro_regolith");
            let p_packed = dir.join("regolith_micro_height_ao_albedo.png");
            let p_norm = dir.join("regolith_micro_normal.png");
            if p_packed.is_file() && p_norm.is_file() {
                let (pw, ph, ppx) = load_rgba8(&p_packed)?;
                let (nw, nh, npx) = load_rgba8(&p_norm)?;
                eprintln!(
                    "micro regolith hex-tile textures loaded: packed {}x{} normal {}x{} (full mipmap chain)",
                    pw, ph, nw, nh
                );
                (
                    upload_rgba_texture_linear_mipmapped(device, queue, pw, ph, &ppx, false, "regolith_micro_packed")?,
                    upload_rgba_texture_linear_mipmapped(device, queue, nw, nh, &npx, true, "regolith_micro_normal")?,
                )
            } else {
                eprintln!("micro regolith textures not found under {}; using neutral fallback", dir.display());
                (
                    make_solid_rgba_view(device, queue, [128, 255, 128, 128], "regolith_micro_packed_fallback")?,
                    make_solid_rgba_view(device, queue, [128, 128, 255, 255], "regolith_micro_normal_fallback")?,
                )
            }
        };
        let globe_normal = load_globe_normal_view(device, queue, assets_root);

        let mut base_material_bgs: std::collections::HashMap<String, wgpu::BindGroup> =
            std::collections::HashMap::new();
        let bell_mat_name = init_model_cfg
            .engine_bell_split
            .as_ref()
            .map(|r| r.material.as_str())
            .filter(|s| !s.is_empty())
            .unwrap_or(lander.primary_material.as_str());
        let mut bell_tex_views: Option<(wgpu::TextureView, wgpu::TextureView, wgpu::TextureView, wgpu::TextureView)> = None;
        for mspec in &lander.materials {
            let stem = mspec.name.as_str();
            let metallic_view = if let Some(ref mp) = mspec.metallic_path {
                let (w, h, px) = load_rgba8(mp)?;
                upload_rgba_texture_linear(device, queue, w, h, &px, &format!("{stem}_metallic"))?
            } else {
                let mv = (mspec.metallic_factor.clamp(0.0, 1.0) * 255.0).round() as u8;
                make_solid_rgba_view(device, queue, [mv, mv, mv, 255], &format!("{stem}_metallic_solid"))?
            };
            let roughness_view = if let Some(ref rp) = mspec.roughness_path {
                let (w, h, px) = load_rgba8(rp)?;
                upload_rgba_texture_linear(device, queue, w, h, &px, &format!("{stem}_roughness"))?
            } else {
                let rv = (mspec.roughness_factor.clamp(0.0, 1.0) * 255.0).round() as u8;
                make_solid_rgba_view(device, queue, [rv, rv, rv, 255], &format!("{stem}_rough_solid"))?
            };
            let normal_view = if let Some(ref np) = mspec.normal_path {
                let (w, h, px) = load_rgba8(np)?;
                upload_rgba_texture_linear(device, queue, w, h, &px, &format!("{stem}_normal"))?
            } else {
                make_solid_rgba_view(device, queue, [128, 128, 255, 255], &format!("{stem}_normal_flat"))?
            };
            let albedo_view = if let Some(ref ap) = mspec.albedo_path {
                let (w, h, px) = load_rgba8(ap)?;
                upload_rgba_texture(device, queue, w, h, &px, stem)?
            } else {
                upload_rgba_texture(device, queue, 1, 1, &mspec.base_color_rgba, stem)?
            };
            let bg = make_material_bind_group(
                device,
                queue,
                &tex_bgl,
                &sampler,
                &albedo_view,
                &detail_neutral,
                &metallic_view,
                &roughness_view,
                &normal_view,
                MaterialUniforms::lander(),
                stem,
            );
            if stem == bell_mat_name || bell_tex_views.is_none() {
                bell_tex_views = Some((
                    albedo_view.clone(),
                    metallic_view.clone(),
                    roughness_view.clone(),
                    normal_view.clone(),
                ));
            }
            base_material_bgs.insert(mspec.name.clone(), bg);
        }
        if !base_material_bgs.contains_key("fallback") {
            let bg = make_albedo_bind_group_rgba(
                device,
                queue,
                &tex_bgl,
                &sampler,
                1,
                1,
                &[180, 180, 180, 255],
                &detail_neutral,
                &metallic_zero,
                &roughness_half,
                &normal_flat,
                MaterialUniforms::lander(),
                "fallback",
            )?;
            base_material_bgs.insert("fallback".into(), bg);
        }
        let plume_albedo_view =
            upload_rgba_texture(device, queue, 1, 1, &[200, 210, 230, 255], "plume_albedo")?;
        let make_persistent_mat = |mat: MaterialUniforms, label: &str| {
            let ubuf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(label),
                contents: bytemuck::bytes_of(&mat),
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            });
            let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some(label),
                layout: &tex_bgl,
                entries: &[
                    wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(&plume_albedo_view) },
                    wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::Sampler(&sampler) },
                    wgpu::BindGroupEntry { binding: 2, resource: ubuf.as_entire_binding() },
                    wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(&detail_neutral) },
                    wgpu::BindGroupEntry { binding: 4, resource: wgpu::BindingResource::TextureView(&metallic_zero) },
                    wgpu::BindGroupEntry { binding: 5, resource: wgpu::BindingResource::TextureView(&roughness_half) },
                    wgpu::BindGroupEntry { binding: 6, resource: wgpu::BindingResource::TextureView(&normal_flat) },
                ],
            });
            (ubuf, bg)
        };
        let (bell_mat_ubuf, bell_mat_bg) = {
            let mat = MaterialUniforms::lander();
            let ubuf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("engine_bell_persistent"),
                contents: bytemuck::bytes_of(&mat),
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            });
            let (ba, bm, br, bn) = bell_tex_views.unwrap_or_else(|| {
                (
                    plume_albedo_view.clone(),
                    metallic_zero.clone(),
                    roughness_half.clone(),
                    normal_flat.clone(),
                )
            });
            let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("engine_bell_persistent"),
                layout: &tex_bgl,
                entries: &[
                    wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(&ba) },
                    wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::Sampler(&sampler) },
                    wgpu::BindGroupEntry { binding: 2, resource: ubuf.as_entire_binding() },
                    wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(&detail_neutral) },
                    wgpu::BindGroupEntry { binding: 4, resource: wgpu::BindingResource::TextureView(&bm) },
                    wgpu::BindGroupEntry { binding: 5, resource: wgpu::BindingResource::TextureView(&br) },
                    wgpu::BindGroupEntry { binding: 6, resource: wgpu::BindingResource::TextureView(&bn) },
                ],
            });
            (ubuf, bg)
        };
        let mut init_glow_mat = MaterialUniforms::plume();
        init_glow_mat.lighting_mode = 4.0;
        let (glow_mat_ubuf, glow_mat_bg) = make_persistent_mat(init_glow_mat, "engine_glow_persistent");
        let (plume_mat_ubuf, plume_mat_bg) = make_persistent_mat(MaterialUniforms::plume(), "vacuum_plume_persistent");
        base_material_bgs.insert("vacuum_plume".into(), plume_mat_bg.clone());

        let geo_detail = crate::geo_detail::GeoDetailGpu::build(
            device,
            queue,
            settings.detail_tex_res,
            gpu.bc_supported,
            aniso_u16,
        );
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("lookdev"),
            source: wgpu::ShaderSource::Wgsl(std::borrow::Cow::Borrowed(include_str!("shader.wgsl"))),
        });
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("lookdev-pl"),
            bind_group_layouts: &[&frame_bgl, &tex_bgl, &geo_detail.bgl],
            push_constant_ranges: &[],
        });
        let color_format = wgpu::TextureFormat::Rgba8UnormSrgb;
        let hdr_format = wgpu::TextureFormat::Rgba16Float;
        let color_msaa4 = gpu
            .adapter
            .get_texture_format_features(color_format)
            .flags
            .contains(wgpu::TextureFormatFeatureFlags::MULTISAMPLE_X4);
        let hdr_msaa4 = gpu
            .adapter
            .get_texture_format_features(hdr_format)
            .flags
            .contains(wgpu::TextureFormatFeatureFlags::MULTISAMPLE_X4);
        let depth_msaa4 = gpu
            .adapter
            .get_texture_format_features(wgpu::TextureFormat::Depth32Float)
            .flags
            .contains(wgpu::TextureFormatFeatureFlags::MULTISAMPLE_X4);
        let sample_count = if requested_msaa >= 4 && color_msaa4 && depth_msaa4 {
            4
        } else {
            1
        };
        let hdr_sample_count = if sample_count == 4 && hdr_msaa4 {
            4
        } else {
            1
        };
        // True reversed-Z floating-point depth eliminates far-zoom Z-fighting at 1,000-5,000 km.
        let depth_format = wgpu::TextureFormat::Depth32Float;

        let pso_cache = gpu.pipeline_cache.as_ref();
        let profile_pso = std::env::var("CISLUNAR_PROFILE_PSO")
            .ok()
            .is_some_and(|v| v == "1" || v.eq_ignore_ascii_case("true"));
        let t_pso_main = std::time::Instant::now();
        let make_main_pl = |label: &str, fmt: wgpu::TextureFormat, msaa: u32| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&pipeline_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_main"),
                    buffers: &[Vertex::layout()],
                    compilation_options: Default::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some("fs_main"),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: fmt,
                        blend: Some(wgpu::BlendState::REPLACE),
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                    compilation_options: Default::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    cull_mode: None,
                    front_face: wgpu::FrontFace::Ccw,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: depth_format,
                    depth_write_enabled: true,
                    depth_compare: wgpu::CompareFunction::GreaterEqual,
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState::default(),
                }),
                multisample: wgpu::MultisampleState { count: msaa, mask: !0, alpha_to_coverage_enabled: false },
                multiview: None,
                cache: pso_cache,
            })
        };
        let make_stencil_pl = |label: &str, fmt: wgpu::TextureFormat, msaa: u32| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&pipeline_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_main"),
                    buffers: &[Vertex::layout()],
                    compilation_options: Default::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some("fs_nac_stencil"),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: fmt,
                        blend: None,
                        write_mask: wgpu::ColorWrites::empty(),
                    })],
                    compilation_options: Default::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    cull_mode: None,
                    front_face: wgpu::FrontFace::Ccw,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: depth_format,
                    depth_write_enabled: false,
                    depth_compare: wgpu::CompareFunction::Always,
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState::default(),
                }),
                multisample: wgpu::MultisampleState { count: msaa, mask: !0, alpha_to_coverage_enabled: false },
                multiview: None,
                cache: pso_cache,
            })
        };
        let make_plume_pl = |label: &str, fmt: wgpu::TextureFormat, msaa: u32| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&pipeline_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_main"),
                    buffers: &[Vertex::layout()],
                    compilation_options: Default::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some("fs_main"),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: fmt,
                        blend: Some(wgpu::BlendState {
                            color: wgpu::BlendComponent {
                                // Mode 3/4 output pre-multiplied emissive RGB with alpha=0.0; One+One preserves full emission.
                                src_factor: wgpu::BlendFactor::One,
                                dst_factor: wgpu::BlendFactor::One,
                                operation: wgpu::BlendOperation::Add,
                            },
                            alpha: wgpu::BlendComponent::OVER,
                        }),
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                    compilation_options: Default::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    cull_mode: None,
                    front_face: wgpu::FrontFace::Ccw,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: depth_format,
                    depth_write_enabled: false,
                    depth_compare: wgpu::CompareFunction::GreaterEqual,
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState::default(),
                }),
                multisample: wgpu::MultisampleState { count: msaa, mask: !0, alpha_to_coverage_enabled: false },
                multiview: None,
                cache: pso_cache,
            })
        };

        // Deduplicated: underlay_pipeline_hdr had an identical descriptor to pipeline_hdr;
        // legacy sRGB (llo parity) pipelines are created lazily only when is_llo_parity renders.
        let pipeline_hdr = make_main_pl("lookdev-pipeline-hdr", hdr_format, hdr_sample_count);
        let stencil_mask_pipeline_hdr = make_stencil_pl("lookdev-nac-stencil-hdr", hdr_format, hdr_sample_count);
        let plume_pipeline_hdr = make_plume_pl("lookdev-plume-hdr", hdr_format, hdr_sample_count);
        let dt_main_hdr_ms = t_pso_main.elapsed().as_secs_f64() * 1e3;

        let t_pso_post = std::time::Instant::now();
        let sun_renderer = crate::sun::SunRenderer::new(device, hdr_format, depth_format, hdr_sample_count);
        let post_hdr = crate::post_hdr::PostHdrRenderer::new_cached(device, queue, 1280, 720, hdr_sample_count, color_format, pso_cache);
        let dt_post_ms = t_pso_post.elapsed().as_secs_f64() * 1e3;

        let shadow_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("lookdev-shadow"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_shadow"),
                buffers: &[Vertex::layout()],
                compilation_options: Default::default(),
            },
            fragment: None,
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None,
                front_face: wgpu::FrontFace::Ccw,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::LessEqual,
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: pso_cache,
        });

        // Earth pass initialized once; supports drop-in assets/earth/ packs (<= 24 MiB VRAM)
        // with automatic fallback to deterministic multi-pass synoptic weather baker.
        let earth_pass = {
            let (dummy_sky, _) = crate::earth::lookdev_sky_from_env();
            let shell_steps = settings.earth_shell_steps;
            let eu = crate::earth::EarthUniforms::build(&dummy_sky, Mat4::IDENTITY, DVec3::Z * MOON_RADIUS_M, 1.0, shell_steps);
            let t_pso_earth = std::time::Instant::now();
            let res = match crate::earth::build_earth_pass_msaa_hdr_cached(device, queue, assets_root, color_format, depth_format, &eu, sample_count, hdr_sample_count, pso_cache) {
                Ok(p) => Some(p),
                Err(e) => {
                    eprintln!("earth pass init warning (continuing without Earth): {e}");
                    None
                }
            };
            if profile_pso {
                eprintln!("[pso-profile] earth_pass={:.1} ms", t_pso_earth.elapsed().as_secs_f64() * 1e3);
            }
            res
        };

        // BSC5 starfield loaded & uploaded once (catalog kept for live UTC epoch star rotation).
        let (sky_epoch_init, _) = crate::earth::lookdev_sky_from_env();
        let last_star_jd_utc = sky_epoch_init.jd_utc;
        let (star_renderer, star_catalog) = {
            let p = assets_root.join(crate::stars::BSC5_REL);
            match crate::stars::load_bsc5(&p) {
                Ok(c) if !c.is_empty() => {
                    let instances = crate::stars::instances_at_jd(&c, last_star_jd_utc);
                    eprintln!("stars: cached {} (V <= {}) from {}", c.len(), crate::stars::MAX_VMAG, p.display());
                    (
                        Some(crate::stars::StarRenderer::new_msaa_hdr(device, color_format, depth_format, &instances, sample_count, hdr_sample_count)),
                        Some(c),
                    )
                }
                _ => (None, None),
            }
        };

        let t_pso_rocks = std::time::Instant::now();
        let rock_renderer = crate::rocks::RockRenderer::new_msaa_hdr_cached(
            device,
            &shader,
            &frame_bgl,
            &tex_bgl,
            &geo_detail.bgl,
            color_format,
            depth_format,
            wgpu::TextureFormat::Depth32Float,
            sample_count,
            hdr_sample_count,
            pso_cache,
        );
        let dt_rocks_ms = t_pso_rocks.elapsed().as_secs_f64() * 1e3;
        let pri_dust_renderer = crate::pri_dust::PriDustRenderer::new_msaa_hdr(device, color_format, depth_format, sample_count, hdr_sample_count);
        let post_aa_renderer = crate::vfx::PostAaRenderer::new(device, color_format);
        let blit_hud = BlitHudResources::new(device, color_format);
        let toroidal_cache = crate::toroidal::ToroidalCache::new();
        let pak_terrain_eval = toroidal_cache.height_pak_reader().map(|r| {
            std::sync::Arc::new(sim::terrain_eval::TerrainEval::new(
                crate::terrain_parity::PakHeightProvider::new(r),
                0.0,
                0.0,
                sim::terrain_eval::DEFAULT_LRU_CAPACITY,
            ))
        });
        let horizon_runner = crate::horizon_map::HorizonMapRunner::new(device);
        let global_ldem = moon_globe::GlobalLdem::load_preferred(assets_root).ok().map(std::sync::Arc::new);
        let global_sldem = moon_globe::GlobalSldem::load_optional(assets_root).map(std::sync::Arc::new);

        gpu.save_pipeline_cache();
        let pso_cache_status = if gpu.pipeline_cache.is_none() {
            "off"
        } else if gpu.pipeline_cache_loaded_bytes > 0 {
            "warm_hit"
        } else {
            "cold_saved"
        };
        if profile_pso {
            eprintln!(
                "[pso-profile] main_hdr={:.1} ms post_hdr={:.1} ms rocks={:.1} ms pso_cache={} loaded_bytes={} total_init={:.1} ms",
                dt_main_hdr_ms,
                dt_post_ms,
                dt_rocks_ms,
                pso_cache_status,
                gpu.pipeline_cache_loaded_bytes,
                t_init.elapsed().as_secs_f64() * 1e3
            );
        }
        eprintln!(
            "LookdevSession initialized once: adapter={:?} backend={:?} tier={} aniso={}x msaa={}x hdr_msaa={}x geo_detail={}² ({:.1} MiB) pso_cache={} in {:.1} ms",
            gpu.adapter_info.name,
            gpu.adapter_info.backend,
            settings.tier.as_str(),
            aniso_u16,
            sample_count,
            hdr_sample_count,
            geo_detail.size,
            geo_detail.vram_bytes as f64 / (1024.0 * 1024.0),
            pso_cache_status,
            t_init.elapsed().as_secs_f64() * 1e3
        );

        let nac_tier_budget = crate::nac_patch::nac_cache_budget_for_tier(gpu.settings.tier);
        Ok(Self {
            gpu,
            aniso_active: aniso_u16,
            sample_count,
            hdr_sample_count,
            hide_exterior_mesh: false,
            lander,
            uniform_buffer,
            frame_bgl,
            tex_bgl,
            shadow_res,
            shadow_res_csm,
            shadow_res_high_alt,
            _shadow_tex_single: shadow_tex_single,
            shadow_view_single,
            _shadow_tex_csm: shadow_tex_csm,
            shadow_view_csm,
            _shadow_tex_high_alt: shadow_tex_high_alt,
            shadow_view_high_alt,
            shadow_samp,
            shadow_dummy_view,
            horizon_dummy_view,
            sampler,
            globe_sampler,
            terrain_repeat_sampler,
            detail_neutral,
            metallic_zero,
            roughness_half,
            normal_flat,
            micro_regolith_packed_view,
            surface_detail_view,
            globe_normal,
            base_material_bgs,
            plume_albedo_view,
            shader,
            pipeline_layout,
            legacy_srgb_pipelines: None,
            pipeline_hdr,
            stencil_mask_pipeline_hdr,
            plume_pipeline_hdr,
            shadow_pipeline,
            geo_detail,
            sun_renderer,
            post_hdr,
            earth_pass,
            star_renderer,
            star_catalog,
            last_star_jd_utc,
            rock_renderer,
            pri_dust_renderer,
            post_aa_renderer,
            blit_hud,
            toroidal_cache,
            pak_terrain_eval,
            horizon_runner,
            global_ldem,
            global_sldem,
            nac_patches: {
                let mut c = crate::nac_patch::NacPatchCache::new(
                    assets_root,
                    nac_tier_budget,
                );
                if let Ok(pd) = std::env::var("CISLUNAR_PAK_DIR") {
                    c.add_search_dir(std::path::PathBuf::from(pd).join("nac"));
                }
                if let Ok(nd) = std::env::var("CISLUNAR_NAC_DIR") {
                    c.add_search_dir(std::path::PathBuf::from(nd));
                }
                if std::env::var("CISLUNAR_DISABLE_NAC").ok().as_deref() == Some("1") {
                    c.set_enabled(false);
                }
                c
            },
            offscreen: None,
            color_format,
            depth_format,
            coarse_globe_cache: None,
            globe_gpu_cache: None,
            globe_gpu_static_cache: None,
            local_collar_cache: None,
            collar_worker_rx: None,
            collar_worker_in_flight_key: None,
            collar_gpu_cache: None,
            l8_tile_cache: std::collections::HashMap::new(),
            collar_cache_hits: 0,
            collar_cache_misses: 0,
            collar_cache_skipped: 0,
            wac_global_albedo_view: None,
            wac_global_albedo_deshaded_view: None,
            orbital_globe_cache: None,
            flat_gray_albedo_view: None,
            surround_albedo_cache: None,
            rock_world_cache: None,
            rock_worker_rx: None,
            rock_worker_in_flight_q: None,
            prev_eye_world: None,
            rock_gpu_cache: None,
            rock_cpu_cache: None,
            lander_gpu_meshes: Vec::new(),
            bell_gpu_mesh: None,
            gimbal_collar_gpu_mesh: None,
            tvc_struts_gpu_mesh: None,
            rolses_gpu_mesh: None,
            cached_lander_split: None,
            cached_debris_meshes: None,
            craft_debris_groups: init_debris_groups,
            craft_body_origin_y_m: init_body_y,
            craft_model_config: init_model_cfg,
            craft_rigging: init_rigging,
            active_craft_id: init_craft_id,
            rigging_joint_values: Vec::new(),
            leg_compression_m: [0.0; 6],
            static_fire_cutaway: false,
            nozzle_thermal_override: None,
            glow_gpu_mesh: None,
            plume_gpu_mesh: None,
            glow_mat_ubuf,
            glow_mat_bg,
            plume_mat_ubuf,
            plume_mat_bg,
            bell_mat_ubuf,
            bell_mat_bg,
            active_collar_tier: None,
            active_globe_band: None,
            craft_rcs_mounts: Vec::new(),
            craft_prv_vents: Vec::new(),
            crash_render: None,
            runtime_settings: LookdevRuntimeSettings::default(),
        })
    }

    /// Return the currently loaded craft package ID.
    pub fn active_craft_id(&self) -> &str {
        &self.active_craft_id
    }

    /// Update live `rigging.toml` joint values and per-leg telescoping crush-core compression (m).
    pub fn set_rigging_pose(&mut self, joint_values: Vec<(String, f32)>, leg_compression_m: [f32; 6]) {
        self.rigging_joint_values = joint_values;
        self.leg_compression_m = leg_compression_m;
    }

    /// Supply live 24-ring 1D axial nozzle thermal state (outer wall K, inner liner K, peak wall K).
    pub fn set_nozzle_thermal(
        &mut self,
        temp_k: [f32; 24],
        inner_temp_k: [f32; 24],
        peak_temp_k: [f32; 24],
    ) {
        self.nozzle_thermal_override = Some((temp_k, inner_temp_k, peak_temp_k));
    }

    /// Toggle isolated static-fire cutaway (hides occluding body/skirt meshes, keeps bell+collar+EMAs).
    pub fn set_static_fire_cutaway(&mut self, enabled: bool) {
        self.static_fire_cutaway = enabled;
    }

    /// Clear explicit 24-ring nozzle thermal override (falls back to `bell_heat` scalar).
    pub fn clear_nozzle_thermal(&mut self) {
        self.nozzle_thermal_override = None;
    }

    /// Dynamically load and bind a `CraftPackage`'s 3D model, PBR textures/materials, rigging,
    /// RCS/PRV mounts, and breakup debris groups with zero leftover state from previous crafts.
    pub fn set_craft_hardpoint_mounts(&mut self, pkg: &sim::craft::CraftPackage) {
        self.craft_rcs_mounts = plume::rcs_mounts_from_craft(pkg);
        self.craft_prv_vents = plume::vent_mounts_from_craft(pkg);
        self.craft_debris_groups = pkg.manifest.debris_groups.clone();
        self.craft_body_origin_y_m = pkg.manifest.body_origin_y_m;
        self.craft_model_config = pkg.model_config.clone();
        self.craft_rigging = pkg.rigging.clone();
        self.rigging_joint_values.clear();
        self.leg_compression_m = [0.0; 6];
        self.cached_debris_meshes = None;

        if self.active_craft_id != pkg.manifest.id {
            if let Ok(new_lander) = lander::load_craft_model(pkg) {
                let device = &self.gpu.device;
                let queue = &self.gpu.queue;
                // Keep non-craft persistent bind groups ("fallback", "vacuum_plume") and replace craft materials cleanly.
                let fallback_bg = self.base_material_bgs.get("fallback").cloned();
                let plume_bg = self.base_material_bgs.get("vacuum_plume").cloned();
                self.base_material_bgs.clear();
                if let Some(bg) = fallback_bg {
                    self.base_material_bgs.insert("fallback".into(), bg);
                }
                if let Some(bg) = plume_bg {
                    self.base_material_bgs.insert("vacuum_plume".into(), bg);
                }
                let bell_mat_name = pkg
                    .model_config
                    .engine_bell_split
                    .as_ref()
                    .map(|r| r.material.as_str())
                    .filter(|s| !s.is_empty())
                    .unwrap_or(new_lander.primary_material.as_str());
                let mut bell_views: Option<(wgpu::TextureView, wgpu::TextureView, wgpu::TextureView, wgpu::TextureView)> = None;
                for mspec in &new_lander.materials {
                    let stem = mspec.name.as_str();
                    let metallic_view = mspec
                        .metallic_path
                        .as_ref()
                        .and_then(|p| load_rgba8(p).ok())
                        .and_then(|(w, h, px)| upload_rgba_texture_linear(device, queue, w, h, &px, &format!("{stem}_m")).ok())
                        .unwrap_or_else(|| {
                            let mv = (mspec.metallic_factor.clamp(0.0, 1.0) * 255.0).round() as u8;
                            make_solid_rgba_view(device, queue, [mv, mv, mv, 255], &format!("{stem}_ms")).unwrap()
                        });
                    let roughness_view = mspec
                        .roughness_path
                        .as_ref()
                        .and_then(|p| load_rgba8(p).ok())
                        .and_then(|(w, h, px)| upload_rgba_texture_linear(device, queue, w, h, &px, &format!("{stem}_r")).ok())
                        .unwrap_or_else(|| {
                            let rv = (mspec.roughness_factor.clamp(0.0, 1.0) * 255.0).round() as u8;
                            make_solid_rgba_view(device, queue, [rv, rv, rv, 255], &format!("{stem}_rs")).unwrap()
                        });
                    let normal_view = mspec
                        .normal_path
                        .as_ref()
                        .and_then(|p| load_rgba8(p).ok())
                        .and_then(|(w, h, px)| upload_rgba_texture_linear(device, queue, w, h, &px, &format!("{stem}_n")).ok())
                        .unwrap_or_else(|| {
                            make_solid_rgba_view(device, queue, [128, 128, 255, 255], &format!("{stem}_nf")).unwrap()
                        });
                    let albedo_view = mspec
                        .albedo_path
                        .as_ref()
                        .and_then(|p| load_rgba8(p).ok())
                        .and_then(|(w, h, px)| upload_rgba_texture(device, queue, w, h, &px, stem).ok())
                        .unwrap_or_else(|| {
                            upload_rgba_texture(device, queue, 1, 1, &mspec.base_color_rgba, stem).unwrap()
                        });
                    let bg = make_material_bind_group(
                        device,
                        queue,
                        &self.tex_bgl,
                        &self.sampler,
                        &albedo_view,
                        &self.detail_neutral,
                        &metallic_view,
                        &roughness_view,
                        &normal_view,
                        MaterialUniforms::lander(),
                        stem,
                    );
                    if stem == bell_mat_name || bell_views.is_none() {
                        bell_views = Some((albedo_view, metallic_view, roughness_view, normal_view));
                    }
                    self.base_material_bgs.insert(mspec.name.clone(), bg);
                }
                if let Some((ba, bm, br, bn)) = bell_views {
                    self.bell_mat_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                        label: Some("engine_bell_persistent"),
                        layout: &self.tex_bgl,
                        entries: &[
                            wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(&ba) },
                            wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::Sampler(&self.sampler) },
                            wgpu::BindGroupEntry { binding: 2, resource: self.bell_mat_ubuf.as_entire_binding() },
                            wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(&self.detail_neutral) },
                            wgpu::BindGroupEntry { binding: 4, resource: wgpu::BindingResource::TextureView(&bm) },
                            wgpu::BindGroupEntry { binding: 5, resource: wgpu::BindingResource::TextureView(&br) },
                            wgpu::BindGroupEntry { binding: 6, resource: wgpu::BindingResource::TextureView(&bn) },
                        ],
                    });
                }
                self.lander = new_lander;
                self.cached_lander_split = None;
                self.lander_gpu_meshes.clear();
                self.bell_gpu_mesh = None;
                self.gimbal_collar_gpu_mesh = None;
                self.tvc_struts_gpu_mesh = None;
        self.rolses_gpu_mesh = None;
                self.active_craft_id = pkg.manifest.id.clone();
            }
        }
    }

    /// Set optional post-crash debris & vacuum deflagration render state (`None` for normal flight).
    pub fn set_crash_render_state(&mut self, state: Option<CrashRenderState>) {
        self.crash_render = state;
    }

    /// Return (hits, misses, altitude_skipped) counters for the local landing collar cache.
    pub fn gpu(&self) -> &GpuContext {
        &self.gpu
    }

    pub fn sample_count(&self) -> u32 {
        self.sample_count
    }

    pub fn collar_cache_stats(&self) -> (u64, u64, u64) {
        (
            self.collar_cache_hits,
            self.collar_cache_misses,
            self.collar_cache_skipped,
        )
    }

    /// Sample ground elevation (metres relative to MOON_RADIUS_M) at any lunar (lat_deg, lon_east_deg)
    /// using the same global L8 `.pak` -> SLDEM -> LDEM chain used by rendering and physics.
    /// Hide the craft's own exterior mesh (used in IVA Virtual Cockpit window views).
    pub fn set_hide_exterior_mesh(&mut self, hide: bool) {
        self.hide_exterior_mesh = hide;
    }

    pub fn sample_ground_h_m(&self, lat_deg: f64, lon_east_deg: f64) -> f64 {
        let lat = lat_deg.to_radians();
        let lon = lon_east_deg.to_radians();
        let dir = [lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()];
        self.pak_terrain_eval
            .as_ref()
            .map(|te| te.eval_height_only_m(dir).0 as f64)
            .or_else(|| {
                self.global_sldem
                    .as_ref()
                    .and_then(|g| g.try_height_m(lon_east_deg, lat_deg).map(|h| h as f64))
            })
            .or_else(|| {
                self.global_ldem
                    .as_ref()
                    .map(|g| g.height_m(lon_east_deg, lat_deg) as f64)
            })
            .unwrap_or(-1_765.0)
    }

    /// Access the live L8 .pak `TerrainEval` used by the GPU renderer so headless/live 6-DOF
    /// physics runs against the exact same global lunar DEM + sparse crater bowls.
    pub fn create_pak_terrain_eval(
        &self,
        site_lat_deg: f64,
        site_lon_east_deg: f64,
    ) -> Option<sim::terrain_eval::TerrainEval<crate::terrain_parity::PakHeightProvider>> {
        self.toroidal_cache.height_pak_reader().map(|r| {
            sim::terrain_eval::TerrainEval::new(
                crate::terrain_parity::PakHeightProvider::new(r),
                site_lat_deg,
                site_lon_east_deg,
                sim::terrain_eval::DEFAULT_LRU_CAPACITY,
            )
        })
    }


    /// Measure exact signed clearance (mm) of all 6 hexagonal footpads above the GPU-displaced
    /// rendered collar triangles AND max CPU-vs-GPU terrain delta (mm) at a settled 6-DOF pose.
    pub fn measure_settled_gpu_clearance(
        &mut self,
        pos_mci: [f64; 3],
        quat_body_to_mci: [f64; 4],
    ) -> Option<([f64; 6], f64)> {
        let te = self.pak_terrain_eval.as_ref()?;
        let r_len = (pos_mci[0] * pos_mci[0] + pos_mci[1] * pos_mci[1] + pos_mci[2] * pos_mci[2]).sqrt().max(1.0);
        let dir = DVec3::new(pos_mci[0] / r_len, pos_mci[1] / r_len, pos_mci[2] / r_len);
        let lat_deg = dir.y.clamp(-1.0, 1.0).asin().to_degrees();
        let lon_east_deg = dir.z.atan2(dir.x).to_degrees();
        let lon_0_360 = lon_east_deg.rem_euclid(360.0);
        // Build the exact same near-field L8-aligned f64 Touchdown collar mesh used in Close/Cutoff renders
        let td_levels = moon_globe::CollarTier::Touchdown.levels();
        let (mut mesh, mut pos64, tj) = if let Some(ref ldem) = self.global_ldem {
            moon_globe::build_dyadic_collar_with_tjunctions(
                ldem,
                self.global_sldem.as_deref(),
                None,
                lat_deg,
                lon_0_360,
                td_levels,
            ).ok()?
        } else {
            return None;
        };
        if let Some(pak_reader) = self.toroidal_cache.height_pak_reader() {
            let max_outer_deg = td_levels.last().map(|l| l.1).unwrap_or(1.125);
            let _ = align_collar_to_pyramid_fast(
                &mut mesh,
                &mut pos64,
                dir,
                max_outer_deg,
                &pak_reader,
                &mut self.l8_tile_cache,
            );
            moon_globe::recompute_collar_normals_and_resnap(&mut mesh, &mut pos64, &tj);
        } else {
            for (v, p64) in mesh.vertices.iter_mut().zip(pos64.iter_mut()) {
                let d = DVec3::from_array(*p64);
                let rl = d.length().max(1.0);
                let du = d / rl;
                let ang = du.dot(dir).clamp(-1.0, 1.0).acos();
                let dist_m = ang * MOON_RADIUS_M;
                if dist_m <= COLLAR_ALIGN_FADE_END_M {
                    let w = if dist_m <= COLLAR_ALIGN_FULL_M {
                        1.0
                    } else {
                        let t = ((dist_m - COLLAR_ALIGN_FULL_M)
                            / (COLLAR_ALIGN_FADE_END_M - COLLAR_ALIGN_FULL_M))
                            .clamp(0.0, 1.0);
                        1.0 - t * t * (3.0 - 2.0 * t)
                    };
                    let h_pak = te.eval_dem_height_m([du.x, du.y, du.z]).0 as f64;
                    let r_target = MOON_RADIUS_M + h_pak;
                    let r_new = rl + (r_target - rl) * w;
                    let np = du * r_new;
                    *p64 = [np.x, np.y, np.z];
                    v.position = [np.x as f32, np.y as f32, np.z as f32];
                }
            }
        }
        let eye_out = dir * (r_len + 10.0);
        let q = quat_body_to_mci;
        let rot = |v: [f64; 3]| -> [f64; 3] {
            let tx = 2.0 * (q[2] * v[2] - q[3] * v[1]);
            let ty = 2.0 * (q[3] * v[0] - q[1] * v[2]);
            let tz = 2.0 * (q[1] * v[1] - q[2] * v[0]);
            [
                v[0] + q[0] * tx + (q[2] * tz - q[3] * ty),
                v[1] + q[0] * ty + (q[3] * tx - q[1] * tz),
                v[2] + q[0] * tz + (q[1] * ty - q[2] * tx),
            ]
        };
        let mut clear_mm = [0.0_f64; 6];
        let mut max_cpu_gpu_diff_mm = 0.0_f64;
        for (i, fp_body) in sim::constants::FOOTPADS_BODY_M.iter().enumerate() {
            // Footpad sole bottom is at z_body - 0.16 m
            let sole_body = [fp_body[0], fp_body[1], fp_body[2] - 0.16];
            let sole_w = rot(sole_body);
            let p_sole = DVec3::new(
                pos_mci[0] + sole_w[0],
                pos_mci[1] + sole_w[1],
                pos_mci[2] + sole_w[2],
            );
            let sole_r = p_sole.length();
            let pad_dir = p_sole / sole_r.max(1.0);
            if let Some(r_gpu) = rendered_collar_surface_radius_at_dir(
                &pos64,
                &mesh.indices,
                pad_dir,
                eye_out,
                10.0,
            ) {
                clear_mm[i] = (sole_r - r_gpu) * 1000.0;
                let r_cpu = MOON_RADIUS_M + te.eval_height_only_m([pad_dir.x, pad_dir.y, pad_dir.z]).0 as f64;
                max_cpu_gpu_diff_mm = max_cpu_gpu_diff_mm.max((r_gpu - r_cpu).abs() * 1000.0);
            }
        }
        Some((clear_mm, max_cpu_gpu_diff_mm))
    }

    /// Pre-warm the fixed 2-slot live toroidal atlas before frame 0 timing starts.
    pub fn prewarm_toroidal(&mut self, eye_mci: DVec3) {
        self.toroidal_cache.prewarm_live(
            &self.gpu.device,
            &self.gpu.queue,
            [eye_mci.x, eye_mci.y, eye_mci.z],
        );
    }

    pub fn render_frame(&mut self, req: LookdevRequest<'_>) -> Result<LookdevFrame, LookdevError> {
        let (frame_opt, _) = self.render_frame_core(req, None, None, None, true)?;
        Ok(frame_opt.expect("sync render_frame returns LookdevFrame"))
    }

    /// High-FPS live rendering path: renders on GPU (with optional 4x MSAA + GPU HUD composite),
    /// blits directly to the native wgpu swapchain if provided, and streams GPU->CPU readback
    /// through a 3-slot async staging ring so the GPU is not stalled synchronously every frame.
    pub fn render_frame_live(
        &mut self,
        req: LookdevRequest<'_>,
        hud: Option<(u32, u32, &[u8])>,
        surface: Option<(&wgpu::Surface<'_>, &wgpu::SurfaceConfiguration)>,
        capture_frame_index: Option<usize>,
    ) -> Result<LiveFrameResult, LookdevError> {
        let (_, live) = self.render_frame_core(req, hud, surface, capture_frame_index, false)?;
        Ok(live)
    }

    /// Drain all in-flight frames from the 3-slot async readback ring (call before closing ffmpeg stdin).
    pub fn drain_readback_ring(&mut self) -> Result<Vec<CompletedReadback>, LookdevError> {
        if let Some(off) = self.offscreen.as_mut() {
            off.drain_all(&self.gpu.device)
        } else {
            Ok(Vec::new())
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn render_frame_core(
        &mut self,
        req: LookdevRequest<'_>,
        hud: Option<(u32, u32, &[u8])>,
        surface: Option<(&wgpu::Surface<'_>, &wgpu::SurfaceConfiguration)>,
        capture_frame_index: Option<usize>,
        sync_readback: bool,
    ) -> Result<(Option<LookdevFrame>, LiveFrameResult), LookdevError> {
        let t_frame = std::time::Instant::now();
        let mut timings = FrameStageTimings::default();
        let device = &self.gpu.device;
        let queue = &self.gpu.queue;
        let settings = self.gpu.settings.clone();
        if req.width == 0 || req.height == 0 { return Err(LookdevError::Image("invalid zero render target dimensions".into())); }
        let lander = &self.lander;
        let is_llo_parity = matches!(req.view, LookdevView::LowLunarOrbit)
            && req.camera_override.is_none()
            && req.live_sim_pose.is_none();
        let mut geo_u = if is_llo_parity {
            crate::geo_detail::GeoDetailUniforms::legacy_llo_parity()
        } else {
            crate::geo_detail::GeoDetailUniforms::hdr_for_settings(&settings)
        };
        if !is_llo_parity && self.hide_exterior_mesh {
            // Tighten mip sharpness + regolith detail contrast inside IVA Virtual Cockpit exterior window camera
            // (applied via exp2(geo.params0.w) in shader.wgsl; strictly gated off for LLO parity).
            geo_u.params0[3] = (geo_u.params0[3] - 0.55).clamp(-1.0, 0.0);
            geo_u.params0[1] = (geo_u.params0[1] * 1.35).min(1.6);
        }
        self.geo_detail.update_uniforms(queue, &geo_u);
        // Phase 12 Stage 2: Single-source-of-truth regional LROC NAC patch (GPU R32Float + BC4 & CPU TerrainEval).
        // Strictly disabled for LLO parity so 100 km LLO stays bit-identical.
        if is_llo_parity || !self.nac_patches.is_enabled() {
            self.geo_detail.set_nac_patch(device, queue, None, false);
            if let Some(te) = &self.pak_terrain_eval {
                te.set_nac_patch(None);
            }
        } else {
            let (nac_lat, nac_lon) = if let Some(ref pose) = req.live_sim_pose {
                let p = pose.lander_origin_mci;
                let r = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt().max(1.0);
                let lat = (p[1] / r).clamp(-1.0, 1.0).asin().to_degrees();
                let lon = p[2].atan2(p[0]).to_degrees();
                (lat, lon)
            } else if let Some(cam) = req.camera_override {
                let p = if cam.target.length() > 100_000.0 { cam.target } else { cam.eye };
                let r = p.length().max(1.0);
                let lat = (p.y / r).clamp(-1.0, 1.0).asin().to_degrees();
                let lon = p.z.atan2(p.x).to_degrees();
                (lat, lon)
            } else {
                lookdev_site_deg()
            };
            let active_patch = self
                .nac_patches
                .get_or_load_for_coord(nac_lat, nac_lon)
                .cloned();
            let wac_tint = std::env::var("CISLUNAR_DISABLE_WAC_TINT").ok().as_deref() != Some("1");
            self.geo_detail
                .set_nac_patch(device, queue, active_patch.as_ref(), wac_tint);
            if let Some(te) = &self.pak_terrain_eval {
                te.set_nac_patch(active_patch.as_ref().map(|p| p.to_sim_height_patch()));
            }
        }

        let (sky, _sky_label) = if !is_llo_parity {
            if let Some(jd) = self.runtime_settings.epoch_jd_utc {
                (sim::ephemeris::lunar_sky(jd), "runtime-epoch".to_string())
            } else {
                crate::earth::lookdev_sky_from_env()
            }
        } else {
            crate::earth::lookdev_sky_from_env()
        };
        if !is_llo_parity && (sky.jd_utc - self.last_star_jd_utc).abs() > (60.0 / 86_400.0) {
            if let (Some(stars), Some(cat)) = (&mut self.star_renderer, &self.star_catalog) {
                let instances = crate::stars::instances_at_jd(cat, sky.jd_utc);
                stars.update_instances(queue, &instances);
                self.last_star_jd_utc = sky.jd_utc;
            }
        }

    let (eye, target, z_near, fovy_deg, sun_dir, ambient, exposure) = match req.view {
        LookdevView::EarthLimb => {
            let e = DVec3::from_array(sky.earth_dir).normalize();
            let s = DVec3::from_array(sky.sun_dir).normalize();
            // Choose limb-up perpendicular to Earth direction toward the sunlit lunar hemisphere
            // so the curved lunar horizon sits HORIZONTALLY along the bottom (Apollo 8 Earthrise)
            // with crisp cross-lit craters and Earth rising cleanly above the limb.
            let s_perp = s - e * s.dot(e);
            let up_limb = if s_perp.length() > 1e-3 {
                s_perp.normalize()
            } else {
                let mut u = DVec3::Y - e * DVec3::Y.dot(e);
                if u.length() < 1e-6 {
                    u = DVec3::Z - e * DVec3::Z.dot(e);
                }
                u.normalize()
            };
            // ~120 km orbital altitude above the sunlit lunar limb, stepped back along -e so the
            // curved horizontal lunar limb fills the bottom ~42% of the frame with normal mid-range LOD.
            let eye = up_limb * (MOON_RADIUS_M * 1.058) - e * (MOON_RADIUS_M * 0.36);
            let look = (e - up_limb * 0.085).normalize();
            // NOVA_EARTH_AIM=1 points the judgment camera directly at Earth itself.
            let look = if std::env::var("NOVA_EARTH_AIM").as_deref() == Ok("1") {
                (DVec3::from_array(sky.earth_dir) * sky.earth_distance_m - eye).normalize()
            } else {
                look
            };
            let target = eye + look * (MOON_RADIUS_M * 3.0);
            let sun = Vec3::from_array(sky.sun_dir.map(|v| v as f32)).normalize();
            let fovy = std::env::var("NOVA_EARTH_FOVY")
                .ok()
                .and_then(|v| v.parse::<f32>().ok())
                .filter(|v| *v > 1.0 && *v < 120.0)
                .unwrap_or(20.0_f32);
            (eye, target, 1_000.0_f32, fovy, sun, 0.0083_f32, 1.55_f32)
        }
        LookdevView::NearField | LookdevView::NearFieldLowSun => {
            // Mid-altitude above Reiner Gamma (~12 km up, ~24 km east).
            let lat = lookdev_site_deg().0.to_radians();
            let lon = lookdev_site_deg().1.to_radians();
            let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let site_r = MOON_RADIUS_M - 1_765.0;
            let surface = dir * site_r;
            let east = DVec3::new(-dir.z, 0.0, dir.x).normalize();
            let north = dir.cross(east).normalize();
            let eye = surface + dir * 12_000.0 + east * 24_000.0 + north * 2_500.0;
            let target = surface + east * (-500.0);
            // Default: fixed look-dev key light (judgment frames). Simulated sun
            // only when NOVA_LOOKDEV_SIM_SUN=1 (explicit time check; may be night).
            let face = Vec3::new(dir.x as f32, dir.y as f32, dir.z as f32).normalize();
            let sun = if matches!(req.view, LookdevView::NearFieldLowSun) {
                let off = Vec3::new(0.32, 0.20, -0.14);
                let tangent = (off - face * off.dot(face)).normalize();
                let elev = 15.0_f32.to_radians();
                let s = (face * elev.sin() + tangent * elev.cos()).normalize();
                eprintln!("lookdev near_lowsun sun: 15deg elevation verification key-light site_dot={:.3}", s.dot(face));
                s
            } else if std::env::var("NOVA_LOOKDEV_SIM_SUN").as_deref() == Ok("1") {
                let s = Vec3::from_array(sky.sun_dir.map(|v| v as f32)).normalize();
                eprintln!(
                    "lookdev near sun: SIMULATED (NOVA_LOOKDEV_SIM_SUN=1) dir={s:?} site_dot={:.3}",
                    s.dot(face)
                );
                s
            } else {
                eprintln!("lookdev near sun: key-light (set NOVA_LOOKDEV_SIM_SUN=1 for simulated)");
                (face + Vec3::new(0.32, 0.20, -0.14)).normalize()
            };
            (eye, target, 150.0_f32, 46.0_f32, sun, 0.0083_f32, 2.55_f32)
        }
        LookdevView::NearFieldLowSunUpright => {
            // Step 8c: Upright 0-deg-roll horizon-horizontal view at ~12 km alt, 10 deg cross-lit sun.
            let lat = lookdev_site_deg().0.to_radians();
            let lon = lookdev_site_deg().1.to_radians();
            let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let site_r = MOON_RADIUS_M - 1_765.0;
            let surface = dir * site_r;
            let east = DVec3::new(-dir.z, 0.0, dir.x).normalize();
            let north = dir.cross(east).normalize();
            let eye = surface + dir * 12_000.0 + east * 24_000.0 + north * 2_500.0;
            let target = surface + east * (-500.0);
            let face = Vec3::new(dir.x as f32, dir.y as f32, dir.z as f32).normalize();
            let east_f = Vec3::new(east.x as f32, east.y as f32, east.z as f32).normalize();
            let north_f = Vec3::new(north.x as f32, north.y as f32, north.z as f32).normalize();
            let elev = 10.0_f32.to_radians();
            // Cross-lit from camera-left (+north/-east) so crater shadows stretch cleanly across the frame.
            let side = (-east_f * 0.25 + north_f * 0.97).normalize();
            let sun = (face * elev.sin() + side * elev.cos()).normalize();
            eprintln!("lookdev near_lowsun_upright: 0deg-roll, 10deg elev cross-lit sun site_dot={:.3}", sun.dot(face));
            (eye, target, 150.0_f32, 46.0_f32, sun, 0.0083_f32, 2.75_f32)
        }
        LookdevView::LowSunLimb => {
            let (site_lat, site_lon) = lookdev_site_deg();
            let lat = site_lat.to_radians();
            let lon = site_lon.to_radians();
            let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let east = DVec3::new(-dir.z, 0.0, dir.x).normalize();
            let north = dir.cross(east).normalize();
            let eye = dir * (MOON_RADIUS_M + 100_000.0);
            let target = dir * MOON_RADIUS_M + east * 320_000.0 + north * 75_000.0;
            let face = Vec3::new(dir.x as f32, dir.y as f32, dir.z as f32).normalize();
            let east_f = Vec3::new(east.x as f32, east.y as f32, east.z as f32).normalize();
            let north_f = Vec3::new(north.x as f32, north.y as f32, north.z as f32).normalize();
            let elev = 10.0_f32.to_radians();
            let side = (-east_f * 0.45 + north_f * 0.89).normalize();
            let sun = (face * elev.sin() + side * elev.cos()).normalize();
            eprintln!("lookdev lowsun_limb sun: 10 deg elev, grazing orbital limb");
            (eye, target, 200.0_f32, 42.0_f32, sun, 0.0083_f32, 2.80_f32)
        }
        LookdevView::LowLunarOrbit => {
            // Judgment-only ~100 km oblique over Reiner Gamma (not accepted orbital).
            let lat = lookdev_site_deg().0.to_radians();
            let lon = lookdev_site_deg().1.to_radians();
            let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let site_r = MOON_RADIUS_M - 1_765.0;
            let surface = dir * site_r;
            let east = DVec3::new(-dir.z, 0.0, dir.x).normalize();
            let north = dir.cross(east).normalize();
            let eye = surface + dir * 100_000.0 + east * 80_000.0 + north * 12_000.0;
            let target = surface + east * (-2_000.0);
            let face = Vec3::new(dir.x as f32, dir.y as f32, dir.z as f32).normalize();
            let sun = if std::env::var("NOVA_LOOKDEV_SIM_SUN").as_deref() == Ok("1") {
                let s = Vec3::from_array(sky.sun_dir.map(|v| v as f32)).normalize();
                eprintln!("lookdev llo sun: SIMULATED site_dot={:.3}", s.dot(face));
                s
            } else {
                eprintln!("lookdev llo sun: key-light");
                (face + Vec3::new(0.32, 0.20, -0.14)).normalize()
            };
            (eye, target, 800.0_f32, 42.0_f32, sun, 0.0083_f32, 2.45_f32)
        }
        LookdevView::CloseField => {
            // Below High Gate (~2.5 km): NAC 2 m relief should clearly read.
            let lat = lookdev_site_deg().0.to_radians();
            let lon = lookdev_site_deg().1.to_radians();
            let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let site_r = MOON_RADIUS_M - 1_765.0;
            let surface = dir * site_r;
            let east = DVec3::new(-dir.z, 0.0, dir.x).normalize();
            let north = dir.cross(east).normalize();
            let eye = surface + dir * 2_500.0 + east * 1_800.0 + north * 400.0;
            let target = surface + east * 200.0;
            let face = Vec3::new(dir.x as f32, dir.y as f32, dir.z as f32).normalize();
            let sun = if std::env::var("NOVA_LOOKDEV_SIM_SUN").as_deref() == Ok("1") {
                let s = Vec3::from_array(sky.sun_dir.map(|v| v as f32)).normalize();
                eprintln!(
                    "lookdev close sun: SIMULATED (NOVA_LOOKDEV_SIM_SUN=1) site_dot={:.3}",
                    s.dot(face)
                );
                s
            } else {
                eprintln!("lookdev close sun: key-light");
                (face + Vec3::new(0.35, 0.18, -0.12)).normalize()
            };
            (eye, target, 5.0_f32, 50.0_f32, sun, 0.0083_f32, 2.05_f32)
        }
        LookdevView::LanderPad | LookdevView::LanderPadCrosslit => {
            // Whole lander in frame, large enough to read hull + bell.
            // Mesh Y: feet~0 .. top~4.4 m at origin; feet sit at PAD_HOVER_M.
            let lat = lookdev_site_deg().0.to_radians();
            let lon = lookdev_site_deg().1.to_radians();
            let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            // Step 9d: LanderPadCrosslit sits directly on the SLDEM surface (hover=0.0) so its
            // 15-deg cross-lit shadow sweeps cleanly across the sunlit regolith in frame;
            // LanderPad keeps PAD_HOVER_M (14.0 m) so step9c_pad.png stays unchanged.
            let is_crosslit = matches!(req.view, LookdevView::LanderPadCrosslit);
            let site_r = if is_crosslit { MOON_RADIUS_M - 1_767.9 } else { MOON_RADIUS_M - 1_765.0 };
            let surface = dir * site_r;
            let east = DVec3::new(-dir.z, 0.0, dir.x).normalize();
            let north = dir.cross(east).normalize();
            let hover = if is_crosslit { 0.0 } else { PAD_HOVER_M };
            let mid = hover + 2.2; // mid-body
            // ~18 m out, slightly above mid-body; look at mid-body (not under the feet).
            let eye = surface + dir * (mid + 3.5) + east * 16.0 + north * 8.0;
            let target = surface + dir * mid;
            let face = Vec3::new(dir.x as f32, dir.y as f32, dir.z as f32).normalize();
            let east_f = Vec3::new(east.x as f32, east.y as f32, east.z as f32).normalize();
            let north_f = Vec3::new(north.x as f32, north.y as f32, north.z as f32).normalize();
            let sun = if std::env::var("NOVA_LOOKDEV_SIM_SUN").as_deref() == Ok("1") {
                let s = Vec3::from_array(sky.sun_dir.map(|v| v as f32)).normalize();
                eprintln!(
                    "lookdev pad sun: SIMULATED (NOVA_LOOKDEV_SIM_SUN=1) site_dot={:.3}",
                    s.dot(face)
                );
                s
            } else if matches!(req.view, LookdevView::LanderPadCrosslit) {
                // Cross-lit verification sun: 15° elevation, 90° azimuth off horizontal camera vector (16E, 8N).
                let elev = 15.0_f32.to_radians();
                let side = (-east_f * 8.0 + north_f * 16.0).normalize();
                eprintln!("lookdev pad_crosslit sun: 15 deg elev, 90 deg cross-lit azimuth");
                (face * elev.sin() + side * elev.cos()).normalize()
            } else {
                // Camera is from +east/+north: key light in that hemisphere so the
                // camera-facing hull stays lit (accepted pad presentation).
                eprintln!("lookdev pad sun: key-light (camera hemisphere)");
                (face * 0.45 + east_f * 0.85 + north_f * 0.40).normalize()
            };
            // Step 9: Unified EV / restrained auto-exposure policy across all close surface views.
            let sun_elev = sun.dot(face).clamp(-1.0, 1.0).asin();
            let pad_exp = crate::vfx::unified_surface_exposure(sun_elev);
            eprintln!(
                "unified EV exposure: view={:?} sun_elev={:.1}deg exposure={:.3}",
                req.view,
                sun_elev.to_degrees(),
                pad_exp
            );
            (eye, target, 0.45_f32, 40.0_f32, sun, 0.0083_f32, pad_exp)
        }
        LookdevView::DescentPri10m => {
            // Step 9b: 10 m AGL active thrust (65% throttle, 15 deg cross-light) showing plume cone, glow pool, veil & streaks.
            let (slat, slon) = lookdev_site_deg();
            let lat = slat.to_radians();
            let lon = slon.to_radians();
            let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let gh = self.sample_ground_h_m(slat, slon);
            let surface_g = dir * (MOON_RADIUS_M + gh);
            let east = DVec3::new(-dir.z, 0.0, dir.x).normalize();
            let north = dir.cross(east).normalize();
            let eye = surface_g + dir * 8.5 + east * 25.0 + north * 12.0;
            let target = surface_g + dir * 7.2;
            let face = Vec3::new(dir.x as f32, dir.y as f32, dir.z as f32).normalize();
            let east_f = Vec3::new(east.x as f32, east.y as f32, east.z as f32).normalize();
            let north_f = Vec3::new(north.x as f32, north.y as f32, north.z as f32).normalize();
            let elev = 15.0_f32.to_radians();
            let side = (-east_f * 8.0 + north_f * 16.0).normalize();
            let sun = (face * elev.sin() + side * elev.cos()).normalize();
            let exp = crate::vfx::unified_surface_exposure(elev);
            eprintln!("unified EV exposure: view=DescentPri10m hat=10.0m throttle=0.65 sun_elev=15.0deg exposure={:.3}", exp);
            (eye, target, 0.45_f32, 42.0_f32, sun, 0.0083_f32, exp)
        }
        LookdevView::FootpadCloseup => {
            let (slat, slon) = lookdev_site_deg();
            let lat = slat.to_radians();
            let lon = slon.to_radians();
            let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let gh = self.sample_ground_h_m(slat, slon);
            let surface_g = dir * (MOON_RADIUS_M + gh);
            let east = DVec3::new(-dir.z, 0.0, dir.x).normalize();
            let north = dir.cross(east).normalize();
            // Low-angle grazing camera showing all 4 footpads resting on lunar regolith.
            let eye = surface_g + dir * 0.85 + east * 5.6 + north * 3.1;
            let target = surface_g + dir * 0.48;
            let face = Vec3::new(dir.x as f32, dir.y as f32, dir.z as f32).normalize();
            let east_f = Vec3::new(east.x as f32, east.y as f32, east.z as f32).normalize();
            let north_f = Vec3::new(north.x as f32, north.y as f32, north.z as f32).normalize();
            let elev = 15.0_f32.to_radians();
            let side = (-east_f * 8.0 + north_f * 16.0).normalize();
            let sun = (face * elev.sin() + side * elev.cos()).normalize();
            let exp = crate::vfx::unified_surface_exposure(elev);
            (eye, target, 0.15_f32, 36.0_f32, sun, 0.0083_f32, exp)
        }
        LookdevView::DescentPriCutoff => {
            let (slat, slon) = lookdev_site_deg();
            let lat = slat.to_radians();
            let lon = slon.to_radians();
            let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let gh = self.sample_ground_h_m(slat, slon);
            let surface_g = dir * (MOON_RADIUS_M + gh);
            let east = DVec3::new(-dir.z, 0.0, dir.x).normalize();
            let north = dir.cross(east).normalize();
            let eye = surface_g + dir * 4.2 + east * 17.5 + north * 8.5;
            let target = surface_g + dir * 2.1;
            let face = Vec3::new(dir.x as f32, dir.y as f32, dir.z as f32).normalize();
            let east_f = Vec3::new(east.x as f32, east.y as f32, east.z as f32).normalize();
            let north_f = Vec3::new(north.x as f32, north.y as f32, north.z as f32).normalize();
            let elev = 15.0_f32.to_radians();
            let side = (-east_f * 8.0 + north_f * 16.0).normalize();
            let sun = (face * elev.sin() + side * elev.cos()).normalize();
            let exp = crate::vfx::unified_surface_exposure(elev);
            eprintln!("unified EV exposure: view=DescentPriCutoff hat=0.0m throttle=0.00 sun_elev=15.0deg exposure={:.3}", exp);
            (eye, target, 0.35_f32, 42.0_f32, sun, 0.0083_f32, exp)
        }
        LookdevView::DescentPri2m => {
            // Step 9b: 2 m AGL heavy radial PRI blowout (60% throttle, 15 deg cross-light).
            let (slat, slon) = lookdev_site_deg();
            let lat = slat.to_radians();
            let lon = slon.to_radians();
            let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let gh = self.sample_ground_h_m(slat, slon);
            let surface_g = dir * (MOON_RADIUS_M + gh);
            let east = DVec3::new(-dir.z, 0.0, dir.x).normalize();
            let north = dir.cross(east).normalize();
            let eye = surface_g + dir * 4.2 + east * 17.5 + north * 8.5;
            let target = surface_g + dir * 3.1;
            let face = Vec3::new(dir.x as f32, dir.y as f32, dir.z as f32).normalize();
            let east_f = Vec3::new(east.x as f32, east.y as f32, east.z as f32).normalize();
            let north_f = Vec3::new(north.x as f32, north.y as f32, north.z as f32).normalize();
            let elev = 15.0_f32.to_radians();
            let side = (-east_f * 8.0 + north_f * 16.0).normalize();
            let sun = (face * elev.sin() + side * elev.cos()).normalize();
            let exp = crate::vfx::unified_surface_exposure(elev);
            eprintln!("unified EV exposure: view=DescentPri2m hat=2.0m throttle=0.60 sun_elev=15.0deg exposure={:.3}", exp);
            (eye, target, 0.35_f32, 42.0_f32, sun, 0.0083_f32, exp)
        }
        LookdevView::DescentVfx => {
            // Step 9: < 30 m AGL powered descent (HAT = 10.0 m, throttle = 0.65, 15 deg cross-light).
            let (slat, slon) = lookdev_site_deg();
            let lat = slat.to_radians();
            let lon = slon.to_radians();
            let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let gh = self.sample_ground_h_m(slat, slon);
            let surface_g = dir * (MOON_RADIUS_M + gh);
            let east = DVec3::new(-dir.z, 0.0, dir.x).normalize();
            let north = dir.cross(east).normalize();
            let eye = surface_g + dir * 9.5 + east * 25.0 + north * 12.5;
            let target = surface_g + dir * 7.6;
            let face = Vec3::new(dir.x as f32, dir.y as f32, dir.z as f32).normalize();
            let east_f = Vec3::new(east.x as f32, east.y as f32, east.z as f32).normalize();
            let north_f = Vec3::new(north.x as f32, north.y as f32, north.z as f32).normalize();
            let elev = 15.0_f32.to_radians();
            let side = (-east_f * 8.0 + north_f * 16.0).normalize();
            let sun = (face * elev.sin() + side * elev.cos()).normalize();
            let exp = crate::vfx::unified_surface_exposure(elev);
            eprintln!(
                "unified EV exposure: view=DescentVfx hat=10.0m throttle=0.65 sun_elev=15.0deg exposure={:.3}",
                exp
            );
            (eye, target, 0.45_f32, 42.0_f32, sun, 0.0083_f32, exp)
        }
        LookdevView::BoulderField => {
            let lat = lookdev_site_deg().0.to_radians();
            let lon = lookdev_site_deg().1.to_radians();
            let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let site_r = MOON_RADIUS_M - 1_765.0;
            let _surface = dir * site_r;
            let east = DVec3::new(-dir.z, 0.0, dir.x).normalize();
            let north = dir.cross(east).normalize();
            // Low camera angle (~1.8 m eye height above true SLDEM ground -1767.9 m) looking across boulder clusters.
            let surface_g = dir * (MOON_RADIUS_M - 1_767.9);
            let eye = surface_g + dir * 1.8 + east * 18.0 + north * 6.0;
            let target = surface_g + dir * 1.1 + east * 62.0 + north * 22.0;
            let face = Vec3::new(dir.x as f32, dir.y as f32, dir.z as f32).normalize();
            let east_f = Vec3::new(east.x as f32, east.y as f32, east.z as f32).normalize();
            let north_f = Vec3::new(north.x as f32, north.y as f32, north.z as f32).normalize();
            let elev = 13.0_f32.to_radians();
            let side = (-east_f * 16.0 + north_f * 44.0).normalize();
            let sun = (face * elev.sin() + side * elev.cos()).normalize();
            let exp = crate::vfx::unified_surface_exposure(elev);
            eprintln!(
                "unified EV exposure: view=BoulderField sun_elev=13.0deg exposure={:.3}",
                exp
            );
            (eye, target, 0.25_f32, 42.0_f32, sun, 0.0083_f32, exp)
        }
        LookdevView::Orbital => {
            // Face the Reiner hemisphere; pull back for a clear curved limb.
            // Key the sun near the view direction so the facing hemisphere is
            // lit (previous frame left half the disk black), with a small
            // offset so DEM normals still read as relief.
            let (site_lat, site_lon) = lookdev_site_deg();
            let lat = site_lat.to_radians();
            let lon = site_lon.to_radians();
            let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let eye = dir * (MOON_RADIUS_M * 3.6);
            let target = DVec3::ZERO;
            let face = Vec3::new(dir.x as f32, dir.y as f32, dir.z as f32).normalize();
            let sun = (face + Vec3::new(0.40, 0.22, -0.18)).normalize();
            (eye, target, (MOON_RADIUS_M * 0.05) as f32, 35.0_f32, sun, 0.0083_f32, 2.40_f32)
        }
    };
    let (eye, target, z_near, fovy_deg, sun_dir, ambient, exposure) =
        if let Some(pose) = req.camera_override {
            (
                pose.eye,
                pose.target,
                pose.z_near,
                pose.fovy_deg,
                pose.sun_dir.unwrap_or(sun_dir),
                pose.ambient.unwrap_or(ambient),
                pose.exposure.unwrap_or(exposure),
            )
        } else {
            (eye, target, z_near, fovy_deg, sun_dir, ambient, exposure)
        };
    // Ray-check camera -> target line-of-sight against L8 .pak DEM + sparse crater bowls
    // in low-altitude / touchdown / footpad views so intervening terrain ridges never occlude
    // the lander or footpads at any arbitrary lunar landing site.
    let eye = if req.live_sim_pose.is_none()
        && matches!(
            req.view,
            LookdevView::DescentPriCutoff | LookdevView::FootpadCloseup | LookdevView::DescentPri2m
        )
    {
        if let Some(te) = self.pak_terrain_eval.as_ref() {
            let min_clear_m = if matches!(req.view, LookdevView::FootpadCloseup) {
                0.35_f64
            } else {
                1.10_f64
            };
            let up_eye = eye.normalize();
            let mut req_lift_m = 0.0_f64;
            for step in 0..=16 {
                let t = (step as f64 / 16.0) * 0.90;
                let p = eye * (1.0 - t) + target * t;
                let d = p.normalize();
                let terrain_r = MOON_RADIUS_M + te.eval_height_only_m([d.x, d.y, d.z]).0 as f64;
                let need = (terrain_r + min_clear_m - p.length()) / (1.0 - t).max(0.10);
                if need > req_lift_m {
                    req_lift_m = need;
                }
            }
            if req_lift_m > 0.0 {
                eprintln!(
                    "camera LOS terrain-clearance lift: view={:?} lift=+{:.2}m",
                    req.view, req_lift_m
                );
                eye + up_eye * req_lift_m
            } else {
                eye
            }
        } else {
            eye
        }
    } else {
        eye
    };
    // Diagnostic only: NOVA_DIAG_EXPOSURE overrides the view exposure for this
    // frame. Unset leaves every view's production exposure unchanged.
    let exposure = match std::env::var("NOVA_DIAG_EXPOSURE") {
        Ok(v) => match v.trim().parse::<f32>() {
            Ok(e) if e.is_finite() && e > 0.0 => {
                eprintln!("DIAG exposure override {e} (view default {exposure}) (NOVA_DIAG_EXPOSURE)");
                e
            }
            _ => {
                eprintln!("ignoring NOVA_DIAG_EXPOSURE={v:?}; expected a positive number");
                exposure
            }
        },
        Err(_) => exposure,
    };
    // Pad view: camera up must be the local surface normal. World +Y (lunar pole)
    // is ~82 deg from local up at Reiner Gamma, which rolled the frame so the
    // upright lander read as lying on its side and the horizon ran vertically.
    let cam_up = if let Some(u) = req.camera_override.and_then(|p| p.up) {
        u.normalize()
    } else if matches!(req.view, LookdevView::LanderPad | LookdevView::LanderPadCrosslit | LookdevView::BoulderField | LookdevView::DescentVfx | LookdevView::DescentPri10m | LookdevView::DescentPri2m | LookdevView::DescentPriCutoff | LookdevView::FootpadCloseup | LookdevView::NearFieldLowSunUpright) {
        let lat = lookdev_site_deg().0.to_radians();
        let lon = lookdev_site_deg().1.to_radians();
        DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin())
    } else if matches!(req.view, LookdevView::EarthLimb) && std::env::var("NOVA_EARTH_AIM").as_deref() != Ok("1") {
        // Local lunar radial up keeps the curved lunar horizon horizontal at the bottom (Apollo 8 Earthrise).
        eye.normalize()
    } else {
        DVec3::Y
    };
    let (view, eye_out) = look_at_camera_relative(eye, target, cam_up);
    let aspect = req.width as f32 / req.height as f32;
    let proj = perspective_reversed_z(fovy_deg.to_radians(), aspect, z_near);
    let view_proj = proj * view;

    // Shadow ortho is filled once draws exist (pad/near use lander+NAC bounds).
    // Start disabled with identity; enabled after the light matrix is computed.
    let mut uniforms = FrameUniforms {
        view_proj: view_proj.to_cols_array_2d(),
        sun_dir_world: sun_dir.to_array(),
        // §4.5: mid-alt normal soften eases 2 m DEM toward radial so lighting does
        // not stamp a rectangle. Close/pad distances keep full normals (shader
        // smoothstep). NOVA_NAC_NORMAL_SOFTEN=0 for two-sun checks later.
        nac_normal_soften: if std::env::var("NOVA_NAC_NORMAL_SOFTEN").as_deref() == Ok("1") {
            eprintln!("NAC normal soften enabled (NOVA_NAC_NORMAL_SOFTEN=1)");
            1.0
        } else {
            0.0
        },
        camera_pos_world_f32: [
            eye_out.x as f32,
            eye_out.y as f32,
            eye_out.z as f32,
        ],
        diag_wireframe: if matches!(std::env::var("NOVA_DIAG_TERMS").as_deref(), Ok("7" | "8" | "9" | "10" | "11" | "12")) {
            let v = std::env::var("NOVA_DIAG_TERMS").unwrap();
            eprintln!("DIAG t196 mode {v}: 7=NaN/neg/alpha 8=shaded alpha1 9=HDR lit x4 10=albedo");
            v.parse::<f32>().unwrap()
        } else if std::env::var("NOVA_DIAG_TERMS").as_deref() == Ok("5") {
            eprintln!("DIAG coverage (NOVA_DIAG_TERMS=5): terrain fragments magenta");
            5.0
        } else if std::env::var("NOVA_DIAG_TERMS").as_deref() == Ok("6") {
            eprintln!("DIAG unencoded terms (NOVA_DIAG_TERMS=6): R=sat(N.L) G=sat(N.V) B=shadow");
            6.0
        } else if std::env::var("NOVA_DIAG_TERMS").as_deref() == Ok("3") {
            eprintln!("DIAG lighting terms (NOVA_DIAG_TERMS=3): R=N.L G=N.V B=shadow A=albedo");
            3.0
        } else if std::env::var("NOVA_DIAG_TERMS").as_deref() == Ok("4") {
            eprintln!("DIAG geometric terms (NOVA_DIAG_TERMS=4): R=Nface.V G=up.V B=Nface.L A=lit");
            4.0
        } else if std::env::var("NOVA_DIAG_VERTEX_NORMAL").as_deref() == Ok("1") {
            eprintln!("DIAG vertex-normal readback (NOVA_DIAG_VERTEX_NORMAL=1); color = in.normal*0.5+0.5");
            2.0
        } else if std::env::var("NOVA_DIAG_WIREFRAME").as_deref() == Ok("1") {
            eprintln!("DIAG wireframe/LOD overlay enabled (NOVA_DIAG_WIREFRAME=1)");
            1.0
        } else {
            0.0
        },
        ambient,
        exposure,
        shadow_enabled: 0.0,
        shadow_bias: 0.002,
        light_view_proj: Mat4::IDENTITY.to_cols_array_2d(),
        local_n_half_deg: 0.0,
        local_n_center_lat: 0.0,
        local_n_center_lon: 0.0,
        _pad_local_n: 0.0,
        light_view_proj_c1: Mat4::IDENTITY.to_cols_array_2d(),
        csm_vfx_flags: [0.0; 4],
        vfx_origin_cam: [0.0; 4],
        pri_glow_params: [0.0; 4],
        global_detail_origin: global_detail_origin_and_jacobian(eye_out).0,
        global_detail_du: global_detail_origin_and_jacobian(eye_out).1,
        global_detail_dv: global_detail_origin_and_jacobian(eye_out).2,
        lander_origin_cam: [0.0; 4],
        lander_body_up: [0.0, 1.0, 0.0, 0.0],
        rock_anchor_cam: [0.0; 4],
        tor_residency: [[0xFFFF_FFFF; 4]; 9],
        tor_residency_hi: [[0xFFFF_FFFF; 4]; 9],
        tor_focus_world_f32: [0.0; 4],
        crash_crater_center_cam: [0.0; 4],
        crash_crater_params: [0.0; 4],
        crash_crater_dir: [0.0; 4],
    };


        queue.write_buffer(&self.uniform_buffer, 0, bytemuck::bytes_of(&uniforms));

        let use_2cascade_csm = matches!(
            req.view,
            LookdevView::LanderPad
                | LookdevView::LanderPadCrosslit
                | LookdevView::BoulderField
                | LookdevView::DescentVfx
                | LookdevView::DescentPri10m
                | LookdevView::DescentPri2m
                | LookdevView::DescentPriCutoff
                | LookdevView::FootpadCloseup
                | LookdevView::CloseField
        );
        // Live-descent high-alt macro shadow map (4096x4096 snapped) above ~350 m;
        // static views & 100 km LLO stay strictly on shadow_view_single (0 diff px).
        let use_high_alt_macro_shadow = !use_2cascade_csm
            && req.live_sim_pose.is_some()
            && matches!(
                req.view,
                LookdevView::NearField
                    | LookdevView::NearFieldLowSun
                    | LookdevView::NearFieldLowSunUpright
            );
        let shadow_res = if use_2cascade_csm {
            self.shadow_res_csm
        } else if use_high_alt_macro_shadow {
            self.shadow_res_high_alt
        } else {
            self.shadow_res
        };
        let shadow_tex_w = if use_2cascade_csm { shadow_res * 2 } else { shadow_res };
        let shadow_view = if use_2cascade_csm {
            &self.shadow_view_csm
        } else if use_high_alt_macro_shadow {
            &self.shadow_view_high_alt
        } else {
            &self.shadow_view_single
        };
        let mut frame_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("frame-bg"),
            layout: &self.frame_bgl,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: self.uniform_buffer.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(shadow_view) },
                wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::Sampler(&self.shadow_samp) },
                wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(&self.horizon_dummy_view) },
            ],
        });
        let frame_bg_no_shadow = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("frame-bg-no-shadow"),
            layout: &self.frame_bgl,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: self.uniform_buffer.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(&self.shadow_dummy_view) },
                wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::Sampler(&self.shadow_samp) },
                wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(&self.horizon_dummy_view) },
            ],
        });

        let tex_bgl = &self.tex_bgl;
        let sampler = &self.sampler;
        let globe_sampler = &self.globe_sampler;
        let terrain_repeat_sampler = &self.terrain_repeat_sampler;
        let detail_neutral = &self.detail_neutral;
        let metallic_zero = &self.metallic_zero;
        let roughness_half = &self.roughness_half;
        let normal_flat = &self.normal_flat;
        let micro_regolith_packed_view = &self.micro_regolith_packed_view;
        let surface_detail_view = &self.surface_detail_view;
        let surface_detail_strength = 0.0_f32;
        let globe_normal = &self.globe_normal;
        let frame_bgl = &self.frame_bgl;
        let shadow_samp = &self.shadow_samp;
        let shadow_dummy_view = &self.shadow_dummy_view;
        let horizon_dummy_view = &self.horizon_dummy_view;
        let uniform_buffer = &self.uniform_buffer;
        let shadow_pipeline = &self.shadow_pipeline;

        let throttle_frame = if let Some(ref sp) = req.live_sim_pose {
            sp.throttle.clamp(0.0, 1.0)
        } else if matches!(req.view, LookdevView::DescentPriCutoff | LookdevView::FootpadCloseup) {
            0.0
        } else {
            std::env::var("NOVA_PLUME_THROTTLE")
                .ok()
                .and_then(|s| s.parse::<f32>().ok())
                .unwrap_or(1.0)
                .clamp(0.0, 1.0)
        };
        let bell_heat_frame = if let Some(ref sp) = req.live_sim_pose {
            sp.bell_heat.clamp(0.0, 1.0)
        } else {
            throttle_frame
        };
        let bell_glow_level = (throttle_frame * 0.78 + bell_heat_frame * 0.32)
            .clamp(0.0, 1.0)
            .max(throttle_frame * 0.90)
            .max(bell_heat_frame * 0.55);
        if bell_glow_level > 0.004 {
            let mut glow_mat = MaterialUniforms::plume();
            glow_mat.lighting_mode = 4.0;
            glow_mat.plume_throttle = bell_glow_level;
            queue.write_buffer(&self.glow_mat_ubuf, 0, bytemuck::bytes_of(&glow_mat));
        }
        let mut material_bgs = self.base_material_bgs.clone();

    let mut draws: Vec<DrawItem> = Vec::new();
    // Camera-relative shadow volume center + half-extent (metres). Orbital stays None.
    let mut shadow_volume: Option<(Vec3, f32)> = None;
    // Phase-1 site-local SLDEM normal atlas params (written into frame uniforms below).
    let mut local_n_half_deg = 0.0_f32;
    let mut local_n_center_lat = 0.0_f32;
    let mut local_n_center_lon = 0.0_f32;
    // Packed toroidal resident-face uniform (set when toroidal streaming is active).
    let mut toroidal_faces_packed: Option<f32> = None;

    match req.view {
        LookdevView::NearField | LookdevView::NearFieldLowSun | LookdevView::NearFieldLowSunUpright | LookdevView::LowLunarOrbit | LookdevView::LowSunLimb | LookdevView::CloseField | LookdevView::LanderPad | LookdevView::LanderPadCrosslit | LookdevView::BoulderField | LookdevView::DescentVfx | LookdevView::DescentPri10m | LookdevView::DescentPri2m | LookdevView::DescentPriCutoff | LookdevView::FootpadCloseup => {
            // Altitude LOD first so Descent can attenuate NAC relief (self-shadow
            // punch was the overcontrasted rectangle, not albedo alone).
            let site_r_approx = MOON_RADIUS_M - 1_765.0;
            let alt_m = eye.length() - site_r_approx;
            let active_site_deg = if let Some(pose) = req.camera_override {
                let d = if pose.target.length_squared() > 1.0 {
                    pose.target.normalize()
                } else {
                    pose.eye.normalize()
                };
                (
                    d.y.clamp(-1.0, 1.0).asin().to_degrees(),
                    d.z.atan2(d.x).to_degrees().rem_euclid(360.0),
                )
            } else {
                lookdev_site_deg()
            };
            // Snap collar center to discrete grid quanta so persistent descent frames reuse the
            // cached collar instead of rebuilding on sub-millidegree target drift.
            // Below 18 km the collar carries ~0.46 m near rings spanning only +/-42 m around its
            // centre, so snap the centre to ~12 m quanta (max offset ~8.5 m per axis) and keep it
            // on the active camera target: the fine rings then always sit under the lander at any
            // lunar coordinate (no anchor to the fixed Reiner Gamma lookdev site). Above 18 km
            // (incl. 100 km LLO) keep the previous 0.02 deg snap / Reiner anchor bit-unchanged.
            let collar_near_field = {
                let gh = {
                    let d = eye.normalize();
                    let lat = d.y.clamp(-1.0, 1.0).asin().to_degrees();
                    let lon = d.z.atan2(d.x).to_degrees().rem_euclid(360.0);
                    self.sample_ground_h_m(lat, lon)
                };
                if let Some(ref sp) = req.live_sim_pose {
                    sp.hat_m < 18_000.0
                } else {
                    camera_agl_m(eye, gh) < 18_000.0
                }
            };
            let (site_lat_ref, site_lon_ref) = lookdev_site_deg();
            let near_site = !collar_near_field
                && (active_site_deg.0 - site_lat_ref).abs() < 0.10
                && (active_site_deg.1 - site_lon_ref).abs() < 0.10;
            let (collar_lat, collar_lon) = if near_site {
                (site_lat_ref, site_lon_ref)
            } else {
                let q: f64 = if collar_near_field { 0.0004 } else { 0.02 };
                (
                    (active_site_deg.0 / q).round() * q,
                    (active_site_deg.1 / q).round() * q,
                )
            };
            let mut lod = moon_globe::select_globe_lod(
                alt_m,
                settings.tier,
                collar_lat,
                collar_lon,
            );
            if req.live_sim_pose.is_some() {
                // ±6% split/merge hysteresis prevents band flicker when hovering near 5 km or 150 km.
                let band_hyst = match self.active_globe_band {
                    Some(GlobeLodBand::Orbital) if alt_m > 141_000.0 => GlobeLodBand::Orbital,
                    Some(GlobeLodBand::Descent) if alt_m >= 4_700.0 && alt_m <= 159_000.0 => {
                        GlobeLodBand::Descent
                    }
                    Some(GlobeLodBand::Near) if alt_m < 5_300.0 => GlobeLodBand::Near,
                    _ => lod.band,
                };
                self.active_globe_band = Some(band_hyst);
                if band_hyst != lod.band {
                    let alt_for_band = match band_hyst {
                        GlobeLodBand::Orbital => 200_000.0,
                        GlobeLodBand::Descent => 25_000.0,
                        GlobeLodBand::Near => 1_000.0,
                    };
                    lod = moon_globe::select_globe_lod(
                        alt_for_band,
                        settings.tier,
                        collar_lat,
                        collar_lon,
                    );
                }
            }
            // t163: Reiner Gamma 2 m NAC elevation/orthophoto stay permanently off.
            let terrain_nac = if lookdev_includes_nac_for_band(lod.band) {
                let (height_feather_uv, height_relief_scale, shade_normals_from_ldem) =
                    if matches!(lod.band, GlobeLodBand::Descent) {
                        (terrain::NAC_FEATHER_UV, 1.0_f64, false)
                    } else {
                        (0.0_f64, 1.0_f64, false)
                    };
                let (terrain, seam) = terrain::load_nasa_reiner_heightfield_moon_centered(
                    req.assets_root,
                    HeightfieldMeshOptions {
                        stride: req.terrain_stride.max(1),
                        height_feather_uv,
                        height_relief_scale,
                        shade_normals_from_ldem,
                    },
                )
                .map_err(LookdevError::Terrain)?;
                assert!(
                    terrain.is_heightfield && terrain.moon_centered,
                    "near-field must be Moon-centered NAC heightfield"
                );
                for s in &seam {
                    eprintln!(
                        "seam[{}]: nac={:.1} lola={:.1} delta={:.1} m",
                        s.label, s.nac_height_m, s.lola_height_m, s.delta_m
                    );
                }
                eprintln!(
                    "terrain: moon-centered posts={}x{} spacing_m={:.3} half_extent_m={:.1} mean_r={:.1} verts={}",
                    terrain.vertex_posts_x,
                    terrain.vertex_posts_z,
                    terrain.post_spacing_m,
                    terrain.half_extent_m,
                    terrain.mean_radius_m,
                    terrain.mesh.vertices.len()
                );
                Some(terrain)
            } else {
                eprintln!(
                    "NAC 2 m elevation/orthophoto permanently off (lookdev_includes_nac_for_band=false); SLDEM clipmap only"
                );
                None
            };
            let _ = terrain_nac.as_ref();
            // 1) Decoupled coarse globe cache: built ONCE from already-loaded DEMs (zero 507 MB reload).
            let coarse_key = (lod.coarse.lon_segments, lod.coarse.lat_segments);
            if self
                .coarse_globe_cache
                .as_ref()
                .is_none_or(|(k, _)| *k != coarse_key)
            {
                let t_globe = std::time::Instant::now();
                let built_globe = if let Some(ref ldem) = self.global_ldem {
                    moon_globe::build_moon_globe_from_loaded(
                        req.assets_root,
                        ldem,
                        self.global_sldem.as_deref(),
                        lod.coarse,
                    )
                    .map_err(LookdevError::Globe)?
                } else {
                    moon_globe::load_moon_globe_with_lod_f64(req.assets_root, &lod, false)
                        .map_err(LookdevError::Globe)?
                        .0
                };
                eprintln!(
                    "coarse globe {}x{} built once ({} verts) in {:.1} ms",
                    coarse_key.0,
                    coarse_key.1,
                    built_globe.mesh.vertices.len(),
                    t_globe.elapsed().as_secs_f64() * 1000.0
                );
                self.coarse_globe_cache = Some((coarse_key, built_globe));
            }

            // 2) Altitude-gated local collar cache (< 18 km: CollarTier + snap + hysteresis;
            //    >= 18 km: exact legacy orbital/LLO collar so 100 km LLO stays 0 px diff).
            // Use true AGL (HAT), not radial-above-mean-sphere: mare sites are ~1–2 km below
            // the mean radius, which previously clamped cam_alt to 0 and forced Touchdown
            // (89k verts) at e.g. 747 m HAT.
            let cam_alt_for_collar = if let Some(ref sp) = req.live_sim_pose {
                sp.hat_m
            } else {
                let d = eye.normalize();
                let lat = d.y.clamp(-1.0, 1.0).asin().to_degrees();
                let lon = d.z.atan2(d.x).to_degrees().rem_euclid(360.0);
                camera_agl_m(eye, self.sample_ground_h_m(lat, lon))
            };
            let align_collar = cam_alt_for_collar < 18_000.0 && self.pak_terrain_eval.is_some();
            let t_collar = std::time::Instant::now();
            let active_collar_key: Option<LocalCollarKey>;
            let has_local_collar: bool;

            // Poll completed off-thread collar rebuild before evaluating cache hit/miss.
            if let Some(ref rx) = self.collar_worker_rx {
                if let Ok(ready) = rx.try_recv() {
                    self.local_collar_cache = Some(ready);
                    self.collar_worker_rx = None;
                    self.collar_worker_in_flight_key = None;
                }
            }
            if cam_alt_for_collar < 18_000.0 {
                let raw_tier = moon_globe::CollarTier::for_altitude_m(cam_alt_for_collar);
                let tier = if req.live_sim_pose.is_some() {
                    // ±6% altitude hysteresis across collar tier thresholds prevents live ring thrashing.
                    let t = match self.active_collar_tier {
                        Some(moon_globe::CollarTier::Touchdown) if cam_alt_for_collar < 375.0 => {
                            moon_globe::CollarTier::Touchdown
                        }
                        Some(moon_globe::CollarTier::Low)
                            if (325.0..1_600.0).contains(&cam_alt_for_collar) =>
                        {
                            moon_globe::CollarTier::Low
                        }
                        Some(moon_globe::CollarTier::Mid)
                            if (1_400.0..4_250.0).contains(&cam_alt_for_collar) =>
                        {
                            moon_globe::CollarTier::Mid
                        }
                        Some(moon_globe::CollarTier::High)
                            if (3_750.0..19_000.0).contains(&cam_alt_for_collar) =>
                        {
                            moon_globe::CollarTier::High
                        }
                        _ => raw_tier,
                    };
                    self.active_collar_tier = Some(t);
                    t
                } else {
                    raw_tier
                };
                if tier == moon_globe::CollarTier::None {
                    self.collar_cache_skipped += 1;
                    active_collar_key = None;
                    has_local_collar = false;
                    if lookdev_verbose() || lookdev_profile() {
                        eprintln!(
                            "collar skipped (tier=none alt={:.0}m >= 3000m) in {:.2} ms",
                            cam_alt_for_collar,
                            t_collar.elapsed().as_secs_f64() * 1000.0
                        );
                    }
                } else {
                    let (snap_deg, hyst_deg) = tier.snap_and_hysteresis_deg();
                    let hyst_hit = self.local_collar_cache.as_ref().is_some_and(|c| {
                        c.key.tier == Some(tier)
                            && c.key.aligned == align_collar
                            && (active_site_deg.0 - c.center_lat_deg).abs() <= hyst_deg
                            && ((active_site_deg.1 - c.center_lon_east_deg + 540.0).rem_euclid(360.0)
                                - 180.0)
                                .abs()
                                <= hyst_deg
                    });
                    if hyst_hit {
                        self.collar_cache_hits += 1;
                        active_collar_key = self.local_collar_cache.as_ref().map(|c| c.key);
                        has_local_collar = true;
                        let total = self.collar_cache_hits + self.collar_cache_misses;
                        let hit_pct = if total > 0 {
                            (self.collar_cache_hits as f64) * 100.0 / (total as f64)
                        } else {
                            100.0
                        };
                        if lookdev_verbose() || lookdev_profile() {
                            eprintln!(
                                "collar cache hit (tier={} hit={:.1}%) in {:.2} ms",
                                tier.as_str(),
                                hit_pct,
                                t_collar.elapsed().as_secs_f64() * 1000.0
                            );
                        }
                    } else {
                        let c_lat = (active_site_deg.0 / snap_deg).round() * snap_deg;
                        let c_lon =
                            ((active_site_deg.1 / snap_deg).round() * snap_deg).rem_euclid(360.0);
                        let key = LocalCollarKey {
                            tier: Some(tier),
                            center_q: (
                                (c_lat * 1_000_000.0).round() as i64,
                                (c_lon * 1_000_000.0).round() as i64,
                            ),
                            legacy_opts: (0, 0),
                            aligned: align_collar,
                        };
                        let exact_hit = self
                            .local_collar_cache
                            .as_ref()
                            .is_some_and(|c| c.key == key);
                        if exact_hit {
                            self.collar_cache_hits += 1;
                            active_collar_key = Some(key);
                            has_local_collar = true;
                        } else if req.live_sim_pose.is_some()
                            && self.local_collar_cache.is_some()
                            && self.global_ldem.is_some()
                        {
                            // Off-thread collar rebuild: retain active stitched collar mesh until
                            // replacement is ready so zero cracks or 11-66 ms CPU hitches occur.
                            if self.collar_worker_rx.is_none()
                                && self.collar_worker_in_flight_key != Some(key)
                            {
                                self.collar_cache_misses += 1;
                                let ldem_arc = self.global_ldem.as_ref().unwrap().clone();
                                let sldem_arc = self.global_sldem.clone();
                                let pak_opt = if align_collar {
                                    self.toroidal_cache.height_pak_reader()
                                } else {
                                    None
                                };
                                let (tx, rx) = std::sync::mpsc::channel();
                                self.collar_worker_rx = Some(rx);
                                self.collar_worker_in_flight_key = Some(key);
                                let collar_density = if is_llo_parity {
                                    1.0
                                } else {
                                    settings.collar_density_scale * self.runtime_settings.terrain_lod_scale * if self.hide_exterior_mesh { 1.25 } else { 1.0 }
                                };
                                std::thread::spawn(move || {
                                    let levels = tier.scaled_levels(collar_density);
                                    if let Ok((mut collar_mesh, mut pos64, tj)) =
                                        moon_globe::build_dyadic_collar_with_tjunctions(
                                            &ldem_arc,
                                            sldem_arc.as_deref(),
                                            None,
                                            c_lat,
                                            c_lon,
                                            &levels,
                                        )
                                    {
                                        if let Some(pak_reader) = pak_opt {
                                            let slat = c_lat.to_radians();
                                            let slon = c_lon.to_radians();
                                            let site_dir = DVec3::new(
                                                slat.cos() * slon.cos(),
                                                slat.sin(),
                                                slat.cos() * slon.sin(),
                                            );
                                            let max_outer_deg = levels.last().map(|l| l.1).unwrap_or(5.0);
                                            let mut local_tiles = std::collections::HashMap::new();
                                            let _ = align_collar_to_pyramid_fast(
                                                &mut collar_mesh,
                                                &mut pos64,
                                                site_dir,
                                                max_outer_deg,
                                                &pak_reader,
                                                &mut local_tiles,
                                            );
                                            moon_globe::recompute_collar_normals_and_resnap(
                                                &mut collar_mesh,
                                                &mut pos64,
                                                &tj,
                                            );
                                        }
                                        moon_globe::append_collar_edge_skirts_mesh(
                                            &mut collar_mesh,
                                            &mut pos64,
                                        );
                                        let _ = tx.send(LocalCollarCache {
                                            key,
                                            center_lat_deg: c_lat,
                                            center_lon_east_deg: c_lon,
                                            collar: (collar_mesh, pos64),
                                        });
                                    }
                                });
                            }
                            active_collar_key = self.local_collar_cache.as_ref().map(|c| c.key);
                            has_local_collar = true;
                        } else {
                            self.collar_cache_misses += 1;
                            let t_build = std::time::Instant::now();
                            let collar_density = if is_llo_parity {
                                1.0
                            } else {
                                settings.collar_density_scale * self.runtime_settings.terrain_lod_scale * if self.hide_exterior_mesh { 1.25 } else { 1.0 }
                            };
                            let levels = tier.scaled_levels(collar_density);
                            let (mut collar_mesh, mut pos64, tj) =
                                if let Some(ref ldem) = self.global_ldem {
                                    moon_globe::build_dyadic_collar_with_tjunctions(
                                        ldem,
                                        self.global_sldem.as_deref(),
                                        None,
                                        c_lat,
                                        c_lon,
                                        &levels,
                                    )
                                    .map_err(LookdevError::Globe)?
                                } else {
                                    let ldem =
                                        moon_globe::GlobalLdem::load_preferred(req.assets_root)
                                            .map_err(LookdevError::Globe)?;
                                    moon_globe::build_dyadic_collar_with_tjunctions(
                                        &ldem,
                                        self.global_sldem.as_deref(),
                                        None,
                                        c_lat,
                                        c_lon,
                                        &levels,
                                    )
                                    .map_err(LookdevError::Globe)?
                                };
                            let build_ms = t_build.elapsed().as_secs_f64() * 1000.0;

                            let t_align = std::time::Instant::now();
                            let mut aligned = 0usize;
                            if align_collar {
                                let slat = c_lat.to_radians();
                                let slon = c_lon.to_radians();
                                let site_dir = DVec3::new(
                                    slat.cos() * slon.cos(),
                                    slat.sin(),
                                    slat.cos() * slon.sin(),
                                );
                                let max_outer_deg = levels.last().map(|l| l.1).unwrap_or(5.0);
                                if let Some(pak_reader) = self.toroidal_cache.height_pak_reader() {
                                    aligned = align_collar_to_pyramid_fast(
                                        &mut collar_mesh,
                                        &mut pos64,
                                        site_dir,
                                        max_outer_deg,
                                        &pak_reader,
                                        &mut self.l8_tile_cache,
                                    );
                                    moon_globe::recompute_collar_normals_and_resnap(
                                        &mut collar_mesh,
                                        &mut pos64,
                                        &tj,
                                    );
                                }
                            }
                            // Append downward edge skirts AFTER pyramid height alignment + T-junction resnap
                            // so outer perimeter skirts stay buried below the surface with zero interior seams.
                            moon_globe::append_collar_edge_skirts_mesh(&mut collar_mesh, &mut pos64);
                            let align_ms = t_align.elapsed().as_secs_f64() * 1000.0;
                            let n_verts = collar_mesh.vertices.len();
                            self.local_collar_cache = Some(LocalCollarCache {
                                key,
                                center_lat_deg: c_lat,
                                center_lon_east_deg: c_lon,
                                collar: (collar_mesh, pos64),
                            });
                            active_collar_key = Some(key);
                            has_local_collar = true;
                            eprintln!(
                                "collar cache miss (tier={} verts={} aligned={} build={:.2}ms align={:.2}ms total={:.2}ms)",
                                tier.as_str(),
                                n_verts,
                                aligned,
                                build_ms,
                                align_ms,
                                t_collar.elapsed().as_secs_f64() * 1000.0
                            );
                        }
                    }
                }
            } else if let Some(opts) = lod.local {
                // Legacy >= 18 km orbital / 100 km LLO path (exact bit-unchanged mesh).
                let key = LocalCollarKey {
                    tier: None,
                    center_q: (
                        (opts.center_lat_deg * 1000.0).round() as i64,
                        (opts.center_lon_east_deg * 1000.0).round() as i64,
                    ),
                    legacy_opts: (
                        ((opts.half_extent_deg * 10.0).round() as i64) as u64,
                        ((opts.spacing_deg * 512.0).round() as i64) as u64,
                    ),
                    aligned: false,
                };
                let exact_hit = self
                    .local_collar_cache
                    .as_ref()
                    .is_some_and(|c| c.key == key);
                if exact_hit {
                    self.collar_cache_hits += 1;
                } else {
                    self.collar_cache_misses += 1;
                    let built = if let Some(ref ldem) = self.global_ldem {
                        if self.global_sldem.is_some()
                            && matches!(lod.band, GlobeLodBand::Descent | GlobeLodBand::Near)
                        {
                            moon_globe::build_sldem_clipmap_ex_f64(
                                ldem,
                                self.global_sldem.as_deref(),
                                None,
                                opts.center_lat_deg,
                                opts.center_lon_east_deg,
                                false,
                            )
                            .map_err(LookdevError::Globe)?
                        } else {
                            moon_globe::build_ldem_local_patch_ex_f64(ldem, None, opts)
                                .map_err(LookdevError::Globe)?
                        }
                    } else {
                        moon_globe::load_moon_globe_with_lod_f64(req.assets_root, &lod, false)
                            .map_err(LookdevError::Globe)?
                            .1
                            .expect("legacy collar")
                    };
                    self.local_collar_cache = Some(LocalCollarCache {
                        key,
                        center_lat_deg: opts.center_lat_deg,
                        center_lon_east_deg: opts.center_lon_east_deg,
                        collar: built,
                    });
                }
                active_collar_key = Some(key);
                has_local_collar = true;
                eprintln!(
                    "globe/collar cache {} (legacy >=18km) in {:.1} ms",
                    if exact_hit { "hit" } else { "miss (built)" },
                    t_collar.elapsed().as_secs_f64() * 1000.0
                );
            } else {
                active_collar_key = None;
                has_local_collar = false;
            }
            timings.collar_ms = t_collar.elapsed().as_secs_f64() * 1000.0;

            // Decode+upload the 21 MB / 5760x2880 WAC albedo ONCE (was ~150–200 ms/frame).
            // Inline (not &mut self methods) so we can keep device/queue borrows from self.gpu.
            let wac_path = self
                .coarse_globe_cache
                .as_ref()
                .map(|(_, g)| g.albedo_path.clone())
                .expect("coarse globe cache filled");
            let t_wac = std::time::Instant::now();
            if self.wac_global_albedo_view.is_none() {
                let (w, h, mut pix) = load_rgba8(&wac_path)?;
                let view = upload_rgba_texture_srgb_mipmapped(
                    device,
                    queue,
                    w,
                    h,
                    &pix,
                    "wac_global_albedo_cached",
                )?;
                self.wac_global_albedo_view = Some(view);
                if let Some(ref ldem) = self.global_ldem {
                    moon_globe::deshade_wac_global_albedo(&mut pix, w, h, ldem);
                }
                let view_ds = upload_rgba_texture_srgb_mipmapped(
                    device,
                    queue,
                    w,
                    h,
                    &pix,
                    "wac_global_albedo_deshaded_cached",
                )?;
                eprintln!(
                    "cached WAC global albedo {}x{} (+ deshaded) once in {:.1} ms",
                    w,
                    h,
                    t_wac.elapsed().as_secs_f64() * 1000.0
                );
                self.wac_global_albedo_deshaded_view = Some(view_ds);
            }
            if self.flat_gray_albedo_view.is_none() {
                let view = upload_rgba_texture(
                    device,
                    queue,
                    1,
                    1,
                    &[128, 128, 128, 255],
                    "flat_gray_albedo_cached",
                )?;
                self.flat_gray_albedo_view = Some(view);
            }
            {
                let surround_rel = settings.surround_albedo_rel();
                let surround_path = req.assets_root.join(surround_rel);
                let needs = surround_path.is_file()
                    && self
                        .surround_albedo_cache
                        .as_ref()
                        .is_none_or(|(p, _)| p != &surround_path);
                if needs {
                    let (sw, sh, spix) =
                        terrain::load_surround_albedo_delit(req.assets_root, surround_rel)
                            .map_err(LookdevError::Terrain)?;
                    let view = upload_rgba_texture(
                        device,
                        queue,
                        sw,
                        sh,
                        &spix,
                        "nasa_lunar_surround_cached",
                    )?;
                    if lookdev_verbose() {
                        eprintln!(
                            "cached surround albedo {} {}x{} once",
                            surround_rel, sw, sh
                        );
                    }
                    self.surround_albedo_cache = Some((surround_path, view));
                }
            }
            if lookdev_profile() {
                eprintln!(
                    "albedo ensure {:.2} ms (wac={} surround={})",
                    t_wac.elapsed().as_secs_f64() * 1000.0,
                    self.wac_global_albedo_view.is_some(),
                    self.surround_albedo_cache.is_some()
                );
            }
            let globe = &self
                .coarse_globe_cache
                .as_ref()
                .expect("coarse globe cache filled")
                .1;
            let local_collar = if has_local_collar {
                self.local_collar_cache.as_ref().map(|c| &c.collar)
            } else {
                None
            };
            let coarse_verts = globe.mesh.vertices.len();
            let local_verts = local_collar.map(|(m, _)| m.vertices.len()).unwrap_or(0);
            if lookdev_verbose() || lookdev_profile() {
                eprintln!(
                    "globe LOD band={:?} alt_m={:.0} coarse={}x{} verts={} local_verts={} dem={:?} collar_agl={:.0}",
                    lod.band,
                    lod.altitude_m,
                    lod.coarse.lon_segments,
                    lod.coarse.lat_segments,
                    coarse_verts,
                    local_verts,
                    globe.dem_kind,
                    cam_alt_for_collar
                );
            }
            let _ = GlobeLodBand::Descent;

            // Phase 1 (t163): fragment-rate SLDEM normals on the clipmap.
            // NOVA_DIAG_DEM_NORMALS=0 forces flat/vertex normals for isolation.
            let diag_flat = std::env::var("NOVA_DIAG_FLAT_ALBEDO").as_deref() == Ok("1");
            let diag_dem_n_off = std::env::var("NOVA_DIAG_DEM_NORMALS").as_deref() == Ok("0");
            if diag_dem_n_off {
                eprintln!("DIAG DEM normals disabled (NOVA_DIAG_DEM_NORMALS=0); vertex/flat only");
            }
            let site_deg = active_site_deg;
            let use_local_sldem_n = matches!(lod.band, GlobeLodBand::Descent | GlobeLodBand::Near)
                && !diag_dem_n_off;
            // Phase 2 (t183): below 150 km bind R16Unorm height-tile atlas for
            // f32 Catmull-Rom bicubic slopes. Do not use the 5760x2880 equirect DEM
            // normal map on the collar when the tile atlas is present.
            // t201: camera-centered toroidal streaming replaces the static 4096 atlas.
            let mut toroidal_active = false;
            if use_local_sldem_n {
                let max_faces = if alt_m > 25_000.0
                    || matches!(
                        req.view,
                        LookdevView::LowLunarOrbit
                            | LookdevView::LowSunLimb
                            | LookdevView::NearField
                            | LookdevView::NearFieldLowSun
                    )
                {
                    2
                } else {
                    1
                };
                // High-speed PDI velocity-lead toroidal prefetch: shift 5x5 window focus forward
                // along horizontal velocity so horizon tiles decode well before entering the silhouette.
                let mut tor_focus = [eye_out.x, eye_out.y, eye_out.z];
                let mut tor_lead_active = false;
                if req.live_sim_pose.is_some() {
                    let cam_alt_tor = (eye_out.length() - MOON_RADIUS_M).max(0.0);
                    if let Some(prev_eye) = self.prev_eye_world {
                        let d_eye = eye_out - prev_eye;
                        let up_e = eye_out.normalize();
                        let d_horiz = d_eye - up_e * d_eye.dot(up_e);
                        let step_m = d_horiz.length();
                        if cam_alt_tor > 1_000.0 && step_m > 10.0 && step_m < 8_000.0 {
                            let lead_m = (cam_alt_tor * 0.90).clamp(1_500.0, 22_000.0);
                            let led = (eye_out + d_horiz.normalize() * lead_m).normalize() * eye_out.length();
                            tor_focus = [led.x, led.y, led.z];
                            tor_lead_active = true;
                        }
                    }
                    self.prev_eye_world = Some(eye_out);
                }
                let tor_stats = if req.live_sim_pose.is_some() && req.out_png.is_none() {
                    let is_cold = self.toroidal_cache.albedo_view().is_none()
                        || self.toroidal_cache.height_view().is_none();
                    let budget_ms = if is_cold { 120.0 } else if tor_lead_active { 3.5 } else { 2.5 };
                    self.toroidal_cache.update_live(
                        device,
                        queue,
                        tor_focus,
                        budget_ms,
                    )
                } else {
                    self.toroidal_cache.update(
                        device,
                        queue,
                        tor_focus,
                        max_faces,
                    )
                };
                timings.toroidal_ms = tor_stats.page_in_ms;
                toroidal_active = self.toroidal_cache.height_view().is_some();
                if toroidal_active {
                    let faces = self.toroidal_cache.faces().to_vec();
                    let ring = self.toroidal_cache.ring();
                    let packed = crate::toroidal::pack_faces_uniform_with_ring(&faces, ring);
                    toroidal_faces_packed = Some(packed);
                    let (res_lo, res_hi) = self.toroidal_cache.residency_masks(tor_focus);
                    uniforms.tor_residency = res_lo;
                    uniforms.tor_residency_hi = res_hi;
                    if tor_lead_active {
                        uniforms.tor_focus_world_f32 = [tor_focus[0] as f32, tor_focus[1] as f32, tor_focus[2] as f32, 1.0];
                    }
                    let horizon_off = std::env::var("NOVA_HORIZON_OFF").as_deref() == Ok("1");
                    if !horizon_off && !matches!(req.view, LookdevView::LowLunarOrbit) {
                        let t_hz = std::time::Instant::now();
                        let h_atlas = self.toroidal_cache.height_view().unwrap();
                        let h_view = self.horizon_runner.ensure_updated(
                            device,
                            queue,
                            h_atlas,
                            [eye_out.x, eye_out.y, eye_out.z],
                            [sun_dir.x, sun_dir.y, sun_dir.z],
                            settings.tier,
                            ring,
                            packed as u32,
                        );
                        timings.horizon_ms = t_hz.elapsed().as_secs_f64() * 1000.0;
                        frame_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                            label: Some("frame-bg-with-horizon"),
                            layout: &self.frame_bgl,
                            entries: &[
                                wgpu::BindGroupEntry {
                                    binding: 0,
                                    resource: self.uniform_buffer.as_entire_binding(),
                                },
                                wgpu::BindGroupEntry {
                                    binding: 1,
                                    resource: wgpu::BindingResource::TextureView(shadow_view),
                                },
                                wgpu::BindGroupEntry {
                                    binding: 2,
                                    resource: wgpu::BindingResource::Sampler(&self.shadow_samp),
                                },
                                wgpu::BindGroupEntry {
                                    binding: 3,
                                    resource: wgpu::BindingResource::TextureView(h_view),
                                },
                            ],
                        });
                    }
                }
            }
            let height_tile_atlas = if toroidal_active {
                self.toroidal_cache.height_view().map(|v| (v.clone(), 1.0_f32, 0.0_f32, 0.0_f32))
            } else {
                None
            };
            let (local_sldem_normal, tile_half, tile_lat0, tile_lon0) = match height_tile_atlas {
                Some((v, h, la, lo)) => (Some(v), h, la, lo),
                None => (None, 0.0_f32, site_deg.0 as f32, site_deg.1 as f32),
            };
            if use_local_sldem_n && local_sldem_normal.is_none() {
                eprintln!(
                    "Phase2: height-tile atlas not bound; equirect DEM normals still active until tiles assemble"
                );
            }
            let clipmap_n_view = if diag_dem_n_off {
                &normal_flat
            } else if let Some(ref v) = local_sldem_normal {
                v
            } else {
                globe_normal.as_ref().unwrap_or(&normal_flat)
            };
            let globe_n_view = if diag_dem_n_off {
                &normal_flat
            } else if matches!(lod.band, GlobeLodBand::Descent | GlobeLodBand::Near) {
                clipmap_n_view
            } else {
                globe_normal.as_ref().unwrap_or(&normal_flat)
            };
            // Stash local atlas params for the frame uniform rewrite below.
            if local_sldem_normal.is_some() {
                local_n_half_deg = tile_half;
                local_n_center_lat = tile_lat0;
                local_n_center_lon = tile_lon0;
            } else {
                local_n_half_deg = 0.0_f32;
                local_n_center_lat = site_deg.0 as f32;
                local_n_center_lon = site_deg.1 as f32;
            }
            let t_globe_bg = std::time::Instant::now();
            let globe_albedo_view = if diag_flat {
                if lookdev_verbose() {
                    eprintln!("DIAG flat albedo: globe -> gray 128 (relief lighting, no globe grade)");
                }
                self.flat_gray_albedo_view.as_ref().expect("flat gray cached")
            } else if !is_llo_parity {
                self.wac_global_albedo_deshaded_view
                    .as_ref()
                    .or(self.wac_global_albedo_view.as_ref())
                    .expect("wac albedo cached")
            } else {
                self.wac_global_albedo_view.as_ref().expect("wac albedo cached")
            };
            let globe_mat = if diag_flat {
                let mut m = MaterialUniforms::underlay(&settings);
                m.detail_strength = 0.0;
                m.detail_tiling = 0.0;
                m.site_lat_deg = lookdev_site_deg().0 as f32;
                m.site_lon_east_deg = lookdev_site_deg().1 as f32;
                m._plume_pad = if diag_dem_n_off {
                    if diag_flat { 1.0 } else { 0.0 }
                } else if local_sldem_normal.is_some() || globe_normal.is_some() {
                    1.0
                } else {
                    0.0
                };
                m
            } else {
                let mut m = MaterialUniforms::underlay(&settings);
                m.detail_strength = surface_detail_strength;
                m.detail_tiling = 4096.0;
                m.site_lat_deg = lookdev_site_deg().0 as f32;
                m.site_lon_east_deg = lookdev_site_deg().1 as f32;
                m._plume_pad = 1.0;
                m
            };
            let (globe_detail, globe_metal, globe_rough) = if diag_flat {
                (&detail_neutral, &metallic_zero, &roughness_half)
            } else {
                (&detail_neutral, &micro_regolith_packed_view, &surface_detail_view)
            };
            let globe_bg = make_material_bind_group(
                device,
                queue,
                &tex_bgl,
                &globe_sampler,
                globe_albedo_view,
                globe_detail,
                globe_metal,
                globe_rough,
                globe_n_view,
                globe_mat,
                "nasa_lunar_global",
            );
            if lookdev_profile() {
                eprintln!(
                    "globe bind group (cached albedo) {:.2} ms",
                    t_globe_bg.elapsed().as_secs_f64() * 1000.0
                );
            }
            material_bgs.insert("nasa_lunar_global".into(), globe_bg);

            // Phase 2 (t178): ±8° WAC100 site crop removed from the render path.
            // Global albedo comes from the 16 ppd equirect until the full-globe
            // KTX2 cubemap pyramid is bound.
            let detail_wac100 = &detail_neutral;
            let wac100_half_f = 0.0_f32;

            // Descent/LLO: same global WAC collar as the orbital globe (Sol/RSS one colour).
            // Close/pad (Near band): site surround over WAC for local context.
            let surround_rel = settings.surround_albedo_rel();
            let surround_path = req.assets_root.join(surround_rel);
            let surround_half_m = terrain::SurroundBounds::REINER_HALF_EXTENT_M as f32;
            let collar_bg = if matches!(lod.band, GlobeLodBand::Descent | GlobeLodBand::Near) {
                if lookdev_verbose() {
                    eprintln!(
                        "Descent/LLO collar: {} + {} normals",
                        if diag_flat { "flat gray" } else { "global WAC" },
                        if local_sldem_normal.is_some() && !diag_dem_n_off {
                            "height-tile bicubic slopes"
                        } else if diag_dem_n_off {
                            "vertex/flat (DEM n off)"
                        } else {
                            "equirect DEM"
                        }
                    );
                }
                if diag_flat {
                    make_albedo_bind_group_rgba(
                        device,
                        queue,
                        &tex_bgl,
                        &globe_sampler,
                        1,
                        1,
                        &[128, 128, 128, 255],
                        &detail_neutral,
                        &metallic_zero,
                        &roughness_half,
                        clipmap_n_view,
                        {
                            let mut m = MaterialUniforms::underlay(&settings);
                            m.detail_strength = 0.0;
                            m.detail_tiling = 0.0;
                            // Anchor site_lat/lon to the actual landing site (not toroidal dummy 0,0)
                            // so world_to_east_north stays sub-millimeter near the pad and matches sim::terrain_eval.
                            let (slat, slon) = lookdev_site_deg();
                            m.site_lat_deg = slat as f32;
                            m.site_lon_east_deg = slon as f32;
                            // Flat albedo diag: keep DEM normals when available so shape reads.
                            // DEM-normal-off keeps this grade flag; flat placeholder -> vertex normals.
                            m._plume_pad = if diag_dem_n_off {
                                1.0
                            } else if local_sldem_normal.is_some() {
                                1.0
                            } else {
                                0.0
                            };
                            m
                        },
                        "nasa_lunar_collar_descent",
                    )?
                } else {
                    let _collar_albedo = clipmap_albedo_atlas_path()
                        .unwrap_or_else(|| globe.albedo_path.clone());
                    if lookdev_verbose() {
                        if toroidal_active && self.toroidal_cache.albedo_view().is_some() {
                            eprintln!(
                                "Descent/LLO collar albedo: toroidal BC1 tiles L0-L7 (static atlas and 16 ppd equirect unused below 150 km)"
                            );
                        } else if clipmap_albedo_atlas_path().is_some() {
                            eprintln!(
                                "Descent/LLO collar albedo: BC1 clipmap atlas (16 ppd equirect unused below 150 km)"
                            );
                        } else {
                            eprintln!(
                                "Descent/LLO collar albedo: still 16 ppd equirect (clipmap albedo atlas missing)"
                            );
                        }
                    }
                    let collar_albedo_view = if toroidal_active {
                        self.toroidal_cache.albedo_view().unwrap().clone()
                    } else if !is_llo_parity {
                        self.wac_global_albedo_deshaded_view
                            .as_ref()
                            .or(self.wac_global_albedo_view.as_ref())
                            .expect("wac albedo cached")
                            .clone()
                    } else {
                        // Reuse the once-cached raw WAC view for bit-exact LLO parity.
                        self.wac_global_albedo_view
                            .as_ref()
                            .expect("wac albedo cached")
                            .clone()
                    };
                    make_material_bind_group(
                        device,
                        queue,
                        &tex_bgl,
                        &terrain_repeat_sampler,
                        &collar_albedo_view,
                        detail_wac100,
                        &micro_regolith_packed_view,
                        &surface_detail_view,
                        clipmap_n_view,
                        {
                            let mut m = MaterialUniforms::underlay(&settings);
                            // Keep §4.1 grain freeze; WAC100 arrives via surround, not detail multiply.
                            m.detail_strength = 0.0;
                            m.detail_tiling = 4096.0;
                            m.surround_half_extent_m = wac100_half_f;
                            let (slat, slon) = lookdev_site_deg();
                            m.site_lat_deg = slat as f32;
                            m.site_lon_east_deg = slon as f32;
                            // Keep collar grade when only DEM normals are disabled.
                            m._plume_pad = 1.0;
                            m
                        },
                        "nasa_lunar_collar_descent",
                    )
                }
            } else if surround_path.is_file() {
                // Surround + WAC must be ensured without holding `globe` borrow — path already known.
                let surround_rel_owned = surround_rel.to_string();
                let surround_path_owned = surround_path.clone();
                let assets_root_owned = req.assets_root.to_path_buf();
                // Drop disjoint borrows by using only cached views + cloned paths.
                let _ = (&surround_rel_owned, &surround_path_owned, &assets_root_owned);
                if lookdev_verbose() {
                    eprintln!(
                        "surround albedo {} half_extent_m={:.0} (tier {} px, cached)",
                        surround_rel, surround_half_m, settings.surround_tex_size
                    );
                }
                // ensure_surround needs &mut self; we cannot call it while `globe` is borrowed.
                // Surround is ensured later via pre-cached path if missing — see pre-ensure below.
                let surround_view = self
                    .surround_albedo_cache
                    .as_ref()
                    .map(|(_, v)| v)
                    .expect("surround albedo must be pre-cached");
                let wac_view = if !is_llo_parity {
                    self.wac_global_albedo_deshaded_view
                        .as_ref()
                        .or(self.wac_global_albedo_view.as_ref())
                        .expect("wac albedo cached")
                } else {
                    self.wac_global_albedo_view.as_ref().expect("wac albedo cached")
                };
                let mut m = MaterialUniforms::underlay_with_surround(&settings, surround_half_m);
                m.detail_strength = surface_detail_strength;
                m.detail_tiling = 4096.0;
                if globe_normal.is_some() {
                    m._plume_pad = 1.0;
                }
                make_material_bind_group(
                    device,
                    queue,
                    &tex_bgl,
                    &globe_sampler,
                    wac_view,
                    surround_view,
                    &micro_regolith_packed_view,
                    &surface_detail_view,
                    globe_normal.as_ref().unwrap_or(&normal_flat),
                    m,
                    "nasa_lunar_collar",
                )
            } else {
                eprintln!("surround albedo missing at {surround_path:?}; collar keeps WAC");
                material_bgs["nasa_lunar_global"].clone()
            };
            material_bgs.insert("nasa_lunar_collar".into(), collar_bg);

            // t163: no NAC mesh material while the patch is permanently off.
            if lookdev_includes_nac_for_band(lod.band) {
            // Close/pad: full NAC photo HF, feather 0.15, gain 1.70 (protect step 7).
            let nac_gain_boost = 1.70_f64;
            let nac_feather = 0.15_f64;
            let (nw, nh, mut nac_rgba) = terrain::build_nac_albedo_matched_feathered_ex(
                req.assets_root,
                nac_gain_boost,
                nac_feather,
                0,
                false,
                0,
            ).map_err(LookdevError::Terrain)?;
            if std::env::var("NOVA_DIAG_FLAT_ALBEDO").as_deref() == Ok("1") {
                let mut mean = 0.0_f32;
                let mut n = 0_u32;
                for i in (0..nac_rgba.len()).step_by(4) {
                    if nac_rgba[i + 3] > 8 {
                        mean += nac_rgba[i] as f32;
                        n += 1;
                    }
                }
                let g = if n > 0 { (mean / n as f32).round().clamp(32.0, 220.0) as u8 } else { 128 };
                for i in (0..nac_rgba.len()).step_by(4) {
                    nac_rgba[i] = g;
                    nac_rgba[i + 1] = g;
                    nac_rgba[i + 2] = g;
                }
                eprintln!(
                    "DIAG flat albedo: NASA RGB -> gray {g} (alpha/feather kept; mesh/DEM unchanged)"
                );
            }
            let nasa_bg = make_albedo_bind_group_rgba(
                device,
                queue,
                &tex_bgl,
                &sampler,
                nw,
                nh,
                &nac_rgba,
                &detail_neutral,
                &metallic_zero,
                &roughness_half,
                &normal_flat,
                {
                    let mut m = MaterialUniforms::nac_prelit(&settings);
                    m.detail_strength = 0.0;
                    m.detail_tiling = 0.0;
                    m
                },
                "nasa_lunar_matched",
            )?;
            material_bgs.insert("nasa_lunar".into(), nasa_bg);
            }

            let upload_cpu = |cpu: &crate::mesh::CpuMesh, bg: &wgpu::BindGroup| -> DrawItem {
                let positions: Vec<[f32; 3]> = cpu.vertices.iter().map(|v| v.position).collect();
                let rel = translate_positions_camera_relative(&positions, eye_out, DVec3::ZERO);
                let mut verts = Vec::with_capacity(cpu.vertices.len());
                for (i, v) in cpu.vertices.iter().enumerate() {
                    verts.push(Vertex {
                        position: rel[i],
                        normal: v.normal,
                        uv: v.uv,
                    });
                }
                DrawItem {
                    mesh: GpuMesh::upload(device, &verts, &cpu.indices),
                    bind_group: bg.clone(),
                    role: DrawRole::Other,
                }
            };

            // Underlay stays geometrically intact (no triangle punch). A stencil
            // coverage prepass marks pixels where the NAC texel is opaque; the
            // underlay pipeline then skips those pixels so the coarse LDEM globe
            // cannot win reversed-Z inside deep NAC crater floors. Feather alpha
            // < 0.98 does not mark stencil, so the blend band keeps its underlay.
            // Globe also samples site-local surround in world space (same material as collar)
            // so mid-alt ground between camera and site is not forced to coarse WAC-only.
            let globe_bg = material_bgs
                .get("nasa_lunar_collar")
                .unwrap_or(&material_bgs["nasa_lunar_global"]);
            let t_camrel = std::time::Instant::now();
            // GPU anchor-offset fast path for live descent: upload coarse globe ONCE in Moon-centered
            // coordinates and pass (-eye_out) in MaterialUniforms.mesh_origin_cam (zero CPU vertex rewrite).
            // Single-frame lookdev_frame keeps legacy CPU cam-rel so 100 km LLO stays 0-pixel-diff.
            let (globe_mesh_gpu, globe_draw_bg) = if req.live_sim_pose.is_some() && toroidal_active {
                let mesh = if let Some((gk, gm)) = self.globe_gpu_static_cache.as_ref() {
                    if *gk == coarse_key && gm.index_count == globe.mesh.indices.len() as u32 {
                        gm.clone()
                    } else {
                        let m = GpuMesh::upload(device, &globe.mesh.vertices, &globe.mesh.indices);
                        self.globe_gpu_static_cache = Some((coarse_key, m.clone()));
                        m
                    }
                } else {
                    let m = GpuMesh::upload(device, &globe.mesh.vertices, &globe.mesh.indices);
                    self.globe_gpu_static_cache = Some((coarse_key, m.clone()));
                    m
                };
                let globe_albedo_v = self.toroidal_cache.albedo_view().unwrap();
                let globe_height_v = self.toroidal_cache.height_view().unwrap();
                let mut gm = MaterialUniforms::underlay(&settings);
                gm.detail_strength = 0.0;
                gm.detail_tiling = 4096.0;
                let (slat, slon) = lookdev_site_deg();
                gm.site_lat_deg = slat as f32;
                gm.site_lon_east_deg = slon as f32;
                gm._plume_pad = 1.0;
                gm.mesh_origin_cam = [(-eye_out.x) as f32, (-eye_out.y) as f32, (-eye_out.z) as f32, 0.0];
                let bg = make_material_bind_group(
                    device,
                    queue,
                    &tex_bgl,
                    &terrain_repeat_sampler,
                    globe_albedo_v,
                    &detail_neutral,
                    &micro_regolith_packed_view,
                    &surface_detail_view,
                    globe_height_v,
                    gm,
                    "nasa_lunar_globe_gpu_anchor",
                );
                (mesh, bg)
            } else {
                let positions: Vec<[f32; 3]> =
                    globe.mesh.vertices.iter().map(|v| v.position).collect();
                let rel = translate_positions_camera_relative(&positions, eye_out, DVec3::ZERO);
                let mut verts = Vec::with_capacity(globe.mesh.vertices.len());
                for (i, v) in globe.mesh.vertices.iter().enumerate() {
                    verts.push(Vertex {
                        position: rel[i],
                        normal: v.normal,
                        uv: v.uv,
                    });
                }
                let reused = if let Some((gk, gm)) = self.globe_gpu_cache.as_ref() {
                    if *gk == coarse_key
                        && gm.index_count == globe.mesh.indices.len() as u32
                        && gm.update_vertices(queue, &verts)
                    {
                        Some(gm.clone())
                    } else {
                        None
                    }
                } else {
                    None
                };
                let mesh = match reused {
                    Some(m) => m,
                    None => {
                        let m = GpuMesh::upload_updatable(device, &verts, &globe.mesh.indices);
                        self.globe_gpu_cache = Some((coarse_key, m.clone()));
                        m
                    }
                };
                (mesh, globe_bg.clone())
            };
            let mut globe_draw = DrawItem {
                mesh: globe_mesh_gpu,
                bind_group: globe_draw_bg,
                role: DrawRole::Underlay,
            };
            globe_draw.role = DrawRole::Underlay;
            let skip_coarse_globe_under_collar =
                align_collar && local_collar.is_some() && cam_alt_for_collar < 2_500.0;
            if !skip_coarse_globe_under_collar {
                draws.push(globe_draw);
            }
            if let Some((collar, collar_pos64)) = local_collar {
                let mut collar_draw = if align_collar {
                    let collar_key = active_collar_key;
                    if req.live_sim_pose.is_some() && toroidal_active {
                        // GPU anchor-relative collar: upload collar vertices ONCE per cache miss relative
                        // to collar_anchor_f64 (<50 m from lander -> <0.003 mm f32 precision) and pass
                        // (collar_anchor - eye_out) in MaterialUniforms.mesh_origin_cam.
                        let (anchor, mesh) = if let (Some(k), Some((ck, anc, gm))) =
                            (collar_key, self.collar_gpu_cache.as_ref())
                        {
                            if *ck == k && gm.index_count == collar.indices.len() as u32 {
                                (*anc, gm.clone())
                            } else {
                                let anc_new = collar_pos64
                                    .first()
                                    .map(|p| DVec3::from_array(*p))
                                    .unwrap_or(eye_out);
                                let mut verts = Vec::with_capacity(collar.vertices.len());
                                for (v, p64) in collar.vertices.iter().zip(collar_pos64.iter()) {
                                    verts.push(Vertex {
                                        position: [
                                            (p64[0] - anc_new.x) as f32,
                                            (p64[1] - anc_new.y) as f32,
                                            (p64[2] - anc_new.z) as f32,
                                        ],
                                        normal: v.normal,
                                        uv: v.uv,
                                    });
                                }
                                let m = GpuMesh::upload(device, &verts, &collar.indices);
                                self.collar_gpu_cache = Some((k, anc_new, m.clone()));
                                (anc_new, m)
                            }
                        } else {
                            let anc_new = collar_pos64
                                .first()
                                .map(|p| DVec3::from_array(*p))
                                .unwrap_or(eye_out);
                            let mut verts = Vec::with_capacity(collar.vertices.len());
                            for (v, p64) in collar.vertices.iter().zip(collar_pos64.iter()) {
                                verts.push(Vertex {
                                    position: [
                                        (p64[0] - anc_new.x) as f32,
                                        (p64[1] - anc_new.y) as f32,
                                        (p64[2] - anc_new.z) as f32,
                                    ],
                                    normal: v.normal,
                                    uv: v.uv,
                                });
                            }
                            let m = GpuMesh::upload(device, &verts, &collar.indices);
                            if let Some(k) = collar_key {
                                self.collar_gpu_cache = Some((k, anc_new, m.clone()));
                            }
                            (anc_new, m)
                        };
                        let col_albedo_v = self.toroidal_cache.albedo_view().unwrap();
                        let col_height_v = self.toroidal_cache.height_view().unwrap();
                        let mut cm = MaterialUniforms::underlay(&settings);
                        cm.detail_strength = 0.0;
                        cm.detail_tiling = 4096.0;
                        let (slat, slon) = lookdev_site_deg();
                        cm.site_lat_deg = slat as f32;
                        cm.site_lon_east_deg = slon as f32;
                        cm._plume_pad = 1.0;
                        cm.mesh_origin_cam = [
                            (anchor.x - eye_out.x) as f32,
                            (anchor.y - eye_out.y) as f32,
                            (anchor.z - eye_out.z) as f32,
                            0.0,
                        ];
                        let cbg = make_material_bind_group(
                            device,
                            queue,
                            &tex_bgl,
                            &terrain_repeat_sampler,
                            col_albedo_v,
                            &detail_neutral,
                            &micro_regolith_packed_view,
                            &surface_detail_view,
                            col_height_v,
                            cm,
                            "nasa_lunar_collar_gpu_anchor",
                        );
                        DrawItem {
                            mesh,
                            bind_group: cbg,
                            role: DrawRole::Underlay,
                        }
                    } else {
                        let mut verts = Vec::with_capacity(collar.vertices.len());
                        for (v, p64) in collar.vertices.iter().zip(collar_pos64.iter()) {
                            verts.push(Vertex {
                                position: [
                                    (p64[0] - eye_out.x) as f32,
                                    (p64[1] - eye_out.y) as f32,
                                    (p64[2] - eye_out.z) as f32,
                                ],
                                normal: v.normal,
                                uv: v.uv,
                            });
                        }
                        let reused_mesh = if let (Some(k), Some((ck, _anc, gm))) =
                            (collar_key, self.collar_gpu_cache.as_ref())
                        {
                            if *ck == k && gm.index_count == collar.indices.len() as u32 && gm.update_vertices(queue, &verts) {
                                Some(gm.clone())
                            } else {
                                None
                            }
                        } else {
                            None
                        };
                        let mesh = match reused_mesh {
                            Some(m) => m,
                            None => {
                                let m = GpuMesh::upload_updatable(device, &verts, &collar.indices);
                                if let Some(k) = collar_key {
                                    self.collar_gpu_cache = Some((k, eye_out, m.clone()));
                                }
                                m
                            }
                        };
                        DrawItem {
                            mesh,
                            bind_group: material_bgs["nasa_lunar_collar"].clone(),
                            role: DrawRole::Underlay,
                        }
                    }
                } else {
                    upload_cpu(collar, &material_bgs["nasa_lunar_collar"])
                };
                collar_draw.role = DrawRole::Underlay;
                draws.push(collar_draw);
                if lookdev_verbose() {
                    eprintln!(
                        "collar drawn intact ({}) verts={} indices={}",
                        if align_collar { "f64 cam-rel" } else { "orbital/far" },
                        collar.vertices.len(),
                        collar.indices.len()
                    );
                }
            } else if lookdev_verbose() {
                eprintln!("no local collar; globe intact");
            }
            timings.camrel_ms = t_camrel.elapsed().as_secs_f64() * 1000.0;
            if lookdev_profile() {
                eprintln!(
                    "globe/collar cam-rel+upload {:.2} ms (coarse_verts={} collar_verts={})",
                    timings.camrel_ms,
                    globe.mesh.vertices.len(),
                    local_collar.map(|(m, _)| m.vertices.len()).unwrap_or(0)
                );
            }
            // Feathered / gain-matched NAC orthophoto on Moon-centered 2 m mesh
            // for mid-alt (Descent) and close (Near) bands — not Orbital.
            if lookdev_includes_nac_for_band(lod.band) {
                let terrain = terrain_nac.as_ref().expect("NAC band requires heightfield");
                // True NAC elevation + tiny z-fight bias only (not a height slab).
                let bias = terrain::NAC_ZFIGHT_BIAS_M;
                let mut nac_mesh = terrain.mesh.clone();
                for v in &mut nac_mesh.vertices {
                    let px = v.position[0] as f64;
                    let py = v.position[1] as f64;
                    let pz = v.position[2] as f64;
                    let r = (px * px + py * py + pz * pz).sqrt().max(1.0);
                    let s = (r + bias) / r;
                    v.position = [(px * s) as f32, (py * s) as f32, (pz * s) as f32];
                }
                let mut nac_draw = upload_cpu(&nac_mesh, &material_bgs["nasa_lunar"]);
                nac_draw.role = DrawRole::Nac;
                draws.push(nac_draw);
                eprintln!(
                    "NAC mesh drawn band={:?} verts={} zfight_bias_m={}",
                    lod.band,
                    nac_mesh.vertices.len(),
                    bias
                );
            }

            // Lander + mesh vacuum plume at the pad, oriented to local ENU
            // (model +Y → local up / body +z; plume along −up into the surface).
            let site = active_site_deg;
            let lat = site.0.to_radians();
            let lon = site.1.to_radians();
            let up = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let east = DVec3::new(-up.z, 0.0, up.x).normalize();
            let north = up.cross(east).normalize();
            // Global height source: prefer live L8 .pak TerrainEval (works at ANY lat/lon on the Moon),
            // falling back to SLDEM / LDEM if .pak is absent.
            let ground_h_m = self.pak_terrain_eval.as_ref()
                .map(|te| te.eval_height_only_m([up.x, up.y, up.z]).0 as f64)
                .or_else(|| self.global_sldem.as_ref().and_then(|g| g.try_height_m(site.1, site.0).map(|h| h as f64)))
                .or_else(|| self.global_ldem.as_ref().map(|g| g.height_m(site.1, site.0) as f64))
                .or_else(|| terrain_nac.as_ref().map(|t| t.reference_elevation_m as f64))
                .unwrap_or(-1_765.0);
            if lookdev_verbose() {
                eprintln!(
                    "lander ground: sldem_h={ground_h_m:.1} m site=({:.3},{:.3}) nac_ref={}",
                    site.0,
                    site.1,
                    terrain_nac
                        .as_ref()
                        .map(|t| format!("{:.1}", t.reference_elevation_m))
                        .unwrap_or_else(|| "off".into())
                );
            }
            // Step 9d: NAC patch is not drawn (lookdev_includes_nac_for_band == false), so adding
            // NAC_ZFIGHT_BIAS_M (2.0 m) floated the landed lander 2.0 m above SLDEM, detaching its
            // 15-deg shadow by 2.0 / tan(15 deg) = 7.46 m in DescentPriCutoff (and 16 m = 59.7 m in
            // LanderPadCrosslit). Only keep NAC_ZFIGHT_BIAS_M + PAD_HOVER_M on LanderPad/BoulderField
            // so step9c_pad.png stays bit-for-bit unchanged.
            let nac_bias = if lookdev_includes_nac_for_band(lod.band)
                || matches!(req.view, LookdevView::LanderPad | LookdevView::BoulderField)
            {
                terrain::NAC_ZFIGHT_BIAS_M
            } else {
                0.0
            };
            // Pad look-dev: hover so the mesh plume below the engine is above
            // the surface instead of buried in the terrain (depth-occluded).
            let hover_m = match req.view {
                LookdevView::LanderPad | LookdevView::BoulderField => PAD_HOVER_M,
                LookdevView::LanderPadCrosslit | LookdevView::DescentPriCutoff | LookdevView::FootpadCloseup => 0.0,
                LookdevView::DescentVfx | LookdevView::DescentPri10m => 10.0,
                LookdevView::DescentPri2m => 2.0,
                _ => 0.0,
            };
            // Exact 6-pad terrain-triangle contact seating: query the ACTUAL GPU-displaced rendered
            // triangle surface at all 6 hexagonal footpad (east, north) footprints so every footpad sole
            // (sole_y_m = 0.0181 m) sits at >= +2.0 mm clearance above the rendered triangle surface.
            let pad_geom = lander.footpad_geometry();
            let mut pad_r_gpu = [MOON_RADIUS_M + ground_h_m; crate::lander::NOVA_C_FOOTPAD_COUNT];
            let mut max_cpu_gpu_diff_mm = 0.0_f64;
            // Only scan rendered triangles for static lookdev seating (lookdev_frame /
            // measure_settled_gpu_clearance). Live 6-DOF already seats via sim — the 6×
            // ~500k-triangle raycast was ~700–900 ms/frame on RTX 3060 DescentPriCutoff.
            let seat_on_triangles = req.live_sim_pose.is_none()
                && hover_m <= 50.0
                && matches!(
                    req.view,
                    LookdevView::LanderPad
                        | LookdevView::LanderPadCrosslit
                        | LookdevView::BoulderField
                        | LookdevView::DescentVfx
                        | LookdevView::DescentPri10m
                        | LookdevView::DescentPri2m
                        | LookdevView::DescentPriCutoff
                        | LookdevView::FootpadCloseup
                );
            let t_seat = std::time::Instant::now();
            let cam_alt_seat = {
                let d = eye_out.normalize();
                let lat = d.y.clamp(-1.0, 1.0).asin().to_degrees();
                let lon = d.z.atan2(d.x).to_degrees().rem_euclid(360.0);
                camera_agl_m(eye_out, self.sample_ground_h_m(lat, lon))
            };
            if let Some((collar, collar_pos64)) = local_collar.filter(|_| seat_on_triangles) {
                for (pi, [pe, pn]) in pad_geom.pads_enu.iter().enumerate() {
                    let pad_dir = (up * MOON_RADIUS_M + east * *pe + north * *pn).normalize();
                    if let Some(r_tri) = rendered_collar_surface_radius_at_dir(
                        collar_pos64,
                        &collar.indices,
                        pad_dir,
                        eye_out,
                        cam_alt_seat,
                    ) {
                        pad_r_gpu[pi] = r_tri;
                        if let Some(te) = self.pak_terrain_eval.as_ref() {
                            let r_cpu = MOON_RADIUS_M + te.eval_height_only_m([pad_dir.x, pad_dir.y, pad_dir.z]).0 as f64;
                            max_cpu_gpu_diff_mm = max_cpu_gpu_diff_mm.max((r_tri - r_cpu).abs() * 1000.0);
                        }
                    }
                }
            }
            let max_pad_r_gpu = pad_r_gpu.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let lander_r = if nac_bias > 0.0 {
                MOON_RADIUS_M + ground_h_m + nac_bias
            } else {
                // Seat highest footpad sole at +2.0 mm above rendered triangle surface (>= 0 mm on all 6 pads).
                max_pad_r_gpu - (pad_geom.sole_y_m as f64) + 0.002
            };
            if seat_on_triangles
                && matches!(
                    req.view,
                    LookdevView::DescentPriCutoff
                        | LookdevView::FootpadCloseup
                        | LookdevView::LanderPadCrosslit
                )
            {
                let mut clear_mm = [0.0_f64; crate::lander::NOVA_C_FOOTPAD_COUNT];
                let mut min_c = f64::INFINITY;
                for pi in 0..crate::lander::NOVA_C_FOOTPAD_COUNT {
                    let sole_r = lander_r + hover_m + (pad_geom.pad_min_y_m[pi] as f64);
                    clear_mm[pi] = (sole_r - pad_r_gpu[pi]) * 1000.0;
                    min_c = min_c.min(clear_mm[pi]);
                }
                eprintln!(
                    "footpad clearance (mm): pad0={:+.1} pad1={:+.1} pad2={:+.1} pad3={:+.1} pad4={:+.1} pad5={:+.1} min={:+.1} sole_y={:.4}m cpu_gpu_max_diff={:.2}mm site=({:.3},{:.3}) seat_ms={:.2}",
                    clear_mm[0], clear_mm[1], clear_mm[2], clear_mm[3], clear_mm[4], clear_mm[5], min_c, pad_geom.sole_y_m, max_cpu_gpu_diff_mm, site.0, site.1,
                    t_seat.elapsed().as_secs_f64() * 1000.0
                );
            } else if lookdev_profile() {
                eprintln!(
                    "footpad seating skipped (live={}, seat_on={}, {:.2} ms)",
                    req.live_sim_pose.is_some(),
                    seat_on_triangles,
                    t_seat.elapsed().as_secs_f64() * 1000.0
                );
            }
            let (east, north, up, lander_origin, hover_m, ground_origin_cam) =
                if let Some(ref sp) = req.live_sim_pose {
                    let e = DVec3::from_array(sp.body_east_mci).normalize();
                    let n = DVec3::from_array(sp.body_north_mci).normalize();
                    let u = DVec3::from_array(sp.body_up_mci).normalize();
                    let lo = DVec3::from_array(sp.lander_origin_mci);
                    let ldir = lo.normalize();
                    let go_cam = crate::vfx::cam_rel_f32(ldir * sp.ground_r_m, eye_out);
                    (e, n, u, lo, sp.hat_m, go_cam)
                } else {
                    (
                        east,
                        north,
                        up,
                        up * (lander_r + hover_m),
                        hover_m,
                        crate::vfx::cam_rel_f32(up * lander_r, eye_out),
                    )
                };
            // Unconditional lander body frame for lit_pbr (altitude- and tilt-invariant across 0..90 deg).
            {
                let lo_cam = crate::vfx::cam_rel_f32(lander_origin, eye_out);
                let up_f32 = Vec3::new(up.x as f32, up.y as f32, up.z as f32).normalize_or(Vec3::Y);
                uniforms.lander_origin_cam = [lo_cam.x, lo_cam.y, lo_cam.z, 1.0];
                uniforms.lander_body_up = [up_f32.x, up_f32.y, up_f32.z, 0.0];
            }
            if matches!(
                req.view,
                LookdevView::LanderPad
                    | LookdevView::LanderPadCrosslit
                    | LookdevView::BoulderField
                    | LookdevView::DescentVfx
                    | LookdevView::DescentPri10m
                    | LookdevView::DescentPri2m
                    | LookdevView::DescentPriCutoff
                | LookdevView::FootpadCloseup
            ) {
                let (scour_s, foot_s, scour_r, pri_glow) = if let Some(ref sp) = req.live_sim_pose {
                    let glow = if sp.throttle > 0.02 && sp.hat_m < 35.0 {
                        sp.throttle * (1.0 - (sp.hat_m as f32 / 35.0)).clamp(0.0, 1.0).powf(1.5) * 1.1
                    } else {
                        0.0
                    };
                    (sp.scour_accum, sp.footpad_imprint, 8.0_f32, glow)
                } else {
                    match req.view {
                        LookdevView::DescentPri10m | LookdevView::DescentVfx => (0.65_f32, 0.0_f32, 9.0_f32, 0.34_f32),
                        LookdevView::DescentPri2m => (0.95_f32, 0.0_f32, 7.5_f32, 1.05_f32),
                        LookdevView::DescentPriCutoff | LookdevView::FootpadCloseup => (0.75_f32, 0.85_f32, 7.5_f32, 0.0_f32),
                        LookdevView::LanderPad | LookdevView::LanderPadCrosslit => (0.35_f32, 0.65_f32, 6.0_f32, 0.0_f32),
                        _ => (0.0_f32, 0.0_f32, 6.0_f32, 0.0_f32),
                    }
                };
                let tvc_vfx = if let Some(ref sp) = req.live_sim_pose {
                    plume::TvcState { pitch_rad: sp.tvc_pitch_rad, yaw_rad: sp.tvc_yaw_rad }
                } else {
                    plume::TvcState::default()
                };
                let noz_cam_arr = model_to_camera_relative_pad(
                    tvc_vfx.nozzle_exit_model(), east, north, up, lander_origin, eye_out,
                );
                let noz_cam = Vec3::from_array(noz_cam_arr);
                let thr_dir = Vec3::from_array(model_normal_to_world(
                    tvc_vfx.exhaust_dir_model(), east, north, up,
                )).normalize_or(-Vec3::Y);
                let local_up = Vec3::new(
                    lander_origin.normalize().x as f32,
                    lander_origin.normalize().y as f32,
                    lander_origin.normalize().z as f32,
                ).normalize_or(Vec3::Y);
                let denom = thr_dir.dot(local_up);
                let ray_hit_cam = if denom < -0.08 && hover_m < 60.0 {
                    let t_hit = (ground_origin_cam - noz_cam).dot(local_up) / denom;
                    if t_hit > 0.0 && t_hit < 120.0 {
                        noz_cam + thr_dir * t_hit
                    } else {
                        ground_origin_cam
                    }
                } else {
                    ground_origin_cam
                };
                uniforms.csm_vfx_flags[1] = scour_s;
                uniforms.csm_vfx_flags[2] = foot_s;
                uniforms.csm_vfx_flags[3] = hover_m as f32;
                uniforms.vfx_origin_cam = [ray_hit_cam.x, ray_hit_cam.y, ray_hit_cam.z, scour_r];
                uniforms.pri_glow_params = [pri_glow, scour_s, foot_s, hover_m as f32];
            }
            {
                let c = lander_origin - eye_out;
                let center_cam = Vec3::new(c.x as f32, c.y as f32, c.z as f32);
                let half = match req.view {
                    // Step 9b/9d CSM Cascade 0 tight lander volume: 22 m on LanderPad (unchanged),
                    // 24 m on 15-deg cross-lit / cutoff views so the full 16.4 m bus shadow stays
                    // strictly inside crisp Cascade 0 without blending into Cascade 1.
                    LookdevView::LanderPad | LookdevView::DescentVfx | LookdevView::DescentPri10m | LookdevView::DescentPri2m => 22.0_f32,
                    LookdevView::LanderPadCrosslit => 24.0_f32,
                    LookdevView::DescentPriCutoff => 14.0_f32,
                    LookdevView::FootpadCloseup => 10.0_f32,
                    LookdevView::BoulderField => 48.0_f32,
                    // Tight near cascade around the lander (~18-28 m). Far cascade (c1)
                    // covers terrain; a 2200 m single ortho made strut shadows ~2 m/texel
                    // and painted a bright circular cascade-edge halo at 120-167 m.
                    LookdevView::CloseField => {
                        let hat = req
                            .live_sim_pose
                            .as_ref()
                            .map(|sp| sp.hat_m as f32)
                            .unwrap_or(200.0);
                        (18.0_f32).max(hat * 0.12).min(28.0)
                    },
                    // Near/LLO: ortho must cover the visible ground; in live descent scale to altitude for crisp macro crater shadows.
                    LookdevView::NearField | LookdevView::NearFieldLowSun | LookdevView::NearFieldLowSunUpright => {
                        if let Some(ref sp) = req.live_sim_pose {
                            ((sp.hat_m as f32) * 2.0).clamp(900.0, 12000.0)
                        } else {
                            9000.0_f32
                        }
                    },
                    LookdevView::LowLunarOrbit | LookdevView::LowSunLimb => 28000.0_f32,
                    LookdevView::Orbital | LookdevView::EarthLimb => 48.0_f32,
                };
                shadow_volume = Some((center_cam, half));
            }
            let tvc_cur = if let Some(ref sp) = req.live_sim_pose {
                plume::TvcState { pitch_rad: sp.tvc_pitch_rad, yaw_rad: sp.tvc_yaw_rad }
            } else {
                plume::TvcState::default()
            };
            // Legacy additive glow cone is superseded by the physical 24-ring Planckian blackbody
            // double-walled procedural bell whenever `procedural_collar` is enabled on this craft.
            let uses_24ring_bell = self
                .craft_model_config
                .engine_bell_split
                .as_ref()
                .map(|r| r.procedural_collar)
                .unwrap_or(false);
            if bell_glow_level > 0.004 && !uses_24ring_bell {
                let cpu = plume::engine_glow_quads_gimbaled(&tvc_cur);
                let verts: Vec<Vertex> = cpu
                    .vertices
                    .iter()
                    .map(|v| Vertex {
                        position: model_to_camera_relative_pad(
                            v.position,
                            east,
                            north,
                            up,
                            lander_origin,
                            eye_out,
                        ),
                        normal: v.normal,
                        uv: v.uv,
                    })
                    .collect();
                let mesh = {
                    let reused = self.glow_gpu_mesh.as_ref().and_then(|gm| {
                        if gm.index_count == cpu.indices.len() as u32
                            && gm.update_vertices(queue, &verts)
                        {
                            Some(gm.clone())
                        } else {
                            None
                        }
                    });
                    match reused {
                        Some(m) => m,
                        None => {
                            let m = GpuMesh::upload_updatable(device, &verts, &cpu.indices);
                            self.glow_gpu_mesh = Some(m.clone());
                            m
                        }
                    }
                };
                draws.push(DrawItem {
                    mesh,
                    bind_group: self.glow_mat_bg.clone(),
                    role: DrawRole::Plume,
                });
            }

            if let Some(ref crash_st) = self.crash_render {
                // Phase 8: Dynamic impact crater bowl + raised rim + velocity-aligned ray decal
                // (strictly gated off when crash_render is None / llo parity).
                let cr = &crash_st.field.crater;
                if cr.active && cr.radius_m > 0.05 {
                    uniforms.crash_crater_center_cam = [
                        (cr.center_mci[0] - eye_out.x) as f32,
                        (cr.center_mci[1] - eye_out.y) as f32,
                        (cr.center_mci[2] - eye_out.z) as f32,
                        1.0,
                    ];
                    uniforms.crash_crater_params = [
                        cr.radius_m as f32,
                        cr.depth_m as f32,
                        cr.rim_height_m as f32,
                        cr.scorch_strength as f32,
                    ];
                    uniforms.crash_crater_dir = [
                        cr.vel_dir_mci[0] as f32,
                        cr.vel_dir_mci[1] as f32,
                        cr.vel_dir_mci[2] as f32,
                        cr.asymmetry as f32,
                    ];
                }

                // Partition real model.gltf triangles once into structural debris groups preserving
                // exact PBR textures, Kapton foil, solar arrays, and decals (ZERO primitive cubes).
                if self.cached_debris_meshes.is_none() {
                    self.cached_debris_meshes = Some(lander.partition_debris_meshes_with_rule(
                        &self.craft_debris_groups,
                        self.craft_body_origin_y_m,
                        self.craft_model_config.engine_bell_split.as_ref(),
                    ));
                }
                let debris_groups = self.cached_debris_meshes.as_ref().unwrap();

                let qrot = |quat: [f64; 4], v: [f32; 3]| -> [f32; 3] {
                    let [qw, qx, qy, qz] = [
                        quat[0] as f32,
                        quat[1] as f32,
                        quat[2] as f32,
                        quat[3] as f32,
                    ];
                    let tx = 2.0 * (qy * v[2] - qz * v[1]);
                    let ty = 2.0 * (qz * v[0] - qx * v[2]);
                    let tz = 2.0 * (qx * v[1] - qy * v[0]);
                    [
                        v[0] + qw * tx + (qy * tz - qz * ty),
                        v[1] + qw * ty + (qz * tx - qx * tz),
                        v[2] + qw * tz + (qx * ty - qy * tx),
                    ]
                };

                // Batch transformed debris triangles by real material (`M-1_A`, `M-1_B`, ...).
                let mut by_mat: std::collections::BTreeMap<String, (Vec<Vertex>, Vec<u32>)> =
                    std::collections::BTreeMap::new();
                let anchor_mci = crash_st.field.summary.impact_pos_mci;
                let mut max_scatter_m = 28.0_f32;
                for (fi, frag) in crash_st.field.fragments.iter().enumerate() {
                    let dx_a = (frag.pos_mci[0] - anchor_mci[0]) as f32;
                    let dy_a = (frag.pos_mci[1] - anchor_mci[1]) as f32;
                    let dz_a = (frag.pos_mci[2] - anchor_mci[2]) as f32;
                    max_scatter_m = max_scatter_m.max((dx_a * dx_a + dy_a * dy_a + dz_a * dz_a).sqrt() + 6.0);

                    let grp = debris_groups
                        .iter()
                        .find(|g| g.id == frag.mesh_group_id || g.id == frag.id)
                        .or_else(|| debris_groups.get(fi % debris_groups.len().max(1)));
                    let Some(grp) = grp else {
                        continue;
                    };
                    let cx = (frag.pos_mci[0] - eye_out.x) as f32;
                    let cy = (frag.pos_mci[1] - eye_out.y) as f32;
                    let cz = (frag.pos_mci[2] - eye_out.z) as f32;
                    for sm in &grp.sub_meshes {
                        let entry = by_mat
                            .entry(sm.material.clone())
                            .or_insert_with(|| (Vec::new(), Vec::new()));
                        let base = entry.0.len() as u32;
                        entry.0.reserve(sm.vertices.len());
                        for v in &sm.vertices {
                            let wp = qrot(frag.quat, v.position);
                            let wn = qrot(frag.quat, v.normal);
                            entry.0.push(Vertex {
                                position: [cx + wp[0], cy + wp[1], cz + wp[2]],
                                normal: wn,
                                uv: v.uv,
                            });
                        }
                        entry.1.extend(sm.indices.iter().map(|&ix| ix + base));
                    }
                }

                for (mat_name, (dv, di)) in by_mat {
                    if di.is_empty() {
                        continue;
                    }
                    let mesh = GpuMesh::upload(device, &dv, &di);
                    let bg = material_bgs
                        .get(&mat_name)
                        .or_else(|| material_bgs.get(&lander.primary_material))
                        .or_else(|| material_bgs.get("fallback"))
                        .expect("fallback")
                        .clone();
                    draws.push(DrawItem {
                        mesh,
                        bind_group: bg,
                        role: DrawRole::Other,
                    });
                }

                // Anchor shadow cascade 0 directly on the impact crater & debris scatter field so
                // every fragment casts attached, sun-accurate shadows (zero detached silhouettes).
                let anchor_cam = Vec3::new(
                    (anchor_mci[0] - eye_out.x) as f32,
                    (anchor_mci[1] - eye_out.y) as f32,
                    (anchor_mci[2] - eye_out.z) as f32,
                );
                shadow_volume = Some((anchor_cam, max_scatter_m.clamp(28.0, 68.0)));
                timings.lander_ms = 0.0;
            } else {
            if self.cached_lander_split.is_none() {
                self.cached_lander_split = Some(
                    lander.split_engine_bell_with_rule(self.craft_model_config.engine_bell_split.as_ref()),
                );
            }
            let (split_body_meshes, split_body_nodes, split_bell_opt) = self.cached_lander_split.as_ref().unwrap();
            let has_live_rigging = !self.craft_rigging.joints.is_empty()
                && (self.rigging_joint_values.iter().any(|(_, v)| v.abs() > 1e-6)
                    || self.leg_compression_m.iter().any(|&c| c.abs() > 1e-6));
            let rigged_storage;
            let (body_meshes, bell_mesh_opt, bell_rigged_by_joints): (
                &[crate::mesh::CpuMesh],
                Option<&crate::mesh::CpuMesh>,
                bool,
            ) = if has_live_rigging {
                let bell_nodes: Vec<String> = self
                    .craft_model_config
                    .engine_bell_split
                    .as_ref()
                    .map(|r| r.node_names.clone())
                    .unwrap_or_default();
                rigged_storage = lander::apply_rigging_pose(
                    split_body_meshes,
                    split_body_nodes,
                    split_bell_opt.as_ref(),
                    &bell_nodes,
                    &self.craft_rigging,
                    &self.rigging_joint_values,
                    &self.leg_compression_m,
                );
                let bell_has_joint = self.craft_rigging.joints.iter().any(|j| {
                    j.gltf_nodes.iter().any(|n| n == "__engine_bell__" || bell_nodes.iter().any(|bn| bn == n))
                        && self.rigging_joint_values.iter().any(|(id, v)| id == &j.id && v.abs() > 1e-6)
                });
                (&rigged_storage.0, rigged_storage.1.as_ref(), bell_has_joint)
            } else {
                (split_body_meshes.as_slice(), split_bell_opt.as_ref(), false)
            };
            if self.lander_gpu_meshes.len() < body_meshes.len() {
                self.lander_gpu_meshes.resize(body_meshes.len(), None);
            }
            let t_lander = std::time::Instant::now();
            for (mi, cpu) in body_meshes.iter().enumerate() { if self.static_fire_cutaway { continue; }
                let rel: Vec<[f32; 3]> = cpu
                    .vertices
                    .iter()
                    .map(|v| {
                        model_to_camera_relative_pad(
                            v.position,
                            east,
                            north,
                            up,
                            lander_origin,
                            eye_out,
                        )
                    })
                    .collect();
                let mut verts = Vec::with_capacity(cpu.vertices.len());
                for (i, v) in cpu.vertices.iter().enumerate() {
                    verts.push(Vertex {
                        position: rel[i],
                        normal: model_normal_to_world(v.normal, east, north, up),
                        uv: v.uv,
                    });
                }
                let mesh = {
                    let reused = self.lander_gpu_meshes[mi].as_ref().and_then(|gm| {
                        if gm.index_count == cpu.indices.len() as u32
                            && gm.update_vertices(queue, &verts)
                        {
                            Some(gm.clone())
                        } else {
                            None
                        }
                    });
                    match reused {
                        Some(m) => m,
                        None => {
                            let m = GpuMesh::upload_updatable(device, &verts, &cpu.indices);
                            self.lander_gpu_meshes[mi] = Some(m.clone());
                            m
                        }
                    }
                };
                let bg = material_bgs
                    .get(&cpu.material)
                    .or_else(|| material_bgs.get("fallback"))
                    .expect("fallback")
                    .clone();
                draws.push(DrawItem { mesh, bind_group: bg, role: DrawRole::Other });
            }
            // Gimbaled CAD main engine bell (pivots around BELL_PIVOT_MODEL) + 2 TVC actuator struts + fixed gimbal collar.
            if let Some(bell_cpu) = bell_mesh_opt {
                let bell_rot = tvc_cur.rotation_mat3();
                let mut verts = Vec::with_capacity(bell_cpu.vertices.len());
                for v in &bell_cpu.vertices {
                    let (gp, gn) = if bell_rigged_by_joints {
                        (v.position, v.normal)
                    } else {
                        (
                            plume::TvcState::transform_point_with_rot(bell_rot, v.position),
                            plume::TvcState::transform_normal_with_rot(bell_rot, v.normal),
                        )
                    };
                    verts.push(Vertex {
                        position: model_to_camera_relative_pad(gp, east, north, up, lander_origin, eye_out),
                        normal: model_normal_to_world(gn, east, north, up),
                        uv: v.uv,
                    });
                }
                let mesh = {
                    let reused = self.bell_gpu_mesh.as_ref().and_then(|gm| {
                        if gm.index_count == bell_cpu.indices.len() as u32 && gm.update_vertices(queue, &verts) {
                            Some(gm.clone())
                        } else {
                            None
                        }
                    });
                    match reused {
                        Some(m) => m,
                        None => {
                            let m = GpuMesh::upload_updatable(device, &verts, &bell_cpu.indices);
                            self.bell_gpu_mesh = Some(m.clone());
                            m
                        }
                    }
                };
                let mut bell_mat = MaterialUniforms::lander();
                let exit_model = plume::TvcState::transform_point_with_rot(bell_rot, plume::BELL_CENTER);
                let exhaust_model = plume::TvcState::transform_normal_with_rot(bell_rot, [0.0, -1.0, 0.0]);
                bell_mat.plume_origin_cam =
                    model_to_camera_relative_pad(exit_model, east, north, up, lander_origin, eye_out);
                bell_mat.plume_axis_cam = model_normal_to_world(exhaust_model, east, north, up);
                bell_mat.plume_length_m = 0.54;
                bell_mat.plume_exit_radius_m = 0.208;
                bell_mat.plume_throttle = throttle_frame;
                bell_mat.plume_tan_theta = bell_heat_frame;
                let is_dmls_bell = self.craft_model_config.engine_bell_split.as_ref().map(|r| r.manufacturing_finish != "spun_welded").unwrap_or(true);
                bell_mat.plume_volumetric = if is_dmls_bell { 1.0 } else { 0.0 };
                let pack24 = |a: &[f32; 24]| -> [[f32; 4]; 6] {
                    let mut out = [[0.0_f32; 4]; 6];
                    for g in 0..6 {
                        out[g] = [a[g * 4], a[g * 4 + 1], a[g * 4 + 2], a[g * 4 + 3]];
                    }
                    out
                };
                if let Some((tw, ti, tp)) = self.nozzle_thermal_override {
                    bell_mat.nozzle_temps = pack24(&tw);
                    bell_mat.nozzle_inner_temps = pack24(&ti);
                    bell_mat.nozzle_peaks = pack24(&tp);
                } else if bell_heat_frame > 0.002 || throttle_frame > 0.002 {
                    let h = bell_heat_frame.max(throttle_frame * 0.85).clamp(0.0, 1.0);
                    let mut tw = [240.0_f32; 24];
                    let mut ti = [240.0_f32; 24];
                    let mut tp = [240.0_f32; 24];
                    for i in 0..24 {
                        let s = (i as f32 + 0.5) / 24.0;
                        let prof = if s < 0.28 {
                            0.42 + 0.58 * (s / 0.28)
                        } else {
                            (1.0 - 0.52 * ((s - 0.28) / 0.72)).max(0.35)
                        };
                        let t_out = 260.0 + h * 1480.0 * prof;
                        let t_in = t_out + throttle_frame * 180.0 * prof;
                        tw[i] = t_out;
                        ti[i] = t_in;
                        tp[i] = t_out.max(300.0);
                    }
                    bell_mat.nozzle_temps = pack24(&tw);
                    bell_mat.nozzle_inner_temps = pack24(&ti);
                    bell_mat.nozzle_peaks = pack24(&tp);
                }
                queue.write_buffer(&self.bell_mat_ubuf, 0, bytemuck::bytes_of(&bell_mat));
                draws.push(DrawItem {
                    mesh,
                    bind_group: self.bell_mat_bg.clone(),
                    role: DrawRole::Other,
                });
            }
            if self.craft_model_config.engine_bell_split.as_ref().map(|r| r.procedural_collar).unwrap_or(false) {
                let collar_cpu = plume::gimbal_collar_mesh();
                let mut verts = Vec::with_capacity(collar_cpu.vertices.len());
                for v in &collar_cpu.vertices {
                    verts.push(Vertex {
                        position: model_to_camera_relative_pad(v.position, east, north, up, lander_origin, eye_out),
                        normal: model_normal_to_world(v.normal, east, north, up),
                        uv: v.uv,
                    });
                }
                let mesh = {
                    let reused = self.gimbal_collar_gpu_mesh.as_ref().and_then(|gm| {
                        if gm.index_count == collar_cpu.indices.len() as u32 && gm.update_vertices(queue, &verts) {
                            Some(gm.clone())
                        } else {
                            None
                        }
                    });
                    match reused {
                        Some(m) => m,
                        None => {
                            let m = GpuMesh::upload_updatable(device, &verts, &collar_cpu.indices);
                            self.gimbal_collar_gpu_mesh = Some(m.clone());
                            m
                        }
                    }
                };
                let bg = material_bgs.get(&lander.primary_material).or_else(|| material_bgs.get("fallback")).expect("fallback").clone();
                draws.push(DrawItem { mesh, bind_group: bg, role: DrawRole::Other });
            }
            if self.craft_model_config.engine_bell_split.as_ref().map(|r| r.procedural_tvc_struts).unwrap_or(false) {
                let struts_cpu = plume::tvc_actuator_ema_mesh(&tvc_cur);
                let mut verts = Vec::with_capacity(struts_cpu.vertices.len());
                for v in &struts_cpu.vertices {
                    verts.push(Vertex {
                        position: model_to_camera_relative_pad(v.position, east, north, up, lander_origin, eye_out),
                        normal: model_normal_to_world(v.normal, east, north, up),
                        uv: v.uv,
                    });
                }
                let mesh = {
                    let reused = self.tvc_struts_gpu_mesh.as_ref().and_then(|gm| {
                        if gm.index_count == struts_cpu.indices.len() as u32 && gm.update_vertices(queue, &verts) {
                            Some(gm.clone())
                        } else {
                            None
                        }
                    });
                    match reused {
                        Some(m) => m,
                        None => {
                            let m = GpuMesh::upload_updatable(device, &verts, &struts_cpu.indices);
                            self.tvc_struts_gpu_mesh = Some(m.clone());
                            m
                        }
                    }
                };
                let bg = material_bgs.get(&lander.primary_material).or_else(|| material_bgs.get("fallback")).expect("fallback").clone();
                draws.push(DrawItem { mesh, bind_group: bg, role: DrawRole::Other });
            }
            // ROLSES IM-1 procedural housing + 4 spring-tape monopoles (gated by live pose).
            if let Some(ref sp) = req.live_sim_pose {
                if sp.rolses_enabled && !is_llo_parity {
                    let rolses_cpu = plume::procedural_rolses_mesh(sp.rolses_deploy_frac);
                    let mut verts = Vec::with_capacity(rolses_cpu.vertices.len());
                    for v in &rolses_cpu.vertices {
                        verts.push(Vertex {
                            position: model_to_camera_relative_pad(v.position, east, north, up, lander_origin, eye_out),
                            normal: model_normal_to_world(v.normal, east, north, up),
                            uv: v.uv,
                        });
                    }
                    let mesh = {
                        let reused = self.rolses_gpu_mesh.as_ref().and_then(|gm| {
                            if gm.index_count == rolses_cpu.indices.len() as u32
                                && gm.update_vertices(queue, &verts)
                            {
                                Some(gm.clone())
                            } else {
                                None
                            }
                        });
                        match reused {
                            Some(m) => m,
                            None => {
                                let m = GpuMesh::upload_updatable(device, &verts, &rolses_cpu.indices);
                                self.rolses_gpu_mesh = Some(m.clone());
                                m
                            }
                        }
                    };
                    let bg = material_bgs
                        .get(&lander.primary_material)
                        .or_else(|| material_bgs.get("fallback"))
                        .expect("fallback")
                        .clone();
                    draws.push(DrawItem {
                        mesh,
                        bind_group: bg,
                        role: DrawRole::Other,
                    });
                }
            }
            timings.lander_ms = t_lander.elapsed().as_secs_f64() * 1000.0;
            if lookdev_profile() {
                eprintln!(
                    "lander mesh cam-rel+upload {:.2} ms (parts={})",
                    timings.lander_ms,
                    body_meshes.len()
                );
            }
            }

            // Plume by tier (PLAN.md §18): Low = nested translucent mesh cones;
            // Medium/High = one raymarched volume inside the bounding cone.
            // Does not rewrite accepted surface frames under assets/lookdev/.
            {
                let throttle = if self.crash_render.is_some() {
                    0.0
                } else if let Some(ref sp) = req.live_sim_pose {
                    sp.throttle.clamp(0.0, 1.0)
                } else if matches!(req.view, LookdevView::DescentPriCutoff | LookdevView::FootpadCloseup) {
                    0.0
                } else {
                    std::env::var("NOVA_PLUME_THROTTLE")
                        .ok()
                        .and_then(|s| s.parse::<f32>().ok())
                        .unwrap_or(1.0)
                        .clamp(0.0, 1.0)
                };
                if throttle > 0.005 {
                    let nozzle = plume::NozzleAssumptions::default();
                    let volumetric = matches!(settings.plume_mode, PlumeMode::Volumetric);
                    let cpu = if volumetric {
                        plume::volumetric_bounds_cone_gimbaled(&nozzle, &tvc_cur)
                    } else {
                        plume::nested_mesh_plume_gimbaled(&nozzle, &tvc_cur)
                    };
                    let verts: Vec<Vertex> = cpu
                        .vertices
                        .iter()
                        .map(|v| Vertex {
                            position: model_to_camera_relative_pad(
                                v.position,
                                east,
                                north,
                                up,
                                lander_origin,
                                eye_out,
                            ),
                            normal: v.normal,
                            uv: v.uv,
                        })
                        .collect();
                    let mesh = {
                        let reused = self.plume_gpu_mesh.as_ref().and_then(|gm| {
                            if gm.index_count == cpu.indices.len() as u32
                                && gm.update_vertices(queue, &verts)
                            {
                                Some(gm.clone())
                            } else {
                                None
                            }
                        });
                        match reused {
                            Some(m) => m,
                            None => {
                                let m = GpuMesh::upload_updatable(device, &verts, &cpu.indices);
                                self.plume_gpu_mesh = Some(m.clone());
                                m
                            }
                        }
                    };
                    let nozzle_model = tvc_cur.nozzle_exit_model();
                    let origin_cam = model_to_camera_relative_pad(
                        nozzle_model, east, north, up, lander_origin, eye_out,
                    );
                    let axis = Vec3::from_array(model_normal_to_world(
                        tvc_cur.exhaust_dir_model(), east, north, up,
                    )).normalize_or(-Vec3::Y);
                    let mut pm = MaterialUniforms::plume();
                    pm.plume_throttle = throttle;
                    pm.plume_length_m = nozzle.visible_length_m * (0.55 + 0.45 * throttle);
                    pm.plume_exit_radius_m = nozzle.exit_radius_m;
                    pm.plume_tan_theta =
                        (plume::vacuum_boundary_angle(nozzle.exit_mach, nozzle.gamma) as f32).tan();
                    pm.plume_origin_cam = origin_cam;
                    pm.plume_volumetric = if volumetric { 1.0 } else { 0.0 };
                    pm.plume_axis_cam = axis.to_array();
                    pm._plume_pad = req.live_sim_pose.as_ref().map(|sp| sp.sim_time_s).unwrap_or(0.0);
                    queue.write_buffer(&self.plume_mat_ubuf, 0, bytemuck::bytes_of(&pm));
                    draws.push(DrawItem {
                        mesh,
                        bind_group: self.plume_mat_bg.clone(),
                        role: DrawRole::Plume,
                    });
                    if lookdev_profile() {
                        eprintln!(
                            "plume tier_mode={:?} path={} throttle={:.2} gamma={:.2} exit_mach={:.2} pm_half_angle_deg={:.2} exit_r={:.2}m len={:.1}m verts={}",
                            settings.plume_mode,
                            if volumetric { "volumetric-raymarch" } else { "nested-mesh" },
                            throttle,
                            nozzle.gamma,
                            nozzle.exit_mach,
                            plume::vacuum_boundary_angle(nozzle.exit_mach, nozzle.gamma).to_degrees(),
                            nozzle.exit_radius_m,
                            nozzle.visible_length_m,
                            cpu.vertices.len()
                        );
                    }
                }
            }
        }
        LookdevView::Orbital | LookdevView::EarthLimb => {
            let segments = if matches!(settings.tier, crate::QualityTier::Low) {
                SphereMeshOptions {
                    lon_segments: 360,
                    lat_segments: 180,
                }
            } else {
                SphereMeshOptions::default()
            };
            let need_reload = self
                .orbital_globe_cache
                .as_ref()
                .map(|(lo, la, _)| *lo != segments.lon_segments || *la != segments.lat_segments)
                .unwrap_or(true);
            if need_reload {
                let loaded = moon_globe::load_moon_globe(req.assets_root, segments)
                    .map_err(LookdevError::Globe)?;
                eprintln!(
                    "globe: {:?} displaced sphere verts={} relief_m={:.1}..{:.1} dem={}",
                    loaded.dem_kind,
                    loaded.mesh.vertices.len(),
                    loaded.height_min_m,
                    loaded.height_max_m,
                    loaded.dem_path.display()
                );
                self.orbital_globe_cache = Some((segments.lon_segments, segments.lat_segments, loaded));
            }
            let globe = &self.orbital_globe_cache.as_ref().expect("orbital globe cached").2;
            let diag_flat = std::env::var("NOVA_DIAG_FLAT_ALBEDO").as_deref() == Ok("1");
            let globe_bg = if diag_flat {
                eprintln!("DIAG flat albedo: orbital globe -> gray 128 (DEM normals)");
                make_albedo_bind_group_rgba(
                    device,
                    queue,
                    &tex_bgl,
                    &globe_sampler,
                    1,
                    1,
                    &[128, 128, 128, 255],
                    &detail_neutral,
                    &metallic_zero,
                    &roughness_half,
                    globe_normal.as_ref().unwrap_or(&normal_flat),
                    {
                        let mut m = MaterialUniforms::underlay(&settings);
                        m.detail_strength = 0.0;
                        m.detail_tiling = 0.0;
                        // Keep DEM normal map sampling for orbital crater shading.
                        m._plume_pad = if globe_normal.is_some() { 1.0 } else { 0.0 };
                        m
                    },
                    "nasa_lunar_global",
                )?
            } else {
                if self.wac_global_albedo_deshaded_view.is_none() {
                    let (w, h, mut pix) = load_rgba8(&globe.albedo_path)?;
                    if let Some(ref ldem) = self.global_ldem {
                        moon_globe::deshade_wac_global_albedo(&mut pix, w, h, ldem);
                    }
                    let view_ds = upload_rgba_texture_srgb_mipmapped(
                        device,
                        queue,
                        w,
                        h,
                        &pix,
                        "nasa_lunar_global_deshaded_mipped",
                    )?;
                    self.wac_global_albedo_deshaded_view = Some(view_ds);
                }
                let orb_albedo_view = self
                    .wac_global_albedo_deshaded_view
                    .as_ref()
                    .expect("deshaded wac albedo cached");
                make_material_bind_group(
                    device,
                    queue,
                    &tex_bgl,
                    &globe_sampler,
                    orb_albedo_view,
                    &detail_neutral,
                    &micro_regolith_packed_view,
                    &surface_detail_view,
                    globe_normal.as_ref().unwrap_or(&normal_flat),
                    {
                        let mut m = MaterialUniforms::underlay(&settings);
                        m.detail_strength = surface_detail_strength;
                        m.detail_tiling = 4096.0;
                        if globe_normal.is_some() {
                            m._plume_pad = 1.0;
                        }
                        m
                    },
                    "nasa_lunar_global",
                )
            };
            material_bgs.insert("nasa_lunar_global".into(), globe_bg);

            // Moon-centered: positions already world metres; camera-relative translate.
            let positions: Vec<[f32; 3]> = globe.mesh.vertices.iter().map(|v| v.position).collect();
            let rel = translate_positions_camera_relative(&positions, eye_out, DVec3::ZERO);
            let mut verts = Vec::with_capacity(globe.mesh.vertices.len());
            for (i, v) in globe.mesh.vertices.iter().enumerate() {
                verts.push(Vertex {
                    position: rel[i],
                    normal: v.normal,
                    uv: v.uv,
                });
            }
            let mesh = GpuMesh::upload(device, &verts, &globe.mesh.indices);
            draws.push(DrawItem {
                mesh,
                bind_group: material_bgs["nasa_lunar_global"].clone(),
                role: DrawRole::Underlay,
            });
        }
    }


        // Update cached Earth uniforms for this frame's camera.
        if let Some(ref earth) = self.earth_pass {
            let shell_steps = settings.earth_shell_steps;
            let earth_exp = if is_llo_parity { exposure } else if matches!(req.view, LookdevView::EarthLimb) { -1.55_f32 } else { -1.0_f32 };
            let eu = crate::earth::EarthUniforms::build(&sky, view_proj, eye, earth_exp, shell_steps);
            earth.update_uniforms(queue, &eu);
        }
        let earth_pass = &self.earth_pass;

        // Update cached starfield uniforms for this frame's camera.
        if let Some(ref stars) = self.star_renderer {
            let is_surface_view = matches!(
                req.view,
                LookdevView::LanderPad
                    | LookdevView::LanderPadCrosslit
                    | LookdevView::BoulderField
                    | LookdevView::DescentVfx
                    | LookdevView::DescentPri10m
                    | LookdevView::DescentPri2m
                    | LookdevView::DescentPriCutoff
                | LookdevView::FootpadCloseup
            );
            let nav_override = std::env::var("NOVA_STARS_NAV").as_deref() == Ok("1");
            let up_eye = Vec3::new(eye_out.x as f32, eye_out.y as f32, eye_out.z as f32).normalize();
            let sun_above_horizon = sun_dir.dot(up_eye) > 0.0;
            let base_gain = if is_llo_parity { 1.0_f32 } else { 0.56_f32 };
            let star_gain = if is_surface_view && sun_above_horizon && !nav_override { 0.0_f32 } else { base_gain };
            stars.update_uniforms(queue, view_proj, [req.width as f32, req.height as f32], star_gain);
        }
        let star_pass = &self.star_renderer;

        // Step 4: deterministic GPU-instanced 3D basalt rocks using persistent RockRenderer.
        let cam_alt_m = if let Some(ref sp) = req.live_sim_pose {
            sp.hat_m
        } else {
            let d = eye_out.normalize();
            let lat = d.y.clamp(-1.0, 1.0).asin().to_degrees();
            let lon = d.z.atan2(d.x).to_degrees().rem_euclid(360.0);
            camera_agl_m(eye_out, self.sample_ground_h_m(lat, lon))
        };
        let t_rocks = std::time::Instant::now();
        let rock_draws = if cam_alt_m < 4_000.0
            && matches!(req.view, LookdevView::LanderPad | LookdevView::LanderPadCrosslit | LookdevView::BoulderField | LookdevView::DescentVfx | LookdevView::DescentPri10m | LookdevView::DescentPri2m | LookdevView::DescentPriCutoff | LookdevView::FootpadCloseup | LookdevView::CloseField)
        {
            let rock_center_deg = if let Some(pose) = req.camera_override {
                let d = pose.target.normalize();
                (
                    d.y.clamp(-1.0, 1.0).asin().to_degrees(),
                    d.z.atan2(d.x).to_degrees().rem_euclid(360.0),
                )
            } else {
                lookdev_site_deg()
            };
            let site = rock_center_deg;
            // Live: rebuild only after the lander crawls >700 m from the cached
            // scatter origin (1600 m radius). At 30x warp / high VH a 0.015 deg
            // quanta still missed every few frames; distance hysteresis does not.
            // Static lookdev keeps a fine 0.001 deg snap.
            let snap_deg = 0.001_f64;
            let center_q = (
                (site.0 / snap_deg).round() as i64,
                (site.1 / snap_deg).round() as i64,
            );
            const LIVE_SCATTER_HYST_M: f64 = 700.0;
            let need_scatter = match self.rock_world_cache.as_ref() {
                None => true,
                Some(c) if req.live_sim_pose.is_none() => c.center_q != center_q,
                Some(c) => {
                    let dlat = (site.0 - c.center_lat_deg).to_radians();
                    let mut dlon = site.1 - c.center_lon_east_deg;
                    if dlon > 180.0 {
                        dlon -= 360.0;
                    } else if dlon < -180.0 {
                        dlon += 360.0;
                    }
                    let dlon = dlon.to_radians();
                    let mean_lat = ((site.0 + c.center_lat_deg) * 0.5).to_radians();
                    let dx = dlon * mean_lat.cos() * crate::moon_globe::MOON_RADIUS_M;
                    let dy = dlat * crate::moon_globe::MOON_RADIUS_M;
                    (dx * dx + dy * dy).sqrt() > LIVE_SCATTER_HYST_M
                }
            };
            // Poll off-thread rock scatter worker (non-blocking swap).
            let mut worker_swapped = false;
            if let Some(ref rx) = self.rock_worker_rx {
                if let Ok(done) = rx.try_recv() {
                    self.rock_world_cache = Some(done);
                    self.rock_worker_rx = None;
                    self.rock_worker_in_flight_q = None;
                    self.rock_gpu_cache = None;
                    worker_swapped = true;
                }
            }
            if need_scatter && !worker_swapped {
                if req.live_sim_pose.is_some() && self.rock_world_cache.is_some() {
                    // Live descent with warm cache: run 25-29 ms DEM scatter off-thread so
                    // render thread stays < 1 ms and p99 stays well under 20 ms.
                    if self.rock_worker_rx.is_none() && self.rock_worker_in_flight_q != Some(center_q) {
                        let te = self.pak_terrain_eval.clone();
                        let sldem = self.global_sldem.clone();
                        let ldem = self.global_ldem.clone();
                        let (tx, rx) = std::sync::mpsc::channel();
                        self.rock_worker_rx = Some(rx);
                        self.rock_worker_in_flight_q = Some(center_q);
                        let (lat_bg, lon_bg) = site;
                        std::thread::spawn(move || {
                            let height_src = crate::rocks::DemRockHeightSource {
                                terrain_eval: te.as_deref(),
                                sldem: sldem.as_deref(),
                                ldem: ldem.as_deref(),
                                fallback_h_m: -1_765.0,
                            };
                            let world_rocks = crate::rocks::generate_world_rocks(
                                lat_bg,
                                lon_bg,
                                crate::rocks::ROCK_SCATTER_MAX_RADIUS_M,
                                &height_src,
                                4,
                            );
                            let _ = tx.send(RockWorldCache {
                                center_q,
                                center_lat_deg: lat_bg,
                                center_lon_east_deg: lon_bg,
                                world_rocks,
                            });
                        });
                    }
                } else {
                    let t_sc = std::time::Instant::now();
                    let height_src = crate::rocks::DemRockHeightSource {
                        terrain_eval: self.pak_terrain_eval.as_deref(),
                        sldem: self.global_sldem.as_deref(),
                        ldem: self.global_ldem.as_deref(),
                        fallback_h_m: -1_765.0,
                    };
                    let world_rocks = crate::rocks::generate_world_rocks(
                        site.0,
                        site.1,
                        crate::rocks::ROCK_SCATTER_MAX_RADIUS_M,
                        &height_src,
                        4,
                    );
                    let world_rocks = exclude_rocks_near_lander(world_rocks, req.live_sim_pose.as_ref());
                    if lookdev_profile() || lookdev_verbose() {
                        eprintln!(
                            "rock world scatter cache miss q={:?} n={} in {:.2} ms",
                            center_q,
                            world_rocks.len(),
                            t_sc.elapsed().as_secs_f64() * 1000.0
                        );
                    }
                    self.rock_world_cache = Some(RockWorldCache {
                        center_q,
                        center_lat_deg: site.0,
                        center_lon_east_deg: site.1,
                        world_rocks,
                    });
                }
            }
            // Keep rocks inside Cascade 1 shadow frustum so off-screen boulders cast elongated shadows into view.
            let shadow_half = if use_2cascade_csm {
                let hat_s = req
                    .live_sim_pose
                    .as_ref()
                    .map(|sp| sp.hat_m as f32)
                    .unwrap_or(10.0);
                (140.0_f32).max(hat_s * 3.2 + 50.0).min(850.0)
            } else {
                shadow_volume.map(|(_, h)| h).unwrap_or(56.0)
            };
            let include_pebbles = cam_alt_m < 80.0;
            // Adaptive cam-rel anchor reuse: at 0.3-3 km the eye crawls tens of m/frame,
            // so a fixed 12 m tolerance rebuilt rocks (~28 ms) on ~1/4 of frames. Keep the
            // previous GPU upload resident and slide it with rock_anchor_cam until the eye
            // moves farther than ~8% of AGL (clamped).
            let anchor_tol_m = if req.live_sim_pose.is_some() {
                (cam_alt_m * 0.08).clamp(24.0, 220.0)
            } else {
                12.0
            };
            let nac_rocks_on = self.nac_patches.is_enabled();
            let gpu_cache_hit = req.live_sim_pose.is_some()
                && !worker_swapped
                && self.rock_gpu_cache.as_ref().is_some_and(|(_cq, peb, anc, _)| {
                    *peb == include_pebbles && (*anc - eye_out).length() <= anchor_tol_m
                })
                && self
                    .rock_cpu_cache
                    .as_ref()
                    .is_some_and(|(_, nac_cached, _)| *nac_cached == nac_rocks_on);
            // Same eye as the cached upload: reuse the exact CPU instance list (same seeds, scales,
            // meshes) and only re-ground it when the NAC toggle changed.
            let cpu_reuse = !gpu_cache_hit
                && req.live_sim_pose.is_some()
                && !worker_swapped
                && self
                    .rock_cpu_cache
                    .as_ref()
                    .is_some_and(|(e, _, _)| (*e - eye_out).length() <= anchor_tol_m);
            let draws = if gpu_cache_hit {
                let (_, _, anc, cached) = self.rock_gpu_cache.as_ref().unwrap();
                uniforms.rock_anchor_cam = [
                    (anc.x - eye_out.x) as f32,
                    (anc.y - eye_out.y) as f32,
                    (anc.z - eye_out.z) as f32,
                    0.0,
                ];
                cached.clone()
            } else if cpu_reuse {
                let (anchor_eye, _, base_grouped) = self.rock_cpu_cache.as_ref().unwrap();
                uniforms.rock_anchor_cam = [
                    (anchor_eye.x - eye_out.x) as f32,
                    (anchor_eye.y - eye_out.y) as f32,
                    (anchor_eye.z - eye_out.z) as f32,
                    0.0,
                ];
                let mut grouped = base_grouped.clone();
                if nac_rocks_on {
                    let lander_dir = req
                        .live_sim_pose
                        .as_ref()
                        .map(|sp| DVec3::from_array(sp.lander_origin_mci).normalize());
                    let patch = lander_dir.and_then(|d| {
                        let lat = d.y.clamp(-1.0, 1.0).asin().to_degrees();
                        let lon = d.z.atan2(d.x).to_degrees();
                        self.nac_patches.get_or_load_for_coord(lat, lon).cloned()
                    });
                    if let Some(patch) = patch {
                        let sim_patch = patch.to_sim_height_patch();
                        for g in grouped.iter_mut() {
                            for inst in g.iter_mut() {
                                let rel = DVec3::new(
                                    inst.pos_scale[0] as f64,
                                    inst.pos_scale[1] as f64,
                                    inst.pos_scale[2] as f64,
                                );
                                let world = rel + *anchor_eye;
                                let dir = world.normalize();
                                let dh = sim_patch.eval_delta_height_m([dir.x, dir.y, dir.z]) as f64;
                                let moved = world + dir * dh - *anchor_eye;
                                inst.pos_scale[0] = moved.x as f32;
                                inst.pos_scale[1] = moved.y as f32;
                                inst.pos_scale[2] = moved.z as f32;
                            }
                        }
                    }
                }
                let uploaded = self.rock_renderer.upload_instances(device, &grouped);
                if let Some((cq, peb, anc, _)) = self.rock_gpu_cache.as_ref() {
                    self.rock_gpu_cache = Some((*cq, *peb, *anc, uploaded.clone()));
                }
                if let Some(c) = self.rock_cpu_cache.as_mut() {
                    c.1 = nac_rocks_on;
                }
                uploaded
            } else {
                uniforms.rock_anchor_cam = [0.0; 4];
                let mut grouped = {
                    let world_rocks = &self.rock_world_cache.as_ref().unwrap().world_rocks;
                    crate::rocks::instances_from_world_rocks(
                        world_rocks,
                        eye_out,
                        view_proj,
                        shadow_half,
                        4,
                    )
                };
                if include_pebbles {
                    let height_src = crate::rocks::DemRockHeightSource {
                        terrain_eval: self.pak_terrain_eval.as_deref(),
                        sldem: self.global_sldem.as_deref(),
                        ldem: self.global_ldem.as_deref(),
                        fallback_h_m: -1_765.0,
                    };
                    let pebbles = crate::rocks::generate_pebble_instances(
                        site.0,
                        site.1,
                        eye_out,
                        view_proj,
                        &height_src,
                        crate::rocks::pebble_cap_for_tier(settings.tier),
                    );
                    grouped.extend(pebbles);
                }
                // Footpad clear zone: drop rocks/pebbles whose centre is within 3.0 m (horizontal)
                // of the live lander CG. Applied identically for Baseline and NAC.
                if let Some(sp) = req.live_sim_pose.as_ref() {
                    let lo = DVec3::from_array(sp.lander_origin_mci);
                    let up_l = lo.normalize();
                    for g in grouped.iter_mut() {
                        g.retain(|inst| {
                            let world = DVec3::new(
                                inst.pos_scale[0] as f64,
                                inst.pos_scale[1] as f64,
                                inst.pos_scale[2] as f64,
                            ) + eye_out;
                            let d = world - lo;
                            let horiz = (d - up_l * d.dot(up_l)).length();
                            horiz >= 3.0
                        });
                    }
                }
                let uploaded = self.rock_renderer.upload_instances(device, &grouped);
                if req.live_sim_pose.is_some() {
                    self.rock_gpu_cache = Some((center_q, include_pebbles, eye_out, uploaded.clone()));
                    self.rock_cpu_cache = Some((eye_out, nac_rocks_on, grouped));
                }
                uploaded
            };
            timings.rocks_ms = t_rocks.elapsed().as_secs_f64() * 1000.0;
            if timings.rocks_ms > 10.0 {
                eprintln!(
                    "rocks SPIKE {:.2} ms (agl={:.0} scatter_miss={} gpu_hit={} anchor_tol={:.1})",
                    timings.rocks_ms,
                    cam_alt_m,
                    need_scatter,
                    gpu_cache_hit,
                    anchor_tol_m
                );
            } else if lookdev_profile() {
                eprintln!(
                    "rocks stage {:.2} ms (agl={:.0} cache_hit={})",
                    timings.rocks_ms,
                    cam_alt_m,
                    !need_scatter
                );
            }
            draws
        } else {
            None
        };

        // Phase 4A/5/8: Vacuum lunar PSI dust + far-field plume + RCS gas jets + PRV boiloff wisps
        // + ballistic crash ejecta curtain (strictly gated off in llo/Orbital/EarthLimb).
        let pri_dust_draw = if is_llo_parity
            || matches!(req.view, LookdevView::Orbital | LookdevView::EarthLimb)
        {
            None
        } else if let Some(ref crash_st) = self.crash_render {
            let f = &crash_st.field;
            let anchor_cam = Vec3::new(
                (f.summary.impact_pos_mci[0] - eye_out.x) as f32,
                (f.summary.impact_pos_mci[1] - eye_out.y) as f32,
                (f.summary.impact_pos_mci[2] - eye_out.z) as f32,
            );
            let up_v = Vec3::new(
                f.summary.impact_up_mci[0] as f32,
                f.summary.impact_up_mci[1] as f32,
                f.summary.impact_up_mci[2] as f32,
            )
            .normalize_or(Vec3::Y);
            let vel_dir = Vec3::new(
                f.crater.vel_dir_mci[0] as f32,
                f.crater.vel_dir_mci[1] as f32,
                f.crater.vel_dir_mci[2] as f32,
            )
            .normalize_or(Vec3::X);
            let particle_budget = match settings.tier {
                crate::QualityTier::Low => 1500,
                crate::QualityTier::Medium => 2400,
                crate::QualityTier::High => 3400,
                crate::QualityTier::Ultra => 4000,
            };
            let state = crate::pri_dust::PriDustState {
                hat_m: 1000.0,
                throttle: 0.0,
                thrust_n: 0.0,
                nozzle_origin_cam: anchor_cam,
                thrust_dir_world: -up_v,
                hit_point_cam: anchor_cam,
                hit_normal: up_v,
                sun_dir,
                exposure: -1.0_f32,
                ambient,
                time_since_cutoff_s: 10.0,
                pad_contact_load_n: 0.0,
                sim_time_s: f.elapsed_s as f32,
                lander_origin_cam: anchor_cam,
                lander_up: up_v,
                rcs_jets: Vec::new(),
                prv_vents: Vec::new(),
                beacons: Vec::new(),
                crash_ejecta: Some(crate::pri_dust::CrashEjectaVisual {
                    anchor_cam,
                    up_world: up_v,
                    vel_dir_world: vel_dir,
                    elapsed_s: f.elapsed_s as f32,
                    energy_kj: f.summary.impact_energy_kj as f32,
                    deflagration_yield: f.summary.deflagration_yield as f32,
                    crater_radius_m: f.crater.radius_m as f32,
                    asymmetry: f.crater.asymmetry as f32,
                    particle_budget,
                }),
            };
            self.pri_dust_renderer.prepare_frame(device, queue, view_proj, &state)
        } else if let Some(ref sp) = req.live_sim_pose {
            let need_prv = sp.prv_vent_intensity > 0.01 && self.runtime_settings.fx_psi_dust;
            // The exterior status beacon is a non-physical glowing billboard sphere; it stays OFF by default
            // (Phase 13 Stage 3b) regardless of the live-pose beacon flag.
            let need_beacon = false && sp.beacon_enabled && sp.bus_power_level > 0.02;
            let need_pri = (sp.hat_m < 50.0 && (sp.throttle > 0.02 || sp.time_since_cutoff_s < 2.2))
                || sp.rcs_mask != 0
                || need_prv
                || need_beacon;
            if need_pri {
                let lo = DVec3::from_array(sp.lander_origin_mci);
                let ldir = lo.normalize();
                let up_v = Vec3::new(ldir.x as f32, ldir.y as f32, ldir.z as f32).normalize();
                let be = DVec3::from_array(sp.body_east_mci).normalize();
                let bn = DVec3::from_array(sp.body_north_mci).normalize();
                let bu = DVec3::from_array(sp.body_up_mci).normalize();
                let body_up = Vec3::new(bu.x as f32, bu.y as f32, bu.z as f32).normalize();
                let tvc = plume::TvcState { pitch_rad: sp.tvc_pitch_rad, yaw_rad: sp.tvc_yaw_rad };
                let nozzle_cam = Vec3::from_array(model_to_camera_relative_pad(
                    tvc.nozzle_exit_model(), be, bn, bu, lo, eye_out,
                ));
                let thrust_dir = Vec3::from_array(model_normal_to_world(
                    tvc.exhaust_dir_model(), be, bn, bu,
                )).normalize_or(-body_up);
                let hit_cam = Vec3::new(
                    uniforms.vfx_origin_cam[0],
                    uniforms.vfx_origin_cam[1],
                    uniforms.vfx_origin_cam[2],
                );
                let lo_cam = crate::vfx::cam_rel_f32(lo, eye_out);
                let mut rcs_jets = Vec::new();
                if sp.rcs_mask != 0 {
                    if !self.craft_rcs_mounts.is_empty() {
                        for (mi, m) in self.craft_rcs_mounts.iter().enumerate().take(16) {
                            if (sp.rcs_mask & (1u16 << mi)) != 0 {
                                let j_orig = Vec3::from_array(model_to_camera_relative_pad(
                                    m.pos_model, be, bn, bu, lo, eye_out,
                                ));
                                let j_dir = Vec3::from_array(model_normal_to_world(
                                    m.dir_model, be, bn, bu,
                                ))
                                .normalize_or(Vec3::X);
                                rcs_jets.push(crate::pri_dust::RcsJetVisual {
                                    origin_cam: j_orig,
                                    dir_world: j_dir,
                                    intensity: 1.0,
                                });
                            }
                        }
                    } else {
                        let mounts = plume::nova_c_rcs_mounts();
                        for (mi, m) in mounts.iter().enumerate() {
                            if (sp.rcs_mask & (1u16 << mi)) != 0 {
                                let j_orig = Vec3::from_array(model_to_camera_relative_pad(
                                    m.pos_model, be, bn, bu, lo, eye_out,
                                ));
                                let j_dir = Vec3::from_array(model_normal_to_world(
                                    m.exhaust_dir_model, be, bn, bu,
                                ))
                                .normalize_or(Vec3::X);
                                rcs_jets.push(crate::pri_dust::RcsJetVisual {
                                    origin_cam: j_orig,
                                    dir_world: j_dir,
                                    intensity: 1.0,
                                });
                            }
                        }
                    }
                }
                let mut prv_vents = Vec::new();
                if need_prv {
                    if !self.craft_prv_vents.is_empty() {
                        for v in &self.craft_prv_vents {
                            let v_orig = Vec3::from_array(model_to_camera_relative_pad(
                                v.pos_model, be, bn, bu, lo, eye_out,
                            ));
                            let v_dir = Vec3::from_array(model_normal_to_world(
                                v.dir_model, be, bn, bu,
                            ))
                            .normalize_or(Vec3::X);
                            prv_vents.push(crate::pri_dust::PrvVentVisual {
                                origin_cam: v_orig,
                                dir_world: v_dir,
                                intensity: sp.prv_vent_intensity.clamp(0.0, 1.0),
                            });
                        }
                    } else {
                        for (v_pos, v_dir_m) in [
                            ([0.788_f32, 2.278, -0.030], [1.0_f32, 0.10, 0.0]),
                            ([-0.641_f32, 2.304, -0.031], [-1.0_f32, 0.10, 0.0]),
                        ] {
                            let v_orig = Vec3::from_array(model_to_camera_relative_pad(
                                v_pos, be, bn, bu, lo, eye_out,
                            ));
                            let v_dir = Vec3::from_array(model_normal_to_world(
                                v_dir_m, be, bn, bu,
                            ))
                            .normalize_or(Vec3::X);
                            prv_vents.push(crate::pri_dust::PrvVentVisual {
                                origin_cam: v_orig,
                                dir_world: v_dir,
                                intensity: sp.prv_vent_intensity.clamp(0.0, 1.0),
                            });
                        }
                    }
                }
                let mut beacons = Vec::new();
                if need_beacon {
                    // Phase 8: Mounted on side avionics bracket off the sp_top hexagonal solar glass.
                    let b_orig = Vec3::from_array(model_to_camera_relative_pad(
                        [0.76, 2.85, -0.44], be, bn, bu, lo, eye_out,
                    ));
                    beacons.push(crate::pri_dust::BeaconVisual {
                        origin_cam: b_orig,
                        power_level: sp.bus_power_level.clamp(0.0, 1.0),
                    });
                }
                let pri_exp = if is_llo_parity { exposure } else { -1.0_f32 };
                let state = crate::pri_dust::PriDustState {
                    hat_m: sp.hat_m as f32,
                    throttle: sp.throttle,
                    thrust_n: 4000.0 * sp.throttle,
                    nozzle_origin_cam: nozzle_cam,
                    thrust_dir_world: thrust_dir,
                    hit_point_cam: hit_cam,
                    hit_normal: up_v,
                    sun_dir,
                    exposure: pri_exp,
                    ambient,
                    time_since_cutoff_s: sp.time_since_cutoff_s,
                    pad_contact_load_n: sp.pad_contact_load_n,
                    sim_time_s: sp.sim_time_s,
                    lander_origin_cam: lo_cam,
                    lander_up: body_up,
                    rcs_jets,
                    prv_vents,
                    beacons,
                    crash_ejecta: None,
                };
                uniforms.pri_glow_params[0] = state.ground_glow_intensity();
                uniforms.pri_glow_params[1] = state.scour_pressure();
                if self.runtime_settings.fx_psi_dust || sp.rcs_mask != 0 || sp.beacon_enabled {
                    self.pri_dust_renderer.prepare_frame(device, queue, view_proj, &state)
                } else {
                    None
                }
            } else {
                None
            }
        } else if self.runtime_settings.fx_psi_dust && matches!(req.view, LookdevView::DescentVfx | LookdevView::DescentPri10m | LookdevView::DescentPri2m) {
            let up_v = Vec3::new(eye_out.x as f32, eye_out.y as f32, eye_out.z as f32).normalize();
            let (hat_m, throttle) = match req.view {
                LookdevView::DescentPri2m => (2.0_f32, 0.60_f32),
                _ => (10.0_f32, 0.65_f32),
            };
            let hit_cam = Vec3::new(
                uniforms.vfx_origin_cam[0],
                uniforms.vfx_origin_cam[1],
                uniforms.vfx_origin_cam[2],
            );
            let nozzle_cam = hit_cam + up_v * (hat_m + 0.21);
            let pri_exp = if is_llo_parity { exposure } else { -1.0_f32 };
            let state = crate::pri_dust::PriDustState {
                hat_m,
                throttle,
                thrust_n: 3100.0 * throttle,
                nozzle_origin_cam: nozzle_cam,
                thrust_dir_world: -up_v,
                hit_point_cam: hit_cam,
                hit_normal: up_v,
                sun_dir,
                exposure: pri_exp,
                ambient,
                time_since_cutoff_s: 0.0,
                pad_contact_load_n: 0.0,
                sim_time_s: 1.0,
                lander_origin_cam: hit_cam + up_v * hat_m,
                lander_up: up_v,
                rcs_jets: Vec::new(),
                prv_vents: Vec::new(),
                beacons: Vec::new(),
                crash_ejecta: None,
            };
            uniforms.pri_glow_params[0] = state.ground_glow_intensity();
            uniforms.pri_glow_params[1] = state.scour_pressure();
            self.pri_dust_renderer.prepare_frame(device, queue, view_proj, &state)
        } else {
            None
        };

        let use_post_aa = matches!(
            req.view,
            LookdevView::LanderPad
                | LookdevView::LanderPadCrosslit
                | LookdevView::BoulderField
                | LookdevView::DescentVfx
                | LookdevView::DescentPri10m
                | LookdevView::DescentPri2m
                | LookdevView::DescentPriCutoff
                | LookdevView::FootpadCloseup
        );

        let needs_resize = self.offscreen.as_ref().map_or(true, |o| {
            o.width != req.width
                || o.height != req.height
                || o.sample_count != self.sample_count
                || o.hdr_sample_count != self.hdr_sample_count
        });
        if needs_resize {
            if let Some(old_off) = self.offscreen.as_mut() {
                let _ = old_off.drain_all(device);
            }
            self.offscreen = Some(OffscreenTargets::new(
                device,
                &self.post_aa_renderer,
                &self.blit_hud,
                req.width,
                req.height,
                self.sample_count,
                self.hdr_sample_count,
                self.color_format,
                self.depth_format,
            ));
        }
        if lookdev_verbose() {
            eprintln!("offscreen ready {}x{} msaa={}x hdr_msaa={}x", req.width, req.height, self.sample_count, self.hdr_sample_count);
        }


    // Enable sun shadows for descent views; orbital keeps lighting without a local map.
    // Plan step 6: diagnosis showed the gray square inside the patch is the local
    // shadow map volume. Keep shadows for close/pad; default them off for near/LLO.
    // Default ON for all views (Sol/RSS crater self-shadow). Set NOVA_SHADOWS=0 only to diagnose.
    uniforms.local_n_half_deg = local_n_half_deg;
    uniforms.local_n_center_lat = local_n_center_lat;
    uniforms.local_n_center_lon = local_n_center_lon;
    if local_n_half_deg > 0.5 {
        if let Some(packed) = toroidal_faces_packed {
            uniforms._pad_local_n = packed;
            if lookdev_verbose() {
                eprintln!("toroidal resident faces packed={}", packed as u32);
            }
        } else {
            let face = crate::toroidal::face_of([eye_out.x, eye_out.y, eye_out.z]);
            uniforms._pad_local_n = crate::toroidal::pack_faces_uniform(&[face]);
        }
    }
    if local_n_half_deg > 0.5 {
        eprintln!(
            "frame local SLDEM heights half_deg={local_n_half_deg} center=({local_n_center_lat},{local_n_center_lon}) analytical_normals=1"
        );
    }

    let shadows_wanted = match std::env::var("NOVA_SHADOWS") {
        Ok(v) => v != "0",
        Err(_) => is_llo_parity || self.runtime_settings.fx_shadows,
    };
    let active_frame_bg = if shadows_wanted {
        let cam_alt_for_shadow_m = (eye.length() - crate::MOON_RADIUS_M).max(0.0);
        if let Some((center, half)) = shadow_volume.filter(|_| cam_alt_for_shadow_m <= 500_000.0) {
        // Depth slack: pad needs lander+nearby craters; close/near need NAC relief
        // (~133 m) plus margin for sun-oblique paths through the volume.
        let depth_slack = match req.view {
            LookdevView::DescentPriCutoff | LookdevView::FootpadCloseup | LookdevView::DescentPri2m => 24.0_f32,
            LookdevView::LanderPad | LookdevView::LanderPadCrosslit | LookdevView::BoulderField | LookdevView::DescentVfx | LookdevView::DescentPri10m | LookdevView::CloseField => 36.0_f32,
            LookdevView::NearField | LookdevView::NearFieldLowSun | LookdevView::NearFieldLowSunUpright => {
                if let Some(ref sp) = req.live_sim_pose {
                    ((sp.hat_m as f32) * 0.45).clamp(300.0, 1800.0)
                } else {
                    420.0_f32
                }
            },
            LookdevView::LowLunarOrbit | LookdevView::LowSunLimb => 900.0_f32,
            LookdevView::Orbital | LookdevView::EarthLimb => 80.0_f32,
        };
        let light_vp = if use_2cascade_csm || use_high_alt_macro_shadow {
            crate::vfx::sun_ortho_light_matrix_snapped(sun_dir, center, half, depth_slack, shadow_res)
        } else {
            sun_ortho_light_matrix(sun_dir, center, half, depth_slack)
        };
        uniforms.light_view_proj = light_vp.to_cols_array_2d();
        if use_2cascade_csm {
            // Wider far cascade so long lander shadows at 15 deg sun elevation are not
            // truncated into a bright circular cut-line (was fixed 280 m).
            let hat_for_c1 = req
                .live_sim_pose
                .as_ref()
                .map(|sp| sp.hat_m as f32)
                .unwrap_or_else(|| uniforms.csm_vfx_flags[3].max(half * 0.5));
            let c1_half = (140.0_f32)
                .max(hat_for_c1 * 3.2 + 50.0)
                .min(850.0);
            let c1_slack = (75.0_f32).max(hat_for_c1 * 0.75).min(380.0);
            let light_vp_c1 = crate::vfx::sun_ortho_light_matrix_snapped(sun_dir, center, c1_half, c1_slack, shadow_res);
            uniforms.light_view_proj_c1 = light_vp_c1.to_cols_array_2d();
            uniforms.csm_vfx_flags[0] = 1.0;
        }
        uniforms.shadow_enabled = 1.0;
        // Constant bias kept modest; slope-scale lives in sample_shadow (WGSL).
        uniforms.shadow_bias = match (req.view, settings.tier) {
            (LookdevView::LanderPad | LookdevView::LanderPadCrosslit | LookdevView::BoulderField | LookdevView::DescentVfx | LookdevView::DescentPri10m | LookdevView::DescentPri2m | LookdevView::DescentPriCutoff | LookdevView::FootpadCloseup | LookdevView::CloseField, _) => 0.00012,
            (_, crate::QualityTier::Low) => 0.0025,
            _ if use_high_alt_macro_shadow => 0.00095,
            _ => 0.0015,
        };
        queue.write_buffer(&uniform_buffer, 0, bytemuck::bytes_of(&uniforms));
        eprintln!(
            "shadow map {}x{} csm_2cascade={} half_extent_m={:.0} depth_slack_m={:.0} enabled=1",
            shadow_tex_w, shadow_res, use_2cascade_csm, half, depth_slack
        );
        &frame_bg
    } else {
        queue.write_buffer(&uniform_buffer, 0, bytemuck::bytes_of(&uniforms));
        eprintln!("shadow map disabled (no volume)");
        &frame_bg_no_shadow
    }
    } else {
        uniforms.shadow_enabled = 0.0;
        queue.write_buffer(&uniform_buffer, 0, bytemuck::bytes_of(&uniforms));
        eprintln!("shadow map disabled (NOVA_SHADOWS=0 or unwanted)");
        &frame_bg_no_shadow
    };

    let t_enc = std::time::Instant::now();
    let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
        label: Some("lookdev-enc"),
    });

    if !is_llo_parity {
        self.post_hdr.ensure_size(device, req.width, req.height, self.hdr_sample_count);
        self.sun_renderer.update(queue, view_proj, sun_dir, 1.0);
    }

    if shadow_volume.is_some() && shadows_wanted {
        let mut spass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("lookdev-shadow-pass"),
            color_attachments: &[],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &shadow_view,
                depth_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(1.0),
                    store: wgpu::StoreOp::Store,
                }),
                stencil_ops: None,
            }),
            occlusion_query_set: None,
            timestamp_writes: None,
        });
        spass.set_pipeline(&shadow_pipeline);
        // Bind the dummy shadow view so this pass does not sample the texture it writes.
        spass.set_bind_group(0, &frame_bg_no_shadow, &[]);
        spass.set_bind_group(2, &self.geo_detail.bg, &[]);
        // Local NAC (+ lander on pad) cast shadows. Do not feed the coarse globe
        // into the ortho map — that stamped a dark rectangle on the site.
        // NAC + lander on pad (manual depth compare). No coarse globe into the SM.
        let lander_casts = self.crash_render.is_some()
            || matches!(
                req.view,
                LookdevView::LanderPad
                    | LookdevView::LanderPadCrosslit
                    | LookdevView::BoulderField
                    | LookdevView::DescentVfx
                    | LookdevView::DescentPri10m
                    | LookdevView::DescentPri2m
                    | LookdevView::DescentPriCutoff
                    | LookdevView::FootpadCloseup
            );
        if use_2cascade_csm {
            spass.set_viewport(0.0, 0.0, shadow_res as f32, shadow_res as f32, 0.0, 1.0);
        }
        for draw in draws.iter().filter(|d| {
            d.role == DrawRole::Nac || (lander_casts && d.role == DrawRole::Other)
        }) {
            spass.set_bind_group(1, &draw.bind_group, &[]);
            spass.set_vertex_buffer(0, draw.mesh.vertex_buffer.slice(..));
            spass.set_index_buffer(draw.mesh.index_buffer.slice(..), draw.mesh.index_format);
            spass.draw_indexed(0..draw.mesh.index_count, 0, 0..1);
        }
        if let Some(rocks) = rock_draws.as_ref() {
            spass.set_pipeline(&self.rock_renderer.shadow_pipeline);
            spass.set_bind_group(0, &frame_bg_no_shadow, &[]);
            spass.set_bind_group(1, &self.plume_mat_bg, &[]);
            spass.set_bind_group(2, &self.geo_detail.bg, &[]);
            for (vi, ibuf, icount) in &rocks.draws {
                let mesh = &self.rock_renderer.meshes[*vi];
                spass.set_vertex_buffer(0, mesh.vertex_buffer.slice(..));
                spass.set_vertex_buffer(1, ibuf.slice(..));
                spass.set_index_buffer(mesh.index_buffer.slice(..), mesh.index_format);
                spass.draw_indexed(0..mesh.index_count, 0, 0..*icount);
            }
        }
        // Step 9: Cascade 1 (mid-range 280 m craters & boulders) rendered into right half of 2-cascade atlas.
        if use_2cascade_csm {
            let mut u_c1 = uniforms;
            u_c1.light_view_proj = uniforms.light_view_proj_c1;
            let ubuf_c1 = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("lookdev-uniforms-c1"),
                contents: bytemuck::bytes_of(&u_c1),
                usage: wgpu::BufferUsages::UNIFORM,
            });
            let bg_c1 = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("frame-bg-c1"),
                layout: &frame_bgl,
                entries: &[
                    wgpu::BindGroupEntry { binding: 0, resource: ubuf_c1.as_entire_binding() },
                    wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(&shadow_dummy_view) },
                    wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::Sampler(&shadow_samp) },
                    wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(&horizon_dummy_view) },
                ],
            });
            spass.set_viewport(shadow_res as f32, 0.0, shadow_res as f32, shadow_res as f32, 0.0, 1.0);
            spass.set_pipeline(&shadow_pipeline);
            spass.set_bind_group(0, &bg_c1, &[]);
            spass.set_bind_group(2, &self.geo_detail.bg, &[]);
            for draw in draws.iter().filter(|d| {
                d.role == DrawRole::Nac || (lander_casts && d.role == DrawRole::Other)
            }) {
                spass.set_bind_group(1, &draw.bind_group, &[]);
                spass.set_vertex_buffer(0, draw.mesh.vertex_buffer.slice(..));
                spass.set_index_buffer(draw.mesh.index_buffer.slice(..), draw.mesh.index_format);
                spass.draw_indexed(0..draw.mesh.index_count, 0, 0..1);
            }
            if let Some(rocks) = rock_draws.as_ref() {
                spass.set_pipeline(&self.rock_renderer.shadow_pipeline);
                spass.set_bind_group(0, &bg_c1, &[]);
                spass.set_bind_group(1, &self.plume_mat_bg, &[]);
                spass.set_bind_group(2, &self.geo_detail.bg, &[]);
                for (vi, ibuf, icount) in &rocks.draws {
                    let mesh = &self.rock_renderer.meshes[*vi];
                    spass.set_vertex_buffer(0, mesh.vertex_buffer.slice(..));
                    spass.set_vertex_buffer(1, ibuf.slice(..));
                    spass.set_index_buffer(mesh.index_buffer.slice(..), mesh.index_format);
                    spass.draw_indexed(0..mesh.index_count, 0, 0..*icount);
                }
            }
        }
    }

    {
        let offscreen = self.offscreen.as_ref().unwrap();
        let resolve_dst = if use_post_aa { &offscreen.scene_view } else { &offscreen.color_view };
        let (att_view, att_resolve) = if is_llo_parity {
            if let Some(ref msaa_v) = offscreen.msaa_color_view {
                (msaa_v, Some(resolve_dst))
            } else {
                (resolve_dst, None)
            }
        } else if let Some(ref hdr_msaa_v) = self.post_hdr.hdr_msaa_view {
            (hdr_msaa_v, Some(&self.post_hdr.hdr_view))
        } else {
            (&self.post_hdr.hdr_view, None)
        };
        if is_llo_parity && self.legacy_srgb_pipelines.is_none() {
            let pso_cache = self.gpu.pipeline_cache.as_ref();
            let fmt = self.color_format;
            let msaa = self.sample_count;
            let dfmt = self.depth_format;
            let main_pl = self.gpu.device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("lookdev-pipeline"),
                layout: Some(&self.pipeline_layout),
                vertex: wgpu::VertexState {
                    module: &self.shader,
                    entry_point: Some("vs_main"),
                    buffers: &[Vertex::layout()],
                    compilation_options: Default::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &self.shader,
                    entry_point: Some("fs_main"),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: fmt,
                        blend: Some(wgpu::BlendState::REPLACE),
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                    compilation_options: Default::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    cull_mode: None,
                    front_face: wgpu::FrontFace::Ccw,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: dfmt,
                    depth_write_enabled: true,
                    depth_compare: wgpu::CompareFunction::GreaterEqual,
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState::default(),
                }),
                multisample: wgpu::MultisampleState { count: msaa, mask: !0, alpha_to_coverage_enabled: false },
                multiview: None,
                cache: pso_cache,
            });
            let stencil_pl = self.gpu.device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("lookdev-nac-stencil"),
                layout: Some(&self.pipeline_layout),
                vertex: wgpu::VertexState {
                    module: &self.shader,
                    entry_point: Some("vs_main"),
                    buffers: &[Vertex::layout()],
                    compilation_options: Default::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &self.shader,
                    entry_point: Some("fs_nac_stencil"),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: fmt,
                        blend: None,
                        write_mask: wgpu::ColorWrites::empty(),
                    })],
                    compilation_options: Default::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    cull_mode: None,
                    front_face: wgpu::FrontFace::Ccw,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: dfmt,
                    depth_write_enabled: false,
                    depth_compare: wgpu::CompareFunction::Always,
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState::default(),
                }),
                multisample: wgpu::MultisampleState { count: msaa, mask: !0, alpha_to_coverage_enabled: false },
                multiview: None,
                cache: pso_cache,
            });
            let plume_pl = self.gpu.device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("lookdev-plume"),
                layout: Some(&self.pipeline_layout),
                vertex: wgpu::VertexState {
                    module: &self.shader,
                    entry_point: Some("vs_main"),
                    buffers: &[Vertex::layout()],
                    compilation_options: Default::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &self.shader,
                    entry_point: Some("fs_main"),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: fmt,
                        blend: Some(wgpu::BlendState {
                            color: wgpu::BlendComponent {
                                src_factor: wgpu::BlendFactor::One,
                                dst_factor: wgpu::BlendFactor::One,
                                operation: wgpu::BlendOperation::Add,
                            },
                            alpha: wgpu::BlendComponent::OVER,
                        }),
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                    compilation_options: Default::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    cull_mode: None,
                    front_face: wgpu::FrontFace::Ccw,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: dfmt,
                    depth_write_enabled: false,
                    depth_compare: wgpu::CompareFunction::GreaterEqual,
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState::default(),
                }),
                multisample: wgpu::MultisampleState { count: msaa, mask: !0, alpha_to_coverage_enabled: false },
                multiview: None,
                cache: pso_cache,
            });
            self.legacy_srgb_pipelines = Some((main_pl, stencil_pl, plume_pl));
            self.gpu.save_pipeline_cache();
        }
        let (active_main_pl, active_stencil_pl, active_plume_pl) = if is_llo_parity {
            let (m, st, pl) = self.legacy_srgb_pipelines.as_ref().expect("legacy srgb pipelines");
            (m, st, pl)
        } else {
            (&self.pipeline_hdr, &self.stencil_mask_pipeline_hdr, &self.plume_pipeline_hdr)
        };
        let active_underlay_pl = active_main_pl;
        let active_rock_pl = if is_llo_parity { &self.rock_renderer.pipeline } else { &self.rock_renderer.pipeline_hdr };
        let active_pri_pl = if is_llo_parity { &self.pri_dust_renderer.pipeline } else { &self.pri_dust_renderer.pipeline_hdr };

        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("lookdev-pass"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: att_view,
                resolve_target: att_resolve,
                ops: wgpu::Operations {
                    // Black lunar sky (no atmosphere).
                    load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: if is_llo_parity { &offscreen.depth_view } else { &offscreen.hdr_depth_view },
                depth_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(0.0), // reversed-Z clear
                    store: wgpu::StoreOp::Store,
                }),
                stencil_ops: None,
            }),
            occlusion_query_set: None,
            timestamp_writes: None,
        });
        pass.set_bind_group(0, active_frame_bg, &[]);
        pass.set_bind_group(2, &self.geo_detail.bg, &[]);

        // 0) Starfield at infinity (depth ≈ 0). Opaque Moon / lander / Earth drawn
        //    later with GreaterEqual occlude these pixels.
        if let Some(stars) = star_pass.as_ref() {
            pass.set_pipeline(if is_llo_parity { &stars.pipeline } else { &stars.pipeline_hdr });
            pass.set_bind_group(0, &stars.bind_group, &[]);
            pass.set_vertex_buffer(0, stars.mesh.vertex_buffer.slice(..));
            pass.set_vertex_buffer(1, stars.instance_buffer.slice(..));
            pass.set_index_buffer(stars.mesh.index_buffer.slice(..), stars.mesh.index_format);
            pass.draw_indexed(0..stars.mesh.index_count, 0, 0..stars.instance_count);
            // Restore frame + geo_detail bind groups for subsequent pipelines.
            pass.set_bind_group(0, active_frame_bg, &[]);
            pass.set_bind_group(2, &self.geo_detail.bg, &[]);
        }

        // 1) NAC opaque coverage -> stencil = 1, ignoring depth so NAC behind
        //    the coarse globe still marks the pixel.
        pass.set_pipeline(active_stencil_pl);
        for draw in draws.iter().filter(|d| d.role == DrawRole::Nac) {
            pass.set_bind_group(1, &draw.bind_group, &[]);
            pass.set_vertex_buffer(0, draw.mesh.vertex_buffer.slice(..));
            pass.set_index_buffer(draw.mesh.index_buffer.slice(..), draw.mesh.index_format);
            pass.draw_indexed(0..draw.mesh.index_count, 0, 0..1);
        }

        // 2) Underlay, discarded where stencil == 1.
        pass.set_pipeline(active_underlay_pl);
        for draw in draws.iter().filter(|d| d.role == DrawRole::Underlay) {
            pass.set_bind_group(1, &draw.bind_group, &[]);
            pass.set_vertex_buffer(0, draw.mesh.vertex_buffer.slice(..));
            pass.set_index_buffer(draw.mesh.index_buffer.slice(..), draw.mesh.index_format);
            pass.draw_indexed(0..draw.mesh.index_count, 0, 0..1);
        }

        // 3) NAC color + lander, normal reversed-Z, stencil ignored.
        //    Plume is drawn afterwards with its own translucent pipeline.
        pass.set_pipeline(active_main_pl);
        let hide_ext = self.hide_exterior_mesh;
        for draw in draws.iter().filter(|d| {
            d.role != DrawRole::Underlay
                && d.role != DrawRole::Plume
                && !(hide_ext && d.role == DrawRole::Other)
        }) {
            pass.set_bind_group(1, &draw.bind_group, &[]);
            pass.set_vertex_buffer(0, draw.mesh.vertex_buffer.slice(..));
            pass.set_index_buffer(draw.mesh.index_buffer.slice(..), draw.mesh.index_format);
            pass.draw_indexed(0..draw.mesh.index_count, 0, 0..1);
        }

        // 3b) Step 4: GPU-instanced 3D basalt rocks (single draw per variant).
        if let Some(rocks) = rock_draws.as_ref() {
            pass.set_pipeline(active_rock_pl);
            pass.set_bind_group(0, active_frame_bg, &[]);
            pass.set_bind_group(1, &self.plume_mat_bg, &[]);
            pass.set_bind_group(2, &self.geo_detail.bg, &[]);
            for (vi, ibuf, icount) in &rocks.draws {
                let mesh = &self.rock_renderer.meshes[*vi];
                pass.set_vertex_buffer(0, mesh.vertex_buffer.slice(..));
                pass.set_vertex_buffer(1, ibuf.slice(..));
                pass.set_index_buffer(mesh.index_buffer.slice(..), mesh.index_format);
                pass.draw_indexed(0..mesh.index_count, 0, 0..*icount);
            }
        }

        // 4) Mesh plume: alpha blended, depth test on, depth write off, so the
        //    cone's back faces are not hidden by its own front faces.
        pass.set_pipeline(active_plume_pl);
        pass.set_bind_group(0, active_frame_bg, &[]);
        pass.set_bind_group(2, &self.geo_detail.bg, &[]);
        for draw in draws.iter().filter(|d| d.role == DrawRole::Plume) {
            pass.set_bind_group(1, &draw.bind_group, &[]);
            pass.set_vertex_buffer(0, draw.mesh.vertex_buffer.slice(..));
            pass.set_index_buffer(draw.mesh.index_buffer.slice(..), draw.mesh.index_format);
            pass.draw_indexed(0..draw.mesh.index_count, 0, 0..1);
        }

        // 4b) Step 9b: Visual-only PRI dust veil, ballistic streaks & RCS vacuum jets (< 50 m AGL or active RCS).
        if let Some(icount) = pri_dust_draw {
            pass.set_pipeline(active_pri_pl);
            pass.set_bind_group(0, &self.pri_dust_renderer.bind_group, &[]);
            pass.set_vertex_buffer(0, self.pri_dust_renderer.mesh.vertex_buffer.slice(..));
            pass.set_vertex_buffer(1, self.pri_dust_renderer.instance_buffer.slice(..));
            pass.set_index_buffer(self.pri_dust_renderer.mesh.index_buffer.slice(..), self.pri_dust_renderer.mesh.index_format);
            pass.draw_indexed(0..self.pri_dust_renderer.mesh.index_count, 0, 0..icount);
            pass.set_bind_group(0, active_frame_bg, &[]);
        }

        // 5) Earth in the sky: depth-tested, so the Moon and terrain occlude it.
        if let Some(earth) = earth_pass.as_ref() {
            pass.set_pipeline(if is_llo_parity { &earth.pipeline } else { &earth.pipeline_hdr });
            pass.set_bind_group(0, &earth.bind_group, &[]);
            pass.set_vertex_buffer(0, earth.mesh.vertex_buffer.slice(..));
            pass.set_index_buffer(earth.mesh.index_buffer.slice(..), earth.mesh.index_format);
            pass.draw_indexed(0..earth.mesh.index_count, 0, 0..1);
        }

        // 5b) Visible 0.53-deg HDR Sun disc aligned strictly to sun_dir (reversed-Z depth 0.0 -> occluded by Moon/lander).
        if !is_llo_parity {
            pass.set_pipeline(&self.sun_renderer.pipeline);
            pass.set_bind_group(0, &self.sun_renderer.bind_group, &[]);
            pass.set_vertex_buffer(0, self.sun_renderer.mesh.vertex_buffer.slice(..));
            pass.set_index_buffer(self.sun_renderer.mesh.index_buffer.slice(..), self.sun_renderer.mesh.index_format);
            pass.draw_indexed(0..self.sun_renderer.mesh.index_count, 0, 0..1);
        }
    }

    // 5c) Phase 4F Run 2 Linear HDR Post-Processing: Auto-EV + 5-mip optical bloom + depth-occluded Sun glare + AgX + IGN dither.
    if !is_llo_parity {
        let offscreen = self.offscreen.as_ref().unwrap();
        let resolve_dst = if use_post_aa { &offscreen.scene_view } else { &offscreen.color_view };
        let hdr_in = crate::post_hdr::PostHdrInput {
            width: req.width,
            height: req.height,
            auto_ev: self.runtime_settings.auto_ev,
            ev_trim: self.runtime_settings.ev_trim,
            manual_exposure: (exposure / 2.40).clamp(0.25, 4.0),
            instant_ev: self.runtime_settings.instant_ev,
            bloom_enabled: self.runtime_settings.fx_bloom && settings.bloom_mips > 0,
            bloom_mips: settings.bloom_mips,
            bloom_strength: 0.11,
            view_proj,
            sun_dir_world: sun_dir,
            fovy_rad: fovy_deg.to_radians(),
            sun_glare_strength: self.runtime_settings.sun_glare_strength,
        };
        self.post_hdr.execute(
            device,
            queue,
            &mut encoder,
            &offscreen.hdr_depth_view,
            resolve_dst,
            &hdr_in,
        );
    }

    // 6) Step 9: Single-pass edge-aware morphological anti-aliasing (surface views; bypassed on LLO for 0-diff).
    if use_post_aa {
        let offscreen = self.offscreen.as_ref().unwrap();
        let mut apass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("lookdev-post-aa"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &offscreen.color_view,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: None,
            occlusion_query_set: None,
            timestamp_writes: None,
        });
        apass.set_pipeline(&self.post_aa_renderer.pipeline);
        apass.set_bind_group(0, &offscreen.post_aa_bg, &[]);
        apass.draw(0..3, 0..1);
    }

    // 7) Optional crisp HiDPI HUD overlay composited directly on GPU onto offscreen.color_view.
    if let Some((hw, hh, hrgba)) = hud {
        let t_hud = std::time::Instant::now();
        self.blit_hud.upload_hud(device, queue, hw, hh, hrgba, req.width, req.height);
        let hud_bg = &self.blit_hud.hud_tex_cache.as_ref().unwrap().3;
        let offscreen = self.offscreen.as_ref().unwrap();
        let mut hpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("lookdev-hud-composite"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &offscreen.color_view,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Load,
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: None,
            occlusion_query_set: None,
            timestamp_writes: None,
        });
        hpass.set_pipeline(&self.blit_hud.hud_pipeline);
        hpass.set_bind_group(0, hud_bg, &[]);
        hpass.draw(0..6, 0..1);
        timings.hud_ms = t_hud.elapsed().as_secs_f64() * 1000.0;
    }

    timings.enc_ms = (t_enc.elapsed().as_secs_f64() * 1000.0 - timings.hud_ms).max(0.0);
    // 8) Optional native wgpu swapchain blit (replaces softbuffer CPU nearest-neighbor upscale).
    let mut surface_frame: Option<wgpu::SurfaceTexture> = None;
    if let Some((surf, surf_cfg)) = surface {
        let t_acq = std::time::Instant::now();
        let frame_res = match surf.get_current_texture() {
            Ok(f) => Some(f),
            Err(wgpu::SurfaceError::Lost | wgpu::SurfaceError::Outdated) => {
                surf.configure(device, surf_cfg);
                surf.get_current_texture().ok()
            }
            Err(wgpu::SurfaceError::Timeout) => None,
            Err(wgpu::SurfaceError::OutOfMemory) => {
                return Err(LookdevError::Io("swapchain out of memory".into()));
            }
            Err(_) => None,
        };
        timings.acq_ms = t_acq.elapsed().as_secs_f64() * 1000.0;
        let t_blit = std::time::Instant::now();
        if let Some(sf) = frame_res {
            let sview = sf.texture.create_view(&Default::default());
            self.blit_hud.ensure_swapchain_pipeline(device, surf_cfg.format);
            let blit_pipe = &self.blit_hud.swapchain_pipeline.as_ref().unwrap().1;
            let offscreen = self.offscreen.as_ref().unwrap();
            let mut bpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("lookdev-swapchain-blit"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &sview,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: None,
                occlusion_query_set: None,
                timestamp_writes: None,
            });
            bpass.set_pipeline(blit_pipe);
            bpass.set_bind_group(0, &offscreen.blit_bg, &[]);
            bpass.draw(0..3, 0..1);
            surface_frame = Some(sf);
        }
        timings.enc_ms += t_blit.elapsed().as_secs_f64() * 1000.0;
    }

    let mut completed: Vec<CompletedReadback> = Vec::new();
    let sync_frame: Option<LookdevFrame>;

    if sync_readback {
        let t_rb = std::time::Instant::now();
        let offscreen = self.offscreen.as_mut().unwrap();
        let _ = offscreen.drain_all(device)?;
        let padded = offscreen.padded_bytes_per_row;
        let unpadded = req.width * 4;
        encoder.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: &offscreen.color_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &offscreen.readback_ring[0].buffer,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(padded),
                    rows_per_image: Some(req.height),
                },
            },
            wgpu::Extent3d {
                width: req.width,
                height: req.height,
                depth_or_array_layers: 1,
            },
        );
        let t_sub = std::time::Instant::now();
        queue.submit(Some(encoder.finish()));
        timings.gpu_submit_ms = t_sub.elapsed().as_secs_f64() * 1000.0;
        if let Some(sf) = surface_frame.take() {
            let t_p = std::time::Instant::now();
            sf.present();
            timings.present_ms = t_p.elapsed().as_secs_f64() * 1000.0;
        }
        let slice = offscreen.readback_ring[0].buffer.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |r| {
            let _ = tx.send(r);
        });
        loop {
            device.poll(wgpu::Maintain::Poll);
            match rx.try_recv() {
                Ok(res) => {
                    res.map_err(|e| LookdevError::Io(format!("map_async: {e:?}")))?;
                    break;
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => {
                    std::thread::sleep(std::time::Duration::from_millis(2));
                }
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    return Err(LookdevError::Io("map_async channel disconnected".into()));
                }
            }
        }
        let data = slice.get_mapped_range();
        let mut rgba = Vec::with_capacity((req.width * req.height * 4) as usize);
        for row in 0..req.height {
            let start = (row * padded) as usize;
            let end = start + unpadded as usize;
            rgba.extend_from_slice(&data[start..end]);
        }
        drop(data);
        offscreen.readback_ring[0].buffer.unmap();
        timings.readback_wait_ms = t_rb.elapsed().as_secs_f64() * 1000.0;

        let img = RgbaImage::from_raw(req.width, req.height, rgba.clone())
            .ok_or_else(|| LookdevError::Image("rgba buffer size mismatch".into()))?;
        if let Some(out_png) = req.out_png {
            if let Some(parent) = out_png.parent() {
                std::fs::create_dir_all(parent)
                    .map_err(|e| LookdevError::Io(format!("mkdir {parent:?}: {e}")))?;
            }
            img.save(out_png)
                .map_err(|e| LookdevError::Io(format!("save {}: {e}", out_png.display())))?;
            eprintln!(
                "lookdev: wrote {} ({}x{}) adapter={} backend={:?} tier={}",
                out_png.display(),
                req.width,
                req.height,
                self.gpu.adapter_info.name,
                self.gpu.adapter_info.backend,
                settings.tier.as_str()
            );
        } else if lookdev_verbose() {
            eprintln!(
                "lookdev: frame ({}x{}) adapter={} backend={:?} tier={}",
                req.width,
                req.height,
                self.gpu.adapter_info.name,
                self.gpu.adapter_info.backend,
                settings.tier.as_str()
            );
        }
        sync_frame = Some(LookdevFrame {
            rgba,
            width: req.width,
            height: req.height,
            settings: settings.clone(),
            adapter_name: self.gpu.adapter_info.name.clone(),
            backend_name: format!("{:?}", self.gpu.adapter_info.backend),
        });
    } else {
        // Async 3-slot staging ring: only block if all 3 slots are still occupied.
        let t_rb = std::time::Instant::now();
        let offscreen = self.offscreen.as_mut().unwrap();
        let mut copy_slot: Option<(usize, usize)> = None;
        if let Some(fi) = capture_frame_index {
            let slot = offscreen.ring_cursor;
            if offscreen.readback_ring[slot].pending.is_some() {
                if let Some(done) = offscreen.read_slot_blocking(device, slot)? {
                    completed.push(done);
                }
            }
            let padded = offscreen.padded_bytes_per_row;
            encoder.copy_texture_to_buffer(
                wgpu::TexelCopyTextureInfo {
                    texture: &offscreen.color_tex,
                    mip_level: 0,
                    origin: wgpu::Origin3d::ZERO,
                    aspect: wgpu::TextureAspect::All,
                },
                wgpu::TexelCopyBufferInfo {
                    buffer: &offscreen.readback_ring[slot].buffer,
                    layout: wgpu::TexelCopyBufferLayout {
                        offset: 0,
                        bytes_per_row: Some(padded),
                        rows_per_image: Some(req.height),
                    },
                },
                wgpu::Extent3d {
                    width: req.width,
                    height: req.height,
                    depth_or_array_layers: 1,
                },
            );
            copy_slot = Some((slot, fi));
        }
        let t_sub = std::time::Instant::now();
        queue.submit(Some(encoder.finish()));
        timings.gpu_submit_ms = t_sub.elapsed().as_secs_f64() * 1000.0;
        if let Some(sf) = surface_frame.take() {
            let t_p = std::time::Instant::now();
            sf.present();
            timings.present_ms = t_p.elapsed().as_secs_f64() * 1000.0;
        }
        if let Some((slot, fi)) = copy_slot {
            let (tx, rx) = std::sync::mpsc::channel();
            offscreen.readback_ring[slot]
                .buffer
                .slice(..)
                .map_async(wgpu::MapMode::Read, move |r| {
                    let _ = tx.send(r);
                });
            offscreen.readback_ring[slot].pending = Some(PendingReadback { frame_index: fi, rx });
            offscreen.ring_cursor = (slot + 1) % offscreen.readback_ring.len();
        }
        let t_poll = std::time::Instant::now();
        let ready = offscreen.try_pop_ready(device)?;
        timings.poll_ms = t_poll.elapsed().as_secs_f64() * 1000.0;
        completed.extend(ready);
        timings.readback_wait_ms = (t_rb.elapsed().as_secs_f64() * 1000.0 - timings.gpu_submit_ms - timings.present_ms - timings.poll_ms).max(0.0);
        sync_frame = None;
    }

    timings.total_ms = t_frame.elapsed().as_secs_f64() * 1000.0;
    let tagged_sum = timings.toroidal_ms
        + timings.horizon_ms
        + timings.collar_ms
        + timings.camrel_ms
        + timings.rocks_ms
        + timings.lander_ms
        + timings.enc_ms
        + timings.hud_ms
        + timings.acq_ms
        + timings.gpu_submit_ms
        + timings.present_ms
        + timings.readback_wait_ms
        + timings.poll_ms;
    timings.prep_ms = (timings.total_ms - tagged_sum).max(0.0);
    let _ = Mat4::IDENTITY;
    if lookdev_profile() {
        eprintln!(
            "LOOKDEV_PROFILE total={:.2}ms tor={:.2} hz={:.2} collar={:.2} camrel={:.2} rocks={:.2} lander={:.2} prep={:.2} enc={:.2} hud={:.2} acq={:.2} submit={:.2} present={:.2} rb={:.2} poll={:.2} view={:?} live={} {}x{} msaa={}x",
            timings.total_ms,
            timings.toroidal_ms,
            timings.horizon_ms,
            timings.collar_ms,
            timings.camrel_ms,
            timings.rocks_ms,
            timings.lander_ms,
            timings.prep_ms,
            timings.enc_ms,
            timings.hud_ms,
            timings.acq_ms,
            timings.gpu_submit_ms,
            timings.present_ms,
            timings.readback_wait_ms,
            timings.poll_ms,
            req.view,
            req.live_sim_pose.is_some(),
            req.width,
            req.height,
            self.sample_count
        );
    }

    let live_res = LiveFrameResult {
        adapter_name: self.gpu.adapter_info.name.clone(),
        backend_name: format!("{:?}", self.gpu.adapter_info.backend),
        tier: settings.tier,
        timings,
        completed,
    };
    Ok((sync_frame, live_res))
    }
}

pub fn render_lookdev_frame(req: LookdevRequest<'_>) -> Result<LookdevFrame, LookdevError> {
    let mut session = LookdevSession::new(
        req.assets_root,
        req.backend,
        req.tier_selection,
        req.manual_tier,
    )?;
    session.runtime_settings.instant_ev = true;
    session.render_frame(req)
}

#[cfg(test)]
mod tests {
    use glam::DVec3;
    use crate::moon_globe::MOON_RADIUS_M;

    #[test]
    fn cpu_gpu_terrain_height_parity_and_six_cube_face_jacobian_within_5mm() {
        // Test across all 6 cube faces (+X, -X, +Y, -Y, +Z, -Z) with sloped analytic DEM + sparse bowls.
        let sites: [(f64, f64); 6] = [
            (7.5, -58.9),   // -Z face (nominal)
            (8.2, -58.9),   // -Z face (off-site 21.2 km)
            (12.0, 15.0),   // +X face
            (-15.0, 165.0), // -X face
            (72.0, 35.0),   // +Y polar face
            (-70.0, -120.0),// -Y polar face
        ];
        let te = sim::terrain_eval::TerrainEval::new(
            sim::terrain_eval::AnalyticHeightProvider { base_height_m: -1500.0 },
            7.5,
            -58.9,
            8,
        );
        let spacing_deg = 1.0 / (512.0 * 128.0); // ~0.46 m inner ring spacing matching moon_globe
        let half_deg = 0.0010_f64; // ±30 m test patch
        let mut worst_diff_mm = 0.0_f64;
        let mut worst_jac_mm = 0.0_f64;

        for (si, &(slat, slon)) in sites.iter().enumerate() {
            let lat_r = slat.to_radians();
            let lon_r = slon.to_radians();
            let up = DVec3::new(lat_r.cos() * lon_r.cos(), lat_r.sin(), lat_r.cos() * lon_r.sin());
            let east = DVec3::new(-up.z, 0.0, up.x).normalize();
            let north = up.cross(east).normalize();
            let h_site = te.eval_dem_height_m([up.x, up.y, up.z]).0 as f64;
            let eye_out = up * (MOON_RADIUS_M + h_site + 5.0) + east * 8.0 + north * 4.0;

            // 1. Check 6-cube-face Jacobian vs dir_to_global_face_en_wrapped_f32 within 30 m of camera
            let (orig, du, dv) = super::global_detail_origin_and_jacobian(eye_out);
            for &(de, dn) in &[(2.0, 0.0), (-2.0, 1.7), (5.0, -4.0), (-10.0, 8.0)] {
                let p = up * (MOON_RADIUS_M + h_site) + east * de + north * dn;
                let u = p.normalize();
                let en_cpu = sim::terrain_eval::dir_to_global_face_en_wrapped_f32([u.x, u.y, u.z]);
                let cam_rel = p - eye_out;
                let gx_gpu = (orig[0] as f64
                    + cam_rel.x * du[0] as f64
                    + cam_rel.y * du[1] as f64
                    + cam_rel.z * du[2] as f64)
                    .rem_euclid(sim::terrain_eval::GLOBAL_DETAIL_WRAP_M);
                let gy_gpu = (orig[1] as f64
                    + cam_rel.x * dv[0] as f64
                    + cam_rel.y * dv[1] as f64
                    + cam_rel.z * dv[2] as f64)
                    .rem_euclid(sim::terrain_eval::GLOBAL_DETAIL_WRAP_M);
                let mut dx = (gx_gpu - en_cpu[0] as f64).abs();
                if dx > 0.5 * sim::terrain_eval::GLOBAL_DETAIL_WRAP_M {
                    dx = sim::terrain_eval::GLOBAL_DETAIL_WRAP_M - dx;
                }
                let mut dy = (gy_gpu - en_cpu[1] as f64).abs();
                if dy > 0.5 * sim::terrain_eval::GLOBAL_DETAIL_WRAP_M {
                    dy = sim::terrain_eval::GLOBAL_DETAIL_WRAP_M - dy;
                }
                worst_jac_mm = worst_jac_mm.max(dx.hypot(dy) * 1000.0);
            }

            // 2. Build f64 near-field patch aligned to te.eval_dem_height_m and test 8 points around site
            let n = ((2.0 * half_deg / spacing_deg).ceil() as u32).max(4);
            let posts = n + 1;
            let mut pos64 = Vec::with_capacity((posts * posts) as usize);
            for j in 0..posts {
                let v = j as f64 / n as f64;
                let lat = slat + half_deg - v * 2.0 * half_deg;
                for i in 0..posts {
                    let u_f = i as f64 / n as f64;
                    let lon = (slon - half_deg + u_f * 2.0 * half_deg).rem_euclid(360.0);
                    let lr = lat.to_radians();
                    let lnr = lon.to_radians();
                    let d = DVec3::new(lr.cos() * lnr.cos(), lr.sin(), lr.cos() * lnr.sin());
                    let h_dem = te.eval_dem_height_m([d.x, d.y, d.z]).0 as f64;
                    let r = MOON_RADIUS_M + h_dem;
                    pos64.push([d.x * r, d.y * r, d.z * r]);
                }
            }
            let mut indices = Vec::with_capacity((n * n * 6) as usize);
            for j in 0..n {
                for i in 0..n {
                    let i00 = j * posts + i;
                    let i10 = i00 + 1;
                    let i01 = i00 + posts;
                    let i11 = i01 + 1;
                    indices.extend_from_slice(&[i00, i01, i10, i10, i01, i11]);
                }
            }
            for k in 0..8 {
                let ang = (k as f64) * std::f64::consts::FRAC_PI_4 + (si as f64) * 0.31;
                let rad = 1.5 + (k as f64) * 1.1;
                let p_dir = (up * MOON_RADIUS_M + east * (rad * ang.cos()) + north * (rad * ang.sin())).normalize();
                let r_gpu = super::rendered_collar_surface_radius_at_dir(&pos64, &indices, p_dir, eye_out, 5.0)
                    .expect("ray hits near-field patch");
                let r_cpu = MOON_RADIUS_M + te.eval_height_only_m([p_dir.x, p_dir.y, p_dir.z]).0 as f64;
                let diff_mm = (r_gpu - r_cpu).abs() * 1000.0;
                if diff_mm > 5.0 {
                    let h_dem = te.eval_dem_height_m([p_dir.x, p_dir.y, p_dir.z]).0;
                    let en = sim::terrain_eval::dir_to_global_face_en_wrapped_f32([p_dir.x, p_dir.y, p_dir.z]);
                    let h_bowl = sim::terrain_eval::eval_sparse_crater_bowls_en_f32(en);
                    eprintln!("DIFF>5mm site=({slat},{slon}) k={k} diff={diff_mm:.2}mm r_gpu-R={:.3} r_cpu-R={:.3} h_dem={h_dem:.3} h_bowl={h_bowl:.3} en=({:.1},{:.1})", r_gpu - MOON_RADIUS_M, r_cpu - MOON_RADIUS_M, en[0], en[1]);
                }
                worst_diff_mm = worst_diff_mm.max(diff_mm);
            }
        }
        eprintln!(
            "CPU/GPU parity across 6 cube faces: worst_height_diff={worst_diff_mm:.2}mm worst_jacobian_err={worst_jac_mm:.2}mm"
        );
        assert!(worst_jac_mm < 5.0, "6-cube-face Jacobian error {worst_jac_mm:.2} mm >= 5 mm");
        assert!(worst_diff_mm <= 5.0, "CPU vs GPU height parity {worst_diff_mm:.2} mm > 5 mm");
    }

    #[test]
    fn pdi_13_87km_collar_seam_height_and_normal_continuity() {
        use crate::moon_globe;
        let assets = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets");
        let ldem = moon_globe::GlobalLdem::load_preferred(&assets).expect("load GlobalLdem");
        let pak_dir = std::env::var("NOVA_TILES_PAK").ok().map(std::path::PathBuf::from);
        let pak_reader = pak_dir
            .as_deref()
            .and_then(|d| crate::pak::TilePakReader::open(d.join("height_l0_l8.pak")).ok());
        // Sweep 0..100 km including exact 13.87 km PDI_BRAKING (CollarTier::High) and 0..18 km tiers.
        let alts_m = [50.0_f64, 800.0, 2_500.0, 13_870.0];
        let mut tile_cache = std::collections::HashMap::new();
        for &alt_m in &alts_m {
            let tier = moon_globe::CollarTier::for_altitude_m(alt_m);
            assert_ne!(tier, moon_globe::CollarTier::None, "alt {alt_m} m must have active collar");
            let levels = tier.levels();
            let (lat, lon) = (7.5_f64, 301.1_f64);
            let (mut mesh, mut pos64, tj) = moon_globe::build_dyadic_collar_with_tjunctions(
                &ldem, None, None, lat, lon, levels,
            )
            .expect("dyadic collar build");
            if let Some(ref reader) = pak_reader {
                let slat = lat.to_radians();
                let slon = lon.to_radians();
                let dir = DVec3::new(slat.cos() * slon.cos(), slat.sin(), slat.cos() * slon.sin());
                let max_outer_deg = levels.last().map(|l| l.1).unwrap_or(5.0);
                let aligned = super::align_collar_to_pyramid_fast(
                    &mut mesh,
                    &mut pos64,
                    dir,
                    max_outer_deg,
                    reader,
                    &mut tile_cache,
                );
                assert!(aligned > 0, "expected pyramid-aligned collar verts at alt={alt_m}");
                moon_globe::recompute_collar_normals_and_resnap(&mut mesh, &mut pos64, &tj);
            }
            let mut max_h_err_m = 0.0_f64;
            let mut min_n_dot = 1.0_f32;
            for &(mid, e0, e1) in &tj {
                let pm = pos64[mid as usize];
                let p0 = pos64[e0 as usize];
                let p1 = pos64[e1 as usize];
                let avg = [0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1]), 0.5 * (p0[2] + p1[2])];
                let rm = (pm[0] * pm[0] + pm[1] * pm[1] + pm[2] * pm[2]).sqrt();
                let ra = (avg[0] * avg[0] + avg[1] * avg[1] + avg[2] * avg[2]).sqrt();
                max_h_err_m = max_h_err_m.max((rm - ra).abs());
                let nm = mesh.vertices[mid as usize].normal;
                let n0 = mesh.vertices[e0 as usize].normal;
                let n1 = mesh.vertices[e1 as usize].normal;
                let mut na = [0.5 * (n0[0] + n1[0]), 0.5 * (n0[1] + n1[1]), 0.5 * (n0[2] + n1[2])];
                let nl = (na[0] * na[0] + na[1] * na[1] + na[2] * na[2]).sqrt().max(1e-6);
                na = [na[0] / nl, na[1] / nl, na[2] / nl];
                let d = nm[0] * na[0] + nm[1] * na[1] + nm[2] * na[2];
                min_n_dot = min_n_dot.min(d);
            }
            assert!(
                max_h_err_m < 1e-3,
                "alt={alt_m} m tier={} seam height mismatch {max_h_err_m:.6} m >= 1e-3 m",
                tier.as_str()
            );
            assert!(
                min_n_dot > 0.9999,
                "alt={alt_m} m tier={} seam normal mismatch dot={min_n_dot:.6}",
                tier.as_str()
            );
        }
    }

    #[test]
    fn reversed_z_depth32float_and_orbital_sse_monotonicity() {
        // Reversed-Z floating-point depth (z_ndc = z_near / z) must cleanly distinguish 50 m
        // terrain relief even at 5,000 km range with a 1.0 m near plane (eliminating Z-fighting).
        let z_near: f32 = 1.0;
        let z_far: f32 = 5_000_000.0;
        let z_relief: f32 = z_far + 50.0;
        let ndc_a: f32 = z_near / z_far;
        let ndc_b: f32 = z_near / z_relief;
        assert!(
            ndc_a > ndc_b && (ndc_a - ndc_b) > 0.0,
            "Depth32Float reversed-Z collapsed at 5,000 km: ndc_a={ndc_a} ndc_b={ndc_b}"
        );
        // Verify orbital SSE level selection is strictly smooth & monotone across 1,000-5,000 km.
        let mut prev_lvl = 10.0_f32;
        for step in 0..=40 {
            let dist_m = 1_000_000.0 + (step as f32) * 100_000.0;
            let px_m = (dist_m * 0.00105).max(1.0);
            let ideal_lvl = (10662.0 / (px_m * 0.72).max(1.0)).log2().clamp(0.0, 6.0);
            assert!(
                ideal_lvl <= prev_lvl + 1e-6,
                "orbital SSE level jumped upward at dist={dist_m}: {ideal_lvl} > {prev_lvl}"
            );
            if step > 0 {
                assert!(
                    (prev_lvl - ideal_lvl) < 0.25,
                    "orbital SSE discontinuity at dist={dist_m}: delta={}",
                    prev_lvl - ideal_lvl
                );
            }
            prev_lvl = ideal_lvl;
        }
    }

    #[test]
    fn macro_terminator_mask_and_dayside_bowl_bounce_separation() {
        let smoothstep = |e0: f32, e1: f32, x: f32| -> f32 {
            let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
            t * t * (3.0 - 2.0 * t)
        };
        let mask = |macro_ndotl: f32, h_above_m: f32| -> (f32, f32) {
            if macro_ndotl >= 0.045 {
                return (1.0, 1.0);
            }
            let h = h_above_m.clamp(0.0, 6000.0);
            let peak_allow = ((2.0 * h / MOON_RADIUS_M as f32).max(0.0).sqrt()).min(0.022);
            let direct_vis = smoothstep(-0.008 - peak_allow, 0.024, macro_ndotl);
            let amb_scale = 0.08 + 0.92 * smoothstep(-0.04, 0.02, macro_ndotl);
            (direct_vis, amb_scale)
        };
        // Deep nightside (-5 deg = -0.087 rad) must block 100% of direct sun even for 6 km peaks
        // and keep linear ambient < 0.001 (sRGB lum << 15 / 255).
        let (dir_night, amb_night) = mask(-0.087, 6000.0);
        assert_eq!(dir_night, 0.0, "deep nightside leaked direct sunlight");
        let night_lin = 0.28 * (0.0083 * amb_night) * (4.6 * 0.44 * 1.15) / std::f32::consts::PI * 2.7;
        let night_srgb = night_lin.powf(1.0 / 2.2) * 255.0;
        assert!(night_srgb < 15.0, "deep nightside sRGB lum {night_srgb:.2} >= 15");
        // Grazing 4 km peak at -1.0 deg (-0.0175 rad) still catches grazing sunlight.
        let (dir_peak, _) = mask(-0.0175, 4000.0);
        assert!(dir_peak > 0.05, "grazing peak at -1 deg should catch terminator light");
        // 100 km LLO dayside (macro_ndotl >= 0.045) is strictly untouched (1.0, 1.0).
        assert_eq!(mask(0.50, 0.0), (1.0, 1.0));
        // Dayside bowl bounce gate must be strictly 0 on nightside and active on dayside.
        assert_eq!(smoothstep(0.005, 0.06, -0.05), 0.0);
        assert!(smoothstep(0.005, 0.06, 0.12) > 0.99);
    }
}
