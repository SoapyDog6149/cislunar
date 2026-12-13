//! Offscreen look-dev frame: black lunar sky, one sun, NASA ground, Nova-C lander.

use std::path::{Path, PathBuf};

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
    _pad0: f32,
    camera_pos_world_f32: [f32; 3],
    _pad1: f32,
    ambient: f32,
    exposure: f32,
    _pad2: f32,
    _pad3: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct MaterialUniforms {
    /// 0 = lunar-Lambert underlay, 1 = prelit NAC, 2 = lander Lambert, 3 = vacuum plume
    lighting_mode: f32,
    detail_strength: f32,
    detail_tiling: f32,
    detail_fade_start_m: f32,
    detail_fade_end_m: f32,
    /// >0: detail tex is site-local RGBA surround (world east/north sample).
    surround_half_extent_m: f32,
    site_lat_deg: f32,
    site_lon_east_deg: f32,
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
        }
    }

    fn underlay_with_surround(settings: &RenderSettings, half_extent_m: f32) -> Self {
        Self {
            // Prelit: surround is NAC orthophoto (+ matched WAC). Lambert double-lit it
            // and crushed mid-alt surround contrast vs the prelit NAC patch.
            lighting_mode: 1.0,
            detail_strength: 0.0,
            detail_tiling: 0.0,
            detail_fade_start_m: settings.detail_fade_start_m,
            detail_fade_end_m: settings.detail_fade_end_m,
            surround_half_extent_m: half_extent_m,
            site_lat_deg: terrain::REINER_LAT_DEG as f32,
            site_lon_east_deg: terrain::REINER_LON_EAST_DEG as f32,
        }
    }

    fn nac_prelit(settings: &RenderSettings) -> Self {
        Self {
            lighting_mode: 1.0,
            detail_strength: settings.detail_strength,
            detail_tiling: settings.detail_tiling,
            detail_fade_start_m: settings.detail_fade_start_m,
            detail_fade_end_m: settings.detail_fade_end_m,
            surround_half_extent_m: 0.0,
            site_lat_deg: terrain::REINER_LAT_DEG as f32,
            site_lon_east_deg: terrain::REINER_LON_EAST_DEG as f32,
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
    /// Close approach below High Gate (~2.5 km): NAC 2 m relief fills more of the frame.
    CloseField,
    /// Tight pad view (~35 m from lander) to verify mesh vacuum plume + lander shading.
    /// Does **not** replace accepted surface look-dev frames.
    LanderPad,
    /// Whole Moon displaced by preferred LOLA (LDEM_64 when chunks exist).
    Orbital,
}

/// NearField / CloseField composite the Moon-centered NAC patch; Orbital does not.
pub fn lookdev_includes_nac_for_band(band: GlobeLodBand) -> bool {
    !matches!(band, GlobeLodBand::Orbital)
}

pub struct LookdevRequest<'a> {
    pub assets_root: &'a Path,
    pub out_png: &'a Path,
    pub width: u32,
    pub height: u32,
    pub backend: GraphicsBackend,
    pub tier_selection: TierSelection,
    pub manual_tier: QualityTier,
    /// Heightfield post stride. 1 = full 2 m NAC grid; tests may use 4–8.
    pub terrain_stride: u32,
    pub view: LookdevView,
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

fn make_material_bind_group(
    device: &wgpu::Device,
    _queue: &wgpu::Queue,
    layout: &wgpu::BindGroupLayout,
    sampler: &wgpu::Sampler,
    albedo_view: &wgpu::TextureView,
    detail_view: &wgpu::TextureView,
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
        material,
        label,
    ))
}

fn make_solid_detail_view(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
) -> Result<wgpu::TextureView, LookdevError> {
    // Mid-gray so detail*2 leaves base albedo unchanged when strength>0 but no map.
    upload_rgba_texture(device, queue, 1, 1, &[128, 128, 128, 255], "detail-neutral")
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

/// Render one look-dev PNG. Soft-fails with `is_no_adapter` when no Vulkan/DX12 device exists.
pub fn render_lookdev_png(req: LookdevRequest<'_>) -> Result<RenderSettings, LookdevError> {
    let gpu = GpuContext::init(req.backend, req.tier_selection, req.manual_tier)
        .map_err(LookdevError::Gpu)?;
    let settings = gpu.settings.clone();
    let device = &gpu.device;
    let queue = &gpu.queue;

    let lander = lander::load_lander(&req.assets_root.join("lander")).map_err(LookdevError::Lander)?;

    let (eye, target, z_near, fovy_deg, sun_dir, ambient, exposure) = match req.view {
        LookdevView::NearField => {
            // Mid-altitude above Reiner Gamma (~12 km up, ~24 km east).
            let lat = terrain::REINER_LAT_DEG.to_radians();
            let lon = terrain::REINER_LON_EAST_DEG.to_radians();
            let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let site_r = MOON_RADIUS_M - 1_765.0;
            let surface = dir * site_r;
            let east = DVec3::new(-dir.z, 0.0, dir.x).normalize();
            let north = dir.cross(east).normalize();
            let eye = surface + dir * 12_000.0 + east * 24_000.0 + north * 2_500.0;
            let target = surface + east * (-500.0);
            let face = Vec3::new(dir.x as f32, dir.y as f32, dir.z as f32).normalize();
            let sun = (face + Vec3::new(0.32, 0.20, -0.14)).normalize();
            (eye, target, 150.0_f32, 46.0_f32, sun, 0.055_f32, 2.15_f32)
        }
        LookdevView::CloseField => {
            // Below High Gate (~2.5 km): NAC 2 m relief should clearly read.
            let lat = terrain::REINER_LAT_DEG.to_radians();
            let lon = terrain::REINER_LON_EAST_DEG.to_radians();
            let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let site_r = MOON_RADIUS_M - 1_765.0;
            let surface = dir * site_r;
            let east = DVec3::new(-dir.z, 0.0, dir.x).normalize();
            let north = dir.cross(east).normalize();
            let eye = surface + dir * 2_500.0 + east * 1_800.0 + north * 400.0;
            let target = surface + east * 200.0;
            let face = Vec3::new(dir.x as f32, dir.y as f32, dir.z as f32).normalize();
            let sun = (face + Vec3::new(0.35, 0.18, -0.12)).normalize();
            (eye, target, 5.0_f32, 50.0_f32, sun, 0.04_f32, 1.9_f32)
        }
        LookdevView::LanderPad => {
            // ~35 m from the pad so the ~4 m lander and ~25 m plume fill the frame.
            let lat = terrain::REINER_LAT_DEG.to_radians();
            let lon = terrain::REINER_LON_EAST_DEG.to_radians();
            let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let site_r = MOON_RADIUS_M - 1_765.0;
            let surface = dir * site_r;
            let east = DVec3::new(-dir.z, 0.0, dir.x).normalize();
            let north = dir.cross(east).normalize();
            // ~42 m out, slightly above the pad, aimed between the hovering
            // lander and the plume tip so both fit in frame.
            let eye = surface + dir * 9.0 + east * 40.0 + north * 14.0;
            let target = surface + dir * 9.0;
            let face = Vec3::new(dir.x as f32, dir.y as f32, dir.z as f32).normalize();
            let sun = (face + Vec3::new(0.40, 0.15, -0.10)).normalize();
            (eye, target, 0.5_f32, 55.0_f32, sun, 0.05_f32, 1.7_f32)
        }
        LookdevView::Orbital => {
            // Face the Reiner hemisphere; pull back for a clear curved limb.
            // Key the sun near the view direction so the facing hemisphere is
            // lit (previous frame left half the disk black), with a small
            // offset so DEM normals still read as relief.
            let lat = 7.585_f64.to_radians();
            let lon = 301.275_f64.to_radians();
            let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let eye = dir * (MOON_RADIUS_M * 3.6);
            let target = DVec3::ZERO;
            let face = Vec3::new(dir.x as f32, dir.y as f32, dir.z as f32).normalize();
            let sun = (face + Vec3::new(0.40, 0.22, -0.18)).normalize();
            (eye, target, (MOON_RADIUS_M * 0.05) as f32, 35.0_f32, sun, 0.06_f32, 2.35_f32)
        }
    };
    // Pad view: camera up must be the local surface normal. World +Y (lunar pole)
    // is ~82 deg from local up at Reiner Gamma, which rolled the frame so the
    // upright lander read as lying on its side and the horizon ran vertically.
    let cam_up = if matches!(req.view, LookdevView::LanderPad) {
        let lat = terrain::REINER_LAT_DEG.to_radians();
        let lon = terrain::REINER_LON_EAST_DEG.to_radians();
        DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin())
    } else {
        DVec3::Y
    };
    let (view, eye_out) = look_at_camera_relative(eye, target, cam_up);
    let aspect = req.width as f32 / req.height as f32;
    let proj = perspective_reversed_z(fovy_deg.to_radians(), aspect, z_near);
    let view_proj = proj * view;

    let uniforms = FrameUniforms {
        view_proj: view_proj.to_cols_array_2d(),
        sun_dir_world: sun_dir.to_array(),
        _pad0: 0.0,
        camera_pos_world_f32: [
            eye_out.x as f32,
            eye_out.y as f32,
            eye_out.z as f32,
        ],
        _pad1: 0.0,
        ambient,
        exposure,
        _pad2: 0.0,
        _pad3: 0.0,
    };

    let uniform_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("frame-uniforms"),
        contents: bytemuck::bytes_of(&uniforms),
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
    });

    let frame_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("frame-bgl"),
        entries: &[wgpu::BindGroupLayoutEntry {
            binding: 0,
            visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Uniform,
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        }],
    });
    let frame_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("frame-bg"),
        layout: &frame_bgl,
        entries: &[wgpu::BindGroupEntry {
            binding: 0,
            resource: uniform_buffer.as_entire_binding(),
        }],
    });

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
                visibility: wgpu::ShaderStages::FRAGMENT,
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
        ],
    });

    let aniso = settings.aniso_for_device(16.0);
    let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
        label: Some("albedo-sampler"),
        address_mode_u: wgpu::AddressMode::ClampToEdge,
        address_mode_v: wgpu::AddressMode::ClampToEdge,
        address_mode_w: wgpu::AddressMode::ClampToEdge,
        mag_filter: wgpu::FilterMode::Linear,
        min_filter: wgpu::FilterMode::Linear,
        mipmap_filter: wgpu::FilterMode::Linear,
        anisotropy_clamp: aniso as u16,
        ..Default::default()
    });

    let detail_neutral = make_solid_detail_view(device, queue)?;
    let detail_path = req.assets_root.join("lunar/reiner-gamma/detail_albedo_512.png");
    let detail_nac_view = if detail_path.is_file() && settings.detail_strength > 0.0 {
        let (dw, dh, dpix) = load_rgba8(&detail_path)?;
        eprintln!(
            "detail albedo {}x{} strength={:.2} tiling={:.1} fade={:.0}..{:.0}m",
            dw,
            dh,
            settings.detail_strength,
            settings.detail_tiling,
            settings.detail_fade_start_m,
            settings.detail_fade_end_m
        );
        upload_rgba_texture(device, queue, dw, dh, &dpix, "detail_albedo_512")?
    } else {
        eprintln!(
            "detail albedo unused (strength={:.2}, present={})",
            settings.detail_strength,
            detail_path.is_file()
        );
        make_solid_detail_view(device, queue)?
    };

    // Material bind groups.
    let mut material_bgs: std::collections::HashMap<String, wgpu::BindGroup> =
        std::collections::HashMap::new();
    for (mat, path) in &lander.albedo_paths {
        let bg = make_albedo_bind_group(
            device,
            queue,
            &tex_bgl,
            &sampler,
            path,
            &detail_neutral,
            MaterialUniforms::lander(),
            mat,
        )?;
        material_bgs.insert(mat.clone(), bg);
    }

    // Fallback 1x1 grey if a mesh material is missing a map.
    if !material_bgs.contains_key("fallback") {
        let fallback_path = {
            // synthesize in-memory via temp write under out dir parent
            let dir = req
                .out_png
                .parent()
                .map(Path::to_path_buf)
                .unwrap_or_else(|| PathBuf::from("."));
            let p = dir.join("_fallback_albedo.png");
            let img = RgbaImage::from_pixel(1, 1, image::Rgba([180, 180, 180, 255]));
            img.save(&p)
                .map_err(|e| LookdevError::Io(format!("fallback png: {e}")))?;
            p
        };
        let bg = make_albedo_bind_group(
            device,
            queue,
            &tex_bgl,
            &sampler,
            &fallback_path,
            &detail_neutral,
            MaterialUniforms::lander(),
            "fallback",
        )?;
        material_bgs.insert("fallback".into(), bg);
        let _ = std::fs::remove_file(fallback_path);
    }

    // Mesh vacuum plume (Low path). Volumetric is not implemented yet — every
    // tier uses the mesh cone so look-dev can show thrust without a new pipeline.
    let plume_albedo_view =
        upload_rgba_texture(device, queue, 1, 1, &[255, 220, 160, 255], "plume_albedo")?;
    {
        let plume_bg = make_material_bind_group(
            device,
            queue,
            &tex_bgl,
            &sampler,
            &plume_albedo_view,
            &detail_neutral,
            MaterialUniforms::plume(),
            "vacuum_plume",
        );
        material_bgs.insert("vacuum_plume".into(), plume_bg);
        let _ = settings.plume_mode; // Mesh today; Volumetric later (same mesh until then).
        let _ = PlumeMode::Mesh;
    }

    let mut draws: Vec<DrawItem> = Vec::new();

    match req.view {
        LookdevView::NearField | LookdevView::CloseField | LookdevView::LanderPad => {
            let (terrain, seam) = terrain::load_nasa_reiner_heightfield_moon_centered(
                req.assets_root,
                HeightfieldMeshOptions {
                    stride: req.terrain_stride.max(1),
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

            // Altitude LOD: coarse sphere (orbital budget) + local LDEM collar under descent/near.
            let site_r = MOON_RADIUS_M + terrain.reference_elevation_m as f64;
            let alt_m = eye.length() - site_r;
            let lod = moon_globe::select_globe_lod(
                alt_m,
                settings.tier,
                terrain::REINER_LAT_DEG,
                terrain::REINER_LON_EAST_DEG,
            );
            let (globe, local_collar) = moon_globe::load_moon_globe_with_lod(req.assets_root, &lod)
                .map_err(LookdevError::Globe)?;
            let coarse_verts = globe.mesh.vertices.len();
            let local_verts = local_collar.as_ref().map(|m| m.vertices.len()).unwrap_or(0);
            eprintln!(
                "globe LOD band={:?} alt_m={:.0} coarse={}x{} verts={} local_verts={} dem={:?}",
                lod.band,
                lod.altitude_m,
                lod.coarse.lon_segments,
                lod.coarse.lat_segments,
                coarse_verts,
                local_verts,
                globe.dem_kind
            );
            let _ = GlobeLodBand::Descent;

            let globe_bg = make_albedo_bind_group(
                device,
                queue,
                &tex_bgl,
                &sampler,
                &globe.albedo_path,
                &detail_neutral,
                MaterialUniforms::underlay(&settings),
                "nasa_lunar_global",
            )?;
            material_bgs.insert("nasa_lunar_global".into(), globe_bg);

            // Site-local RGBA surround sampled in world east/north over WAC (no UV remap /
            // clamp stretch). Texture size is tier-scaled; coverage alpha falls back to WAC.
            let surround_rel = settings.surround_albedo_rel();
            let surround_path = req.assets_root.join(surround_rel);
            let surround_half_m = terrain::SurroundBounds::REINER_HALF_EXTENT_M as f32;
            let collar_bg = if surround_path.is_file() {
                let (sw, sh, spix) = load_rgba8(&surround_path)?;
                eprintln!(
                    "surround albedo {} {}x{} half_extent_m={:.0} (tier {} px)",
                    surround_rel, sw, sh, surround_half_m, settings.surround_tex_size
                );
                let surround_view =
                    upload_rgba_texture(device, queue, sw, sh, &spix, "nasa_lunar_surround")?;
                make_albedo_bind_group(
                    device,
                    queue,
                    &tex_bgl,
                    &sampler,
                    &globe.albedo_path,
                    &surround_view,
                    MaterialUniforms::underlay_with_surround(&settings, surround_half_m),
                    "nasa_lunar_collar",
                )?
            } else {
                eprintln!("surround albedo missing at {surround_path:?}; collar keeps WAC");
                material_bgs["nasa_lunar_global"].clone()
            };
            material_bgs.insert("nasa_lunar_collar".into(), collar_bg);

            // Mid-alt (Descent) only: lift opaque NAC vs WAC ring without the
            // close-frame 1.70 overshoot that washed/brightened CloseField.
            // Mild mid-alt lift only — large boosts made the NAC patch read as a torn stamp.
            let nac_gain_boost = if matches!(lod.band, GlobeLodBand::Descent) {
                1.20
            } else {
                1.0
            };
            let (nw, nh, nac_rgba) = terrain::build_nac_albedo_matched_feathered_with_gain_boost(
                req.assets_root,
                nac_gain_boost,
            )
            .map_err(LookdevError::Terrain)?;
            let nasa_bg = make_albedo_bind_group_rgba(
                device,
                queue,
                &tex_bgl,
                &sampler,
                nw,
                nh,
                &nac_rgba,
                &detail_nac_view,
                MaterialUniforms::nac_prelit(&settings),
                "nasa_lunar_matched",
            )?;
            material_bgs.insert("nasa_lunar".into(), nasa_bg);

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
            let mut globe_draw = upload_cpu(
                &globe.mesh,
                material_bgs
                    .get("nasa_lunar_collar")
                    .unwrap_or(&material_bgs["nasa_lunar_global"]),
            );
            globe_draw.role = DrawRole::Underlay;
            draws.push(globe_draw);
            if let Some(collar) = local_collar.as_ref() {
                // Keep lon/lat WAC UVs; surround is world-space in the shader.
                let mut collar_draw =
                    upload_cpu(collar, &material_bgs["nasa_lunar_collar"]);
                collar_draw.role = DrawRole::Underlay;
                draws.push(collar_draw);
                eprintln!(
                    "collar drawn intact verts={} indices={} wac_uv+world_surround (stencil masks opaque NAC core)",
                    collar.vertices.len(),
                    collar.indices.len()
                );
            } else {
                eprintln!("no local collar; globe intact (stencil masks opaque NAC core)");
            }
            // Feathered / gain-matched NAC orthophoto on Moon-centered 2 m mesh
            // for mid-alt (Descent) and close (Near) bands — not Orbital.
            if lookdev_includes_nac_for_band(lod.band) {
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
            let lat = terrain::REINER_LAT_DEG.to_radians();
            let lon = terrain::REINER_LON_EAST_DEG.to_radians();
            let up = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let east = DVec3::new(-up.z, 0.0, up.x).normalize();
            let north = up.cross(east).normalize();
            let lander_r = MOON_RADIUS_M + terrain.reference_elevation_m as f64 + terrain::NAC_ZFIGHT_BIAS_M;
            // Pad look-dev: hover so the mesh plume below the engine is above
            // the surface instead of buried in the terrain (depth-occluded).
            let hover_m = if matches!(req.view, LookdevView::LanderPad) {
                PAD_HOVER_M
            } else {
                0.0
            };
            let lander_origin = up * (lander_r + hover_m);
            for cpu in &lander.meshes {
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
                let mesh = GpuMesh::upload(device, &verts, &cpu.indices);
                let bg = material_bgs
                    .get(&cpu.material)
                    .or_else(|| material_bgs.get("fallback"))
                    .expect("fallback")
                    .clone();
                draws.push(DrawItem { mesh, bind_group: bg, role: DrawRole::Other });
            }

            // Mesh plume for every tier this slice (volumetric later). Does not
            // rewrite accepted surface look-dev frames under assets/lookdev/.
            {
                let cpu = plume::lookdev_mesh_plume();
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
                let mesh = GpuMesh::upload(device, &verts, &cpu.indices);
                let bg = material_bgs["vacuum_plume"].clone();
                draws.push(DrawItem {
                    mesh,
                    bind_group: bg,
                    role: DrawRole::Plume,
                });
                eprintln!(
                    "vacuum plume mesh mode={:?} verts={} length~12m mesh cone along local -up (mesh path on every tier)",
                    settings.plume_mode, // tier request; volumetric not implemented
                    cpu.vertices.len()
                );
            }
        }
        LookdevView::Orbital => {
            let segments = if matches!(settings.tier, crate::QualityTier::Low) {
                SphereMeshOptions {
                    lon_segments: 360,
                    lat_segments: 180,
                }
            } else {
                SphereMeshOptions::default()
            };
            let globe = moon_globe::load_moon_globe(req.assets_root, segments)
                .map_err(LookdevError::Globe)?;
            eprintln!(
                "globe: {:?} displaced sphere verts={} relief_m={:.1}..{:.1} dem={}",
                globe.dem_kind,
                globe.mesh.vertices.len(),
                globe.height_min_m,
                globe.height_max_m,
                globe.dem_path.display()
            );
            let globe_bg = make_albedo_bind_group(
                device,
                queue,
                &tex_bgl,
                &sampler,
                &globe.albedo_path,
                &detail_neutral,
                MaterialUniforms::underlay(&settings),
                "nasa_lunar_global",
            )?;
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

    let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("lookdev"),
        source: wgpu::ShaderSource::Wgsl(std::borrow::Cow::Borrowed(include_str!("shader.wgsl"))),
    });

    let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("lookdev-pl"),
        bind_group_layouts: &[&frame_bgl, &tex_bgl],
        push_constant_ranges: &[],
    });

    let color_format = wgpu::TextureFormat::Rgba8UnormSrgb;
    let sample_count = settings.msaa_for_device(false); // offscreen path: no MSAA resolve this slice

    // Depth24PlusStencil8 is a core WebGPU format (Depth32FloatStencil8 needs an
    // optional feature). Reversed-Z at ~2.5 km still separates ~100 m NAC/LOLA
    // deltas with 24-bit depth.
    let depth_format = wgpu::TextureFormat::Depth24PlusStencil8;
    let stencil_replace = wgpu::StencilFaceState {
        compare: wgpu::CompareFunction::Always,
        fail_op: wgpu::StencilOperation::Keep,
        depth_fail_op: wgpu::StencilOperation::Keep,
        pass_op: wgpu::StencilOperation::Replace,
    };
    let stencil_hide_marked = wgpu::StencilFaceState {
        compare: wgpu::CompareFunction::NotEqual,
        fail_op: wgpu::StencilOperation::Keep,
        depth_fail_op: wgpu::StencilOperation::Keep,
        pass_op: wgpu::StencilOperation::Keep,
    };

    let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("lookdev-pipeline"),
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
                format: color_format,
                blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                write_mask: wgpu::ColorWrites::ALL,
            })],
            compilation_options: Default::default(),
        }),
        primitive: wgpu::PrimitiveState {
            topology: wgpu::PrimitiveTopology::TriangleList,
            cull_mode: None, // lander materials are double-sided
            front_face: wgpu::FrontFace::Ccw,
            ..Default::default()
        },
        depth_stencil: Some(wgpu::DepthStencilState {
            format: depth_format,
            depth_write_enabled: true,
            depth_compare: wgpu::CompareFunction::GreaterEqual, // reversed-Z
            stencil: wgpu::StencilState::default(),
            bias: wgpu::DepthBiasState::default(),
        }),
        multisample: wgpu::MultisampleState {
            count: sample_count,
            mask: !0,
            alpha_to_coverage_enabled: false,
        },
        multiview: None,
        cache: None,
    });

    // NAC coverage prepass: no color, no depth write, depth Always.
    let stencil_mask_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("lookdev-nac-stencil"),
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
                format: color_format,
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
            stencil: wgpu::StencilState {
                front: stencil_replace,
                back: stencil_replace,
                read_mask: 0xff,
                write_mask: 0xff,
            },
            bias: wgpu::DepthBiasState::default(),
        }),
        multisample: wgpu::MultisampleState {
            count: sample_count,
            mask: !0,
            alpha_to_coverage_enabled: false,
        },
        multiview: None,
        cache: None,
    });

    // Globe / collar: skip pixels already marked as opaque NAC.
    let underlay_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("lookdev-underlay-stencil"),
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
                format: color_format,
                blend: Some(wgpu::BlendState::ALPHA_BLENDING),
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
            stencil: wgpu::StencilState {
                front: stencil_hide_marked,
                back: stencil_hide_marked,
                read_mask: 0xff,
                write_mask: 0x00,
            },
            bias: wgpu::DepthBiasState::default(),
        }),
        multisample: wgpu::MultisampleState {
            count: sample_count,
            mask: !0,
            alpha_to_coverage_enabled: false,
        },
        multiview: None,
        cache: None,
    });

    // Translucent mesh plume: alpha blend, depth-tested against terrain/lander,
    // no depth write (front and back of the open cone both contribute).
    let plume_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("lookdev-plume"),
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
                format: color_format,
                blend: Some(wgpu::BlendState::ALPHA_BLENDING),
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
        multisample: wgpu::MultisampleState {
            count: sample_count,
            mask: !0,
            alpha_to_coverage_enabled: false,
        },
        multiview: None,
        cache: None,
    });

    let color_tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("lookdev-color"),
        size: wgpu::Extent3d {
            width: req.width,
            height: req.height,
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: color_format,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    });
    let color_view = color_tex.create_view(&Default::default());

    let depth_tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("lookdev-depth"),
        size: wgpu::Extent3d {
            width: req.width,
            height: req.height,
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: depth_format,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
        view_formats: &[],
    });
    let depth_view = depth_tex.create_view(&Default::default());

    let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
        label: Some("lookdev-enc"),
    });
    {
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("lookdev-pass"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &color_view,
                resolve_target: None,
                ops: wgpu::Operations {
                    // Black lunar sky (no atmosphere).
                    load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &depth_view,
                depth_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(0.0), // reversed-Z clear
                    store: wgpu::StoreOp::Store,
                }),
                stencil_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(0),
                    store: wgpu::StoreOp::Store,
                }),
            }),
            occlusion_query_set: None,
            timestamp_writes: None,
        });
        pass.set_bind_group(0, &frame_bg, &[]);
        pass.set_stencil_reference(1);

        // 1) NAC opaque coverage -> stencil = 1, ignoring depth so NAC behind
        //    the coarse globe still marks the pixel.
        pass.set_pipeline(&stencil_mask_pipeline);
        for draw in draws.iter().filter(|d| d.role == DrawRole::Nac) {
            pass.set_bind_group(1, &draw.bind_group, &[]);
            pass.set_vertex_buffer(0, draw.mesh.vertex_buffer.slice(..));
            pass.set_index_buffer(draw.mesh.index_buffer.slice(..), draw.mesh.index_format);
            pass.draw_indexed(0..draw.mesh.index_count, 0, 0..1);
        }

        // 2) Underlay, discarded where stencil == 1.
        pass.set_pipeline(&underlay_pipeline);
        for draw in draws.iter().filter(|d| d.role == DrawRole::Underlay) {
            pass.set_bind_group(1, &draw.bind_group, &[]);
            pass.set_vertex_buffer(0, draw.mesh.vertex_buffer.slice(..));
            pass.set_index_buffer(draw.mesh.index_buffer.slice(..), draw.mesh.index_format);
            pass.draw_indexed(0..draw.mesh.index_count, 0, 0..1);
        }

        // 3) NAC color + lander, normal reversed-Z, stencil ignored.
        //    Plume is drawn afterwards with its own translucent pipeline.
        pass.set_pipeline(&pipeline);
        for draw in draws.iter().filter(|d| d.role != DrawRole::Underlay && d.role != DrawRole::Plume) {
            pass.set_bind_group(1, &draw.bind_group, &[]);
            pass.set_vertex_buffer(0, draw.mesh.vertex_buffer.slice(..));
            pass.set_index_buffer(draw.mesh.index_buffer.slice(..), draw.mesh.index_format);
            pass.draw_indexed(0..draw.mesh.index_count, 0, 0..1);
        }

        // 4) Mesh plume: alpha blended, depth test on, depth write off, so the
        //    cone's back faces are not hidden by its own front faces.
        pass.set_pipeline(&plume_pipeline);
        for draw in draws.iter().filter(|d| d.role == DrawRole::Plume) {
            pass.set_bind_group(1, &draw.bind_group, &[]);
            pass.set_vertex_buffer(0, draw.mesh.vertex_buffer.slice(..));
            pass.set_index_buffer(draw.mesh.index_buffer.slice(..), draw.mesh.index_format);
            pass.draw_indexed(0..draw.mesh.index_count, 0, 0..1);
        }
    }

    let align = wgpu::COPY_BYTES_PER_ROW_ALIGNMENT;
    let unpadded = req.width * 4;
    let padded = (unpadded + align - 1) / align * align;
    let buffer_size = (padded * req.height) as u64;
    let readback = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("lookdev-readback"),
        size: buffer_size,
        usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
        mapped_at_creation: false,
    });
    encoder.copy_texture_to_buffer(
        wgpu::TexelCopyTextureInfo {
            texture: &color_tex,
            mip_level: 0,
            origin: wgpu::Origin3d::ZERO,
            aspect: wgpu::TextureAspect::All,
        },
        wgpu::TexelCopyBufferInfo {
            buffer: &readback,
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
    queue.submit(Some(encoder.finish()));

    let slice = readback.slice(..);
    let (tx, rx) = std::sync::mpsc::channel();
    slice.map_async(wgpu::MapMode::Read, move |r| {
        let _ = tx.send(r);
    });
    device.poll(wgpu::Maintain::Wait);
    rx.recv()
        .map_err(|e| LookdevError::Io(format!("map_async channel: {e}")))?
        .map_err(|e| LookdevError::Io(format!("map_async: {e:?}")))?;

    let data = slice.get_mapped_range();
    let mut rgba = Vec::with_capacity((req.width * req.height * 4) as usize);
    for row in 0..req.height {
        let start = (row * padded) as usize;
        let end = start + unpadded as usize;
        rgba.extend_from_slice(&data[start..end]);
    }
    drop(data);
    readback.unmap();

    let img = RgbaImage::from_raw(req.width, req.height, rgba)
        .ok_or_else(|| LookdevError::Image("rgba buffer size mismatch".into()))?;
    if let Some(parent) = req.out_png.parent() {
        std::fs::create_dir_all(parent)
            .map_err(|e| LookdevError::Io(format!("mkdir {parent:?}: {e}")))?;
    }
    img.save(req.out_png)
        .map_err(|e| LookdevError::Io(format!("save {}: {e}", req.out_png.display())))?;

    eprintln!(
        "lookdev: wrote {} ({}x{}) adapter={} backend={:?} tier={}",
        req.out_png.display(),
        req.width,
        req.height,
        gpu.adapter_info.name,
        gpu.adapter_info.backend,
        settings.tier.as_str()
    );

    let _ = Mat4::IDENTITY; // keep glam Mat4 import used if optimized later
    Ok(settings)
}
