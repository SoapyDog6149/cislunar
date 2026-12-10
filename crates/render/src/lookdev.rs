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
use crate::settings::RenderSettings;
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

struct DrawItem {
    mesh: GpuMesh,
    bind_group: wgpu::BindGroup,
}

fn load_rgba8(path: &Path) -> Result<(u32, u32, Vec<u8>), LookdevError> {
    let img = image::open(path)
        .map_err(|e| LookdevError::Image(format!("open {path:?}: {e}")))?
        .to_rgba8();
    let (w, h) = img.dimensions();
    Ok((w, h, img.into_raw()))
}

fn make_albedo_bind_group(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    layout: &wgpu::BindGroupLayout,
    sampler: &wgpu::Sampler,
    path: &Path,
    label: &str,
) -> Result<wgpu::BindGroup, LookdevError> {
    let (w, h, pixels) = load_rgba8(path)?;
    let size = wgpu::Extent3d {
        width: w,
        height: h,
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
        &pixels,
        wgpu::TexelCopyBufferLayout {
            offset: 0,
            bytes_per_row: Some(4 * w),
            rows_per_image: Some(h),
        },
        size,
    );
    let view = texture.create_view(&wgpu::TextureViewDescriptor::default());
    Ok(device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some(label),
        layout,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::TextureView(&view),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: wgpu::BindingResource::Sampler(sampler),
            },
        ],
    }))
}

fn make_albedo_bind_group_rgba(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    layout: &wgpu::BindGroupLayout,
    sampler: &wgpu::Sampler,
    width: u32,
    height: u32,
    pixels: &[u8],
    label: &str,
) -> Result<wgpu::BindGroup, LookdevError> {
    if pixels.len() != (width * height * 4) as usize {
        return Err(LookdevError::Image(format!(
            "rgba size mismatch for {label}"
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
    let view = texture.create_view(&wgpu::TextureViewDescriptor::default());
    Ok(device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some(label),
        layout,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::TextureView(&view),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: wgpu::BindingResource::Sampler(sampler),
            },
        ],
    }))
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
    let (view, eye_out) = look_at_camera_relative(eye, target, DVec3::Y);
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

    // Material bind groups.
    let mut material_bgs: std::collections::HashMap<String, wgpu::BindGroup> =
        std::collections::HashMap::new();
    for (mat, path) in &lander.albedo_paths {
        let bg = make_albedo_bind_group(device, queue, &tex_bgl, &sampler, path, mat)?;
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
            "fallback",
        )?;
        material_bgs.insert("fallback".into(), bg);
        let _ = std::fs::remove_file(fallback_path);
    }

    let mut draws: Vec<DrawItem> = Vec::new();

    match req.view {
        LookdevView::NearField | LookdevView::CloseField => {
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
                "nasa_lunar_global",
            )?;
            material_bgs.insert("nasa_lunar_global".into(), globe_bg);

            // Mid-alt (Descent) only: lift opaque NAC vs WAC ring without the
            // close-frame 1.70 overshoot that washed/brightened CloseField.
            let nac_gain_boost = if matches!(lod.band, GlobeLodBand::Descent) {
                1.65
            } else {
                1.0
            };
            let (nw, nh, nac_rgba) = terrain::build_nac_albedo_matched_feathered_with_gain_boost(
                req.assets_root,
                nac_gain_boost,
            )
            .map_err(LookdevError::Terrain)?;
            let nasa_bg = make_albedo_bind_group_rgba(
                device, queue, &tex_bgl, &sampler, nw, nh, &nac_rgba, "nasa_lunar_matched",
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
                }
            };

            // Underlay policy: keep globe/collar wherever NAC alpha < 1 (feather
            // border) and outside the NAC mesh. Only punch the dense collar under
            // the opaque NAC core so deep craters do not lose depth to LDEM.
            // Do NOT AABB-punch the coarse globe (~15 km tris): that opens polygonal
            // gaps larger than the feather underlay and blends to clear = dark
            // blotches along the patch boundary (a9eaed9 regression vs d92d8e1).
            let hole_half = terrain::nac_hole_half_extent_m();
            draws.push(upload_cpu(&globe.mesh, &material_bgs["nasa_lunar_global"]));
            if let Some(collar) = local_collar.as_ref() {
                let mut collar_mesh = collar.clone();
                let collar_idx_before = collar_mesh.indices.len();
                terrain::exclude_triangles_inside_nac_footprint(
                    &mut collar_mesh,
                    hole_half,
                    terrain::NacHoleTest::Centroid,
                );
                eprintln!(
                    "collar NAC hole half_m={:.0} indices {} -> {} (globe unpunched)",
                    hole_half,
                    collar_idx_before,
                    collar_mesh.indices.len()
                );
                draws.push(upload_cpu(&collar_mesh, &material_bgs["nasa_lunar_global"]));
            } else {
                eprintln!("no local collar; globe left intact under NAC (no AABB punch)");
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
                draws.push(upload_cpu(&nac_mesh, &material_bgs["nasa_lunar"]));
                eprintln!(
                    "NAC mesh drawn band={:?} verts={} zfight_bias_m={}",
                    lod.band,
                    nac_mesh.vertices.len(),
                    bias
                );
            }

            // Lander at landing site on the sphere (tiny at mid-alt; still present).
            let lat = terrain::REINER_LAT_DEG.to_radians();
            let lon = terrain::REINER_LON_EAST_DEG.to_radians();
            let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let lander_r = MOON_RADIUS_M + terrain.reference_elevation_m as f64 + terrain::NAC_ZFIGHT_BIAS_M;
            let lander_world = dir * lander_r;
            for cpu in &lander.meshes {
                let positions: Vec<[f32; 3]> = cpu.vertices.iter().map(|v| v.position).collect();
                let rel = translate_positions_camera_relative(&positions, eye_out, lander_world);
                let mut verts = Vec::with_capacity(cpu.vertices.len());
                for (i, v) in cpu.vertices.iter().enumerate() {
                    verts.push(Vertex {
                        position: rel[i],
                        normal: v.normal,
                        uv: v.uv,
                    });
                }
                let mesh = GpuMesh::upload(device, &verts, &cpu.indices);
                let bg = material_bgs
                    .get(&cpu.material)
                    .or_else(|| material_bgs.get("fallback"))
                    .expect("fallback")
                    .clone();
                draws.push(DrawItem { mesh, bind_group: bg });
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
            format: wgpu::TextureFormat::Depth32Float,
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
        format: wgpu::TextureFormat::Depth32Float,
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
                stencil_ops: None,
            }),
            occlusion_query_set: None,
            timestamp_writes: None,
        });
        pass.set_pipeline(&pipeline);
        pass.set_bind_group(0, &frame_bg, &[]);
        for draw in &draws {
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
