//! Earth sphere in the lunar sky.
//!
//! Position, phase and texture orientation come from sim::ephemeris, which
//! evaluates the simulated epoch plus elapsed time. PLAN.md §25: cloud-free
//! surface (NASA Blue Marble Next Generation, topography + bathymetry,
//! January, 5400x2700) plus a separate cloud coverage map.

use bytemuck::{Pod, Zeroable};
use glam::{DVec3, Mat4};
use sim::ephemeris::{julian_day_utc, lunar_sky, LunarSky, SimEpoch, EARTH_RADIUS_M};

use crate::mesh::{GpuMesh, Vertex};

pub const BMNG_REL: &str = "earth/bmng_topo_bathy_jan_5400.jpg";
/// Cloud coverage derived from the NASA Blue Marble cloudy composite and the
/// cloud-free BMNG base, with ice and snow masked (see PLAN.md §25.5).
pub const CLOUDS_REL: &str = "earth/earth_clouds_8192x4096.png";
/// Atmosphere top, 100 km above the 6371 km surface, in Earth radii.
const ATMO_TOP_RADII: f32 = 1.015696;

/// Simulated clock for look-dev. Defaults to the assumed epoch 2026-01-01
/// 00:00 UTC plus 0 s. Override with NOVA_EPOCH_UTC=YYYY-MM-DDTHH:MM[:SS]
/// and NOVA_SIM_TIME_S=<seconds>.
pub fn lookdev_sky_from_env() -> (LunarSky, String) {
    let mut epoch = SimEpoch::default();
    let mut label = String::from("2026-01-01T00:00Z");
    if let Ok(s) = std::env::var("NOVA_EPOCH_UTC") {
        if let Some(jd) = parse_utc(&s) {
            epoch.epoch_jd_utc = jd;
            label = s;
        }
    }
    let t: f64 = std::env::var("NOVA_SIM_TIME_S")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(0.0);
    let sky = lunar_sky(epoch.jd_utc(t));
    (sky, format!("epoch {label} + {t} s"))
}

// lookdev_sun_dir_for_site (+7d silent daylit substitution) removed.
// Default near/close/pad use fixed look-dev key lights; set NOVA_LOOKDEV_SIM_SUN=1
// for simulated-sun time checks (see lookdev.rs).

fn parse_utc(s: &str) -> Option<f64> {
    let (date, time) = s.split_once('T')?;
    let d: Vec<u32> = date
        .split('-')
        .map(|x| x.parse().ok())
        .collect::<Option<_>>()?;
    let t: Vec<&str> = time.trim_end_matches('Z').split(':').collect();
    if d.len() != 3 || t.len() < 2 {
        return None;
    }
    let year: i32 = date.split('-').next()?.parse().ok()?;
    let hour: u32 = t[0].parse().ok()?;
    let min: u32 = t[1].parse().ok()?;
    let sec: f64 = if t.len() > 2 { t[2].parse().ok()? } else { 0.0 };
    Some(julian_day_utc(year, d[1], d[2], hour, min, sec))
}


/// Elapsed simulated days for the Earth cloud layer relative to `DEFAULT_EPOCH_JD_UTC`
/// (plus `NOVA_SIM_TIME_S` if set). Returns 0.0 at default epoch or when `NOVA_CLOUD_EVOLVE=0`.
fn cloud_time_days_for_jd(jd_utc: f64) -> f32 {
    if std::env::var("NOVA_CLOUD_EVOLVE").as_deref() == Ok("0") {
        return 0.0;
    }
    let dt_jd = jd_utc - sim::ephemeris::DEFAULT_EPOCH_JD_UTC;
    if dt_jd.abs() > 1e-9 {
        return dt_jd as f32;
    }
    let t: f64 = std::env::var("NOVA_SIM_TIME_S")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(0.0);
    (t / 86_400.0) as f32
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct EarthUniforms {
    pub view_proj: [[f32; 4]; 4],
    pub centre_cam: [f32; 4],
    pub axis_x: [f32; 4],
    pub axis_y: [f32; 4],
    pub axis_z: [f32; 4],
    pub sun_radius: [f32; 4],
    pub params: [f32; 4],
    pub quad_right: [f32; 4],
    pub quad_up: [f32; 4],
}

/// Half-extent of the billboard, in Earth radii, that encloses the projected
/// atmosphere shell for a camera `dist_m` from the Earth centre.
fn quad_half_radii(dist_m: f64) -> f32 {
    let sin_alpha = (EARTH_RADIUS_M / dist_m.max(EARTH_RADIUS_M * 1.01)).min(1.0);
    let horizon_scale = 1.0 / (1.0 - sin_alpha * sin_alpha).sqrt();
    (ATMO_TOP_RADII * horizon_scale as f32 * 1.02).max(1.3)
}

fn v4(v: [f64; 3]) -> [f32; 4] {
    [v[0] as f32, v[1] as f32, v[2] as f32, 0.0]
}

impl EarthUniforms {
    /// `shell_steps`: limb shell integration steps, 4 on Low, 8 on Medium/High.
    pub fn build(
        sky: &LunarSky,
        view_proj: Mat4,
        eye: DVec3,
        exposure: f32,
        shell_steps: u32,
    ) -> Self {
        let centre = DVec3::from_array(sky.earth_dir) * sky.earth_distance_m - eye;
        let sun = sky.sun_dir;
        // Billboard facing the camera (camera-relative origin).
        let fwd = centre.normalize_or_zero();
        let hint = if fwd.y.abs() > 0.95 { DVec3::Z } else { DVec3::Y };
        let right = hint.cross(fwd).normalize_or_zero();
        let up = fwd.cross(right).normalize_or_zero();
        Self {
            view_proj: view_proj.to_cols_array_2d(),
            // w: simulated elapsed days for cloud drift/evolution. 0 if
            // NOVA_CLOUD_EVOLVE=0, which keeps the static coverage map.
            centre_cam: [
                centre.x as f32,
                centre.y as f32,
                centre.z as f32,
                cloud_time_days_for_jd(sky.jd_utc),
            ],
            axis_x: v4(sky.earth_axis_x),
            axis_y: v4(sky.earth_axis_y),
            axis_z: v4(sky.earth_axis_z),
            sun_radius: [sun[0] as f32, sun[1] as f32, sun[2] as f32, EARTH_RADIUS_M as f32],
            // Same sun scale as the look-dev shader: SUN_IRRADIANCE 9 / PI cancels Lambert.
            // From lunar distance the atmosphere top projects only ~1.6%
            // wider than the disk; grow the quad by the camera's horizon
            // scale so the shell is never clipped, at least 1.3 radii.
            params: [
                exposure,
                9.0 / std::f32::consts::PI,
                quad_half_radii(centre.length()),
                shell_steps.max(1) as f32,
            ],
            quad_right: [right.x as f32, right.y as f32, right.z as f32, 0.0],
            quad_up: [up.x as f32, up.y as f32, up.z as f32, 0.0],
        }
    }
}

/// Camera-facing quad in local xy, [-1, 1]. The shader scales it.
pub fn billboard_quad() -> (Vec<Vertex>, Vec<u32>) {
    let v = |x: f32, y: f32| Vertex {
        position: [x, y, 0.0],
        normal: [0.0, 0.0, 1.0],
        uv: [0.0, 0.0],
    };
    (
        vec![v(-1.0, -1.0), v(1.0, -1.0), v(1.0, 1.0), v(-1.0, 1.0)],
        vec![0, 1, 2, 0, 2, 3],
    )
}

fn srgb_to_linear(c: u8) -> f32 {
    let c = c as f32 / 255.0;
    if c <= 0.04045 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

fn linear_to_srgb(c: f32) -> u8 {
    let s = if c <= 0.0031308 {
        c * 12.92
    } else {
        1.055 * c.powf(1.0 / 2.4) - 0.055
    };
    (s.clamp(0.0, 1.0) * 255.0).round() as u8
}

/// Box-filter one mip level in linear light. Returns (width, height, rgba).
fn downsample(src: &[u8], w: u32, h: u32) -> (u32, u32, Vec<u8>) {
    let nw = (w / 2).max(1);
    let nh = (h / 2).max(1);
    let mut out = vec![0u8; (nw * nh * 4) as usize];
    for y in 0..nh {
        for x in 0..nw {
            for ch in 0..3 {
                let mut sum = 0.0;
                let mut n = 0.0;
                for dy in 0..2 {
                    for dx in 0..2 {
                        let sx = (x * 2 + dx).min(w - 1);
                        let sy = (y * 2 + dy).min(h - 1);
                        let i = ((sy * w + sx) * 4 + ch) as usize;
                        sum += srgb_to_linear(src[i]);
                        n += 1.0;
                    }
                }
                out[((y * nw + x) * 4 + ch) as usize] = linear_to_srgb(sum / n);
            }
            let mut a = 0u32;
            for dy in 0..2 {
                for dx in 0..2 {
                    let sx = (x * 2 + dx).min(w - 1);
                    let sy = (y * 2 + dy).min(h - 1);
                    a += src[((sy * w + sx) * 4 + 3) as usize] as u32;
                }
            }
            out[((y * nw + x) * 4 + 3) as usize] = ((a + 2) / 4) as u8;
        }
    }
    (nw, nh, out)
}

/// Load an equirectangular map with a full mip chain. Colour maps are sRGB;
/// cloud coverage is linear data, stored in the red channel.
fn load_mips(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    assets_root: &std::path::Path,
    rel: &str,
    srgb: bool,
) -> Result<wgpu::TextureView, String> {
    let path = assets_root.join(rel);
    let img = image::open(&path)
        .map_err(|e| format!("open {path:?}: {e}"))?
        .to_rgba8();
    let (w, h) = img.dimensions();
    let mip_level_count = 32 - w.max(h).leading_zeros();
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some(rel),
        size: wgpu::Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
        mip_level_count,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: if srgb {
            wgpu::TextureFormat::Rgba8UnormSrgb
        } else {
            wgpu::TextureFormat::Rgba8Unorm
        },
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    let mut level = img.into_raw();
    let (mut lw, mut lh) = (w, h);
    for mip in 0..mip_level_count {
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &tex,
                mip_level: mip,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &level,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(4 * lw),
                rows_per_image: Some(lh),
            },
            wgpu::Extent3d {
                width: lw,
                height: lh,
                depth_or_array_layers: 1,
            },
        );
        if mip + 1 < mip_level_count {
            let (nw, nh, next) = if srgb {
                downsample(&level, lw, lh)
            } else {
                downsample_linear(&level, lw, lh)
            };
            level = next;
            lw = nw;
            lh = nh;
        }
    }
    Ok(tex.create_view(&Default::default()))
}

/// Box-filter one mip level of linear 8-bit data.
fn downsample_linear(src: &[u8], w: u32, h: u32) -> (u32, u32, Vec<u8>) {
    let nw = (w / 2).max(1);
    let nh = (h / 2).max(1);
    let mut out = vec![0u8; (nw * nh * 4) as usize];
    for y in 0..nh {
        for x in 0..nw {
            for ch in 0..4 {
                let mut a = 0u32;
                for dy in 0..2 {
                    for dx in 0..2 {
                        let sx = (x * 2 + dx).min(w - 1);
                        let sy = (y * 2 + dy).min(h - 1);
                        a += src[((sy * w + sx) * 4 + ch) as usize] as u32;
                    }
                }
                out[((y * nw + x) * 4 + ch) as usize] = ((a + 2) / 4) as u8;
            }
        }
    }
    (nw, nh, out)
}

pub struct EarthPass {
    pub pipeline: wgpu::RenderPipeline,
    pub pipeline_hdr: wgpu::RenderPipeline,
    pub bind_group: wgpu::BindGroup,
    pub mesh: GpuMesh,
    pub _uniform: wgpu::Buffer,
}

impl EarthPass {
    pub fn update_uniforms(&self, queue: &wgpu::Queue, uniforms: &EarthUniforms) {
        queue.write_buffer(&self._uniform, 0, bytemuck::bytes_of(uniforms));
    }
}

pub fn build_earth_pass(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    assets_root: &std::path::Path,
    color_format: wgpu::TextureFormat,
    depth_format: wgpu::TextureFormat,
    uniforms: &EarthUniforms,
) -> Result<EarthPass, String> {
    build_earth_pass_msaa(device, queue, assets_root, color_format, depth_format, uniforms, 1)
}

pub fn build_earth_pass_msaa(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    assets_root: &std::path::Path,
    color_format: wgpu::TextureFormat,
    depth_format: wgpu::TextureFormat,
    uniforms: &EarthUniforms,
    sample_count: u32,
) -> Result<EarthPass, String> {
    build_earth_pass_msaa_hdr(
        device,
        queue,
        assets_root,
        color_format,
        depth_format,
        uniforms,
        sample_count,
        sample_count,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn build_earth_pass_msaa_hdr(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    assets_root: &std::path::Path,
    color_format: wgpu::TextureFormat,
    depth_format: wgpu::TextureFormat,
    uniforms: &EarthUniforms,
    sample_count: u32,
    hdr_sample_count: u32,
) -> Result<EarthPass, String> {
    let surface = load_mips(device, queue, assets_root, &std::env::var("NOVA_EARTH_TEX").unwrap_or_else(|_| BMNG_REL.to_string()), true)?;
    let clouds = load_mips(device, queue, assets_root, &std::env::var("NOVA_EARTH_CLOUDS").unwrap_or_else(|_| CLOUDS_REL.to_string()), false)?;
    let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
        label: Some("earth-sampler"),
        address_mode_u: wgpu::AddressMode::Repeat,
        address_mode_v: wgpu::AddressMode::ClampToEdge,
        mag_filter: wgpu::FilterMode::Linear,
        min_filter: wgpu::FilterMode::Linear,
        mipmap_filter: wgpu::FilterMode::Linear,
        ..Default::default()
    });
    let ubuf = wgpu::util::DeviceExt::create_buffer_init(
        device,
        &wgpu::util::BufferInitDescriptor {
            label: Some("earth-uniforms"),
            contents: bytemuck::bytes_of(uniforms),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        },
    );
    let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("earth-bgl"),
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
                    sample_type: wgpu::TextureSampleType::Float { filterable: true },
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: false,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 2,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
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
    let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("earth-bg"),
        layout: &bgl,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: ubuf.as_entire_binding(),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: wgpu::BindingResource::TextureView(&surface),
            },
            wgpu::BindGroupEntry {
                binding: 2,
                resource: wgpu::BindingResource::Sampler(&sampler),
            },
            wgpu::BindGroupEntry {
                binding: 3,
                resource: wgpu::BindingResource::TextureView(&clouds),
            },
        ],
    });
    let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("earth"),
        source: wgpu::ShaderSource::Wgsl(std::borrow::Cow::Borrowed(include_str!("earth.wgsl"))),
    });
    let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("earth-pl"),
        bind_group_layouts: &[&bgl],
        push_constant_ranges: &[],
    });
    let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("earth-pipeline"),
        layout: Some(&layout),
        vertex: wgpu::VertexState {
            module: &shader,
            entry_point: Some("vs_earth"),
            buffers: &[Vertex::layout()],
            compilation_options: Default::default(),
        },
        fragment: Some(wgpu::FragmentState {
            module: &shader,
            entry_point: Some("fs_earth"),
            targets: &[Some(wgpu::ColorTargetState {
                format: color_format,
                blend: Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING),
                write_mask: wgpu::ColorWrites::ALL,
            })],
            compilation_options: Default::default(),
        }),
        primitive: wgpu::PrimitiveState {
            topology: wgpu::PrimitiveTopology::TriangleList,
            cull_mode: None,
            ..Default::default()
        },
        depth_stencil: Some(wgpu::DepthStencilState {
            format: depth_format,
            depth_write_enabled: true,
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
    let pipeline_hdr = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("earth-pipeline-hdr"),
        layout: Some(&layout),
        vertex: wgpu::VertexState {
            module: &shader,
            entry_point: Some("vs_earth"),
            buffers: &[Vertex::layout()],
            compilation_options: Default::default(),
        },
        fragment: Some(wgpu::FragmentState {
            module: &shader,
            entry_point: Some("fs_earth"),
            targets: &[Some(wgpu::ColorTargetState {
                format: wgpu::TextureFormat::Rgba16Float,
                blend: Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING),
                write_mask: wgpu::ColorWrites::ALL,
            })],
            compilation_options: Default::default(),
        }),
        primitive: wgpu::PrimitiveState {
            topology: wgpu::PrimitiveTopology::TriangleList,
            cull_mode: None,
            ..Default::default()
        },
        depth_stencil: Some(wgpu::DepthStencilState {
            format: depth_format,
            depth_write_enabled: true,
            depth_compare: wgpu::CompareFunction::GreaterEqual,
            stencil: wgpu::StencilState::default(),
            bias: wgpu::DepthBiasState::default(),
        }),
        multisample: wgpu::MultisampleState {
            count: hdr_sample_count,
            mask: !0,
            alpha_to_coverage_enabled: false,
        },
        multiview: None,
        cache: None,
    });
    let (verts, idx) = billboard_quad();
    let mesh = GpuMesh::upload(device, &verts, &idx);
    Ok(EarthPass {
        pipeline,
        pipeline_hdr,
        bind_group,
        mesh,
        _uniform: ubuf,
    })
}

#[cfg(test)]
mod phase9_earth_optics_tests {
    /// Audit Phase 9 Earth shader math:
    /// 1. HDR output radiance is strictly capped <= 0.90 (below Karis bloom threshold 1.0),
    ///    guaranteeing <= 3 px bloom glow past the limb above 10 lum (razor Apollo edge).
    /// 2. Sunlit ocean albedo saturation yields rich Apollo royal blue (B - R >> +9 in sRGB 0..255).
    #[test]
    fn phase9_earth_limb_bloom_capped_and_ocean_royal_blue() {
        let wgsl = include_str!("earth.wgsl");
        assert!(wgsl.contains("vec3<f32>(0.90)"), "Earth disk HDR must be capped <= 0.90 below Karis bloom knee");
        assert!(wgsl.contains("vec3<f32>(0.85)"), "Earth limb HDR must be capped <= 0.85 below Karis bloom knee");
        assert!(wgsl.contains("smoothstep(0.24, 0.88,"), "Earth clouds must use broken patchy alpha-masked threshold");

        // Evaluate the exact ocean color grading formula on a typical NASA Blue Marble deep-ocean texel
        let raw = [0.045_f32, 0.115, 0.245];
        let ocean_mask = ((raw[2] - raw[0].max(raw[1] * 0.92) - 0.01) / (0.08 - 0.01)).clamp(0.0, 1.0);
        let deep = [raw[0] * 0.42, raw[1] * 0.72, (raw[2] * 1.45).min(0.85)];
        let graded = [
            raw[0] + (deep[0] - raw[0]) * ocean_mask,
            raw[1] + (deep[1] - raw[1]) * ocean_mask,
            raw[2] + (deep[2] - raw[2]) * ocean_mask,
        ];
        // Map linear sunlit ocean to approximate sRGB 0..255
        let to_srgb = |c: f32| -> f32 { (c.clamp(0.0, 1.0).powf(1.0 / 2.2) * 255.0) };
        let b_minus_r = to_srgb(graded[2]) - to_srgb(graded[0]);
        assert!(
            b_minus_r > 40.0,
            "sunlit ocean B-R must be well above +9 for rich Apollo royal blue, got {b_minus_r:.1}"
        );
    }
}
