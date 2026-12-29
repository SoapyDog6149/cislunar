//! Real starfield from the Yale Bright Star Catalogue (BSC5).
//!
//! Catalog positions are J2000 equatorial. At draw time they are rotated into
//! the Moon body-fixed render frame with the same IAU lunar orientation
//! (libration included) that Earth and Sun use. Intensity is Pogson flux from
//! V magnitude. No bloom. Point sources only (no Milky Way continuum).

use std::io::{BufRead, BufReader};
use std::path::Path;

use bytemuck::{Pod, Zeroable};
use flate2::read::GzDecoder;
use glam::Mat4;
use sim::ephemeris::{icrs_unit, moon_fixed_dir, moon_iau_inertial_to_body};
use wgpu::util::DeviceExt;

use crate::mesh::{GpuMesh, Vertex};

/// Relative path under `assets/`.
pub const BSC5_REL: &str = "stars/bsc5.dat.gz";

/// Soft magnitude cutoff. Fainter BSC stars are kept in the file but skipped
/// here so the sky stays sparse like the gold stills (not a glitter field).
pub const MAX_VMAG: f32 = 6.5;

/// Display gain on Pogson flux relative to V = 0. Tuned so bright stars read
/// as restrained points on a black sky (gold full-disk / earth crescent stills),
/// not washed discs. Independent of surface exposure.
pub const STAR_FLUX_GAIN: f32 = 3.2;

#[derive(Clone, Debug)]
pub struct CatalogStar {
    pub ra_rad: f64,
    pub dec_rad: f64,
    pub vmag: f32,
    /// B−V colour index when present; 0.65 (solar-ish) if blank.
    pub bv: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct StarInstance {
    /// Unit direction in Moon-fixed render frame.
    pub dir: [f32; 3],
    pub vmag: f32,
    pub rgb: [f32; 3],
    pub _pad: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct StarUniforms {
    pub view_proj: [[f32; 4]; 4],
    /// xy = viewport size in pixels; z = flux gain; w = unused.
    pub params: [f32; 4],
}

impl StarInstance {
    pub fn layout() -> wgpu::VertexBufferLayout<'static> {
        wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<StarInstance>() as wgpu::BufferAddress,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &[
                wgpu::VertexAttribute {
                    offset: 0,
                    shader_location: 3,
                    format: wgpu::VertexFormat::Float32x3,
                },
                wgpu::VertexAttribute {
                    offset: 12,
                    shader_location: 4,
                    format: wgpu::VertexFormat::Float32,
                },
                wgpu::VertexAttribute {
                    offset: 16,
                    shader_location: 5,
                    format: wgpu::VertexFormat::Float32x3,
                },
            ],
        }
    }
}

/// Load BSC5 (gzip fixed-width). Skips blank / non-stellar rows and V > MAX_VMAG.
pub fn load_bsc5(path: &Path) -> Result<Vec<CatalogStar>, String> {
    let file = std::fs::File::open(path).map_err(|e| format!("open {path:?}: {e}"))?;
    let dec = GzDecoder::new(file);
    let reader = BufReader::new(dec);
    let mut out = Vec::with_capacity(9000);
    for line in reader.lines() {
        let line = line.map_err(|e| format!("read {path:?}: {e}"))?;
        let bytes = line.as_bytes();
        if bytes.len() < 107 {
            continue;
        }
        let field = |a: usize, b: usize| -> &str {
            bytes
                .get(a..b)
                .and_then(|sl| std::str::from_utf8(sl).ok())
                .unwrap_or("")
                .trim()
        };
        let rah = field(75, 77);
        let ram = field(77, 79);
        let ras = field(79, 83);
        let des = bytes.get(83).copied().unwrap_or(b' ') as char;
        let ded = field(84, 86);
        let dem = field(86, 88);
        let desec = field(88, 90);
        let vmag_s = field(102, 107);
        if rah.is_empty() || ded.is_empty() || vmag_s.is_empty() {
            continue;
        }
        let ra_h: f64 = rah.parse().map_err(|e| format!("ra h: {e}"))?;
        let ra_m: f64 = ram.parse().unwrap_or(0.0);
        let ra_s: f64 = ras.parse().unwrap_or(0.0);
        let dec_d: f64 = ded.parse().map_err(|e| format!("dec d: {e}"))?;
        let dec_m: f64 = dem.parse().unwrap_or(0.0);
        let dec_s: f64 = desec.parse().unwrap_or(0.0);
        let vmag: f32 = vmag_s.parse().map_err(|e| format!("vmag: {e}"))?;
        if vmag > MAX_VMAG {
            continue;
        }
        let ra_deg = (ra_h + ra_m / 60.0 + ra_s / 3600.0) * 15.0;
        let sign = if des == '-' { -1.0 } else { 1.0 };
        let dec_deg = sign * (dec_d + dec_m / 60.0 + dec_s / 3600.0);
        let bv: f32 = line
            .get(109..114)
            .map(|s| s.trim())
            .filter(|s| !s.is_empty())
            .and_then(|s| s.parse().ok())
            .unwrap_or(0.65);
        out.push(CatalogStar {
            ra_rad: ra_deg.to_radians(),
            dec_rad: dec_deg.to_radians(),
            vmag,
            bv,
        });
    }
    if out.is_empty() {
        return Err(format!("no stars parsed from {path:?}"));
    }
    Ok(out)
}

/// Approximate blackbody tint from B−V (unitless RGB, later scaled by flux).
fn rgb_from_bv(bv: f32) -> [f32; 3] {
    // Piecewise fit used by several planetarium codes; restrained, not neon.
    let t = bv.clamp(-0.4, 2.0);
    let (r, g, b) = if t < 0.0 {
        (0.75 + 0.25 * (t + 0.4) / 0.4, 0.85 + 0.10 * (t + 0.4) / 0.4, 1.0)
    } else if t < 0.8 {
        let u = t / 0.8;
        (0.95 + 0.05 * u, 0.95, 1.0 - 0.35 * u)
    } else {
        let u = ((t - 0.8) / 1.2).clamp(0.0, 1.0);
        (1.0, 0.95 - 0.35 * u, 0.65 - 0.45 * u)
    };
    [r, g, b]
}

/// Build GPU instances for one simulated JD.
pub fn instances_at_jd(catalog: &[CatalogStar], jd_utc: f64) -> Vec<StarInstance> {
    let rot = moon_iau_inertial_to_body(jd_utc);
    let mut out = Vec::with_capacity(catalog.len());
    for s in catalog {
        let dir = moon_fixed_dir(&rot, icrs_unit(s.ra_rad, s.dec_rad));
        out.push(StarInstance {
            dir: [dir[0] as f32, dir[1] as f32, dir[2] as f32],
            vmag: s.vmag,
            rgb: rgb_from_bv(s.bv),
            _pad: 0.0,
        });
    }
    out
}

fn unit_quad() -> (Vec<Vertex>, Vec<u32>) {
    // Corner offsets in clip-facing billboard space; UV used as signed disc coords.
    let v = |x: f32, y: f32| Vertex {
        position: [x, y, 0.0],
        normal: [0.0, 0.0, 1.0],
        uv: [x, y],
    };
    (
        vec![v(-1.0, -1.0), v(1.0, -1.0), v(1.0, 1.0), v(-1.0, 1.0)],
        vec![0, 1, 2, 0, 2, 3],
    )
}

pub struct StarPass {
    pub pipeline: wgpu::RenderPipeline,
    pub bind_group: wgpu::BindGroup,
    pub mesh: GpuMesh,
    pub instance_buffer: wgpu::Buffer,
    pub instance_count: u32,
    pub _uniform: wgpu::Buffer,
}

pub fn build_star_pass(
    device: &wgpu::Device,
    color_format: wgpu::TextureFormat,
    depth_format: wgpu::TextureFormat,
    view_proj: Mat4,
    viewport: [f32; 2],
    instances: &[StarInstance],
) -> StarPass {
    build_star_pass_scaled(device, color_format, depth_format, view_proj, viewport, instances, 1.0)
}

pub fn build_star_pass_scaled(
    device: &wgpu::Device,
    color_format: wgpu::TextureFormat,
    depth_format: wgpu::TextureFormat,
    view_proj: Mat4,
    viewport: [f32; 2],
    instances: &[StarInstance],
    flux_gain_scale: f32,
) -> StarPass {
    build_star_pass_scaled_msaa(device, color_format, depth_format, view_proj, viewport, instances, flux_gain_scale, 1)
}

#[allow(clippy::too_many_arguments)]
pub fn build_star_pass_scaled_msaa(
    device: &wgpu::Device,
    color_format: wgpu::TextureFormat,
    depth_format: wgpu::TextureFormat,
    view_proj: Mat4,
    viewport: [f32; 2],
    instances: &[StarInstance],
    flux_gain_scale: f32,
    sample_count: u32,
) -> StarPass {
    let uniforms = StarUniforms {
        view_proj: view_proj.to_cols_array_2d(),
        params: [viewport[0], viewport[1], STAR_FLUX_GAIN * flux_gain_scale.max(0.0), 0.0],
    };
    let ubuf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("star-uniforms"),
        contents: bytemuck::bytes_of(&uniforms),
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
    });
    let instance_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("star-instances"),
        contents: bytemuck::cast_slice(instances),
        usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
    });
    let (verts, idx) = unit_quad();
    let mesh = GpuMesh::upload(device, &verts, &idx);

    let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("star-bgl"),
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
    let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("star-bg"),
        layout: &bgl,
        entries: &[wgpu::BindGroupEntry {
            binding: 0,
            resource: ubuf.as_entire_binding(),
        }],
    });
    let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("stars"),
        source: wgpu::ShaderSource::Wgsl(std::borrow::Cow::Borrowed(include_str!("stars.wgsl"))),
    });
    let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("star-pl"),
        bind_group_layouts: &[&bgl],
        push_constant_ranges: &[],
    });
    let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("star-pipeline"),
        layout: Some(&layout),
        vertex: wgpu::VertexState {
            module: &shader,
            entry_point: Some("vs_star"),
            buffers: &[Vertex::layout(), StarInstance::layout()],
            compilation_options: Default::default(),
        },
        fragment: Some(wgpu::FragmentState {
            module: &shader,
            entry_point: Some("fs_star"),
            targets: &[Some(wgpu::ColorTargetState {
                format: color_format,
                // Additive on black sky; opaque bodies drawn later overwrite.
                blend: Some(wgpu::BlendState {
                    color: wgpu::BlendComponent {
                        src_factor: wgpu::BlendFactor::One,
                        dst_factor: wgpu::BlendFactor::One,
                        operation: wgpu::BlendOperation::Add,
                    },
                    alpha: wgpu::BlendComponent {
                        src_factor: wgpu::BlendFactor::One,
                        dst_factor: wgpu::BlendFactor::One,
                        operation: wgpu::BlendOperation::Add,
                    },
                }),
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
            // Write far depth so later GreaterEqual geometry (Moon, Earth, lander)
            // occludes stars. Stars themselves sit at infinity (reversed-Z ≈ 0).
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

    StarPass {
        pipeline,
        bind_group,
        mesh,
        instance_buffer,
        instance_count: instances.len() as u32,
        _uniform: ubuf,
    }
}


/// Persistent starfield renderer (compiles `stars.wgsl` and uploads the star instances once).
pub struct StarRenderer {
    pub pipeline: wgpu::RenderPipeline,
    pub pipeline_hdr: wgpu::RenderPipeline,
    pub bind_group: wgpu::BindGroup,
    pub mesh: GpuMesh,
    pub instance_buffer: wgpu::Buffer,
    pub instance_count: u32,
    uniform: wgpu::Buffer,
}

impl StarRenderer {
    pub fn new(
        device: &wgpu::Device,
        color_format: wgpu::TextureFormat,
        depth_format: wgpu::TextureFormat,
        instances: &[StarInstance],
    ) -> Self {
        Self::new_msaa(device, color_format, depth_format, instances, 1)
    }

    pub fn new_msaa(
        device: &wgpu::Device,
        color_format: wgpu::TextureFormat,
        depth_format: wgpu::TextureFormat,
        instances: &[StarInstance],
        sample_count: u32,
    ) -> Self {
        Self::new_msaa_hdr(device, color_format, depth_format, instances, sample_count, sample_count)
    }

    pub fn new_msaa_hdr(
        device: &wgpu::Device,
        color_format: wgpu::TextureFormat,
        depth_format: wgpu::TextureFormat,
        instances: &[StarInstance],
        sample_count: u32,
        hdr_sample_count: u32,
    ) -> Self {
        let pass = build_star_pass_scaled_msaa(
            device,
            color_format,
            depth_format,
            Mat4::IDENTITY,
            [1280.0, 720.0],
            instances,
            1.0,
            sample_count,
        );
        let pass_hdr = build_star_pass_scaled_msaa(
            device,
            wgpu::TextureFormat::Rgba16Float,
            depth_format,
            Mat4::IDENTITY,
            [1280.0, 720.0],
            &[],
            1.0,
            hdr_sample_count,
        );
        Self {
            pipeline: pass.pipeline,
            pipeline_hdr: pass_hdr.pipeline,
            bind_group: pass.bind_group,
            mesh: pass.mesh,
            instance_buffer: pass.instance_buffer,
            instance_count: pass.instance_count,
            uniform: pass._uniform,
        }
    }

    pub fn update_instances(&mut self, queue: &wgpu::Queue, instances: &[StarInstance]) {
        let count = (instances.len() as u32).min(self.instance_count);
        if count > 0 {
            queue.write_buffer(
                &self.instance_buffer,
                0,
                bytemuck::cast_slice(&instances[..count as usize]),
            );
        }
    }

    pub fn update_uniforms(
        &self,
        queue: &wgpu::Queue,
        view_proj: Mat4,
        viewport: [f32; 2],
        flux_gain_scale: f32,
    ) {
        let uniforms = StarUniforms {
            view_proj: view_proj.to_cols_array_2d(),
            params: [viewport[0], viewport[1], STAR_FLUX_GAIN * flux_gain_scale.max(0.0), 0.0],
        };
        queue.write_buffer(&self.uniform, 0, bytemuck::bytes_of(&uniforms));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim::ephemeris::DEFAULT_EPOCH_JD_UTC;

    fn catalog_path() -> std::path::PathBuf {
        std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets/stars/bsc5.dat.gz")
    }

    #[test]
    fn loads_bsc5_bright_stars() {
        let path = catalog_path();
        if !path.is_file() {
            eprintln!("skip: missing {path:?}");
            return;
        }
        let stars = load_bsc5(&path).expect("load");
        assert!(stars.len() > 4000, "got {}", stars.len());
        assert!(stars.iter().all(|s| s.vmag <= MAX_VMAG));
        // Sirius ≈ HR 2491, V ≈ -1.46
        let bright = stars.iter().map(|s| s.vmag).fold(f32::INFINITY, f32::min);
        assert!(bright < -1.0, "brightest={bright}");
    }

    #[test]
    fn instances_change_with_time() {
        let path = catalog_path();
        if !path.is_file() {
            eprintln!("skip: missing {path:?}");
            return;
        }
        let stars = load_bsc5(&path).expect("load");
        let sample: Vec<_> = stars.iter().take(200).cloned().collect();
        let a = instances_at_jd(&sample, DEFAULT_EPOCH_JD_UTC);
        let b = instances_at_jd(&sample, DEFAULT_EPOCH_JD_UTC + 7.0);
        let mut moved = 0;
        for (i, j) in a.iter().zip(b.iter()) {
            let d0 = (i.dir[0] - j.dir[0]).abs()
                + (i.dir[1] - j.dir[1]).abs()
                + (i.dir[2] - j.dir[2]).abs();
            if d0 > 0.02 {
                moved += 1;
            }
        }
        assert!(moved > 50, "moved={moved}");
    }
}
