//! Visible 0.53-degree HDR solar disc aligned to ephemeris `sun_dir_world`.
//!
//! Drawn at reversed-Z depth 0.0 after opaque Moon & spacecraft with `CompareFunction::GreaterEqual`
//! and `depth_write_enabled: false`, so the lunar limb and Nova-C hull occlude the Sun per pixel.

use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec3};
use wgpu::util::DeviceExt;

use crate::mesh::{GpuMesh, Vertex};

/// True solar angular half-radius at 1 AU (~0.266 deg -> 0.532 deg diameter).
pub const SOLAR_DISC_HALF_ANGLE_RAD: f32 = 0.004_642;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct SunUniforms {
    pub view_proj: [[f32; 4]; 4],
    pub sun_dir_half: [f32; 4],
    pub quad_right: [f32; 4],
    pub quad_up: [f32; 4],
}

pub struct SunRenderer {
    pub pipeline: wgpu::RenderPipeline,
    pub bind_group: wgpu::BindGroup,
    pub mesh: GpuMesh,
    uniform: wgpu::Buffer,
}

fn unit_quad() -> (Vec<Vertex>, Vec<u32>) {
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

impl SunRenderer {
    pub fn new(
        device: &wgpu::Device,
        color_format: wgpu::TextureFormat,
        depth_format: wgpu::TextureFormat,
        sample_count: u32,
    ) -> Self {
        let uniforms = SunUniforms {
            view_proj: Mat4::IDENTITY.to_cols_array_2d(),
            sun_dir_half: [1.0, 0.0, 0.0, SOLAR_DISC_HALF_ANGLE_RAD],
            quad_right: [0.0, 0.0, 1.0, SOLAR_DISC_HALF_ANGLE_RAD * 4.8],
            quad_up: [0.0, 1.0, 0.0, 1.0],
        };
        let uniform = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("sun-uniforms"),
            contents: bytemuck::bytes_of(&uniforms),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });
        let (verts, idx) = unit_quad();
        let mesh = GpuMesh::upload(device, &verts, &idx);

        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("sun-bgl"),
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
            label: Some("sun-bg"),
            layout: &bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: uniform.as_entire_binding(),
            }],
        });
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("sun-shader"),
            source: wgpu::ShaderSource::Wgsl(std::borrow::Cow::Borrowed(include_str!("sun.wgsl"))),
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("sun-pl"),
            bind_group_layouts: &[&bgl],
            push_constant_ranges: &[],
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("sun-pipeline"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_sun"),
                buffers: &[Vertex::layout()],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_sun"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: color_format,
                    blend: Some(wgpu::BlendState {
                        color: wgpu::BlendComponent {
                            src_factor: wgpu::BlendFactor::One,
                            dst_factor: wgpu::BlendFactor::One,
                            operation: wgpu::BlendOperation::Add,
                        },
                        alpha: wgpu::BlendComponent {
                            src_factor: wgpu::BlendFactor::Zero,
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

        Self {
            pipeline,
            bind_group,
            mesh,
            uniform,
        }
    }

    pub fn update(&self, queue: &wgpu::Queue, view_proj: Mat4, sun_dir_world: Vec3, gain: f32) {
        let s = sun_dir_world.normalize_or_zero();
        let ref_up = if s.y.abs() < 0.92 { Vec3::Y } else { Vec3::X };
        let right = s.cross(ref_up).normalize();
        let up = right.cross(s).normalize();
        let u = SunUniforms {
            view_proj: view_proj.to_cols_array_2d(),
            sun_dir_half: [s.x, s.y, s.z, SOLAR_DISC_HALF_ANGLE_RAD],
            quad_right: [right.x, right.y, right.z, SOLAR_DISC_HALF_ANGLE_RAD * 4.8],
            quad_up: [up.x, up.y, up.z, gain.max(0.0)],
        };
        queue.write_buffer(&self.uniform, 0, bytemuck::bytes_of(&u));
    }
}
