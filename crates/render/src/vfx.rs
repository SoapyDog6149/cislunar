//! Step 9: Physics-driven touchdown VFX (GPU-particle lunar dust/ejecta sheet < 30 m AGL),
//! unified surface EV auto-exposure policy, starfield auto-exposure dimming, and single-pass
//! edge-aware post-process anti-aliasing (zero bloom, black sky preserved).

use bytemuck::{Pod, Zeroable};
use glam::{DVec3, Mat4, Vec3};
use wgpu::util::DeviceExt;

use crate::mesh::{GpuMesh, Vertex};

/// Unified surface EV / restrained auto-exposure policy for close lunar views.
/// Scales smoothly with solar elevation so pad (~24.4 deg), pad_crosslit (15 deg),
/// boulder_field (13 deg), and descent_vfx share one physical exposure law without
/// clipping sunlit white hull panels or logos.
pub fn unified_surface_exposure(sun_elev_rad: f32) -> f32 {
    let ref_sin = 24.4_f32.to_radians().sin(); // ~0.4131
    let s = sun_elev_rad.sin().clamp(0.14, 0.90);
    (2.60 * (ref_sin / s).powf(0.42)).clamp(2.25, 3.25)
}

/// Auto-exposure starfield brightness multiplier.
/// Bright sunlit lunar regolith naturally dims stars out of the sky above the horizon
/// (matching Apollo/IM-3 daylight exposure), unless the user enables the nav readability
/// override (NOVA_STARS_NAV=1) or the camera is in orbital/non-surface mode.
pub fn star_auto_exposure_gain(sun_elev_rad: f32, is_surface_view: bool, nav_override: bool) -> f32 {
    if nav_override || !is_surface_view {
        return 1.0;
    }
    // Smoothly dim stars as soon as the lunar surface is sunlit (> ~1 deg sun elevation).
    let day = ((sun_elev_rad - 0.015) / 0.08).clamp(0.0, 1.0);
    let smooth = day * day * (3.0 - 2.0 * day);
    1.0 - 0.985 * smooth
}

/// Texel-snapped orthographic light matrix in camera-relative space (standard Z, near=0, far=1).
/// Snapping the light-space frustum origin to exact shadow-texel increments eliminates shadow
/// shimmer during descent and camera motion.
pub fn sun_ortho_light_matrix_snapped(
    sun_dir: Vec3,
    center_cam: Vec3,
    half_extent_m: f32,
    depth_slack_m: f32,
    shadow_res: u32,
) -> Mat4 {
    let forward = (-sun_dir).normalize();
    let up = if forward.y.abs() > 0.9 {
        Vec3::X
    } else {
        Vec3::Y
    };
    let depth_center = half_extent_m * 1.5;
    let slack = depth_slack_m.max(20.0);
    // Snap center_cam in a fixed light-space basis so sub-texel camera/lander shifts
    // keep the shadow texel grid locked in world space (zero shadow shimmer).
    let base_view = Mat4::look_at_rh(-forward, Vec3::ZERO, up);
    let c_ls = base_view.transform_point3(center_cam);
    let res = shadow_res.max(1) as f32;
    let texel_size = (2.0 * half_extent_m) / res;
    let snapped_ls = Vec3::new(
        (c_ls.x / texel_size).round() * texel_size,
        (c_ls.y / texel_size).round() * texel_size,
        c_ls.z,
    );
    let snapped_center = base_view.inverse().transform_point3(snapped_ls);
    let eye = snapped_center - forward * depth_center;
    let view = Mat4::look_at_rh(eye, snapped_center, up);

    let h = half_extent_m;
    let near = (depth_center - slack).max(0.25);
    let far = depth_center + slack;
    let proj = Mat4::orthographic_rh(-h, h, -h, h, near, far);
    proj * view
}

/// Physics inputs driving the visual-only (< 30 m AGL) lunar dust / ejecta sheet.
#[derive(Clone, Copy, Debug)]
pub struct DustSheetInputs {
    pub hat_m: f32,
    pub throttle: f32,
    pub ground_origin_cam: Vec3,
    pub east: Vec3,
    pub north: Vec3,
    pub up: Vec3,
    pub sun_dir: Vec3,
    pub exposure: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct DustInstance {
    /// Camera-relative center of dust sheet billboard + radius (m).
    pub pos_radius: [f32; 4],
    /// Outward radial streak direction (unit) + stretch aspect ratio.
    pub dir_aspect: [f32; 4],
    /// x = opacity, y = sunlit brightness weight, z = radial_t [0..1], w = unused.
    pub params: [f32; 4],
}

impl DustInstance {
    pub fn layout() -> wgpu::VertexBufferLayout<'static> {
        wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<Self>() as u64,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &[
                wgpu::VertexAttribute {
                    offset: 0,
                    shader_location: 3,
                    format: wgpu::VertexFormat::Float32x4,
                },
                wgpu::VertexAttribute {
                    offset: 16,
                    shader_location: 4,
                    format: wgpu::VertexFormat::Float32x4,
                },
                wgpu::VertexAttribute {
                    offset: 32,
                    shader_location: 5,
                    format: wgpu::VertexFormat::Float32x4,
                },
            ],
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct DustUniforms {
    view_proj: [[f32; 4]; 4],
    sun_dir: [f32; 4],
    cam_up: [f32; 4],
    /// x = exposure, y = ambient, z = intensity, w = unused.
    params: [f32; 4],
}

fn hash_u32(mut x: u32) -> f32 {
    x ^= x >> 16;
    x = x.wrapping_mul(0x7feb_352d);
    x ^= x >> 15;
    x = x.wrapping_mul(0x846c_a68b);
    x ^= x >> 16;
    (x & 0x00ff_ffff) as f32 / 16_777_216.0
}

/// Generate deterministic radial lunar dust-sheet particles when HAT < 30 m and throttle > 0.02.
/// Visual-only, non-coupled to terrain/physics.
pub fn build_dust_sheet_instances(inp: &DustSheetInputs) -> Vec<DustInstance> {
    if inp.hat_m >= 30.0 || inp.hat_m < 0.0 || inp.throttle <= 0.02 {
        return Vec::new();
    }
    let alt_factor = (1.0 - inp.hat_m / 30.0).clamp(0.0, 1.0).powf(0.75);
    let drive = (inp.throttle.clamp(0.0, 1.0) * alt_factor).clamp(0.0, 1.0);
    if drive <= 0.01 {
        return Vec::new();
    }

    let count: u32 = 520;
    let max_r = 12.0 + 18.0 * drive;
    let mut out = Vec::with_capacity(count as usize);
    for i in 0..count {
        let u0 = hash_u32(i * 4 + 11);
        let u1 = hash_u32(i * 4 + 23);
        let u2 = hash_u32(i * 4 + 37);
        let u3 = hash_u32(i * 4 + 53);

        let ang = u0 * std::f32::consts::TAU;
        // Denser near the impingement annulus (r = 1.2..14 m), streaming out to max_r.
        let r_t = u1.powf(1.35);
        let r_m = 0.9 + r_t * max_r;
        let radial = (inp.east * ang.cos() + inp.north * ang.sin()).normalize();

        // Low-angle supersonic vacuum ejecta sheet hugging the lunar surface (3-10 deg loft).
        let h_m = 0.08 + r_m * (0.04 + 0.085 * u2) * (0.55 + 0.45 * drive);
        let pos = inp.ground_origin_cam + radial * r_m + inp.up * h_m;

        // Larger, softer wisps further out; tighter bright streaks near the impingement ring.
        let radius = (0.35 + 1.45 * r_t) * (0.75 + 0.55 * u3);
        let aspect = 2.0 + 2.4 * (1.0 - r_t * 0.45);
        let radial_fade = (1.0 - r_t).powf(1.35) * (r_m / 2.2).clamp(0.25, 1.0);
        let opacity = (0.14 + 0.22 * u2) * radial_fade * drive;

        // Forward/side scattering phase for fine lunar dust grains.
        let sun_dot = radial.dot(inp.sun_dir);
        let scatter = 0.65 + 0.35 * (0.5 + 0.5 * sun_dot);

        out.push(DustInstance {
            pos_radius: [pos.x, pos.y, pos.z, radius],
            dir_aspect: [radial.x, radial.y, radial.z, aspect],
            params: [opacity, scatter, r_t, 0.0],
        });
    }
    out
}

pub struct DustSheetPass {
    pub pipeline: wgpu::RenderPipeline,
    pub bind_group: wgpu::BindGroup,
    pub mesh: GpuMesh,
    pub instance_buffer: wgpu::Buffer,
    pub instance_count: u32,
}

fn unit_billboard_quad() -> (Vec<Vertex>, Vec<u32>) {
    let verts = vec![
        Vertex { position: [-1.0, -1.0, 0.0], normal: [0.0, 0.0, 1.0], uv: [-1.0, -1.0] },
        Vertex { position: [ 1.0, -1.0, 0.0], normal: [0.0, 0.0, 1.0], uv: [ 1.0, -1.0] },
        Vertex { position: [ 1.0,  1.0, 0.0], normal: [0.0, 0.0, 1.0], uv: [ 1.0,  1.0] },
        Vertex { position: [-1.0,  1.0, 0.0], normal: [0.0, 0.0, 1.0], uv: [-1.0,  1.0] },
    ];
    let idx = vec![0, 1, 2, 0, 2, 3];
    (verts, idx)
}

pub fn build_dust_sheet_pass(
    device: &wgpu::Device,
    color_format: wgpu::TextureFormat,
    depth_format: wgpu::TextureFormat,
    view_proj: Mat4,
    cam_up: Vec3,
    ambient: f32,
    inp: &DustSheetInputs,
) -> Option<DustSheetPass> {
    let instances = build_dust_sheet_instances(inp);
    if instances.is_empty() {
        return None;
    }

    let u = DustUniforms {
        view_proj: view_proj.to_cols_array_2d(),
        sun_dir: [inp.sun_dir.x, inp.sun_dir.y, inp.sun_dir.z, 0.0],
        cam_up: [cam_up.x, cam_up.y, cam_up.z, 0.0],
        params: [inp.exposure, ambient, 1.0, 0.0],
    };
    let ubuf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("dust-sheet-uniforms"),
        contents: bytemuck::bytes_of(&u),
        usage: wgpu::BufferUsages::UNIFORM,
    });
    let instance_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("dust-sheet-instances"),
        contents: bytemuck::cast_slice(&instances),
        usage: wgpu::BufferUsages::VERTEX,
    });
    let (verts, idx) = unit_billboard_quad();
    let mesh = GpuMesh::upload(device, &verts, &idx);

    let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("dust-sheet-bgl"),
        entries: &[wgpu::BindGroupLayoutEntry {
            binding: 0,
            visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Uniform,
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        }],
    });
    let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("dust-sheet-bg"),
        layout: &bgl,
        entries: &[wgpu::BindGroupEntry {
            binding: 0,
            resource: ubuf.as_entire_binding(),
        }],
    });
    let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("dust-sheet-shader"),
        source: wgpu::ShaderSource::Wgsl(std::borrow::Cow::Borrowed(DUST_SHEET_WGSL)),
    });
    let pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("dust-sheet-pl"),
        bind_group_layouts: &[&bgl],
        push_constant_ranges: &[],
    });
    let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("dust-sheet-pipeline"),
        layout: Some(&pl),
        vertex: wgpu::VertexState {
            module: &shader,
            entry_point: Some("vs_dust"),
            buffers: &[Vertex::layout(), DustInstance::layout()],
            compilation_options: Default::default(),
        },
        fragment: Some(wgpu::FragmentState {
            module: &shader,
            entry_point: Some("fs_dust"),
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
            ..Default::default()
        },
        depth_stencil: Some(wgpu::DepthStencilState {
            format: depth_format,
            depth_write_enabled: false,
            depth_compare: wgpu::CompareFunction::GreaterEqual, // reversed-Z
            stencil: wgpu::StencilState::default(),
            bias: wgpu::DepthBiasState::default(),
        }),
        multisample: wgpu::MultisampleState::default(),
        multiview: None,
        cache: None,
    });

    Some(DustSheetPass {
        pipeline,
        bind_group,
        mesh,
        instance_buffer,
        instance_count: instances.len() as u32,
    })
}

const DUST_SHEET_WGSL: &str = r#"
struct DustUniforms {
    view_proj: mat4x4<f32>,
    sun_dir: vec4<f32>,
    cam_up: vec4<f32>,
    params: vec4<f32>, // x=exposure, y=ambient, z=intensity
};

@group(0) @binding(0) var<uniform> u: DustUniforms;

struct VsIn {
    @location(0) corner: vec3<f32>,
    @location(1) _n: vec3<f32>,
    @location(2) uv: vec2<f32>,
    @location(3) pos_radius: vec4<f32>,
    @location(4) dir_aspect: vec4<f32>,
    @location(5) params: vec4<f32>,
};

struct VsOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) color_alpha: vec4<f32>,
};

fn tonemap_filmic_dust(x: vec3<f32>) -> vec3<f32> {
    let a = 2.51;
    let b = 0.03;
    let c = 2.43;
    let d = 0.59;
    let e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), vec3<f32>(0.0), vec3<f32>(1.0));
}

@vertex
fn vs_dust(in: VsIn) -> VsOut {
    let center = in.pos_radius.xyz;
    let radius = in.pos_radius.w;
    let radial = normalize(in.dir_aspect.xyz);
    let aspect = in.dir_aspect.w;

    // Orient billboard elongated along the outward radial ejecta streak and slightly lofted vertically.
    let to_cam = normalize(-center);
    var side = cross(radial, to_cam);
    if (dot(side, side) < 1e-6) {
        side = normalize(cross(radial, u.cam_up.xyz));
    } else {
        side = normalize(side);
    }
    let world_p = center + radial * (in.corner.x * radius * aspect) + side * (in.corner.y * radius * 0.42);

    // Sunlit dusty regolith ejecta luminance (calibrated to match mare regolith under exposure).
    let sun_elev = max(dot(normalize(u.cam_up.xyz), normalize(u.sun_dir.xyz)), 0.08);
    let scatter = in.params.y;
    let base_regolith = vec3<f32>(0.135, 0.132, 0.128);
    let hdr = base_regolith * (u.params.y + (1.0 - u.params.y) * (0.45 + 0.95 * sun_elev) * scatter) * 1.65;
    let col = select(tonemap_filmic_dust(hdr * u.params.x), hdr * (-u.params.x), u.params.x < 0.0);

    var out: VsOut;
    out.clip = u.view_proj * vec4<f32>(world_p, 1.0);
    out.uv = in.uv;
    out.color_alpha = vec4<f32>(col, in.params.x * u.params.z);
    return out;
}

@fragment
fn fs_dust(in: VsOut) -> @location(0) vec4<f32> {
    let r2 = dot(in.uv, in.uv);
    if (r2 >= 1.0) {
        discard;
    }
    // Soft streaky Gaussian falloff (higher density along radial core, feathery edges).
    let fall = exp(-2.8 * r2) * (1.0 - r2);
    let a = clamp(in.color_alpha.a * fall, 0.0, 0.75);
    return vec4<f32>(in.color_alpha.rgb, a);
}
"#;

/// Single-pass edge-aware morphological anti-aliasing pass (FXAA-3.11-style quality).
/// Eliminates stair-stepping on thin upper struts/antennas without blurring logos or lifting black sky.
pub struct PostAaPass {
    pub pipeline: wgpu::RenderPipeline,
    pub bind_group: wgpu::BindGroup,
}

pub fn build_post_aa_pass(
    device: &wgpu::Device,
    src_view: &wgpu::TextureView,
    dst_format: wgpu::TextureFormat,
) -> PostAaPass {
    let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
        label: Some("post-aa-sampler"),
        address_mode_u: wgpu::AddressMode::ClampToEdge,
        address_mode_v: wgpu::AddressMode::ClampToEdge,
        mag_filter: wgpu::FilterMode::Linear,
        min_filter: wgpu::FilterMode::Linear,
        mipmap_filter: wgpu::FilterMode::Nearest,
        ..Default::default()
    });
    let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("post-aa-bgl"),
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
    let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("post-aa-bg"),
        layout: &bgl,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::TextureView(src_view),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: wgpu::BindingResource::Sampler(&sampler),
            },
        ],
    });
    let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("post-aa-shader"),
        source: wgpu::ShaderSource::Wgsl(std::borrow::Cow::Borrowed(POST_AA_WGSL)),
    });
    let pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("post-aa-pl"),
        bind_group_layouts: &[&bgl],
        push_constant_ranges: &[],
    });
    let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("post-aa-pipeline"),
        layout: Some(&pl),
        vertex: wgpu::VertexState {
            module: &shader,
            entry_point: Some("vs_full"),
            buffers: &[],
            compilation_options: Default::default(),
        },
        fragment: Some(wgpu::FragmentState {
            module: &shader,
            entry_point: Some("fs_aa"),
            targets: &[Some(wgpu::ColorTargetState {
                format: dst_format,
                blend: None,
                write_mask: wgpu::ColorWrites::ALL,
            })],
            compilation_options: Default::default(),
        }),
        primitive: wgpu::PrimitiveState {
            topology: wgpu::PrimitiveTopology::TriangleList,
            ..Default::default()
        },
        depth_stencil: None,
        multisample: wgpu::MultisampleState::default(),
        multiview: None,
        cache: None,
    });
    PostAaPass {
        pipeline,
        bind_group,
    }
}


/// Persistent post-AA pipeline (compiles `POST_AA_WGSL` once).
pub struct PostAaRenderer {
    pub pipeline: wgpu::RenderPipeline,
    bgl: wgpu::BindGroupLayout,
    sampler: wgpu::Sampler,
}

impl PostAaRenderer {
    pub fn new(device: &wgpu::Device, dst_format: wgpu::TextureFormat) -> Self {
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("post-aa-sampler-cached"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Nearest,
            ..Default::default()
        });
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("post-aa-bgl-cached"),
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
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("post-aa-shader-cached"),
            source: wgpu::ShaderSource::Wgsl(std::borrow::Cow::Borrowed(POST_AA_WGSL)),
        });
        let pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("post-aa-pl-cached"),
            bind_group_layouts: &[&bgl],
            push_constant_ranges: &[],
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("post-aa-pipeline-cached"),
            layout: Some(&pl),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_full"),
                buffers: &[],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_aa"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: dst_format,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                ..Default::default()
            },
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: None,
        });
        Self { pipeline, bgl, sampler }
    }

    pub fn bind_source(&self, device: &wgpu::Device, src_view: &wgpu::TextureView) -> wgpu::BindGroup {
        device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("post-aa-bg-cached"),
            layout: &self.bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(src_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&self.sampler),
                },
            ],
        })
    }
}

const POST_AA_WGSL: &str = r#"
@group(0) @binding(0) var src_tex: texture_2d<f32>;
@group(0) @binding(1) var src_samp: sampler;

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_full(@builtin(vertex_index) vi: u32) -> VsOut {
    var p = array<vec2<f32>, 3>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>( 3.0, -1.0),
        vec2<f32>(-1.0,  3.0),
    );
    var out: VsOut;
    out.pos = vec4<f32>(p[vi], 0.0, 1.0);
    out.uv = vec2<f32>(p[vi].x * 0.5 + 0.5, 0.5 - p[vi].y * 0.5);
    return out;
}

fn luma_srgb_approx(c: vec3<f32>) -> f32 {
    // Perceptual luma in approximate gamma space so edge contrast matches sRGB perception.
    let g = sqrt(max(c, vec3<f32>(0.0)));
    return dot(g, vec3<f32>(0.299, 0.587, 0.114));
}

@fragment
fn fs_aa(in: VsOut) -> @location(0) vec4<f32> {
    let dims = vec2<f32>(textureDimensions(src_tex));
    let inv = 1.0 / max(dims, vec2<f32>(1.0));
    let uv = in.uv;

    let c_m = textureSampleLevel(src_tex, src_samp, uv, 0.0);
    let c_n = textureSampleLevel(src_tex, src_samp, uv + vec2<f32>(0.0, -inv.y), 0.0).rgb;
    let c_s = textureSampleLevel(src_tex, src_samp, uv + vec2<f32>(0.0,  inv.y), 0.0).rgb;
    let c_w = textureSampleLevel(src_tex, src_samp, uv + vec2<f32>(-inv.x, 0.0), 0.0).rgb;
    let c_e = textureSampleLevel(src_tex, src_samp, uv + vec2<f32>( inv.x, 0.0), 0.0).rgb;

    let lm = luma_srgb_approx(c_m.rgb);
    let ln = luma_srgb_approx(c_n);
    let ls = luma_srgb_approx(c_s);
    let lw = luma_srgb_approx(c_w);
    let le = luma_srgb_approx(c_e);

    let lmin = min(lm, min(min(ln, ls), min(lw, le)));
    let lmax = max(lm, max(max(ln, ls), max(lw, le)));
    let lrange = lmax - lmin;

    // Strictly preserve pure black sky and low-contrast interior regions (zero blur on logos/sky).
    if (lmax < 0.005 || lrange < max(0.0312, lmax * 0.095)) {
        return c_m;
    }

    let c_nw = textureSampleLevel(src_tex, src_samp, uv + vec2<f32>(-inv.x, -inv.y), 0.0).rgb;
    let c_ne = textureSampleLevel(src_tex, src_samp, uv + vec2<f32>( inv.x, -inv.y), 0.0).rgb;
    let c_sw = textureSampleLevel(src_tex, src_samp, uv + vec2<f32>(-inv.x,  inv.y), 0.0).rgb;
    let c_se = textureSampleLevel(src_tex, src_samp, uv + vec2<f32>( inv.x,  inv.y), 0.0).rgb;

    let lnw = luma_srgb_approx(c_nw);
    let lne = luma_srgb_approx(c_ne);
    let lsw = luma_srgb_approx(c_sw);
    let lse = luma_srgb_approx(c_se);

    // Local edge orientation (horizontal vs vertical).
    let edge_h = abs(-2.0 * lw + lnw + lsw) + abs(-2.0 * lm + ln + ls) * 2.0 + abs(-2.0 * le + lne + lse);
    let edge_v = abs(-2.0 * ln + lnw + lne) + abs(-2.0 * lm + lw + le) * 2.0 + abs(-2.0 * ls + lsw + lse);
    let is_horiz = edge_h >= edge_v;

    let step_len = select(inv.x, inv.y, is_horiz);
    let l_neg = select(lw, ln, is_horiz);
    let l_pos = select(le, ls, is_horiz);
    let grad_neg = abs(l_neg - lm);
    let grad_pos = abs(l_pos - lm);
    let step_sign = select(1.0, -1.0, grad_neg >= grad_pos);
    let grad_scaled = 0.25 * max(grad_neg, grad_pos);
    let l_local_avg = 0.5 * (lm + select(l_pos, l_neg, grad_neg >= grad_pos));

    var cur_uv = uv;
    if (is_horiz) {
        cur_uv.y += step_sign * step_len * 0.5;
    } else {
        cur_uv.x += step_sign * step_len * 0.5;
    }
    let off = select(vec2<f32>(0.0, inv.y), vec2<f32>(inv.x, 0.0), is_horiz);

    var uv1 = cur_uv - off;
    var uv2 = cur_uv + off;
    var done1 = false;
    var done2 = false;
    var lend1 = 0.0;
    var lend2 = 0.0;
    for (var i = 0; i < 10; i++) {
        if (!done1) {
            lend1 = luma_srgb_approx(textureSampleLevel(src_tex, src_samp, uv1, 0.0).rgb) - l_local_avg;
            done1 = abs(lend1) >= grad_scaled;
            if (!done1) { uv1 -= off * 1.5; }
        }
        if (!done2) {
            lend2 = luma_srgb_approx(textureSampleLevel(src_tex, src_samp, uv2, 0.0).rgb) - l_local_avg;
            done2 = abs(lend2) >= grad_scaled;
            if (!done2) { uv2 += off * 1.5; }
        }
        if (done1 && done2) { break; }
    }

    let dist1 = select(uv.y - uv1.y, uv.x - uv1.x, is_horiz);
    let dist2 = select(uv2.y - uv.y, uv2.x - uv.x, is_horiz);
    let dist_min = min(abs(dist1), abs(dist2));
    let span = max(abs(dist1) + abs(dist2), 1e-6);
    let is_dir1 = abs(dist1) < abs(dist2);
    let lend_near = select(lend2, lend1, is_dir1);
    let good_span = (lend_near < 0.0) != ((lm - l_local_avg) < 0.0);
    let edge_blend = select(0.0, 0.5 - dist_min / span, good_span);

    // Restrained subpixel aliasing term (keeps thin struts smooth without softening panel text).
    let l_avg = (2.0 * (ln + ls + lw + le) + (lnw + lne + lsw + lse)) / 12.0;
    let sub_raw = clamp(abs(l_avg - lm) / lrange, 0.0, 1.0);
    let sub_s = (-2.0 * sub_raw + 3.0) * sub_raw * sub_raw;
    let sub_blend = sub_s * sub_s * 0.45;

    let final_blend = max(edge_blend, sub_blend);
    var out_uv = uv;
    if (is_horiz) {
        out_uv.y += step_sign * step_len * final_blend;
    } else {
        out_uv.x += step_sign * step_len * final_blend;
    }
    let out_rgb = textureSampleLevel(src_tex, src_samp, out_uv, 0.0).rgb;
    return vec4<f32>(out_rgb, c_m.a);
}
"#;

/// Helper to build camera-relative vector from f64 world positions.
pub fn cam_rel_f32(world_pos: DVec3, eye: DVec3) -> Vec3 {
    let d = world_pos - eye;
    Vec3::new(d.x as f32, d.y as f32, d.z as f32)
}

#[cfg(test)]
mod tests {
    #[test]
    fn both_csm_cascades_c0_and_c1_snap_cleanly_without_shimmer() {
        let sun = super::Vec3::new(0.45, 0.35, 0.82).normalize();
        for &(half, slack) in &[(22.0_f32, 48.0_f32), (280.0_f32, 160.0_f32)] {
            let m0 = super::sun_ortho_light_matrix_snapped(sun, super::Vec3::ZERO, half, slack, 2048);
            let texel = (2.0 * half) / 2048.0;
            let shift = super::Vec3::new(texel * 0.18, 0.0, texel * 0.12);
            let m1 = super::sun_ortho_light_matrix_snapped(sun, shift, half, slack, 2048);
            let p0 = m0.project_point3(super::Vec3::new(3.0, 1.0, -4.0));
            let p1 = m1.project_point3(super::Vec3::new(3.0, 1.0, -4.0));
            assert!((p0.x - p1.x).abs() < 1e-5 && (p0.y - p1.y).abs() < 1e-5, "half={half}: {p0:?} vs {p1:?}");
        }
    }
    use super::*;

    #[test]
    fn unified_surface_exposure_scales_monotonically_with_sun_elevation() {
        let e_low = unified_surface_exposure(13.0_f32.to_radians());
        let e_mid = unified_surface_exposure(15.0_f32.to_radians());
        let e_hi = unified_surface_exposure(24.4_f32.to_radians());
        assert!(e_low >= e_mid && e_mid > e_hi, "low={e_low} mid={e_mid} hi={e_hi}");
        assert!(e_hi >= 2.25 && e_low <= 3.25);
    }

    #[test]
    fn star_auto_exposure_dims_on_sunlit_surface_and_preserves_orbital_and_nav() {
        let surf_day = star_auto_exposure_gain(15.0_f32.to_radians(), true, false);
        let surf_nav = star_auto_exposure_gain(15.0_f32.to_radians(), true, true);
        let orbital = star_auto_exposure_gain(78.9_f32.to_radians(), false, false);
        assert!(surf_day < 0.05, "expected sunlit surface stars dimmed: {surf_day}");
        assert_eq!(surf_nav, 1.0);
        assert_eq!(orbital, 1.0);
    }

    #[test]
    fn dust_sheet_active_below_30m_and_inactive_above_or_zero_throttle() {
        let base = DustSheetInputs {
            hat_m: 10.0,
            throttle: 0.65,
            ground_origin_cam: Vec3::new(0.0, -10.0, -20.0),
            east: Vec3::X,
            north: Vec3::NEG_Z,
            up: Vec3::Y,
            sun_dir: Vec3::new(0.6, 0.3, 0.7).normalize(),
            exposure: 3.1,
        };
        let active = build_dust_sheet_instances(&base);
        assert!(active.len() >= 400);

        let mut high = base;
        high.hat_m = 35.0;
        assert!(build_dust_sheet_instances(&high).is_empty());

        let mut off = base;
        off.throttle = 0.0;
        assert!(build_dust_sheet_instances(&off).is_empty());
    }

    #[test]
    fn texel_snapped_light_matrix_eliminates_sub_texel_drift() {
        let sun = Vec3::new(0.4, 0.3, 0.85).normalize();
        let half = 48.0;
        let res = 2048;
        let m0 = sun_ortho_light_matrix_snapped(sun, Vec3::ZERO, half, 48.0, res);
        // Tiny sub-texel shift (< 0.01 m) should map world origin to the same shadow texel center.
        let m1 = sun_ortho_light_matrix_snapped(sun, Vec3::new(0.005, 0.0, 0.003), half, 48.0, res);
        let p0 = m0.project_point3(Vec3::new(1.0, 0.5, -2.0));
        let p1 = m1.project_point3(Vec3::new(1.0, 0.5, -2.0));
        let diff_texels = ((p0.x - p1.x).abs() * 0.5 * res as f32).max((p0.y - p1.y).abs() * 0.5 * res as f32);
        assert!(diff_texels < 0.05, "sub-texel jitter not snapped: {diff_texels} texels");
    }
}
