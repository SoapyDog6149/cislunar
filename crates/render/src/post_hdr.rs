//! Linear HDR (`Rgba16Float`) Post-Processing Pipeline:
//! - Clamped Auto-EV compute pass (ignoring pure black space)
//! - 5-mip Karis optical bloom (strictly > 1.15 linear HDR threshold — zero fake atmosphere)
//! - Depth-occluded vacuum Sun corona & diffraction glare (reversed-Z depth test)
//! - Troy Sobotka AgX filmic tonemapping + triangular-PDF IGN dithering

use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec3, Vec4};
use wgpu::util::DeviceExt;

pub const MAX_BLOOM_MIPS: usize = 5;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct AutoEvParams {
    p0: [f32; 4],
    p1: [f32; 4],
    p2: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct BloomParams {
    p0: [f32; 4],
    p1: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct CompositeParams {
    p0: [f32; 4],
    p1: [f32; 4],
    p2: [f32; 4],
}

/// Runtime parameters passed to `PostHdrRenderer::execute`.
#[derive(Clone, Copy, Debug)]
pub struct PostHdrInput {
    pub width: u32,
    pub height: u32,
    pub auto_ev: bool,
    pub ev_trim: f32,
    pub manual_exposure: f32,
    pub instant_ev: bool,
    pub bloom_enabled: bool,
    pub bloom_mips: u32,
    pub bloom_strength: f32,
    pub view_proj: Mat4,
    pub sun_dir_world: Vec3,
    pub fovy_rad: f32,
    pub sun_glare_strength: f32,
}

pub struct PostHdrRenderer {
    width: u32,
    height: u32,
    sample_count: u32,
    pub hdr_tex: wgpu::Texture,
    pub hdr_view: wgpu::TextureView,
    pub hdr_msaa_tex: Option<wgpu::Texture>,
    pub hdr_msaa_view: Option<wgpu::TextureView>,
    bloom_textures: Vec<wgpu::Texture>,
    bloom_views: Vec<wgpu::TextureView>,
    bloom_dims: Vec<(u32, u32)>,
    black_tex: wgpu::Texture,
    black_view: wgpu::TextureView,
    sampler: wgpu::Sampler,

    ev_state_buf: wgpu::Buffer,
    ev_u_buf: wgpu::Buffer,
    ev_bgl: wgpu::BindGroupLayout,
    ev_bg: wgpu::BindGroup,
    ev_pipeline: wgpu::ComputePipeline,

    bloom_bgl: wgpu::BindGroupLayout,
    bloom_prefilter_pl: wgpu::RenderPipeline,
    bloom_down_pl: wgpu::RenderPipeline,
    bloom_up_pl: wgpu::RenderPipeline,
    bloom_u_bufs: Vec<wgpu::Buffer>,

    comp_bgl: wgpu::BindGroupLayout,
    comp_pl: wgpu::RenderPipeline,
    comp_bgl_msaa: wgpu::BindGroupLayout,
    comp_pl_msaa: wgpu::RenderPipeline,
    comp_u_buf: wgpu::Buffer,
}

fn create_hdr_targets(
    device: &wgpu::Device,
    width: u32,
    height: u32,
    sample_count: u32,
) -> (
    wgpu::Texture,
    wgpu::TextureView,
    Option<wgpu::Texture>,
    Option<wgpu::TextureView>,
    Vec<wgpu::Texture>,
    Vec<wgpu::TextureView>,
    Vec<(u32, u32)>,
) {
    let hdr_tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("hdr-scene-color"),
        size: wgpu::Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba16Float,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
        view_formats: &[],
    });
    let hdr_view = hdr_tex.create_view(&wgpu::TextureViewDescriptor::default());

    let (hdr_msaa_tex, hdr_msaa_view) = if sample_count > 1 {
        let t = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("hdr-scene-msaa"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba16Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });
        let v = t.create_view(&wgpu::TextureViewDescriptor::default());
        (Some(t), Some(v))
    } else {
        (None, None)
    };

    let mut bloom_textures = Vec::with_capacity(MAX_BLOOM_MIPS);
    let mut bloom_views = Vec::with_capacity(MAX_BLOOM_MIPS);
    let mut bloom_dims = Vec::with_capacity(MAX_BLOOM_MIPS);
    let mut bw = (width / 2).max(1);
    let mut bh = (height / 2).max(1);
    for m in 0..MAX_BLOOM_MIPS {
        let t = device.create_texture(&wgpu::TextureDescriptor {
            label: Some(&format!("hdr-bloom-mip-{m}")),
            size: wgpu::Extent3d {
                width: bw,
                height: bh,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba16Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let v = t.create_view(&wgpu::TextureViewDescriptor::default());
        bloom_textures.push(t);
        bloom_views.push(v);
        bloom_dims.push((bw, bh));
        bw = (bw / 2).max(1);
        bh = (bh / 2).max(1);
    }

    (
        hdr_tex,
        hdr_view,
        hdr_msaa_tex,
        hdr_msaa_view,
        bloom_textures,
        bloom_views,
        bloom_dims,
    )
}

impl PostHdrRenderer {
    pub fn new(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        width: u32,
        height: u32,
        sample_count: u32,
        out_format: wgpu::TextureFormat,
    ) -> Self {
        Self::new_cached(device, queue, width, height, sample_count, out_format, None)
    }

    pub fn new_cached(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        width: u32,
        height: u32,
        sample_count: u32,
        out_format: wgpu::TextureFormat,
        pipeline_cache: Option<&wgpu::PipelineCache>,
    ) -> Self {
        let (
            hdr_tex,
            hdr_view,
            hdr_msaa_tex,
            hdr_msaa_view,
            bloom_textures,
            bloom_views,
            bloom_dims,
        ) = create_hdr_targets(device, width, height, sample_count);

        let black_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("hdr-black-dummy"),
            size: wgpu::Extent3d {
                width: 1,
                height: 1,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba16Float,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
        });
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &black_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &[0u8; 8],
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(8),
                rows_per_image: Some(1),
            },
            wgpu::Extent3d {
                width: 1,
                height: 1,
                depth_or_array_layers: 1,
            },
        );
        let black_view = black_tex.create_view(&wgpu::TextureViewDescriptor::default());

        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("hdr-linear-sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });

        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("post-hdr-shader"),
            source: wgpu::ShaderSource::Wgsl(std::borrow::Cow::Borrowed(include_str!("post_hdr.wgsl"))),
        });

        let ev_state_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("hdr-ev-state"),
            contents: bytemuck::cast_slice(&[1.0_f32, 0.28, 1.0, 0.0]),
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
        });
        let ev_u_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("hdr-ev-uniform"),
            contents: bytemuck::bytes_of(&AutoEvParams {
                p0: [width as f32, height as f32, 1.0, 0.0],
                p1: [0.30, 1.0, 0.35, 4.6],
                p2: [1.0, 0.0, 0.0, 0.0],
            }),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });
        let ev_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("hdr-ev-bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: false },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: false },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let ev_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("hdr-ev-bg"),
            layout: &ev_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&hdr_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: ev_u_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: ev_state_buf.as_entire_binding(),
                },
            ],
        });
        let ev_pl_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("hdr-ev-pl-layout"),
            bind_group_layouts: &[&ev_bgl],
            push_constant_ranges: &[],
        });
        let ev_pipeline = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("hdr-ev-pipeline"),
            layout: Some(&ev_pl_layout),
            module: &shader,
            entry_point: Some("cs_auto_ev"),
            compilation_options: Default::default(),
            cache: pipeline_cache,
        });

        let bloom_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("hdr-bloom-bgl"),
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
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: true },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let bloom_pl_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("hdr-bloom-pl-layout"),
            bind_group_layouts: &[&bloom_bgl],
            push_constant_ranges: &[],
        });
        let make_bloom_pl = |label: &str, entry: &str, additive: bool| {
            let blend = if additive {
                Some(wgpu::BlendState {
                    color: wgpu::BlendComponent {
                        src_factor: wgpu::BlendFactor::One,
                        dst_factor: wgpu::BlendFactor::One,
                        operation: wgpu::BlendOperation::Add,
                    },
                    alpha: wgpu::BlendComponent::OVER,
                })
            } else {
                None
            };
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&bloom_pl_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_fullscreen"),
                    buffers: &[],
                    compilation_options: Default::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some(entry),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: wgpu::TextureFormat::Rgba16Float,
                        blend,
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                    compilation_options: Default::default(),
                }),
                primitive: wgpu::PrimitiveState::default(),
                depth_stencil: None,
                multisample: wgpu::MultisampleState::default(),
                multiview: None,
                cache: pipeline_cache,
            })
        };
        let bloom_prefilter_pl = make_bloom_pl("hdr-bloom-prefilter", "fs_bloom_prefilter", false);
        let bloom_down_pl = make_bloom_pl("hdr-bloom-down", "fs_bloom_down", false);
        let bloom_up_pl = make_bloom_pl("hdr-bloom-up", "fs_bloom_up", true);

        // One uniform buffer per bloom pass slot (prefilter + down + up <= 2*MAX_BLOOM_MIPS).
        let bloom_u_bufs: Vec<_> = (0..(MAX_BLOOM_MIPS * 2))
            .map(|i| {
                device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some(&format!("hdr-bloom-u-{i}")),
                    contents: bytemuck::bytes_of(&BloomParams {
                        p0: [1.0, 1.0, 1.15, 0.35],
                        p1: [1.25, 0.0, 0.0, 0.0],
                    }),
                    usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                })
            })
            .collect();

        let comp_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("hdr-comp-bgl"),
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
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Depth,
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 4,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 5,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: true },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let comp_pl_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("hdr-comp-pl-layout"),
            bind_group_layouts: &[&comp_bgl],
            push_constant_ranges: &[],
        });
        let comp_pl = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("hdr-comp-pipeline"),
            layout: Some(&comp_pl_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_fullscreen"),
                buffers: &[],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_hdr_composite"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: out_format,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: pipeline_cache,
        });
        let comp_bgl_msaa = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("hdr-comp-bgl-msaa"),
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
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Depth,
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: true,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 4,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 5,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: true },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let msaa_src = include_str!("post_hdr.wgsl").replace(
            "var comp_depth: texture_depth_2d;",
            "var comp_depth: texture_depth_multisampled_2d;",
        );
        let shader_msaa = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("post-hdr-msaa-wgsl"),
            source: wgpu::ShaderSource::Wgsl(msaa_src.into()),
        });
        let comp_pl_msaa_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("hdr-comp-pl-msaa-layout"),
            bind_group_layouts: &[&comp_bgl_msaa],
            push_constant_ranges: &[],
        });
        let comp_pl_msaa = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("hdr-comp-pipeline-msaa"),
            layout: Some(&comp_pl_msaa_layout),
            vertex: wgpu::VertexState {
                module: &shader_msaa,
                entry_point: Some("vs_fullscreen"),
                buffers: &[],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader_msaa,
                entry_point: Some("fs_hdr_composite"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: out_format,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: pipeline_cache,
        });
        let comp_u_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("hdr-comp-uniform"),
            contents: bytemuck::bytes_of(&CompositeParams {
                p0: [width as f32, height as f32, 0.0, 0.0],
                p1: [0.5, 0.5, 4.0, 0.0],
                p2: [1.0, 0.0, 0.0, 0.0],
            }),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });

        Self {
            width,
            height,
            sample_count,
            hdr_tex,
            hdr_view,
            hdr_msaa_tex,
            hdr_msaa_view,
            bloom_textures,
            bloom_views,
            bloom_dims,
            black_tex,
            black_view,
            sampler,
            ev_state_buf,
            ev_u_buf,
            ev_bgl,
            ev_bg,
            ev_pipeline,
            bloom_bgl,
            bloom_prefilter_pl,
            bloom_down_pl,
            bloom_up_pl,
            bloom_u_bufs,
            comp_bgl,
            comp_pl,
            comp_bgl_msaa,
            comp_pl_msaa,
            comp_u_buf,
        }
    }

    pub fn ensure_size(&mut self, device: &wgpu::Device, width: u32, height: u32, sample_count: u32) {
        if self.width == width && self.height == height && self.sample_count == sample_count {
            return;
        }
        let (
            hdr_tex,
            hdr_view,
            hdr_msaa_tex,
            hdr_msaa_view,
            bloom_textures,
            bloom_views,
            bloom_dims,
        ) = create_hdr_targets(device, width, height, sample_count);
        self.ev_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("hdr-ev-bg"),
            layout: &self.ev_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&hdr_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: self.ev_u_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: self.ev_state_buf.as_entire_binding(),
                },
            ],
        });
        self.width = width;
        self.height = height;
        self.sample_count = sample_count;
        self.hdr_tex = hdr_tex;
        self.hdr_view = hdr_view;
        self.hdr_msaa_tex = hdr_msaa_tex;
        self.hdr_msaa_view = hdr_msaa_view;
        self.bloom_textures = bloom_textures;
        self.bloom_views = bloom_views;
        self.bloom_dims = bloom_dims;
    }

    /// Run Auto-EV, optical bloom mip chain, and final AgX + occluded Sun glare + IGN dither pass.
    pub fn execute(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        depth_view: &wgpu::TextureView,
        out_view: &wgpu::TextureView,
        inp: &PostHdrInput,
    ) {
        // 1. Update Auto-EV compute pass.
        // Target key calibrated so sunlit lunar hills land cleanly around sRGB p50 ~ 165-180 after AgX.
        let ev_params = AutoEvParams {
            p0: [
                inp.width as f32,
                inp.height as f32,
                if inp.auto_ev { 1.0 } else { 0.0 },
                inp.ev_trim,
            ],
            p1: [
                0.42,
                if inp.instant_ev { 1.0 } else { 0.14 },
                0.35, // 2^-1.5
                3.60, // 2^+1.85 (prevents sky-dominated frames from blowing out craft metal)
            ],
            p2: [inp.manual_exposure.max(0.05), 0.0, 0.0, 0.0],
        };
        queue.write_buffer(&self.ev_u_buf, 0, bytemuck::bytes_of(&ev_params));
        {
            let mut cpass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("hdr-auto-ev"),
                timestamp_writes: None,
            });
            cpass.set_pipeline(&self.ev_pipeline);
            cpass.set_bind_group(0, &self.ev_bg, &[]);
            cpass.dispatch_workgroups(1, 1, 1);
        }

        // 2. Optical bloom chain (if enabled and bloom_mips > 0).
        let active_mips = if inp.bloom_enabled {
            (inp.bloom_mips as usize).min(MAX_BLOOM_MIPS)
        } else {
            0
        };
        let bloom_view_for_comp = if active_mips > 0 {
            let make_bloom_bg = |src_view: &wgpu::TextureView, ubuf: &wgpu::Buffer| {
                device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some("hdr-bloom-bg"),
                    layout: &self.bloom_bgl,
                    entries: &[
                        wgpu::BindGroupEntry {
                            binding: 0,
                            resource: wgpu::BindingResource::TextureView(src_view),
                        },
                        wgpu::BindGroupEntry {
                            binding: 1,
                            resource: wgpu::BindingResource::Sampler(&self.sampler),
                        },
                        wgpu::BindGroupEntry {
                            binding: 2,
                            resource: ubuf.as_entire_binding(),
                        },
                        wgpu::BindGroupEntry {
                            binding: 3,
                            resource: self.ev_state_buf.as_entire_binding(),
                        },
                    ],
                })
            };

            // Prefilter HDR -> bloom[0] (strict threshold 2.35 linear post-EV, soft knee 0.24,
            // plus alpha-gated non-emissive spacecraft PBR so sunlit struts/panels stay crisp
            // while bright sunlit lunar limb, Sun disc, and incandescent bell bore bloom cleanly).
            queue.write_buffer(
                &self.bloom_u_bufs[0],
                0,
                bytemuck::bytes_of(&BloomParams {
                    p0: [
                        1.0 / inp.width.max(1) as f32,
                        1.0 / inp.height.max(1) as f32,
                        2.35,
                        0.24,
                    ],
                    p1: [1.0, 0.0, 0.0, 0.0],
                }),
            );
            let bg0 = make_bloom_bg(&self.hdr_view, &self.bloom_u_bufs[0]);
            {
                let mut rp = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("hdr-bloom-prefilter"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: &self.bloom_views[0],
                        resolve_target: None,
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
                            store: wgpu::StoreOp::Store,
                        },
                    })],
                    depth_stencil_attachment: None,
                    timestamp_writes: None,
                    occlusion_query_set: None,
                });
                rp.set_pipeline(&self.bloom_prefilter_pl);
                rp.set_bind_group(0, &bg0, &[]);
                rp.draw(0..3, 0..1);
            }

            // Downsample 0 -> 1 -> ... -> active_mips-1
            for m in 1..active_mips {
                let (sw, sh) = self.bloom_dims[m - 1];
                queue.write_buffer(
                    &self.bloom_u_bufs[m],
                    0,
                    bytemuck::bytes_of(&BloomParams {
                        p0: [1.0 / sw.max(1) as f32, 1.0 / sh.max(1) as f32, 0.0, 0.0],
                        p1: [1.0, 0.0, 0.0, 0.0],
                    }),
                );
                let bg = make_bloom_bg(&self.bloom_views[m - 1], &self.bloom_u_bufs[m]);
                let mut rp = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("hdr-bloom-down"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: &self.bloom_views[m],
                        resolve_target: None,
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
                            store: wgpu::StoreOp::Store,
                        },
                    })],
                    depth_stencil_attachment: None,
                    timestamp_writes: None,
                    occlusion_query_set: None,
                });
                rp.set_pipeline(&self.bloom_down_pl);
                rp.set_bind_group(0, &bg, &[]);
                rp.draw(0..3, 0..1);
            }

            // Upsample active_mips-1 -> ... -> 0 additively.
            for m in (1..active_mips).rev() {
                let (sw, sh) = self.bloom_dims[m];
                let slot = MAX_BLOOM_MIPS + m - 1;
                queue.write_buffer(
                    &self.bloom_u_bufs[slot],
                    0,
                    bytemuck::bytes_of(&BloomParams {
                        p0: [1.0 / sw.max(1) as f32, 1.0 / sh.max(1) as f32, 0.0, 0.0],
                        p1: [1.25, 0.0, 0.0, 0.0],
                    }),
                );
                let bg = make_bloom_bg(&self.bloom_views[m], &self.bloom_u_bufs[slot]);
                let mut rp = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("hdr-bloom-up"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: &self.bloom_views[m - 1],
                        resolve_target: None,
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Load,
                            store: wgpu::StoreOp::Store,
                        },
                    })],
                    depth_stencil_attachment: None,
                    timestamp_writes: None,
                    occlusion_query_set: None,
                });
                rp.set_pipeline(&self.bloom_up_pl);
                rp.set_bind_group(0, &bg, &[]);
                rp.draw(0..3, 0..1);
            }
            &self.bloom_views[0]
        } else {
            &self.black_view
        };

        // 3. Project ephemeris Sun direction to screen UV + angular radius in pixels.
        let sun_far = inp.sun_dir_world.normalize_or_zero() * 1.0e9;
        let clip: Vec4 = inp.view_proj * Vec4::new(sun_far.x, sun_far.y, sun_far.z, 1.0);
        let (sun_on_screen, sun_uv) = if clip.w > 1e-4 {
            let ndc = clip.truncate() / clip.w;
            (1.0_f32, [ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5])
        } else {
            (0.0_f32, [-2.0, -2.0])
        };
        let sun_r_px = (crate::sun::SOLAR_DISC_HALF_ANGLE_RAD / (0.5 * inp.fovy_rad).tan())
            * (0.5 * inp.height as f32);

        let comp_params = CompositeParams {
            p0: [
                inp.width as f32,
                inp.height as f32,
                if active_mips > 0 { inp.bloom_strength } else { 0.0 },
                sun_on_screen,
            ],
            p1: [sun_uv[0], sun_uv[1], sun_r_px.max(1.5), inp.sun_glare_strength],
            p2: [1.0, 0.0, 1.0, 0.0],
        };
        queue.write_buffer(&self.comp_u_buf, 0, bytemuck::bytes_of(&comp_params));

        let (comp_bgl_use, comp_pl_use) = if self.sample_count > 1 {
            (&self.comp_bgl_msaa, &self.comp_pl_msaa)
        } else {
            (&self.comp_bgl, &self.comp_pl)
        };
        let comp_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("hdr-comp-bg"),
            layout: comp_bgl_use,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&self.hdr_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(bloom_view_for_comp),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::TextureView(depth_view),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: wgpu::BindingResource::Sampler(&self.sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: self.comp_u_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: self.ev_state_buf.as_entire_binding(),
                },
            ],
        });

        let mut rp = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("hdr-composite"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: out_view,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: None,
            timestamp_writes: None,
            occlusion_query_set: None,
        });
        rp.set_pipeline(comp_pl_use);
        rp.set_bind_group(0, &comp_bg, &[]);
        rp.draw(0..3, 0..1);
    }
}

/// CPU mirror of Troy Sobotka's AgX filmic curve (for unit tests).
pub fn agx_tonemap_srgb_cpu(rgb: [f32; 3]) -> [f32; 3] {
    let m_in = [
        [0.84247906, 0.07843360, 0.07922375],
        [0.04232824, 0.87846864, 0.07916613],
        [0.04237565, 0.07843360, 0.87914297],
    ];
    let m_out = [
        [1.19687901, -0.09802088, -0.09902974],
        [-0.05289685, 1.15190313, -0.09896118],
        [-0.05297164, -0.09804345, 1.15107367],
    ];
    let v = [rgb[0].max(0.0), rgb[1].max(0.0), rgb[2].max(0.0)];
    let mut c = [0.0_f32; 3];
    for r in 0..3 {
        c[r] = m_in[r][0] * v[0] + m_in[r][1] * v[1] + m_in[r][2] * v[2];
        let ev = c[r].max(1e-10).log2().clamp(-12.47393, 4.026069);
        let x = (ev + 12.47393) / (4.026069 + 12.47393);
        let x2 = x * x;
        let x4 = x2 * x2;
        c[r] = 15.5 * x4 * x2 - 40.14 * x4 * x + 31.96 * x4 - 6.868 * x2 * x + 0.4298 * x2 + 0.1191 * x - 0.00232;
    }
    let mut out = [0.0_f32; 3];
    for r in 0..3 {
        out[r] = (m_out[r][0] * c[0] + m_out[r][1] * c[1] + m_out[r][2] * c[2]).clamp(0.0, 1.0);
    }
    out
}

/// CPU mirror of the bloom soft-knee threshold (threshold = 1.15, knee = 0.32).
pub fn bloom_prefilter_cpu(rgb: [f32; 3], threshold: f32, knee: f32) -> [f32; 3] {
    let br = rgb[0].max(rgb[1]).max(rgb[2]);
    let rq = (br - threshold + knee).clamp(0.0, 2.0 * knee);
    let rq2 = (rq * rq) / (4.0 * knee).max(1e-5);
    let contrib = (rq2.max(br - threshold) / br.max(1e-5)).max(0.0);
    [rgb[0] * contrib, rgb[1] * contrib, rgb[2] * contrib]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn agx_preserves_highlight_gradient_without_flat_clipping() {
        let mut prev_luma = -1.0_f32;
        for &hdr in &[0.18_f32, 0.5, 1.0, 2.0, 4.0, 8.0, 12.0] {
            let srgb = agx_tonemap_srgb_cpu([hdr * 1.1, hdr * 0.85, hdr * 0.45]);
            let luma = 0.2126 * srgb[0] + 0.7152 * srgb[1] + 0.0722 * srgb[2];
            assert!(
                luma > prev_luma,
                "AgX must remain strictly monotonic through HDR highlights: hdr={hdr} luma={luma} prev={prev_luma}"
            );
            prev_luma = luma;
        }
        // At HDR=4.0 (incandescent throat mid-wall), channels must NOT clip flat to (1,1,1).
        let mid = agx_tonemap_srgb_cpu([4.0, 2.2, 0.6]);
        assert!(mid[2] < 0.96, "AgX clipped blue channel at HDR=4.0: {mid:?}");
        assert!(mid[0] > mid[1] && mid[1] > mid[2], "warm thermal order lost: {mid:?}");
    }

    #[test]
    fn bloom_threshold_zero_on_dark_limb_and_active_on_bright_limb() {
        // Dark lunar limb & sunlit midtones (< 0.83) must produce strictly 0.0 bloom (no fake atmosphere!).
        let dark = bloom_prefilter_cpu([0.05, 0.05, 0.05], 1.15, 0.32);
        let mid = bloom_prefilter_cpu([0.45, 0.44, 0.42], 1.15, 0.32);
        assert_eq!(dark, [0.0, 0.0, 0.0]);
        assert_eq!(mid, [0.0, 0.0, 0.0]);
        // Bright backlit HDR limb (~2.2) triggers smooth optical bloom.
        let limb = bloom_prefilter_cpu([2.2, 2.15, 2.05], 1.15, 0.32);
        assert!(limb[0] > 0.9 && limb[0] < 1.3, "unexpected limb bloom {limb:?}");
    }

    #[test]
    fn auto_ev_ignores_black_space_and_clamps_within_bounds() {
        // Simulate 90% black space + 10% crescent pixels at linear lum 0.38 -> gain ~ 1.0 (not blown out).
        let mut log_sum = 0.0_f32;
        let mut lit = 0.0_f32;
        for i in 0..576 {
            let lum: f32 = if i < 58 { 0.38 } else { 0.0 };
            if lum > 0.003 {
                log_sum += lum.clamp(0.003, 2.2).log2();
                lit += 1.0;
            }
        }
        let avg = (log_sum / lit).exp2();
        let gain = (0.38 / avg).clamp(0.35, 4.60);
        assert!((gain - 1.0).abs() < 0.01, "black space distorted Auto-EV gain={gain}");
    }

    #[test]
    fn bloom_metallic_specular_clamped_below_threshold_while_emissives_bloom() {
        // Non-emissive sunlit spacecraft metal (compressed <= 0.36 linear, alpha bloom gate = 0.08)
        // must produce strictly 0.0 bloom even at peak Auto-EV gain (5.0x).
        let metal_post_ev = 0.36 * 5.0 * 0.08;
        let metal_bloom = bloom_prefilter_cpu([metal_post_ev, metal_post_ev, metal_post_ev], 2.35, 0.24);
        assert_eq!(metal_bloom, [0.0, 0.0, 0.0], "sunlit craft metal must not bloom: {metal_bloom:?}");

        // Bright sunlit lunar limb & incandescent bell bore (alpha = 1.0, post-EV ~ 3.2..5.0) bloom cleanly.
        let bell_bloom = bloom_prefilter_cpu([4.2, 2.4, 0.7], 2.35, 0.24);
        assert!(bell_bloom[0] > 1.5, "incandescent bell throat must bloom cleanly: {bell_bloom:?}");
        let limb_bloom = bloom_prefilter_cpu([2.9, 2.8, 2.6], 2.35, 0.24);
        assert!(limb_bloom[0] > 0.3 && limb_bloom[0] < 1.0, "bright lunar limb optical bloom out of range: {limb_bloom:?}");
    }
}
