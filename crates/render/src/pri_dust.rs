//! Step 9c: Dedicated visual-only Plume–Regolith Interaction (PRI) & Lunar Dust System (< 40 m AGL).
//!
//! Strictly visual-only (non-coupled to rigid-body forces). Leaves accepted vacuum nozzle-glow
//! math in `plume.rs` (be5a9ac/4fa1f0a) untouched and keeps orbital / high-altitude views (>= 40 m)
//! strictly unaffected.
//!
//! Driven by live physics state: HAT (< 40 m), throttle (> 0.05), thrust_N, impingement hit point
//! & terrain normal (from `sim::terrain_eval`), and time since engine cutoff (rapid ballistic clear-out).
//!
//! Uses a unified premultiplied-alpha pipeline:
//! - Optically thin ionized vacuum exhaust cone (`kind == 2`) outputs `(emissive * a, 0.0)` (pure
//!   additive emission -> zero horizon-line brightness/alpha step between black sky and sunlit terrain).
//! - Lunar dust core, grazing veil, and ballistic grit cards (`kind == 0, 1`) output `(dust * a, a)`
//!   (physical alpha-blended scattering that genuinely veils footpads, lower struts, and midground rocks).

use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec3};
use wgpu::util::DeviceExt;

use crate::mesh::{GpuMesh, Vertex};

/// Maximum AGL height (m) at which PRI dust / glow / vacuum cone interaction is active.
pub const PRI_MAX_HAT_M: f32 = 40.0;
/// Minimum throttle required to sustain active PRI dust kick-up.
pub const PRI_MIN_THROTTLE: f32 = 0.05;
/// Lunar surface gravity (m/s^2) used for ballistic streak trajectory curvature.
pub const LUNAR_G_MPS2: f32 = 1.6242;

/// Live physics inputs driving the visual-only PRI dust & plume interaction system.
#[derive(Clone, Copy, Debug)]
pub struct PriDustState {
    pub hat_m: f32,
    pub throttle: f32,
    pub thrust_n: f32,
    /// Camera-relative nozzle exit position (world axes).
    pub nozzle_origin_cam: Vec3,
    /// Unit exhaust thrust direction (world axes; downward toward terrain).
    pub thrust_dir_world: Vec3,
    /// Camera-relative impingement ray hit point on terrain (from terrain_eval).
    pub hit_point_cam: Vec3,
    /// Terrain surface normal at impingement point (from terrain_eval).
    pub hit_normal: Vec3,
    pub sun_dir: Vec3,
    pub exposure: f32,
    pub ambient: f32,
    /// Seconds elapsed since engine cutoff (0.0 while burning); drives rapid ballistic clear-out.
    pub time_since_cutoff_s: f32,
    /// Integrated pad contact load (N) once footpads touch down.
    pub pad_contact_load_n: f32,
}

impl PriDustState {
    /// Smoothly gated PRI intensity [0..1.25]: active only when HAT < 40 m and throttle > 0.05,
    /// decaying rapidly via ballistic clear-out once throttle drops to 0.
    pub fn active_drive(&self) -> f32 {
        if self.hat_m >= PRI_MAX_HAT_M || self.hat_m < 0.0 {
            return 0.0;
        }
        let cutoff_decay = if self.time_since_cutoff_s > 0.0 {
            (-self.time_since_cutoff_s * 3.8).exp()
        } else {
            1.0
        };
        let eff_throttle = if self.throttle > PRI_MIN_THROTTLE {
            ((self.throttle - PRI_MIN_THROTTLE) / (1.0 - PRI_MIN_THROTTLE)).clamp(0.0, 1.0)
        } else if self.time_since_cutoff_s > 0.0 {
            cutoff_decay * 0.5
        } else {
            0.0
        };
        if eff_throttle <= 0.002 {
            return 0.0;
        }
        let alt_t = (1.0 - self.hat_m / PRI_MAX_HAT_M).clamp(0.0, 1.0);
        let alt_gain = alt_t.powf(1.05);
        let thrust_scale = (self.thrust_n / 3100.0).clamp(0.25, 1.5);
        (eff_throttle * alt_gain * thrust_scale * cutoff_decay).clamp(0.0, 1.25)
    }

    /// Ground impingement glow pool intensity proportional to throttle / max(HAT, 0.5)^2.
    pub fn ground_glow_intensity(&self) -> f32 {
        if self.hat_m >= PRI_MAX_HAT_M || self.throttle <= PRI_MIN_THROTTLE {
            return 0.0;
        }
        let h = self.hat_m.max(0.5);
        let inv_sq = 1.0 / (h * h);
        let alt_fade = (1.0 - self.hat_m / PRI_MAX_HAT_M).clamp(0.0, 1.0);
        (self.throttle * (4.8 * inv_sq + 0.65 / h) * alt_fade).clamp(0.0, 1.45)
    }

    /// Organic scour dynamic pressure factor [0..1] for terrain fragment shader.
    pub fn scour_pressure(&self) -> f32 {
        let d = self.active_drive();
        let proximity = (1.0 - (self.hat_m / 24.0).clamp(0.0, 1.0)).powf(0.85);
        (d * (0.45 + 0.75 * proximity)).clamp(0.0, 1.0)
    }

    /// Footpad contact load factor [0..1] for footpad depression rims.
    pub fn footpad_load_factor(&self) -> f32 {
        (self.pad_contact_load_n / 1200.0).clamp(0.0, 1.0)
    }
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct PriInstance {
    /// Camera-relative center + billboard radius (m).
    pub pos_radius: [f32; 4],
    /// Outward radial/plume direction (unit) + stretch aspect ratio.
    pub dir_aspect: [f32; 4],
    /// x = opacity, y = sun forward/side scatter factor, z = kind (0=dust puff/veil, 1=grit streak, 2=vacuum plume), w = radial_t.
    pub params: [f32; 4],
}

impl PriInstance {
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
struct PriUniforms {
    view_proj: [[f32; 4]; 4],
    sun_dir: [f32; 4],
    up_dir: [f32; 4],
    /// x = exposure, y = ambient, z = glow_intensity, w = hat_m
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

fn tangent_basis(n: Vec3) -> (Vec3, Vec3) {
    let ref_v = if n.y.abs() > 0.9 { Vec3::X } else { Vec3::Y };
    let t1 = ref_v.cross(n).normalize();
    let t2 = n.cross(t1).normalize();
    (t1, t2)
}

/// Build all PRI visual instances:
/// 1. Curved parabolic Prandtl-Meyer vacuum exhaust plume (optically thin additive emission).
/// 2. Churned impingement core dust cloud directly beneath the bell & lower legs (< 5 m AGL).
/// 3. Multi-layered domain-warped grazing radial dust veil blanket (2-10 deg loft, veiling legs/rocks).
/// 4. Softer varied-width dusty lunar-gray ballistic grit/clod cards (lunar 1.624 m/s^2 arcs).
pub fn build_pri_instances(state: &PriDustState) -> Vec<PriInstance> {
    let drive = state.active_drive();
    if drive <= 0.005 {
        return Vec::new();
    }

    let up = state.hit_normal.normalize();
    let (east, north) = tangent_basis(up);

    // Tilt-aware downrange bias: horizontal component of exhaust thrust sweeps dust asymmetrically.
    let thrust_horiz = state.thrust_dir_world - up * state.thrust_dir_world.dot(up);
    let tilt_mag = thrust_horiz.length().clamp(0.0, 0.85);
    let tilt_dir = if tilt_mag > 1e-4 {
        thrust_horiz / tilt_mag
    } else {
        east
    };

    let close_boost = (1.0 - (state.hat_m / 10.0).clamp(0.0, 1.0)).powf(1.0);
    let r_ring = (1.1 + state.hat_m * 0.14).clamp(1.1, 3.6);
    let max_r = (12.0 + 14.0 * drive + 5.0 * close_boost).clamp(12.0, 26.0);

    let mut out = Vec::with_capacity(1100);

    // 1) Curved parabolic/bell-shaped vacuum exhaust plume (optically thin additive emission).
    //    Runs cleanly from nozzle exit to exact terrain_eval hit point with inverse-square axial
    //    falloff, squared transverse Gaussian feathering, and soft ground-intersection fade.
    let cone_slices: u32 = 32;
    let plume_vec = state.hit_point_cam - state.nozzle_origin_cam;
    let plume_len = plume_vec.length().clamp(0.8, 22.0);
    let plume_axis = plume_vec / plume_len;
    for i in 0..cone_slices {
        let t = (i as f32 + 0.5) / (cone_slices as f32);
        let dist = t * plume_len;
        let pos = state.nozzle_origin_cam + plume_axis * dist;
        // Parabolic Prandtl-Meyer vacuum flare (wider, softer flared lower bell near ground contact).
        let rad = 0.24 + 0.19 * dist + 0.062 * dist * dist;
        // Physical inverse-square axial density falloff + softer ground-intersection fade.
        let axial_inv2 = 1.0 / (1.0 + 0.56 * dist).powi(2);
        let ground_fade = ((plume_len - dist) / 2.4).clamp(0.0, 1.0).powf(0.85);
        // Delicate translucent vacuum exhaust (brightest near bell, wispy/near-transparent mid-to-lower).
        let opacity = (0.085 + 0.050 * close_boost)
            * axial_inv2
            * (0.30 + 0.70 * ground_fade)
            * state.throttle.clamp(0.0, 1.0);
        if opacity > 0.0012 {
            out.push(PriInstance {
                pos_radius: [pos.x, pos.y, pos.z, rad],
                dir_aspect: [plume_axis.x, plume_axis.y, plume_axis.z, 0.85],
                params: [opacity, 1.0, 2.0, t],
            });
        }
    }

    // 2) Churned impingement core dust ring directly beneath nozzle & lower legs (softens center,
    //    veils footpads & lower struts at < 5 m AGL with warm nozzle bounce + bright-gray dust).
    let core_count: u32 = 128;
    for i in 0..core_count {
        let u0 = hash_u32(i * 4 + 31);
        let u1 = hash_u32(i * 4 + 67);
        let u2 = hash_u32(i * 4 + 127);
        let u3 = hash_u32(i * 4 + 193);

        let ang = u0 * std::f32::consts::TAU;
        let radial = (east * ang.cos() + north * ang.sin()).normalize();
        // Annular + filled churned cloud around stagnation zone & footpad ring (0.25 m .. 5.2 m)
        let r_m = (0.25 + u1.powf(0.82) * (2.8 + 2.2 * close_boost)) * (0.85 + 0.30 * u2);
        // Billows up around footpads & lower struts (0.16 m .. 1.95 m at 2 m AGL so footpads feel partially engulfed)
        let h_m = 0.16 + u2 * (0.50 + 1.30 * close_boost);
        let pos = state.hit_point_cam + radial * r_m + up * h_m;

        let radius = (0.95 + 1.50 * u3) * (0.78 + 0.60 * close_boost);
        let aspect = 1.25 + 0.70 * u1; // Soft billowing puffs, NOT speed-lines
        let r_t = (r_m / 5.2).clamp(0.0, 1.0);
        let opacity = (0.11 + 0.27 * close_boost) * (1.0 - r_t * 0.50) * drive;
        let sun_dot = radial.dot(state.sun_dir);
        let scatter = 0.65 + 0.55 * (0.5 + 0.5 * sun_dot);

        out.push(PriInstance {
            pos_radius: [pos.x, pos.y, pos.z, radius],
            dir_aspect: [radial.x, radial.y, radial.z, aspect],
            params: [opacity.min(0.48), scatter, 0.0, r_t * 0.35],
        });
    }

    // 3) Multi-layered organic grazing radial dust veil blanket (2-10 deg loft, undulating over terrain).
    //    Domain-warped angular/tangential offsets break up any geometric pinwheel spokes; muted dusty
    //    lunar-gray billows genuinely veil midground rocks and lower struts.
    let veil_count: u32 = 420;
    for i in 0..veil_count {
        let u0 = hash_u32(i * 5 + 311);
        let u1 = hash_u32(i * 5 + 419);
        let u2 = hash_u32(i * 5 + 521);
        let u3 = hash_u32(i * 5 + 631);
        let u4 = hash_u32(i * 5 + 739);

        let ang = u0 * std::f32::consts::TAU;
        // Organic domain-warp swirl in angle & tangential offset to break straight spokes
        let warp_ang = (ang * 3.0).sin() * 0.14 + (ang * 7.0 + 1.3).cos() * 0.08;
        let a_w = ang + warp_ang;
        let base_radial = (east * a_w.cos() + north * a_w.sin()).normalize();
        let downrange_align = base_radial.dot(tilt_dir);
        let asym = (1.0 + tilt_mag * 0.75 * downrange_align).max(0.35);

        let r_t = u1.powf(1.15);
        let r_m = (r_ring + r_t * max_r) * asym;
        // Low-angle grazing blanket (~2 to 8 deg, loft 0.15 m .. 1.5 m, strictly below horizon)
        let loft_tan = 0.024 + 0.042 * u2;
        let wave = ((a_w * 4.0 + r_m * 0.35).sin() * 0.5 + 0.5) * 0.14 * r_t;
        let h_m = (0.15 + (r_m - r_ring).max(0.0) * loft_tan + wave + 0.28 * close_boost * (1.0 - r_t)).min(1.18);
        let tang = up.cross(base_radial).normalize_or_zero();
        let jitter = tang * ((u3 - 0.5) * (1.8 + 4.0 * r_t));
        let pos = state.hit_point_cam + base_radial * r_m + jitter + up * h_m;

        // Soft billowing cloud-sheet cards (low aspect 1.3..2.3 -> dusty veil, NOT chalk lines)
        let radius = (0.80 + 1.35 * r_t) * (0.70 + 0.45 * u4) * (0.85 + 0.35 * close_boost);
        let aspect = 1.35 + 1.05 * u3;
        let radial_fade = (1.0 - r_t).powf(1.45);
        let opacity = (0.13 + 0.22 * close_boost) * (0.60 + 0.40 * u2) * radial_fade * drive * asym.min(1.3);

        let sun_dot = base_radial.dot(state.sun_dir);
        let scatter = 0.55 + 0.60 * (0.5 + 0.5 * sun_dot).powf(1.3);

        out.push(PriInstance {
            pos_radius: [pos.x, pos.y, pos.z, radius],
            dir_aspect: [base_radial.x, base_radial.y, base_radial.z, aspect],
            params: [opacity.min(0.38), scatter, 0.0, r_t],
        });
    }

    // 4) Softer varied-width dusty lunar-gray ballistic grit/clod streaks (lunar 1.624 m/s^2 arcs).
    let streak_count: u32 = 480;
    for i in 0..streak_count {
        let u0 = hash_u32(i * 5 + 1009);
        let u1 = hash_u32(i * 5 + 2017);
        let u2 = hash_u32(i * 5 + 3023);
        let u3 = hash_u32(i * 5 + 4027);
        let u4 = hash_u32(i * 5 + 5039);

        let ang = u0 * std::f32::consts::TAU;
        let radial = (east * ang.cos() + north * ang.sin()).normalize();
        let downrange_align = radial.dot(tilt_dir);
        let asym = (1.0 + tilt_mag * 0.85 * downrange_align).max(0.30);

        let v0 = (13.0 + 22.0 * u3) * (0.65 + 0.55 * drive) * asym;
        let launch_elev = (2.0 + 5.0 * u2).to_radians();
        let t_flight = u1.powf(1.10) * (max_r / v0.max(6.0));
        let r_m = r_ring + v0 * launch_elev.cos() * t_flight;
        let h_m = (0.08 + v0 * launch_elev.sin() * t_flight - 0.5 * LUNAR_G_MPS2 * t_flight * t_flight)
            .clamp(0.05, 1.45);
        let pos = state.hit_point_cam + radial * r_m + up * h_m;

        let vz = v0 * launch_elev.sin() - LUNAR_G_MPS2 * t_flight;
        let streak_dir = (radial * (v0 * launch_elev.cos()) + up * vz).normalize();

        let r_t = ((r_m - r_ring) / max_r).clamp(0.0, 1.0);
        // Varied-width soft dusty grit cards (NOT razor-thin white laser streaks)
        let radius = (0.14 + 0.34 * u4) * (0.75 + 0.55 * close_boost);
        let aspect = 2.2 + 2.4 * (1.0 - r_t * 0.4);
        let fade = (1.0 - r_t).powf(1.25);
        let opacity = (0.14 + 0.16 * close_boost) * fade * drive;
        let sun_dot = radial.dot(state.sun_dir);
        let scatter = 0.60 + 0.55 * (0.5 + 0.5 * sun_dot);

        out.push(PriInstance {
            pos_radius: [pos.x, pos.y, pos.z, radius],
            dir_aspect: [streak_dir.x, streak_dir.y, streak_dir.z, aspect],
            params: [opacity.min(0.38), scatter, 1.0, r_t],
        });
    }

    out
}

pub struct PriDustPass {
    pub pipeline: wgpu::RenderPipeline,
    pub bind_group: wgpu::BindGroup,
    pub mesh: GpuMesh,
    pub instance_buffer: wgpu::Buffer,
    pub instance_count: u32,
}

fn unit_quad() -> (Vec<Vertex>, Vec<u32>) {
    let verts = vec![
        Vertex { position: [-1.0, -1.0, 0.0], normal: [0.0, 0.0, 1.0], uv: [-1.0, -1.0] },
        Vertex { position: [ 1.0, -1.0, 0.0], normal: [0.0, 0.0, 1.0], uv: [ 1.0, -1.0] },
        Vertex { position: [ 1.0,  1.0, 0.0], normal: [0.0, 0.0, 1.0], uv: [ 1.0,  1.0] },
        Vertex { position: [-1.0,  1.0, 0.0], normal: [0.0, 0.0, 1.0], uv: [-1.0,  1.0] },
    ];
    let idx = vec![0, 1, 2, 0, 2, 3];
    (verts, idx)
}

pub fn build_pri_dust_pass(
    device: &wgpu::Device,
    color_format: wgpu::TextureFormat,
    depth_format: wgpu::TextureFormat,
    view_proj: Mat4,
    state: &PriDustState,
) -> Option<PriDustPass> {
    let instances = build_pri_instances(state);
    if instances.is_empty() {
        return None;
    }

    let u = PriUniforms {
        view_proj: view_proj.to_cols_array_2d(),
        sun_dir: [state.sun_dir.x, state.sun_dir.y, state.sun_dir.z, 0.0],
        up_dir: [state.hit_normal.x, state.hit_normal.y, state.hit_normal.z, 0.0],
        params: [state.exposure, state.ambient, state.ground_glow_intensity(), state.hat_m],
    };
    let ubuf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("pri-dust-uniforms"),
        contents: bytemuck::bytes_of(&u),
        usage: wgpu::BufferUsages::UNIFORM,
    });
    let instance_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("pri-dust-instances"),
        contents: bytemuck::cast_slice(&instances),
        usage: wgpu::BufferUsages::VERTEX,
    });
    let (verts, idx) = unit_quad();
    let mesh = GpuMesh::upload(device, &verts, &idx);

    let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("pri-dust-bgl"),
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
        label: Some("pri-dust-bg"),
        layout: &bgl,
        entries: &[wgpu::BindGroupEntry {
            binding: 0,
            resource: ubuf.as_entire_binding(),
        }],
    });
    let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("pri-dust-shader"),
        source: wgpu::ShaderSource::Wgsl(std::borrow::Cow::Borrowed(PRI_DUST_WGSL)),
    });
    let pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("pri-dust-pl"),
        bind_group_layouts: &[&bgl],
        push_constant_ranges: &[],
    });
    let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("pri-dust-pipeline"),
        layout: Some(&pl),
        vertex: wgpu::VertexState {
            module: &shader,
            entry_point: Some("vs_pri"),
            buffers: &[Vertex::layout(), PriInstance::layout()],
            compilation_options: Default::default(),
        },
        fragment: Some(wgpu::FragmentState {
            module: &shader,
            entry_point: Some("fs_pri"),
            targets: &[Some(wgpu::ColorTargetState {
                format: color_format,
                // Premultiplied alpha:
                // - Vacuum plume outputs (emissive * a, 0.0) => pure additive emission (zero horizon step).
                // - Dust veil/core/grit outputs (dust * a, a) => physical alpha-blended veiling.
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
            depth_write_enabled: false,
            depth_compare: wgpu::CompareFunction::GreaterEqual, // reversed-Z
            stencil: wgpu::StencilState::default(),
            bias: wgpu::DepthBiasState::default(),
        }),
        multisample: wgpu::MultisampleState::default(),
        multiview: None,
        cache: None,
    });

    Some(PriDustPass {
        pipeline,
        bind_group,
        mesh,
        instance_buffer,
        instance_count: instances.len() as u32,
    })
}


/// Persistent PRI dust pipeline + unit quad mesh (compiles `PRI_DUST_WGSL` once).
pub struct PriDustRenderer {
    pub pipeline: wgpu::RenderPipeline,
    bgl: wgpu::BindGroupLayout,
    pub mesh: GpuMesh,
    ubuf: wgpu::Buffer,
    pub bind_group: wgpu::BindGroup,
}

impl PriDustRenderer {
    pub fn new(
        device: &wgpu::Device,
        color_format: wgpu::TextureFormat,
        depth_format: wgpu::TextureFormat,
    ) -> Self {
        Self::new_msaa(device, color_format, depth_format, 1)
    }

    pub fn new_msaa(
        device: &wgpu::Device,
        color_format: wgpu::TextureFormat,
        depth_format: wgpu::TextureFormat,
        sample_count: u32,
    ) -> Self {
        let (verts, idx) = unit_quad();
        let mesh = GpuMesh::upload(device, &verts, &idx);
        let ubuf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("pri-dust-uniforms-cached"),
            size: std::mem::size_of::<PriUniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("pri-dust-bgl-cached"),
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
            label: Some("pri-dust-bg-cached"),
            layout: &bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: ubuf.as_entire_binding(),
            }],
        });
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("pri-dust-shader-cached"),
            source: wgpu::ShaderSource::Wgsl(std::borrow::Cow::Borrowed(PRI_DUST_WGSL)),
        });
        let pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("pri-dust-pl-cached"),
            bind_group_layouts: &[&bgl],
            push_constant_ranges: &[],
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("pri-dust-pipeline-cached"),
            layout: Some(&pl),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_pri"),
                buffers: &[Vertex::layout(), PriInstance::layout()],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_pri"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: color_format,
                    blend: Some(wgpu::BlendState {
                        color: wgpu::BlendComponent {
                            src_factor: wgpu::BlendFactor::One,
                            dst_factor: wgpu::BlendFactor::OneMinusSrcAlpha,
                            operation: wgpu::BlendOperation::Add,
                        },
                        alpha: wgpu::BlendComponent {
                            src_factor: wgpu::BlendFactor::One,
                            dst_factor: wgpu::BlendFactor::OneMinusSrcAlpha,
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
                depth_compare: wgpu::CompareFunction::LessEqual,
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
        Self { pipeline, bgl, mesh, ubuf, bind_group }
    }

    pub fn prepare_frame(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        view_proj: Mat4,
        state: &PriDustState,
    ) -> Option<(wgpu::Buffer, u32)> {
        let _ = &self.bgl;
        let instances = build_pri_instances(state);
        if instances.is_empty() {
            return None;
        }
        let u = PriUniforms {
            view_proj: view_proj.to_cols_array_2d(),
            sun_dir: [state.sun_dir.x, state.sun_dir.y, state.sun_dir.z, 0.0],
            up_dir: [state.hit_normal.x, state.hit_normal.y, state.hit_normal.z, 0.0],
            params: [state.exposure, state.ambient, state.ground_glow_intensity(), state.hat_m],
        };
        queue.write_buffer(&self.ubuf, 0, bytemuck::bytes_of(&u));
        let instance_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("pri-dust-instances-frame"),
            contents: bytemuck::cast_slice(&instances),
            usage: wgpu::BufferUsages::VERTEX,
        });
        Some((instance_buffer, instances.len() as u32))
    }
}

const PRI_DUST_WGSL: &str = r#"
struct PriUniforms {
    view_proj: mat4x4<f32>,
    sun_dir: vec4<f32>,
    up_dir: vec4<f32>,
    params: vec4<f32>, // x=exposure, y=ambient, z=glow_intensity, w=hat_m
};

@group(0) @binding(0) var<uniform> u: PriUniforms;

struct VsIn {
    @location(0) corner: vec3<f32>,
    @location(1) _n: vec3<f32>,
    @location(2) uv: vec2<f32>,
    @location(3) pos_radius: vec4<f32>,
    @location(4) dir_aspect: vec4<f32>,
    @location(5) params: vec4<f32>, // x=opacity, y=scatter, z=kind, w=radial_t
};

struct VsOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) color_alpha: vec4<f32>,
    @location(2) kind_rt: vec2<f32>,
};

fn tonemap_filmic_pri(x: vec3<f32>) -> vec3<f32> {
    let a = 2.51;
    let b = 0.03;
    let c = 2.43;
    let d = 0.59;
    let e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), vec3<f32>(0.0), vec3<f32>(1.0));
}

@vertex
fn vs_pri(in: VsIn) -> VsOut {
    let center = in.pos_radius.xyz;
    let radius = in.pos_radius.w;
    let dir = normalize(in.dir_aspect.xyz);
    let aspect = in.dir_aspect.w;
    let kind = in.params.z;
    let radial_t = in.params.w;

    let to_cam = normalize(-center);
    var side = cross(dir, to_cam);
    if (dot(side, side) < 1e-6) {
        side = normalize(cross(dir, u.up_dir.xyz));
    } else {
        side = normalize(side);
    }

    var world_p: vec3<f32>;
    if (kind > 1.5) {
        // Curved vacuum exhaust plume slice: soft transverse Gaussian disc.
        world_p = center + dir * (in.corner.x * radius * aspect) + side * (in.corner.y * radius);
    } else if (kind > 0.5) {
        // Varied-width soft dusty grit card aligned along lunar ballistic velocity.
        world_p = center + dir * (in.corner.x * radius * aspect) + side * (in.corner.y * radius * 0.42);
    } else {
        // Billowing dust puff / grazing veil card.
        world_p = center + dir * (in.corner.x * radius * aspect) + side * (in.corner.y * radius * 0.45);
    }

    var col: vec3<f32>;
    if (kind > 1.5) {
        // Delicate pale-cool-white core -> ultra-faint ionized pale-amber/blue edge haze.
        let core_tint = mix(vec3<f32>(0.96, 0.92, 0.86), vec3<f32>(0.76, 0.84, 0.96), radial_t);
        col = tonemap_filmic_pri(core_tint * (0.48 + 0.42 * (1.0 - radial_t)) * u.params.x * 0.34);
    } else {
        // Muted dusty lunar-gray regolith haze (matches lit regolith, NOT pure 255 white).
        let sun_elev = max(dot(normalize(u.up_dir.xyz), normalize(u.sun_dir.xyz)), 0.08);
        let scatter = in.params.y;
        let base_dust = vec3<f32>(0.118, 0.116, 0.113);
        // Warm amber-white nozzle impingement glow inside the churned dust core.
        let core_w = (1.0 - radial_t) * (1.0 - radial_t);
        let glow_inner = vec3<f32>(1.0, 0.80, 0.56) * u.params.z * core_w * 0.22;
        let sun_lit = base_dust * (u.params.y + (1.0 - u.params.y) * (0.45 + 0.95 * sun_elev) * scatter) * 1.65;
        col = tonemap_filmic_pri((sun_lit + glow_inner) * u.params.x);
    }

    var out: VsOut;
    out.clip = u.view_proj * vec4<f32>(world_p, 1.0);
    out.uv = in.uv;
    out.color_alpha = vec4<f32>(col, in.params.x);
    out.kind_rt = vec2<f32>(kind, radial_t);
    return out;
}

@fragment
fn fs_pri(in: VsOut) -> @location(0) vec4<f32> {
    let r2 = dot(in.uv, in.uv);
    if (r2 >= 1.0) {
        discard;
    }
    let kind = in.kind_rt.x;
    if (kind > 1.5) {
        // Squared transverse Gaussian feathering + soft axial falloff -> zero razor-sharp cone edges.
        let trans_gauss = exp(-in.uv.y * in.uv.y * 5.8);
        let axial_soft = (1.0 - in.uv.x * in.uv.x);
        let radial_edge = pow(1.0 - r2, 2.25);
        let a = clamp(in.color_alpha.a * trans_gauss * axial_soft * radial_edge, 0.0, 0.45);
        if (a < 0.001) {
            discard;
        }
        // Subtle ionized pale-amber/blue edge shift at outer transverse fringes.
        let edge_tint = mix(vec3<f32>(1.0, 1.0, 1.0), vec3<f32>(0.82, 0.88, 1.02), abs(in.uv.y));
        // Premultiplied additive emission (alpha=0 -> dst + emissive*a, zero horizon-line step!).
        return vec4<f32>(in.color_alpha.rgb * edge_tint * a, 0.0);
    }

    var falloff: f32;
    if (kind > 0.5) {
        // Soft dusty ballistic grit card
        let along = (1.0 - in.uv.x * in.uv.x);
        let across = exp(-in.uv.y * in.uv.y * 3.2);
        falloff = along * across * (1.0 - r2);
    } else {
        // Billowing domain-warped dust puff / veil card with subtle internal fBm-like variation
        let wisp = 0.78 + 0.22 * sin(in.uv.x * 4.2 + in.uv.y * 3.1) * cos(in.uv.y * 3.7 - in.uv.x * 2.3);
        falloff = pow(1.0 - r2, 2.1) * wisp;
    }
    let a = clamp(in.color_alpha.a * falloff, 0.0, 0.82);
    if (a < 0.002) {
        discard;
    }
    // Premultiplied alpha-blended dust scattering (genuinely veils footpads, struts & rocks).
    return vec4<f32>(in.color_alpha.rgb * a, a);
}
"#;

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_state(hat_m: f32, throttle: f32, cutoff_s: f32) -> PriDustState {
        PriDustState {
            hat_m,
            throttle,
            thrust_n: 3100.0 * throttle,
            nozzle_origin_cam: Vec3::new(0.0, hat_m + 0.65, -15.0),
            thrust_dir_world: -Vec3::Y,
            hit_point_cam: Vec3::new(0.0, 0.0, -15.0),
            hit_normal: Vec3::Y,
            sun_dir: Vec3::new(0.5, 0.25, 0.8).normalize(),
            exposure: 3.16,
            ambient: 0.0083,
            time_since_cutoff_s: cutoff_s,
            pad_contact_load_n: 0.0,
        }
    }

    #[test]
    fn pri_dust_gates_strictly_below_40m_and_throttle_above_005() {
        assert_eq!(sample_state(40.0, 0.8, 0.0).active_drive(), 0.0);
        assert_eq!(sample_state(100_000.0, 1.0, 0.0).active_drive(), 0.0);
        assert_eq!(sample_state(5.0, 0.04, 0.0).active_drive(), 0.0);
        assert!(sample_state(10.0, 0.65, 0.0).active_drive() > 0.2);
        assert!(sample_state(2.0, 0.60, 0.0).ground_glow_intensity() > sample_state(10.0, 0.65, 0.0).ground_glow_intensity());
    }

    #[test]
    fn pri_dust_clears_out_rapidly_after_engine_cutoff() {
        let burning = sample_state(2.0, 0.60, 0.0).active_drive();
        let after_05s = sample_state(2.0, 0.0, 0.5).active_drive();
        let after_15s = sample_state(2.0, 0.0, 1.5).active_drive();
        let after_25s = sample_state(2.0, 0.0, 2.5).active_drive();
        assert!(burning > 0.30);
        assert!(after_05s < burning * 0.25, "t=0.5s should drain rapidly: {after_05s} vs {burning}");
        assert!(after_15s < 0.01, "t=1.5s should be nearly cleared: {after_15s}");
        assert_eq!(after_25s, 0.0, "t=2.5s should be fully cleared");
    }
}
