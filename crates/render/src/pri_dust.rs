//! Step 9b: Dedicated visual-only Plume–Regolith Interaction (PRI) & Lunar Dust System (< 40 m AGL).
//!
//! Strictly visual-only (non-coupled to rigid-body forces). Leaves accepted vacuum nozzle-glow
//! math in `plume.rs` (be5a9ac/4fa1f0a) untouched and keeps orbital / high-altitude views (>= 40 m)
//! strictly unaffected.
//!
//! Driven by live physics state: HAT (< 40 m), throttle (> 0.05), thrust_N, impingement hit point
//! & terrain normal (from `sim::terrain_eval`), and time since engine cutoff (rapid ballistic clear-out).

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
    /// Smoothly gated PRI intensity [0..1]: active only when HAT < 40 m and throttle > 0.05,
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
        // Stronger coupling below 12 m, peaking sharply at 1-4 m AGL.
        let alt_gain = alt_t.powf(1.15);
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
        // Normalized so HAT=2m gives strong glow (~1.0), HAT=10m gives visible pool (~0.28).
        let alt_fade = (1.0 - self.hat_m / PRI_MAX_HAT_M).clamp(0.0, 1.0);
        (self.throttle * (4.5 * inv_sq + 0.72 / h) * alt_fade).clamp(0.0, 1.4)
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
    /// Outward radial streak direction (unit) + stretch aspect ratio.
    pub dir_aspect: [f32; 4],
    /// x = opacity, y = sun forward/side scatter factor, z = kind (0=veil, 1=ballistic streak, 2=vacuum plume), w = radial_t.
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

/// Build all PRI visual instances (expanding vacuum plume cone + grazing radial dust veil +
/// high-speed ballistic radial grit/clod streaks). Visual-only, non-coupled.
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

    let close_boost = (1.0 - (state.hat_m / 12.0).clamp(0.0, 1.0)).powf(1.1);
    let r_ring = (1.55 + state.hat_m * 0.16).clamp(1.55, 4.2);
    let max_r = (11.0 + 13.0 * drive + 4.0 * close_boost).clamp(11.0, 24.0);

    let mut out = Vec::with_capacity(1100);

    // 1) Expanding translucent vacuum exhaust plume cone (soft feathered cool-white/pale-amber ionized haze).
    //    Spans from nozzle exit toward the surface; wide vacuum expansion, zero opaque cartoon jet.
    let cone_slices: u32 = 28;
    let plume_vec = state.hit_point_cam - state.nozzle_origin_cam;
    let plume_len = plume_vec.length().clamp(0.8, 18.0);
    let plume_axis = plume_vec / plume_len;
    for i in 0..cone_slices {
        let t = (i as f32 + 0.5) / (cone_slices as f32);
        // Concentrate visibility near nozzle & impingement expansion, rarefying smoothly with distance.
        let dist = t * plume_len.min(11.0);
        let pos = state.nozzle_origin_cam + plume_axis * dist;
        // Wide Prandtl-Meyer vacuum expansion envelope.
        let rad = 0.28 + dist * 0.42;
        let axial_fade = (-t * 2.2).exp() * (1.0 - t * 0.65);
        let opacity = (0.14 + 0.16 * close_boost) * axial_fade * state.throttle.clamp(0.0, 1.0);
        if opacity > 0.004 {
            out.push(PriInstance {
                pos_radius: [pos.x, pos.y, pos.z, rad],
                dir_aspect: [plume_axis.x, plume_axis.y, plume_axis.z, 1.35],
                params: [opacity, 1.0, 2.0, t],
            });
        }
    }

    // 2) Translucent grazing radial dust veil / sheet (2-6 deg above ground, hugging terrain contour).
    //    Strongly forward/side-scattered when lit by the Sun; partially obscures midground rocks/footpads < 10 m AGL.
    let veil_count: u32 = 340;
    for i in 0..veil_count {
        let u0 = hash_u32(i * 4 + 101);
        let u1 = hash_u32(i * 4 + 211);
        let u2 = hash_u32(i * 4 + 307);
        let u3 = hash_u32(i * 4 + 409);

        let ang = u0 * std::f32::consts::TAU;
        let base_radial = (east * ang.cos() + north * ang.sin()).normalize();
        // Asymmetric tilt sweep: more mass & reach downrange when engine is tilted.
        let downrange_align = base_radial.dot(tilt_dir);
        let asym = (1.0 + tilt_mag * 0.75 * downrange_align).max(0.35);

        let r_t = u1.powf(1.25);
        let r_m = r_ring + r_t * max_r * asym;
        // Strict low-angle grazing conical sheet (~1.5 to 3.5 deg loft; hugs regolith, zero horizon sky halo).
        let loft_tan = 0.022 + 0.036 * u2;
        let h_m = 0.06 + (r_m - r_ring).max(0.0) * loft_tan;
        let tang = up.cross(base_radial).normalize_or_zero();
        let jitter = tang * ((u3 - 0.5) * (1.2 + 2.4 * r_t));
        let pos = state.hit_point_cam + base_radial * r_m + jitter + up * h_m;

        // Broad, overlapping soft horizontal dust ribbons that thicken dramatically below 5 m AGL.
        let radius = (0.65 + 1.85 * r_t) * (0.75 + 0.50 * u3) * (0.85 + 0.40 * close_boost);
        let aspect = 2.4 + 2.2 * (1.0 - r_t * 0.35);
        let radial_fade = (1.0 - r_t).powf(1.55) * ((r_m - r_ring * 0.6) / 2.0).clamp(0.25, 1.0);
        let opacity = (0.24 + 0.22 * close_boost) * (0.65 + 0.35 * u2) * radial_fade * drive * asym.min(1.3);

        // Forward/side Mie-like lunar dust scattering phase.
        let sun_dot = base_radial.dot(state.sun_dir);
        let scatter = 0.55 + 0.75 * (0.5 + 0.5 * sun_dot).powf(1.4);

        out.push(PriInstance {
            pos_radius: [pos.x, pos.y, pos.z, radius],
            dir_aspect: [base_radial.x, base_radial.y, base_radial.z, aspect],
            params: [opacity.min(0.55), scatter, 0.0, r_t],
        });
    }

    // 3) High-speed ballistic radial streak particles (fine grit/clod streaks curving under lunar 1.624 m/s^2).
    let streak_count: u32 = 640;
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

        // Ballistic flight time t_flight along grazing launch trajectory.
        let v0 = (16.0 + 28.0 * u3) * (0.65 + 0.55 * drive) * asym;
        let launch_elev = (2.2 + 4.8 * u2).to_radians();
        let t_flight = u1.powf(1.15) * (max_r / v0.max(6.0));
        let r_m = r_ring + v0 * launch_elev.cos() * t_flight;
        // Parabolic gravity drop under 1.6242 m/s^2 (stays low, never billows upward).
        let h_m = (0.05 + v0 * launch_elev.sin() * t_flight - 0.5 * LUNAR_G_MPS2 * t_flight * t_flight).max(0.03);
        let pos = state.hit_point_cam + radial * r_m + up * h_m;

        // Instantaneous velocity direction for streak alignment.
        let vz = v0 * launch_elev.sin() - LUNAR_G_MPS2 * t_flight;
        let streak_dir = (radial * (v0 * launch_elev.cos()) + up * vz).normalize();

        let r_t = ((r_m - r_ring) / max_r).clamp(0.0, 1.0);
        let radius = (0.10 + 0.28 * u4) * (0.7 + 0.6 * close_boost);
        let aspect = 4.5 + 5.5 * (1.0 - r_t * 0.4);
        let fade = (1.0 - r_t).powf(1.15);
        let opacity = (0.30 + 0.26 * close_boost) * fade * drive;
        let sun_dot = radial.dot(state.sun_dir);
        let scatter = 0.65 + 0.65 * (0.5 + 0.5 * sun_dot);

        out.push(PriInstance {
            pos_radius: [pos.x, pos.y, pos.z, radius],
            dir_aspect: [streak_dir.x, streak_dir.y, streak_dir.z, aspect],
            params: [opacity.min(0.68), scatter, 1.0, r_t],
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

    Some(PriDustPass {
        pipeline,
        bind_group,
        mesh,
        instance_buffer,
        instance_count: instances.len() as u32,
    })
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
        // Expanding vacuum plume cone slice: camera-facing soft disc stretched along exhaust axis.
        world_p = center + dir * (in.corner.x * radius * aspect) + side * (in.corner.y * radius);
    } else if (kind > 0.5) {
        // High-speed ballistic streak: razor-thin stretched along velocity vector.
        world_p = center + dir * (in.corner.x * radius * aspect) + side * (in.corner.y * radius * 0.24);
    } else {
        // Grazing radial dust veil ribbon: broad, low-hugging translucent sheet.
        world_p = center + dir * (in.corner.x * radius * aspect) + side * (in.corner.y * radius * 0.48);
    }

    var col: vec3<f32>;
    if (kind > 1.5) {
        // Rarefied methane/LOX vacuum exhaust haze: faint cool-white / pale-amber ionized glow.
        let core_tint = mix(vec3<f32>(0.95, 0.88, 0.78), vec3<f32>(0.78, 0.85, 0.96), radial_t);
        col = tonemap_filmic_pri(core_tint * (0.55 + 0.45 * (1.0 - radial_t)) * u.params.x * 0.42);
    } else {
        // Sunlit + nozzle-illuminated lunar regolith dust haze (forward/side scattered milky-gray).
        let sun_elev = max(dot(normalize(u.up_dir.xyz), normalize(u.sun_dir.xyz)), 0.08);
        let scatter = in.params.y;
        let base_dust = vec3<f32>(0.155, 0.152, 0.148);
        // Inner impingement ring catches warm thruster glow; outer veil catches sunlit forward scatter.
        let glow_inner = vec3<f32>(1.0, 0.82, 0.60) * u.params.z * (1.0 - radial_t) * (1.0 - radial_t) * 0.18;
        let sun_lit = base_dust * (u.params.y + (1.0 - u.params.y) * (0.50 + 1.05 * sun_elev) * scatter) * 1.95;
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
    var falloff: f32;
    if (kind > 1.5) {
        // Soft feathered vacuum exhaust cone
        falloff = pow(1.0 - r2, 2.2);
    } else if (kind > 0.5) {
        // Crisp tapered ballistic grit streak
        let along = 1.0 - in.uv.x * in.uv.x;
        let across = exp(-in.uv.y * in.uv.y * 5.5);
        falloff = along * across;
    } else {
        // Soft layered grazing radial dust veil ribbon
        falloff = (1.0 - r2) * (1.0 - r2) * (0.75 + 0.25 * cos(in.uv.x * 3.14159));
    }
    let a = clamp(in.color_alpha.a * falloff, 0.0, 0.92);
    if (a < 0.002) {
        discard;
    }
    return vec4<f32>(in.color_alpha.rgb, a);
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
