//! Step 8: Long-range terrain self-shadowing via sparse DEM horizon map.
//!
//! Compute pass over the active toroidal L4–L7 height pyramid casting 8–16
//! exponentially spaced radial march steps per texel toward the sun azimuth
//! (Low 8 / Medium 12 / High 16), storing the max horizon elevation angle (rad).
//!
//! Uses incremental invalidation: recomputes only when the lander/camera crosses
//! a movement threshold or sun azimuth changes past epsilon (zero per-frame
//! full-pyramid recompute).

use bytemuck::{Pod, Zeroable};
use wgpu::util::DeviceExt;

use crate::QualityTier;

/// Horizon map texels per toroidal tile (64x64 covers 256x256 height tile at 4x4 spacing).
pub const HORIZON_TILE_DIM: u32 = 96;
/// Inclusive toroidal levels covered by the horizon pyramid: L4, L5, L6, L7 (4 levels, 2x2 grid).
pub const HORIZON_MIN_LEVEL: i32 = 4;
pub const HORIZON_MAX_LEVEL: i32 = 7;

/// Tier-scaled radial march step count per texel (Low 8, Medium 12, High 16).
pub const fn horizon_steps_for_tier(tier: QualityTier) -> u32 {
    match tier {
        QualityTier::Low => 8,
        QualityTier::Medium => 12,
        QualityTier::High => 16,
    }
}

/// Incremental invalidation cache for the sparse DEM horizon map.
#[derive(Clone, Debug)]
pub struct HorizonMapCache {
    pub movement_threshold_m: f64,
    pub sun_epsilon_rad: f32,
    last_camera_world: Option<[f64; 3]>,
    last_sun_dir: Option<[f32; 3]>,
    last_steps: u32,
    last_ring: i32,
    last_faces_packed: u32,
    pub recompute_count: u64,
}

impl Default for HorizonMapCache {
    fn default() -> Self {
        Self {
            movement_threshold_m: 25.0,
            // ~0.25 degrees sun azimuth/elevation epsilon
            sun_epsilon_rad: 0.25_f32.to_radians(),
            last_camera_world: None,
            last_sun_dir: None,
            last_steps: 0,
            last_ring: 0,
            last_faces_packed: 0,
            recompute_count: 0,
        }
    }
}

impl HorizonMapCache {
    pub fn new(movement_threshold_m: f64, sun_epsilon_deg: f32) -> Self {
        Self {
            movement_threshold_m: movement_threshold_m.max(0.1),
            sun_epsilon_rad: sun_epsilon_deg.max(0.01).to_radians(),
            ..Default::default()
        }
    }

    /// Returns true iff the horizon map must be recomputed (initial frame, camera moved past
    /// threshold, sun direction shifted past epsilon, or tier/ring/resident faces changed).
    pub fn needs_recompute(
        &self,
        camera_world: [f64; 3],
        sun_dir: [f32; 3],
        steps: u32,
        ring: i32,
        faces_packed: u32,
    ) -> bool {
        let (Some(prev_cam), Some(prev_sun)) = (self.last_camera_world, self.last_sun_dir) else {
            return true;
        };
        if steps != self.last_steps || ring != self.last_ring || faces_packed != self.last_faces_packed {
            return true;
        }
        let dx = camera_world[0] - prev_cam[0];
        let dy = camera_world[1] - prev_cam[1];
        let dz = camera_world[2] - prev_cam[2];
        let moved_m = (dx * dx + dy * dy + dz * dz).sqrt();
        // Scale threshold gently with altitude so high-altitude flight doesn't thrash every 25 m.
        let r = (camera_world[0] * camera_world[0]
            + camera_world[1] * camera_world[1]
            + camera_world[2] * camera_world[2])
            .sqrt();
        let alt_m = (r - 1_737_400.0).max(0.0);
        let prev_r = (prev_cam[0] * prev_cam[0] + prev_cam[1] * prev_cam[1] + prev_cam[2] * prev_cam[2]).sqrt();
        let prev_alt_m = (prev_r - 1_737_400.0).max(0.0);
        if (alt_m < 40_000.0) != (prev_alt_m < 40_000.0) {
            return true;
        }
        // Horizon map toroidal tiles are 10.66 km (L8) to 85.3 km (L5); 0.25 * alt stays well inside one L8 tile while avoiding every-frame recomputes during PDI braking.
        let eff_thresh = self.movement_threshold_m.max(alt_m * 0.25);
        if moved_m >= eff_thresh {
            return true;
        }
        let l1 = (sun_dir[0] * sun_dir[0] + sun_dir[1] * sun_dir[1] + sun_dir[2] * sun_dir[2]).sqrt().max(1e-6);
        let l2 = (prev_sun[0] * prev_sun[0] + prev_sun[1] * prev_sun[1] + prev_sun[2] * prev_sun[2]).sqrt().max(1e-6);
        let dot = ((sun_dir[0] * prev_sun[0] + sun_dir[1] * prev_sun[1] + sun_dir[2] * prev_sun[2]) / (l1 * l2))
            .clamp(-1.0, 1.0);
        let ang = dot.acos();
        ang >= self.sun_epsilon_rad
    }

    pub fn mark_computed(
        &mut self,
        camera_world: [f64; 3],
        sun_dir: [f32; 3],
        steps: u32,
        ring: i32,
        faces_packed: u32,
    ) {
        self.last_camera_world = Some(camera_world);
        self.last_sun_dir = Some(sun_dir);
        self.last_steps = steps;
        self.last_ring = ring;
        self.last_faces_packed = faces_packed;
        self.recompute_count += 1;
    }
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct HorizonUniforms {
    camera_pos_world: [f32; 4], // xyz = camera_pos_world_f32, w = ring as f32
    sun_dir_world: [f32; 4],    // xyz = normalized sun dir, w = steps as f32
    faces_packed: u32,
    face_count: u32,
    ring_i32: i32,
    base_level: u32,
}

pub struct HorizonMapGpu {
    pub texture: wgpu::Texture,
    pub view: wgpu::TextureView,
    pub width: u32,
    pub height: u32,
    pub steps: u32,
}

/// Create a 1x1 dummy Rgba32Float horizon texture initialized to (-1.5 rad, 0.0055 rad, 0, 0) (always lit).
pub fn create_dummy_horizon_view(device: &wgpu::Device, queue: &wgpu::Queue) -> wgpu::TextureView {
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("horizon-map-dummy"),
        size: wgpu::Extent3d {
            width: 1,
            height: 1,
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba32Float,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    let val: [f32; 4] = [-1.5, 0.0055, 0.0, 0.0];
    queue.write_texture(
        wgpu::TexelCopyTextureInfo {
            texture: &tex,
            mip_level: 0,
            origin: wgpu::Origin3d::ZERO,
            aspect: wgpu::TextureAspect::All,
        },
        bytemuck::bytes_of(&val),
        wgpu::TexelCopyBufferLayout {
            offset: 0,
            bytes_per_row: Some(16),
            rows_per_image: Some(1),
        },
        wgpu::Extent3d {
            width: 1,
            height: 1,
            depth_or_array_layers: 1,
        },
    );
    tex.create_view(&wgpu::TextureViewDescriptor::default())
}

/// Dispatch the GPU compute pass over the active toroidal L4–L7 height pyramid.
#[allow(clippy::too_many_arguments)]
pub fn compute_horizon_map(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    height_atlas_view: &wgpu::TextureView,
    camera_world: [f64; 3],
    sun_dir: [f32; 3],
    tier: QualityTier,
    ring: i32,
    faces_packed: u32,
    cache: &mut HorizonMapCache,
) -> HorizonMapGpu {
    let steps = horizon_steps_for_tier(tier);
    let cam_alt_m = ((camera_world[0] * camera_world[0] + camera_world[1] * camera_world[1] + camera_world[2] * camera_world[2]).sqrt() - 1_737_400.0).max(0.0);
    let base_level: u32 = if cam_alt_m < 40_000.0 { 5 } else { 4 };
    let face_count = ((faces_packed >> 9) & 7).max(1);
    let width = face_count * 2 * (ring as u32) * HORIZON_TILE_DIM;
    let height = 2 * (ring as u32) * HORIZON_TILE_DIM;

    let texture = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("horizon-map-l4-l7"),
        size: wgpu::Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba32Float,
        usage: wgpu::TextureUsages::STORAGE_BINDING | wgpu::TextureUsages::TEXTURE_BINDING,
        view_formats: &[],
    });
    let view = texture.create_view(&wgpu::TextureViewDescriptor::default());

    let slen = (sun_dir[0] * sun_dir[0] + sun_dir[1] * sun_dir[1] + sun_dir[2] * sun_dir[2])
        .sqrt()
        .max(1e-6);
    let sun_n = [sun_dir[0] / slen, sun_dir[1] / slen, sun_dir[2] / slen];

    if cache.needs_recompute(camera_world, sun_n, steps, ring, faces_packed) {
        let u = HorizonUniforms {
            camera_pos_world: [
                camera_world[0] as f32,
                camera_world[1] as f32,
                camera_world[2] as f32,
                ring as f32,
            ],
            sun_dir_world: [sun_n[0], sun_n[1], sun_n[2], steps as f32],
            faces_packed,
            face_count,
            ring_i32: ring,
            base_level,
        };
        let ubuf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("horizon-uniforms"),
            contents: bytemuck::bytes_of(&u),
            usage: wgpu::BufferUsages::UNIFORM,
        });

        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("horizon-map-compute"),
            source: wgpu::ShaderSource::Wgsl(std::borrow::Cow::Borrowed(HORIZON_COMPUTE_WGSL)),
        });

        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("horizon-bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: false },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::StorageTexture {
                        access: wgpu::StorageTextureAccess::WriteOnly,
                        format: wgpu::TextureFormat::Rgba32Float,
                        view_dimension: wgpu::TextureViewDimension::D2,
                    },
                    count: None,
                },
            ],
        });

        let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("horizon-bg"),
            layout: &bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: ubuf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(height_atlas_view),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::TextureView(&view),
                },
            ],
        });

        let pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("horizon-pl"),
            bind_group_layouts: &[&bgl],
            push_constant_ranges: &[],
        });
        let pipe = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("horizon-pipe"),
            layout: Some(&pl),
            module: &shader,
            entry_point: Some("cs_horizon"),
            compilation_options: Default::default(),
            cache: None,
        });

        let t0 = std::time::Instant::now();
        let mut enc = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("horizon-enc"),
        });
        {
            let mut cpass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("horizon-pass"),
                timestamp_writes: None,
            });
            cpass.set_pipeline(&pipe);
            cpass.set_bind_group(0, &bg, &[]);
            cpass.dispatch_workgroups(width.div_ceil(8), height.div_ceil(8), 1);
        }
        queue.submit(std::iter::once(enc.finish()));
        device.poll(wgpu::Maintain::Wait);
        cache.mark_computed(camera_world, sun_n, steps, ring, faces_packed);
        eprintln!(
            "horizon map L{}-L{} computed: {}x{} faces={} ring={} steps={} (tier={}) in {:.1} ms (recomputes={})",
            base_level,
            base_level + 3,
            width,
            height,
            face_count,
            ring,
            steps,
            tier.as_str(),
            t0.elapsed().as_secs_f64() * 1e3,
            cache.recompute_count
        );
    }

    HorizonMapGpu {
        texture,
        view,
        width,
        height,
        steps,
    }
}


/// Persistent GPU compute pipeline + cached texture for the L4–L7 horizon map.
/// Compiles `HORIZON_COMPUTE_WGSL` once and re-dispatches only when `HorizonMapCache` invalidates.
pub struct HorizonMapRunner {
    bgl: wgpu::BindGroupLayout,
    pipeline: wgpu::ComputePipeline,
    ubuf: wgpu::Buffer,
    texture: Option<wgpu::Texture>,
    view: Option<wgpu::TextureView>,
    width: u32,
    height: u32,
    pub cache: HorizonMapCache,
}

impl HorizonMapRunner {
    pub fn new(device: &wgpu::Device) -> Self {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("horizon-map-compute-cached"),
            source: wgpu::ShaderSource::Wgsl(std::borrow::Cow::Borrowed(HORIZON_COMPUTE_WGSL)),
        });
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("horizon-bgl-cached"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: false },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::StorageTexture {
                        access: wgpu::StorageTextureAccess::WriteOnly,
                        format: wgpu::TextureFormat::Rgba32Float,
                        view_dimension: wgpu::TextureViewDimension::D2,
                    },
                    count: None,
                },
            ],
        });
        let pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("horizon-pl-cached"),
            bind_group_layouts: &[&bgl],
            push_constant_ranges: &[],
        });
        let pipeline = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("horizon-pipe-cached"),
            layout: Some(&pl),
            module: &shader,
            entry_point: Some("cs_horizon"),
            compilation_options: Default::default(),
            cache: None,
        });
        let ubuf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("horizon-uniforms-cached"),
            size: std::mem::size_of::<HorizonUniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        Self {
            bgl,
            pipeline,
            ubuf,
            texture: None,
            view: None,
            width: 0,
            height: 0,
            cache: HorizonMapCache::default(),
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn ensure_updated(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        height_atlas_view: &wgpu::TextureView,
        camera_world: [f64; 3],
        sun_dir: [f32; 3],
        tier: QualityTier,
        ring: i32,
        faces_packed: u32,
    ) -> &wgpu::TextureView {
        let steps = horizon_steps_for_tier(tier);
        let cam_alt_m = ((camera_world[0] * camera_world[0]
            + camera_world[1] * camera_world[1]
            + camera_world[2] * camera_world[2])
            .sqrt()
            - 1_737_400.0)
            .max(0.0);
        let base_level: u32 = if cam_alt_m < 40_000.0 { 5 } else { 4 };
        let face_count = ((faces_packed >> 9) & 7).max(1);
        let width = face_count * 2 * (ring as u32) * HORIZON_TILE_DIM;
        let height = 2 * (ring as u32) * HORIZON_TILE_DIM;

        let resized = self.texture.is_none() || self.width != width || self.height != height;
        if resized {
            let texture = device.create_texture(&wgpu::TextureDescriptor {
                label: Some("horizon-map-l4-l7-cached"),
                size: wgpu::Extent3d {
                    width,
                    height,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: wgpu::TextureFormat::Rgba32Float,
                usage: wgpu::TextureUsages::STORAGE_BINDING | wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            });
            let view = texture.create_view(&wgpu::TextureViewDescriptor::default());
            self.texture = Some(texture);
            self.view = Some(view);
            self.width = width;
            self.height = height;
        }

        let slen = (sun_dir[0] * sun_dir[0] + sun_dir[1] * sun_dir[1] + sun_dir[2] * sun_dir[2])
            .sqrt()
            .max(1e-6);
        let sun_n = [sun_dir[0] / slen, sun_dir[1] / slen, sun_dir[2] / slen];

        if resized || self.cache.needs_recompute(camera_world, sun_n, steps, ring, faces_packed) {
            let u = HorizonUniforms {
                camera_pos_world: [
                    camera_world[0] as f32,
                    camera_world[1] as f32,
                    camera_world[2] as f32,
                    ring as f32,
                ],
                sun_dir_world: [sun_n[0], sun_n[1], sun_n[2], steps as f32],
                faces_packed,
                face_count,
                ring_i32: ring,
                base_level,
            };
            queue.write_buffer(&self.ubuf, 0, bytemuck::bytes_of(&u));
            let view_ref = self.view.as_ref().unwrap();
            let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("horizon-bg-cached"),
                layout: &self.bgl,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: self.ubuf.as_entire_binding(),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::TextureView(height_atlas_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: wgpu::BindingResource::TextureView(view_ref),
                    },
                ],
            });
            let mut enc = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("horizon-enc-cached"),
            });
            {
                let mut cpass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor {
                    label: Some("horizon-pass-cached"),
                    timestamp_writes: None,
                });
                cpass.set_pipeline(&self.pipeline);
                cpass.set_bind_group(0, &bg, &[]);
                cpass.dispatch_workgroups(width.div_ceil(8), height.div_ceil(8), 1);
            }
            queue.submit(std::iter::once(enc.finish()));
            self.cache.mark_computed(camera_world, sun_n, steps, ring, faces_packed);
        }
        self.view.as_ref().unwrap()
    }
}

const HORIZON_COMPUTE_WGSL: &str = r#"
struct HorizonUniforms {
    camera_pos_world: vec4<f32>,
    sun_dir_world: vec4<f32>,
    faces_packed: u32,
    face_count: u32,
    ring_i32: i32,
    base_level: u32,
};

@group(0) @binding(0) var<uniform> u: HorizonUniforms;
@group(0) @binding(1) var height_tex: texture_2d<f32>;
@group(0) @binding(2) var horizon_out: texture_storage_2d<rgba32float, write>;

const MOON_RADIUS_M: f32 = 1737400.0;
const HALF_PI_R: f32 = 2729099.5; // (pi/2) * 1737400.0

fn tor_face_of(p: vec3<f32>) -> i32 {
    let ax = abs(p.x);
    let ay = abs(p.y);
    let az = abs(p.z);
    if (ax >= ay && ax >= az) {
        return select(1, 0, p.x > 0.0);
    }
    if (ay >= ax && ay >= az) {
        return select(3, 2, p.y > 0.0);
    }
    return select(5, 4, p.z > 0.0);
}

fn tor_face_uv(face: i32, p: vec3<f32>) -> vec2<f32> {
    let ax = max(abs(p.x), 1e-6);
    let ay = max(abs(p.y), 1e-6);
    let az = max(abs(p.z), 1e-6);
    var uc = 0.0;
    var vc = 0.0;
    switch face {
        case 0: { uc = -p.z / ax; vc = p.y / ax; }
        case 1: { uc = p.z / ax; vc = p.y / ax; }
        case 2: { uc = p.x / ay; vc = -p.z / ay; }
        case 3: { uc = p.x / ay; vc = p.z / ay; }
        case 4: { uc = p.x / az; vc = p.y / az; }
        default: { uc = -p.x / az; vc = p.y / az; }
    }
    return vec2<f32>((uc + 1.0) * 0.5, (1.0 - vc) * 0.5);
}

fn tor_uv_to_dir(face: i32, uv: vec2<f32>) -> vec3<f32> {
    let uc = uv.x * 2.0 - 1.0;
    let vc = 1.0 - uv.y * 2.0;
    var d = vec3<f32>(0.0);
    switch face {
        case 0: { d = vec3<f32>(1.0, vc, -uc); }
        case 1: { d = vec3<f32>(-1.0, vc, uc); }
        case 2: { d = vec3<f32>(uc, 1.0, -vc); }
        case 3: { d = vec3<f32>(uc, -1.0, vc); }
        case 4: { d = vec3<f32>(uc, vc, 1.0); }
        default: { d = vec3<f32>(-uc, vc, -1.0); }
    }
    return normalize(d);
}

fn tor_face_slot(face: i32) -> i32 {
    let count = i32(u.face_count);
    for (var i = 0; i < count; i++) {
        let f = i32((u.faces_packed >> u32(i * 3)) & 7u);
        if (f == face) {
            return i;
        }
    }
    return -1;
}

fn tor_origin(cam_tile: i32, n: i32, ring: i32) -> i32 {
    if (n <= ring) {
        return 0;
    }
    return clamp(cam_tile - ring / 2, 0, n - ring);
}

fn height_texel(level: i32, face_slot: i32, slot: vec2<i32>, local_apron: vec2<i32>) -> f32 {
    let ring = u.ring_i32;
    let level_w = 3 * ring * 264;
    let c = vec2<i32>(
        face_slot * level_w + (level % 3) * ring * 264 + slot.x * 264 + clamp(local_apron.x, 0, 263),
        (level / 3) * ring * 264 + slot.y * 264 + clamp(local_apron.y, 0, 263),
    );
    let rg = textureLoad(height_tex, c, 0).rg;
    let val = round(rg.r * 255.0) + round(rg.g * 255.0) * 256.0;
    return val * (20000.0 / 65535.0) - 10000.0;
}

fn height_bilinear(level: i32, face_slot: i32, slot: vec2<i32>, local_px: vec2<f32>) -> f32 {
    let xy = local_px + vec2<f32>(4.0) - vec2<f32>(0.5);
    let base = vec2<i32>(i32(floor(xy.x)), i32(floor(xy.y)));
    let f = xy - vec2<f32>(base);
    let h00 = height_texel(level, face_slot, slot, base);
    let h10 = height_texel(level, face_slot, slot, base + vec2<i32>(1, 0));
    let h01 = height_texel(level, face_slot, slot, base + vec2<i32>(0, 1));
    let h11 = height_texel(level, face_slot, slot, base + vec2<i32>(1, 1));
    return mix(mix(h00, h10, f.x), mix(h01, h11, f.x), f.y);
}

// Sample height at world unit direction p_dir starting from max_level downward to L0.
fn sample_pyramid_height(p_dir: vec3<f32>, max_level: i32) -> f32 {
    let face = tor_face_of(p_dir);
    let fslot = tor_face_slot(face);
    if (fslot < 0) {
        return -99999.0;
    }
    let uv = tor_face_uv(face, p_dir);
    let cam = u.camera_pos_world.xyz;
    let cuv = tor_face_uv(face, cam);
    let ring = u.ring_i32;

    for (var l = max_level; l >= 0; l--) {
        let n = i32(1u << u32(l));
        let px = clamp(uv, vec2<f32>(0.0), vec2<f32>(0.999999)) * f32(n * 256);
        let tile = vec2<i32>(i32(floor(px.x / 256.0)), i32(floor(px.y / 256.0)));
        let ct = vec2<i32>(
            clamp(i32(cuv.x * f32(n)), 0, n - 1),
            clamp(i32(cuv.y * f32(n)), 0, n - 1),
        );
        let org = vec2<i32>(tor_origin(ct.x, n, ring), tor_origin(ct.y, n, ring));
        let span = min(ring, n);
        if (tile.x >= org.x && tile.y >= org.y && tile.x < org.x + span && tile.y < org.y + span) {
            let local_px = px - vec2<f32>(tile) * 256.0;
            let slot = vec2<i32>(tile.x % ring, tile.y % ring);
            return height_bilinear(l, fslot, slot, local_px);
        }
    }
    return -99999.0;
}

@compute @workgroup_size(8, 8, 1)
fn cs_horizon(@builtin(global_invocation_id) gid: vec3<u32>) {
    let dims = textureDimensions(horizon_out);
    if (gid.x >= dims.x || gid.y >= dims.y) {
        return;
    }
    let ring = u.ring_i32;
    let tile_dim = 96;
    let level_px = ring * tile_dim;
    let face_w = 2 * level_px;

    let gx = i32(gid.x);
    let gy = i32(gid.y);
    let face_slot = gx / face_w;
    if (face_slot >= i32(u.face_count)) {
        textureStore(horizon_out, vec2<i32>(gx, gy), vec4<f32>(-1.5, 0.0, 0.0, 0.0));
        return;
    }
    let face = i32((u.faces_packed >> u32(face_slot * 3)) & 7u);
    let fx = gx - face_slot * face_w;
    let lx = fx / level_px;
    let ly = gy / level_px;
    let level = i32(u.base_level) + ly * 2 + lx; // L5..L8 (<40km) or L4..L7 (>=40km)

    let in_lx = fx - lx * level_px;
    let in_ly = gy - ly * level_px;
    let slot = vec2<i32>(in_lx / tile_dim, in_ly / tile_dim);
    let tx = in_lx - slot.x * tile_dim;
    let ty = in_ly - slot.y * tile_dim;

    let n = i32(1u << u32(level));
    let cam = u.camera_pos_world.xyz;
    let cuv = tor_face_uv(face, cam);
    let ct = vec2<i32>(
        clamp(i32(cuv.x * f32(n)), 0, n - 1),
        clamp(i32(cuv.y * f32(n)), 0, n - 1),
    );
    let org = vec2<i32>(tor_origin(ct.x, n, ring), tor_origin(ct.y, n, ring));
    let span = min(ring, n);

    let tile_x = org.x + ((slot.x - (org.x % ring) + ring) % ring);
    let tile_y = org.y + ((slot.y - (org.y % ring) + ring) % ring);
    if (tile_x >= org.x + span || tile_y >= org.y + span) {
        textureStore(horizon_out, vec2<i32>(gx, gy), vec4<f32>(-1.5, 0.0, 0.0, 0.0));
        return;
    }

    let local_px = (vec2<f32>(f32(tx), f32(ty)) + vec2<f32>(0.5)) * (256.0 / 96.0);
    let n_face = f32(n * 256);
    let uv = (vec2<f32>(f32(tile_x), f32(tile_y)) * 256.0 + local_px) / n_face;
    let p_dir = tor_uv_to_dir(face, uv);
    let h0 = height_bilinear(level, face_slot, slot, local_px);

    let sun = normalize(u.sun_dir_world.xyz);
    let sun_proj = sun - p_dir * dot(sun, p_dir);
    let sun_proj_len = length(sun_proj);
    if (sun_proj_len < 1e-5) {
        textureStore(horizon_out, vec2<i32>(gx, gy), vec4<f32>(-1.5, 0.0, 0.0, 0.0));
        return;
    }
    let sun_tang = sun_proj / sun_proj_len;

    let steps = u32(clamp(u.sun_dir_world.w, 8.0, 16.0));
    let texel_m = HALF_PI_R / n_face;
    let d_min = texel_m * 0.75;
    let d_max = texel_m * 110.0;
    let ratio = d_max / d_min;

    var max_elev = -1.5;
    var best_d_m = d_min;
    for (var k = 0u; k < steps; k++) {
        let t = f32(k) / f32(max(steps - 1u, 1u));
        let d_m = d_min * pow(ratio, t);
        let p_s = normalize(p_dir + sun_tang * (d_m / MOON_RADIUS_M));
        let h_s = sample_pyramid_height(p_s, level);
        if (h_s > -90000.0) {
            // Lunar spherical curvature drop over horizontal march distance d_m.
            let curv_drop = (d_m * d_m) / (2.0 * MOON_RADIUS_M);
            let dh = (h_s - h0) - curv_drop;
            let elev = atan2(dh, d_m);
            if (elev > max_elev) {
                max_elev = elev;
                best_d_m = d_m;
            }
        }
    }

    // Distance-proportional penumbra half-angle (rad):
    // 0.00465 rad (0.53 deg solar disc half-angle) + modest distance-proportional softness for km-scale ridges
    // so far mountain/crater-rim shadows soften over d_occl * tan(0.53 deg) while local shadows stay crisp.
    let penumbra_rad = 0.00465 + 0.011 * smoothstep(250.0, 5000.0, best_d_m);
    textureStore(horizon_out, vec2<i32>(gx, gy), vec4<f32>(max_elev, penumbra_rad, best_d_m, 0.0));
}
"#;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tier_scales_horizon_march_steps() {
        assert_eq!(horizon_steps_for_tier(QualityTier::Low), 8);
        assert_eq!(horizon_steps_for_tier(QualityTier::Medium), 12);
        assert_eq!(horizon_steps_for_tier(QualityTier::High), 16);
    }

    #[test]
    fn incremental_invalidation_skips_within_epsilon_and_recomputes_on_threshold() {
        let mut cache = HorizonMapCache::new(25.0, 0.25);
        let cam0 = [0.0, 0.0, 1_737_400.0];
        let sun0 = [0.9659, 0.0, 0.2588]; // 15 deg elev
        let faces = 0x83fd_u32;

        // First frame must compute
        assert!(cache.needs_recompute(cam0, sun0, 12, 8, faces));
        cache.mark_computed(cam0, sun0, 12, 8, faces);
        assert_eq!(cache.recompute_count, 1);

        // Zero movement & zero sun change -> no recompute
        assert!(!cache.needs_recompute(cam0, sun0, 12, 8, faces));

        // Small movement (10 m < 25 m) and tiny sun shift (0.1 deg < 0.25 deg) -> no recompute
        let cam_small = [10.0, 0.0, 1_737_400.0];
        let da = 0.1_f32.to_radians();
        let sun_small = [
            sun0[0] * da.cos() - sun0[1] * da.sin(),
            sun0[0] * da.sin() + sun0[1] * da.cos(),
            sun0[2],
        ];
        assert!(!cache.needs_recompute(cam_small, sun_small, 12, 8, faces));

        // Movement >= 25 m -> triggers recompute
        let cam_far = [30.0, 0.0, 1_737_400.0];
        assert!(cache.needs_recompute(cam_far, sun0, 12, 8, faces));

        // Sun azimuth shift >= 0.25 deg -> triggers recompute
        let da_big = 0.4_f32.to_radians();
        let sun_big = [
            sun0[0] * da_big.cos() - sun0[1] * da_big.sin(),
            sun0[0] * da_big.sin() + sun0[1] * da_big.cos(),
            sun0[2],
        ];
        assert!(cache.needs_recompute(cam0, sun_big, 12, 8, faces));

        // Tier step count change -> triggers recompute
        assert!(cache.needs_recompute(cam0, sun0, 16, 8, faces));
    }

    #[test]
    fn horizon_cache_invalidates_across_40km_level_band_switch() {
        let mut cache = HorizonMapCache::default();
        let above = [1_737_400.0 + 40_100.0, 0.0, 0.0];
        let below = [1_737_400.0 + 39_900.0, 0.0, 0.0];
        let sun = [0.0, 1.0, 0.0];
        cache.mark_computed(above, sun, 12, 3, 1);
        assert!(cache.needs_recompute(below, sun, 12, 3, 1));
    }
}
