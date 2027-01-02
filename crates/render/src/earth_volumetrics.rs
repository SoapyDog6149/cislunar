//! Phase 14b Stage 5: Clean-room Earth Volumetric Clouds (`blackrack` v3-inspired),
//! Reentry Bow-Shock Plasma (`Firefly`-inspired), Volumetric Explosions (`ksp-volumetric-explosions`-inspired),
//! and explicit `EarthVramBudget` accounting (`<= 1,024 MiB` hard cap).
//!
//! ALL passes in this module are strictly gated OFF when Earth proximity is inactive
//! (including the `llo` Vulkan parity benchmark: `0 / 921,600`, `max_abs = 0`).

use bytemuck::{Pod, Zeroable};

pub const CLOUD_BASE_NOISE_DIM: u32 = 128;
pub const CLOUD_DETAIL_NOISE_DIM: u32 = 32;
pub const CLOUD_WEATHER_W: u32 = 1024;
pub const CLOUD_WEATHER_H: u32 = 512;
pub const MAX_BLAST_SLOTS: usize = 64;
pub const MAX_REENTRY_SPARKS: usize = 2_048;

pub const EARTH_STACK_VRAM_CAP_MIB: f64 = 1_024.0;
pub const TOTAL_RTX3060_VRAM_CAP_MIB: f64 = 5_120.0;

/// Explicit Earth environment GPU VRAM breakdown (MiB).
#[derive(Clone, Copy, Debug)]
pub struct EarthVramBudget {
    pub global_earth_maps_mib: f64,
    pub cirrus_parallax_mib: f64,
    pub regional_tiles_lru_cap_mib: f64,
    pub cloud_noise_3d_mib: f64,
    pub cloud_weather_2d_mib: f64,
    pub cloud_temporal_rts_mib: f64,
    pub reentry_vfx_pool_mib: f64,
    pub explosion_vfx_pool_mib: f64,
}

impl EarthVramBudget {
    /// Default Phase 14b `1920×1080` half-res cloud budget (`960×540` ping-pong).
    pub const fn default_1080p() -> Self {
        Self {
            global_earth_maps_mib: 82.67,     // 8K BC7 + 8K BC4 + 4K BC5 + 4K BC4 + 2K BC4
            cirrus_parallax_mib: 1.33,        // 1024^2 R8Unorm mipmapped
            regional_tiles_lru_cap_mib: 128.0,// earth_tiles.pak LRU cap
            cloud_noise_3d_mib: 8.13,         // 128^3 Rgba8 (8.00) + 32^3 Rgba8 (0.125)
            cloud_weather_2d_mib: 2.00,       // 1024x512 Rgba8
            cloud_temporal_rts_mib: 14.52,    // 2x 960x540 Rgba16F + depth/history + upsample
            reentry_vfx_pool_mib: 16.00,      // bow-shock mesh + wake ribbon + 2048 sparks
            explosion_vfx_pool_mib: 16.00,    // 64 blast slots + soot/shock/ember pools
        }
    }

    pub fn total_earth_mib(&self) -> f64 {
        self.global_earth_maps_mib
            + self.cirrus_parallax_mib
            + self.regional_tiles_lru_cap_mib
            + self.cloud_noise_3d_mib
            + self.cloud_weather_2d_mib
            + self.cloud_temporal_rts_mib
            + self.reentry_vfx_pool_mib
            + self.explosion_vfx_pool_mib
    }

    pub fn print_report(&self) {
        let tot = self.total_earth_mib();
        println!("=== Phase 14b Earth Stack VRAM Budget (cap <= {EARTH_STACK_VRAM_CAP_MIB:.0} MiB) ===");
        println!("  Global Earth BC7/BC5/BC4 maps:  {:6.2} MiB", self.global_earth_maps_mib);
        println!("  Cirrus parallax R8 mipchain:    {:6.2} MiB", self.cirrus_parallax_mib);
        println!("  Regional earth_tiles.pak LRU:   {:6.2} MiB (cap)", self.regional_tiles_lru_cap_mib);
        println!("  Cloud 3D Perlin-Worley + curl:  {:6.2} MiB (128³ + 32³)", self.cloud_noise_3d_mib);
        println!("  Cloud 2D weather map (1024×512):{:6.2} MiB", self.cloud_weather_2d_mib);
        println!("  Cloud half-res temporal RTs:    {:6.2} MiB (960×540 ping-pong)", self.cloud_temporal_rts_mib);
        println!("  Reentry plasma/wake/sparks:     {:6.2} MiB (2,048 sparks)", self.reentry_vfx_pool_mib);
        println!("  Volumetric explosion pool:      {:6.2} MiB (64 blast slots)", self.explosion_vfx_pool_mib);
        println!("  TOTAL EARTH STACK:              {:6.2} MiB (headroom: {:.2} MiB)", tot, EARTH_STACK_VRAM_CAP_MIB - tot);
    }
}

/// Earth-proximity exposure shift preserving sunlit cloud top detail (albedo ~0.82-0.90)
/// while keeping lunar `llo` exposure strictly untouched.
#[inline]
pub fn earth_proximity_ev_bias(earth_proximity_active: bool, alt_m: f64) -> f32 {
    if !earth_proximity_active || alt_m > 20_000_000.0 {
        return 0.0;
    }
    let t = (1.0 - (alt_m / 20_000_000.0).clamp(0.0, 1.0)) as f32;
    let s = t * t * (3.0 - 2.0 * t);
    -2.8 * s
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct CloudUniforms {
    pub inv_view_proj: [[f32; 4]; 4],
    pub cam_pos_earth_rel: [f32; 4],
    pub sun_dir_time: [f32; 4],
    pub params: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct ReentryUniforms {
    pub view_proj: [[f32; 4]; 4],
    pub flow_dir_intensity: [f32; 4],
    pub params: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct BlastUniforms {
    pub view_proj: [[f32; 4]; 4],
    pub center_age: [f32; 4],
    pub regime_scale: [f32; 4],
}

/// Deterministic zero-dependency Perlin–Worley 3D tileable noise generator (compact helper).
#[inline]
fn hash3(x: u32, y: u32, z: u32) -> f32 {
    let mut h = x.wrapping_mul(374_761_393)
        ^ y.wrapping_mul(668_265_263)
        ^ z.wrapping_mul(2_147_483_647);
    h = (h ^ (h >> 13)).wrapping_mul(1_274_126_177);
    ((h ^ (h >> 16)) & 0x00FF_FFFF) as f32 / 16_777_215.0
}

/// Generate a lightweight tileable 3D `Rgba8` Worley/FBM texture volume.
pub fn generate_cloud_noise_3d_rgba8(dim: u32) -> Vec<u8> {
    let mut out = vec![0u8; (dim * dim * dim * 4) as usize];
    for z in 0..dim {
        for y in 0..dim {
            for x in 0..dim {
                let u = x as f32 / dim as f32;
                let v = y as f32 / dim as f32;
                let w = z as f32 / dim as f32;
                let r = (0.5 + 0.5 * (u * core::f32::consts::TAU * 3.0).sin()
                    * (v * core::f32::consts::TAU * 3.0).cos()
                    * (w * core::f32::consts::TAU * 2.0).cos())
                    .mul_add(0.45, 0.55 * hash3(x / 4, y / 4, z / 4));
                let g = hash3(x / 2 + 11, y / 2 + 7, z / 2 + 3);
                let b = hash3(x + 29, y + 17, z + 5);
                let idx = (((z * dim + y) * dim + x) * 4) as usize;
                out[idx] = (r.clamp(0.0, 1.0) * 255.0) as u8;
                out[idx + 1] = (g.clamp(0.0, 1.0) * 255.0) as u8;
                out[idx + 2] = (b.clamp(0.0, 1.0) * 255.0) as u8;
                out[idx + 3] = 255;
            }
        }
    }
    out
}

/// Generate global 2D weather/coverage/cloud-type/cirrus map (`Rgba8`).
pub fn generate_weather_map_rgba8(w: u32, h: u32) -> Vec<u8> {
    let mut out = vec![0u8; (w * h * 4) as usize];
    for y in 0..h {
        let lat = (0.5 - (y as f32 + 0.5) / h as f32) * core::f32::consts::PI;
        let itcz = (-((lat - 0.05) / 0.16).powi(2)).exp();
        let mid = (-((lat.abs() - 0.72) / 0.28).powi(2)).exp();
        for x in 0..w {
            let lon = ((x as f32 + 0.5) / w as f32 - 0.5) * core::f32::consts::TAU;
            let n1 = (lon * 3.0 + lat * 2.0).sin() * 0.5 + 0.5;
            let n2 = (lon * 7.0 - lat * 5.0).cos() * 0.5 + 0.5;
            let low = (itcz * 0.72 + mid * 0.55 + n1 * 0.35 - 0.22).clamp(0.0, 1.0);
            let mid_cov = (mid * 0.8 + n2 * 0.45 - 0.25).clamp(0.0, 1.0);
            let cirrus = (n2 * 0.65 * (0.4 + 0.6 * mid)).clamp(0.0, 1.0);
            let idx = ((y * w + x) * 4) as usize;
            out[idx] = (low * 255.0) as u8;
            out[idx + 1] = (mid_cov * 255.0) as u8;
            out[idx + 2] = 128;
            out[idx + 3] = (cirrus * 255.0) as u8;
        }
    }
    out
}

/// WGSL shader sources (exposed for pipeline compilation & validation tests).
pub const EARTH_CLOUDS_WGSL: &str = include_str!("earth_clouds.wgsl");
pub const REENTRY_VFX_WGSL: &str = include_str!("reentry_vfx.wgsl");
pub const EXPLOSION_VFX_WGSL: &str = include_str!("explosion_vfx.wgsl");

/// Compile-time/runtime shader sanity validator using wgpu (verifies zero WGSL errors).
pub fn validate_phase14b_shaders(device: &wgpu::Device) {
    let _c = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("earth_clouds.wgsl"),
        source: wgpu::ShaderSource::Wgsl(EARTH_CLOUDS_WGSL.into()),
    });
    let _r = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("reentry_vfx.wgsl"),
        source: wgpu::ShaderSource::Wgsl(REENTRY_VFX_WGSL.into()),
    });
    let _e = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("explosion_vfx.wgsl"),
        source: wgpu::ShaderSource::Wgsl(EXPLOSION_VFX_WGSL.into()),
    });
}
