//! wgpu device bootstrap.
//!
//! Windows production backend is DirectX 12. This Linux box / CI fallback uses
//! Vulkan (lavapipe software Vulkan when no GPU is present).

use crate::{GraphicsBackend, QualityTier, TierSelection, settings::RenderSettings};

#[derive(Debug)]
pub enum GpuInitError {
    NoAdapter(String),
    RequestDevice(String),
}

impl std::fmt::Display for GpuInitError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NoAdapter(s) => write!(f, "no wgpu adapter: {s}"),
            Self::RequestDevice(s) => write!(f, "wgpu request_device failed: {s}"),
        }
    }
}

impl std::error::Error for GpuInitError {}

pub struct GpuContext {
    pub instance: wgpu::Instance,
    pub adapter: wgpu::Adapter,
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
    pub adapter_info: wgpu::AdapterInfo,
    pub settings: RenderSettings,
    pub backend_used: GraphicsBackend,
}

impl GpuContext {
    pub fn preferred_backends(requested: GraphicsBackend) -> wgpu::Backends {
        match requested {
            GraphicsBackend::Dx12 => {
                #[cfg(target_os = "windows")]
                {
                    let _ = requested;
                    wgpu::Backends::DX12
                }
                #[cfg(not(target_os = "windows"))]
                {
                    // DX12 is Windows-only; fall back to Vulkan for look-dev on this box.
                    let _ = requested;
                    wgpu::Backends::VULKAN
                }
            }
            GraphicsBackend::VulkanDebugOnly => wgpu::Backends::VULKAN,
        }
    }

    pub fn init(
        backend: GraphicsBackend,
        tier_selection: TierSelection,
        manual_tier: QualityTier,
    ) -> Result<Self, GpuInitError> {
        let backends = Self::preferred_backends(backend);
        let mut backend_options = wgpu::BackendOptions::default();
        // FXC cannot compile the lookdev fragment shader on the RTX 3060
        // (X3511, unable to unroll the tor_albedo loop). DXC can.
        // wgpu falls back to FXC if dxcompiler.dll / dxil.dll are missing.
        #[cfg(target_os = "windows")]
        {
            backend_options.dx12.shader_compiler = wgpu::Dx12Compiler::DynamicDxc {
                dxc_path: String::from("dxcompiler.dll"),
                dxil_path: String::from("dxil.dll"),
            };
        }
        let instance = wgpu::Instance::new(&wgpu::InstanceDescriptor {
            backends,
            flags: wgpu::InstanceFlags::default(),
            backend_options,
        });

        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            compatible_surface: None,
            force_fallback_adapter: false,
        }))
        .ok_or_else(|| GpuInitError::NoAdapter(format!("no adapter for backends={backends:?}")))?;

        let info = adapter.get_info();
        let tier = match tier_selection {
            TierSelection::Manual => manual_tier,
            TierSelection::Auto => detect_tier(&info),
        };
        let settings = RenderSettings::from_tier(tier);

        let mut limits = wgpu::Limits::default();
        // Soft-require enough for 2k albedo + lander; lavapipe is fine with defaults.
        let desc = wgpu::DeviceDescriptor {
            label: Some("nova-c-im3"),
            required_features: wgpu::Features::empty(),
            required_limits: limits.clone(),
            memory_hints: wgpu::MemoryHints::Performance,
        };
        let (device, queue) = pollster::block_on(adapter.request_device(&desc, None))
            .map_err(|e| GpuInitError::RequestDevice(format!("{e:?}")))?;

        // Silence unused mut if Limits::default is Copy-like.
        let _ = &mut limits;

        let backend_used = match info.backend {
            wgpu::Backend::Dx12 => GraphicsBackend::Dx12,
            _ => GraphicsBackend::VulkanDebugOnly,
        };

        Ok(Self {
            instance,
            adapter,
            device,
            queue,
            adapter_info: info,
            settings,
            backend_used,
        })
    }
}

fn detect_tier(info: &wgpu::AdapterInfo) -> QualityTier {
    let name = info.name.to_ascii_lowercase();
    if name.contains("adreno") || name.contains("snapdragon") || name.contains("qualcomm") {
        return QualityTier::Low;
    }
    if name.contains("5080") || name.contains("5090") || name.contains("4090") {
        return QualityTier::High;
    }
    // Software adapters default to Low tier to keep CPU rendering tractable.
    if name.contains("llvmpipe") || name.contains("lavapipe") || name.contains("swiftshader") {
        return QualityTier::Low;
    }
    QualityTier::Medium
}
