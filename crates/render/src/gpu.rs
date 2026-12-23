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

#[cfg(target_os = "windows")]
fn find_dll_path(dll_name: &str) -> Option<std::path::PathBuf> {
    if let Ok(exe) = std::env::current_exe() {
        if let Some(dir) = exe.parent() {
            let p = dir.join(dll_name);
            if p.is_file() {
                return Some(p);
            }
        }
    }
    if let Ok(cwd) = std::env::current_dir() {
        let p = cwd.join(dll_name);
        if p.is_file() {
            return Some(p);
        }
    }
    if let Ok(path_var) = std::env::var("PATH") {
        for dir in std::env::split_paths(&path_var) {
            let p = dir.join(dll_name);
            if p.is_file() {
                return Some(p);
            }
        }
    }
    None
}

#[cfg(target_os = "windows")]
fn log_windows_dxc_diagnostic() -> (String, String) {
    let dxc = find_dll_path("dxcompiler.dll");
    let dxil = find_dll_path("dxil.dll");
    match (&dxc, &dxil) {
        (Some(dxc_p), Some(dxil_p)) => {
            eprintln!(
                "dx12 DynamicDxc: dxcompiler={} dxil={} (require matching Windows SDK 10.0.26100 / 1.8.2502.11 pair; outdated dxil.dll 101.6.2112.13 causes Device(Lost))",
                dxc_p.display(),
                dxil_p.display()
            );
            (
                dxc_p.to_string_lossy().into_owned(),
                dxil_p.to_string_lossy().into_owned(),
            )
        }
        _ => {
            eprintln!(
                "WARNING: dx12 DynamicDxc DLLs incomplete (dxcompiler={:?}, dxil={:?}).                  wgpu will fall back to FXC, which fails X3511 on shader.wgsl or causes Device(Lost)                  if an outdated dxil.dll (101.6.2112.13) is loaded. Place matching Windows SDK                  10.0.26100 (1.8.2502.11) dxcompiler.dll + dxil.dll next to the executable.                  See docs/STEP10_RTX3060_RUNBOOK.md.",
                dxc, dxil
            );
            (String::from("dxcompiler.dll"), String::from("dxil.dll"))
        }
    }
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
        #[allow(unused_mut)]
        let mut backend_options = wgpu::BackendOptions::default();
        // FXC cannot compile the lookdev fragment shader on the RTX 3060
        // (X3511, unable to unroll the tor_albedo loop). DXC can.
        // wgpu falls back to FXC if dxcompiler.dll / dxil.dll are missing.
        #[cfg(target_os = "windows")]
        {
            if backends.contains(wgpu::Backends::DX12) {
                let (dxc_path, dxil_path) = log_windows_dxc_diagnostic();
                backend_options.dx12.shader_compiler = wgpu::Dx12Compiler::DynamicDxc {
                    dxc_path,
                    dxil_path,
                };
            }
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
        let (device, queue) = pollster::block_on(adapter.request_device(&desc, None)).map_err(|e| {
            let hint = if info.backend == wgpu::Backend::Dx12 {
                " (DX12 hint: ensure matching Windows SDK 10.0.26100 / 1.8.2502.11 dxcompiler.dll + dxil.dll sit beside the exe; see docs/STEP10_RTX3060_RUNBOOK.md)"
            } else {
                ""
            };
            GpuInitError::RequestDevice(format!("{e:?}{hint}"))
        })?;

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
