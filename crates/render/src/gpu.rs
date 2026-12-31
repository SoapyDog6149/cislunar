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
    pub bc_supported: bool,
    pub pipeline_cache: Option<wgpu::PipelineCache>,
    pub pipeline_cache_path: Option<std::path::PathBuf>,
    pub pipeline_cache_loaded_bytes: usize,
}

fn fnv1a64_bytes(mut h: u64, bytes: &[u8]) -> u64 {
    for &b in bytes {
        h ^= b as u64;
        h = h.wrapping_mul(0x0000_0100_0000_01B3);
    }
    h
}

fn resolve_pso_cache_path(info: &wgpu::AdapterInfo) -> Option<std::path::PathBuf> {
    if std::env::var("CISLUNAR_DISABLE_PSO_CACHE")
        .ok()
        .is_some_and(|v| v == "1" || v.eq_ignore_ascii_case("true"))
    {
        return None;
    }
    let dir = if let Ok(custom) = std::env::var("CISLUNAR_PSO_CACHE_DIR") {
        let p = std::path::PathBuf::from(custom);
        if p.as_os_str().is_empty() { return None; }
        p
    } else if let Ok(local) = std::env::var("LOCALAPPDATA") {
        std::path::PathBuf::from(local).join("cislunar").join("pso_cache")
    } else if let Ok(xdg) = std::env::var("XDG_CACHE_HOME") {
        std::path::PathBuf::from(xdg).join("cislunar").join("pso_cache")
    } else if let Ok(home) = std::env::var("HOME") {
        std::path::PathBuf::from(home).join(".cache").join("cislunar").join("pso_cache")
    } else {
        std::env::temp_dir().join("cislunar_pso_cache")
    };
    let mut h = 0xcbf2_9ce4_8422_2325_u64;
    h = fnv1a64_bytes(h, format!("{:?}", info.backend).as_bytes());
    h = fnv1a64_bytes(h, info.name.as_bytes());
    h = fnv1a64_bytes(h, info.driver.as_bytes());
    h = fnv1a64_bytes(h, info.driver_info.as_bytes());
    h = fnv1a64_bytes(h, &info.vendor.to_le_bytes());
    h = fnv1a64_bytes(h, &info.device.to_le_bytes());
    h = fnv1a64_bytes(h, include_str!("shader.wgsl").as_bytes());
    h = fnv1a64_bytes(h, include_str!("earth.wgsl").as_bytes());
    h = fnv1a64_bytes(h, env!("CARGO_PKG_VERSION").as_bytes());
    Some(dir.join(format!("pso_{:?}_{h:016x}.bin", info.backend).to_ascii_lowercase()))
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

/// Read the VS_FIXEDFILEINFO file version of a PE DLL without extra dependencies.
/// Returns (major, minor, build, revision), e.g. (1, 8, 2502, 11).
#[cfg_attr(not(target_os = "windows"), allow(dead_code))]
fn pe_file_version(path: &std::path::Path) -> Option<(u16, u16, u16, u16)> {
    pe_file_version_from_bytes(&std::fs::read(path).ok()?)
}

#[cfg_attr(not(target_os = "windows"), allow(dead_code))]
fn pe_file_version_from_bytes(data: &[u8]) -> Option<(u16, u16, u16, u16)> {
    let sig = [0xbd, 0x04, 0xef, 0xfe]; // VS_FIXEDFILEINFO signature 0xFEEF04BD, little endian
    let mut i = 0usize;
    while i + 16 <= data.len() {
        if data[i..i + 4] == sig {
            let ms = u32::from_le_bytes(data[i + 8..i + 12].try_into().ok()?);
            let ls = u32::from_le_bytes(data[i + 12..i + 16].try_into().ok()?);
            return Some((
                (ms >> 16) as u16,
                (ms & 0xffff) as u16,
                (ls >> 16) as u16,
                (ls & 0xffff) as u16,
            ));
        }
        i += 1;
    }
    None
}

#[cfg(target_os = "windows")]
fn dll_version_note(path: &std::path::Path) -> String {
    match pe_file_version(path) {
        Some((a, b, c, d)) => {
            let v = format!("{a}.{b}.{c}.{d}");
            if a == 1 && b >= 8 {
                format!(" [version {v} OK]")
            } else {
                format!(
                    " [version {v} OUTDATED/MISMATCHED: DXC 1.8.x required; this DLL can cause Device(Lost)]"
                )
            }
        }
        None => " [version unreadable]".to_string(),
    }
}

#[cfg(target_os = "windows")]
fn log_windows_dxc_diagnostic() -> (String, String) {
    let dxc = find_dll_path("dxcompiler.dll");
    let dxil = find_dll_path("dxil.dll");
    match (&dxc, &dxil) {
        (Some(dxc_p), Some(dxil_p)) => {
            eprintln!(
                "dx12 DynamicDxc: dxcompiler={}{} dxil={}{} (require matching Windows SDK 10.0.26100 / 1.8.2502.11 pair; outdated dxil.dll 101.6.2112.13 causes Device(Lost))",
                dxc_p.display(),
                dll_version_note(dxc_p),
                dxil_p.display(),
                dll_version_note(dxil_p)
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
        // Allow up to 16384px 2D atlases (e.g. ring=8 dual-face live toroidal cache) when adapter supports it.
        limits.max_texture_dimension_2d = adapter.limits().max_texture_dimension_2d.min(16384).max(limits.max_texture_dimension_2d);
        let adapter_features = adapter.features();
        let bc_supported = adapter_features.contains(wgpu::Features::TEXTURE_COMPRESSION_BC);
        let pso_cache_supported = adapter_features.contains(wgpu::Features::PIPELINE_CACHE);
        let mut required_features = wgpu::Features::empty();
        if bc_supported {
            required_features |= wgpu::Features::TEXTURE_COMPRESSION_BC;
        }
        if pso_cache_supported {
            required_features |= wgpu::Features::PIPELINE_CACHE;
        }
        let desc = wgpu::DeviceDescriptor {
            label: Some("nova-c-im3"),
            required_features,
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

        let pipeline_cache_path = if pso_cache_supported {
            resolve_pso_cache_path(&info)
        } else {
            None
        };
        let loaded_bytes = pipeline_cache_path
            .as_ref()
            .and_then(|p| std::fs::read(p).ok())
            .filter(|b| !b.is_empty());
        let pipeline_cache_loaded_bytes = loaded_bytes.as_ref().map_or(0, |b| b.len());
        let pipeline_cache = if pso_cache_supported && pipeline_cache_path.is_some() {
            // SAFETY: Data is validated by the driver/wgpu header; fallback=true ensures
            // mismatched or corrupt cache blobs safely fall back to fresh compilation.
            let cache = unsafe {
                device.create_pipeline_cache(&wgpu::PipelineCacheDescriptor {
                    label: Some("cislunar-pso-cache"),
                    data: loaded_bytes.as_deref(),
                    fallback: true,
                })
            };
            Some(cache)
        } else {
            None
        };

        Ok(Self {
            instance,
            adapter,
            device,
            queue,
            adapter_info: info,
            settings,
            backend_used,
            bc_supported,
            pipeline_cache,
            pipeline_cache_path,
            pipeline_cache_loaded_bytes,
        })
    }

    /// Persist the wgpu pipeline cache to disk so subsequent DX12/Vulkan launches skip DXC shader compilation.
    pub fn save_pipeline_cache(&self) {
        let (Some(cache), Some(path)) = (&self.pipeline_cache, &self.pipeline_cache_path) else {
            return;
        };
        let Some(data) = cache.get_data() else {
            return;
        };
        if data.is_empty() || data.len() == self.pipeline_cache_loaded_bytes {
            return;
        }
        if let Some(parent) = path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let tmp = path.with_extension(format!("tmp.{}", std::process::id()));
        if std::fs::write(&tmp, &data).is_ok() {
            if std::fs::rename(&tmp, path).is_err() {
                let _ = std::fs::write(path, &data);
                let _ = std::fs::remove_file(&tmp);
            }
        }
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

#[cfg(test)]
mod pe_version_tests {
    use super::pe_file_version_from_bytes;

    fn fixed_info(ms: u32, ls: u32) -> Vec<u8> {
        let mut v = b"MZ\x00synthetic PE prefix".to_vec();
        v.extend_from_slice(&[0xbd, 0x04, 0xef, 0xfe]); // dwSignature
        v.extend_from_slice(&0x0001_0000u32.to_le_bytes()); // dwStrucVersion
        v.extend_from_slice(&ms.to_le_bytes());
        v.extend_from_slice(&ls.to_le_bytes());
        v
    }

    #[test]
    fn parses_dxc_1_8_2502_11() {
        let bytes = fixed_info((1 << 16) | 8, (2502 << 16) | 11);
        assert_eq!(pe_file_version_from_bytes(&bytes), Some((1, 8, 2502, 11)));
    }

    #[test]
    fn parses_outdated_dxil_101_6_2112_13() {
        let bytes = fixed_info((101 << 16) | 6, (2112 << 16) | 13);
        assert_eq!(pe_file_version_from_bytes(&bytes), Some((101, 6, 2112, 13)));
    }

    #[test]
    fn missing_or_truncated_signature_returns_none() {
        assert_eq!(pe_file_version_from_bytes(b"no version resource here"), None);
        assert_eq!(pe_file_version_from_bytes(&[0xbd, 0x04, 0xef, 0xfe, 0, 0]), None);
    }
}
