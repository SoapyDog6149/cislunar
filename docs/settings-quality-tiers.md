# Quality tiers and settings schema (Phase 0 draft)

Code: `crates/render/src/lib.rs` (`QualityTier`, `TierSelection`, `GraphicsBackend`) and `crates/render/src/settings.rs` (`RenderSettings::from_tier`).
Schema: `config/settings.example.toml`. Phase 3 first slice wires tier → aniso/MSAA/plume placeholders for the offscreen look-dev path; no settings file loader or UI yet.

| Tier | Reference hardware | Terrain / clipmap | Shadows | Sky / Earth | Ray tracing | Plume |
|---|---|---|---|---|---|---|
| Low | Surface Laptop 7, Adreno | Fewer clipmap levels; coarser DEM mip; Reiner ROI streamed | 1 cascade or contact shadows | Black sky; Earth sphere | Off | Mesh plume |
| Medium (default) | RTX 3060 | Full ROI clipmaps; medium aniso | Cascaded shadow maps | Black sky; Earth sphere | Off / optional | Volumetric |
| High | RTX 5080 | Max clipmap resolution; NAC DTM near-field | High-res cascades | Black sky; high-res Earth | On where DXR exists | Volumetric |

**Never gated on tier:** physics correctness, thruster geometry, guidance math, coordinate-frame discipline, UI readability, lunar photometric model (same reflectance law on every tier; only cost knobs change). Physics must be bit-identical across tiers.

No lunar atmosphere on any tier. Tier cost assignments for volumetric plume are planning assumptions; no benchmarks have been run.

Schema keys:
- `schema_version` (int)
- `graphics.tier_selection`: `auto` | `manual`
- `graphics.quality_tier`: `low` | `medium` | `high`
- `graphics.backend`: `dx12` (Windows default) | `vulkan_debug_only`
- `graphics.vsync`, `graphics.fps_cap` (render pacing only)
- `graphics.tier_overrides.*` (optional)
- `physics.*`: informational contract (200 Hz, f64, Moon-centered); not tier-dependent
- `render_precision.*`: camera-relative f32, reversed-Z
- `assets.asset_dir`, `assets.lunar_surface_source`: `nasa` | `rss_textures_preset`
