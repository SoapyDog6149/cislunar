# Quality tiers and settings schema

Aligned with [`docs/PLAN.md`](PLAN.md) §4 and §15 (updated 19 Dec 2026).

Code: `crates/render/src/lib.rs` (`QualityTier`, `TierSelection`, `GraphicsBackend`) and `crates/render/src/settings.rs` (`RenderSettings::from_tier`).
Schema: `config/settings.example.toml` (`schema_version = 1`; draft only, no settings file loader or UI yet).

All tiers read from the **same lossless Step 5 `.pak` archive** (`L0–L8` `R16` height + `L0–L7` albedo) and evaluate the **same lunar photometric law, accepted `be5a9ac` plume, and `terrain_eval` collision heights**.

| Tier | Typical hardware | Streaming preset (`ring_grid_size` / `max_resident_faces` / `max_tile_uploads_per_frame`) | Step 4 detail & rocks | Shadows & horizon | Earth limb shell |
|---|---|---|---|---|---|
| Low | Surface Laptop 7 (Adreno) | Tight ring (e.g. `7×7`), `1–2` faces, `6–8` tiles/frame | 3-octave regolith noise; reduced rock scatter radius & cap | 1 shadow map/cascade; sparse horizon map at coarse step | `shell_steps = 4` **(implemented)**; `4k–5.4k` map target *(currently all tiers load `5400×2700` BMNG)* |
| Medium (default) | **RTX 3060** laptop | Standard/wide ring (e.g. `9×9`–`11×11`), `2–3` faces, `12–16` tiles/frame | 3–4 octave regolith noise; full scatter (`0–400 m`) | 2-cascade texel-snapped CSM (`~50 m` / `~250–500 m`) + Step 8 horizon map | `shell_steps = 8` **(implemented)**; `8k` map target *(planned; currently `5400×2700`)* |
| High | **RTX 5080** desktop | Wide horizon ring (e.g. `15×15`–`21×21`), `3–6` faces, `32–64+` tiles/frame | 4-octave regolith noise; full dense scatter | High-res 2-cascade CSM + Step 8 horizon map | `shell_steps = 8` **(implemented)**; `8+` steps & up to `21k` surface *(planned; currently `5400×2700`)* |

> **Current Earth tier wiring (`crates/render/src/lookdev.rs`, `earth.rs`, `earth.wgsl`):** Only `shell_steps` (`4` on Low, `8` on Medium/High) is currently switched by `QualityTier`. Disk integration uses hardcoded `VIEW_STEPS = 8` (`SUN_STEPS = 6`) and all tiers load `earth/bmng_topo_bathy_jan_5400.jpg` + `earth/earth_clouds_8192x4096.png` unless overridden via `NOVA_EARTH_TEX` / `NOVA_EARTH_CLOUDS`.

**Never gated on tier:** physics correctness (`200 Hz` RK4 + Step 6 `400 Hz` contact solver), thruster geometry, guidance math, coordinate-frame discipline, UI readability, lunar photometric model, accepted `be5a9ac` plume, and `terrain_eval` collision heights. Physics must be bit-identical across tiers.

**No lunar atmosphere on any tier** (black sky, no haze, no aerial perspective, no lunar limb glow). No hardware ray-tracing dependency (Adreno X1-85 is non-DX12-Ultimate). Software rasterizers (`llvmpipe`) are **not** GPU benchmarks; validate on real RTX 3060, RTX 5080, and Surface Laptop 7 hardware (`PLAN.md` Step 10). Surface Laptop 7 defaults to Low with an optional capped "Battery Beautiful" mode (`30–45 FPS`, validated on-device).

Schema keys (`config/settings.example.toml`):
- `schema_version` (int)
- `graphics.tier_selection`: `auto` | `manual`
- `graphics.quality_tier`: `low` | `medium` | `high`
- `graphics.backend`: `dx12` (Windows default) | `vulkan_debug_only`
- `graphics.vsync`, `graphics.fps_cap` (render pacing only)
- `graphics.tier_overrides.*` (optional)
- `physics.*`: informational contract (200 Hz, `f64`, Moon-centered); not tier-dependent
- `render_precision.*`: camera-relative `f32`, reversed-Z `Depth32Float`
- `assets.asset_dir`, `assets.lunar_surface_source`: `nasa` | `rss_textures_preset`
