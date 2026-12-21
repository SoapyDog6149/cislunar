# Cislunar

Private native Windows rebuild of the browser WebGL2 `index.html` **Nova-C IM-3 6-DOF lunar descent and 3D Primer Vector Guidance (PVG)** prototype, targeting **Reiner Gamma** (CLPS CP-11 / PRISM-1 reference: ~`7.585° N, 58.725° W`).

- **Stack:** Rust (`edition = "2024"`, Cargo workspace resolver `3`) + `wgpu` 24 (DirectX 12 forced on Windows; Vulkan optional debug on NVIDIA / lavapipe on Linux) + `egui`/`eframe` cockpit UI (planned for Phase 4).
- **Physics core:** Hand-rolled fixed-timestep **200 Hz RK4** 6-DOF plant in `f64`, Moon-centered frame (plus a planned `400 Hz` sub-stepped surface/boulder contact solver in `PLAN.md` Step 6).
- **Hardware targets:**
  - **Low:** Surface Laptop 7 (Snapdragon X, Qualcomm Adreno, Windows-on-ARM) — DX12 preferred to avoid Compatibility-Pack Vulkan/Dzn issues.
  - **Medium (default):** RTX 3060 laptop.
  - **High:** RTX 5080 desktop.

> **Determinism rule:** `quality_tier` affects **rendering only**. Physics, guidance, coordinate frames, the lunar photometric law, the accepted `be5a9ac` plume, and `terrain_eval` collision heights are never gated on tier.

---

## Project Status

Implementation follows **handoff numbering** (see [`docs/phases.md`](docs/phases.md) and [`docs/handoff-vs-plan.md`](docs/handoff-vs-plan.md) for the historical reconciliation against the original plan). The active graphical architecture and implementation sequence are defined in [`docs/PLAN.md`](docs/PLAN.md) (updated 19 Dec 2026).

| Phase | Scope | Status | Notes |
| --- | --- | --- | --- |
| **Handoff Phase 0** | User consultation | **Done** | Stack, OS/GPU targets, and NASA dataset direction agreed. |
| **Plan Stage 0** | Tooling & contracts | **Done** | Workspace skeleton, frame/torque contracts, quality-tier schema, CI matrix notes. |
| **Phase 1** | 6-DOF core | **Done** | 200 Hz RK4 plant, locked pitch/yaw mapping, approximate 4-quad RCS, lander assets. |
| **Phase 2** | GNC flight software (headless) | **Done** *(2 open proof gaps)* | 3D PVG, 2D bilinear tangent baseline, ZEM/ZEV + HDA gate interface, 15-state MEKF, closed-loop DOI, presets/toggles. Cockpit UI is **not** Phase 2 under handoff numbering. |
| **Phase 3** | Photoreal lunar graphics | **In progress** | Toroidal `L0–L8` / `L0–L7` clipmap streaming (`4217f81`), `n3` lunar globe lighting (`7d50cdf`), Earth shading (`0c5e6b0`), BSC5 starfield (`68988ec`), and accepted `be5a9ac` plume are on `main`. Pre-Step-3 shader polish through Step 10 are scheduled in [`docs/PLAN.md`](docs/PLAN.md) §7. |
| **Phase 4** | Cockpit HUD, verification, packaging | **Not started** | Liquid-glass `egui`/`eframe` HUD, Monte Carlo dispersion, verification, Windows x64 + ARM64 portable zips (`NovaC-IM3-x64.zip`, `NovaC-IM3-arm64.zip`). |

### Recent Rendering Milestones on `main`

- **`0c5e6b0` (16 Dec 2026):** Earth surface, cloud, and atmosphere shading pass (`crates/render/src/earth.rs`, `earth.wgsl`, `crates/sim/src/ephemeris.rs`, `assets/earth/`).
- **`7d50cdf` (16 Dec 2026):** Accepted `n3` lunar globe lighting (sharper DEM globe normals, less Lommel–Seeliger flattening, longitude wrap on globe albedo).
- **`68988ec` (16 Dec 2026):** Yale Bright Star Catalogue (`BSC5`) starfield transformed from inertial space into the Moon-fixed frame by simulated time (`crates/render/src/stars.rs`, `stars.wgsl`, `assets/stars/`).
- **`340caa3` (16 Dec 2026):** Checkpoint Phase 1 global SLDEM surface and diagnostic toggles.
- **`4217f81` (16 Dec 2026):** Camera-centered toroidal lunar clipmap streaming (`crates/render/src/toroidal.rs`), replacing the static 4096 atlas below 150 km with `L0–L8` `R16` height and `L0–L7` `BC1` albedo tiles and switching collar albedo sampling to explicit `textureSampleLevel(..., 0.0)`.
- **`d9628c0` (19 Dec 2026):** Updated [`docs/PLAN.md`](docs/PLAN.md) with the toroidal clipmap plan, lossless Step 5 `.pak` packaging, and Steps 6–10.

*(The earlier 13 Dec 2026 Reiner Gamma NAC 2 m + `LDEM_64` + `surround_albedo_2048` checkpoint is kept for history in `docs/phases.md` and `docs/phase3-lookdev.md`; it has been superseded as the active terrain architecture by the toroidal clipmap pipeline.)*

---

## Architecture & Workspace Crates

The root `Cargo.toml` defines a four-crate workspace (`version = "0.1.0"`, `publish = false`):

| Crate | Path | Purpose & Key Modules |
| --- | --- | --- |
| `sim` | `crates/sim/` | Headless 200 Hz 6-DOF plant, coordinate frames, gravity, ephemeris, actuators, guidance, MEKF, telemetry logging, and tests. Zero external crate dependencies. |
| `render` | `crates/render/` | `wgpu` 24 renderer, tier/backend selection, camera-relative reversed-Z camera, lander loader, toroidal clipmap streaming, lunar globe, plume, Earth shading, BSC5 starfield, and the `lookdev_frame` CLI binary. Depends on `sim`, `bytemuck`, `glam`, `gltf`, `image` (`png`, `jpeg`), `flate2`, `pollster`, `serde_json`, `sha2`, `wgpu`, `memmap2`. |
| `ui` | `crates/ui/` | Placeholder (`src/lib.rs`) for the future Phase 4 liquid-glass `egui`/`eframe` cockpit UI. Reads simulation state only; never owns physics or frame conversions. |
| `assets-tooling` | `crates/assets-tooling/` | Placeholder (`src/lib.rs`) for future offline asset baking/model prep and asset policy notes. |

### Directory Structure (Source)

```text
crates/
├── sim/src/
│   ├── lib.rs
│   ├── actuators.rs       # RCS force/torque, TVC thrust/torque, gimbal angles
│   ├── attitude_ctrl.rs   # Attitude error, gains, RCS allocation, PilotMode
│   ├── config.rs          # AssumptionToggles, GravityMode, GuidanceLawKind, PresetKind, RunConfig
│   ├── constants.rs       # PHYSICS_DT_S (200 Hz) and core constants
│   ├── dynamics.rs        # RK4 step, VehicleState, ActuatorCommand, mass properties
│   ├── ephemeris.rs       # Epoch, lunar orientation, Earth/Sun placement
│   ├── frames.rs          # MoonCentered, Lvlh, Body, Position, Velocity, Force, Torque, Attitude
│   ├── gravity.rs         # Point-mass & GRAIL GRGM1200A low-degree harmonics
│   ├── log.rs             # BurnLog telemetry recording
│   ├── mekf.rs            # 15-state Multiplicative EKF
│   ├── mission.rs         # evaluate_gates, GateStatus, GncMode, MissionMode
│   ├── orbit.rs           # Osculating elements & analytic DOI delta-v
│   ├── pilot.rs           # BodyAxis, PilotChannel
│   ├── rcs_layout.rs      # Approximate 4-quad Nova-C RCS layout
│   ├── servo.rs           # ActuatorLagState (TVC/RCS lag)
│   ├── tests.rs           # Headless simulation/GNC unit tests
│   └── guidance/
│       ├── mod.rs
│       ├── pvg3d.rs       # 3D Primer Vector Guidance
│       ├── bilinear2d.rs  # 2D bilinear tangent baseline
│       ├── zemzev.rs      # ZEM/ZEV terminal guidance + HDA gate interface
│       └── doi.rs         # Closed-loop deorbit insertion burn
├── render/src/
│   ├── lib.rs
│   ├── bin/
│   │   └── lookdev_frame.rs  # Offscreen look-dev PNG renderer
│   ├── camera.rs          # Camera-relative look-at & reversed-Z projection
│   ├── earth.rs / .wgsl   # Earth surface, clouds, and atmosphere shading
│   ├── gpu.rs             # GPU adapter initialization & auto tier detection
│   ├── lander.rs          # GLB/glTF Nova-C loader (skips Moon_Moon_0)
│   ├── lookdev.rs         # LookdevView / LookdevRequest / render_lookdev_png
│   ├── mesh.rs            # Mesh helpers
│   ├── moon_globe.rs      # Global lunar sphere + landing collar LOD
│   ├── plume.rs           # Accepted be5a9ac vacuum plume / glow helpers
│   ├── settings.rs        # RenderSettings & PlumeMode per QualityTier
│   ├── shader.wgsl        # Core lunar terrain, clipmap, and lander shader
│   ├── stars.rs / .wgsl   # BSC5 starfield placed by simulated time
│   ├── terrain.rs         # Terrain helpers & legacy NAC Reiner Gamma patch loaders
│   └── toroidal.rs        # Camera-centered toroidal L0–L8 / L0–L7 clipmap streamer
├── ui/src/lib.rs
└── assets-tooling/src/lib.rs
```

---

## Key Features

### Simulation & GNC (`crates/sim`)

- **Fixed-timestep plant:** 200 Hz RK4 (`constants::PHYSICS_DT_S`), Moon-centered `f64` state, typed coordinate frames (`MoonCentered`, `Lvlh`, `Body`).
- **Actuators & lag:** Body-mounted approximate 4-quad RCS layout (`rcs_layout.rs`), TVC geometry (`actuators.rs`), and optional first-order actuator lag (`servo.rs`: TVC 45 ms; RCS **assumed** 20 ms).
- **Gravity:** Point-mass or low-degree **GRAIL GRGM1200A** harmonics (`C20`, `C30`, `C22`, `S22`, converted from fully normalized to unnormalized), plus lunar sidereal rotation toggle. Mascon point masses are **TBD**.
- **Guidance laws:**
  - **3D PVG (`guidance/pvg3d.rs`):** Linear primer `p = p0 + ṗ0 t`, 4-pt Gauss–Legendre Δv/Δr, damped Newton on spherical `(θ, φ, ṗ, t_go)`. `solve_rv` matches `(r, v)`; `solve` also drives `H(tf) = 0`.
  - **2D bilinear tangent (`guidance/bilinear2d.rs`):** `tan θ = (a + b t) / (1 + c t)` planar, uniform-gravity baseline (out-of-plane command ≡ 0).
  - **ZEM/ZEV (`guidance/zemzev.rs`):** Terminal glideslope ≥ 16° with HDA altitude gate and hazard-flag interface (9-point LiDAR scan not modeled).
- **Closed-loop DOI (`guidance/doi.rs`):** RCS (+ optional TVC assist) holds `+z_B = −v̂` with the Phase 1 locked mapping; cuts off when osculating periapsis ≤ 15.25 km (editable). Designed to avoid the prototype's `+85.5 m/s` radial excursion / `~244 km` apoapsis failure.
- **15-state MEKF (`mekf.rs`):** States `δr, δv, δθ, b_g, b_a`. Ideal-sensor consistency is tested; noise sigmas when enabled are **assumed** (not flight data).
- **Assumption presets (`config.rs`):** `IDEAL`, `NOMINAL`, `STRESS` (+22 km crossrange dogleg + sensor dropouts), and `CUSTOM`. Slosh toggle is accepted but **not modeled** (parameters TBD).

### Rendering (`crates/render`)

- **Precision & depth:** Camera-relative `f32` transforms with reversed-Z `Depth32Float` (clear `0.0`, `GreaterEqual`).
- **Backend & quality tiers:** `GraphicsBackend::Dx12` forced on Windows (resolves to Vulkan off Windows); `gpu.rs` auto-selects `Low` for Adreno and software adapters (`llvmpipe`) and uses heuristics for `Medium`/`High`.
- **Global toroidal cube-sphere clipmap (`toroidal.rs`, `moon_globe.rs`, `shader.wgsl`):**
  - 6-face cube-sphere (`±X`, `±Y`, `±Z`) built from **SLDEM2015** (`L0–L8`, `393,216` tiles, `264×264` `R16` with 4-px overlap, `~59 m/px`) and **LROC WAC** (`L0–L7`, `131,070` tiles, `256×256` `BC1`, `~100 m/px`).
  - Two-layer geometry: global lunar sphere for orbital curvature + camera-centered landing collar driven by live toroidal streaming (no static 4096 atlas below 150 km).
  - Explicit `textureSampleLevel(..., 0.0)` resolves the derivative-`NaN` trap at low altitude (`4217f81`).
  - Accepted `n3` lunar globe lighting (`7d50cdf`): sharper DEM globe normals, less Lommel–Seeliger flattening, and longitude wrap on globe albedo.
- **Earth (`earth.rs`, `earth.wgsl`, `sim::ephemeris`):**
  - **Implemented (`0c5e6b0`):** Analytic sphere impostor on a camera-facing billboard (`RT = 1.015696`, ~100 km atmosphere top) with per-pixel reversed-Z depth and `fwidth`-antialiased shell edge. Default maps: `earth/bmng_topo_bathy_jan_5400.jpg` (5400×2700 sRGB, linear-light mips) and `earth/earth_clouds_8192x4096.png` (linear R-channel coverage, mips), overridable via `NOVA_EARTH_TEX` / `NOVA_EARTH_CLOUDS`. Includes narrow surface terminator (`smoothstep(-0.02, 0.06, ndotl) * max(ndotl, 0.0)`), KSA-style 2D cloud shading with simulated-time zonal drift/evolution (`NOVA_CLOUD_EVOLVE=0` disables), single-scattering Rayleigh/Mie/ozone atmosphere (`SUN_STEPS = 6`, disk `VIEW_STEPS = 8`, tier-switched limb `shell_steps = 4` Low / `8` Medium+High), night-faded `MS_AMBIENT = 0.035`, and in-shader `tonemap_filmic` (no bloom). Position, phase, and orientation come from `sim::ephemeris` (Meeus ch. 47/25 + IAU 2009 `pck00011.tpc`).
  - **Still planned (`docs/PLAN.md` §15):** Tier-switched BMNG map resolutions (`8k` Medium / up to `21k` High), `8+` High-tier steps, optional ocean mask brightening, optional Black Marble night lights (default off), and full removal of `MS_AMBIENT = 0.035`.
- **Starfield (`stars.rs`, `stars.wgsl`):** Yale Bright Star Catalogue (`BSC5`) placed from inertial coordinates into the Moon-fixed frame by simulated time (`68988ec`), drawn behind the Moon, Earth, and lander.
- **Lander & plume (`lander.rs`, `plume.rs`):** Loads Nova-C GLB/glTF, skips `Moon_Moon_0`, and never imports `Moon_Surface_*` or broken ORM maps. Plume remains locked to the accepted **`be5a9ac`** faint vacuum methalox look.

---

## Assets & Configuration Layout

### `assets/`

```text
assets/
├── lander/
│   ├── Nova-C_Lunar_IM-1_MISSION.glb
│   ├── model.gltf, model.bin, info.json, README.md
│   └── textures/                  # M-1_A_* and M-1_B_* PBR maps (Base_color, Metallic, Mixed_AO, Normal_OpenGL, ORM*, Roughness)
├── lunar/
│   ├── global/
│   │   ├── ldem_64/               # Chunked LOLA LDEM_64 global DEM (+ ldem_64.lbl, ldem_64.manifest.json)
│   │   ├── ldem_16.img, ldem_16.lbl
│   │   ├── wac_global_16ppd_0_360.png
│   │   └── README.md, README.json
│   └── reiner-gamma/              # Legacy 13 Dec checkpoint NAC 2 m & surround assets (kept in repo, not the active clipmap plan)
├── earth/
│   ├── bmng_topo_bathy_jan_5400.jpg     # Default surface map (5400×2700)
│   ├── earth_clouds_8192x4096.png       # Default cloud coverage map (8192×4096)
│   ├── bmng_january_5400x2700.jpg       # Alternate BMNG map (not default)
│   └── blue_marble_clouds_8192x4096.jpg # Alternate cloudy Blue Marble map (not default)
├── stars/
│   ├── bsc5.dat.gz, bsc5.readme, README.md
├── lookdev/
│   ├── phase3_first_frame.png
│   ├── phase3_heightfield_frame.png
│   ├── phase3_midalt_frame.png
│   ├── phase3_near_frame.png
│   ├── phase3_orbital_frame.png
│   └── README.md
└── discarded-zip-lunar-ground/    # Archived zip ground textures — NOT used as terrain
```

*\*`M-1_A_ORM` and `M-1_B_ORM` are unused/discarded per `docs/PLAN.md` §11.*

Multi-GB SLDEM2015 / WAC tile pyramids (planned for lossless `delta-R16` + `zstd` `.pak` archives in `PLAN.md` Step 5), raw GeoTIFFs, and the original model zip (~111 MB) stay out of git.

### `config/settings.example.toml`

`config/settings.example.toml` (`schema_version = 1`) is currently a **draft schema** and is **not read by any code yet**. It documents `[graphics]` (`tier_selection`, `quality_tier`, `backend`, `vsync`, `fps_cap`), `[graphics.tier_overrides]`, `[physics]` (`fixed_rate_hz = 200`, `state_precision = "f64"`, `state_frame = "moon_centered"`), `[render_precision]` (`camera_relative = true`, `transform_precision = "f32"`, `depth = "reversed_z_depth32float"`), and `[assets]` (`asset_dir`, `lunar_surface_source`). See [`docs/settings-quality-tiers.md`](docs/settings-quality-tiers.md).

---

## Building, Testing & CI

### Run tests

```bash
# Full workspace test suite (locked)
cargo test --workspace --locked

# Render crate offline tests (look-dev smoke tests skip cleanly if no GPU adapter is present)
cargo test -p render --locked --offline
```

### Render an offscreen look-dev frame

`crates/render/src/bin/lookdev_frame.rs` renders a `1280×720` PNG using positional arguments `[out_png] [assets_dir] [view] [stride]` and optional environment variables:

```bash
cargo run -p render --bin lookdev_frame -- [out_png] [assets_dir] [view] [stride]
```

Defaults: `target/lookdev_frame.png`, `assets`, `near`, `1`.

Supported `view` values:

- `near` (default) → `NearField`
- `orbital` | `orbit` | `globe` → `Orbital`
- `earth` | `earth_limb` → `EarthLimb`
- `close` | `near_close` | `low` → `CloseField`
- `pad` | `lander` | `plume` → `LanderPad`
- `llo` | `low_orbit` | `lowlunar` → `LowLunarOrbit`

Environment overrides inspected in `crates/render/src/`:

- `NOVA_LOOKDEV_TIER` (`low` | `medium` | `high`; defaults to `medium`)
- `NOVA_EPOCH_UTC` (`YYYY-MM-DDTHH:MM[:SS]`; default `2026-01-01T00:00Z`), `NOVA_SIM_TIME_S` (seconds; default `0`)
- `NOVA_EARTH_TEX`, `NOVA_EARTH_CLOUDS`, `NOVA_CLOUD_EVOLVE` (`0` disables cloud drift/evolution), `NOVA_EARTH_AIM` (`1` aims directly at Earth), `NOVA_EARTH_FOVY`

### CI (`.github/workflows/ci.yml`)

Triggered on every `push` and `pull_request` (`fail-fast: false`), running `cargo test --workspace --locked --target ${{ matrix.target }}` on:

- `x86_64-pc-windows-msvc` (`windows-latest`)
- `aarch64-pc-windows-msvc` (`windows-11-arm`)

---

## Documentation Index

| Document | Contents |
| --- | --- |
| [`docs/PLAN.md`](docs/PLAN.md) | **Authoritative active plan** (19 Dec 2026): toroidal clipmap, Pre-Step-3 polish, Steps 3–10, IM-3 lighting/plume lock, Earth §15, lunar detail §16 |
| [`docs/phases.md`](docs/phases.md) | Handoff phase status, Dec 16 rendering commits, historical 13 Dec checkpoint, and open gaps |
| [`docs/lighting-shading-plume.md`](docs/lighting-shading-plume.md) | IM-3 lighting gold standard, accepted `be5a9ac` plume lock, and Earth implementation vs. plan |
| [`docs/lunar-surface-detail.md`](docs/lunar-surface-detail.md) | 16 Dec lunar surface detail analysis & reference notes (overridden by `PLAN.md` §16 where they conflict) |
| [`docs/settings-quality-tiers.md`](docs/settings-quality-tiers.md) | Quality-tier presets and settings schema notes aligned with `PLAN.md` §4 and §15 |
| [`docs/phase4-ui-and-flow.md`](docs/phase4-ui-and-flow.md) | Approved rough Phase 4 UI, flow, and `AppState` plan for Cislunar |
| [`docs/future-roadmap.md`](docs/future-roadmap.md) | Post-nominal extensions (record only) |
| [`docs/phase2-gnc.md`](docs/phase2-gnc.md) | Phase 2 GNC flight software, guidance laws, DOI, MEKF, and toggles |
| [`docs/phase3-lookdev.md`](docs/phase3-lookdev.md) | Historical 9–13 Dec Phase 3 look-dev slice log |
| [`docs/handoff-vs-plan.md`](docs/handoff-vs-plan.md) | Historical Phase 0 reconciliation of handoff vs. original plan numbering |
| [`docs/design-frame-torque-contracts.md`](docs/design-frame-torque-contracts.md) | Coordinate frame and torque sign contracts |
| [`docs/ci-matrix-plan.md`](docs/ci-matrix-plan.md) | Windows x64 + ARM64 CI matrix plan |
| [`docs/arm64-build-smoke.md`](docs/arm64-build-smoke.md) | Phase 0 Windows-on-ARM build smoke record |
| [`docs/refs/README.md`](docs/refs/README.md) | Visual reference image index |

---

## Active Roadmap & Known Gaps

### Active Phase 3 sequence ([`docs/PLAN.md`](docs/PLAN.md) §7)

- **Pre-Step-3 shader polish:** Rec.709 desaturation of sampled `BC1` albedo to remove low-altitude `RGB565` chroma splotches; multi-face frustum streaming across cube-face seams; finite clamped explicit LOD in `textureSampleLevel`.
- **Step 3 — Lunar photometry, EV exposure & filmic tone-mapping:** Lommel–Seeliger–Lambert / Hapke regolith model, `~120:1` direct-to-ambient contrast, filmic shoulder curve, grounded lander shadow parity.
- **Step 4 — `< 18 km` procedural micro-detail & 3D rock scatter:** Distance-filtered 3–4 octave fBm normal/micro-albedo and deterministic GPU-instanced basalt rocks (`0–400 m`).
- **Step 5 — Lossless `.pak` archives & streaming presets:** Delta-encoded lossless `R16` + `zstd` `.pak` packing (`~54.8 GB → ~16–20 GB`), background CPU decompression, configurable `ring_grid_size` / `max_resident_faces` / `max_tile_uploads_per_frame`.
- **Step 6 — Shared `terrain_eval` & physics collisions:** CPU LRU cache over Step 5 `.pak` tiles, deterministic `1–50 m` crater bowls (CPU + GPU), `400 Hz` sub-stepped footpad/hull contact solver, analytic boulder colliders (`> 0.20 m`), `< 1 cm` parity check, and 4 scripted drop tests.
- **Step 7 — Motion continuity & grazing filtering:** Clipmap ring-margin geomorphing, `textureSampleGrad` with finite clamped derivatives + `4×–16×` aniso, conditional lossless `R8` + `zstd` albedo upgrade.
- **Step 8 — Long-range terrain self-shadowing:** Sparse `L4–L7` DEM horizon map with incremental updates.
- **Step 9 — Lander integration, AA & touchdown VFX:** Texel-snapped 2-cascade CSM, SMAA/TAA, IM-3 exposure discipline (no heavy bloom), accepted `be5a9ac` plume untouched, spacecraft PBR/earthshine parity, physics-driven blast scour/dust VFX, auto-exposure starfield.
- **Step 10 — Integrated descent verification:** Live `100 km → 12 km → 50 m → touchdown` capture on real RTX 3060, RTX 5080, and Surface Laptop 7 hardware (**never `llvmpipe`**).

### Open Phase 2 gaps (non-blocking)

- **Proof gaps:** `pvg3d_newton_converges_on_uniform_g_truth` does not assert the full `H(tf) = 0` solve; `bilinear2d_stays_planar` discards the `solve_planar_gate` result.
- **Unmodeled / assumed items:** slosh pendulum dynamics, mascon point masses, 9-point HDA LiDAR scan geometry, full MEKF `F P Fᵀ` propagation test, NDL beam geometry, optical TRN map-match, Monte Carlo tuning, and flight-derived sensor noise sigmas.

### Post-nominal roadmap ([`docs/future-roadmap.md`](docs/future-roadmap.md))

Record only — not scheduled until Phases 0–3 are stable: variable landing sites, multi-vehicle modules (Chang'e, Apollo LM, Starship HLS, Blue Ghost, Blue Moon), post-landing soil/tip-over/thermal soak and surface ops, avionics/bus/firmware emulation, higher-fidelity sensors and VR900 propulsion/valve modeling, thermal/electrical/structural/comms models, USB controller/yoke input for `PilotMode::Manual`, deterministic replay/checkpoints, and lightweight Monte Carlo verification.
