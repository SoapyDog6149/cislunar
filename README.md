# Nova-C IM-3 Native Simulator

Private native Windows rebuild of the browser WebGL2 `index.html` **Nova-C IM-3 6-DOF lunar descent and 3D Primer Vector Guidance (PVG)** prototype, targeting **Reiner Gamma** (CLPS CP-11 / PRISM-1 reference: ~`7.585° N, 58.725° W`).

- **Stack:** Rust (`edition = "2024"`, Cargo workspace resolver `3`) + `wgpu` 24 (DirectX 12 preferred on Windows; Vulkan elsewhere, e.g. lavapipe on Linux) + `egui`/`eframe` cockpit UI (planned for Phase 4).
- **Physics core:** Hand-rolled fixed-timestep **200 Hz RK4** 6-DOF plant in `f64`, Moon-centered frame.
- **Hardware targets:**
  - **Low:** Surface Laptop 7 (Snapdragon X, Qualcomm Adreno, Windows-on-ARM) — DX12 preferred to avoid Compatibility-Pack Vulkan/Dzn issues.
  - **Medium (default):** RTX 3060 laptop.
  - **High:** RTX 5080 desktop.

> **Determinism rule:** `quality_tier` affects **rendering only**. Physics, guidance, coordinate frames, and the lunar photometric law are never gated on tier.

---

## Project Status

Implementation follows **handoff numbering** (see [`docs/phases.md`](docs/phases.md) and [`docs/handoff-vs-plan.md`](docs/handoff-vs-plan.md) for the reconciliation against `docs/PLAN.md`).

| Phase | Scope | Status | Notes |
| --- | --- | --- | --- |
| **Handoff Phase 0** | User consultation | **Done** | Stack, OS/GPU targets, and NASA dataset direction agreed. |
| **Plan Stage 0** | Tooling & contracts | **Done** | Workspace skeleton, frame/torque contracts, quality-tier schema, CI matrix notes. |
| **Phase 1** | 6-DOF core | **Done** | 200 Hz RK4 plant, locked pitch/yaw mapping, approximate 4-quad RCS, lander assets. |
| **Phase 2** | GNC flight software (headless) | **Done** *(2 open proof gaps)* | 3D PVG, 2D bilinear tangent baseline, ZEM/ZEV + HDA gate interface, 15-state MEKF, closed-loop DOI, presets/toggles. Cockpit UI is **not** Phase 2 under handoff numbering. |
| **Phase 3** | Photoreal lunar graphics | **In progress** | Reiner Gamma surface look accepted as a **checkpoint** (13 Dec 2026, Asia/Hong_Kong). Deferred surface polish is recorded in [`docs/future-roadmap.md`](docs/future-roadmap.md); other Phase 3 items continue. |
| **Phase 4** | Cockpit HUD, verification, packaging | **Not started** | `egui`/`eframe` HUD, Monte Carlo dispersion, verification, Windows x64 + ARM64 portable packaging. |

### Accepted Phase 3 Surface Checkpoint (13 Dec 2026, HKT)

- `assets/lookdev/phase3_near_frame.png` (20:33) — CloseField (~2.5 km AGL)
- `assets/lookdev/phase3_midalt_frame.png` (20:32) — NearField / mid-altitude
- `assets/lookdev/phase3_orbital_frame.png` (20:32) — Orbital full-disk (`LDEM_64` preferred path)
- `assets/lunar/reiner-gamma/surround_albedo_2048.png` (+ `1024` + `.json`, 20:33) and `detail_albedo_512.png` / `detail_normal_512.png` (19:52)

Recorded parent test run (`docs/phases.md`): `cargo test -p render --locked --offline` → **19 passed, 0 failed** (with unused-code warnings for `NacHoleTest` and `exclude_triangles_inside_nac_footprint`; no frame rate measured on Linux/lavapipe).

---

## Architecture & Workspace Crates

The root `Cargo.toml` defines a four-crate workspace (`version = "0.1.0"`, `publish = false`):

| Crate | Path | Purpose & Key Modules |
| --- | --- | --- |
| `sim` | `crates/sim/` | Headless 200 Hz 6-DOF plant, coordinate frames, gravity, actuators, guidance, MEKF, telemetry logging, and tests. Zero external crate dependencies. |
| `render` | `crates/render/` | `wgpu` 24 renderer, tier/backend selection, camera-relative reversed-Z camera, lander loader, lunar terrain/globe LOD, plume/Earth/stars modules, and the `lookdev_frame` CLI binary. Depends on `sim`, `bytemuck`, `glam`, `gltf`, `image` (`png`, `jpeg`), `flate2`, `pollster`, `serde_json`, `sha2`, `wgpu`, `memmap2`. |
| `ui` | `crates/ui/` | Placeholder (`src/lib.rs`) for the future Phase 4 `egui`/`eframe` cockpit UI. Reads simulation state only; never owns physics or frame conversions. |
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
│   ├── ephemeris.rs       # Ephemeris helpers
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
│   ├── earth.rs / .wgsl   # Earth rendering & shader
│   ├── gpu.rs             # GPU adapter initialization & auto tier detection
│   ├── lander.rs          # GLB/glTF Nova-C loader (skips Moon_Moon_0)
│   ├── lookdev.rs         # LookdevView / LookdevRequest / render_lookdev_png
│   ├── mesh.rs            # Mesh helpers
│   ├── moon_globe.rs      # LOLA LDEM_64/16 globe + altitude LOD + local collar
│   ├── plume.rs           # Nested mesh plume, engine glow quads, volumetric bounds cone
│   ├── settings.rs        # RenderSettings & PlumeMode per QualityTier
│   ├── shader.wgsl        # Core surface/lander shader
│   ├── stars.rs / .wgsl   # Starfield rendering & shader
│   ├── terrain.rs         # Moon-centered NAC 2 m heightfield & feathered albedo
│   └── toroidal.rs        # Toroidal helper module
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
- **Backend & quality tiers:** Defaults to `GraphicsBackend::Dx12` (resolves to Vulkan off Windows); `gpu.rs` auto-selects `Low` for Adreno and software adapters (`llvmpipe`) and uses heuristics for `Medium`/`High`.
- **Reiner Gamma near-field (`terrain.rs`):** Moon-centered **NASA / LROC NAC 2 m** DTM heightfield + albedo (~4 km patch, relief about `−1871.93 m` to `−1738.58 m`), true elevation with `+2 m` z-fight bias only, composited with thin UV feathering, gain match, and a **stencil coverage prepass**.
- **Whole-Moon globe & altitude LOD (`moon_globe.rs`):** Prefers **LOLA `LDEM_64`** (chunks under `assets/lunar/global/ldem_64/`) with fallback to `ldem_16.img`, textured with **LROC WAC** 16 ppd global albedo (`0–360°`).
  - **Orbital (`≥ 150 km`):** Coarse sphere (~720×360 Medium; ~360×180 Low), no local collar.
  - **Descent / mid-alt (`5 km .. 150 km`):** Denser sphere (Medium ~1440×720) + local LDEM collar (~0.02–0.03° posts, ±2–3°).
  - **Near / High Gate (`< 5 km`):** Denser sphere + tighter local collar + feathered gain-matched NAC 2 m mesh.
- **Lander (`lander.rs`):** Loads Nova-C GLB/glTF, skips `Moon_Moon_0`, and never imports `Moon_Surface_*` textures.
- **Plume, Earth, stars:** Mesh vacuum plume path started in `plume.rs` (`nested_mesh_plume`, `engine_glow_quads`, `volumetric_bounds_cone`; volumetric rendering by tier is still TODO). `earth.rs`/`.wgsl`, `stars.rs`/`.wgsl`, and `toroidal.rs` are also present in `crates/render/src/`.

---

## Assets & Configuration Layout

### `assets/`

```text
assets/
├── lander/
│   ├── Nova-C_Lunar_IM-1_MISSION.glb
│   ├── model.gltf, model.bin, info.json, README.md
│   └── textures/                  # M-1_A_* and M-1_B_* PBR maps (Base_color, Metallic, Mixed_AO, Normal_OpenGL, ORM, Roughness)
├── lunar/
│   ├── global/
│   │   ├── ldem_64/               # Chunked LOLA LDEM_64 global DEM (+ ldem_64.lbl, ldem_64.manifest.json)
│   │   ├── ldem_16.img, ldem_16.lbl
│   │   ├── wac_global_16ppd_0_360.png
│   │   └── README.md, README.json
│   └── reiner-gamma/
│       ├── nac_dtm_reiner_2m_albedo_2048.png
│       ├── nac_dtm_reiner_2m_height_2048.png, nac_dtm_reiner_2m_height_2048.json
│       ├── surround_albedo_1024.png, surround_albedo_2048.png, surround_albedo_2048.json
│       ├── detail_albedo_512.png, detail_normal_512.png
│       └── README.md
├── earth/
│   ├── blue_marble_clouds_8192x4096.jpg
│   ├── bmng_january_5400x2700.jpg
│   ├── bmng_topo_bathy_jan_5400.jpg
│   └── earth_clouds_8192x4096.png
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

Raw source GeoTIFFs (~99.7 MB browse mosaic, ~418 MB DTM) and the original model zip (~111 MB) are kept out of git.

### `config/settings.example.toml`

`config/settings.example.toml` (`schema_version = 1`) is currently a **draft schema** and is **not read by any code yet**. It documents:

- **`[graphics]`:** `tier_selection` (`"auto"` / `"manual"`), `quality_tier` (`"low"` / `"medium"` / `"high"`), `backend` (`"dx12"` / `"vulkan_debug_only"`), `vsync`, `fps_cap`.
- **`[graphics.tier_overrides]`:** optional commented overrides (`clipmap_levels`, `shadow_cascades`, `plume`).
- **`[physics]`:** recorded non-tunable contract (`fixed_rate_hz = 200`, `state_precision = "f64"`, `state_frame = "moon_centered"`).
- **`[render_precision]`:** `camera_relative = true`, `transform_precision = "f32"`, `depth = "reversed_z_depth32float"`.
- **`[assets]`:** `asset_dir = "assets"`, `lunar_surface_source = "nasa"`.

Schema notes: [`docs/settings-quality-tiers.md`](docs/settings-quality-tiers.md).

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

`crates/render/src/bin/lookdev_frame.rs` renders a `1280×720` PNG using positional arguments `[out_png] [assets_dir] [view] [stride]` and an optional `NOVA_LOOKDEV_TIER` environment variable (`low` | `medium` | `high`; defaults to `medium`):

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

### CI (`.github/workflows/ci.yml`)

Triggered on every `push` and `pull_request` (`fail-fast: false`), running `cargo test --workspace --locked --target ${{ matrix.target }}` on:

- `x86_64-pc-windows-msvc` (`windows-latest`)
- `aarch64-pc-windows-msvc` (`windows-11-arm`)

---

## Documentation Index

| Document | Contents |
| --- | --- |
| [`docs/phases.md`](docs/phases.md) | Authoritative handoff phase status, checkpoint timestamps, and open gaps |
| [`docs/PLAN.md`](docs/PLAN.md) | Full stack research, architecture plan, and later standards (§21–§23) |
| [`docs/handoff-vs-plan.md`](docs/handoff-vs-plan.md) | Reconciliation of handoff vs. plan phase numbering |
| [`docs/phase2-gnc.md`](docs/phase2-gnc.md) | Phase 2 GNC flight software, guidance laws, DOI, MEKF, and toggles |
| [`docs/phase3-lookdev.md`](docs/phase3-lookdev.md) | Phase 3 look-dev history, texture provenance, and altitude LOD table |
| [`docs/future-roadmap.md`](docs/future-roadmap.md) | Post-nominal extensions and deferred surface polish (record only) |
| [`docs/design-frame-torque-contracts.md`](docs/design-frame-torque-contracts.md) | Coordinate frame and torque sign contracts |
| [`docs/settings-quality-tiers.md`](docs/settings-quality-tiers.md) | Quality-tier settings schema notes |
| [`docs/lighting-shading-plume.md`](docs/lighting-shading-plume.md) | Lighting, shading, and plume standards |
| [`docs/lunar-surface-detail.md`](docs/lunar-surface-detail.md) | Lunar surface detail standards |
| [`docs/ci-matrix-plan.md`](docs/ci-matrix-plan.md) | Windows x64 + ARM64 CI matrix notes |
| [`docs/arm64-build-smoke.md`](docs/arm64-build-smoke.md) | Windows-on-ARM build smoke notes |
| [`docs/refs/README.md`](docs/refs/README.md) | Visual reference image index |

---

## Known Gaps & Roadmap

### Open Phase 2 gaps (non-blocking)

- **Proof gaps:** `pvg3d_newton_converges_on_uniform_g_truth` does not assert the full `H(tf) = 0` solve; `bilinear2d_stays_planar` discards the `solve_planar_gate` result.
- **Unmodeled / assumed items:** slosh pendulum dynamics, mascon point masses, 9-point HDA LiDAR scan geometry, full MEKF `F P Fᵀ` propagation test, NDL beam geometry, optical TRN map-match, Monte Carlo tuning, and flight-derived sensor noise sigmas.

### Phase 3 remaining & deferred items

- **Remaining Phase 3 core work:** volumetric plume by tier, terrain self-shadow / shadow cascades, fuller lunar photometric BRDF beyond the prelit NAC + underlay path, and tier validation on real GPUs (RTX 3060, RTX 5080, Surface Laptop 7 Adreno).
- **Deferred surface polish (accepted checkpoint caveats):** close-view left bright blocky patch and right streaking/speckled edge; mid-alt hard vertical strip edge, limb-side streaking, and lower contrast vs. the NAC strip; whole-Moon clipmap/quadtree LOD; optional procedural close-up detail after real NASA data paths settle.

### Post-nominal roadmap (`docs/future-roadmap.md`)

Record only — not scheduled until Phases 0–3 are stable: variable landing sites, multi-vehicle modules (Chang'e, Apollo LM, Starship HLS, Blue Ghost, Blue Moon), post-landing soil/tip-over/thermal soak and surface ops, avionics/bus/firmware emulation, higher-fidelity sensors and VR900 propulsion/valve modeling, thermal/electrical/structural/comms models, USB controller/yoke input for `PilotMode::Manual`, deterministic replay/checkpoints, and lightweight Monte Carlo verification.
