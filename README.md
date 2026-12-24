<p align="center">
  <img src="docs/assets/hero.png" alt="Cislunar — Apollo 8 Earthrise (AS08-14-2383)" width="100%">
</p>
<p align="center">
  <em>Apollo 8 Earthrise &mdash; AS08-14-2383 / NASA (Public Domain)</em>
</p>

# Cislunar

A 6-DOF lunar descent and GNC simulator built in Rust (edition 2024) and `wgpu`, featuring physically-based orbital lighting, multi-lander configuration, real LRO lunar terrain, and an interactive mission setup interface.

## Capabilities & Technical Architecture

### Simulation & GNC (`crates/sim`)

- **Rigid-Body Dynamics & Propagation:** 6-DOF equations of motion (`dynamics.rs`) with RK4 integration, propellant mass depletion, center-of-gravity shift, orbital propagation (`orbit.rs`), coordinate frame transforms (`frames.rs`), lunar gravity (`gravity.rs`), and ephemeris evaluation (`ephemeris.rs`).
- **Guidance (`crates/sim/src/guidance/`):**
  - `zemzev.rs` &mdash; Zero-Effort-Miss / Zero-Effort-Velocity powered-descent guidance with empty-tank thrust gating.
  - `pvg3d.rs` &mdash; 3D Powered-Explicit/Powered-Vacuum Guidance trajectory optimization.
  - `bilinear2d.rs` &mdash; 2D bilinear guidance/table interpolation support.
  - `doi.rs` &mdash; Descent Orbit Insertion targeting and sequencing.
- **Navigation & Attitude Control:** Multiplicative Extended Kalman Filter (`mekf.rs`) fusing IMU and star-tracker measurements; RCS thruster layout modeling (`rcs_layout.rs`), torque allocation and attitude control (`attitude_ctrl.rs`), main/throttle actuator dynamics (`actuators.rs`, `servo.rs`), and pilot input handling (`pilot.rs`).
- **Mission Configuration & Telemetry:** Scenario/vehicle configuration (`config.rs`, `mission.rs`), physical constants (`constants.rs`), and flight data logging (`log.rs`).

### Rendering (`crates/render`)

- **`wgpu` + WGSL Pipeline (`gpu.rs`, `shader.wgsl`):** Physically-based directional solar lighting, earthshine, and GPU capability/quality tier detection (`detect_tier` in `settings.rs`).
- **Lunar Terrain & Globe:** Toroidal clipmap terrain representation (`toroidal.rs`, `terrain.rs`) driven by LRO/SLDEM height data, paired with a global lunar sphere pass (`moon_globe.rs`).
- **Vehicles & Meshes:** glTF/GLB lander loading and mesh pipeline (`lander.rs`, `mesh.rs`).
- **Celestial & Atmosphere/Plume Passes:** Dedicated Earth pass (`earth.rs`, `earth.wgsl`), starfield pass (`stars.rs`, `stars.wgsl`), camera controller (`camera.rs`), and Prandtl-Meyer vacuum plume expansion model (`plume.rs`).
- **Look-Dev Binary:** Offline frame renderer at `crates/render/src/bin/lookdev_frame.rs` supporting `lookdev.rs`.

### Asset Tooling (`crates/assets-tooling`)

Offline preparation, ingestion, and conversion utilities (`lib.rs`) for lunar DEM/mosaic tiles, vehicle meshes, and star catalog assets.

### Frontend & Mission Configuration (`crates/ui`, on `feat/phase4-ui-prototype`)

Built with `egui` using a translucent charcoal-slate layout (`rgba(16, 21, 28, 0.88)`), `2 px` corner radii, `1 px` hairlines, `#1E7BB8` accent, and tabular monospace numerals:

- **Asynchronous Asset Preloading:** Non-blocking background `std::thread` texture decoding with `mpsc` channel handoff and `ctx.request_repaint()` notifications on completion.
- **19-Slide Boot Sequence (`screens/boot.rs`):** Full-bleed photography rotation with auto-advance into the main menu (`screens/menu.rs`) after loading completes.
- **Multi-Vehicle Catalog & Fault Injection (`screens/config.rs`):** Live Tsiolkovsky $\Delta V$ calculation alongside a 6-fault GNC and propulsion injection table (`At alt` / `At T+` triggers and configurable thresholds).
- **Dual Map & Orbital Preview (`screens/config.rs`):**
  - `Site` view &mdash; 2D LRO WAC regional crop supporting drag-to-pan across the `0°/360°` seam, double-click landing pin placement, and cartographic labels.
  - `Wide` view &mdash; CPU ray-sphere 3D Moon globe with UTC-synced subsolar terminator (`subsolar_lat_lon_from_epoch()`), projected Keplerian orbit ring with occluded back arc and `Ap`/`Pe`/`ν` markers, and non-blocking inclination reachability and subsurface perilune warnings.
- **Solar & Horizon Schematic (`screens/config.rs`):** Real-time solar elevation and `cot(elevation)` shadow projection diagram.
- **5-Tab Settings Screen (`screens/settings.rs`):**
  - `Graphics` &mdash; Quality tier and rendering options.
  - `Audio` &mdash; Vacuum-authentic vs. cinematic acoustic model toggle.
  - `Physics & Sim` &mdash; Realism lock and simulation parameters.
  - `Controls & Bindings` &mdash; Keybinding remapping with live conflict detection.
  - `Controller / HOTAS` &mdash; Deadzone, expo curve, and live axis readout.
- **Transition & HUD Modules:** `screens/loading.rs` (`ScenarioLoading`), `screens/hud.rs`, `contracts.rs`, `mock.rs`, and `theme.rs`.

## Repository Layout

```text
cislunar/
├── crates/
│   ├── assets-tooling/
│   │   └── src/lib.rs
│   ├── render/
│   │   └── src/
│   │       ├── bin/lookdev_frame.rs
│   │       ├── camera.rs
│   │       ├── earth.rs, earth.wgsl
│   │       ├── gpu.rs
│   │       ├── lander.rs
│   │       ├── lib.rs
│   │       ├── lookdev.rs
│   │       ├── mesh.rs
│   │       ├── moon_globe.rs
│   │       ├── plume.rs
│   │       ├── settings.rs
│   │       ├── shader.wgsl
│   │       ├── stars.rs, stars.wgsl
│   │       ├── terrain.rs
│   │       └── toroidal.rs
│   ├── sim/
│   │   └── src/
│   │       ├── actuators.rs
│   │       ├── attitude_ctrl.rs
│   │       ├── config.rs
│   │       ├── constants.rs
│   │       ├── dynamics.rs
│   │       ├── ephemeris.rs
│   │       ├── frames.rs
│   │       ├── gravity.rs
│   │       ├── guidance/
│   │       │   ├── bilinear2d.rs
│   │       │   ├── doi.rs
│   │       │   ├── mod.rs
│   │       │   ├── pvg3d.rs
│   │       │   └── zemzev.rs
│   │       ├── lib.rs
│   │       ├── log.rs
│   │       ├── mekf.rs
│   │       ├── mission.rs
│   │       ├── orbit.rs
│   │       ├── pilot.rs
│   │       ├── rcs_layout.rs
│   │       ├── servo.rs
│   │       └── tests.rs
│   └── ui/
│       └── src/lib.rs            # Expanded with screens/ on feat/phase4-ui-prototype
├── assets/
│   ├── earth/
│   ├── lander/
│   ├── lookdev/
│   ├── lunar/
│   └── stars/
└── docs/
    ├── PLAN.md
    ├── arm64-build-smoke.md
    ├── ci-matrix-plan.md
    ├── design-frame-torque-contracts.md
    ├── future-roadmap.md
    ├── handoff-vs-plan.md
    ├── lighting-shading-plume.md
    ├── lunar-surface-detail.md
    ├── phase2-gnc.md
    ├── phase3-lookdev.md
    ├── phase4-ui-and-flow.md
    ├── phases.md
    ├── settings-quality-tiers.md
    └── refs/
```

## Branch Status & Recent Changes

| Branch | HEAD | Summary |
| --- | --- | --- |
| `main` | `0489cf1` | Phase 3 high/medium/low simulation and rendering fixes landed: `zemzev` guidance updates, empty-tank thrust gate, portable asset paths, toroidal height precision, MEKF fixes, WGSL uniformity, PVG/bilinear fixes, loader safety, CG offset, and `stars` `COPY_DST`. |
| `phase3-visual` | `15e50fe` | Visual look-development branch for lunar terrain, lighting, and rendering work. |
| `feat/phase4-ui-prototype` | `34c17f6` | Active Phase 4 UI prototype (not yet merged into `main`): boot splash, main menu, mission configuration (`Site` / `Wide` / `Configure`), 5-tab `Settings`, and `ScenarioLoading`. |

Remaining Phase 4 screens not yet implemented: `Load Saved State`, `Guided Tutorials`, `Resume Last Mission`, Pause Menu, live HUD wiring, and Post-Landing Summary.

## Build, Test & Preview CLI

Build and run the workspace test suite from the repository root:

```bash
cargo build --workspace
cargo test --workspace
```

### UI Preview Harness (`feat/phase4-ui-prototype`)

On the `feat/phase4-ui-prototype` branch, `crates/ui` exposes the standalone `cislunar-ui-preview` binary:

```bash
cargo run -p ui --bin cislunar-ui-preview -- --main-menu
```

| Flag | Behavior |
| --- | --- |
| `--slide <i>` | Open boot loading screen pinned to slide index `i`. |
| `--main-menu` | Open the main menu screen directly. |
| `--mission-config` | Open mission configuration (`Site` / `Wide` views). |
| `--config-orbit` | Open mission configuration focused on orbit parameters. |
| `--config-customize` | Open mission configuration on the `Configure` sub-view (payload, consumables, failures). |
| `--settings` | Open the 5-tab `Settings` screen. |
| `--scenario-loading` | Open the `ScenarioLoading` transition screen. |
| `--demo-tour` | Run the automated wall-clock demo tour through the UI screens. |

## Documentation Index

- [docs/PLAN.md](docs/PLAN.md) &mdash; Project plan and overall engineering design.
- [docs/phases.md](docs/phases.md) &mdash; Phase breakdown and milestones.
- [docs/future-roadmap.md](docs/future-roadmap.md) &mdash; Planned follow-on work beyond current phases.
- [docs/handoff-vs-plan.md](docs/handoff-vs-plan.md) &mdash; Comparison of handoff state against the plan.
- [docs/phase2-gnc.md](docs/phase2-gnc.md) &mdash; Phase 2 GNC design notes.
- [docs/phase3-lookdev.md](docs/phase3-lookdev.md) &mdash; Phase 3 visual look-development notes.
- [docs/phase4-ui-and-flow.md](docs/phase4-ui-and-flow.md) &mdash; Phase 4 UI architecture and screen flow.
- [docs/design-frame-torque-contracts.md](docs/design-frame-torque-contracts.md) &mdash; Coordinate frame and torque contracts.
- [docs/lighting-shading-plume.md](docs/lighting-shading-plume.md) &mdash; Physically-based lighting, shading, and plume model notes.
- [docs/lunar-surface-detail.md](docs/lunar-surface-detail.md) &mdash; Lunar surface detail and terrain pipeline notes.
- [docs/settings-quality-tiers.md](docs/settings-quality-tiers.md) &mdash; Quality tier and graphics settings specification.
- [docs/ci-matrix-plan.md](docs/ci-matrix-plan.md) &mdash; CI build/test matrix plan.
- [docs/arm64-build-smoke.md](docs/arm64-build-smoke.md) &mdash; ARM64 build smoke notes.

Note: `docs/splash-photos.md` currently exists only on `feat/phase4-ui-prototype` and is not yet present on `main`.

## Data & Imagery Credits

- **Apollo 8 Earthrise (`AS08-14-2383`):** NASA / Public Domain.
- **LRO WAC Global Mosaic:** NASA Lunar Reconnaissance Orbiter Wide Angle Camera imagery (public domain).
