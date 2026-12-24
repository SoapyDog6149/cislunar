<p align="center">
  <img src="https://images-assets.nasa.gov/image/as08-14-2383/as08-14-2383~large.jpg" alt="Apollo 8 Earthrise (AS08-14-2383)" width="100%">
</p>
<p align="center">
  <em>Apollo 8 Earthrise &mdash; AS08-14-2383 / NASA (Public Domain)</em>
</p>

# Cislunar

A 6-DOF lunar descent and GNC simulator built in Rust (edition 2024) and `wgpu`, featuring physically-based orbital lighting, multi-lander configuration, real LRO lunar terrain, and an X-Plane 12-inspired mission setup UI.

## Current Status

| Branch | HEAD | Summary |
| --- | --- | --- |
| `main` | `0489cf1` | Phase 3 high/medium/low simulation and rendering fixes landed: `zemzev`, empty-tank thrust gate, portable asset paths, toroidal height precision, MEKF, WGSL uniformity, PVG/bilinear, loader safety, CG offset, and `stars` `COPY_DST`. |
| `phase3-visual` | `15e50fe` | Visual look-dev branch for lunar terrain, lighting, and rendering work. |
| `feat/phase4-ui-prototype` | `34c17f6` | Active Phase 4 UI prototype (not yet merged into `main`): boot splash, main menu, mission configuration, 2D `Site` map and 3D `Wide` orbital globe with projected Keplerian orbit ring and `Ap`/`Pe` markers, UTC-synced terminator, illumination schematic, `Configure` sub-view, 5-tab `Settings` screen, and `ScenarioLoading`. |

Remaining Phase 4 screens not yet implemented: `Load Saved State`, `Guided Tutorials`, `Resume Last Mission`, Pause Menu, live HUD wiring, and Post-Landing Summary.

## Architecture

### Workspace Crates

| Directory | Responsibility |
| --- | --- |
| `crates/sim` | 6-DOF flight dynamics, propulsion, GNC, navigation/estimation, and fault modeling. |
| `crates/render` | `wgpu` rendering pipeline, orbital/solar lighting, lunar terrain, Earth/starfield rendering, and shaders. |
| `crates/ui` | `egui`-based mission setup UI, boot/menu screens, orbital/site previews, settings, and `cislunar-ui-preview` harness. |
| `crates/assets-tooling` | Asset preparation, ingestion, and conversion utilities. |

### Asset Directories

| Directory | Contents |
| --- | --- |
| `assets/lunar/` | Lunar terrain and global imagery (including LRO WAC mosaic assets). |
| `assets/lander/` | Multi-lander geometry, material, and reference assets. |
| `assets/earth/` | Earth textures and visual assets. |
| `assets/stars/` | Starfield catalog/texture assets. |
| `assets/lookdev/` | Look-development scenes and lighting reference assets. |

## Quick Start

Build and run the workspace test suite from the repository root:

```bash
cargo build --workspace
cargo test --workspace
```

### UI Preview Harness (`feat/phase4-ui-prototype`)

On the `feat/phase4-ui-prototype` branch, `crates/ui` provides a standalone preview binary (`cislunar-ui-preview`) for inspecting individual screens and running the automated demo tour:

```bash
cargo run -p ui --bin cislunar-ui-preview -- --main-menu
```

Supported CLI flags:

- `--slide <i>` &mdash; Open boot loading screen pinned to slide index `i`.
- `--main-menu` &mdash; Open the main menu screen directly.
- `--mission-config` &mdash; Open mission configuration (`Site` / `Wide` views).
- `--config-orbit` &mdash; Open mission configuration on the orbit configuration view.
- `--config-customize` &mdash; Open mission configuration on the `Configure` sub-view (payload, consumables, failures).
- `--settings` &mdash; Open the 5-tab `Settings` screen.
- `--scenario-loading` &mdash; Open the `ScenarioLoading` transition screen.
- `--demo-tour` &mdash; Run the automated wall-clock demo tour through the UI screens.

## Documentation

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

Note: `docs/splash-photos.md` currently exists only on the `feat/phase4-ui-prototype` branch and is not yet present on `main`.

## Data & Imagery Credits

- **Apollo 8 Earthrise (`AS08-14-2383`):** NASA / Public Domain.
- **LRO WAC Global Mosaic:** NASA Lunar Reconnaissance Orbiter Wide Angle Camera imagery (public domain).
