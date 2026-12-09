# Nova-C IM-3 native simulator

Private. Native Windows rebuild of the Nova-C IM-3 6-DOF lunar descent and 3D Primer Vector Guidance prototype, landing at Reiner Gamma.

Stack: Rust + wgpu (DirectX 12 forced on Windows) + egui/eframe cockpit, hand-rolled fixed-timestep 200 Hz RK4 6-DOF core.

## Status: Phase 1 (deterministic 6-DOF core)

| Crate | Role | Content |
|---|---|---|
| `crates/sim` | 6-DOF core | Frame-tagged types, locked pilot mapping, approximate 4-quad RCS, TVC, RK4 plant, point-mass gravity, DOI burn log, headless tests |
| `crates/render` | wgpu rendering (later) | `QualityTier` schema only |
| `crates/ui` | egui cockpit (later) | placeholder |
| `crates/assets-tooling` | offline asset baking (later) | placeholder |

No PVG, MEKF, cockpit UI, plume, or terrain rendering yet (Phase 2+).

Docs:
- `docs/design-frame-torque-contracts.md` — frames, locked pitch/yaw, TVC/RCS, dynamics
- `docs/settings-quality-tiers.md` + `config/settings.example.toml`
- `docs/ci-matrix-plan.md`, `docs/arm64-build-smoke.md`
- `docs/handoff-vs-plan.md`

## Build (dev host)

```
cargo test --workspace --locked
```

## Assets

Under `assets/`:
- `assets/lander/` — GLB, glTF+bin, `M-1_*` lander textures.
- `assets/discarded-zip-lunar-ground/` — zip `Moon_Surface_*` / `Ground_opacity.jpg` archived only; **not** the lunar-surface source (NASA / RSS-Textures later).

The original model zip (~111 MB) is not in git (GitHub 100 MB file limit). Duplicate exports (`file.osgjs`, wireframe, preview JPEGs) are omitted.
