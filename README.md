# Nova-C IM-3 native simulator

Private. Native Windows rebuild of the Nova-C IM-3 6-DOF lunar descent and 3D Primer Vector Guidance prototype, landing at Reiner Gamma.

Stack: Rust + wgpu (DirectX 12 forced on Windows) + egui/eframe cockpit, hand-rolled fixed-timestep 200 Hz 6-DOF core.

## Status: Phase 0 (tooling & contracts)

| Crate | Role | Phase 0 content |
|---|---|---|
| `crates/sim` | 6-DOF core, frames, actuators (later) | Frame-tagged vector/attitude types, TVC torque contract, RCS pod types (layout TBD), reference constants, contract tests |
| `crates/render` | wgpu rendering (later) | `QualityTier` (Low / Medium default / High), tier selection, backend preference |
| `crates/ui` | egui cockpit (later) | placeholder |
| `crates/assets-tooling` | offline asset baking (later) | placeholder, asset policy note |

No third-party dependencies. No integrator, RCS dynamics, guidance or rendering yet.

Docs:
- `docs/design-frame-torque-contracts.md`: frame and torque contracts
- `docs/settings-quality-tiers.md` + `config/settings.example.toml`: quality tiers and settings schema
- `docs/ci-matrix-plan.md`: CI matrix (x86_64 and aarch64 Windows MSVC)
- `docs/arm64-build-smoke.md`: ARM64 status
- `docs/handoff-vs-plan.md`: handoff vs plan reconciliation

## Build (dev host, Linux x64)

```
cargo test --workspace
```

## Assets

The Nova-C model zip and GLB are not in git. The lunar ground from that zip (`Moon_Moon_0`, `Moon_Surface_*`, `Ground_opacity.jpg`) is discarded; lunar surface data comes later from NASA or processed RSS-Textures Moon presets.
