# Nova-C IM-3 native simulator

Private. Native Windows rebuild of the Nova-C IM-3 6-DOF lunar descent and 3D Primer Vector Guidance prototype, landing at Reiner Gamma (7.585° N, 58.725° W).

Stack: Rust + wgpu (DirectX 12 on Windows) + egui/eframe cockpit (later), hand-rolled fixed-timestep 200 Hz RK4 6-DOF core.

## Status

Phase status (handoff numbering, facts vs open gaps): **[`docs/phases.md`](docs/phases.md)**.

- **Handoff Phase 0** — user consultation (done). **Plan stage 0** — tooling & contracts (done). Numbering mismatch: `docs/handoff-vs-plan.md`.
- **Phase 1** — RK4 200 Hz 6-DOF, locked pitch/yaw, approximate RCS, lander assets (done).
- **Phase 2** — GNC (handoff): 3D PVG, 2D bilinear tangent baseline, ZEM/ZEV, 15-state MEKF, toggles/presets (done; two open proof gaps in `docs/phases.md`). Cockpit UI is **not** Phase 2.
- **Phase 3** — photoreal lunar graphics (**in progress**). wgpu look-dev, NASA NAC 2 m Moon-centered patch, LDEM_64 globe, altitude LOD, stencil coverage, site-local NASA surround. **Surface look accepted as checkpoint** by Darren on 13 Dec 2026 (remaining margin/seam issues deferred — see `docs/phases.md` and `docs/future-roadmap.md`).
- **Phase 4** — cockpit HUD, verification, Windows x64 + ARM64 packaging (**not started**).

Future / post-nominal (record only): [`docs/future-roadmap.md`](docs/future-roadmap.md).

Plan and visual standards (read before building): [`docs/PLAN.md`](docs/PLAN.md), [`docs/lighting-shading-plume.md`](docs/lighting-shading-plume.md). Reference images: [`docs/refs/`](docs/refs/README.md).

Also: `docs/phase2-gnc.md`, `docs/phase3-lookdev.md`, `docs/design-frame-torque-contracts.md`.

```bash
cargo test --workspace --locked
```

The zip's lunar ground is archived under `assets/discarded-zip-lunar-ground/` and is not used as terrain.
