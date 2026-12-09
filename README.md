# Nova-C IM-3 native simulator

Private. Native Windows rebuild of the Nova-C IM-3 6-DOF lunar descent and 3D Primer Vector Guidance prototype, landing at Reiner Gamma (7.585° N, 58.725° W).

Stack: Rust + wgpu (DirectX 12 on Windows) + egui/eframe cockpit (later), hand-rolled fixed-timestep 200 Hz RK4 6-DOF core.

## Status

- **Phase 0** — workspace, frame/torque contracts, quality tiers, CI matrix.
- **Phase 1** — RK4 200 Hz 6-DOF, locked pitch/yaw, approximate RCS, lander assets on GitHub.
- **Phase 2** — GNC (handoff): 3D PVG, 2D bilinear tangent (planar baseline), ZEM/ZEV + HDA gate interface, 15-state MEKF, assumption toggles/presets, closed-loop attitude + DOI.
- **Phase 3** — wgpu look-dev with **NASA NAC 2 m heightfield** terrain (true 2 m/post scale) + co-registered albedo, Nova-C lander (zip ground skipped), black sky, quality-tier render settings, camera-relative + reversed-Z. See `assets/lookdev/phase3_heightfield_frame.png`. No cockpit UI yet (Phase 4).

See `docs/phase2-gnc.md` and `docs/design-frame-torque-contracts.md`.

```bash
cargo test --workspace --locked
```

The zip's lunar ground is archived under `assets/discarded-zip-lunar-ground/` and is not used as terrain.
