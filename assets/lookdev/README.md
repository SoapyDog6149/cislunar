# Look-dev frames (Phase 3)

## phase3_first_frame.png

Offscreen wgpu render (lavapipe on Linux CI/dev boxes; DX12 on Windows):

- Nova-C lander from `assets/lander/model.gltf` (node `Moon_Moon_0` skipped)
- NASA LROC NAC Reiner 2 m orthophoto crop as ground albedo
  (`assets/lunar/reiner-gamma/`) — **not** the zip `Moon_Surface_*` ground
- Black lunar sky (no atmosphere)
- One directional sun
- Camera-relative f32 positions + reversed-Z `Depth32Float`
- No Earth sphere (Blue Marble not obtained in this slice)
- No cockpit / egui

Regenerate:

```bash
cargo run -p render --bin lookdev_frame -- assets/lookdev/phase3_first_frame.png assets
```

The near-field ground plane maps the full NASA crop across ~120 m for visibility
under a close camera. World-scale clipmaps at true 2 m/px come later.
