# Look-dev frames (Phase 3)

## phase3_heightfield_frame.png (current)

Offscreen wgpu render (lavapipe on Linux; DX12 on Windows):

- Displaced **heightfield mesh** from NASA LROC NAC 2 m DTM (`nac_dtm_reiner_2m_height_2048.*`)
- True horizontal scale: **2 m/post**, **~4096 m** patch (not squashed onto a 120 m plane)
- Co-registered NASA NAC orthophoto albedo
- Normals from the heightfield (finite differences); low sun for rim/slope shading
- Nova-C lander (`Moon_Moon_0` skipped)
- Black lunar sky; no Earth (Blue Marble not obtained); no cockpit

Local tangent-plane DEM (Moon curvature sagitta ~1 m over 4 km). **Not** a spherical clipmap.

Regenerate (full 2 m grid):

```bash
cargo run -p render --release --bin lookdev_frame -- \
  assets/lookdev/phase3_heightfield_frame.png assets 1
```

Optional third arg = post stride (`1` = 2 m, `2` = 4 m, …).

## phase3_first_frame.png (development archive)

Earlier flat-plane albedo look-dev. Kept for history. Flat plane path remains in code
only as `load_nasa_reiner_plane_dev_fallback` / `near_field_plane_dev_only`.
