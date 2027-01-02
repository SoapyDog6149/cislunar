# Apollo Block II Command Module Computer (CMC / Colossus 249)

This craft profile uses `backend = "native_rust"` to execute Cislunar's deterministic
entry guidance and Earth Landing System (ELS) sequencing in-process:

- Offset-CG lifting entry bank-angle modulation (`12× 411 N` hypergolic RCS roll/bank
  control targeting lunar-return corridor `γ_EI ∈ [-7.5°, -5.0°]`, nominal peak `~6–7 g`).
- Barometric / Mach ELS sequencing: forward heatshield (apex cover) pyro jettison,
  `2×` mortar drogue chutes, `3×` reefed/disreefed main ring-sail chutes, and post-splashdown
  Stable-II uprighting bag actuation.
- Models the historical Apollo Block II Command Module Computer (Raytheon Block II CMC
  running Colossus 249) natively in Rust without bundling external ROM blobs or lunar
  descent engine controller logic.
