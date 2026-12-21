# Phase status (handoff numbering)

Implementation phases follow the **handoff** numbering. The plan’s Phase 0 means
tooling/contracts; the handoff’s Phase 0 means user consultation. See
`docs/handoff-vs-plan.md` for the full reconciliation.

Facts below are from the repo and parent/agent runs. Assumptions are labeled.

---

## Handoff Phase 0 — User consultation

**Status: done.**

Stack (Rust + wgpu / DX12, egui later), OS/GPU targets, and dataset direction
were decided with Darren before scaffolding. Stage 0 was approved to start.

---

## Plan Phase 0 / stage 0 — Tooling and contracts

**Status: done.**

Workspace skeleton, frame/torque contracts (`docs/design-frame-torque-contracts.md`),
quality-tier schema (`docs/settings-quality-tiers.md`), CI matrix notes
(`docs/ci-matrix-plan.md`, `docs/arm64-build-smoke.md`), and the handoff-vs-plan
diff (`docs/handoff-vs-plan.md`).

---

## Phase 1 — 6-DOF core

**Status: done.**

- RK4 fixed-timestep **200 Hz** 6-DOF plant (handoff choice; physics remains
  bit-identical and independent of render tier).
- Locked pitch/yaw, approximate RCS.
- Lander assets on GitHub.
- Regression framing for body-vs-inertial / DOI off-axis hypotheses is recorded
  in the handoff-vs-plan note; both remain hypotheses where they disagree.

---

## Phase 2 — GNC (handoff scope)

**Status: done**, with two open **proof** gaps (non-blocking for graphics).

Landed (handoff Phase 2; cockpit UI is **not** Phase 2 under handoff numbering):

- 3D Primer Vector Guidance (PVG).
- 2D bilinear tangent steering as the uniform-gravity planar baseline.
- ZEM/ZEV + HDA gate interface.
- 15-state MEKF.
- Assumption toggles and presets (IDEAL / NOMINAL / STRESS / CUSTOM).
- Closed-loop attitude + DOI path.

Open proof gaps (do not invent test outcomes beyond this):

1. Full `H(tf)=0` solve is **not** asserted (`pvg3d_newton_converges_on_uniform_g_truth`
   does not cover the full terminal constraint).
2. `bilinear2d_stays_planar` discards the `solve_planar_gate` result.

Detail: `docs/phase2-gnc.md`.

---

## Phase 3 — Photoreal lunar graphics

**Status: in progress.** Active graphical architecture and sequencing are governed
by **[`docs/PLAN.md`](PLAN.md)** (updated 19 Dec 2026).

### Landed on `main` (facts)

- wgpu 24 look-dev (DX12 forced on Windows; Vulkan / lavapipe on Linux).
- Quality tiers → render settings (`crates/render/src/settings.rs`): Low ≈ Surface
  Laptop 7 Adreno, Medium ≈ RTX 3060 default, High ≈ RTX 5080. Physics step is
  never taken from these knobs.
- Camera-relative `f32` + reversed-Z `Depth32Float`.
- **Earth shading (`0c5e6b0`, 16 Dec 2026):** analytic sphere impostor
  (`crates/render/src/earth.rs`, `earth.wgsl`, `crates/sim/src/ephemeris.rs`),
  defaulting to `earth/bmng_topo_bathy_jan_5400.jpg` + `earth/earth_clouds_8192x4096.png`
  with CPU mip chains, narrow terminator, simulated-time cloud drift/evolution
  (`NOVA_CLOUD_EVOLVE=0` disables), single-scattering Rayleigh/Mie/ozone atmosphere
  (`RT = 1.015696`, ~100 km), `SUN_STEPS = 6`, hardcoded disk `VIEW_STEPS = 8`,
  tier-switched limb `shell_steps` (`4` Low, `8` Medium/High), night-faded
  `MS_AMBIENT = 0.035`, and in-shader `tonemap_filmic`. *Still planned in
  `PLAN.md` §15:* tier-switched BMNG map resolutions (`8k`/`21k`), `8+` High-tier
  steps, optional ocean mask brightening, optional Black Marble night lights, and
  full removal of `MS_AMBIENT`.
- **Accepted `n3` lunar globe lighting (`7d50cdf`, 16 Dec 2026):** sharper DEM
  globe normals, less Lommel–Seeliger flattening, longitude wrap on globe albedo.
- **BSC5 starfield (`68988ec`, 16 Dec 2026):** Yale Bright Star Catalogue placed
  by simulated time and IAU lunar orientation (`crates/render/src/stars.rs`,
  `stars.wgsl`, `assets/stars/`), drawn behind the Moon, Earth, and lander.
- **Phase 1 global SLDEM surface checkpoint (`340caa3`, 16 Dec 2026):** lunar
  clipmap, look-dev views, and diagnostic toggles.
- **Toroidal lunar clipmap streaming (`4217f81`, 16 Dec 2026):** replaces the
  static 4096 atlas below 150 km with camera-centered toroidal `L0–L8` `R16`
  height (`~59 m/px`) and `L0–L7` `BC1` albedo (`~100 m/px`) tiles
  (`crates/render/src/toroidal.rs`), and samples collar albedo with explicit
  `textureSampleLevel(..., 0.0)` to resolve low-altitude derivative-`NaN`
  speckles/bleed-through.
- **Accepted plume:** `be5a9ac` faint vacuum methalox plume (locked).
- Zip / discarded lunar ground is not used as terrain.
- Earlier parent run on the 13 Dec checkpoint: `cargo test -p render --locked --offline`
  → **19 passed, 0 failed**, with unused-code warnings for `NacHoleTest` and
  `exclude_triangles_inside_nac_footprint`. **No frame rate was measured** on
  this box (no discrete GPU; lavapipe only).

### Active remaining Phase 3 sequence (`docs/PLAN.md` §7)

- **Pre-Step-3 shader polish:** Rec.709 desaturation of `BC1` albedo at low
  altitude; multi-face frustum streaming across cube-face seams; finite clamped
  explicit LOD in `textureSampleLevel`.
- **Step 3:** Physically based lunar lighting, `~120:1` direct-to-ambient
  contrast, EV exposure & filmic tone-mapping, grounded lander shadow parity.
- **Step 4:** `< 18 km` procedural regolith micro-detail (3–4 octave fBm) and
  deterministic GPU-instanced 3D basalt rock scatter (`0–400 m`).
- **Step 5:** Lossless `delta-R16` + `zstd` `.pak` archives (`~54.8 GB → ~16–20 GB`),
  parallel background decompression, configurable streaming presets per tier.
- **Step 6:** Shared Rust ↔ WGSL `terrain_eval` height contract, deterministic
  `1–50 m` crater bowls, `400 Hz` sub-stepped footpad/hull contact solver,
  analytic boulder colliders (`> 0.20 m`), `< 1 cm` parity & 4 drop tests.
- **Step 7:** Clipmap ring-margin geomorphing, `textureSampleGrad` anisotropic
  filtering, conditional lossless `R8` + `zstd` albedo upgrade.
- **Step 8:** Sparse `L4–L7` DEM horizon map for long-range terrain self-shadowing.
- **Step 9:** Texel-snapped 2-cascade CSM, SMAA/TAA, IM-3 exposure discipline
  (no heavy bloom), `be5a9ac` plume lock, spacecraft PBR/earthshine parity,
  physics-driven blast-zone/dust VFX, auto-exposure starfield.
- **Step 10:** Live `100 km → 12 km → 50 m → touchdown` descent verification on
  RTX 3060, RTX 5080, and Surface Laptop 7 (**never `llvmpipe`**).

### Historical checkpoint (13 Dec 2026, Asia/Hong_Kong — superseded as active terrain plan)

Darren accepted the earlier **NAC 2 m + LDEM_64 + site-local NASA surround**
close/mid-alt look as a temporary checkpoint on 13 Dec 2026 so other Phase 3 work
could proceed:

| Asset | mtime (HKT) | Note |
|---|---|---|
| `phase3_midalt_frame.png` | 20:32 | Mid-alt look-dev (legacy NAC/surround) |
| `phase3_orbital_frame.png` | 20:32 | Orbital look-dev (legacy `LDEM_64`) |
| `phase3_near_frame.png` | 20:33 | Close look-dev (legacy NAC/surround) |
| `surround_albedo_2048.png` (+ 1024 + json) | 20:33 | Legacy site-local surround |
| `detail_albedo_512.png` / `detail_normal_512.png` | 19:52 | Legacy optional NAC-derived detail maps |

That legacy checkpoint has since been superseded by the toroidal `L0–L8` / `L0–L7`
clipmap pipeline (`4217f81` and `docs/PLAN.md`, 19 Dec 2026). Historical detail:
`docs/phase3-lookdev.md`.

---

## Phase 4 — Cockpit HUD, verification, packaging

**Status: not started.** Do not start until Phase 3 core items are further along.

Handoff Phase 4: cockpit HUD, verification, Windows x64 + ARM64 packaging,
Monte Carlo dispersion. Plan places cockpit UI earlier; **handoff numbering
wins for implementation order** (cockpit is Phase 4 here). Rough UI/flow plan (`AppState` machine, splash, menu, settings tabs, HUD, build order): [`docs/phase4-ui-and-flow.md`](phase4-ui-and-flow.md).

---

## Related docs

| Doc | Role |
|---|---|
| `docs/PLAN.md` | Authoritative active plan (toroidal clipmap, Steps 3–10, §14–§16) |
| `docs/handoff-vs-plan.md` | Historical Phase 0 handoff vs. plan numbering and gaps |
| `docs/phase2-gnc.md` | Phase 2 GNC detail |
| `docs/phase3-lookdev.md` | Historical 9–13 Dec Phase 3 look-dev log |
| `docs/phase4-ui-and-flow.md` | Approved rough Phase 4 UI, flow, and `AppState` plan for Cislunar |
| `docs/future-roadmap.md` | Post-nominal extensions (record only) |
| `docs/design-frame-torque-contracts.md` | Frames / torque |
| `docs/settings-quality-tiers.md` | Quality tiers aligned with `PLAN.md` §4 and §15 |
| `docs/lighting-shading-plume.md` | Lighting, shading, and plume standard |
| `docs/lunar-surface-detail.md` | 16 Dec lunar surface detail analysis (overridden by `PLAN.md` §16 where conflicting) |
| `docs/refs/` | Supplied visual reference images, indexed in `docs/refs/README.md` |
