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

**Status: in progress.** Surface look at Reiner Gamma is an **accepted checkpoint**
(Darren, 13 Dec 2026, Asia/Hong_Kong): continue other Phase 3 items; defer more
extensive surface polish to later (see `docs/future-roadmap.md`).

### Landed (facts)

- wgpu look-dev (DX12 preferred on Windows; Vulkan / lavapipe on this Linux box).
- Quality tiers → render settings (`crates/render/src/settings.rs`): Low ≈ Surface
  Laptop 7 Adreno, Medium ≈ RTX 3060 default, High ≈ RTX 5080. Physics step is
  never taken from these knobs.
- Camera-relative f32 + reversed-Z.
- Moon-centered **NASA / LROC NAC 2 m** height + albedo patch at Reiner Gamma
  (`assets/lunar/reiner-gamma/`), true elevation with **+2 m** z-fight bias only
  (no +130 m slab).
- Whole-Moon **LOLA LDEM_64** displaced sphere + global WAC albedo; coarse
  orbital segment budget is **not** densified for close-up (extra detail is a
  local LDEM collar + site textures only).
- Altitude LOD bands (Orbital / Descent / Near) with tier-scaled local collar
  spacing/extent (`select_globe_lod`).
- NAC↔underlay composite: thin UV feather, gain match, **stencil coverage
  prepass** (one NAC coverage draw; underlay skips marked pixels). No globe AABB
  triangle punch.
- Site-local surround albedo (tier 1024 Low / 2048 Med+High) from real NASA
  sources: NAC 2 m browse mosaic, NAC ROI 20 m, and a regional crop of the
  LROC WAC Global Morphology Mosaic 100 m (USGS June 2013). World-space
  sampling over WAC underlay; no procedural KSA/KSP-style detail in this
  checkpoint.
- Look-dev frames: `assets/lookdev/phase3_near_frame.png` (CloseField),
  `phase3_midalt_frame.png` (NearField / mid-alt), `phase3_orbital_frame.png`.
- Zip / discarded lunar ground is not used as terrain.
- Parent run: `cargo test -p render --locked --offline` → **19 passed, 0 failed**,
  with unused-code warnings for `NacHoleTest` and
  `exclude_triangles_inside_nac_footprint`. **No frame rate was measured** on
  this box (no discrete GPU; lavapipe only).

### Accepted checkpoint timestamps (Asia/Hong_Kong, 13 Dec 2026)

| Asset | mtime (HKT) | Note |
|---|---|---|
| `phase3_midalt_frame.png` | 20:32 | Mid-alt look-dev |
| `phase3_orbital_frame.png` | 20:32 | Orbital look-dev |
| `phase3_near_frame.png` | 20:33 | Close look-dev (one minute after mid; same shader/asset generation as the freeze) |
| `surround_albedo_2048.png` (+ 1024 + json) | 20:33 | Site-local surround used by the freeze |
| `detail_albedo_512.png` / `detail_normal_512.png` | 19:52 | Optional NAC-derived detail maps |

Darren accepted the **current** close and mid-alt look for now on **13 Dec 2026**.
Further close/mid surround polish is deferred (not a blocker to continue other
Phase 3 work).

### Remaining visible surface issues (record only — do not treat as open must-fix now)

- Close: left bright blocky patch; right streaking / torn speckled edge.
- Mid-alt: hard vertical edge on the detailed strip; limb-side streaking and
  lower contrast vs the NAC strip.
- Later surface work (deferred): more extensive LOD/texturing, whole-Moon LOD,
  optional procedural KSA/KSP RSS-style close-up detail.

### Still Phase 3 (not started or incomplete — continue after this checkpoint)

Examples from handoff/plan that are **not** the deferred surface polish:

- Vacuum plume — **mesh path started** (`plume.rs`, pad look-dev view). Volumetric later by tier; not done.
- Earth (optional thin limb / BMNG — visual choice).
- Stars / black lunar sky polish beyond the current clear color.
- Terrain self-shadow / shadow cascades.
- Fuller lunar photometric BRDF beyond the current prelit NAC + underlay path.
- Tier validation on real GPUs (RTX 3060 / 5080 / SL7 Adreno).

Detail history: `docs/phase3-lookdev.md`.

---

## Phase 4 — Cockpit HUD, verification, packaging

**Status: not started.** Do not start until Phase 3 core items are further along.

Handoff Phase 4: cockpit HUD, verification, Windows x64 + ARM64 packaging,
Monte Carlo dispersion. Plan places cockpit UI earlier; **handoff numbering
wins for implementation order** (cockpit is Phase 4 here).

---

## Related docs

| Doc | Role |
|---|---|
| `docs/handoff-vs-plan.md` | Handoff vs plan numbering and gaps |
| `docs/phase2-gnc.md` | Phase 2 GNC detail |
| `docs/phase3-lookdev.md` | Phase 3 look-dev history |
| `docs/future-roadmap.md` | Post-nominal + deferred surface (record only) |
| `docs/design-frame-torque-contracts.md` | Frames / torque |
| `docs/settings-quality-tiers.md` | Quality tiers |
| `docs/PLAN.md` | Full plan, including later discussed standards (§21, §22) |
| `docs/lighting-shading-plume.md` | Lighting, shading, and plume standard; read before building those |
| `docs/refs/` | Supplied visual reference images, indexed in `docs/refs/README.md` |
