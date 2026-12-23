> Repo copy of the Nova-C IM-3 plan. Read this, `docs/lighting-shading-plume.md`, and `docs/lunar-surface-detail.md` before building or judging a feature. Later sections override earlier ones where they conflict. Private.

# Nova-C IM-3 Native Simulator — Architecture & Implementation Plan

**Status:** Active — toroidal clipmap streaming wired and baseline captures locked; pre-Step-3 shader polish through Step 10 scheduled below.  
**Date:** 2026-12-19 (Asia/Hong_Kong)  
**Repository:** `SoapyDog6149/nova-c-im3` (private)  
**Primary target:** Windows portable `.exe` (`x86_64` + `aarch64` native) + indexed lossless asset pack

---

## 1. Context

Rebuild the browser WebGL2 `index.html` Nova-C IM-3 **6-DOF lunar descent + 3D Primer Vector Guidance** prototype as a **native Windows** app (portable `.exe` + external asset pack).

**Landing site:** Reiner Gamma (CLPS CP-11 / PRISM-1 reference ~**7.585° N, 58.725° W** — LPSC/NTRS abstracts).

**Known prototype failures fixed in the native plant (engineering, not cosmetics):**
1. Body-frame vs inertial attitude confusion.
2. RCS / TVC torque **sign** mapping wrong.
3. Abstract RCS torque instead of **body-mounted thruster pods** (`r × F`).
4. DOI burn radial-velocity excursion (reported vertical rate **+85.5 m/s**, apoapsis **~244 km** — periapsis cutoff / guidance bug).
5. Low-quality procedural lunar surface (replaced by real global LOLA/SLDEM + LROC WAC cube-sphere terrain with calibrated lighting and physics-synced close-range detail).

**Hardware targets (user):**

| Role | Machine | GPU | Notes |
|------|---------|-----|-------|
| Baseline | Windows laptop | **RTX 3060** | Primary assume-first target; PowerShell available |
| Max | Desktop | **RTX 5080** | Highest quality & widest streaming tier |
| Portable / beauty-on-battery | **Surface Laptop 7** | Qualcomm **Adreno** (Snapdragon X Plus/Elite) | Windows-on-ARM; must stay smooth and accurate at lower power |

---

## 2. Research findings (cited)

### 2.1 Surface Laptop 7 / Adreno graphics APIs

- Microsoft lists Surface Laptop 7 (7th Ed.) processors as Snapdragon X Plus / X Elite and graphics as **Qualcomm Adreno GPU** (no DirectX version stated on the official spec page):  
  https://learn.microsoft.com/en-us/surface/tech-specs/surface-laptop-snapdragon-tech-specs
- Independent hardware coverage: Adreno X1-85 is **DirectX 12–enabled but not DirectX 12 Ultimate**; ray tracing called out as available via **Vulkan 1.3** in that write-up:  
  https://www.notebookcheck.net/Snapdragon-X-Elite-X1E-80-100-Processor-Benchmarks-and-Specs.838567.0.html  
  https://www.notebookcheck.net/Qualcomm-Adreno-X1-85-3-8-TFLOPS-GPU-Benchmarks-and-Specs.763558.0.html
- On Windows ARM, the Microsoft **OpenCL/OpenGL/Vulkan Compatibility Pack** can expose a **D3D12-translated Vulkan (Dzn)** device that overrides / shadows the native Adreno Vulkan ICD:  
  https://github.com/xemu-project/xemu/issues/1878  
  https://devinthreethousand.substack.com/p/driver-tweak-for-windows-arm-could
- **Implication:** Prefer **DirectX 12** as the **common production backend** across RTX 3060 / 5080 / Surface Laptop 7. Treat Vulkan as optional secondary on discrete NVIDIA, not the ARM default.

### 2.2 Stack evaluation

#### A) Rust + wgpu (DX12/Vulkan) + egui — **CHOSEN**
- wgpu first-tier backends include **DX12** (Windows 10+) and **Vulkan**:  
  https://docs.rs/wgpu/latest/wgpu/struct.Backends.html
- **aarch64-pc-windows-msvc** support landed (wgpu PR #6868, Jan 2025):  
  https://github.com/gfx-rs/wgpu/pull/6868  
  https://github.com/gfx-rs/wgpu/issues/6860
- Forcing DX12 avoids Vulkan/Dzn + DX12 device-creation failures reported on Snapdragon Adreno:  
  https://github.com/bevyengine/bevy/discussions/21770
- `egui`/`eframe` packages cleanly as a Windows portable binary + assets (dual `x86_64` + `aarch64` builds).

#### B) Rejected alternatives
- **C++20 + DX12 + Dear ImGui:** Higher single-owner maintenance and heavier ARM64 CI.
- **Unreal Engine 5.8+:** ARM64 editor unsupported; wrong weight class for a deterministic 200 Hz GNC core:  
  https://dev.epicgames.com/documentation/unreal-engine/windows-arm64-support-in-unreal-engine-5-8?lang=en-US
- **Godot 4:** D3D12/Adreno startup issues reported on Snapdragon GPUs:  
  https://godotengine.org/article/release-candidate-godot-4-3-rc-1/  
  https://github.com/godotengine/godot/issues/111495
- **Bevy:** Same wgpu ARM pitfalls plus unnecessary ECS/asset coupling.
- **BRUTAL (KSA C# framework):** Vulkan/OpenGL only (no DX12 backend), bundled native libs target Windows x64 (not ARM64), MIT attribution constraints:  
  https://github.com/ahwootech/BRUTAL  
  https://github.com/ahwootech/BRUTAL/blob/main/samples/README.md  
  https://github.com/ahwootech/BRUTAL/blob/main/LICENSE.txt

### 2.3 Source datasets (public NASA/USGS)

| Dataset | Purpose | Authoritative source | Notes |
|---------|---------|----------------------|-------|
| **SLDEM2015** (LOLA + Kaguya TC DEM) | Global elevation pyramid (`L0–L8`) | https://pgda.gsfc.nasa.gov/products/54 — http://imbrium.mit.edu/DATA/SLDEM2015/ — https://astrogeology.usgs.gov/search/map/moon_lro_lola_selene_kaguya_tc_dem_merge_60n60s_59m | 512 ppd ±60° merge (`~59 m/px`); baked into 6-face cube-sphere `L0–L8` `264×264` `R16` tiles (4-px overlap) |
| **LROC WAC** global morphology mosaic | Global albedo pyramid (`L0–L7`) | https://astrogeology.usgs.gov/search/map/moon_lro_lroc_wac_global_morphology_mosaic_100m | `~100 m/px`; baked into 6-face cube-sphere `L0–L7` `256×256` tiles |
| **GRAIL GRGM1200A** | Gravity harmonics | https://pgda.gsfc.nasa.gov/products/50 — https://pds-geosciences.wustl.edu/grail/grail-l-lgrs-5-rdr-v1/grail_1001/shadr/gggrx_1200a_sha.tab | `88,059,844` bytes (~84 MB), truncated by settings |
| **Blue Marble: Next Generation** | Earth surface / oceans | https://science.nasa.gov/earth/earth-observatory/blue-marble-next-generation/base-map/ | Paired with separate cloud coverage + analytic atmosphere (see §15) |

---

## 3. Core engineering decision

**Rust + `wgpu` (`Backends::DX12` forced on Windows; Vulkan optional debug on NVIDIA) + `egui`/`eframe`, with a hand-rolled deterministic `200 Hz` 6-DOF / GNC core (plus `400 Hz` sub-stepped surface/boulder contact solver in Step 6).**

- **Simulation precision:** Moon-centered `f64` state (position, velocity, attitude).
- **Render precision:** CPU `f64` camera subtraction → `f32` camera-relative transforms and vertex offsets.
- **Depth buffer:** Reversed-Z `Depth32Float` (clear `0.0`, compare `GreaterEqual`) so lander struts at `< 1 m` and the lunar limb at orbital range share one buffer without z-fighting.
- **Single source of truth:** Explicit frame-tagged quaternion/vector types (`AttitudeInertial`, `TorqueBody`, etc.); body-fixed RCS pods compute `Σ r_i × F_i`; TVC gimbal rotates thrust vector through the engine hinge.
- **Physics invariance:** Guidance, thruster geometry, gravity, and `terrain_eval` collision heights are identical across Low, Medium, and High graphics tiers.

---

## 4. Graphics scaling & streaming tier presets

At startup, query `AdapterInfo` / device limits to select a tier (overridable in `settings.toml` / CLI / UI). All tiers read from the **same lossless Step 5 `.pak` archive** and evaluate the **same lunar photometric law, `be5a9ac` plume, and `terrain_eval` collision heights**.

| Tier | Typical hardware | Streaming preset (`ring_grid_size` / `max_resident_faces` / `max_tile_uploads_per_frame`) | Step 4 detail & rocks | Shadows & horizon | Earth limb shell |
|------|------------------|---------------------------------------------------------------------------------------------|-----------------------|-------------------|------------------|
| **Low** | Surface Laptop 7 (Adreno) | Tight ring (e.g. `7×7`), `1–2` faces, `6–8` tiles/frame | 3-octave regolith noise; reduced rock scatter radius & cap | 1 shadow map/cascade; sparse horizon map at coarse step | 4 steps, 4k–5.4k maps |
| **Medium (default)** | **RTX 3060** laptop | Standard/wide ring (e.g. `9×9`–`11×11`), `2–3` faces, `12–16` tiles/frame | 3–4 octave regolith noise; full scatter (`0–400 m`) | 2-cascade texel-snapped CSM (`~50 m` / `~250–500 m`) + Step 8 horizon map | 8 steps, 8k maps |
| **High** | **RTX 5080** desktop | Wide horizon ring (e.g. `15×15`–`21×21`), `3–6` faces, `32–64+` tiles/frame | 4-octave regolith noise; full dense scatter | High-res 2-cascade CSM + Step 8 horizon map | 8+ steps, up to 21k surface |

- **No lunar atmosphere:** The Moon is airless—black sky, no lunar haze, no aerial perspective, no lunar limb glow.
- **No invented benchmarks:** Software rasterizers (`llvmpipe`) on headless build hosts are **not** GPU benchmarks. Frame-rate and frame-pacing checks run on the actual RTX 3060, RTX 5080, and Surface Laptop 7 hardware.
- **Power:** Surface Laptop 7 defaults to Low with an optional capped "Battery Beautiful" mode (`30–45 FPS`, validated on-device).

---

## 5. Lunar dataset & toroidal clipmap architecture

### 5.1 Active global tile pyramid (replaces all legacy static/regional approaches)

- **Projection:** 6-face cube-sphere (`+X`, `-X`, `+Y`, `-Y`, `+Z`, `-Z`) inflated onto the lunar sphere—no polar pinching.
- **Elevation (`L0–L8`):** `393,216` tiles, **`264×264` `R16`** per tile (**4-pixel overlap border** so bicubic normals match cleanly across tile boundaries), reaching **`~59 m/px`**.
- **Albedo (`L0–L7`):** `131,070` tiles, **`256×256`** per tile, reaching **`~100 m/px`**. Current runtime uses `BC1` tiles with shader-side Rec.709 luminance desaturation (pre-Step-3 polish); Step 7 includes a conditional lossless `R8` + `zstd` upgrade if `4×4` luminance block stepping persists at `0 m`.
- **Two-layer geometry:** Global lunar sphere renders orbital curvature; camera-centered **landing collar** concentrates vertices directly beneath the spacecraft from descent down to `0 m`, driven exclusively by live toroidal streaming (zero static atlas dependencies).
- **Resident VRAM baseline:** Single-face baseline holds `~405` height + `~341` albedo tiles (`~68 MB` VRAM total: `56.5 MB` height + `11.2 MB` albedo); multi-face streaming adds `~30–60 MB` for `2–3` faces, and High-tier `3–6` faces easily fit inside desktop VRAM.

### 5.2 Step 5 lossless packaging (`.pak` archive)

- **No lossy height compression:** Height tiles remain **lossless `R16`**. Adjacent-texel **delta encoding** plus **`zstd` compression** inside an indexed `.pak` archive cuts the `~54.8 GB` raw height pyramid to **`~16–20 GB`** with zero vertical quantization loss.
- **Albedo packaging:** Pack the `~4.3 GB` `L0–L7` albedo pyramid into the same indexed `zstd` `.pak` architecture (or conditional lossless `R8` + `zstd` in Step 7 if `BC1` stepping remains visible).
- **I/O elimination:** Packing all `~524,286` tiles into indexed `.pak` archives eliminates filesystem slack/inode overhead and enables parallel background CPU worker decompression with a per-frame GPU upload cap.
- **Attribution:** Bundle NASA/USGS source citations in `assets/ATTRIBUTION.txt`. Do **not** commit multi-GB tile archives or the raw 110 MB lander zip to git.

---

## 6. System architecture

```
┌──────────────────────────────────────────────────────┐
│ egui liquid-glass HUD (wgpu backdrop blur pass)      │
├──────────────────────────────────────────────────────┤
│ Render thread: wgpu DX12 (Vulkan optional on NVIDIA) │
│  toroidal clipmap (L0–L8 DEM, L0–L7 albedo)          │
│  Step 3 lunar photometry + EV/filmic tonemap         │
│  Step 4 <18 km micro-detail + instanced 3D rocks     │
│  Step 8 L4–L7 sparse horizon self-shadow map         │
│  Step 9 CSM + SMAA/TAA + physics-driven VFX + Earth  │
├──────────────────────────────────────────────────────┤
│ Streaming workers (background CPU threads)           │
│  indexed zstd .pak reader → delta-R16 decode         │
│  uploads capped per frame by hardware preset         │
├──────────────────────────────────────────────────────┤
│ Shared terrain_eval (Rust ↔ shader.wgsl contract)    │
│  CPU LRU cache (3×3–5×5 L8 tiles, zero GPU readback) │
│  exact cube-sphere + 264×264 bicubic + 1–50m craters │
├──────────────────────────────────────────────────────┤
│ Sim thread: fixed dt = 5 ms (200 Hz)                 │
│  f64 Moon-centered state · RCS pods · TVC · PVG      │
│  GRAIL gravity · 400 Hz sub-stepped contact solver   │
└──────────────────────────────────────────────────────┘
```

- **Packaging:** `NovaC-IM3-x64.zip` and `NovaC-IM3-arm64.zip` containing `NovaC-IM3.exe`, `assets/` (`.pak` archives + processed glTF + Earth/star maps + `ATTRIBUTION.txt`), and `README.txt`.

---

## 7. Implementation roadmap

### Core GNC & architecture phases (0–2)

#### Phase 0 — Tooling & contracts
- [x] Rust workspace (`sim`, `render`, `ui`, `assets-tooling`) and private GitHub repo (`SoapyDog6149/nova-c-im3`).
- [x] Frame/torque type-level contracts (`docs/design-frame-torque-contracts.md`), CI matrix plan (`docs/ci-matrix-plan.md`), settings/tier schema (`docs/settings-quality-tiers.md`), ARM64 smoke note (`docs/arm64-build-smoke.md`).

#### Phase 1 — Deterministic 6-DOF core
- [ ] Fixed `200 Hz` loop decoupled from render; `f64` Moon-centered rigid-body integrator.
- [ ] Body-mounted RCS pod model (`r × F`) + TVC gimbal + propellant slosh toggle.
- [ ] Point-mass lunar gravity → GRAIL GRGM1200A harmonics.
- [ ] Unit tests: expected body-torque sign per thruster pair (`±L, ±M, ±N`), step-response slews, angular-momentum conservation, DOI regression asserting no `+85.5 m/s` vertical / `244 km` apo excursion.

#### Phase 2 — Guidance, actuators & flight modes
- [ ] 3D Primer Vector Guidance (Lawden/PEG, 4-point Gauss-Legendre, damped Newton-Raphson on `(p0, pdot0, t_go)`, `H(tf) = 0`) + 2D planar bilinear-tangent comparator (see §12).
- [ ] Autopilot modes (attitude hold, rate damp, burn attitude, descent gates) + manual RCS/TVC override.

---

### Terrain, lighting, lossless packaging, physics & polish (active sequence)

#### Locked baseline (completed)
- [x] Live 6-face-capable toroidal clipmap streaming wired (`missing=0`) for `L0–L8` `R16` height (`~59 m/px`) and `L0–L7` `BC1` albedo (`~100 m/px`).
- [x] Fragment shader derivative-`NaN` trap resolved by switching to explicit `textureSampleLevel(..., 0.0)` (eliminated `8,827` dark lower-right collar pixels and `59,575` background globe bleed-through pixels).
- [x] Locked baseline captures across `100 km`, `12 km`, and `0 m` confirming stable terrain and clean orbital limb/crater geometry.

#### Pre-Step-3 shader polish (immediate)
- [x] **Kill low-altitude `BC1` green/magenta splotches:** In `shader.wgsl`, desaturate sampled `BC1` albedo toward Rec.709 luminance (`let lum = dot(albedo, vec3f(0.2126, 0.7152, 0.0722)); albedo = mix(vec3f(lum), albedo, 0.12);` or `0.0`) to eliminate `RGB565` endpoint quantization drift at low altitudes.
- [x] **Multi-face frustum streaming:** Include visible adjacent cube faces in the toroidal streamer when the frustum crosses a face seam to close right-limb seams.
- [x] **Finite clamped explicit LOD:** Pass `clamp(lod, 0.0, max_mip)` into `textureSampleLevel` so orbital views stay crisp without grazing aliasing.

#### Step 3 — Physically based lunar lighting, exposure & tone-mapping (`shader.wgsl`)
- [x] **Lunar photometric BRDF:** Lommel–Seeliger–Lambert / Hapke regolith model with bounded opposition surge (backscatter near zero phase, tightly phase-gated by ~9.2°) and suppressed grazing specular sheen so slopes read as dusty regolith rather than plastic.
- [x] **Direct-to-ambient contrast:** Calibrate solar irradiance against minimal ambient/earthshine fill (`~120:1` ratio, `ambient = 0.0083`) so crater rims carve crisp, dark shadows matching the IM-3 references (§14) under low-elevation sun (`near_lowsun` 15° verification view added alongside untouched locked 78.9°/25.6° baselines).
- [x] **Physical EV exposure & filmic tone-mapping:** Linear HDR scene color through a calibrated filmic shoulder curve that preserves bright highland/crater-rim detail and readable white hull logos without lifting black sky or shadows to gray.
- [x] **Grounded lander shadow parity:** Align the spacecraft's directional PCF shadow and contact AO under the pads to the terrain's linear light scale.

#### Step 4 — `< 18 km` procedural regolith micro-detail & 3D rock scatter
- [x] **Altitude-faded procedural micro-relief (fragment shader):** Smoothly blend from `0%` weight at `18 km` to `100%` below `~2 km` (keeping orbital views pure LOLA/LROC data). Evaluate **3–4 octaves** of distance-filtered world-space fBm (`10 m` undulations down to `2 cm` grit) to perturb the `59 m` DEM normal analytically and modulate micro-albedo by `±8–12%`. High frequencies attenuate with distance to prevent shimmer or graininess.
- [x] **Deterministic GPU-instanced 3D rock & boulder scatter:** Hash instances (`position`, `scale`, `orientation`, `variant`) from world coordinates inside concentric rings (`0–400 m`) so rocks never pop or drift. Weight density by `L8` slope/crater-rim proximity (clustering along rims/ejecta while keeping flat landing zones clear). Render 3–5 faceted basalt meshes (`80–250` tris each) via single-draw GPU instancing with frustum culling, distance scale-out, and grounded contact shadows.

#### Step 5 — Lossless asset footprint optimization & scalable streaming presets
- [x] **Lossless `delta-R16` height + `zstd` `.pak` archives:** Delta-encode adjacent texels across all `393,216` lossless `R16` `L0–L8` height tiles (`~54.8 GB → ~16–20 GB`) and pack `L0–L8` height + `L0–L7` albedo into indexed `zstd`-compressed `.pak` container files, eliminating ~524k loose files and filesystem inode overhead.
- [x] **Parallel background decompression:** Decode `.pak` tiles on background CPU worker threads with zero main-thread I/O stalls.
- [x] **Configurable streaming presets:** Expose `ring_grid_size`, `max_resident_faces`, and `max_tile_uploads_per_frame` per §4 tier so RTX 5080 / high-VRAM systems can keep full `L8`/`L7` relief out to the horizon and `3–6` cube faces resident simultaneously while staying inside SL7 / RTX 3060 budgets.

#### Step 6 — Shared deterministic height contract & physics collisions
- [ ] **Unified `terrain_eval` module (Rust ↔ `shader.wgsl`):** Maintain a CPU-side LRU cache of `3×3`–`5×5` decoded lossless `delta-R16` tiles read directly from the Step 5 `.pak` archive (**zero GPU readbacks**). Match cube-sphere projection, `264×264` 4-px-overlap bicubic interpolation, and wrap math identically between Rust and WGSL.
- [ ] **Deterministic sub-59 m crater bowls (CPU + GPU):** Add a seeded procedural layer of **`1–50 m` concave crater bowls with raised rims** (sub-DEM scale only—never large artificial craters contradicting `L8`) displaced identically in the innermost clipmap ring's vertex shader and in CPU `terrain_eval`, breaking up the ruler-flat `0 m` horizon.
- [ ] **Footpad & hull collision solver:** Query `terrain_eval` with per-footpad point/sphere probes plus hull/nozzle backup probes (exact elevation + analytical normal, no runtime triangle-collider rebuilds). Run a sub-stepped solver (`400 Hz`, 2× the `200 Hz` sim loop) with **inelastic regolith spring-damper** forces, Coulomb static/kinetic friction (realistic slope settling and tip-over outside the leg stability polygon), and swept segment/sphere anti-tunneling.
- [ ] **Boulder colliders:** Pull rock instances from the exact Step 4 tile-seeded generator inside a `0–50 m` bubble; promote rocks taller than `0.20 m` to cheap analytic sphere/capsule colliders (smaller cobbles stay crushable visual clutter).
- [ ] **Automated parity & drop-test suite:** Assert CPU-vs-GPU `terrain_eval` height parity across tile borders and cube-face seams (`max |Δh| < 1 cm`). Pass 4 scripted touchdowns: flat mare, `10–15°` crater wall, straddling a `0.4 m` boulder, and `1–2 m/s` lateral drift.

#### Step 7 — Motion continuity & grazing-angle horizon filtering
- [ ] **Clipmap ring-margin geomorphing:** Smoothly morph vertex elevations and shading weights toward each coarser parent ring across the outer `10–15%` margin so crater rims never visibly pop during descent.
- [ ] **Anisotropic grazing filtering:** Move albedo/height sampling to `textureSampleGrad` using **finite, clamped `ddx`/`ddy` screen-space derivatives** plus `4×–16×` anisotropic filtering to remove horizontal horizon banding at `0 m`.
- [ ] **Conditional lossless `R8` albedo upgrade & WAC streak audit:** If desaturated `BC1` still displays subtle `4×4` luminance stepping at `0 m` after Steps 3–4, re-pack the smaller `~4.3 GB` `L0–L7` albedo pyramid as lossless `R8` + `zstd` inside the `.pak` archive. **Step 3 diagnostic note (23 Dec 2026):** The `~12 km` vertical streaks live in the `BC1`/WAC unlit albedo (`0.98–1.00` high-pass column correlation vs. clean DEM `N·L`); audit raw WAC mosaic vs. tile bake before locking the Step 5/7 albedo `.pak`.

#### Step 8 — Long-range terrain self-shadowing
- [ ] **Sparse DEM horizon map:** Compute pass over the active toroidal `L4–L7` height pyramid casting `8–16` exponentially spaced radial march steps per texel toward the sun azimuth, storing horizon elevation angle.
- [ ] **Incremental update & handoff:** Recompute only when the lander crosses a movement threshold or sun azimuth changes, smoothly blending kilometer-scale mountain/crater shadows into the local lander shadow map.

#### Step 9 — Lander integration, anti-aliasing & touchdown VFX
- [ ] **Texel-snapped Cascaded Shadow Maps (CSM):** Tight lander cascade (`~50 m`) plus mid-range cascade (`~250–500 m`) for surrounding craters and boulders with texel snapping to stop shimmer during motion.
- [ ] **Anti-aliasing & highlight control:** Add SMAA or history-clamped jittered TAA to eliminate stair-stepping on thin landing struts and antennas. Keep IM-3 exposure discipline—**no heavy full-screen bloom** that lifts the black sky or shadows (at most optional tightly thresholded HDR rolloff). Keep the **accepted `be5a9ac` methalox plume** untouched (no rejected bell emission).
- [ ] **Spacecraft PBR & earthshine parity:** Feed metallic/roughness/OpenGL-normal materials the exact Step 3 linear solar irradiance and minimal earthshine bounce on shadow sides.
- [ ] **Physics-driven ground interaction:** Drive radial blast-zone scour darkening, footpad depression decals, and GPU-particle ejecta/dust sheets (below `~30 m`) directly from Step 6 HAT, thrust vector, and pad contact forces.
- [ ] **Auto-exposure starfield:** Couple star brightness to exposure so sunlit regolith dims stars naturally (accurate to lunar photography), with a toggle to boost stars for navigation readability.

#### Step 10 — Integrated descent verification & hardware performance lock
- [ ] Replay a continuous **`100 km → 12 km → 50 m → touchdown`** descent on real hardware GPUs (RTX 3060 baseline, RTX 5080 max, Surface Laptop 7 Adreno — **never `llvmpipe`**).
- [ ] Log and lock: GPU frame time, 99th-percentile frame pacing, peak VRAM, background `.pak` decode latency, CPU `400 Hz` contact tick duration, `max |Δh|` CPU/GPU parity (`< 1 cm`), and per-pad contact/slide telemetry.

---

### Phase 4 — Cockpit HUD & portable packaging
- [ ] Liquid-glass wgpu backdrop-blur HUD: SpaceX webcast flight bar (default), on-demand Crew Dragon procedure/timeline/ground-track panel, KSP-style navball + RCS/SAS controls (§10).
- [ ] Dual release builds: `x86_64-pc-windows-msvc` and `aarch64-pc-windows-msvc`.
- [ ] Portable zips (`NovaC-IM3-x64.zip`, `NovaC-IM3-arm64.zip`) with DX12 forced by default and Vulkan debug override documented for NVIDIA only.
- [ ] On-device smoke check across RTX 3060, RTX 5080, and Surface Laptop 7 (confirm ARM64 native in Task Manager).

---

## 8. Verification summary (cross-cutting)

| Failure / gate | Test |
|----------------|------|
| Body vs inertial attitude | Typed frames + quaternion round-trip tests + HUD frame badge |
| RCS/TVC sign mapping | Per-thruster torque unit tests + visual thruster fire ↔ `ω` |
| Abstract RCS | No plant API for "yaw torque"; only body-fixed thruster forces |
| DOI radial excursion | Regression scenario with periapsis cutoff assertions |
| `BC1` chroma drift / limb seams | `0 m` & limb visual checks confirming neutral regolith and continuous horizon |
| CPU/GPU height drift | Automated `< 1 cm` parity check across tile borders and cube-face seams |
| Landing stability | 4 scripted drop tests (flat, `10–15°` slope, `0.4 m` boulder, `1–2 m/s` drift) |
| Hardware perf & pacing | Step 10 live `100 km → touchdown` capture on RTX 3060 / 5080 / SL7 |

---

## 9. Risks & open questions

| Risk / question | Mitigation |
|-----------------|------------|
| Adreno DX12 feature gaps (non-Ultimate) | No hardware RT dependency; DX12 feature-test at runtime |
| Vulkan Compatibility Pack hijack on ARM | Force `Backends::DX12` on Windows |
| ARM64 native validation access | Validate on physical SL7 or ARM64 runner |
| Step 4 shader/instancing cost on SL7 | Cap procedural noise to 3–4 octaves; single-draw GPU instancing + distance culling |
| Residual `BC1` `4×4` luminance stepping at `0 m` | Conditional Step 7 upgrade of `L0–L7` albedo to lossless `R8` + `zstd` |
| Exact Nova-C thruster layout / `Isp` / mass / VR900 nozzle values | Verify against handoff and public Intuitive Machines figures before locking plant/plume constants |
| Separate NASA cloud map URL stability | Locate verified Blue Marble cloud map or finalize ice-masked derived coverage (§15) |
| Legal / attribution | Bundle NASA/USGS attribution in `assets/ATTRIBUTION.txt`; never vendor ARR/GPL assets |

---

## 10. Cockpit HUD & visual direction

- **Flight camera (default):** Full-bleed SpaceX webcast layout—thin bottom liquid-glass bar only (speed, altitude, vertical rate, MET, phase); two circular glass gauges left, mission clock center, compact attitude/vehicle indicators right. No stacked side cards covering the lander.
- **Mission / procedure panel (on demand):** Crew Dragon structure—left phase rail (DOI, coast, PDI, pitchover, landed), center timeline & gate conditions, right globe/ground track to Reiner Gamma.
- **Controls:** Compact KSP-style glass navball with pitch ladder, prograde/retrograde markers, RCS/SAS indicators, and manual override.
- **Liquid glass implementation:** Custom `wgpu` pass copying scene color, blurring it, and compositing UI quads with thin bright rims and low-contrast translucent fills (not opaque gray rounded rectangles). Avoid purple gradients, oversized pills, decorative shadows, or unlabeled charts.

---

## 11. Supplied Nova-C model & offline rigging

- **Source:** Sketchfab "Nova-C Lunar IM-1 MISSION" by Grotex (`~102,463` tris across `M-1_A_*` and `M-1_B_*`, `2048×2048` textures, `+Y` up).
- **Discard completely (never use):** `Moon_Moon_0` ground node, `Moon_Surface_*` textures, `Ground_opacity.jpg`, and the broken magenta/orange ORM maps (`M-1_A_ORM`, `M-1_B_ORM`).
- **Use:** Separate coherent `BaseColor`, `Metallic`, `Roughness`, and OpenGL `Normal` maps (`M-1_A_*`, `M-1_B_*`).
- **Offline Blender rigging:** Weld seams, split body, landing legs, engine bell/gimbal, and solar panels into separate nodes with hinge pivots/bones; export glTF so `wgpu` drives gimbal angle and leg compression directly from the `200 Hz` / `400 Hz` sim (no canned animations).

---

## 12. Guidance-method simulator

Same `200 Hz` plant, swappable guidance laws:
- **3D PVG:** Lawden primer / PEG in 3D, 4-point Gauss-Legendre thrust integrals, damped Newton-Raphson on `(p0, pdot0, t_go)` with transversality `H(tf) = 0`.
- **2D bilinear tangent steering:** Planar uniform-gravity baseline (out-of-plane command = `0`; explicitly labeled in UI so propellant gaps vs 3D PVG in inverse-square/GRAIL gravity are interpreted accurately: https://doi.org/10.2514/6.2010-8026).

Independent toggles & presets (`IDEAL`, `NOMINAL`, `STRESS`, `CUSTOM`): gravity fidelity (point-mass / GRAIL low-degree / GRAIL + mascons), lunar sidereal rotation, propellant slosh, actuator lag, sensor noise (ideal vs MEKF). Editable gates default to handoff nominals: DOI cutoff `15.25 km` periapsis, PDI `R_stop` (~`510–540 km` uprange, `15.25 km` alt), high gate (`h ≈ 2.2 km`, `R ≈ 4.6 km`), HDA scan (`450 m` AGL), MECO (`1.25 m` AGL), touchdown sink `< 1.5 m/s`.

---

## 13. Distilled technical research decisions

| Topic | Adopted decision | Rejected / out of scope |
|-------|------------------|-------------------------|
| Atmospheric scattering | Optional thin limb on **Earth** disk only (§15) | Lunar scattering, haze, clouds, godrays, oceans |
| Pipeline | Forward HDR linear + restrained filmic tonemap | Deferred G-buffer (one main sun + transparent UI/plume/dust) |
| Terrain displacement | Vertex-shader displacement on toroidal cube-sphere clipmaps + Step 6 sub-59 m crater bowls | Hardware tessellation stages |
| Precision | CPU `f64` Moon-centered state + camera-relative `f32` + reversed-Z `Depth32Float` | GPU double-single emulation |
| Plume & RCS | Accepted **`be5a9ac`** faint vacuum methalox plume (Prandtl–Meyer bound, no Mach diamonds, no smoke, no orange flame, no bell emission). Faint cold-gas helium RCS jets remain visible when firing. | Particle smoke plumes, ARR Waterfall/RSSVE assets |
| Surface detail below `59 m` | Step 4 altitude-faded (`< 18 km`) 3–4 octave fBm normal/albedo + GPU-instanced boulders; Step 6 deterministic `1–50 m` crater bowls | Unfiltered grainy unsharp/residual noise; oversized craters contradicting `L8` |
| BRUTAL / KSP mods | Techniques and physics concepts only | Vendoring GPL/ARR/CC-BY-NC-SA binaries or cloud cubemaps; switching stack to BRUTAL |

---

## 14. Reference standards, IM-3 lighting & plume lock

All reference stills are stored in [`docs/refs/`](refs/README.md). Read before judging any render.

- **Spacecraft & pad lighting gold standard (IM-3 professional renders):**
  - [`docs/refs/im3_gold_front.png`](refs/im3_gold_front.png) and [`docs/refs/im3_gold_side.png`](refs/im3_gold_side.png).
  - Requirements: black sky; one hard sun casting sharp, nearly black shadows and tight footpad contact darkening; mid neutral-gray sunlit regolith with visible grain/rocks (not clipped silver-white); white hull panels retaining seams, panel lines, and readable NASA / Intuitive Machines logos; dark solar cells with red borders and chevrons; crinkled gold foil and bright silver leg tubes with GGX specular streaks; **no heavy full-screen bloom** lifting sky or shadows.
- **Scene gold standard:** Four KSP-style 3D stills (orbital cratered Moon with rays, limb with Earth crescent, full disk with stars/Earth, close underside), boulder close-up, and landed Nova-C view.
- **Plume lock:** Starship HLS methalox reference. The accepted plume remains **`be5a9ac`**—do not re-introduce a visible cone, orange exhaust, or rejected engine-bell emission.
- **Earth from lunar distance:** Three lunar-vicinity stills + three Apollo photos (§15).
- **HUD references (Phase 4):** Webcast, Crew Dragon, KSP navball stills.

---

## 15. Earth from lunar distance (separate surface, clouds & atmosphere)

Earth is required and must match the six references in `docs/refs/`. Phase, position, and orientation stay driven by simulated date/time and Earth/Moon rotation (no ephemeris changes).

- **Combined linear HDR model (in Earth impostor pass):**
  1. **Surface:** Cloud-free BMNG (`5400×2700` Low, `8192` Medium, up to `21600×10800` High); soft narrow terminator `smoothstep(-0.02, 0.06, N·L) * max(N·L, 0)`. Optional ocean brightening via ocean mask if Rayleigh inscatter alone leaves deep oceans too dark.
  2. **Clouds:** Separate white 2D cloud layer (`mix(1.0, lambert_cloud, 0.65)` KSA-inspired blend, soft cloud terminator, small sky term) composited over surface by coverage `c`.
  3. **Atmosphere over disk:** Analytic Bruneton-style optical depth for Rayleigh (`H = 8 km`, `βR ≈ 0.0055–0.0058, 0.0130–0.0135, 0.0310–0.0331`), Mie (`H = 1.8–2.0 km`, `g ≈ 0.83–0.85`), and ozone (`~20–25 km`), computing `surface_with_clouds * T_view + inscatter`.
  4. **Limb shell:** Extend impostor quad to `~100 km` altitude (`~1.6%` of Earth radius); `4` steps on Low, `8+` on Medium/High, analytic anti-aliased edge fading cleanly to zero.
  5. **Night side:** Remove flat `0.035` night fill; optional faint NASA Black Marble night lights (default off until matched against references).
  6. **No bloom, no volumetric clouds, no FFT ocean waves, no copied GPL/ARR code or cubemaps.**
- **Verification:** Compare Earth-limb views and inspection zooms (`NOVA_EARTH_AIM`, `NOVA_EARTH_FOVY`) against `earth_crescent_limb.png`, `earth_small_crescent_stars.png`, `earth_half_capsule.png`, `earth_apollo_earthrise.png`, `earth_apollo_flag.png`, and `earth_apollo_lm.jpg`. Record which cloud map source was used and whether ice/snow was masked.

---

## 16. Lunar surface detail standard

Follow this section together with `docs/lunar-surface-detail.md` (where older notes in `docs/lunar-surface-detail.md` conflict with the toroidal `L0–L8` / Step 4–7 pipeline, this plan overrides them):

- **Large-scale reflectance & elevation:** Keep the global cube-sphere `L0–L8` `R16` DEM (`~59 m/px`) and `L0–L7` albedo (`~100 m/px`) as the sole planetary macro-surface. Neutralize `BC1` `RGB565` chroma drift via Rec.709 desaturation (or conditional Step 7 lossless `R8`).
- **Time-accurate shadows only:** Remove baked acquisition shadows from albedo so crater rims and ridges cast shadows strictly from the simulated sun direction (local CSM + Step 8 sparse `L4–L7` horizon map).
- **Close-range detail from shape & filtered noise, not grain:** Below `18 km`, supply missing sub-`59 m` spatial frequencies cleanly through Step 4 distance-filtered 3–4 octave fBm normal/micro-albedo + GPU-instanced basalt rocks, and Step 6 shared deterministic `1–50 m` concave crater bowls—never unfiltered tiled residuals or surround unsharp masks that produce synthetic grit.
- **Four surface references (`docs/refs/`):** `surface_t126_limb_earth.png`, `surface_t126_oblique_craters.png`, `surface_t126_apollo_panorama.png`, and `surface_t126_close_rocks.png`.

---

## 17. Key sources

- Surface Laptop 7 specs: https://learn.microsoft.com/en-us/surface/tech-specs/surface-laptop-snapdragon-tech-specs
- Adreno X1-85 / Windows ARM DX12 & Vulkan: https://www.notebookcheck.net/Snapdragon-X-Elite-X1E-80-100-Processor-Benchmarks-and-Specs.838567.0.html ; https://www.notebookcheck.net/Qualcomm-Adreno-X1-85-3-8-TFLOPS-GPU-Benchmarks-and-Specs.763558.0.html ; https://github.com/xemu-project/xemu/issues/1878 ; https://github.com/gfx-rs/wgpu/pull/6868 ; https://github.com/bevyengine/bevy/discussions/21770
- SLDEM2015 / LOLA: https://pgda.gsfc.nasa.gov/products/54 ; http://imbrium.mit.edu/DATA/SLDEM2015/ ; https://astrogeology.usgs.gov/search/map/moon_lro_lola_selene_kaguya_tc_dem_merge_60n60s_59m
- LROC WAC: https://astrogeology.usgs.gov/search/map/moon_lro_lroc_wac_global_morphology_mosaic_100m
- GRAIL GRGM1200A: https://pgda.gsfc.nasa.gov/products/50 ; https://pds-geosciences.wustl.edu/grail/grail-l-lgrs-5-rdr-v1/grail_1001/shadr/
- Blue Marble NG & NASA media guidelines: https://science.nasa.gov/earth/earth-observatory/blue-marble-next-generation/base-map/ ; https://www.nasa.gov/nasa-brand-center/images-and-media/
- Reiner Gamma reference: https://www.hou.usra.edu/meetings/lpsc2023/pdf/1780.pdf
- Bilinear tangent optimality: https://doi.org/10.2514/6.2010-8026
- Cube-sphere terrain, clipmaps & reversed-Z: https://ralith.com/blog/planetary-terrain/ ; https://doi.org/10.2312/vissym/eurovis06/091-098 ; https://spaceengine.org/news/blog150803/ ; https://developer.nvidia.com/blog/visualizing-depth-precision/ ; https://github.com/gfx-rs/wgpu/discussions/1497
- Lunar photometry & methalox/PSI: https://github.com/LunCoSim/lunco-sim/blob/main/docs/research/lunar-surface-rendering.md ; https://github.com/Official-MoonDao/LORS/blob/main/landers/NOVA_C.MD ; https://en.wikipedia.org/wiki/Prandtl%E2%80%93Meyer_expansion_fan ; https://ntrs.nasa.gov/api/citations/19640013118/downloads/19640013118.pdf ; https://www.nasa.gov/plume-surface-interaction/
- Earth rendering references (techniques only): https://github.com/LGhassen/Scatterer ; https://github.com/LGhassen/EnvironmentalVisualEnhancements ; https://modding.kittenspaceagency.wiki/en/Planets ; https://kittenspaceagency.wiki.gg/wiki/Version_2026.5.11.4462
