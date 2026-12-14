> Repo copy of the Nova-C IM-3 plan. Read this, and `docs/lighting-shading-plume.md`, before building or judging a feature. Later sections override earlier ones where they conflict. Private.

# Nova-C IM-3 Native Simulator — Stack Research & Implementation Plan

**Status:** PLAN ONLY — no application code, scaffold, or packaging in this pass. Revised 9 Dec 2026 with §18 "Research lessons" (KSP mods, Blackrack, KSA/BRUTAL, lunar photometry, precision, vacuum plume).  
**Date:** 2026-12-09 (Asia/Hong_Kong)  
**Audience:** Darren / parent agent  
**Source handoff:** Private attachment path given; **this subagent could not read it** (box private-file rule). Plan content is reconstructed from the delegated brief + parent summary of the handoff (phases 0–4, known prototype failures, Reiner Gamma, portable `.exe`). **Parent should diff this against the full handoff markdown before execution.**

---

## 1. Context

Rebuild the browser WebGL2 `index.html` Nova-C IM-3 **6-DOF lunar descent + 3D Primer Vector Guidance** prototype as a **native Windows** app (portable `.exe` + asset pack).

**Landing site:** Reiner Gamma (CLPS CP-11 / PRISM-1 reference ~**7.585° N, 58.725° W** — LPSC/NTRS abstracts).

**Known prototype failures to fix (engineering, not cosmetics):**
1. Body-frame vs inertial attitude confusion.
2. RCS / TVC torque **sign** mapping wrong.
3. Abstract RCS torque instead of **body-mounted thruster pods** (`r × F`).
4. DOI burn radial-velocity excursion (reported vertical rate **+85.5 m/s**, apoapsis **~244 km** — periapsis cutoff / guidance bug).
5. Low-quality procedural lunar surface (needs real LOLA/LROC-class data later).

**Hardware targets (user):**
| Role | Machine | GPU | Notes |
|------|---------|-----|-------|
| Baseline | Windows laptop | **RTX 3060** | Primary assume-first target; PowerShell available |
| Max | Desktop | **RTX 5080** | Highest quality tier |
| Portable / beauty-on-battery | **Surface Laptop 7** | Qualcomm **Adreno** (Snapdragon X Plus/Elite) | Windows-on-ARM; must stay beautiful at lower power |

**Assets:** User confirmed **no NASA files on hand yet**. Phase 1 physics must not require them.

---

## 2. Research findings (cited)

### 2.1 Surface Laptop 7 / Adreno graphics APIs

- Microsoft lists Surface Laptop 7 (7th Ed.) processors as Snapdragon X Plus / X Elite and graphics as **Qualcomm Adreno GPU** (does **not** state a DirectX version on the official tech-specs page):  
  https://learn.microsoft.com/en-us/surface/tech-specs/surface-laptop-snapdragon-tech-specs
- Independent hardware coverage: Adreno X1-85 is **DirectX 12–enabled but not DirectX 12 Ultimate**; ray tracing called out as available via **Vulkan 1.3** in that write-up:  
  https://www.notebookcheck.net/Snapdragon-X-Elite-X1E-80-100-Processor-Benchmarks-and-Specs.838567.0.html  
  https://www.notebookcheck.net/Qualcomm-Adreno-X1-85-3-8-TFLOPS-GPU-Benchmarks-and-Specs.763558.0.html
- On Windows ARM, the Microsoft **OpenCL/OpenGL/Vulkan Compatibility Pack** can expose a **D3D12-translated Vulkan (Dzn)** device that **overrides / shadows** the native Adreno Vulkan ICD; native Vulkan is better when forced, but the situation is fragile for apps that “just pick Vulkan”:  
  https://github.com/xemu-project/xemu/issues/1878  
  https://devinthreethousand.substack.com/p/driver-tweak-for-windows-arm-could
- **Implication:** Prefer **DirectX 12** as the **common production backend** across RTX 3060 / 5080 / Surface Laptop 7. Treat Vulkan as optional secondary on discrete NVIDIA, not the ARM default.

### 2.2 Candidate stacks

#### A) Rust + wgpu (DX12/Vulkan) + egui — **RECOMMENDED**
- wgpu first-tier backends include **DX12** (Windows 10+) and **Vulkan**:  
  https://docs.rs/wgpu/latest/wgpu/struct.Backends.html
- **aarch64-pc-windows-msvc** support landed (wgpu PR #6868, Jan 2025); `static-dxc` aarch64 caveat historically, newer mach-dxcompiler noted as supporting aarch64 MSVC:  
  https://github.com/gfx-rs/wgpu/pull/6868  
  https://github.com/gfx-rs/wgpu/issues/6860
- Bevy-on-ARM reports show default backend selection can hit **Vulkan/Dzn + DX12 device-creation failures** on Adreno; forcing DX12 is the practical mitigation pattern:  
  https://github.com/bevyengine/bevy/discussions/21770
- egui/eframe packages cleanly as a Windows portable binary + assets (ZIP / folder next to `.exe`).

#### B) C++20 + DirectX 12 (+ optional Vulkan) + Dear ImGui
- ImGui has a first-party **DX12** backend; vcpkg lists windows-arm64 DX12 binding:  
  https://github.com/ocornut/imgui/blob/master/backends/imgui_impl_dx12.cpp  
  https://vcpkg.roundtrip.dev/ports/imgui
- Strongest “raw DX12” path; dual-maintain Vulkan only if needed.
- Cost: manual memory/resource lifetime, heavier ARM64 CI, more code for the same app surface.

#### C) Mature engines (evaluated, **not** chosen)
- **Unreal Engine 5.8+:** Windows ARM64 **game** targets exist (arm64 / arm64ec) but are **experimental**; **editor not supported on ARM64**; develop on x64, deploy to ARM. Wrong weight class for a deterministic 200 Hz GNC core:  
  https://dev.epicgames.com/documentation/unreal-engine/windows-arm64-support-in-unreal-engine-5-8?lang=en-US
- **Godot 4:** Official Windows ARM64 since 4.3; D3D12/Adreno startup failures reported on some Snapdragon GPUs — higher platform risk for a “must run on SL7” requirement:  
  https://godotengine.org/article/release-candidate-godot-4-3-rc-1/  
  https://github.com/godotengine/godot/issues/111495
- **Bevy:** Convenient ECS + FixedUpdate, but still wgpu underneath with the same ARM backend pitfalls, plus engine tick/asset coupling we do not need for aerospace GNC.

### 2.3 Datasets (public; none on hand yet)

| Dataset | Purpose | Authoritative source | Stated size / notes |
|---------|---------|----------------------|---------------------|
| **SLDEM2015** (LOLA + Kaguya TC DEM) | Terrain height near Reiner Gamma | PGDA + MIT LOLA node: http://imbrium.mit.edu/DATA/SLDEM2015/ — overview https://pgda.gsfc.nasa.gov/products/54 | USGS GeoTIFF mirror listed **External File Size: 22 GB** for 512 ppd ±60° merge: https://astrogeology.usgs.gov/search/map/moon_lro_lola_selene_kaguya_tc_dem_merge_60n60s_59m — file https://planetarymaps.usgs.gov/mosaic/LolaKaguya_Topo/Lunar_LRO_LOLAKaguya_DEMmerge_60N60S_512ppd.tif |
| **LROC WAC** global morphology mosaic | Albedo / morphology | USGS Astropedia: https://astrogeology.usgs.gov/search/map/moon_lro_lroc_wac_global_morphology_mosaic_100m | **External File Size: 5.5 GB** — https://planetarymaps.usgs.gov/mosaic/Lunar_LRO_LROC-WAC_Mosaic_global_100m_June2013.tif ; ASU tiles also at http://wms.lroc.asu.edu/lroc/view_rdr/WAC_GLOBAL (redirects may vary) |
| **GRAIL GRGM1200A** | Gravity harmonics | PDS Geosciences + PGDA: https://pgda.gsfc.nasa.gov/products/50 — coefficients https://pds-geosciences.wustl.edu/grail/grail-l-lgrs-5-rdr-v1/grail_1001/shadr/gggrx_1200a_sha.tab | Directory listing shows **`gggrx_1200a_sha.tab` = 88,059,844 bytes (~84 MB)** |
| **Blue Marble: Next Generation** | Earth disc / backdrop | NASA Science: https://science.nasa.gov/earth/earth-observatory/blue-marble-next-generation/base-map/ | Global **21600×10800** JPEG/GeoTIFF options listed (exact byte size not stated on that page); start with one month (e.g. July) |

**Staging rule:** Do **not** block Phase 1 physics on downloads. Prefer **Reiner Gamma regional crops** before full-globe GeoTIFFs.

---

## 3. Decision — one recommended stack

**Recommend: Rust + wgpu (DX12 preferred, Vulkan optional on NVIDIA) + egui/eframe, with a hand-rolled fixed-timestep 6-DOF / GNC core (not Bevy/UE/Godot physics).**

### Why this wins the required axes

| Requirement | Why Rust+wgpu+egui |
|-------------|--------------------|
| **Windows ARM64 native** | `aarch64-pc-windows-msvc` + wgpu ARM64 fix; ship **native ARM64** build for SL7 (avoid x64 emulation tax for the hot loop). Also ship **x86_64** for the RTX laptops/desktop. |
| **DX12 as common API** | wgpu `Backends::DX12` first-tier; **force DX12** on Adreno to dodge Compatibility-Pack Vulkan/Dzn traps. |
| **Deterministic ~200 Hz 6-DOF** | Own `dt = 1/200` integrator + unit tests; no Chaos/Godot physics coupling. |
| **KSP-style cockpit UI** | egui immediate-mode panels, plots, MFDs. |
| **Portable `.exe`** | `cargo build --release` → folder/`zip` with `assets/`; dual targets (x64 + arm64). |
| **Graphics quality tiers** | Query `AdapterInfo` / device limits → auto tier; CLI/UI override. |
| **Smallest stack that fits** | Smaller than UE5/Godot; safer iteration than raw C++ for attitude/sign bugs; enough GPU headroom for clipmaps on 3060/5080. |

### Explicitly not chosen
- **C++20+DX12+ImGui:** Close second if Darren prefers MSVC-only / maximum DX12 control. Higher maintenance for one owner; choose only if Rust ARM64 CI proves painful on the actual SL7.
- **UE5 / Godot / Bevy:** Lose on deterministic GNC ownership, ARM editor/runtime risk, and/or size. Beauty does not require a full game engine if we implement tiered PBR + NASA textures.

### Assumptions (marked)
1. Handoff phases 0–4 match the structure below (private file unread by this subagent).
2. “Microsoft Laptop 7” = **Surface Laptop 7** (Snapdragon X, Adreno).
3. Dual shipping of **x64 + arm64** native binaries is acceptable (or a zip with both).
4. Physics rate target **200 Hz** fixed step (from brief); render rate independent (vsync / uncapped).
5. RTX 3060 is the **baseline beauty** bar; SL7 is **scaled-down but still PBR + real textures**, not a downgrade to flat shading.
6. No ray tracing required on Adreno for “beautiful”; RT is High-tier only where DXR exists (NVIDIA).

---

## 4. Graphics scaling plan

**Detection:** At startup, read wgpu/DXGI adapter name + device type + memory heuristics → pick tier. Persist override in `settings.toml` / UI.

| Tier | Typical hardware | Terrain / clipmap | Shadows | Sky / Earth (Moon has no atmosphere) | Ray tracing | Always on |
|------|------------------|-------------------|---------|--------------------|-------------|-----------|
| **Low** | Surface Laptop 7 Adreno | Fewer clipmap levels; coarser DEM mip; Reiner ROI streamed | 1 cascade or filtered blob; or contact shadows only | Black sky; Earth sphere with BMNG, no lunar haze | **Off** | Correct frames, egui HUD, PBR albedo+normal from WAC/DEM derivatives, sun disk, 200 Hz physics |
| **Medium (default)** | **RTX 3060** | Full ROI clipmaps; medium aniso | Cascaded shadow maps | Black sky; Earth sphere, optional thin Earth limb only on the Earth disk | Off (or optional low-res if free) | Same |
| **High** | **RTX 5080** | Max clipmap resolution / extent; high aniso; sharper DEM; NAC DTM near-field patch | High-res cascades | Black sky; high-res Earth, optional Earth limb | **On** where DXR available (soft shadows / limited reflections) | Same |

**Never gate on tier:** physics correctness, thruster geometry, guidance math, coordinate-frame discipline, UI readability, and the lunar photometric model (same reflectance law on every tier; only its cost knobs may change).  
**No lunar atmosphere:** the Moon is airless, so there is no scattering, haze, aerial perspective, or blue limb on the Moon. KSP atmospheric mods (Scatterer) do not transfer to the lunar scene (see §18).

**Power:** On SL7, default Low + optional “Battery Beautiful” preset (Medium features at 30–45 FPS cap) — exact FPS targets TBD on-device (do **not** invent benchmarks).

---

## 5. Dataset plan (phased; nothing required for Phase 1)

1. **Phase 1:** Analytic Moon GM + spherical gravity only (or low-degree truncatable later); procedural/placeholder Moon OK for camera debug only.
2. **Phase 2–3 prep:** Download **GRAIL GRGM1200A** ASCII (~84 MB) — small, enables better orbit dynamics early:  
   https://pds-geosciences.wustl.edu/grail/grail-l-lgrs-5-rdr-v1/grail_1001/shadr/gggrx_1200a_sha.tab
3. **Phase 3:** Crop **SLDEM2015** + **WAC** around Reiner Gamma (~7.6°N, 58.7°W) instead of ingesting full 22 GB / 5.5 GB globals first. Keep full globals optional for orbital views.
4. **Phase 3+:** One **Blue Marble NG** 21600×10800 month for Earth:  
   https://science.nasa.gov/earth/earth-observatory/blue-marble-next-generation/base-map/
5. **Phase 3, near-field terrain (added 9 Dec 2026):** LROC NAC stereo DTMs exist for Reiner Gamma and are much finer than SLDEM2015 (~59 m/px at 512 ppd):
   - **Reiner Gamma 2m DTM:** post spacing 2.0 m; extents 6.858–7.824° N, 301.124–301.598° E (= 58.876–58.402° W); LOLA RMS 1.22 m; orthophoto mosaics at 2.00 m and 0.60 m. https://data.lroc.im-ldi.com/lroc/view_rdr/NAC_DTM_REINER_2M — readme https://pds.lroc.im-ldi.com/data/LRO-L-LROC-5-RDR-V1.0/LROLRC_2001/DATA/SDP/NAC_DTM/REINER_2M/NAC_DTM_REINER_2M_README.TXT
   - **Reiner Gamma 5m DTM:** post spacing 5.0 m; extents 6.331–8.627° N, 300.300–302.401° E (= 59.700–57.599° W); precision 2.54 m. https://data.lroc.im-ldi.com/lroc/view_rdr/NAC_DTM_REINER
   - The plan's landing reference (~7.585° N, 58.725° W = 301.275° E) falls inside both extents (checked against the readme extents). Use the 2 m DTM for the terminal-descent / touchdown patch, the 5 m DTM for the surrounding approach, SLDEM2015 for regional and orbital views.
   - Readme known artifacts: rectangular "boxes" (~0.5–1 m), NACL/NACR seams (up to ~1 m), faceted low-contrast areas. Inspect the shaded-relief and confidence maps before baking; do not treat DTM posts as exact.
6. Ship **processed runtime tiles** (e.g. quantized height + BC7/KTX2 albedo mips) in the asset pack — not raw PDS GeoTIFFs in the portable zip.

---

## 6. Approach (architecture sketch — still plan, not code)

```
┌──────────────────────────────────────────────┐
│ egui cockpit (MFDs, plots, overrides)        │
├──────────────────────────────────────────────┤
│ Render thread: wgpu DX12 (Vulkan optional)   │
│  clipmap terrain · lander mesh · FX · Earth  │
├──────────────────────────────────────────────┤
│ Sim thread: fixed dt = 5 ms (200 Hz)         │
│  frames: Inertial ↔ Body (unit-tested)       │
│  6-DOF rigid body · RCS pods · TVC · PVG     │
│  gravity: point-mass → GRAIL harmonics       │
└──────────────────────────────────────────────┘
```

- **Precision (added 9 Dec 2026, §18):** simulation state (position, velocity, attitude) in **f64**, Moon-centered frame. Rendering is **camera-relative**: subtract the camera position in f64 on the CPU, upload f32 camera-relative transforms / vertex offsets. Depth: **reversed-Z** with a `Depth32Float` attachment (clear 0.0, compare GreaterEqual) so the lander at <1 m and the Moon limb at orbital range share one depth buffer without z-fighting.
- **Single source of truth** for attitude: quaternions + explicit frame tags in types (`AttitudeInertial`, `TorqueBody`, etc.) to kill body/inertial mixups.
- RCS: N body-fixed thrusters with position + thrust axis; torque = Σ `r_i × F_i`; no abstract “yaw torque” API in the plant.
- TVC: gimbal angles → thrust direction in body → force through engine hinge point.
- Guidance: Primer Vector Guidance as in prototype, but with verified burn cutoff (DOI periapsis / radial-rate gates).

**Packaging:**  
- `NovaC-IM3-x64.zip` and `NovaC-IM3-arm64.zip` (or combined bootstrap later).  
- Layout: `NovaC-IM3.exe`, `assets/`, `README.txt`. No installer required for v1.

---

## 7. Phased checklist (0–4)

### Phase 0 — Tooling & contracts
- [ ] Confirm handoff markdown line-by-line vs this plan (parent reads private file).
- [ ] Repo skeleton decision recorded (Rust workspace: `sim`, `render`, `ui`, `assets-tooling`).
- [ ] CI matrix plan: `x86_64-pc-windows-msvc`, `aarch64-pc-windows-msvc`.
- [ ] Frame/torque **type-level contracts** written as a short design note.
- [ ] Quality-tier enum + settings schema drafted.

**Verify Phase 0:** Design note reviewed; empty crates compile on x64 host; ARM64 cross/native build smoke documented.

### Phase 1 — Deterministic 6-DOF core (no NASA textures)
- [ ] Fixed-step loop (200 Hz) decoupled from render.
- [ ] Rigid-body integration (force/torque in correct frames).
- [ ] Body-mounted RCS pod model + TVC.
- [ ] Point-mass lunar gravity + simple spherical Moon for contact altitude later.
- [ ] Headless unit/integration tests (no GPU required).
- [ ] Replay/log hooks for DOI burns.

**Verify Phase 1:**
- Unit tests: every thruster pair produces expected **sign** of body torque (`+L` / `-L` / `+M` / `-M` / `+N` / `-N`).
- Step-response slews: pure torque pulse → known ω and Δq within tolerance.
- Conservation checks: free drift (no torque) angular momentum ~constant in inertial.
- DOI scenario: periapsis-targeted burn **must not** reproduce +85.5 m/s vertical / 244 km apo excursion; assert radial-rate and apoapsis gates.
- Golden log compare vs analytic 1-DOF / 3-DOF checks where applicable.

### Phase 2 — Guidance, actuators, cockpit UI
- [ ] Primer Vector Guidance re-port with frame-tagged inputs/outputs.
- [ ] Autopilot modes: attitude hold, rate damp, burn attitude, descent gates.
- [ ] egui KSP-style HUD: altitudes, rates, thruster duty, PVG primer, frame debug overlay.
- [ ] Manual RCS/TVC override for slew tests.

**Verify Phase 2:** Closed-loop slew to commanded attitude; DOI/PDI scripted burns hit periapsis/altitude gates; UI reflects plant state without unit confusion (m/s vs km, body vs inertial rates labeled).

### Phase 3 — Visuals + NASA data + quality tiers
- [ ] Download/crop SLDEM + WAC for Reiner Gamma; bake runtime tiles.
- [ ] GRAIL harmonics online in gravity model (degree truncated by settings).
- [ ] Clipmap / LOD terrain; lander mesh; dust/plume placeholders.
- [ ] Earth BMNG sphere; sun; black lunar sky (no lunar atmosphere).
- [ ] LROC NAC Reiner 2 m / 5 m DTM near-field patch, co-registered with WAC / NAC orthophoto albedo.
- [ ] Lunar photometric BRDF (Lommel–Seeliger / lunar-Lambert + bounded opposition term) for regolith; PBR only for the spacecraft.
- [ ] Camera-relative rendering + reversed-Z depth.
- [ ] Vacuum plume per tier (§18): mesh plume on Low, single raymarched volumetric plume on Medium/High; no Mach diamonds in vacuum.
- [ ] Auto GPU tier detect + manual override.
- [ ] Shadow / Earth-limb / RT features wired to tiers as in §4.

**Verify Phase 3:** Visual checklist on RTX 3060 (Medium default); SL7 Low still “beautiful” (PBR + real albedo/DEM, not procedural noise); 5080 High enables extras; physics bit-identical across tiers (render-only differences).

### Phase 4 — Packaging & machine matrix
- [ ] Release builds: x64 + arm64.
- [ ] Portable zip + asset pack; first-run asset path docs.
- [ ] Force `DX12` backend by default; document Vulkan override for NVIDIA debugging only.
- [ ] Smoke on: RTX 3060 laptop, RTX 5080 desktop, Surface Laptop 7.
- [ ] Known-issues note for Adreno driver / Compatibility Pack.

**Verify Phase 4:** Unzip-and-run on each machine; tier auto-selects sensibly; arm64 native on SL7 (Task Manager Architecture = ARM64); DOI regression suite green headless.

---

## 8. Verification summary (cross-cutting)

| Bug from prototype | Test |
|--------------------|------|
| Body vs inertial attitude | Typed frames + quaternion round-trip tests + HUD frame badge |
| RCS/TVC sign mapping | Per-thruster torque unit tests + visual thruster fire ↔ ω |
| Abstract RCS | No plant API for “yaw torque”; only thruster forces |
| DOI radial excursion | Regression scenario with periapsis cutoff assertions |
| Bad lunar surface | Phase 3 data bake + visual acceptance on Reiner Gamma |

---

## 9. Risks & open questions

| Risk / question | Mitigation / ask |
|-----------------|------------------|
| Private handoff unread by executor | Parent reconciles phases/numbers against attachment |
| Adreno DX12 feature gaps (not Ultimate; RT only via Vulkan per Notebookcheck) | No RT on Low; DX12 feature-test at runtime |
| Vulkan Compatibility Pack hijack on ARM | Default wgpu backend = DX12 on Windows |
| ARM64 build machine access | Need SL7 or ARM64 VM/CI for native validation |
| Full DEM/WAC download size (22 GB / 5.5 GB) | Regional crops first; bake compressed runtime tiles |
| Exact Nova-C thruster layout / Isp / mass properties | Confirm from handoff / Intuitive Machines public figures before locking plant |
| Exact PVG formulation from prototype | Port from existing `index.html` once parent provides it |
| Dual-exe vs single fat package | Prefer two zips for v1 |
| Legal/attribution | Bundle NASA/USGS citation text in `assets/ATTRIBUTION.txt` |

---

## 10. Immediate next actions (after plan approval)

1. Parent: confirm stack decision with Darren.  
2. Parent: paste or unlock any handoff deltas (thruster map, phase wording, DOI IC).  
3. On approval: Phase 0 repo + frame contracts only (still no NASA downloads required).

---

## Sources used (URLs actually fetched or search-cited)

- https://learn.microsoft.com/en-us/surface/tech-specs/surface-laptop-snapdragon-tech-specs
- https://www.notebookcheck.net/Snapdragon-X-Elite-X1E-80-100-Processor-Benchmarks-and-Specs.838567.0.html
- https://www.notebookcheck.net/Qualcomm-Adreno-X1-85-3-8-TFLOPS-GPU-Benchmarks-and-Specs.763558.0.html
- https://github.com/xemu-project/xemu/issues/1878
- https://devinthreethousand.substack.com/p/driver-tweak-for-windows-arm-could
- https://docs.rs/wgpu/latest/wgpu/struct.Backends.html
- https://github.com/gfx-rs/wgpu/pull/6868
- https://github.com/gfx-rs/wgpu/issues/6860
- https://github.com/bevyengine/bevy/discussions/21770
- https://dev.epicgames.com/documentation/unreal-engine/windows-arm64-support-in-unreal-engine-5-8?lang=en-US
- https://godotengine.org/article/release-candidate-godot-4-3-rc-1/
- https://github.com/godotengine/godot/issues/111495
- https://github.com/ocornut/imgui/blob/master/backends/imgui_impl_dx12.cpp
- https://pgda.gsfc.nasa.gov/products/54
- http://imbrium.mit.edu/DATA/SLDEM2015/
- https://astrogeology.usgs.gov/search/map/moon_lro_lola_selene_kaguya_tc_dem_merge_60n60s_59m
- https://astrogeology.usgs.gov/search/map/moon_lro_lroc_wac_global_morphology_mosaic_100m
- https://pgda.gsfc.nasa.gov/products/50
- https://pds-geosciences.wustl.edu/grail/grail-l-lgrs-5-rdr-v1/grail_1001/shadr/
- https://pds-geosciences.wustl.edu/grail/grail-l-lgrs-5-rdr-v1/grail_1001/shadr/gggrx_1200a_sha.lbl
- https://science.nasa.gov/earth/earth-observatory/blue-marble-next-generation/base-map/
- https://www.hou.usra.edu/meetings/lpsc2023/pdf/1780.pdf (Reiner Gamma site coords via search synthesis)


---

## 11. Visual direction (added 9 Dec 2026, user)

The front end must not look like a generic generated dashboard. Target the SpaceX webcast look, but denser with information. Keep the liquid-glass treatment. Use the Crew Dragon GUI for the informative panels. KSP-style controls are allowed for attitude and RCS/SAS.

Reference stills the user attached:
- SpaceX webcast flight view: full-bleed vehicle and Earth, thin bottom telemetry. Two circular liquid-glass gauges (speed, altitude) on the left, mission clock centered (T+ and flight name), small attitude and vehicle icons on the right.
- Crew Dragon deorbit view: dark navy, left procedure rail, phase and countdown header, a telemetry strip (inertial velocity, altitude, apogee, perigee, inclination), timelines and condition lists, and a large Earth globe with a ground track.
- KSP navball: attitude sphere, pitch ladder, prograde/retrograde markers, RCS and SAS indicators, heading readout.

Layout split:
- **Flight camera (default):** webcast composition. Scene is the product. Bottom glass bar only: speed, altitude, vertical rate, MET, phase. No side cards stacked over the vehicle.
- **Mission / procedure panel:** Crew Dragon structure. Left rail of phases (DOI, coast, PDI, pitchover, landed). Center timeline and gate conditions. Right globe or ground track to Reiner Gamma. Opened on demand, not always covering the flight view.
- **Controls:** KSP navball plus RCS, SAS, and manual override. Same glass material, smaller.

Liquid glass, concretely:
- Translucent panel, backdrop blur of the rendered scene, thin bright rim, low-contrast fill.
- egui does not provide backdrop blur. Implement glass as a wgpu pass: copy the scene color, blur it, composite the UI quads. Do not fake it with opaque gray rounded rectangles.
- Avoid: purple gradients, oversized pills, decorative icons, unlabeled charts, drop shadows used as decoration.

3D presentation:
- Use the user's Nova-C model. Photoreal PBR, not a toy shader.
- Drop the lunar-ground node from that scene. Terrain comes from the NASA clipmap later, not from the Sketchfab ground plane.

## 12. Supplied Nova-C model (inspected)

Archive extracted to `/workspace/nova-c-model/`.
Source: Sketchfab "Nova-C Lunar IM-1 MISSION" by Grotex (`info.json`).

`Nova-C_Lunar_IM-1_MISSION.glb` scene:
- `M-1_B_M-1_B_0` — 3,714 tris
- `M-1_A_M-1_A_0` — 72,171 tris
- `M-1_A_M-1_A_0` — 26,578 tris
- `Moon_Moon_0` — 2 tris, flat quad about 14 x 14 model units. This is the lunar ground. Remove this node only.

Lander total about 102,463 triangles. Textures are 2048x2048.

No animations (`animation_count` 0) and no skeleton (`skeleton_count` 0, `bone_count` 0). The lander is three unnamed material meshes, not separate leg / engine / panel nodes. A rig has to be authored: weld seams, split body, legs, and engine gimbal, then add pivots. Do not claim the file is already rigged.

Material caveat: `MISSING_BLIT.txt` lists ORM maps that failed to decode (`M-1_A_ORM`, `M-1_B_ORM`, `Moon_Surface_Base_color_ORM`). The loose ORM images are magenta/orange and do not match a normal occlusion-roughness-metal pack. Separate `M-1_A_Metallic`, `M-1_A_Roughness`, `M-1_B_Metallic`, `M-1_B_Roughness`, base color, and OpenGL normals are present and look coherent. Use those. Do not use the broken ORM maps.

Up axis in the file is +Y (lander height runs along Y).


---

## 13. Guidance-method simulator (added 9 Dec 2026, user)

This program is a simulator for comparing Primer Vector Guidance methods and showing them in action, not only a single Nova-C mission replay.

Selectable guidance laws (same plant, swap the law):
- **3D PVG:** Lawden primer / PEG in 3D, 4-point Gauss-Legendre thrust integrals, damped Newton-Raphson on `(p0, pdot0, t_go)` with transversality `H(tf) = 0`.
- **2D bilinear tangent steering:** planar bilinear-tangent law in the orbital plane. Out-of-plane command is zero.
- Later laws only if added explicitly. Do not invent a third law in the UI.

Assumption toggles, independent of the law:
- Gravity: point-mass, or GRAIL low-degree, or GRAIL plus the three mascons from the handoff.
- Lunar sidereal rotation on/off.
- Propellant slosh on/off.
- Attitude actuator lag (TVC servo, RCS) on/off.
- Sensors: ideal, or MEKF with noise.

Presets: `IDEAL`, `NOMINAL`, `STRESS`, `CUSTOM`, matching the handoff. A preset sets the toggles. Changing a toggle moves the run to `CUSTOM`.

Gate conditions are editable, with handoff nominals as defaults:
- DOI cutoff: osculating periapsis `15.25 km`.
- PDI braking gate: ground-relative range vs `R_stop` (handoff ~510–540 km uprange, ~15.25 km altitude).
- High gate: `h ≈ 2.2 km`, `R_range ≈ 4.6 km`.
- HDA scan: `450 m` AGL.
- MECO: `1.25 m` AGL.
- Touchdown: vertical sink `< 1.5 m/s`.

Comparison note (added 9 Dec 2026): the bilinear tangent law is the optimal steering for **uniform** gravity; a lunar inverse-square field (and GRAIL terms) departs from that. Label 2D bilinear tangent in the UI as the planar / uniform-gravity baseline so a propellant gap to 3D PVG is read correctly. https://doi.org/10.2514/6.2010-8026

Comparison output: same initial state, one run per law, overlay trajectories and primer direction, and a table of propellant used, gate miss, and cutoff time. Physics stays 200 Hz and independent of graphics tier.

## 14. Visual gold standard (attached KSP-style stills)

The four new stills are the look to match:
- Black sky, sparse stars, small Earth when it is in frame.
- Moon as a sphere with real crater fields, bright ray systems, and a clean limb. No golf-ball procedural craters.
- Spacecraft reads as metal, foil, and solar panels under one sun direction. Hard shadows. No toy shading.
- Close descent: underside panels, thin landing legs, high-frequency regolith.

How to get there in wgpu / DirectX 12:
1. Spherical clipmap terrain. Height from LOLA/SLDEM crop at Reiner Gamma, with the LROC NAC 2 m / 5 m DTMs for the near-field; albedo from LROC WAC / NAC orthophoto (keep baked illumination out of albedo). Detail normals from the DEM plus a restrained micro-regolith normal. Not analytic Gaussian bowls.
2. One directional sun. Cascaded shadows on Medium/High. Low tier keeps a cheaper shadow but keeps the same albedo and DEM.
3. Starfield from a public NASA/ESO sky map. Earth disk from Blue Marble.
4. Use the supplied Nova-C glTF, ground node removed, with the separate metallic/roughness/normal maps. Skip the broken ORM maps.
5. Vacuum plume (revised in §18: Low = mesh plume; Medium/High = single raymarched volumetric plume driven by engine state, expansion angle from Prandtl–Meyer): a mesh plume, the Waterfall approach (nested translucent cones driven by throttle), not a smoky atmospheric flame and not a particle toy. Lunar ambient pressure is ~0, so the plume is a wide, faint expansion. No shock diamonds in vacuum (supersedes the earlier allowance for a faked dense-core diamond near the nozzle); do not add atmospheric smoke.

RSSVE / RSS-Textures / Waterfall:
- Useful as a look reference and as a description of mesh-driven plumes.
- RSSVE is CC-BY-NC-SA 4.0. Its cloud cubemaps are All Rights Reserved and may not be reused without the author's permission. https://github.com/KSP-RO/RSSVE
- RSS-Textures is CC-BY-NC-SA. https://github.com/KSP-RO/RSS-Textures
- Waterfall is CC-BY-NC-SA 4.0 and is a KSP framework, not a wgpu library. https://github.com/KSPModStewards/Waterfall
- The user says this program stays private and will not be redistributed. That fits NonCommercial, but it does not override All Rights Reserved cubemaps, and ShareAlike would apply if adapted RSSVE/Waterfall content is included.
- Prefer NASA LOLA, LROC, and Blue Marble for terrain and Earth. Reimplement the plume as our own mesh shader. Do not vendor KSP addon binaries or ARR textures into the repo.

## 15. Blender rigging

Yes, as an offline asset step, not as the runtime.

The supplied GLB has no skeleton and no clips, and the moving parts are not separate nodes. In Blender:
- Delete `Moon_Moon_0`.
- Weld seams, then split body, landing legs, engine bell/gimbal, and solar panels if they are distinct.
- Put an empty or bone at each hinge: gimbal pivot, leg compression axis.
- Export glTF with that node hierarchy.

At runtime, wgpu applies the simulation's gimbal angle and leg compression to those nodes. Do not play a canned Blender animation as the physics.

## 16. GitHub

User: start a GitHub repo when ready. Not created in this pass. Create a private repo under SoapyDog6149 when the plan is approved, before Phase 0 code. Do not push the 110 MB model zip into git; use Git LFS or keep the source asset outside the repo and commit a processed glTF.


---

## 17. BRUTAL (Kitten Space Agency) — not the base

User (9 Dec 2026): BRUTAL from KSA may be used as a base if useful. All aspects shall be kept highly realistic.

What BRUTAL is: Ahwoo's open-source C# framework under Kitten Space Agency. https://github.com/ahwootech/BRUTAL
It provides interop, maths, memory, jobs, and bindings for Vulkan, OpenGL, GLFW, SDL, Dear ImGui, and glTF. It does not ship KSA's plume renderer, terrain, or guidance. Those live in the game.

Why not switch the base to it:
- Graphics path is Vulkan (and OpenGL). No DirectX 12 binding is listed. We already chose DirectX 12 as the common backend because Windows-on-ARM Vulkan can be shadowed by the Microsoft compatibility pack's D3D12-translated Vulkan.
- Bundled native libraries are documented for Windows x64, Linux x64, and macOS on Apple silicon. Windows ARM64 is not in that list. https://github.com/ahwootech/BRUTAL/blob/main/samples/README.md
- It would replace the recommended Rust + wgpu stack with C# + Vulkan, and we would still write the 6-DOF core, PVG laws, clipmap terrain, and plume ourselves.
- Licence is MIT-based with attribution: if a product built on it is distributed, credits, the BRUTAL logo before use, and NOTICE.txt. Private use is fine, but it is an extra constraint for no platform win. https://github.com/ahwootech/BRUTAL/blob/main/LICENSE.txt

What is still useful:
- Reference for double-precision celestial frames and for KSA's physically driven volumetric plume (gas properties, expansion). Reimplement the vacuum case ourselves.
- `Brutal.Gltf` is not a reason to adopt the framework; glTF loading exists in the Rust ecosystem too.

Decision: keep Rust + wgpu, DirectX 12 forced on Windows, egui. Do not base the app on BRUTAL.

Realism bar, all systems:
- 6-DOF rigid body, body-mounted RCS, TVC, slosh, GRAIL gravity when enabled.
- Guidance laws compared on the same plant: 3D PVG and 2D bilinear tangent, with editable gates and assumption toggles.
- Visuals: NASA terrain and albedo, one sun, hard shadows, supplied Nova-C model.
- Plume: vacuum expansion driven by throttle and propellant, not a generic flame sprite.


---

## 18. Research lessons (added 9 Dec 2026): KSP mods, Blackrack, KSA/BRUTAL, lunar photometry, precision, plume

Research only. No code, no repo, no GitHub. The stack decision is **unchanged**: Rust + wgpu, DirectX 12 forced on Windows, egui cockpit, hand-rolled 200 Hz 6-DOF. Nothing found argues for switching to BRUTAL or a game engine.

Tiers: **Low** = Surface Laptop 7 (Adreno), **Medium** = RTX 3060 (default), **High** = RTX 5080. "All" = every tier.

### 18.1 Lessons table

| # | Technique | Source | Decision for this app | Tier |
|---|-----------|--------|----------------------|------|
| 1 | Precomputed atmospheric scattering LUTs (Rayleigh/Mie/ozone), local + scaled-space scattering passes | Blackrack Scatterer: https://github.com/LGhassen/Scatterer ; https://github.com/LGhassen/Scatterer/blob/master/scatterer/Effects/Proland/Atmosphere/SkyNode.cs | **Reject for the Moon** (airless: black sky, no haze, no limb glow). **Adapt** only as an optional thin limb on the **Earth** disk if it is in frame. Scatterer plugin source is GPL-3.0: techniques only, no code. | Earth limb: Medium/High optional |
| 2 | Volumetric clouds, cloud shadows, godrays, wet-surface/puddle effects | Blackrack Volumetric Clouds R4/R5: https://www.patreon.com/blackrack/posts/true-volumetric-94613561 ; https://www.patreon.com/blackrack/posts/true-volumetric-139879553 | **Reject** for the lunar scene. Keep the lesson that shadows must be **integrated into lighting**, not overlaid as a darkening filter (R5 changelog). | n/a |
| 3 | Deferred rendering with one unified PBR model; ambient light / AO folded into ambient | Blackrack Deferred: https://www.patreon.com/blackrack/posts/deferred-106557481 ; https://github.com/LGhassen/Deferred | **Adapt:** use a **forward** HDR linear pipeline with one PBR material model for the spacecraft and consistent sun/ambient. Do not build a G-buffer deferred renderer: the scene has essentially one light (the Sun) and several transparent layers (plume, dust, liquid-glass UI), where forward is simpler. Lunar ambient is near zero except Earthshine and regolith bounce, so keep ambient very low. | All |
| 4 | Post-processing (tonemap, bloom, AO) via TUFX | TUFX: https://github.com/shadowmage45/TUFX ; Blackrack R5 install notes | **Adapt, restrained:** filmic tonemap in linear HDR, subtle bloom on Sun/plume core only, no heavy grading or vignettes (avoids the "vibecoded" look). Exposure must keep the black sky black and still show regolith detail. | All |
| 5 | Terrain tessellation + displacement from height textures (GPU hull/domain tessellation); scaled-planet self-shadows | Parallax (Gameslinx): https://github.com/Gameslinx/Tessellation/blob/master/Config/ParallaxGlobal.cfg ; https://github.com/Gameslinx/Parallax-Continued | **Adapt the idea, not the mechanism:** displace clipmap/quadtree grid vertices in the **vertex shader** from DEM data; avoid depending on hardware tessellation stages. Parallax Continued is **All Rights Reserved**: no assets. | Displacement all tiers; detail density scales by tier |
| 6 | Two-scale planet: distant "scaled space" sphere + near-surface quad-sphere (PQS), cross-fade by altitude | Kopernicus: https://kopernicuswiki.org/Syntax/ScaledVersion/ ; https://kopernicuswiki.org/Syntax/PQS | **Adopt:** orbital / DOI view uses a coarse global Moon sphere (SLDEM + WAC); descent view uses the near-field clipmap. Blend across an altitude band to hide the switch. | All |
| 7 | Mesh plumes with atmosphere-dependent expansion (`_ExpandLinear` driven by atmosphere depth) | Waterfall: https://github.com/KSPModStewards/Waterfall ; https://github.com/ChrisAdderley/Waterfall/wiki/Shader-Workflow | **Adapt on Low:** nested translucent cones, our own shader, expansion fixed to the vacuum case and driven by throttle. No Waterfall content. | Low (fallback on all) |
| 8 | Particle plumes (SmokeScreen prefabs) | RealPlume: https://github.com/KSP-RO/RealPlume/wiki | **Reject** as the main-engine plume: particle smoke reads as atmosphere. Particles only for **regolith ejecta** near the surface, if used. | Ejecta: Medium/High optional |
| 9 | RSSVE look (Earth-like clouds/scattering configs) | https://github.com/KSP-RO/RSSVE | **Reference only.** CC-BY-NC-SA; cloud cubemaps ARR. Not relevant to an airless Moon. | n/a |
| 10 | Camera-relative / floating-origin rendering: camera stays at 0, everything drawn relative to it; positions kept high precision as long as possible, resolved late (CPU or GPU double-single pair) | Game Developer on KSA/BRUTAL: https://www.gamedeveloper.com/programming/rocketwerkz-ceo-predicts-frameworks-not-engines-will-be-future-of-game-development ; KSA local floating origin for physics: https://kittenspaceagency.wiki.gg/wiki/Version_2026.5.7.4397 | **Adopt:** sim state f64 in a Moon-centered frame; render transforms computed camera-relative in f64 on CPU, sent as f32. No need for GPU double-single emulation for this scale. | All |
| 11 | Physically driven volumetric exhaust: raymarched bounding cone per plume; emissive + absorbing + scattering components; density falloff along axis and radially; inner core; throttle / pressure modifiers; startup/shutdown transients; mach-diamond and trough/ridge features that are faded out by ambient pressure | Blackrack, KSA volumetric exhausts guide: https://forums.ahwoo.com/forums/kitten-space-agency/guides-and-help/volumetric-exhausts-overview-and-configuration.379/ | **Adapt:** one main-engine plume as a raymarched volume inside a bounding cone. Use density falloff, a dense near-nozzle core, phase function for sun-angle response, and throttle / transient curves for ignition and cutoff. **Disable** Mach diamonds, pressure waves, trough and ridge (those are ambient-pressure features). Skip KSA's many-plume instancing / approximate OIT: we have one main engine. | Medium/High volumetric; Low uses #7 |
| 12 | Plume shape from engine physics: Prandtl–Meyer expansion in the shader, jet expansion ratio drives length/radius, gas-visibility metric clamps plume length; inviscid core first, mixing layer later | KSA changelog 2026.4.5.3999: https://kittenspaceagency.wiki.gg/wiki/Version_2026.4.5.3999 | **Adopt the principle:** drive plume cone half-angle and length from nozzle exit Mach and the vacuum expansion limit, not hand-tuned art values. Throttle scales density/brightness. Document the nozzle assumptions (exit Mach, γ) as inputs. | All (shape); quality of integration by tier |
| 13 | Vacuum plume boundary: jet boundary turns by θ = ν∞ − ν(M_exit); for γ = 1.4, ν∞ ≈ 130.45° | https://en.wikipedia.org/wiki/Prandtl%E2%80%93Meyer_expansion_fan ; NASA NTRS https://ntrs.nasa.gov/api/citations/19640013118/downloads/19640013118.pdf | **Adopt** as the physical bound for expansion angle. | All |
| 14 | Methalox / vacuum plume visibility: little soot, mostly transparent; faint glow near the nozzle; Apollo LM descent plume highly underexpanded, broad | Search synthesis: https://space.stackexchange.com/questions/8358/what-does-the-exhaust-plume-of-a-rocket-look-like-in-vacuum/8363 ; https://ntrs.nasa.gov/api/citations/19700023657/downloads/19700023657.pdf | **Adopt:** Nova-C VR900 is LOX/LCH4 (https://github.com/Official-MoonDao/LORS/blob/main/landers/NOVA_C.MD). Render a **wide, faint, translucent** plume with a small brighter core at the nozzle. No opaque orange flame. Assumption: exact visible brightness is artistic-bounded, to be tuned against reference imagery. | All |
| 15 | Cold-gas helium RCS | https://github.com/Official-MoonDao/LORS/blob/main/landers/NOVA_C.MD (RCS: cold-gas helium, two redundant branches, 4 quads total) | **Corrected against the handoff:** the handoff requires **visible 3D RCS cold-gas thruster jets**. Draw faint translucent cold-gas jets at the firing pods, not a combustion flame, and also show the firing state on the HUD / navball. Do not hide RCS. | All |
| 16 | Plume–surface interaction: dust is blown out in a low-angle sheet; in rarefied conditions ejecta is faster and lower-angle | NASA PSI: https://www.nasa.gov/plume-surface-interaction/ ; https://ntrs.nasa.gov/api/citations/20230018215/downloads/PSI_DevStrategy_SciTech2024_v1.pdf | **Adapt, visual only, optional:** below an altitude threshold near touchdown, add a thin radial dust sheet driven by throttle and altitude. Not coupled into physics. Mark as illustrative. | Medium/High |
| 17 | Cube-sphere quadtree terrain; vertex-shader edge stitching by LOD delta to remove T-junction cracks; CPU f64 / GPU f32 | Ralith, Planetary Terrain: https://ralith.com/blog/planetary-terrain/ | **Adopt:** cube-sphere quadtree (or spherical clipmap) with LOD-delta edge stitching; keep a one-sample overlap between neighbours. | All |
| 18 | Spherical clipmaps | Clasen & Hege, EuroVis 2006: https://doi.org/10.2312/vissym/eurovis06/091-098 (PDF fetch timed out; cited from search result) | **Adopt as alternative** to cube-sphere quadtree. Pick one in Phase 0 design note; both keep concentric detail around the camera. | All |
| 19 | Reversed floating-point depth for planet-scale scenes | SpaceEngine: https://spaceengine.org/news/blog150803/ ; NVIDIA: https://developer.nvidia.com/blog/visualizing-depth-precision/ ; wgpu discussion: https://github.com/gfx-rs/wgpu/discussions/1497 | **Adopt:** `Depth32Float` reversed-Z, GreaterEqual, clear 0.0; reversed infinite-far projection acceptable. | All |
| 20 | Lunar photometry: Lommel–Seeliger / lunar-Lambert base, bounded opposition surge, Hapke only when justified; LROC mosaics often photometrically normalized; keep baked illumination out of albedo; co-register DEM and imagery | LunCoSim research note (synthesis of NASA/JPL/Open Robotics sources): https://github.com/LunCoSim/lunco-sim/blob/main/docs/research/lunar-surface-rendering.md | **Adopt:** regolith uses a lunar photometric BRDF (Lommel–Seeliger/Lambert blend + bounded opposition term), not Phong and not plain Lambert. Hapke extras (roughness, multiple scattering) only on High if visual checks justify. Check whether the chosen LROC mosaic/orthophoto is photometrically normalized before using it as albedo. Spacecraft keeps standard PBR. | All (same law); High may add Hapke terms |
| 21 | Detail below DEM resolution: synthesize only the missing spatial-frequency band (fractal + crater/rock size-frequency), deterministic, continuous across tiles; normal maps cannot create silhouettes or cast shadows | Same LunCoSim note | **Adapt, restrained:** add a tileable micro-regolith normal, optionally small rocks near touchdown. Do not add procedural craters that contradict the measured DEM (the user rejected "golf-ball" craters). | Micro-normal all; rocks Medium/High |
| 22 | Finer near-field DEM: LROC NAC DTM Reiner Gamma 2 m (post spacing 2.0 m) and 5 m, with orthophotos down to 0.60 m/px | https://data.lroc.im-ldi.com/lroc/view_rdr/NAC_DTM_REINER_2M ; https://data.lroc.im-ldi.com/lroc/view_rdr/NAC_DTM_REINER | **Adopt** into dataset plan (§5 item 5). Landing reference is inside both extents. | All (near-field patch) |
| 23 | Bilinear tangent steering is optimal for uniform gravity | https://doi.org/10.2514/6.2010-8026 (search synthesis) | **Adopt as labelling:** mark 2D bilinear tangent as the planar / uniform-gravity baseline in comparison output (§13). | n/a (analysis) |

### 18.2 What transfers from Blackrack's KSP work, and what does not

- **Transfers:** linear HDR pipeline with a restrained tonemap; shadows integrated into lighting; PBR consistency across all objects; scaled-space vs near-surface split; plume volumes raymarched inside a bounding cone with physically driven shape.
- **Does not transfer:** atmospheric scattering on the Moon, clouds, oceans, godrays, rain/puddles, SSR of sky. The Moon's sky is black in the user's gold-standard stills.

### 18.3 KSA / BRUTAL mechanisms without adopting BRUTAL

- Learn: f64 celestial state, camera-relative rendering, plume driven by nozzle/gas state (Prandtl–Meyer, expansion ratio, visibility clamp), math-based scalable UI.
- Do not adopt: BRUTAL itself (C# + Vulkan; native libs documented for Windows x64, not Windows ARM64; see §17).

### 18.4 Decision changes from this research

1. **Stack:** unchanged (Rust + wgpu, DX12, egui).
2. **Atmosphere column in §4:** changed to "Sky / Earth"; no lunar atmosphere on any tier.
3. **Terrain data:** added LROC NAC Reiner Gamma 2 m / 5 m DTMs for the near field (§5).
4. **Regolith shading:** lunar photometric BRDF instead of generic PBR/Phong for terrain; PBR stays for the spacecraft.
5. **Precision:** explicit f64 sim + camera-relative f32 rendering + reversed-Z (§6).
6. **Plume:** §14 mesh-only plume revised to tiered: Low mesh plume, Medium/High single raymarched volumetric plume driven by engine state; no Mach diamonds in vacuum. Helium RCS jets stay visible, as the handoff requires, but as faint cold gas rather than flame.
7. **Guidance comparison:** label 2D bilinear tangent as uniform-gravity / planar baseline (§13).

### 18.5 Assumptions (marked)

- No benchmarks were run. No FPS or cost numbers are claimed for volumetric plume, photometric BRDF, or reversed-Z.
- Tier assignment for the volumetric plume (Medium/High) is a planning assumption until tested on the RTX 3060 and Surface Laptop 7.
- The Lommel–Seeliger/lunar-Lambert parameter values must be fitted or taken from published lunar photometry; none are fixed here.
- Handoff spec is private and was not readable by this subagent; parent should check that the landing-site coordinates and RCS description match it.
- A search summary claimed Qualcomm advises against hardware tessellation on Adreno; the page body could not be extracted to confirm it, so vertex-shader displacement is chosen on portability grounds, not on that claim.

### 18.6 Sources used in this section

- https://github.com/LGhassen/Scatterer
- https://github.com/LGhassen/Scatterer/blob/master/scatterer/Effects/Proland/Atmosphere/SkyNode.cs
- https://www.patreon.com/blackrack/posts/true-volumetric-94613561
- https://www.patreon.com/blackrack/posts/true-volumetric-139879553
- https://www.patreon.com/blackrack/posts/deferred-106557481
- https://github.com/LGhassen/Deferred
- https://github.com/shadowmage45/TUFX
- https://github.com/Gameslinx/Tessellation/blob/master/Config/ParallaxGlobal.cfg
- https://github.com/Gameslinx/Parallax-Continued
- https://kopernicuswiki.org/Syntax/ScaledVersion/
- https://kopernicuswiki.org/Syntax/PQS
- https://github.com/KSPModStewards/Waterfall
- https://github.com/ChrisAdderley/Waterfall/wiki/Shader-Workflow
- https://github.com/KSP-RO/RealPlume/wiki
- https://github.com/KSP-RO/RSSVE
- https://www.gamedeveloper.com/programming/rocketwerkz-ceo-predicts-frameworks-not-engines-will-be-future-of-game-development
- https://kittenspaceagency.wiki.gg/wiki/Version_2026.5.7.4397
- https://forums.ahwoo.com/forums/kitten-space-agency/guides-and-help/volumetric-exhausts-overview-and-configuration.379/
- https://kittenspaceagency.wiki.gg/wiki/Version_2026.4.5.3999
- https://en.wikipedia.org/wiki/Prandtl%E2%80%93Meyer_expansion_fan
- https://ntrs.nasa.gov/api/citations/19640013118/downloads/19640013118.pdf
- https://space.stackexchange.com/questions/8358/what-does-the-exhaust-plume-of-a-rocket-look-like-in-vacuum/8363
- https://ntrs.nasa.gov/api/citations/19700023657/downloads/19700023657.pdf
- https://github.com/Official-MoonDao/LORS/blob/main/landers/NOVA_C.MD
- https://www.nasa.gov/plume-surface-interaction/
- https://ntrs.nasa.gov/api/citations/20230018215/downloads/PSI_DevStrategy_SciTech2024_v1.pdf
- https://ralith.com/blog/planetary-terrain/
- https://doi.org/10.2312/vissym/eurovis06/091-098
- https://spaceengine.org/news/blog150803/
- https://developer.nvidia.com/blog/visualizing-depth-precision/
- https://github.com/gfx-rs/wgpu/discussions/1497
- https://github.com/LunCoSim/lunco-sim/blob/main/docs/research/lunar-surface-rendering.md
- https://data.lroc.im-ldi.com/lroc/view_rdr/NAC_DTM_REINER
- https://data.lroc.im-ldi.com/lroc/view_rdr/NAC_DTM_REINER_2M
- https://pds.lroc.im-ldi.com/data/LRO-L-LROC-5-RDR-V1.0/LROLRC_2001/DATA/SDP/NAC_DTM/REINER_2M/NAC_DTM_REINER_2M_README.TXT
- https://doi.org/10.2514/6.2010-8026


---

## 19. Can this reach the gold-standard stills? (gap review, 9 Dec 2026)

The four KSP-style stills are the 3D look: black sky, sparse stars, small Earth, spherical Moon with real crater fields and bright rays, one hard sun, PBR spacecraft. The earlier SpaceX / Crew Dragon / KSP navball stills are the HUD look.

**Verdict:** the plan has the right ingredients, and it does not yet have a way to prove the picture matches. It can reach that look on the RTX 3060 and RTX 5080 if look-development is an early gate. It will fall short if Phase 3 stays a feature checklist with no reference comparison.

### Where it can fall short

1. **No reference-matched shots.** Nothing in the phases says "render these four camera setups and compare." Techniques can all be present and the frame can still look flat, gray, or toy-like.
2. **Scale of the data.** The 2 m and 5 m NAC DTMs cover a Reiner Gamma patch, not the whole disk. A full-disk orbital still uses SLDEM2015 (~59 m) and WAC (~100 m). That can still look right from far away if the albedo has the ray systems and the sun is low enough to shadow crater rims. It will look soft if we stretch the coarse global maps into a close shot, or if photometric normalization has flattened the albedo.
3. **Terrain self-shadow.** The stills get a lot of their depth from crater-rim shadows. Cascaded shadow maps are listed for the spacecraft, but terrain self-shadowing from the heightfield is not called out as required.
4. **The supplied Nova-C model has not been rendered.** We inspected atlases and node names. We have not seen a beauty frame of the lander. ORM maps are bad; metallic and roughness look usable. Fragmented mesh (thousands of index-islands) may hide seams. Until a lit render exists, model quality versus the stills is unknown.
5. **Surface Laptop 7.** Low tier keeps the same albedo, DEM path, and photometric law, but fewer clipmap levels and cheaper shadows. It can stay attractive. It should not be held to the RTX 5080 still.
6. **HUD.** Liquid glass is a custom wgpu blur pass. egui will not produce the SpaceX glass by itself. If the HUD is left to default egui styling, it will look like a generic tool, which the user rejected.
7. **Plume is not in those four stills.** The plume bar is separate: vacuum, Prandtl–Meyer, faint methalox, visible faint cold-gas RCS jets per the handoff.

### Improvements to add

- **Look-dev gate before the full cockpit.** One scene: supplied Nova-C, ground node removed, NASA Moon, black sky, stars, Earth if in frame. Four locked cameras matching the stills: limb with Earth, top-down orbital, close underside, full disk. Review on the RTX 3060.
- **Required terrain self-shadow** on Medium and High, from the heightfield, integrated into lighting.
- **Exposure lock:** black stays black; crater rims and rays stay visible. No lifted gray sky, no heavy bloom.
- **Data by camera distance:** NAC 2 m near touchdown, NAC 5 m approach, SLDEM + WAC for regional and full-disk. Do not use the close DTM as the global Moon.
- **HUD look-dev** as its own check: bottom glass bar only on the flight camera, Crew Dragon panel on demand, KSP navball for controls.
- **Tier promise:** RTX 3060 is the machine that must match the stills. RTX 5080 adds density. Surface Laptop 7 keeps the same materials and lighting model, with less terrain detail.


---

## 20. Lunar surface texture source (user correction, 9 Dec 2026)

The lunar surface textures do **not** come from the Nova-C zip. Discard the zip's lunar ground entirely:
- node `Moon_Moon_0`
- `Moon_Surface_*` textures
- `Ground_opacity.jpg`

Keep the lander meshes and the lander maps (`M-1_A_*`, `M-1_B_*`), using the separate metallic and roughness maps, not the broken ORM maps.

Lunar surface source, user's words: **NASA, or RSSVE already-processed presets.**

- NASA: SLDEM2015 / LOLA elevation, LROC WAC albedo, LROC NAC 2 m and 5 m DTMs and orthophotos at Reiner Gamma.
- Processed preset: the user named RSSVE. The Moon color and height maps used with RSS are published in [RSS-Textures](https://github.com/KSP-RO/RSS-Textures) (Moon color fixes and 16-bit Moon heightmaps; packs from 2k to 16k). [RSSVE](https://github.com/KSP-RO/RSSVE) is the visual-enhancement layer on top of RSS (clouds, scattering), and its cloud cubemaps are All Rights Reserved. For an airless Moon, use the RSS-Textures Moon color/height presets if we take the processed-preset route, not RSSVE cloud cubemaps.
- Private use only, not redistributed. RSS-Textures is CC-BY-NC-SA.

---

## 21. Lighting, shading, and plume refinement (13 Dec 2026)

Requested before any further implementation. Scope is lighting, shading, and the plume only. Surface texture and LOD stay where they were left, except where the current shading is what makes the ground read as flat gray.

### 21.1 Reference set

Gold standard is every 3D photo supplied, not the HLS still alone.

| Photo | What it sets for lighting, shading, plume |
|-------|-------------------------------------------|
| Orbital cratered Moon with Nova-C | One sun. Spacecraft reads as metal, foil, and panels. Lit side bright, shadow side dark. Black sky. |
| Limb with Earth crescent | Terminator and crater relief from directional light. Foil catches the sun. Dark side of the craft is nearly black. |
| Full disk, stars, small Earth | Sunlit disk is a neutral gray with visible contrast, not a muddy mid-gray. |
| Close underside | Silver panels with specular highlights and dark seams. Thin legs. Regolith shaded by the same sun. Warm panel lights are vehicle lights, not the engine. |
| Boulder close-up | Hard, nearly black shadows behind rocks. Sunlit faces bright. High contrast, black sky. |
| Starship HLS, methalox | Hull white on the sun side, skirt dark. Engine bells glow bright white. No visible plume. Crater shadows are hard and dark. |
| Capsule with orange plume | Spacecraft lighting only: hard specular metal, black shadow side, one sun. The orange exhaust is not the methalox plume. Later correction wins: plume barely visible, engine glowing. |

HUD photos (webcast, Crew Dragon, navball) stay Phase 4.

### 21.2 What the renderer does now

Checked in the working tree on 13 Dec 2026. Not a new render.

- Lander uses `lighting_mode` 2: `albedo * (ambient + N·L)`. Base color only. Metallic, roughness, and OpenGL normal maps are on disk and are not loaded.
- NAC orthophoto uses `lighting_mode` 1: `albedo * exposure`. The sun is ignored, so that surface cannot form new hard shadows.
- Underlay uses a Lommel–Seeliger term, mode 0.
- No shadow maps. Shadow cascade counts in settings are placeholders.
- No tonemap. Color is multiplied by exposure and written to an sRGB target.
- Local plume: nested cones, Prandtl–Meyer half-angle about 64.7° from assumed Mach 4 and γ 1.4, drawn over 12 m, then alpha multiplied by 0.06. The fan is still visible in the 21:29 pad frame.
- Engine-glow mode 4 is unreachable. The shader tests `mode > 2.5` before `mode > 3.5`, so the glow quads are shaded as plume. The 21:29 crop shows the fan and no bell glow.
- GitHub `main` is still `1c21549`. The plume rebuild is uncommitted.

### 21.3 Lighting

1. One directional sun for terrain, lander, and shadows. Look-dev cameras may frame it, but they do not each invent a different light.
2. Linear HDR scene color, then one restrained filmic tonemap. Exposure lock: sky stays black, sunlit regolith keeps contrast, highlights on metal and the bell can go bright without lifting the shadows to gray.
3. Shadows are part of the lighting, not a dark overlay.
   - Medium and High: shadow maps. Terrain self-shadow, lander self-shadow, lander shadow on the ground.
   - Low: one cheaper shadow, same sun and same contrast target. No blob that ignores the sun direction.
4. Ambient stays very low. Shadow sides of rock, crater walls, and the lander go dark, as in the boulder and HLS stills. Do not fill them with a gray ambient.
5. The prelit NAC path stays only where the orthophoto illumination already matches the scene sun. Where it does not, relight from DEM normals with the lunar photometric law so close ground can have hard shadows. Do not treat baked photo shading as the lighting model.

### 21.4 Shading

1. Spacecraft: PBR, as §14 already requires. Load base color, metallic, roughness, and the OpenGL normal maps. Do not use the broken ORM maps. Metal and foil get a sun specular. Rough panels stay diffuse. This is the difference between the current dark Lambert lander and the stills.
2. Regolith: keep the lunar photometric law (Lommel–Seeliger / lunar-Lambert, low ambient). Do not switch terrain to spacecraft PBR.
3. Color: neutral lunar gray with the contrast of the stills. Not a blue-gray wash, and not a lifted gray plain.
4. Out of this pass: new surface textures, boulder meshes, whole-Moon LOD, procedural close-up detail. Those stay later unless a lighting check shows the remaining flatness is only shading.

### 21.5 Plume and engine

1. Methalox in vacuum, matching the HLS still: the plume is technically not very visible. No orange Waterfall flame, no wide gray fan, no smoke, no Mach diamonds.
2. Separate shape from visibility. Prandtl–Meyer still sets the expansion bound. It does not set how opaque the gas is. The visible part, if any, is a short faint core at the nozzle, not a 12 m cone to the ground.
3. The engine bell glows while thrusting: bright, near-white, inside the nozzle, scaled by throttle, off at zero throttle. Glow is emission on the bell, not a sprite that reads as exhaust. If the bell is not a separate mesh, place the emission on the nozzle surface rather than on crossed quads hanging below the legs.
4. Fix the mode test so glow is not classified as plume, before judging the glow.
5. Tiers stay as planned: Low nested mesh, Medium/High one raymarched volume. Both must meet the same visibility target. A volumetric path that draws a visible fan fails the same way.
6. Faint cold-gas RCS jets stay required by the handoff, and only when a jet is firing. They are not part of the main-engine look.
7. Waterfall remains the nested-cone method on Low, not the orange color. Do not vendor Waterfall assets.
8. Nozzle Mach, γ, and the 12 m length remain assumptions until a VR900 value is sourced.

### 21.6 Order, after this plan is accepted

1. HDR tonemap and exposure lock, one sun.
2. Spacecraft PBR from the existing maps.
3. Shadows, and stop using prelit NAC as if it were the lighting.
4. Plume visibility down, bell glow on, mode-4 branch reachable.
5. Compare pad, close, mid-alt, and orbital frames against the photos above. Do not commit a frame that still shows a visible fan, a dark Lambert lander, or gray filled shadows.

### 21.7 Verification

- Same four look-dev views, plus the pad view aimed so the bell is readable.
- Pass only if: sky black; shadow sides dark; lander shows metal and panel contrast; bell glows while thrusting; main plume is not a visible cone.
- Software renders on this computer are not an RTX 3060 check. No FPS is claimed. Frame rate must stay reasonable on the target machines, and that is checked on those machines later.
- Do not start Phase 4 from this pass.

---

## 22. Discussed standards after the original plan (recorded 13 Dec 2026)

These are decisions from the implementation discussion that the earlier sections do not fully record. Later corrections win over earlier ones. Before building or judging any feature, read this section and §21.

### 22.1 Terrain

- The real terrain must be 3D. A flat plain was understandable only during development.
- The whole Moon must be 3D, not only the Reiner Gamma region.
- Lunar surface textures do not come from the Nova-C zip. Source is NASA, or RSSVE already-processed presets (RSS-Textures Moon color/height). See §20.
- LDEM_64 may stay in the repo. GitHub rejects a single file over 100 MB, so it is split into chunks and uploaded batch by batch.
- Surrounding tiles should be somewhat more detailed, and with a reason, at a given altitude: to save performance and to avoid a visible quality jump.
- LOD should eventually cover the whole lunar surface, not only Reiner Gamma. Deferred until the Reiner Gamma site works.
- At close-up LOD, texture the surface the way KSA and KSP do, using standard game-development practice. Deferred at first, then pulled back by the gray-splat note below. The later checkpoint deferred extensive surface polish again, except where lighting and shading are the cause.
- At any range (orbital, mid-altitude, near-field, surface) the surface must look reasonably accurate and detailed, not a blob of gray.
- Procedural generation in the style of KSA and KSP RSS / RSS-Textures / RSSVE is a later option for surrounding low-resolution areas. Not current work.
- On 13 Dec 2026 the current close and mid-altitude surface look was accepted as a checkpoint. More extensive surface polish is later. That checkpoint does not accept the lighting, shading, or plume.

### 22.2 Performance

- Frame rates must remain reasonable and within spec.
- Do not invent FPS numbers. This development computer has no discrete GPU. Software renders are not an RTX 3060, RTX 5080, or Surface Laptop 7 check.
- Physics stays 200 Hz and independent of graphics tier.

### 22.3 Plume, in order of correction

1. PLAN.md original: vacuum plume, Prandtl–Meyer expansion, methalox wide/faint/translucent with a small brighter core, no Mach diamonds, no smoke. Low = nested translucent mesh cones driven by throttle. Medium/High = one raymarched volumetric plume. Faint cold-gas RCS jets visible when firing.
2. KSP Waterfall was named as a benchmark, with an orange capsule plume still. Waterfall remains the nested-cone method only.
3. Later correction wins: the plume should be technically not very visible, and the engine should be glowing. The HLS still is methalox. Do not paint an orange Waterfall exhaust. Do not vendor Waterfall assets.
4. The committed plume at `1c21549` was one translucent cone and did not match PLAN.md. The later local nested-cone rebuild is a wide gray fan and also does not match the methalox target. Neither is the accepted look.

### 22.4 Gold standard for color, lighting, and texture

The gold standard is the photos provided throughout, not the HLS still alone:

- Four KSP-style 3D stills: orbital cratered Moon with rays and a lit Nova-C; limb with Earth crescent and foil lander; full disk with stars and small Earth; close underside with metal panels, legs, and regolith.
- Close-up boulder surface: hard shadows, bright sunlit faces, black sky.
- Starship HLS methalox still: glowing engine bells, no visible plume, high-contrast cratered ground.

HUD references (SpaceX webcast, Crew Dragon, KSP navball) are Phase 4.

Current focus, 13 Dec 2026: lighting, shading, and the plume, to match these photos. The refined approach is §21. Implementation of that pass proceeded after acceptance ("continue work", 13 Dec 2026). See `docs/lighting-shading-plume.md` status.

### 22.5 Documentation rule

- Document all phases on GitHub as discussed and planned, and keep the future roadmap there. Done in `docs/phases.md` and `docs/future-roadmap.md`.
- The plan and the lighting/shading/plume standard live in the repo so they can be re-read before each build:
  - `docs/PLAN.md` — this plan, including §21 and §22.
  - `docs/lighting-shading-plume.md` — the lighting, shading, and plume standard.
- Reference those files each time something is built, and check the result against them before calling it a match.

### 22.6 Still out of scope until asked

- Phase 4 cockpit HUD.
- Future-roadmap extras (variable sites, multi-vehicle, post-landing ops, avionics, buses, firmware, sensors, propulsion detail, thermal/electrical, input devices).
- Whole-Moon LOD and procedural close-up surface detail, until the deferred surface work is resumed.

---

## 23. IM-3 professional renders as the lighting gold standard (13 Dec 2026)

Recorded 13 Dec 2026, 23:18 HKT. Darren attached two professional renders of the IM-3 lander and said they are the gold standard of lighting: "Really really try match this. Analyze what methods are used and how you would apply it here whilst performance is kept to reasonable limits." He then asked that this be written into the plan on GitHub, and then worked on.

Later sections override earlier ones. Where this section conflicts with an earlier lighting target, this section wins for spacecraft and surface lighting.

References, stored in the repo:

- [`docs/refs/im3_gold_front.png`](refs/im3_gold_front.png) — front three-quarter view, sun from the right, hard shadow cast to the left.
- [`docs/refs/im3_gold_side.png`](refs/im3_gold_side.png) — lower side view, sun from the left, long shadows to the right.

The earlier photo set in §14, §21, and §22 still applies. The Starship HLS still remains the methalox plume reference. The accepted plume is the one at `be5a9ac`. Do not change plume visibility, shape, or add the rejected bell emission.

These two stills replace the earlier pad-ground target of bright silver regolith. In them, sunlit ground is a mid neutral gray.

### 23.1 What the stills do

- One hard sun. The lander's shadow on the ground is sharp and nearly black. The feet have tight contact shadows. The sky is black.
- Sunlit regolith is a mid neutral gray. Grain, footprints, and small rocks stay visible. It is not silver-white, not clipped, and not a flat wash.
- White hull panels stay light gray or white, but panel lines, seams, and the NASA and Intuitive Machines logos stay readable. The shaded side of the craft is darker and still shows panel detail.
- Materials are separated. The solar panel is dark cells with a red border and small red chevron marks. It is not pale beige, and not a solid crimson fill. Gold foil tanks are crinkled metal, with bright specular highlights and dark folds. Legs are bright silver tubes with a highlight streak along their length. The engine bell is darker brushed metal.
- Reflections are specular highlights on metal and foil. They are not a mirror image of the ground.
- Neither still shows a sun disk or a glare bloom. Do not add bloom to match these two. Bloom would lift the black sky and the shadows.
- Lighting is managed so detail is preserved. Do not wash out logos, panel lines, or regolith grain to make the scene brighter.

### 23.2 How to apply it here

- Keep one directional sun and the existing shadow map. Darken cast shadows and contact shadows toward these stills. Do not lift ground shadows to gray.
- Light the ground as mid-gray regolith with contrast, using the lunar photometric law. Do not raise exposure to chase a silver ground. Pad exposure stays 2.70 and close exposure stays 2.05 unless a later check shows detail is preserved.
- Light the hull from the base-color, metallic, roughness, and OpenGL normal maps. Set the tonemap so white panels do not clip the logos. Do not expand albedo in a way that recolors the solar panel or turns the gray hull black.
- Use the existing normal maps for foil wrinkles and panel seams. Keep GGX specular for foil and legs. That is the reflection cue. Screen-space reflections and ray-traced reflections are not required to match these frames.
- Optional cheap contact darkening in creases and under the feet, only if it does not cost a reasonable frame rate.
- No path tracing. No heavy full-screen bloom.
- Terrain texture fidelity, whole-Moon LOD, and procedural close-up detail stay deferred, except where the remaining flatness is only shading.
- Do not start Phase 4 from this pass.

### 23.3 Performance

- Low, Surface Laptop 7 Adreno: one shadow map, the same sun, the same materials. No extra reflection pass.
- Medium, RTX 3060: the existing shadow map, plus a small contact-darkening pass only if it earns its cost.
- High, RTX 5080: sharper shadows. Ray tracing is not required for this match.
- Frame rate must stay reasonable and within spec. Do not invent FPS. Software renders on the development computer are not a GPU check.
- Physics stays 200 Hz and independent of graphics tier.

### 23.4 Check

Compare the pad view against these two stills for: black sky, sharp nearly black cast shadow, mid-gray ground with visible grain, readable logos and panel lines, dark solar cells with the red border and chevrons, foil and leg specular, and no washed highlights. Say plainly where a frame still misses.

---

## 24. Reference images stored in the repo (14 Dec 2026)

Recorded 14 Dec 2026. Darren asked that all the reference images be put somewhere safe, in the GitHub repo, and referenced from the docs.

The images are in [`docs/refs/`](refs/README.md). That folder index names each file and what it is for. Read it before judging a frame.

- Scene gold standard: the four KSP-style stills, the boulder close-up, and the landed Nova-C view.
- Lighting gold standard: the two IM-3 professional renders in §23.
- Plume: the HLS methalox still. The Waterfall capsule still is the nested-cone method reference only. The accepted plume remains `be5a9ac`.
- Earth from lunar vicinity: the three lunar-vicinity stills and the three Apollo photos. Earth is required. Appearance must match these. Phase, position, and orientation stay driven by simulated date and time and by the rotation of the Moon and the Earth.
- Cockpit HUD references are Phase 4 and are stored with the rest.

Look-dev frames from this project are not reference images and are not in that folder.
