# Phase 14b — Earth Environment, TLI/TEI, Aerodynamics & VFX Design Specification

## 1. Current Cislunar Codebase Audit (Baseline `8955bae`)

| Subsystem | Current Files | Verbatim Baseline Behavior | Phase 14b Gaps |
| --- | --- | --- | --- |
| **Earth Gravity & Ephemeris** | `crates/sim/src/nbody.rs`, `crates/sim/src/ephemeris.rs`, `crates/sim/src/constants.rs` | `EARTH_MU_M3_S2 = 3.986_004_418e14`; `ephemeris::EARTH_RADIUS_M = 6_371_000.0` (while `dsn.rs` uses `6_378_137.0`); Earth acts solely as a point-mass 3rd body in MCI; `LUNAR_SOI_M = 66_183_000.0`. | No WGS84 oblate ellipsoid (`f`), no Earth `J2–J4` zonal harmonics, no Earth-centered propagation mode, no dynamic `EARTH ↔ MOON` SOI handover hysteresis. |
| **Maneuver Predictor** | `crates/sim/src/maneuver.rs` | `evaluate_maneuver_node` propagates purely in MCI using Kepler two-body around the Moon (`MOON_MU_M3_S2`), classifying `LunarEscape` when `e >= 1` or `r_ap > LUNAR_SOI_M`. | No multi-body TLI (LEO → lunar B-plane / `Periapsis`) or TEI (LLO → Earth `EI = 121.9 km`, `γ_EI`, corridor classification, splashdown lat/lon). |
| **Precision & Camera / Depth** | `crates/render/src/camera.rs` | `f64` sim state → camera-relative `f32` offsets (`world_translation - eye`). Infinite-far reversed-Z (`Depth32Float`, clear `0.0`, compare `GreaterEqual`). | Planetary-scale close LEO/reentry needs altitude-adaptive `z_near` so terrain/ocean/cloud-shadow/atmosphere layers stay free of horizon Z-fighting. |
| **Earth Rendering & Post-HDR** | `crates/render/src/earth.rs`, `crates/render/src/earth.wgsl`, `crates/render/src/post_hdr.rs` | Phase 11d analytic billboard Earth sphere impostor (`82.67 MiB` BC7/BC5/BC4 maps + `1.33 MiB` procedural cirrus `R8Unorm` = `84.0 MiB`). `PostHdrRenderer` uses `Rgba16Float`, clamped Auto-EV compute pass, 5-mip Karis bloom (`> 1.15`), and AgX tonemap. | No raymarched volumetric clouds, no flight-through cloud decks, no regional `earth_tiles.pak` terrain patches, no Earth-specific EV clamp when close to sunlit cloud tops, no reentry bow-shock plasma or volumetric explosions. |
| **DSN Ground Stations** | `crates/sim/src/systems/dsn.rs`, `crates/sim/src/systems/comms.rs` | Rotating Goldstone/Madrid/Canberra dishes tied to `lunar_sky(jd).earth_axis_{x,y,z}` with spherical `R = 6_378_137 m`, elevation mask, FSPL, atmospheric loss, and 1 dB handover hysteresis. | Does not use WGS84 ellipsoidal station altitude/normal or gate `LinkState` / `C&W` on reentry plasma RF blackout. |
| **Radiation (`TID`/`SET`/`SEL`)** | `crates/sim/src/systems/hardware/power_timing.rs`, `crates/sim/src/systems/hardware/faults.rs` | `tid_krad` integrates `rad_cfg.tid_krad_per_day * spe_flux_mult / 86_400`; `SetGlitch` and `SelLatchUp` anomalies exist and trigger `HW_SET_GLITCH` / `HW_SEL_LATCHUP`. | No dipole / McIlwain `L`-shell Van Allen inner proton (`1.2–2.5 R_E`) or outer electron (`3–7 R_E`) belt flux coupling. |
| **Contact & Terrain Collision** | `crates/sim/src/contact.rs` | 400 Hz sub-stepped Moon-only `RegolithContactParams` (spring-damper + Coulomb friction + boulder crowns). | No Earth WGS84 land terrain vs. ocean splashdown (`ρ_w = 1,025 kg/m³` buoyancy, slamming drag, Stable-I/II righting torque), no zero-alloc debris pool, no parachute snatch sub-stepping. |

## 2. Coordinate Conventions & Constants

### 2.1 Reference Frames
- **`ECI J2000`:** Earth-centered inertial (mean equator/equinox approximated from `ephemeris.rs` ICRF). `+Z` Earth north pole, `+X` vernal equinox, `+Y = Z × X`.
- **`WGS84 ECEF`:** Earth-centered, Earth-fixed rotating with sidereal rate `ω_E = 7.292_115e-5 rad/s` via `earth_orientation(jd)`.
  - Semi-major axis: `a = 6_378_137.0 m`
  - Flattening: `f = 1.0 / 298.257_223_563`
  - Semi-minor axis: `b = a * (1 - f) = 6_356_752.314_245 m`
  - First eccentricity squared: `e² = 2f - f² = 6.694_379_990_14e-3`
  - Gravitational parameter: `μ_E = 3.986_004_418e14 m³/s²`
  - Zonal harmonics:
    - `J2 =  1.082_626_68e-3`
    - `J3 = -2.532_656_48e-6`
    - `J4 = -1.619_621_59e-6`
- **`MCI`:** Moon-centered inertial (`+Z` north, `+X` vernal equinox).
- **`MCMF`:** Moon-centered, Moon-fixed (`+Z` lunar north, `+X` prime meridian).
- **Render World Axes (Moon-fixed legacy parity):** `(iau_x, iau_z, iau_y)` — `+Y` up/north, `+X` lon 0°, `+Z` lon 90°E.

### 2.2 KSP/Unity Left-Handed Y-Up → glTF → Cislunar Body Conversion Chain
KSP/Unity `.mu` parts use **left-handed, Y-up** (`+X` right, `+Y` up/nose, `+Z` forward/windows). Conversion happens in two explicit steps:

1. **Unity LH Y-up → glTF RH Y-up (`model.gltf`):**
   ```text
   [x_gltf]   [ 1   0   0 ] [x_unity]
   [y_gltf] = [ 0   1   0 ] [y_unity]  × rescaleFactor (1.5646 for ROCapsules Apollo)
   [z_gltf]   [ 0   0  -1 ] [z_unity]
   ```
   - **Handedness Flip:** `det(M) = -1` (LH → RH). Every triangle winding MUST be reversed (`[i0, i1, i2] → [i0, i2, i1]`) and smooth normals transformed `(nx, ny, -nz)` then renormalized.
2. **glTF RH Y-up → Cislunar RH Z-up (`sim::craft::model_to_body_point`, `det = +1`):**
   ```text
   [x_body]   [ 1   0   0 ] [x_gltf]
   [y_body] = [ 0   0  -1 ] [y_gltf - body_origin_y_m]
   [z_body]   [ 0   1   0 ] [z_gltf]
   ```
   - Unity `+Z` (windows) maps to glTF `-Z` → Cislunar `+Y_body`, so `DescentModeCoM = (0, 0, +0.196)` maps cleanly to `y_body = +0.196 m`!
   - Outward face normals are verified via dot-product sign check against radial vector from mesh centroid.
- **Texture Conversion (`.dds`):** Vertical V-flip (`v' = 1 - v` on pixel rows) when decoding DDS → PNG; KSP normal maps (`DXT5nm`) store `X = A`, `Y = G` — reconstruct `Z = sqrt(max(1 - X² - Y², 0))` and encode standard OpenGL tangent-space RGB `(X, Y, Z)` (checking per-file whether `_NRM.dds` is `DXT5nm` vs RGB tangent normal).
- **Scale Verification:** Outer aft heatshield diameter MUST measure `3.912 m ± 0.05 m` (NOT stock KSP `2.50 m`).

## 3. SOI Handover Hysteresis & N-Body Switching

- Laplace SOI radius: `r_SOI = 66,183 km` (`LUNAR_SOI_M = 66_183_000.0`).
- Hysteresis band (`±2,250 km` around `r_SOI`) prevents rapid oscillation during grazing trajectories:
  - **`EARTH → MOON` switch:** when `primary == EARTH` and `|r_sc - r_moon| < 64_000_000.0 m`.
  - **`MOON → EARTH` switch:** when `primary == MOON` and `|r_sc - r_moon| > 68_500_000.0 m`.
- On switch, position & velocity transform in `f64` using the instantaneous ephemeris Moon state `(r_moon_eci, v_moon_eci)` (finite-difference or analytical derivative), ensuring continuity `< 1e-6 m` and `< 1e-6 m/s`.
- Legacy `llo` / `nova_c` lunar-descent paths stay strictly unaffected (`primary == MOON`, no Earth-env passes activated).

## 4. `earth_tiles.pak` Schema (Reusing `NVPK` v1)

Reuses `crates/render/src/pak.rs` (`NVPK` magic, v1 header, sorted 28-byte index table, `zstd` compressed payloads):
- **Global Earth pyramid** (optional override / supplement to `assets/earth/*.bc*`):
  - `TileKind::HeightR16` (`264×264` R16Unorm, `DeltaR16Planar2DZstd`): WGS84-referenced elevation/bathymetry (`[-11_000 m, +9_000 m]` linear quantization, `0.305 m` step).
  - `TileKind::AlbedoBc1` (`256×256` BC1/sRGB): regional imagery overlay.
- **3 Regional High-Res Terrain Patches** (`HEIGHT_TILE_DIM = 264`, face/patch IDs reserved in key `(level, face, ti, tj)`):
  1. `ksc_lc39a` (`28.608° N, -80.604° E`) — Cape Canaveral coastal pad flatland (`~0–15 m`).
  2. `pacific_splashdown` (`13.3° N, -169.1° E`, Apollo 11–style corridor) — ocean patch (`h ≤ 0 m`, bathymetry depth).
  3. `rugged_mountain` (`39.6° N, -106.0° E`, Colorado Rockies) — steep continental terrain for land collision/slope breakup verification.
- **Offline Fallback:** When `earth_tiles.pak` is absent in `--offline` tests, a deterministic analytic WGS84 + continent/mountain/ocean elevation function supplies `h(lat, lon)` with `0` allocations.

## 5. Planetary Depth-Precision & Layer Composition Strategy

- All Earth proximity passes use **camera-relative `f32` positions** (`f64` subtracted on CPU before upload) and **infinite-far reversed-Z** (`Depth32Float`, clear `0.0`, compare `GreaterEqual`).
- **Altitude-adaptive `z_near`:**
  - `alt > 50,000 m` (orbital): `z_near = 10.0 m` (preserves precision across Earth disk + foreground spacecraft).
  - `500 m < alt ≤ 50,000 m` (entry / descent): `z_near = 0.5 m`.
  - `alt ≤ 500 m` (pad / chute / splashdown): `z_near = 0.1 m`.
- **Anti-Z-fighting pass order (no coplanar geometry):**
  1. Earth solid terrain mesh (or analytic billboard when far in lunar sky).
  2. Ocean surface (`h = 0 m` WGS84 ellipsoid) drawn with depth-aware shoreline fade (`depth_diff`) and no coplanar overlap against land tiles (`h > 0 m` strictly elevated above sea level; shallow bathymetry below `0 m`).
  3. **Cloud shadows** evaluated directly inside the Earth surface/ocean shader (projection onto surface point along `L_sun` — zero shadow-decal geometry, zero Z-fighting).
  4. **Rayleigh + Mie atmosphere** outer shell / aerial-perspective composite (depth-bounded by scene depth buffer `t_max`, no depth writes).
  5. **Volumetric clouds** raymarched between `h_base` and `h_top` shells, terminated against scene depth buffer so terrain mountains occlude clouds cleanly and spacecraft fly *through* cloud decks seamlessly.
  6. **Reentry bow-shock plasma & volumetric explosions** rendered with soft depth-fade against scene depth buffer (`0` depth write).

## 6. Earth vs. Moon Exposure Calibration & `llo` Parity Gate

- **Strict `llo` Parity Gate:** When Earth is in distant lunar-sky mode (or `env -u NOVA_TILES_PAK` `llo` benchmark), ALL Phase 14b Earth-proximity passes, volumetric cloud RTs, Earth auto-EV adjustments, aero plasma, and volumetric explosion passes are **strictly skipped** (zero shader/uniform/blend changes to existing `llo` path → `0 / 921,600`, `max_abs = 0`).
- **Earth-Proximity Exposure Curve:** Sunlit cumulus cloud tops (`albedo ~0.82–0.90`) saturate under lunar-regolith-tuned exposure (`albedo ~0.12`). When `earth_proximity_active` (camera altitude `< 20,000 km` over Earth), Auto-EV applies a `+2.8 EV` daylight ceiling shift (`EV_bias = -2.8` relative to Moon) targeting mid-grey `0.18` on sunlit ocean/land and keeping cloud tops at `~0.85–1.35` linear HDR under AgX (detailed highlights, zero flat-white clipping).

## 7. Volumetric Cloud RT & Reprojection Budget

Clean-room WGSL implementation inspired by `blackrack` v3 architecture (zero upstream code/textures):
- **3D Noise Volumes (generated once on init, compute/CPU deterministic):**
  - Base shape: `128³` `Rgba8Unorm` (Perlin–Worley `R`, multi-octave Worley `G/B/A`) = `8.0 MiB`
  - Detail erosion: `32³` `Rgba8Unorm` (high-freq Worley + curl-warp) = `0.125 MiB`
- **Global 2D Animated Weather Map:** `1024×512` `Rgba8Unorm` (coverage, cloud-type/deck selector, anvil/height, cirrus mask) = `2.0 MiB` (advected by wind/time uniform).
- **Multi-deck altitudes:**
  - Low cumulus/stratocumulus: `1.5–4.5 km`
  - Mid altocumulus/fronts: `5.5–8.5 km`
  - High wispy cirrus: `10.0–13.5 km`
- **Raymarch Target & Temporal Reprojection:**
  - **Half-res (`960×540`)** `Rgba16Float` ping-pong (`2 × 4.15 MiB = 8.3 MiB`) + velocity/depth history (`4.15 MiB`) — or **quarter-res (`480×270`)** fallback on lower tiers (`2.1 MiB`).
  - Bilateral depth-aware upsample onto full `1920×1080` HDR scene target.
  - Beer–Lambert transmittance, dual-lobe Henyey–Greenstein phase (`g1 = +0.62`, `g2 = -0.22`), powder term (`1 - exp(-2τ)`), twilight reddening from Rayleigh transmittance, projected surface cloud shadows, and camera-inside-deck smooth transition.
- **Target frame cost:** `<= 6–9 ms` on RTX 3060 `1920×1080` (total frame `>= 35 FPS` / `p95 <= 28.5 ms`).

## 8. `aero_lut` Format & Runtime Fallback (`crates/sim/src/aero.rs`)

- **Offline Precompute (`inspect_craft --craft <id> --bake-aero`):**
  - Voxelizes `model.gltf` into a `48³` (up to `64³`) occupancy grid per discrete articulated config state (`clean`, `apex_off`, `hs_bare`, `legs_deployed`).
  - Computes multi-axis area distribution `A(x)` for Sears–Haack transonic wave drag (`M ∈ [0.8, 1.2]`), Reynolds-dependent laminar/turbulent skin friction, base drag, slender-body `C_N`/`C_m`, Modified Newtonian hypersonic (`M > 5`) impact pressure (`C_p = C_p,max sin²θ`, Rayleigh Pitot `C_p,max`), and Schaaf–Chambre rarefied free-molecular (`Kn > 10`) bridged across `0.01 < Kn < 10`.
- **Serialized Binary/TOML Table (`crafts/<id>/aero_lut.toml` or `.aero`):**
  - Fixed grid axes:
    - `M`: 18 breakpoints (`[0.0, 0.3, 0.6, 0.8, 0.9, 1.0, 1.05, 1.15, 1.3, 1.6, 2.2, 3.0, 4.5, 6.0, 9.0, 14.0, 22.0, 35.0]`)
    - `α`: 19 breakpoints (`-90°..+90°`, dense near `0°` and `±20–30°`)
    - `β`: 5 breakpoints (`0°, 5°, 15°, 30°, 45°`, symmetric yaw)
  - Per cell: `[C_D, C_L, C_Y, C_l, C_m, C_n]` (`f32`), plus scalar `S_ref`, `c_ref`, `r_cp[3]`, `R_n` (effective nose radius), and 16-bin windward heating exposure weights for Firefly-style plasma alignment.
  - Runtime hot-path: **zero-alloc trilinear lookup** (`< 2 µs` at `200 Hz`).
- **On-the-Spot Runtime Fallback:** When `aero_lut` is absent (or on detached debris fragments), computes analytical bluff-body / primitive drag, lift, pitching torque, and Sutton–Graves heating directly from `collider.toml` primitives / bounding box.

## 9. Fixed-Capacity Zero-Alloc Debris Pool

- `pub const MAX_DEBRIS: usize = 64;` (fixed SoA arrays inside `sim`, zero heap allocation during flight/breakup).
- Each slot stores: active flag, body/tag ID, `pos_m[3]`, `vel_mps[3]`, `quat[4]`, `omega[3]`, `mass_kg`, `radius_m`, `area_m2`, `cd`, `heat_k`, `ablation`, `lifetime_s`, `is_hot_ember`.
- Feeds runtime aero drag, aerothermal heating, WGS84 terrain/ocean collision, and instanced GPU rendering (breakup fragments, jettisoned apex cover, optional SM).

## 10. Earth Stack VRAM Budget (`<= 1,024 MiB` Hard Cap)

| Component | Format / Dimensions | VRAM (MiB) |
| --- | --- | ---: |
| Global Earth maps (`assets/earth/`) | `albedo_8k.bc7` (42.67) + `clouds_8k.bc4` (21.33) + `land_normal_4k.bc5` (10.67) + `land_water_mask_4k.bc4` (5.33) + `nightlights_2k.bc4` (1.33) + `cirrus_1024` `R8` (1.33) | **82.67** (maps) + **1.33** (cirrus) = **84.00** |
| Regional `earth_tiles.pak` LRU cache | 3 regional patches + global pyramid tiles (capped LRU) | **≤ 128.00** |
| Volumetric cloud 3D noise + weather | `128³` base `Rgba8` (8.00) + `32³` detail `Rgba8` (0.13) + `1024×512` weather `Rgba8` (2.00) | **10.13** |
| Volumetric cloud temporal RTs | 2× half-res `960×540` `Rgba16Float` (8.30) + depth/history `R32Float` (2.07) + upsample temp (4.15) | **14.52** |
| Reentry plasma & wake VFX | Conformal bow-shock mesh + wake ribbon + 2,048 instanced sparks pool | **≤ 16.00** |
| Volumetric explosion VFX pool | 64× blast buffers + 3D noise slice + soot/shock/ember instanced buffers | **≤ 16.00** |
| **Total Earth Environment Stack** | | **~268.65 MiB** (**≪ 1,024 MiB** cap; **~755 MiB** headroom) |

## 11. Runtime Tick Wiring & Physics Reconciliation (Slice 14b.1a)

- **Main Tick Loop (`crates/sim/src/pdi_sim.rs`):** `PdiDescentSim` carries an opt-in
  `pub earth_proximity: Option<EarthProximitySimState>` (default `None`, keeping all lunar PDI/descent
  benchmarks 100% bit-exact). When `Some(ep)` with `ep.active == true`, `PdiDescentSim::step_200hz()`
  dispatches directly into `step_earth_proximity_200hz()` (`0` heap allocations, `p95 < 1.0 ms`), executing
  `earth_env.rs` (`WGS84` + `J2–J4`, `US76` + thermosphere, Earth rotation), `aero.rs` (`AeroLut` /
  collider fallback, Sutton–Graves + radiative heating, `Avcoat` ablation, `LinkState::PlasmaBlackout`),
  `entry_recovery.rs` (bank modulation, apex-cover pyroshock, `2×` drogues, `3×` mains), `DebrisPool`
  (`64` slots), Van Allen `TID`/`SET`/`SEL`, nozzle backpressure (`P_a = 0` exact in lunar vacuum), and
  `8×` sub-stepped Earth ocean/land contact.
- **12-Node Thermal Earth IR/Albedo Coupling (`crates/sim/src/systems/thermal.rs`):** Opt-in zero-alloc
  `ThermalState::apply_earth_ir_albedo_flux(alt_m, sun_cos, dt_s)` applies altitude-scaled Earth IR
  (`237 W/m² × view_factor`) and Earth albedo (`0.30 × 1,361 W/m² × view_factor × max(0, cos θ_sun)`) to
  node 0 (`OuterHullMli`) strictly during Earth-proximity ticks (never called in lunar mode).
- **Earth Solid Land vs. Lunar Regolith Contact:** `earth_env::step_earth_surface_contact` models firm
  terrestrial ground (`k_n = 2.6×10⁵ × (m / 5560) N/m`, `c_n = 4.2×10⁴`, Coulomb `μ = 0.65`, hard-floor
  anti-tunneling) distinct from soft lunar Bekker–Wong regolith sinkage (`φ = 32°–45°` in `contact.rs`).
- **`nova_c` Frontal Area Reconciliation:** `AerothermalConfig::nova_c_unshielded().tps_area_m2 = 4.20 m²`
  is the hexagonal core bus cross-section (`OD ≈ 2.31 m`) for aerothermal heating/breakup, whereas
  `crafts/nova_c/aero_lut.toml` `S_ref = 14.91 m²` (`c_ref = 4.36 m`) is the full deployed 3D glTF mesh
  envelope (including 6 deployed landing legs, solar arrays, HGA dish, and radiator wings).

