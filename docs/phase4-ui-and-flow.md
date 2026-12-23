# Phase 4 UI Shell & Navigation Flow

Documentation of the decoupled Phase 4 frontend prototype in `crates/ui` as of code commit `6e56589` (`6e56589c55ce921840d790ab5d6f6aa6cd542585`).

## 1. Current Status & Branch

- **Branch:** `feat/phase4-ui-prototype` (`main` and `.github/workflows/` remain untouched).
- **Code HEAD:** `6e56589` — wall-clock `--demo-tour` scheduling, non-blocking direct preview startup, 3D `Wide` Moon globe earthshine/limb-culling polish, `LANDING SITE` scroll height expansion, and `Failures` header/row left alignment.
- **CI Status:** GitHub Actions monthly quota is currently at its limit (resets **January 1, 2027**), so CI verification of `6e56589` is on hold. `docs/**` changes sit outside `ui-preview.yml`'s `paths:` trigger and do not consume Actions minutes.
- **Next Gate:** Grok Bot is scheduled to verify `6e56589` first before Phase 3 work resumes on `main`.

## 2. Design System & Visual Rules

The shell follows an X-Plane 12-inspired utilitarian aerospace layout:

- **Surfaces:** Translucent charcoal-slate panels (`rgba(16, 21, 28, 0.88)`), darker header chrome, `2 px` corner radius, and `1 px` hairline borders.
- **Accent:** Flat `#1E7BB8` (`ACCENT`) for active selections, primary buttons (`Launch Mission`, `Configure`, active sub-tabs), and guidance pins.
- **Typography:** Proportional UI sans for titles/descriptions paired with tabular monospace numerals for telemetry, coordinates, orbital elements, mass, and ΔV readouts.
- **Visual Restraint:** No emojis, no neon glows, no marketing badges/fluff, and no zebra striping. Both `Failures` and `LANDING SITE` use a uniform neutral background for unselected/unticked rows, highlighting only active selections or armed faults.

## 3. Screen-by-Screen Flow & Features

State machine (`crates/ui/src/lib.rs::AppState`): `BootLoading` → `MainMenu` → `MissionConfig` → `ScenarioLoading` → `InGame`.

### `BootLoading` — Splash & Startup Preloading
- Displays a 10-stage boot sequence paced across all 19 curated splash slides (`0..=18`).
- **Auto-advance:** Transitions straight to `MainMenu` after a `0.5 s` settle (`BOOT_AUTO_ADVANCE_DELAY_S = 0.5_f32`) once loading hits 100% — no Space/click prompt or `"Ready..."` pause.
- **Genuine Preloading:** `MissionConfigState::kick_off_preload()` spawns background decode threads immediately during `CislunarUiApp::new()` for the LRO WAC global mosaic (`assets/lunar/global/wac_global_16ppd_0_360.png`) and vehicle thumbnails. `poll_preload(ctx)` runs every frame with `ctx.request_repaint()` so decoded textures upload immediately upon completion and are ready on arrival at `MissionConfig`.
- While assets are still decoding past 25% boot progress, the status caption updates to `"Decoding LRO WAC lunar globe & vehicle renders..."`.

### `MainMenu` — Title Screen
- Top-left wordmark displays **only `CISLUNAR`** (no `IM-3` or landing-site subtitle).
- Primary navigation tiles include `NEW MISSION`, using a restrained Apollo LM geometric line-art icon.
- Direct-preview startup modes keep the interface unblocked on frame 1 while background preloads finish.

### `MissionConfig` — Vehicle Selection & `Configure` Sub-View
- Two-column desktop layout: slim `40 px` top bar (`< Main Menu`, centered `Mission Configuration`), `~62%` left `VEHICLE` panel, `~38%` scrollable right configuration column, and a single flat bottom-right `Launch Mission` button.
- **Vehicle Grid & Filters:** Filters by class, propulsion (`CH4/LOX`, `NTO/MMH`, `LH2/LOX`), program, and search text.
  - Cards show title, vehicle render/placeholder, chemical propulsion + live starting ΔV (`format_thousands`), and **no** `Planned` / `Active` / `IM-3` status badges.
  - Naming uses **`Apollo LM`** (without `"Descent"`).
  - **Nova-C Thumbnail:** Loads `assets/vehicles/nova-c-im3.png` with automatic fallback to `docs/refs/im3_gold_front.png` via non-blocking `AsyncTexture`. Other landers use minimal orthographic line-art placeholders when no rendered PNG is present.
  - The selected craft card anchors an explicit **`Configure`** button at the bottom-right.
- **`Configure` Sub-View:** Replaces the left vehicle grid when opened (with `< Back to List` and bottom bar containing `Mass, CG & Propellant`, `Failures`, and `Start hot (avionics & tanks armed)`). No star ratings, `"AI Aircraft"` controls, or raw file-path dumps.
  - **`Overview`:** Framed vehicle preview plus spec grid including `CLASS`, **`MANUFACTURER`**, `PROPULSION`, `DRY MASS`, `WET MASS`, `STARTING ΔV`, and `THRUST / ISP`.
  - **`Mass, CG & Propellant`:** Sliders for main propellant (`0–100%`), RCS propellant (`0–100%`), payload mass, and X/Y/Z CG offset (`DragValue`, `-1.5..=1.5 m`). Live readout recomputes propellant mass, wet mass, and Tsiolkovsky ΔV (`G0 * Isp * ln(m_wet / m_dry)`).
  - **`Failures`:** Scrollable table of 6 GNC & propulsion faults with strictly left-aligned `ARM`, `FAULT`, `TRIGGER`, and `THRESHOLD` columns (header indented `6.0 px` to match framed rows, `Layout::left_to_right(Align::Center)`):
    1. Engine Gimbal Lock (`At alt (m)`, default `2500 m`)
    2. TRN / Lidar Dropout (`At alt (m)`, default `800 m`)
    3. IMU Drift Spike (`At T+ (s)`, default `120 s`)
    4. Star Tracker Sun Blind (`At T+ (s)`, default `45 s`)
    5. RCS Jet Failed Off (`At alt (m)`, default `150 m`)
    6. Throttle Limited (`At alt (m)`, default `1200 m`)

### `LANDING SITE` & Interactive Lunar Map (`Site | Wide`)
- Scrollable site selector (`max_height = 132.0`) with search, sort (`ID` / `Name` / `Latitude`), uniform neutral unselected rows (no zebra striping), and an explicit `None (no guidance target)` option.
- Widened high-precision manual coordinate inputs (`fixed_decimals(4)`): `Lat` (`106.0 px`) and `Lon` (`108.0 px`).
- Top-right `Site | Wide` segmented toggle switches between two interactive map modes:
  - **`Site` (2D Equirectangular Crop):** `±15°` window around `(map_center_lat, map_center_lon)` using the real LRO WAC mosaic (wrapping cleanly across the `0°/360°` seam) with subtle `10°` graticule, cartographic halo labels, drag-to-pan, double-click pin drop, and right-click context menu.
  - **`Wide` (3D High-Orbital Globe):** Locked-zoom pure-CPU ray-sphere renderer (`render_3d_moon_globe`) sampling the decoded LRO WAC mosaic with directional Lambert + Lommel-Seeliger-lite solar shading and a readable **`0.22` earthshine floor** (`lit = 0.22 + 0.56 * ndl + 0.34 * ls`), drag-to-rotate, limb-culled landmark labels (`radius * 0.92`, `min_z = 0.30` for major maria and `0.42` for craters/sites), `28×22 px` reserved clearance around the active pin marker, ray-sphere double-click pin drop, and right-click context menu.
- **Right-Click Context Menu** (both modes): `Drop Pin Here`, `Center on Pin`, `Reset View`, and `Clear Pin (None)`.
- **Curated Cartographic Landmarks (`LUNAR_LANDMARKS`):** Major maria (`Oceanus Procellarum`, `Mare Imbrium`, `Mare Serenitatis`, `Mare Tranquillitatis`, `Mare Crisium`, `Mare Foecunditatis`, `Mare Nectaris`, `Mare Nubium`, `Mare Humorum`, `Mare Cognitum`), notable craters/features (`Reiner Gamma`, `Tycho`, `Copernicus`, `Kepler`, `Aristarchus`, `Clavius`, `Plato`, `Grimaldi`, `Shackleton`), and Apollo sites (`Apollo 11`, `12`, `14`, `15`, `16`, `17`).

### `START SITUATION`, `ILLUMINATION` & `EPOCH / UTC`
- **`START SITUATION`:** Phase selector including `Spawn in Orbit`, which reveals `Apolune altitude (km)` and `Perilune altitude (km)` plus a collapsible `Advanced Orbital Elements` section with full readable labels and wide `[124.0, 20.0]` `DragValue` inputs:
  - `Semi-major axis (km)`
  - `Eccentricity`
  - `Inclination (°)`
  - `Longitude of ascending node (°)`
  - `Argument of periapsis (°)`
  - `True anomaly (°)`
- **`ILLUMINATION`:** Displays lighting summary (band, elevation angle, grazing/slanted/direct descriptor), a `Manual Override` checkbox, and a live moving sun-arc diagram (`paint_sun_diagram`) that plots the sun position on a semicircular horizon arc and casts a crater-lip shadow scaled by `cot(elevation)`.
- **`EPOCH / UTC`:** Editable UTC `year-month-day hour:minute` inputs plus historical presets. Changing epoch or coordinates recomputes solar elevation (unless `Manual Override` is enabled) and updates the derived `LST HH:MM · XX% Illum` readout.

### `ScenarioLoading`
- Full-bleed modal-free backdrop (selected landing site's photo; `MissionConfig` uses `assets/splash/AS11-44-6665.jpg`).
- Monospace telemetry strip, flat `1.25 px` vector icons reflecting selected mission options, and a `3 px` bottom progress bar.
- No `< Back` or `Skip >` buttons.

## 4. Curated 19-Slide Splash Catalog (`0..=18`)

The authoritative slide list (IDs, asset paths, and captions) is defined in `crates/ui/src/mock.rs::curated_apollo_slides()`, containing 19 full-color slides indexed `0..=18`:

| Index | Photo ID | Mission | Title | Asset Path |
| ---: | --- | --- | --- | --- |
| 0 | `AS08-14-2383` | Apollo 8 · Dec 1968 | Earthrise | `assets/splash/AS08-14-2383.jpg` |
| 1 | `AS10-34-5162` | Apollo 10 · May 1969 | Color Earthrise | `assets/splash/AS10-34-5162.jpg` |
| 2 | `AS11-44-6642` | Apollo 11 · Jul 1969 | Eagle's Return | `assets/splash/AS11-44-6642.jpg` |
| 3 | `AS11-44-6551` | Apollo 11 · Jul 1969 | Lunar Limb Earthrise | `assets/splash/AS11-44-6551.jpg` |
| 4 | `AS12-51-7507` | Apollo 12 · Nov 1969 | LM Intrepid in Lunar Orbit | `assets/splash/AS12-51-7507.jpg` |
| 5 | `AS16-120-19187` | Apollo 16 · Apr 1972 | Apollo 16 Earthrise | `assets/splash/AS16-120-19187.jpg` |
| 6 | `AS10-34-5112` | Apollo 10 · May 1969 | LM Snoopy Approaching CSM | `assets/splash/AS10-34-5112.jpg` |
| 7 | `AS11-44-6665` | Apollo 11 · Jul 1969 | Full Nearside of the Moon | `assets/splash/AS11-44-6665.jpg` |
| 8 | `AS10-27-3908` | Apollo 10 · May 1969 | Central Bay & Bruce Crater | `assets/splash/AS10-27-3908.jpg` |
| 9 | `AS16-120-19242` | Apollo 16 · Apr 1972 | Bullialdus Crater | `assets/splash/AS16-120-19242.jpg` |
| 10 | `AS17-145-22257` | Apollo 17 · Dec 1972 | CSM SIM Bay Inspection | `assets/splash/AS17-145-22257.jpg` |
| 11 | `AS08-14-2384` | Apollo 8 · Dec 1968 | Earthrise (Second Frame) | `assets/splash/AS08-14-2384.jpg` |
| 12 | `AS11-44-6548` | Apollo 11 · Jul 1969 | Earthrise Above Lunar Horizon | `assets/splash/AS11-44-6548.jpg` |
| 13 | `AS15-88-11963` | Apollo 15 · Aug 1971 | CSM Endeavour SIM Bay | `assets/splash/AS15-88-11963.jpg` |
| 14 | `AS17-145-22254` | Apollo 17 · Dec 1972 | CSM America in Lunar Orbit | `assets/splash/AS17-145-22254.jpg` |
| 15 | `AS16-113-18294` | Apollo 16 · Apr 1972 | CSM Casper in Lunar Orbit | `assets/splash/AS16-113-18294.jpg` |
| 16 | `ARTEMIS-I-EARTHSET` | Artemis I · Nov 2022 | Artemis I Earthset | `assets/splash/ARTEMIS-I-EARTHSET.jpg` |
| 17 | `art002e009288` | Artemis II · Apr 2026 | Artemis II Earthset | `assets/splash/art002e009288.jpg` |
| 18 | `HAKUTO-R-M1-EARTHRISE` | Hakuto-R M1 · Apr 2023 | Hakuto-R M1 Earthrise | `assets/splash/HAKUTO-R-M1-EARTHRISE.jpg` |

- **Verified Background Asset Reference:** `assets/splash/AS11-44-6665.jpg` (used as the `MissionConfig` darkened backdrop).
- **Curation Policy:**
  - **Accepted:** Authentic, full-color orbital and cislunar photography only (e.g., Apollo Earthrise/orbital lunar views).
  - **Rejected:** Black-and-white imagery, blank/corrupted frames, and artificial composites/renders.
  - **Pending Verification:** `1797919671033.jpg` remains unverified and is not approved for the splash catalog until its provenance and authenticity are confirmed.

## 5. CLI Preview Flags & `--demo-tour`

All preview modes start immediately with non-blocking background decoding (no `preload_blocking()` stall before frame 1):

| Flag | Description |
| --- | --- |
| `--slide <i>` | Opens `BootLoading` locked on curated slide index `i` (`0..=18`). |
| `--main-menu` | Opens directly on `MainMenu`. |
| `--mission-config` | Opens directly on `MissionConfig` (vehicle grid + lunar map). |
| `--config-orbit` | Opens `MissionConfig` with `Spawn in Orbit` and `Advanced Orbital Elements` expanded. |
| `--config-customize` | Opens `MissionConfig` with `Configure` open on Nova-C (`Overview` tab). |
| `--scenario-loading` | Opens directly on `ScenarioLoading` (`t = 2.8 s`). |
| `--demo-tour` | Runs the deterministic **`104.0 s` wall-clock** scripted tour (`Instant::now()`). |

### `--demo-tour` Timeline (`DEMO_TOUR_DURATION_S = 104.0`)

`update_demo_tour` drives elapsed time `t` from `demo_tour_start: Option<Instant>` (captured on the first frame) so the tour finishes on schedule even at low FPS under software rendering (`LIBGL_ALWAYS_SOFTWARE=1`). `.github/workflows/ui-preview.yml` expects `DEMO_SECONDS: "104"`.

| Window (s) | Duration | Scene |
| --- | --- | --- |
| `0.0 – 40.5` | `40.5 s` | `BootLoading` plays all 19 slides (`0..=18`) on wall-clock schedule while preloading assets |
| `40.5 – 45.5` | `5.0 s` | Hold `MainMenu` |
| `45.5 – 51.5` | `6.0 s` | Vehicle selection grid (`Nova-C` → `Apollo LM` → `Blue Moon` → `Nova-C`) |
| `51.5 – 61.5` | `10.0 s` | `Configure` view (`Overview` → `Mass, CG & Propellant` → `Failures`) |
| `61.5 – 66.5` | `5.0 s` | Close `Configure` & cycle landing sites (`Reiner Gamma` → `Tycho Crater` → `Mare Tranquillitatis`) |
| `66.5 – 71.5` | `5.0 s` | 2D `Site` lunar map pan with cartographic labels |
| `71.5 – 77.5` | `6.0 s` | 3D orbital `Wide` Moon globe rotation |
| `77.5 – 80.5` | `3.0 s` | Visible right-click context menu demo on `Wide` globe |
| `80.5 – 83.0` | `2.5 s` | Drop custom pin at `-11.8250°, 14.5400°` in `Site` view |
| `83.0 – 89.0` | `6.0 s` | `Spawn in Orbit` + `Advanced Orbital Elements` expanded |
| `89.0 – 94.0` | `5.0 s` | Historical epoch presets updating sun elevation & `paint_sun_diagram` |
| `94.0 – 104.0` | `10.0 s` | Launch mission → `ScenarioLoading` finale |

## 6. Remaining Stubs & Future Work

- **Unwired Menu Actions:** `Load Saved State`, `Guided Tutorials`, and `Settings` currently route to `MissionConfig` as placeholders.
- **Asset Verification:** Identify/verify `1797919671033.jpg` before deciding whether to keep or discard it.
- **CI Verification:** Verify commit `6e56589` via Grok Bot while GitHub Actions quota is exhausted (resets Jan 1, 2027) before resuming Phase 3 work on `main`.
- **Phase 3 Open Items:** Tracked separately on `main` in `docs/phases.md` (untouched by this frontend branch).
