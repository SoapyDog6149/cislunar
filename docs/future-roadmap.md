# Future Roadmap (Post-Nominal)

**Status:** Record only. Do **not** implement these extensions until the current phases (Phases 0–3, `docs/PLAN.md` Steps 3–10, plant/GNC, and Windows x64 + ARM64 packaging) are complete and stable.

This document specifies the modular post-nominal extensions built on the existing `crates/sim` plant, the explicit `ActuatorCommand` / sensor-update boundary, and tier-scaled rendering. Physics remains **200 Hz bit-identical** (plus the Step 6 `400 Hz` sub-stepped contact solver); quality tiers **never** gate physics correctness. Hardware targets remain Surface Laptop 7, RTX 3060, and RTX 5080 on Windows x64 + ARM64.

---

## Superseded 13 Dec Deferred Surface Notes (Active in `docs/PLAN.md`)

On **13 Dec 2026**, the earlier Reiner Gamma NAC 2 m + `LDEM_64` + site-local surround look was accepted as a temporary checkpoint so other Phase 3 work could proceed. On **16 Dec 2026**, live toroidal cube-sphere clipmap streaming (`L0–L8` `R16` height / `L0–L7` `BC1` albedo) landed in `4217f81`, and on **19 Dec 2026**, [`docs/PLAN.md`](PLAN.md) §5 and §7 replaced those legacy deferred items with the active sequence:

- Pre-Step-3 shader polish (`BC1` Rec.709 desaturation, multi-face frustum streaming, finite clamped explicit LOD)
- Step 3 lunar photometry, EV exposure, filmic tonemap
- Step 4 `< 18 km` distance-filtered fBm micro-detail and GPU-instanced 3D rocks
- Step 5 lossless `delta-R16` + `zstd` `.pak` archives and streaming presets
- Step 6 shared `terrain_eval`, `1–50 m` crater bowls, `400 Hz` contact solver
- Step 7 clipmap geomorphing, `textureSampleGrad`, conditional lossless `R8` albedo
- Step 8 sparse `L4–L7` DEM horizon self-shadow map
- Step 9 texel-snapped 2-cascade CSM, SMAA/TAA, `be5a9ac` plume lock, dust VFX, auto-exposure starfield
- Step 10 live `100 km → touchdown` verification on RTX 3060 / 5080 / SL7

---

## Architecture Invariants (Unchanged)

- **Deterministic physics cadence:** Fixed **200 Hz** bit-identical rigid-body and GNC integration, plus the Step 6 **400 Hz** sub-stepped surface/boulder contact solver.
- **Explicit subsystem boundary:** All flight software, manual inputs, and fault handlers interact with the plant strictly through typed `ActuatorCommand` frames and sensor update structs.
- **Render-only tier scaling:** Graphics quality tiers govern shaders, streaming caps, shadow cascades, and VFX only; physics, collision heights (`terrain_eval`), and guidance behavior are invariant across tiers.
- **Modular configuration over forks:** Extend vehicles, landing sites, avionics, and payloads via declarative definition modules and tiled assets rather than one-off code forks.
- **Plume lock:** Keep the accepted **`be5a9ac`** faint vacuum methalox plume model unchanged.

---

## Operating Modes

### Sandbox Mode (Current Architecture)

Open-ended mission configuration and flight execution:

- Arbitrary selection of vehicle, landing site, epoch, orbit parameters, payload mass, and consumables.
- Direct switching between autonomous guidance and manual flight (`PilotMode::Manual`).
- Unconstrained fault injection (`At alt` / `At T+` triggers and custom thresholds).
- Immediate resets and unlimited retries with no program budget or schedule constraints.

### Campaign Mode (Planned Post-Nominal Extension)

Structured multi-mission engineering program in which the user acts as GNC, avionics, and systems engineer executing contracted missions under physical and programmatic constraints.

#### Program Structure

- **Mission Briefs:** Operational objectives, target site/orbit, payload manifest, environmental constraints (lighting window, occultation geometry), and nominal flight sequence.
- **Formal Requirements & Acceptance Gates:** Pass/fail criteria enforced automatically from logged telemetry:
  - Landing ellipse radius (downrange/crossrange 3-sigma dispersion)
  - Touchdown vertical and horizontal velocity limits and vehicle tilt/tip-over margin
  - Remaining propellant / ΔV reserve fraction at MECO
  - Thermal and electrical bus margin bounds across all mission phases
  - Telemetry continuity and command-acknowledge uptime percentages
- **Program Budgets:** Tracked allocations across cost, dry/wet mass, peak/average electrical power, total ΔV, and flight-computer compute cycles / RAM.
- **Milestone Deadlines & Review Gates:** Sequential schedule checkpoints requiring automated verification artifacts before advancing:
  - **PDR** (Preliminary Design Review) — architecture feasibility, mass/power/ΔV closure, link-budget closure
  - **CDR** (Critical Design Review) — closed-loop nominal simulation, fault-case analysis, ICD compliance
  - **FRR** (Flight Readiness Review) — deterministic Monte Carlo dispersion pass and hardware-in-the-loop emulator checks
- **Bundled Technical Manuals & ICDs:** Reference documentation packaged inside the simulator that must be consulted to configure and solve missions:
  - Memory/register maps and fixed-point scaling tables
  - Thruster and valve timing/response specifications
  - Sensor noise, bias, alignment, and latency tables
  - RF link-budget attenuation curves and antenna gain patterns
  - ECLSS process-flow and pressure-relief schematics

#### Program Communications & Optional LLM Layer (Hybrid Architecture)

- **Deterministic Core:** All mission requirements, tolerances, budgets, deadlines, ICD tables, and telemetry evaluations remain strictly structured data (`TOML` / `JSON`).
- **Optional BYO-API-Key LLM Adapter:** Strictly grounded in active mission data, ICD excerpts, and actual run telemetry to drive coworker emails, team chat threads, review-board Q&A, and debugging pushback — **never** inventing or overriding numeric specs.
- **Offline Scripted Fallback:** Full deterministic message templates operate when no API key is configured.

#### Program Lifecycle & Engineering Tooling

- **Telemetry-Grounded Review Boards & Anomaly Reports:** PDR/CDR/FRR review boards and post-run anomaly reports citing exact simulation trace events and threshold violations.
- **Engineering Change Orders (ECOs) & Mid-Program Shifts:** Formal requirement changes mid-campaign (e.g., payload mass growth, launch-window slip altering solar elevation, vendor IMU errata) forcing live engineering re-trades.
- **Procurement & Vendor Part Catalog:** Hardware selection across sensors, valves, radios, batteries, and flight computers trading cost, mass, power, noise, reliability, and lead time.
- **Post-Flight Forensics & Run Diffing:** ΔV waterfall breakdowns, phase portraits, and power/thermal margin timelines overlaid against prior runs or formal acceptance envelopes.
- **Internal Issue Tracker & Vendor Bulletins:** Diegetic issue logs tracking errata, valve/silicon bugs, and updated calibration curves evolving across the program timeline.

#### Department Ownership & Role Switching

Modular subsystem ownership lets the user choose which department(s) to own per mission or swap roles between phases or mid-program:

- **GNC & Flight Software** — guidance laws, filters, control allocation, abort modes.
- **Propulsion & Fluid Systems** — valve sequencing, tank ullage/pressurization, ignition, slosh margins.
- **Avionics & Data Buses** — CAN/RS232/GPIO wiring, timing, watchdogs, redundancy voting.
- **RF & Communications** — link budgets, antenna pointing, occultation scheduling, ranging/Doppler.
- **Power & Thermal** — battery/array sizing, bus-bar switching, heater/radiator loops.
- **ECLSS & Resource Flow** — for crewed programs: O₂/N₂/CO₂/water/coolant directed-graph routing and leak isolation.
- **Mission Control / Flight Dynamics** — trajectory/launch-window design, go/no-go polls, anomaly response.

Unselected departments execute **contract-compliant baseline modules** meeting published ICD interfaces (occasionally shipping realistic defects or errata in harder campaigns), so every department integrates cleanly across shared simulator interfaces without forcing one user to micromanage every subsystem simultaneously.

#### Additional Buildable Artifacts & Features

- **Hardware-in-the-Loop (HIL) & Unit Test Harnesses:** Automated regression scripts authored against sensor/actuator stubs prior to flight certification.
- **Abort & Contingency Logic Trees:** Powered-ascent aborts, divert-to-backup-site rules, and safe-mode transitions.
- **Ground-Station / Telemetry Dashboards & Command Macros:** Custom operator displays, alarm thresholds, and scheduled pass scripts.
- **Mission Payload & Science Operations:** Deployment sequences, pointing/power schedules, and data-downlink budgets.
- **Launch-Window & Trajectory Planning:** Transfer/phasing burn design, lighting-angle optimization, and Earth-visibility scheduling.

#### Fixed Reference Chassis & Block-Upgrade Integration

- Core landers use **locked reference airframes** (hull, landing legs, primary tank volumes, mounting bays, and thermal envelopes) rather than blank-slate airframe construction.
- Engineering work focuses on systems integration, block upgrades, and software/bus retrofits inside fixed mass, CG, power, and volume budgets (e.g., integrating heavier payloads, upgrading IMU/lidar/radios, adapting existing vehicles for polar shadowed craters or steeper sun angles, and patching vendor defects).

#### Launch-Service Contracts & Deferred Earth/LEO Expansion

- **Campaign Baseline (Launch-Service Contracts):** Earth ascent is modeled as a configurable launch provider contract (e.g., Falcon 9, Vulcan, SLS, New Glenn) supplying delivered mass-to-TLI, fairing envelope, injection dispersion error, launch window, cost, and delay schedule — preserving lunar mission continuity without requiring an atmospheric rocket simulator upfront.
- **Deferred Late-Stage Expansion (Full Cislunar Mission Profile):**
  - *Stage A — Vacuum Earth–Moon Transfer & TLI:* Reuses the vacuum 6-DOF solver with Earth–Moon 3-body/patched-conic propagation, `J2` oblateness, launch-window phasing, and TLI/LOI burns.
  - *Stage B — Atmospheric Earth Ascent & Launch Sites:* Separate physical regime covering atmosphere/Mach-dependent drag and lift, `max-Q`, wind shear, aeroheating, sea-level-to-vacuum `Isp` curves, multi-stage separation, rotating-Earth launch azimuths, and launch-site terrain/weather. Explicitly deferred until the core lunar simulator is complete.

#### Additional Capabilities & Interfaces

- **Orbital Relay Networks:** Orbiter/relay satellites maintaining communications during far-side and South Pole Earth-occultation windows.
- **Black-Box Flight Recorders & Exportable Telemetry:** Deterministic CSV/JSON flight logs for external plotting, cross-revision diffing, frame-by-frame replay, and review submissions.
- **Historical Mission Reconstructions:** Preset scenarios (e.g., Apollo 11/12/15/17, IM-1 Odysseus, SLIM, Hakuto-R M1) using real terrain, lighting geometry, and recorded anomaly replays.
- **External GNC / Research Bridge:** Headless socket/gRPC API allowing external Python, C++, or MATLAB controllers to drive the 200 Hz plant for custom algorithm testing or Monte Carlo research.
- **Multi-Seat Mission Control (Stretch):** Networked co-op consoles separating flight control from Flight Dynamics, Propulsion, or ECLSS stations.

#### Workstation Environment, In-Game Computer & Program Clock

- **First-Person Engineering Workstation:** Diegetic office desk and monitor environment hosting an in-game computer with unified apps: GNC/flight-software editor, bus/RF/ECLSS schematic tools, ICD/manual viewer, telemetry and forensics plotter, program email/chat client, internal issue tracker, and simulator launch bay.
- **In-Game Program Clock & Work Scheduling:** Calendar-driven milestones, review-gate deadlines (PDR/CDR/FRR), vendor procurement lead times, hardware delivery dates, DSN pass windows, and launch-window countdowns. Time advances deterministically by discrete work blocks, test runs, and mission events rather than idle real-time waiting.

#### Campaign Narrative & Multi-Hour Arc

Grounded, realistic aerospace program progression driven by engineering constraints, management trade-offs, vendor errata, and mission anomalies:

- **Act 1 — Qualification & First Cargo Landing:** Learn the fixed reference chassis and ICDs, close the GNC loop and HIL regression suite, adapt to a launch-slip ECO, and execute the first robotic landing.
- **Act 2 — Polar Extension & Off-Nominal Recovery:** Retrofit the chassis for a heavier payload and orbital relay link, target a South Pole shadowed crater with Earth occultation, isolate vendor sensor errata, and recover from mid-flight faults.
- **Act 3 — Crewed & Multi-Vehicle Program:** Orchestrate dual-vehicle (e.g., LM + CM) sequencing, cross-department handoffs, constrained guidance computers, and ECLSS/power/thermal loops through formal PDR/CDR/FRR boards to final flight qualification.

#### Long-Form Scope, Learning Progression & Core Loop

- **Target Scope:** Designed as a rigorous, long-form **50–100+ hour** engineering program serving as both a simulation campaign and a hands-on curriculum in flight-grade GNC algorithms and spacecraft systems engineering, with open-ended replay through margin optimization, department switching, historical reconstructions, and Sandbox Mode.
- **Four Progressive Mastery Tracks** (integrated across the 3-act program arc):
  1. *Classical Dynamics & Control:* Coordinate frames, quaternions, 6-DOF rigid-body dynamics, PID/LQR attitude control, RCS torque allocation, pulse modulation, and ΔV budgeting.
  2. *Estimation & Optimal Guidance:* MEKF tuning (IMU, star tracker, lidar), ZEM/ZEV and convex/PVG powered-descent optimization, optical TRN, and Monte Carlo dispersion sweeps.
  3. *Avionics, RF & Systems Engineering:* CAN/RS232/GPIO bus timing and CRC handling, power/thermal margin accounting, RF link budgets, structured FDIR and abort trees, requirements traceability, and formal PDR/CDR/FRR review gates.
  4. *Crewed & Multi-Vehicle Operations:* Dual-vehicle rendezvous/docking (e.g., LM + CM), constrained fixed-point guidance computers, directed-graph ECLSS/resource flow, and historical anomaly forensics.
- **Core Iteration Loop & Replayability:** Fast feedback cycle (*fail or miss gate → inspect telemetry trace & ICDs → adjust algorithm/hardware/routing → verify in HIL test harness → re-fly*), paired with optimization targets (minimum ΔV, smallest landing ellipse, lowest program cost, zero-fault certification) and randomized ECOs and vendor errata.

---

## Tiered Campaign Rollout

Scoped sequentially so core simulation determinism and rendering stability remain intact at each stage.

### Tier 1 — GNC & Flight Software

- Deterministic, sandboxed flight-software execution harness (restricted bytecode/DSL or embedded C/Python module runner) invoked on the fixed simulation tick boundary.
- Hard budgets on instruction cycles per tick, stack/heap RAM, and DMA/buffer sizes; overrun faults trigger deterministic watchdog resets or safe-mode fallbacks.
- Consumes real IMU, star-tracker, lidar, radar, and clock telemetry frames and outputs typed `ActuatorCommand` frames.
- Mission assignments cover powered-descent guidance tuning, terminal divert and hazard avoidance, sensor-fusion calibration (bias/scale-factor estimation), and off-nominal fault recovery.

### Tier 2 — Electronics, Data Buses & RF Engineering

- **Avionics & Bus Wiring:** Schematic-level interconnect across **CAN**, **RS232**, and discrete **GPIO** lines with configurable baud rates, arbitration/priority IDs, bus utilization/saturation modeling, packet framing, CRC generation/validation, propagation latency, dropped-frame error handling, and hardware watchdog resets.
- **Power Distribution:** Bus-bar routing, DC-DC conversion efficiency, fusing/current limiting, breaker trip curves, and load-shedding switch logic.
- **RF Engineering:** End-to-end uplink and downlink link budgets modeling carrier frequency, modulation/coding mode, transmitter power, antenna gain patterns, pointing loss, free-space path loss, system noise temperature, lunar horizon occultation, DSN/relay station handoff windows, ranging and Doppler measurement noise, command round-trip latency, and scheduled/unscheduled blackout periods.

### Tier 3 — Crewed & Multi-Vehicle Programs (Apollo-Class LM + CM)

- **Multi-Vehicle Orchestration:** Concurrent propagation and control of separate vehicles (e.g., Lunar Module ascent/descent stages + Command Module) covering separation/staging, transfer/phasing orbits, rendezvous targeting, proximity operations, and docking contact/capture mechanics.
- **Constrained Guidance Computer Architectures:** Optional emulation of historically constrained flight computers enforcing finite word length, fixed-point arithmetic overflow/saturation, banked/paged memory limits, priority-scheduled executive tasks, hardware interrupts, and restart/recovery behavior.
- **ECLSS & Spacecraft Resource Flow Graph:** Directed flow-graph solver updating pressures, temperatures, molar flows, and stored reserves per simulation step:
  - O₂/N₂ cabin pressure regulation loops and emergency repressurization
  - CO₂ scrubbing canisters/beds and saturation depletion
  - Potable water, condensate, and waste-water routing
  - Internal/external thermal coolant loops and radiator rejection
  - Battery and fuel-cell load sharing, bus-bar switching, and fault isolation
  - Leak propagation and manual/automated valve isolation

### Tier 4 — Parametric Mechanical & Bay Layout (Exploratory Stretch)

Explicitly scoped as a late-stage optional subsystem — **not** a general-purpose CAD kernel:

- Constrained internal equipment bay and external panel packaging with discrete mounting volumes, clearance rules, and thermal isolation boundaries.
- Harness and plumbing routing across bay bulkheads using simplified point-to-point/Manhattan paths.
- Automatic recomputation of total vehicle mass, center of gravity (CG), 3×3 inertia tensor, external pressure/view-factor proxies, and radiator visibility directly from placed hardware modules.

---

## Post-Nominal Subsystem Specifications

### Vehicles & Sites

- **Modular Vehicle Definition Schema:** Declarative config modules specifying dry/wet mass, CG, inertia tensor, propellant tank geometry and capacity, main and RCS thruster pod mounts/orientations (`r × F`), TVC gimbal angle/rate limits, sensor suite mounting frames, landing leg geometry/compliance, and glTF/GLB visual asset references.
- **Target Vehicle Lineup:** **Nova-C**, **Apollo LM**, **Starship HLS**, **Blue Ghost**, **Blue Moon**, and **Chang'e**.
- **Parameterized Landing Site Loader:** Loads regional LOLA/SLDEM/NAC elevation and albedo tiles keyed by latitude/longitude along with a local crater, slope, and boulder/hazard catalog.

### Sensors & Fault Models

- **Lidar / Flash Lidar:** Explicit beam geometry, range limits, incidence-angle surface reflectance dropoff, grazing dropout, and multipath/noise injection.
- **Optical Terrain Relative Navigation (TRN):** Feature-tracking latency, frame-rate limits, sun-angle/shadow contrast dropout, and crater-catalog match residuals.
- **IMU:** Axis bias instability, angular random walk (ARW), velocity random walk (VRW), scale-factor error, cross-axis misalignment, and thermal bias drift.
- **Star Tracker:** Sun, Earth, and Moon exclusion cones, slew-rate blinding threshold, update cadence, and attitude quaternion noise.
- **Explicit Fault Taxonomy:**
  - Propulsion: stuck-off thruster, stuck-on thruster, TVC gimbal lock, feed valve leak, igniter misfire
  - Sensors: output freeze, intermittent dropout, step bias jump, scale-factor shift
  - Avionics / Comms: bus CRC storm, saturated bus queue, watchdog reboot, RF occultation/blackout

### Propulsion & Thermodynamics

- Configurable main-engine and RCS valve parameters (opening/closing lags, deadband, minimum impulse bit).
- **VR900 / Main Engine Model:** Ignition timing sequence, igniter life and restart limits, throat/injector blockage degradation, engine controller (EC) throttling bounds, and cavitation limits.
- Mixture-ratio maps across throttling range, tank ullage pressure and thermodynamics, pendulum-model propellant slosh, and feedline chill-down transients.

### Post-Landing, Surface Ops & Environment

- **Contact & Regolith Beyond Step 6:** Bearing-capacity and footpad sinkage models, lateral plowing/sliding, tip-over stability dynamics, and multi-impact rebound damping.
- **Plume–Surface Interaction (PSI):** Surface scour/cratering, ejecta trajectories, dust lofting and sensor/lens adhesion, and thermal soak into lander hardware.
- **Gravity & Ephemeris:** Truncatable **GRAIL** spherical-harmonic gravity field with mascons.
- **Thermal & Surface Operations:** Diurnal lunar thermal soak, radiator view-factors, instrument deployment sequences, and post-landing surface operations.

### Input Devices

- USB game controllers and flight yokes bound via `gilrs` (or equivalent cross-platform HID backend) directly to `PilotMode::Manual`, with configurable deadzone, response/expo curves, and live axis diagnostics.

### Verification

- Deterministic bit-exact replay from recorded initial state and command/event streams.
- Mid-mission simulation checkpoints and restore support.
- Lightweight Monte Carlo dispersion sweeps across exposed plant, sensor, and environmental parameters.
- Automated requirement-gate logging producing structured pass/fail artifacts for PDR/CDR/FRR checks.

### Rendering Extras (Polish)

- Cinematic shadow packs for high-headroom desktop GPUs.
- Optional night lights on Earth (**default off** until matched against the references in [`docs/PLAN.md`](PLAN.md) §15).
- Finish `docs/PLAN.md` Steps 3–10 before starting polish extras; preserve the accepted **`be5a9ac`** plume lock.

---

## Open Phase 2 Proof Gaps (Non-Blocking)

- `pvg3d`: full `H(tf) = 0` terminal constraint solve is not asserted (`pvg3d_newton_converges_on_uniform_g_truth` does not cover the full terminal constraint).
- `bilinear2d_stays_planar`: discards the `solve_planar_gate` result.

---

## Open Risks from `docs/PLAN.md` §9 (Preserved)

| Risk / Question | Mitigation |
| --- | --- |
| Adreno DX12 feature gaps (non-Ultimate) | No hardware RT dependency; DX12 feature-test at runtime. |
| Vulkan Compatibility Pack hijack on ARM | Force `Backends::DX12` on Windows. |
| ARM64 native validation access | Validate on physical Surface Laptop 7 or ARM64 runner. |
| Step 4 shader/instancing cost on SL7 | Cap procedural noise to 3–4 octaves; single-draw GPU instancing + distance culling. |
| Residual `BC1` `4×4` luminance stepping at `0 m` | Conditional Step 7 upgrade of `L0–L7` albedo to lossless `R8` + `zstd`. |
| Exact Nova-C thruster layout / `Isp` / mass / VR900 nozzle values | Verify against handoff and public Intuitive Machines figures before locking plant/plume constants. |
| Separate NASA cloud map URL stability | Locate verified Blue Marble cloud map or finalize ice-masked derived coverage (`PLAN.md` §15). |
| Legal / attribution | Bundle NASA/USGS attribution in `assets/ATTRIBUTION.txt`; never vendor ARR/GPL assets. |
