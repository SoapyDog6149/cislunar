# Future roadmap (post-nominal)

**Status:** record only. Do **not** implement these until the current phases
(Phase 0–3, `docs/PLAN.md` Steps 3–10, plant/GNC, Windows x64+ARM64) are
complete and stable.

This file captures Darren’s handoff of modular extensions that build on the
existing `crates/sim` plant, `ActuatorCommand` / sensor update boundary, and
tier-scaled rendering. Physics stays **200 Hz bit-identical** (plus the Step 6
`400 Hz` sub-stepped contact solver); quality tiers **never** gate physics
correctness. Targets remain Surface Laptop 7 / RTX 3060 / RTX 5080, Windows x64
+ ARM64.

## Superseded 13 Dec deferred surface notes (now in active `PLAN.md`)

On **13 Dec 2026**, the earlier Reiner Gamma NAC 2 m + `LDEM_64` + site-local
surround look was accepted as a temporary checkpoint so other Phase 3 work
could proceed. On **16 Dec 2026**, live toroidal cube-sphere clipmap
streaming (`L0–L8` `R16` height / `L0–L7` `BC1` albedo) landed in `4217f81`,
and on **19 Dec 2026** [`docs/PLAN.md`](PLAN.md) §5 and §7 replaced those
legacy deferred items with the active sequence:

- Pre-Step-3 shader polish (`BC1` Rec.709 desaturation, multi-face frustum
  streaming, finite clamped explicit LOD)
- Step 3 lunar photometry, EV exposure, filmic tonemap
- Step 4 `< 18 km` distance-filtered fBm micro-detail & GPU-instanced 3D rocks
- Step 5 lossless `delta-R16` + `zstd` `.pak` archives & streaming presets
- Step 6 shared `terrain_eval`, `1–50 m` crater bowls, `400 Hz` contact solver
- Step 7 clipmap geomorphing, `textureSampleGrad`, conditional lossless `R8` albedo
- Step 8 sparse `L4–L7` DEM horizon self-shadow map
- Step 9 texel-snapped 2-cascade CSM, SMAA/TAA, `be5a9ac` plume lock, dust VFX, auto-exposure starfield
- Step 10 live `100 km → touchdown` verification on RTX 3060 / 5080 / SL7

## Architecture constraints (unchanged)

- Modular plant with injectable gravity / assumptions.
- Explicit `ActuatorCommand` and sensor updates.
- Rendering is tier-scaled; physics is not.
- Prefer vehicle-definition modules and site tiles over one-off forks.

## Vehicles and sites

- **Variable landing sites:** parameterize lat/lon; load corresponding LOLA /
  NAC (or other) tiles for that site.
- **Multi-vehicle support:** Chang’e, Apollo LM, Starship HLS, Blue Ghost,
  Blue Moon, etc., each via vehicle-definition modules (engines, RCS, sensors,
  mass properties, assets).

## Post-landing and surface ops

- Contact / soil models beyond Step 6, tip-over, dust, thermal soak.
- Instrument deployment and surface operations.

## Avionics, buses, firmware

- Avionics emulator: custom C/Python flight software, emulated cores, Linux
  emulator OS.
- Simulated data buses (CAN, RS232), bandwidth, latency, pins/GPIO.
- Firmware libraries for motor drivers / valve controllers (call and get data).

## Sensors (higher fidelity)

- Full lidar beam geometry, optical TRN, detailed IMU / star tracker.
- Injected noise, anomalies, failure modes, exceptions.

## Propulsion

- Configurable prop and RCS valves (parameters).
- VR900 ignition timing, igniters, blockages, engine controller (EC).
- Mixture-ratio maps, tank thermo, slosh (pendulum), line chill-down.

## Thermal, electrical, structures, comms

- Thermal network and electrical / power (battery, arrays) driving biases /
  valves.
- Structures: flexible modes, compliant footpads, mechanisms / deployables.
- Comms: telemetry framing, link budget, uplink latency / errors.

## Input devices

- USB controller and flight yoke mapped to `PilotMode::Manual`.

## Environment (higher fidelity)

- GRAIL / mascons, plume–surface interaction, dust lofting / adhesion,
  diurnal thermal.

## Verification

- Deterministic replay, checkpoints, lightweight Monte Carlo on exposed
  params, requirement gate logging.

## Rendering extras (future / polish)

Cinematic shadow packs, optional night lights on Earth (default off until
matched against references in `PLAN.md` §15), etc. Prefer finishing `PLAN.md`
Steps 3–10 first. Keep the accepted `be5a9ac` plume lock.

## Open Phase 2 gaps (non-blocking)

- `pvg3d` full `H(tf)=0` solve not asserted.
- `bilinear2d_stays_planar` discards `solve_planar_gate`.
