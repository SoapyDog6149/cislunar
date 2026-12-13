# Future roadmap (post-nominal)

**Status:** record only. Do **not** implement these until the current phases
(Phase 0–3 look-dev, plant/GNC, Windows x64+ARM64) and any explicitly resumed
surface work are complete and stable.

This file captures Darren’s handoff of modular extensions that build on the
existing `crates/sim` plant, `ActuatorCommand` / sensor update boundary, and
tier-scaled rendering. Physics stays **200 Hz bit-identical**; quality tiers
**never** gate physics correctness. Targets remain Surface Laptop 7 / RTX 3060 /
RTX 5080, Windows x64 + ARM64.

On **13 Dec 2026** Darren accepted the current Reiner Gamma close/mid-alt look
as a checkpoint so other Phase 3 work can continue. Items in **Deferred surface
(Phase 3 later)** below are **not** implemented now.

## Deferred surface (Phase 3 later — not implemented now)

Recorded after the accepted look-dev checkpoint (`docs/phases.md`):

- More extensive close- and mid-alt **surround quality** (remove remaining
  blocky/bright close margins, right-edge streaking, mid-alt hard strip edge,
  limb-side streaking / contrast gap).
- **Whole-Moon LOD** beyond the current coarse sphere + local LDEM collar
  (clipmap / quadtree style as in the handoff).
- **Procedural** KSA / KSP RSS-style close-up texturing and detail — only after
  real NASA data paths are settled; not started.
- Optional wider / higher-tier site tiles and radiometric seam work beyond the
  frozen surround bake.

Do **not** treat these as open must-fix blockers for plume, Earth, stars,
shadows, or packaging prep.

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

- Contact / soil models, tip-over, dust, thermal soak.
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

Beyond the deferred surface list: cinematic shadow packs, mesh vs volumetric
plume as product polish, etc. Prefer finishing handoff Phase 3 core visuals
(plume, Earth/stars, terrain shadow, BRDF) before these.

## Open Phase 2 gaps (non-blocking)

- `pvg3d` full `H(tf)=0` solve not asserted.
- `bilinear2d_stays_planar` discards `solve_planar_gate`.
