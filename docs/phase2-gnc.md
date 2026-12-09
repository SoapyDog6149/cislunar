# Phase 2 — GNC flight software (headless)

Follows the **handoff** Phase 2 scope (3D PVG + 15-state MEKF). Plan Phase 2 cockpit UI
is deferred to handoff Phase 4. No wgpu.

## Guidance laws (same plant)

| Law | Module | Notes |
|---|---|---|
| **3D PVG** | `guidance/pvg3d.rs` | Linear primer `p=p0+ṗ0 t`, 4-pt Gauss–Legendre Δv/Δr, damped Newton on spherical `(θ,φ,ṗ,t_go)`. `solve_rv` matches (r,v); `solve` also drives `H(tf)=0`. |
| **2D bilinear tangent** | `guidance/bilinear2d.rs` | `tan θ=(a+bt)/(1+ct)` in the orbital plane; out-of-plane command ≡ 0. Labelled planar / uniform-gravity baseline. |
| ZEM/ZEV | `guidance/zemzev.rs` | Terminal glideslope ≥ 16°. HDA = altitude gate + hazard-flag interface; **9-point LiDAR scan not modelled**. |

## Closed-loop DOI

`guidance/doi.rs`: RCS (+ optional TVC assist) holds `+z_B = −v̂` with the Phase 1 locked
mapping. Cutoff when osculating periapsis ≤ 15.25 km (editable). Must not reproduce the
prototype failure (+85.5 m/s radial, apo ~244 km).

## MEKF (15-state)

`mekf.rs`: δr, δv, δθ, b_g, b_a. Ideal-sensor consistency tested. When noise is enabled,
sigmas are **ASSUMED** (not flight data). Not tested: full `F P Fᵀ` propagation, NDL beam
geometry, optical TRN map-match, Monte Carlo tuning.

## Assumption toggles / presets

`config.rs`: gravity (point-mass / GRAIL low-degree / mascons-TBD), lunar sidereal rotation,
slosh (toggle accepted, **not modelled** — parameters TBD), actuator lag (TVC 45 ms; RCS
**ASSUMED** 20 ms), sensors ideal vs MEKF. Presets IDEAL / NOMINAL / STRESS / CUSTOM.
STRESS = +22 km crossrange dogleg + sensor dropouts.

## GRAIL

Low-degree terms from GRGM1200A `gggrx_1200a_sha.tab` (C20, C30, C22, S22), converted from
fully normalized to unnormalized. Mascon positions/masses **TBD**.

## Deferred

- Cockpit / egui HUD / liquid glass (handoff Phase 4)
- wgpu scene / NASA terrain bake (Phase 3)
- Slosh pendulum dynamics
- Mascon point masses
- HDA LiDAR scan content
