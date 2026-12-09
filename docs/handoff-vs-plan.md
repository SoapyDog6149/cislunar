# Handoff vs plan: Phase 0 reconciliation

Handoff: "ENGINEERING HANDOFF SPECIFICATION: NOVA-C IM-3 6-DOF LUNAR DESCENT & 3D PVG SIMULATOR" (131 lines).
Plan: `PLAN.md` (revised 9 Dec 2026). The plan states its author could not read the private handoff and asks for this diff before execution.

## Section map

| Handoff | Plan | Agreement |
|---|---|---|
| Header: consult user on stack, OS/GPU, dataset paths before scaffolding | §3 stack decided (Rust + wgpu, DX12, egui); §1 hardware table; §5 datasets | Resolved by later user decisions. Darren approved starting stage 0. |
| §1 Context: Reiner Gamma 7.585° N, 58.725° W; WebGL2 prototype | §1 same site and prototype | Agree |
| §1.1 Broken 6-DOF attitude & RCS coupling; +85.5 m/s, Ap 244 km | §1 failures 1–4 | Agree |
| §1.2 Low-quality procedural lunar surface | §1 failure 5; §20 lunar source | Agree; user later discarded the zip's lunar ground |
| §1.3 Native Windows .exe | §1, §6 packaging | Agree |
| §2.1 Root cause 1: body vs inertial; W/S→targetWy, A/D→targetWx; TVC cross product; abstract RCS torque 280 N·m; DOI off-axis burn | §1, §6, §8 | Agree on facts. Plan §1 item 4 calls DOI a "periapsis cutoff / guidance bug"; handoff attributes it to attitude not holding retrograde (off-axis 4,000 N burn). Keep both as hypotheses for the Phase 1 regression. |
| §2.2 Lunar graphics | §14, §18, §20 | Agree |
| §3.1 Constants: Moon, vehicle, inertia, CG, gimbal pivot, footpads | Not tabulated in plan §1–§10; §9 says "confirm thruster layout" | **Gap in plan:** plan does not restate the vehicle numbers. Recorded in `docs/design-frame-torque-contracts.md` §6. Consistent with the parent brief. |
| §3.1 Gravity: GRAIL J2, J3, C22, S22 + 3 mascons | §13 toggles include "GRAIL plus the three mascons from the handoff" | Agree |
| §3.2 Trajectory: 100×100 km orbit, DOI ΔV ≈ 19.6 m/s to 15.25 km periapsis, PDI gate, high gate, HDA 450 m, MECO 1.25 m, touchdown < 1.5 m/s | §13 gate conditions | Agree |
| §3.2 MEKF 15-state, slosh, cockpit instruments | §13 toggles; §11 visual direction | Agree |
| §4.1 3D PVG formulation, 4-pt Gauss-Legendre, NR, H(tf)=0 | §13 "3D PVG" | Agree. Handoff §4.1 text says primer steering "follows the bilinear tangent steering law in LVLH"; plan §13 separates 3D PVG from 2D bilinear tangent and labels the 2D law the uniform-gravity baseline. Wording tension only; relevant in Phase 2. |
| §4.2 A: 5 mission phases DOI, COAST, PDI BRAKING, PITCHOVER, LANDED | §11 left rail lists DOI, coast, PDI, pitchover, landed | Agree |
| §4.2 B: AUTO PVG, MANUAL OVERRIDE, SAS, RCS, presets IDEAL/NOMINAL/STRESS/CUSTOM | §13 presets; Phase 2 autopilot modes | Agree. STRESS = +22 km crossrange dogleg + sensor dropouts (handoff only). |
| §5 Phase 0 — **User Consultation** | §7 Phase 0 — **Tooling & contracts** | **Mismatch in meaning.** See below. |
| §5 Phase 1 — 6-DOF, RCS & TVC core, **RK4** 200 Hz, step-response tests T=0 and T=4000 N | §7 Phase 1 — 6-DOF core; integrator not named | Plan does not name RK4. Carry RK4 as the handoff's choice into Phase 1. |
| §5 Phase 2 — 3D PVG & 15-state MEKF | §7 Phase 2 — guidance, actuators, cockpit UI | Plan adds cockpit UI here |
| §5 Phase 3 — photoreal graphics, clipmap/quadtree, LOLA + WAC, Earth with clouds and Rayleigh+Mie, PBR Nova-C, vacuum plume, visible RCS jets | §7 Phase 3 — visuals + NASA + tiers | Agree in scope. Handoff wants Earth clouds + scattering; plan §18 keeps only an optional thin Earth limb. Visual choice, Phase 3. |
| §5 Phase 4 — cockpit HUD, verification, packaging, Monte Carlo | §7 Phase 4 — packaging & machine matrix | **Mismatch:** HUD is Phase 4 in handoff, Phase 2 in plan. Monte Carlo dispersion tests appear only in the handoff. |

## Phase 0 specifically

- Handoff Phase 0 = consult the user about stack, packaging, datasets.
- Plan Phase 0 = confirm handoff vs plan, repo skeleton, CI matrix, frame/torque design note, quality-tier schema.

Reading: the consultation is done (stack decided, stage 0 approved), so the plan's Phase 0 tooling items are the work. The parent's task defines Phase 0 as the plan's list.

## Items in the plan not in the handoff
- Hardware tiers (Low SL7 / Medium RTX 3060 default / High RTX 5080), §4.
- Windows ARM64 native target and CI matrix.
- Precision contract: f64 sim, camera-relative f32 render, reversed-Z.
- Guidance-method comparison (3D PVG vs 2D bilinear tangent), §13.
- LROC NAC 2 m / 5 m DTMs, §5.
- GitHub private repo, §16.

## Items in the handoff not in the plan
- RK4 named as the integrator.
- Monte Carlo landing dispersion tests.
- STRESS preset detail (+22 km dogleg).
- Vehicle constant table (see gap above).

## RCS thrusters
Neither handoff nor plan lists individual RCS thruster positions. Phase 1 (Darren t45u) uses an **approximate** 4-quad layout with public 4.45 N/nozzle (Wikipedia/eoPortal), documented in `docs/design-frame-torque-contracts.md` §5 and `crates/sim/src/rcs_layout.rs`. Not flight-measured.
