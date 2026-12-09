# Design note: frame and torque contracts

Status: Phase 1 (9 Dec 2026). Phase 0 contracts retained; Phase 1 locks the
pilot mapping, adds an approximate RCS layout, and implements RK4 6-DOF.

Code: `crates/sim/` (`frames`, `pilot`, `actuators`, `rcs_layout`, `dynamics`, `orbit`, `log`).

Sources: engineering handoff §2.1, §3.1, §4.2, §5 Phase 1; plan §6, §7; Darren
t45u (approximate RCS OK; select pitch/yaw mapping; put model/textures on GitHub).

## 1. Frames

| Tag (Rust) | Meaning | Axes |
|---|---|---|
| `Body` | Spacecraft body | `+x_B` starboard/right, `+y_B` dorsal/top, `+z_B` thrust/nose. Right-handed: `x_B × y_B = z_B` (unit-tested). |
| `MoonCentered` | Moon-centered **inertial** (MCI) for Phase 1 | Non-rotating; point-mass gravity toward the origin. Sidereal rate is stored but not applied to gravity. |
| `Lvlh` | Local vertical / local horizontal | Display/guidance only; **never** body rates. |

Rules enforced by types:
- `Vec3<F>` carries its frame `F`. Mixing frames does not compile.
- `Position`, `Velocity`, `LeverArm`, `Force`, `Torque`, `AngularRate` are distinct newtypes.
- `Attitude<From, To>` is a Hamilton, scalar-first unit quaternion. `BodyAttitude = Attitude<Body, MoonCentered>`.

## 2. Precision

- Simulation state: **f64**, Moon-centered.
- Rendering (later): camera-relative f32; reversed-Z (unchanged plan).

## 3. Pilot channels ↔ body axes (**locked in Phase 1**)

| Pilot channel | Body axis | Positive pilot command |
|---|---|---|
| **Pitch** | rotation about **`x_B`** (starboard) | **Nose up** (toward `+y_B` dorsal) = **negative** `ω_x` |
| **Yaw** | rotation about **`y_B`** (dorsal) | **Nose to starboard** = **positive** `ω_y` |
| **Roll** | rotation about **`z_B`** (nose) | Positive right-hand about `+z_B` = **positive** `ω_z` |

Encoded in `PilotChannel::{body_axis, positive_command_rate_sign, positive_command_rate_body}` and tested by `pilot_mapping_locked`.

This is the **opposite** of the prototype (`pitch → targetWy`, `yaw → targetWx`).

Geometry (right-hand rule on the handoff axes):
- Positive rotation about `+x_B` moves the nose toward `-y_B` (ventral) → nose-down pitch.
- Positive rotation about `+y_B` moves the nose toward `+x_B` (starboard) → yaw to starboard.

## 4. TVC

Handoff: `r_gimbal = [0, 0, l_z]`, `l_z < 0`, gimbal pivot `z = -1.52 m`.

```
τ_TVC = r × F = [ -l_z·F_y , +l_z·F_x , 0 ]
```

Because `l_z < 0`:
- positive gimbal pitch (`δ_p > 0 ⇒ F_x > 0`) produces **negative τ_y**;
- positive gimbal yaw (`δ_y > 0 ⇒ F_y < 0`) produces **negative τ_x**.

**Gimbal labels stay as handoff subscripts.** They do **not** match pilot channels:
- `δ_p` tilts thrust toward `+x_B` and torques about `y_B` (pilot **yaw** axis);
- `δ_y` torques about `x_B` (pilot **pitch** axis).

Combined-angle rotation order remains **provisional** (handoff silent). Servo 45 ms
time constant is recorded in `constants`; Phase 1 does not filter commands through a servo model.

## 5. RCS (approximate layout)

- Plant API: body-mounted thrusters only — `τ = Σ r_i × F_i`. **No** abstract yaw/pitch torque API.
- Layout: `approximate_nova_c_rcs_layout()` — **approximate, not measured**.
  - 4 quads × 4 nozzles ( ±x, ±y ) = 16 thrusters at body corners `(±0.95, ±0.95, +1.15) m`.
  - Per-nozzle thrust **4.45 N** from public Wikipedia / eoPortal Nova-C figures (1 lbf). Not an IM ICD in this repo.
  - Pitch/yaw couple authority ≈ 4 × 4.45 × (1.15−0.12) ≈ 18 N·m — far below the prototype's abstract 280 N·m clamp; that clamp is not treated as a thruster spec.
- Helium load 18 kg is tracked; **Isp TBD — not depleted** (no invented Isp).
- Model → body map (assumption, preserves right-handedness):
  `(x,y,z)_model → (x, −z, y)_body` (model +Y up → body +Z nose; model +X → body +X starboard assumed).

## 6. Dynamics (Phase 1)

- Fixed step **200 Hz**, `dt = 5 ms`, classical **RK4**.
- Rigid body: `I α + ω × (I ω) = τ`; quaternion `q̇ = ½ q ⊗ ω_body`.
- Point-mass lunar gravity; altitude = `|r| − R_moon`.
- Main-engine mass flow `ṁ = T / (Isp g0)`, `g0 = 9.80665`.
- Replay: `BurnLog` CSV hooks for DOI burns.

## 7. Reference numbers

| Item | Value |
|---|---|
| Moon radius / μ / sidereal rate | 1,737,400 m / 4.902800066e12 m³/s² / 2.6616995e-6 rad/s |
| Dry / main prop / wet / He RCS | 940 / 960 / 1,900 / 18 kg |
| VR900 | 4,000 N, Isp 335 s, throttle 40–100 % |
| TVC | ±8°, servo τ 45 ms (recorded, not filtered in Phase 1) |
| Inertia wet → dry | Ixx=Iyy 2,200→1,580; Izz 800→620 kg·m² |
| CG z wet → dry | +0.12 → −0.32 m |
| Footpads | (±1.32, ±1.32, −1.92) m |
| Physics step | 200 Hz (5 ms) |
| DOI | 100×100 km circular → pe 15.25 km; analytic ΔV ≈ 19.4 m/s |

## 8. DOI regression (plant-level)

Aligned retrograde open-loop burn must not reproduce prototype failure
(+85.5 m/s vertical, apoapsis ~244 km). Phase 1 tests the **plant** with attitude
held by the test harness — this is **not** a guidance/attitude controller.
Misaligned contrast burn shows elevated apoapsis / radial rate when thrust is off retrograde.

## 9. Terrain structure

Still not picked (Phase 3).


## 10. Phase 2 additions

- Gravity model injectable into `dynamics::step` (`GravityModel`).
- Actuator lag optional via `servo::ActuatorLagState` (caller-side).
- Attitude loop: `attitude_ctrl` + RCS allocator; TVC assist optional.
- Guidance comparison: 3D PVG vs 2D bilinear (see `docs/phase2-gnc.md`).
