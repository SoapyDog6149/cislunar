# Design note: frame and torque contracts (Phase 0)

Status: Phase 0 draft, 9 Dec 2026. Contracts only. No integrator, RCS dynamics,
guidance or rendering is implemented. Code: `crates/sim/src/lib.rs`,
`crates/render/src/lib.rs`.

Sources: engineering handoff §2.1, §3.1, §4.2; plan §6, §7 (Phase 0/1), §8.

## 1. Frames

| Tag (Rust) | Meaning | Axes |
|---|---|---|
| `Body` | Spacecraft body | `+x_B` starboard/right, `+y_B` dorsal/top, `+z_B` thrust/nose. Right-handed: `x_B × y_B = z_B` (unit-tested). |
| `MoonCentered` | Simulation-state frame, Moon centre origin | Axis orientation (inertial vs Moon-fixed) to be fixed in Phase 1. The tag only stops it being confused with Body/LVLH. |
| `Lvlh` | Local vertical / local horizontal | LVLH Euler pitch/yaw/roll are display/guidance quantities, **never** body rates. |

Rules enforced by types:
- `Vec3<F>` carries its frame `F`. Addition, subtraction and cross product exist only between vectors of the same `F`. Mixing `Vec3<Body>` and `Vec3<MoonCentered>` does not compile.
- `Position`, `LeverArm`, `Force`, `Torque`, `AngularRate` are distinct newtypes. A force cannot be passed where a torque is expected.
- `Attitude<From, To>` is a Hamilton, scalar-first unit quaternion that re-expresses a vector from `From` into `To`. `inverse()` swaps the type parameters; composition `then_after` only chains when the middle frames match. `BodyAttitude = Attitude<Body, MoonCentered>`.

## 2. Precision (contract only)

- Simulation state (position, velocity, attitude): **f64**, Moon-centered.
- Rendering (later): **camera-relative f32**. Subtract the camera position in f64 on the CPU, upload f32 offsets.
- Depth (later): **reversed-Z**, `Depth32Float`, clear 0.0, compare GreaterEqual.

## 3. Pilot channels vs body axes

Pilot channels (handoff §4.2 B): `W/S` pitch, `A/D` yaw, `Q/E` roll. In code these are `PilotChannel::{Pitch, Yaw, Roll}`, kept separate from `BodyAxis::{XStarboard, YDorsal, ZNose}`.

Prototype bug (handoff §2.1):
- manual pitch (`W/S`) was mapped to `targetWy` (rotation about `+y_B`);
- manual yaw (`A/D`) was mapped to `targetWx` (rotation about `+x_B`);
- LVLH Euler `pitchDeg/yawDeg/rollDeg` were mixed with body rates `(ω_x, ω_y, ω_z)`, causing cross-axis coupling and sign inversions when rolled or pitched near vertical.

**The channel → body-axis mapping is intentionally not encoded in Phase 0.** It is fixed in Phase 1 by sign tests against the geometry in §4 and §5. Geometry check to use there (derived here from the axis definitions, right-hand rule):
- A positive rotation about `+x_B` (starboard) moves the nose `+z_B` toward `-y_B` (ventral). The nose moves in the dorsal/ventral plane, which is a **pitch** motion.
- A positive rotation about `+y_B` (dorsal) moves the nose `+z_B` toward `+x_B` (starboard). The nose moves in the left/right plane, which is a **yaw** motion.
- A rotation about `+z_B` is **roll**.

So on these axis definitions, a pure pitch rotation is about `x_B`, and a pure yaw rotation is about `y_B`. That is the opposite assignment from the prototype's `pitch → targetWy`, `yaw → targetWx`. This is a reading of the geometry, not a decision; Darren should confirm it before Phase 1 locks the mapping.

## 4. TVC

Handoff: `r_gimbal = [0, 0, l_z]`, `l_z < 0`, gimbal pivot `z = -1.52 m`.

```
τ_TVC = r × F = [ -l_z·F_y , +l_z·F_x , 0 ]
```

Because `l_z < 0`:
- positive gimbal pitch (`δ_p > 0 ⇒ F_x > 0`) produces **negative τ_y**;
- positive gimbal yaw (`δ_y > 0 ⇒ F_y < 0`) produces **negative τ_x**.

Both are unit-tested (`tvc_torque_matches_handoff_expansion`, `positive_gimbal_pitch_gives_negative_tau_y`, `positive_gimbal_yaw_gives_negative_tau_x`).

Lever arm and CG: `l_z` is measured from the instantaneous CG. CG migrates `z = +0.12 m` (wet) → `-0.32 m` (dry). If pivot and CG share a body-z origin:
- wet: `l_z = -1.52 − 0.12 = −1.64 m`
- dry: `l_z = −1.52 − (−0.32) = −1.20 m`

Both negative, so the sign statements hold across the burn. Code: `TvcGeometry::lever_arm_from_cg`. Assumption to confirm: pivot z and CG z use the same origin.

Gimbal model in code: `tvc_thrust_body` builds `F = T·[sin δ_p·cos δ_y, −sin δ_y, cos δ_p·cos δ_y]`. This reproduces the handoff's single-axis sign rules. **The order of the two gimbal rotations for combined deflections is not specified in the handoff**; treat combined-angle behaviour as provisional until Phase 1.

Naming clash to flag: under the handoff's gimbal labels, `δ_p` ("gimbal pitch") tilts thrust toward `+x_B` and makes torque about `y_B`; `δ_y` ("gimbal yaw") makes torque about `x_B`. Under the geometry in §3, torque about `y_B` yaws and torque about `x_B` pitches. So the gimbal subscript labels do not line up with the geometric pitch/yaw axes. Keep gimbal angles named by their subscript (`δ_p`, `δ_y`) and never infer a pilot channel from the subscript.

## 5. RCS

- RCS is **body-mounted thruster pods**: `τ_RCS = Σ r_i × F_i`, with `r_i` from the instantaneous CG, in body. Code: `RcsThruster`, `RcsLayout`, `rcs_torque_body`.
- There is **no abstract "yaw torque" / "pitch torque" plant API**. The prototype's clamped scalar `maxRcsPitchYaw = 280 N·m` is not carried over.
- **Individual RCS thruster positions, directions and thrust levels are not in the handoff. TBD.** `RcsLayout::default()` is empty on purpose and a test asserts it stays empty until real data is supplied. No layout is invented.
- Handoff context: cold-gas helium RCS, 18 kg initial; "3-axis cold-gas RCS thruster manifold". The plan cites a public source describing two redundant branches, 4 quads total; that is not a position list.

## 6. Reference numbers (handoff §3.1; data only, `sim::constants`)

| Item | Value |
|---|---|
| Moon radius / μ / sidereal rate | 1,737,400 m / 4.902800066e12 m³/s² / 2.6616995e-6 rad/s |
| Dry / main prop / wet / He RCS | 940 / 960 / 1,900 / 18 kg |
| VR900 | 4,000 N, Isp 335 s, deep throttle 40–100 % |
| TVC | ±8°, servo time constant 45 ms |
| Inertia wet → dry | Ixx = Iyy 2,200 → 1,580; Izz 800 → 620 kg·m² |
| CG z wet → dry | +0.12 → −0.32 m |
| Footpads | (±1.32, ±1.32, −1.92) m |
| Physics step | 200 Hz (5 ms), fixed |

## 7. Later regression (Phase 1, not now)

DOI failure: vertical rate **+85.5 m/s**, apoapsis **244 km** (Pe 15.0 km). The handoff attributes it to the attitude controller failing to hold retrograde, so the 4,000 N engine fired off-axis. Phase 1 must add a DOI regression asserting radial-rate and apoapsis gates. Not implemented in Phase 0.

## 8. Terrain structure (plan §18.1 #18 asked for a Phase 0 pick)

Not picked. Cube-sphere quadtree (plan §18.1 #17) and spherical clipmaps (#18) both remain candidates. It is a Phase 3 rendering decision and nothing in Phase 0 depends on it.
