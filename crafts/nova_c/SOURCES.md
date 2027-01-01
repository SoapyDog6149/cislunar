# Nova-C Public-Source Hardware Audit & Citations

Last audited: 2026-12-31

## Verified Public Sources
1. **FCC IBFS Application `SAT-LOA-20210423-00055` (Call Sign `S3084`, Granted 2023-10-05):**
   - Filing overview: https://fcc.report/IBFS/SAT-LOA-20210423-00055
   - Technical narrative & Beam Table 1: https://apps.fcc.gov/els/GetAtt.html?id=266519
   - Verified facts: 3-axis stabilized bus, `1,908 kg` wet launch mass, `2.19 m × 2.385 m × 3.938 m`, 3 fixed body-mounted solar panels (`788 W` peak normal incidence), Li-ion battery `1,554 Wh` on unregulated `28 VDC` bus, S-band `2025–2110 MHz` uplink / `2200–2290 MHz` downlink, 2× `7 W` transceivers + 2× `25 W` transmitters, 4× fixed hemispheric omni LGAs (`5 dBiC` RHCP) + 1× fixed body-mounted HGA (`16 dBiC` RHCP, `Beam Type: Fixed`), dual redundant cold-gas He RCS, IMUs, star trackers, LRA (8 retroreflectors), NDL (3-beam optical head + electronics/photonics box), SCALPSS, LN-1, ROLSES.
2. **ESA eoPortal — Intuitive Machines Nova-C (Updated 2025-07-30):**
   - URL: https://directory.eoportal.org/satellite-missions/intuitive-machines
   - Verified facts: `1,908 kg` launch mass, `100 kg` nominal payload capacity (IM-3: `91.6 kg` CLPS), gimbaled `VR900` liquid methane / liquid oxygen pressure-fed main engine producing `3,100 N` (`~700 lbf`) thrust, `4.45 N` helium cold-gas RCS thrusters, 3 solar panels producing up to `200 W` combined on the lunar surface, `25 Ah` battery on `28 VDC` bus (`~700 Wh`), S-band downlink to IM Lunar Telemetry and Tracking Network (LTN).
3. **NASA NTRS — Navigation Doppler Lidar Performance Assessment and Trajectory Reconstruction of the Intuitive Machines IM-1 Lunar Landing (2025):**
   - URL: https://ntrs.nasa.gov/citations/20250010290 (citation verified via search; direct page fetch timed out on box).
   - Verified facts: NASA NDL 3-beam optical head used for precision velocity and range sensing during IM-1 descent and landing.
4. **Intuitive Machines Nova-C Reference Summary (Wikipedia / IM Press Kit citations):**
   - URL: https://en.wikipedia.org/wiki/Intuitive_Machines_Nova-C
   - Verified facts: `~1,900 kg` launch mass, `100–130 kg` payload capacity, `4.3 m` height, `1.6 m` bus diameter, `200 W` surface power, Project Morpheus heritage.

## Primary-Source Discrepancies & Mission Differences (IM-1 vs IM-2 vs IM-3)
- **Battery capacity:** FCC `SAT-LOA-20210423-00055` narrative states `1,554 Wh` total Li-ion energy capacity on an unregulated `28 VDC` bus, whereas eoPortal cites `25 Ah @ 28 VDC` (`~700 Wh`). `crafts/nova_c/systems.toml` uses the primary FCC filing value (`1,554 Wh`) and documents both here.
- **Solar array power:** FCC filing cites `788 W` peak (normal incidence across 3 fixed panels), whereas eoPortal cites `200 W` lunar surface combined maximum (reflecting low solar elevation angles at polar landing sites). The sim's 3-panel geometry (`sp_top`, `sp_stbd`, `sp_port`) naturally produces ~750–800 W normal-incidence and ~180–220 W at low lunar sun elevation.
- **Dry mass & propellant split:** Public sources cite `1,908 kg` launch wet mass and `~675 kg` dry mass (with `~100–130 kg` payload and `~1,115 kg` methalox + `~18 kg` He). Exact internal LOX/LCH4 tank ullage volumes are not published in FCC filings and remain engineering estimates at O/F `3.5:1`.
- **IM-1 vs IM-2 vs IM-3:** IM-1 (*Odysseus*, Feb 2024) flew NDL, SCALPSS, LRA, LN-1, ROLSES, RFMG; IM-2 (*Athena*, Feb 2025) added PRIME-1 (TRIDENT drill + MSolo) and Micro-Nova *Gracie*; IM-3 (Reiner Gamma) carries `91.6 kg` CLPS payloads (Lunar Vertex, CADRE, LRA, etc.). The `crafts/nova_c/model/model.gltf` CAD mesh is derived from the IM-1 Nova-C exterior geometry; IM-2/IM-3 payload deck mounting details vary by mission.
- **Legacy Headless Parity Fixture:** `crates/sim/src/constants.rs` retains the frozen Phase 1–12 numeric fixture (`940 kg` dry, `4,000 N` thrust, `1,918 kg` wet) strictly for bit-identical headless regression parity (`35.59 m / 1.603° / 0.124 mm` nominal, `39.87 m / 5.404° / 0.243 mm` off-site).

## VR900 Main Engine Cooling Architecture & Materials Audit
- **Verified public sources:**
  1. **Intuitive Machines IM-2 VR900 Qualification Press Release (2024-07-16):**
     - URL: https://investors.intuitivemachines.com/news-releases/news-release-details/intuitive-machines-im-2-engine-qualification-advances-cargo/
     - Verified facts: `VR900` is designed, **3D-printed (additive manufactured / DMLS)**, and hot-fire qualified in-house by Intuitive Machines; burns liquid oxygen and liquid methane (`LOx/LCH4`) in a pressure-fed (`He`) architecture, `900 lbf` class (`3,100–4,000 N` across IM-1/IM-2 configurations), with heritage from NASA JSC Project Morpheus.
  2. **TechCrunch — Intuitive Machines Methalox Propulsion Coverage (2024-02-29):**
     - URL: https://techcrunch.com/2024/02/29/intuitive-machines-first-moon-lander-also-broke-ground-with-safer-cheaper-rocket-style-propulsion/
     - Verified facts: First cryogenic methalox engine flown to the lunar surface, pressure-fed, additively manufactured combustion chamber, deep-throttling capability.
  3. **ESA eoPortal — Nova-C Propulsion Summary (2025-07-30):**
     - URL: https://directory.eoportal.org/satellite-missions/intuitive-machines
     - Verified facts: Single gimbaled `VR900` LOX/LCH4 pressure-fed main engine (`3,100 N` nominal IM-1 thrust, `±5.5°` TVC gimbal).
- **Explicit engineering assumptions (not published in public filings):**
  - Intuitive Machines has not publicly disclosed the exact internal cooling-channel cutoff station or exact alloy designation of the diverging nozzle extension.
  - Consistent with additive-manufactured pressure-fed methalox lander engines of this class (and NASA Morpheus HD5 heritage), `crafts/nova_c/systems.toml` models the VR900 with a **regeneratively cooled DMLS chamber & throat** (`regen_end_frac = 0.28`, LCH4 coolant channels in Inconel-718 / Ni-superalloy) transitioning at a circumferential weld flange to a **thin-wall radiatively cooled diverging nozzle extension** (`s = 0.28..1.00`, C-103 niobium / high-emissivity refractory alloy class, `~0.95 mm` wall thickness).

### VR900 Exact Geometry, Collider Sync & Bartz Supersonic Thermal Model (Phase 13 Stage 3e)
- **Measured original glTF VR900 envelope (`crafts/nova_c/model/model.gltf`):**
  - Axis in model frame: `axis_xz = [0.0, +0.031] m` (`body_xy = [0.0, -0.031] m` since `model.z = -body.y`).
  - Exit plane: `exit_y = 0.211 m` (`body.z = -1.869 m`), `r_exit = 0.208 m`.
  - Diverging throat neck: `throat_y = 0.805 m` (`body.z = -1.275 m`), outer structural `r_throat = 0.063 m` (geometric outer-mesh ratio `(0.208/0.063)^2 = 10.90`; internal aerodynamic throat `r* = 0.0233 m` giving `A_e/A* = 79.7 ≈ 80.0` matching `systems.toml` `nozzle_expansion_ratio = 80.0`).
  - Diverging bell length: `0.594 m` (restored from Stage 3d's elongated `0.760 m`); both `procedural_vr900_bell_mesh` and `collider.toml` `vr900_bell` cone frustum share these exact coordinates.
- **Physical Bartz + Isentropic Mach 1D Nozzle Thermal Model (`crates/sim/src/systems/thermal.rs`):**
  - Exact 8-iteration Newton-Raphson supersonic area-Mach solver (`gamma = 1.22` for LOX/LCH4 vacuum exhaust), turbulent recovery temperature `T_aw(M)` (`r = 0.89`), and Bartz convective scaling `h_g(s) ∝ (A*/A(s))^0.90 * (T_c / T_film)^0.68`.
  - **Regen-cooling assumption (`regen_end_frac = 0.10`):** Chamber and upper converging/throat manifold above the recessed gimbal shroud are regeneratively cooled (`s < 0.10`); the visible upper diverging collar (`s = 0.10..0.35`) below the shroud is radiatively cooled, peaking bright orange-yellow-white while the lower `60–70%` (`s >= 0.55..1.00`) drops steeply into dark plum-grey/metallic under sunlit lunar exposure.
  - **Wall thickness taper:** Structural throat/collar `~3.1 mm` tapering to thin radiative skirt/exit `~0.85 mm`, so post-MECO cooldown chills the thin exit much faster than the thicker upper throat.


## ROLSES (Deferred — Bus-Pure Nova-C)

> **Status (Stage 4h):** ROLSES geometry, booms, rigging, collider primitives, power/telemetry hooks, and mass entries have been removed so `Nova-C` remains strictly bus-pure. ROLSES is deferred for future mission-payload work with clean standalone metallic geometry.

### Reference verification

| Fact | Status | Source |
|------|--------|--------|
| Acronym: **Radio-wave Observations at the Lunar Surface of the photoElectron Sheath** | Verified | [arXiv:2603.22600](https://arxiv.org/abs/2603.22600) (Gopalswamy et al., 2026); also NASA CLPS / IM-1 payload lists |
| 4 deployable monopole antennas, ~2.5 m each | Verified | arXiv:2603.22600 abstract: "four 2.5 meter radio monopole antennas" |
| Stowed at launch; deployed after landing via frangibolt | Verified | arXiv:2603.22600 |
| Frequency coverage 2 kHz–30 MHz | Verified | arXiv:2603.22600 |
| Flown on IM-1 Odysseus (Malapert A); ROLSES-2 under development | Verified | arXiv:2603.22600 |
| Mounting relative to fixed S-band HGA (c462) / lower side bays | **Assumed** for this CAD | Housing placed at body `[0.28, -0.62, 0.55]` clear of HGA/PRV/NDL; exact flight bracket geometry not in public CAD |
| Stacer / spring-tape boom mechanism class | **Assumed** (common LF monopole deployable) | Paper says "deployable" + frangibolt; stacer/spring-tape class inferred for animation |
| Not part of IM-3 bus-pure profile | Verified (mission distinction) | IM-1 payload set vs IM-3 CLPS suite (see IM-1 vs IM-2 vs IM-3 note above) |

## Tank Layout, Dry-Mass & Slosh Reconciliation (Phase 13 Stage 4i)

- **Main Propellant Tanks vs. External Gold-MLI Side Lobes:**
  - Inside the hexagonal composite bus core (r ~ 0.72 m), Nova-C stacks two carbon-composite Type-V cryogenic main tanks along the centerline (y = +0.031 m, matching hardpoints.toml and systems.toml): lower LOX (0.849 m^3, z = 0.360 m) and upper LCH4 (0.654 m^3, z = 1.340 m).
  - The two external gold-MLI domed side lobes (y = +0.78 / -0.72 m) are single-source aligned across hardpoints.toml (copv_he / tank_rcs_he), collider.toml (copv_lobe_stbd / copv_lobe_port), and mass_properties.toml (copv_he / rcs_he). **Unverified engineering assumption:** identifying the rendered external gold-MLI side lobes as GHe COPV / RCS pressurant pods is an unverified engineering assumption pending primary NASA/Intuitive Machines internal schematic confirmation.
- **Dry-Mass Baseline (675.0 kg vs. 775.0 kg vs. 793.4 kg):**
  - Bus-only dry structure + avionics + propulsion + legs sums to **675.0 kg** (matching FCC SAT-LOA-20210423-00055 / eoPortal public dry bus figure).
  - Adding the **100.0 kg** generic CLPS payload deck allocation yields **775.0 kg** bus-pure dry stack (craft.toml).
  - In the F8 DRY sample (phase13_captures.rs), the extra **18.4 kg** above 775.0 kg (793.4 kg total) represents the **un-depleted GHe bottle load** passed into the sample (3.9 kg COPV He + 14.0 kg RCS He = 17.9 kg, consistent with ~17 kg public total loaded GHe) plus **0.49 kg** residual tank vapor/ullage He (0.30 kg LOX vapor + 0.05 kg LOX ullage He + 0.10 kg LCH4 vapor + 0.04 kg LCH4 ullage He). It is **not** unusable liquid LOX/LCH4 heel (liquid LOX/LCH4 are explicitly 0.0 kg in the DRY sample).
- **25% WET CG_x & slosh w1 Audit:**
  - At zero slosh (sx = sy = 0), CG_x shifts monotonically (+0.0047 -> +0.0080 -> +0.0104 m) toward the +0.25 m appendages dry centroid. The +0.0173 m value in the F8 25% WET panel is caused by the intentional sx = +0.08 m lateral slosh sample (slosh_disp_lox = [0.08, 0.02] m).
  - At 25% WET (186.5 kg LOX, v = 0.16345 m^3), the 0.25 m oblate lower dome holds (2/3)*pi*R^2*h_dome = 0.15839 m^3, placing the free surface at h = 0.25533 m (h/R = 0.4642, vs. 0.313 for a flat-bottom cylinder), yielding w1 = sqrt((1.84 * 1.62 / 0.55) * tanh(1.84 * 0.4642)) = 1.938 rad/s.

Do not invent additional citations beyond the URLs above.
