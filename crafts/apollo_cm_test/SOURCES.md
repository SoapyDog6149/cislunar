# Apollo CM Block II (`apollo_cm_test`) — Provenance & Attribution

## 1. Upstream Geometry & Texture Source
- **Repository:** `https://github.com/KSP-RO/ROCapsules`
- **Commit SHA:** `547e47b2bef49a413dd6264eecbdd7734af1e93a`
- **License:** **`CC-BY-SA`** (declared in `ROCapsules.netkan`). Original Bluedog Design Bureau (BDB) Apollo assets by CobaltWolf; Realism Overhaul configs by capkirk / pap1723 / KSP-RO contributors.
- **Converted Files (via `tools/extract_ksp_craft.py`):**
  - `bluedog_Apollo_CrewPod.mu` → glTF node `cm_hull` (`6,468` tris, variants deduplicated)
  - `bluedog_Apollo_Heatshield.mu` → glTF node `aft_heatshield` (`920` tris)
  - `bluedog_Apollo_ParachuteCover.mu` → glTF node `apex_cover` (`1,780` tris, jettisonable)
  - `bluedog_Apollo_CM.dds` + `_NRM.dds` (`RGB_NRM`) → `model/textures/bluedog_Apollo_CM_{albedo,normal}.png`
  - `bluedog_Apollo_Heatshield.dds` + `_NRM.dds` (`DXT5nm` reconstructed) → `model/textures/bluedog_Apollo_Heatshield_{albedo,normal}.png`
  - `bluedog_Apollo_ParachuteBay.dds` + `_NRM.dds` (`DXT5nm` reconstructed) → `model/textures/bluedog_Apollo_ParachuteBay_{albedo,normal}.png`
- **Conversion Chain:**
  - Unity LH Y-up → glTF RH Y-up: `(x, y, -z) × 1.5646`, triangle winding reversed `[i0, i2, i1]`.
  - glTF RH Y-up → Cislunar RH Z-up (`sim::craft::model_to_body_point`).
  - **Verified Outer Diameter:** `3.931 m` (heatshield rim, vs. `3.912 m` NASA spec; NOT undersized stock KSP `2.50 m`).
  - **Verified Height:** `2.645 m` (aft HS bottom to apex cover top).
  - **DDS Conversion:** Vertical V-flip + per-file auto-detection of `DXT5nm` vs RGB tangent normal maps.

## 2. Physical Specs Cross-Check (`ROCapsules` vs. NASA Apollo `JSC-26098` / `NTRS 19690020179`)

| Parameter | `ROCapsules` CFG | NASA Apollo Spec | Cislunar `apollo_cm_test` |
| --- | --- | --- | --- |
| Heatshield outer diameter | `3.91 m` (`rescaleFactor = 1.5646`) | `3.912 m` | `3.931 m` mesh / `3.912 m` aero ref |
| Reference area `S_ref` | — | `12.02 m²` | `12.02 m²` |
| Effective nose radius `R_n` | — | `4.69 m` | `4.69 m` |
| CM entry mass | `~5,297 kg` (+ crew/stowage) | `~5,557 kg` (Apollo 11) | `~5,560 kg` |
| Offset CG (lifting trim) | `0.050 × D = 0.196 m` | `~0.18–0.20 m` | `y_body = +0.196 m, z_body = -0.54 m` |
| Aft `Avcoat` ablator | `421.66 kg` (HS) + `184.84 kg` (CM) | `~606 kg` total | `606.5 kg` (`Q* = 1.95e7 J/kg`) |
| RCS thrusters | `12 × 0.411 kN` | `12 × 413 N` (93 lbf SECS) | `12 × 411 N` |
| Forward HS / apex cover | `260.68 kg` | `~260 kg` | `260.68 kg` (jettisoned debris) |
| Drogue chutes | `2 ×` mortar (`57.47 kg` pack) | `2 × 5.03 m` (`16.5 ft`) | `C_D·S = 36 m²` |
| Main chutes | `3 ×` ring-sail (`195.95 kg` pack) | `3 × 25.4 m` (`83.5 ft`) | `C_D·S = 1,180 m²` (`~8.5–9.5 m/s` splash) |
| Hypersonic `C_D` (`M > 10`) | — | `1.20–1.40` | Verified in `aero_lut.toml` |
| Hypersonic `L/D` (trim `α ≈ 20–25°`) | — | `0.28–0.33` | Verified in `aero_lut.toml` |
