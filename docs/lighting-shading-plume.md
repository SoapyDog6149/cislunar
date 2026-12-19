# Lighting, shading, and plume standard

Recorded 13 Dec 2026 (Asia/Hong_Kong); updated 19 Dec 2026 to match the revised [`docs/PLAN.md`](PLAN.md). Re-read before building or judging lighting, shading, or the plume.

Full plan: [`docs/PLAN.md`](PLAN.md), especially **§13** (technical decisions), **§14** (IM-3 lighting & `be5a9ac` plume lock), **§15** (Earth), and **§16** (lunar surface detail).

**Status:** IM-3 professional renders are the lighting gold standard (13 Dec 2026, 23:18 HKT). On `main`, Earth shading (`0c5e6b0`), accepted `n3` lunar globe lighting (`7d50cdf`), BSC5 starfield (`68988ec`), and toroidal clipmap streaming (`4217f81`) have landed. Lunar photometry/EV/filmic tonemap (Step 3), long-range `L4–L7` horizon self-shadowing (Step 8), and texel-snapped CSM / SMAA-TAA / dust VFX / auto-exposure stars (Step 9) remain scheduled in `PLAN.md` §7.

## Reference set

The gold standard is the photos provided throughout, not the Starship HLS still alone.

| Photo | What it sets |
|---|---|
| Orbital cratered Moon with Nova-C | One sun. Spacecraft reads as metal, foil, and panels. Lit side bright, shadow side dark. Black sky. |
| Limb with Earth crescent | Terminator and crater relief from directional light. Foil catches the sun. Dark side of the craft is nearly black. |
| Full disk, stars, small Earth | Sunlit disk is a neutral gray with visible contrast, not a muddy mid-gray. |
| Close underside | Silver panels with specular highlights and dark seams. Thin legs. Regolith shaded by the same sun. Warm panel lights are vehicle lights, not the engine. |
| Boulder close-up | Hard, nearly black shadows behind rocks. Sunlit faces bright. High contrast, black sky. |
| Starship HLS, methalox | Hull white on the sun side, skirt dark. Engine bells glow bright white. No visible plume. Crater shadows are hard and dark. |
| Capsule with orange plume | Spacecraft lighting only: hard specular metal, black shadow side, one sun. The orange exhaust is not the methalox plume. |

HUD photos (SpaceX webcast, Crew Dragon, KSP navball) stay Phase 4.

## Plume corrections, latest wins

1. Original plan: vacuum, Prandtl–Meyer shape, methalox faint and translucent, no Mach diamonds, no smoke.
2. Waterfall was named as a benchmark (nested-cone method only, not the orange color). Do not vendor Waterfall assets.
3. Later correction: the plume should be technically not very visible, and the engine should be glowing. The HLS still is methalox.
4. **Locked state (`PLAN.md` §13–§14):** keep the accepted **`be5a9ac`** faint vacuum methalox plume (no visible cone, no orange exhaust, no rejected bell emission). Faint cold-gas helium RCS jets remain visible when firing.

## Current renderer, lighting iteration (13 Dec 2026)

- Focus: HLS-style environmental lighting and a readable pad lander.
- Pad camera aims at mid-body (`PAD_HOVER_M + 2.2`) from ~18 m out. An earlier closer camera looked under the feet and dropped the craft from the frame.
- Black pad silhouette was the craft itself (not a cast shadow). Cause: sun/camera mismatch plus dark MLI/metal with near-zero ambient — not self-shadow (`NOVA_SHADOWS=0` matched). Sun is now in the camera hemisphere; lit-side metal sheen added; ambient stays low.
- `SUN_IRRADIANCE` 9.0, pad exposure ~2.7. Lander PBR from base/metallic/roughness/OpenGL normals (never the broken ORM maps).
- Later `main` commits: `0c5e6b0` (Earth surface/cloud/atmosphere pass), `7d50cdf` (accepted `n3` lunar globe lighting), `68988ec` (BSC5 starfield by simulated time), `4217f81` (toroidal `L0–L8` / `L0–L7` clipmap streaming + explicit LOD 0 collar sampling).

## Lighting

1. One directional sun for terrain, lander, and shadows.
2. Linear HDR, then one restrained filmic tonemap. Sky stays black. Sunlit regolith keeps contrast. Metal and bell highlights may be bright without lifting shadows to gray.
3. Shadows are part of the lighting: local lander/mid-range texel-snapped 2-cascade CSM (`PLAN.md` Step 9: `~50 m` / `~250–500 m`) plus sparse `L4–L7` horizon self-shadow map (Step 8). Low tier uses 1 shadow map/cascade and a coarser horizon map.
4. Ambient stays very low (`~120:1` direct-to-ambient contrast target in `PLAN.md` Step 3). Shadow sides go dark, as in the boulder and HLS stills.
5. Time-accurate shadows only: eliminate baked acquisition shadows from albedo so crater rims and ridges cast shadows strictly from the simulated sun direction (`PLAN.md` §16).

## Shading

1. Spacecraft PBR from base color, metallic, roughness, and OpenGL normals. Do not use the broken ORM maps (`M-1_A_ORM`, `M-1_B_ORM`).
2. Regolith keeps the lunar photometric law (Lommel–Seeliger–Lambert / Hapke with bounded opposition surge and suppressed grazing specular sheen). Do not switch terrain to spacecraft PBR.
3. Neutral lunar gray with the contrast of the stills. Neutralize low-altitude `BC1` `RGB565` chroma drift via Rec.709 desaturation (Pre-Step-3 polish) or conditional lossless `R8` (Step 7).
4. Sub-`59 m` surface micro-detail and 3D basalt rocks are scheduled in `PLAN.md` Step 4 (`< 18 km`, distance-filtered fBm + instanced rocks); deterministic `1–50 m` crater bowls in Step 6.

## Plume and engine

1. Methalox plume is technically not very visible. No orange flame, no wide gray fan, no smoke, no Mach diamonds.
2. Prandtl–Meyer sets the expansion bound, not opacity. Keep the accepted **`be5a9ac`** plume untouched.
3. Do not re-introduce rejected engine-bell emission.
4. Faint cold-gas helium RCS jets only while a jet is firing.
5. Nozzle Mach, γ, and length remain assumptions until a VR900 value is sourced.

## Active sequence (`docs/PLAN.md` §7)

1. Pre-Step-3 shader polish (`BC1` desaturation, multi-face frustum streaming, finite clamped explicit LOD).
2. Step 3: lunar photometry, `~120:1` contrast, physical EV exposure & filmic tonemap, grounded lander shadow parity.
3. Step 8: sparse `L4–L7` DEM horizon map for long-range terrain self-shadowing.
4. Step 9: texel-snapped 2-cascade CSM, SMAA/TAA, IM-3 exposure discipline (no heavy bloom), `be5a9ac` plume lock, spacecraft PBR/earthshine parity, physics-driven blast scour/dust VFX, auto-exposure starfield.
5. Step 10: live `100 km → touchdown` verification on RTX 3060, RTX 5080, and Surface Laptop 7.

## Pass criteria

- Sky black.
- Shadow sides dark.
- Lander shows metal and panel contrast, with readable NASA / Intuitive Machines logos.
- Main plume stays the accepted `be5a9ac` look (not a visible cone).
- Frame rate stays reasonable and within spec. No FPS is claimed from software renders (`llvmpipe`).
- Do not start Phase 4 from lighting passes.

## IM-3 professional renders (13 Dec 2026, 23:18 HKT)

Darren: these professional IM-3 renders are the gold standard of lighting. Match them, and keep performance reasonable. Full write-up: [`docs/PLAN.md`](PLAN.md) §14. Later sections override earlier ones.

- [`docs/refs/im3_gold_front.png`](refs/im3_gold_front.png)
- [`docs/refs/im3_gold_side.png`](refs/im3_gold_side.png)

Target from these stills:

1. One hard sun. Sharp, nearly black cast shadow and contact shadows. Black sky.
2. Sunlit regolith is mid neutral gray, with grain, footprints, and small rocks visible. Not silver-white. This replaces the earlier bright-silver pad-ground target.
3. White hull panels keep panel lines, seams, and readable NASA and Intuitive Machines logos. The shaded side stays darker and still shows panel detail.
4. Solar panel: dark cells, red border, small red chevron marks. Not pale beige, and not a solid crimson fill.
5. Gold foil is crinkled, with bright highlights and dark folds. Legs are silver with a lengthwise highlight. The bell is darker brushed metal.
6. Reflections are specular highlights on metal and foil, not a ground mirror.
7. No sun disk and no glare bloom in these stills. Do not add bloom to match them.
8. Preserve detail. Do not wash out logos, panel lines, or regolith grain.

Apply with one directional sun, the existing shadow map, spacecraft PBR from the existing maps, and a restrained tonemap. Optional cheap contact darkening only. No path tracing, no heavy SSR, no heavy bloom.

Plume stays the accepted `be5a9ac` look. HLS remains the methalox plume reference.

Performance: Low uses one shadow and no extra reflection pass. Medium may add cheap contact darkening if it earns its cost. High may sharpen shadows. No FPS is claimed from software renders.

## Reference images (14 Dec 2026)

All supplied visual references are stored in [`docs/refs/`](refs/README.md) and indexed there. [`docs/PLAN.md`](PLAN.md) §14 points at the same folder. Use those files when checking lighting, shading, plume, and Earth.

## Earth from lunar distance

Implemented in `0c5e6b0` (`crates/render/src/earth.rs`, `earth.wgsl`, `crates/sim/src/ephemeris.rs`):
- **Implemented:** Analytic sphere impostor on a camera-facing billboard (`ATMO_TOP_RADII = 1.015696`, ~100 km above 6,371 km) with per-pixel reversed-Z depth and `fwidth`-antialiased shell edge. Default textures are `earth/bmng_topo_bathy_jan_5400.jpg` (5400×2700 sRGB, linear-light mip chain) and `earth/earth_clouds_8192x4096.png` (linear R-channel coverage, mip chain); overridable with `NOVA_EARTH_TEX` / `NOVA_EARTH_CLOUDS`. Surface uses `smoothstep(-0.02, 0.06, ndotl) * max(ndotl, 0.0)` with zero night-side surface fill. Clouds use KSA-style `mix(1.0, lambert_cloud, 0.65) * cloud_term` plus `CLOUD_SKY = 0.03`, `CLOUD_ALBEDO = 0.80`, `CLOUD_GAMMA = 1.35`, and simulated-time zonal drift/evolution (`NOVA_CLOUD_EVOLVE=0` disables). Single-scattering Rayleigh/Mie/ozone atmosphere uses `SUN_STEPS = 6`, disk `VIEW_STEPS = 8`, and tier-switched limb `shell_steps` (`4` Low, `8` Medium/High), plus `MS_AMBIENT = 0.035` faded on the night side (`smoothstep(-0.3, 0.1, ndotl)`). Applies `tonemap_filmic(lit * exposure)` in-shader with no bloom. Phase, position, and orientation come from `sim::ephemeris` (Meeus ch. 47/25 + IAU 2009 `pck00011.tpc`).
- **Still planned (`docs/PLAN.md` §15):** Tier-switched BMNG map resolutions (`8k` Medium / up to `21k` High), higher High-tier step counts (`8+`), optional ocean mask brightening, optional faint Black Marble night lights (default off), and full removal of `MS_AMBIENT = 0.035`.
