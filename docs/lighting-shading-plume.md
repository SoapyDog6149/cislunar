# Lighting, shading, and plume standard

Recorded 13 Dec 2026 (Asia/Hong_Kong). This is the standard to re-read before building or judging lighting, shading, or the plume.

Full plan: [`docs/PLAN.md`](PLAN.md), especially §14, §18, §21, and §22.

**Status:** IM-3 professional renders recorded as the lighting gold standard (13 Dec 2026, 23:18 HKT). See §23 of PLAN.md and the section below. Implementation of that match is next. Not gold-standard yet.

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

1. Original plan: vacuum, Prandtl–Meyer shape, methalox faint and translucent, no Mach diamonds, no smoke. Low uses nested translucent cones. Medium/High use one raymarched volume.
2. Waterfall was named as a benchmark. It remains the nested-cone method on Low, not the orange color. Do not vendor Waterfall assets.
3. Later correction: the plume should be technically not very visible, and the engine should be glowing. The HLS still is methalox.

## Current renderer, lighting iteration (13 Dec 2026)

- Focus: HLS-style environmental lighting and a readable pad lander. Terrain-band deferred (Darren).
- Pad camera aims at mid-body (`PAD_HOVER_M + 2.2`) from ~18 m out. An earlier closer camera looked under the feet and dropped the craft from the frame.
- Black pad silhouette was the craft itself (not a cast shadow). Cause: sun/camera mismatch plus dark MLI/metal with near-zero ambient — not self-shadow (`NOVA_SHADOWS=0` matched). Sun is now in the camera hemisphere; lit-side metal sheen added; ambient stays low.
- `SUN_IRRADIANCE` 9.0, pad exposure ~2.7, mild NAC gain boost. Target: bright silver sunlit regolith with contrast, hard dark shadows, black sky — not clipped white, not lifted gray shadows.
- Lander PBR from base/metallic/roughness/OpenGL normals. Plume short core; mode 4 glow before mode 3.
- Still short of HLS: pad ground p90 below HLS ~222; main-body MLI stays dark by albedo; close can look washed with a tile pattern (not chased this pass).


## Lighting

1. One directional sun for terrain, lander, and shadows.
2. Linear HDR, then one restrained filmic tonemap. Sky stays black. Sunlit regolith keeps contrast. Metal and bell highlights may be bright without lifting shadows to gray.
3. Shadows are part of the lighting. Medium and High: shadow maps for terrain self-shadow, lander self-shadow, and lander shadow on the ground. Low: one cheaper shadow, same sun, same contrast target.
4. Ambient stays very low. Shadow sides go dark, as in the boulder and HLS stills.
5. Prelit NAC stays only where its baked illumination matches the scene sun. Otherwise relight from DEM normals with the lunar photometric law.

## Shading

1. Spacecraft PBR from base color, metallic, roughness, and OpenGL normals. Do not use the broken ORM maps.
2. Regolith keeps the lunar photometric law. Do not switch terrain to spacecraft PBR.
3. Neutral lunar gray with the contrast of the stills. Not a blue-gray wash, and not a lifted gray plain.
4. New surface textures, boulder meshes, whole-Moon LOD, and procedural close-up detail stay later, unless a lighting check shows the remaining flatness is only shading.

## Plume and engine

1. Methalox plume is technically not very visible. No orange flame, no wide gray fan, no smoke, no Mach diamonds.
2. Prandtl–Meyer sets the expansion bound, not opacity. Any visible gas is a short faint core at the nozzle, not a 12 m cone.
3. The bell glows while thrusting: bright, near-white, scaled by throttle, off at zero throttle. Emission on the bell, not a sprite that reads as exhaust.
4. Fix the mode test so glow is not classified as plume, before judging the glow.
5. Low nested mesh and Medium/High volumetric must meet the same visibility target.
6. Faint cold-gas RCS jets only while a jet is firing.
7. Nozzle Mach, γ, and the 12 m length are assumptions until a VR900 value is sourced.

## Order after acceptance

1. HDR tonemap and exposure lock, one sun.
2. Spacecraft PBR from the existing maps.
3. Shadows, and stop using prelit NAC as if it were the lighting.
4. Plume visibility down, bell glow on, mode-4 branch reachable.
5. Compare pad, close, mid-altitude, and orbital frames against the reference photos.

## Pass criteria

- Sky black.
- Shadow sides dark.
- Lander shows metal and panel contrast.
- Bell glows while thrusting.
- Main plume is not a visible cone.
- Frame rate stays reasonable and within spec. No FPS is claimed from software renders on the development computer.
- Do not start Phase 4 from this pass.


## IM-3 professional renders (13 Dec 2026, 23:18 HKT)

Darren: these professional IM-3 renders are the gold standard of lighting. Match them, and keep performance reasonable. Full write-up: [`docs/PLAN.md`](PLAN.md) §23. Later sections override earlier ones.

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

All supplied visual references are stored in [`docs/refs/`](refs/README.md) and indexed there. PLAN.md §24 points at the same folder. Use those files when checking lighting, shading, plume, and Earth.

## Earth from lunar distance (14 Dec 2026)

The Earth shading plan is PLAN.md §25: a cloud-free surface, a separate white cloud layer, and an atmosphere, drawn on the existing impostor. Phase, position, and orientation stay driven by simulated date and time. See §25 before changing Earth shading.
