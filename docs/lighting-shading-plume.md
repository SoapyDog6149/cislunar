# Lighting, shading, and plume standard

Recorded 13 Dec 2026 (Asia/Hong_Kong). This is the standard to re-read before building or judging lighting, shading, or the plume.

Full plan: [`docs/PLAN.md`](PLAN.md), especially §14, §18, §21, and §22.

**Status:** Phase 3 lighting / shading / plume pass implemented on top of `29ed631` (docs). Filmic tonemap, spacecraft PBR (base/metallic/roughness/OpenGL normals), directional shadow maps, NAC photometric relight, short methalox core + reachable engine-glow mode 4. Look-dev frames under `/workspace/nova-c-im3-lighting-pass/frames/` (lavapipe; not a GPU FPS check). Remaining: metal still needs stronger sun specular / future IBL to match foil stills; pad lander is readable but not gold-standard; soft shadow floor and ortho feather are interim.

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

## Current renderer, updated after lighting pass (13 Dec 2026)

- Lander uses spacecraft PBR (`lighting_mode` 2) from base color, metallic, roughness, and OpenGL normals. Broken ORM maps are not used. Dim env fill stands in for missing IBL so foil is not a black hole.
- NAC / surround (`lighting_mode` 1) are relit with the lunar photometric law and DEM normals (no longer prelit-only).
- Underlay keeps Lommel–Seeliger / lunar-Lambert.
- One directional sun. Shadow maps on descent views (Low 1024, Medium/High 2048); orbital disables the local map. Ortho edges are feathered; a soft floor avoids acne crush. Cascades remain a later upgrade.
- Linear lighting then restrained ACES-style filmic tonemap into an sRGB target.
- Plume visible length ~1.6 m (short core). Nested mesh on Low, volumetric raymarch on Medium/High; both opacity-clamped for methalox. No orange flame, no Mach diamonds.
- Engine-glow `lighting_mode` 4 is tested **before** mode 3, so the bell glow branch is reachable.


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
