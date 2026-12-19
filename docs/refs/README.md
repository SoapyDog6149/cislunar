# Reference images

Visual references Darren supplied for this private simulator. Stored here so they stay with the repo. Later notes override earlier ones. The index is also linked from [`docs/PLAN.md`](../PLAN.md) §14, [`docs/lighting-shading-plume.md`](../lighting-shading-plume.md), and the root [`README.md`](../../README.md).

These files are look references only. They are not runtime textures. The zip lunar ground is not a surface source.

## Scene gold standard

The four KSP-style stills from planning, plus the boulder close-up and a landed Nova-C view.

| File | What it is |
| --- | --- |
| [gold_orbital_rays_lander.png](gold_orbital_rays_lander.png) | Orbital cratered Moon with ray systems and a lit Nova-C. |
| [gold_limb_earth_crescent.png](gold_limb_earth_crescent.png) | Lunar limb, Earth crescent, foil lander. |
| [gold_full_disk_stars_earth.png](gold_full_disk_stars_earth.png) | Full lunar disk, stars, small Earth. |
| [gold_close_underside.png](gold_close_underside.png) | Close underside: metal panels, legs, regolith, stars. |
| [gold_boulder_surface.png](gold_boulder_surface.png) | Close-up boulder surface: hard shadows, bright sunlit faces, black sky. |
| [gold_lander_on_surface.png](gold_lander_on_surface.png) | Nova-C standing on the lunar surface, black sky. |

## Lighting

The two professional IM-3 renders are the lighting gold standard for the spacecraft and the surface ([`docs/PLAN.md`](../PLAN.md) §14). Sunlit ground in them is mid neutral gray. Do not add bloom to match them. Do not wash out logos or panel detail.

| File | What it is |
| --- | --- |
| [im3_gold_front.png](im3_gold_front.png) | Front three-quarter IM-3 render, sun from the right. |
| [im3_gold_side.png](im3_gold_side.png) | Lower side IM-3 render, sun from the left. |

## Plume

| File | What it is |
| --- | --- |
| [plume_hls_methalox.png](plume_hls_methalox.png) | Starship HLS methalox still. The plume is barely visible and the engine bells glow. This is the methalox plume reference. |
| [plume_waterfall_capsule.png](plume_waterfall_capsule.png) | Orange capsule plume named with the KSP Waterfall benchmark. Waterfall remains the nested-cone method only. Do not paint this orange exhaust, and do not vendor Waterfall assets. |

The accepted plume is the one at `be5a9ac`.

## Earth from lunar vicinity

Earth is required, not optional (see [`docs/PLAN.md`](../PLAN.md) §15). Phase, position, and orientation come from the simulated date and time and the rotation of the Moon and the Earth. Match these photos for appearance: bright blue oceans and white clouds on the lit side, a clean circular edge, a dark night side, and a clean terminator. A purple exhaust in `earth_crescent_limb.png` is not a plume target.

| File | What it is |
| --- | --- |
| [earth_crescent_limb.png](earth_crescent_limb.png) | Crescent Earth above the lunar horizon. |
| [earth_small_crescent_stars.png](earth_small_crescent_stars.png) | Small clean crescent, stars, faint Milky Way. |
| [earth_half_capsule.png](earth_half_capsule.png) | Half-lit Earth, blue oceans, white clouds, clean terminator. |
| [earth_apollo_earthrise.png](earth_apollo_earthrise.png) | Apollo Earthrise: Earth behind the lunar limb, bright clouds and blue ocean, clean edge, black sky. |
| [earth_apollo_flag.png](earth_apollo_flag.png) | Apollo flag on the Moon, small half-lit Earth in a black sky. |
| [earth_apollo_lm.jpg](earth_apollo_lm.jpg) | Apollo lunar module, half-lit Earth, blue disk with white clouds. |

## Cockpit HUD, Phase 4

Not current work. Kept for the later cockpit.

| File | What it is |
| --- | --- |
| [hud_ksp_navball.png](hud_ksp_navball.png) | KSP navball. |
| [hud_crew_dragon.png](hud_crew_dragon.png) | Crew Dragon informative panels. |
| [hud_starship_webcast.png](hud_starship_webcast.png) | SpaceX webcast overlay. |
| [hud_starship_flight14.png](hud_starship_flight14.png) | Starship Flight 14 webcast overlay. |

## Lunar surface, 16 Dec 2026

Darren attached these as the look the close and descent surface should match: smooth dusty regolith, crater shape from rims and shadows, no pixel grain, and no rectangular patch. See [`docs/lunar-surface-detail.md`](../lunar-surface-detail.md) and [`docs/PLAN.md`](../PLAN.md) §16.

| File | What it is |
| --- | --- |
| [surface_t126_limb_earth.png](surface_t126_limb_earth.png) | Distant lunar limb with continuous cratered terrain and an Earth crescent. |
| [surface_t126_oblique_craters.png](surface_t126_oblique_craters.png) | Oblique cratered terrain with crisp natural crater forms and directional shadows. |
| [surface_t126_apollo_panorama.png](surface_t126_apollo_panorama.png) | Apollo-style panorama: smooth dusty slopes and soft crater bowls. |
| [surface_t126_close_rocks.png](surface_t126_close_rocks.png) | Closer surface with rocks and small craters, structured fine detail rather than grain. |
