> **Superseded architecture note (19 Dec 2026):** The visual targets and four reference images below remain in force, but where earlier sections reference the legacy NAC 2 m patch, site-local surround, or `LDEM_64` pipeline, **[`docs/PLAN.md`](PLAN.md) (updated 19 Dec 2026) §5, §7 (Pre-Step-3, Steps 3–8), and §16 override them** with the global 6-face cube-sphere toroidal clipmap (`L0–L8` `R16` height `~59 m/px`, `L0–L7` albedo `~100 m/px`, landed in `4217f81`), `< 18 km` distance-filtered fBm + instanced rocks (Step 4), lossless `.pak` packaging (Step 5), shared `terrain_eval` + `1–50 m` crater bowls (Step 6), geomorphing + `textureSampleGrad` (Step 7), and sparse `L4–L7` horizon self-shadowing (Step 8).

# Lunar surface: continuous detail, baked shadows, and illegible imagery

Written 16 Dec 2026 (Asia/Hong_Kong), from Darren's requests to form a plan for the grainy surface, to address shadows baked into the satellite imagery, and to explain how the surface should stay realistic once that imagery no longer reads.

Read this with [`docs/PLAN.md`](PLAN.md) and [`docs/lighting-shading-plume.md`](lighting-shading-plume.md) before building or judging the lunar surface. Later sections override earlier ones where they conflict. This note overrides earlier surface-detail attempts that added tiled noise, unsharp masks, or a single sharp patch beside softer ground.

Private. Do not vendor Blackrack, Parallax, or Parallax Continued assets. Parallax Continued is all rights reserved: technique only.

## 1. What the surface has to look like

The target is one continuous lunar surface, not a sharp inset beside a soft surround.

From the four references Darren attached on 16 Dec 2026:

- [`docs/refs/surface_t126_limb_earth.png`](refs/surface_t126_limb_earth.png) — distant limb, continuous cratered terrain, Earth crescent, coherent relief, not salt-and-pepper.
- [`docs/refs/surface_t126_oblique_craters.png`](refs/surface_t126_oblique_craters.png) — oblique cratered terrain, crisp natural crater forms and directional shadows, no rectangular patch, no pixel grain.
- [`docs/refs/surface_t126_apollo_panorama.png`](refs/surface_t126_apollo_panorama.png) — Apollo-style panorama, smooth dusty slopes, soft crater bowls, small rocks.
- [`docs/refs/surface_t126_close_rocks.png`](refs/surface_t126_close_rocks.png) — closer surface with rocks and small craters. Fine detail is structured, not TV static.

Required reading:

- Smooth dusty regolith between features.
- Crater shape carried by rims, slope shading, and shadows.
- Fine detail that reads as small craters and rocks, not speckles, streaks, or pixel blocks.
- No sharp rectangle of one contrast beside softer ground.
- Generated detail appears only once the camera is close enough that the satellite imagery stops reading clearly. It stays off while that imagery is still legible, including from orbit.
- Shadows in the imagery must not stay locked to the acquisition sun. New shadows follow the simulated sun and simulated time.

## 2. What is wrong now (16 Dec snapshot, legacy NAC/surround pipeline)

Three separate defects, plus the baked-shadow problem and the resolution problem.

### 2.1 Grain

The added surface-detail pass made the near-view NASA strip speckled. Pixel-to-pixel change on that strip was about 25 before the pass and about 49 to 51 on `detail36` and `detail37`. The sources were the tiled residual, the finer micro band, the detail-normal bump, the surround unsharp, and the older tiled `detail_albedo_512` multiply on the NASA material.

`detail39` turned those off. The strip returned to about 26 / 17, the same as with surface detail off. The strip is still speckled relative to the source orthophoto, so turning the overlays off is not the whole fix.

The 2 m NASA orthophoto itself is a relatively smooth photographic surface with real craters. The grain is not primarily in that source file.

Remaining suspects for the leftover streaks, not yet separated by their own renders: NASA de-lighting, 2 m terrain shading, and the shadow map.

### 2.2 The rectangle

Darren: it looks incredibly weird when there is one overcontrasted patch next to a soft patch.

The surround is about 20 m per pixel over ±20.48 km. The NASA patch is 2 m per pixel over about 4 km. Sharpening the surround and tiling noise made the patch harsher and did not make one surface. Height feathering, Descent relief scale 0.28, soft blur, and contrast matching reduced the stamp only partly. On `detail39` the edge peak is still about 46, the same as with detail off.

Do not hide the NASA mesh at mid altitude. Bring the surrounding ground up to the same kind of surface, using its own imagery and elevation, and blend the boundary.

### 2.3 Close-view blockiness

The close frames from the accepted n3 lighting and from `detail29d` are continuous. By `detail31` the left side has square blocks and diagonal seams. That is a rendering defect, not lunar texture. Repair the change that introduced it. Do not cover it with blur.

### 2.4 Baked satellite shadows

The NASA orthophoto `NAC_DTM_REINER_2M_MOSAIC_2M` is an 8-bit display stretch, not a photometrically normalized albedo. It carries directional crater-wall lighting from the acquisition sun or suns, and a broad dark band. The mosaic stacks several NAC pairs with brightness equalization, so one mosaic-wide sun angle is not published.

The runtime de-light is partial:

1. A low-frequency divide removes the broad brightness band.
2. On steep slopes, a divide by a soft shade from a fitted acquisition sun (azimuth 280°, elevation 52°) reduces some crater-wall bake. The fit correlation was only about 0.14.
3. The result is blended back toward the source. `NAC_DELIT_STRENGTH` is 0.58, so 42% of the original photo remains. That blend was kept so the near view would not flatten into a gray stamp.

A slope shade cannot explain a shadow lying on flat ground, because that ground still faces the sun. Cast shadows therefore remain in the texture and do not move when the simulated sun moves.

The surround is a blend of NASA browse, 20 m ROI, and 100 m WAC morphology. It only gets the broad retinex correction, strength 0.72, because no co-registered 2 m elevation model covers that extent. The global WAC image used from orbit is not de-lit.

### 2.5 Illegible imagery and orbital blur

At a certain distance and resolution, magnified satellite imagery stops conveying a realistic surface. It just looks low resolution. That is already visible in the near frame: the left surround is soft, the middle NASA strip is sharper but speckled and boxed, and the right limb is smeared.

Source scales:

| Data | Resolution | Role |
| --- | --- | --- |
| Global WAC | 16 pixels/degree, 5760×2880, about 1.9 km/px | Orbital color |
| LDEM_64 | 64 pixels/degree, 23040×11520, about 0.47 km/px | Whole-Moon elevation |
| Surround | 2048 over ±20.48 km, about 20 m/px | Vicinity color |
| NASA NAC | 2 m/px, about 4 km extent | Reiner Gamma patch |

The Medium globe mesh is 720×360, about 15 km between vertices. The globe normal map logged for the near view is 5760×2880, the WAC grid, not the full LDEM_64 grid. Some orbital softness is therefore our sampling, not only the source image.

Surface textures are created with `mip_level_count: 1`. Without mipmaps, filtering cannot stay clean across scale changes. Missing mips show up as aliasing when a texture is minified, and magnification of a coarse texel still looks soft.

## 3. How KSA and KSP mods do this

The 16 Dec 2026 research looked at KSA descriptions and the KSP Parallax / Tessellation configs, mainly for continuity of surface detail. It was not a separate reverse-engineering of baked-shadow removal. Those mods mostly avoid using a sunlit photograph as the close-up material, which is why the close surface can follow the sun.

What they do:

- Keep the distant planet as a coarse sphere with a color map.
- Increase mesh density near the camera. KSA uses spherical billboarding, mesh density near the camera, and tessellation or displacement, plus ground clutter at close range.
- Parallax displaces from height and uses bump maps. On the Mun it tiles one surface texture, a steep texture, and a displacement map, with displacement scale about 0.07.
- An influence map keeps the planet color map as the low-frequency color, so close detail does not replace the large-scale appearance.
- Tessellation is near the camera. Parallax global config: tessellation range about 80 m.
- Lighting is computed. Parallax sets a Hapke term on the Mun (`_Hapke = 0.88`) and its readme lists self-shadowing.
- Scaled space and the near-surface terrain cross-fade by altitude.

The successful part is that small relief is shape: displacement, normals, and shadows computed from the current sun. It is not a magnified photo, and it is not a high-resolution stamp on soft imagery.

Adapt the idea, not the mechanism, and do not copy their textures. Displace clipmap or quadtree vertices from our elevation data. Do not depend on hardware tessellation stages. Do not add tiled artistic noise to imitate the look.

PLAN §18.1 item 21 still applies: synthesize only the missing spatial-frequency band, and do not add procedural craters that contradict the measured elevation model.

## 4. Plan (16 Dec snapshot — superseded by `docs/PLAN.md` §5, §7, §16)

Do these in order. Do not start a new noise overlay.

### 4.1 Freeze the grain overlays

Leave the tiled residual, the micro band, the detail-normal bump, the surround sharpening, and the legacy NASA UV detail multiply off. Do not tune them further.

### 4.2 Separate the remaining grain

Render the near view with shadows off, with NASA de-lighting off, and with both off. Compare each with the orthophoto. Change only the stage that is putting streaks on the craters. Keep the accepted lighting, pad brightness, and the NASA and IM logos.

### 4.3 Repair the close-view blocks

Compare `detail30` and `detail31` and undo the change that introduced the square blocks and diagonal seams.

### 4.4 Remove baked shadows so lighting can follow simulated time

1. Fit the acquisition sun again. If the mosaic pieces disagree, fit them separately.
2. Compute acquisition lighting from the elevation model: slope shading plus shadows cast by crater rims, traced toward that acquisition sun. Cast shadows are the part the current pass leaves behind.
3. Divide the photo by that lighting, with a floor so dark pixels do not blow out. Keep real dark ground, especially the Reiner Gamma swirls. Treat a dark patch as a shadow only where the terrain says that spot was blocked from the acquisition sun.
4. Light the recovered reflectance with the simulated sun and the lunar photometric law, and cast new shadows from the same terrain.
5. Do the surround with the coarser elevation that covers it: the local surround elevation where it exists, and LDEM beyond that. It will be less complete than the 2 m patch, but it can still remove rim shadows the broad correction misses.
6. Check by rendering the same view at two sun directions. If a dark crater shadow stays on the same side of the crater, the bake is still there. If it moves with the sun, the correction worked.

### 4.5 Make the visible surface continuous

Match the surround to the NASA patch by using the surround's own imagery and elevation shading, so crater rims come from slope and shadow. Blend albedo and height across the patch edge so the boundary stops reading as a rectangle. Do not paste the NASA photo outside its measured area. Do not hide the NASA mesh.

Use a clipmap or quadtree centered on the camera, with vertices displaced from the best elevation model available. At Reiner Gamma that is the 2 m model, blended into the surrounding elevation.

### 4.6 Replace illegible imagery with terrain detail

Drive the switch by how large a source texel is on screen, not by one altitude alone.

- While a texel is still about a pixel or smaller, keep the de-lit imagery.
- Once it is magnified and stops reading, bring in terrain detail: denser mesh, displacement from elevation, and normals from that elevation.
- Keep this off while the satellite imagery is still legible, including the orbital globe.

Add only the frequency band the elevation model does not have, as a low-amplitude normal, and only near the surface. Do not tile the photo residual into the albedo.

### 4.7 Orbital blur

Build the globe normals from LDEM_64 rather than from the 16 pixel-per-degree grid, so orbital crater rims are not blurred by downsampling. Give the surface textures mipmaps so sampling stays stable as scale changes. Do not add close-up noise to the orbital view. Keep the accepted n3 globe lighting unless a change is required to use the sharper normals, and do not wash out surface detail.

### 4.8 Verify

Judge a descent sequence: orbital, mid-altitude or near, close, and pad, against the four references above.

Pass only if:

- The surface reads as one continuous gray regolith.
- Crater shape comes from shading and shadows, not speckles.
- There is no sharp rectangle beside softer ground.
- The close view is not blocky.
- Shadows move when the simulated sun moves.
- Detail that replaces illegible imagery is absent while that imagery is still legible.
- Orbital keeps the accepted globe look, and is less blurry where our sampling was the cause.
- Pad brightness stays near the accepted pad, mid-gray, and logos are not washed out.
- The plume stays the accepted `be5a9ac` plume.
- Earth shading and the starfield are not regressed.

The near-strip pixel-to-pixel change should sit near the smooth source, not near the `detail37` level of about 49.

Software renders on this computer are not an RTX 3060 frame-rate check. Do not invent FPS numbers.

## 5. Constraints that stay in force

- Do not commit implementation unless Darren asks. This document itself was requested for commit.
- Do not change the accepted plume, plume visibility, shape, or bell emission.
- Do not wash out details, including the NASA and IM logos.
- Do not recolor the authored orange solar grid without asking.
- Pad exposure stays 2.70 unless a change is required and justified. Close exposure stays the committed 2.05 unless justified.
- Do not add bloom to match the IM-3 stills.
- Do not regress accepted Earth shading.
- Lunar surface textures do not come from the discarded zip ground.
- Physics stays 200 Hz and independent of graphics tier.
- Frame rate must stay reasonable. Density of the near mesh scales by tier: Low on the Surface Laptop 7, Medium on the RTX 3060, High on the RTX 5080.

## 6. Status

Historical 16 Dec 2026 design note. Live toroidal `L0–L8` / `L0–L7` clipmap streaming has since landed in `4217f81`, and active implementation order (including `< 18 km` procedural micro-detail + GPU-instanced 3D rocks in Step 4, lossless `.pak` in Step 5, shared `terrain_eval` + `1–50 m` craters in Step 6, geomorphing + `textureSampleGrad` in Step 7, and sparse `L4–L7` horizon self-shadowing in Step 8) is defined in [`docs/PLAN.md`](PLAN.md) §5, §7, and §16.
