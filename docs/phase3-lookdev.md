# Phase 3 — first look-dev slice (9 Dec 2026)

## Landed

| Piece | Path / note |
|---|---|
| wgpu 24 in `render` | DX12 preferred on Windows; Vulkan elsewhere (lavapipe on this Linux box) |
| Quality tier → render settings | `crates/render/src/settings.rs` (`aniso`, MSAA, clipmap/shadow/plume placeholders) |
| Auto tier detect | `crates/render/src/gpu.rs` (Adreno→Low, llvmpipe→Low, else Medium/High heuristics) |
| Camera-relative + reversed-Z | `crates/render/src/camera.rs`, depth clear 0.0 / GreaterEqual |
| Lander load | `crates/render/src/lander.rs` — skips `Moon_Moon_0`; does not import `Moon_Surface_*` images |
| NASA ground albedo | `assets/lunar/reiner-gamma/nac_dtm_reiner_2m_albedo_2048.png` from LROC NAC_DTM_REINER_2M_MOSAIC_2M |
| Offscreen PNG | `cargo run -p render --bin lookdev_frame`; reference `assets/lookdev/phase3_first_frame.png` |

## Lunar texture provenance

- **Used:** NASA / LROC / ASU — NAC DTM REINER_2M orthophoto mosaic 2 m/px, cropped ±2048 m about 7.585° N, 58.725° W. Public science data.
- **Not used:** `assets/discarded-zip-lunar-ground/`, GLB node `Moon_Moon_0`, `Moon_Surface_*`, `Ground_opacity.jpg`.
- **Not obtained this slice:** Blue Marble NG (Earth omitted), SLDEM2015 height, WAC global, NAC DTM height displacement, RSS-Textures packs (2048.zip is 117 MB; MoonColor.dds raw URL 404 / likely LFS).

Raw browse GeoTIFF (~99.7 MB) is kept out of git; only the PNG crop is committed.

## Still Phase 3

- Spherical clipmap / LOD around the lander (coarse globe + NAC patch is interim)
- Soft NAC↔LDEM blend / bias if seam grows with larger crops
- Lunar photometric BRDF (Lommel–Seeliger / lunar-Lambert)
- Vacuum plume — **mesh path started** (`crates/render/src/plume.rs`, lighting_mode 3, `LookdevView::LanderPad` / `lookdev_frame … pad`). Volumetric still TODO; every tier uses the mesh cone for now. Does not replace accepted `assets/lookdev/phase3_*` surface frames.
- Earth BMNG sphere
- NAC 5 m DTM / larger near-field extent
- Shadow cascades / terrain self-shadow
- Tier validation on real GPUs (RTX 3060 / 5080 / SL7 Adreno)
- GRAIL harmonics in gravity (physics; separate from this graphics slice)

## GNC proof gaps (unchanged)

Left for a later small fix; did not block graphics:

- `pvg3d_newton_converges_on_uniform_g_truth` does not assert the full H(tf)=0 solve
- `bilinear2d_stays_planar` discards `solve_planar_gate`


## Heightfield slice (continued)

| Piece | Note |
|---|---|
| DTM source | NAC_DTM_REINER_2M Float32 GeoTIFF (~418 MB, not in git) |
| Runtime height | `assets/lunar/reiner-gamma/nac_dtm_reiner_2m_height_2048.png` + `.json` |
| Mesh | `load_nasa_reiner_heightfield` — displaced grid, DEM normals, 2 m * stride |
| Look-dev PNG | `assets/lookdev/phase3_heightfield_frame.png` |
| Flat plane | Dev-only fallback; not the terrain result |

Elevation in the committed crop: about −1871.93 … −1738.58 m (≈133.3 m relief).

## Whole-Moon LOLA sphere (LDEM_64 preferred)

| Piece | Note |
|---|---|
| Global DEM | Prefers LDEM_64 (`assets/lunar/global/ldem_64/` chunks + manifest); falls back to `ldem_16.img` |
| Global albedo | `assets/lunar/global/wac_global_16ppd_0_360.png` (WAC 16 ppd, rolled 0–360) |
| Mesh | `crates/render/src/moon_globe.rs` — radius = 1737400 + height; ~720×360 segments |
| Look-dev | `assets/lookdev/phase3_orbital_frame.png` (committed frame used preferred LDEM_64 path) |
| Near-field | Moon-centered NAC 2 m patch on the same globe — see mid-alt frame |

This is a DEM-displaced lat/lon sphere (local curvature of the globe), not a spherical clipmap LOD system.

## Moon-centered NAC + mid-altitude composite

| Piece | Note |
|---|---|
| Placement | NAC posts → local east/north geodesic offsets about 7.585° N, 58.725° W → lat/lon → `(R+h)*unit` |
| Spacing | True 2 m * stride horizontal on the ~4 km patch |
| Surround | Same preferred LDEM globe under / beyond the patch |
| Seam | NAC − LOLA elevation at center/corners (~0…6 m); simple overlap, no crop |
| Look-dev | `assets/lookdev/phase3_midalt_frame.png` |
| Test | `moon_centered_patch_vertices_near_lunar_radius` — verts near 1.737e6 m, not a flat Y-up plane |

## Altitude-based globe LOD (Reiner local surround; whole-Moon LOD deferred)

Surrounding terrain (outside the NAC 2 m patch) uses altitude above the surface,
not a uniform ultra-dense Moon sphere.

| Band | Altitude | Density | Why |
|---|---|---|---|
| Orbital | >= 150 km | Coarse sphere (~720x360 Medium; ~360x180 Low). No local collar. | Full-disk: LDEM_64 posts are far below one pixel; extra verts waste performance. |
| Descent / mid-alt | 5 km .. 150 km | Denser sphere (Medium ~1440x720) + local LDEM collar (~0.02-0.03 deg posts, +/-2-3 deg) around the look site. Segment counts blend across a 40 km edge. | Readable relief near the camera; removes coarse meridian grid on the limb without a 23040x11520 sphere. Mid-alt omits the NAC mesh (too small on screen / rectangular shading); Near band keeps it. |
| Near / High Gate | < 5 km | Same denser sphere + collar spacing toward ~LDEM_64 (1/64 deg). Feathered gain-matched NAC orthophoto on the 2 m Moon-centered mesh. | Descent approach; NAC 2 m is the finest near-field source. |

Quality tiers scale the budgets (Low fewer segments / coarser collar, High more).
Altitude is the primary control; tier is the secondary budget.


## Close look-dev frame

| Piece | Note |
|---|---|
| Camera | ~2.5 km AGL at Reiner (CloseField / lookdev_frame close) |
| PNG | assets/lookdev/phase3_near_frame.png |
| Content | Moon-centered NAC 2 m + feathered albedo, coarse globe + dense local collar |
