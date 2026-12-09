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

- Spherical / clipmap terrain at true world scale; DEM displacement
- Lunar photometric BRDF (Lommel–Seeliger / lunar-Lambert)
- Vacuum plume (mesh / volumetric by tier)
- Earth BMNG sphere
- NAC 2 m / 5 m DTM near-field height + orthophoto co-registration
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
