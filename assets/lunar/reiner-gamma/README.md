# Reiner Gamma lunar surface (NASA LROC NAC)

## Height (3D terrain source)

- **Product:** `NAC_DTM_REINER_2M` Digital Terrain Model (32-bit GeoTIFF, 2.00 m/px)
- **URL:** https://pds.mcp.nasa.gov/data/store/img/lunar_reconnaissance_orbiter/pds4/lroc/lro-l-lroc-5-rdr/LROLRC_2001/DATA/SDP/NAC_DTM/REINER_2M/NAC_DTM_REINER_2M.TIF
  (~418 MB; **not** committed)
- **Product page:** https://data.lroc.im-ldi.com/lroc/view_rdr_product/NAC_DTM_REINER_2M
- **LOLA RMS:** 1.22 m (per LROC product notes)
- **Runtime:** `nac_dtm_reiner_2m_height_2048.png` + `nac_dtm_reiner_2m_height_2048.json`
  - 2048×2048 posts, **2 m** spacing → **4096 m** extent
  - Centered on **7.585° N, 58.725° W**
  - 16-bit linear encode of Float32 DTM elevations
  - Crop elevation range ≈ **−1871.93 m … −1738.58 m** (≈ **133.3 m** relief)
  - Same GeoTIFF origin / pixel size as the orthophoto browse (co-registered)

## Albedo

- **Product:** `NAC_DTM_REINER_2M_MOSAIC_2M` orthophoto (2.00 m/px)
- **Runtime file:** `nac_dtm_reiner_2m_albedo_2048.png` — same crop window as the height tile
  (8-bit display stretch for look-dev; not a photometrically normalized WAC product).
  The PNG on disk keeps the reconnaissance bake. At load time the renderer de-lits it
  (retinex + DEM/acquisition-sun shade) before gain-match/feather and photometric relight.

## Surround (vicinity)

- **Runtime:** surround_albedo_2048.png / surround_albedo_1024.png — site-local blend of
  NAC browse, 20 m ROI, and 100 m WAC morphology over +/-20.48 km.
- At load time the renderer applies a retinex vicinity de-lit (no DEM pass; no co-registered
  2 m height over the full extent) so the NAC/surround seam matches the de-lit NAC core.
  NOVA_SURROUND_DELIT=0 keeps the baked file.

## Credit / license

NASA / LROC / ASU public lunar science data. Cite NAC DTM REINER_2M.

## Not used

`assets/discarded-zip-lunar-ground/`, GLB node `Moon_Moon_0`, `Moon_Surface_*`,
`Ground_opacity.jpg`.

## Still later

SLDEM2015 / WAC regional, NAC 5 m surround, spherical clipmap, photometric BRDF,
runtime BC7/KTX2 mips.
