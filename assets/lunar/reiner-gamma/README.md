# Reiner Gamma lunar surface (NASA LROC NAC)

**Source:** LROC NAC DTM product `NAC_DTM_REINER_2M` orthophoto mosaic at 2.00 m/px.

- Product page: https://data.lroc.im-ldi.com/lroc/view_rdr_product/NAC_DTM_REINER_2M_MOSAIC_2M
- Browse GeoTIFF: https://pds.lroc.im-ldi.com/data/LRO-L-LROC-5-RDR-V1.0/LROLRC_2001/EXTRAS/BROWSE/NAC_DTM/REINER_2M/NAC_DTM_REINER_2M_MOSAIC_2M.TIF
  (~99.7 MB; **not** committed — over/near GitHub's 100 MB limit)
- Full PDS IMG (~199 MB) also not committed.

**Runtime file:** `nac_dtm_reiner_2m_albedo_2048.png` — 2048×2048 RGB crop
centered on the plan landing reference **7.585° N, 58.725° W** (301.275° E),
extent ±2048 m (≈4.1 km across) at the mosaic's 2 m/px spacing. Grayscale
orthophoto stretched with a 2nd–98th percentile display stretch for albedo
preview; this is **not** a photometrically normalized WAC product.

**License / credit:** NASA / LROC / ASU. Public lunar science data; cite LROC
NAC DTM REINER_2M when redistributing derived stills.

**Not used:** anything under `assets/discarded-zip-lunar-ground/` or the GLB
node `Moon_Moon_0` / `Moon_Surface_*` maps.

**Still to bake (later Phase 3):** SLDEM2015 / WAC regional tiles, NAC 2 m / 5 m
DTM height for displacement, co-registered orthophoto without display stretch,
runtime BC7/KTX2 mips.
