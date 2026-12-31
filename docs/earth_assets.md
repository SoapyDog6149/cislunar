# Earth & LROC NAC Imagery Asset Pipeline (Track 4)

Cislunar supports optional drop-in real planetary imagery packs while remaining 100% playable offline via deterministic fallback bakers and global `.pak` pyramids.

## 1. Earth Drop-In Packs (`assets/earth/`)

Runtime GPU VRAM for Earth textures is strictly capped at **<= 48 MiB** (`2048x1024` RGBA8 mipmapped = `21.33 MiB`; `4096x2048` BC7/BC5 compressed via `--format bc` = `21.33–32.00 MiB`).

| File | Description | Public Source Product |
| --- | --- | --- |
| `assets/earth/albedo_4k.png` (or `bmng_topo_bathy_jan_5400.jpg`) | Cloud-free equirectangular surface albedo (topography + bathymetry) | **NASA Earth Observatory Blue Marble Next Generation (BMNG)** — `world.topo.bathy.200401.3x5400x2700.jpg` (Public Domain, Reto Stöckli / NASA GSFC) |
| `assets/earth/land_ocean_mask.png` | Optional explicit land (255) vs. ocean (0) mask | Derived from NASA BMNG / Natural Earth 10m (Public Domain) |
| `assets/earth/nightlights.png` | Optional nightside city lights | **NASA Earth Observatory Black Marble 2016** — `BlackMarble_2016_3km.jpg` (Public Domain, VIIRS DNB) |
| `assets/earth/clouds_synoptic_alpha_height.png` (or `earth_clouds_8192x4096.png`) | Synoptic cloud alpha (R), height (G), cirrus veil (B) | **NASA Blue Marble Clouds** / **NOAA GOES + EUMETSAT Meteosat** global IR/VIS synoptic composites |

### Packing Command
```bash
cargo run -p assets-tooling --bin pack_earth_maps -- \
  --albedo world.topo.bathy.200401.3x5400x2700.jpg \
  --clouds cloud_combined_8192.png \
  --nightlights BlackMarble_2016_3km.jpg \
  --format bc \
  --out assets/earth
```

When drop-in files are absent, `crates/render/src/earth.rs` automatically runs a deterministic multi-pass synoptic weather baker (ITCZ convergence band, spiral mid-latitude comma cyclones, cellular trade-wind stratocumulus, feathery cirrus veil, soft continental bathymetry, and coastal land city lights).

## 2. Optional `0.5–2 m/px` LROC NAC Regional Patches (`assets/paks/nac/<site_id>.pak`)

Curated landing zones supported by `NacPatchCache` (strictly LRU-capped at `64 MiB`):
- `reiner_gamma` (`7.50° N, -58.90° E`, `2.0 m/px`)
- `nobile_rim` (`-85.20° N, 31.00° E`, `1.0 m/px`)
- `malapert_massif` (`-84.90° N, 12.90° E`, `1.0 m/px`)
- `shackleton_rim` (`-89.67° N, 129.20° E`, `0.5 m/px`)

Source products: **NASA/GSFC/Arizona State University LROC NAC** DTM & orthoimagery cutouts from the **NASA PDS LROC Archive** (`https://wms.lroc.asu.edu/lroc/rdr_product_select`, Public Domain).

### Packing Command
```bash
cargo run -p assets-tooling --bin pack_lroc_nac -- \
  --site reiner_gamma \
  --dtm reiner_dtm_16bit.png \
  --ortho reiner_ortho_8bit.png \
  --elev-min -1250.0 --elev-max -1180.0 \
  --radius-m 2048.0 --feather 0.35 \
  --pds M119707452LE,M119707452RE \
  --out assets/paks/nac/reiner_gamma.pak
```
