# Third-Party Credits & Attribution

- **NASA LRO / LOLA / SLDEM2015 & LROC WAC/NAC:** Lunar topography and albedo data products (NASA PDS Geosciences / ASU LROC, public domain).
- **NASA GRAIL GRGM1200A / Lunar Prospector LP165P:** Lunar spherical harmonic gravity coefficients and mascon parameters (NASA PDS, public domain).
- **NASA Blue Marble Next Generation (BMNG) & GEBCO_08 Topography (21600×10800):** Public-domain Earth surface albedo, coastline reference, and global land elevation (`world.topo.bathy.200401.3x21600x10800.jpg`, `world.200401.3x21600x10800.jpg`, `gebco_08_rev_elev_21600x10800.jpg`; Reto Stöckli / NASA GSFC Earth Observatory).
- **NASA Visible Earth Blue Marble Clouds (8192×4096):** Public-domain seamless global satellite cloud composite (<https://visibleearth.nasa.gov/images/57747/blue-marble-clouds>; Reto Stöckli / NASA GSFC Earth Observatory).
- **NASA Black Marble 2016:** Public-domain nightside city lights (`BlackMarble_2016_3km.jpg`, VIIRS DNB, NASA GSFC Earth Observatory). See `assets/earth/MANIFEST.toml` for exact URLs, dimensions, byte sizes, and SHA-256 digests.
- **VirtualAGC (`yaAGC`):** Optional out-of-process Apollo Guidance Computer Block II emulator by Ronald S. Burkey and contributors (<https://www.ibiblio.org/apollo/>), licensed under **GPLv2**. Interfaced strictly out-of-process via TCP IPC in `crates/fc-yaagc`; no GPLv2 code or ROMs are embedded in this repository.
- **Yocto Project / Poky (Scarthgap) & CROPS:** Optional ARM64 Linux flight-computer guest image build pipeline (`yocto/meta-cislunar/`).

## Regional LROC NAC Stereo DTMs, Orthoimagery & WAC Multispectral Mosaics (Phase 12)
- **LROC NAC Stereo DTMs & Co-Registered Orthoimagery** — NASA / GSFC / Arizona State University (LRO-L-LROC-5-RDR-V1.0, Public Domain):
  - `NAC_DTM_REINER` & `NAC_DTM_REINER_MOSAIC_5M` (5.0 m/px — Reiner Gamma `RG-01` & `RG-02`)
  - `NAC_DTM_APOLLO11` & `NAC_DTM_APOLLO11_M150361817_2M` (2.0 m/px — Mare Tranquillitatis / Apollo 11 `MT-01`)
  - `NAC_DTM_TYCHOPK` & `NAC_DTM_TYCHOPK_MOSAIC_2M` (2.0 m/px — Tycho Crater Central Peak `TC-01`)
  - Verified URLs and SHA-256 checksums tracked in `assets/paks/nac/MANIFEST.toml`.
- **LROC WAC 3-Band Hapke Calibrated Multispectral Visible Mosaics** — NASA / GSFC / Arizona State University (`WAC_HAPKE_3BAND_E350N3150`, `E350N0450`, `E350S3150`, 399 m/px, 689 / 566 / 415 nm, Public Domain): used optionally to derive subtle clamped low-frequency chroma ratios `(c_R, c_G, c_B)` pansharpened with single-channel `BC4` NAC reflectance ratios.
