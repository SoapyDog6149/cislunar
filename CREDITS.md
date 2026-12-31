# Third-Party Credits & Attribution

- **NASA LRO / LOLA / SLDEM2015 & LROC WAC/NAC:** Lunar topography and albedo data products (NASA PDS Geosciences / ASU LROC, public domain).
- **NASA GRAIL GRGM1200A / Lunar Prospector LP165P:** Lunar spherical harmonic gravity coefficients and mascon parameters (NASA PDS, public domain).
- **NASA Blue Marble Next Generation (BMNG) & GEBCO_08 Topography:** Public-domain Earth surface albedo, coastline reference, and global land elevation (`world.topo.bathy.200401.3x5400x2700.jpg`, `gebco_08_rev_elev_5400x2700.jpg`; Reto Stöckli / NASA GSFC Earth Observatory).
- **NASA EOSDIS GIBS / NOAA VIIRS Global Synoptic Imagery:** Public-domain global cloud composite derived from `VIIRS_SNPP_CorrectedReflectance_TrueColor` & `VIIRS_NOAA20_CorrectedReflectance_TrueColor` via NASA GIBS WMS (<https://gibs.earthdata.nasa.gov/>).
- **NASA Black Marble 2016:** Public-domain nightside city lights (`BlackMarble_2016_3km.jpg`, VIIRS DNB, NASA GSFC Earth Observatory). See `assets/earth/MANIFEST.toml` for exact URLs, dimensions, byte sizes, and SHA-256 digests.
- **VirtualAGC (`yaAGC`):** Optional out-of-process Apollo Guidance Computer Block II emulator by Ronald S. Burkey and contributors (<https://www.ibiblio.org/apollo/>), licensed under **GPLv2**. Interfaced strictly out-of-process via TCP IPC in `crates/fc-yaagc`; no GPLv2 code or ROMs are embedded in this repository.
- **Yocto Project / Poky (Scarthgap) & CROPS:** Optional ARM64 Linux flight-computer guest image build pipeline (`yocto/meta-cislunar/`).
