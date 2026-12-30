# Third-Party Credits & Attribution

- **NASA LRO / LOLA / SLDEM2015 & LROC WAC/NAC:** Lunar topography and albedo data products (NASA PDS Geosciences / ASU LROC, public domain).
- **NASA GRAIL GRGM1200A / Lunar Prospector LP165P:** Lunar spherical harmonic gravity coefficients and mascon parameters (NASA PDS, public domain).
- **NASA Blue Marble Next Generation & NOAA/EUMETSAT Synoptic Imagery:** Public-domain Earth surface & cloud imagery loaders (`crates/assets-tooling`).
- **VirtualAGC (`yaAGC`):** Optional out-of-process Apollo Guidance Computer Block II emulator by Ronald S. Burkey and contributors (<https://www.ibiblio.org/apollo/>), licensed under **GPLv2**. Interfaced strictly out-of-process via TCP IPC in `crates/fc-yaagc`; no GPLv2 code or ROMs are embedded in this repository.
- **Yocto Project / Poky (Scarthgap) & CROPS:** Optional ARM64 Linux flight-computer guest image build pipeline (`yocto/meta-cislunar/`).
