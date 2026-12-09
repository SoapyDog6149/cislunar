# Global Moon (LOLA + LROC WAC)

## Elevation

### LDEM_64 (default whole-Moon geometry)

- Product: LOLA LDEM_64 (64 pixels/degree)
- Source: https://imbrium.mit.edu/DATA/LOLA_GDR/CYLINDRICAL/IMG/LDEM_64.IMG (530,841,600 bytes)
- Label: https://imbrium.mit.edu/DATA/LOLA_GDR/CYLINDRICAL/IMG/LDEM_64.LBL
- Stored as 6 chunks under ldem_64/ (84.375 MiB each, under GitHub 100 MB limit)
- Manifest: ldem_64.manifest.json (order, sizes, per-chunk + full SHA-256)
- Runtime: loader concatenates chunks, verifies hashes, caches assembled ldem_64.img (gitignored)
- Decode: height_m = dn * 0.5; radius_m = 1737400 + height_m
- Grid: 23040 x 11520, lon 0-360 E, lat +/-90

### LDEM_16 (smaller global option; kept)

- ldem_16.img + ldem_16.lbl — used if LDEM_64 chunks are incomplete

## Albedo

- wac_global_16ppd_0_360.png — LROC WAC 16 ppd, rolled to 0-360 E

## Not used

Zip lunar ground (Moon_Moon_0, Moon_Surface_*, Ground_opacity.jpg).
