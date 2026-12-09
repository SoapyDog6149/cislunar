# Global Moon (LOLA + LROC WAC)

## Elevation (whole-Moon 3D geometry)

- **Product:** LOLA `LDEM_16` (16 pixels/degree, simple cylindrical)
- **File:** `ldem_16.img` (32-bit-path PDS binary; 33,177,600 bytes) + `ldem_16.lbl`
- **URL:** https://imbrium.mit.edu/DATA/LOLA_GDR/CYLINDRICAL/IMG/LDEM_16.IMG
- **Decode:** `height_m = dn * 0.5`, `radius_m = 1737400 + height_m`
- **Grid:** 5760 × 2880, longitude **0°–360° E**, latitude ±90°, center longitude 180°
- **Credit:** NASA / GSFC / MIT LOLA

Do **not** commit LDEM_64 (~530 MB) or full SLDEM2015 (~22 GB).

## Albedo

- **Product:** LROC WAC `WAC_GLOBAL_E000N0000_016P` browse GeoTIFF, rolled to 0°–360° E
- **File:** `wac_global_16ppd_0_360.png`
- **Credit:** NASA / LROC / ASU

## Not used

Zip lunar ground (`Moon_Moon_0`, `Moon_Surface_*`, `Ground_opacity.jpg`).
