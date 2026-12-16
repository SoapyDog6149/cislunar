# Star catalog

## Source

**Yale Bright Star Catalogue, 5th Revised Edition (Preliminary Version)**  
Hoffleit D., Warren Jr W.H., 1991. Astronomical Data Center / NSSDC / ADC.  
Vizier: `V/50`. Hosted copy: http://tdc-www.harvard.edu/catalogs/bsc5.html

Files here:
- `bsc5.dat.gz` — **unmodified** main catalog (9110 records, 197-byte fixed width).
- `bsc5.readme` — **unmodified** ADC format description shipped with the catalog.

## Licence / attribution

Catalog © 1991 Hoffleit & Warren. Distributed by NASA ADC / CDS for scientific use.
This tree keeps the **original** gzip and readme (not a reformatted redistribution of the
full catalog). The renderer parses J2000 RA/Dec and V magnitude at load time for private
look-dev. Credit: Hoffleit & Warren 1991; ADC/CDS.

Do **not** vendor All Rights Reserved sky cubemaps (RSSVE) or Blackrack content.

## Runtime use

Stars brighter than about V = 6.5 (the BSC limit). Positions are J2000 equatorial (ICRS-like),
transformed into the Moon body-fixed render frame with the same IAU lunar orientation
(including libration) that `sim::ephemeris::lunar_sky` uses for Earth and Sun. Intensity
follows Pogson flux from V magnitude. No bloom. Milky Way continuum is not included (BSC
is a point-source catalog only).
