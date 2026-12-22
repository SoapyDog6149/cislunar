# Curated Splash Screen Photographs (Color Orbital & Cislunar)

The **Cislunar** boot splash slideshow (`BootLoading`) rotates through **11 verified, full-color orbital and cislunar spaceflight photographs** — stark black sky, curved lunar and Earth horizons, and spacecraft in orbit. All black-and-white/grayscale and surface-only rover/boulder scenes have been removed for a cohesive look.

> **Repository policy:** High-resolution raw image binaries are intentionally **not** committed to git. Download originals locally into `assets/splash/` using the suggested filenames (`<photo_id>.jpg`). Licensing mirrors [`assets/ATTRIBUTION.txt`](../assets/ATTRIBUTION.txt).

## Full Slide Index (`0..=10`)

Render any individual slide deterministically for CI/look-dev with:

```bash
cargo run -p ui --bin cislunar-ui-preview -- --slide <index>
```

| Idx | Mission | Photo ID | Title & Scene | Credit / License | Official Source URL | Suggested Local File |
|---:|---|---|---|---|---|---|
| 0 | Apollo 8 | `AS08-14-2383` | **Earthrise** — Earth roughly 5° above the eastern lunar limb; sunset terminator crosses Africa. | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS08&roll=14&frame=2383) · [NSSDCA](https://nssdc.gsfc.nasa.gov/photo_gallery/photogallery-earthmoon.html) | `assets/splash/AS08-14-2383.jpg` |
| 1 | Apollo 10 | `AS10-34-5162` | **Color Earthrise** — Orbital Earthrise photographed during the Apollo 10 dress rehearsal (May 1969). | NASA / NTRS (Public Domain) | [NTRS PDF](https://ntrs.nasa.gov/api/citations/19710018395/downloads/19710018395.pdf) | `assets/splash/AS10-34-5162.jpg` |
| 2 | Apollo 11 | `AS11-44-6642` | **Eagle's Return** — LM *Eagle* ascent stage over Smyth's Sea with Earth above the horizon. | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS11&roll=44&frame=6642) · [NASA Science](https://science.nasa.gov/resource/eagles-return/) | `assets/splash/AS11-44-6642.jpg` |
| 3 | Apollo 11 | `AS11-44-6551` | **Lunar Limb Earthrise** — Earth rising above the stark lunar limb seen from Apollo 11 in lunar orbit. | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS11&roll=44&frame=6551) · [ALSJ](https://www.nasa.gov/wp-content/uploads/static/history/alsj/a11/images11.html) | `assets/splash/AS11-44-6551.jpg` |
| 4 | Apollo 12 | `AS12-51-7507` | **LM *Intrepid* in Lunar Orbit** — Lunar Module in landing configuration photographed from the CSM (19 Nov 1969). | NASA (Public Domain) | [Apollo 12 Gallery](https://www.nasa.gov/gallery/apollo-12/) | `assets/splash/AS12-51-7507.jpg` |
| 5 | Apollo 16 | `AS16-120-19187` | **Apollo 16 Earthrise** — Handheld Hasselblad color Earthrise from lunar orbit (19 Apr 1972). | NASA / JSC (Public Domain) | [JSC EarthDisc](https://eol.jsc.nasa.gov/SearchPhotos/PhotoIdSets/PhotoIdSets.pl?set=EarthDisc&view=1) · [Apollo 16 Gallery](https://www.nasa.gov/gallery/apollo-16/) | `assets/splash/AS16-120-19187.jpg` |
| 6 | Apollo 10 | `AS10-34-5112` | **LM *Snoopy* Approaching CSM** — LM *Snoopy* approaching CSM *Charlie Brown* in lunar orbit (70mm color). | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS10&roll=34&frame=5112) · [LPI Atlas](https://www.lpi.usra.edu/resources/apollo/frame/?AS10-34-5112) | `assets/splash/AS10-34-5112.jpg` |
| 7 | Apollo 11 | `AS11-44-6665` | **Full Nearside of the Moon** — Full nearside of the Moon from 10,000 nmi during trans-Earth coast (21 Jul 1969). | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS11&roll=44&frame=6665) · [NASA Science](https://science.nasa.gov/3d-resources/apollo-11-view-of-the-moon/) | `assets/splash/AS11-44-6665.jpg` |
| 8 | Apollo 10 | `AS10-27-3908` | **Central Bay & Bruce Crater** — Lunar nearside looking westward across Central Bay and Bruce crater at low sun angle. | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS10&roll=27&frame=3908) · [Apollo Journals](https://apollojournals.org/afj/ap10fj/photos/27-n.html) | `assets/splash/AS10-27-3908.jpg` |
| 9 | Apollo 16 | `AS16-120-19242` | **Bullialdus Crater** — 70mm orbital view featuring Bullialdus Crater (120 km altitude, 12° sun elevation). | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS16&roll=120&frame=19242) | `assets/splash/AS16-120-19242.jpg` |
| 10 | Apollo 17 | `AS17-145-22257` | **CSM SIM Bay Inspection** — Command/Service Module in lunar orbit viewed from LM during SIM bay inspection. | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS17&roll=145&frame=22257) · [LPI Atlas](https://www.lpi.usra.edu/resources/apollo/frame/?AS17-145-22257) | `assets/splash/AS17-145-22257.jpg` |
