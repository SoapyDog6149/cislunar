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
| 6 | Apollo 17 | `AS17-148-22727` | **The Blue Marble** — Full-disk Earth during translunar coast from the Mediterranean to Antarctica. | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS17&roll=148&frame=22727) · [Downloads](https://eol.jsc.nasa.gov/Collections/EarthFromSpace/images.pl?photo=AS17-148-22727) | `assets/splash/AS17-148-22727.jpg` |
| 7 | Chang'e 5-T1 | `CE5T1-MOON-EARTH` | **Far Side & Earth** — Illuminated lunar far side with Earth suspended behind it (Oct 2014). | CNSA / CLEP (credit required) | [NASA APOD](https://science.nasa.gov/image-article/apod-2014-november-4-moon-and-earth-from-chang-e-5-t1/) | `assets/splash/CE5T1-MOON-EARTH.jpg` |
| 8 | DSCOVR EPIC | `DSCOVR-EPIC-MOON-2015` | **Lunar Transit** — Sunlit far side of the Moon crossing full-disk Earth as seen from L1 (16 Jul 2015). | NASA / NOAA (Public Domain) | [Earth Observatory](https://science.nasa.gov/earth/earth-observatory/the-dark-side-and-the-bright-side-86353/) · [NASA Feature](https://www.nasa.gov/solar-system/from-a-million-miles-away-nasa-camera-shows-moon-crossing-face-of-earth/) | `assets/splash/DSCOVR-EPIC-MOON-2015.jpg` |
| 9 | LRO | `LRO-EARTHRISE-2015` | **Earthrise over Compton Crater** — High-resolution color Earthrise composite from 134 km altitude (12 Oct 2015). | NASA / GSFC / ASU (Public Domain) | [NASA Release](https://www.nasa.gov/image-article/nasa-releases-new-high-resolution-earthrise-image-2/) · [Observatory](https://science.nasa.gov/earth/earth-observatory/earthrise-reimagined-87233/) | `assets/splash/LRO-EARTHRISE-2015.jpg` |
| 10 | Artemis I | `ARTEMIS-I-ORION-MOON` | **Orion & the Moon** — Solar-array camera view of Orion with the Moon beyond on flight day 5 (20 Nov 2022). | NASA (Public Domain) | [NASA Artemis I](https://www.nasa.gov/mission/artemis-i/) | `assets/splash/ARTEMIS-I-ORION-MOON.jpg` |
