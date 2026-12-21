# Curated Splash Screen Photographs (Apollo Era)

All photographs below are **U.S. Government / NASA public-domain works** curated for the **Cislunar** boot splash slideshow (`BootLoading`). The selection pairs iconic landmarks with quieter technical and geological frames from the Apollo missions.

> **Repository policy:** High-resolution raw image binaries are intentionally **not** committed to git. Download full-resolution originals locally from the official NASA pages below and place them in `assets/splash/` using the suggested filenames (`<photo_id>.jpg`). Licensing mirrors [`assets/ATTRIBUTION.txt`](../assets/ATTRIBUTION.txt).

## Photo List

| # | Mission | Photo ID | Category | Title & Scene | Credit | Official Source URL | Suggested Local File |
|---|---|---|---|---|---|---|---|
| 1 | Apollo 8 | `AS08-14-2383` | Iconic | **Earthrise** — Earth roughly 5° above the eastern lunar limb; sunset terminator crosses Africa. | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS08&roll=14&frame=2383) · [NSSDCA](https://nssdc.gsfc.nasa.gov/photo_gallery/photogallery-earthmoon.html) | `assets/splash/AS08-14-2383.jpg` |
| 2 | Apollo 11 | `AS11-44-6642` | Iconic | **Eagle's Return** — LM *Eagle* ascent stage approaching the CSM over Smyth's Sea with Earth above the horizon (taken by Michael Collins, 21 Jul 1969). | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS11&roll=44&frame=6642) · [NASA Science](https://science.nasa.gov/resource/eagles-return/) | `assets/splash/AS11-44-6642.jpg` |
| 3 | Apollo 12 | `AS12-48-7133` | Niche gem | **Surveyor 3 & *Intrepid*** — Uncrewed Surveyor 3 lander (Apr 1967) in the foreground with Apollo 12 LM *Intrepid* ~600 ft behind it. | NASA / GSFC (Public Domain) | [StarChild GSFC](https://starchild.gsfc.nasa.gov/docs/StarChild/space_level2/surveyor3.html) · [APOD](https://science.nasa.gov/image-article/apod-2024-november-15-apollo-12-and-surveyor-3/) | `assets/splash/AS12-48-7133.jpg` |
| 4 | Apollo 14 | `AS14-66-9277` | Niche gem | **LM *Antares* at Fra Mauro** — Apollo 14 Lunar Module parked on the lunar surface at the Fra Mauro highland site (5 Feb 1971). | NASA (Public Domain) | [NASA Apollo 14 Gallery](https://www.nasa.gov/gallery/apollo-14/) | `assets/splash/AS14-66-9277.jpg` |
| 5 | Apollo 15 | `AS15-86-11603` | Niche gem | **First Lunar Roving Vehicle** — Astronaut James Irwin deploying the first LRV at Hadley-Apennine. | NASA / NSSDCA (Public Domain) | [StarChild GSFC](https://starchild.gsfc.nasa.gov/docs/StarChild/space_level2/apollo15_rover.html) · [NSSDCA](https://nssdc.gsfc.nasa.gov/photo_gallery/photogallery-spacecraft.html) | `assets/splash/AS15-86-11603.jpg` |
| 6 | Apollo 16 | `AS16-107-17446` | Niche gem | **Gnomon & LRV at Descartes** — Charles Duke near the LRV with the calibration gnomon in the foreground and South Ray Crater rays at upper left. | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS16&roll=107&frame=17446) | `assets/splash/AS16-107-17446.jpg` |
| 7 | Apollo 17 | `AS17-140-21496` | Niche / Science | **Schmitt at Taurus-Littrow Boulder** — Scientist-astronaut Harrison Schmitt beside a giant boulder during EVA-3. | NASA / NSSDCA (Public Domain) | [NSSDCA](https://nssdc.gsfc.nasa.gov/photo_gallery/photogallery-moon.html) | `assets/splash/AS17-140-21496.jpg` |
| 8 | Apollo 17 | `AS17-148-22727` | Iconic | **The Blue Marble** — Full-disk Earth during translunar coast from the Mediterranean to the Antarctic polar ice cap (7 Dec 1972). | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS17&roll=148&frame=22727) · [Downloads](https://eol.jsc.nasa.gov/Collections/EarthFromSpace/images.pl?photo=AS17-148-22727) | `assets/splash/AS17-148-22727.jpg` |

## Additional Verified Alternate

- **Apollo 16 `AS16-113-18339`** — Commander John Young saluting the U.S. flag beside LM *Orion* and the LRV with Stone Mountain in the background ([JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS16&roll=113&frame=18339), 4400×4600 px offered).

## Runtime Behavior (Phase 4 Prototype)

Until real texture loading is wired from `assets/splash/`, the `crates/ui` boot splash prototype renders styled atmospheric placeholder cards with subtle Ken Burns pan/zoom framing, cross-fade transitions, bottom progress bar, stage caption, and bottom-right photo credit metadata directly matching this table.
