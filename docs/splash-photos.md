# Curated Splash Screen Photographs (Apollo Era & Modern Lunar Spaceflight)

The **Cislunar** boot splash slideshow (`BootLoading`) rotates through **18 verified lunar spaceflight photographs** spanning the Apollo era and modern robotic/crewed lunar missions. Apollo, Artemis I, and LRO entries are **U.S. Government / NASA public-domain works**; international and commercial mission entries carry their respective agency credits and terms.

> **Repository policy:** High-resolution raw image binaries are intentionally **not** committed to git. Download originals locally into `assets/splash/` using the suggested filenames (`<photo_id>.jpg`). Licensing mirrors [`assets/ATTRIBUTION.txt`](../assets/ATTRIBUTION.txt).

## Full Slide Index (`0..=17`)

Render any individual slide deterministically for CI/look-dev with:

```bash
cargo run -p ui --bin cislunar-ui-preview -- --slide <index>
```

### Apollo Era (NASA Public Domain)

| Idx | Mission | Photo ID | Title & Scene | Credit / License | Official Source URL | Suggested Local File |
|---:|---|---|---|---|---|---|
| 0 | Apollo 8 | `AS08-14-2383` | **Earthrise** — Earth roughly 5° above the eastern lunar limb; sunset terminator crosses Africa. | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS08&roll=14&frame=2383) · [NSSDCA](https://nssdc.gsfc.nasa.gov/photo_gallery/photogallery-earthmoon.html) | `assets/splash/AS08-14-2383.jpg` |
| 1 | Apollo 11 | `AS11-44-6642` | **Eagle's Return** — LM *Eagle* ascent stage approaching the CSM over Smyth's Sea with Earth above the horizon. | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS11&roll=44&frame=6642) · [NASA Science](https://science.nasa.gov/resource/eagles-return/) | `assets/splash/AS11-44-6642.jpg` |
| 2 | Apollo 11 | `AS11-44-6551` | **Lunar Limb Earthrise** — Earth rising above the stark lunar limb seen from Apollo 11 in lunar orbit. | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS11&roll=44&frame=6551) · [ALSJ](https://www.nasa.gov/wp-content/uploads/static/history/alsj/a11/images11.html) | `assets/splash/AS11-44-6551.jpg` |
| 3 | Apollo 12 | `AS12-48-7133` | **Surveyor 3 & *Intrepid*** — Uncrewed Surveyor 3 lander (Apr 1967) with Apollo 12 LM *Intrepid* ~600 ft behind. | NASA / GSFC (Public Domain) | [StarChild GSFC](https://starchild.gsfc.nasa.gov/docs/StarChild/space_level2/surveyor3.html) · [APOD](https://science.nasa.gov/image-article/apod-2024-november-15-apollo-12-and-surveyor-3/) | `assets/splash/AS12-48-7133.jpg` |
| 4 | Apollo 14 | `AS14-66-9277` | **LM *Antares* at Fra Mauro** — Apollo 14 Lunar Module parked on the Fra Mauro highland formation. | NASA (Public Domain) | [Apollo 14 Gallery](https://www.nasa.gov/gallery/apollo-14/) | `assets/splash/AS14-66-9277.jpg` |
| 5 | Apollo 15 | `AS15-86-11603` | **First Lunar Roving Vehicle** — James Irwin deploying the first LRV at Hadley-Apennine. | NASA / NSSDCA (Public Domain) | [StarChild GSFC](https://starchild.gsfc.nasa.gov/docs/StarChild/space_level2/apollo15_rover.html) · [NSSDCA](https://nssdc.gsfc.nasa.gov/photo_gallery/photogallery-spacecraft.html) | `assets/splash/AS15-86-11603.jpg` |
| 6 | Apollo 16 | `AS16-107-17446` | **Gnomon & LRV at Descartes** — Charles Duke near the LRV with the calibration gnomon and South Ray Crater rays. | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS16&roll=107&frame=17446) | `assets/splash/AS16-107-17446.jpg` |
| 7 | Apollo 16 | `AS16-113-18339` | ***Orion* & Stone Mountain** — John Young leaping in salute beside the flag, LM *Orion*, and the LRV. | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS16&roll=113&frame=18339) | `assets/splash/AS16-113-18339.jpg` |
| 8 | Apollo 17 | `AS17-134-20384` | **Flag, Earth & Taurus-Littrow** — Harrison Schmitt beside the flag with Earth suspended above the valley. | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS17&roll=134&frame=20384) | `assets/splash/AS17-134-20384.jpg` |
| 9 | Apollo 17 | `AS17-140-21496` | **Schmitt at Taurus-Littrow Boulder** — Harrison Schmitt standing beside a giant boulder during EVA-3. | NASA / NSSDCA (Public Domain) | [NSSDCA Moon Gallery](https://nssdc.gsfc.nasa.gov/photo_gallery/photogallery-moon.html) | `assets/splash/AS17-140-21496.jpg` |
| 10 | Apollo 17 | `AS17-148-22727` | **The Blue Marble** — Full-disk Earth during translunar coast from the Mediterranean to Antarctica. | NASA / JSC (Public Domain) | [JSC EOL](https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS17&roll=148&frame=22727) · [Downloads](https://eol.jsc.nasa.gov/Collections/EarthFromSpace/images.pl?photo=AS17-148-22727) | `assets/splash/AS17-148-22727.jpg` |

### Modern Lunar Spaceflight

| Idx | Mission | Photo ID | Title & Scene | Credit / License | Official Source URL | Suggested Local File |
|---:|---|---|---|---|---|---|
| 11 | Artemis I | `ARTEMIS-I-ORION-MOON` | **Orion & the Moon** — Solar-array camera view of Orion with the Moon beyond on flight day 5 (20 Nov 2022). | NASA (Public Domain) | [NASA Artemis I](https://www.nasa.gov/mission/artemis-i/) | `assets/splash/ARTEMIS-I-ORION-MOON.jpg` |
| 12 | LRO | `LRO-EARTHRISE-2015` | **Earthrise over Compton Crater** — High-resolution LRO Earthrise composite from 134 km altitude (12 Oct 2015). | NASA / GSFC / ASU (Public Domain) | [NASA Release](https://www.nasa.gov/image-article/nasa-releases-new-high-resolution-earthrise-image-2/) · [Observatory](https://science.nasa.gov/earth/earth-observatory/earthrise-reimagined-87233/) | `assets/splash/LRO-EARTHRISE-2015.jpg` |
| 13 | LRO | `LROC-REINER-GAMMA` | **Reiner Gamma Lunar Swirl** — Bright sinuous albedo swirl in Oceanus Procellarum (IM-3 target site). | NASA / GSFC / ASU (Public Domain) | [NASA Science](https://science.nasa.gov/resource/lunar-swirl-reiner-gamma/) · [LROC](http://lroc.sese.asu.edu/images/925) | `assets/splash/LROC-REINER-GAMMA.jpg` |
| 14 | Chandrayaan-3 | `CH3-VIKRAM-NAVCAM` | **Vikram & Pragyan Site** — South-polar highland terrain imaged around Vikram lander and Pragyan rover. | © ISRO (credit required) | [ISRO](https://www.isro.gov.in/ch3_Discovery_of_a_buried_crater_on_the_moon.html) | `assets/splash/CH3-VIKRAM-NAVCAM.jpg` |
| 15 | Chang'e 4 | `CE4-VON-KARMAN` | **Far-Side Panorama** — First soft-landing surface panorama from Von Kármán Crater (South Pole-Aitken Basin). | CNSA / CLEP (credit required) | [CNSA](https://www.cnsa.gov.cn/english/n6465652/n6465653/c6805231/content.html) | `assets/splash/CE4-VON-KARMAN.jpg` |
| 16 | SLIM | `SLIM-LEV2-SELFIE` | **LEV-2 Lunar Portrait** — Precision lander SLIM photographed on the surface by deployable rover LEV-2 (SORA-Q). | JAXA / TOMY / Sony Group / Doshisha Univ. (credit required) | [JAXA](https://www.ihub-tansa.jaxa.jp/english/LEV2_en.html) | `assets/splash/SLIM-LEV2-SELFIE.jpg` |
| 17 | IM-1 Odysseus | `IM1-ODYSSEUS-SURFACE` | **Odysseus Surface View** — Surface imagery from Intuitive Machines' Nova-C lander Odysseus (Feb 2024). | Intuitive Machines / NASA (credit required) | [NASA CLPS Blog](https://www.nasa.gov/blogs/clps/2024/02/28/nasa-intuitive-machines-share-images-from-the-moon-provide-science-updates/) | `assets/splash/IM1-ODYSSEUS-SURFACE.jpg` |
