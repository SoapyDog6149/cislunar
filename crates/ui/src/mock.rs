//! Mock loaders, curated Apollo & modern lunar splash metadata, and default
//! vehicle/scenario manifests for standalone UI preview.

use crate::contracts::{
    LoaderHandle, LoaderProgress, LoaderStage, ScenarioManifest, SplashSlide, VehicleManifest,
};

/// Curated 18-photo splash sequence matching `docs/splash-photos.md` and
/// `assets/ATTRIBUTION.txt`. Apollo, Artemis I, and LRO entries are NASA public
/// domain; international and commercial entries retain their agency credits.
pub fn curated_apollo_slides() -> Vec<SplashSlide> {
    vec![
        // 0 — Apollo 8
        SplashSlide {
            photo_id: "AS08-14-2383".to_owned(),
            mission: "Apollo 8 · Dec 1968".to_owned(),
            title: "Earthrise".to_owned(),
            description: "Earth rising ~5° above the eastern lunar limb; sunset terminator crossing Africa.".to_owned(),
            credit: "NASA / JSC · Public Domain".to_owned(),
            official_url: "https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS08&roll=14&frame=2383".to_owned(),
            local_path: "assets/splash/AS08-14-2383.jpg".to_owned(),
            backdrop_rgb: [10, 18, 34],
            accent_rgb: [72, 134, 214],
        },
        // 1 — Apollo 11
        SplashSlide {
            photo_id: "AS11-44-6642".to_owned(),
            mission: "Apollo 11 · Jul 1969".to_owned(),
            title: "Eagle's Return".to_owned(),
            description: "LM Eagle ascent stage approaching the CSM over Smyth's Sea with Earth on the horizon.".to_owned(),
            credit: "NASA / JSC · Public Domain".to_owned(),
            official_url: "https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS11&roll=44&frame=6642".to_owned(),
            local_path: "assets/splash/AS11-44-6642.jpg".to_owned(),
            backdrop_rgb: [16, 18, 26],
            accent_rgb: [198, 172, 118],
        },
        // 2 — Apollo 11
        SplashSlide {
            photo_id: "AS11-44-6551".to_owned(),
            mission: "Apollo 11 · Jul 1969".to_owned(),
            title: "Lunar Limb Earthrise".to_owned(),
            description: "Earth rising above the stark lunar limb seen from Apollo 11 in lunar orbit.".to_owned(),
            credit: "NASA / JSC · Public Domain".to_owned(),
            official_url: "https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS11&roll=44&frame=6551".to_owned(),
            local_path: "assets/splash/AS11-44-6551.jpg".to_owned(),
            backdrop_rgb: [10, 14, 24],
            accent_rgb: [110, 152, 214],
        },
        // 3 — Apollo 12
        SplashSlide {
            photo_id: "AS12-48-7133".to_owned(),
            mission: "Apollo 12 · Nov 1969".to_owned(),
            title: "Surveyor 3 & Intrepid".to_owned(),
            description: "Surveyor 3 in the foreground with Apollo 12 LM Intrepid parked ~600 ft behind it.".to_owned(),
            credit: "NASA / GSFC · Public Domain".to_owned(),
            official_url: "https://starchild.gsfc.nasa.gov/docs/StarChild/space_level2/surveyor3.html".to_owned(),
            local_path: "assets/splash/AS12-48-7133.jpg".to_owned(),
            backdrop_rgb: [22, 22, 24],
            accent_rgb: [176, 176, 182],
        },
        // 4 — Apollo 14
        SplashSlide {
            photo_id: "AS14-66-9277".to_owned(),
            mission: "Apollo 14 · Feb 1971".to_owned(),
            title: "LM Antares at Fra Mauro".to_owned(),
            description: "Lunar Module Antares on the Fra Mauro highland formation during EVA.".to_owned(),
            credit: "NASA · Public Domain".to_owned(),
            official_url: "https://www.nasa.gov/gallery/apollo-14/".to_owned(),
            local_path: "assets/splash/AS14-66-9277.jpg".to_owned(),
            backdrop_rgb: [24, 21, 18],
            accent_rgb: [204, 166, 112],
        },
        // 5 — Apollo 15
        SplashSlide {
            photo_id: "AS15-86-11603".to_owned(),
            mission: "Apollo 15 · Jul–Aug 1971".to_owned(),
            title: "First Lunar Roving Vehicle".to_owned(),
            description: "James Irwin deploying the first LRV at Hadley-Apennine.".to_owned(),
            credit: "NASA / NSSDCA · Public Domain".to_owned(),
            official_url: "https://starchild.gsfc.nasa.gov/docs/StarChild/space_level2/apollo15_rover.html".to_owned(),
            local_path: "assets/splash/AS15-86-11603.jpg".to_owned(),
            backdrop_rgb: [18, 20, 26],
            accent_rgb: [148, 166, 194],
        },
        // 6 — Apollo 16
        SplashSlide {
            photo_id: "AS16-107-17446".to_owned(),
            mission: "Apollo 16 · Apr 1972".to_owned(),
            title: "Gnomon & LRV at Descartes".to_owned(),
            description: "Charles Duke near the LRV with the calibration gnomon and South Ray Crater rays.".to_owned(),
            credit: "NASA / JSC · Public Domain".to_owned(),
            official_url: "https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS16&roll=107&frame=17446".to_owned(),
            local_path: "assets/splash/AS16-107-17446.jpg".to_owned(),
            backdrop_rgb: [20, 20, 22],
            accent_rgb: [192, 186, 174],
        },
        // 7 — Apollo 16
        SplashSlide {
            photo_id: "AS16-113-18339".to_owned(),
            mission: "Apollo 16 · Apr 1972".to_owned(),
            title: "Orion & Stone Mountain".to_owned(),
            description: "John Young leaping in salute beside the flag, LM Orion, and the LRV.".to_owned(),
            credit: "NASA / JSC · Public Domain".to_owned(),
            official_url: "https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS16&roll=113&frame=18339".to_owned(),
            local_path: "assets/splash/AS16-113-18339.jpg".to_owned(),
            backdrop_rgb: [18, 19, 22],
            accent_rgb: [184, 188, 196],
        },
        // 8 — Apollo 17
        SplashSlide {
            photo_id: "AS17-134-20384".to_owned(),
            mission: "Apollo 17 · Dec 1972".to_owned(),
            title: "Flag, Earth & Taurus-Littrow".to_owned(),
            description: "Harrison Schmitt beside the flag with Earth suspended above the valley.".to_owned(),
            credit: "NASA / JSC · Public Domain".to_owned(),
            official_url: "https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS17&roll=134&frame=20384".to_owned(),
            local_path: "assets/splash/AS17-134-20384.jpg".to_owned(),
            backdrop_rgb: [14, 16, 22],
            accent_rgb: [152, 176, 214],
        },
        // 9 — Apollo 17
        SplashSlide {
            photo_id: "AS17-140-21496".to_owned(),
            mission: "Apollo 17 · Dec 1972".to_owned(),
            title: "Schmitt at Taurus-Littrow Boulder".to_owned(),
            description: "Harrison Schmitt standing beside a giant boulder during EVA-3.".to_owned(),
            credit: "NASA / NSSDCA · Public Domain".to_owned(),
            official_url: "https://nssdc.gsfc.nasa.gov/photo_gallery/photogallery-moon.html".to_owned(),
            local_path: "assets/splash/AS17-140-21496.jpg".to_owned(),
            backdrop_rgb: [20, 22, 26],
            accent_rgb: [164, 152, 134],
        },
        // 10 — Apollo 17
        SplashSlide {
            photo_id: "AS17-148-22727".to_owned(),
            mission: "Apollo 17 · Dec 1972".to_owned(),
            title: "The Blue Marble".to_owned(),
            description: "Full-disk Earth during translunar coast from the Mediterranean to Antarctica.".to_owned(),
            credit: "NASA / JSC · Public Domain".to_owned(),
            official_url: "https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS17&roll=148&frame=22727".to_owned(),
            local_path: "assets/splash/AS17-148-22727.jpg".to_owned(),
            backdrop_rgb: [8, 16, 36],
            accent_rgb: [86, 168, 232],
        },
        // 11 — Artemis I
        SplashSlide {
            photo_id: "ARTEMIS-I-ORION-MOON".to_owned(),
            mission: "Artemis I · Nov 2022".to_owned(),
            title: "Orion & the Moon".to_owned(),
            description: "Solar-array camera view of Orion with the Moon beyond on flight day 5.".to_owned(),
            credit: "NASA · Public Domain".to_owned(),
            official_url: "https://www.nasa.gov/mission/artemis-i/".to_owned(),
            local_path: "assets/splash/ARTEMIS-I-ORION-MOON.jpg".to_owned(),
            backdrop_rgb: [8, 10, 16],
            accent_rgb: [188, 198, 214],
        },
        // 12 — LRO Earthrise
        SplashSlide {
            photo_id: "LRO-EARTHRISE-2015".to_owned(),
            mission: "LRO · Oct 2015".to_owned(),
            title: "Earthrise over Compton Crater".to_owned(),
            description: "High-resolution LRO Earthrise composite captured 134 km above Compton Crater.".to_owned(),
            credit: "NASA / GSFC / ASU · Public Domain".to_owned(),
            official_url: "https://www.nasa.gov/image-article/nasa-releases-new-high-resolution-earthrise-image-2/".to_owned(),
            local_path: "assets/splash/LRO-EARTHRISE-2015.jpg".to_owned(),
            backdrop_rgb: [6, 10, 20],
            accent_rgb: [78, 142, 220],
        },
        // 13 — LRO Reiner Gamma
        SplashSlide {
            photo_id: "LROC-REINER-GAMMA".to_owned(),
            mission: "LRO · LROC".to_owned(),
            title: "Reiner Gamma Lunar Swirl".to_owned(),
            description: "Bright sinuous albedo swirl in Oceanus Procellarum — IM-3 target site.".to_owned(),
            credit: "NASA / GSFC / ASU · Public Domain".to_owned(),
            official_url: "https://science.nasa.gov/resource/lunar-swirl-reiner-gamma/".to_owned(),
            local_path: "assets/splash/LROC-REINER-GAMMA.jpg".to_owned(),
            backdrop_rgb: [14, 14, 16],
            accent_rgb: [212, 212, 218],
        },
        // 14 — Chandrayaan-3
        SplashSlide {
            photo_id: "CH3-VIKRAM-NAVCAM".to_owned(),
            mission: "Chandrayaan-3 · 2023".to_owned(),
            title: "Vikram & Pragyan Site".to_owned(),
            description: "South-polar highland terrain imaged around Vikram lander and Pragyan rover.".to_owned(),
            credit: "ISRO".to_owned(),
            official_url: "https://www.isro.gov.in/ch3_Discovery_of_a_buried_crater_on_the_moon.html".to_owned(),
            local_path: "assets/splash/CH3-VIKRAM-NAVCAM.jpg".to_owned(),
            backdrop_rgb: [18, 18, 20],
            accent_rgb: [176, 164, 144],
        },
        // 15 — Chang'e 4
        SplashSlide {
            photo_id: "CE4-VON-KARMAN".to_owned(),
            mission: "Chang'e 4 · Jan 2019".to_owned(),
            title: "Far-Side Panorama".to_owned(),
            description: "First soft-landing surface panorama from Von Karman Crater on the lunar far side.".to_owned(),
            credit: "CNSA / CLEP".to_owned(),
            official_url: "https://www.cnsa.gov.cn/english/n6465652/n6465653/c6805231/content.html".to_owned(),
            local_path: "assets/splash/CE4-VON-KARMAN.jpg".to_owned(),
            backdrop_rgb: [22, 20, 18],
            accent_rgb: [192, 168, 142],
        },
        // 16 — SLIM
        SplashSlide {
            photo_id: "SLIM-LEV2-SELFIE".to_owned(),
            mission: "SLIM · Jan 2024".to_owned(),
            title: "LEV-2 Lunar Portrait".to_owned(),
            description: "Precision lander SLIM photographed on the surface by deployable rover LEV-2.".to_owned(),
            credit: "JAXA / TOMY / Sony / Doshisha".to_owned(),
            official_url: "https://www.ihub-tansa.jaxa.jp/english/LEV2_en.html".to_owned(),
            local_path: "assets/splash/SLIM-LEV2-SELFIE.jpg".to_owned(),
            backdrop_rgb: [16, 16, 18],
            accent_rgb: [204, 192, 168],
        },
        // 17 — Intuitive Machines IM-1
        SplashSlide {
            photo_id: "IM1-ODYSSEUS-SURFACE".to_owned(),
            mission: "IM-1 Odysseus · Feb 2024".to_owned(),
            title: "Odysseus Surface View".to_owned(),
            description: "Surface imagery from Intuitive Machines' Nova-C lander Odysseus.".to_owned(),
            credit: "Intuitive Machines / NASA".to_owned(),
            official_url: "https://www.nasa.gov/blogs/clps/2024/02/28/nasa-intuitive-machines-share-images-from-the-moon-provide-science-updates/".to_owned(),
            local_path: "assets/splash/IM1-ODYSSEUS-SURFACE.jpg".to_owned(),
            backdrop_rgb: [14, 15, 18],
            accent_rgb: [190, 184, 174],
        },
    ]
}

/// Default vehicle manifest used in the standalone UI preview.
pub fn default_vehicle() -> VehicleManifest {
    VehicleManifest {
        id: "nova-c-im3".to_owned(),
        display_name: "Nova-C IM-3".to_owned(),
        agency_or_operator: "Intuitive Machines".to_owned(),
        dry_mass_kg: 675.0,
        propellant_mass_kg: 860.0,
        payload_mass_kg: 92.0,
        main_engine_thrust_n: 3100.0,
        nozzle_isp_s: 360.0,
        summary: "Methalox lunar lander configured for powered descent to Reiner Gamma.".to_owned(),
    }
}

/// Default landing scenario manifest used in the standalone UI preview.
pub fn default_scenario() -> ScenarioManifest {
    ScenarioManifest {
        id: "reiner-gamma-pdi".to_owned(),
        display_name: "Reiner Gamma Powered Descent".to_owned(),
        target_site: "Reiner Gamma Swirl (Oceanus Procellarum)".to_owned(),
        latitude_deg: 7.5,
        longitude_deg: -59.0,
        epoch_utc: "2026-04-12T18:40:00Z".to_owned(),
        starting_altitude_km: 15.2,
        lighting_summary: "Low morning Sun · 11° elevation · long crater shadows".to_owned(),
    }
}

/// Stage-timed mock loader shared by `BootLoading` and `ScenarioLoading`.
#[derive(Debug, Clone)]
pub struct MockLoader {
    elapsed_s: f32,
    total_duration_s: f32,
    stage_names: Vec<String>,
}

impl MockLoader {
    pub fn boot_default() -> Self {
        Self {
            elapsed_s: 0.0,
            total_duration_s: 14.0,
            stage_names: vec![
                "Detecting display capabilities...".to_owned(),
                "Loading preferences...".to_owned(),
                "Loading mission catalog...".to_owned(),
                "Preparing visual systems...".to_owned(),
                "Starting Cislunar...".to_owned(),
            ],
        }
    }

    pub fn scenario_default() -> Self {
        Self {
            elapsed_s: 0.0,
            total_duration_s: 8.0,
            stage_names: vec![
                "Preparing vehicle & landing site...".to_owned(),
                "Preparing lunar terrain...".to_owned(),
                "Loading surface textures...".to_owned(),
                "Setting up Earth, Sun & stars...".to_owned(),
                "Initializing flight computer...".to_owned(),
                "Finalizing cockpit display...".to_owned(),
            ],
        }
    }
}

impl LoaderHandle for MockLoader {
    fn tick(&mut self, dt_s: f32) {
        self.elapsed_s = (self.elapsed_s + dt_s.max(0.0)).min(self.total_duration_s);
    }

    fn progress(&self) -> LoaderProgress {
        let fraction = if self.total_duration_s <= 0.0 {
            1.0
        } else {
            (self.elapsed_s / self.total_duration_s).clamp(0.0, 1.0)
        };
        let finished = fraction >= 1.0;
        let count = self.stage_names.len().max(1);
        let active_idx = if finished {
            count - 1
        } else {
            ((fraction * count as f32).floor() as usize).min(count - 1)
        };

        let stages = self
            .stage_names
            .iter()
            .enumerate()
            .map(|(i, label)| LoaderStage {
                label: label.clone(),
                completed: finished || i < active_idx,
                active: !finished && i == active_idx,
            })
            .collect();

        let stage_caption = if finished {
            "Ready for launch".to_owned()
        } else {
            self.stage_names[active_idx].clone()
        };

        LoaderProgress {
            fraction,
            stage_caption,
            stages,
            finished,
        }
    }

    fn reset(&mut self) {
        self.elapsed_s = 0.0;
    }
}
