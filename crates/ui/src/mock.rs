//! Mock loaders, curated full-color orbital & cislunar splash metadata, and
//! default vehicle/scenario manifests for standalone UI preview.

use crate::contracts::{
    LoaderHandle, LoaderProgress, LoaderStage, ScenarioManifest, SplashSlide, VehicleManifest,
};

/// Curated 19-photo full-color orbital & cislunar splash sequence matching
/// `docs/splash-photos.md` and `assets/ATTRIBUTION.txt`.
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
        // 1 — Apollo 10
        SplashSlide {
            photo_id: "AS10-34-5162".to_owned(),
            mission: "Apollo 10 · May 1969".to_owned(),
            title: "Color Earthrise".to_owned(),
            description: "Color Earthrise photographed from lunar orbit during the Apollo 10 dress rehearsal.".to_owned(),
            credit: "NASA / NTRS · Public Domain".to_owned(),
            official_url: "https://ntrs.nasa.gov/api/citations/19710018395/downloads/19710018395.pdf".to_owned(),
            local_path: "assets/splash/AS10-34-5162.jpg".to_owned(),
            backdrop_rgb: [10, 16, 30],
            accent_rgb: [82, 146, 216],
        },
        // 2 — Apollo 11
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
        // 3 — Apollo 11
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
        // 4 — Apollo 12
        SplashSlide {
            photo_id: "AS12-51-7507".to_owned(),
            mission: "Apollo 12 · Nov 1969".to_owned(),
            title: "LM Intrepid in Lunar Orbit".to_owned(),
            description: "Apollo 12 Lunar Module Intrepid in landing configuration photographed from the CSM.".to_owned(),
            credit: "NASA · Public Domain".to_owned(),
            official_url: "https://www.nasa.gov/gallery/apollo-12/".to_owned(),
            local_path: "assets/splash/AS12-51-7507.jpg".to_owned(),
            backdrop_rgb: [12, 14, 18],
            accent_rgb: [192, 176, 144],
        },
        // 5 — Apollo 16
        SplashSlide {
            photo_id: "AS16-120-19187".to_owned(),
            mission: "Apollo 16 · Apr 1972".to_owned(),
            title: "Apollo 16 Earthrise".to_owned(),
            description: "Handheld Hasselblad color Earthrise captured from Apollo 16 in lunar orbit.".to_owned(),
            credit: "NASA / JSC · Public Domain".to_owned(),
            official_url: "https://eol.jsc.nasa.gov/SearchPhotos/PhotoIdSets/PhotoIdSets.pl?set=EarthDisc&view=1".to_owned(),
            local_path: "assets/splash/AS16-120-19187.jpg".to_owned(),
            backdrop_rgb: [8, 12, 24],
            accent_rgb: [90, 150, 224],
        },
        // 6 — Apollo 10
        SplashSlide {
            photo_id: "AS10-34-5112".to_owned(),
            mission: "Apollo 10 · May 1969".to_owned(),
            title: "LM Snoopy Approaching CSM".to_owned(),
            description: "Apollo 10 LM Snoopy approaching CSM Charlie Brown in lunar orbit (70mm color).".to_owned(),
            credit: "NASA / JSC · Public Domain".to_owned(),
            official_url: "https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS10&roll=34&frame=5112".to_owned(),
            local_path: "assets/splash/AS10-34-5112.jpg".to_owned(),
            backdrop_rgb: [10, 12, 18],
            accent_rgb: [188, 174, 142],
        },
        // 7 — Apollo 11
        SplashSlide {
            photo_id: "AS11-44-6665".to_owned(),
            mission: "Apollo 11 · Jul 1969".to_owned(),
            title: "Full Nearside of the Moon".to_owned(),
            description: "Full nearside of the Moon from 10,000 nmi during trans-Earth coast.".to_owned(),
            credit: "NASA / JSC · Public Domain".to_owned(),
            official_url: "https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS11&roll=44&frame=6665".to_owned(),
            local_path: "assets/splash/AS11-44-6665.jpg".to_owned(),
            backdrop_rgb: [8, 10, 14],
            accent_rgb: [176, 178, 184],
        },
        // 8 — Apollo 10
        SplashSlide {
            photo_id: "AS10-27-3908".to_owned(),
            mission: "Apollo 10 · May 1969".to_owned(),
            title: "Central Bay & Bruce Crater".to_owned(),
            description: "Lunar nearside looking westward across Central Bay and Bruce crater at low sun angle.".to_owned(),
            credit: "NASA / JSC · Public Domain".to_owned(),
            official_url: "https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS10&roll=27&frame=3908".to_owned(),
            local_path: "assets/splash/AS10-27-3908.jpg".to_owned(),
            backdrop_rgb: [10, 11, 16],
            accent_rgb: [164, 160, 152],
        },
        // 9 — Apollo 16
        SplashSlide {
            photo_id: "AS16-120-19242".to_owned(),
            mission: "Apollo 16 · Apr 1972".to_owned(),
            title: "Bullialdus Crater".to_owned(),
            description: "70mm orbital view featuring Bullialdus Crater.".to_owned(),
            credit: "NASA / JSC · Public Domain".to_owned(),
            official_url: "https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS16&roll=120&frame=19242".to_owned(),
            local_path: "assets/splash/AS16-120-19242.jpg".to_owned(),
            backdrop_rgb: [10, 12, 16],
            accent_rgb: [170, 168, 162],
        },
        // 10 — Apollo 17
        SplashSlide {
            photo_id: "AS17-145-22257".to_owned(),
            mission: "Apollo 17 · Dec 1972".to_owned(),
            title: "CSM SIM Bay Inspection".to_owned(),
            description: "Command/Service Module in lunar orbit viewed from LM during SIM bay inspection.".to_owned(),
            credit: "NASA / JSC · Public Domain".to_owned(),
            official_url: "https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS17&roll=145&frame=22257".to_owned(),
            local_path: "assets/splash/AS17-145-22257.jpg".to_owned(),
            backdrop_rgb: [8, 10, 16],
            accent_rgb: [184, 180, 168],
        },
        // 11 — Apollo 8
        SplashSlide {
            photo_id: "AS08-14-2384".to_owned(),
            mission: "Apollo 8 · Dec 1968".to_owned(),
            title: "Earthrise (Second Frame)".to_owned(),
            description: "Apollo 8 second color Earthrise frame over the lunar horizon.".to_owned(),
            credit: "NASA / JSC · Public Domain".to_owned(),
            official_url: "https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS08&roll=14&frame=2384".to_owned(),
            local_path: "assets/splash/AS08-14-2384.jpg".to_owned(),
            backdrop_rgb: [10, 18, 34],
            accent_rgb: [72, 134, 214],
        },
        // 12 — Apollo 11
        SplashSlide {
            photo_id: "AS11-44-6548".to_owned(),
            mission: "Apollo 11 · Jul 1969".to_owned(),
            title: "Earthrise Above Lunar Horizon".to_owned(),
            description: "Apollo 11 Earthrise above the lunar horizon over Mare Smythii.".to_owned(),
            credit: "NASA / JSC · Public Domain".to_owned(),
            official_url: "https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS11&roll=44&frame=6548".to_owned(),
            local_path: "assets/splash/AS11-44-6548.jpg".to_owned(),
            backdrop_rgb: [10, 14, 24],
            accent_rgb: [108, 150, 212],
        },
        // 13 — Apollo 15
        SplashSlide {
            photo_id: "AS15-88-11963".to_owned(),
            mission: "Apollo 15 · Aug 1971".to_owned(),
            title: "CSM Endeavour SIM Bay".to_owned(),
            description: "Apollo 15 Command/Service Module Endeavour SIM bay viewed from the Lunar Module.".to_owned(),
            credit: "NASA / JSC · Public Domain".to_owned(),
            official_url: "https://eol.jsc.nasa.gov/SearchPhotos/photo.pl?mission=AS15&roll=88&frame=11963".to_owned(),
            local_path: "assets/splash/AS15-88-11963.jpg".to_owned(),
            backdrop_rgb: [10, 12, 18],
            accent_rgb: [182, 178, 170],
        },
        // 14 — Apollo 17
        SplashSlide {
            photo_id: "AS17-145-22254".to_owned(),
            mission: "Apollo 17 · Dec 1972".to_owned(),
            title: "CSM America in Lunar Orbit".to_owned(),
            description: "Apollo 17 CSM America with exposed SIM bay photographed from LM Challenger.".to_owned(),
            credit: "NASA / JSC · Public Domain".to_owned(),
            official_url: "https://images.nasa.gov/details/as17-145-22254".to_owned(),
            local_path: "assets/splash/AS17-145-22254.jpg".to_owned(),
            backdrop_rgb: [8, 10, 16],
            accent_rgb: [186, 182, 172],
        },
        // 15 — Apollo 16
        SplashSlide {
            photo_id: "AS16-113-18294".to_owned(),
            mission: "Apollo 16 · Apr 1972".to_owned(),
            title: "CSM Casper in Lunar Orbit".to_owned(),
            description: "Apollo 16 CSM Casper over Dufay B and Valier craters seen from LM Orion.".to_owned(),
            credit: "NASA / JSC · Public Domain".to_owned(),
            official_url: "https://www.lpi.usra.edu/resources/apollo/frame/?AS16-113-18294".to_owned(),
            local_path: "assets/splash/AS16-113-18294.jpg".to_owned(),
            backdrop_rgb: [10, 12, 16],
            accent_rgb: [176, 174, 168],
        },
        // 16 — Artemis I
        SplashSlide {
            photo_id: "ARTEMIS-I-EARTHSET".to_owned(),
            mission: "Artemis I · Nov 2022".to_owned(),
            title: "Artemis I Earthset".to_owned(),
            description: "Orion on the left, the Moon on the right, and Earth setting just below the lunar limb.".to_owned(),
            credit: "NASA · Public Domain".to_owned(),
            official_url: "https://www.planetary.org/space-images/artemis-1-earthset".to_owned(),
            local_path: "assets/splash/ARTEMIS-I-EARTHSET.jpg".to_owned(),
            backdrop_rgb: [6, 10, 18],
            accent_rgb: [110, 158, 224],
        },
        // 17 — Artemis II
        SplashSlide {
            photo_id: "art002e009288".to_owned(),
            mission: "Artemis II · Apr 2026".to_owned(),
            title: "Artemis II Earthset".to_owned(),
            description: "Blue Earth setting behind cratered lunar terrain near Ohm crater during Artemis II flyby.".to_owned(),
            credit: "NASA / JSC · Public Domain".to_owned(),
            official_url: "https://images.nasa.gov/details/art002e009288".to_owned(),
            local_path: "assets/splash/art002e009288.jpg".to_owned(),
            backdrop_rgb: [6, 10, 20],
            accent_rgb: [96, 156, 226],
        },
        // 18 — Hakuto-R M1
        SplashSlide {
            photo_id: "HAKUTO-R-M1-EARTHRISE".to_owned(),
            mission: "Hakuto-R M1 · Apr 2023".to_owned(),
            title: "Hakuto-R M1 Earthrise".to_owned(),
            description: "Lunar Earthrise during the hybrid solar eclipse captured from ~100 km orbit.".to_owned(),
            credit: "ispace".to_owned(),
            official_url: "https://www.space.com/moon-earth-shadow-solar-eclipse-landing-ispace".to_owned(),
            local_path: "assets/splash/HAKUTO-R-M1-EARTHRISE.jpg".to_owned(),
            backdrop_rgb: [6, 8, 14],
            accent_rgb: [120, 162, 220],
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
