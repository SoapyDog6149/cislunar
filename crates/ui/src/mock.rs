//! Mock loaders, curated public-domain NASA Apollo splash metadata, and default
//! vehicle/scenario manifests for standalone UI preview.

use crate::contracts::{
    LoaderHandle, LoaderProgress, LoaderStage, ScenarioManifest, SplashSlide, VehicleManifest,
};

/// Curated 8-photo Apollo splash sequence matching `docs/splash-photos.md` and
/// `assets/ATTRIBUTION.txt`. All entries are public-domain NASA photographs.
pub fn curated_apollo_slides() -> Vec<SplashSlide> {
    vec![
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
                "Probing GPU adapter & quality tier (detect_tier)".to_owned(),
                "Loading config/settings.toml (schema v1)".to_owned(),
                "Scanning vehicle & scenario manifests".to_owned(),
                "Compiling base UI & look-dev pipelines".to_owned(),
                "Preparing Cislunar shell".to_owned(),
            ],
        }
    }

    pub fn scenario_default() -> Self {
        Self {
            elapsed_s: 0.0,
            total_duration_s: 8.0,
            stage_names: vec![
                "Validating vehicle & scenario manifests".to_owned(),
                "Streaming lunar DEM clipmap rings (L0–L8)".to_owned(),
                "Pre-warming albedo & horizon textures".to_owned(),
                "Initializing ephemeris, Earth & starfield frame".to_owned(),
                "Spinning up 200 Hz 6-DOF sim & MEKF".to_owned(),
                "Finalizing camera & HUD overlay".to_owned(),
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
            "Ready".to_owned()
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
