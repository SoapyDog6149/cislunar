//! Mock loaders, curated full-color orbital & cislunar splash metadata, and
//! default vehicle/scenario catalogs for standalone UI preview.

use crate::contracts::{
    LoaderHandle, LoaderProgress, LoaderStage, ScenarioManifest, SplashSlide, VehicleManifest,
};
use crate::screens::boot::total_slideshow_duration_s;

/// Standard lunar mean radius in kilometers.
pub const LUNAR_RADIUS_KM: f64 = 1737.4;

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

/// Schematic silhouette fallback type used when `assets/vehicles/<id>.png` is absent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VehicleSilhouette {
    NovaC,
    ApolloLm,
    BlueMoon,
    Griffin,
    HakutoR,
    Slim,
}

/// Extended vehicle entry for the Mission Configuration catalog grid.
#[derive(Debug, Clone)]
pub struct VehicleCatalogEntry {
    pub manifest: VehicleManifest,
    /// Backing `crafts/<craft_id>/` folder ID when discovered dynamically.
    pub craft_id: Option<String>,
    pub card_title: String,
    pub vehicle_class: String,
    /// Chemical notation (`CH4/LOX`, `NTO/MMH`, `LH2/LOX`).
    pub propulsion: String,
    pub program: String,
    pub thumbnail_path: String,
    pub silhouette: VehicleSilhouette,
    pub rcs_count: usize,
    pub power_comms_summary: String,
    pub realism_default: String,
    pub rcs_species: String,
    /// Locked pre-launch flight-computer architecture (e.g. "Native 6-DOF FCC", "Yocto Linux (ARM64) + cislunar-fswd").
    pub flight_computer_label: String,
    /// Compact locked FCC badge for craft cards ("NATIVE-FCC", "YOCTO-LINUX", "AGC-VM").
    pub flight_computer_short: String,
    /// Resolved crafts/<id>/model/ path shown in Mission Config.
    pub model_path: String,
    pub texture_count: usize,
    pub rigging_joint_count: usize,
    pub hardware_node_count: usize,
}


fn count_hardware_nodes(pkg: &sim::craft::CraftPackage) -> usize {
    let hw = &pkg.hardware;
    hw.buses.buses.len()
        + hw.electronics.chargers.len()
        + hw.electronics.pv_strings.len()
        + hw.electronics.battery_groups.len()
        + hw.electronics.regulators.len()
        + hw.electronics.sspcs.len()
        + hw.electronics.converters.len()
        + hw.electronics.clocks.len()
        + hw.electronics.supervisors.len()
        + hw.actuators.actuators.len()
        + hw.valves.valves.len()
        + hw.rf_pyro.rf_amps.len()
        + hw.transducers.transducers.len()
        + hw.fdir.rules.len()
}

fn count_model_textures(pkg: &sim::craft::CraftPackage) -> usize {
    let tex_dir = pkg.model_dir_abs.join("textures");
    if tex_dir.is_dir() {
        std::fs::read_dir(&tex_dir)
            .map(|rd| {
                rd.filter_map(|e| e.ok())
                    .filter(|e| {
                        e.path()
                            .extension()
                            .and_then(|x| x.to_str())
                            .is_some_and(|ext| {
                                matches!(
                                    ext.to_ascii_lowercase().as_str(),
                                    "png" | "jpg" | "jpeg" | "ktx2" | "basis"
                                )
                            })
                    })
                    .count()
            })
            .unwrap_or(0)
    } else {
        0
    }
}

impl VehicleCatalogEntry {
    /// Build a Mission Configuration catalog entry directly from a discovered `crafts/<id>/` package.
    pub fn from_craft_package(pkg: &sim::craft::CraftPackage) -> Self {
        let m = &pkg.manifest;
        let s = &pkg.systems;
        let total_prop_kg: f64 = s
            .tanks
            .iter()
            .filter(|t| t.role == "main_ox" || t.role == "main_fuel" || t.role == "aux")
            .map(|t| t.initial_mass_kg + t.initial_vapor_kg)
            .sum();
        let solar_area_m2: f64 = s.solar_panels.iter().map(|p| p.area_m2).sum();
        let has_tracking = s.solar_panels.iter().any(|p| p.sun_tracking);
        let has_rw = !s.reaction_wheels.is_empty();
        let power_comms_summary = format!(
            "{:.1}m² {}Solar · {:.0}Wh · HGA {:.0}dBi{}",
            solar_area_m2,
            if has_tracking { "Trk " } else { "" },
            s.battery.nominal_wh,
            s.comms.hga_gain_dbi,
            if has_rw {
                format!(" · {} RW", s.reaction_wheels.len())
            } else {
                String::new()
            }
        );
        let thumbnail_path = pkg
            .thumbnail_abs
            .as_ref()
            .map(|p| p.to_string_lossy().into_owned())
            .unwrap_or_else(|| format!("crafts/{}/thumbnail.png", m.id));
        let silhouette = if m.id.contains("nova") {
            VehicleSilhouette::NovaC
        } else if m.id.contains("apollo") {
            VehicleSilhouette::ApolloLm
        } else if m.id.contains("blue") {
            VehicleSilhouette::BlueMoon
        } else if m.id.contains("griffin") {
            VehicleSilhouette::Griffin
        } else if m.id.contains("hakuto") {
            VehicleSilhouette::HakutoR
        } else {
            VehicleSilhouette::Slim
        };
        let card_title = if m.id == "nova_c" {
            "Nova-C".to_owned()
        } else if m.id == "nova_c_yocto" {
            "Nova-C (Yocto)".to_owned()
        } else {
            m.display_name.clone()
        };
        Self {
            manifest: VehicleManifest {
                id: m.id.clone(),
                display_name: m.display_name.clone(),
                agency_or_operator: if m.agency.is_empty() {
                    "Custom".to_owned()
                } else {
                    m.agency.clone()
                },
                dry_mass_kg: m.dry_mass_kg,
                propellant_mass_kg: total_prop_kg,
                payload_mass_kg: m.payload_mass_kg,
                main_engine_thrust_n: s.engine.max_thrust_n,
                nozzle_isp_s: s.engine.isp_s,
                summary: m.summary.clone(),
            },
            craft_id: Some(m.id.clone()),
            card_title,
            vehicle_class: if m.vehicle_class.is_empty() {
                "Commercial Lander".to_owned()
            } else {
                m.vehicle_class.clone()
            },
            propulsion: if m.propulsion_label.is_empty() {
                "CH4/LOX".to_owned()
            } else {
                m.propulsion_label.clone()
            },
            program: if m.program.is_empty() {
                "CLPS".to_owned()
            } else {
                m.program.clone()
            },
            thumbnail_path,
            silhouette,
            rcs_count: s.rcs_thrusters.len(),
            power_comms_summary,
            realism_default: m.default_realism.clone(),
            rcs_species: pkg.systems.rcs_propulsion.species.clone(),
            flight_computer_label: pkg.flight_computer.backend.label().to_owned(),
            flight_computer_short: pkg.flight_computer.backend.short_label().to_owned(),
            model_path: format!("crafts/{}/model/", m.id),
            texture_count: count_model_textures(pkg),
            rigging_joint_count: pkg.rigging.joints.len(),
            hardware_node_count: count_hardware_nodes(pkg),
        }
    }

    /// Starting ideal delta-V (m/s) via the Tsiolkovsky rocket equation.
    pub fn starting_delta_v_mps(&self) -> f64 {
        const G0: f64 = 9.80665;
        let m_dry = (self.manifest.dry_mass_kg + self.manifest.payload_mass_kg).max(1.0);
        let m_wet = m_dry + self.manifest.propellant_mass_kg.max(0.0);
        G0 * self.manifest.nozzle_isp_s * (m_wet / m_dry).ln()
    }
}

/// Catalog of lunar landers shown on the Mission Configuration screen.
pub fn catalog_vehicles() -> Vec<VehicleCatalogEntry> {
    vec![
        VehicleCatalogEntry {
            manifest: default_vehicle(),
            craft_id: Some("nova_c".to_owned()),
            card_title: "Nova-C".to_owned(),
            vehicle_class: "Commercial Lander".to_owned(),
            propulsion: "CH4/LOX".to_owned(),
            program: "CLPS".to_owned(),
            thumbnail_path: "crafts/nova_c/thumbnail.png".to_owned(),
            silhouette: VehicleSilhouette::NovaC,
            rcs_count: 16,
            power_comms_summary: "2.0m² Solar · 4200Wh · HGA 29dBi".to_owned(),
            realism_default: "Realistic".to_owned(),
            rcs_species: "GHe".to_owned(),
            flight_computer_label: "Native 6-DOF FCC".to_owned(),
            flight_computer_short: "NATIVE-FCC".to_owned(),
        model_path: String::new(),
        texture_count: 0,
        rigging_joint_count: 0,
        hardware_node_count: 0,
        },
        VehicleCatalogEntry {
            manifest: VehicleManifest {
                id: "apollo-lm-descent".to_owned(),
                display_name: "Apollo LM (Descent)".to_owned(),
                agency_or_operator: "NASA / Grumman".to_owned(),
                dry_mass_kg: 4280.0,
                propellant_mass_kg: 10820.0,
                payload_mass_kg: 210.0,
                main_engine_thrust_n: 45040.0,
                nozzle_isp_s: 311.0,
                summary: "Crewed two-stage lunar module descent configuration.".to_owned(),
            },
            craft_id: None,
            card_title: "Apollo LM (Descent)".to_owned(),
            vehicle_class: "Crewed Lander".to_owned(),
            propulsion: "NTO/MMH".to_owned(),
            program: "Apollo".to_owned(),
            thumbnail_path: "assets/vehicles/apollo-lm-descent.png".to_owned(),
            silhouette: VehicleSilhouette::ApolloLm,
            rcs_count: 16,
            power_comms_summary: "AgZn Batteries · S-Band Steerable".to_owned(),
            realism_default: "Realistic".to_owned(),
            rcs_species: "MMH/NTO".to_owned(),
            flight_computer_label: "AGC-style VM".to_owned(),
            flight_computer_short: "AGC-VM".to_owned(),
        model_path: String::new(),
        texture_count: 0,
        rigging_joint_count: 0,
        hardware_node_count: 0,
        },
        VehicleCatalogEntry {
            manifest: VehicleManifest {
                id: "blue-moon-mk1".to_owned(),
                display_name: "Blue Moon Mk1".to_owned(),
                agency_or_operator: "Blue Origin".to_owned(),
                dry_mass_kg: 4500.0,
                propellant_mass_kg: 16500.0,
                payload_mass_kg: 3000.0,
                main_engine_thrust_n: 45000.0,
                nozzle_isp_s: 450.0,
                summary: "High-capacity uncrewed hydrolox cargo lander.".to_owned(),
            },
            craft_id: None,
            card_title: "Blue Moon Mk1".to_owned(),
            vehicle_class: "Cargo Lander".to_owned(),
            propulsion: "LH2/LOX".to_owned(),
            program: "CLPS".to_owned(),
            thumbnail_path: "assets/vehicles/blue-moon-mk1.png".to_owned(),
            silhouette: VehicleSilhouette::BlueMoon,
            rcs_count: 16,
            power_comms_summary: "Fuel Cell + Solar · X/Ka-Band".to_owned(),
            realism_default: "Realistic".to_owned(),
            rcs_species: "GOX/GH2".to_owned(),
            flight_computer_label: "Native 6-DOF FCC".to_owned(),
            flight_computer_short: "NATIVE-FCC".to_owned(),
        model_path: String::new(),
        texture_count: 0,
        rigging_joint_count: 0,
        hardware_node_count: 0,
        },
        VehicleCatalogEntry {
            manifest: VehicleManifest {
                id: "astrobotic-griffin".to_owned(),
                display_name: "Griffin".to_owned(),
                agency_or_operator: "Astrobotic".to_owned(),
                dry_mass_kg: 1850.0,
                propellant_mass_kg: 3900.0,
                payload_mass_kg: 625.0,
                main_engine_thrust_n: 15500.0,
                nozzle_isp_s: 318.0,
                summary: "Medium-class hypergolic rover delivery lander.".to_owned(),
            },
            craft_id: None,
            card_title: "Griffin".to_owned(),
            vehicle_class: "Cargo Lander".to_owned(),
            propulsion: "NTO/MMH".to_owned(),
            program: "CLPS".to_owned(),
            thumbnail_path: "assets/vehicles/astrobotic-griffin.png".to_owned(),
            silhouette: VehicleSilhouette::Griffin,
            rcs_count: 12,
            power_comms_summary: "Body Solar · X-Band HGA".to_owned(),
            realism_default: "Realistic".to_owned(),
            rcs_species: "MMH/NTO".to_owned(),
            flight_computer_label: "Native 6-DOF FCC".to_owned(),
            flight_computer_short: "NATIVE-FCC".to_owned(),
        model_path: String::new(),
        texture_count: 0,
        rigging_joint_count: 0,
        hardware_node_count: 0,
        },
        VehicleCatalogEntry {
            manifest: VehicleManifest {
                id: "hakuto-r-m1".to_owned(),
                display_name: "Hakuto-R M1".to_owned(),
                agency_or_operator: "ispace".to_owned(),
                dry_mass_kg: 340.0,
                propellant_mass_kg: 660.0,
                payload_mass_kg: 30.0,
                main_engine_thrust_n: 400.0,
                nozzle_isp_s: 315.0,
                summary: "Compact commercial micro-lander for polar and mare payloads.".to_owned(),
            },
            craft_id: None,
            card_title: "Hakuto-R M1".to_owned(),
            vehicle_class: "Micro Lander".to_owned(),
            propulsion: "NTO/MMH".to_owned(),
            program: "Commercial".to_owned(),
            thumbnail_path: "assets/vehicles/hakuto-r-m1.png".to_owned(),
            silhouette: VehicleSilhouette::HakutoR,
            rcs_count: 6,
            power_comms_summary: "Wrap Solar · X-Band MGA".to_owned(),
            realism_default: "Realistic".to_owned(),
            rcs_species: "N2H4".to_owned(),
            flight_computer_label: "Native 6-DOF FCC".to_owned(),
            flight_computer_short: "NATIVE-FCC".to_owned(),
        model_path: String::new(),
        texture_count: 0,
        rigging_joint_count: 0,
        hardware_node_count: 0,
        },
        VehicleCatalogEntry {
            manifest: VehicleManifest {
                id: "jaxa-slim".to_owned(),
                display_name: "SLIM".to_owned(),
                agency_or_operator: "JAXA".to_owned(),
                dry_mass_kg: 210.0,
                propellant_mass_kg: 520.0,
                payload_mass_kg: 15.0,
                main_engine_thrust_n: 1000.0,
                nozzle_isp_s: 320.0,
                summary: "Precision pinpoint demonstrator with vision-based navigation.".to_owned(),
            },
            craft_id: None,
            card_title: "SLIM".to_owned(),
            vehicle_class: "Precision Lander".to_owned(),
            propulsion: "NTO/MMH".to_owned(),
            program: "JAXA".to_owned(),
            thumbnail_path: "assets/vehicles/jaxa-slim.png".to_owned(),
            silhouette: VehicleSilhouette::Slim,
            rcs_count: 12,
            power_comms_summary: "Thin-Film Solar · S-Band".to_owned(),
            realism_default: "Realistic".to_owned(),
            rcs_species: "N2H4".to_owned(),
            flight_computer_label: "Native 6-DOF FCC".to_owned(),
            flight_computer_short: "NATIVE-FCC".to_owned(),
        model_path: String::new(),
        texture_count: 0,
        rigging_joint_count: 0,
        hardware_node_count: 0,
        },
    ]
}

/// Landing site catalog entry for Mission Configuration.
#[derive(Debug, Clone)]
pub struct LandingSiteEntry {
    pub id: &'static str,
    pub name: &'static str,
    pub region: &'static str,
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    pub terrain_class: &'static str,
    pub backdrop_photo_path: &'static str,
    pub short_coords: &'static str,
}

/// Curated lunar landing sites matching the Mission Configuration specification.
pub fn catalog_sites() -> Vec<LandingSiteEntry> {
    vec![
        LandingSiteEntry {
            id: "RG-01",
            name: "Reiner Gamma (Nominal)",
            region: "Oceanus Procellarum",
            latitude_deg: 7.50,
            longitude_deg: -58.90,
            terrain_class: "Swirl / Mare",
            backdrop_photo_path: "assets/splash/AS10-27-3908.jpg",
            short_coords: "7.50°N 58.90°W",
        },
        LandingSiteEntry {
            id: "RG-02",
            name: "Reiner Gamma North (Off-Site)",
            region: "Oceanus Procellarum",
            latitude_deg: 8.20,
            longitude_deg: -58.90,
            terrain_class: "Cratered Mare",
            backdrop_photo_path: "assets/splash/AS10-27-3908.jpg",
            short_coords: "8.20°N 58.90°W",
        },
        LandingSiteEntry {
            id: "MM-01",
            name: "Malapert Massif",
            region: "South Pole Highland",
            latitude_deg: -84.90,
            longitude_deg: 0.00,
            terrain_class: "Polar Ridge",
            backdrop_photo_path: "assets/splash/AS16-120-19242.jpg",
            short_coords: "84.90°S 0.00°E",
        },
        LandingSiteEntry {
            id: "SR-01",
            name: "Shackleton Rim",
            region: "South Pole Rim",
            latitude_deg: -89.67,
            longitude_deg: 0.00,
            terrain_class: "Crater Rim",
            backdrop_photo_path: "assets/splash/AS11-44-6551.jpg",
            short_coords: "89.67°S 0.00°E",
        },
        LandingSiteEntry {
            id: "NC-01",
            name: "Nobile Crater Rim",
            region: "South Pole Highland",
            latitude_deg: -85.20,
            longitude_deg: 53.50,
            terrain_class: "High-Relief Rim",
            backdrop_photo_path: "assets/splash/AS16-120-19242.jpg",
            short_coords: "85.20°S 53.50°E",
        },
        LandingSiteEntry {
            id: "MT-01",
            name: "Mare Tranquillitatis",
            region: "Equatorial Mare",
            latitude_deg: 0.67,
            longitude_deg: 23.47,
            terrain_class: "Flat Mare",
            backdrop_photo_path: "assets/splash/AS11-44-6665.jpg",
            short_coords: "0.67°N 23.47°E",
        },
        LandingSiteEntry {
            id: "TC-01",
            name: "Tycho Crater",
            region: "Southern Highlands",
            latitude_deg: -43.31,
            longitude_deg: -11.36,
            terrain_class: "Central Peak",
            backdrop_photo_path: "assets/splash/AS16-120-19242.jpg",
            short_coords: "43.31°S 11.36°W",
        },
        LandingSiteEntry {
            id: "SB-01",
            name: "Schrödinger Basin",
            region: "Far-Side Basin",
            latitude_deg: -75.00,
            longitude_deg: 132.40,
            terrain_class: "Impact Basin",
            backdrop_photo_path: "assets/splash/AS11-44-6548.jpg",
            short_coords: "75.00°S 132.40°E",
        },
    ]
}

/// Historical UTC epoch preset for Mission Configuration.
#[derive(Debug, Clone, Copy)]
pub struct EpochPreset {
    pub label: &'static str,
    pub year: i32,
    pub month: u32,
    pub day: u32,
    pub hour: u32,
    pub minute: u32,
}

pub fn epoch_presets() -> Vec<EpochPreset> {
    vec![
        EpochPreset {
            label: "IM-3 Reiner Gamma · 2026-03-14 04:12 UTC",
            year: 2026,
            month: 3,
            day: 14,
            hour: 4,
            minute: 12,
        },
        EpochPreset {
            label: "Artemis II Flyby · 2026-04-06 18:00 UTC",
            year: 2026,
            month: 4,
            day: 6,
            hour: 18,
            minute: 0,
        },
        EpochPreset {
            label: "Apollo 11 PDI · 1969-07-20 20:05 UTC",
            year: 1969,
            month: 7,
            day: 20,
            hour: 20,
            minute: 5,
        },
        EpochPreset {
            label: "Apollo 17 PDI · 1972-12-11 19:43 UTC",
            year: 1972,
            month: 12,
            day: 11,
            hour: 19,
            minute: 43,
        },
        EpochPreset {
            label: "Chang'e 4 · 2019-01-03 02:15 UTC",
            year: 2019,
            month: 1,
            day: 3,
            hour: 2,
            minute: 15,
        },
        EpochPreset {
            label: "IM-1 Odysseus · 2024-02-22 23:11 UTC",
            year: 2024,
            month: 2,
            day: 22,
            hour: 23,
            minute: 11,
        },
    ]
}

/// Keplerian orbital elements synced with apoapsis/periapsis altitudes.
#[derive(Debug, Clone, Copy)]
pub struct OrbitalElements {
    pub apoapsis_alt_km: f64,
    pub periapsis_alt_km: f64,
    pub semi_major_axis_km: f64,
    pub eccentricity: f64,
    pub inclination_deg: f64,
    pub raan_deg: f64,
    pub arg_periapsis_deg: f64,
    pub true_anomaly_deg: f64,
}

impl Default for OrbitalElements {
    fn default() -> Self {
        let mut el = Self {
            apoapsis_alt_km: 120.0,
            periapsis_alt_km: 100.0,
            semi_major_axis_km: 0.0,
            eccentricity: 0.0,
            inclination_deg: 90.0,
            raan_deg: 0.0,
            arg_periapsis_deg: 0.0,
            true_anomaly_deg: 0.0,
        };
        el.sync_from_apsides();
        el
    }
}

impl OrbitalElements {
    /// Update `(a, e)` from `(apoapsis_alt_km, periapsis_alt_km)`.
    pub fn sync_from_apsides(&mut self) {
        self.periapsis_alt_km = self.periapsis_alt_km.max(0.0);
        if self.apoapsis_alt_km < self.periapsis_alt_km {
            self.apoapsis_alt_km = self.periapsis_alt_km;
        }
        let rp = LUNAR_RADIUS_KM + self.periapsis_alt_km;
        let ra = LUNAR_RADIUS_KM + self.apoapsis_alt_km;
        self.semi_major_axis_km = 0.5 * (ra + rp);
        self.eccentricity = if ra + rp > 0.0 {
            ((ra - rp) / (ra + rp)).clamp(0.0, 0.99)
        } else {
            0.0
        };
    }

    /// Update `(apoapsis_alt_km, periapsis_alt_km)` from `(a, e)`.
    pub fn sync_from_ae(&mut self) {
        self.eccentricity = self.eccentricity.clamp(0.0, 0.95);
        let min_a = LUNAR_RADIUS_KM / (1.0 - self.eccentricity).max(0.05);
        if self.semi_major_axis_km < min_a {
            self.semi_major_axis_km = min_a;
        }
        let rp = self.semi_major_axis_km * (1.0 - self.eccentricity);
        let ra = self.semi_major_axis_km * (1.0 + self.eccentricity);
        self.periapsis_alt_km = (rp - LUNAR_RADIUS_KM).max(0.0);
        self.apoapsis_alt_km = (ra - LUNAR_RADIUS_KM).max(self.periapsis_alt_km);
    }
}

/// Selectable starting mission phase in Mission Configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StartPhase {
    SpawnInOrbit,
    Poi120km,
    Pdi15km,
    HighGate,
    LowGate,
    TerminalHover,
}

impl StartPhase {
    pub const ALL: [StartPhase; 6] = [
        StartPhase::SpawnInOrbit,
        StartPhase::Poi120km,
        StartPhase::Pdi15km,
        StartPhase::HighGate,
        StartPhase::LowGate,
        StartPhase::TerminalHover,
    ];

    pub fn label(self) -> &'static str {
        match self {
            StartPhase::SpawnInOrbit => "Spawn in Orbit",
            StartPhase::Poi120km => "POI 120 km Orbit",
            StartPhase::Pdi15km => "PDI 15 km Approach",
            StartPhase::HighGate => "High Gate 2.5 km",
            StartPhase::LowGate => "Low Gate 150 m",
            StartPhase::TerminalHover => "Terminal Hover 50 m",
        }
    }

    pub fn short_label(self) -> &'static str {
        match self {
            StartPhase::SpawnInOrbit => "Orbit",
            StartPhase::Poi120km => "POI 120 km",
            StartPhase::Pdi15km => "PDI 15 km",
            StartPhase::HighGate => "High Gate 2.5 km",
            StartPhase::LowGate => "Low Gate 150 m",
            StartPhase::TerminalHover => "Hover 50 m",
        }
    }

    pub fn altitude_km(self) -> f64 {
        match self {
            StartPhase::SpawnInOrbit => 100.0,
            StartPhase::Poi120km => 120.0,
            StartPhase::Pdi15km => 15.0,
            StartPhase::HighGate => 2.5,
            StartPhase::LowGate => 0.15,
            StartPhase::TerminalHover => 0.05,
        }
    }
}

/// Default vehicle manifest used in the standalone UI preview.
pub fn default_vehicle() -> VehicleManifest {
    VehicleManifest {
        id: "nova-c-im3".to_owned(),
        display_name: "Nova-C".to_owned(),
        agency_or_operator: "Intuitive Machines".to_owned(),
        dry_mass_kg: 940.0,
        propellant_mass_kg: 860.0,
        payload_mass_kg: 92.0,
        main_engine_thrust_n: 4000.0,
        nozzle_isp_s: 335.0,
        summary: "Methalox lunar lander configured for powered descent to Reiner Gamma.".to_owned(),
    }
}

/// Default landing scenario manifest used in the standalone UI preview.
pub fn default_scenario() -> ScenarioManifest {
    ScenarioManifest {
        id: "reiner-gamma-pdi".to_owned(),
        display_name: "Reiner Gamma Powered Descent".to_owned(),
        target_site: "Reiner Gamma (Oceanus Procellarum)".to_owned(),
        latitude_deg: 7.50,
        longitude_deg: -58.90,
        epoch_utc: "2026-03-14 04:12 UTC".to_owned(),
        epoch_jd_utc: sim::ephemeris::SimEpoch::parse_utc_iso("2026-03-14 04:12 UTC")
            .map(|e| e.epoch_jd_utc),
        illum_manual_override: false,
        solar_elevation_deg: 8.4,
        starting_altitude_km: 15.0,
        lighting_summary: "Low Sun · 8.4° Grazing".to_owned(),
        start_phase_id: "pdi".to_owned(),
        apoapsis_alt_km: 120.0,
        periapsis_alt_km: 100.0,
        inclination_deg: 28.5,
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
        let slide_count = curated_apollo_slides().len();
        Self {
            elapsed_s: 0.0,
            total_duration_s: total_slideshow_duration_s(slide_count),
            stage_names: vec![
                "Detecting display capabilities...".to_owned(),
                "Initializing graphics pipelines...".to_owned(),
                "Loading preferences & keybindings...".to_owned(),
                "Scanning vehicle catalog...".to_owned(),
                "Indexing lunar landing sites...".to_owned(),
                "Loading planetary ephemeris...".to_owned(),
                "Calibrating lighting & atmosphere shaders...".to_owned(),
                "Preparing flight dynamics kernels...".to_owned(),
                "Building UI shell & fonts...".to_owned(),
                "Starting Cislunar...".to_owned(),
            ],
        }
    }

    pub fn scenario_default() -> Self {
        Self {
            elapsed_s: 0.0,
            total_duration_s: 8.0,
            stage_names: vec![
                "Building lunar terrain clipmaps...".to_owned(),
                "Initializing spacecraft dynamics...".to_owned(),
                "Loading ephemeris & solar lighting...".to_owned(),
                "Setting up Earth, Sun & starfield...".to_owned(),
                "Starting flight computer...".to_owned(),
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
            "Ready — entering descent view".to_owned()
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
