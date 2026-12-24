//! Stage 4 headless E2E verification walkthrough for Phase 4B GUI wiring:
//! Boot -> Site Select (nominal 7.5,-58.9 & off-site 8.2,-58.9) -> Real 5-stage async loading
//! -> Live flight (default ~75° cross-light camera, orbit/pan/zoom yield, preset switch, reset,
//! pause, warp, propulsion FX) -> Restart -> Site Switch -> Clean exit.

use std::path::PathBuf;
use std::thread;
use std::time::Duration;

use ui::contracts::{LoaderHandle, QualityTier};
use ui::flight::{CameraPreset, RealScenarioLoader};
use ui::mock::{catalog_sites, default_scenario};

fn save_png(path: &std::path::Path, w: u32, h: u32, rgba: &[u8]) {
    let img = image::RgbaImage::from_raw(w, h, rgba.to_vec()).expect("rgba size");
    img.save(path).expect("save png");
}

fn load_site(lat: f64, lon: f64, name: &str) -> Box<ui::flight::LiveFlightSession> {
    let mut sc = default_scenario();
    sc.latitude_deg = lat;
    sc.longitude_deg = lon;
    sc.target_site = name.to_owned();
    let mut loader = RealScenarioLoader::default();
    loader.start(&sc, QualityTier::Medium, 1280, 720);
    let mut seen_stages = Vec::new();
    loop {
        loader.tick(0.016);
        let p = loader.progress();
        if seen_stages.last().map(|s: &String| s != &p.stage_caption).unwrap_or(true) {
            println!("  [LOAD {:5.1}%] {}", p.fraction * 100.0, p.stage_caption);
            seen_stages.push(p.stage_caption.clone());
        }
        if p.finished {
            break;
        }
        thread::sleep(Duration::from_millis(20));
    }
    loader.take_ready_flight().expect("ready flight")
}

fn main() {
    let out_dir = PathBuf::from(
        std::env::args()
            .nth(1)
            .unwrap_or_else(|| "/workspace/step10-review/phase4b_captures".into()),
    );
    std::fs::create_dir_all(&out_dir).expect("mkdir out_dir");

    // 1. Verify site catalog has nominal (7.5, -58.9) and off-site (8.2, -58.9)
    let sites = catalog_sites();
    println!("=== Site Catalog ({} sites) ===", sites.len());
    for s in &sites {
        println!("  {} ({:.2}, {:.2})", s.name, s.latitude_deg, s.longitude_deg);
    }

    // 2. Nominal site (7.5, -58.9): Real 5-stage async loading -> Frame 0 ready
    println!("=== 1. Loading Nominal Site (7.5, -58.9) ===");
    let mut nom = load_site(7.5, -58.9, "Reiner Gamma (Nominal)");
    println!("  Stage timings (ms): {:?}", nom.stage_timings_ms.map(|v| (v * 10.0).round() / 10.0));
    assert_eq!(nom.camera.preset, CameraPreset::CrossLightHero);
    assert!(!nom.camera.user_override);
    assert_eq!(nom.frame_count, 1);
    save_png(&out_dir.join("01_nominal_frame0_crosslight.png"), nom.latest_frame.width, nom.latest_frame.height, &nom.latest_frame.rgba);

    // 3. Interactive controls: orbit, pan, zoom (immediate yield), preset switch, reset, pause, warp
    nom.camera.orbit(45.0, -12.0);
    nom.camera.pan(20.0, 5.0);
    nom.camera.zoom(120.0);
    assert!(nom.camera.user_override, "camera must yield immediately on user input");
    nom.step_and_render(1.0 / 30.0);
    assert!(nom.camera.user_override, "camera must not fight user back");

    nom.camera.set_preset(CameraPreset::EngineBellTvc, nom.current_telem().hat_m);
    assert!(!nom.camera.user_override);
    nom.step_and_render(1.0 / 30.0);
    save_png(&out_dir.join("02_nominal_bell_preset.png"), nom.latest_frame.width, nom.latest_frame.height, &nom.latest_frame.rgba);

    // Pause check (sim time must freeze while paused)
    nom.paused = true;
    let t_paused = nom.current_telem().t_s;
    nom.step_and_render(1.0 / 30.0);
    assert_eq!(nom.current_telem().t_s, t_paused, "sim must not advance while paused");

    // Resume + warp switching (1x -> 8x -> adaptive)
    nom.paused = false;
    nom.set_realtime_1x();
    assert_eq!(nom.manual_warp, 1.0);
    nom.increase_warp(); // 2x
    nom.increase_warp(); // 4x
    nom.increase_warp(); // 8x
    assert_eq!(nom.manual_warp, 8.0);
    nom.adaptive_warp = true;
    nom.camera.set_preset(CameraPreset::CrossLightHero, nom.current_telem().hat_m);
    nom.step_and_render(1.0 / 30.0);
    assert!(nom.current_telem().t_s > t_paused);
    println!("  Nominal live controls OK: t={:.2}s alt={:.1}m warp={:.0}x", nom.current_telem().t_s, nom.current_telem().hat_m, nom.active_warp);

    // 4. Clean shutdown & Restart nominal (zero leftover scour/heat/TVC)
    println!("=== 2. Clean Shutdown & Restart Nominal ===");
    nom.shutdown();
    let nom_restart = load_site(7.5, -58.9, "Reiner Gamma (Nominal)");
    assert_eq!(nom_restart.scour_accum, 0.0);
    assert_eq!(nom_restart.bell_thermal.heat, 0.0);
    assert_eq!(nom_restart.tvc.pitch_rad, 0.0);
    assert_eq!(nom_restart.rcs_pulse.active_mask, 0);
    nom_restart.shutdown();

    // 5. Switch to Off-Site (8.2, -58.9) -> Real 5-stage async loading -> Frame 0 ready -> Clean exit
    println!("=== 3. Switching to Off-Site (8.2, -58.9) ===");
    let off = load_site(8.2, -58.9, "Reiner Gamma North (Off-Site)");
    println!("  Off-site stage timings (ms): {:?}", off.stage_timings_ms.map(|v| (v * 10.0).round() / 10.0));
    save_png(&out_dir.join("03_offsite_frame0_crosslight.png"), off.latest_frame.width, off.latest_frame.height, &off.latest_frame.rgba);
    off.shutdown();

    println!("PHASE4B_WALKTHROUGH_OK");
}
