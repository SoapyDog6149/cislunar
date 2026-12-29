//! Standalone preview binary for the Cislunar Phase 4 UI shell.
//!
//! Run with:
//! `cargo run -p ui --bin cislunar-ui-preview`
//! `cargo run -p ui --bin cislunar-ui-preview -- --slide 0`
//! `cargo run -p ui --bin cislunar-ui-preview -- --main-menu`
//! `cargo run -p ui --bin cislunar-ui-preview -- --mission-config`
//! `cargo run -p ui --bin cislunar-ui-preview -- --config-orbit`
//! `cargo run -p ui --bin cislunar-ui-preview -- --config-customize`
//! `cargo run -p ui --bin cislunar-ui-preview -- --settings`
//! `cargo run -p ui --bin cislunar-ui-preview -- --scenario-loading`
//! `cargo run -p ui --bin cislunar-ui-preview -- --demo-tour`

use ui::CislunarUiApp;

fn parse_slide_arg(args: &[String]) -> Option<usize> {
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        if arg == "--slide" {
            if let Some(value) = iter.next() {
                if let Ok(idx) = value.parse::<usize>() {
                    return Some(idx);
                }
            }
        } else if let Some(value) = arg.strip_prefix("--slide=") {
            if let Ok(idx) = value.parse::<usize>() {
                return Some(idx);
            }
        }
    }
    None
}

fn main() -> eframe::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let persisted = ui::live_settings::LiveSimSettings::load_from_disk();
    let windowed = args.iter().any(|arg| arg == "--windowed") || !persisted.borderless_fullscreen;
    let mut vp = egui::ViewportBuilder::default()
        .with_title("Cislunar")
        .with_min_inner_size([960.0_f32, 540.0_f32]);
    if windowed {
        vp = vp.with_inner_size([1280.0_f32, 720.0_f32]);
    } else {
        // True DPI-aware borderless fullscreen covering 100% of the active monitor.
        vp = vp.with_fullscreen(true);
    }
    let options = eframe::NativeOptions {
        viewport: vp,
        vsync: persisted.vsync,
        ..Default::default()
    };
    let start_demo_tour = args.iter().any(|arg| arg == "--demo-tour");
    let start_settings = args.iter().any(|arg| arg == "--settings");
    let start_main_menu = args.iter().any(|arg| arg == "--main-menu");
    let start_config_orbit = args.iter().any(|arg| arg == "--config-orbit");
    let start_config_customize = args.iter().any(|arg| arg == "--config-customize");
    let start_mission_config = args.iter().any(|arg| arg == "--mission-config");
    let start_loading = args.iter().any(|arg| arg == "--scenario-loading");
    let slide_index = parse_slide_arg(&args);

    eframe::run_native(
        "Cislunar",
        options,
        Box::new(move |_cc| {
            let mut app = if start_demo_tour {
                CislunarUiApp::start_demo_tour()
            } else if start_loading {
                CislunarUiApp::start_at_scenario_loading()
            } else if start_settings {
                CislunarUiApp::start_at_settings()
            } else if start_config_customize {
                CislunarUiApp::start_at_config_customize()
            } else if start_config_orbit {
                CislunarUiApp::start_at_config_orbit()
            } else if start_mission_config {
                CislunarUiApp::start_at_mission_config()
            } else if start_main_menu {
                CislunarUiApp::start_at_main_menu()
            } else if let Some(idx) = slide_index {
                CislunarUiApp::start_at_slide(idx)
            } else {
                CislunarUiApp::new()
            };
            app.borderless_fullscreen = !windowed;
            Ok(Box::new(app))
        }),
    )
}
