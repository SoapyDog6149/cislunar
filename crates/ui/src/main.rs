//! Standalone preview binary for the Cislunar Phase 4 splash & loading screens.
//!
//! Run with:
//! `cargo run -p ui --bin cislunar-ui-preview`
//! `cargo run -p ui --bin cislunar-ui-preview -- --slide 0`
//! `cargo run -p ui --bin cislunar-ui-preview -- --scenario-loading`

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
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("Cislunar — Phase 4 UI Prototype")
            .with_inner_size([1280.0_f32, 720.0_f32])
            .with_min_inner_size([960.0_f32, 540.0_f32]),
        ..Default::default()
    };

    let args: Vec<String> = std::env::args().collect();
    let start_loading = args.iter().any(|arg| arg == "--scenario-loading");
    let slide_index = parse_slide_arg(&args);

    eframe::run_native(
        "Cislunar",
        options,
        Box::new(move |_cc| {
            let app = if start_loading {
                CislunarUiApp::start_at_scenario_loading()
            } else if let Some(idx) = slide_index {
                CislunarUiApp::start_at_slide(idx)
            } else {
                CislunarUiApp::new()
            };
            Ok(Box::new(app))
        }),
    )
}
