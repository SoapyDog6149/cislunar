//! Standalone preview binary for the Cislunar Phase 4 splash & loading screens.
//!
//! Run with:
//! `cargo run -p ui --bin cislunar-ui-preview`

use ui::CislunarUiApp;

fn main() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("Cislunar — Phase 4 UI Prototype")
            .with_inner_size([1280.0, 720.0])
            .with_min_inner_size([960.0, 540.0]),
        ..Default::default()
    };

    let start_loading = std::env::args().any(|arg| arg == "--scenario-loading");

    eframe::run_native(
        "Cislunar",
        options,
        Box::new(move |_cc| {
            let app = if start_loading {
                CislunarUiApp::start_at_scenario_loading()
            } else {
                CislunarUiApp::new()
            };
            Ok(Box::new(app))
        }),
    )
}
