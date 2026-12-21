//! Minimal `MainMenu` placeholder so the 4-state `AppState` flow compiles
//! end-to-end during the splash & loading prototype slice.

use egui::{Color32, RichText, Ui};

use crate::contracts::{ScenarioManifest, VehicleManifest};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MenuAction {
    None,
    LaunchScenario,
    ReplaySplash,
}

pub fn show(
    ui: &mut Ui,
    vehicle: &VehicleManifest,
    scenario: &ScenarioManifest,
) -> MenuAction {
    let mut action = MenuAction::None;

    egui::CentralPanel::default()
        .frame(
            egui::Frame::NONE
                .fill(Color32::from_rgb(10, 14, 22))
                .inner_margin(egui::Margin::symmetric(56, 48)),
        )
        .show_inside(ui, |ui| {
            ui.label(
                RichText::new("CISLUNAR")
                    .size(36.0)
                    .strong()
                    .color(Color32::from_rgb(240, 245, 255)),
            );
            ui.label(
                RichText::new("MainMenu placeholder — full X-Plane-inspired hub planned in slice 2.")
                    .size(13.5)
                    .color(Color32::from_rgb(154, 170, 196)),
            );

            ui.add_space(28.0);
            ui.group(|ui| {
                ui.label(format!("Selected vehicle: {}", vehicle.display_name));
                ui.label(format!("Selected scenario: {}", scenario.display_name));
                ui.label(format!("Target site: {}", scenario.target_site));
            });

            ui.add_space(20.0);
            ui.horizontal(|ui| {
                if ui.button("Launch Scenario →").clicked() {
                    action = MenuAction::LaunchScenario;
                }
                if ui.button("Replay Boot Splash").clicked() {
                    action = MenuAction::ReplaySplash;
                }
            });
        });

    action
}
