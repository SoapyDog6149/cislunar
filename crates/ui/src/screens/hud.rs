//! Minimal `InGame` HUD placeholder so the 4-state `AppState` flow compiles
//! end-to-end during the splash & loading prototype slice.

use egui::{Color32, RichText, Ui};

use crate::contracts::{ScenarioManifest, VehicleManifest};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HudAction {
    None,
    ReturnToMenu,
}

pub fn show(
    ui: &mut Ui,
    vehicle: &VehicleManifest,
    scenario: &ScenarioManifest,
) -> HudAction {
    let mut action = HudAction::None;

    egui::CentralPanel::default()
        .frame(
            egui::Frame::NONE
                .fill(Color32::from_rgb(6, 10, 16))
                .inner_margin(egui::Margin::symmetric(48, 36)),
        )
        .show_inside(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("IN-GAME HUD PLACEHOLDER")
                        .monospace()
                        .size(14.0)
                        .color(Color32::from_rgb(112, 188, 246)),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button("← Return to Menu").clicked() {
                        action = HudAction::ReturnToMenu;
                    }
                });
            });
            ui.add_space(24.0);
            ui.label(
                RichText::new(format!(
                    "{} — {}",
                    vehicle.display_name, scenario.display_name
                ))
                .size(20.0)
                .color(Color32::from_rgb(235, 242, 255)),
            );
            ui.label(
                RichText::new(
                    "Full flight telemetry HUD, 200 Hz sim loop, and wgpu viewport mount planned in slice 4.",
                )
                .color(Color32::from_rgb(154, 170, 196)),
            );
        });

    action
}
