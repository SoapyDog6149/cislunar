//! `ScenarioLoading` screen: selected vehicle, target site, epoch/lighting
//! preview, ordered stage checklist, and real loading progress bar.

use egui::{Align2, Color32, FontId, Pos2, Rect, RichText, Stroke, Ui, Vec2};

use crate::contracts::{LoaderProgress, ScenarioManifest, VehicleManifest};

/// Optional action emitted by the scenario loading screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoadingAction {
    None,
    BackToMenu,
    EnterInGame,
}

/// Render the secondary scenario loading screen.
pub fn show(
    ui: &mut Ui,
    vehicle: &VehicleManifest,
    scenario: &ScenarioManifest,
    progress: &LoaderProgress,
) -> LoadingAction {
    let rect = ui.max_rect();
    let painter = ui.painter_at(rect);

    painter.rect_filled(rect, 0.0_f32, Color32::from_rgb(8, 11, 18));

    // Subtle decorative orbital arc on the right edge.
    let arc_center = Pos2::new(rect.right() + rect.width() * 0.12_f32, rect.center().y + 40.0_f32);
    painter.circle_stroke(
        arc_center,
        rect.height() * 0.72_f32,
        Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(92, 138, 198, 52)),
    );

    let mut action = LoadingAction::None;

    egui::CentralPanel::default()
        .frame(egui::Frame::NONE.inner_margin(egui::Margin::symmetric(48, 36)))
        .show_inside(ui, |ui| {
            // Top bar.
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("CISLUNAR")
                        .size(18.0_f32)
                        .strong()
                        .color(Color32::from_rgb(235, 242, 255)),
                );
                ui.separator();
                ui.label(
                    RichText::new("SCENARIO BRIEFING & LOAD")
                        .monospace()
                        .size(12.0_f32)
                        .color(Color32::from_rgb(140, 168, 212)),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button("< Back to Menu").clicked() {
                        action = LoadingAction::BackToMenu;
                    }
                });
            });

            ui.add_space(28.0_f32);

            // Title.
            ui.label(
                RichText::new(&scenario.display_name)
                    .size(30.0_f32)
                    .strong()
                    .color(Color32::from_rgb(242, 246, 252)),
            );
            ui.label(
                RichText::new(&scenario.target_site)
                    .size(15.0_f32)
                    .color(Color32::from_rgb(174, 190, 214)),
            );

            ui.add_space(24.0_f32);

            // Two-column briefing cards + stage checklist.
            ui.columns(2, |cols| {
                cols[0].group(|ui| {
                    ui.set_min_width(ui.available_width());
                    ui.label(
                        RichText::new("VEHICLE")
                            .monospace()
                            .size(11.5_f32)
                            .color(Color32::from_rgb(122, 166, 224)),
                    );
                    ui.add_space(4.0_f32);
                    ui.label(
                        RichText::new(format!(
                            "{}  ({})",
                            vehicle.display_name, vehicle.agency_or_operator
                        ))
                        .size(18.0_f32)
                        .strong()
                        .color(Color32::from_rgb(240, 244, 252)),
                    );
                    ui.label(
                        RichText::new(&vehicle.summary)
                            .size(13.0_f32)
                            .color(Color32::from_rgb(190, 200, 216)),
                    );
                    ui.add_space(8.0_f32);
                    egui::Grid::new("vehicle_spec_grid")
                        .num_columns(2)
                        .spacing([20.0_f32, 4.0_f32])
                        .show(ui, |ui| {
                            ui.label("Dry mass");
                            ui.monospace(format!("{:.0} kg", vehicle.dry_mass_kg));
                            ui.end_row();
                            ui.label("Propellant");
                            ui.monospace(format!("{:.0} kg", vehicle.propellant_mass_kg));
                            ui.end_row();
                            ui.label("Payload");
                            ui.monospace(format!("{:.0} kg", vehicle.payload_mass_kg));
                            ui.end_row();
                            ui.label("Main engine");
                            ui.monospace(format!(
                                "{:.0} N · Isp {:.0} s",
                                vehicle.main_engine_thrust_n, vehicle.nozzle_isp_s
                            ));
                            ui.end_row();
                        });
                });

                cols[0].add_space(16.0_f32);

                cols[0].group(|ui| {
                    ui.set_min_width(ui.available_width());
                    ui.label(
                        RichText::new("EPOCH & LIGHTING")
                            .monospace()
                            .size(11.5_f32)
                            .color(Color32::from_rgb(122, 166, 224)),
                    );
                    ui.add_space(6.0_f32);
                    egui::Grid::new("scenario_meta_grid")
                        .num_columns(2)
                        .spacing([20.0_f32, 4.0_f32])
                        .show(ui, |ui| {
                            ui.label("Coordinates");
                            ui.monospace(format!(
                                "{:.2}°, {:.2}°",
                                scenario.latitude_deg, scenario.longitude_deg
                            ));
                            ui.end_row();
                            ui.label("Epoch (UTC)");
                            ui.monospace(&scenario.epoch_utc);
                            ui.end_row();
                            ui.label("Start altitude");
                            ui.monospace(format!("{:.1} km", scenario.starting_altitude_km));
                            ui.end_row();
                            ui.label("Sun lighting");
                            ui.label(&scenario.lighting_summary);
                            ui.end_row();
                        });
                });

                // Right column: ordered loading checklist.
                cols[1].group(|ui| {
                    ui.set_min_width(ui.available_width());
                    ui.label(
                        RichText::new("INITIALIZATION CHECKLIST")
                            .monospace()
                            .size(11.5_f32)
                            .color(Color32::from_rgb(122, 166, 224)),
                    );
                    ui.add_space(8.0_f32);

                    for stage in &progress.stages {
                        let (badge, color) = if stage.completed {
                            ("[OK]", Color32::from_rgb(98, 204, 138))
                        } else if stage.active {
                            ("[..]", Color32::from_rgb(112, 178, 248))
                        } else {
                            ("[  ]", Color32::from_rgb(104, 114, 132))
                        };
                        ui.horizontal(|ui| {
                            ui.label(RichText::new(badge).monospace().color(color));
                            let text_color = if stage.active {
                                Color32::from_rgb(240, 245, 255)
                            } else if stage.completed {
                                Color32::from_rgb(192, 208, 224)
                            } else {
                                Color32::from_rgb(120, 130, 148)
                            };
                            ui.label(RichText::new(&stage.label).color(text_color));
                        });
                        ui.add_space(4.0_f32);
                    }
                });
            });

            // Bottom progress bar and ready button.
            ui.add_space(28.0_f32);
            let pct = (progress.fraction.clamp(0.0_f32, 1.0_f32) * 100.0_f32).round() as u32;
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!("{} ({pct}%)", progress.stage_caption))
                        .monospace()
                        .size(12.0_f32)
                        .color(Color32::from_rgb(196, 208, 228)),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let btn_label = if progress.finished {
                        "Launch Descent HUD >"
                    } else {
                        "Skip Load >"
                    };
                    if ui.button(btn_label).clicked() {
                        action = LoadingAction::EnterInGame;
                    }
                });
            });
            ui.add_space(6.0_f32);

            let desired = Vec2::new(ui.available_width(), 8.0_f32);
            let (bar_rect, _) = ui.allocate_exact_size(desired, egui::Sense::hover());
            let bp = ui.painter_at(bar_rect);
            bp.rect_filled(bar_rect, 4.0_f32, Color32::from_rgb(28, 34, 48));
            let fill = Rect::from_min_size(
                bar_rect.min,
                Vec2::new(
                    bar_rect.width() * progress.fraction.clamp(0.0_f32, 1.0_f32),
                    bar_rect.height(),
                ),
            );
            bp.rect_filled(fill, 4.0_f32, Color32::from_rgb(98, 168, 244));

            if progress.finished {
                bp.text(
                    Pos2::new(bar_rect.right(), bar_rect.top() - 10.0_f32),
                    Align2::RIGHT_BOTTOM,
                    "READY",
                    FontId::monospace(10.5_f32),
                    Color32::from_rgb(98, 204, 138),
                );
            }
        });

    action
}
