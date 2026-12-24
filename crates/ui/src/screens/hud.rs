//! Phase 4B live flight HUD & interactive viewport controls.
//! Zero per-frame texture or font allocations (single persistent TextureHandle updated in-place).

use egui::{Color32, ColorImage, Key, PointerButton, RichText, Sense, TextureHandle, TextureOptions, Ui};

use crate::contracts::{ScenarioManifest, VehicleManifest};
use crate::flight::{CameraPreset, LiveFlightSession};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HudAction {
    None,
    Restart,
    ReturnToSiteSelect,
    ReturnToMenu,
}

/// Render the live flight viewport, handle all keyboard/mouse controls, and draw the lean HUD overlay.
pub fn show(
    ctx: &egui::Context,
    ui: &mut Ui,
    vehicle: &VehicleManifest,
    scenario: &ScenarioManifest,
    flight: &mut LiveFlightSession,
    viewport_tex: &mut Option<TextureHandle>,
) -> HudAction {
    let mut action = HudAction::None;
    let telem = flight.current_telem();

    // -------------------------------------------------------------------------
    // 1. Keyboard bindings (work anywhere in InGame)
    // -------------------------------------------------------------------------
    ctx.input(|i| {
        if i.key_pressed(Key::Space) {
            flight.paused = !flight.paused;
        }
        if i.key_pressed(Key::A) {
            flight.adaptive_warp = !flight.adaptive_warp;
        }
        if i.key_pressed(Key::Num0) {
            flight.set_realtime_1x();
        }
        if i.key_pressed(Key::Period) || i.key_pressed(Key::CloseBracket) {
            flight.increase_warp();
        }
        if i.key_pressed(Key::Comma) || i.key_pressed(Key::OpenBracket) {
            flight.decrease_warp();
        }
        if i.key_pressed(Key::R) {
            flight.camera.reset(telem.hat_m);
        }
        if i.key_pressed(Key::H) {
            flight.show_hud = !flight.show_hud;
        }
        if i.key_pressed(Key::G) {
            flight.show_prop_panel = !flight.show_prop_panel;
        }
        if i.key_pressed(Key::Num1) {
            flight.camera.set_preset(CameraPreset::CrossLightHero, telem.hat_m);
        }
        if i.key_pressed(Key::Num2) {
            flight.camera.set_preset(CameraPreset::ChaseDownrange, telem.hat_m);
        }
        if i.key_pressed(Key::Num3) {
            flight.camera.set_preset(CameraPreset::EngineBellTvc, telem.hat_m);
        }
        if i.key_pressed(Key::Num4) {
            flight.camera.set_preset(CameraPreset::FootpadPsi, telem.hat_m);
        }
        if i.key_pressed(Key::Num5) {
            flight.camera.set_preset(CameraPreset::OverheadNadir, telem.hat_m);
        }
        if i.key_pressed(Key::F5) {
            action = HudAction::Restart;
        }
        if i.key_pressed(Key::Escape) {
            action = HudAction::ReturnToSiteSelect;
        }
    });

    // -------------------------------------------------------------------------
    // 2. Update persistent GPU texture in-place (zero per-frame texture allocations)
    // -------------------------------------------------------------------------
    let frame = &flight.latest_frame;
    let color_img = ColorImage::from_rgba_unmultiplied(
        [frame.width as usize, frame.height as usize],
        &frame.rgba,
    );
    let tex = match viewport_tex {
        Some(existing) => {
            existing.set(color_img, TextureOptions::LINEAR);
            existing
        }
        None => viewport_tex.insert(ctx.load_texture("live_flight_viewport", color_img, TextureOptions::LINEAR)),
    };

    // -------------------------------------------------------------------------
    // 3. Fullscreen viewport with immediate-yield orbit / pan / zoom input
    // -------------------------------------------------------------------------
    let avail = ui.available_rect_before_wrap();
    let resp = ui.allocate_rect(avail, Sense::click_and_drag());
    ui.painter().image(
        tex.id(),
        avail,
        egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
        Color32::WHITE,
    );

    if resp.dragged_by(PointerButton::Primary) {
        let d = resp.drag_delta();
        if d.length_sq() > 0.0 {
            flight.camera.orbit(d.x, d.y);
        }
    }
    if resp.dragged_by(PointerButton::Secondary) || resp.dragged_by(PointerButton::Middle) {
        let d = resp.drag_delta();
        if d.length_sq() > 0.0 {
            flight.camera.pan(d.x, d.y);
        }
    }
    if resp.hovered() {
        let scroll = ctx.input(|i| i.smooth_scroll_delta.y);
        if scroll.abs() > 0.01 {
            flight.camera.zoom(scroll);
        }
    }

    if !flight.show_hud {
        // Minimal unobtrusive restore hint when HUD is toggled off (H).
        egui::Area::new(egui::Id::new("hud_hidden_hint"))
            .fixed_pos(avail.min + egui::vec2(12.0, 10.0))
            .show(ctx, |ui| {
                if ui.small_button("Show HUD (H)").clicked() {
                    flight.show_hud = true;
                }
            });
        return action;
    }

    let panel_bg = Color32::from_rgba_unmultiplied(8, 12, 20, 196);
    let accent = Color32::from_rgb(112, 188, 246);
    let fg = Color32::from_rgb(232, 240, 252);
    let muted = Color32::from_rgb(148, 164, 188);

    // -------------------------------------------------------------------------
    // 4. Top Control Bar (Phase, Warp, Pause, Camera Presets, Restart, Site Select)
    // -------------------------------------------------------------------------
    egui::Area::new(egui::Id::new("hud_top_bar"))
        .fixed_pos(avail.min + egui::vec2(12.0, 10.0))
        .show(ctx, |ui| {
            egui::Frame::NONE
                .fill(panel_bg)
                .corner_radius(6.0)
                .inner_margin(egui::Margin::symmetric(12, 6))
                .show(ui, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(RichText::new(format!("{} · {}", vehicle.display_name, scenario.target_site)).strong().color(fg));
                        ui.label(RichText::new(format!("({:.2}°, {:.2}°)", flight.site_lat_deg, flight.site_lon_deg)).monospace().color(muted));
                        ui.separator();
                        ui.label(RichText::new(telem.phase.as_str()).monospace().strong().color(accent));
                        ui.separator();

                        let pause_lbl = if flight.paused { "▶ Resume (Space)" } else { "⏸ Pause (Space)" };
                        if ui.button(pause_lbl).clicked() {
                            flight.paused = !flight.paused;
                        }
                        if ui.selectable_label(flight.adaptive_warp, "Adaptive (A)").clicked() {
                            flight.adaptive_warp = !flight.adaptive_warp;
                        }
                        if ui.button("1× (0)").clicked() {
                            flight.set_realtime_1x();
                        }
                        if ui.button("−").clicked() {
                            flight.decrease_warp();
                        }
                        ui.label(RichText::new(format!("{:.0}×", flight.active_warp)).monospace().color(fg));
                        if ui.button("+").clicked() {
                            flight.increase_warp();
                        }
                        ui.separator();

                        for preset in CameraPreset::ALL {
                            let active = flight.camera.preset == preset && !flight.camera.user_override;
                            if ui.selectable_label(active, preset.label()).clicked() {
                                flight.camera.set_preset(preset, telem.hat_m);
                            }
                        }
                        if ui.button("Reset Cam (R)").clicked() {
                            flight.camera.reset(telem.hat_m);
                        }
                        ui.separator();
                        if ui.button("Hide HUD (H)").clicked() {
                            flight.show_hud = false;
                        }
                        if ui.button("↻ Restart (F5)").clicked() {
                            action = HudAction::Restart;
                        }
                        if ui.button("← Sites (Esc)").clicked() {
                            action = HudAction::ReturnToSiteSelect;
                        }
                    });
                });
        });

    // -------------------------------------------------------------------------
    // 5. Left Telemetry Panel (Real 6-DOF PdiTelemetry)
    // -------------------------------------------------------------------------
    egui::Area::new(egui::Id::new("hud_left_telem"))
        .fixed_pos(avail.min + egui::vec2(12.0, 56.0))
        .show(ctx, |ui| {
            egui::Frame::NONE
                .fill(panel_bg)
                .corner_radius(6.0)
                .inner_margin(egui::Margin::symmetric(12, 10))
                .show(ui, |ui| {
                    ui.label(RichText::new("FLIGHT TELEMETRY").monospace().size(11.0).color(accent));
                    ui.add_space(4.0);
                    let rows = [
                        ("MET", format!("{:7.1} s", telem.t_s)),
                        ("ALT AGL", format!("{:7.1} m", telem.alt_agl_m)),
                        ("HAT", format!("{:7.2} m", telem.hat_m)),
                        ("V_VERT", format!("{:+7.2} m/s", telem.v_vert_mps)),
                        ("V_HORIZ", format!("{:7.2} m/s", telem.v_horiz_mps)),
                        ("RANGE", format!("{:7.1} m", telem.range_to_site_m)),
                        ("TILT", format!("{:6.2} deg", telem.tilt_deg)),
                        ("THROTTLE", format!("{:5.1} %", telem.throttle * 100.0)),
                        ("MAIN PROP", format!("{:6.1} kg", telem.main_prop_kg)),
                        ("CONTACTS", format!("{} / 6", telem.footpad_contacts)),
                    ];
                    egui::Grid::new("telem_grid").num_columns(2).spacing([14.0, 3.0]).show(ui, |ui| {
                        for (k, v) in rows {
                            ui.label(RichText::new(k).monospace().size(11.5).color(muted));
                            ui.label(RichText::new(v).monospace().size(12.0).color(fg));
                            ui.end_row();
                        }
                    });
                });
        });

    // -------------------------------------------------------------------------
    // 6. Right Propulsion & Camera Panel (Phase 4A TVC / RCS / Bell Heat / Scour)
    // -------------------------------------------------------------------------
    if flight.show_prop_panel {
        egui::Area::new(egui::Id::new("hud_right_prop"))
            .fixed_pos(egui::pos2(avail.max.x - 242.0, avail.min.y + 56.0))
            .show(ctx, |ui| {
                egui::Frame::NONE
                    .fill(panel_bg)
                    .corner_radius(6.0)
                    .inner_margin(egui::Margin::symmetric(12, 10))
                    .show(ui, |ui| {
                        ui.label(RichText::new("PROPULSION & GNC (G)").monospace().size(11.0).color(accent));
                        ui.add_space(4.0);
                        let p_deg = flight.tvc.pitch_rad.to_degrees();
                        let y_deg = flight.tvc.yaw_rad.to_degrees();
                        let rcs_cnt = flight.rcs_pulse.active_mask.count_ones();
                        let rows = [
                            ("TVC PITCH", format!("{:+5.2}°", p_deg)),
                            ("TVC YAW", format!("{:+5.2}°", y_deg)),
                            ("BELL HEAT", format!("{:5.1} %", flight.bell_thermal.heat * 100.0)),
                            ("RCS JETS", format!("{:2} / 16", rcs_cnt)),
                            ("PSI SCOUR", format!("{:5.1} %", flight.scour_accum * 100.0)),
                            ("CAM MODE", if flight.camera.user_override { "MANUAL".into() } else { "PRESET".into() }),
                            ("RENDER", format!("{:5.1} ms", flight.last_render_ms)),
                        ];
                        egui::Grid::new("prop_grid").num_columns(2).spacing([14.0, 3.0]).show(ui, |ui| {
                            for (k, v) in rows {
                                ui.label(RichText::new(k).monospace().size(11.5).color(muted));
                                ui.label(RichText::new(v).monospace().size(12.0).color(fg));
                                ui.end_row();
                            }
                        });
                    });
            });
    }

    // Keybind footer
    egui::Area::new(egui::Id::new("hud_footer"))
        .fixed_pos(egui::pos2(avail.min.x + 12.0, avail.max.y - 28.0))
        .show(ctx, |ui| {
            egui::Frame::NONE
                .fill(Color32::from_rgba_unmultiplied(8, 12, 20, 165))
                .corner_radius(4.0)
                .inner_margin(egui::Margin::symmetric(10, 4))
                .show(ui, |ui| {
                    ui.label(
                        RichText::new(
                            "LMB Orbit · RMB/MMB Pan · Scroll Zoom · 1-5 Presets · R Reset · Space Pause · A Adaptive · 0 1× · ,/. Warp · H HUD · F5 Restart · Esc Sites",
                        )
                        .monospace()
                        .size(10.5)
                        .color(muted),
                    );
                });
        });

    action
}
