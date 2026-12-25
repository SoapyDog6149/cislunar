//! Phase 4C modern dark-glass translucent cockpit HUD with:
//! - Top-Center: Mechanical rolling-drum altimeter (HAT/AGL/ASL + V/S)
//! - Bottom-Center: True 3D attitude indicator (NavBall) with THROTTLE & G FORCE arcs,
//!   circular RCS + glowing green RCAH toggles, and left-rim hold-mode buttons
//! - Top-Right: Mission clock / MET / comms status pill + TOOLS dropdown launching
//!   7 draggable, collapsible, closable dark-glass floating utility windows
//! - Full standard KSP keybind map (zero conflicts; RCAH everywhere, never legacy autopilot acronym).

use std::f32::consts::{FRAC_PI_2, TAU};

use egui::{
    Align2, Color32, ColorImage, CornerRadius, FontId, Frame, Margin, Pos2, Rect, Sense, Shape,
    Stroke, StrokeKind, TextureHandle, TextureOptions, Ui, Vec2,
};
use glam::{DVec3, Vec3};

use crate::contracts::{ScenarioManifest, VehicleManifest};
use crate::flight::{CameraPreset, LiveFlightSession, RcahHoldMode};
use crate::theme::{
    self, ACCENT, BUTTON_PRESSED_BG, BUTTON_PRESSED_BORDER, HAIRLINE_STRONG, TEXT_MUTED,
    TEXT_PRIMARY,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HudAction {
    None,
    Restart,
    ReturnToSiteSelect,
    ReturnToMenu,
    OpenSiteSelector,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AltMode {
    Hat,
    Agl,
    Asl,
}

impl AltMode {
    pub fn label(self) -> &'static str {
        match self {
            AltMode::Hat => "HAT",
            AltMode::Agl => "AGL",
            AltMode::Asl => "ASL",
        }
    }

    pub fn next(self) -> Self {
        match self {
            AltMode::Hat => AltMode::Agl,
            AltMode::Agl => AltMode::Asl,
            AltMode::Asl => AltMode::Hat,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VelMode {
    Surface,
    Orbit,
}

impl VelMode {
    pub fn label(self) -> &'static str {
        match self {
            VelMode::Surface => "SRF",
            VelMode::Orbit => "ORB",
        }
    }

    pub fn toggle(self) -> Self {
        match self {
            VelMode::Surface => VelMode::Orbit,
            VelMode::Orbit => VelMode::Surface,
        }
    }
}

/// Persistent UI state for the Phase 4C cockpit HUD and floating tool windows.
#[derive(Debug, Clone)]
pub struct HudState {
    pub alt_mode: AltMode,
    pub vel_mode: VelMode,
    pub show_met: bool,
    pub tools_menu_open: bool,
    pub dv_cosine_losses: bool,
    pub dv_dhms: bool,
    pub win_dv: bool,
    pub win_autopilot: bool,
    pub win_loops: bool,
    pub win_craft: bool,
    pub win_rcs: bool,
    pub win_gnc: bool,
    pub win_perf: bool,
}

impl Default for HudState {
    fn default() -> Self {
        Self {
            alt_mode: AltMode::Hat,
            vel_mode: VelMode::Surface,
            show_met: true,
            tools_menu_open: false,
            dv_cosine_losses: true,
            dv_dhms: true,
            win_dv: false,
            win_autopilot: false,
            win_loops: false,
            win_craft: false,
            win_rcs: false,
            win_gnc: false,
            win_perf: false,
        }
    }
}

const GLASS_BG: Color32 = Color32::from_rgba_premultiplied(15, 19, 26, 224);
const GLASS_DARK: Color32 = Color32::from_rgba_premultiplied(10, 13, 19, 238);
const GLASS_BORDER: Color32 = Color32::from_rgba_premultiplied(72, 84, 102, 160);
const AMBER_CLOCK: Color32 = Color32::from_rgb(238, 178, 52);
const COMMS_GREEN: Color32 = Color32::from_rgb(92, 224, 118);
const RCAH_GREEN: Color32 = Color32::from_rgb(104, 226, 140);
const NAV_SKY: Color32 = Color32::from_rgb(72, 136, 180);
const NAV_NADIR: Color32 = Color32::from_rgb(10, 13, 18);
const NAV_LADDER_NADIR: Color32 = Color32::from_rgb(122, 172, 206);
const NAV_ORANGE: Color32 = Color32::from_rgb(242, 112, 46);
const PROGRADE_LIME: Color32 = Color32::from_rgb(184, 228, 42);
const NORMAL_MAGENTA: Color32 = Color32::from_rgb(206, 62, 220);
const RADIAL_CYAN: Color32 = Color32::from_rgb(56, 204, 232);

pub fn show(
    ctx: &egui::Context,
    ui: &mut Ui,
    vehicle: &VehicleManifest,
    scenario: &ScenarioManifest,
    flight: &mut LiveFlightSession,
    hud: &mut HudState,
    viewport_tex: &mut Option<TextureHandle>,
) -> HudAction {
    let rect = ui.max_rect();
    let mut action = HudAction::None;

    // 1. Update single persistent TextureHandle in-place (zero per-frame allocations) and draw 1:1.
    let img = ColorImage::from_rgba_unmultiplied(
        [
            flight.latest_frame.width as usize,
            flight.latest_frame.height as usize,
        ],
        &flight.latest_frame.rgba,
    );
    let tex = match viewport_tex {
        Some(existing) => {
            existing.set(img, TextureOptions::LINEAR);
            existing.clone()
        }
        None => {
            let t = ctx.load_texture("live_flight_viewport", img, TextureOptions::LINEAR);
            *viewport_tex = Some(t.clone());
            t
        }
    };

    let vp_resp = ui.allocate_rect(rect, Sense::click_and_drag());
    ui.painter().image(
        tex.id(),
        rect,
        Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)),
        Color32::WHITE,
    );

    // 2. Interactive camera mouse controls (immediate yield to user input).
    let pointer_over_ui = ctx.is_pointer_over_area();
    if !pointer_over_ui {
        if vp_resp.dragged_by(egui::PointerButton::Primary) {
            let d = vp_resp.drag_delta();
            flight.camera.orbit(d.x, d.y);
        }
        if vp_resp.dragged_by(egui::PointerButton::Secondary)
            || vp_resp.dragged_by(egui::PointerButton::Middle)
        {
            let d = vp_resp.drag_delta();
            flight.camera.pan(d.x, d.y);
        }
        let scroll_y = ctx.input(|i| i.smooth_scroll_delta.y);
        if scroll_y.abs() > 0.01 {
            flight.camera.zoom(scroll_y);
        }
    }

    // 3. Standard KSP Keybinds (zero conflicts; RCAH everywhere).
    let telem = flight.current_telem();
    let hat_m = telem.hat_m;
    let dt_s = ctx.input(|i| i.stable_dt).clamp(1.0 / 120.0, 0.05);

    if !ctx.wants_keyboard_input() {
        ctx.input(|i| {
            // UI / Sim controls
            if i.key_pressed(egui::Key::F2) {
                flight.show_hud = !flight.show_hud;
            }
            if i.key_pressed(egui::Key::M) {
                action = HudAction::OpenSiteSelector;
            }
            if i.key_pressed(egui::Key::F5) {
                action = HudAction::Restart;
            }
            if i.key_pressed(egui::Key::Escape) {
                action = HudAction::ReturnToSiteSelect;
            }
            if i.key_pressed(egui::Key::Space) || i.key_pressed(egui::Key::P) {
                flight.paused = !flight.paused;
            }
            if i.key_pressed(egui::Key::Comma) || i.key_pressed(egui::Key::OpenBracket) {
                flight.decrease_warp();
            }
            if i.key_pressed(egui::Key::Period) || i.key_pressed(egui::Key::CloseBracket) {
                flight.increase_warp();
            }
            if i.key_pressed(egui::Key::G) {
                flight.control.gear_deployed = !flight.control.gear_deployed;
            }
            if i.key_pressed(egui::Key::U) {
                flight.control.lights_on = !flight.control.lights_on;
            }

            // Camera controls (V cycle, 1-5 direct, Backtick reset, Arrow keys orbit)
            if i.key_pressed(egui::Key::V) {
                flight.camera.cycle_preset(hat_m);
            }
            if i.key_pressed(egui::Key::Num1) {
                flight.camera.set_preset(CameraPreset::CrossLightHero, hat_m);
            }
            if i.key_pressed(egui::Key::Num2) {
                flight.camera.set_preset(CameraPreset::ChaseDownrange, hat_m);
            }
            if i.key_pressed(egui::Key::Num3) {
                flight.camera.set_preset(CameraPreset::EngineBellTvc, hat_m);
            }
            if i.key_pressed(egui::Key::Num4) {
                flight.camera.set_preset(CameraPreset::FootpadPsi, hat_m);
            }
            if i.key_pressed(egui::Key::Num5) {
                flight.camera.set_preset(CameraPreset::OverheadNadir, hat_m);
            }
            if i.key_pressed(egui::Key::Backtick) {
                flight.camera.reset(hat_m);
            }
            let orb_step = 110.0 * dt_s;
            if i.key_down(egui::Key::ArrowLeft) {
                flight.camera.orbit(-orb_step, 0.0);
            }
            if i.key_down(egui::Key::ArrowRight) {
                flight.camera.orbit(orb_step, 0.0);
            }
            if i.key_down(egui::Key::ArrowUp) {
                flight.camera.orbit(0.0, -orb_step);
            }
            if i.key_down(egui::Key::ArrowDown) {
                flight.camera.orbit(0.0, orb_step);
            }

            // Flight Systems: T toggle RCAH, F (hold) temp invert RCAH, R toggle RCS
            if i.key_pressed(egui::Key::T) {
                flight.control.rcah_enabled = !flight.control.rcah_enabled;
            }
            flight.control.rcah_temp_invert = i.key_down(egui::Key::F);
            if i.key_pressed(egui::Key::R) {
                flight.control.rcs_enabled = !flight.control.rcs_enabled;
            }

            // Attitude (RCAH manual): W/S pitch, A/D yaw, Q/E roll
            let pitch = (i.key_down(egui::Key::S) as i32 - i.key_down(egui::Key::W) as i32) as f32;
            let yaw = (i.key_down(egui::Key::D) as i32 - i.key_down(egui::Key::A) as i32) as f32;
            let roll = (i.key_down(egui::Key::E) as i32 - i.key_down(egui::Key::Q) as i32) as f32;
            flight.control.attitude_cmd = [pitch, yaw, roll];
            if pitch.abs() + yaw.abs() + roll.abs() > 0.01 {
                flight.control.manual_override = true;
            }

            // RCS Translation: H/N fwd/back, L/J right/left, K/I up/down
            let r_fwd = (i.key_down(egui::Key::H) as i32 - i.key_down(egui::Key::N) as i32) as f32;
            let r_right =
                (i.key_down(egui::Key::L) as i32 - i.key_down(egui::Key::J) as i32) as f32;
            let r_up = (i.key_down(egui::Key::K) as i32 - i.key_down(egui::Key::I) as i32) as f32;
            flight.control.rcs_translate_cmd = [r_fwd, r_right, r_up];

            // Throttle: Shift increase, Ctrl decrease, Z full (100%), X cut (0%)
            if i.key_pressed(egui::Key::Z) {
                flight.control.manual_override = true;
                flight.control.manual_throttle = 1.0;
            }
            if i.key_pressed(egui::Key::X) {
                flight.control.manual_override = true;
                flight.control.manual_throttle = 0.0;
            }
            if i.modifiers.shift {
                flight.control.manual_override = true;
                flight.control.manual_throttle =
                    (flight.control.manual_throttle + 0.55 * dt_s).clamp(0.0, 1.0);
            }
            if i.modifiers.ctrl {
                flight.control.manual_override = true;
                flight.control.manual_throttle =
                    (flight.control.manual_throttle - 0.55 * dt_s).clamp(0.0, 1.0);
            }
        });
    }

    if !flight.show_hud {
        return action;
    }

    // 4. Anchored Element #1: Top-Center Mechanical Rolling-Drum Altimeter
    draw_rolling_altimeter(ctx, rect, flight, hud);

    // 5. Anchored Element #2: Top-Right Mission Clock / Comms Pill + TOOLS Dropdown
    draw_top_right_strip(ctx, rect, flight, hud);

    // 6. Anchored Element #3: Bottom-Center Modern 3D Attitude Indicator (NavBall)
    draw_navball_cluster(ctx, rect, flight, hud);

    // 7. Draggable, Collapsible, Closable Floating Utility Windows (from TOOLS dropdown)
    draw_floating_windows(ctx, vehicle, scenario, flight, hud, &mut action);

    action
}

// ============================================================================
// 1. TOP-CENTER MECHANICAL ROLLING-DRUM ALTIMETER
// ============================================================================

fn draw_rolling_altimeter(
    ctx: &egui::Context,
    screen: Rect,
    flight: &LiveFlightSession,
    hud: &mut HudState,
) {
    let telem = flight.current_telem();
    let alt_m = match hud.alt_mode {
        AltMode::Hat => telem.hat_m.max(0.0),
        AltMode::Agl => (telem.hat_m + 0.4).max(0.0),
        AltMode::Asl => (DVec3::from_array(telem.pos_mci).length() - sim::constants::MOON_RADIUS_M).max(0.0),
    };
    let use_km = alt_m >= 100_000.0;
    let display_val = if use_km { alt_m / 1000.0 } else { alt_m };
    let unit_str = if use_km { "KM" } else { "M" };

    let r_hat = DVec3::from_array(telem.pos_mci).normalize_or_zero();
    let vs_mps = DVec3::from_array(telem.vel_mci).dot(r_hat);

    let drum_w = 24.0_f32;
    let drum_h = 34.0_f32;
    let unit_w = 34.0_f32;
    let gap = 2.0_f32;
    let total_w = 7.0 * drum_w + 6.0 * gap + gap + unit_w + 12.0;
    let panel_h = drum_h + 28.0;
    let top_pos = Pos2::new(screen.center().x - total_w * 0.5, screen.top() + 8.0);

    egui::Area::new(egui::Id::new("hud_altimeter_drum"))
        .fixed_pos(top_pos)
        .interactable(true)
        .show(ctx, |ui| {
            let (area_rect, _) =
                ui.allocate_exact_size(Vec2::new(total_w, panel_h), Sense::hover());
            let p = ui.painter();

            let drums_outer = Rect::from_min_size(
                Pos2::new(area_rect.left() + 4.0, area_rect.top()),
                Vec2::new(total_w - 8.0, drum_h + 6.0),
            );
            p.rect_filled(drums_outer, CornerRadius::same(5), Color32::from_rgb(7, 9, 13));
            p.rect_stroke(
                drums_outer,
                CornerRadius::same(5),
                Stroke::new(1.0, GLASS_BORDER),
                StrokeKind::Inside,
            );

            let val_clamped = display_val.clamp(0.0, 9_999_999.99);
            let frac_ones = val_clamped.fract() as f32;
            let int_val = val_clamped.floor() as u64;

            for d_idx in 0..7usize {
                let pow10 = 10u64.pow((6 - d_idx) as u32);
                let cur_digit = ((int_val / pow10) % 10) as u8;
                let next_digit = (cur_digit + 1) % 10;
                let roll_frac = if d_idx == 6 {
                    frac_ones
                } else {
                    let rem = int_val % pow10;
                    if rem == pow10 - 1 && frac_ones > 0.15 {
                        ((frac_ones - 0.15) / 0.85).clamp(0.0, 1.0)
                    } else {
                        0.0
                    }
                };

                let x = drums_outer.left() + 3.0 + (d_idx as f32) * (drum_w + gap);
                let dr = Rect::from_min_size(
                    Pos2::new(x, drums_outer.top() + 3.0),
                    Vec2::new(drum_w, drum_h),
                );
                paint_cylindrical_drum(
                    &ui.painter_at(dr),
                    dr,
                    &cur_digit.to_string(),
                    &next_digit.to_string(),
                    roll_frac,
                    false,
                );
            }

            let ux = drums_outer.left() + 3.0 + 7.0 * (drum_w + gap);
            let ur = Rect::from_min_size(
                Pos2::new(ux, drums_outer.top() + 3.0),
                Vec2::new(unit_w, drum_h),
            );
            paint_cylindrical_drum(
                &ui.painter_at(ur),
                ur,
                unit_str,
                if use_km { "M" } else { "KM" },
                0.0,
                true,
            );

            let sub_y = drums_outer.bottom() + 3.0;
            let pill_rect = Rect::from_min_size(
                Pos2::new(drums_outer.left() + 2.0, sub_y),
                Vec2::new(42.0, 18.0),
            );
            let pill_resp = ui
                .interact(pill_rect, ui.id().with("alt_mode_pill"), Sense::click())
                .on_hover_text("Cycle altitude reference: HAT / AGL / ASL");
            if pill_resp.clicked() {
                hud.alt_mode = hud.alt_mode.next();
            }
            let pill_bg = if pill_resp.is_pointer_button_down_on() {
                BUTTON_PRESSED_BG
            } else if pill_resp.hovered() {
                Color32::from_rgba_premultiplied(36, 48, 66, 236)
            } else {
                GLASS_BG
            };
            let pill_stroke = if pill_resp.is_pointer_button_down_on() {
                Stroke::new(1.2, BUTTON_PRESSED_BORDER)
            } else {
                Stroke::new(1.0, GLASS_BORDER)
            };
            p.rect_filled(pill_rect, CornerRadius::same(4), pill_bg);
            p.rect_stroke(pill_rect, CornerRadius::same(4), pill_stroke, StrokeKind::Inside);
            p.text(
                pill_rect.center(),
                Align2::CENTER_CENTER,
                hud.alt_mode.label(),
                FontId::monospace(10.0),
                Color32::from_rgb(138, 212, 255),
            );

            let vs_rect = Rect::from_min_size(
                Pos2::new(pill_rect.right() + 6.0, sub_y),
                Vec2::new(drums_outer.width() - 50.0, 18.0),
            );
            p.rect_filled(vs_rect, CornerRadius::same(4), GLASS_BG);
            p.rect_stroke(
                vs_rect,
                CornerRadius::same(4),
                Stroke::new(1.0, GLASS_BORDER),
                StrokeKind::Inside,
            );
            let vs_col = if vs_mps < -20.0 {
                Color32::from_rgb(245, 194, 88)
            } else {
                TEXT_PRIMARY
            };
            p.text(
                Pos2::new(vs_rect.left() + 8.0, vs_rect.center().y),
                Align2::LEFT_CENTER,
                format!("V/S {:+7.2} m/s", vs_mps),
                FontId::monospace(10.5),
                vs_col,
            );
            let phase_txt = if flight.paused {
                "PAUSED".to_string()
            } else if flight.active_warp > 1.05 {
                format!("{:.0}x", flight.active_warp)
            } else {
                "1x".to_string()
            };
            p.text(
                Pos2::new(vs_rect.right() - 7.0, vs_rect.center().y),
                Align2::RIGHT_CENTER,
                phase_txt,
                FontId::monospace(10.0),
                if flight.paused { AMBER_CLOCK } else { TEXT_MUTED },
            );
        });
}

fn paint_cylindrical_drum(
    p: &egui::Painter,
    rect: Rect,
    cur: &str,
    next: &str,
    roll_frac: f32,
    metallic: bool,
) {
    let mid_y = rect.center().y;
    let top_rect = Rect::from_min_max(rect.left_top(), Pos2::new(rect.right(), mid_y));
    let bot_rect = Rect::from_min_max(Pos2::new(rect.left(), mid_y), rect.right_bottom());
    if metallic {
        theme::add_vertical_gradient(
            p,
            top_rect,
            Color32::from_rgb(122, 128, 136),
            Color32::from_rgb(244, 246, 250),
        );
        theme::add_vertical_gradient(
            p,
            bot_rect,
            Color32::from_rgb(244, 246, 250),
            Color32::from_rgb(112, 118, 126),
        );
    } else {
        theme::add_vertical_gradient(
            p,
            top_rect,
            Color32::from_rgb(8, 10, 14),
            Color32::from_rgb(44, 50, 60),
        );
        theme::add_vertical_gradient(
            p,
            bot_rect,
            Color32::from_rgb(44, 50, 60),
            Color32::from_rgb(8, 10, 14),
        );
    }

    let h = rect.height();
    let dy = roll_frac * h * 0.85;
    let fg = if metallic {
        Color32::from_rgb(22, 26, 32)
    } else {
        Color32::from_rgb(234, 238, 244)
    };
    let font = FontId::monospace(if metallic { 16.0 } else { 21.0 });

    p.text(
        Pos2::new(rect.center().x, rect.center().y + dy),
        Align2::CENTER_CENTER,
        cur,
        font.clone(),
        fg,
    );
    if roll_frac > 0.01 {
        p.text(
            Pos2::new(rect.center().x, rect.center().y + dy - h * 0.85),
            Align2::CENTER_CENTER,
            next,
            font,
            fg,
        );
    }
    p.rect_stroke(
        rect,
        CornerRadius::same(2),
        Stroke::new(0.8, Color32::from_rgba_premultiplied(0, 0, 0, 180)),
        StrokeKind::Inside,
    );
}

// ============================================================================
// 2. TOP-RIGHT MISSION CLOCK / COMMS STATUS PILL + TOOLS DROPDOWN
// ============================================================================

fn format_met(t_s: f64) -> String {
    let total = t_s.max(0.0).floor() as u64;
    let yrs = total / (365 * 86400);
    let days = (total % (365 * 86400)) / 86400;
    let hrs = (total % 86400) / 3600;
    let mins = (total % 3600) / 60;
    let secs = total % 60;
    format!("T+ {yrs}y, {days}d, {hrs:02}:{mins:02}:{secs:02}")
}

fn draw_top_right_strip(
    ctx: &egui::Context,
    screen: Rect,
    flight: &LiveFlightSession,
    hud: &mut HudState,
) {
    let pill_w = 342.0_f32;
    let tools_w = 78.0_f32;
    let strip_h = 34.0_f32;
    let total_w = pill_w + 8.0 + tools_w;
    let pos = Pos2::new(screen.right() - total_w - 10.0, screen.top() + 8.0);

    let mut tools_btn_rect = Rect::NOTHING;

    egui::Area::new(egui::Id::new("hud_top_right_status"))
        .fixed_pos(pos)
        .interactable(true)
        .show(ctx, |ui| {
            let (row_rect, _) =
                ui.allocate_exact_size(Vec2::new(total_w, strip_h), Sense::hover());
            let p = ui.painter();

            let pill = Rect::from_min_size(row_rect.min, Vec2::new(pill_w, strip_h));
            p.rect_filled(pill, CornerRadius::same(9), GLASS_BG);
            p.rect_stroke(
                pill,
                CornerRadius::same(9),
                Stroke::new(1.0, GLASS_BORDER),
                StrokeKind::Inside,
            );

            let cc = Pos2::new(pill.left() + 18.0, pill.center().y);
            p.circle_stroke(cc, 7.0, Stroke::new(1.4, TEXT_PRIMARY));
            p.line_segment([cc, Pos2::new(cc.x, cc.y - 4.2)], Stroke::new(1.3, TEXT_PRIMARY));
            p.line_segment([cc, Pos2::new(cc.x + 3.2, cc.y + 1.5)], Stroke::new(1.3, TEXT_PRIMARY));

            let clk_rect = Rect::from_min_size(
                Pos2::new(pill.left() + 33.0, pill.top() + 4.0),
                Vec2::new(146.0, strip_h - 8.0),
            );
            p.rect_filled(clk_rect, CornerRadius::same(5), GLASS_DARK);
            let time_str = if hud.show_met {
                format_met(flight.current_telem().t_s)
            } else {
                format!(
                    "UTC 13:{:02}:{:02}",
                    (flight.current_telem().t_s as u64 / 60) % 60,
                    (flight.current_telem().t_s as u64) % 60
                )
            };
            p.text(
                clk_rect.center(),
                Align2::CENTER_CENTER,
                time_str,
                FontId::monospace(11.5),
                AMBER_CLOCK,
            );

            let met_rect = Rect::from_min_size(
                Pos2::new(clk_rect.right() + 5.0, pill.top() + 5.0),
                Vec2::new(36.0, strip_h - 10.0),
            );
            let met_resp = ui
                .interact(met_rect, ui.id().with("hud_met_toggle"), Sense::click())
                .on_hover_text("Toggle MET / UTC clock");
            if met_resp.clicked() {
                hud.show_met = !hud.show_met;
            }
            let met_bg = if met_resp.is_pointer_button_down_on() {
                BUTTON_PRESSED_BG
            } else if met_resp.hovered() {
                Color32::from_rgb(44, 52, 64)
            } else {
                Color32::from_rgb(30, 36, 46)
            };
            p.rect_filled(met_rect, CornerRadius::same(4), met_bg);
            p.rect_stroke(
                met_rect,
                CornerRadius::same(4),
                Stroke::new(
                    1.0,
                    if met_resp.is_pointer_button_down_on() {
                        BUTTON_PRESSED_BORDER
                    } else {
                        HAIRLINE_STRONG
                    },
                ),
                StrokeKind::Inside,
            );
            p.text(
                met_rect.center(),
                Align2::CENTER_CENTER,
                if hud.show_met { "MET" } else { "UTC" },
                FontId::proportional(10.5),
                TEXT_PRIMARY,
            );

            let comms = &flight.control.comms;
            let mut cx = met_rect.right() + 14.0;
            let cy = pill.center().y;
            let ant_col = if comms.dsn_direct { COMMS_GREEN } else { TEXT_MUTED };
            p.line_segment([Pos2::new(cx, cy + 6.0), Pos2::new(cx, cy - 3.0)], Stroke::new(1.5, ant_col));
            p.line_segment([Pos2::new(cx - 5.0, cy - 5.0), Pos2::new(cx, cy - 1.0)], Stroke::new(1.4, ant_col));
            p.line_segment([Pos2::new(cx + 5.0, cy - 5.0), Pos2::new(cx, cy - 1.0)], Stroke::new(1.4, ant_col));
            cx += 13.0;
            for b in 0..4u8 {
                let bh = 4.0 + (b as f32) * 3.2;
                let br = Rect::from_min_size(
                    Pos2::new(cx + (b as f32) * 4.5, cy + 7.0 - bh),
                    Vec2::new(2.8, bh),
                );
                let col = if b < comms.signal_bars { COMMS_GREEN } else { Color32::from_rgb(50, 58, 68) };
                p.rect_filled(br, CornerRadius::same(1), col);
            }
            cx += 28.0;
            let gc = Pos2::new(cx, cy);
            p.circle_stroke(gc, 7.2, Stroke::new(1.3, Color32::from_rgb(206, 214, 224)));
            p.line_segment([Pos2::new(gc.x - 6.8, gc.y), Pos2::new(gc.x + 6.8, gc.y)], Stroke::new(0.9, TEXT_MUTED));
            p.line_segment([Pos2::new(gc.x, gc.y - 6.8), Pos2::new(gc.x, gc.y + 6.8)], Stroke::new(0.9, TEXT_MUTED));
            cx += 21.0;
            let n0 = Pos2::new(cx - 5.0, cy + 5.0);
            let n1 = Pos2::new(cx - 5.0, cy - 5.0);
            let n2 = Pos2::new(cx + 6.0, cy - 5.0);
            let relay_col = if comms.relay_active { COMMS_GREEN } else { TEXT_MUTED };
            p.line_segment([n0, n1], Stroke::new(1.4, relay_col));
            p.line_segment([n1, n2], Stroke::new(1.4, relay_col));
            p.circle_filled(n0, 2.2, TEXT_PRIMARY);
            p.circle_filled(n1, 2.4, TEXT_PRIMARY);
            p.circle_filled(n2, 2.4, TEXT_PRIMARY);

            tools_btn_rect = Rect::from_min_size(
                Pos2::new(pill.right() + 8.0, row_rect.top()),
                Vec2::new(tools_w, strip_h),
            );
            let t_resp = ui
                .interact(tools_btn_rect, ui.id().with("hud_tools_dropdown_btn"), Sense::click())
                .on_hover_text("Open floating telemetry & GNC tool windows");
            if t_resp.clicked() {
                hud.tools_menu_open = !hud.tools_menu_open;
            }
            let t_bg = if t_resp.is_pointer_button_down_on() {
                BUTTON_PRESSED_BG
            } else if hud.tools_menu_open {
                Color32::from_rgba_premultiplied(24, 72, 108, 236)
            } else if t_resp.hovered() {
                Color32::from_rgba_premultiplied(28, 38, 52, 236)
            } else {
                GLASS_BG
            };
            let t_stroke = if t_resp.is_pointer_button_down_on() {
                Stroke::new(1.3, BUTTON_PRESSED_BORDER)
            } else if hud.tools_menu_open {
                Stroke::new(1.2, ACCENT)
            } else {
                Stroke::new(1.0, GLASS_BORDER)
            };
            p.rect_filled(tools_btn_rect, CornerRadius::same(9), t_bg);
            p.rect_stroke(tools_btn_rect, CornerRadius::same(9), t_stroke, StrokeKind::Inside);
            p.text(
                tools_btn_rect.center(),
                Align2::CENTER_CENTER,
                if hud.tools_menu_open { "TOOLS ▲" } else { "TOOLS ▼" },
                FontId::proportional(11.5),
                TEXT_PRIMARY,
            );
        });

    if hud.tools_menu_open {
        let drop_pos = Pos2::new(tools_btn_rect.right() - 210.0, tools_btn_rect.bottom() + 6.0);
        egui::Area::new(egui::Id::new("hud_tools_popover"))
            .fixed_pos(drop_pos)
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                Frame::new()
                    .fill(GLASS_DARK)
                    .stroke(Stroke::new(1.0, GLASS_BORDER))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::same(10))
                    .show(ui, |ui| {
                        ui.set_min_width(190.0);
                        ui.label(
                            egui::RichText::new("FLIGHT TOOLS")
                                .size(10.0)
                                .color(TEXT_MUTED)
                                .strong(),
                        );
                        ui.separator();
                        ui.checkbox(&mut hud.win_dv, "Delta-V Stats");
                        ui.checkbox(&mut hud.win_autopilot, "Autopilot Settings");
                        ui.checkbox(&mut hud.win_loops, "Flight Computer Loops");
                        ui.checkbox(&mut hud.win_craft, "Craft Info");
                        ui.checkbox(&mut hud.win_rcs, "RCS Info / Set");
                        ui.checkbox(&mut hud.win_gnc, "GNC Stats");
                        ui.checkbox(&mut hud.win_perf, "Sim & Perf");
                    });
            });
    }
}

// ============================================================================
// 3. BOTTOM-CENTER MODERN 3D ATTITUDE INDICATOR (NAVBALL)
// ============================================================================

fn draw_navball_cluster(
    ctx: &egui::Context,
    screen: Rect,
    flight: &mut LiveFlightSession,
    hud: &mut HudState,
) {
    let telem = flight.current_telem();
    let cluster_w = 340.0_f32;
    let cluster_h = 248.0_f32;
    let pos = Pos2::new(
        screen.center().x - cluster_w * 0.5,
        screen.bottom() - cluster_h - 6.0,
    );

    let up = DVec3::from_array(telem.pos_mci).normalize_or(DVec3::Y);
    let east = DVec3::new(-up.z, 0.0, up.x).normalize_or(DVec3::X);
    let north = up.cross(east).normalize_or(DVec3::Z);

    let q = telem.quat_body_to_mci;
    let dq = glam::DQuat::from_xyzw(q[1], q[2], q[3], q[0]).normalize();
    let mut b_right = (dq * DVec3::X).normalize();
    let mut b_up = (dq * DVec3::Y).normalize();
    let mut b_fwd = (dq * DVec3::Z).normalize();

    if flight.control.manual_override {
        let [dp, dy, dr] = flight.control.manual_euler_offset;
        if dp.abs() + dy.abs() + dr.abs() > 1e-4 {
            let rot = glam::DMat3::from_euler(glam::EulerRot::YXZ, dy as f64, dp as f64, dr as f64);
            let basis = glam::DMat3::from_cols(b_right, b_up, b_fwd) * rot;
            b_right = basis.x_axis.normalize();
            b_up = basis.y_axis.normalize();
            b_fwd = basis.z_axis.normalize();
        }
    }

    let to_nav = |v_mci: DVec3| -> Vec3 {
        Vec3::new(
            v_mci.dot(b_right) as f32,
            v_mci.dot(b_up) as f32,
            v_mci.dot(b_fwd) as f32,
        )
        .normalize_or_zero()
    };

    let enu_up = to_nav(up);
    let enu_north = to_nav(north);
    let enu_east = to_nav(east);

    let nose_n = b_fwd.dot(north);
    let nose_e = b_fwd.dot(east);
    let hdg_deg = nose_e.atan2(nose_n).to_degrees().rem_euclid(360.0);

    let vel_mci = DVec3::from_array(telem.vel_mci);
    let speed_mps = vel_mci.length();
    let prograde_nav = if speed_mps > 0.2 {
        Some(to_nav(vel_mci.normalize()))
    } else {
        None
    };
    let normal_mci = up.cross(vel_mci);
    let normal_nav = if normal_mci.length() > 1e-3 {
        Some(to_nav(normal_mci.normalize()))
    } else {
        None
    };

    let throttle = flight.effective_throttle();
    let mass_kg = (624.0 + telem.main_prop_kg).max(100.0) as f32;
    let thrust_n = 4000.0 * throttle;
    let g_force = ((thrust_n / mass_kg) / 9.80665).clamp(-5.0, 15.0);

    egui::Area::new(egui::Id::new("hud_navball_cluster"))
        .fixed_pos(pos)
        .interactable(true)
        .show(ctx, |ui| {
            let (area_rect, _) =
                ui.allocate_exact_size(Vec2::new(cluster_w, cluster_h), Sense::hover());
            let p = ui.painter();

            let nb_center = Pos2::new(area_rect.center().x + 14.0, area_rect.top() + 132.0);
            let sphere_r = 78.0_f32;
            let bezel_r = 104.0_f32;

            p.circle_filled(nb_center, bezel_r, Color32::from_rgba_premultiplied(18, 22, 30, 240));
            p.circle_stroke(nb_center, bezel_r, Stroke::new(1.5, GLASS_BORDER));

            draw_navball_arc_gauge(
                p,
                nb_center,
                (sphere_r + bezel_r) * 0.5,
                132.0_f32.to_radians(),
                228.0_f32.to_radians(),
                throttle,
                true,
            );
            let g_frac = ((g_force + 5.0) / 20.0).clamp(0.0, 1.0);
            draw_navball_arc_gauge(
                p,
                nb_center,
                (sphere_r + bezel_r) * 0.5,
                48.0_f32.to_radians(),
                -48.0_f32.to_radians(),
                g_frac,
                false,
            );

            paint_3d_navball(
                p,
                nb_center,
                sphere_r,
                enu_up,
                enu_north,
                enu_east,
                prograde_nav,
                normal_nav,
            );
            p.circle_stroke(nb_center, sphere_r, Stroke::new(1.4, Color32::from_rgb(38, 46, 58)));

            let vel_bar = Rect::from_center_size(
                Pos2::new(nb_center.x, nb_center.y - bezel_r + 14.0),
                Vec2::new(146.0, 36.0),
            );
            p.rect_filled(vel_bar, CornerRadius::same(7), GLASS_DARK);
            p.rect_stroke(
                vel_bar,
                CornerRadius::same(7),
                Stroke::new(1.2, GLASS_BORDER),
                StrokeKind::Inside,
            );
            let vel_resp = ui
                .interact(vel_bar, ui.id().with("navball_vel_mode"), Sense::click())
                .on_hover_text("Toggle Surface (SRF) / Orbit (ORB) velocity reference");
            if vel_resp.clicked() {
                hud.vel_mode = hud.vel_mode.toggle();
            }
            p.text(
                Pos2::new(vel_bar.center().x, vel_bar.top() + 10.0),
                Align2::CENTER_CENTER,
                format!("{}  ·  {}", hud.vel_mode.label(), telem.phase.label()),
                FontId::proportional(9.5),
                TEXT_MUTED,
            );
            p.text(
                Pos2::new(vel_bar.center().x, vel_bar.bottom() - 11.0),
                Align2::CENTER_CENTER,
                format!("{:.1} m/s", speed_mps),
                FontId::monospace(14.0),
                TEXT_PRIMARY,
            );

            let hdg_bar = Rect::from_center_size(
                Pos2::new(nb_center.x, nb_center.y + bezel_r - 12.0),
                Vec2::new(96.0, 22.0),
            );
            p.rect_filled(hdg_bar, CornerRadius::same(5), GLASS_DARK);
            p.rect_stroke(
                hdg_bar,
                CornerRadius::same(5),
                Stroke::new(1.0, GLASS_BORDER),
                StrokeKind::Inside,
            );
            let hdg_badge = Rect::from_min_size(
                Pos2::new(hdg_bar.left() + 3.0, hdg_bar.top() + 3.0),
                Vec2::new(34.0, 16.0),
            );
            p.rect_filled(hdg_badge, CornerRadius::same(3), Color32::from_rgb(76, 84, 96));
            p.text(
                hdg_badge.center(),
                Align2::CENTER_CENTER,
                "HDG",
                FontId::proportional(9.5),
                Color32::from_rgb(16, 20, 26),
            );
            p.text(
                Pos2::new(hdg_badge.right() + 6.0, hdg_bar.center().y),
                Align2::LEFT_CENTER,
                format!("{:03.0}°", hdg_deg),
                FontId::monospace(12.0),
                TEXT_PRIMARY,
            );

            // Top-left circular RCS toggle button
            let rcs_center = Pos2::new(vel_bar.left() - 14.0, vel_bar.center().y + 4.0);
            let rcs_r = 20.0_f32;
            let rcs_rect = Rect::from_center_size(rcs_center, Vec2::splat(rcs_r * 2.0));
            let rcs_resp = ui
                .interact(rcs_rect, ui.id().with("navball_rcs_btn"), Sense::click())
                .on_hover_text("Toggle RCS thrusters (R)");
            if rcs_resp.clicked() {
                flight.control.rcs_enabled = !flight.control.rcs_enabled;
            }
            let rcs_on = flight.control.rcs_enabled;
            if rcs_on {
                p.circle_filled(rcs_center, rcs_r + 2.5, Color32::from_rgba_unmultiplied(56, 204, 232, 45));
            }
            p.circle_filled(
                rcs_center,
                rcs_r,
                if rcs_resp.is_pointer_button_down_on() {
                    BUTTON_PRESSED_BG
                } else if rcs_on {
                    Color32::from_rgb(28, 86, 108)
                } else {
                    Color32::from_rgb(24, 28, 36)
                },
            );
            p.circle_stroke(
                rcs_center,
                rcs_r,
                Stroke::new(
                    1.6,
                    if rcs_resp.is_pointer_button_down_on() {
                        BUTTON_PRESSED_BORDER
                    } else if rcs_on {
                        RADIAL_CYAN
                    } else {
                        GLASS_BORDER
                    },
                ),
            );
            p.text(
                rcs_center,
                Align2::CENTER_CENTER,
                "RCS",
                FontId::proportional(11.0),
                if rcs_on { Color32::from_rgb(210, 248, 255) } else { TEXT_MUTED },
            );

            // Top-right glowing emerald-green circular RCAH toggle button
            let rcah_center = Pos2::new(vel_bar.right() + 14.0, vel_bar.center().y + 4.0);
            let rcah_r = 21.0_f32;
            let rcah_rect = Rect::from_center_size(rcah_center, Vec2::splat(rcah_r * 2.0));
            let rcah_resp = ui
                .interact(rcah_rect, ui.id().with("navball_rcah_btn"), Sense::click())
                .on_hover_text("Toggle RCAH — Rate Command / Attitude Hold (T, hold F to invert)");
            if rcah_resp.clicked() {
                flight.control.rcah_enabled = !flight.control.rcah_enabled;
            }
            let rcah_on = flight.control.rcah_effective();
            if rcah_on {
                p.circle_filled(rcah_center, rcah_r + 5.0, Color32::from_rgba_unmultiplied(104, 226, 140, 48));
                p.circle_filled(rcah_center, rcah_r + 2.0, Color32::from_rgba_unmultiplied(104, 226, 140, 90));
            }
            p.circle_filled(
                rcah_center,
                rcah_r,
                if rcah_resp.is_pointer_button_down_on() {
                    BUTTON_PRESSED_BG
                } else if rcah_on {
                    RCAH_GREEN
                } else {
                    Color32::from_rgb(24, 28, 36)
                },
            );
            p.circle_stroke(
                rcah_center,
                rcah_r,
                Stroke::new(
                    1.6,
                    if rcah_resp.is_pointer_button_down_on() {
                        BUTTON_PRESSED_BORDER
                    } else if rcah_on {
                        Color32::from_rgb(212, 255, 224)
                    } else {
                        GLASS_BORDER
                    },
                ),
            );
            p.text(
                rcah_center,
                Align2::CENTER_CENTER,
                "RCAH",
                FontId::proportional(10.5),
                if rcah_on { Color32::from_rgb(10, 32, 18) } else { TEXT_MUTED },
            );

            // Compact vertical stack of circular mode-hold buttons along the left rim
            for (idx, mode) in RcahHoldMode::ALL.iter().enumerate() {
                let row = idx % 4;
                let col = idx / 4;
                let mx = nb_center.x - bezel_r - 22.0 - (col as f32) * 26.0;
                let my = nb_center.y - 42.0 + (row as f32) * 27.0;
                let mc = Pos2::new(mx, my);
                let mr = 11.5_f32;
                let mrect = Rect::from_center_size(mc, Vec2::splat(mr * 2.0));
                let mresp = ui
                    .interact(mrect, ui.id().with(("rcah_mode", idx)), Sense::click())
                    .on_hover_text(format!("RCAH Mode: {}", mode.name()));
                if mresp.clicked() {
                    flight.control.rcah_mode = *mode;
                    flight.control.rcah_enabled = true;
                }
                let active = flight.control.rcah_mode == *mode && rcah_on;
                let mbg = if mresp.is_pointer_button_down_on() {
                    BUTTON_PRESSED_BG
                } else if active {
                    Color32::from_rgb(24, 84, 58)
                } else if mresp.hovered() {
                    Color32::from_rgb(36, 44, 56)
                } else {
                    GLASS_DARK
                };
                p.circle_filled(mc, mr, mbg);
                p.circle_stroke(
                    mc,
                    mr,
                    Stroke::new(
                        1.1,
                        if active {
                            RCAH_GREEN
                        } else if mresp.is_pointer_button_down_on() {
                            BUTTON_PRESSED_BORDER
                        } else {
                            GLASS_BORDER
                        },
                    ),
                );
                p.text(
                    mc,
                    Align2::CENTER_CENTER,
                    mode.short_label(),
                    FontId::monospace(7.5),
                    if active { RCAH_GREEN } else { TEXT_PRIMARY },
                );
            }
        });
}

fn draw_navball_arc_gauge(
    p: &egui::Painter,
    center: Pos2,
    r: f32,
    start_rad: f32,
    end_rad: f32,
    frac: f32,
    is_left: bool,
) {
    let steps = 20usize;
    for i in 0..=steps {
        let t = i as f32 / steps as f32;
        let a = start_rad + (end_rad - start_rad) * t;
        let len = if i % 5 == 0 { 6.5 } else { 3.2 };
        let p0 = Pos2::new(center.x + a.cos() * (r - len * 0.5), center.y + a.sin() * (r - len * 0.5));
        let p1 = Pos2::new(center.x + a.cos() * (r + len * 0.5), center.y + a.sin() * (r + len * 0.5));
        let col = if t > 0.80 {
            Color32::from_rgb(218, 66, 82)
        } else if !is_left && t > 0.18 && t < 0.34 {
            COMMS_GREEN
        } else {
            Color32::from_rgb(176, 186, 198)
        };
        p.line_segment([p0, p1], Stroke::new(if i % 5 == 0 { 1.4 } else { 0.9 }, col));
    }

    let mid_a = (start_rad + end_rad) * 0.5;
    p.text(
        Pos2::new(center.x + mid_a.cos() * (r + 1.0), center.y + mid_a.sin() * (r + 1.0)),
        Align2::CENTER_CENTER,
        if is_left { "THR" } else { "G" },
        FontId::monospace(8.5),
        TEXT_MUTED,
    );

    let pa = start_rad + (end_rad - start_rad) * frac.clamp(0.0, 1.0);
    let tip = Pos2::new(center.x + pa.cos() * (r - 6.0), center.y + pa.sin() * (r - 6.0));
    let base_c = Pos2::new(center.x + pa.cos() * (r + 5.5), center.y + pa.sin() * (r + 5.5));
    let tang = Vec2::new(-pa.sin(), pa.cos()) * 4.5;
    p.add(Shape::convex_polygon(
        vec![tip, base_c + tang, base_c - tang],
        Color32::WHITE,
        Stroke::new(0.8, Color32::from_rgb(20, 24, 30)),
    ));
}

#[allow(clippy::too_many_arguments)]
fn paint_3d_navball(
    p: &egui::Painter,
    center: Pos2,
    r: f32,
    enu_up: Vec3,
    enu_north: Vec3,
    enu_east: Vec3,
    prograde: Option<Vec3>,
    normal: Option<Vec3>,
) {
    p.circle_filled(center, r, NAV_NADIR);

    let proj = |v: Vec3| -> Pos2 { Pos2::new(center.x + v.x * r, center.y - v.y * r) };
    let bands = 10usize;
    let segs = 36usize;
    for b in 0..bands {
        let lat0 = (b as f32 / bands as f32) * FRAC_PI_2;
        let lat1 = ((b + 1) as f32 / bands as f32) * FRAC_PI_2;
        for s in 0..segs {
            let lon0 = (s as f32 / segs as f32) * TAU;
            let lon1 = ((s + 1) as f32 / segs as f32) * TAU;
            let dir = |lat: f32, lon: f32| -> Vec3 {
                enu_up * lat.sin() + (enu_north * lon.cos() + enu_east * lon.sin()) * lat.cos()
            };
            let v00 = dir(lat0, lon0);
            let v10 = dir(lat0, lon1);
            let v11 = dir(lat1, lon1);
            let v01 = dir(lat1, lon0);
            if v00.z > -0.05 && v10.z > -0.05 && v11.z > -0.05 && v01.z > -0.05 {
                let shade = 0.78 + 0.22 * ((v00.z + v11.z) * 0.5).clamp(0.0, 1.0);
                let col = Color32::from_rgb(
                    (NAV_SKY.r() as f32 * shade) as u8,
                    (NAV_SKY.g() as f32 * shade) as u8,
                    (NAV_SKY.b() as f32 * shade) as u8,
                );
                p.add(Shape::convex_polygon(
                    vec![proj(v00), proj(v10), proj(v11), proj(v01)],
                    col,
                    Stroke::NONE,
                ));
            }
        }
    }

    for &deg in &[-60.0_f32, -45.0, -30.0, -15.0, 0.0, 15.0, 30.0, 45.0, 60.0] {
        let lat = deg.to_radians();
        let is_horizon = deg.abs() < 0.1;
        let col = if is_horizon {
            Color32::WHITE
        } else if deg > 0.0 {
            Color32::from_rgba_unmultiplied(238, 244, 250, 210)
        } else {
            NAV_LADDER_NADIR
        };
        let width = if is_horizon { 2.2 } else { 1.0 };
        let steps = 48usize;
        for i in 0..steps {
            let a0 = (i as f32 / steps as f32) * TAU;
            let a1 = ((i + 1) as f32 / steps as f32) * TAU;
            let v0 = enu_up * lat.sin() + (enu_north * a0.cos() + enu_east * a0.sin()) * lat.cos();
            let v1 = enu_up * lat.sin() + (enu_north * a1.cos() + enu_east * a1.sin()) * lat.cos();
            if v0.z > 0.02 && v1.z > 0.02 {
                p.line_segment([proj(v0), proj(v1)], Stroke::new(width, col));
            }
        }
    }

    for &(hdg_d, lbl) in &[
        (0.0_f32, "N"),
        (45.0, "45"),
        (90.0, "E"),
        (135.0, "135"),
        (180.0, "S"),
        (225.0, "225"),
        (270.0, "W"),
        (315.0, "315"),
    ] {
        let lon = hdg_d.to_radians();
        let hv = enu_north * lon.cos() + enu_east * lon.sin();
        if hv.z > 0.18 {
            p.text(
                proj(hv),
                Align2::CENTER_CENTER,
                lbl,
                FontId::monospace(if lbl.len() == 1 { 11.5 } else { 9.0 }),
                Color32::WHITE,
            );
        }
    }

    if let Some(pg) = prograde {
        if pg.z > 0.05 {
            let c = proj(pg);
            p.circle_stroke(c, 6.5, Stroke::new(2.0, PROGRADE_LIME));
            p.circle_filled(c, 1.8, PROGRADE_LIME);
            p.line_segment([Pos2::new(c.x - 10.0, c.y), Pos2::new(c.x - 6.5, c.y)], Stroke::new(1.8, PROGRADE_LIME));
            p.line_segment([Pos2::new(c.x + 6.5, c.y), Pos2::new(c.x + 10.0, c.y)], Stroke::new(1.8, PROGRADE_LIME));
            p.line_segment([Pos2::new(c.x, c.y - 10.0), Pos2::new(c.x, c.y - 6.5)], Stroke::new(1.8, PROGRADE_LIME));
        }
        let rg = -pg;
        if rg.z > 0.05 {
            let c = proj(rg);
            p.circle_stroke(c, 6.5, Stroke::new(2.0, PROGRADE_LIME));
            p.line_segment([Pos2::new(c.x - 4.5, c.y - 4.5), Pos2::new(c.x + 4.5, c.y + 4.5)], Stroke::new(1.8, PROGRADE_LIME));
            p.line_segment([Pos2::new(c.x - 4.5, c.y + 4.5), Pos2::new(c.x + 4.5, c.y - 4.5)], Stroke::new(1.8, PROGRADE_LIME));
        }
    }
    if let Some(nm) = normal {
        if nm.z > 0.05 {
            let c = proj(nm);
            let pts = vec![
                Pos2::new(c.x, c.y - 7.5),
                Pos2::new(c.x + 7.0, c.y + 5.5),
                Pos2::new(c.x - 7.0, c.y + 5.5),
            ];
            p.add(Shape::closed_line(pts, Stroke::new(2.0, NORMAL_MAGENTA)));
        }
        let anm = -nm;
        if anm.z > 0.05 {
            let c = proj(anm);
            let pts = vec![
                Pos2::new(c.x, c.y + 7.5),
                Pos2::new(c.x + 7.0, c.y - 5.5),
                Pos2::new(c.x - 7.0, c.y - 5.5),
            ];
            p.add(Shape::closed_line(pts, Stroke::new(2.0, NORMAL_MAGENTA)));
        }
    }
    if enu_up.z > 0.05 {
        let c = proj(enu_up);
        p.circle_stroke(c, 5.5, Stroke::new(1.6, RADIAL_CYAN));
        p.circle_filled(c, 1.5, RADIAL_CYAN);
    }

    let d_pts = vec![
        Pos2::new(center.x, center.y - 4.5),
        Pos2::new(center.x + 4.5, center.y),
        Pos2::new(center.x, center.y + 4.5),
        Pos2::new(center.x - 4.5, center.y),
    ];
    p.add(Shape::convex_polygon(d_pts, NAV_ORANGE, Stroke::NONE));
    p.line_segment(
        [Pos2::new(center.x - 26.0, center.y - 2.0), Pos2::new(center.x - 8.5, center.y - 2.0)],
        Stroke::new(3.0, NAV_ORANGE),
    );
    p.line_segment(
        [Pos2::new(center.x + 8.5, center.y - 2.0), Pos2::new(center.x + 26.0, center.y - 2.0)],
        Stroke::new(3.0, NAV_ORANGE),
    );
}

// ============================================================================
// 4. FLOATING DARK-GLASS UTILITY WINDOWS (FROM TOOLS DROPDOWN)
// ============================================================================

fn dark_window_frame() -> Frame {
    Frame::new()
        .fill(GLASS_BG)
        .stroke(Stroke::new(1.0, GLASS_BORDER))
        .corner_radius(CornerRadius::same(7))
        .inner_margin(Margin::same(10))
}

fn kv_row(ui: &mut Ui, k: &str, v: &str, col: Color32) {
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(k).size(11.0).color(TEXT_MUTED));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(egui::RichText::new(v).size(11.0).monospace().color(col));
        });
    });
}

fn draw_floating_windows(
    ctx: &egui::Context,
    vehicle: &VehicleManifest,
    scenario: &ScenarioManifest,
    flight: &mut LiveFlightSession,
    hud: &mut HudState,
    action: &mut HudAction,
) {
    let telem = flight.current_telem();
    let eff_thr = flight.effective_throttle();
    let omega = flight.effective_omega_body();
    let wet_mass = (vehicle.dry_mass_kg + telem.main_prop_kg).max(1.0);
    let dry_mass = vehicle.dry_mass_kg.max(1.0).min(wet_mass);
    let prop_kg = (wet_mass - dry_mass).max(0.0);
    let isp_s = vehicle.nozzle_isp_s.max(250.0);
    let cos_factor = if hud.dv_cosine_losses {
        (flight.tvc.pitch_rad.hypot(flight.tvc.yaw_rad)).cos() as f64
    } else {
        1.0
    };
    let dv_rem = (isp_s * 9.80665 * (wet_mass / dry_mass).ln() * cos_factor).max(0.0);
    let mdot = 4000.0 / (isp_s * 9.80665);
    let burn_s = if mdot > 1e-4 { prop_kg / mdot } else { 0.0 };
    let twr_lunar = (4000.0 * eff_thr as f64) / (wet_mass * 1.6242);

    if hud.win_dv {
        egui::Window::new("Delta-V Stats")
            .open(&mut hud.win_dv)
            .collapsible(true)
            .resizable(false)
            .default_pos([18.0, 62.0])
            .default_width(250.0)
            .frame(dark_window_frame())
            .show(ctx, |ui| {
                ui.checkbox(&mut hud.dv_cosine_losses, "ΔV include cosine losses");
                ui.separator();
                kv_row(ui, "Stage ΔV (vac)", &format!("{dv_rem:.1} m/s"), TEXT_PRIMARY);
                kv_row(ui, "Propellant", &format!("{prop_kg:.1} kg"), TEXT_PRIMARY);
                kv_row(ui, "Burn Time (100%)", &format!("{burn_s:.1} s"), TEXT_PRIMARY);
                kv_row(ui, "Lunar TWR (live)", &format!("{twr_lunar:.2}"), AMBER_CLOCK);
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut hud.dv_dhms, true, "dhms");
                    ui.selectable_value(&mut hud.dv_dhms, false, "sec");
                });
            });
    }

    if hud.win_autopilot {
        egui::Window::new("Autopilot Settings")
            .open(&mut hud.win_autopilot)
            .collapsible(true)
            .resizable(false)
            .default_pos([18.0, 232.0])
            .default_width(258.0)
            .frame(dark_window_frame())
            .show(ctx, |ui| {
                kv_row(ui, "PDI Phase", telem.phase.label(), TEXT_PRIMARY);
                kv_row(
                    ui,
                    "Target Site",
                    &format!("{:.2}°N, {:.2}°E", scenario.latitude_deg, scenario.longitude_deg),
                    TEXT_PRIMARY,
                );
                ui.separator();
                ui.horizontal(|ui| {
                    if ui
                        .selectable_label(!flight.control.manual_override, "Autopilot")
                        .clicked()
                    {
                        flight.control.reset_manual(telem.throttle as f32);
                    }
                    if ui
                        .selectable_label(flight.control.manual_override, "RCAH Manual")
                        .clicked()
                    {
                        flight.control.manual_override = true;
                    }
                });
                ui.checkbox(&mut flight.control.rcah_enabled, "RCAH Active (T)");
                ui.checkbox(&mut flight.control.precision_mode, "Precision Control");
                ui.checkbox(&mut flight.control.gear_deployed, "Landing Gear Deployed (G)");
                ui.checkbox(&mut flight.control.lights_on, "Exterior Lights / Fill (U)");
            });
    }

    if hud.win_loops {
        egui::Window::new("Flight Computer Loops")
            .open(&mut hud.win_loops)
            .collapsible(true)
            .resizable(false)
            .default_pos([286.0, 62.0])
            .default_width(255.0)
            .frame(dark_window_frame())
            .show(ctx, |ui| {
                kv_row(ui, "Physics Tick", "200 Hz (5.0 ms)", COMMS_GREEN);
                kv_row(ui, "Active Phase", telem.phase.label(), TEXT_PRIMARY);
                kv_row(ui, "Cmd Throttle", &format!("{:.1}%", eff_thr * 100.0), TEXT_PRIMARY);
                kv_row(
                    ui,
                    "Guidance Mode",
                    if flight.control.manual_override {
                        flight.control.rcah_mode.name()
                    } else {
                        "PVG-3D Closed Loop"
                    },
                    Color32::from_rgb(138, 212, 255),
                );
                kv_row(
                    ui,
                    "Rate Err |ω|",
                    &format!("{:.4} rad/s", (omega[0] * omega[0] + omega[1] * omega[1] + omega[2] * omega[2]).sqrt()),
                    TEXT_PRIMARY,
                );
                kv_row(ui, "Render Tick", &format!("{:.2} ms", flight.last_render_ms), TEXT_PRIMARY);
            });
    }

    if hud.win_craft {
        egui::Window::new("Craft Info")
            .open(&mut hud.win_craft)
            .collapsible(true)
            .resizable(false)
            .default_pos([286.0, 232.0])
            .default_width(245.0)
            .frame(dark_window_frame())
            .show(ctx, |ui| {
                kv_row(ui, "Vehicle", &vehicle.display_name, TEXT_PRIMARY);
                kv_row(ui, "Wet Mass", &format!("{wet_mass:.1} kg"), TEXT_PRIMARY);
                kv_row(ui, "Dry Mass", &format!("{dry_mass:.1} kg"), TEXT_PRIMARY);
                kv_row(ui, "Propellant", &format!("{prop_kg:.1} kg"), TEXT_PRIMARY);
                kv_row(
                    ui,
                    "Contact Legs",
                    &format!("{} / 6", telem.footpad_contacts),
                    if telem.footpad_contacts > 0 { COMMS_GREEN } else { TEXT_PRIMARY },
                );
                kv_row(
                    ui,
                    "Bell Thermal",
                    &format!("{:.0}% ({:.0} K)", flight.bell_thermal.heat * 100.0, 290.0 + flight.bell_thermal.heat * 1850.0),
                    AMBER_CLOCK,
                );
                kv_row(
                    ui,
                    "Main Engine",
                    if eff_thr > 0.01 { "FIRING" } else { "CUTOFF" },
                    if eff_thr > 0.01 { COMMS_GREEN } else { TEXT_MUTED },
                );
            });
    }

    if hud.win_rcs {
        egui::Window::new("RCS Info / Set")
            .open(&mut hud.win_rcs)
            .collapsible(true)
            .resizable(false)
            .default_pos([556.0, 62.0])
            .default_width(250.0)
            .frame(dark_window_frame())
            .show(ctx, |ui| {
                ui.checkbox(&mut flight.control.rcs_enabled, "RCS Enabled (R)");
                let mask = flight.rcs_pulse.active_mask;
                kv_row(ui, "Active Jets", &format!("{} / 16", mask.count_ones()), RADIAL_CYAN);
                ui.separator();
                for q in 0..4u32 {
                    let qbits = (mask >> (q * 4)) & 0xF;
                    let fmt_bit = |b: u32| if (qbits & (1 << b)) != 0 { "●" } else { "○" };
                    kv_row(
                        ui,
                        &format!("Quad Q{q}"),
                        &format!("+X{} -X{} +Y{} -Y{}", fmt_bit(0), fmt_bit(1), fmt_bit(2), fmt_bit(3)),
                        if qbits != 0 { RADIAL_CYAN } else { TEXT_MUTED },
                    );
                }
                ui.separator();
                ui.add(egui::Slider::new(&mut flight.control.rcs_deadband_rad_s, 0.001..=0.05).text("Deadband"));
                ui.add(egui::Slider::new(&mut flight.control.rcs_mib_s, 0.015..=0.12).text("MIB (s)"));
            });
    }

    if hud.win_gnc {
        egui::Window::new("GNC Stats")
            .open(&mut hud.win_gnc)
            .collapsible(true)
            .resizable(false)
            .default_pos([556.0, 260.0])
            .default_width(255.0)
            .frame(dark_window_frame())
            .show(ctx, |ui| {
                kv_row(
                    ui,
                    "TVC Pitch / Yaw",
                    &format!(
                        "{:+.2}° / {:+.2}°",
                        flight.tvc.pitch_rad.to_degrees(),
                        flight.tvc.yaw_rad.to_degrees()
                    ),
                    TEXT_PRIMARY,
                );
                kv_row(
                    ui,
                    "ω_body (rad/s)",
                    &format!("{:+.3} {:+.3} {:+.3}", omega[0], omega[1], omega[2]),
                    TEXT_PRIMARY,
                );
                kv_row(
                    ui,
                    "RCAH",
                    &format!(
                        "{} ({})",
                        if flight.control.rcah_effective() { "ON" } else { "OFF" },
                        flight.control.rcah_mode.short_label()
                    ),
                    if flight.control.rcah_effective() { RCAH_GREEN } else { TEXT_MUTED },
                );
                kv_row(ui, "HAT", &format!("{:.2} m", telem.hat_m), TEXT_PRIMARY);
                kv_row(ui, "Tilt", &format!("{:.2}°", telem.tilt_deg), TEXT_PRIMARY);
                kv_row(ui, "Site Offset", &format!("{:.1} m", telem.range_to_site_m), TEXT_PRIMARY);
            });
    }

    if hud.win_perf {
        let (p50, p95) = flight.perf_p50_p95_ms();
        egui::Window::new("Sim & Perf")
            .open(&mut hud.win_perf)
            .collapsible(true)
            .resizable(false)
            .default_pos([826.0, 62.0])
            .default_width(252.0)
            .frame(dark_window_frame())
            .show(ctx, |ui| {
                kv_row(ui, "Render p50 / p95", &format!("{p50:.1} / {p95:.1} ms"), COMMS_GREEN);
                kv_row(ui, "Viewport", &format!("{}×{} px", flight.width, flight.height), TEXT_PRIMARY);
                kv_row(ui, "Warp", &format!("{:.0}x", flight.active_warp), AMBER_CLOCK);
                ui.separator();
                ui.horizontal(|ui| {
                    if ui.button(if flight.paused { "Resume" } else { "Pause" }).clicked() {
                        flight.paused = !flight.paused;
                    }
                    if ui.button("-").clicked() {
                        flight.decrease_warp();
                    }
                    if ui.button("+").clicked() {
                        flight.increase_warp();
                    }
                    if ui.selectable_label(flight.adaptive_warp, "Auto").clicked() {
                        flight.adaptive_warp = !flight.adaptive_warp;
                    }
                });
                ui.separator();
                ui.label(egui::RichText::new("Camera Presets (V / 1-5 / backtick)").size(10.0).color(TEXT_MUTED));
                for (idx, preset) in CameraPreset::ALL.iter().enumerate() {
                    if ui
                        .selectable_label(flight.camera.preset == *preset, format!("{}  {}", idx + 1, preset.label()))
                        .clicked()
                    {
                        flight.camera.set_preset(*preset, telem.hat_m);
                    }
                }
                ui.separator();
                ui.horizontal(|ui| {
                    if ui.button("Restart (F5)").clicked() {
                        *action = HudAction::Restart;
                    }
                    if ui.button("Site Map (M)").clicked() {
                        *action = HudAction::OpenSiteSelector;
                    }
                });
            });
    }
}
