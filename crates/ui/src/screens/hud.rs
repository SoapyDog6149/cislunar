//! Phase 4D SpaceX Starship Glass Cockpit HUD, Fixed 3D NavBall, Esc Pause Modal & Live Settings.
//!
//! Layout (anchored dynamically to `ctx.screen_rect()` with safe outer padding — zero DPI clipping):
//! - Top-Left: Mission Clock (`MET` / full `YYYY-MM-DD HH:MM:SS UTC`), comms link, & integrated Time Warp bar
//! - Top-Center: Minimal Mechanical Rolling-Drum Altimeter (`HAT`/`AGL`/`ASL` + `V/S` only)
//! - Top-Right: Right-anchored `TOOLS ▾` dropdown -> compact (236 px) SpaceX-glass floating utility windows
//! - Bottom-Center: Fixed 3D NavBall (SpaceX-glass bezel, pitch ladder, orbital vectors, `RCAH`/`RCS`, `HDG`)
//! - Centered Modal: `Esc` freezes physics & opens `SIM PAUSED` modal with real persisted `Settings` & `Controls`.
//!
//! Terminology lock: ALWAYS `RCAH` (Rate Command / Attitude Hold), NEVER legacy acronyms.

use std::f32::consts::{FRAC_PI_2, TAU};

use egui::{
    Align2, Color32, CornerRadius, FontId, Frame, Margin, Pos2, Rect, Sense, Shape, Slider,
    Stroke, StrokeKind, TextureHandle, TextureOptions, Ui, Vec2,
};
use glam::{DVec3, Vec3};

use crate::contracts::{ScenarioManifest, VehicleManifest};
use crate::flight::{CameraPreset, LiveFlightSession, RcahHoldMode};
use crate::live_settings::LiveSimSettings;

/// Action returned from the live in-game HUD back to the top-level app shell.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HudAction {
    None,
    Restart,
    OpenSiteSelector,
    ReturnToSiteSelect,
    ReturnToMenu,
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
    Orbital,
}

impl VelMode {
    pub fn label(self) -> &'static str {
        match self {
            VelMode::Surface => "SRF",
            VelMode::Orbital => "ORB",
        }
    }

    pub fn toggle(self) -> Self {
        match self {
            VelMode::Surface => VelMode::Orbital,
            VelMode::Orbital => VelMode::Surface,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PauseSubView {
    Menu,
    Settings,
    Controls,
}

/// Persistent UI state for the Phase 4D SpaceX-glass cockpit HUD.
#[derive(Clone)]
pub struct HudState {
    pub alt_mode: AltMode,
    pub vel_mode: VelMode,
    pub show_utc: bool,
    pub clock_initialized: bool,
    pub tools_menu_open: bool,
    pub win_delta_v: bool,
    pub win_autopilot: bool,
    pub win_flight_loops: bool,
    pub win_craft_info: bool,
    pub win_rcs: bool,
    pub win_gnc: bool,
    pub win_sim_perf: bool,
    pub dv_include_cosine: bool,
    pub pause_modal_open: bool,
    pub pause_subview: PauseSubView,
    pub settings_status: Option<String>,
    pub windows_initialized: bool,
    pub navball_tex: Option<TextureHandle>,
}

impl Default for HudState {
    fn default() -> Self {
        Self {
            alt_mode: AltMode::Hat,
            vel_mode: VelMode::Surface,
            show_utc: false,
            clock_initialized: false,
            tools_menu_open: false,
            win_delta_v: false,
            win_autopilot: false,
            win_flight_loops: false,
            win_craft_info: false,
            win_rcs: false,
            win_gnc: false,
            win_sim_perf: false,
            dv_include_cosine: true,
            pause_modal_open: false,
            pause_subview: PauseSubView::Menu,
            settings_status: None,
            windows_initialized: false,
            navball_tex: None,
        }
    }
}

// SpaceX Starship dark frosted-glass palette
const TEXT_HI: Color32 = Color32::from_rgb(238, 242, 248);
const TEXT_MID: Color32 = Color32::from_rgb(168, 178, 194);
const TEXT_DIM: Color32 = Color32::from_rgb(112, 122, 138);
const ACCENT_ICE: Color32 = Color32::from_rgb(164, 206, 244);
const ACCENT_OK: Color32 = Color32::from_rgb(116, 214, 152);
const ACCENT_WARN: Color32 = Color32::from_rgb(234, 176, 78);
const NAV_SKY: Color32 = Color32::from_rgb(56, 114, 158);
const NAV_NADIR: Color32 = Color32::from_rgb(12, 15, 21);
const NAV_LADDER_NADIR: Color32 = Color32::from_rgb(112, 156, 190);
const NAV_ORANGE: Color32 = Color32::from_rgb(242, 116, 48);
const PROGRADE_LIME: Color32 = Color32::from_rgb(176, 224, 68);
const NORMAL_MAGENTA: Color32 = Color32::from_rgb(206, 86, 224);
const RADIAL_CYAN: Color32 = Color32::from_rgb(76, 204, 232);

fn glass_bg(opacity: f32) -> Color32 {
    let a = (opacity.clamp(0.45, 0.95) * 235.0).round() as u8;
    Color32::from_rgba_unmultiplied(11, 15, 22, a)
}

fn glass_dark(opacity: f32) -> Color32 {
    let a = ((opacity + 0.10).clamp(0.55, 0.98) * 244.0).round() as u8;
    Color32::from_rgba_unmultiplied(8, 11, 16, a)
}

fn glass_border() -> Color32 {
    Color32::from_rgba_unmultiplied(178, 196, 220, 56)
}

fn glass_border_active() -> Color32 {
    Color32::from_rgba_unmultiplied(216, 230, 248, 128)
}

fn glass_btn(ui: &mut Ui, label: &str, active: bool, w: f32, h: f32, opacity: f32) -> egui::Response {
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, h), Sense::click());
    let bg = if resp.is_pointer_button_down_on() {
        Color32::from_rgba_unmultiplied(4, 6, 10, 245) // unmistakable darker pressed fill
    } else if active {
        Color32::from_rgba_unmultiplied(42, 62, 86, ((opacity + 0.12).min(0.96) * 235.0) as u8)
    } else if resp.hovered() {
        Color32::from_rgba_unmultiplied(26, 34, 46, ((opacity + 0.08).min(0.95) * 235.0) as u8)
    } else {
        glass_bg(opacity)
    };
    let border = if resp.is_pointer_button_down_on() {
        ACCENT_ICE
    } else if active {
        glass_border_active()
    } else {
        glass_border()
    };
    ui.painter().rect(
        rect,
        CornerRadius::same(4),
        bg,
        Stroke::new(1.0_f32, border),
        StrokeKind::Inside,
    );
    ui.painter().text(
        rect.center(),
        Align2::CENTER_CENTER,
        label,
        FontId::monospace(10.5),
        if active { TEXT_HI } else { TEXT_MID },
    );
    resp
}

#[allow(clippy::too_many_arguments)]
pub fn show(
    ctx: &egui::Context,
    ui: &mut Ui,
    vehicle: &VehicleManifest,
    scenario: &ScenarioManifest,
    flight: &mut LiveFlightSession,
    hud: &mut HudState,
    live_settings: &mut LiveSimSettings,
    viewport_tex: &mut Option<TextureHandle>,
) -> HudAction {
    if !hud.clock_initialized {
        hud.show_utc = live_settings.clock_default_utc;
        hud.clock_initialized = true;
    }

    let mut action = HudAction::None;
    let rect = ctx.screen_rect();
    let opacity = live_settings.glass_opacity;

    // 1. Upload & display native-resolution 3D frame (zero stretching).
    let frame = &flight.latest_frame;
    let color_img = egui::ColorImage::from_rgba_unmultiplied(
        [frame.width as usize, frame.height as usize],
        &frame.rgba,
    );
    match viewport_tex {
        Some(handle) => handle.set(color_img, TextureOptions::LINEAR),
        None => {
            *viewport_tex = Some(ctx.load_texture(
                "live_descent_viewport",
                color_img,
                TextureOptions::LINEAR,
            ));
        }
    }
    if let Some(handle) = viewport_tex.as_ref() {
        ui.painter().image(
            handle.id(),
            rect,
            Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)),
            Color32::WHITE,
        );
    }

    // 2. Viewport mouse camera controls (disabled while pause modal is open).
    let vp_resp = ui.interact(rect, ui.id().with("live_vp"), Sense::click_and_drag());
    if !hud.pause_modal_open && !ctx.is_pointer_over_area() {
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
        let scroll = ctx.input(|i| i.raw_scroll_delta.y);
        if scroll.abs() > 0.1 {
            flight.camera.zoom(scroll);
        }
    }

    // 3. Esc toggles SIM PAUSED modal (freezes physics clock; NEVER exits or jumps to Site Selector!).
    if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
        if hud.pause_modal_open {
            if hud.pause_subview != PauseSubView::Menu {
                hud.pause_subview = PauseSubView::Menu;
            } else {
                hud.pause_modal_open = false;
                flight.paused = false;
            }
        } else {
            hud.pause_modal_open = true;
            hud.pause_subview = PauseSubView::Menu;
            hud.tools_menu_open = false;
            flight.paused = true;
        }
    }

    // 4. Standard KSP keybinds (active only when pause modal is closed and no text widget owns keyboard).
    if !hud.pause_modal_open && !ctx.wants_keyboard_input() {
        let hat_m = flight.current_telem().hat_m;
        let dt_s = ctx.input(|i| i.unstable_dt.clamp(1.0 / 120.0, 0.05));
        ctx.input(|i| {
            if i.key_pressed(egui::Key::F2) {
                flight.show_hud = !flight.show_hud;
            }
            if i.key_pressed(egui::Key::M) {
                action = HudAction::OpenSiteSelector;
            }
            if i.key_pressed(egui::Key::F5) {
                action = HudAction::Restart;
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

            // Camera controls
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
            if r_fwd.abs() + r_right.abs() + r_up.abs() > 0.01 {
                flight.control.manual_override = true;
            }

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

    if !hud.windows_initialized {
        hud.windows_initialized = true;
        hud.win_delta_v = live_settings.windows.get("delta_v").is_some_and(|w| w.open);
        hud.win_autopilot = live_settings.windows.get("autopilot").is_some_and(|w| w.open);
        hud.win_flight_loops = live_settings.windows.get("flight_loops").is_some_and(|w| w.open);
        hud.win_craft_info = live_settings.windows.get("craft_info").is_some_and(|w| w.open);
        hud.win_rcs = live_settings.windows.get("rcs").is_some_and(|w| w.open);
        hud.win_gnc = live_settings.windows.get("gnc_orbital").is_some_and(|w| w.open);
        hud.win_sim_perf = live_settings.windows.get("sim_perf").is_some_and(|w| w.open);
    }

    if flight.show_hud {
        // Perimeter Element #1: Top-Left Mission Clock (MET/full UTC), Comms & Integrated Time Warp
        draw_top_left_bar(ctx, rect, scenario, flight, hud, opacity);

        // Perimeter Element #2: Top-Center Rolling-Drum Altimeter + Flanking Orbital/Flight Callouts
        draw_rolling_altimeter(ctx, rect, scenario, flight, hud, opacity);

        // Perimeter Element #3: Top-Right Right-Anchored TOOLS Dropdown (zero DPI clipping)
        draw_top_right_tools(ctx, rect, hud, opacity);

        // Perimeter Element #4: Bottom-Center Fixed 3D NavBall (SpaceX-glass bezel, safe bottom pad)
        draw_navball_cluster(ctx, rect, flight, hud, opacity);

        // Compact SpaceX-glass Floating Utility Windows (236 px max width, clamped to screen_rect)
        draw_control_input_bars(ctx, rect, flight, opacity);
        draw_floating_windows(ctx, rect, vehicle, scenario, flight, hud, live_settings, opacity, &mut action);
    }

    // Esc Pause Modal + Real Live Settings + Controls Reference Card
    if hud.pause_modal_open {
        draw_pause_modal(ctx, rect, flight, hud, live_settings, &mut action);
    }

    action
}

// ============================================================================
// 1. TOP-LEFT: MISSION CLOCK (MET / FULL UTC), COMMS & INTEGRATED TIME WARP
// ============================================================================

fn format_met(t_s: f64) -> String {
    let total = t_s.max(0.0).floor() as u64;
    let years = total / (365 * 86400);
    let rem_y = total % (365 * 86400);
    let days = rem_y / 86400;
    let rem_d = rem_y % 86400;
    let h = rem_d / 3600;
    let m = (rem_d % 3600) / 60;
    let s = rem_d % 60;
    format!("T+ {years}y, {days}d, {h:02}:{m:02}:{s:02}")
}

/// Format full UTC date + time + seconds (`YYYY-MM-DD HH:MM:SS UTC`) advancing with `t_s`.
fn format_full_utc(epoch_utc: &str, t_s: f64) -> String {
    // Parse YYYY-MM-DDTHH:MM:SSZ or YYYY-MM-DD HH:MM:SS (fallback 2027-02-15 14:22:00)
    let nums: Vec<u64> = epoch_utc
        .split(|c: char| !c.is_ascii_digit())
        .filter(|s| !s.is_empty())
        .filter_map(|s| s.parse::<u64>().ok())
        .collect();
    let (mut y, mut mo, mut d, h0, m0, s0) = if nums.len() >= 6 {
        (nums[0], nums[1].clamp(1, 12), nums[2].clamp(1, 31), nums[3] % 24, nums[4] % 60, nums[5] % 60)
    } else {
        (2027, 2, 15, 14, 22, 0)
    };
    let mut total_s = h0 * 3600 + m0 * 60 + s0 + t_s.max(0.0).floor() as u64;
    let extra_days = total_s / 86400;
    total_s %= 86400;
    let h = total_s / 3600;
    let m = (total_s % 3600) / 60;
    let s = total_s % 60;
    let mdays = |yr: u64, mn: u64| -> u64 {
        match mn {
            1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
            4 | 6 | 9 | 11 => 30,
            2 => {
                if (yr % 4 == 0 && yr % 100 != 0) || yr % 400 == 0 {
                    29
                } else {
                    28
                }
            }
            _ => 30,
        }
    };
    for _ in 0..extra_days {
        d += 1;
        if d > mdays(y, mo) {
            d = 1;
            mo += 1;
            if mo > 12 {
                mo = 1;
                y += 1;
            }
        }
    }
    format!("{y:04}-{mo:02}-{d:02} {h:02}:{m:02}:{s:02} UTC")
}

fn draw_top_left_bar(
    ctx: &egui::Context,
    screen: Rect,
    scenario: &ScenarioManifest,
    flight: &mut LiveFlightSession,
    hud: &mut HudState,
    opacity: f32,
) {
    let telem = flight.current_telem();
    let pad = 12.0_f32;
    let pos = Pos2::new(screen.left() + pad, screen.top() + 10.0);

    egui::Area::new(egui::Id::new("hud_top_left_bar"))
        .fixed_pos(pos)
        .interactable(true)
        .show(ctx, |ui| {
            Frame::new()
                .fill(glass_bg(opacity))
                .stroke(Stroke::new(1.0_f32, glass_border()))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::symmetric(10, 5))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 6.0;

                        // Clock mode toggle pill (MET / UTC)
                        let mode_lbl = if hud.show_utc { "UTC" } else { "MET" };
                        if glass_btn(ui, mode_lbl, hud.show_utc, 34.0, 20.0, opacity)
                            .on_hover_text("Toggle MET / Full UTC Date+Time")
                            .clicked()
                        {
                            hud.show_utc = !hud.show_utc;
                        }

                        // Clock readout (full YYYY-MM-DD HH:MM:SS UTC or T+ 0y, 0d, HH:MM:SS)
                        let clock_str = if hud.show_utc {
                            format_full_utc(&scenario.epoch_utc, telem.t_s)
                        } else {
                            format_met(telem.t_s)
                        };
                        ui.label(
                            egui::RichText::new(clock_str)
                                .font(FontId::monospace(11.5))
                                .color(if hud.show_utc { TEXT_HI } else { ACCENT_WARN }),
                        );

                        // Subtle divider
                        let (sep_r, _) = ui.allocate_exact_size(Vec2::new(1.0, 16.0), Sense::hover());
                        ui.painter().line_segment(
                            [Pos2::new(sep_r.center().x, sep_r.top()), Pos2::new(sep_r.center().x, sep_r.bottom())],
                            Stroke::new(1.0_f32, glass_border()),
                        );

                        // Comms signal bars + DSN link status
                        let comms = flight.control.comms;
                        let (sig_r, _) = ui.allocate_exact_size(Vec2::new(22.0, 16.0), Sense::hover());
                        let p = ui.painter();
                        for b in 0..4u8 {
                            let bh = 3.5 + (b as f32) * 3.0;
                            let bx = sig_r.left() + (b as f32) * 5.0;
                            let br = Rect::from_min_size(
                                Pos2::new(bx, sig_r.bottom() - bh - 1.0),
                                Vec2::new(3.2, bh),
                            );
                            let col = if b < comms.signal_bars { ACCENT_OK } else { TEXT_DIM };
                            p.rect_filled(br, CornerRadius::same(1), col);
                        }
                        let link_col = if comms.dsn_direct { ACCENT_OK } else { ACCENT_WARN };
                        ui.label(
                            egui::RichText::new(if comms.dsn_direct { "DSN" } else { "RLY" })
                                .font(FontId::monospace(9.5))
                                .color(link_col),
                        );

                        // Subtle divider
                        let (sep2, _) = ui.allocate_exact_size(Vec2::new(1.0, 16.0), Sense::hover());
                        ui.painter().line_segment(
                            [Pos2::new(sep2.center().x, sep2.top()), Pos2::new(sep2.center().x, sep2.bottom())],
                            Stroke::new(1.0_f32, glass_border()),
                        );

                        // Integrated Time Warp controls: ||, <, readout, >, AUTO
                        if glass_btn(ui, if flight.paused { ">" } else { "||" }, flight.paused, 22.0, 20.0, opacity)
                            .on_hover_text("Pause / Resume (Space / P)")
                            .clicked()
                        {
                            flight.paused = !flight.paused;
                        }
                        if glass_btn(ui, "<", false, 18.0, 20.0, opacity)
                            .on_hover_text("Decrease Time Warp (,)")
                            .clicked()
                        {
                            flight.decrease_warp();
                        }
                        let warp_lbl = if flight.paused {
                            "0x".to_string()
                        } else {
                            format!("{:.0}x", flight.active_warp.max(1.0))
                        };
                        ui.label(
                            egui::RichText::new(warp_lbl)
                                .font(FontId::monospace(11.0))
                                .color(if flight.paused { ACCENT_WARN } else { TEXT_HI }),
                        );
                        if glass_btn(ui, ">", false, 18.0, 20.0, opacity)
                            .on_hover_text("Increase Time Warp (.)")
                            .clicked()
                        {
                            flight.increase_warp();
                        }
                        if glass_btn(ui, "AUTO", flight.adaptive_warp, 38.0, 20.0, opacity)
                            .on_hover_text("Toggle Adaptive Time Warp")
                            .clicked()
                        {
                            flight.adaptive_warp = !flight.adaptive_warp;
                        }
                    });
                });
        });
}

// ============================================================================
// 2. TOP-CENTER: MINIMAL MECHANICAL ROLLING-DRUM ALTIMETER (HAT/AGL/ASL + V/S)
// ============================================================================

struct OrbitalStats {
    apolune_m: f64,
    perilune_m: f64,
    time_to_ap_s: f64,
    time_to_pe_s: f64,
    #[allow(dead_code)]
    ecc: f64,
    #[allow(dead_code)]
    inc_deg: f64,
}

fn compute_orbital_stats(pos_mci: [f64; 3], vel_mci: [f64; 3]) -> OrbitalStats {
    const MU: f64 = 4.904_869_5e12;
    const R_MOON: f64 = 1_737_400.0;
    let r_v = DVec3::from_array(pos_mci);
    let v_v = DVec3::from_array(vel_mci);
    let r = r_v.length().max(1.0);
    let v2 = v_v.length_squared();
    let h_v = r_v.cross(v_v);
    let h = h_v.length();
    let inc_deg = if h > 1e-3 {
        (h_v.y / h).clamp(-1.0, 1.0).acos().to_degrees()
    } else {
        0.0
    };
    let energy = 0.5 * v2 - MU / r;
    let e_vec = (v_v.cross(h_v) / MU) - (r_v / r);
    let ecc = e_vec.length().clamp(0.0, 0.9999);
    let (r_ap, r_pe, t_ap, t_pe) = if energy < -1.0 {
        let a = -MU / (2.0 * energy);
        let rp = a * (1.0 - ecc);
        let ra = a * (1.0 + ecc);
        let period = std::f64::consts::TAU * (a.powi(3) / MU).max(1.0).sqrt();
        let cos_nu = if ecc > 1e-5 {
            (e_vec.dot(r_v) / (ecc * r)).clamp(-1.0, 1.0)
        } else {
            1.0
        };
        let mut nu = cos_nu.acos();
        if r_v.dot(v_v) < 0.0 {
            nu = std::f64::consts::TAU - nu;
        }
        let cos_ea = ((ecc + nu.cos()) / (1.0 + ecc * nu.cos())).clamp(-1.0, 1.0);
        let mut ea = cos_ea.acos();
        if nu > std::f64::consts::PI {
            ea = std::f64::consts::TAU - ea;
        }
        let ma = (ea - ecc * ea.sin()).rem_euclid(std::f64::consts::TAU);
        let t_since_pe = (ma / std::f64::consts::TAU) * period;
        let t_pe = (period - t_since_pe).rem_euclid(period);
        let t_ap = (0.5 * period - t_since_pe).rem_euclid(period);
        (ra, rp, t_ap, t_pe)
    } else {
        (r, r, 0.0, 0.0)
    };
    OrbitalStats {
        apolune_m: r_ap - R_MOON,
        perilune_m: r_pe - R_MOON,
        time_to_ap_s: t_ap,
        time_to_pe_s: t_pe,
        ecc,
        inc_deg,
    }
}

fn fmt_hms_short(s: f64) -> String {
    let sec = s.max(0.0).round() as u64;
    let h = sec / 3600;
    let m = (sec % 3600) / 60;
    let ss = sec % 60;
    if h > 0 {
        format!("{h}h {m:02}m")
    } else {
        format!("{m}m {ss:02}s")
    }
}

fn fmt_alt_m(m: f64) -> String {
    if m.abs() >= 100_000.0 {
        format!("{:.2} km", m / 1000.0)
    } else {
        format!("{:.1} m", m)
    }
}

fn draw_rolling_altimeter(
    ctx: &egui::Context,
    screen: Rect,
    scenario: &ScenarioManifest,
    flight: &mut LiveFlightSession,
    hud: &mut HudState,
    opacity: f32,
) {
    let telem = flight.current_telem();
    let alt_m = match hud.alt_mode {
        AltMode::Hat => telem.hat_m,
        AltMode::Agl => telem.alt_agl_m,
        AltMode::Asl => (DVec3::from_array(telem.pos_mci).length() - 1_737_400.0).max(0.0),
    };
    let use_km = alt_m >= 100_000.0;
    let display_val = if use_km { alt_m / 1000.0 } else { alt_m };
    let unit_str = if use_km { "KM" } else { "M" };

    let total_w = 228.0_f32;
    let pos = Pos2::new(screen.center().x - total_w * 0.5, screen.top() + 10.0);

    egui::Area::new(egui::Id::new("hud_altimeter_drum"))
        .fixed_pos(pos)
        .interactable(true)
        .show(ctx, |ui| {
            Frame::new()
                .fill(glass_bg(opacity))
                .stroke(Stroke::new(1.0_f32, glass_border()))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::symmetric(8, 5))
                .show(ui, |ui| {
                    ui.vertical_centered(|ui| {
                        let drum_h = 30.0_f32;
                        let digit_w = 22.0_f32;
                        let unit_w = 34.0_f32;
                        let gap = 2.0_f32;
                        let housing_w = 7.0 * digit_w + 6.0 * gap + unit_w + 10.0;
                        let (housing_rect, _) =
                            ui.allocate_exact_size(Vec2::new(housing_w, drum_h + 4.0), Sense::hover());
                        let p = ui.painter();

                        p.rect(
                            housing_rect,
                            CornerRadius::same(4),
                            glass_dark(opacity),
                            Stroke::new(1.0_f32, glass_border()),
                            StrokeKind::Inside,
                        );

                        let v_clamped = display_val.clamp(0.0, 9_999_999.99);
                        let frac_low = (v_clamped.fract() as f32).clamp(0.0, 0.999);
                        let int_val = v_clamped.floor() as u64;

                        let mut x = housing_rect.left() + 4.0;
                        let y = housing_rect.top() + 2.0;

                        for idx in 0..7usize {
                            let pow10 = 10u64.pow((6 - idx) as u32);
                            let digit = ((int_val / pow10) % 10) as u32;
                            let roll_frac = if idx == 6 {
                                frac_low
                            } else {
                                let lower = int_val % pow10;
                                if lower == pow10 - 1 { frac_low } else { 0.0 }
                            };
                            let d_rect = Rect::from_min_size(Pos2::new(x, y), Vec2::new(digit_w, drum_h));
                            paint_cylindrical_drum(p, d_rect, digit, roll_frac, false);
                            x += digit_w + gap;
                        }

                        // Brushed-metallic unit drum (M / KM)
                        let u_rect = Rect::from_min_size(Pos2::new(x + 2.0, y), Vec2::new(unit_w, drum_h));
                        paint_unit_drum(p, u_rect, unit_str);

                        ui.add_space(4.0);
                        // ONLY HAT/AGL/ASL toggle + V/S underneath (zero warp badge here!)
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 10.0;
                            if glass_btn(ui, hud.alt_mode.label(), false, 40.0, 18.0, opacity)
                                .on_hover_text("Cycle Altitude Reference (HAT / AGL / ASL)")
                                .clicked()
                            {
                                hud.alt_mode = hud.alt_mode.next();
                            }
                            let vs = telem.v_vert_mps;
                            let vs_col = if vs < -25.0 {
                                ACCENT_WARN
                            } else if vs.abs() < 3.0 {
                                ACCENT_OK
                            } else {
                                TEXT_HI
                            };
                            ui.label(
                                egui::RichText::new(format!("V/S {:+6.1} m/s", vs))
                                    .font(FontId::monospace(10.5))
                                    .color(vs_col),
                            );
                        });
                    });
                });
        });

    // Phase 4E: Flanking frameless tabular orbital & flight callouts left and right of the altimeter.
    let orb = compute_orbital_stats(telem.pos_mci, telem.vel_mci);
    let dry_kg = 624.0_f64;
    let wet_kg = dry_kg + telem.main_prop_kg.max(0.0);
    let dv_cur = 335.0 * 9.80665 * (wet_kg / dry_kg).max(1.0).ln();
    let dv_tot = 335.0 * 9.80665 * ((dry_kg + 1094.0) / dry_kg).ln();
    let col_w = 196.0_f32;
    let left_x = (pos.x - col_w - 8.0).max(screen.left() + 8.0);
    let right_x = (pos.x + total_w + 8.0).min(screen.right() - col_w - 8.0);
    if left_x > screen.left() + 260.0 {
        egui::Area::new(egui::Id::new("hud_alt_callout_left"))
            .fixed_pos(Pos2::new(left_x, screen.top() + 8.0))
            .interactable(false)
            .show(ctx, |ui| {
                Frame::new()
                    .fill(Color32::from_rgba_unmultiplied(8, 11, 16, (opacity * 155.0) as u8))
                    .inner_margin(Margin::symmetric(6, 4))
                    .show(ui, |ui| {
                        ui.set_width(col_w - 12.0);
                        ui.spacing_mut().item_spacing.y = 1.0;
                        kv_row(ui, "Apolune", &fmt_alt_m(orb.apolune_m), ACCENT_OK);
                        kv_row(ui, "Time to Ap", &fmt_hms_short(orb.time_to_ap_s), ACCENT_OK);
                        kv_row(ui, "Perilune", &fmt_alt_m(orb.perilune_m), ACCENT_OK);
                        kv_row(ui, "Time to Pe", &fmt_hms_short(orb.time_to_pe_s), ACCENT_OK);
                        ui.separator();
                        kv_row(ui, "Delta-V", &format!("{dv_cur:.0} / {dv_tot:.0} m/s"), ACCENT_ICE);
                    });
            });
    }
    if right_x + col_w < screen.right() - 88.0 {
        egui::Area::new(egui::Id::new("hud_alt_callout_right"))
            .fixed_pos(Pos2::new(right_x, screen.top() + 8.0))
            .interactable(false)
            .show(ctx, |ui| {
                Frame::new()
                    .fill(Color32::from_rgba_unmultiplied(8, 11, 16, (opacity * 155.0) as u8))
                    .inner_margin(Margin::symmetric(6, 4))
                    .show(ui, |ui| {
                        ui.set_width(col_w - 12.0);
                        ui.spacing_mut().item_spacing.y = 1.0;
                        kv_row(ui, "Altitude (Terrain)", &fmt_alt_m(telem.hat_m), ACCENT_OK);
                        kv_row(ui, "Vertical Speed", &format!("{:+.2} m/s", telem.v_vert_mps), TEXT_HI);
                        kv_row(ui, "Horizontal Speed", &format!("{:.1} m/s", telem.v_horiz_mps), ACCENT_OK);
                        let site_short: String = scenario.target_site.chars().take(16).collect();
                        kv_row(ui, "Region / Site", &site_short, TEXT_MID);
                        kv_row(ui, "Situation", telem.phase.as_str(), ACCENT_ICE);
                    });
            });
    }
}

fn paint_cylindrical_drum(p: &egui::Painter, r: Rect, digit: u32, frac: f32, _is_unit: bool) {
    let strips = 6usize;
    let sh = r.height() / strips as f32;
    for s in 0..strips {
        let t = (s as f32 + 0.5) / strips as f32;
        let curve = (t * std::f32::consts::PI).sin();
        let lum = (10.0 + curve * 24.0) as u8;
        let sr = Rect::from_min_size(
            Pos2::new(r.left(), r.top() + s as f32 * sh),
            Vec2::new(r.width(), sh + 0.5),
        );
        p.rect_filled(sr, CornerRadius::ZERO, Color32::from_rgb(lum, lum + 3, lum + 7));
    }
    p.rect_stroke(r, CornerRadius::same(2), Stroke::new(0.8_f32, glass_border()), StrokeKind::Inside);

    let cp = p.with_clip_rect(r);
    let cy = r.center().y;
    let step = r.height() * 0.88;
    let next_d = (digit + 1) % 10;
    let prev_d = (digit + 9) % 10;

    cp.text(
        Pos2::new(r.center().x, cy - step * (1.0 + frac)),
        Align2::CENTER_CENTER,
        format!("{prev_d}"),
        FontId::monospace(15.0),
        TEXT_DIM,
    );
    cp.text(
        Pos2::new(r.center().x, cy - step * frac),
        Align2::CENTER_CENTER,
        format!("{digit}"),
        FontId::monospace(16.5),
        TEXT_HI,
    );
    if frac > 0.01 {
        cp.text(
            Pos2::new(r.center().x, cy + step * (1.0 - frac)),
            Align2::CENTER_CENTER,
            format!("{next_d}"),
            FontId::monospace(16.5),
            TEXT_HI,
        );
    }
}

fn paint_unit_drum(p: &egui::Painter, r: Rect, unit_str: &str) {
    let strips = 6usize;
    let sh = r.height() / strips as f32;
    for s in 0..strips {
        let t = (s as f32 + 0.5) / strips as f32;
        let curve = (t * std::f32::consts::PI).sin();
        let lum = (28.0 + curve * 36.0) as u8;
        let sr = Rect::from_min_size(
            Pos2::new(r.left(), r.top() + s as f32 * sh),
            Vec2::new(r.width(), sh + 0.5),
        );
        p.rect_filled(sr, CornerRadius::ZERO, Color32::from_rgb(lum, lum + 5, lum + 12));
    }
    p.rect_stroke(r, CornerRadius::same(2), Stroke::new(1.0_f32, glass_border_active()), StrokeKind::Inside);
    p.text(
        r.center(),
        Align2::CENTER_CENTER,
        unit_str,
        FontId::monospace(12.5),
        TEXT_HI,
    );
}

// ============================================================================
// 3. TOP-RIGHT: RIGHT-ANCHORED TOOLS DROPDOWN (ZERO DPI CLIPPING)
// ============================================================================

fn draw_top_right_tools(ctx: &egui::Context, screen: Rect, hud: &mut HudState, opacity: f32) {
    let btn_w = 88.0_f32;
    let pad = 12.0_f32;
    let pos = Pos2::new((screen.right() - btn_w - pad).max(screen.left() + pad), screen.top() + 10.0);

    egui::Area::new(egui::Id::new("hud_top_right_tools"))
        .fixed_pos(pos)
        .interactable(true)
        .show(ctx, |ui| {
            let lbl = if hud.tools_menu_open { "TOOLS ^" } else { "TOOLS v" };
            if glass_btn(ui, lbl, hud.tools_menu_open, btn_w, 28.0, opacity).clicked() {
                hud.tools_menu_open = !hud.tools_menu_open;
            }
        });

    if hud.tools_menu_open {
        let menu_w = 196.0_f32;
        let menu_pos = Pos2::new((screen.right() - menu_w - pad).max(screen.left() + pad), screen.top() + 44.0);
        egui::Area::new(egui::Id::new("hud_tools_dropdown_panel"))
            .fixed_pos(menu_pos)
            .interactable(true)
            .show(ctx, |ui| {
                Frame::new()
                    .fill(glass_dark(opacity))
                    .stroke(Stroke::new(1.0_f32, glass_border_active()))
                    .corner_radius(CornerRadius::same(6))
                    .inner_margin(Margin::symmetric(10, 8))
                    .show(ui, |ui| {
                        ui.set_min_width(menu_w - 20.0);
                        ui.set_max_width(menu_w - 20.0);
                        ui.label(
                            egui::RichText::new("TELEMETRY WINDOWS")
                                .font(FontId::monospace(9.5))
                                .color(TEXT_DIM),
                        );
                        ui.add_space(4.0);
                        ui.checkbox(&mut hud.win_delta_v, "Delta-V Stats");
                        ui.checkbox(&mut hud.win_autopilot, "Autopilot Settings");
                        ui.checkbox(&mut hud.win_flight_loops, "Flight Computer Loops");
                        ui.checkbox(&mut hud.win_craft_info, "Craft Info");
                        ui.checkbox(&mut hud.win_rcs, "RCS Info / Set");
                        ui.checkbox(&mut hud.win_gnc, "GNC Stats");
                        ui.checkbox(&mut hud.win_sim_perf, "Sim & Perf");
                    });
            });
    }
}

// ============================================================================
// 4. BOTTOM-CENTER: FIXED 3D NAVBALL (SPACEX GLASS + PITCH LADDER + VECTORS)
// ============================================================================

/// Local ENU + orbital vectors projected into spacecraft NavBall coordinates
/// (+X = right/starboard, +Y = top/dorsal, +Z = forward/nose out of screen).
#[derive(Debug, Clone, Copy)]
pub struct NavBallBasis {
    pub enu_up: Vec3,
    pub enu_north: Vec3,
    pub enu_east: Vec3,
    pub prograde: Option<Vec3>,
    pub normal: Option<Vec3>,
    pub hdg_deg: f64,
}

/// Compute NavBall basis vectors from MCI position, velocity, and `quat_body_to_mci` `[w, x, y, z]`.
///
/// Guarantees:
/// - Standing upright (`+body_z` aligned with local lunar radial `+up`, `+body_x` = east, `+body_y` = north)
///   places zenith (`enu_up`) dead-center at `(0, 0, +1)` in the blue sky hemisphere!
/// - Level horizontal flight (`+body_z` = north, `+body_x` = east, `+body_y` = `+up`)
///   places `enu_up` at `(0, +1, 0)` (blue sky hemisphere on top, black nadir on bottom, dead-level horizon!).
pub fn compute_navball_basis(
    pos_mci: [f64; 3],
    vel_mci: [f64; 3],
    quat_body_to_mci: [f64; 4],
) -> NavBallBasis {
    let up = DVec3::from_array(pos_mci).normalize_or(DVec3::Y);
    // In Y-up MCI where +Y is Lunar North Pole:
    // north_proj = Y - up*(up.Y) points strictly toward Lunar North Pole;
    // east = north × up forms a strictly right-handed ENU triad (east × north = up).
    let north_raw = DVec3::Y - up * up.y;
    let north = if north_raw.length_squared() > 1e-10 {
        north_raw.normalize()
    } else {
        DVec3::Z
    };
    // Match sim MCI longitude-east convention: east = up × north ([-up.z, 0, up.x]).
    let east = up.cross(north).normalize_or(DVec3::Z);

    let q = quat_body_to_mci;
    let dq = glam::DQuat::from_xyzw(q[1], q[2], q[3], q[0]).normalize();
    let b_up = (dq * DVec3::Y).normalize();
    let b_fwd = (dq * DVec3::Z).normalize();
    // Screen +X (right) = b_up × b_fwd so facing 090° East with sky (+up) on top
    // places 045° (NE) on the LEFT (-X) and 135° (SE) on the RIGHT (+X).
    let b_screen_right = b_up.cross(b_fwd).normalize_or(DVec3::X);

    let to_nav = |v_mci: DVec3| -> Vec3 {
        Vec3::new(
            v_mci.dot(b_screen_right) as f32,
            v_mci.dot(b_up) as f32,
            v_mci.dot(b_fwd) as f32,
        )
        .normalize_or_zero()
    };

    let enu_up = to_nav(up);
    let enu_north = to_nav(north);
    let enu_east = to_nav(east);

    // Compass heading of spacecraft nose projected onto local horizontal plane
    let nose_n = b_fwd.dot(north);
    let nose_e = b_fwd.dot(east);
    let hdg_deg = if nose_n.hypot(nose_e) > 1e-4 {
        nose_e.atan2(nose_n).to_degrees().rem_euclid(360.0)
    } else {
        // Vertical upright: report dorsal (+body_y) azimuth
        b_up.dot(east).atan2(b_up.dot(north)).to_degrees().rem_euclid(360.0)
    };

    let vel = DVec3::from_array(vel_mci);
    let speed = vel.length();
    let prograde = if speed > 0.15 {
        Some(to_nav(vel.normalize()))
    } else {
        None
    };
    let normal_mci = up.cross(vel);
    let normal = if normal_mci.length() > 1e-3 {
        Some(to_nav(normal_mci.normalize()))
    } else {
        None
    };

    NavBallBasis {
        enu_up,
        enu_north,
        enu_east,
        prograde,
        normal,
        hdg_deg,
    }
}

fn draw_navball_cluster(
    ctx: &egui::Context,
    screen: Rect,
    flight: &mut LiveFlightSession,
    hud: &mut HudState,
    opacity: f32,
) {
    let telem = flight.current_telem();
    let basis = compute_navball_basis(telem.pos_mci, telem.vel_mci, telem.quat_body_to_mci);

    let cluster_w = 372.0_f32;
    let cluster_h = 266.0_f32;
    let bottom_pad = 10.0_f32;
    let pos = Pos2::new(
        screen.center().x - cluster_w * 0.5,
        (screen.bottom() - cluster_h - bottom_pad).max(screen.top() + 60.0),
    );

    let vel_mci = DVec3::from_array(telem.vel_mci);
    let speed_mps = vel_mci.length();
    let throttle = flight.effective_throttle();
    let mass_kg = flight.sim.state_mass_kg().max(100.0) as f32;
    let thrust_n = 4000.0 * throttle;
    let g_force = ((thrust_n / mass_kg) / 9.80665).clamp(-5.0, 15.0);

    egui::Area::new(egui::Id::new("hud_navball_cluster"))
        .fixed_pos(pos)
        .interactable(true)
        .show(ctx, |ui| {
            let (area_rect, _) =
                ui.allocate_exact_size(Vec2::new(cluster_w, cluster_h), Sense::hover());
            let p = ui.painter();

            let nb_center = Pos2::new(area_rect.center().x + 18.0, area_rect.top() + 134.0);
            let sphere_r = 74.0_f32;
            let bezel_r = 98.0_f32;

            // Sleek thin-ring SpaceX-glass bezel
            p.circle_filled(nb_center, bezel_r, glass_dark(opacity));
            p.circle_stroke(nb_center, bezel_r, Stroke::new(1.0_f32, glass_border_active()));
            p.circle_stroke(nb_center, sphere_r + 1.0, Stroke::new(1.0_f32, glass_border()));

            // Left THROTTLE arc (225° bottom -> 135° top) & Right G-FORCE arc (-45° bottom -> +45° top)
            draw_navball_arc_gauge(
                p,
                nb_center,
                (sphere_r + bezel_r) * 0.5,
                225.0_f32.to_radians(),
                135.0_f32.to_radians(),
                throttle,
                true,
                &format!("{:3.0}% · {:.2} kN", throttle * 100.0, thrust_n / 1000.0),
            );
            let g_frac = ((g_force + 5.0) / 20.0).clamp(0.0, 1.0);
            draw_navball_arc_gauge(
                p,
                nb_center,
                (sphere_r + bezel_r) * 0.5,
                -45.0_f32.to_radians(),
                45.0_f32.to_radians(),
                g_frac,
                false,
                &format!("{:+.2} G", g_force),
            );

            // Analytic per-pixel RGBA NavBall sphere (zero bowtie/streak bleed) + clipped pitch ladder & vectors
            let sphere_img = render_navball_sphere_image(&basis, 152);
            let tex = match &mut hud.navball_tex {
                Some(t) => {
                    t.set(sphere_img, TextureOptions::LINEAR);
                    t.clone()
                }
                None => {
                    let t = ctx.load_texture("navball_analytic_sphere", sphere_img, TextureOptions::LINEAR);
                    hud.navball_tex = Some(t.clone());
                    t
                }
            };
            let sphere_rect = Rect::from_center_size(nb_center, Vec2::splat(sphere_r * 2.0));
            p.image(tex.id(), sphere_rect, Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)), Color32::WHITE);
            paint_3d_navball(p, nb_center, sphere_r, &basis);

            // Top Speed Header pill (SRF / ORB)
            let hdr_w = 136.0_f32;
            let hdr_h = 34.0_f32;
            let hdr_rect = Rect::from_center_size(
                Pos2::new(nb_center.x, nb_center.y - bezel_r - 18.0),
                Vec2::new(hdr_w, hdr_h),
            );
            let hdr_resp = ui.interact(hdr_rect, ui.id().with("nb_vel_mode"), Sense::click());
            if hdr_resp.clicked() {
                hud.vel_mode = hud.vel_mode.toggle();
            }
            p.rect(
                hdr_rect,
                CornerRadius::same(5),
                if hdr_resp.is_pointer_button_down_on() {
                    Color32::from_rgba_unmultiplied(4, 6, 10, 248)
                } else {
                    glass_dark(opacity)
                },
                Stroke::new(1.0_f32, glass_border_active()),
                StrokeKind::Inside,
            );
            p.text(
                Pos2::new(hdr_rect.center().x, hdr_rect.top() + 9.0),
                Align2::CENTER_CENTER,
                format!("{} · {}", hud.vel_mode.label(), telem.phase.label()),
                FontId::monospace(9.0),
                TEXT_MID,
            );
            p.text(
                Pos2::new(hdr_rect.center().x, hdr_rect.bottom() - 10.5),
                Align2::CENTER_CENTER,
                format!("{speed_mps:6.1} m/s"),
                FontId::monospace(12.5),
                TEXT_HI,
            );

            // Top-Left RCS toggle (SpaceX-glass, zero neon glow bubble)
            let rcs_rect = Rect::from_center_size(
                Pos2::new(nb_center.x - bezel_r - 18.0, nb_center.y - bezel_r + 12.0),
                Vec2::new(42.0, 20.0),
            );
            let rcs_resp = ui.interact(rcs_rect, ui.id().with("nb_rcs_btn"), Sense::click());
            if rcs_resp.clicked() {
                flight.control.rcs_enabled = !flight.control.rcs_enabled;
            }
            let rcs_on = flight.control.rcs_enabled;
            p.rect(
                rcs_rect,
                CornerRadius::same(4),
                if rcs_resp.is_pointer_button_down_on() {
                    Color32::from_rgba_unmultiplied(4, 6, 10, 248)
                } else if rcs_on {
                    Color32::from_rgba_unmultiplied(36, 62, 88, 228)
                } else {
                    glass_dark(opacity)
                },
                Stroke::new(1.0_f32, if rcs_on { ACCENT_ICE } else { glass_border() }),
                StrokeKind::Inside,
            );
            p.text(
                rcs_rect.center(),
                Align2::CENTER_CENTER,
                "RCS",
                FontId::monospace(10.0),
                if rcs_on { TEXT_HI } else { TEXT_DIM },
            );

            // Top-Right RCAH toggle (ALWAYS "RCAH" — Rate Command / Attitude Hold)
            let rcah_rect = Rect::from_center_size(
                Pos2::new(nb_center.x + bezel_r + 22.0, nb_center.y - bezel_r + 12.0),
                Vec2::new(48.0, 20.0),
            );
            let rcah_resp = ui.interact(rcah_rect, ui.id().with("nb_rcah_btn"), Sense::click());
            if rcah_resp.clicked() {
                flight.control.rcah_enabled = !flight.control.rcah_enabled;
            }
            let rcah_on = flight.control.rcah_effective();
            p.rect(
                rcah_rect,
                CornerRadius::same(4),
                if rcah_resp.is_pointer_button_down_on() {
                    Color32::from_rgba_unmultiplied(4, 6, 10, 248)
                } else if rcah_on {
                    Color32::from_rgba_unmultiplied(28, 70, 52, 228)
                } else {
                    glass_dark(opacity)
                },
                Stroke::new(1.0_f32, if rcah_on { ACCENT_OK } else { glass_border() }),
                StrokeKind::Inside,
            );
            p.text(
                rcah_rect.center(),
                Align2::CENTER_CENTER,
                "RCAH",
                FontId::monospace(10.0),
                if rcah_on { TEXT_HI } else { TEXT_DIM },
            );

            // Bottom HDG XXX° pill (guaranteed strictly inside screen bounds!)
            let hdg_rect = Rect::from_center_size(
                Pos2::new(nb_center.x, nb_center.y + bezel_r + 14.0),
                Vec2::new(98.0, 19.0),
            );
            p.rect(
                hdg_rect,
                CornerRadius::same(4),
                glass_dark(opacity),
                Stroke::new(1.0_f32, glass_border_active()),
                StrokeKind::Inside,
            );
            p.text(
                hdg_rect.center(),
                Align2::CENTER_CENTER,
                format!("HDG {:03.0}°", basis.hdg_deg),
                FontId::monospace(10.5),
                TEXT_HI,
            );

            // Compact vertical 2x4 RCAH Hold-Mode strip to the left of the bezel (zero overlap)
            let strip_x = nb_center.x - bezel_r - 68.0;
            let strip_y = nb_center.y - 44.0;
            for (idx, &mode) in RcahHoldMode::ALL.iter().enumerate() {
                let col = (idx % 2) as f32;
                let row = (idx / 2) as f32;
                let r = Rect::from_min_size(
                    Pos2::new(strip_x + col * 31.0, strip_y + row * 23.0),
                    Vec2::new(28.0, 20.0),
                );
                let resp = ui.interact(r, ui.id().with(("rcah_m", idx)), Sense::click());
                if resp.clicked() {
                    flight.control.rcah_mode = mode;
                    flight.control.rcah_enabled = true;
                }
                let active = flight.control.rcah_mode == mode && rcah_on;
                p.rect(
                    r,
                    CornerRadius::same(3),
                    if resp.is_pointer_button_down_on() {
                        Color32::from_rgba_unmultiplied(4, 6, 10, 248)
                    } else if active {
                        Color32::from_rgba_unmultiplied(36, 62, 86, 224)
                    } else {
                        glass_dark(opacity)
                    },
                    Stroke::new(1.0_f32, if active { ACCENT_ICE } else { glass_border() }),
                    StrokeKind::Inside,
                );
                p.text(
                    r.center(),
                    Align2::CENTER_CENTER,
                    mode.short_label(),
                    FontId::monospace(8.5),
                    if active { TEXT_HI } else { TEXT_DIM },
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
    is_throttle: bool,
    numeric_label: &str,
) {
    let steps = 24usize;
    let mut track = Vec::with_capacity(steps + 1);
    for i in 0..=steps {
        let a = start_rad + (end_rad - start_rad) * (i as f32 / steps as f32);
        track.push(Pos2::new(center.x + a.cos() * r, center.y - a.sin() * r));
    }
    p.add(Shape::line(track, Stroke::new(3.0_f32, Color32::from_rgba_unmultiplied(60, 74, 92, 120))));

    let f = frac.clamp(0.0, 1.0);
    if f > 0.005 {
        let fill_steps = ((steps as f32) * f).ceil().max(1.0) as usize;
        let mut pts = Vec::with_capacity(fill_steps + 1);
        for i in 0..=fill_steps {
            let t = (i as f32 / fill_steps as f32) * f;
            let a = start_rad + (end_rad - start_rad) * t;
            pts.push(Pos2::new(center.x + a.cos() * r, center.y - a.sin() * r));
        }
        let col = if is_throttle { ACCENT_WARN } else { ACCENT_OK };
        p.add(Shape::line(pts, Stroke::new(3.2_f32, col)));
    }

    // Analog white triangular pointer notch riding along the arc!
    let ptr_a = start_rad + (end_rad - start_rad) * f;
    let rad_dir = Vec2::new(ptr_a.cos(), -ptr_a.sin());
    let tan_dir = Vec2::new(-ptr_a.sin(), -ptr_a.cos());
    let tip = Pos2::new(center.x + rad_dir.x * (r - 2.0), center.y + rad_dir.y * (r - 2.0));
    let base_c = Pos2::new(center.x + rad_dir.x * (r + 7.5), center.y + rad_dir.y * (r + 7.5));
    let b0 = base_c + tan_dir * 4.0;
    let b1 = base_c - tan_dir * 4.0;
    p.add(Shape::convex_polygon(vec![tip, b0, b1], Color32::WHITE, Stroke::NONE));

    let lbl_pos = if is_throttle {
        Pos2::new(center.x - r - 18.0, center.y + r * 0.88)
    } else {
        Pos2::new(center.x + r + 18.0, center.y + r * 0.88)
    };
    p.text(
        lbl_pos,
        if is_throttle { Align2::RIGHT_CENTER } else { Align2::LEFT_CENTER },
        numeric_label,
        FontId::monospace(8.5),
        if is_throttle { ACCENT_WARN } else { ACCENT_OK },
    );
}

/// Pure analytic per-pixel RGBA NavBall sphere renderer.
/// Strictly clips to `dx^2 + dy^2 <= 1.0` (front hemisphere `z >= 0` only), guaranteeing
/// zero concave-polygon bowties, zero horizontal blue streaks across the dark hemisphere,
/// and zero bleed outside `r_inner` at any attitude (including ±80°..±90° pitch, HDG 092°).
pub fn render_navball_sphere_image(basis: &NavBallBasis, size: usize) -> egui::ColorImage {
    let n = size.max(64);
    let mut pixels = vec![Color32::TRANSPARENT; n * n];
    let half = n as f32 * 0.5;
    let inv_r = 1.0 / (half - 1.5).max(1.0);
    let u = basis.enu_up;

    for py in 0..n {
        let dy = (half - (py as f32 + 0.5)) * inv_r;
        for px in 0..n {
            let dx = ((px as f32 + 0.5) - half) * inv_r;
            let r2 = dx * dx + dy * dy;
            if r2 > 1.02 {
                continue;
            }
            let dist = r2.sqrt();
            let edge_alpha = ((1.01 - dist) / 0.03).clamp(0.0, 1.0);
            if edge_alpha <= 0.0 {
                continue;
            }
            let z = (1.0 - r2.min(1.0)).sqrt();
            let dot_up = dx * u.x + dy * u.y + z * u.z;
            let shade = 0.72 + 0.28 * z;
            let sky_t = ((dot_up + 0.015) / 0.03).clamp(0.0, 1.0);
            let sr = NAV_SKY.r() as f32 * shade;
            let sg = NAV_SKY.g() as f32 * shade;
            let sb = NAV_SKY.b() as f32 * shade;
            let nr = NAV_NADIR.r() as f32 * (0.80 + 0.20 * z);
            let ng = NAV_NADIR.g() as f32 * (0.80 + 0.20 * z);
            let nb = NAV_NADIR.b() as f32 * (0.80 + 0.20 * z);
            let r_c = (nr + (sr - nr) * sky_t).round().clamp(0.0, 255.0) as u8;
            let g_c = (ng + (sg - ng) * sky_t).round().clamp(0.0, 255.0) as u8;
            let b_c = (nb + (sb - nb) * sky_t).round().clamp(0.0, 255.0) as u8;
            let a_c = (edge_alpha * 255.0).round().clamp(0.0, 255.0) as u8;
            pixels[py * n + px] = Color32::from_rgba_unmultiplied(r_c, g_c, b_c, a_c);
        }
    }
    egui::ColorImage {
        size: [n, n],
        pixels,
    }
}

fn clip_segment_front_hemisphere(v0: Vec3, v1: Vec3) -> Option<(Vec3, Vec3)> {
    if v0.z <= 0.0 && v1.z <= 0.0 {
        return None;
    }
    if v0.z >= 0.0 && v1.z >= 0.0 {
        return Some((v0, v1));
    }
    let denom = v0.z - v1.z;
    if denom.abs() < 1e-6 {
        return None;
    }
    let t = (v0.z / denom).clamp(0.0, 1.0);
    let mid = (v0 + (v1 - v0) * t).normalize_or_zero();
    if v0.z > 0.0 {
        Some((v0, mid))
    } else {
        Some((mid, v1))
    }
}

fn paint_3d_navball(p: &egui::Painter, center: Pos2, r: f32, basis: &NavBallBasis) {
    let enu_up = basis.enu_up;
    let enu_north = basis.enu_north;
    let enu_east = basis.enu_east;
    let proj = |v: Vec3| -> Pos2 { Pos2::new(center.x + v.x * r, center.y - v.y * r) };

    let mut marker_pts: Vec<Pos2> = Vec::with_capacity(8);
    if let Some(pg) = basis.prograde {
        if pg.z > 0.05 { marker_pts.push(proj(pg)); }
        if (-pg).z > 0.05 { marker_pts.push(proj(-pg)); }
    }
    if let Some(nm) = basis.normal {
        if nm.z > 0.05 { marker_pts.push(proj(nm)); }
        if (-nm).z > 0.05 { marker_pts.push(proj(-nm)); }
    }
    if enu_up.z > 0.05 { marker_pts.push(proj(enu_up)); }
    if (-enu_up).z > 0.05 { marker_pts.push(proj(-enu_up)); }

    let mer_col = Color32::from_rgba_unmultiplied(186, 212, 236, 72);
    for m_idx in 0..8usize {
        let lon = (m_idx as f32 * 45.0).to_radians();
        let horiz = enu_north * lon.cos() + enu_east * lon.sin();
        let steps = 20usize;
        for i in 0..steps {
            let lat0 = (-75.0 + (i as f32 / steps as f32) * 150.0).to_radians();
            let lat1 = (-75.0 + ((i + 1) as f32 / steps as f32) * 150.0).to_radians();
            let v0 = enu_up * lat0.sin() + horiz * lat0.cos();
            let v1 = enu_up * lat1.sin() + horiz * lat1.cos();
            if let Some((c0, c1)) = clip_segment_front_hemisphere(v0, v1) {
                p.line_segment([proj(c0), proj(c1)], Stroke::new(0.75_f32, mer_col));
            }
        }
    }

    for &deg in &[-75.0_f32, -60.0, -45.0, -30.0, -15.0, 0.0, 15.0, 30.0, 45.0, 60.0, 75.0] {
        let lat = deg.to_radians();
        let is_horizon = deg.abs() < 0.1;
        let col = if is_horizon {
            Color32::WHITE
        } else if deg > 0.0 {
            Color32::from_rgba_unmultiplied(232, 240, 248, 195)
        } else {
            NAV_LADDER_NADIR
        };
        let width = if is_horizon { 2.0_f32 } else { 0.85_f32 };
        let steps = 48usize;
        for i in 0..steps {
            let a0 = (i as f32 / steps as f32) * TAU;
            let a1 = ((i + 1) as f32 / steps as f32) * TAU;
            let v0 = enu_up * lat.sin() + (enu_north * a0.cos() + enu_east * a0.sin()) * lat.cos();
            let v1 = enu_up * lat.sin() + (enu_north * a1.cos() + enu_east * a1.sin()) * lat.cos();
            if let Some((c0, c1)) = clip_segment_front_hemisphere(v0, v1) {
                p.line_segment([proj(c0), proj(c1)], Stroke::new(width, col));
            }
        }
        if !is_horizon {
            let lbl = format!("{:.0}", deg.abs());
            for &az in &[0.0_f32, 90.0, 180.0, 270.0] {
                let lon = az.to_radians();
                let v = enu_up * lat.sin() + (enu_north * lon.cos() + enu_east * lon.sin()) * lat.cos();
                if v.z > 0.32 {
                    let pt = proj(v);
                    if !marker_pts.iter().any(|mp| mp.distance(pt) < 14.0) {
                        p.text(pt, Align2::CENTER_CENTER, &lbl, FontId::monospace(7.5), col);
                    }
                }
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
                FontId::monospace(if lbl.len() == 1 { 10.5 } else { 8.5 }),
                Color32::WHITE,
            );
        }
    }

    if let Some(pg) = basis.prograde {
        if pg.z > 0.05 {
            let c = proj(pg);
            p.circle_stroke(c, 5.8, Stroke::new(1.8_f32, PROGRADE_LIME));
            p.circle_filled(c, 1.6, PROGRADE_LIME);
            p.line_segment([Pos2::new(c.x - 9.2, c.y), Pos2::new(c.x - 5.8, c.y)], Stroke::new(1.6_f32, PROGRADE_LIME));
            p.line_segment([Pos2::new(c.x + 5.8, c.y), Pos2::new(c.x + 9.2, c.y)], Stroke::new(1.6_f32, PROGRADE_LIME));
            p.line_segment([Pos2::new(c.x, c.y - 9.2), Pos2::new(c.x, c.y - 5.8)], Stroke::new(1.6_f32, PROGRADE_LIME));
        }
        let rg = -pg;
        if rg.z > 0.05 {
            let c = proj(rg);
            p.circle_stroke(c, 5.8, Stroke::new(1.8_f32, PROGRADE_LIME));
            p.line_segment([Pos2::new(c.x - 4.0, c.y - 4.0), Pos2::new(c.x + 4.0, c.y + 4.0)], Stroke::new(1.6_f32, PROGRADE_LIME));
            p.line_segment([Pos2::new(c.x - 4.0, c.y + 4.0), Pos2::new(c.x + 4.0, c.y - 4.0)], Stroke::new(1.6_f32, PROGRADE_LIME));
        }
    }
    if let Some(nm) = basis.normal {
        if nm.z > 0.05 {
            let c = proj(nm);
            p.add(Shape::closed_line(
                vec![Pos2::new(c.x, c.y - 6.2), Pos2::new(c.x + 5.8, c.y + 4.8), Pos2::new(c.x - 5.8, c.y + 4.8)],
                Stroke::new(1.8_f32, NORMAL_MAGENTA),
            ));
        }
        let anm = -nm;
        if anm.z > 0.05 {
            let c = proj(anm);
            p.add(Shape::closed_line(
                vec![Pos2::new(c.x, c.y + 6.2), Pos2::new(c.x + 5.8, c.y - 4.8), Pos2::new(c.x - 5.8, c.y - 4.8)],
                Stroke::new(1.8_f32, NORMAL_MAGENTA),
            ));
        }
    }
    if enu_up.z > 0.05 {
        let c = proj(enu_up);
        p.circle_stroke(c, 5.0, Stroke::new(1.6_f32, RADIAL_CYAN));
        p.circle_filled(c, 1.5, RADIAL_CYAN);
    }
    let nadir = -enu_up;
    if nadir.z > 0.05 {
        let c = proj(nadir);
        p.circle_stroke(c, 5.0, Stroke::new(1.6_f32, RADIAL_CYAN));
        p.line_segment([Pos2::new(c.x - 3.4, c.y - 3.4), Pos2::new(c.x + 3.4, c.y + 3.4)], Stroke::new(1.5_f32, RADIAL_CYAN));
        p.line_segment([Pos2::new(c.x - 3.4, c.y + 3.4), Pos2::new(c.x + 3.4, c.y - 3.4)], Stroke::new(1.5_f32, RADIAL_CYAN));
    }

    let reticle = Stroke::new(2.2_f32, NAV_ORANGE);
    p.line_segment([Pos2::new(center.x - 20.0, center.y), Pos2::new(center.x - 7.5, center.y)], reticle);
    p.line_segment([Pos2::new(center.x + 7.5, center.y), Pos2::new(center.x + 20.0, center.y)], reticle);
    p.add(Shape::convex_polygon(
        vec![
            Pos2::new(center.x, center.y - 4.2),
            Pos2::new(center.x + 4.2, center.y),
            Pos2::new(center.x, center.y + 4.2),
            Pos2::new(center.x - 4.2, center.y),
        ],
        NAV_ORANGE,
        Stroke::NONE,
    ));
}

fn draw_control_input_bars(
    ctx: &egui::Context,
    screen: Rect,
    flight: &LiveFlightSession,
    opacity: f32,
) {
    let w = 136.0_f32;
    let h = 58.0_f32;
    let pos = Pos2::new(screen.left() + 10.0, (screen.bottom() - h - 10.0).max(screen.top() + 80.0));
    let cmd = flight.control.attitude_cmd;
    let omega = flight.effective_omega_body();
    let vals = [
        ("PITCH", if cmd[0].abs() > 1e-3 { cmd[0] } else { (-omega[0] as f32 * 2.5).clamp(-1.0, 1.0) }),
        ("YAW",   if cmd[1].abs() > 1e-3 { cmd[1] } else { (omega[1] as f32 * 2.5).clamp(-1.0, 1.0) }),
        ("ROLL",  if cmd[2].abs() > 1e-3 { cmd[2] } else { (omega[2] as f32 * 2.5).clamp(-1.0, 1.0) }),
    ];

    egui::Area::new(egui::Id::new("hud_ctrl_input_bars"))
        .fixed_pos(pos)
        .interactable(false)
        .show(ctx, |ui| {
            Frame::new()
                .fill(glass_dark(opacity))
                .stroke(Stroke::new(1.0_f32, glass_border()))
                .corner_radius(CornerRadius::same(4))
                .inner_margin(Margin::symmetric(6, 5))
                .show(ui, |ui| {
                    ui.set_width(w - 12.0);
                    ui.spacing_mut().item_spacing.y = 3.0;
                    for (lbl, val) in vals {
                        ui.horizontal(|ui| {
                            ui.label(
                                egui::RichText::new(format!("{lbl:<5}"))
                                    .font(FontId::monospace(8.5))
                                    .color(TEXT_DIM),
                            );
                            let (bar_r, _) = ui.allocate_exact_size(Vec2::new(82.0, 10.0), Sense::hover());
                            let p = ui.painter();
                            p.rect_filled(bar_r, CornerRadius::same(2), Color32::from_rgba_unmultiplied(18, 24, 34, 220));
                            let mid_x = bar_r.center().x;
                            p.line_segment(
                                [Pos2::new(mid_x, bar_r.top() + 1.0), Pos2::new(mid_x, bar_r.bottom() - 1.0)],
                                Stroke::new(1.0_f32, glass_border_active()),
                            );
                            let v = val.clamp(-1.0, 1.0);
                            if v.abs() > 0.01 {
                                let x0 = mid_x.min(mid_x + v * (bar_r.width() * 0.48));
                                let x1 = mid_x.max(mid_x + v * (bar_r.width() * 0.48));
                                p.rect_filled(
                                    Rect::from_min_max(Pos2::new(x0, bar_r.top() + 2.0), Pos2::new(x1, bar_r.bottom() - 2.0)),
                                    CornerRadius::same(1),
                                    NAV_ORANGE,
                                );
                            }
                            let needle_x = mid_x + v * (bar_r.width() * 0.46);
                            p.line_segment(
                                [Pos2::new(needle_x, bar_r.top()), Pos2::new(needle_x, bar_r.bottom())],
                                Stroke::new(1.6_f32, Color32::WHITE),
                            );
                        });
                    }
                });
        });
}

fn glass_window_frame(opacity: f32) -> Frame {
    Frame::new()
        .fill(glass_bg(opacity))
        .stroke(Stroke::new(1.0_f32, glass_border_active()))
        .corner_radius(CornerRadius::same(4))
        .inner_margin(Margin::symmetric(6, 5))
}

fn kv_row(ui: &mut Ui, k: &str, v: &str, col: Color32) {
    ui.horizontal(|ui| {
        ui.set_min_height(15.0);
        ui.label(egui::RichText::new(k).font(FontId::monospace(9.5)).color(TEXT_DIM));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(egui::RichText::new(v).font(FontId::monospace(9.5)).color(col));
        });
    });
}

#[allow(clippy::too_many_arguments)]
fn persist_win(
    live_settings: &mut LiveSimSettings,
    key: &str,
    open: bool,
    rect: Option<Rect>,
    screen: Rect,
    dirty: &mut bool,
) {
    let entry = live_settings.windows.entry(key.to_owned()).or_default();
    let new_pos = rect.map(|r| [
        r.min.x.clamp(screen.left() + 4.0, (screen.right() - 60.0).max(screen.left() + 4.0)),
        r.min.y.clamp(screen.top() + 4.0, (screen.bottom() - 40.0).max(screen.top() + 4.0)),
    ]);
    let pos_changed = match (entry.pos, new_pos) {
        (Some(a), Some(b)) => (a[0] - b[0]).abs() > 1.5 || (a[1] - b[1]).abs() > 1.5,
        (None, Some(_)) => true,
        _ => false,
    };
    if entry.open != open || pos_changed {
        entry.open = open;
        if let Some(p) = new_pos {
            entry.pos = Some(p);
        }
        *dirty = true;
    }
}

fn saved_win_pos(live_settings: &LiveSimSettings, key: &str, fallback: Pos2, screen: Rect) -> Pos2 {
    if let Some(w) = live_settings.windows.get(key) {
        if let Some([x, y]) = w.pos {
            return Pos2::new(
                x.clamp(screen.left() + 4.0, (screen.right() - 120.0).max(screen.left() + 4.0)),
                y.clamp(screen.top() + 4.0, (screen.bottom() - 60.0).max(screen.top() + 4.0)),
            );
        }
    }
    fallback
}

fn draw_floating_windows(
    ctx: &egui::Context,
    screen: Rect,
    vehicle: &VehicleManifest,
    scenario: &ScenarioManifest,
    flight: &mut LiveFlightSession,
    hud: &mut HudState,
    live_settings: &mut LiveSimSettings,
    opacity: f32,
    action: &mut HudAction,
) {
    let mut layout_dirty = false;
    let telem = flight.current_telem();
    let dry_kg = 624.0_f64;
    let prop_kg = telem.main_prop_kg.max(0.0);
    let wet_kg = dry_kg + prop_kg;
    let isp_s = 335.0_f64;
    let g0 = 9.80665_f64;
    let cos_loss = if hud.dv_include_cosine {
        telem.tilt_deg.to_radians().cos().abs().max(0.35)
    } else {
        1.0
    };
    let dv_rem = isp_s * g0 * (wet_kg / dry_kg).max(1.0).ln() * cos_loss;
    let mdot_max = 4000.0 / (isp_s * g0);
    let burn_time_s = prop_kg / mdot_max;
    let twr_lunar = 4000.0 / (wet_kg * 1.6242);
    let omega = flight.effective_omega_body();
    let throttle = flight.effective_throttle();
    let win_w = 204.0_f32;
    let right_x = (screen.right() - win_w - 14.0).max(screen.left() + 14.0);

    let mut dv_rect = None;
    if hud.win_delta_v {
        let dp = saved_win_pos(live_settings, "delta_v", Pos2::new(screen.left() + 10.0, screen.top() + 54.0), screen);
        if let Some(ir) = egui::Window::new("Delta-V Stats")
            .open(&mut hud.win_delta_v)
            .collapsible(true)
            .resizable(false)
            .fixed_size(Vec2::new(win_w, 134.0))
            .default_pos(dp)
            .constrain_to(screen)
            .frame(glass_window_frame(opacity))
            .show(ctx, |ui| {
                ui.spacing_mut().item_spacing.y = 1.5;
                ui.checkbox(&mut hud.dv_include_cosine, "Cosine losses");
                ui.separator();
                kv_row(ui, "Stage dV", &format!("{dv_rem:6.1} m/s"), ACCENT_ICE);
                kv_row(ui, "Isp (vac)", &format!("{isp_s:5.0} s"), TEXT_HI);
                kv_row(ui, "Propellant", &format!("{prop_kg:6.1} kg"), TEXT_HI);
                kv_row(ui, "Mass Flow", &format!("{:.2} kg/s", mdot_max * (throttle as f64)), TEXT_MID);
                kv_row(ui, "Burn Time", &format!("{burn_time_s:6.1} s"), TEXT_HI);
                kv_row(ui, "Lunar TWR", &format!("{twr_lunar:6.2}"), ACCENT_OK);
            }) {
            dv_rect = Some(ir.response.rect);
        }
    }
    persist_win(live_settings, "delta_v", hud.win_delta_v, dv_rect, screen, &mut layout_dirty);

    if hud.win_autopilot {
        egui::Window::new("Autopilot Settings")
            .open(&mut hud.win_autopilot)
            .collapsible(true)
            .resizable(false)
            .fixed_size(Vec2::new(win_w, 152.0))
            .default_pos(Pos2::new(screen.left() + 14.0, screen.top() + 206.0))
            .constrain_to(screen)
            .frame(glass_window_frame(opacity))
            .show(ctx, |ui| {
                kv_row(ui, "Phase", telem.phase.as_str(), ACCENT_ICE);
                kv_row(ui, "Site", &scenario.target_site, TEXT_HI);
                kv_row(
                    ui,
                    "Authority",
                    if flight.control.manual_override { "MANUAL / RCAH" } else { "AUTOPILOT" },
                    if flight.control.manual_override { ACCENT_WARN } else { ACCENT_OK },
                );
                ui.separator();
                ui.horizontal(|ui| {
                    if glass_btn(ui, "Autopilot", !flight.control.manual_override, 98.0, 22.0, opacity).clicked() {
                        flight.control.reset_manual(telem.throttle as f32);
                        flight.sim.disengage_manual_control();
                    }
                    if glass_btn(ui, "Manual RCAH", flight.control.manual_override, 108.0, 22.0, opacity).clicked() {
                        flight.control.manual_override = true;
                        flight.control.rcah_enabled = true;
                    }
                });
            });
    }

    if hud.win_flight_loops {
        egui::Window::new("Flight Computer Loops")
            .open(&mut hud.win_flight_loops)
            .collapsible(true)
            .resizable(false)
            .fixed_size(Vec2::new(win_w, 140.0))
            .default_pos(Pos2::new(screen.left() + 14.0, screen.top() + 382.0))
            .constrain_to(screen)
            .frame(glass_window_frame(opacity))
            .show(ctx, |ui| {
                kv_row(ui, "Physics / Contact", "200 / 400 Hz", TEXT_HI);
                kv_row(ui, "Guidance Phase", telem.phase.label(), ACCENT_ICE);
                kv_row(ui, "Throttle Cmd", &format!("{:5.1}%", throttle * 100.0), ACCENT_WARN);
                kv_row(ui, "Tilt Error", &format!("{:5.2} deg", telem.tilt_deg), TEXT_HI);
                kv_row(ui, "Range to Site", &format!("{:6.1} m", telem.range_to_site_m), TEXT_HI);
            });
    }

    if hud.win_craft_info {
        egui::Window::new("Craft Info")
            .open(&mut hud.win_craft_info)
            .collapsible(true)
            .resizable(false)
            .fixed_size(Vec2::new(win_w, 152.0))
            .default_pos(Pos2::new(right_x, screen.top() + 56.0))
            .constrain_to(screen)
            .frame(glass_window_frame(opacity))
            .show(ctx, |ui| {
                kv_row(ui, "Vehicle", &vehicle.display_name, ACCENT_ICE);
                kv_row(ui, "Wet / Dry", &format!("{wet_kg:.0} / {dry_kg:.0} kg"), TEXT_HI);
                kv_row(ui, "Main / He", &format!("{prop_kg:.1} / {:.2} kg", flight.sim.state_rcs_prop_kg()), TEXT_HI);
                kv_row(ui, "Contact Legs", &format!("{} / 6", telem.footpad_contacts), ACCENT_OK);
                kv_row(ui, "Bell Temp", &format!("{:.0} K", 290.0 + flight.bell_thermal.heat * 1560.0), ACCENT_WARN);
                kv_row(ui, "Gear / Lights", &format!("{} / {}", if flight.control.gear_deployed { "DN" } else { "UP" }, if flight.control.lights_on { "ON" } else { "OFF" }), TEXT_MID);
            });
    }

    if hud.win_rcs {
        egui::Window::new("RCS Info / Set")
            .open(&mut hud.win_rcs)
            .collapsible(true)
            .resizable(false)
            .fixed_size(Vec2::new(win_w, 156.0))
            .default_pos(Pos2::new(right_x, screen.top() + 230.0))
            .constrain_to(screen)
            .frame(glass_window_frame(opacity))
            .show(ctx, |ui| {
                let mask = flight.rcs_pulse.active_mask;
                kv_row(ui, "Active Quads", &format!("{} / 16", mask.count_ones()), ACCENT_ICE);
                kv_row(ui, "He Prop", &format!("{:.2} kg", flight.sim.state_rcs_prop_kg()), TEXT_HI);
                ui.checkbox(&mut flight.control.rcs_enabled, "RCS Enabled (R)");
                ui.checkbox(&mut flight.control.precision_mode, "Precision Mode");
                ui.add(Slider::new(&mut flight.control.rcs_deadband_rad_s, 0.002..=0.05).text("Deadband"));
            });
    }

    if hud.win_gnc {
        egui::Window::new("GNC Stats")
            .open(&mut hud.win_gnc)
            .collapsible(true)
            .resizable(false)
            .fixed_size(Vec2::new(win_w, 166.0))
            .default_pos(Pos2::new(right_x, screen.top() + 408.0))
            .constrain_to(screen)
            .frame(glass_window_frame(opacity))
            .show(ctx, |ui| {
                kv_row(ui, "TVC P / Y", &format!("{:+.2} / {:+.2}°", flight.tvc.pitch_rad.to_degrees(), flight.tvc.yaw_rad.to_degrees()), TEXT_HI);
                kv_row(ui, "ω_body", &format!("{:+.2} {:+.2} {:+.2}", omega[0], omega[1], omega[2]), TEXT_HI);
                kv_row(ui, "RCAH", &format!("{} ({})", if flight.control.rcah_effective() { "ON" } else { "OFF" }, flight.control.rcah_mode.short_label()), ACCENT_OK);
                kv_row(ui, "HAT / AGL", &format!("{:.1} / {:.1} m", telem.hat_m, telem.alt_agl_m), ACCENT_ICE);
                kv_row(ui, "Tilt / Range", &format!("{:.1}° / {:.0} m", telem.tilt_deg, telem.range_to_site_m), TEXT_HI);
            });
    }

    if hud.win_sim_perf {
        let (p50, p95) = flight.perf_p50_p95_ms();
        egui::Window::new("Sim & Perf")
            .open(&mut hud.win_sim_perf)
            .collapsible(true)
            .resizable(false)
            .fixed_size(Vec2::new(win_w, 210.0))
            .default_pos(Pos2::new(right_x, screen.top() + 56.0))
            .constrain_to(screen)
            .frame(glass_window_frame(opacity))
            .show(ctx, |ui| {
                kv_row(ui, "Render p50/p95", &format!("{p50:.1} / {p95:.1} ms"), ACCENT_OK);
                kv_row(ui, "Viewport", &format!("{}x{} px", flight.width, flight.height), TEXT_HI);
                kv_row(ui, "Warp", &format!("{:.0}x", flight.active_warp), TEXT_HI);
                ui.separator();
                ui.label(egui::RichText::new("CAMERA PRESETS (1-5)").font(FontId::monospace(9.5)).color(TEXT_DIM));
                for (i, &preset) in CameraPreset::ALL.iter().enumerate() {
                    if ui.selectable_label(flight.camera.preset == preset, format!("{} {}", i + 1, preset.label())).clicked() {
                        flight.camera.set_preset(preset, telem.hat_m);
                    }
                }
                ui.separator();
                ui.horizontal(|ui| {
                    if glass_btn(ui, "Restart (F5)", false, 98.0, 22.0, opacity).clicked() {
                        *action = HudAction::Restart;
                    }
                    if glass_btn(ui, "Site Map (M)", false, 98.0, 22.0, opacity).clicked() {
                        *action = HudAction::OpenSiteSelector;
                    }
                });
            });
    }
    persist_win(live_settings, "autopilot", hud.win_autopilot, None, screen, &mut layout_dirty);
    persist_win(live_settings, "flight_loops", hud.win_flight_loops, None, screen, &mut layout_dirty);
    persist_win(live_settings, "craft_info", hud.win_craft_info, None, screen, &mut layout_dirty);
    persist_win(live_settings, "rcs", hud.win_rcs, None, screen, &mut layout_dirty);
    persist_win(live_settings, "gnc_orbital", hud.win_gnc, None, screen, &mut layout_dirty);
    persist_win(live_settings, "sim_perf", hud.win_sim_perf, None, screen, &mut layout_dirty);
    if layout_dirty {
        let _ = live_settings.save_to_disk();
    }
}

// ============================================================================
// 6. ESC PAUSE MODAL (SIM PAUSED) + REAL LIVE PERSISTED SETTINGS & CONTROLS
// ============================================================================

fn draw_pause_modal(
    ctx: &egui::Context,
    screen: Rect,
    flight: &mut LiveFlightSession,
    hud: &mut HudState,
    live_settings: &mut LiveSimSettings,
    action: &mut HudAction,
) {
    // Full-screen dim scrim
    egui::Area::new(egui::Id::new("hud_pause_scrim"))
        .fixed_pos(screen.min)
        .order(egui::Order::Middle)
        .interactable(true)
        .show(ctx, |ui| {
            let (r, _) = ui.allocate_exact_size(screen.size(), Sense::click());
            ui.painter().rect_filled(r, CornerRadius::ZERO, Color32::from_rgba_unmultiplied(4, 7, 12, 168));
        });

    let modal_w = match hud.pause_subview {
        PauseSubView::Menu => 320.0_f32,
        PauseSubView::Settings => 460.0_f32,
        PauseSubView::Controls => 460.0_f32,
    };

    egui::Window::new("SIM PAUSED")
        .title_bar(false)
        .collapsible(false)
        .resizable(false)
        .anchor(Align2::CENTER_CENTER, Vec2::ZERO)
        .fixed_size(Vec2::new(modal_w, 340.0))
        .order(egui::Order::Foreground)
        .frame(
            Frame::new()
                .fill(Color32::from_rgba_unmultiplied(10, 14, 21, 244))
                .stroke(Stroke::new(1.0_f32, glass_border_active()))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::same(18)),
        )
        .show(ctx, |ui| {
            match hud.pause_subview {
                PauseSubView::Menu => {
                    ui.vertical_centered(|ui| {
                        ui.label(egui::RichText::new("SIM PAUSED").font(FontId::monospace(15.0)).color(TEXT_HI));
                        ui.add_space(12.0);
                        let bw = 264.0_f32;
                        let bh = 32.0_f32;
                        if glass_btn(ui, "Resume Flight", true, bw, bh, 0.90).clicked() {
                            hud.pause_modal_open = false;
                            flight.paused = false;
                        }
                        ui.add_space(6.0);
                        if glass_btn(ui, "Restart Descent", false, bw, bh, 0.85).clicked() {
                            hud.pause_modal_open = false;
                            *action = HudAction::Restart;
                        }
                        ui.add_space(6.0);
                        if glass_btn(ui, "Mission Config / Site Select", false, bw, bh, 0.85).clicked() {
                            hud.pause_modal_open = false;
                            *action = HudAction::OpenSiteSelector;
                        }
                        ui.add_space(6.0);
                        if glass_btn(ui, "Settings", false, bw, bh, 0.85).clicked() {
                            hud.pause_subview = PauseSubView::Settings;
                            hud.settings_status = None;
                        }
                        ui.add_space(6.0);
                        if glass_btn(ui, "Controls", false, bw, bh, 0.85).clicked() {
                            hud.pause_subview = PauseSubView::Controls;
                        }
                        ui.add_space(6.0);
                        if glass_btn(ui, "Quit to Title", false, bw, bh, 0.85).clicked() {
                            hud.pause_modal_open = false;
                            *action = HudAction::ReturnToMenu;
                        }
                    });
                }
                PauseSubView::Settings => {
                    ui.horizontal(|ui| {
                        ui.label(egui::RichText::new("LIVE SETTINGS").font(FontId::monospace(14.0)).color(TEXT_HI));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if glass_btn(ui, "< Back", false, 64.0, 22.0, 0.85).clicked() {
                                hud.pause_subview = PauseSubView::Menu;
                            }
                        });
                    });
                    ui.separator();

                    ui.horizontal(|ui| {
                        ui.label("Display Mode:");
                        if glass_btn(ui, "Borderless Fullscreen", live_settings.borderless_fullscreen, 152.0, 22.0, 0.85).clicked() {
                            live_settings.borderless_fullscreen = true;
                        }
                        if glass_btn(ui, "Windowed", !live_settings.borderless_fullscreen, 88.0, 22.0, 0.85).clicked() {
                            live_settings.borderless_fullscreen = false;
                        }
                    });
                    ui.add(Slider::new(&mut live_settings.render_scale, 0.50..=1.25).text("Render Scale"));
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut live_settings.vsync, "VSync");
                        ui.label("FPS Cap:");
                        for cap in [30u32, 60, 120, 0] {
                            let lbl = if cap == 0 { "Unl".to_string() } else { format!("{cap}") };
                            if glass_btn(ui, &lbl, live_settings.fps_cap == cap, 38.0, 20.0, 0.85).clicked() {
                                live_settings.fps_cap = cap;
                            }
                        }
                    });
                    ui.add(Slider::new(&mut live_settings.hud_scale, 0.80..=1.25).text("HUD Scale"));
                    ui.add(Slider::new(&mut live_settings.glass_opacity, 0.45..=0.95).text("Glass Opacity"));
                    ui.add(Slider::new(&mut live_settings.camera_fov_deg, 30.0..=75.0).text("Camera FOV (°)"));
                    ui.add(Slider::new(&mut live_settings.mouse_sensitivity, 0.30..=2.50).text("Mouse Sensitivity"));
                    ui.checkbox(&mut live_settings.invert_y, "Invert Camera Y");
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut live_settings.fx_psi_dust, "PSI Dust");
                        ui.checkbox(&mut live_settings.fx_shadows, "Shadows");
                        ui.checkbox(&mut live_settings.fx_bloom, "Bloom");
                    });
                    ui.horizontal(|ui| {
                        ui.label("Clock Default:");
                        if glass_btn(ui, "MET", !live_settings.clock_default_utc, 54.0, 22.0, 0.85).clicked() {
                            live_settings.clock_default_utc = false;
                            hud.show_utc = false;
                        }
                        if glass_btn(ui, "UTC", live_settings.clock_default_utc, 54.0, 22.0, 0.85).clicked() {
                            live_settings.clock_default_utc = true;
                            hud.show_utc = true;
                        }
                    });

                    ui.separator();
                    ui.horizontal(|ui| {
                        if glass_btn(ui, "Apply & Save", true, 120.0, 26.0, 0.90).clicked() {
                            *live_settings = live_settings.clamped();
                            match live_settings.save_to_disk() {
                                Ok(p) => hud.settings_status = Some(format!("Saved {}", p.file_name().unwrap_or_default().to_string_lossy())),
                                Err(e) => hud.settings_status = Some(format!("Save error: {e}")),
                            }
                        }
                        if glass_btn(ui, "Reset Defaults", false, 120.0, 26.0, 0.85).clicked() {
                            *live_settings = LiveSimSettings::default();
                            hud.show_utc = live_settings.clock_default_utc;
                            hud.settings_status = Some("Defaults restored".into());
                        }
                    });
                    if let Some(ref st) = hud.settings_status {
                        ui.label(egui::RichText::new(st).font(FontId::monospace(10.0)).color(ACCENT_OK));
                    }
                }
                PauseSubView::Controls => {
                    ui.horizontal(|ui| {
                        ui.label(egui::RichText::new("FLIGHT CONTROLS (KSP MAP)").font(FontId::monospace(14.0)).color(TEXT_HI));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if glass_btn(ui, "< Back", false, 64.0, 22.0, 0.85).clicked() {
                                hud.pause_subview = PauseSubView::Menu;
                            }
                        });
                    });
                    ui.separator();
                    kv_row(ui, "Attitude (RCAH)", "W/S Pitch · A/D Yaw · Q/E Roll", TEXT_HI);
                    kv_row(ui, "Throttle", "Shift Up · Ctrl Dn · Z 100% · X Cut", TEXT_HI);
                    kv_row(ui, "Systems", "T RCAH · F Hold Inv · R RCS", ACCENT_OK);
                    kv_row(ui, "RCS Translate", "H/N Fwd/Bk · I/K Dn/Up · J/L L/R", TEXT_HI);
                    kv_row(ui, "Camera", "V Cycle · 1-5 Presets · ` Reset · Arrows", TEXT_HI);
                    kv_row(ui, "UI / Sim", "F2 HUD · M Site · ,/. Warp · F11/Alt+Ent FS", ACCENT_ICE);
                    kv_row(ui, "Pause / Restart", "Esc Pause Modal · Space/P Pause · F5 Reset", TEXT_MID);
                }
            }
        });
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mat3_to_quat_wxyz(c0: DVec3, c1: DVec3, c2: DVec3) -> [f64; 4] {
        let m = glam::DMat3::from_cols(c0, c1, c2);
        let q = glam::DQuat::from_mat3(&m).normalize();
        [q.w, q.x, q.y, q.z]
    }

    #[test]
    fn upright_navball_places_zenith_in_center_of_blue_hemisphere() {
        // Lander standing upright on lunar surface at (7.5 N, -58.9 E):
        // body +Z (nose) == local +up, body +X == local east, body +Y == local north.
        let lat = 7.5_f64.to_radians();
        let lon = (-58.9_f64).to_radians();
        let up = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()).normalize();
        let north = (DVec3::Y - up * up.y).normalize();
        let east = up.cross(north).normalize();
        let pos_mci = (up * 1_737_400.0).to_array();
        let q = mat3_to_quat_wxyz(north.cross(up).normalize(), north, up);

        let basis = compute_navball_basis(pos_mci, [0.0; 3], q);
        assert!(
            basis.enu_up.z > 0.999 && basis.enu_up.x.abs() < 1e-4 && basis.enu_up.y.abs() < 1e-4,
            "upright lander must place zenith dead-center in blue hemisphere, got {:?}",
            basis.enu_up
        );
    }

    #[test]
    fn horizontal_navball_places_blue_sky_on_top_with_level_horizon() {
        // Spacecraft flying level toward North:
        // body +Z (nose) == north, body +X == east, body +Y (dorsal) == +up.
        let lat = 7.5_f64.to_radians();
        let lon = (-58.9_f64).to_radians();
        let up = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()).normalize();
        let north = (DVec3::Y - up * up.y).normalize();
        let east = up.cross(north).normalize();
        let pos_mci = (up * 1_752_000.0).to_array();
        let vel_mci = (north * 1650.0).to_array();
        // Right-handed body frame: +Z = north (nose), +Y = up (dorsal), +X = Y × Z = up × north = -east (port)
        let q = mat3_to_quat_wxyz(up.cross(north).normalize(), up, north);

        let basis = compute_navball_basis(pos_mci, vel_mci, q);
        assert!(
            basis.enu_up.y > 0.999 && basis.enu_up.x.abs() < 1e-4 && basis.enu_up.z.abs() < 1e-4,
            "level horizontal flight must place blue sky on top (+Y) with dead-level horizon, got {:?}",
            basis.enu_up
        );
        assert!(
            basis.hdg_deg < 0.5 || basis.hdg_deg > 359.5,
            "heading north must read ~0 deg, got {}",
            basis.hdg_deg
        );
        let pg = basis.prograde.expect("prograde present");
        assert!(pg.z > 0.999, "prograde must align with nose, got {:?}", pg);
    }

    #[test]
    fn format_full_utc_includes_date_and_seconds() {
        let s = format_full_utc("2027-02-15T23:59:50Z", 25.0);
        assert_eq!(s, "2027-02-16 00:00:15 UTC");
    }

    #[test]
    fn navball_compass_places_045_left_and_135_right_when_facing_east() {
        let lat = 7.5_f64.to_radians();
        let lon = 301.1_f64.to_radians();
        let up = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()).normalize();
        let north = (DVec3::Y - up * up.y).normalize();
        let east = up.cross(north).normalize();
        let pos_mci = (up * 1_837_400.0).to_array();
        let vel_mci = (east * 1638.0).to_array();
        let q = mat3_to_quat_wxyz(up.cross(east).normalize(), up, east);
        let basis = compute_navball_basis(pos_mci, vel_mci, q);

        assert!((basis.hdg_deg - 90.0).abs() < 0.5, "expected HDG ~090°, got {}", basis.hdg_deg);
        assert!(basis.enu_up.y > 0.999, "blue sky (+up) must be on top (+Y), got {:?}", basis.enu_up);

        let dir_045 = basis.enu_north * 45.0_f32.to_radians().cos() + basis.enu_east * 45.0_f32.to_radians().sin();
        let dir_135 = basis.enu_north * 135.0_f32.to_radians().cos() + basis.enu_east * 135.0_f32.to_radians().sin();
        assert!(dir_045.x < -0.5, "045° (NE) must be on LEFT (x < 0) when facing 090° E, got x={}", dir_045.x);
        assert!(dir_135.x > 0.5, "135° (SE) must be on RIGHT (x > 0) when facing 090° E, got x={}", dir_135.x);
    }

    #[test]
    fn navball_sphere_has_zero_blue_streaks_at_extreme_pitch_hdg_092() {
        let lat = 7.5_f64.to_radians();
        let lon = 301.1_f64.to_radians();
        let up = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()).normalize();
        let north = (DVec3::Y - up * up.y).normalize();
        let east = up.cross(north).normalize();
        let pos_mci = (up * 1_752_000.0).to_array();
        let hdg = 92.0_f64.to_radians();
        let horiz = (north * hdg.cos() + east * hdg.sin()).normalize();

        for &pitch_deg in &[80.0_f64, -80.0_f64] {
            let p_rad = pitch_deg.to_radians();
            let fwd = (horiz * p_rad.cos() + up * p_rad.sin()).normalize();
            let dorsal = (up * p_rad.cos() - horiz * p_rad.sin()).normalize();
            let q = mat3_to_quat_wxyz(dorsal.cross(fwd).normalize(), dorsal, fwd);
            let basis = compute_navball_basis(pos_mci, (east * 1500.0).to_array(), q);

            let size = 152usize;
            let img = render_navball_sphere_image(&basis, size);
            let half = size as f32 * 0.5;
            let inv_r = 1.0 / (half - 1.5);
            for py in 0..size {
                let dy = (half - (py as f32 + 0.5)) * inv_r;
                for px in 0..size {
                    let dx = ((px as f32 + 0.5) - half) * inv_r;
                    let r2 = dx * dx + dy * dy;
                    let c = img.pixels[py * size + px];
                    if r2 > 1.04 {
                        assert_eq!(c.a(), 0, "pixel outside r_inner must be transparent at ({px},{py})");
                    } else if r2 < 0.96 {
                        let z = (1.0 - r2).sqrt();
                        let dot_up = dx * basis.enu_up.x + dy * basis.enu_up.y + z * basis.enu_up.z;
                        if dot_up < -0.05 {
                            assert!(
                                c.b() < 35,
                                "blue streak/bleed detected in dark nadir hemisphere at pitch={pitch_deg}° ({px},{py}): rgba={:?}",
                                c
                            );
                        }
                    }
                }
            }
        }
    }
}
