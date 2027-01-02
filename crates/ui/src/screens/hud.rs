//! Phase 4F KSP `zTheme` Cockpit HUD, Fixed 3D NavBall, Esc Pause Modal & Live Settings.
//!
//! Layout (anchored dynamically to `ctx.screen_rect()` with safe outer padding — zero DPI clipping):
//! - Top-Left: Mission Clock (`MET` / full `YYYY-MM-DD HH:MM:SS UTC`), comms link, & regime-gated Time Warp bar
//! - Top-Center: Mechanical Rolling-Drum Altimeter (integer `001374 KM` / `001348 [7] M`) + `Apoapsis`/`Periapsis` callouts
//! - Top-Right: Right-anchored `TOOLS v` dropdown -> compact (194 px, 18 px header) `zTheme` floating windows
//! - Bottom-Center: Fixed 3D NavBall (`SRF`/`ORB`/`TGT` switch, 8 RCAH hold buttons, `RCAH`/`RCS`, `HDG`)
//! - Centered Modal: `Esc` freezes physics & opens `SIM PAUSED` modal (`Revert Flight`, live `Settings`, `Controls`).
//!
//! Terminology lock: ALWAYS `RCAH` (Rate Command / Attitude Hold), `Apoapsis`/`Periapsis`, `Revert Flight`.

use std::f32::consts::TAU;

use egui::{
    Align2, Color32, CornerRadius, FontId, Frame, Margin, Pos2, Rect, Sense, Shape, Slider,
    Stroke, StrokeKind, TextureHandle, TextureOptions, Ui, Vec2,
};
use glam::{DVec3, Vec3};

use crate::contracts::{QualityTier, ScenarioManifest, VehicleManifest};
use crate::flight::{LiveFlightSession, RcahHoldMode, VelRefFrame};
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
pub enum PauseSubView {
    Menu,
    Settings,
    Controls,
}

/// Persistent UI state for the KSP `zTheme` cockpit HUD.
#[derive(Clone)]
pub struct HudState {
    pub alt_mode: AltMode,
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
    pub win_orbit_info: bool,
    pub win_prop_cryo: bool,
    pub win_eps_power: bool,
    pub win_thermal_tcs: bool,
    pub win_comms_sys: bool,
    pub win_sensor_feed: bool,
    pub win_flight_computer: bool,
    pub win_avionics_schematic: bool,
    pub col_delta_v: bool,
    pub col_autopilot: bool,
    pub col_flight_loops: bool,
    pub col_craft_info: bool,
    pub col_rcs: bool,
    pub col_gnc: bool,
    pub col_sim_perf: bool,
    pub col_orbit_info: bool,
    pub col_prop_cryo: bool,
    pub col_eps_power: bool,
    pub col_thermal_tcs: bool,
    pub col_comms_sys: bool,
    pub col_sensor_feed: bool,
    pub col_flight_computer: bool,
    pub col_avionics_schematic: bool,
    pub comms_fault_drawer_open: bool,
    pub dsn_popup_open: bool,
    pub dv_include_cosine: bool,
    pub pause_modal_open: bool,
    pub pause_subview: PauseSubView,
    pub settings_status: Option<String>,
    pub windows_initialized: bool,
    pub navball_tex: Option<TextureHandle>,
    pub vp_drag_active: bool,
    pub last_mmb_click_t: Option<f64>,
    pub map_view: crate::map_view::MapViewState,
    /// Phase 10: Interactive 3D Virtual Cockpit / Switchboard View (C key).
    pub cockpit: crate::cockpit::VirtualCockpitState,
    /// Phase 12: Deterministic flight replay bar & T-10 s Incident Forensics.
    pub replay: crate::replay_ui::ReplayUiState,
    /// Phase 11: Interactive Avionics & Bus Schematic + Pin-Level Fault Inspector.
    pub avionics_schematic: crate::avionics_schematic::AvionicsSchematicState,
    pub hmi: crate::hmi_panels::HmiHudState,
    /// Phase 6/7: 3D `Hardpoints & Gizmos` debug overlay (defaults `false` on fresh launch; toggle `F8`).
    pub show_hardpoint_gizmos: bool,
    /// Phase 7: `F6` 3D Force / Torque / CoM vectors overlay.
    pub show_force_torque_vectors: bool,
    /// Phase 7: `F7` 3D Thermal heatmap node overlay.
    pub show_thermal_overlay: bool,
    /// Phase 7: Live onboard camera feed & sensor telemetry state.
    pub sensor_feed: crate::sensor_feed::SensorFeedState,
    /// Phase 6: RMB short-click (<= 4 px, <= 250 ms) vs RMB drag (> 4 px orbit) state.
    pub rmb_press_pos: Option<Pos2>,
    pub rmb_press_t: Option<f64>,
    pub rmb_dragged: bool,
    pub hovered_component_id: Option<String>,
    pub selected_component_id: Option<String>,
    pub inspector_pinned: bool,
    pub inspector_pos: Option<Pos2>,
    pub inspector_fault_open: bool,
    pub inspector_show_fov_cone: bool,
    /// Phase 8: Interactive serial console drawer (`ttyAMA0`) for Yocto Linux crafts.
    pub yocto_console_open: bool,
    pub yocto_console_input: String,
}

impl Default for HudState {
    fn default() -> Self {
        Self {
            alt_mode: AltMode::Hat,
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
            win_orbit_info: false,
            win_prop_cryo: false,
            win_eps_power: false,
            win_thermal_tcs: false,
            win_comms_sys: false,
            win_sensor_feed: false,
            win_flight_computer: false,
            win_avionics_schematic: false,
            col_delta_v: false,
            col_autopilot: false,
            col_flight_loops: false,
            col_craft_info: false,
            col_rcs: false,
            col_gnc: false,
            col_sim_perf: false,
            col_orbit_info: false,
            col_prop_cryo: false,
            col_eps_power: false,
            col_thermal_tcs: false,
            col_comms_sys: false,
            col_sensor_feed: false,
            col_flight_computer: false,
            col_avionics_schematic: false,
            comms_fault_drawer_open: false,
            dsn_popup_open: false,
            dv_include_cosine: true,
            pause_modal_open: false,
            pause_subview: PauseSubView::Menu,
            settings_status: None,
            windows_initialized: false,
            navball_tex: None,
            vp_drag_active: false,
            last_mmb_click_t: None,
            map_view: crate::map_view::MapViewState::default(),
            cockpit: crate::cockpit::VirtualCockpitState::default(),
            replay: crate::replay_ui::ReplayUiState::default(),
            avionics_schematic: crate::avionics_schematic::AvionicsSchematicState::default(),
            hmi: crate::hmi_panels::HmiHudState::default(),
            show_hardpoint_gizmos: false,
            show_force_torque_vectors: false,
            show_thermal_overlay: false,
            sensor_feed: crate::sensor_feed::SensorFeedState::default(),
            rmb_press_pos: None,
            rmb_press_t: None,
            rmb_dragged: false,
            hovered_component_id: None,
            selected_component_id: None,
            inspector_pinned: false,
            inspector_pos: None,
            inspector_fault_open: false,
            inspector_show_fov_cone: false,
            yocto_console_open: true,
            yocto_console_input: String::new(),
        }
    }
}

// Authentic KSP zTheme matte dark charcoal palette (#20221f..#353736, #4a4e54 border, #3b3e42 flat buttons)
const TEXT_HI: Color32 = crate::theme::LABEL_WHITE;
const TEXT_MID: Color32 = crate::theme::TEXT_SECONDARY;
const TEXT_DIM: Color32 = crate::theme::DIM_NEUTRAL;
const ACCENT_ICE: Color32 = crate::theme::ACT_CYAN;
const ACCENT_OK: Color32 = crate::theme::NOM_GREEN;
const ACCENT_WARN: Color32 = crate::theme::CAUT_AMBER;
const ACCENT_ERR: Color32 = crate::theme::WARN_RED;
const NAV_SKY: Color32 = Color32::from_rgb(56, 114, 158);
const NAV_NADIR: Color32 = Color32::from_rgb(14, 16, 18);
const NAV_LADDER_NADIR: Color32 = Color32::from_rgb(112, 156, 190);
const NAV_ORANGE: Color32 = Color32::from_rgb(242, 116, 48);
const PROGRADE_LIME: Color32 = Color32::from_rgb(176, 224, 68);
const NORMAL_MAGENTA: Color32 = Color32::from_rgb(206, 86, 224);
const RADIAL_CYAN: Color32 = Color32::from_rgb(76, 204, 232);

fn ztheme_body(opacity: f32) -> Color32 {
    crate::theme::body_bg(opacity)
}

fn ztheme_header(opacity: f32) -> Color32 {
    crate::theme::header_bg(opacity)
}

fn ztheme_recessed(opacity: f32) -> Color32 {
    crate::theme::panel_bg(opacity)
}

fn ztheme_border() -> Color32 {
    crate::theme::BORDER_HAIRLINE
}

fn ztheme_border_hi() -> Color32 {
    crate::theme::BORDER_STRONG
}

fn ztheme_btn(ui: &mut Ui, label: &str, active: bool, w: f32, h: f32, opacity: f32) -> egui::Response {
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, h), Sense::click());
    let a = (opacity.clamp(0.55, 0.98) * 252.0).round() as u8;
    let bg = if resp.is_pointer_button_down_on() {
        Color32::from_rgba_unmultiplied(0x1C, 0x1E, 0x1D, 250)
    } else if active {
        Color32::from_rgba_unmultiplied(0x2E, 0x53, 0x6B, a)
    } else if resp.hovered() {
        Color32::from_rgba_unmultiplied(0x4C, 0x50, 0x56, a)
    } else {
        Color32::from_rgba_unmultiplied(0x3B, 0x3E, 0x42, a)
    };
    let border = if resp.is_pointer_button_down_on() || active {
        ztheme_border_hi()
    } else {
        ztheme_border()
    };
    ui.painter().rect(
        rect,
        CornerRadius::same(1),
        bg,
        Stroke::new(1.0_f32, border),
        StrokeKind::Inside,
    );
    ui.painter().text(
        rect.center(),
        Align2::CENTER_CENTER,
        label,
        FontId::monospace(10.0),
        if active || resp.hovered() { TEXT_HI } else { TEXT_MID },
    );
    resp
}

/// Outcome of one frame's viewport pointer pass (cleanly separating RMB short-click pick from RMB drag orbit).
#[derive(Debug, Clone, Copy, Default)]
pub struct ViewportPointerOutcome {
    pub rmb_pick_pos: Option<Pos2>,
    pub lmb_empty_click: bool,
    pub hover_pos: Option<Pos2>,
}

/// Process viewport mouse orbit, pan, double-MMB reset, scroll log-zoom, and RMB short-click
/// (`<= 4 px` movement and `<= 250 ms` duration) 3D component picking while strictly ignoring
/// drags/clicks/scrolls over overlay HUD panels.
fn process_viewport_pointer_input(
    ctx: &egui::Context,
    viewport_layer: egui::LayerId,
    camera: &mut crate::flight::FlightCamera,
    hud: &mut HudState,
    live_settings: &LiveSimSettings,
) -> ViewportPointerOutcome {
    // NOTE: Do NOT register a full-screen `Sense::click_and_drag()` widget or gate on
    // `ctx.wants_pointer_input()`, because an interactive full-screen widget makes
    // `wants_pointer_input()` return true everywhere over the 3D viewport.
    let (
        ptr_pos,
        ptr_delta,
        lmb_pressed,
        rmb_pressed,
        rmb_released,
        mmb_pressed,
        lmb_down,
        rmb_down,
        mmb_down,
        scroll_y,
        now_t,
    ) = ctx.input(|i| {
        let sy = if i.raw_scroll_delta.y.abs() > 0.01 {
            i.raw_scroll_delta.y
        } else {
            i.smooth_scroll_delta.y
        };
        (
            i.pointer.hover_pos().or(i.pointer.interact_pos()),
            i.pointer.delta(),
            i.pointer.button_pressed(egui::PointerButton::Primary),
            i.pointer.button_pressed(egui::PointerButton::Secondary),
            i.pointer.button_released(egui::PointerButton::Secondary),
            i.pointer.button_pressed(egui::PointerButton::Middle),
            i.pointer.button_down(egui::PointerButton::Primary),
            i.pointer.button_down(egui::PointerButton::Secondary),
            i.pointer.button_down(egui::PointerButton::Middle),
            sy,
            i.time,
        )
    });
    let over_overlay_ui = ctx.is_using_pointer()
        || ptr_pos.is_some_and(|p| {
            ctx.layer_id_at(p)
                .is_some_and(|layer| layer != viewport_layer)
        });

    let mut outcome = ViewportPointerOutcome {
        rmb_pick_pos: None,
        lmb_empty_click: false,
        hover_pos: if !over_overlay_ui && !hud.pause_modal_open && !hud.map_view.active {
            ptr_pos
        } else {
            None
        },
    };

    if !hud.pause_modal_open {
        // Track RMB short-click (<= 4 px & <= 250 ms) vs RMB drag (> 4 px orbit) in Flight View.
        if !hud.map_view.active {
            if rmb_pressed && !over_overlay_ui {
                hud.rmb_press_pos = ptr_pos;
                hud.rmb_press_t = Some(now_t);
                hud.rmb_dragged = false;
            }
            if rmb_down {
                if let (Some(p0), Some(p_cur)) = (hud.rmb_press_pos, ptr_pos) {
                    if !hud.rmb_dragged && (p_cur - p0).length() > 4.0 {
                        hud.rmb_dragged = true;
                        hud.vp_drag_active = true;
                        let total = p_cur - p0;
                        camera.orbit(total.x, total.y);
                    } else if hud.rmb_dragged && ptr_delta.length_sq() > 0.0 {
                        camera.orbit(ptr_delta.x, ptr_delta.y);
                    }
                }
            }
            if rmb_released {
                if let (Some(p0), Some(t0)) = (hud.rmb_press_pos.take(), hud.rmb_press_t.take()) {
                    let p_rel = ptr_pos.unwrap_or(p0);
                    let dist = (p_rel - p0).length();
                    let dur_s = (now_t - t0).max(0.0);
                    if !hud.rmb_dragged && dist <= 4.0 && dur_s <= 0.250 && !over_overlay_ui {
                        outcome.rmb_pick_pos = Some(p_rel);
                    }
                }
                hud.rmb_dragged = false;
            }
            if !rmb_down && !rmb_released {
                hud.rmb_press_pos = None;
                hud.rmb_press_t = None;
                hud.rmb_dragged = false;
            }

            if lmb_pressed && !over_overlay_ui {
                outcome.lmb_empty_click = true;
            }

            // MMB pan + double-MMB reset pivot
            if mmb_pressed && !over_overlay_ui {
                hud.vp_drag_active = true;
                if let Some(prev_t) = hud.last_mmb_click_t {
                    if (now_t - prev_t) < 0.35 {
                        camera.reset_pivot();
                        hud.last_mmb_click_t = None;
                    } else {
                        hud.last_mmb_click_t = Some(now_t);
                    }
                } else {
                    hud.last_mmb_click_t = Some(now_t);
                }
            }
            if mmb_down && hud.vp_drag_active && ptr_delta.length_sq() > 0.0 {
                camera.pan(ptr_delta.x, ptr_delta.y);
            }
            if !rmb_down && !mmb_down {
                hud.vp_drag_active = false;
            }
        } else {
            // Map View: RMB or LMB drag orbits immediately
            let map_pressed = rmb_pressed || lmb_pressed;
            let map_down = rmb_down || lmb_down;
            if map_pressed && !over_overlay_ui {
                hud.vp_drag_active = true;
            }
            if !map_down {
                hud.vp_drag_active = false;
            }
            if hud.vp_drag_active && ptr_delta.length_sq() > 0.0 {
                hud.map_view.orbit(
                    ptr_delta.x,
                    ptr_delta.y,
                    live_settings.mouse_sensitivity,
                    live_settings.invert_y,
                );
            }
        }

        if !over_overlay_ui && scroll_y.abs() > 0.05 {
            if hud.map_view.active {
                hud.map_view.zoom(scroll_y);
            } else {
                camera.zoom(scroll_y);
            }
        }
    } else {
        hud.vp_drag_active = false;
        hud.rmb_press_pos = None;
        hud.rmb_press_t = None;
        hud.rmb_dragged = false;
    }

    outcome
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

    // Ensure HUD labels remain non-selectable even if caller bypassed apply_theme.
    if ctx.style().interaction.selectable_labels {
        ctx.style_mut(|s| s.interaction.selectable_labels = false);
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

    // 1b. When Map View (M) is active, paint true-scale 3D Keplerian trajectory, Ap/Pe, AN/DN,
    //     suborbital impact marker, active landing-site pin & toggleable crater labels right over
    //     the 1:1 isotropic 3D lunar globe rendered by LookdevView::Orbital.
    let live_telem = flight.current_telem();
    let live_jd_utc = flight.sim.current_jd_utc();
    if hud.map_view.active {
        if !hud.map_view.initialized {
            hud.map_view.reset_framing(live_telem.pos_mci, live_telem.vel_mci, live_jd_utc);
        }
        let (_map_pose, map_basis) = hud.map_view.build_camera(live_telem.pos_mci, live_jd_utc);
        let (mass_kg, thrust_n, isp_s) = if let Some(sys) = flight.sim.vehicle_systems() {
            (
                flight.sim.state_mass_kg().max(100.0),
                sys.config.spec.main_max_thrust_n.max(100.0),
                sys.propulsion.last_combustion.isp_s.max(200.0),
            )
        } else {
            (flight.sim.state_mass_kg().max(100.0), 4_000.0, 345.0)
        };
        let sky = sim::ephemeris::lunar_sky(live_jd_utc);
        let craft_lbl = flight
            .craft_package
            .as_ref()
            .map(|p| p.manifest.display_name.to_ascii_uppercase())
            .unwrap_or_else(|| "VEHICLE".to_owned());
        let (dsn_sta, dsn_live, usable_prop_kg, earth_dir) = if let Some(sys) = flight.sim.vehicle_systems() {
            let sta = if sys.comms.dsn.active_station_id.is_empty() {
                "DSN"
            } else {
                sys.comms.dsn.active_station_id.as_str()
            };
            let live = !sys.comms.earth_occulted && sys.comms.dsn.link_margin_db > -20.0;
            let prop = sys.propulsion.lox.liquid_kg + sys.propulsion.lch4.liquid_kg;
            (sta, live, prop, Some(sys.comms.earth_dir_mci))
        } else {
            ("DSN", false, 150.0, Some(sky.earth_dir))
        };
        let env = crate::map_view::MapEnvContext {
            craft_label: &craft_lbl,
            earth_dir_mci: earth_dir,
            sun_dir_mci: Some(sky.sun_dir),
            dsn_station: dsn_sta,
            dsn_link_live: dsn_live,
            usable_prop_kg,
        };
        let _ = crate::map_view::paint_map_overlay_ex(
            ui,
            rect,
            &map_basis,
            live_telem.pos_mci,
            live_telem.vel_mci,
            flight.site_lat_deg,
            flight.site_lon_deg,
            &scenario.target_site,
            live_telem.t_s,
            mass_kg,
            thrust_n,
            isp_s,
            &mut hud.map_view,
            &env,
        );
    } else if hud.cockpit.active {
        flight.hide_exterior_mesh = true;
        crate::cockpit::show_virtual_cockpit(ui, rect, &mut hud.cockpit, flight, live_settings);
    } else {
        flight.hide_exterior_mesh = false;
    }

    // 2. KSP-Style Free Camera / Map View mouse controls + Phase 6 RMB short-click 3D component pick.
    let ptr_outcome = process_viewport_pointer_input(
        ctx,
        ui.layer_id(),
        &mut flight.camera,
        hud,
        live_settings,
    );
    if !hud.map_view.active && !hud.pause_modal_open {
        hud.hovered_component_id = ptr_outcome.hover_pos.and_then(|pos| {
            crate::inspector::pick_component_at_screen_pos(
                pos,
                rect,
                flight,
                hud.show_hardpoint_gizmos,
            )
        });
        if let Some(pick_pos) = ptr_outcome.rmb_pick_pos {
            let picked = crate::inspector::pick_component_at_screen_pos(
                pick_pos,
                rect,
                flight,
                hud.show_hardpoint_gizmos,
            );
            if picked.is_some() {
                if hud.selected_component_id != picked {
                    hud.inspector_fault_open = false;
                    hud.inspector_show_fov_cone = false;
                }
                hud.selected_component_id = picked;
                hud.inspector_pos = Some(Pos2::new(
                    (pick_pos.x + 16.0).clamp(rect.left() + 8.0, (rect.right() - 246.0).max(8.0)),
                    (pick_pos.y - 24.0).clamp(rect.top() + 36.0, (rect.bottom() - 240.0).max(36.0)),
                ));
            } else if !hud.inspector_pinned {
                hud.selected_component_id = None;
            }
        } else if ptr_outcome.lmb_empty_click && !hud.inspector_pinned {
            hud.selected_component_id = None;
        }
        // 2b. Paint subtle 3D hover/selected wireframe box + optional F6/F7/F8 debug overlays.
        crate::inspector::draw_3d_overlays(
            ui.painter(),
            rect,
            flight,
            hud.show_hardpoint_gizmos,
            hud.show_force_torque_vectors,
            hud.show_thermal_overlay,
            hud.hovered_component_id.as_deref(),
            hud.selected_component_id.as_deref(),
            hud.inspector_show_fov_cone,
        );
    } else {
        hud.hovered_component_id = None;
    }

    // 3. Esc closes unpinned Component Inspector / DSN popup first, otherwise toggles SIM PAUSED modal.
    if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
        if !hud.pause_modal_open && hud.dsn_popup_open {
            hud.dsn_popup_open = false;
        } else if !hud.pause_modal_open && hud.selected_component_id.is_some() && !hud.inspector_pinned {
            hud.selected_component_id = None;
        } else if hud.pause_modal_open {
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
    // Note: `F5` is intentionally UNBOUND from Revert Flight; `F6`/`F7`/`F8` toggle debug overlays;
    // `Alt + ,` / `Alt + .` step explicit Physics Warp (`2x..4x`) without conflicting with `Alt+Enter`.
    if !hud.pause_modal_open && !ctx.wants_keyboard_input() {
        let hat_m = flight.current_telem().hat_m;
        let dt_s = ctx.input(|i| i.unstable_dt.clamp(1.0 / 120.0, 0.05));
        let mut toggle_map_view = false;
        let mut toggle_cockpit = false;
        let mut toggle_map_focus = false;
        let mut reset_map_view = false;
        let (f6_p, f7_p, f8_p, slash_p, comma_p, period_p, alt_held) = ctx.input(|i| {
            if i.key_pressed(egui::Key::F2) {
                flight.show_hud = !flight.show_hud;
            }
            if i.key_pressed(egui::Key::M) {
                toggle_map_view = true;
            }
            if i.key_pressed(egui::Key::C) {
                toggle_cockpit = true;
            }
            if hud.map_view.active && i.key_pressed(egui::Key::Tab) {
                toggle_map_focus = true;
            }
            if i.key_pressed(egui::Key::Space) || i.key_pressed(egui::Key::P) {
                flight.paused = !flight.paused;
            }
            if i.key_pressed(egui::Key::G) {
                flight.control.gear_deployed = !flight.control.gear_deployed;
            }
            if i.key_pressed(egui::Key::U) {
                flight.control.lights_on = !flight.control.lights_on;
            }
            (
                i.key_pressed(egui::Key::F6),
                i.key_pressed(egui::Key::F7),
                i.key_pressed(egui::Key::F8),
                i.key_pressed(egui::Key::Slash),
                i.key_pressed(egui::Key::Comma) || i.key_pressed(egui::Key::OpenBracket),
                i.key_pressed(egui::Key::Period) || i.key_pressed(egui::Key::CloseBracket),
                i.modifiers.alt,
            )
        });
        let warp_tiers = flight.current_warp_tiers();
        apply_debug_and_warp_keys(
            hud,
            &mut flight.manual_warp,
            &mut flight.physics_warp,
            warp_tiers,
            f6_p,
            f7_p,
            f8_p,
            slash_p,
            comma_p,
            period_p,
            alt_held,
        );
        ctx.input(|i| {

            // Camera controls (flight camera or Map View arrow-key orbit)
            if hud.map_view.active {
                if i.key_pressed(egui::Key::Backtick) {
                    reset_map_view = true;
                }
                let orb_step = 110.0 * dt_s;
                if i.key_down(egui::Key::ArrowLeft) {
                    hud.map_view.orbit(-orb_step, 0.0, live_settings.mouse_sensitivity, live_settings.invert_y);
                }
                if i.key_down(egui::Key::ArrowRight) {
                    hud.map_view.orbit(orb_step, 0.0, live_settings.mouse_sensitivity, live_settings.invert_y);
                }
                if i.key_down(egui::Key::ArrowUp) {
                    hud.map_view.orbit(0.0, -orb_step, live_settings.mouse_sensitivity, live_settings.invert_y);
                }
                if i.key_down(egui::Key::ArrowDown) {
                    hud.map_view.orbit(0.0, orb_step, live_settings.mouse_sensitivity, live_settings.invert_y);
                }
            } else {
                // Phase 9: Camera presets (1-5/V) removed; single free-orbit CG camera active.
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
        if toggle_cockpit && crate::cockpit::is_cockpit_available(flight, live_settings) {
            hud.cockpit.active = !hud.cockpit.active;
            if hud.cockpit.active {
                hud.map_view.active = false;
            }
        }
        if toggle_map_view {
            hud.map_view.active = !hud.map_view.active;
            if hud.map_view.active {
                hud.cockpit.active = false;
                if !hud.map_view.initialized {
                    hud.map_view.reset_framing(live_telem.pos_mci, live_telem.vel_mci, live_jd_utc);
                }
                if !hud.map_view.auto_opened_orbit_info && !live_settings.windows.contains_key("orbit_info") {
                    hud.win_orbit_info = true;
                    hud.map_view.auto_opened_orbit_info = true;
                }
            }
        }
        if toggle_map_focus {
            hud.map_view.toggle_focus();
        }
        if reset_map_view {
            hud.map_view.reset_framing(live_telem.pos_mci, live_telem.vel_mci, live_jd_utc);
        }
    }

    // Keep LiveFlightSession synchronized with Map View camera for the next frame.
    if hud.map_view.active {
        let (map_pose, _) = hud.map_view.build_camera(live_telem.pos_mci, live_jd_utc);
        flight.map_camera_override = Some(map_pose);
    } else {
        flight.map_camera_override = None;
    }

    if !hud.windows_initialized {
        hud.windows_initialized = true;
        let load_w = |k: &str| -> (bool, bool) {
            live_settings
                .windows
                .get(k)
                .map(|w| (w.open, w.collapsed))
                .unwrap_or((false, false))
        };
        (hud.win_delta_v, hud.col_delta_v) = load_w("delta_v");
        (hud.win_autopilot, hud.col_autopilot) = load_w("autopilot");
        (hud.win_flight_loops, hud.col_flight_loops) = load_w("flight_loops");
        (hud.win_craft_info, hud.col_craft_info) = load_w("craft_info");
        (hud.win_rcs, hud.col_rcs) = load_w("rcs");
        (hud.win_gnc, hud.col_gnc) = load_w("gnc_orbital");
        (hud.win_sim_perf, hud.col_sim_perf) = load_w("sim_perf");
        (hud.win_orbit_info, hud.col_orbit_info) = load_w("orbit_info");
        (hud.win_prop_cryo, hud.col_prop_cryo) = load_w("prop_cryo");
        (hud.win_eps_power, hud.col_eps_power) = load_w("eps_power");
        (hud.win_thermal_tcs, hud.col_thermal_tcs) = load_w("thermal_tcs");
        (hud.win_comms_sys, hud.col_comms_sys) = load_w("comms_sys");
        (hud.win_sensor_feed, hud.col_sensor_feed) = load_w("sensor_feed");
        (hud.win_flight_computer, hud.col_flight_computer) = load_w("flight_computer");
        (hud.win_avionics_schematic, hud.col_avionics_schematic) = load_w("avionics_schematic");
    }

    if flight.show_hud {
        crate::hmi_panels::update_hmi_telemetry_and_alerts(flight, &mut hud.hmi);
        draw_top_left_bar(ctx, rect, flight, hud, live_settings, opacity);
        draw_rolling_altimeter(ctx, rect, scenario, flight, hud, opacity);
        draw_top_right_tools(ctx, rect, hud, opacity);
        crate::hmi_panels::draw_master_alert_bar_and_drawer(ctx, rect, flight, &mut hud.hmi, opacity);
        // Handle one-shot C&W alert jump-to-node focus requests before laying out floating windows
        if let Some((dom, node_id)) = hud.hmi.cross_probe.focus_request.take() {
            match dom {
                sim::schematics::SchematicDomain::Prop => {
                    hud.win_prop_cryo = true;
                    hud.col_prop_cryo = false;
                    hud.hmi.prop_vp.auto_fitted = false;
                }
                sim::schematics::SchematicDomain::Elec => {
                    hud.win_eps_power = true;
                    hud.col_eps_power = false;
                    hud.hmi.elec_vp.auto_fitted = false;
                }
                sim::schematics::SchematicDomain::Bus => {
                    hud.win_avionics_schematic = true;
                    hud.col_avionics_schematic = false;
                    hud.hmi.bus_vp.auto_fitted = false;
                }
                sim::schematics::SchematicDomain::Comm => {
                    hud.win_comms_sys = true;
                    hud.col_comms_sys = false;
                    hud.hmi.comm_vp.auto_fitted = false;
                }
            }
            if let (Some(pkg), Some(sys)) = (flight.craft_package.as_ref(), flight.sim.vehicle_systems()) {
                hud.hmi.schematics_cache.ensure_loaded(pkg, sys);
                if let (Some(sch), Some(binds)) = (
                    hud.hmi.schematics_cache.schematics.as_ref(),
                    hud.hmi.schematics_cache.bindings(dom),
                ) {
                    let diag = sch.diagram(dom);
                    if let Some(idx) = diag.find_node_idx(&node_id) {
                        let hw_tgt = binds.nodes.get(idx).and_then(|b| b.hw_target);
                        hud.hmi.cross_probe.select_node(diag, idx, hw_tgt);
                    }
                }
            }
        }
        // Mirror clicked hardpoint-linked schematic node into Component Inspector once
        if let Some(hp_id) = hud.hmi.cross_probe.selected_hardpoint_id.take() {
            hud.selected_component_id = Some(hp_id);
        }
        if hud.map_view.active {
            crate::map_view::draw_map_controls_bar(
                ctx,
                rect,
                &mut hud.map_view,
                live_telem.pos_mci,
                live_telem.vel_mci,
                live_telem.t_s,
                live_jd_utc,
                opacity,
            );
            let usable_prop = flight
                .sim
                .vehicle_systems()
                .map(|s| s.propulsion.lox.liquid_kg + s.propulsion.lch4.liquid_kg)
                .unwrap_or(150.0);
            if crate::map_view::draw_maneuver_node_editor_ex(
                ctx,
                rect,
                &mut hud.map_view,
                live_telem.t_s,
                usable_prop,
                opacity,
            ) {
                flight.control.rcah_enabled = true;
                flight.control.rcah_mode = RcahHoldMode::Target;
            }
        }
        if !hud.cockpit.active {
            draw_navball_cluster(ctx, rect, flight, hud, opacity);
            draw_control_input_bars(ctx, rect, flight, opacity);
        }
        draw_floating_windows(
            ctx,
            rect,
            vehicle,
            scenario,
            flight,
            hud,
            live_settings,
            opacity,
            &mut action,
        );
        if !hud.map_view.active {
            let mut av_pos = saved_win_pos(
                live_settings,
                "avionics_schematic",
                Pos2::new((rect.center().x - 384.0).max(rect.left() + 368.0), rect.top() + 294.0),
                [768.0, 460.0],
                rect,
            );
            if hud.hmi.cw_drawer_open {
                let min_y = if hud.hmi.cw_drawer_bottom_y > rect.top() + 120.0 {
                    hud.hmi.cw_drawer_bottom_y + 6.0
                } else {
                    rect.top() + 294.0
                };
                av_pos.y = av_pos.y.max(min_y);
            }
            let av_rect = crate::avionics_schematic::draw_avionics_schematic_window(
                ctx,
                rect,
                flight,
                &mut hud.win_avionics_schematic,
                &mut hud.col_avionics_schematic,
                av_pos,
                &mut hud.avionics_schematic,
                &mut hud.hmi,
                live_telem.t_s,
                hud.replay.active,
                opacity,
            );
            let mut av_dirty = false;
            persist_win(
                live_settings,
                "avionics_schematic",
                hud.win_avionics_schematic,
                hud.col_avionics_schematic,
                av_rect,
                [768.0, 460.0],
                rect,
                &mut av_dirty,
            );
            if av_dirty {
                let _ = live_settings.save_to_disk();
            }
            crate::avionics_schematic::draw_hardware_pin_inspector(
                ctx,
                rect,
                flight,
                &mut hud.avionics_schematic,
                opacity,
            );
            crate::inspector::draw_component_inspector(
                ctx,
                rect,
                flight,
                &mut hud.selected_component_id,
                &mut hud.inspector_pinned,
                &mut hud.inspector_pos,
                &mut hud.inspector_fault_open,
                &mut hud.inspector_show_fov_cone,
                opacity,
            );
        }
    }

    // Phase 12: Replay Bar & T-10 s Incident Forensics strip (when active).
    if hud.replay.active {
        let dt_real = ctx.input(|i| i.unstable_dt.clamp(1.0 / 240.0, 0.1)) as f64;
        hud.replay.tick(dt_real);
        crate::replay_ui::show_replay_bar(ctx, rect, &mut hud.replay, opacity);
    }

    // Post-crash matte zTheme VEHICLE DESTROYED overlay (when pause modal is closed).
    if !hud.pause_modal_open && flight.sim.phase == sim::pdi_sim::PdiPhase::Crashed {
        draw_vehicle_destroyed_modal(ctx, rect, flight, hud, opacity, &mut action);
    }

    if hud.pause_modal_open {
        draw_pause_modal(ctx, rect, flight, hud, live_settings, &mut action);
    }

    action
}

/// Pure, unit-testable key handler for Phase 7 debug overlays (`F6`/`F7`/`F8`) and
/// on-rails (`,` / `.`) vs explicit Physics Warp (`Alt+,` / `Alt+.`, max `4x`).
/// Note: `F5` is intentionally absent so it never triggers Revert Flight.
#[allow(clippy::too_many_arguments)]
pub fn apply_debug_and_warp_keys(
    hud: &mut HudState,
    manual_warp: &mut f64,
    physics_warp: &mut u8,
    warp_tiers: &[f64],
    f6_pressed: bool,
    f7_pressed: bool,
    f8_pressed: bool,
    slash_pressed: bool,
    comma_pressed: bool,
    period_pressed: bool,
    alt_held: bool,
) {
    if f6_pressed {
        hud.show_force_torque_vectors = !hud.show_force_torque_vectors;
    }
    if f7_pressed {
        hud.show_thermal_overlay = !hud.show_thermal_overlay;
    }
    if f8_pressed {
        hud.show_hardpoint_gizmos = !hud.show_hardpoint_gizmos;
    }
    if slash_pressed {
        *manual_warp = 1.0;
        *physics_warp = 1;
    }
    if comma_pressed {
        if alt_held {
            *manual_warp = 1.0;
            *physics_warp = match *physics_warp {
                4 => 3,
                3 => 2,
                _ => 1,
            };
        } else {
            *physics_warp = 1;
            let mut next = 1.0;
            for &w in warp_tiers.iter().rev() {
                if w < *manual_warp - 0.01 {
                    next = w;
                    break;
                }
            }
            *manual_warp = next;
        }
    }
    if period_pressed {
        if alt_held {
            *manual_warp = 1.0;
            *physics_warp = match *physics_warp {
                0 | 1 => 2,
                2 => 3,
                _ => 4,
            };
        } else {
            *physics_warp = 1;
            let mut next = *warp_tiers.last().unwrap_or(&1.0);
            for &w in warp_tiers {
                if w > *manual_warp + 0.01 {
                    next = w;
                    break;
                }
            }
            *manual_warp = next;
        }
    }
}

/// Crisp matte zTheme post-crash modal anchored cleanly above bottom-center (never obscures debris field).
fn draw_vehicle_destroyed_modal(
    ctx: &egui::Context,
    screen: Rect,
    flight: &LiveFlightSession,
    hud: &mut HudState,
    opacity: f32,
    action: &mut HudAction,
) {
    let w = 316.0_f32;
    let pos = Pos2::new((screen.center().x - w * 0.5).max(screen.left() + 12.0), screen.top() + 128.0);
    egui::Area::new(egui::Id::new("hud_vehicle_destroyed_modal"))
        .fixed_pos(pos)
        .order(egui::Order::Foreground)
        .interactable(true)
        .show(ctx, |ui| {
            Frame::new()
                .fill(ztheme_body(opacity.max(0.92)))
                .stroke(Stroke::new(1.5_f32, ACCENT_ERR))
                .corner_radius(CornerRadius::same(1))
                .inner_margin(Margin::symmetric(12, 9))
                .show(ui, |ui| {
                    ui.set_min_width(w - 24.0);
                    ui.set_max_width(w - 24.0);
                    ui.spacing_mut().item_spacing.y = 3.0;
                    ui.horizontal(|ui| {
                        ui.label(
                            egui::RichText::new("VEHICLE DESTROYED")
                                .font(FontId::monospace(14.5))
                                .color(Color32::from_rgb(255, 118, 108)),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.label(
                                egui::RichText::new("LOSS OF VEHICLE")
                                    .font(FontId::monospace(9.5))
                                    .color(Color32::from_rgb(225, 228, 232)),
                            );
                        });
                    });
                    ui.separator();
                    if let Some(ref field) = flight.sim.crash_field {
                        let sum = &field.summary;
                        let settled_n = field.fragments.iter().filter(|f| f.settled).count();
                        let bright_lbl = Color32::from_rgb(225, 228, 232);
                        let bright_row = |ui: &mut Ui, k: &str, v: &str, vcol: Color32| {
                            ui.horizontal(|ui| {
                                ui.label(egui::RichText::new(k).font(FontId::monospace(10.0)).color(bright_lbl));
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    ui.label(egui::RichText::new(v).font(FontId::monospace(10.5)).color(vcol));
                                });
                            });
                        };
                        bright_row(
                            ui,
                            "Impact Vn / Vt",
                            &format!("{:.1} / {:.1} m/s", sum.impact_vn_mps, sum.impact_vt_mps),
                            Color32::from_rgb(255, 134, 124),
                        );
                        bright_row(
                            ui,
                            "Peak Decel",
                            &format!("{:.1} G", sum.peak_g),
                            Color32::from_rgb(248, 198, 92),
                        );
                        let breached = if sum.breached_tanks.is_empty() {
                            "NONE".to_owned()
                        } else {
                            sum.breached_tanks.join(", ")
                        };
                        bright_row(ui, "Breached Tanks", &breached, Color32::from_rgb(248, 198, 92));
                        bright_row(
                            ui,
                            "Debris Field",
                            &format!("{} frags ({settled_n} settled)", field.fragments.len()),
                            Color32::from_rgb(174, 218, 248),
                        );
                        bright_row(
                            ui,
                            "Deflagration",
                            if sum.deflagration_yield > 0.05 {
                                "LOX/LCH4 VACUUM FLASH"
                            } else {
                                "KINETIC EJECTA"
                            },
                            Color32::from_rgb(225, 228, 232),
                        );
                    }
                    ui.add_space(5.0);
                    ui.horizontal(|ui| {
                        if ztheme_btn(ui, "Revert Flight", true, 138.0, 22.0, opacity).clicked() {
                            *action = HudAction::Restart;
                        }
                        if ztheme_btn(ui, "Mission Config", false, 138.0, 22.0, opacity).clicked() {
                            *action = HudAction::ReturnToSiteSelect;
                        }
                    });
                    ui.add_space(3.0);
                    if ztheme_btn(ui, "Incident Forensics (T-10s)", false, 282.0, 22.0, opacity).clicked() {
                        let cid = flight
                            .craft_package
                            .as_ref()
                            .map(|p| p.manifest.id.as_str())
                            .unwrap_or("nova_c");
                        hud.replay.jump_to_incident_forensics(cid);
                    }
                });
        });
}

// ============================================================================
// 1. TOP-LEFT: MISSION CLOCK (MET / FULL UTC), COMMS & REGIME-GATED TIME WARP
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
/// Supports both 5-token (`YYYY-MM-DD HH:MM UTC`) and 6-token (`YYYY-MM-DDTHH:MM:SSZ`) strings.
pub fn format_full_utc(epoch_utc: &str, t_s: f64) -> String {
    if let Some(ep) = sim::ephemeris::SimEpoch::parse_utc_iso(epoch_utc) {
        return sim::ephemeris::format_jd_utc(ep.jd_utc(t_s));
    }
    let nums: Vec<u64> = epoch_utc
        .split(|c: char| !c.is_ascii_digit())
        .filter(|s| !s.is_empty())
        .filter_map(|s| s.parse::<u64>().ok())
        .collect();
    let (mut y, mut mo, mut d, h0, m0, s0) = if nums.len() >= 6 {
        (nums[0], nums[1].clamp(1, 12), nums[2].clamp(1, 31), nums[3] % 24, nums[4] % 60, nums[5] % 60)
    } else if nums.len() >= 5 {
        (nums[0], nums[1].clamp(1, 12), nums[2].clamp(1, 31), nums[3] % 24, nums[4] % 60, 0)
    } else {
        (2026, 3, 14, 4, 12, 0)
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
    flight: &mut LiveFlightSession,
    hud: &mut HudState,
    live_settings: &mut LiveSimSettings,
    opacity: f32,
) {
    let telem = flight.current_telem();
    let pad = 10.0_f32;
    let pos = Pos2::new(screen.left() + pad, screen.top() + 8.0);

    egui::Area::new(egui::Id::new("hud_top_left_bar"))
        .fixed_pos(pos)
        .interactable(true)
        .show(ctx, |ui| {
            Frame::new()
                .fill(ztheme_body(opacity))
                .stroke(Stroke::new(1.0_f32, ztheme_border()))
                .corner_radius(CornerRadius::same(1))
                .inner_margin(Margin::symmetric(8, 4))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 5.0;

                        let mode_lbl = if hud.show_utc { "UTC" } else { "MET" };
                        if ztheme_btn(ui, mode_lbl, hud.show_utc, 32.0, 19.0, opacity)
                            .on_hover_text("Toggle MET / Live Simulation UTC")
                            .clicked()
                        {
                            hud.show_utc = !hud.show_utc;
                        }

                        // Live UTC comes directly from sim's active Julian Date epoch.
                        let clock_str = if hud.show_utc {
                            sim::ephemeris::format_jd_utc(flight.sim.current_jd_utc())
                        } else {
                            format_met(telem.t_s)
                        };
                        ui.label(
                            egui::RichText::new(clock_str)
                                .font(FontId::monospace(11.0))
                                .color(if hud.show_utc { TEXT_HI } else { ACCENT_WARN }),
                        );

                        let (sep_r, _) = ui.allocate_exact_size(Vec2::new(1.0, 15.0), Sense::hover());
                        ui.painter().line_segment(
                            [Pos2::new(sep_r.center().x, sep_r.top()), Pos2::new(sep_r.center().x, sep_r.bottom())],
                            Stroke::new(1.0_f32, ztheme_border()),
                        );

                        let mut comms = flight.control.comms;
                        if let Some(s) = flight.sim.vehicle_systems() {
                            comms.occulted = s.comms.earth_occulted;
                            comms.link_state = s.comms.link_state;
                            comms.link_margin_db = s.comms.dsn.link_margin_db as f32;
                            comms.bitrate_kbps = s.comms.downlink_kbps as f32;
                            comms.signal_bars = s.comms.signal_bars;
                        }
                        let (comms_occulted, comms_link_state, comms_margin_db) = flight
                            .sim
                            .vehicle_systems()
                            .map(|s| (s.comms.earth_occulted, s.comms.link_state, s.comms.dsn.link_margin_db))
                            .unwrap_or((
                                flight.control.comms.occulted,
                                flight.control.comms.link_state,
                                flight.control.comms.link_margin_db as f64,
                            ));
                        let connected = !comms_occulted
                            && matches!(
                                comms_link_state,
                                sim::systems::LinkState::HgaLock | sim::systems::LinkState::OmniLock
                            );
                        let margin_bars = sim::systems::dsn::signal_bars_from_margin(
                            comms_margin_db,
                            connected,
                        );
                        let bar_col = if !connected || margin_bars == 0 {
                            if comms_occulted { ACCENT_ERR } else { TEXT_DIM }
                        } else if margin_bars == 1 {
                            ACCENT_ERR
                        } else if margin_bars == 2 {
                            ACCENT_WARN
                        } else {
                            ACCENT_OK
                        };
                        let link_lbl = match comms_link_state {
                            sim::systems::LinkState::HgaLock => "HGA",
                            sim::systems::LinkState::OmniLock => "OMNI",
                            sim::systems::LinkState::Occulted => "OCC",
                            sim::systems::LinkState::NoPower => "OFF",
                            sim::systems::LinkState::Standby => "STBY",
                            sim::systems::LinkState::PlasmaBlackout => "BLK",
                        };
                        let station_short = flight
                            .sim
                            .vehicle_systems()
                            .map(|s| {
                                if s.comms.dsn.any_station_visible && !s.comms.dsn.active_station_id.is_empty() {
                                    s.comms.dsn.active_station_id.clone()
                                } else {
                                    link_lbl.to_owned()
                                }
                            })
                            .unwrap_or_else(|| link_lbl.to_owned());
                        let (sig_r, sig_resp) =
                            ui.allocate_exact_size(Vec2::new(66.0, 17.0), Sense::click());
                        let p = ui.painter();
                        if hud.dsn_popup_open || sig_resp.hovered() {
                            p.rect(
                                sig_r.expand2(Vec2::new(2.0, 1.0)),
                                CornerRadius::same(1),
                                Color32::from_rgba_unmultiplied(0x2E, 0x35, 0x3A, 200),
                                Stroke::new(0.8_f32, if hud.dsn_popup_open { ACCENT_ICE } else { ztheme_border() }),
                                StrokeKind::Inside,
                            );
                        }
                        for b in 0..4u8 {
                            let bh = 3.0 + (b as f32) * 2.8;
                            let bx = sig_r.left() + 1.0 + (b as f32) * 4.5;
                            let br = Rect::from_min_size(
                                Pos2::new(bx, sig_r.bottom() - bh - 1.5),
                                Vec2::new(3.0, bh),
                            );
                            let col = if b < margin_bars { bar_col } else { TEXT_DIM };
                            p.rect_filled(br, CornerRadius::ZERO, col);
                        }
                        p.text(
                            Pos2::new(sig_r.left() + 21.0, sig_r.center().y),
                            Align2::LEFT_CENTER,
                            &station_short,
                            FontId::monospace(9.0),
                            bar_col,
                        );
                        let link_tip = format!(
                            "{station_short} ({link_lbl}) · Margin {:+.1} dB · SNR {:+.1} dB · {:.0} kbps · RTT {:.2} s · Click for DSN details",
                            comms.link_margin_db,
                            comms.snr_db,
                            comms.bitrate_kbps,
                            comms.rtt_s,
                        );
                        if sig_resp.on_hover_text(&link_tip).clicked() {
                            hud.dsn_popup_open = !hud.dsn_popup_open;
                        }

                        {
                            let (warn_n, caut_n, _, _) = hud.hmi.alerts.active_counts();
                            if caut_n > 0 || warn_n > 0 {
                                let (chip_lbl, chip_col) = if warn_n > 0 {
                                    (format!("WARN {warn_n}"), ACCENT_ERR)
                                } else {
                                    (format!("CAUT {caut_n}"), ACCENT_WARN)
                                };
                                let btn = ui.add(
                                    egui::Button::new(
                                        egui::RichText::new(chip_lbl)
                                            .font(FontId::monospace(8.5))
                                            .color(chip_col),
                                    )
                                    .fill(ztheme_recessed(opacity))
                                    .stroke(Stroke::new(0.8_f32, chip_col))
                                    .corner_radius(CornerRadius::same(1))
                                    .min_size(Vec2::new(44.0, 17.0)),
                                );
                                if btn
                                    .on_hover_text("Click to open C&W Alerts drawer")
                                    .clicked()
                                {
                                    hud.hmi.cw_drawer_open = true;
                                    hud.hmi.cw_tab = crate::hmi_panels::CwDrawerTab::Alerts;
                                }
                            }
                        }

                        let (sep2, _) = ui.allocate_exact_size(Vec2::new(1.0, 15.0), Sense::hover());
                        ui.painter().line_segment(
                            [Pos2::new(sep2.center().x, sep2.top()), Pos2::new(sep2.center().x, sep2.bottom())],
                            Stroke::new(1.0_f32, ztheme_border()),
                        );

                        // Regime-gated Time Warp bar: ||, <, active/max or PHYS Nx readout, >, 1x (/)
                        if ztheme_btn(ui, if flight.paused { ">" } else { "||" }, flight.paused, 22.0, 19.0, opacity)
                            .on_hover_text("Pause / Resume (Space / P)")
                            .clicked()
                        {
                            flight.paused = !flight.paused;
                        }
                        if ztheme_btn(ui, "<", false, 18.0, 19.0, opacity)
                            .on_hover_text("Decrease Time Warp (,) · Alt+, Physics Warp")
                            .clicked()
                        {
                            flight.decrease_warp();
                        }
                        let max_w = flight.max_warp_for_state();
                        let (warp_lbl, warp_col) = if flight.paused {
                            ("PAUSED".to_owned(), ACCENT_WARN)
                        } else if flight.is_physics_warp() {
                            (format!("PHYS {}x", flight.physics_warp), ACCENT_WARN)
                        } else {
                            (
                                format!("{:.0}x/{max_w:.0}x", flight.active_warp.max(1.0)),
                                if flight.active_warp > 4.0 { ACCENT_ICE } else { TEXT_HI },
                            )
                        };
                        ui.label(
                            egui::RichText::new(warp_lbl)
                                .font(FontId::monospace(10.5))
                                .color(warp_col),
                        );
                        if ztheme_btn(ui, ">", false, 18.0, 19.0, opacity)
                            .on_hover_text("Increase Time Warp (.) · Alt+. Physics Warp (2x-4x)")
                            .clicked()
                        {
                            flight.increase_warp();
                        }
                        if ztheme_btn(ui, "1x", flight.active_warp <= 1.01 && !flight.paused, 24.0, 19.0, opacity)
                            .on_hover_text("Stop Time Warp (/)")
                            .clicked()
                        {
                            flight.stop_warp();
                        }
                    });
                });
        });

    // Clickable Telemetry & Ground Link Popup anchored below top-left DSN icon.
    if hud.dsn_popup_open {
        let pop_w = 248.0_f32;
        let pop_pos = Pos2::new(screen.left() + pad, screen.top() + 38.0);
        egui::Area::new(egui::Id::new("hud_dsn_telemetry_popup"))
            .fixed_pos(pop_pos)
            .order(egui::Order::Foreground)
            .interactable(true)
            .show(ctx, |ui| {
                Frame::new()
                    .fill(ztheme_body(opacity.max(0.92)))
                    .stroke(Stroke::new(1.0_f32, ztheme_border_hi()))
                    .corner_radius(CornerRadius::same(1))
                    .inner_margin(Margin::symmetric(8, 6))
                    .show(ui, |ui| {
                        ui.set_min_width(pop_w - 16.0);
                        ui.set_max_width(pop_w - 16.0);
                        ui.spacing_mut().item_spacing.y = 2.0;
                        ui.horizontal(|ui| {
                            ui.label(
                                egui::RichText::new("TELEMETRY & DSN GROUND LINK")
                                    .font(FontId::monospace(9.5))
                                    .color(ACCENT_ICE),
                            );
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                if ztheme_btn(ui, "×", false, 16.0, 15.0, opacity).clicked() {
                                    hud.dsn_popup_open = false;
                                }
                            });
                        });
                        ui.separator();
                        if let Some(sys) = flight.sim.vehicle_systems() {
                            let dsn = &sys.comms.dsn;
                            let link_live = dsn.any_station_visible
                                && !sys.comms.earth_occulted
                                && sys.comms.signal_bars > 0;
                            let sta_str = if link_live && !dsn.active_station_id.is_empty() {
                                format!("{} ({})", dsn.active_station_id, dsn.active_complex)
                            } else if sys.comms.earth_occulted {
                                "LUNAR OCCULTED".to_owned()
                            } else {
                                "NO STATION VISIBLE".to_owned()
                            };
                            kv_row(
                                ui,
                                "Active Station",
                                &sta_str,
                                if link_live { ACCENT_OK } else { ACCENT_ERR },
                            );
                            kv_row(
                                ui,
                                "Dish / Band",
                                &if link_live {
                                    format!("{:.0} m · {}", dsn.dish_diameter_m, dsn.band.label())
                                } else {
                                    "--".to_owned()
                                },
                                if link_live { TEXT_HI } else { TEXT_DIM },
                            );
                            kv_row(
                                ui,
                                "Elev / Range",
                                &if link_live {
                                    format!("{:.1}° · {:.0} km", dsn.elevation_deg, dsn.slant_range_m * 1e-3)
                                } else {
                                    format!("-- · {:.0} km", dsn.slant_range_m * 1e-3)
                                },
                                if link_live { TEXT_HI } else { TEXT_DIM },
                            );
                            kv_row(
                                ui,
                                "SNR / Margin",
                                &if link_live {
                                    format!("{:+.1} / {:+.1} dB", dsn.snr_db, dsn.link_margin_db)
                                } else if sys.comms.earth_occulted {
                                    "-- / OCCULTED".to_owned()
                                } else {
                                    "-- / LOS".to_owned()
                                },
                                if !link_live {
                                    ACCENT_ERR
                                } else if dsn.link_margin_db >= 6.0 {
                                    ACCENT_OK
                                } else if dsn.link_margin_db > 0.0 {
                                    ACCENT_WARN
                                } else {
                                    ACCENT_ERR
                                },
                            );
                            kv_row(
                                ui,
                                "Up / Downlink",
                                &if link_live {
                                    format!("{:.1} / {:.0} kbps", dsn.uplink_kbps, dsn.downlink_kbps)
                                } else {
                                    "0.0 / 0.0 kbps".to_owned()
                                },
                                if link_live { ACCENT_ICE } else { ACCENT_ERR },
                            );
                            kv_row(
                                ui,
                                "RTT / SSR",
                                &format!("{:.2} s · {:.0}/{:.0} MB", dsn.rtt_s, sys.ssr.used_mb(), sys.ssr.capacity_mb),
                                TEXT_MID,
                            );
                            let hga_st = if sys.comms.earth_occulted {
                                "MOON OCCULTED"
                            } else if sys.comms.hga_body_masked {
                                "HGA BODY MASK -> OMNI"
                            } else if sys.comms.hga_gimbal_limited {
                                "HGA GIMB LIM -> OMNI"
                            } else if sys.comms.hga_gimbal_jammed {
                                "HGA JAMMED -> OMNI"
                            } else {
                                "HGA LOCKED"
                            };
                            kv_row(
                                ui,
                                "Craft Antenna",
                                hga_st,
                                if hga_st == "HGA LOCKED" { ACCENT_OK } else { ACCENT_WARN },
                            );
                            // Phase 10: Live Light-Time Command Queue & Voice Loop controls
                            ui.separator();
                            let t_now = flight.current_telem().t_s;
                            let cq = &sys.comms.cmd_queue;
                            let (cq_lbl, cq_col) = if cq.direct_local_override {
                                ("DIRECT LOCAL (0.00s)".to_owned(), ACCENT_OK)
                            } else if let Some(first) = cq.in_flight.first() {
                                let rem = (first.deliver_at_s - t_now).max(0.0);
                                (format!("IN FLIGHT T-{rem:.2}s ({})", cq.in_flight.len()), ACCENT_WARN)
                            } else if sys.comms.earth_occulted {
                                ("BLOCKED — OCCULTED".to_owned(), ACCENT_ERR)
                            } else {
                                (format!("QUEUED 0 · {} deliv", cq.delivered_count), ACCENT_ICE)
                            };
                            kv_row(ui, "Cmd Queue", &cq_lbl, cq_col);
                            if !dsn.upcoming_handovers.is_empty() {
                                ui.separator();
                                ui.label(
                                    egui::RichText::new("UPCOMING HANDOVERS")
                                        .font(FontId::monospace(8.5))
                                        .color(TEXT_DIM),
                                );
                                for ev in dsn.upcoming_handovers.iter().take(3) {
                                    let kind = if ev.is_aos { "AOS" } else { "LOS" };
                                    kv_row(
                                        ui,
                                        &format!("{kind} {}", ev.station_id),
                                        &format!("{}  +{}", ev.complex, fmt_hms_short(ev.dt_from_now_s)),
                                        if ev.is_aos { ACCENT_OK } else { TEXT_MID },
                                    );
                                }
                            }
                        } else {
                            kv_row(ui, "Status", "SYSTEMS DISABLED", TEXT_DIM);
                        }
                        ui.add_space(3.0);
                        let direct_on = flight
                            .sim
                            .vehicle_systems()
                            .is_some_and(|s| s.comms.cmd_queue.direct_local_override);
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 4.0;
                            let half_w = (pop_w - 20.0) * 0.5;
                            if ztheme_btn(
                                ui,
                                if direct_on { "Direct Local ACTV" } else { "Direct Local STBY" },
                                direct_on,
                                half_w,
                                17.0,
                                opacity,
                            )
                            .clicked()
                            {
                                if let Some(sys_m) = flight.sim.vehicle_systems_mut() {
                                    sys_m.comms.cmd_queue.direct_local_override = !direct_on;
                                }
                            }
                            let voice_on = !live_settings.audio_voice_muted;
                            if ztheme_btn(
                                ui,
                                if voice_on { "Voice: LIVE" } else { "Voice: MUTED" },
                                voice_on,
                                half_w,
                                17.0,
                                opacity,
                            )
                            .clicked()
                            {
                                live_settings.audio_voice_muted = voice_on;
                            }
                        });
                        ui.add_space(2.0);
                        if ztheme_btn(ui, "Open Comms & Systems", false, pop_w - 16.0, 18.0, opacity)
                            .clicked()
                        {
                            hud.win_comms_sys = true;
                            hud.col_comms_sys = false;
                            hud.dsn_popup_open = false;
                        }
                    });
            });
    }
}

// ============================================================================
// 2. TOP-CENTER: MECHANICAL ROLLING-DRUM ALTIMETER + APOAPSIS/PERIAPSIS CALLOUTS
// ============================================================================

struct OrbitalStats {
    apoapsis_m: f64,
    periapsis_m: f64,
    time_to_ap_s: f64,
    time_to_pe_s: f64,
    #[allow(dead_code)]
    ecc: f64,
    #[allow(dead_code)]
    inc_deg: f64,
}

fn compute_orbital_stats(pos_mci: [f64; 3], vel_mci: [f64; 3]) -> OrbitalStats {
    let mu = sim::constants::MOON_MU_M3_S2;
    let r_moon = sim::constants::MOON_RADIUS_M;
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
    let energy = 0.5 * v2 - mu / r;
    let e_vec = (v_v.cross(h_v) / mu) - (r_v / r);
    let ecc = e_vec.length().clamp(0.0, 0.9999);
    let (r_ap, r_pe, t_ap, t_pe) = if energy < -1.0 {
        let a = -mu / (2.0 * energy);
        let rp = a * (1.0 - ecc);
        let ra = a * (1.0 + ecc);
        let period = std::f64::consts::TAU * (a.powi(3) / mu).max(1.0).sqrt();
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
        apoapsis_m: r_ap - r_moon,
        periapsis_m: r_pe - r_moon,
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

/// Unified altitude formatting: `>= 10 km` always prints `XX.XX km`; below `10 km` prints `XXXX.X m`.
pub fn fmt_alt_m(m: f64) -> String {
    if m.abs() >= 10_000.0 {
        format!("{:.2} km", m / 1000.0)
    } else {
        format!("{:.1} m", m)
    }
}

/// Cleanly elide long labels with a single ellipsis so site names never clip mid-word or mid-paren.
pub fn elide_text(s: &str, max_chars: usize) -> String {
    let count = s.chars().count();
    if count <= max_chars || max_chars < 2 {
        return s.to_owned();
    }
    let mut prefix: String = s.chars().take(max_chars - 1).collect();
    if let Some(paren_idx) = prefix.rfind('(') {
        if !prefix[paren_idx..].contains(')') && paren_idx >= 4 {
            prefix.truncate(paren_idx);
        }
    }
    let trimmed = prefix.trim_end_matches(|c: char| c.is_whitespace() || c == '(' || c == ',' || c == '-');
    format!("{trimmed}…")
}

/// Format rolling altimeter drum state:
/// - `KM` mode (`alt_m >= 100_000 m`): 6 full-size integer km drums (`001374 KM`), ZERO trailing sub-drum.
/// - `M` mode (`alt_m < 100_000 m`): 6 full-size integer meter drums + 1 tenths sub-drum (`001348 [7] M`).
pub fn format_altimeter_drum(alt_m: f64) -> (String, Option<u32>, &'static str) {
    let clamped_m = alt_m.max(0.0);
    if clamped_m >= 100_000.0 {
        let km_int = ((clamped_m / 1000.0) + 1e-9).floor().min(999_999.0) as u64;
        (format!("{km_int:06}"), None, "KM")
    } else {
        let m_int = (clamped_m + 1e-9).floor().min(999_999.0) as u64;
        let tenths = (((clamped_m - m_int as f64).max(0.0) * 10.0 + 1e-6).floor() as u32).min(9);
        (format!("{m_int:06}"), Some(tenths), "M")
    }
}

/// Pure Delta-V calculation using real `sim::constants::DRY_MASS_KG` (940 kg) and TVC gimbal cosine loss.
#[derive(Debug, Clone, Copy)]
pub struct DeltaVReadout {
    pub dry_kg: f64,
    pub wet_kg: f64,
    pub ideal_dv_mps: f64,
    pub cosine_factor: f64,
    pub effective_dv_mps: f64,
    pub mdot_full_kg_s: f64,
    pub mdot_live_kg_s: f64,
    pub burn_time_full_s: f64,
    pub burn_time_live_s: Option<f64>,
    pub twr_lunar: f64,
}

pub fn compute_deltav_stats(
    prop_kg: f64,
    throttle: f64,
    tvc_pitch_rad: f64,
    tvc_yaw_rad: f64,
) -> DeltaVReadout {
    let dry_kg = sim::constants::DRY_MASS_KG;
    let prop = prop_kg.max(0.0);
    let wet_kg = dry_kg + prop;
    let isp_s = sim::constants::VR900_ISP_S;
    let g0 = sim::constants::G0_M_S2;
    let thrust_max = sim::constants::VR900_MAX_THRUST_N;
    let ideal_dv_mps = isp_s * g0 * (wet_kg / dry_kg).max(1.0).ln();
    let gimbal_rad = tvc_pitch_rad.hypot(tvc_yaw_rad).min(std::f64::consts::FRAC_PI_4);
    let cosine_factor = gimbal_rad.cos();
    let effective_dv_mps = ideal_dv_mps * cosine_factor;
    let mdot_full_kg_s = thrust_max / (isp_s * g0);
    let thr = throttle.clamp(0.0, 1.0);
    let mdot_live_kg_s = mdot_full_kg_s * thr;
    let burn_time_full_s = prop / mdot_full_kg_s.max(1e-6);
    let burn_time_live_s = if thr > 0.01 {
        Some(prop / mdot_live_kg_s.max(1e-6))
    } else {
        None
    };
    let twr_lunar = thrust_max / (wet_kg * 1.6242);
    DeltaVReadout {
        dry_kg,
        wet_kg,
        ideal_dv_mps,
        cosine_factor,
        effective_dv_mps,
        mdot_full_kg_s,
        mdot_live_kg_s,
        burn_time_full_s,
        burn_time_live_s,
        twr_lunar,
    }
}

fn draw_rolling_altimeter(
    ctx: &egui::Context,
    screen: Rect,
    _scenario: &ScenarioManifest,
    flight: &mut LiveFlightSession,
    hud: &mut HudState,
    opacity: f32,
) {
    let telem = flight.current_telem();
    let alt_m = match hud.alt_mode {
        AltMode::Hat => telem.hat_m,
        AltMode::Agl => telem.alt_agl_m,
        AltMode::Asl => (DVec3::from_array(telem.pos_mci).length() - sim::constants::MOON_RADIUS_M).max(0.0),
    };
    let (main_digits, sub_tenth, unit_str) = format_altimeter_drum(alt_m);
    let use_km = sub_tenth.is_none();

    let drum_h = 28.0_f32;
    let digit_w = 21.0_f32;
    let dot_w = 8.0_f32;
    let sub_w = 15.0_f32;
    let unit_w = 32.0_f32;
    let gap = 2.0_f32;
    let housing_w = 6.0 * digit_w
        + 5.0 * gap
        + if use_km { 0.0 } else { dot_w + sub_w + gap }
        + unit_w
        + 12.0;
    let total_w = housing_w + 16.0;
    let pos = Pos2::new(screen.center().x - total_w * 0.5, screen.top() + 8.0);

    egui::Area::new(egui::Id::new("hud_altimeter_drum"))
        .fixed_pos(pos)
        .interactable(true)
        .show(ctx, |ui| {
            Frame::new()
                .fill(ztheme_body(opacity))
                .stroke(Stroke::new(1.0_f32, ztheme_border()))
                .corner_radius(CornerRadius::same(1))
                .inner_margin(Margin::symmetric(7, 4))
                .show(ui, |ui| {
                    ui.vertical_centered(|ui| {
                        let (housing_rect, _) =
                            ui.allocate_exact_size(Vec2::new(housing_w, drum_h + 4.0), Sense::hover());
                        let p = ui.painter();

                        p.rect(
                            housing_rect,
                            CornerRadius::same(1),
                            ztheme_recessed(opacity),
                            Stroke::new(1.0_f32, ztheme_border()),
                            StrokeKind::Inside,
                        );

                        let v_base = if use_km {
                            (alt_m.max(0.0) / 1000.0).min(999_999.999)
                        } else {
                            alt_m.max(0.0).min(999_999.999)
                        };
                        let frac_low = (v_base.fract() as f32).clamp(0.0, 0.999);
                        let int_val = v_base.floor() as u64;

                        let mut x = housing_rect.left() + 4.0;
                        let y = housing_rect.top() + 2.0;

                        // All 6 integer digits in main full-size drum boxes (`001376 KM` or `001348 [7] M`).
                        for (idx, ch) in main_digits.chars().enumerate() {
                            let digit = ch.to_digit(10).unwrap_or(0);
                            let pow10 = 10u64.pow((5 - idx) as u32);
                            let roll_frac = if idx == 5 {
                                if use_km {
                                    // Hold digit crisply centered at full size until final 10% roll transition.
                                    if frac_low >= 0.90 {
                                        ((frac_low - 0.90) / 0.10).clamp(0.0, 1.0)
                                    } else {
                                        0.0
                                    }
                                } else if (v_base.fract() * 10.0) >= 9.0 {
                                    ((v_base.fract() * 10.0) - 9.0) as f32
                                } else {
                                    0.0
                                }
                            } else {
                                let lower = int_val % pow10;
                                if lower == pow10 - 1 && frac_low >= 0.90 {
                                    ((frac_low - 0.90) / 0.10).clamp(0.0, 1.0)
                                } else {
                                    0.0
                                }
                            };
                            let d_rect = Rect::from_min_size(Pos2::new(x, y), Vec2::new(digit_w, drum_h));
                            paint_cylindrical_drum(p, d_rect, digit, roll_frac, false);
                            x += digit_w + gap;
                        }

                        // Decimal point separator + distinct tenths sub-drum ONLY in M mode (`001200.0 M`)
                        if let Some(tenth_d) = sub_tenth {
                            p.circle_filled(Pos2::new(x + dot_w * 0.5 - 1.0, y + drum_h - 5.5), 2.1, TEXT_HI);
                            x += dot_w;
                            let tenth_frac = ((alt_m.max(0.0) * 10.0).fract() as f32).clamp(0.0, 0.999);
                            let sub_h = drum_h - 6.0;
                            let s_rect = Rect::from_min_size(Pos2::new(x, y + 4.0), Vec2::new(sub_w, sub_h));
                            paint_cylindrical_drum(p, s_rect, tenth_d, tenth_frac, true);
                            x += sub_w + gap;
                        }

                        let u_rect = Rect::from_min_size(Pos2::new(x + 2.0, y), Vec2::new(unit_w, drum_h));
                        paint_unit_drum(p, u_rect, unit_str);

                        ui.add_space(3.0);
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 8.0;
                            if ztheme_btn(ui, hud.alt_mode.label(), false, 36.0, 17.0, opacity)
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
                                    .font(FontId::monospace(10.0))
                                    .color(vs_col),
                            );
                        });
                    });
                });
        });

    // Flanking compact zTheme orbital & flight callouts left and right of the altimeter.
    let orb = compute_orbital_stats(telem.pos_mci, telem.vel_mci);
    let usable_prop_kg = flight
        .sim
        .vehicle_systems()
        .map(|s| s.propulsion.usable_main_prop_kg(s.config.preset))
        .unwrap_or(telem.main_prop_kg);
    let dv = compute_deltav_stats(
        usable_prop_kg,
        flight.effective_throttle() as f64,
        flight.tvc.pitch_rad as f64,
        flight.tvc.yaw_rad as f64,
    );
    let max_prop_kg = flight
        .sim
        .vehicle_systems()
        .map(|s| {
            let lox_f = s.propulsion.lox.fill_fraction();
            let ch4_f = s.propulsion.lch4.fill_fraction();
            let full_lox = if lox_f > 0.01 { s.propulsion.lox.liquid_kg / lox_f } else { s.propulsion.lox.liquid_kg };
            let full_ch4 = if ch4_f > 0.01 { s.propulsion.lch4.liquid_kg / ch4_f } else { s.propulsion.lch4.liquid_kg };
            let full_usable = (full_lox - s.propulsion.lox.residual_trapped_kg).max(0.0)
                + (full_ch4 - s.propulsion.lch4.residual_trapped_kg).max(0.0);
            full_usable.max(usable_prop_kg).max(sim::constants::MAIN_PROP_INITIAL_KG)
        })
        .unwrap_or_else(|| sim::constants::MAIN_PROP_INITIAL_KG.max(usable_prop_kg));
    let dv_tot = compute_deltav_stats(max_prop_kg, 0.0, 0.0, 0.0).ideal_dv_mps.max(dv.ideal_dv_mps);
    let left_col_w = 174.0_f32;
    let right_col_w = 236.0_f32;
    let left_x = (pos.x - left_col_w - 6.0).max(screen.left() + 8.0);
    let right_x = (pos.x + total_w + 6.0).min(screen.right() - right_col_w - 8.0);
    let callout_opacity = opacity.max(0.90);
    if !hud.cockpit.active && left_x > screen.left() + 260.0 {
        egui::Area::new(egui::Id::new("hud_alt_callout_left"))
            .fixed_pos(Pos2::new(left_x, screen.top() + 8.0))
            .interactable(false)
            .show(ctx, |ui| {
                Frame::new()
                    .fill(ztheme_body(callout_opacity))
                    .stroke(Stroke::new(1.0_f32, ztheme_border()))
                    .corner_radius(CornerRadius::same(1))
                    .inner_margin(Margin::symmetric(6, 4))
                    .show(ui, |ui| {
                        ui.set_width(left_col_w - 12.0);
                        ui.spacing_mut().item_spacing.y = 0.5;
                        kv_row(ui, "Apoapsis", &fmt_alt_m(orb.apoapsis_m), ACCENT_OK);
                        kv_row(ui, "Time to Ap", &fmt_hms_short(orb.time_to_ap_s), ACCENT_OK);
                        kv_row(ui, "Periapsis", &fmt_alt_m(orb.periapsis_m), ACCENT_OK);
                        kv_row(ui, "Time to Pe", &fmt_hms_short(orb.time_to_pe_s), ACCENT_OK);
                        ui.separator();
                        kv_row(ui, "Delta-V", &format!("{:.0} / {:.0} m/s", dv.ideal_dv_mps, dv_tot), ACCENT_ICE);
                    });
            });
    }
    if !hud.cockpit.active && right_x + right_col_w < screen.right() - 84.0 {
        egui::Area::new(egui::Id::new("hud_alt_callout_right"))
            .fixed_pos(Pos2::new(right_x, screen.top() + 8.0))
            .interactable(false)
            .show(ctx, |ui| {
                Frame::new()
                    .fill(ztheme_body(callout_opacity))
                    .stroke(Stroke::new(1.0_f32, ztheme_border()))
                    .corner_radius(CornerRadius::same(1))
                    .inner_margin(Margin::symmetric(6, 4))
                    .show(ui, |ui| {
                        ui.set_width(right_col_w - 12.0);
                        ui.spacing_mut().item_spacing.y = 0.5;
                        kv_row(ui, "Altitude (Terrain)", &fmt_alt_m(telem.hat_m), ACCENT_OK);
                        kv_row(ui, "Vertical Speed", &format!("{:+.2} m/s", telem.v_vert_mps), TEXT_HI);
                        kv_row(ui, "Horizontal Speed", &format!("{:.1} m/s", telem.v_horiz_mps), ACCENT_OK);
                        let region_info = sim::lunar_regions::overflown_region_from_mci(telem.pos_mci);
                        let region_short = elide_text(region_info.name, 22);
                        kv_row(ui, "Region", &region_short, TEXT_MID);
                        let sit_label = flight
                            .sim
                            .vehicle_systems()
                            .map(|s| s.flight_computer.current_situation.as_str())
                            .unwrap_or_else(|| telem.phase.as_str());
                        kv_row(ui, "Situation", &elide_text(sit_label, 18), ACCENT_ICE);
                    });
            });
    }
    if flight
        .sim
        .vehicle_systems()
        .is_some_and(|s| s.eps.bus_blackout)
    {
        egui::Area::new(egui::Id::new("hud_bus_blackout_chip"))
            .fixed_pos(Pos2::new(screen.center().x - 146.0, screen.top() + 56.0))
            .interactable(false)
            .show(ctx, |ui| {
                Frame::new()
                    .fill(ztheme_recessed(opacity.max(0.92)))
                    .stroke(Stroke::new(1.0_f32, ACCENT_ERR))
                    .corner_radius(CornerRadius::same(1))
                    .inner_margin(Margin::symmetric(8, 3))
                    .show(ui, |ui| {
                        ui.label(
                            egui::RichText::new("BUS BLACKOUT — SAFE MODE (AWAITING SOLAR)")
                                .font(FontId::monospace(9.0))
                                .color(ACCENT_ERR),
                        );
                    });
            });
    }
}

fn paint_cylindrical_drum(p: &egui::Painter, r: Rect, digit: u32, frac: f32, is_sub: bool) {
    let strips = 6usize;
    let sh = r.height() / strips as f32;
    for s in 0..strips {
        let t = (s as f32 + 0.5) / strips as f32;
        let curve = (t * std::f32::consts::PI).sin();
        let lum = if is_sub {
            (18.0 + curve * 22.0) as u8
        } else {
            (16.0 + curve * 26.0) as u8
        };
        let sr = Rect::from_min_size(
            Pos2::new(r.left(), r.top() + s as f32 * sh),
            Vec2::new(r.width(), sh + 0.5),
        );
        p.rect_filled(sr, CornerRadius::ZERO, Color32::from_rgb(lum, lum + 1, lum + 1));
    }
    p.rect_stroke(r, CornerRadius::same(1), Stroke::new(0.8_f32, ztheme_border()), StrokeKind::Inside);

    let cp = p.with_clip_rect(r);
    let cy = r.center().y;
    let step = r.height() * 0.88;
    let next_d = (digit + 1) % 10;
    let prev_d = (digit + 9) % 10;
    let main_sz = if is_sub { 12.0 } else { 15.5 };
    let dim_sz = if is_sub { 10.5 } else { 14.0 };
    let col = if is_sub { ACCENT_ICE } else { TEXT_HI };

    cp.text(
        Pos2::new(r.center().x, cy - step * (1.0 + frac)),
        Align2::CENTER_CENTER,
        format!("{prev_d}"),
        FontId::monospace(dim_sz),
        TEXT_DIM,
    );
    cp.text(
        Pos2::new(r.center().x, cy - step * frac),
        Align2::CENTER_CENTER,
        format!("{digit}"),
        FontId::monospace(main_sz),
        col,
    );
    if frac > 0.01 {
        cp.text(
            Pos2::new(r.center().x, cy + step * (1.0 - frac)),
            Align2::CENTER_CENTER,
            format!("{next_d}"),
            FontId::monospace(main_sz),
            col,
        );
    }
}

fn paint_unit_drum(p: &egui::Painter, r: Rect, unit_str: &str) {
    let strips = 6usize;
    let sh = r.height() / strips as f32;
    for s in 0..strips {
        let t = (s as f32 + 0.5) / strips as f32;
        let curve = (t * std::f32::consts::PI).sin();
        let lum = (38.0 + curve * 28.0) as u8;
        let sr = Rect::from_min_size(
            Pos2::new(r.left(), r.top() + s as f32 * sh),
            Vec2::new(r.width(), sh + 0.5),
        );
        p.rect_filled(sr, CornerRadius::ZERO, Color32::from_rgb(lum, lum + 2, lum + 3));
    }
    p.rect_stroke(r, CornerRadius::same(1), Stroke::new(1.0_f32, ztheme_border_hi()), StrokeKind::Inside);
    p.text(
        r.center(),
        Align2::CENTER_CENTER,
        unit_str,
        FontId::monospace(11.5),
        TEXT_HI,
    );
}

// ============================================================================
// 3. TOP-RIGHT: RIGHT-ANCHORED TOOLS DROPDOWN (ZERO DPI CLIPPING)
// ============================================================================

fn draw_top_right_tools(ctx: &egui::Context, screen: Rect, hud: &mut HudState, opacity: f32) {
    let btn_w = 78.0_f32;
    let pad = 10.0_f32;
    let pos = Pos2::new((screen.right() - btn_w - pad).max(screen.left() + pad), screen.top() + 8.0);

    egui::Area::new(egui::Id::new("hud_top_right_tools"))
        .fixed_pos(pos)
        .interactable(true)
        .show(ctx, |ui| {
            let lbl = if hud.tools_menu_open { "TOOLS ^" } else { "TOOLS v" };
            if ztheme_btn(ui, lbl, hud.tools_menu_open, btn_w, 24.0, opacity).clicked() {
                hud.tools_menu_open = !hud.tools_menu_open;
            }
        });

    if hud.tools_menu_open {
        let menu_w = 184.0_f32;
        let menu_pos = Pos2::new((screen.right() - menu_w - pad).max(screen.left() + pad), screen.top() + 36.0);
        egui::Area::new(egui::Id::new("hud_tools_dropdown_panel"))
            .fixed_pos(menu_pos)
            .interactable(true)
            .show(ctx, |ui| {
                Frame::new()
                    .fill(ztheme_body(opacity))
                    .stroke(Stroke::new(1.0_f32, ztheme_border_hi()))
                    .corner_radius(CornerRadius::same(1))
                    .inner_margin(Margin::symmetric(8, 6))
                    .show(ui, |ui| {
                        ui.set_min_width(menu_w - 16.0);
                        ui.set_max_width(menu_w - 16.0);
                        ui.spacing_mut().item_spacing.y = 2.0;
                        ui.label(
                            egui::RichText::new("TELEMETRY WINDOWS")
                                .font(FontId::monospace(9.0))
                                .color(TEXT_DIM),
                        );
                        ui.separator();
                        ui.checkbox(&mut hud.win_orbit_info, "Orbit Info");
                        ui.checkbox(&mut hud.win_delta_v, "Delta-V Stats");
                        ui.checkbox(&mut hud.win_autopilot, "Autopilot Settings");
                        ui.checkbox(&mut hud.win_flight_loops, "Flight Computer Loops");
                        ui.checkbox(&mut hud.win_craft_info, "Craft Info");
                        ui.checkbox(&mut hud.win_rcs, "RCS Info / Set");
                        ui.checkbox(&mut hud.win_gnc, "GNC Stats");
                        ui.checkbox(&mut hud.win_sim_perf, "Sim & Perf");
                        ui.separator();
                        ui.label(
                            egui::RichText::new("SPACECRAFT SYSTEMS")
                                .font(FontId::monospace(9.0))
                                .color(TEXT_DIM),
                        );
                        ui.checkbox(&mut hud.win_prop_cryo, "Propellant & Cryo");
                        ui.checkbox(&mut hud.win_eps_power, "EPS / Power");
                        ui.checkbox(&mut hud.win_thermal_tcs, "Thermal (TCS)");
                        ui.checkbox(&mut hud.win_comms_sys, "Comms & Systems");
                        ui.checkbox(&mut hud.win_sensor_feed, "Sensor / Camera Feed");
                        ui.checkbox(&mut hud.win_flight_computer, "Flight Computer");
                        ui.checkbox(&mut hud.win_avionics_schematic, "Avionics & Bus Schematic");
                        ui.separator();
                        ui.checkbox(&mut hud.show_force_torque_vectors, "Force / Torque (F6)");
                        ui.checkbox(&mut hud.show_thermal_overlay, "Thermal Map (F7)");
                        ui.checkbox(&mut hud.show_hardpoint_gizmos, "Hardpoints & Gizmos (F8)");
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

/// Exact screen-space bounding rect of the bottom-center navball cluster (including `SRF/ORB/TGT`
/// top switches, `PRO/HLD/RET/NRM/ANM/RD-/TGT` buttons, `RCS`/`RCAH`, and `HDG` readout).
pub fn navball_cluster_rect(screen: Rect) -> Rect {
    let cluster_w = 372.0_f32;
    let cluster_h = 274.0_f32;
    let bottom_pad = 8.0_f32;
    let pos = Pos2::new(
        screen.center().x - cluster_w * 0.5,
        (screen.bottom() - cluster_h - bottom_pad).max(screen.top() + 60.0),
    );
    Rect::from_min_size(pos, Vec2::new(cluster_w, cluster_h))
}

/// Exact screen-space bounding rect of the bottom-left `PITCH / YAW / ROLL` control-input widget.
pub fn control_input_rect(screen: Rect) -> Rect {
    let w = 174.0_f32;
    let h = 58.0_f32;
    Rect::from_min_size(Pos2::new(screen.left() + 8.0, screen.bottom() - h - 8.0), Vec2::new(w, h))
}

/// Maximum safe bottom Y coordinate for a floating window at `[win_x, win_x + win_w]`:
/// keeps every window >= 8 px clear of `screen.bottom()`, >= 8 px clear of the bottom-center
/// navball cluster (`PRO/HLD/RET/NRM/ANM/RD-/TGT`), and clear of the bottom-left control bars.
pub fn window_max_bottom_y(screen: Rect, win_x: f32, win_w: f32, avoid_navball: bool) -> f32 {
    let mut limit = screen.bottom() - 8.0;
    if avoid_navball {
        let nb = navball_cluster_rect(screen);
        let win_r = win_x + win_w;
        if win_x < nb.right() + 8.0 && win_r > nb.left() - 8.0 {
            limit = limit.min(nb.top() - 8.0);
        }
        let ctrl = control_input_rect(screen);
        if win_x < ctrl.right() + 6.0 && win_r > ctrl.left() - 6.0 {
            limit = limit.min(ctrl.top() - 8.0);
        }
    }
    limit.max(screen.top() + 120.0)
}

fn draw_navball_cluster(
    ctx: &egui::Context,
    screen: Rect,
    flight: &mut LiveFlightSession,
    hud: &mut HudState,
    opacity: f32,
) {
    let telem = flight.current_telem();
    let ref_vel = flight.sim.reference_velocity_mci(flight.control.vel_frame);
    let basis = compute_navball_basis(telem.pos_mci, ref_vel, telem.quat_body_to_mci);

    let nb_bounds = navball_cluster_rect(screen);
    let cluster_w = nb_bounds.width();
    let cluster_h = nb_bounds.height();
    let pos = nb_bounds.min;

    let speed_mps = DVec3::from_array(ref_vel).length();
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

            let nb_center = Pos2::new(area_rect.center().x + 18.0, area_rect.top() + 144.0);
            let sphere_r = 74.0_f32;
            let bezel_r = 98.0_f32;

            // Matte charcoal zTheme bezel
            p.circle_filled(nb_center, bezel_r, ztheme_recessed(opacity));
            p.circle_stroke(nb_center, bezel_r, Stroke::new(1.0_f32, ztheme_border_hi()));
            p.circle_stroke(nb_center, sphere_r + 1.0, Stroke::new(1.0_f32, ztheme_border()));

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

            // Analytic per-pixel RGBA NavBall sphere + clipped pitch ladder & vectors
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

            // Compact reference frame switch (SRF / ORB / TGT) above speed readout
            let sw_w = 38.0_f32;
            let sw_gap = 3.0_f32;
            let sw_total = 3.0 * sw_w + 2.0 * sw_gap;
            let sw_x0 = nb_center.x - sw_total * 0.5;
            let sw_y = nb_center.y - bezel_r - 44.0;
            for (fi, &frame_opt) in VelRefFrame::ALL.iter().enumerate() {
                let sr = Rect::from_min_size(
                    Pos2::new(sw_x0 + fi as f32 * (sw_w + sw_gap), sw_y),
                    Vec2::new(sw_w, 16.0),
                );
                let sresp = ui.interact(sr, ui.id().with(("nb_vframe", fi)), Sense::click());
                if sresp.clicked() {
                    flight.control.vel_frame = frame_opt;
                }
                let active = flight.control.vel_frame == frame_opt;
                p.rect(
                    sr,
                    CornerRadius::same(1),
                    if sresp.is_pointer_button_down_on() {
                        ztheme_recessed(opacity)
                    } else if active {
                        Color32::from_rgba_unmultiplied(0x2E, 0x53, 0x6B, 236)
                    } else if sresp.hovered() {
                        Color32::from_rgba_unmultiplied(0x4C, 0x50, 0x56, 230)
                    } else {
                        ztheme_body(opacity)
                    },
                    Stroke::new(1.0_f32, if active { ztheme_border_hi() } else { ztheme_border() }),
                    StrokeKind::Inside,
                );
                p.text(
                    sr.center(),
                    Align2::CENTER_CENTER,
                    frame_opt.short_label(),
                    FontId::monospace(8.5),
                    if active { TEXT_HI } else { TEXT_DIM },
                );
            }

            // Top Speed Readout box (click cycles SRF -> ORB -> TGT)
            let hdr_w = 120.0_f32;
            let hdr_h = 24.0_f32;
            let hdr_rect = Rect::from_center_size(
                Pos2::new(nb_center.x, nb_center.y - bezel_r - 14.0),
                Vec2::new(hdr_w, hdr_h),
            );
            let hdr_resp = ui.interact(hdr_rect, ui.id().with("nb_vel_mode"), Sense::click());
            if hdr_resp.clicked() {
                flight.control.vel_frame = match flight.control.vel_frame {
                    VelRefFrame::Surface => VelRefFrame::Orbital,
                    VelRefFrame::Orbital => VelRefFrame::Target,
                    VelRefFrame::Target => VelRefFrame::Surface,
                };
            }
            p.rect(
                hdr_rect,
                CornerRadius::same(1),
                if hdr_resp.is_pointer_button_down_on() {
                    Color32::from_rgb(0x16, 0x18, 0x17)
                } else {
                    ztheme_recessed(opacity)
                },
                Stroke::new(1.0_f32, ztheme_border_hi()),
                StrokeKind::Inside,
            );
            p.text(
                hdr_rect.center(),
                Align2::CENTER_CENTER,
                format!("{} {:6.1} m/s", flight.control.vel_frame.short_label(), speed_mps),
                FontId::monospace(11.0),
                TEXT_HI,
            );

            // Top-Left RCS toggle
            let rcs_rect = Rect::from_center_size(
                Pos2::new(nb_center.x - bezel_r - 18.0, nb_center.y - bezel_r + 12.0),
                Vec2::new(40.0, 19.0),
            );
            let rcs_resp = ui.interact(rcs_rect, ui.id().with("nb_rcs_btn"), Sense::click());
            if rcs_resp.clicked() {
                flight.control.rcs_enabled = !flight.control.rcs_enabled;
            }
            let rcs_on = flight.control.rcs_enabled;
            p.rect(
                rcs_rect,
                CornerRadius::same(1),
                if rcs_resp.is_pointer_button_down_on() {
                    ztheme_recessed(opacity)
                } else if rcs_on {
                    Color32::from_rgba_unmultiplied(0x2E, 0x53, 0x6B, 236)
                } else {
                    ztheme_body(opacity)
                },
                Stroke::new(1.0_f32, if rcs_on { ACCENT_ICE } else { ztheme_border() }),
                StrokeKind::Inside,
            );
            p.text(
                rcs_rect.center(),
                Align2::CENTER_CENTER,
                "RCS",
                FontId::monospace(9.5),
                if rcs_on { TEXT_HI } else { TEXT_DIM },
            );

            // Top-Right RCAH toggle (ALWAYS "RCAH" — Rate Command / Attitude Hold)
            let rcah_rect = Rect::from_center_size(
                Pos2::new(nb_center.x + bezel_r + 22.0, nb_center.y - bezel_r + 12.0),
                Vec2::new(46.0, 19.0),
            );
            let rcah_resp = ui.interact(rcah_rect, ui.id().with("nb_rcah_btn"), Sense::click());
            if rcah_resp.clicked() {
                flight.control.rcah_enabled = !flight.control.rcah_enabled;
            }
            let rcah_on = flight.control.rcah_effective();
            p.rect(
                rcah_rect,
                CornerRadius::same(1),
                if rcah_resp.is_pointer_button_down_on() {
                    ztheme_recessed(opacity)
                } else if rcah_on {
                    Color32::from_rgba_unmultiplied(0x2A, 0x5C, 0x42, 236)
                } else {
                    ztheme_body(opacity)
                },
                Stroke::new(1.0_f32, if rcah_on { ACCENT_OK } else { ztheme_border() }),
                StrokeKind::Inside,
            );
            p.text(
                rcah_rect.center(),
                Align2::CENTER_CENTER,
                "RCAH",
                FontId::monospace(9.5),
                if rcah_on { TEXT_HI } else { TEXT_DIM },
            );

            // Bottom HDG XXX° box
            let hdg_rect = Rect::from_center_size(
                Pos2::new(nb_center.x, nb_center.y + bezel_r + 13.0),
                Vec2::new(92.0, 18.0),
            );
            p.rect(
                hdg_rect,
                CornerRadius::same(1),
                ztheme_recessed(opacity),
                Stroke::new(1.0_f32, ztheme_border_hi()),
                StrokeKind::Inside,
            );
            p.text(
                hdg_rect.center(),
                Align2::CENTER_CENTER,
                format!("HDG {:03.0}°", basis.hdg_deg),
                FontId::monospace(10.0),
                TEXT_HI,
            );

            // Compact 2x4 RCAH Hold-Mode buttons to the left of the bezel (wired to live RCS/TVC torque!)
            let strip_x = nb_center.x - bezel_r - 68.0;
            let strip_y = nb_center.y - 44.0;
            for (idx, &mode) in RcahHoldMode::ALL.iter().enumerate() {
                let col = (idx % 2) as f32;
                let row = (idx / 2) as f32;
                let r = Rect::from_min_size(
                    Pos2::new(strip_x + col * 31.0, strip_y + row * 22.0),
                    Vec2::new(28.0, 19.0),
                );
                let resp = ui.interact(r, ui.id().with(("rcah_m", idx)), Sense::click());
                if resp.clicked() {
                    flight.control.rcah_mode = mode;
                    flight.control.rcah_enabled = true;
                    flight.control.manual_override = true;
                }
                let active = flight.control.rcah_mode == mode && rcah_on;
                p.rect(
                    r,
                    CornerRadius::same(1),
                    if resp.is_pointer_button_down_on() {
                        ztheme_recessed(opacity)
                    } else if active {
                        Color32::from_rgba_unmultiplied(0x2E, 0x53, 0x6B, 238)
                    } else if resp.hovered() {
                        Color32::from_rgba_unmultiplied(0x4C, 0x50, 0x56, 232)
                    } else {
                        ztheme_body(opacity)
                    },
                    Stroke::new(1.0_f32, if active { ACCENT_ICE } else { ztheme_border() }),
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
    _opacity: f32,
) {
    let w = 174.0_f32;
    let h = 58.0_f32;
    let ppp = ctx.pixels_per_point().max(1.0);
    let pos = Pos2::new(screen.left() + 10.0, (screen.bottom() - h - 8.0).max(screen.top() + 80.0));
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
                .fill(crate::theme::BG_VOID)
                .stroke(Stroke::new(1.0_f32, crate::theme::BORDER_HAIRLINE))
                .corner_radius(crate::theme::RADIUS)
                .inner_margin(Margin::symmetric(6, 4))
                .show(ui, |ui| {
                    ui.set_width(w - 12.0);
                    ui.spacing_mut().item_spacing.y = 3.0;
                    for (lbl, val) in vals {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 5.0;
                            ui.label(
                                egui::RichText::new(format!("{lbl:<5}"))
                                    .font(FontId::monospace(8.5))
                                    .color(crate::theme::TEXT_SECONDARY),
                            );
                            let (bar_r, _) = ui.allocate_exact_size(Vec2::new(80.0, 10.0), Sense::hover());
                            let p = ui.painter();
                            let br = crate::schematics::snap_rect(bar_r, ppp);
                            p.rect_filled(br, CornerRadius::ZERO, crate::theme::BG_PANEL);
                            p.rect_stroke(br, CornerRadius::ZERO, Stroke::new(1.0_f32, crate::theme::BORDER_HAIRLINE), StrokeKind::Inside);
                            let mid_x = crate::schematics::snap(br.center().x, ppp);
                            let db_off = br.width() * 0.05; // +/-10% deadband ticks around center
                            for dx in [-db_off, db_off] {
                                let tx = crate::schematics::snap(mid_x + dx, ppp);
                                p.line_segment(
                                    [Pos2::new(tx, br.top() + 1.0), Pos2::new(tx, br.bottom() - 1.0)],
                                    Stroke::new(1.0_f32, crate::theme::BORDER_STRONG),
                                );
                            }
                            p.line_segment(
                                [Pos2::new(mid_x, br.top() + 1.0), Pos2::new(mid_x, br.bottom() - 1.0)],
                                Stroke::new(1.0_f32, crate::theme::TEXT_SECONDARY),
                            );
                            let v = val.clamp(-1.0, 1.0);
                            if v.abs() > 0.01 {
                                let x0 = mid_x.min(mid_x + v * (br.width() * 0.46));
                                let x1 = mid_x.max(mid_x + v * (br.width() * 0.46));
                                let fill_col = if v.abs() <= 0.10 {
                                    crate::theme::DIM_NEUTRAL
                                } else {
                                    crate::theme::ACT_CYAN
                                };
                                p.rect_filled(
                                    Rect::from_min_max(Pos2::new(x0, br.top() + 2.0), Pos2::new(x1, br.bottom() - 2.0)),
                                    CornerRadius::ZERO,
                                    fill_col,
                                );
                            }
                            let needle_x = crate::schematics::snap(mid_x + v * (br.width() * 0.46), ppp);
                            p.line_segment(
                                [Pos2::new(needle_x, br.top()), Pos2::new(needle_x, br.bottom())],
                                Stroke::new(1.5_f32, crate::theme::LABEL_WHITE),
                            );
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                ui.label(
                                    egui::RichText::new(format!("{v:+.2}"))
                                        .font(FontId::monospace(8.5))
                                        .color(if v.abs() <= 0.10 { crate::theme::TEXT_SECONDARY } else { crate::theme::LABEL_WHITE }),
                                );
                            });
                        });
                    }
                });
        });
}

fn kv_row(ui: &mut Ui, k: &str, v: &str, col: Color32) {
    ui.horizontal(|ui| {
        ui.set_min_height(14.0);
        ui.label(egui::RichText::new(k).font(FontId::monospace(9.0)).color(TEXT_DIM));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(egui::RichText::new(v).font(FontId::monospace(9.0)).color(col));
        });
    });
}

/// Strictly clamp any floating window top-left position inside `[screen.left(), screen.right() - win_w] ×
/// [screen.top(), screen.bottom() - win_h]` across 100%, 125%, and 150% DPI viewports.
pub fn clamp_window_pos(pos: [f32; 2], win_size: [f32; 2], screen: Rect) -> Pos2 {
    let max_x = (screen.right() - win_size[0].max(40.0)).max(screen.left());
    let max_y = (screen.bottom() - win_size[1].max(20.0)).max(screen.top());
    Pos2::new(
        pos[0].clamp(screen.left(), max_x),
        pos[1].clamp(screen.top(), max_y),
    )
}

#[allow(clippy::too_many_arguments)]
fn persist_win(
    live_settings: &mut LiveSimSettings,
    key: &str,
    open: bool,
    collapsed: bool,
    rect: Option<Rect>,
    win_size: [f32; 2],
    screen: Rect,
    dirty: &mut bool,
) {
    let entry = live_settings.windows.entry(key.to_owned()).or_default();
    let new_pos = rect.map(|r| {
        let clamped = clamp_window_pos([r.min.x, r.min.y], [r.width().max(win_size[0]), r.height().max(18.0)], screen);
        [clamped.x, clamped.y]
    });
    let pos_changed = match (entry.pos, new_pos) {
        (Some(a), Some(b)) => (a[0] - b[0]).abs() > 1.5 || (a[1] - b[1]).abs() > 1.5,
        (None, Some(_)) => true,
        _ => false,
    };
    if entry.open != open || entry.collapsed != collapsed || pos_changed {
        entry.open = open;
        entry.collapsed = collapsed;
        if let Some(p) = new_pos {
            entry.pos = Some(p);
        }
        *dirty = true;
    }
}

fn saved_win_pos(
    live_settings: &LiveSimSettings,
    key: &str,
    fallback: Pos2,
    win_size: [f32; 2],
    screen: Rect,
) -> Pos2 {
    if let Some(w) = live_settings.windows.get(key) {
        if let Some(p) = w.pos {
            return clamp_window_pos(p, win_size, screen);
        }
    }
    clamp_window_pos([fallback.x, fallback.y], win_size, screen)
}

/// Compact KSP `zTheme` floating window with an **18 px** draggable title bar, collapse `[-]`/`[+]`,
/// close `[x]`, shrink-to-content sizing, and strict navball/screen-bounds clamping.
#[allow(clippy::too_many_arguments)]
fn ztheme_window(
    ctx: &egui::Context,
    id_str: &str,
    title: &str,
    open: &mut bool,
    collapsed: &mut bool,
    default_pos: Pos2,
    win_w: f32,
    screen: Rect,
    opacity: f32,
    add_body: impl FnOnce(&mut Ui),
) -> Option<Rect> {
    ztheme_window_compact(
        ctx,
        id_str,
        title,
        open,
        collapsed,
        None,
        default_pos,
        win_w,
        screen,
        opacity,
        add_body,
    )
}

/// Variant of `ztheme_window` with an optional `[C]` compact/expand toggle in the 18 px header.
#[allow(clippy::too_many_arguments)]
fn ztheme_window_compact(
    ctx: &egui::Context,
    id_str: &str,
    title: &str,
    open: &mut bool,
    collapsed: &mut bool,
    mut compact_toggle: Option<(bool, &mut bool)>,
    default_pos: Pos2,
    win_w: f32,
    screen: Rect,
    opacity: f32,
    add_body: impl FnOnce(&mut Ui),
) -> Option<Rect> {
    if !*open {
        return None;
    }
    let max_bottom = window_max_bottom_y(screen, default_pos.x, win_w, true);
    let max_body_h = (max_bottom - default_pos.y - 28.0).max(88.0);
    let constrain_r = Rect::from_min_max(
        Pos2::new(screen.left() + 4.0, screen.top() + 4.0),
        Pos2::new(screen.right() - 4.0, max_bottom),
    );
    let inner_resp = egui::Window::new(id_str)
        .id(egui::Id::new(("zwin", id_str)))
        .title_bar(false)
        .collapsible(false)
        .resizable(false)
        .default_size(Vec2::new(win_w, max_body_h.min(180.0)))
        .auto_sized()
        .default_pos(default_pos)
        .constrain_to(constrain_r)
        .min_width(win_w)
        .max_width(win_w)
        .frame(
            Frame::new()
                .fill(ztheme_body(opacity.max(0.89)))
                .stroke(Stroke::new(1.0_f32, ztheme_border()))
                .corner_radius(CornerRadius::same(1))
                .inner_margin(Margin::ZERO),
        )
        .show(ctx, |ui| {
            ui.set_width(win_w);
            ui.spacing_mut().item_spacing = Vec2::new(4.0, 0.0);

            // Compact 18 px zTheme header bar (10 px crisp title + optional [C] compact + [-] collapse + [x] close).
            let hdr_h = 18.0_f32;
            let (hdr_rect, _) = ui.allocate_exact_size(Vec2::new(win_w, hdr_h), Sense::hover());
            let hp = ui.painter();
            hp.rect_filled(hdr_rect, CornerRadius::ZERO, ztheme_header(opacity));
            hp.line_segment(
                [hdr_rect.left_bottom(), hdr_rect.right_bottom()],
                Stroke::new(1.0_f32, ztheme_border()),
            );
            hp.text(
                Pos2::new(hdr_rect.left() + 6.0, hdr_rect.center().y),
                Align2::LEFT_CENTER,
                title,
                FontId::monospace(10.0),
                TEXT_HI,
            );

            // Tiny compact, collapse & close icon buttons on the right of the 18 px header
            let close_r = Rect::from_min_size(
                Pos2::new(hdr_rect.right() - 16.0, hdr_rect.top() + 2.0),
                Vec2::new(14.0, 14.0),
            );
            let col_r = Rect::from_min_size(
                Pos2::new(hdr_rect.right() - 32.0, hdr_rect.top() + 2.0),
                Vec2::new(14.0, 14.0),
            );
            if let Some((is_cmp, clicked_out)) = compact_toggle.as_mut() {
                let cmp_r = Rect::from_min_size(
                    Pos2::new(hdr_rect.right() - 48.0, hdr_rect.top() + 2.0),
                    Vec2::new(14.0, 14.0),
                );
                let cmp_resp = ui.interact(cmp_r, ui.id().with((id_str, "cmp")), Sense::click());
                let bg = if *is_cmp {
                    ACCENT_ICE.gamma_multiply(0.28)
                } else if cmp_resp.hovered() {
                    Color32::from_rgb(0x4C, 0x50, 0x56)
                } else {
                    Color32::from_rgb(0x3B, 0x3E, 0x42)
                };
                hp.rect(
                    cmp_r,
                    CornerRadius::same(1),
                    bg,
                    Stroke::new(1.0_f32, if *is_cmp { ACCENT_ICE } else { ztheme_border() }),
                    StrokeKind::Inside,
                );
                hp.text(cmp_r.center(), Align2::CENTER_CENTER, "C", FontId::monospace(9.0), TEXT_HI);
                if cmp_resp.clicked() {
                    **clicked_out = true;
                }
            }
            let col_resp = ui.interact(col_r, ui.id().with((id_str, "col")), Sense::click());
            let close_resp = ui.interact(close_r, ui.id().with((id_str, "cls")), Sense::click());
            for (r, resp, glyph) in [
                (col_r, &col_resp, if *collapsed { "+" } else { "-" }),
                (close_r, &close_resp, "x"),
            ] {
                let bg = if resp.hovered() {
                    Color32::from_rgb(0x4C, 0x50, 0x56)
                } else {
                    Color32::from_rgb(0x3B, 0x3E, 0x42)
                };
                hp.rect(
                    r,
                    CornerRadius::same(1),
                    bg,
                    Stroke::new(1.0_f32, ztheme_border()),
                    StrokeKind::Inside,
                );
                hp.text(r.center(), Align2::CENTER_CENTER, glyph, FontId::monospace(9.0), TEXT_HI);
            }
            if col_resp.clicked() {
                *collapsed = !*collapsed;
            }
            if close_resp.clicked() {
                *open = false;
            }

            if !*collapsed {
                Frame::new()
                    .inner_margin(Margin::symmetric(6, 4))
                    .show(ui, |ui| {
                        ui.style_mut().interaction.selectable_labels = false;
                        ui.set_width(win_w - 12.0);
                        egui::ScrollArea::vertical()
                            .id_salt(("zwin_scroll", id_str))
                            .max_height(max_body_h)
                            .auto_shrink([false, true])
                            .show(ui, |ui| {
                                ui.set_width(win_w - 12.0);
                                ui.spacing_mut().item_spacing = Vec2::new(4.0, 1.5);
                                add_body(ui);
                            });
                    });
            }
        });
    inner_resp.map(|ir| ir.response.rect)
}

fn mini_bar(ui: &mut Ui, frac: f32, fill_col: Color32, text: &str) {
    let w = ui.available_width().max(60.0);
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, 11.5), Sense::hover());
    let p = ui.painter();
    p.rect_filled(r, CornerRadius::same(1), Color32::from_rgb(0x16, 0x18, 0x15));
    let fw = (r.width() * frac.clamp(0.0, 1.0)).max(0.0);
    if fw > 0.5 {
        p.rect_filled(
            Rect::from_min_size(r.min, Vec2::new(fw, r.height())),
            CornerRadius::same(1),
            fill_col.gamma_multiply(0.55),
        );
    }
    p.rect_stroke(r, CornerRadius::same(1), Stroke::new(0.7_f32, ztheme_border()), StrokeKind::Inside);
    p.text(r.center(), Align2::CENTER_CENTER, text, FontId::monospace(8.5), TEXT_HI);
}

#[allow(clippy::too_many_arguments)]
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
    let throttle = flight.effective_throttle();
    let (usable_prop_kg, live_of, wet_kg_opt, dry_kg_opt, z_cg_opt, crush_max_pct, rcs_q_open) =
        if let Some(sys) = flight.sim.vehicle_systems() {
            (
                sys.propulsion.usable_main_prop_kg(sys.config.preset),
                sys.propulsion.live_of_ratio,
                Some(sys.mass_ledger.total_wet_kg),
                Some(sys.mass_ledger.dry_kg),
                Some(sys.mass_ledger.cg_body_m[2]),
                sys.health.crush_core.max_stroke_frac() * 100.0,
                [
                    sys.propulsion.rcs_quad_valves[0].is_passing(),
                    sys.propulsion.rcs_quad_valves[1].is_passing(),
                    sys.propulsion.rcs_quad_valves[2].is_passing(),
                    sys.propulsion.rcs_quad_valves[3].is_passing(),
                ],
            )
        } else {
            (telem.main_prop_kg, 3.5, None, None, None, 0.0, [true; 4])
        };
    let dv = compute_deltav_stats(
        usable_prop_kg,
        throttle as f64,
        flight.tvc.pitch_rad as f64,
        flight.tvc.yaw_rad as f64,
    );
    let prop_kg = telem.main_prop_kg.max(0.0);
    let omega = flight.effective_omega_body();
    let win_w = 194.0_f32;
    let right_x = (screen.right() - win_w - 10.0).max(screen.left() + 10.0);

    // 1. Delta-V Stats
    let dp = saved_win_pos(live_settings, "delta_v", Pos2::new(screen.left() + 10.0, screen.top() + 44.0), [win_w, 160.0], screen);
    let dv_rect = ztheme_window(
        ctx, "delta_v", "Delta-V Stats", &mut hud.win_delta_v, &mut hud.col_delta_v,
        dp, win_w, screen, opacity,
        |ui| {
            ui.checkbox(&mut hud.dv_include_cosine, "Include TVC cosine loss");
            ui.separator();
            kv_row(ui, "Ideal dV", &format!("{:6.1} m/s", dv.ideal_dv_mps), ACCENT_ICE);
            if hud.dv_include_cosine {
                kv_row(
                    ui,
                    &format!("Eff dV ({:.3})", dv.cosine_factor),
                    &format!("{:6.1} m/s", dv.effective_dv_mps),
                    ACCENT_OK,
                );
            }
            kv_row(ui, "Isp (vac)", &format!("{:5.0} s", sim::constants::VR900_ISP_S), TEXT_HI);
            kv_row(ui, "Usable / Tot", &format!("{usable_prop_kg:.1}/{prop_kg:.1}"), TEXT_HI);
            kv_row(ui, "O/F Ratio", &format!("{live_of:.2} : 1"), TEXT_MID);
            kv_row(ui, "Flow (Live)", &format!("{:.2} kg/s", dv.mdot_live_kg_s), TEXT_MID);
            kv_row(ui, "Burn (Full)", &format!("{:6.1} s", dv.burn_time_full_s), TEXT_HI);
            let live_bt = dv
                .burn_time_live_s
                .map(|s| format!("{s:6.1} s"))
                .unwrap_or_else(|| "IDLE".to_owned());
            kv_row(ui, "Burn (Live)", &live_bt, TEXT_MID);
            kv_row(ui, "Lunar TWR", &format!("{:6.2}", dv.twr_lunar), ACCENT_OK);
        },
    );
    persist_win(live_settings, "delta_v", hud.win_delta_v, hud.col_delta_v, dv_rect, [win_w, 160.0], screen, &mut layout_dirty);

    // 2. Autopilot Settings
    let ap_pos = saved_win_pos(live_settings, "autopilot", Pos2::new(screen.left() + 10.0, screen.top() + 258.0), [win_w, 118.0], screen);
    let ap_rect = ztheme_window(
        ctx, "autopilot", "Autopilot Settings", &mut hud.win_autopilot, &mut hud.col_autopilot,
        ap_pos, win_w, screen, opacity,
        |ui| {
            let auth_sit = flight
                .sim
                .vehicle_systems()
                .map(|s| s.flight_computer.current_situation.as_str())
                .unwrap_or_else(|| telem.phase.as_str());
            kv_row(ui, "Situation", &elide_text(auth_sit, 20), ACCENT_ICE);
            kv_row(ui, "Site", &elide_text(&scenario.target_site, 16), TEXT_HI);
            kv_row(
                ui,
                "Authority",
                if flight.control.manual_override { "MANUAL / RCAH" } else { "AUTOPILOT" },
                if flight.control.manual_override { ACCENT_WARN } else { ACCENT_OK },
            );
            ui.separator();
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                if ztheme_btn(ui, "Autopilot", !flight.control.manual_override, 88.0, 20.0, opacity).clicked() {
                    flight.control.reset_manual(telem.throttle as f32);
                    flight.sim.disengage_manual_control();
                }
                if ztheme_btn(ui, "Manual RCAH", flight.control.manual_override, 90.0, 20.0, opacity).clicked() {
                    flight.control.manual_override = true;
                    flight.control.rcah_enabled = true;
                }
            });
        },
    );
    persist_win(live_settings, "autopilot", hud.win_autopilot, hud.col_autopilot, ap_rect, [win_w, 118.0], screen, &mut layout_dirty);

    // 3. Flight Computer Loops
    let fl_pos = saved_win_pos(live_settings, "flight_loops", Pos2::new(screen.left() + 10.0, screen.top() + 386.0), [win_w, 110.0], screen);
    let fl_rect = ztheme_window(
        ctx, "flight_loops", "Flight Computer Loops", &mut hud.win_flight_loops, &mut hud.col_flight_loops,
        fl_pos, win_w, screen, opacity,
        |ui| {
            kv_row(ui, "Physics / Contact", "200 / 400 Hz", TEXT_HI);
            let fl_sit = flight
                .sim
                .vehicle_systems()
                .map(|s| s.flight_computer.current_situation.as_str())
                .unwrap_or_else(|| telem.phase.label());
            kv_row(ui, "Situation", &elide_text(fl_sit, 20), ACCENT_ICE);
            kv_row(ui, "Throttle Cmd", &format!("{:5.1}%", throttle * 100.0), ACCENT_WARN);
            kv_row(ui, "Tilt Error", &format!("{:5.2} deg", telem.tilt_deg), TEXT_HI);
            kv_row(ui, "Range to Site", &fmt_alt_m(telem.range_to_site_m), TEXT_HI);
        },
    );
    persist_win(live_settings, "flight_loops", hud.win_flight_loops, hud.col_flight_loops, fl_rect, [win_w, 110.0], screen, &mut layout_dirty);

    // 4. Craft Info
    let ci_pos = saved_win_pos(live_settings, "craft_info", Pos2::new(right_x, screen.top() + 44.0), [win_w, 148.0], screen);
    let ci_rect = ztheme_window(
        ctx, "craft_info", "Craft Info", &mut hud.win_craft_info, &mut hud.col_craft_info,
        ci_pos, win_w.max(220.0), screen, opacity,
        |ui| {
            crate::synoptics::draw_sparkline(
                ui,
                "CG_Z DRIFT (30s)",
                "m",
                &hud.hmi.trends.cg_z_m,
                crate::theme::ACT_CYAN,
                None,
                None,
                ui.available_width(),
                28.0,
            );
            ui.add_space(2.0);
            kv_row(ui, "Vehicle", &elide_text(&vehicle.display_name, 14), ACCENT_ICE);
            let wet_v = wet_kg_opt.unwrap_or(dv.wet_kg);
            let dry_v = dry_kg_opt.unwrap_or(dv.dry_kg);
            kv_row(ui, "Wet / Dry", &format!("{wet_v:.0} / {dry_v:.0} kg"), TEXT_HI);
            if let Some(sys) = flight.sim.vehicle_systems() {
                kv_row(
                    ui,
                    "LOX / LCH4",
                    &format!("{:.0} / {:.0} kg", sys.propulsion.lox.total_prop_kg(), sys.propulsion.lch4.total_prop_kg()),
                    TEXT_HI,
                );
                kv_row(
                    ui,
                    "He / RCS",
                    &format!("{:.2} / {:.2} kg", sys.propulsion.total_he_budget_kg(), sys.propulsion.rcs_prop_kg),
                    TEXT_HI,
                );
            } else {
                kv_row(ui, "Main / He", &format!("{prop_kg:.1} / {:.2} kg", flight.sim.state_rcs_prop_kg()), TEXT_HI);
            }
            if let Some(zcg) = z_cg_opt {
                kv_row(ui, "CoM z_cg", &format!("{zcg:+.3} m"), TEXT_MID);
            }
            if let Some(sys) = flight.sim.vehicle_systems() {
                kv_row(
                    ui,
                    "FCC / Dust",
                    &format!("{} · {:.1}%", sys.avionics.active_fcc_id(), sys.eps.dust_coating_frac * 100.0),
                    if sys.eps.dust_coating_frac > 0.05 { ACCENT_WARN } else { ACCENT_OK },
                );
                if !sys.avionics.reaction_wheels.is_empty() {
                    kv_row(
                        ui,
                        "Reaction Whls",
                        &format!("{} active", sys.avionics.reaction_wheels.len()),
                        ACCENT_ICE,
                    );
                }
            }
            kv_row(ui, "Contact / Crush", &format!("{}/6 · {:.0}%", telem.footpad_contacts, crush_max_pct), if crush_max_pct > 1.0 { ACCENT_WARN } else { ACCENT_OK });
            kv_row(ui, "VR900 Temp", &format!("{:.0} K", 290.0 + flight.bell_thermal.heat * 1560.0), ACCENT_WARN);
            kv_row(ui, "Gear / Lights", &format!("{} / {}", if flight.control.gear_deployed { "DN" } else { "UP" }, if flight.control.lights_on { "ON" } else { "OFF" }), TEXT_MID);
        },
    );
    persist_win(live_settings, "craft_info", hud.win_craft_info, hud.col_craft_info, ci_rect, [win_w, 162.0], screen, &mut layout_dirty);

    // 5. RCS Info / Set
    let rcs_pos = saved_win_pos(live_settings, "rcs", Pos2::new(right_x, screen.top() + 200.0), [win_w, 146.0], screen);
    let rcs_total_nozzles = flight
        .craft_package
        .as_ref()
        .map(|p| p.systems.rcs_thrusters.len())
        .unwrap_or(16);
    let rcs_rect = ztheme_window(
        ctx, "rcs", "RCS Info / Set", &mut hud.win_rcs, &mut hud.col_rcs,
        rcs_pos, win_w, screen, opacity,
        |ui| {
            let mask = flight.rcs_pulse.active_mask;
            kv_row(ui, "Active Nozzles", &format!("{} / {rcs_total_nozzles}", mask.count_ones()), ACCENT_ICE);
            let rcs_lbl = flight
                .sim
                .vehicle_systems()
                .map(|s| format!("{} RCS", s.propulsion.rcs_species.label()))
                .unwrap_or_else(|| "GHe RCS".to_owned());
            kv_row(ui, &rcs_lbl, &format!("{:.2} kg", flight.sim.state_rcs_prop_kg()), TEXT_HI);
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 3.0;
                for q in 0..4usize {
                    let is_open = rcs_q_open[q];
                    if ztheme_btn(ui, &format!("Q{q}"), is_open, 41.0, 17.0, opacity)
                        .on_hover_text("Toggle RCS quad latch valve")
                        .clicked()
                    {
                        if let Some(sys) = flight.sim.vehicle_systems_mut() {
                            sys.set_rcs_quad_valve(q, !is_open);
                        }
                    }
                }
            });
            ui.checkbox(&mut flight.control.rcs_enabled, "RCS Enabled (R)");
            ui.checkbox(&mut flight.control.precision_mode, "Precision Mode");
            ui.spacing_mut().slider_width = 96.0;
            ui.add(Slider::new(&mut flight.control.rcs_deadband_rad_s, 0.002..=0.05).text("Deadband"));
        },
    );
    persist_win(live_settings, "rcs", hud.win_rcs, hud.col_rcs, rcs_rect, [win_w, 146.0], screen, &mut layout_dirty);

    // 6. GNC Stats
    let gnc_w = 216.0_f32;
    let gnc_pos = saved_win_pos(live_settings, "gnc_orbital", Pos2::new(screen.right() - gnc_w - 10.0, screen.top() + 324.0), [gnc_w, 132.0], screen);
    let gnc_rect = ztheme_window(
        ctx, "gnc_orbital", "GNC Stats", &mut hud.win_gnc, &mut hud.col_gnc,
        gnc_pos, gnc_w, screen, opacity,
        |ui| {
            kv_row(ui, "TVC P / Y", &format!("{:+.2} / {:+.2}°", flight.tvc.pitch_rad.to_degrees(), flight.tvc.yaw_rad.to_degrees()), TEXT_HI);
            kv_row(ui, "ω_body", &format!("{:+.2} {:+.2} {:+.2}", omega[0], omega[1], omega[2]), TEXT_HI);
            kv_row(ui, "RCAH", &format!("{} ({})", if flight.control.rcah_effective() { "ON" } else { "OFF" }, flight.control.rcah_mode.short_label()), ACCENT_OK);
            kv_row(ui, "HAT / AGL", &format!("{} / {}", fmt_alt_m(telem.hat_m), fmt_alt_m(telem.alt_agl_m)), ACCENT_ICE);
            kv_row(ui, "Tilt / Range", &format!("{:.1}° / {}", telem.tilt_deg, fmt_alt_m(telem.range_to_site_m)), TEXT_HI);
            kv_row(ui, "Target Site", &elide_text(&scenario.target_site, 16), TEXT_MID);
        },
    );
    persist_win(live_settings, "gnc_orbital", hud.win_gnc, hud.col_gnc, gnc_rect, [gnc_w, 132.0], screen, &mut layout_dirty);

    // 7. Sim & Perf
    let (p50, p95) = flight.perf_p50_p95_ms();
    let (sp50, sp95) = flight.systems_perf_p50_p95_ms();
    let sp_pos = saved_win_pos(live_settings, "sim_perf", Pos2::new(right_x, screen.top() + 486.0), [win_w, 224.0], screen);
    let sp_rect = ztheme_window(
        ctx, "sim_perf", "Sim & Perf", &mut hud.win_sim_perf, &mut hud.col_sim_perf,
        sp_pos, win_w, screen, opacity,
        |ui| {
            kv_row(ui, "Render p50/p95", &format!("{p50:.1} / {p95:.1} ms"), ACCENT_OK);
            kv_row(ui, "Sys CPU p50/p95", &format!("{sp50:.3}/{sp95:.3} ms"), ACCENT_ICE);
            kv_row(ui, "Realism", live_settings.realism_preset.label(), ACCENT_WARN);
            kv_row(ui, "Viewport", &format!("{}x{} px", flight.width, flight.height), TEXT_HI);
            let warp_str = if flight.paused {
                format!("PAUSED / {:.0}x", flight.max_warp_for_state())
            } else if flight.is_physics_warp() {
                format!("PHYS {}x (max 4x)", flight.physics_warp)
            } else {
                format!("{:.0}x / {:.0}x", flight.active_warp, flight.max_warp_for_state())
            };
            kv_row(ui, "Warp / Max", &warp_str, if flight.paused || flight.is_physics_warp() { ACCENT_WARN } else { TEXT_HI });

            ui.separator();
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                if ztheme_btn(ui, "Revert Flight", false, 88.0, 20.0, opacity).clicked() {
                    *action = HudAction::Restart;
                }
                if ztheme_btn(ui, "Map View (M)", hud.map_view.active, 90.0, 20.0, opacity).clicked() {
                    hud.map_view.active = !hud.map_view.active;
                }
            });
        },
    );
    persist_win(live_settings, "sim_perf", hud.win_sim_perf, hud.col_sim_perf, sp_rect, [win_w, 224.0], screen, &mut layout_dirty);

    // 8. Orbit Info (compact KSP zTheme 18 px header, collapsible ORBIT / LIMITS sections)
    let orb_w = 224.0_f32;
    let orb_h = 224.0_f32;
    let orb_pos = saved_win_pos(
        live_settings,
        "orbit_info",
        Pos2::new(screen.right() - orb_w - 10.0, screen.top() + 104.0),
        [orb_w, orb_h],
        screen,
    );
    let elems = sim::orbit::full_orbital_elements(
        telem.pos_mci,
        telem.vel_mci,
        sim::constants::MOON_RADIUS_M,
    );
    let mut orb_cmp_clicked = false;
    let orb_is_cmp = hud.hmi.orbit_sec.is_compact();
    let orb_rect = ztheme_window_compact(
        ctx,
        "orbit_info",
        "Orbit Info",
        &mut hud.win_orbit_info,
        &mut hud.col_orbit_info,
        Some((orb_is_cmp, &mut orb_cmp_clicked)),
        orb_pos,
        orb_w,
        screen,
        opacity,
        |ui| {
            let ap_s = crate::map_view::fmt_map_alt(elems.apoapsis_alt_m);
            let pe_s = crate::map_view::fmt_map_alt(elems.periapsis_alt_m);
            let orb_sum = format!("MOON  AP {ap_s}  PE {pe_s}");
            if crate::synoptics::draw_collapsible_section_header(
                ui,
                "ORBIT",
                &orb_sum,
                &mut hud.hmi.orbit_sec.orbit,
                ACCENT_ICE,
            ) {
                kv_row(ui, "Primary Body", "MOON", ACCENT_ICE);
                kv_row(ui, "Orbital Speed", &format!("{:.1} m/s", elems.speed_mps), ACCENT_ICE);
                kv_row(ui, "Apoapsis", &ap_s, ACCENT_ICE);
                kv_row(
                    ui,
                    "Periapsis",
                    &pe_s,
                    if elems.is_suborbital { ACCENT_WARN } else { ACCENT_OK },
                );
                kv_row(ui, "Orbital Period", &crate::map_view::fmt_period(elems.period_s), TEXT_HI);
                kv_row(ui, "T_Ap", &crate::map_view::fmt_map_eta(elems.time_to_ap_s), TEXT_HI);
                kv_row(ui, "T_Pe", &crate::map_view::fmt_map_eta(elems.time_to_pe_s), TEXT_HI);
                let sma_str = if elems.sma_m.is_finite() {
                    format!("{:.2} km", elems.sma_m / 1_000.0)
                } else {
                    "INF".to_owned()
                };
                kv_row(ui, "Semi-Major Axis", &sma_str, TEXT_HI);
                kv_row(ui, "Inclination", &format!("{:.2}°", elems.inclination_deg), TEXT_HI);
                kv_row(ui, "Eccentricity", &format!("{:.4}", elems.eccentricity), TEXT_HI);
                kv_row(ui, "Long. Asc. Node", &format!("{:.2}°", elems.lan_deg), TEXT_MID);
                kv_row(ui, "Arg. Periapsis", &format!("{:.2}°", elems.arg_pe_deg), TEXT_MID);
                kv_row(ui, "True Anomaly", &format!("{:.2}°", elems.true_anomaly_deg), TEXT_MID);
            }
            let lim_sum = format!("e {:.3}", elems.eccentricity);
            if crate::synoptics::draw_collapsible_section_header(
                ui,
                "LIMITS",
                &lim_sum,
                &mut hud.hmi.orbit_sec.limits,
                if elems.is_suborbital { ACCENT_WARN } else { ACCENT_ICE },
            ) {
                crate::synoptics::draw_isa101_bar(
                    ui,
                    "PERIAPSIS",
                    Some(elems.periapsis_alt_m / 1_000.0),
                    1,
                    "km",
                    -50.0,
                    300.0,
                    15.0,
                    250.0,
                    0.0,
                    300.0,
                    0,
                );
                crate::synoptics::draw_isa101_bar(
                    ui,
                    "ECCENTRICITY",
                    Some(elems.eccentricity),
                    3,
                    "",
                    0.0,
                    1.0,
                    0.0,
                    0.25,
                    0.0,
                    0.85,
                    0,
                );
            }
            if crate::synoptics::draw_collapsible_section_header(
                ui,
                "ENTRY / ENV",
                "VACUUM",
                &mut hud.hmi.orbit_sec.entry_env,
                TEXT_MID,
            ) {
                kv_row(ui, "EI gamma", "N/A (MOON)", TEXT_MID);
                kv_row(ui, "q_dyn / q_heat", "0 Pa / 0 W/m2", TEXT_MID);
                kv_row(ui, "Mach / Kn", "0.0 / >10", TEXT_MID);
                kv_row(ui, "Alpha / L/D", "0.0° / 0.00", TEXT_MID);
                kv_row(ui, "Avcoat / Chute", "NONE / STOWED", TEXT_MID);
                kv_row(ui, "Van Allen L", "DEEP SPACE", TEXT_MID);
                kv_row(ui, "RF Link", "NO BLACKOUT", ACCENT_OK);
            }
        },
    );
    if orb_cmp_clicked {
        hud.hmi.orbit_sec.set_compact(!orb_is_cmp);
    }
    persist_win(
        live_settings,
        "orbit_info",
        hud.win_orbit_info,
        hud.col_orbit_info,
        orb_rect,
        [orb_w, orb_h],
        screen,
        &mut layout_dirty,
    );

    // Phase 5 Spacecraft Systems floating windows (navball-safe bays at 1536x864 and 1920x1080)
    let sys_w = 208.0_f32;
    let sys_right_x = (screen.right() - sys_w - 10.0).max(screen.left() + 10.0);
    let expanded_bay_w = if screen.width() >= 1800.0 { 680.0_f32 } else { 556.0_f32 };

    // 9. Propellant & Cryo (Phase 14a.4 collapsible P&ID / TELEM / TRENDS / VALVES-FILL)
    let prop_w = if hud.hmi.prop_vp.expanded { expanded_bay_w } else { 352.0_f32 };
    let pc_pos = saved_win_pos(
        live_settings,
        "prop_cryo",
        Pos2::new(screen.left() + 8.0, screen.top() + 38.0),
        [prop_w, 480.0],
        screen,
    );
    let mut prop_cmp_clicked = false;
    let prop_is_cmp = hud.hmi.prop_sec.is_compact();
    let pc_rect = ztheme_window_compact(
        ctx,
        "prop_cryo",
        "Propellant & Cryo",
        &mut hud.win_prop_cryo,
        &mut hud.col_prop_cryo,
        Some((prop_is_cmp, &mut prop_cmp_clicked)),
        pc_pos,
        prop_w,
        screen,
        opacity,
        |ui| {
            crate::hmi_panels::draw_prop_synoptic_pid(ui, flight, &mut hud.hmi, telem.t_s, hud.replay.active);
            let Some(sys) = flight.sim.vehicle_systems_mut() else {
                return;
            };
            let vent_on = sys.propulsion.lox.manual_vent;
            let chill_on = sys.propulsion.chilldown_active;
            let cooler_on = sys.propulsion.cryocooler_equipped && sys.propulsion.cryocooler_enabled;
            let reg_open = sys.propulsion.pressurization.regulator_valve.is_passing();
            let xfeed_on = sys.plumbing.crossfeed_open;
            let is_shift = sys.propulsion.equilibrium_mode == sim::systems::EquilibriumMode::Shifting;
            let q_open = sys.propulsion.rcs_quad_valves.iter().filter(|v| v.is_passing()).count();
            let vf_sum = format!("He:{} Q:{}/4", if reg_open { "OPN" } else { "CLS" }, q_open);
            if crate::synoptics::draw_collapsible_section_header(
                ui,
                "VALVES / FILL",
                &vf_sum,
                &mut hud.hmi.prop_sec.valves_fill,
                ACCENT_ICE,
            ) {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 3.0;
                    if ztheme_btn(ui, "VENT", vent_on, 46.0, 17.0, opacity).clicked() {
                        sys.command_manual_vent(!vent_on);
                    }
                    if ztheme_btn(ui, "CHILL", chill_on, 46.0, 17.0, opacity).clicked() {
                        sys.command_chilldown(!chill_on);
                    }
                    if ztheme_btn(ui, "SETTLE", sys.propulsion.settling_pulse_timer_s > 0.0, 48.0, 17.0, opacity).clicked() {
                        sys.command_settling_pulse(8.0);
                    }
                    if ztheme_btn(ui, if is_shift { "SHFT" } else { "FROZ" }, is_shift, 44.0, 17.0, opacity)
                        .on_hover_text("Toggle CEA Shifting vs Frozen nozzle equilibrium")
                        .clicked()
                    {
                        sys.propulsion.equilibrium_mode = if is_shift {
                            sim::systems::EquilibriumMode::Frozen
                        } else {
                            sim::systems::EquilibriumMode::Shifting
                        };
                    }
                });
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 2.5;
                    if ztheme_btn(ui, "He", reg_open, 25.0, 17.0, opacity).clicked() {
                        sys.set_he_regulator_valve(!reg_open);
                    }
                    if ztheme_btn(ui, "XF", xfeed_on, 25.0, 17.0, opacity)
                        .on_hover_text("Toggle plumbing crossfeed valve")
                        .clicked()
                    {
                        sys.plumbing.set_crossfeed(!xfeed_on);
                    }
                    if ztheme_btn(ui, "CL", cooler_on, 25.0, 17.0, opacity)
                        .on_hover_text("Toggle active cryocooler")
                        .clicked()
                    {
                        sys.set_cryocooler(!cooler_on);
                    }
                    for q in 0..4usize {
                        let is_open = sys.propulsion.rcs_quad_valves[q].is_passing();
                        if ztheme_btn(ui, &format!("Q{q}"), is_open, 25.0, 17.0, opacity).clicked() {
                            sys.set_rcs_quad_valve(q, !is_open);
                        }
                    }
                });
                {
                    let mut ox_v = sys.propulsion.ox_valve_throttle as f32;
                    if crate::synoptics::draw_sharp_slider(ui, "LOX FILL", &mut ox_v, 0.3, 1.0) {
                        sys.propulsion.ox_valve_throttle = ox_v as f64;
                    }
                    let mut fu_v = sys.propulsion.fuel_valve_throttle as f32;
                    if crate::synoptics::draw_sharp_slider(ui, "CH4 FILL", &mut fu_v, 0.3, 1.0) {
                        sys.propulsion.fuel_valve_throttle = fu_v as f64;
                    }
                }
            }
        },
    );
    if prop_cmp_clicked {
        hud.hmi.prop_sec.set_compact(!prop_is_cmp);
    }
    persist_win(
        live_settings,
        "prop_cryo",
        hud.win_prop_cryo,
        hud.col_prop_cryo,
        pc_rect,
        [prop_w, 480.0],
        screen,
        &mut layout_dirty,
    );

    // 10. EPS / Power (Phase 14a.4 collapsible SLD / TELEM / GUARDS / TRENDS / PDU)
    let eps_w = if hud.hmi.elec_vp.expanded { expanded_bay_w } else { 352.0_f32 };
    let eps_default_y = if hud.hmi.elec_vp.expanded { screen.top() + 134.0 } else { screen.top() + 40.0 };
    let eps_pos = saved_win_pos(
        live_settings,
        "eps_power",
        Pos2::new((screen.right() - eps_w - 8.0).max(screen.left() + 8.0), eps_default_y),
        [eps_w, 420.0],
        screen,
    );
    let mut eps_cmp_clicked = false;
    let eps_is_cmp = hud.hmi.eps_sec.is_compact();
    let eps_rect = ztheme_window_compact(
        ctx,
        "eps_power",
        "EPS / Power",
        &mut hud.win_eps_power,
        &mut hud.col_eps_power,
        Some((eps_is_cmp, &mut eps_cmp_clicked)),
        eps_pos,
        eps_w,
        screen,
        opacity,
        |ui| {
            crate::hmi_panels::draw_elec_synoptic_sld(ui, flight, &mut hud.hmi, telem.t_s, hud.replay.active);
            let Some(sys) = flight.sim.vehicle_systems_mut() else {
                return;
            };
            let row1 = [
                (sim::systems::PowerBranchId::Avionics, "AVN"),
                (sim::systems::PowerBranchId::Comms, "COM"),
                (sim::systems::PowerBranchId::Heaters, "HTR"),
                (sim::systems::PowerBranchId::NavTrn, "TRN"),
            ];
            let row2 = [
                (sim::systems::PowerBranchId::Cryocooler, "CRYO"),
                (sim::systems::PowerBranchId::Payload, "PLD"),
                (sim::systems::PowerBranchId::BusTie, "TIE"),
            ];
            let closed_cnt = row1
                .iter()
                .chain(row2.iter())
                .filter(|&&(id, _)| sys.eps.breakers.get(&id).map(|b| b.closed).unwrap_or(false))
                .count();
            let tripped_cnt = row1
                .iter()
                .chain(row2.iter())
                .filter(|&&(id, _)| {
                    sys.eps
                        .breakers
                        .get(&id)
                        .map(|b| b.auto_shed || b.fuse != sim::systems::FuseState::Intact)
                        .unwrap_or(false)
                })
                .count();
            let pdu_sum = if tripped_cnt > 0 {
                format!("{closed_cnt}/7 CLS  {tripped_cnt} TRIP")
            } else {
                format!("{closed_cnt}/7 CLS")
            };
            let pdu_accent = if tripped_cnt > 0 { ACCENT_ERR } else { ACCENT_OK };
            if crate::synoptics::draw_collapsible_section_header(
                ui,
                "PDU",
                &pdu_sum,
                &mut hud.hmi.eps_sec.pdu,
                pdu_accent,
            ) {
                let avail = (ui.available_width() - 4.0).max(220.0);
                let bw4 = ((avail - 9.0) / 4.0).clamp(54.0, 128.0);
                let bw3 = ((avail - 6.0) / 3.0).clamp(72.0, 172.0);
                let mut draw_breaker_row = |ui: &mut Ui, items: &[(sim::systems::PowerBranchId, &str)], bw: f32| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 3.0;
                        for &(id, lbl) in items {
                            let (closed, tripped) = sys
                                .eps
                                .breakers
                                .get(&id)
                                .map(|b| (b.closed, b.auto_shed || b.fuse != sim::systems::FuseState::Intact))
                                .unwrap_or((false, false));
                            let (rect, resp) = ui.allocate_exact_size(Vec2::new(bw, 18.0), Sense::click());
                            let p = ui.painter();
                            let bg = if resp.hovered() { crate::theme::BG_CONTROL_HOVER } else { crate::theme::BG_CONTROL };
                            let border = if tripped { crate::theme::WARN_RED } else if closed { crate::theme::NOM_GREEN } else { crate::theme::BORDER_HAIRLINE };
                            p.rect_filled(rect, CornerRadius::same(2), bg);
                            p.rect_stroke(rect, CornerRadius::same(2), Stroke::new(1.0_f32, border), StrokeKind::Inside);
                            let gr = Rect::from_min_size(Pos2::new(rect.left() + 4.0, rect.center().y - 4.0), Vec2::new(6.0, 8.0));
                            if tripped {
                                p.rect_stroke(gr, CornerRadius::ZERO, Stroke::new(1.0_f32, crate::theme::WARN_RED), StrokeKind::Inside);
                                p.line_segment([gr.left_top(), gr.right_bottom()], Stroke::new(1.1_f32, crate::theme::WARN_RED));
                                p.line_segment([gr.right_top(), gr.left_bottom()], Stroke::new(1.1_f32, crate::theme::WARN_RED));
                            } else if closed {
                                p.rect_filled(gr, CornerRadius::ZERO, crate::theme::NOM_GREEN);
                            } else {
                                p.rect_stroke(gr, CornerRadius::ZERO, Stroke::new(1.0_f32, crate::theme::DIM_NEUTRAL), StrokeKind::Inside);
                            }
                            p.text(
                                Pos2::new(gr.right() + 4.0, rect.center().y),
                                Align2::LEFT_CENTER,
                                lbl,
                                FontId::monospace(8.5),
                                if tripped { crate::theme::WARN_RED } else if closed { crate::theme::LABEL_WHITE } else { crate::theme::TEXT_SECONDARY },
                            );
                            if resp.clicked() {
                                sys.set_breaker(id, !closed);
                            }
                        }
                    });
                };
                draw_breaker_row(ui, &row1, bw4);
                ui.add_space(2.0);
                draw_breaker_row(ui, &row2, bw3);
                ui.add_space(4.0);
            }
        },
    );
    if eps_cmp_clicked {
        hud.hmi.eps_sec.set_compact(!eps_is_cmp);
    }
    persist_win(
        live_settings,
        "eps_power",
        hud.win_eps_power,
        hud.col_eps_power,
        eps_rect,
        [eps_w, 420.0],
        screen,
        &mut layout_dirty,
    );

    // 11. Thermal (TCS)
    let th_pos = saved_win_pos(
        live_settings,
        "thermal_tcs",
        Pos2::new(sys_right_x, screen.top() + 46.0),
        [sys_w, 336.0],
        screen,
    );
    let th_rect = ztheme_window(
        ctx,
        "thermal_tcs",
        "Thermal (TCS)",
        &mut hud.win_thermal_tcs,
        &mut hud.col_thermal_tcs,
        th_pos,
        sys_w,
        screen,
        opacity,
        |ui| {
            let Some(sys) = flight.sim.vehicle_systems() else {
                kv_row(ui, "Status", "DISABLED", TEXT_DIM);
                return;
            };
            kv_row(
                ui,
                "Rad / Louver",
                &format!("{:.0}% · {:.0}% dmg", sys.thermal.radiator_louver_open * 100.0, sys.thermal.radiator_damage_frac * 100.0),
                if sys.thermal.radiator_damage_frac > 0.05 { ACCENT_WARN } else { ACCENT_OK },
            );
            kv_row(
                ui,
                "Heaters / Moon",
                &format!("{:.0}W · {:.0}K", sys.thermal.total_heater_w, sys.thermal.lunar_surface_temp_k),
                TEXT_MID,
            );
            if !sys.thermal.faces.is_empty() {
                let t_min = sys.thermal.faces.iter().map(|f| f.temp_k).fold(f64::INFINITY, f64::min);
                let t_max = sys.thermal.faces.iter().map(|f| f.temp_k).fold(0.0_f64, f64::max);
                kv_row(
                    ui,
                    "MLI Min/Max",
                    &format!("{:.0} / {:.0} K", t_min, t_max),
                    if t_max > 380.0 || t_min < 120.0 { ACCENT_WARN } else { ACCENT_ICE },
                );
            }
            if sys.thermal.footpad_cond_q_w.abs() > 0.05 || sys.thermal.dust_coating_frac > 0.005 {
                kv_row(
                    ui,
                    "RegQ / Dust",
                    &format!("{:+.1}W · {:.1}%", sys.thermal.footpad_cond_q_w, sys.thermal.dust_coating_frac * 100.0),
                    TEXT_MID,
                );
            }
            ui.separator();
            for n in &sys.thermal.nodes {
                let col = if n.temp_k > n.max_op_k || n.temp_k < n.min_op_k {
                    ACCENT_ERR
                } else if n.temp_k > n.max_op_k - 10.0 || n.temp_k < n.min_op_k + 6.0 {
                    ACCENT_WARN
                } else {
                    TEXT_HI
                };
                let ht = if n.heater_on { "HT" } else { "--" };
                kv_row(
                    ui,
                    &format!("{ht} {}", n.id.short_label()),
                    &format!("{:6.1}K {:+4.0}W", n.temp_k, n.net_q_w),
                    col,
                );
            }
        },
    );
    persist_win(
        live_settings,
        "thermal_tcs",
        hud.win_thermal_tcs,
        hud.col_thermal_tcs,
        th_rect,
        [sys_w, 336.0],
        screen,
        &mut layout_dirty,
    );

    // 12. Comms & Systems (Phase 14a.4 collapsible RF / LINK / TRENDS / FAULT INJ + 45-deg hazard border)
    let cm_w = if hud.hmi.comm_vp.expanded { expanded_bay_w } else { 352.0_f32 };
    let cm_default_x = (screen.right() - cm_w - 8.0).max(screen.left() + 8.0);
    let cm_default_y = if hud.hmi.comm_vp.expanded { screen.top() + 134.0 } else { screen.top() + 40.0 };
    let cm_pos = saved_win_pos(
        live_settings,
        "comms_sys",
        Pos2::new(cm_default_x, cm_default_y),
        [cm_w, 400.0],
        screen,
    );
    let mut cm_cmp_clicked = false;
    hud.hmi.comm_sec.fault_inj = hud.comms_fault_drawer_open;
    let cm_is_cmp = hud.hmi.comm_sec.is_compact();
    let cm_rect = ztheme_window_compact(
        ctx,
        "comms_sys",
        "Comms & Systems",
        &mut hud.win_comms_sys,
        &mut hud.col_comms_sys,
        Some((cm_is_cmp, &mut cm_cmp_clicked)),
        cm_pos,
        cm_w,
        screen,
        opacity,
        |ui| {
            crate::hmi_panels::draw_comms_synoptic(ui, flight, &mut hud.hmi, telem.t_s, hud.replay.active);
            let Some(sys) = flight.sim.vehicle_systems_mut() else {
                return;
            };
            if crate::synoptics::draw_collapsible_section_header(
                ui,
                "FAULT INJ",
                "TEST BENCH",
                &mut hud.comms_fault_drawer_open,
                crate::theme::HAZARD_YELLOW,
            ) {
                ui.add_space(2.0);
                let fi_resp = Frame::NONE
                    .fill(crate::theme::BG_PANEL)
                    .inner_margin(Margin::symmetric(8, 6))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 3.0;
                            if ztheme_btn(ui, "RCS Q0", false, 64.0, 16.0, opacity).clicked() {
                                sys.inject_fault(sim::systems::FaultCommand::RcsQuadStuckOpen(0));
                            }
                            if ztheme_btn(ui, "Leak Q1", false, 64.0, 16.0, opacity).clicked() {
                                sys.inject_fault(sim::systems::FaultCommand::LatchValveLeak(1));
                            }
                            if ztheme_btn(ui, "BatDrop", false, 68.0, 16.0, opacity).clicked() {
                                sys.inject_fault(sim::systems::FaultCommand::BatteryStringDrop);
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 3.0;
                            if ztheme_btn(ui, "RadDmg", false, 64.0, 16.0, opacity).clicked() {
                                sys.inject_fault(sim::systems::FaultCommand::RadiatorDamage(0.45));
                            }
                            if ztheme_btn(ui, "PRV LOX", false, 64.0, 16.0, opacity).clicked() {
                                sys.inject_fault(sim::systems::FaultCommand::StuckPrvOpen(sim::systems::ResourceId::Lox));
                            }
                            if ztheme_btn(ui, "HGA Jam", false, 68.0, 16.0, opacity).clicked() {
                                sys.inject_fault(sim::systems::FaultCommand::HgaGimbalJam);
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 3.0;
                            if ztheme_btn(ui, "FCC SEU", false, 64.0, 16.0, opacity).clicked() {
                                sys.inject_fault(sim::systems::FaultCommand::FccSeu);
                            }
                            if ztheme_btn(ui, "PipeLk", false, 64.0, 16.0, opacity).clicked() {
                                sys.inject_fault(sim::systems::FaultCommand::PlumbingSegmentLeak(2));
                            }
                            if ztheme_btn(ui, "Microm", false, 68.0, 16.0, opacity).clicked() {
                                sys.inject_fault(sim::systems::FaultCommand::MicrometeoroidHit);
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 3.0;
                            if ztheme_btn(ui, "TRN Out", false, 64.0, 16.0, opacity).clicked() {
                                sys.inject_fault(sim::systems::FaultCommand::SensorDropout(sim::systems::SensorKind::AltimeterTrn));
                            }
                            if ztheme_btn(ui, "Clear All", false, 135.0, 16.0, opacity).clicked() {
                                sys.inject_fault(sim::systems::FaultCommand::ClearAll);
                            }
                        });
                    });
                crate::synoptics::paint_hazard_tape_border(ui.painter(), fi_resp.response.rect, 5.0);
                ui.add_space(4.0);
            }
            hud.hmi.comm_sec.fault_inj = hud.comms_fault_drawer_open;
        },
    );
    if cm_cmp_clicked {
        hud.hmi.comm_sec.set_compact(!cm_is_cmp);
        hud.comms_fault_drawer_open = hud.hmi.comm_sec.fault_inj;
    }
    persist_win(
        live_settings,
        "comms_sys",
        hud.win_comms_sys,
        hud.col_comms_sys,
        cm_rect,
        [cm_w, 400.0],
        screen,
        &mut layout_dirty,
    );

    // 13. Sensor / Camera Feed (live optical/noise/distortion cam + LiDAR/Radar + raw IMU)
    let sf_w = 248.0_f32;
    let sf_pos = saved_win_pos(
        live_settings,
        "sensor_feed",
        Pos2::new(screen.left() + 10.0, screen.top() + 46.0),
        [sf_w, 360.0],
        screen,
    );
    let sf_rect = ztheme_window(
        ctx,
        "sensor_feed",
        "Sensor / Camera Feed",
        &mut hud.win_sensor_feed,
        &mut hud.col_sensor_feed,
        sf_pos,
        sf_w,
        screen,
        opacity,
        |ui| {
            let cams = flight
                .craft_package
                .as_ref()
                .map(|p| p.sensors_profile.cameras.clone())
                .unwrap_or_else(|| sim::craft::SensorsProfileFile::default().cameras);
            if !cams.is_empty() {
                if hud.sensor_feed.selected_camera_idx >= cams.len() {
                    hud.sensor_feed.selected_camera_idx = 0;
                }
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 3.0;
                    let btn_w = ((sf_w - 22.0) / cams.len() as f32).min(74.0);
                    for (idx, cam) in cams.iter().enumerate() {
                        let short = match cam.id.as_str() {
                            "cam_hazard" => "HRN Haz",
                            "cam_scalpss" => "SCALPSS",
                            "cam_lwir_nav" => "LWIR",
                            other => other,
                        };
                        if ztheme_btn(
                            ui,
                            short,
                            idx == hud.sensor_feed.selected_camera_idx,
                            btn_w,
                            17.0,
                            opacity,
                        )
                        .clicked()
                        {
                            hud.sensor_feed.selected_camera_idx = idx;
                            hud.sensor_feed.last_render_frame = u64::MAX;
                        }
                    }
                });
                let prof = &cams[hud.sensor_feed.selected_camera_idx];
                crate::sensor_feed::update_camera_feed_texture(ctx, &mut hud.sensor_feed, prof, flight);
                if let Some(ref tex) = hud.sensor_feed.texture {
                    let img_w = sf_w - 16.0;
                    let img_h = (img_w * (crate::sensor_feed::FEED_H as f32 / crate::sensor_feed::FEED_W as f32)).round();
                    let (img_r, _) = ui.allocate_exact_size(Vec2::new(img_w, img_h), Sense::hover());
                    ui.painter().image(
                        tex.id(),
                        img_r,
                        Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)),
                        Color32::WHITE,
                    );
                    ui.painter().rect_stroke(
                        img_r,
                        CornerRadius::ZERO,
                        Stroke::new(1.0, ztheme_border()),
                        StrokeKind::Inside,
                    );
                    // Subtle overlay tag on live camera frame
                    let spec_tag = match prof.spectral_mode {
                        sim::craft::CameraSpectralMode::Mono => "MONO",
                        sim::craft::CameraSpectralMode::Rgb => "RGB",
                        sim::craft::CameraSpectralMode::Lwir => "LWIR",
                    };
                    ui.painter().text(
                        img_r.left_top() + Vec2::new(4.0, 3.0),
                        Align2::LEFT_TOP,
                        format!("{} {}x{} {spec_tag}", prof.id, prof.res_w, prof.res_h),
                        FontId::monospace(8.0),
                        Color32::from_rgba_unmultiplied(186, 232, 198, 220),
                    );
                    let status_tag = if hud.sensor_feed.sun_blinded {
                        "SUN BLOOM"
                    } else if hud.sensor_feed.dust_backscatter > 0.2 {
                        "PLUME DUST"
                    } else {
                        "NOMINAL"
                    };
                    let status_col = if hud.sensor_feed.sun_blinded {
                        ACCENT_ERR
                    } else if hud.sensor_feed.dust_backscatter > 0.2 {
                        ACCENT_WARN
                    } else {
                        ACCENT_OK
                    };
                    ui.painter().text(
                        img_r.right_bottom() + Vec2::new(-4.0, -3.0),
                        Align2::RIGHT_BOTTOM,
                        format!("{status_tag} · EVx{:.2}", hud.sensor_feed.last_ev_gain),
                        FontId::monospace(8.0),
                        status_col,
                    );
                }
                kv_row(
                    ui,
                    "Optics",
                    &format!("{:.0}x{:.0}° · k1 {:+.2} · {:.1}µm", prof.hfov_deg, prof.vfov_deg, prof.k1_distortion, prof.pixel_pitch_um),
                    TEXT_MID,
                );
                kv_row(
                    ui,
                    "Detector",
                    &format!("QE {:.0}% · DR {:.0}dB · dk {:.1}e/s", prof.quantum_efficiency * 100.0, prof.dynamic_range_db, hud.sensor_feed.dark_current_e_s),
                    TEXT_MID,
                );
                ui.horizontal(|ui| {
                    let frame_mb = (prof.res_w as f64 * prof.res_h as f64 * 1.5) / 1_048_576.0;
                    if ztheme_btn(
                        ui,
                        &format!("Log Frame -> SSR ({frame_mb:.1} MB)"),
                        false,
                        sf_w - 18.0,
                        17.0,
                        opacity,
                    )
                    .clicked()
                    {
                        if let Some(sys) = flight.sim.vehicle_systems_mut() {
                            let avail = (sys.ssr.capacity_mb - sys.ssr.telemetry_mb).max(0.0);
                            sys.ssr.science_mb = (sys.ssr.science_mb + frame_mb).min(avail);
                            hud.sensor_feed.frames_logged_ssr = hud.sensor_feed.frames_logged_ssr.saturating_add(1);
                        }
                    }
                });
            }
            ui.separator();
            // Live LiDAR / Radar range returns with < 20 m plume-dust dropout indicator
            let range_prof = flight
                .craft_package
                .as_ref()
                .map(|p| p.sensors_profile.range.clone())
                .unwrap_or_default();
            let dust_drop = telem.hat_m < range_prof.dust_dropout_alt_m
                && telem.throttle > range_prof.dust_dropout_throttle;
            if let Some(sys) = flight.sim.vehicle_systems() {
                for rf in &sys.sensors.rangefinders {
                    let (val_str, col) = if dust_drop && rf.id.contains("lidar") {
                        ("DUST DROPOUT".to_owned(), ACCENT_WARN)
                    } else if let Some(rng_m) = rf.slant_range_m.filter(|_| rf.has_return) {
                        (format!("{} ({:.0}°)", fmt_alt_m(rng_m), rf.off_nadir_deg), ACCENT_OK)
                    } else {
                        ("NO RETURN".to_owned(), ACCENT_ERR)
                    };
                    kv_row(ui, &rf.id, &val_str, col);
                }
            }
            ui.separator();
            // Raw IMU gyro/accel telemetry (bias, ARW/VRW, quantization, temp drift, lever-arm accel)
            let imu = crate::sensor_feed::sample_raw_imu(flight);
            kv_row(
                ui,
                "IMU Gyro",
                &format!(
                    "{:+.2} {:+.2} {:+.2} °/s",
                    imu.gyro_rad_s[0].to_degrees(),
                    imu.gyro_rad_s[1].to_degrees(),
                    imu.gyro_rad_s[2].to_degrees(),
                ),
                ACCENT_ICE,
            );
            kv_row(
                ui,
                "IMU Accel",
                &format!("{:+.2} {:+.2} {:+.2} m/s²", imu.accel_m_s2[0], imu.accel_m_s2[1], imu.accel_m_s2[2]),
                TEXT_HI,
            );
            kv_row(
                ui,
                "Lever / Bias",
                &format!(
                    "{:.3} m/s² · {:.2}°/h · {:.0}K",
                    (imu.lever_arm_accel_m_s2[0].hypot(imu.lever_arm_accel_m_s2[1])),
                    imu.bias_deg_hr,
                    imu.temp_k,
                ),
                TEXT_MID,
            );
        },
    );
    persist_win(
        live_settings,
        "sensor_feed",
        hud.win_sensor_feed,
        hud.col_sensor_feed,
        sf_rect,
        [sf_w, 360.0],
        screen,
        &mut layout_dirty,
    );

    // 14. Flight Computer (Strictly locked per craft: NATIVE-FCC / YOCTO-QEMU / YOCTO-COMPAT / AGC-VM)
    let is_yocto_fc = flight
        .sim
        .vehicle_systems()
        .is_some_and(|s| s.flight_computer.backend() == sim::flight_computer::FlightComputerBackend::YoctoLinux);
    let fc_w = if is_yocto_fc { 346.0_f32 } else { 292.0_f32 };
    let fc_pos = saved_win_pos(
        live_settings,
        "flight_computer",
        Pos2::new(screen.right() - fc_w - 10.0, screen.top() + 46.0),
        [fc_w, if is_yocto_fc { 430.0 } else { 320.0 }],
        screen,
    );
    let fc_rect = ztheme_window(
        ctx,
        "flight_computer",
        "Flight Computer",
        &mut hud.win_flight_computer,
        &mut hud.col_flight_computer,
        fc_pos,
        fc_w,
        screen,
        opacity,
        |ui| {
            let Some(sys) = flight.sim.vehicle_systems_mut() else {
                kv_row(ui, "Status", "DISABLED", TEXT_DIM);
                return;
            };
            let cur_b = sys.flight_computer.backend();
            let badge = sys.flight_computer.architecture_badge();
            let badge_col = match cur_b {
                sim::flight_computer::FlightComputerBackend::NativeAutopilot => ACCENT_OK,
                sim::flight_computer::FlightComputerBackend::YoctoLinux => ACCENT_ICE,
                sim::flight_computer::FlightComputerBackend::VintageAsmVm | sim::flight_computer::FlightComputerBackend::YaAgc => ACCENT_WARN,
            };
            let arch_display = if live_settings.hil_bridge_enabled {
                format!("{badge} · HIL")
            } else {
                badge.to_owned()
            };
            kv_row(ui, "Arch (Locked)", &elide_text(&arch_display, 38), badge_col);
            kv_row(ui, "Unit", &elide_text(&sys.flight_computer.name, 36), TEXT_HI);
            kv_row(ui, "Situation", &elide_text(&sys.flight_computer.current_situation, 24), ACCENT_ICE);
            let bus = &sys.flight_computer.bus;
            let fcc_lbl = if bus.active_fcc == 0 { "FCC-A" } else { "FCC-B" };
            kv_row(
                ui,
                "Active / Fail",
                &format!("{fcc_lbl} · {} failovers", bus.failover_count),
                if bus.brownout_fault { ACCENT_ERR } else { ACCENT_OK },
            );
            kv_row(
                ui,
                "VBus Rate/Lat",
                &format!("{:.0} Hz · {:.1} ms · {:.0}% BW", bus.config.packet_rate_hz, bus.last_latency_ms, bus.bandwidth_util_pct),
                TEXT_HI,
            );
            kv_row(
                ui,
                "Pkts / CRC",
                &format!("{} tx · {} err · {} drop", bus.packets_tx, bus.crc_errors, bus.dropped_packets),
                if bus.crc_errors > 0 { ACCENT_WARN } else { TEXT_MID },
            );
            let ekf = &sys.flight_computer.ekf.est;
            let dr_m = ((ekf.pos_mci_m[0] - telem.pos_mci[0]).powi(2)
                + (ekf.pos_mci_m[1] - telem.pos_mci[1]).powi(2)
                + (ekf.pos_mci_m[2] - telem.pos_mci[2]).powi(2))
            .sqrt();
            let ekf_dr = if ekf.updates_st == 0 && ekf.updates_lidar == 0 {
                ekf.pos_sigma_m
            } else {
                dr_m.min(99_999.0)
            };
            kv_row(
                ui,
                "EKF Est vs Truth",
                &format!(
                    "{:.1} m · {}",
                    ekf_dr,
                    if ekf.star_tracker_locked { "ST LOCK" } else { "ST BLIND" }
                ),
                if ekf.star_tracker_locked { ACCENT_OK } else { ACCENT_WARN },
            );
            kv_row(
                ui,
                "EDAC CE / UE",
                &format!(
                    "{} CE · {} UE ({} rbt)",
                    bus.edac.ce_count, bus.edac.ue_count, bus.edac.reboot_count
                ),
                if bus.edac.ue_count > 0 {
                    ACCENT_ERR
                } else if bus.edac.ce_count > 0 {
                    ACCENT_WARN
                } else {
                    TEXT_MID
                },
            );
            ui.horizontal(|ui| {
                let bw = if is_yocto_fc { 142.0 } else { 112.0 };
                if ztheme_btn(ui, "Inject Bus SEU", false, bw, 17.0, opacity).clicked() {
                    sys.flight_computer.bus.inject_seu();
                }
                if ztheme_btn(ui, "Force Failover", false, bw, 17.0, opacity).clicked() {
                    sys.flight_computer.bus.active_fcc = 1 - sys.flight_computer.bus.active_fcc;
                    sys.flight_computer.bus.failover_count = sys.flight_computer.bus.failover_count.saturating_add(1);
                    sys.flight_computer.posix_os.push_log("fcc: manual failover executed");
                }
            });
            ui.separator();
            match cur_b {
                sim::flight_computer::FlightComputerBackend::NativeAutopilot => {
                    kv_row(ui, "Mode", "Rust 6-DOF Guidance + RCAH", ACCENT_OK);
                    kv_row(ui, "Rules Loaded", &format!("{} situation predicates", sys.flight_computer.situations.len()), TEXT_MID);
                }
                sim::flight_computer::FlightComputerBackend::YoctoLinux => {
                    let ysnap = sys.flight_computer.yocto_snapshot.clone();
                    kv_row(
                        ui,
                        "Transport",
                        &elide_text(ysnap.mode.badge(), 30),
                        if ysnap.connected { ACCENT_OK } else { ACCENT_ERR },
                    );
                    kv_row(
                        ui,
                        "vbus-proto v1",
                        &format!(
                            "tx {} · rx {} · crc {} · {}µs",
                            ysnap.frames_tx, ysnap.frames_rx, ysnap.crc_errors, ysnap.rtt_us
                        ),
                        if ysnap.crc_errors > 0 { ACCENT_WARN } else { TEXT_HI },
                    );
                    kv_row(
                        ui,
                        "fswd CPU / WD",
                        &format!(
                            "{:.1}% · up {:.1}s · {}",
                            ysnap.last_cmd.cpu_load_pct,
                            ysnap.last_cmd.uptime_s,
                            if ysnap.last_cmd.watchdog_ok { "WD OK" } else { "WD FAULT" }
                        ),
                        if ysnap.last_cmd.watchdog_ok { ACCENT_ICE } else { ACCENT_ERR },
                    );
                    ui.horizontal(|ui| {
                        let lbl = if hud.yocto_console_open {
                            &format!("v Serial Console ({} · {}@{})", sys.flight_computer.vm_cfg.serial_tty, sys.flight_computer.vm_cfg.active_user(), sys.flight_computer.vm_cfg.hostname)
                        } else {
                            &format!("> Serial Console ({} · {}@{})", sys.flight_computer.vm_cfg.serial_tty, sys.flight_computer.vm_cfg.active_user(), sys.flight_computer.vm_cfg.hostname)
                        };
                        if ztheme_btn(ui, lbl, hud.yocto_console_open, 288.0, 17.0, opacity).clicked() {
                            hud.yocto_console_open = !hud.yocto_console_open;
                        }
                    });
                    if hud.yocto_console_open {
                        let mut queued_cmd: Option<String> = None;
                        let dev_ls = format!("ls {}", sys.flight_computer.vm_cfg.dev_dir);
                        ui.horizontal_wrapped(|ui| {
                            ui.spacing_mut().item_spacing = Vec2::new(3.0, 2.0);
                            for (chip, cmd) in [
                                ("ps", "ps"),
                                ("/dev", dev_ls.as_str()),
                                ("status", "fswctl status"),
                                ("reload", "fswctl reload"),
                                ("dmesg", "dmesg"),
                                ("uptime", "uptime"),
                                ("reboot", "reboot"),
                            ] {
                                if ztheme_btn(ui, chip, false, 45.0, 15.0, opacity).clicked() {
                                    queued_cmd = Some(cmd.to_owned());
                                }
                            }
                        });
                        egui::Frame::new()
                            .fill(Color32::from_rgba_unmultiplied(12, 15, 13, 238))
                            .stroke(Stroke::new(1.0, ztheme_border()))
                            .inner_margin(egui::Margin::symmetric(5, 4))
                            .show(ui, |ui| {
                                egui::ScrollArea::vertical()
                                    .id_salt("yocto_ttyama0_scroll")
                                    .max_height(360.0)
                                    .min_scrolled_height(320.0)
                                    .stick_to_bottom(true)
                                    .show(ui, |ui| {
                                        let lines = sys.flight_computer.yocto_console_lines();
                                        let start = lines.len().saturating_sub(36);
                                        for line in &lines[start..] {
                                            let prompt_prefix = format!("{}@{}", sys.flight_computer.vm_cfg.active_user(), sys.flight_computer.vm_cfg.hostname);
                                            let col = if line.starts_with(&prompt_prefix) || line.starts_with("root@") {
                                                ACCENT_ICE
                                            } else if line.contains("CRC-32") || line.contains("drop") {
                                                ACCENT_WARN
                                            } else {
                                                Color32::from_rgb(164, 214, 172)
                                            };
                                            ui.label(
                                                egui::RichText::new(line)
                                                    .font(FontId::monospace(8.5))
                                                    .color(col),
                                            );
                                        }
                                    });
                            });
                        ui.horizontal(|ui| {
                            ui.label(
                                egui::RichText::new("#")
                                    .font(FontId::monospace(9.5))
                                    .color(ACCENT_ICE),
                            );
                            let resp = ui.add(
                                egui::TextEdit::singleline(&mut hud.yocto_console_input)
                                    .desired_width(222.0)
                                    .font(FontId::monospace(9.0))
                                    .hint_text("ps | ls <dev_dir> | fswctl status"),
                            );
                            let send_clicked = ztheme_btn(ui, "Send", false, 44.0, 17.0, opacity).clicked();
                            if (resp.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter))) || send_clicked {
                                let trimmed = hud.yocto_console_input.trim().to_owned();
                                if !trimmed.is_empty() {
                                    queued_cmd = Some(trimmed);
                                    hud.yocto_console_input.clear();
                                }
                            }
                        });
                        if let Some(cmd) = queued_cmd {
                            sys.flight_computer.send_yocto_console_command(&cmd);
                        }
                    }
                }
                sim::flight_computer::FlightComputerBackend::VintageAsmVm | sim::flight_computer::FlightComputerBackend::YaAgc => {
                    let vm = &sys.flight_computer.vintage_vm;
                    kv_row(
                        ui,
                        "DSKY P/V/N",
                        &format!("P{:02}  V{:02}  N{:02}", vm.dsky_prog, vm.dsky_verb, vm.dsky_noun),
                        ACCENT_OK,
                    );
                    kv_row(ui, "R1 / R2", &format!("{:+06} · {:+06}", vm.dsky_r1, vm.dsky_r2), ACCENT_OK);
                    kv_row(ui, "R3 / Cyc", &format!("{:+06} · {}/{} cyc", vm.dsky_r3, vm.last_cycles_used, vm.cycle_budget), TEXT_HI);
                    kv_row(
                        ui,
                        "Regs A/Z/ROM",
                        &format!("A={:+} Z={} ({}w)", vm.reg_a, vm.reg_z, vm.rom.len()),
                        TEXT_MID,
                    );
                    let alrm = vm
                        .program_alarm
                        .map(|c| format!("ALARM {c:04}"))
                        .unwrap_or_else(|| "NO ALARM".to_owned());
                    kv_row(
                        ui,
                        "Prog Alarm",
                        &alrm,
                        if vm.program_alarm.is_some() { ACCENT_ERR } else { ACCENT_OK },
                    );
                }
            }
        },
    );
    persist_win(
        live_settings,
        "flight_computer",
        hud.win_flight_computer,
        hud.col_flight_computer,
        fc_rect,
        [fc_w, 340.0],
        screen,
        &mut layout_dirty,
    );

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
            ui.painter().rect_filled(r, CornerRadius::ZERO, Color32::from_rgba_unmultiplied(10, 11, 12, 178));
        });

    let modal_w = match hud.pause_subview {
        PauseSubView::Menu => 300.0_f32,
        PauseSubView::Settings => 460.0_f32,
        PauseSubView::Controls => 460.0_f32,
    };

    egui::Window::new("SIM PAUSED")
        .title_bar(false)
        .collapsible(false)
        .resizable(false)
        .anchor(Align2::CENTER_CENTER, Vec2::ZERO)
        .min_width(modal_w)
        .max_width(modal_w)
        .order(egui::Order::Foreground)
        .frame(
            Frame::new()
                .fill(ztheme_body(0.95))
                .stroke(Stroke::new(1.0_f32, ztheme_border_hi()))
                .corner_radius(CornerRadius::same(1))
                .inner_margin(Margin::same(14)),
        )
        .show(ctx, |ui| {
            match hud.pause_subview {
                PauseSubView::Menu => {
                    ui.vertical_centered(|ui| {
                        ui.label(egui::RichText::new("SIM PAUSED").font(FontId::monospace(14.0)).color(TEXT_HI));
                        ui.add_space(10.0);
                        let bw = 252.0_f32;
                        let bh = 28.0_f32;
                        if ztheme_btn(ui, "Resume Flight", true, bw, bh, 0.94).clicked() {
                            hud.pause_modal_open = false;
                            flight.paused = false;
                        }
                        ui.add_space(5.0);
                        if ztheme_btn(ui, "Revert Flight", false, bw, bh, 0.90).clicked() {
                            hud.pause_modal_open = false;
                            *action = HudAction::Restart;
                        }
                        ui.add_space(5.0);
                        if ztheme_btn(ui, "Mission Config / Site Select", false, bw, bh, 0.90).clicked() {
                            hud.pause_modal_open = false;
                            *action = HudAction::OpenSiteSelector;
                        }
                        ui.add_space(5.0);
                        if ztheme_btn(ui, "Settings", false, bw, bh, 0.90).clicked() {
                            hud.pause_subview = PauseSubView::Settings;
                            hud.settings_status = None;
                        }
                        ui.add_space(5.0);
                        if ztheme_btn(ui, "Controls", false, bw, bh, 0.90).clicked() {
                            hud.pause_subview = PauseSubView::Controls;
                        }
                        ui.add_space(5.0);
                        if ztheme_btn(ui, "Quit to Title", false, bw, bh, 0.90).clicked() {
                            hud.pause_modal_open = false;
                            *action = HudAction::ReturnToMenu;
                        }
                    });
                }
                PauseSubView::Settings => {
                    ui.horizontal(|ui| {
                        ui.label(egui::RichText::new("LIVE SETTINGS").font(FontId::monospace(13.0)).color(TEXT_HI));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ztheme_btn(ui, "< Back", false, 60.0, 20.0, 0.90).clicked() {
                                hud.pause_subview = PauseSubView::Menu;
                            }
                        });
                    });
                    ui.separator();

                    ui.horizontal(|ui| {
                        ui.label("Quality Tier:");
                        for (t, lbl) in [
                            (QualityTier::Low, "Low"),
                            (QualityTier::Medium, "Med"),
                            (QualityTier::High, "High"),
                            (QualityTier::Ultra, "Ultra"),
                        ] {
                            if ztheme_btn(ui, lbl, live_settings.quality_tier == t, 48.0, 20.0, 0.90).clicked() {
                                live_settings.quality_tier = t;
                            }
                        }
                    });
                    ui.horizontal(|ui| {
                        ui.label("Display Mode:");
                        if ztheme_btn(ui, "Borderless", live_settings.borderless_fullscreen, 96.0, 20.0, 0.90).clicked() {
                            live_settings.borderless_fullscreen = true;
                        }
                        if ztheme_btn(ui, "Windowed", !live_settings.borderless_fullscreen, 84.0, 20.0, 0.90).clicked() {
                            live_settings.borderless_fullscreen = false;
                        }
                    });
                    ui.add(Slider::new(&mut live_settings.render_scale, 0.50..=1.25).text("Render Scale"));
                    ui.add(Slider::new(&mut live_settings.terrain_lod_scale, 0.50..=1.50).text("Terrain LOD"));
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut live_settings.vsync, "VSync");
                        ui.label("FPS Cap:");
                        for cap in [30u32, 60, 120, 0] {
                            let lbl = if cap == 0 { "Unl".to_string() } else { format!("{cap}") };
                            if ztheme_btn(ui, &lbl, live_settings.fps_cap == cap, 36.0, 19.0, 0.90).clicked() {
                                live_settings.fps_cap = cap;
                            }
                        }
                    });
                    ui.add(Slider::new(&mut live_settings.hud_scale, 0.80..=1.25).text("HUD Scale"));
                    ui.add(Slider::new(&mut live_settings.glass_opacity, 0.45..=0.95).text("Panel Opacity"));
                    ui.add(Slider::new(&mut live_settings.camera_fov_deg, 30.0..=75.0).text("Camera FOV (°)"));
                    ui.add(Slider::new(&mut live_settings.mouse_sensitivity, 0.30..=2.50).text("Mouse Sensitivity"));
                    ui.checkbox(&mut live_settings.invert_y, "Invert Camera Y");
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut live_settings.fx_psi_dust, "PSI Dust");
                        ui.checkbox(&mut live_settings.fx_shadows, "Shadows");
                        ui.checkbox(&mut live_settings.fx_bloom, "Bloom");
                        ui.checkbox(&mut live_settings.auto_ev, "Auto-EV");
                    });
                    ui.add(Slider::new(&mut live_settings.ev_trim, -2.0..=2.0).text("EV Trim (stops)"));
                    ui.horizontal(|ui| {
                        ui.label("Clock Default:");
                        if ztheme_btn(ui, "MET", !live_settings.clock_default_utc, 48.0, 20.0, 0.90).clicked() {
                            live_settings.clock_default_utc = false;
                            hud.show_utc = false;
                        }
                        if ztheme_btn(ui, "UTC", live_settings.clock_default_utc, 48.0, 20.0, 0.90).clicked() {
                            live_settings.clock_default_utc = true;
                            hud.show_utc = true;
                        }
                    });
                    ui.horizontal(|ui| {
                        ui.label("Realism:");
                        for preset in sim::systems::RealismPreset::ALL {
                            if ztheme_btn(
                                ui,
                                preset.label(),
                                live_settings.realism_preset == preset,
                                72.0,
                                20.0,
                                0.90,
                            )
                            .on_hover_text(preset.description())
                            .clicked()
                            {
                                live_settings.realism_preset = preset;
                            }
                        }
                    });
                    ui.separator();
                    ui.label(egui::RichText::new("Audio Mixer (live — orbital music + RCS/VR900 SFX)").font(FontId::monospace(9.0)).color(ACCENT_OK));
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut live_settings.audio_muted, "Mute");
                        ui.spacing_mut().slider_width = 82.0;
                        ui.add(Slider::new(&mut live_settings.audio_master, 0.0..=1.0).text("Mst"));
                        ui.add(Slider::new(&mut live_settings.audio_music, 0.0..=1.0).text("Mus"));
                        ui.add(Slider::new(&mut live_settings.audio_sfx, 0.0..=1.0).text("SFX"));
                    });

                    ui.separator();
                    ui.horizontal(|ui| {
                        if ztheme_btn(ui, "Apply & Save", true, 114.0, 24.0, 0.94).clicked() {
                            *live_settings = live_settings.clamped();
                            match live_settings.save_to_disk() {
                                Ok(p) => hud.settings_status = Some(format!("Saved {}", p.file_name().unwrap_or_default().to_string_lossy())),
                                Err(e) => hud.settings_status = Some(format!("Save error: {e}")),
                            }
                        }
                        if ztheme_btn(ui, "Reset Defaults", false, 114.0, 24.0, 0.90).clicked() {
                            *live_settings = LiveSimSettings::default();
                            hud.show_utc = live_settings.clock_default_utc;
                            hud.settings_status = Some("Defaults restored".into());
                        }
                    });
                    if let Some(ref st) = hud.settings_status {
                        ui.label(egui::RichText::new(st).font(FontId::monospace(9.5)).color(ACCENT_OK));
                    }
                }
                PauseSubView::Controls => {
                    ui.horizontal(|ui| {
                        ui.label(egui::RichText::new("FLIGHT CONTROLS").font(FontId::monospace(13.0)).color(TEXT_HI));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ztheme_btn(ui, "< Back", false, 60.0, 20.0, 0.90).clicked() {
                                hud.pause_subview = PauseSubView::Menu;
                            }
                        });
                    });
                    ui.separator();
                    kv_row(ui, "Attitude (RCAH)", "W/S Pitch · A/D Yaw · Q/E Roll", TEXT_HI);
                    kv_row(ui, "Throttle", "Shift Up · Ctrl Dn · Z 100% · X Cut", TEXT_HI);
                    kv_row(ui, "Systems", "T RCAH · F Hold Inv · R RCS", ACCENT_OK);
                    kv_row(ui, "RCS Translate", "H/N Fwd/Bk · I/K Dn/Up · J/L L/R", TEXT_HI);
                    kv_row(ui, "Map View", "M Map View · Tab Moon/Craft Focus", ACCENT_ICE);
                    kv_row(ui, "Free Camera", "RMB Orbit · MMB Pan · 2xMMB CG · Scroll", ACCENT_ICE);
                    kv_row(ui, "Time Warp", ",/. Rails · Alt+,/. Phys(4x) · / 1x · Space/P", ACCENT_WARN);
                    kv_row(ui, "Debug / UI", "F6 Force · F7 Thermal · F8 Gizmos · F2 HUD · Esc", TEXT_MID);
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
        let lat = 7.5_f64.to_radians();
        let lon = (-58.9_f64).to_radians();
        let up = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()).normalize();
        let north = (DVec3::Y - up * up.y).normalize();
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
        let lat = 7.5_f64.to_radians();
        let lon = (-58.9_f64).to_radians();
        let up = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()).normalize();
        let north = (DVec3::Y - up * up.y).normalize();
        let pos_mci = (up * 1_752_000.0).to_array();
        let vel_mci = (north * 1650.0).to_array();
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
        // Also verify 5-token Mission Config string never falls back to a hardcoded date.
        let s5 = format_full_utc("1969-07-20 20:05 UTC", 12.0);
        assert_eq!(s5, "1969-07-20 20:05:12 UTC");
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

    #[test]
    fn km_and_m_altimeter_drum_formatting() {
        // KM mode: ALL integer km digits in 6 full-size boxes, zero trailing sub-drum!
        assert_eq!(format_altimeter_drum(1_374_000.0), ("001374".into(), None, "KM"));
        assert_eq!(format_altimeter_drum(3_234_800.0), ("003234".into(), None, "KM"));
        assert_eq!(format_altimeter_drum(4_682_900.0), ("004682".into(), None, "KM"));
        assert_eq!(format_altimeter_drum(120_000.0), ("000120".into(), None, "KM"));
        // M mode: 6 integer meter boxes + tenths sub-drum!
        assert_eq!(format_altimeter_drum(1_348.7), ("001348".into(), Some(7), "M"));
        assert_eq!(format_altimeter_drum(13_870.4), ("013870".into(), Some(4), "M"));
    }

    #[test]
    fn fmt_alt_unifies_km_at_10km() {
        assert_eq!(fmt_alt_m(91_717.0), "91.72 km");
        assert_eq!(fmt_alt_m(99_818.8), "99.82 km");
        assert_eq!(fmt_alt_m(110_380.0), "110.38 km");
        assert_eq!(fmt_alt_m(13_870.0), "13.87 km");
        assert_eq!(fmt_alt_m(9_999.4), "9999.4 m");
    }

    #[test]
    fn viewport_clamping_across_100_125_150_dpi() {
        let win = [194.0_f32, 160.0_f32];
        for (dpi_label, w, h) in [
            ("100% 1080p", 1920.0_f32, 1080.0_f32),
            ("125% 1080p", 1536.0_f32, 864.0_f32),
            ("150% 1080p", 1280.0_f32, 720.0_f32),
        ] {
            let screen = Rect::from_min_size(Pos2::ZERO, Vec2::new(w, h));
            let p_hi = clamp_window_pos([2400.0, 1400.0], win, screen);
            assert!(
                p_hi.x >= 0.0 && p_hi.x + win[0] <= w + 1e-3 && p_hi.y >= 0.0 && p_hi.y + win[1] <= h + 1e-3,
                "{dpi_label}: overflow pos {:?} not clamped inside {w}x{h}",
                p_hi
            );
            let p_lo = clamp_window_pos([-120.0, -50.0], win, screen);
            assert_eq!(p_lo, Pos2::ZERO, "{dpi_label}: negative pos must clamp to (0,0)");
        }
    }

    #[test]
    fn phase5_systems_windows_clamp_and_do_not_overlap_at_125dpi() {
        let sys_w = 208.0_f32;
        let win_sizes = [
            ("prop_cryo", [sys_w, 300.0_f32]),
            ("eps_power", [sys_w, 240.0_f32]),
            ("thermal_tcs", [sys_w, 315.0_f32]),
            ("comms_sys", [sys_w, 300.0_f32]),
        ];
        for (label, w, h) in [
            ("100% 1080p", 1920.0_f32, 1080.0_f32),
            ("125% 1080p", 1536.0_f32, 864.0_f32),
            ("150% 1080p", 1280.0_f32, 720.0_f32),
        ] {
            let screen = Rect::from_min_size(Pos2::ZERO, Vec2::new(w, h));
            for &(name, sz) in &win_sizes {
                let p_hi = clamp_window_pos([3000.0, 2000.0], sz, screen);
                assert!(
                    p_hi.x >= 0.0 && p_hi.x + sz[0] <= w + 1e-3 && p_hi.y >= 0.0 && p_hi.y + sz[1] <= h + 1e-3,
                    "{label} {name}: overflow pos {:?} not clamped",
                    p_hi
                );
            }
        }
        let s125 = Rect::from_min_size(Pos2::ZERO, Vec2::new(1536.0, 864.0));
        let rx = (s125.right() - sys_w - 10.0).max(s125.left() + 10.0);
        let rects = [
            Rect::from_min_size(Pos2::new(10.0, 46.0), Vec2::new(sys_w, 300.0)),
            Rect::from_min_size(Pos2::new(10.0, 368.0), Vec2::new(sys_w, 240.0)),
            Rect::from_min_size(Pos2::new(rx, 46.0), Vec2::new(sys_w, 315.0)),
            Rect::from_min_size(Pos2::new(rx, 382.0), Vec2::new(sys_w, 300.0)),
        ];
        for i in 0..rects.len() {
            assert!(s125.contains_rect(rects[i]), "window {i} outside 1536x864");
            for j in (i + 1)..rects.len() {
                assert!(!rects[i].intersects(rects[j]), "windows {i} and {j} overlap");
            }
        }
    }

    #[test]
    fn elide_text_prevents_harsh_clipping() {
        assert_eq!(elide_text("Reiner Gamma (Oceanus Procellarum)", 16), "Reiner Gamma…");
        assert_eq!(elide_text("Nobile Rim", 16), "Nobile Rim");
    }

    #[test]
    fn deltav_uses_real_dry_mass_and_gimbal_cosine_not_tilt() {
        let dv_zero_gimbal = compute_deltav_stats(1094.0, 1.0, 0.0, 0.0);
        assert!((dv_zero_gimbal.dry_kg - 940.0).abs() < 1e-6);
        assert!((dv_zero_gimbal.cosine_factor - 1.0).abs() < 1e-9);
        assert!((dv_zero_gimbal.ideal_dv_mps - dv_zero_gimbal.effective_dv_mps).abs() < 1e-6);
        // Even at max 5-deg TVC gimbal, cosine factor is ~0.9962 (never 0.353 from vehicle pitch!).
        let dv_5deg = compute_deltav_stats(1094.0, 0.5, 5.0_f64.to_radians(), 0.0);
        assert!(dv_5deg.cosine_factor > 0.995 && dv_5deg.cosine_factor < 0.997);
        assert!(
            (dv_5deg.burn_time_live_s.unwrap() - 2.0 * dv_5deg.burn_time_full_s).abs() < 1e-4,
            "50% throttle live burn time must equal 2x full-thrust burn time"
        );
    }

    #[test]
    fn navball_and_craft_frame_match_upright_and_orbital_retrograde() {
        use sim::pdi_sim::{PdiDescentSim, SimStartSituation};
        use sim::terrain_eval::{AnalyticHeightProvider, TerrainEval};

        // 1. Orbital spawn (Tilt = 90.0 deg, NavBall 0 deg pitch on RET horizon):
        //    3D lander thrust axis (+body_up) must point horizontally retrograde (-vel_hat),
        //    and the 3D render transform [body_east, body_up, -body_north] must be strictly
        //    right-handed (det = +1) so hull decals read left-to-right.
        let te = TerrainEval::new(AnalyticHeightProvider { base_height_m: 0.0 }, 7.5, 301.1, 8);
        let sim_orb = PdiDescentSim::new_with_situation(
            7.5,
            301.1,
            SimStartSituation::Orbit {
                apolune_alt_m: 1_380_000.0,
                perilune_alt_m: 1_374_000.0,
                inclination_deg: 28.5,
            },
            te,
            vec![],
        );
        let t = sim_orb.last_telem;
        assert!((t.tilt_deg - 90.0).abs() < 0.2, "expected 90 deg orbital tilt, got {}", t.tilt_deg);
        let (b_east, b_north, b_up) = crate::flight::pose_basis_from_quat(t.quat_body_to_mci);
        let e = DVec3::from_array(b_east);
        let n = DVec3::from_array(b_north);
        let u = DVec3::from_array(b_up);
        let det_render = glam::DMat3::from_cols(e, u, -n).determinant();
        assert!(
            (det_render - 1.0).abs() < 1e-6,
            "3D craft frame must be right-handed (+1) so decals are never mirrored, got det={det_render}"
        );
        let r_hat = DVec3::from_array(t.pos_mci).normalize();
        let v_hat = DVec3::from_array(t.vel_mci).normalize();
        assert!(
            u.dot(-v_hat) > 0.999,
            "3D lander nose (+body_up) must point retrograde (-v_hat) when Tilt=90 deg, dot={}",
            u.dot(-v_hat)
        );
        assert!(
            u.dot(r_hat).abs() < 1e-3,
            "3D lander must be horizontal (perpendicular to local vertical) when Tilt=90 deg, dot={}",
            u.dot(r_hat)
        );
        let basis = compute_navball_basis(t.pos_mci, t.vel_mci, t.quat_body_to_mci);
        assert!(
            basis.enu_up.y > 0.999 && basis.enu_up.z.abs() < 1e-3,
            "NavBall horizon must match 0 deg pitch (sky +Y on top), got {:?}",
            basis.enu_up
        );
        let pg = basis.prograde.expect("orbital prograde");
        assert!(
            pg.z < -0.999,
            "NavBall retrograde marker (-prograde) must sit dead-center on nose (+Z), got prograde={:?}",
            pg
        );

        // 2. Upright landed spawn (Tilt = 0 deg): +body_up must point straight along local radial +r_hat.
        let te2 = TerrainEval::new(AnalyticHeightProvider { base_height_m: 0.0 }, 7.5, 301.1, 8);
        let sim_land = PdiDescentSim::new_with_situation(7.5, 301.1, SimStartSituation::Landed, te2, vec![]);
        let tl = sim_land.last_telem;
        let (le, ln, lu) = crate::flight::pose_basis_from_quat(tl.quat_body_to_mci);
        let det_land = glam::DMat3::from_cols(DVec3::from_array(le), DVec3::from_array(lu), -DVec3::from_array(ln)).determinant();
        assert!((det_land - 1.0).abs() < 1e-6, "landed craft frame must be right-handed (+1), got {det_land}");
        let r_land = DVec3::from_array(tl.pos_mci).normalize();
        assert!(
            DVec3::from_array(lu).dot(r_land) > 0.999,
            "upright lander +body_up must align with local radial up"
        );
        let basis_land = compute_navball_basis(tl.pos_mci, [0.0; 3], tl.quat_body_to_mci);
        assert!(
            basis_land.enu_up.z > 0.999,
            "upright NavBall must place zenith (+Z) dead-center, got {:?}",
            basis_land.enu_up
        );
    }

    #[test]
    fn viewport_mouse_orbit_pan_zoom_works_in_flight_and_map_view_and_ignores_overlay_windows() {
        let ctx = egui::Context::default();
        let mut cam = crate::flight::FlightCamera::default();
        let mut hud = HudState::default();
        let settings = LiveSimSettings::default();
        let screen = Rect::from_min_size(Pos2::ZERO, Vec2::new(1536.0, 864.0));

        let step = |cam: &mut crate::flight::FlightCamera,
                    hud: &mut HudState,
                    time: f64,
                    events: Vec<egui::Event>| {
            let mut raw = egui::RawInput::default();
            raw.screen_rect = Some(screen);
            raw.time = Some(time);
            raw.events = events;
            let _ = ctx.run(raw, |ctx| {
                egui::CentralPanel::default()
                    .frame(egui::Frame::NONE)
                    .show(ctx, |ui| {
                        process_viewport_pointer_input(ctx, ui.layer_id(), cam, hud, &settings);
                    });
                // Overlay window occupying top-left (10..210, 10..150)
                egui::Window::new("Overlay")
                    .fixed_pos(Pos2::new(10.0, 10.0))
                    .show(ctx, |ui| {
                        ui.allocate_exact_size(Vec2::new(180.0, 120.0), Sense::hover());
                    });
            });
        };

        // Frame 0: settle overlay window layer bounds.
        step(&mut cam, &mut hud, 0.0, vec![]);

        // 1. Flight View RMB drag on empty viewport (800, 400 -> 860, 430) must orbit camera.
        let orient0 = cam.orient;
        step(
            &mut cam,
            &mut hud,
            0.05,
            vec![
                egui::Event::PointerMoved(Pos2::new(800.0, 400.0)),
                egui::Event::PointerButton {
                    pos: Pos2::new(800.0, 400.0),
                    button: egui::PointerButton::Secondary,
                    pressed: true,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
        step(&mut cam, &mut hud, 0.10, vec![egui::Event::PointerMoved(Pos2::new(860.0, 430.0))]);
        step(
            &mut cam,
            &mut hud,
            0.15,
            vec![egui::Event::PointerButton {
                pos: Pos2::new(860.0, 430.0),
                button: egui::PointerButton::Secondary,
                pressed: false,
                modifiers: egui::Modifiers::NONE,
            }],
        );
        assert!(cam.user_override, "RMB orbit must engage user_override");
        assert!(
            cam.orient.angle_between(orient0) > 0.05,
            "RMB drag on viewport must orbit FlightCamera"
        );

        // 2. Flight View MMB drag on empty viewport must pan camera pivot.
        step(
            &mut cam,
            &mut hud,
            0.20,
            vec![
                egui::Event::PointerMoved(Pos2::new(800.0, 400.0)),
                egui::Event::PointerButton {
                    pos: Pos2::new(800.0, 400.0),
                    button: egui::PointerButton::Middle,
                    pressed: true,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
        step(&mut cam, &mut hud, 0.25, vec![egui::Event::PointerMoved(Pos2::new(850.0, 370.0))]);
        step(
            &mut cam,
            &mut hud,
            0.30,
            vec![egui::Event::PointerButton {
                pos: Pos2::new(850.0, 370.0),
                button: egui::PointerButton::Middle,
                pressed: false,
                modifiers: egui::Modifiers::NONE,
            }],
        );
        let pan_len = (cam.pan_enu[0].powi(2) + cam.pan_enu[1].powi(2) + cam.pan_enu[2].powi(2)).sqrt();
        assert!(pan_len > 0.1, "MMB drag on viewport must pan FlightCamera, pan_len={pan_len}");

        // 3. Flight View scroll wheel on empty viewport must zoom.
        let dist0 = cam.distance_m;
        step(
            &mut cam,
            &mut hud,
            0.35,
            vec![
                egui::Event::PointerMoved(Pos2::new(800.0, 400.0)),
                egui::Event::MouseWheel {
                    unit: egui::MouseWheelUnit::Point,
                    delta: Vec2::new(0.0, 120.0),
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
        assert!(
            (cam.distance_m - dist0).abs() > 0.5,
            "Scroll wheel on viewport must zoom FlightCamera ({dist0} -> {})",
            cam.distance_m
        );

        // 4. RMB drag starting on top of overlay window (80, 60) must NOT orbit camera!
        let orient_before_ui = cam.orient;
        step(
            &mut cam,
            &mut hud,
            0.40,
            vec![
                egui::Event::PointerMoved(Pos2::new(80.0, 60.0)),
                egui::Event::PointerButton {
                    pos: Pos2::new(80.0, 60.0),
                    button: egui::PointerButton::Secondary,
                    pressed: true,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
        step(&mut cam, &mut hud, 0.45, vec![egui::Event::PointerMoved(Pos2::new(140.0, 100.0))]);
        step(
            &mut cam,
            &mut hud,
            0.50,
            vec![egui::Event::PointerButton {
                pos: Pos2::new(140.0, 100.0),
                button: egui::PointerButton::Secondary,
                pressed: false,
                modifiers: egui::Modifiers::NONE,
            }],
        );
        assert!(
            cam.orient.angle_between(orient_before_ui) < 1e-6,
            "RMB drag starting on overlay HUD window must not move camera"
        );

        // 5. Map View RMB drag & scroll wheel on empty viewport must orbit and zoom MapViewState!
        hud.map_view.active = true;
        let yaw0 = hud.map_view.yaw_deg;
        let pitch0 = hud.map_view.pitch_deg;
        let mdist0 = hud.map_view.distance_m;
        step(
            &mut cam,
            &mut hud,
            0.55,
            vec![
                egui::Event::PointerMoved(Pos2::new(800.0, 400.0)),
                egui::Event::PointerButton {
                    pos: Pos2::new(800.0, 400.0),
                    button: egui::PointerButton::Secondary,
                    pressed: true,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
        step(&mut cam, &mut hud, 0.60, vec![egui::Event::PointerMoved(Pos2::new(880.0, 440.0))]);
        step(
            &mut cam,
            &mut hud,
            0.65,
            vec![
                egui::Event::PointerButton {
                    pos: Pos2::new(880.0, 440.0),
                    button: egui::PointerButton::Secondary,
                    pressed: false,
                    modifiers: egui::Modifiers::NONE,
                },
                egui::Event::MouseWheel {
                    unit: egui::MouseWheelUnit::Point,
                    delta: Vec2::new(0.0, 120.0),
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
        assert!(
            (hud.map_view.yaw_deg - yaw0).abs() > 1.0 && (hud.map_view.pitch_deg - pitch0).abs() > 1.0,
            "Map View RMB drag must orbit (yaw {yaw0}->{}, pitch {pitch0}->{})",
            hud.map_view.yaw_deg,
            hud.map_view.pitch_deg
        );
        assert!(
            (hud.map_view.distance_m - mdist0).abs() > 100_000.0,
            "Map View scroll must zoom ({mdist0} -> {})",
            hud.map_view.distance_m
        );
    }

    #[test]
    fn rmb_short_click_picks_component_without_orbiting_and_drag_orbits_without_picking() {
        let ctx = egui::Context::default();
        let settings = LiveSimSettings::default();
        let mut cam = crate::flight::FlightCamera::default();
        let mut hud = HudState::default();

        let step = |cam: &mut crate::flight::FlightCamera,
                    hud: &mut HudState,
                    time_s: f64,
                    events: Vec<egui::Event>| -> ViewportPointerOutcome {
            let mut raw = egui::RawInput::default();
            raw.screen_rect = Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1536.0, 864.0)));
            raw.time = Some(time_s);
            raw.events = events;
            let mut out = ViewportPointerOutcome::default();
            let _ = ctx.run(raw, |ctx| {
                egui::CentralPanel::default()
                    .frame(Frame::NONE)
                    .show(ctx, |ui| {
                        out = process_viewport_pointer_input(ctx, ui.layer_id(), cam, hud, &settings);
                    });
            });
            out
        };

        // Warmup frame
        let _ = step(&mut cam, &mut hud, 0.0, vec![]);

        // 1. Short RMB click (<= 4 px movement, <= 250 ms): must emit rmb_pick_pos and leave camera UNMOVED.
        let orient0 = cam.orient;
        let _ = step(
            &mut cam,
            &mut hud,
            0.10,
            vec![
                egui::Event::PointerMoved(Pos2::new(768.0, 432.0)),
                egui::Event::PointerButton {
                    pos: Pos2::new(768.0, 432.0),
                    button: egui::PointerButton::Secondary,
                    pressed: true,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
        let _ = step(
            &mut cam,
            &mut hud,
            0.15,
            vec![egui::Event::PointerMoved(Pos2::new(770.0, 433.0))], // 2.24 px <= 4 px
        );
        let click_out = step(
            &mut cam,
            &mut hud,
            0.22, // 120 ms <= 250 ms
            vec![egui::Event::PointerButton {
                pos: Pos2::new(770.0, 433.0),
                button: egui::PointerButton::Secondary,
                pressed: false,
                modifiers: egui::Modifiers::NONE,
            }],
        );
        assert!(
            click_out.rmb_pick_pos.is_some(),
            "Short RMB click (<= 4 px, <= 250 ms) must emit rmb_pick_pos"
        );
        assert!(
            cam.orient.angle_between(orient0) < 1e-6,
            "Short RMB click must NOT orbit camera"
        );

        // Verify 3D raycast against real nova_c hardpoints picks a valid component from body-centered ray.
        let reg = sim::craft::CraftRegistry::discover_default().expect("discover crafts");
        let pkg = reg.get("nova_c").expect("nova_c");
        let picked = crate::inspector::pick_hardpoint(
            [4.0, 0.417, 1.666],
            [-1.0, 0.0, 0.0],
            &pkg.hardpoints,
            false,
        );
        assert_eq!(
            picked.as_deref(),
            Some("rcs_q0"),
            "Ray aimed at RCS Q0 pod must pick rcs_q0, got {picked:?}"
        );

        // 2. RMB drag (> 4 px): must orbit camera and MUST NOT emit rmb_pick_pos!
        let orient1 = cam.orient;
        let _ = step(
            &mut cam,
            &mut hud,
            0.50,
            vec![
                egui::Event::PointerMoved(Pos2::new(768.0, 432.0)),
                egui::Event::PointerButton {
                    pos: Pos2::new(768.0, 432.0),
                    button: egui::PointerButton::Secondary,
                    pressed: true,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
        let _ = step(
            &mut cam,
            &mut hud,
            0.56,
            vec![egui::Event::PointerMoved(Pos2::new(828.0, 452.0))], // > 60 px drag
        );
        let drag_out = step(
            &mut cam,
            &mut hud,
            0.62,
            vec![egui::Event::PointerButton {
                pos: Pos2::new(828.0, 452.0),
                button: egui::PointerButton::Secondary,
                pressed: false,
                modifiers: egui::Modifiers::NONE,
            }],
        );
        assert!(
            drag_out.rmb_pick_pos.is_none(),
            "RMB drag (> 4 px) must NOT open component inspector"
        );
        assert!(
            cam.orient.angle_between(orient1) > 0.05,
            "RMB drag (> 4 px) must orbit FlightCamera"
        );
    }

    #[test]
    fn phase7_keybinds_f8_default_no_f5_and_physics_warp_alt_period() {
        let mut hud = HudState::default();
        assert!(
            !hud.show_hardpoint_gizmos,
            "show_hardpoint_gizmos must default to false on fresh launch"
        );
        assert!(!hud.show_force_torque_vectors);
        assert!(!hud.show_thermal_overlay);

        let tiers = [1.0, 5.0, 10.0, 50.0, 100.0, 500.0, 1000.0];
        let mut manual_warp = 1.0_f64;
        let mut phys_warp = 1_u8;

        // Toggle F8 on & off, F6 & F7 on.
        apply_debug_and_warp_keys(
            &mut hud, &mut manual_warp, &mut phys_warp, &tiers,
            true, true, true, false, false, false, false,
        );
        assert!(hud.show_hardpoint_gizmos);
        assert!(hud.show_force_torque_vectors);
        assert!(hud.show_thermal_overlay);
        apply_debug_and_warp_keys(
            &mut hud, &mut manual_warp, &mut phys_warp, &tiers,
            false, false, true, false, false, false, false,
        );
        assert!(!hud.show_hardpoint_gizmos);

        // Alt + . activates Physics Warp 2x -> 3x -> 4x (clamped at 4x), leaving manual_warp at 1x.
        for expected in [2u8, 3, 4, 4] {
            apply_debug_and_warp_keys(
                &mut hud, &mut manual_warp, &mut phys_warp, &tiers,
                false, false, false, false, false, true, true,
            );
            assert_eq!(phys_warp, expected);
            assert!((manual_warp - 1.0).abs() < 1e-9);
        }
        // Alt + , steps down 4x -> 3x -> 2x -> 1x.
        for expected in [3u8, 2, 1, 1] {
            apply_debug_and_warp_keys(
                &mut hud, &mut manual_warp, &mut phys_warp, &tiers,
                false, false, false, false, true, false, true,
            );
            assert_eq!(phys_warp, expected);
        }

        // Plain . steps on-rails warp (1 -> 5 -> 10) and keeps physics_warp = 1; Slash resets both.
        apply_debug_and_warp_keys(
            &mut hud, &mut manual_warp, &mut phys_warp, &tiers,
            false, false, false, false, false, true, false,
        );
        assert_eq!(manual_warp, 5.0);
        assert_eq!(phys_warp, 1);
        apply_debug_and_warp_keys(
            &mut hud, &mut manual_warp, &mut phys_warp, &tiers,
            false, false, false, true, false, false, false,
        );
        assert_eq!(manual_warp, 1.0);
        assert_eq!(phys_warp, 1);

        // Verify production code in hud.rs does NOT bind Key::F5 to Revert Flight anywhere.
        let hud_prod = include_str!("hud.rs")
            .split("#[cfg(test)]")
            .next()
            .unwrap_or("");
        assert!(
            !hud_prod.contains("Key::F5"),
            "Key::F5 must NOT be bound to Revert Flight in hud.rs"
        );
    }

    #[test]
    fn collapsible_sections_default_and_compact_toggle_roundtrip() {
        let mut prop = crate::hmi_panels::PropSections::default();
        assert!(prop.pid && prop.telem && prop.valves_fill && !prop.trends);
        assert!(!prop.is_compact());
        prop.set_compact(true);
        assert!(prop.is_compact() && !prop.pid && prop.telem && !prop.valves_fill);
        prop.set_compact(false);
        assert_eq!(prop, crate::hmi_panels::PropSections::default());

        let mut eps = crate::hmi_panels::EpsSections::default();
        assert!(eps.sld && eps.telem && eps.guards && eps.pdu && !eps.trends);
        eps.set_compact(true);
        assert!(eps.is_compact() && !eps.sld && eps.telem);
        eps.set_compact(false);
        assert_eq!(eps, crate::hmi_panels::EpsSections::default());

        let mut comm = crate::hmi_panels::CommSections::default();
        assert!(comm.rf && comm.link && !comm.trends && !comm.fault_inj);
        comm.set_compact(true);
        assert!(comm.is_compact() && !comm.rf && comm.link);
        comm.set_compact(false);
        assert_eq!(comm, crate::hmi_panels::CommSections::default());

        let mut orb = crate::hmi_panels::OrbitSections::default();
        assert!(orb.orbit && orb.limits);
        orb.set_compact(true);
        assert!(orb.is_compact() && !orb.orbit && orb.limits);
        orb.set_compact(false);
        assert_eq!(orb, crate::hmi_panels::OrbitSections::default());

        let mut bus = crate::avionics_schematic::BusSections::default();
        assert!(bus.bus && bus.status && !bus.fault_inj && bus.fdir);
        bus.set_compact(true);
        assert!(bus.is_compact() && !bus.bus && bus.status && !bus.fault_inj && !bus.fdir);
        bus.set_compact(false);
        assert_eq!(bus, crate::avionics_schematic::BusSections::default());

        let mut mn = crate::map_view::ManeuverSections::default();
        assert!(mn.inputs && mn.burn);
        mn.set_compact(true);
        assert!(mn.is_compact() && !mn.inputs && mn.burn);
        mn.set_compact(false);
        assert_eq!(mn, crate::map_view::ManeuverSections::default());
    }

    #[test]
    fn floating_windows_respect_navball_and_screen_bounds_at_125_dpi() {
        for (sw, sh) in [(1536.0_f32, 864.0_f32), (1920.0_f32, 1080.0_f32)] {
            let screen = Rect::from_min_size(Pos2::ZERO, Vec2::new(sw, sh));
            let nb = navball_cluster_rect(screen);
            let ctrl = control_input_rect(screen);

            // 1. Centered BUS window (overlaps navball X-span) must clamp strictly above navball top - 8 px.
            let bus_w = 768.0_f32;
            let bus_x = (sw - bus_w) * 0.5;
            let bus_max_y = window_max_bottom_y(screen, bus_x, bus_w, true);
            assert!(
                bus_max_y <= nb.top() - 7.5,
                "Centered BUS bottom {bus_max_y:.1} must stay >= 8 px above navball top {:.1} at {sw}x{sh}",
                nb.top()
            );

            // 2. Right-bay expanded EPS/COMM window (556 px at 1536, 680 px at 1920) clears navball X completely
            //    and stays >= 8 px above screen bottom.
            let bay_w = if sw >= 1800.0 { 680.0 } else { 556.0 };
            let right_x = sw - bay_w - 8.0;
            assert!(
                right_x >= nb.right() + 6.0,
                "Right-bay x={right_x:.1} must clear navball right {:.1} at {sw}x{sh}",
                nb.right()
            );
            let right_max_y = window_max_bottom_y(screen, right_x, bay_w, true);
            assert!(
                right_max_y <= screen.bottom() - 7.5,
                "Right-bay max_y={right_max_y:.1} must stay >= 8 px above screen bottom at {sw}x{sh}"
            );

            // 3. Left-bay PROP window must stay strictly above bottom-left PITCH/YAW/ROLL input widget.
            let left_max_y = window_max_bottom_y(screen, 8.0, 352.0, true);
            assert!(
                left_max_y <= ctrl.top() - 7.5,
                "Left-bay max_y={left_max_y:.1} must stay >= 8 px above control input top {:.1} at {sw}x{sh}",
                ctrl.top()
            );
        }

        // 4. Headless egui render check: a tall 900 px body inside centered ztheme_window_compact at 1536x864
        //    must shrink/scroll strictly clear of navball_cluster_rect and screen bottom.
        let screen = Rect::from_min_size(Pos2::ZERO, Vec2::new(1536.0, 864.0));
        let nb = navball_cluster_rect(screen);
        let ctx = egui::Context::default();
        crate::theme::apply_theme(&ctx);
        let mut rendered_rect: Option<Rect> = None;
        for _ in 0..2 {
            let mut open = true;
            let mut collapsed = false;
            let mut cmp = false;
            let raw = egui::RawInput {
                screen_rect: Some(screen),
                ..Default::default()
            };
            let _ = ctx.run(raw, |ctx| {
                rendered_rect = ztheme_window_compact(
                    ctx,
                    "test_tall_centered",
                    "Tall Window",
                    &mut open,
                    &mut collapsed,
                    Some((false, &mut cmp)),
                    Pos2::new(384.0, 140.0),
                    768.0,
                    screen,
                    0.94,
                    |ui| {
                        ui.allocate_space(Vec2::new(740.0, 900.0));
                    },
                );
            });
        }
        let r = rendered_rect.expect("rendered window rect");
        assert!(
            r.bottom() <= screen.bottom() - 6.0,
            "Tall window bottom {:.1} clipped screen bottom {:.1}",
            r.bottom(),
            screen.bottom()
        );
        assert!(
            !r.intersects(nb),
            "Tall centered window {r:?} overlapped navball cluster {nb:?}"
        );
    }
}
