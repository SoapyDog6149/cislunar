//! Phase 10 Interactive 3D Virtual Cockpit / Switchboard View (`C` key, Crewed Landers).
//!
//! Renders an interior 3D bulkhead with angled triangular/canted Apollo-LM-style windows
//! framing the live exterior lunar terrain & Earth scene, plus a 3D-projected clickable
//! switchboard (circuit breakers, toggle switches, guarded ignition/abort switches, and
//! a live `DSKY`/`MDU` canvas wired directly to `yaAGC` / `FlightComputer`) with subtle
//! backlight illumination tied to live EPS bus voltage (dimming/extinguishing on brownout).

use egui::{
    Align2, Color32, CornerRadius, FontId, Pos2, Rect, Sense, Shape, Stroke, StrokeKind, Ui, Vec2,
};
use glam::{Mat4, Vec3 as FVec3};
use sim::systems::{PowerBranchId, VehicleSystemsState};

use crate::flight::LiveFlightSession;
use crate::live_settings::LiveSimSettings;

/// Persistent state for the 3D Virtual Cockpit (`C` key).
#[derive(Clone, Debug)]
pub struct VirtualCockpitState {
    pub active: bool,
    /// Guarded switch cover states (must lift cover before actuating).
    pub eng_arm_guard_open: bool,
    pub eng_armed: bool,
    pub abort_guard_open: bool,
    pub abort_triggered: bool,
    /// Subtle head-look offset inside the cockpit (radians).
    pub head_yaw_rad: f32,
    pub head_pitch_rad: f32,
    /// Last DSKY action status line for operator feedback.
    pub last_action: String,
    /// Cached 3D-projected interactive switch bounds from the most recent frame.
    pub hit_boxes: Vec<CockpitHitBox>,
}

impl Default for VirtualCockpitState {
    fn default() -> Self {
        Self {
            active: false,
            eng_arm_guard_open: false,
            eng_armed: true,
            abort_guard_open: false,
            abort_triggered: false,
            head_yaw_rad: 0.0,
            head_pitch_rad: -0.06,
            last_action: "DSKY READY".to_owned(),
            hit_boxes: Vec::new(),
        }
    }
}

/// Identifier for every clickable physical control on the 3D switchboard.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CockpitControlId {
    BreakerBusA,
    BreakerBusB,
    BreakerBusTie,
    BreakerHeaters,
    BreakerComms,
    BreakerAvionics,
    SwitchRcah,
    SwitchRcs,
    SwitchDirectLocal,
    SwitchVoiceMute,
    GuardEngArm,
    GuardAbort,
    DskyV16N68,
    DskyPro,
    DskyReset,
}

/// Screen-space hit rectangle projected from a 3D switchboard coordinate.
#[derive(Clone, Debug)]
pub struct CockpitHitBox {
    pub id: CockpitControlId,
    pub label: &'static str,
    pub rect: Rect,
}

/// Compute cockpit instrument backlight intensity in `[0.0, 1.0]` from live EPS bus voltage.
///
/// - Nominal `>= 26.0 V` -> `1.0` (full warm-amber / ice-green instrument glow)
/// - Brownout `20.0..26.0 V` -> smooth linear dimming
/// - Blackout `< 20.0 V` or `bus_blackout == true` -> `0.0` (extinguished)
pub fn cockpit_backlight_intensity(bus_voltage_v: f64, bus_blackout: bool) -> f32 {
    if bus_blackout || !bus_voltage_v.is_finite() || bus_voltage_v <= 20.0 {
        return 0.0;
    }
    ((bus_voltage_v - 20.0) / 6.0).clamp(0.0, 1.0) as f32
}

/// Scale an instrument backlight RGB color by the live EPS backlight factor.
pub fn lit_color(base: Color32, backlight: f32) -> Color32 {
    let k = backlight.clamp(0.0, 1.0);
    let dim = 0.14 + 0.86 * k;
    Color32::from_rgba_unmultiplied(
        (base.r() as f32 * dim).round() as u8,
        (base.g() as f32 * dim).round() as u8,
        (base.b() as f32 * dim).round() as u8,
        base.a(),
    )
}

/// Whether the active craft supports the 3D Virtual Cockpit (or Settings override is enabled).
pub fn is_cockpit_available(flight: &LiveFlightSession, live_settings: &LiveSimSettings) -> bool {
    if live_settings.virtual_cockpit_override {
        return true;
    }
    flight
        .craft_package
        .as_ref()
        .is_some_and(|pkg| pkg.manifest.has_virtual_cockpit)
}

/// Project a 3D cockpit-local point `[x_right, y_up, z_forward]` (meters from pilot eye)
/// onto the egui viewport using a perspective IVA frustum.
fn project_cockpit_3d(
    p_local: FVec3,
    viewport: Rect,
    head_yaw_rad: f32,
    head_pitch_rad: f32,
) -> Option<Pos2> {
    let aspect = (viewport.width() / viewport.height().max(1.0)).max(0.5);
    let proj = Mat4::perspective_rh(62.0_f32.to_radians(), aspect, 0.05, 10.0);
    let rot_y = Mat4::from_rotation_y(-head_yaw_rad);
    let rot_x = Mat4::from_rotation_x(-head_pitch_rad);
    // OpenGL/wgpu RH camera looks down -Z; cockpit local uses +Z forward.
    let p_cam = (rot_x * rot_y).transform_point3(FVec3::new(p_local.x, p_local.y, -p_local.z));
    if p_cam.z >= -0.05 {
        return None;
    }
    let clip = proj * p_cam.extend(1.0);
    if clip.w.abs() < 1e-6 {
        return None;
    }
    let ndc = clip.truncate() / clip.w;
    let sx = viewport.left() + (ndc.x * 0.5 + 0.5) * viewport.width();
    let sy = viewport.top() + (0.5 - ndc.y * 0.5) * viewport.height();
    Some(Pos2::new(sx, sy))
}

/// Apply a physical switchboard control click directly to live `VehicleSystemsState` and flight controls.
///
/// Separated from egui rendering so both live clicks and headless automated tests exercise the
/// exact same state mutation path.
pub fn apply_cockpit_control(
    id: CockpitControlId,
    cockpit: &mut VirtualCockpitState,
    sys: Option<&mut VehicleSystemsState>,
    rcah_enabled: &mut bool,
    rcs_enabled: &mut bool,
    voice_muted: &mut bool,
) -> bool {
    match id {
        CockpitControlId::BreakerBusA => {
            if let Some(s) = sys {
                s.eps.bus_a_online = !s.eps.bus_a_online;
                cockpit.last_action = format!("BUS A {}", if s.eps.bus_a_online { "CLOSED" } else { "OPEN" });
                return true;
            }
            false
        }
        CockpitControlId::BreakerBusB => {
            if let Some(s) = sys {
                s.eps.bus_b_online = !s.eps.bus_b_online;
                cockpit.last_action = format!("BUS B {}", if s.eps.bus_b_online { "CLOSED" } else { "OPEN" });
                return true;
            }
            false
        }
        CockpitControlId::BreakerBusTie => {
            if let Some(s) = sys {
                s.eps.bus_tie_closed = !s.eps.bus_tie_closed;
                cockpit.last_action = format!("BUS TIE {}", if s.eps.bus_tie_closed { "CLOSED" } else { "OPEN" });
                return true;
            }
            false
        }
        CockpitControlId::BreakerHeaters => {
            if let Some(s) = sys {
                if let Some(b) = s.eps.breakers.get_mut(&PowerBranchId::Heaters) {
                    b.closed = !b.closed;
                    cockpit.last_action = format!("HEATERS {}", if b.closed { "ON" } else { "OFF" });
                    return true;
                }
            }
            false
        }
        CockpitControlId::BreakerComms => {
            if let Some(s) = sys {
                if let Some(b) = s.eps.breakers.get_mut(&PowerBranchId::Comms) {
                    b.closed = !b.closed;
                    cockpit.last_action = format!("COMMS {}", if b.closed { "ON" } else { "OFF" });
                    return true;
                }
            }
            false
        }
        CockpitControlId::BreakerAvionics => {
            if let Some(s) = sys {
                if let Some(b) = s.eps.breakers.get_mut(&PowerBranchId::Avionics) {
                    b.closed = !b.closed;
                    cockpit.last_action = format!("GUIDANCE {}", if b.closed { "ON" } else { "OFF" });
                    return true;
                }
            }
            false
        }
        CockpitControlId::SwitchRcah => {
            *rcah_enabled = !*rcah_enabled;
            cockpit.last_action = format!("RCAH {}", if *rcah_enabled { "HOLD" } else { "FREE" });
            true
        }
        CockpitControlId::SwitchRcs => {
            *rcs_enabled = !*rcs_enabled;
            cockpit.last_action = format!("RCS {}", if *rcs_enabled { "ARMED" } else { "SAFE" });
            true
        }
        CockpitControlId::SwitchDirectLocal => {
            if let Some(s) = sys {
                s.comms.cmd_queue.direct_local_override = !s.comms.cmd_queue.direct_local_override;
                cockpit.last_action = format!(
                    "UPLINK {}",
                    if s.comms.cmd_queue.direct_local_override { "DIRECT LOCAL" } else { "LIGHT-TIME" }
                );
                return true;
            }
            false
        }
        CockpitControlId::SwitchVoiceMute => {
            *voice_muted = !*voice_muted;
            cockpit.last_action = format!("VOICE {}", if *voice_muted { "MUTED" } else { "LIVE" });
            true
        }
        CockpitControlId::GuardEngArm => {
            if !cockpit.eng_arm_guard_open {
                cockpit.eng_arm_guard_open = true;
                cockpit.last_action = "ENG ARM GUARD OPEN".to_owned();
            } else {
                cockpit.eng_armed = !cockpit.eng_armed;
                cockpit.last_action = format!("ENG {}", if cockpit.eng_armed { "ARMED" } else { "SAFE" });
            }
            true
        }
        CockpitControlId::GuardAbort => {
            if !cockpit.abort_guard_open {
                cockpit.abort_guard_open = true;
                cockpit.last_action = "ABORT GUARD OPEN".to_owned();
            } else {
                cockpit.abort_triggered = !cockpit.abort_triggered;
                if let Some(s) = sys {
                    s.flight_computer.posix_os.push_log(if cockpit.abort_triggered {
                        "cockpit: ABORT STAGE armed via guarded switch"
                    } else {
                        "cockpit: ABORT STAGE safed"
                    });
                }
                cockpit.last_action = if cockpit.abort_triggered {
                    "ABORT ARMED".to_owned()
                } else {
                    "ABORT SAFED".to_owned()
                };
            }
            true
        }
        CockpitControlId::DskyV16N68 => {
            if let Some(s) = sys {
                s.flight_computer.vintage_vm.dsky_verb = 16;
                s.flight_computer.vintage_vm.dsky_noun = 68;
                s.flight_computer.vintage_vm.dsky_prog = 64;
                cockpit.last_action = "DSKY V16 N68 (P64 LANDING MON)".to_owned();
                return true;
            }
            false
        }
        CockpitControlId::DskyPro => {
            if let Some(s) = sys {
                s.flight_computer.vintage_vm.program_alarm = None;
                cockpit.last_action = "DSKY PROCEED ACK".to_owned();
                return true;
            }
            false
        }
        CockpitControlId::DskyReset => {
            if let Some(s) = sys {
                s.flight_computer.vintage_vm.program_alarm = None;
                cockpit.last_action = "DSKY KEY REL / RSET".to_owned();
                return true;
            }
            false
        }
    }
}

/// Paint and handle interactions for the 3D Virtual Cockpit / Switchboard View (`C` key).
pub fn show_virtual_cockpit(
    ui: &mut Ui,
    viewport: Rect,
    cockpit: &mut VirtualCockpitState,
    flight: &mut LiveFlightSession,
    live_settings: &mut LiveSimSettings,
) {
    if !cockpit.active {
        return;
    }

    let (bus_v, bus_blackout, bus_a_on, bus_b_on, bus_tie, htr_on, com_on, av_on, direct_local, dsky_snap, fc_badge, fc_sit) =
        if let Some(sys) = flight.sim.vehicle_systems() {
            let b_v = sys.eps.battery.bus_voltage_v.min(if sys.eps.bus_a_online { sys.eps.bus_a_voltage_v } else { 0.0 }.max(if sys.eps.bus_b_online { sys.eps.bus_b_voltage_v } else { 0.0 }));
            let htr = sys.eps.breakers.get(&PowerBranchId::Heaters).is_some_and(|b| b.closed);
            let com = sys.eps.breakers.get(&PowerBranchId::Comms).is_some_and(|b| b.closed);
            let av = sys.eps.breakers.get(&PowerBranchId::Avionics).is_some_and(|b| b.closed);
            (
                b_v,
                sys.eps.bus_blackout || (!sys.eps.bus_a_online && !sys.eps.bus_b_online),
                sys.eps.bus_a_online,
                sys.eps.bus_b_online,
                sys.eps.bus_tie_closed,
                htr,
                com,
                av,
                sys.comms.cmd_queue.direct_local_override,
                (sys.flight_computer.vintage_vm.dsky_prog, sys.flight_computer.vintage_vm.dsky_verb, sys.flight_computer.vintage_vm.dsky_noun, sys.flight_computer.vintage_vm.program_alarm.is_some()),
                sys.flight_computer.architecture_badge().to_owned(),
                sys.flight_computer.current_situation.clone(),
            )
        } else {
            (
                28.0,
                false,
                true,
                true,
                true,
                true,
                true,
                true,
                false,
                (64u8, 16u8, 68u8, false),
                "NATIVE-FCC".to_owned(),
                "NOMINAL".to_owned(),
            )
        };

    let backlight = cockpit_backlight_intensity(bus_v, bus_blackout);
    let telem = flight.current_telem();

    let painter = ui.painter_at(viewport);
    let w = viewport.width();
    let h = viewport.height();
    let l = viewport.left();
    let t = viewport.top();
    let r = viewport.right();
    let b = viewport.bottom();

    // 1. Interior matte metal cockpit bulkhead framing two canted triangular LM windows.
    // The open window trapezoids let the real exterior terrain & Earth scene shine through!
    let hull_dark = Color32::from_rgba_unmultiplied(20, 22, 21, 246);
    let hull_mid = Color32::from_rgba_unmultiplied(30, 33, 32, 250);
    let bezel_stroke = Stroke::new(2.0, Color32::from_rgb(56, 61, 66));

    // Top overhead brow panel
    let brow_y = t + h * 0.14;
    let sill_y = t + h * 0.56;
    let pillar_half = w * 0.038;
    let cx = l + w * 0.5;
    let side_margin = w * 0.055;

    // Overhead bulkhead
    painter.rect_filled(Rect::from_min_max(Pos2::new(l, t), Pos2::new(r, brow_y)), 0.0, hull_dark);
    // Left & right side pillars
    painter.rect_filled(Rect::from_min_max(Pos2::new(l, brow_y), Pos2::new(l + side_margin, sill_y)), 0.0, hull_dark);
    painter.rect_filled(Rect::from_min_max(Pos2::new(r - side_margin, brow_y), Pos2::new(r, sill_y)), 0.0, hull_dark);
    // Center mullion post between the two canted windows
    painter.rect_filled(
        Rect::from_min_max(Pos2::new(cx - pillar_half, brow_y), Pos2::new(cx + pillar_half, sill_y)),
        0.0,
        hull_dark,
    );
    // Angled corner gussets on the windows for authentic Apollo LM canted triangular geometry
    let left_win_top_l = Pos2::new(l + side_margin, brow_y);
    let left_win_top_r = Pos2::new(cx - pillar_half, brow_y);
    let left_win_bot_r = Pos2::new(cx - pillar_half, sill_y);
    let left_win_bot_l = Pos2::new(l + side_margin + w * 0.07, sill_y);
    painter.add(Shape::convex_polygon(
        vec![Pos2::new(l + side_margin, brow_y + h * 0.16), Pos2::new(l + side_margin, sill_y), left_win_bot_l],
        hull_dark,
        Stroke::NONE,
    ));
    let right_win_top_l = Pos2::new(cx + pillar_half, brow_y);
    let right_win_top_r = Pos2::new(r - side_margin, brow_y);
    let right_win_bot_l = Pos2::new(cx + pillar_half, sill_y);
    let right_win_bot_r = Pos2::new(r - side_margin - w * 0.07, sill_y);
    painter.add(Shape::convex_polygon(
        vec![Pos2::new(r - side_margin, brow_y + h * 0.16), right_win_bot_r, Pos2::new(r - side_margin, sill_y)],
        hull_dark,
        Stroke::NONE,
    ));

    // Subtle window bezel strokes + optical reticle on left (Commander) window
    for poly in [
        vec![left_win_top_l, left_win_top_r, left_win_bot_r, left_win_bot_l, Pos2::new(l + side_margin, brow_y + h * 0.16)],
        vec![right_win_top_l, right_win_top_r, Pos2::new(r - side_margin, brow_y + h * 0.16), right_win_bot_r, right_win_bot_l],
    ] {
        for i in 0..poly.len() {
            let a = poly[i];
            let b_pt = poly[(i + 1) % poly.len()];
            painter.line_segment([a, b_pt], bezel_stroke);
        }
    }
    // Landing Point Designator (LPD) etched glass scale on left window
    let lpd_col = lit_color(Color32::from_rgba_unmultiplied(156, 218, 172, 170), backlight);
    let lpd_x = l + side_margin + (cx - pillar_half - (l + side_margin)) * 0.52;
    let lpd_y0 = brow_y + h * 0.10;
    let lpd_y1 = sill_y - h * 0.08;
    painter.line_segment([Pos2::new(lpd_x, lpd_y0), Pos2::new(lpd_x, lpd_y1)], Stroke::new(1.0, lpd_col));
    for step in 0..=4 {
        let fy = lpd_y0 + (lpd_y1 - lpd_y0) * (step as f32 / 4.0);
        let half_tick = if step % 2 == 0 { 14.0 } else { 8.0 };
        painter.line_segment([Pos2::new(lpd_x - half_tick, fy), Pos2::new(lpd_x + half_tick, fy)], Stroke::new(1.0, lpd_col));
    }

    // Lower main instrument console bulkhead (matte charcoal with subtle 3D bevel)
    let console_rect = Rect::from_min_max(Pos2::new(l, sill_y), Pos2::new(r, b));
    painter.rect_filled(console_rect, 0.0, hull_mid);
    painter.line_segment([Pos2::new(l, sill_y), Pos2::new(r, sill_y)], Stroke::new(2.0, Color32::from_rgb(76, 82, 88)));

    // Overhead status strip
    let hdr_col = lit_color(Color32::from_rgb(225, 228, 232), backlight);
    let acc_col = lit_color(Color32::from_rgb(156, 200, 232), backlight);
    let warn_col = lit_color(Color32::from_rgb(240, 182, 78), backlight);
    let ok_col = lit_color(Color32::from_rgb(112, 224, 144), backlight);
    let err_col = lit_color(Color32::from_rgb(248, 102, 92), backlight);

    painter.text(
        Pos2::new(l + side_margin + 6.0, t + h * 0.085),
        Align2::LEFT_CENTER,
        format!("IVA VIRTUAL COCKPIT [C]  ·  {}  ·  SIT: {}", fc_badge, fc_sit),
        FontId::monospace(11.5),
        acc_col,
    );
    painter.text(
        Pos2::new(r - side_margin - 6.0, t + h * 0.085),
        Align2::RIGHT_CENTER,
        format!(
            "EPS BUS {:.1}V · BACKLIGHT {:.0}%{}",
            bus_v,
            backlight * 100.0,
            if bus_blackout { " · BROWNOUT/OFF" } else { "" }
        ),
        FontId::monospace(11.0),
        if backlight < 0.35 { err_col } else if backlight < 0.85 { warn_col } else { ok_col },
    );

    // 2. Three 3D-projected instrument bays across the lower console:
    //    Left Bay: Circuit Breaker Panel (EPS Bus A/B/Tie, Heaters, Comms, Guidance)
    //    Center Bay: Live DSKY / MDU Canvas (PROG/VERB/NOUN + R1/R2/R3 + annunciators + keys)
    //    Right Bay: Flight Control Toggle Switches & Guarded Ignition/Abort Switches
    cockpit.hit_boxes.clear();

    let bay_top = sill_y + 12.0;
    let bay_bot = (b - 12.0).max(bay_top + 140.0);
    let bay_pad = 14.0;
    let left_bay = Rect::from_min_max(Pos2::new(l + side_margin, bay_top), Pos2::new(cx - w * 0.17, bay_bot));
    let center_bay = Rect::from_min_max(Pos2::new(cx - w * 0.16, bay_top), Pos2::new(cx + w * 0.16, bay_bot));
    let right_bay = Rect::from_min_max(Pos2::new(cx + w * 0.17, bay_top), Pos2::new(r - side_margin, bay_bot));

    for (bay, title) in [
        (left_bay, "PANEL 11 · EPS CIRCUIT BREAKERS"),
        (center_bay, "PANEL 4 · AGC DSKY / MDU"),
        (right_bay, "PANEL 2 · FLIGHT & IGNITION SWITCHES"),
    ] {
        painter.rect(
            bay,
            CornerRadius::same(2),
            Color32::from_rgba_unmultiplied(24, 26, 25, 248),
            Stroke::new(1.2, Color32::from_rgb(68, 73, 79)),
            StrokeKind::Inside,
        );
        painter.text(
            Pos2::new(bay.left() + 8.0, bay.top() + 11.0),
            Align2::LEFT_CENTER,
            title,
            FontId::monospace(9.5),
            hdr_col,
        );
        painter.line_segment(
            [Pos2::new(bay.left() + 6.0, bay.top() + 21.0), Pos2::new(bay.right() - 6.0, bay.top() + 21.0)],
            Stroke::new(1.0, Color32::from_rgb(56, 60, 66)),
        );
    }

    let mut clicked_id: Option<CockpitControlId> = None;

    // Helper to draw a 3D-projected switch/breaker button and register its hit box.
    let mut draw_control = |ui: &mut Ui,
                            id: CockpitControlId,
                            p3d: FVec3,
                            fallback_rect: Rect,
                            label: &'static str,
                            state_lbl: &str,
                            active: bool,
                            accent: Color32,
                            guarded_open: Option<bool>| {
        // Blend 3D cockpit projection with panel bay anchor so controls stay crisp across aspect ratios.
        let rect = if let Some(proj_c) = project_cockpit_3d(p3d, viewport, cockpit.head_yaw_rad, cockpit.head_pitch_rad) {
            let clamped = Pos2::new(
                proj_c.x.clamp(fallback_rect.center().x - 8.0, fallback_rect.center().x + 8.0),
                proj_c.y.clamp(fallback_rect.center().y - 6.0, fallback_rect.center().y + 6.0),
            );
            Rect::from_center_size(clamped, fallback_rect.size())
        } else {
            fallback_rect
        };
        cockpit.hit_boxes.push(CockpitHitBox { id, label, rect });

        let resp = ui.interact(rect, ui.id().with(("cockpit_ctrl", id as u8)), Sense::click());
        let p = ui.painter_at(viewport);
        let fill = if active {
            lit_color(Color32::from_rgba_unmultiplied(40, 66, 54, 245), backlight)
        } else {
            Color32::from_rgba_unmultiplied(34, 36, 38, 245)
        };
        let border_col = if resp.hovered() {
            lit_color(Color32::from_rgb(232, 236, 240), backlight)
        } else if active {
            lit_color(accent, backlight)
        } else {
            Color32::from_rgb(76, 80, 86)
        };
        p.rect(rect, CornerRadius::same(2), fill, Stroke::new(1.2, border_col), StrokeKind::Inside);

        // Optional physical red/amber guard cover bar
        if let Some(is_open) = guarded_open {
            let guard_rect = Rect::from_min_size(
                Pos2::new(rect.left() + 3.0, rect.top() + 3.0),
                Vec2::new(rect.width() - 6.0, if is_open { 5.0 } else { 11.0 }),
            );
            let g_col = if is_open {
                lit_color(Color32::from_rgb(230, 174, 78), backlight)
            } else {
                lit_color(Color32::from_rgb(180, 52, 46), backlight)
            };
            p.rect_filled(guard_rect, CornerRadius::same(1), g_col);
        }

        // Illuminated indicator pip
        let pip_c = Pos2::new(rect.right() - 9.0, rect.top() + 10.0);
        let pip_col = if active {
            lit_color(accent, backlight)
        } else {
            Color32::from_rgb(48, 52, 56)
        };
        p.circle_filled(pip_c, 3.2, pip_col);

        p.text(
            Pos2::new(rect.left() + 6.0, rect.center().y - 6.0),
            Align2::LEFT_CENTER,
            label,
            FontId::monospace(9.5),
            hdr_col,
        );
        p.text(
            Pos2::new(rect.left() + 6.0, rect.center().y + 7.5),
            Align2::LEFT_CENTER,
            state_lbl,
            FontId::monospace(9.0),
            if active { lit_color(accent, backlight) } else { lit_color(Color32::from_rgb(165, 170, 176), backlight) },
        );
        if resp.clicked() {
            clicked_id = Some(id);
        }
    };

    // Left Bay: 2x3 Circuit Breaker Matrix
    let breakers = [
        (CockpitControlId::BreakerBusA, "BUS A", if bus_a_on { "CLOSED" } else { "OPEN" }, bus_a_on, ok_col, FVec3::new(-0.42, -0.18, 0.72)),
        (CockpitControlId::BreakerBusB, "BUS B", if bus_b_on { "CLOSED" } else { "OPEN" }, bus_b_on, ok_col, FVec3::new(-0.26, -0.18, 0.72)),
        (CockpitControlId::BreakerBusTie, "BUS TIE", if bus_tie { "TIED" } else { "SPLIT" }, bus_tie, acc_col, FVec3::new(-0.42, -0.26, 0.72)),
        (CockpitControlId::BreakerHeaters, "HEATERS", if htr_on { "IN" } else { "PULLED" }, htr_on, warn_col, FVec3::new(-0.26, -0.26, 0.72)),
        (CockpitControlId::BreakerComms, "COMMS", if com_on { "IN" } else { "PULLED" }, com_on, acc_col, FVec3::new(-0.42, -0.34, 0.72)),
        (CockpitControlId::BreakerAvionics, "GUIDANCE", if av_on { "IN" } else { "PULLED" }, av_on, ok_col, FVec3::new(-0.26, -0.34, 0.72)),
    ];
    let lb_w = ((left_bay.width() - 24.0) * 0.5).max(74.0);
    let lb_h = ((left_bay.height() - 48.0) / 3.0).clamp(32.0, 48.0);
    for (idx, (id, lbl, st, on, col, p3d)) in breakers.into_iter().enumerate() {
        let col_i = (idx % 2) as f32;
        let row_i = (idx / 2) as f32;
        let r_box = Rect::from_min_size(
            Pos2::new(left_bay.left() + 8.0 + col_i * (lb_w + 8.0), left_bay.top() + 28.0 + row_i * (lb_h + 6.0)),
            Vec2::new(lb_w, lb_h),
        );
        draw_control(ui, id, p3d, r_box, lbl, st, on, col, None);
    }

    // Center Bay: Live DSKY / MDU Canvas (Annunciators + Electroluminescent 7-seg registers + Keys)
    let dsky_inner = center_bay.shrink2(Vec2::new(10.0, 26.0));
    let el_green = lit_color(Color32::from_rgb(92, 238, 134), backlight);
    let el_bg = Color32::from_rgb(10, 14, 11);
    let dsky_screen = Rect::from_min_size(
        dsky_inner.min,
        Vec2::new(dsky_inner.width(), (dsky_inner.height() * 0.64).clamp(84.0, 138.0)),
    );
    painter.rect(
        dsky_screen,
        CornerRadius::same(2),
        el_bg,
        Stroke::new(1.2, lit_color(Color32::from_rgb(64, 96, 72), backlight)),
        StrokeKind::Inside,
    );

    // Left column: DSKY status annunciators
    let ann_w = (dsky_screen.width() * 0.36).max(80.0);
    let annunciators = [
        ("COMP ACTY", !bus_blackout, ok_col),
        ("UPLINK", !direct_local && !bus_blackout, acc_col),
        ("NO ATT", !flight.control.rcah_enabled, warn_col),
        ("OPR ERR", dsky_snap.3, err_col),
        ("ALT / VEL", telem.hat_m < 5_000.0, warn_col),
    ];
    let ann_h = ((dsky_screen.height() - 12.0) / annunciators.len() as f32).clamp(14.0, 24.0);
    for (i, (albl, lit, acol)) in annunciators.into_iter().enumerate() {
        let ar = Rect::from_min_size(
            Pos2::new(dsky_screen.left() + 6.0, dsky_screen.top() + 6.0 + i as f32 * ann_h),
            Vec2::new(ann_w - 8.0, ann_h - 3.0),
        );
        painter.rect(
            ar,
            CornerRadius::same(1),
            if lit { lit_color(Color32::from_rgba_unmultiplied(44, 56, 46, 230), backlight) } else { Color32::from_rgb(18, 20, 19) },
            Stroke::new(0.8, if lit { acol } else { Color32::from_rgb(42, 46, 44) }),
            StrokeKind::Inside,
        );
        painter.text(
            ar.center(),
            Align2::CENTER_CENTER,
            albl,
            FontId::monospace(8.5),
            if lit { acol } else { Color32::from_rgb(66, 70, 68) },
        );
    }

    // Right column: PROG / VERB / NOUN + R1 (HAT) / R2 (V_VERT) / R3 (V_HORIZ)
    let reg_x = dsky_screen.left() + ann_w + 8.0;
    let reg_r = dsky_screen.right() - 8.0;
    let prog = if dsky_snap.0 == 0 { 64 } else { dsky_snap.0 };
    let verb = if dsky_snap.1 == 0 { 16 } else { dsky_snap.1 };
    let noun = if dsky_snap.2 == 0 { 68 } else { dsky_snap.2 };
    painter.text(
        Pos2::new(reg_x, dsky_screen.top() + 14.0),
        Align2::LEFT_CENTER,
        format!("PROG {:02}   V{:02}  N{:02}", prog, verb, noun),
        FontId::monospace(12.5),
        el_green,
    );
    let r1 = format!("R1 {:+07.0} m", telem.hat_m.clamp(-99_999.0, 999_999.0));
    let r2 = format!("R2 {:+07.1} m/s", telem.v_vert_mps.clamp(-9999.9, 9999.9));
    let r3 = format!("R3 {:+07.1} m/s", telem.v_horiz_mps.clamp(-9999.9, 9999.9));
    for (idx, line) in [r1, r2, r3].into_iter().enumerate() {
        painter.text(
            Pos2::new(reg_r, dsky_screen.top() + 38.0 + idx as f32 * 22.0),
            Align2::RIGHT_CENTER,
            line,
            FontId::monospace(13.0),
            el_green,
        );
    }

    // DSKY bottom keypad buttons
    let key_y = dsky_screen.bottom() + 8.0;
    let key_w = ((dsky_inner.width() - 12.0) / 3.0).max(60.0);
    let key_h = (center_bay.bottom() - key_y - 24.0).clamp(26.0, 38.0);
    let dsky_keys = [
        (CockpitControlId::DskyV16N68, "V16 N68", "MON P64", FVec3::new(-0.08, -0.35, 0.72)),
        (CockpitControlId::DskyPro, "PRO", "EXEC", FVec3::new(0.0, -0.35, 0.72)),
        (CockpitControlId::DskyReset, "RSET", "CLR ERR", FVec3::new(0.08, -0.35, 0.72)),
    ];
    for (idx, (id, lbl, st, p3d)) in dsky_keys.into_iter().enumerate() {
        let kr = Rect::from_min_size(
            Pos2::new(dsky_inner.left() + idx as f32 * (key_w + 6.0), key_y),
            Vec2::new(key_w, key_h),
        );
        draw_control(ui, id, p3d, kr, lbl, st, true, el_green, None);
    }
    painter.text(
        Pos2::new(center_bay.center().x, center_bay.bottom() - 11.0),
        Align2::CENTER_CENTER,
        &cockpit.last_action,
        FontId::monospace(9.0),
        acc_col,
    );

    // Right Bay: 2x3 Flight Control Switches + Guarded Ignition / Abort
    let rcah_on = flight.control.rcah_enabled;
    let rcs_on = flight.control.rcs_enabled;
    let voice_muted = live_settings.audio_voice_muted;
    let right_ctrls = [
        (CockpitControlId::SwitchRcah, "RCAH HOLD", if rcah_on { "ENGAGED" } else { "MANUAL" }, rcah_on, ok_col, None, FVec3::new(0.26, -0.18, 0.72)),
        (CockpitControlId::SwitchRcs, "RCS MASTER", if rcs_on { "ARMED" } else { "SAFE" }, rcs_on, ok_col, None, FVec3::new(0.42, -0.18, 0.72)),
        (CockpitControlId::SwitchDirectLocal, "UPLINK", if direct_local { "DIRECT" } else { "1.28s LT" }, direct_local, acc_col, None, FVec3::new(0.26, -0.26, 0.72)),
        (CockpitControlId::SwitchVoiceMute, "VOICE LOOP", if voice_muted { "MUTED" } else { "ACTIVE" }, !voice_muted, acc_col, None, FVec3::new(0.42, -0.26, 0.72)),
        (CockpitControlId::GuardEngArm, "ENG ARM", if cockpit.eng_armed { "ARMED" } else { "SAFE" }, cockpit.eng_armed, warn_col, Some(cockpit.eng_arm_guard_open), FVec3::new(0.26, -0.34, 0.72)),
        (CockpitControlId::GuardAbort, "ABORT STG", if cockpit.abort_triggered { "ACTIVE" } else if cockpit.abort_guard_open { "UNCOVERED" } else { "GUARDED" }, cockpit.abort_triggered, err_col, Some(cockpit.abort_guard_open), FVec3::new(0.42, -0.34, 0.72)),
    ];
    let rb_w = ((right_bay.width() - 24.0) * 0.5).max(74.0);
    let rb_h = ((right_bay.height() - 48.0) / 3.0).clamp(32.0, 48.0);
    for (idx, (id, lbl, st, on, col, guard, p3d)) in right_ctrls.into_iter().enumerate() {
        let col_i = (idx % 2) as f32;
        let row_i = (idx / 2) as f32;
        let r_box = Rect::from_min_size(
            Pos2::new(right_bay.left() + 8.0 + col_i * (rb_w + 8.0), right_bay.top() + 28.0 + row_i * (rb_h + 6.0)),
            Vec2::new(rb_w, rb_h),
        );
        draw_control(ui, id, p3d, r_box, lbl, st, on, col, guard);
    }

    let _ = bay_pad;

    if let Some(id) = clicked_id {
        let mut rcah = flight.control.rcah_enabled;
        let mut rcs = flight.control.rcs_enabled;
        let mut vm = live_settings.audio_voice_muted;
        let sys_opt = flight.sim.vehicle_systems_mut();
        apply_cockpit_control(id, cockpit, sys_opt, &mut rcah, &mut rcs, &mut vm);
        flight.control.rcah_enabled = rcah;
        flight.control.rcs_enabled = rcs;
        live_settings.audio_voice_muted = vm;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim::systems::{RealismPreset, VehicleSystemsConfig};

    #[test]
    fn cockpit_switchboard_toggles_eps_breaker_fc_state_and_dims_under_brownout() {
        let mut sys = VehicleSystemsState::new(VehicleSystemsConfig::default());
        let mut cockpit = VirtualCockpitState::default();
        cockpit.active = true;
        let mut rcah = true;
        let mut rcs = true;
        let mut voice_muted = false;

        // 1. Toggle real EPS breakers (Comms & Bus A) via 3D cockpit switchboard.
        let com_before = sys.eps.breakers[&PowerBranchId::Comms].closed;
        assert!(apply_cockpit_control(
            CockpitControlId::BreakerComms,
            &mut cockpit,
            Some(&mut sys),
            &mut rcah,
            &mut rcs,
            &mut voice_muted,
        ));
        assert_eq!(sys.eps.breakers[&PowerBranchId::Comms].closed, !com_before);

        assert!(sys.eps.bus_a_online);
        assert!(apply_cockpit_control(
            CockpitControlId::BreakerBusA,
            &mut cockpit,
            Some(&mut sys),
            &mut rcah,
            &mut rcs,
            &mut voice_muted,
        ));
        assert!(!sys.eps.bus_a_online);

        // 2. Toggle real Flight Computer / DSKY & flight control state.
        assert!(apply_cockpit_control(
            CockpitControlId::DskyV16N68,
            &mut cockpit,
            Some(&mut sys),
            &mut rcah,
            &mut rcs,
            &mut voice_muted,
        ));
        assert_eq!(sys.flight_computer.vintage_vm.dsky_verb, 16);
        assert_eq!(sys.flight_computer.vintage_vm.dsky_noun, 68);
        assert_eq!(sys.flight_computer.vintage_vm.dsky_prog, 64);

        assert!(apply_cockpit_control(
            CockpitControlId::SwitchRcah,
            &mut cockpit,
            Some(&mut sys),
            &mut rcah,
            &mut rcs,
            &mut voice_muted,
        ));
        assert!(!rcah);

        // 3. Guarded ABORT requires two clicks (lift cover, then actuate).
        assert!(!cockpit.abort_guard_open && !cockpit.abort_triggered);
        apply_cockpit_control(
            CockpitControlId::GuardAbort,
            &mut cockpit,
            Some(&mut sys),
            &mut rcah,
            &mut rcs,
            &mut voice_muted,
        );
        assert!(cockpit.abort_guard_open && !cockpit.abort_triggered);
        apply_cockpit_control(
            CockpitControlId::GuardAbort,
            &mut cockpit,
            Some(&mut sys),
            &mut rcah,
            &mut rcs,
            &mut voice_muted,
        );
        assert!(cockpit.abort_triggered);

        // 4. Backlight dims smoothly under EPS brownout and extinguishes on blackout.
        let nominal = cockpit_backlight_intensity(28.0, false);
        let brownout = cockpit_backlight_intensity(23.0, false);
        let blackout = cockpit_backlight_intensity(19.5, false);
        let hard_off = cockpit_backlight_intensity(28.0, true);
        assert!((nominal - 1.0).abs() < 1e-6);
        assert!(brownout > 0.3 && brownout < 0.7, "expected partial brownout dim, got {brownout}");
        assert_eq!(blackout, 0.0);
        assert_eq!(hard_off, 0.0);

        let lit_nom = lit_color(Color32::from_rgb(100, 220, 140), nominal);
        let lit_dim = lit_color(Color32::from_rgb(100, 220, 140), brownout);
        let lit_off = lit_color(Color32::from_rgb(100, 220, 140), blackout);
        assert!(lit_nom.g() > lit_dim.g() && lit_dim.g() > lit_off.g());
    }
}
