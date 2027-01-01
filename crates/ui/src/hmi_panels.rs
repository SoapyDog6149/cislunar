//! Phase 14a Aerospace Mission-Critical HMI Synoptic Panels & Master C&W / PROC Drawer.
//!
//! Renders inside the existing `crates/ui/src/screens/hud.rs` window containers without
//! altering window chrome, persisted `FloatingWindowState` keys, or simulation physics.

use egui::{
    Align2, Color32, CornerRadius, FontId, Frame, Margin, Pos2, Rect, Sense, Stroke, StrokeKind,
    Ui, Vec2,
};
use sim::systems::ThermalNodeId;

use crate::flight::LiveFlightSession;
use crate::synoptics::{
    draw_hazard_guarded_control, draw_isa101_bar, draw_sparkline, draw_tabular_row, format_or_xx,
    paint_alert_glyph, paint_dashed_line, paint_valve_symbol, sharp_button, AlertLevel,
    AlertStateMachine, HazardGuardBank, PhaseInhibit, TelemetryTrends,
};
use crate::theme::{
    body_bg, header_bg, panel_bg, ACT_CYAN, BG_PANEL, BG_VOID, BORDER_HAIRLINE, BORDER_STRONG,
    CAUT_AMBER, DIM_NEUTRAL, INHIB_MAGENTA, LABEL_WHITE, NOM_GREEN, RADIUS, TEXT_SECONDARY,
    WARN_RED, XX_AMBER,
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CwDrawerTab {
    #[default]
    Alerts,
    Status,
    Proc,
}

/// Persistent UI-only state for Phase 14a C&W drawer, trends, and hazard guards.
#[derive(Clone, Debug)]
pub struct HmiHudState {
    pub alerts: AlertStateMachine,
    pub trends: TelemetryTrends,
    pub guards: HazardGuardBank,
    pub cw_drawer_open: bool,
    pub cw_tab: CwDrawerTab,
    pub proc_manual_done: [bool; 5],
}

impl Default for HmiHudState {
    fn default() -> Self {
        Self {
            alerts: AlertStateMachine::default(),
            trends: TelemetryTrends::default(),
            guards: HazardGuardBank::default(),
            cw_drawer_open: false,
            cw_tab: CwDrawerTab::Alerts,
            proc_manual_done: [false; 5],
        }
    }
}

/// Sample fixed-capacity trend rings and evaluate read-only C&W alert state (zero per-frame allocs).
pub fn update_hmi_telemetry_and_alerts(flight: &LiveFlightSession, hmi: &mut HmiHudState) {
    let telem = flight.current_telem();
    let now_s = telem.t_s;
    let throttle = flight.effective_throttle();

    let Some(sys) = flight.sim.vehicle_systems() else {
        hmi.alerts.begin_tick(now_s, PhaseInhibit::None);
        return;
    };

    // 1. Sample fixed-capacity sparkline rings (0.5 s cadence -> 30 s window)
    hmi.trends
        .ullage_p_bar
        .push_if_due(now_s, sys.propulsion.lox.pressure_bar as f32);
    hmi.trends
        .bus_v
        .push_if_due(now_s, sys.eps.battery.bus_voltage_v as f32);
    hmi.trends
        .soc_pct
        .push_if_due(now_s, (sys.eps.battery.soc * 100.0) as f32);
    let throat_t = sys.thermal.temp_k(ThermalNodeId::Vr900Chamber);
    hmi.trends.throat_t_k.push_if_due(now_s, throat_t as f32);
    hmi.trends
        .snr_db
        .push_if_due(now_s, sys.comms.dsn.snr_db as f32);
    hmi.trends
        .cg_z_m
        .push_if_due(now_s, sys.mass_ledger.cg_body_m[2] as f32);
    hmi.trends
        .slosh_w1
        .push_if_due(now_s, sys.mass_ledger.slosh_omega_rad_s as f32);

    // 2. Determine flight-phase inhibit banner
    let phase_inhibit = if sys.eps.avionics_safe_mode {
        PhaseInhibit::SafeModeLatch
    } else if throttle > 0.05 {
        PhaseInhibit::BurnInhib
    } else if telem.alt_agl_m < 2500.0 && telem.alt_agl_m > 0.5 && telem.v_vert_mps < -0.5 {
        PhaseInhibit::DescentInhib
    } else {
        PhaseInhibit::None
    };

    hmi.alerts.begin_tick(now_s, phase_inhibit);

    // 3. Evaluate hardware rail & SSPC faults
    let hw = &sys.hardware;
    let mut rail_12v_dead = false;
    let mut any_rail_dead = false;
    for i in 0..hw.power.rail_ids.len() {
        if !hw.power.rail_pgood[i] {
            any_rail_dead = true;
            if hw.power.rail_ids[i].contains("12v") {
                rail_12v_dead = true;
            }
        }
    }
    if rail_12v_dead {
        hmi.alerts.assert_alert(
            "rail_12v_act_drop",
            AlertLevel::Warn,
            "ELEC",
            "RAIL 12V ACT DROP",
            "BUS TIE",
            "OPEN",
            false,
            false,
        );
    } else if any_rail_dead {
        hmi.alerts.assert_alert(
            "rail_pgood_loss",
            AlertLevel::Warn,
            "ELEC",
            "DC RAIL PGOOD LOSS",
            "SSPC_BUS",
            "RESET",
            false,
            false,
        );
    }

    if hw.power.sspc_tripped.iter().any(|&t| t) {
        hmi.alerts.assert_alert(
            "sspc_i2t_trip",
            AlertLevel::Warn,
            "ELEC",
            "SSPC I2T TRIP",
            "SSPC_TVC",
            "RESET",
            false,
            false,
        );
    }

    // 4. BMS cold-soak lockout & plating counter
    if sys.eps.battery.cold_charge_lockout {
        hmi.alerts.assert_alert(
            "bms_cold_soak",
            AlertLevel::Caut,
            "ELEC",
            "BMS COLD-SOAK INHIB",
            "BATT HTR",
            "VERIFY ON",
            sys.eps.battery.cold_charge_inhibit_override,
            true,
        );
    }
    if sys.eps.battery.plating_degradation_count > 0 {
        hmi.alerts.assert_alert(
            "bms_plating",
            AlertLevel::Caut,
            "ELEC",
            "LI-ION PLTG CNT > 0",
            "CHG OVRD",
            "SAFE",
            !sys.eps.battery.cold_charge_inhibit_override,
            false,
        );
    }

    // 5. Propulsion ullage / chilldown / throat temp
    if sys.propulsion.lox.pressure_bar < 1.2 {
        hmi.alerts.assert_alert(
            "lox_ull_low",
            AlertLevel::Warn,
            "PROP",
            "LOX ULL P LOW",
            "COPV REG",
            "OPEN",
            sys.propulsion.pressurization.regulator_valve.is_passing(),
            false,
        );
    }
    if throat_t > 1450.0 {
        hmi.alerts.assert_alert(
            "vr900_thrt_hi",
            AlertLevel::Warn,
            "PROP",
            "VR900 THRT T HI",
            "THROTTLE",
            "REDUCE",
            throttle < 0.5,
            false,
        );
    }

    // 6. Bus & RF faults
    if hw.buses.i2c_sda_stuck.iter().any(|&s| s) {
        hmi.alerts.assert_alert(
            "i2c_sda_stuck",
            AlertLevel::Caut,
            "BUS",
            "I2C-0 SDA STUCK",
            "I2C-0",
            "9-CLK CLR",
            false,
            true,
        );
    }
    if sys.comms.earth_occulted || sys.comms.dsn.link_margin_db < 0.0 {
        hmi.alerts.assert_alert(
            "rf_link_loss",
            AlertLevel::Adv,
            "COMM",
            "RF LINK MARGIN LOSS",
            "LGA OMNI",
            "STBY",
            !sys.comms.earth_occulted && sys.comms.dsn.link_margin_db >= 0.0,
            true,
        );
    }
    if sys.eps.avionics_safe_mode {
        hmi.alerts.assert_alert(
            "safe_mode_latch",
            AlertLevel::Warn,
            "FDIR",
            "SAFE MODE LATCH",
            "FDIR SAFE",
            "CLR LATCH",
            false,
            false,
        );
    }
}

/// Persistent compact Master Alert Bar (MASTER WARN / MASTER CAUT / INHIB / ACK)
/// + expandable C&W / STATUS / PROC drawer.
pub fn draw_master_alert_bar_and_drawer(
    ctx: &egui::Context,
    screen: Rect,
    flight: &mut LiveFlightSession,
    hmi: &mut HmiHudState,
    opacity: f32,
) {
    let now_s = hmi.alerts.last_now_s;
    let (warn_n, caut_n, adv_n, inhib_n) = hmi.alerts.active_counts();
    let flash_warn = hmi.alerts.any_unack_warn(now_s) && AlertStateMachine::master_flash_on(now_s);
    let flash_caut = hmi.alerts.any_unack_caut(now_s) && AlertStateMachine::master_flash_on(now_s);
    let inhib_banner = hmi.alerts.phase_inhibit.banner();

    let bar_w = 436.0_f32.min(screen.width() - 24.0);
    let bar_x = screen.center().x - bar_w * 0.5;
    let bar_y = screen.top() + 56.0;

    egui::Area::new(egui::Id::new("cislunar_master_cw_bar"))
        .order(egui::Order::Foreground)
        .fixed_pos(Pos2::new(bar_x, bar_y))
        .show(ctx, |ui| {
            Frame::NONE
                .fill(body_bg(opacity))
                .stroke(Stroke::new(1.0_f32, BORDER_HAIRLINE))
                .corner_radius(RADIUS)
                .inner_margin(Margin::symmetric(6, 3))
                .show(ui, |ui| {
                    ui.set_width(bar_w - 12.0);
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 5.0;

                        // MASTER WARN annunciator (Red triangle + count)
                        let (wr, wresp) = ui.allocate_exact_size(Vec2::new(104.0, 18.0), Sense::click());
                        let w_bg = if warn_n > 0 && flash_warn {
                            WARN_RED
                        } else if warn_n > 0 {
                            WARN_RED.gamma_multiply(0.28)
                        } else {
                            BG_PANEL
                        };
                        let w_fg = if warn_n > 0 && flash_warn {
                            BG_VOID
                        } else if warn_n > 0 {
                            WARN_RED
                        } else {
                            DIM_NEUTRAL
                        };
                        ui.painter().rect_filled(wr, RADIUS, w_bg);
                        ui.painter().rect_stroke(
                            wr,
                            RADIUS,
                            Stroke::new(1.0_f32, if warn_n > 0 { WARN_RED } else { BORDER_HAIRLINE }),
                            StrokeKind::Inside,
                        );
                        if warn_n > 0 {
                            paint_alert_glyph(
                                ui.painter(),
                                Pos2::new(wr.left() + 9.0, wr.center().y),
                                AlertLevel::Warn,
                                4.5,
                            );
                        }
                        ui.painter().text(
                            Pos2::new(wr.center().x + 5.0, wr.center().y),
                            Align2::CENTER_CENTER,
                            format!("WARN {warn_n}"),
                            FontId::monospace(9.5),
                            w_fg,
                        );
                        if wresp.clicked() {
                            hmi.cw_drawer_open = true;
                            hmi.cw_tab = CwDrawerTab::Alerts;
                        }

                        // MASTER CAUT annunciator (Amber diamond + count)
                        let (cr, cresp) = ui.allocate_exact_size(Vec2::new(102.0, 18.0), Sense::click());
                        let c_bg = if caut_n > 0 && flash_caut {
                            CAUT_AMBER
                        } else if caut_n > 0 {
                            CAUT_AMBER.gamma_multiply(0.25)
                        } else {
                            BG_PANEL
                        };
                        let c_fg = if caut_n > 0 && flash_caut {
                            BG_VOID
                        } else if caut_n > 0 {
                            CAUT_AMBER
                        } else {
                            DIM_NEUTRAL
                        };
                        ui.painter().rect_filled(cr, RADIUS, c_bg);
                        ui.painter().rect_stroke(
                            cr,
                            RADIUS,
                            Stroke::new(1.0_f32, if caut_n > 0 { CAUT_AMBER } else { BORDER_HAIRLINE }),
                            StrokeKind::Inside,
                        );
                        if caut_n > 0 {
                            paint_alert_glyph(
                                ui.painter(),
                                Pos2::new(cr.left() + 9.0, cr.center().y),
                                AlertLevel::Caut,
                                4.5,
                            );
                        }
                        ui.painter().text(
                            Pos2::new(cr.center().x + 5.0, cr.center().y),
                            Align2::CENTER_CENTER,
                            format!("CAUT {caut_n}"),
                            FontId::monospace(9.5),
                            c_fg,
                        );
                        if cresp.clicked() {
                            hmi.cw_drawer_open = true;
                            hmi.cw_tab = CwDrawerTab::Alerts;
                        }

                        // Phase INHIB / ADV badge
                        if let Some(banner) = inhib_banner {
                            let (ir, iresp) = ui.allocate_exact_size(Vec2::new(106.0, 18.0), Sense::click());
                            ui.painter().rect_filled(ir, RADIUS, INHIB_MAGENTA.gamma_multiply(0.18));
                            ui.painter().rect_stroke(
                                ir,
                                RADIUS,
                                Stroke::new(1.0_f32, INHIB_MAGENTA),
                                StrokeKind::Inside,
                            );
                            ui.painter().text(
                                ir.center(),
                                Align2::CENTER_CENTER,
                                banner,
                                FontId::monospace(8.5),
                                INHIB_MAGENTA,
                            );
                            if iresp.clicked() {
                                hmi.cw_drawer_open = true;
                                hmi.cw_tab = CwDrawerTab::Status;
                            }
                        } else {
                            let tag = if adv_n > 0 || inhib_n > 0 {
                                format!("ADV {adv_n} INH {inhib_n}")
                            } else {
                                "NOM".to_owned()
                            };
                            let col = if adv_n > 0 { CAUT_AMBER } else { DIM_NEUTRAL };
                            let (ir, iresp) = ui.allocate_exact_size(Vec2::new(106.0, 18.0), Sense::click());
                            ui.painter().rect_filled(ir, RADIUS, BG_PANEL);
                            ui.painter().rect_stroke(ir, RADIUS, Stroke::new(1.0_f32, BORDER_HAIRLINE), StrokeKind::Inside);
                            ui.painter().text(ir.center(), Align2::CENTER_CENTER, tag, FontId::monospace(8.5), col);
                            if iresp.clicked() {
                                hmi.cw_drawer_open = !hmi.cw_drawer_open;
                            }
                        }

                        // Single-click ACK / SILENCE
                        if sharp_button(ui, "ACK", warn_n + caut_n > 0 && !hmi.alerts.silenced, ACT_CYAN, 40.0, 18.0).clicked() {
                            hmi.alerts.ack_silence();
                        }

                        // Expand / collapse C&W drawer
                        let dlbl = if hmi.cw_drawer_open { "C&W ^" } else { "C&W v" };
                        if sharp_button(ui, dlbl, hmi.cw_drawer_open, LABEL_WHITE, 46.0, 18.0).clicked() {
                            hmi.cw_drawer_open = !hmi.cw_drawer_open;
                        }
                    });

                    // Expandable C&W / STATUS / PROC drawer
                    if hmi.cw_drawer_open {
                        ui.add_space(3.0);
                        ui.separator();
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 4.0;
                            if sharp_button(ui, "ALERTS", hmi.cw_tab == CwDrawerTab::Alerts, ACT_CYAN, 62.0, 16.0).clicked() {
                                hmi.cw_tab = CwDrawerTab::Alerts;
                            }
                            if sharp_button(ui, "STATUS", hmi.cw_tab == CwDrawerTab::Status, INHIB_MAGENTA, 62.0, 16.0).clicked() {
                                hmi.cw_tab = CwDrawerTab::Status;
                            }
                            if sharp_button(ui, "PROC", hmi.cw_tab == CwDrawerTab::Proc, NOM_GREEN, 54.0, 16.0).clicked() {
                                hmi.cw_tab = CwDrawerTab::Proc;
                            }
                        });
                        ui.add_space(3.0);

                        match hmi.cw_tab {
                            CwDrawerTab::Alerts => {
                                let mut suppress_id: Option<&'static str> = None;
                                let mut shown = 0;
                                let text_bright = AlertStateMachine::text_flash_bright(now_s);
                                for e in hmi.alerts.active_slice() {
                                    if !e.active || e.inhibited || e.suppressed {
                                        continue;
                                    }
                                    shown += 1;
                                    let col = if e.is_flashing(now_s) && !text_bright {
                                        e.level.color().gamma_multiply(0.62)
                                    } else {
                                        e.level.color()
                                    };
                                    ui.horizontal(|ui| {
                                        ui.label(
                                            egui::RichText::new(format!("[{}] {} : {}", e.level.code(), e.subsystem, e.title))
                                                .font(FontId::monospace(9.5))
                                                .color(col),
                                        );
                                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                            if sharp_button(ui, "SUPP", false, DIM_NEUTRAL, 38.0, 14.0).clicked() {
                                                suppress_id = Some(e.id);
                                            }
                                        });
                                    });
                                    // ECAM / eProc action line: SUBSYSTEM .. ACTION
                                    let act_col = if e.confirmed { NOM_GREEN } else { ACT_CYAN };
                                    let act_tag = if e.confirmed { "CONF" } else { e.action_verb };
                                    ui.label(
                                        egui::RichText::new(format!("   {} .. {}", e.action_subsys, act_tag))
                                            .font(FontId::monospace(9.0))
                                            .color(act_col),
                                    );
                                }
                                if let Some(id) = suppress_id {
                                    hmi.alerts.toggle_suppress(id);
                                }
                                if shown == 0 {
                                    ui.label(
                                        egui::RichText::new("NO ACTIVE ALERTS")
                                            .font(FontId::monospace(9.0))
                                            .color(DIM_NEUTRAL),
                                    );
                                }
                            }
                            CwDrawerTab::Status => {
                                let mut any = false;
                                for e in hmi.alerts.active_slice() {
                                    if e.active && (e.inhibited || e.suppressed) {
                                        any = true;
                                        let reason = if e.inhibited { "INHIB" } else { "SUPP" };
                                        ui.label(
                                            egui::RichText::new(format!("[{reason}] {} : {}", e.subsystem, e.title))
                                                .font(FontId::monospace(9.0))
                                                .color(INHIB_MAGENTA),
                                        );
                                    }
                                }
                                if let Some(sys) = flight.sim.vehicle_systems() {
                                    for i in 0..sys.hardware.fdir.ids.len() {
                                        if sys.hardware.fdir.inhibited[i] {
                                            any = true;
                                            ui.label(
                                                egui::RichText::new(format!("[FDIR INHIB] {}", sys.hardware.fdir.names[i]))
                                                    .font(FontId::monospace(9.0))
                                                    .color(INHIB_MAGENTA),
                                            );
                                        }
                                    }
                                }
                                if !any {
                                    ui.label(
                                        egui::RichText::new("STATUS CLEAR")
                                            .font(FontId::monospace(9.0))
                                            .color(DIM_NEUTRAL),
                                    );
                                }
                            }
                            CwDrawerTab::Proc => {
                                // Compact live telemetry-tied eProc checklist strip (NASA F.6.3)
                                let (chilled, ull_ok, bus_ok, rf_ok, safe_clr) =
                                    if let Some(sys) = flight.sim.vehicle_systems() {
                                        (
                                            sys.propulsion.feedline_temp_k <= sys.propulsion.feedline_chilled_threshold_k,
                                            sys.propulsion.lox.pressure_bar >= 1.5,
                                            sys.eps.battery.bus_voltage_v >= 24.0,
                                            !sys.comms.earth_occulted && sys.comms.dsn.link_margin_db >= 0.0,
                                            !sys.eps.avionics_safe_mode,
                                        )
                                    } else {
                                        (true, true, true, true, true)
                                    };
                                let steps = [
                                    ("PROP CHILL", "VERIFY <=145 K", chilled),
                                    ("LOX ULL P", "VERIFY >=1.5 bar", ull_ok),
                                    ("MAIN BUS V", "VERIFY >=24 VDC", bus_ok),
                                    ("DSN RF LNK", "VERIFY MARG >=0 dB", rf_ok),
                                    ("FDIR SAFE", "VERIFY CLR", safe_clr),
                                ];
                                for (idx, (sub, act, live_ok)) in steps.iter().enumerate() {
                                    let done = *live_ok || hmi.proc_manual_done[idx];
                                    ui.horizontal(|ui| {
                                        let mark = if done { "[CONF]" } else { "[PEND]" };
                                        let col = if done { NOM_GREEN } else { ACT_CYAN };
                                        ui.label(
                                            egui::RichText::new(format!("{mark} {sub} .. {act}"))
                                                .font(FontId::monospace(9.0))
                                                .color(col),
                                        );
                                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                            if sharp_button(ui, if hmi.proc_manual_done[idx] { "RST" } else { "CHK" }, done, NOM_GREEN, 32.0, 14.0).clicked() {
                                                hmi.proc_manual_done[idx] = !hmi.proc_manual_done[idx];
                                            }
                                        });
                                    });
                                }
                            }
                        }
                    }
                });
        });
}

/// Custom vector P&ID inside the existing prop_cryo window.
pub fn draw_prop_synoptic_pid(ui: &mut Ui, flight: &LiveFlightSession, hmi: &HmiHudState) {
    let Some(sys) = flight.sim.vehicle_systems() else {
        draw_tabular_row(ui, "PROP SYS", None, "", "", "NO DATA", XX_AMBER);
        return;
    };

    let p = &sys.propulsion;
    let s4 = &sys.stage4_telem;
    let throat_t_val = sys.thermal.temp_k(ThermalNodeId::Vr900Chamber);
    let throat_t = if throat_t_val.is_finite() && throat_t_val > 1.0 { Some(throat_t_val) } else { None };
    let lox_frac = p.lox.fill_fraction().clamp(0.0, 1.0) as f32;
    let lch4_frac = p.lch4.fill_fraction().clamp(0.0, 1.0) as f32;

    // 1. Custom egui::Painter vector P&ID (hex-core stacked LOX/LCH4 + side-lobe GHe COPVs + VR900 + valves)
    let w = ui.available_width().max(220.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(w, 108.0), Sense::hover());
    let ptr = ui.painter();
    ptr.rect_filled(rect, RADIUS, BG_VOID);
    ptr.rect_stroke(rect, RADIUS, Stroke::new(1.0_f32, BORDER_HAIRLINE), StrokeKind::Inside);

    let cx = rect.center().x;
    // Left side-lobe COPV (PORT) & Right side-lobe COPV (STBD)
    let copv_l = Rect::from_center_size(Pos2::new(rect.left() + 34.0, rect.top() + 38.0), Vec2::new(42.0, 34.0));
    let copv_r = Rect::from_center_size(Pos2::new(rect.right() - 34.0, rect.top() + 38.0), Vec2::new(42.0, 34.0));
    for (cr, tag) in [(copv_l, "HE-P"), (copv_r, "HE-S")] {
        ptr.rect_filled(cr, RADIUS, BG_PANEL);
        ptr.rect_stroke(cr, RADIUS, Stroke::new(1.0_f32, BORDER_STRONG), StrokeKind::Inside);
        ptr.text(Pos2::new(cr.center().x, cr.top() + 10.0), Align2::CENTER_CENTER, tag, FontId::monospace(8.5), TEXT_SECONDARY);
        ptr.text(
            Pos2::new(cr.center().x, cr.bottom() - 10.0),
            Align2::CENTER_CENTER,
            format!("{:.0}b", s4.copv_pressure_bar),
            FontId::monospace(8.5),
            LABEL_WHITE,
        );
    }

    // Hex-core stacked LOX (upper) & LCH4 (lower) tanks
    let lox_r = Rect::from_center_size(Pos2::new(cx, rect.top() + 26.0), Vec2::new(72.0, 26.0));
    let ch4_r = Rect::from_center_size(Pos2::new(cx, rect.top() + 60.0), Vec2::new(72.0, 26.0));
    for (tr, frac, lbl, p_bar) in [
        (lox_r, lox_frac, "LOX", p.lox.pressure_bar),
        (ch4_r, lch4_frac, "LCH4", p.lch4.pressure_bar),
    ] {
        ptr.rect_filled(tr, RADIUS, BG_PANEL);
        let fill_h = (tr.height() - 2.0) * frac;
        if fill_h > 0.5 {
            ptr.rect_filled(
                Rect::from_min_max(
                    Pos2::new(tr.left() + 1.0, tr.bottom() - 1.0 - fill_h),
                    Pos2::new(tr.right() - 1.0, tr.bottom() - 1.0),
                ),
                CornerRadius::ZERO,
                Color32::from_rgb(0x1E, 0x35, 0x4A),
            );
        }
        ptr.rect_stroke(tr, RADIUS, Stroke::new(1.0_f32, BORDER_STRONG), StrokeKind::Inside);
        ptr.text(
            tr.center(),
            Align2::CENTER_CENTER,
            format!("{lbl} {:.0}% {p_bar:.1}b", frac * 100.0),
            FontId::monospace(8.5),
            LABEL_WHITE,
        );
    }

    // Pressurant & feedline paths + valve bowtie symbols (CMD vs SW)
    let reg_open = p.pressurization.regulator_valve.is_passing();
    let reg_pos = Pos2::new(cx - 56.0, rect.top() + 38.0);
    ptr.line_segment([copv_l.right_center(), reg_pos], Stroke::new(1.2_f32, ACT_CYAN));
    ptr.line_segment([reg_pos, Pos2::new(lox_r.left(), lox_r.center().y)], Stroke::new(1.2_f32, if reg_open { NOM_GREEN } else { DIM_NEUTRAL }));
    paint_valve_symbol(ptr, reg_pos, 9.0, reg_open, false);

    // VR900 engine nozzle symbol at bottom center
    let eng_top = Pos2::new(cx, ch4_r.bottom() + 4.0);
    let eng_bot = Pos2::new(cx, rect.bottom() - 6.0);
    let v_feed_open = sys
        .hardware
        .valves
        .valve_cmd_open
        .first()
        .map(|&v| v > 0.5)
        .unwrap_or(reg_open);
    let v_mismatch = sys.hardware.valves.valve_mismatch_active.iter().any(|&m| m);
    ptr.line_segment([ch4_r.center_bottom(), eng_bot], Stroke::new(1.2_f32, if v_feed_open { NOM_GREEN } else { DIM_NEUTRAL }));
    paint_valve_symbol(ptr, Pos2::new(cx, eng_top.y + 4.0), 9.0, v_feed_open, v_mismatch);
    let th_col = match throat_t {
        Some(t) if t > 1450.0 => WARN_RED,
        Some(t) if t > 1100.0 => CAUT_AMBER,
        Some(_) => LABEL_WHITE,
        None => XX_AMBER,
    };
    let (th_str, _) = format_or_xx(throat_t, 0);
    ptr.text(
        Pos2::new(cx + 42.0, rect.bottom() - 12.0),
        Align2::LEFT_CENTER,
        format!("VR900 {th_str} K"),
        FontId::monospace(8.5),
        th_col,
    );
    ptr.text(
        Pos2::new(rect.left() + 6.0, rect.bottom() - 12.0),
        Align2::LEFT_CENTER,
        format!("w1 {:.2} rad/s", sys.mass_ledger.slosh_omega_rad_s),
        FontId::monospace(8.5),
        TEXT_SECONDARY,
    );

    ui.add_space(4.0);

    // 2. ISA-101 Operating-Range Bars + Stage 4j COPV / Negative-JT / Chilldown / VR900 registers
    draw_isa101_bar(
        ui,
        "LOX ULL P",
        Some(p.lox.pressure_bar),
        2,
        "bar",
        0.0,
        6.0,
        1.8,
        4.2,
        1.2,
        5.2,
        hmi.trends.ullage_p_bar.trend_dir(0.03),
    );
    draw_isa101_bar(
        ui,
        "LCH4 INLT T",
        Some(s4.feedline_temp_k),
        1,
        "K",
        85.0,
        260.0,
        90.0,
        p.feedline_chilled_threshold_k,
        85.0,
        220.0,
        0,
    );
    draw_isa101_bar(
        ui,
        "VR900 THRT T",
        throat_t,
        0,
        "K",
        200.0,
        1800.0,
        250.0,
        1150.0,
        200.0,
        1450.0,
        hmi.trends.throat_t_k.trend_dir(5.0),
    );

    ui.add_space(2.0);
    {
        let mut b0 = [0u8; 24];
        let mut b1 = [0u8; 24];
        let mut b2 = [0u8; 24];
        let mut b3 = [0u8; 24];
        let p_s = crate::synoptics::write_f64(&mut b0, s4.copv_pressure_bar, 1);
        let t_s = crate::synoptics::write_f64(&mut b1, s4.copv_temp_k, 1);
        let jt_s = crate::synoptics::write_f64(&mut b2, s4.copv_reg_outlet_temp_k, 1);
        let he_s = crate::synoptics::write_f64(&mut b3, s4.copv_he_mass_kg, 2);
        draw_tabular_row(ui, "COPV HE P", Some(p_s), "bar", ">40", if s4.copv_pressure_bar > 40.0 { "NOM" } else { "LOW" }, if s4.copv_pressure_bar > 40.0 { NOM_GREEN } else { CAUT_AMBER });
        draw_tabular_row(ui, "COPV HE T", Some(t_s), "K", "120..320", "NOM", TEXT_SECONDARY);
        draw_tabular_row(ui, "REG JT T", Some(jt_s), "K", "NEG-JT", if s4.copv_reg_outlet_temp_k > s4.copv_temp_k { "WARM" } else { "NOM" }, ACT_CYAN);
        draw_tabular_row(ui, "HE REM", Some(he_s), "kg", ">0.5", if s4.copv_he_mass_kg > 0.5 { "NOM" } else { "CAUT" }, if s4.copv_he_mass_kg > 0.5 { NOM_GREEN } else { CAUT_AMBER });
    }
    draw_tabular_row(
        ui,
        "VALVE CMD/SW",
        Some(if v_feed_open { "OPEN" } else { "CLSD" }),
        "",
        "SW MATCH",
        if v_mismatch { "MISMATCH" } else { "CONF" },
        if v_mismatch { CAUT_AMBER } else { NOM_GREEN },
    );

    ui.add_space(3.0);
    draw_sparkline(
        ui,
        "LOX ULL P (30s)",
        "bar",
        &hmi.trends.ullage_p_bar,
        ACT_CYAN,
        Some(1.8),
        Some(1.2),
        w,
        30.0,
    );
    ui.add_space(2.0);
    draw_sparkline(
        ui,
        "VR900 THRT T (30s)",
        "K",
        &hmi.trends.throat_t_k,
        WARN_RED,
        Some(1150.0),
        Some(1450.0),
        w,
        28.0,
    );
    ui.add_space(2.0);
    draw_sparkline(
        ui,
        "SLOSH W1 (30s)",
        "rad/s",
        &hmi.trends.slosh_w1,
        ACT_CYAN,
        None,
        None,
        w,
        28.0,
    );
}

/// Single-line vector diagram + Stage 4j BMS cold-soak / PLTG CNT + hazard-guarded override inside eps_power.
pub fn draw_elec_synoptic_sld(
    ui: &mut Ui,
    flight: &mut LiveFlightSession,
    hmi: &mut HmiHudState,
    now_s: f64,
) {
    let Some(sys) = flight.sim.vehicle_systems() else {
        draw_tabular_row(ui, "EPS SYS", None, "", "", "NO DATA", XX_AMBER);
        return;
    };

    let batt = &sys.eps.battery;
    let hw = &sys.hardware;
    let gen_w = sys.eps.generator_w;
    let load_w = sys.eps.total_load_w;
    let cold_inhib = batt.cold_charge_lockout && !batt.cold_charge_inhibit_override;
    let ovrd_active = batt.cold_charge_inhibit_override;
    let pltg_cnt = batt.plating_degradation_count;
    let min_cell_k = batt.temp_k;
    let bus_v = batt.bus_voltage_v;
    let soc_pct = batt.soc * 100.0;
    let sel_cnt = hw.power.sel_event_count;

    // 1. Single-line vector diagram: 3 solar arrays -> MPPT -> Main Bus -> BMS & DC-DC Rails
    let w = ui.available_width().max(220.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(w, 92.0), Sense::hover());
    let ptr = ui.painter();
    ptr.rect_filled(rect, RADIUS, BG_VOID);
    ptr.rect_stroke(rect, RADIUS, Stroke::new(1.0_f32, BORDER_HAIRLINE), StrokeKind::Inside);

    // 3 Solar Arrays across top
    let sa_labels = ["SA-TOP +20", "SA-VNT-P", "SA-VNT-S"];
    let bus_y = rect.top() + 44.0;
    ptr.line_segment(
        [Pos2::new(rect.left() + 14.0, bus_y), Pos2::new(rect.right() - 14.0, bus_y)],
        Stroke::new(2.0_f32, if bus_v >= 24.0 { NOM_GREEN } else { WARN_RED }),
    );
    ptr.text(
        Pos2::new(rect.left() + 16.0, bus_y - 8.0),
        Align2::LEFT_CENTER,
        format!("28V BUS {bus_v:.1} VDC"),
        FontId::monospace(8.5),
        LABEL_WHITE,
    );

    for (idx, lbl) in sa_labels.iter().enumerate() {
        let sx = rect.left() + 42.0 + idx as f32 * ((w - 84.0) / 2.0);
        let sr = Rect::from_center_size(Pos2::new(sx, rect.top() + 16.0), Vec2::new(62.0, 18.0));
        let byp = hw.power.pv_bypass_active_mask.get(idx).copied().unwrap_or(0);
        let p_w = hw.power.pv_power_w.get(idx).copied().unwrap_or(gen_w / 3.0);
        ptr.rect_filled(sr, RADIUS, BG_PANEL);
        ptr.rect_stroke(sr, RADIUS, Stroke::new(1.0_f32, if byp != 0 { CAUT_AMBER } else { BORDER_STRONG }), StrokeKind::Inside);
        ptr.text(sr.center(), Align2::CENTER_CENTER, format!("{lbl} {:.0}W", p_w), FontId::monospace(7.8), LABEL_WHITE);
        let p_top = Pos2::new(sx, sr.bottom());
        let p_bus = Pos2::new(sx, bus_y);
        if p_w > 1.0 {
            ptr.line_segment([p_top, p_bus], Stroke::new(1.2_f32, NOM_GREEN));
            ptr.circle_filled(p_bus, 2.5, NOM_GREEN);
        } else {
            paint_dashed_line(ptr, p_top, p_bus, Stroke::new(1.0_f32, DIM_NEUTRAL), 3.0, 3.0);
        }
    }

    // Bottom row: Li-ion BMS + DC-DC rails (28V/12V/3.3V) with amber XX on unpowered rails
    let bms_r = Rect::from_min_size(Pos2::new(rect.left() + 8.0, bus_y + 12.0), Vec2::new(92.0, 28.0));
    ptr.line_segment([Pos2::new(bms_r.center().x, bus_y), Pos2::new(bms_r.center().x, bms_r.top())], Stroke::new(1.2_f32, ACT_CYAN));
    ptr.circle_filled(Pos2::new(bms_r.center().x, bus_y), 2.5, ACT_CYAN);
    ptr.rect_filled(bms_r, RADIUS, BG_PANEL);
    ptr.rect_stroke(
        bms_r,
        RADIUS,
        Stroke::new(1.0_f32, if cold_inhib || pltg_cnt > 0 { CAUT_AMBER } else { BORDER_STRONG }),
        StrokeKind::Inside,
    );
    ptr.text(
        Pos2::new(bms_r.center().x, bms_r.top() + 9.0),
        Align2::CENTER_CENTER,
        format!("BMS SOC {soc_pct:.0}%"),
        FontId::monospace(8.5),
        LABEL_WHITE,
    );
    ptr.text(
        Pos2::new(bms_r.center().x, bms_r.bottom() - 8.0),
        Align2::CENTER_CENTER,
        if cold_inhib { "COLD INHIB" } else if ovrd_active { "OVRD ACTV" } else { "CHG NOM" },
        FontId::monospace(8.0),
        if cold_inhib { CAUT_AMBER } else if ovrd_active { INHIB_MAGENTA } else { NOM_GREEN },
    );

    // 3 DC-DC rail drops
    let n_rails = hw.power.rail_ids.len().min(3);
    for i in 0..n_rails {
        let rx = bms_r.right() + 8.0 + i as f32 * 40.0;
        let rr = Rect::from_min_size(Pos2::new(rx, bus_y + 12.0), Vec2::new(36.0, 28.0));
        let pgood = hw.power.rail_pgood[i];
        let v_out = hw.power.rail_v_out[i];
        if pgood {
            ptr.line_segment([Pos2::new(rr.center().x, bus_y), Pos2::new(rr.center().x, rr.top())], Stroke::new(1.2_f32, NOM_GREEN));
            ptr.circle_filled(Pos2::new(rr.center().x, bus_y), 2.5, NOM_GREEN);
        } else {
            paint_dashed_line(ptr, Pos2::new(rr.center().x, bus_y), Pos2::new(rr.center().x, rr.top()), Stroke::new(1.1_f32, XX_AMBER), 3.0, 2.5);
        }
        ptr.rect_filled(rr, RADIUS, BG_PANEL);
        ptr.rect_stroke(rr, RADIUS, Stroke::new(1.0_f32, if pgood { BORDER_HAIRLINE } else { XX_AMBER }), StrokeKind::Inside);
        ptr.text(
            Pos2::new(rr.center().x, rr.top() + 9.0),
            Align2::CENTER_CENTER,
            format!("{:.0}V", hw.power.rail_v_out_nom[i]),
            FontId::monospace(8.0),
            TEXT_SECONDARY,
        );
        ptr.text(
            Pos2::new(rr.center().x, rr.bottom() - 8.0),
            Align2::CENTER_CENTER,
            if pgood { format!("{v_out:.1}") } else { "XX".to_owned() },
            FontId::monospace(8.5),
            if pgood { LABEL_WHITE } else { XX_AMBER },
        );
    }

    ui.add_space(4.0);
    draw_isa101_bar(ui, "BUS V", Some(bus_v), 2, "VDC", 20.0, 32.0, 25.5, 29.8, 22.5, 31.0, hmi.trends.bus_v.trend_dir(0.05));
    draw_isa101_bar(ui, "BMS SOC", Some(soc_pct), 1, "%", 0.0, 100.0, 30.0, 98.0, 15.0, 100.0, hmi.trends.soc_pct.trend_dir(0.1));
    {
        let mut b0 = [0u8; 24];
        let mut b1 = [0u8; 24];
        let mut b2 = [0u8; 32];
        let t_s = crate::synoptics::write_f64(&mut b0, min_cell_k, 1);
        let p_s = crate::synoptics::write_f64(&mut b1, pltg_cnt as f64, 0);
        use std::io::Write;
        let mut c = std::io::Cursor::new(&mut b2[..]);
        let _ = write!(c, "{gen_w:.0}/{load_w:.0}");
        let n = c.position() as usize;
        let gl = std::str::from_utf8(&b2[..n]).unwrap_or("XX");
        draw_tabular_row(
            ui,
            "CELL MIN T",
            Some(t_s),
            "K",
            ">=273.2",
            if min_cell_k < 273.15 { "COLD-SOAK" } else { "NOM" },
            if min_cell_k < 273.15 { CAUT_AMBER } else { NOM_GREEN },
        );
        draw_tabular_row(
            ui,
            "PLTG CNT",
            Some(p_s),
            "evt",
            "0",
            if pltg_cnt > 0 { "DEGR" } else { "NOM" },
            if pltg_cnt > 0 { CAUT_AMBER } else { NOM_GREEN },
        );
        draw_tabular_row(
            ui,
            "GEN / LOAD",
            Some(gl),
            "W",
            "MPPT",
            if gen_w >= load_w { "CHG" } else { "DISCH" },
            if gen_w >= load_w { NOM_GREEN } else { TEXT_SECONDARY },
        );
    }

    // Hazard-tape guarded BMS cold-soak inhibit override (allows inducing/observing plating on Realistic preset)
    ui.add_space(3.0);
    let cmd_str = if ovrd_active { "OVRD" } else { "LOCKOUT" };
    let conf_str = if cold_inhib { "INHIB" } else if ovrd_active { "OVRD" } else { "NOM" };
    if draw_hazard_guarded_control(
        ui,
        &mut hmi.guards,
        "bms_cold_ovrd",
        "BMS COLD INHIB",
        "ALLOWS LI-ION CHG <273K (PLATING RISK)",
        cmd_str,
        conf_str,
        now_s,
    ) {
        if let Some(sys_mut) = flight.sim.vehicle_systems_mut() {
            sys_mut.eps.battery.cold_charge_inhibit_override = !ovrd_active;
        }
    }

    // Hazard-tape guarded SEL power-cycle if SEL events present or operator needs reset
    if sel_cnt > 0 {
        ui.add_space(2.0);
        if draw_hazard_guarded_control(
            ui,
            &mut hmi.guards,
            "sel_pwr_cyc",
            "SEL RAIL CYC",
            "CYCLES LATCHED DC-DC RAIL",
            "ARM",
            "LATCH",
            now_s,
        ) {
            if let Some(sys_mut) = flight.sim.vehicle_systems_mut() {
                for l in &mut sys_mut.hardware.power.rail_sel_latched {
                    *l = false;
                }
            }
        }
    }

    ui.add_space(3.0);
    draw_sparkline(ui, "BUS V (30s)", "VDC", &hmi.trends.bus_v, NOM_GREEN, Some(25.5), Some(22.5), w, 28.0);
    ui.add_space(2.0);
    draw_sparkline(ui, "BMS SOC (30s)", "%", &hmi.trends.soc_pct, ACT_CYAN, Some(30.0), Some(15.0), w, 28.0);
}

/// Quiet-dark COMM synoptic inside the existing comms_sys window.
pub fn draw_comms_synoptic(ui: &mut Ui, flight: &LiveFlightSession, hmi: &HmiHudState) {
    let Some(sys) = flight.sim.vehicle_systems() else {
        draw_tabular_row(ui, "RF SYS", None, "", "", "NO DATA", XX_AMBER);
        return;
    };
    let dsn = &sys.comms.dsn;
    let s4 = &sys.stage4_telem;
    let link_live = !sys.comms.earth_occulted && dsn.link_margin_db > -20.0;
    let w = ui.available_width().max(210.0);

    draw_isa101_bar(
        ui,
        "FEC MARG",
        if link_live { Some(dsn.link_margin_db) } else { None },
        1,
        "dB",
        -5.0,
        20.0,
        3.0,
        20.0,
        0.0,
        25.0,
        hmi.trends.snr_db.trend_dir(0.3),
    );
    draw_isa101_bar(
        ui,
        "POL LOSS",
        if link_live { Some(s4.pol_loss_db) } else { None },
        1,
        "dB",
        0.0,
        25.0,
        0.0,
        3.0,
        0.0,
        15.0,
        0,
    );
    let ber_str = format!("{:.1e}", s4.fec_ber);
    draw_tabular_row(
        ui,
        "LDPC/RS BER",
        if link_live { Some(&ber_str) } else { None },
        "",
        "<1e-5",
        if !link_live { "NO DATA" } else if s4.fec_ber < 1e-5 { "LOCK" } else { "CLIFF" },
        if !link_live { XX_AMBER } else if s4.fec_ber < 1e-5 { NOM_GREEN } else { WARN_RED },
    );
    let ant_lbl = if sys.comms.hga_body_masked || sys.comms.hga_gimbal_limited {
        "LGA 4x OMNI"
    } else {
        "HGA + 4x LGA"
    };
    draw_tabular_row(
        ui,
        "ANTENNA",
        Some(ant_lbl),
        sys.comms.band.short_code(),
        "RHCP",
        if link_live { "ACTV" } else { "LOS" },
        if link_live { NOM_GREEN } else { CAUT_AMBER },
    );
    if let Some(next_ho) = dsn.upcoming_handovers.first() {
        let dt_min = ((next_ho.jd_utc - flight.sim.current_jd_utc()) * 1440.0).max(0.0);
        draw_tabular_row(
            ui,
            "DSN HO",
            Some(&format!("T-{dt_min:.0}m")),
            &next_ho.station_id,
            "",
            "STBY",
            ACT_CYAN,
        );
    }
    ui.add_space(3.0);
    draw_sparkline(ui, "DSN SNR (30s)", "dB", &hmi.trends.snr_db, ACT_CYAN, Some(7.5), Some(4.5), w, 30.0);
}
