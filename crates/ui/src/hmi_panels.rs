//! Phase 14a Aerospace Mission-Critical HMI Synoptic Panels & Master C&W / PROC Drawer.
//!
//! Renders inside the existing `crates/ui/src/screens/hud.rs` window containers without
//! altering window chrome, persisted `FloatingWindowState` keys, or simulation physics.

use egui::{
    Align2, Color32, CornerRadius, FontId, Frame, Margin, Pos2, Rect, Sense, Stroke, StrokeKind,
    Ui, Vec2,
};
use sim::schematics::SchematicDomain;
use sim::systems::ThermalNodeId;

use crate::flight::LiveFlightSession;
use crate::schematics::{
    apply_schematic_control, draw_schematic_canvas, CrossProbeState, SchematicViewportState,
    SchematicsCache,
};
use crate::synoptics::{
    draw_collapsible_section_header, draw_hazard_guarded_control, draw_isa101_bar, draw_sparkline,
    draw_tabular_row, paint_alert_glyph, sharp_button, AlertLevel, AlertStateMachine,
    HazardGuardBank, PhaseInhibit, TelemetryTrends,
};
use crate::theme::{
    ACT_CYAN, BG_PANEL, BG_VOID, BORDER_HAIRLINE, CAUT_AMBER, DIM_NEUTRAL, INHIB_MAGENTA,
    LABEL_WHITE, NOM_GREEN, RADIUS, TEXT_SECONDARY, WARN_RED, XX_AMBER,
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CwDrawerTab {
    #[default]
    Alerts,
    Status,
    Proc,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PropSections {
    pub pid: bool,
    pub telem: bool,
    pub trends: bool,
    pub valves_fill: bool,
}

impl Default for PropSections {
    fn default() -> Self {
        Self {
            pid: true,
            telem: true,
            trends: false,
            valves_fill: true,
        }
    }
}

impl PropSections {
    pub fn is_compact(&self) -> bool {
        !self.pid && !self.trends
    }
    pub fn set_compact(&mut self, compact: bool) {
        if compact {
            self.pid = false;
            self.telem = true;
            self.trends = false;
            self.valves_fill = false;
        } else {
            *self = Self::default();
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EpsSections {
    pub sld: bool,
    pub telem: bool,
    pub guards: bool,
    pub trends: bool,
    pub pdu: bool,
}

impl Default for EpsSections {
    fn default() -> Self {
        Self {
            sld: true,
            telem: true,
            guards: true,
            trends: false,
            pdu: true,
        }
    }
}

impl EpsSections {
    pub fn is_compact(&self) -> bool {
        !self.sld && !self.trends
    }
    pub fn set_compact(&mut self, compact: bool) {
        if compact {
            self.sld = false;
            self.telem = true;
            self.guards = false;
            self.trends = false;
            self.pdu = false;
        } else {
            *self = Self::default();
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CommSections {
    pub rf: bool,
    pub link: bool,
    pub trends: bool,
    pub fault_inj: bool,
}

impl Default for CommSections {
    fn default() -> Self {
        Self {
            rf: true,
            link: true,
            trends: false,
            fault_inj: false,
        }
    }
}

impl CommSections {
    pub fn is_compact(&self) -> bool {
        !self.rf && !self.trends && !self.fault_inj
    }
    pub fn set_compact(&mut self, compact: bool) {
        if compact {
            self.rf = false;
            self.link = true;
            self.trends = false;
            self.fault_inj = false;
        } else {
            *self = Self::default();
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OrbitSections {
    pub orbit: bool,
    pub limits: bool,
    pub entry_env: bool,
}

impl Default for OrbitSections {
    fn default() -> Self {
        Self {
            orbit: true,
            limits: true,
            entry_env: false,
        }
    }
}

impl OrbitSections {
    pub fn is_compact(&self) -> bool {
        !self.orbit
    }
    pub fn set_compact(&mut self, compact: bool) {
        if compact {
            self.orbit = false;
            self.limits = true;
            self.entry_env = false;
        } else {
            *self = Self::default();
        }
    }
}

/// Persistent UI-only state for Phase 14a C&W drawer, trends, hazard guards, collapsible sections, and schematics.
#[derive(Clone, Debug)]
pub struct HmiHudState {
    pub alerts: AlertStateMachine,
    pub trends: TelemetryTrends,
    pub guards: HazardGuardBank,
    pub cw_drawer_open: bool,
    pub cw_drawer_bottom_y: f32,
    pub cw_tab: CwDrawerTab,
    pub cw_emer_canc: bool,
    pub proc_manual_done: [bool; 5],
    pub schematics_cache: SchematicsCache,
    pub cross_probe: CrossProbeState,
    pub prop_vp: SchematicViewportState,
    pub elec_vp: SchematicViewportState,
    pub bus_vp: SchematicViewportState,
    pub comm_vp: SchematicViewportState,
    pub prop_sec: PropSections,
    pub eps_sec: EpsSections,
    pub comm_sec: CommSections,
    pub orbit_sec: OrbitSections,
}

impl Default for HmiHudState {
    fn default() -> Self {
        Self {
            alerts: AlertStateMachine::default(),
            trends: TelemetryTrends::default(),
            guards: HazardGuardBank::default(),
            cw_drawer_open: false,
            cw_drawer_bottom_y: 0.0,
            cw_tab: CwDrawerTab::Alerts,
            cw_emer_canc: false,
            proc_manual_done: [false; 5],
            schematics_cache: SchematicsCache::default(),
            cross_probe: CrossProbeState::default(),
            prop_vp: SchematicViewportState::default(),
            elec_vp: SchematicViewportState::default(),
            bus_vp: SchematicViewportState::default(),
            comm_vp: SchematicViewportState::default(),
            prop_sec: PropSections::default(),
            eps_sec: EpsSections::default(),
            comm_sec: CommSections::default(),
            orbit_sec: OrbitSections::default(),
        }
    }
}

/// Map a C&W alert ID to its primary schematic domain and target node ID for one-click jump/frame.
pub fn alert_focus_target(id: &str, action_subsys: &str) -> (SchematicDomain, &'static str) {
    match id {
        "rail_12v_act_drop" => (SchematicDomain::Elec, "rail_12v_act"),
        "rail_pgood_loss" => (SchematicDomain::Elec, "bus_28v"),
        "sspc_i2t_trip" => match action_subsys {
            "SSPC_TVC" => (SchematicDomain::Elec, "sspc_tvc"),
            "SSPC_RCS" => (SchematicDomain::Elec, "sspc_rcs"),
            "SSPC_RF" => (SchematicDomain::Elec, "sspc_rf"),
            _ => (SchematicDomain::Elec, "bus_28v"),
        },
        "bms_cold_soak" | "bms_plating" => (SchematicDomain::Elec, "bms_pack"),
        "lox_ull_low" => (SchematicDomain::Prop, "lox_main"),
        "vr900_thrt_hi" => (SchematicDomain::Prop, "vr900_engine"),
        "i2c_sda_stuck" => (SchematicDomain::Bus, "i2c_housekeeping"),
        "rf_link_loss" => (SchematicDomain::Comm, "dsn_station"),
        "safe_mode_latch" => (SchematicDomain::Bus, "fcc_a"),
        _ => (SchematicDomain::Bus, "fcc_a"),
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

    if let Some(sspc_i) = hw.power.sspc_tripped.iter().position(|&t| t) {
        let sspc_subsys: &'static str = match hw.power.sspc_ids.get(sspc_i).map(String::as_str) {
            Some("sspc_tvc") => "SSPC_TVC",
            Some("sspc_rcs") => "SSPC_RCS",
            Some("sspc_rf") => "SSPC_RF",
            _ => "SSPC_BUS",
        };
        hmi.alerts.assert_alert(
            "sspc_i2t_trip",
            AlertLevel::Warn,
            "ELEC",
            "SSPC I2T TRIP",
            sspc_subsys,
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
        let (act_sub, act_verb, act_conf) = if sys.eps.battery.cold_charge_inhibit_override {
            ("CHG OVRD", "LOCKOUT", false)
        } else {
            ("BATT HTR", "VERIFY ON", sys.eps.battery.temp_k >= 273.15)
        };
        hmi.alerts.assert_alert(
            "bms_plating",
            AlertLevel::Caut,
            "ELEC",
            "LI-ION PLTG CNT > 0",
            act_sub,
            act_verb,
            act_conf,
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
    let bar_y = screen.top() + 114.0;

    let area_resp = egui::Area::new(egui::Id::new("cislunar_master_cw_bar"))
        .order(egui::Order::Foreground)
        .fixed_pos(Pos2::new(bar_x, bar_y))
        .show(ctx, |ui| {
            Frame::NONE
                .fill(BG_VOID)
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
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                ui.spacing_mut().item_spacing.x = 4.0;
                                let has_hidden = hmi.alerts.suppressed_count() > 0 || hmi.cw_emer_canc;
                                if sharp_button(ui, "RCL", has_hidden, ACT_CYAN, 34.0, 16.0).clicked() {
                                    hmi.alerts.recall_suppressed();
                                    hmi.cw_emer_canc = false;
                                }
                                if sharp_button(ui, "EMER CANC", hmi.cw_emer_canc, CAUT_AMBER, 68.0, 16.0).clicked() {
                                    hmi.cw_emer_canc = !hmi.cw_emer_canc;
                                }
                            });
                        });
                        ui.add_space(3.0);

                        match hmi.cw_tab {
                            CwDrawerTab::Alerts => {
                                let mut suppress_id: Option<&'static str> = None;
                                let mut jump_req: Option<(SchematicDomain, &'static str)> = None;
                                let mut total_visible = 0usize;
                                let mut shown = 0usize;
                                let text_bright = AlertStateMachine::text_flash_bright(now_s);
                                for e in hmi.alerts.active_slice() {
                                    if !e.active || e.inhibited || e.suppressed {
                                        continue;
                                    }
                                    if hmi.cw_emer_canc && e.level == AlertLevel::Caut {
                                        continue;
                                    }
                                    total_visible += 1;
                                    if shown >= 4 {
                                        continue;
                                    }
                                    shown += 1;
                                    // Active alert text ALWAYS renders at full crisp luminance (>= 6.3:1 vs BG_VOID);
                                    // unacknowledged flash pulses a crisp left-edge bar, NEVER dims text below WCAG 4.5:1.
                                    let col = e.level.color();
                                    let row_resp = ui.horizontal(|ui| {
                                        if e.is_flashing(now_s) && text_bright {
                                            let (bar_r, _) = ui.allocate_exact_size(Vec2::new(3.0, 13.0), Sense::hover());
                                            ui.painter().rect_filled(bar_r, CornerRadius::ZERO, col);
                                        }
                                        let lbl_resp = ui.add(
                                            egui::Label::new(
                                                egui::RichText::new(format!("[{}] {} : {}", e.level.code(), e.subsystem, e.title))
                                                    .font(FontId::monospace(9.5))
                                                    .strong()
                                                    .color(col),
                                            )
                                            .sense(Sense::click()),
                                        );
                                        if lbl_resp.hovered() {
                                            ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
                                        }
                                        if lbl_resp.clicked() {
                                            jump_req = Some(alert_focus_target(e.id, e.action_subsys));
                                        }
                                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                            if sharp_button(ui, "SUPP", false, DIM_NEUTRAL, 38.0, 14.0).clicked() {
                                                suppress_id = Some(e.id);
                                            }
                                        });
                                    });
                                    let _ = row_resp;
                                    // ECAM / eProc action line: SUBSYSTEM .. ACTION
                                    let act_col = if e.confirmed { NOM_GREEN } else { ACT_CYAN };
                                    let act_tag = if e.confirmed { "CONF" } else { e.action_verb };
                                    ui.label(
                                        egui::RichText::new(format!("   {} .. {}", e.action_subsys, act_tag))
                                            .font(FontId::monospace(9.0))
                                            .color(act_col),
                                    );
                                }
                                if total_visible > 4 {
                                    let rem = total_visible - 4;
                                    ui.label(
                                        egui::RichText::new(format!("   +{rem} MORE"))
                                            .font(FontId::monospace(9.0))
                                            .color(CAUT_AMBER),
                                    );
                                }
                                if let Some((dom, nid)) = jump_req {
                                    hmi.cross_probe.focus_request = Some((dom, nid.to_owned()));
                                }
                                if let Some(id) = suppress_id {
                                    hmi.alerts.toggle_suppress(id);
                                }
                                if total_visible == 0 {
                                    let empty_msg = if hmi.cw_emer_canc {
                                        "NO WARN (CAUT CANC - PRESS RCL)"
                                    } else {
                                        "NO ACTIVE ALERTS"
                                    };
                                    ui.label(
                                        egui::RichText::new(empty_msg)
                                            .font(FontId::monospace(9.0))
                                            .color(if hmi.cw_emer_canc { CAUT_AMBER } else { DIM_NEUTRAL }),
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
    hmi.cw_drawer_bottom_y = area_resp.response.rect.bottom();
}

/// Load/cache the craft schematic and render one interactive domain viewport,
/// applying any reload or guarded-control command back to `flight.sim`.
#[allow(clippy::too_many_arguments)]
pub fn draw_domain_canvas(
    ui: &mut Ui,
    flight: &mut LiveFlightSession,
    hmi: &mut HmiHudState,
    domain: SchematicDomain,
    height: f32,
    now_s: f64,
    is_replay: bool,
    show_layer_chips: bool,
) {
    let mut reload_req = false;
    let mut pending_ctrl = None;
    let throttle = flight.effective_throttle();
    if let (Some(pkg), Some(sys)) = (flight.craft_package.as_ref(), flight.sim.vehicle_systems()) {
        hmi.schematics_cache.ensure_loaded(pkg, sys);
        if let (Some(sch), Some(bindings)) = (
            hmi.schematics_cache.schematics.as_ref(),
            hmi.schematics_cache.bindings(domain),
        ) {
            let vp = match domain {
                SchematicDomain::Prop => &mut hmi.prop_vp,
                SchematicDomain::Elec => &mut hmi.elec_vp,
                SchematicDomain::Bus => &mut hmi.bus_vp,
                SchematicDomain::Comm => &mut hmi.comm_vp,
            };
            let res = draw_schematic_canvas(
                ui,
                domain,
                sch,
                bindings,
                sys,
                vp,
                &mut hmi.cross_probe,
                height,
                throttle,
                now_s,
                is_replay,
                show_layer_chips,
            );
            reload_req = res.reload_requested;
            pending_ctrl = res.pending_control;
        } else if let Some(err) = hmi.schematics_cache.last_error.as_deref() {
            ui.label(
                egui::RichText::new(format!("SCHEMATIC ERR: {err}"))
                    .font(FontId::monospace(8.5))
                    .color(XX_AMBER),
            );
        }
    } else {
        draw_tabular_row(ui, "SCHEMATIC", None, "", "", "NO DATA", XX_AMBER);
    }

    if reload_req {
        if let (Some(pkg), Some(sys)) = (flight.craft_package.as_ref(), flight.sim.vehicle_systems()) {
            hmi.schematics_cache.reload(pkg, sys);
        }
    }
    if pending_ctrl.is_some() {
        if let Some(sys_mut) = flight.sim.vehicle_systems_mut() {
            let res = crate::schematics::SchematicCanvasResult {
                reload_requested: false,
                pending_control: pending_ctrl,
            };
            apply_schematic_control(&res, sys_mut);
        }
    }
}

/// Parametric ISA-5.1 / ISO 14617 P&ID + collapsible TELEM & TRENDS inside `prop_cryo`.
pub fn draw_prop_synoptic_pid(
    ui: &mut Ui,
    flight: &mut LiveFlightSession,
    hmi: &mut HmiHudState,
    now_s: f64,
    is_replay: bool,
) {
    let w = ui.available_width().max(220.0);
    let pid_summary = if let Some(sys) = flight.sim.vehicle_systems() {
        format!(
            "LOX {:.0}% · {:.2}b · {:.0}K",
            sys.propulsion.lox.fill_fraction() * 100.0,
            sys.propulsion.lox.pressure_bar,
            sys.thermal.temp_k(ThermalNodeId::Vr900Chamber),
        )
    } else {
        "NO DATA".to_owned()
    };
    if draw_collapsible_section_header(ui, "P&ID", &pid_summary, &mut hmi.prop_sec.pid, ACT_CYAN) {
        let canvas_h = if hmi.prop_vp.expanded { 300.0 } else { 200.0 };
        let show_layers = hmi.prop_vp.expanded;
        draw_domain_canvas(ui, flight, hmi, SchematicDomain::Prop, canvas_h, now_s, is_replay, show_layers);
    }

    let Some(sys) = flight.sim.vehicle_systems() else {
        draw_tabular_row(ui, "PROP SYS", None, "", "", "NO DATA", XX_AMBER);
        return;
    };

    let p = &sys.propulsion;
    let s4 = &sys.stage4_telem;
    let throat_t_val = sys.thermal.temp_k(ThermalNodeId::Vr900Chamber);
    let throat_t = if throat_t_val.is_finite() && throat_t_val > 1.0 { Some(throat_t_val) } else { None };

    ui.add_space(2.0);
    let telem_sum = format!("ULL {:.2}b · HE {:.0}b", p.lox.pressure_bar, s4.copv_pressure_bar);
    if draw_collapsible_section_header(ui, "TELEM", &telem_sum, &mut hmi.prop_sec.telem, ACT_CYAN) {
        // ISA-101 Operating-Range Bars + Stage 4j COPV / Negative-JT / Chilldown / VR900 registers (all in K)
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
    }

    ui.add_space(2.0);
    if draw_collapsible_section_header(ui, "TRENDS", "30s", &mut hmi.prop_sec.trends, ACT_CYAN) {
        draw_sparkline(
            ui,
            "LOX ULL P (30s)",
            "bar",
            &hmi.trends.ullage_p_bar,
            ACT_CYAN,
            Some(1.8),
            Some(1.2),
            w,
            36.0,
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
            36.0,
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
            36.0,
        );
    }
}

/// Parametric IEEE 315 vertical SLD + collapsible TELEM / GUARDS / TRENDS inside `eps_power`.
pub fn draw_elec_synoptic_sld(
    ui: &mut Ui,
    flight: &mut LiveFlightSession,
    hmi: &mut HmiHudState,
    now_s: f64,
    is_replay: bool,
) {
    let w = ui.available_width().max(220.0);
    let sld_summary = if let Some(sys) = flight.sim.vehicle_systems() {
        let trip_n = sys.hardware.power.sspc_tripped.iter().filter(|&&t| t).count();
        if trip_n > 0 {
            format!("{:.1}V · {:.0}% · TRIP {}", sys.eps.battery.bus_voltage_v, sys.eps.battery.soc * 100.0, trip_n)
        } else {
            format!("{:.1}V · {:.0}%", sys.eps.battery.bus_voltage_v, sys.eps.battery.soc * 100.0)
        }
    } else {
        "NO DATA".to_owned()
    };
    if draw_collapsible_section_header(ui, "SLD", &sld_summary, &mut hmi.eps_sec.sld, ACT_CYAN) {
        let canvas_h = if hmi.elec_vp.expanded { 296.0 } else { 206.0 };
        let show_layers = hmi.elec_vp.expanded;
        draw_domain_canvas(ui, flight, hmi, SchematicDomain::Elec, canvas_h, now_s, is_replay, show_layers);
    }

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

    ui.add_space(2.0);
    let telem_sum = format!("{bus_v:.2}V · {soc_pct:.0}% · {min_cell_k:.0}K");
    if draw_collapsible_section_header(ui, "TELEM", &telem_sum, &mut hmi.eps_sec.telem, ACT_CYAN) {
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
    }

    // Collapsible [v] GUARDS (BMS cold-soak inhibit override + SEL rail power-cycle)
    ui.add_space(2.0);
    let guard_sum = if sel_cnt > 0 { "2 ARMED/LOCK" } else if cold_inhib { "COLD INHIB" } else { "NOM" };
    if draw_collapsible_section_header(ui, "GUARDS", guard_sum, &mut hmi.eps_sec.guards, CAUT_AMBER) {
        ui.add_space(2.0);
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
    }

    ui.add_space(2.0);
    if draw_collapsible_section_header(ui, "TRENDS", "30s", &mut hmi.eps_sec.trends, ACT_CYAN) {
        draw_sparkline(ui, "BUS V (30s)", "VDC", &hmi.trends.bus_v, NOM_GREEN, Some(25.5), Some(22.5), w, 36.0);
        ui.add_space(2.0);
        draw_sparkline(ui, "BMS SOC (30s)", "%", &hmi.trends.soc_pct, ACT_CYAN, Some(30.0), Some(15.0), w, 36.0);
    }
}

/// Parametric RF link-block diagram + collapsible LINK & TRENDS inside `comms_sys`.
pub fn draw_comms_synoptic(
    ui: &mut Ui,
    flight: &mut LiveFlightSession,
    hmi: &mut HmiHudState,
    now_s: f64,
    is_replay: bool,
) {
    let w = ui.available_width().max(210.0);
    let rf_summary = if let Some(sys) = flight.sim.vehicle_systems() {
        let dsn = &sys.comms.dsn;
        let sta = if dsn.active_station_id.is_empty() { "DSN" } else { dsn.active_station_id.as_str() };
        format!("{sta} · {:.1} dB", dsn.link_margin_db)
    } else {
        "NO DATA".to_owned()
    };
    if draw_collapsible_section_header(ui, "RF", &rf_summary, &mut hmi.comm_sec.rf, ACT_CYAN) {
        let canvas_h = if hmi.comm_vp.expanded { 208.0 } else { 148.0 };
        let show_layers = hmi.comm_vp.expanded;
        draw_domain_canvas(ui, flight, hmi, SchematicDomain::Comm, canvas_h, now_s, is_replay, show_layers);
    }

    let Some(sys) = flight.sim.vehicle_systems() else {
        draw_tabular_row(ui, "RF SYS", None, "", "", "NO DATA", XX_AMBER);
        return;
    };
    let dsn = &sys.comms.dsn;
    let s4 = &sys.stage4_telem;
    let link_live = !sys.comms.earth_occulted && dsn.link_margin_db > -20.0;

    ui.add_space(2.0);
    let link_sum = if link_live {
        format!("MARG {:.1}dB · LOCK", dsn.link_margin_db)
    } else {
        "LOS".to_owned()
    };
    if draw_collapsible_section_header(ui, "LINK", &link_sum, &mut hmi.comm_sec.link, ACT_CYAN) {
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
        // Direction legend directly beneath FEC MARG bar: CLIFF (0 dB left) -> +MARG (safe right)
        {
            let (dir_r, _) = ui.allocate_exact_size(Vec2::new(w, 11.0), Sense::hover());
            let dp = ui.painter();
            let bar_l = dir_r.left() + 74.0;
            let bar_r = dir_r.right() - 62.0;
            if bar_r > bar_l + 24.0 {
                let cliff_x = bar_l + (bar_r - bar_l) * (5.0 / 25.0);
                let safe_r = Rect::from_min_max(Pos2::new(cliff_x, dir_r.top() + 1.0), Pos2::new(bar_r, dir_r.bottom() - 1.0));
                dp.rect_filled(safe_r, CornerRadius::ZERO, NOM_GREEN.gamma_multiply(0.16));
                dp.text(Pos2::new(bar_l, dir_r.center().y), Align2::LEFT_CENTER, "CLIFF 0dB", FontId::monospace(7.2), WARN_RED);
                dp.text(Pos2::new(bar_r, dir_r.center().y), Align2::RIGHT_CENTER, "+MARG ->", FontId::monospace(7.2), NOM_GREEN);
            }
        }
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
    }

    ui.add_space(2.0);
    if draw_collapsible_section_header(ui, "TRENDS", "DSN SNR 30s", &mut hmi.comm_sec.trends, ACT_CYAN) {
        draw_sparkline(ui, "DSN SNR (30s)", "dB", &hmi.trends.snr_db, ACT_CYAN, Some(7.5), Some(4.5), w, 36.0);
    }
}
