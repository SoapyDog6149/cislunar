//! Phase 11 Stage 3 — Compact KSP `zTheme` Avionics & Bus Schematic Window + Pin-Level Fault Inspector.
//!
//! Auto-lays out any craft's compiled `HardwareGraphState` (`buses`, `electronics`, `actuators`,
//! `valves`, `rf_pyro`, `transducers`) into an interactive zoom/pan node-edge schematic with:
//! - Color-coded live power rails (28 V / 12 V / 5 V / 3.3 V) and `PGOOD` indicators
//! - Animated bus traffic bars (CAN-A/B, 1553B, SpaceWire/TSN, I2C, SPI, RS-422)
//! - Valve pintle-vs-microswitch mismatch highlights & driver PWM / temperature indicators
//! - Click-to-inspect any element in the Pin-Level Component Inspector + Fault Injection Drawer.

use egui::{
    Align2, Color32, CornerRadius, FontId, Frame, Margin, Pos2, Rect, Sense, Stroke, StrokeKind,
    Ui, Vec2,
};
use sim::schematics::SchematicDomain;
use sim::systems::hardware::{
    BusProtocol, HardwareTargetKind, PinFaultCommand, PinFaultKind, PyroContinuity,
};

use crate::flight::LiveFlightSession;
use crate::hmi_panels::{draw_domain_canvas, HmiHudState};
use crate::theme::{
    BG_CONTROL, BG_CONTROL_HOVER, BG_PANEL, BG_VOID, BORDER_HAIRLINE, BORDER_STRONG,
    HAZARD_YELLOW,
};

const TEXT_HI: Color32 = crate::theme::LABEL_WHITE;
const TEXT_MID: Color32 = crate::theme::TEXT_SECONDARY;
const TEXT_DIM: Color32 = crate::theme::DIM_NEUTRAL;
const ACCENT_ICE: Color32 = crate::theme::ACT_CYAN;
const ACCENT_OK: Color32 = crate::theme::NOM_GREEN;
const ACCENT_WARN: Color32 = crate::theme::CAUT_AMBER;
const ACCENT_ERR: Color32 = crate::theme::WARN_RED;
const ACCENT_INHIB: Color32 = crate::theme::INHIB_MAGENTA;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SelectedHardwareNode {
    pub kind: HardwareTargetKind,
    pub index: usize,
    pub id: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BusSections {
    pub bus: bool,
    pub status: bool,
    pub fault_inj: bool,
    pub fdir: bool,
}

impl Default for BusSections {
    fn default() -> Self {
        Self {
            bus: true,
            status: true,
            fault_inj: false,
            fdir: true,
        }
    }
}

impl BusSections {
    pub fn is_compact(&self) -> bool {
        !self.bus && !self.fault_inj && !self.fdir
    }
    pub fn set_compact(&mut self, compact: bool) {
        if compact {
            self.bus = false;
            self.status = true;
            self.fault_inj = false;
            self.fdir = false;
        } else {
            *self = Self::default();
        }
    }
}

#[derive(Clone, Debug)]
pub struct AvionicsSchematicState {
    pub zoom: f32,
    pub pan: Vec2,
    pub selected: Option<SelectedHardwareNode>,
    pub fault_drawer_open: bool,
    pub fdir_drawer_open: bool,
    pub show_raw_telm: bool,
    pub sections: BusSections,
    pub inspector_pos: Option<Pos2>,
}

impl Default for AvionicsSchematicState {
    fn default() -> Self {
        Self {
            zoom: 0.86,
            pan: Vec2::ZERO,
            selected: None,
            fault_drawer_open: true,
            fdir_drawer_open: true,
            show_raw_telm: false,
            sections: BusSections::default(),
            inspector_pos: None,
        }
    }
}

fn z_body(_opacity: f32) -> Color32 {
    BG_VOID
}

fn z_header(_opacity: f32) -> Color32 {
    crate::theme::BG_HEADER
}

fn z_border() -> Color32 {
    BORDER_HAIRLINE
}

fn rail_voltage_color(v_nom: f64) -> Color32 {
    if v_nom >= 20.0 {
        Color32::from_rgb(132, 162, 194) // 28 V main bus (muted steel-blue; amber reserved for abnormal)
    } else if v_nom >= 9.0 {
        Color32::from_rgb(112, 194, 238) // 12 V rail (ice cyan)
    } else if v_nom >= 4.2 {
        Color32::from_rgb(118, 212, 146) // 5 V rail (emerald)
    } else {
        Color32::from_rgb(0xA8, 0xB5, 0xC4) // 3.3 V / logic rail (neutral slate)
    }
}

fn bus_proto_tag(p: BusProtocol) -> (&'static str, Color32) {
    match p {
        BusProtocol::Can => ("CAN", Color32::from_rgb(108, 178, 214)),
        BusProtocol::CanFd => ("CAN-FD", Color32::from_rgb(92, 194, 216)),
        BusProtocol::MilStd1553B => ("1553B", Color32::from_rgb(136, 164, 190)),
        BusProtocol::SpaceWire => ("SpW", crate::theme::LABEL_WHITE),
        BusProtocol::EthernetTsn => ("TSN", crate::theme::ACT_CYAN),
        BusProtocol::Spi => ("SPI", Color32::from_rgb(106, 184, 142)),
        BusProtocol::I2c => ("I2C", Color32::from_rgb(112, 146, 182)),
        BusProtocol::Rs422 => ("RS-422", Color32::from_rgb(122, 142, 163)),
    }
}

fn mini_btn(ui: &mut Ui, label: &str, active: bool, w: f32, h: f32, _opacity: f32) -> egui::Response {
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, h), Sense::click());
    let bg = if resp.is_pointer_button_down_on() {
        BG_PANEL
    } else if active {
        ACCENT_ICE.gamma_multiply(0.22)
    } else if resp.hovered() {
        BG_CONTROL_HOVER
    } else {
        BG_CONTROL
    };
    let border = if active {
        ACCENT_ICE
    } else if resp.hovered() {
        BORDER_STRONG
    } else {
        z_border()
    };
    ui.painter().rect(
        rect,
        CornerRadius::same(1),
        bg,
        Stroke::new(1.0, border),
        StrokeKind::Inside,
    );
    ui.painter().text(
        rect.center(),
        Align2::CENTER_CENTER,
        label,
        FontId::monospace(9.0),
        if active || resp.hovered() { TEXT_HI } else { TEXT_MID },
    );
    resp
}

fn fault_btn(ui: &mut Ui, label: &str, danger: bool, w: f32, _opacity: f32) -> egui::Response {
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, 18.0), Sense::click());
    let border = if danger { ACCENT_ERR } else { ACCENT_OK };
    let bg = if resp.hovered() {
        border.gamma_multiply(0.28)
    } else {
        border.gamma_multiply(0.16)
    };
    ui.painter().rect(
        rect,
        CornerRadius::same(1),
        bg,
        Stroke::new(1.0, border),
        StrokeKind::Inside,
    );
    ui.painter().text(
        rect.center(),
        Align2::CENTER_CENTER,
        label,
        FontId::monospace(9.0),
        TEXT_HI,
    );
    resp
}

fn kv_row(ui: &mut Ui, k: &str, v: &str, col: Color32) {
    ui.horizontal(|ui| {
        ui.set_height(14.5);
        ui.label(egui::RichText::new(k).monospace().size(10.0).color(TEXT_DIM));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(egui::RichText::new(v).monospace().size(10.5).color(col));
        });
    });
}

fn short_id(s: &str, max_chars: usize) -> String {
    let mapped = match s {
        "i2c_housekeeping" => "i2c_hk",
        "tv_vr900_throttle" => "tv_vr900_thr",
        "pyro_leg_deploy" => "pyro_leg_dep",
        "pyro_he_iso_a" => "pyro_he_a",
        "pyro_he_iso_b" => "pyro_he_b",
        "bd_lox_overpress" => "bd_lox_ovp",
        "bd_lch4_overpress" => "bd_lch4_ovp",
        _ => s,
    };
    if mapped.chars().count() <= max_chars {
        mapped.to_owned()
    } else {
        mapped.chars().take(max_chars).collect()
    }
}

/// Draw the compact quiet-dark Avionics & Bus Schematic floating window (`TOOLS v`).
#[allow(clippy::too_many_arguments)]
pub fn draw_avionics_schematic_window(
    ctx: &egui::Context,
    screen: Rect,
    flight: &mut LiveFlightSession,
    open: &mut bool,
    collapsed: &mut bool,
    default_pos: Pos2,
    state: &mut AvionicsSchematicState,
    hmi: &mut HmiHudState,
    now_s: f64,
    is_replay: bool,
    opacity: f32,
) -> Option<Rect> {
    if !*open {
        return None;
    }
    let win_w = 768.0_f32.min(screen.width() - 24.0);
    let max_bottom = crate::screens::hud::window_max_bottom_y(screen, default_pos.x, win_w, true);
    let constrain_top = if hmi.cw_drawer_open {
        default_pos.y.min(max_bottom - 120.0).max(screen.top() + 112.0)
    } else {
        screen.top() + 112.0
    };
    let eff_top = default_pos.y.max(constrain_top);
    let max_body_h = (max_bottom - eff_top - 22.0).max(96.0);

    let area_resp = egui::Area::new(egui::Id::new("zwin_avionics_schematic"))
        .default_pos(Pos2::new(default_pos.x, eff_top))
        .constrain_to(Rect::from_min_max(
            Pos2::new(screen.left() + 4.0, constrain_top),
            Pos2::new(screen.right() - 4.0, max_bottom),
        ))
        .movable(true)
        .interactable(true)
        .show(ctx, |ui| {
            Frame::new()
                .fill(z_body(opacity))
                .stroke(Stroke::new(1.0, z_border()))
                .corner_radius(CornerRadius::same(2))
                .inner_margin(Margin::same(0))
                .show(ui, |ui| {
                    ui.set_width(win_w);
                    // Header (18 px)
                    let (hdr_rect, _) = ui.allocate_exact_size(Vec2::new(win_w, 18.0), Sense::hover());
                    ui.painter().rect_filled(hdr_rect, CornerRadius::ZERO, z_header(opacity));
                    ui.painter().line_segment(
                        [hdr_rect.left_bottom(), hdr_rect.right_bottom()],
                        Stroke::new(1.0, z_border()),
                    );
                    let craft_lbl = flight
                        .craft_package
                        .as_ref()
                        .map(|p| p.manifest.id.as_str())
                        .unwrap_or("craft");
                    ui.painter().text(
                        Pos2::new(hdr_rect.left() + 6.0, hdr_rect.center().y),
                        Align2::LEFT_CENTER,
                        format!("Avionics & Bus Schematic  [{craft_lbl}]"),
                        FontId::proportional(11.0),
                        TEXT_HI,
                    );
                    // Compact [C] + Collapse [-] + Close [x] buttons
                    let cmp_r = Rect::from_min_size(Pos2::new(hdr_rect.right() - 50.0, hdr_rect.top() + 2.0), Vec2::new(14.0, 14.0));
                    let col_r = Rect::from_min_size(Pos2::new(hdr_rect.right() - 34.0, hdr_rect.top() + 2.0), Vec2::new(14.0, 14.0));
                    let cls_r = Rect::from_min_size(Pos2::new(hdr_rect.right() - 17.0, hdr_rect.top() + 2.0), Vec2::new(14.0, 14.0));
                    let cmp_resp = ui.interact(cmp_r, ui.id().with("cmp"), Sense::click());
                    let col_resp = ui.interact(col_r, ui.id().with("col"), Sense::click());
                    let cls_resp = ui.interact(cls_r, ui.id().with("cls"), Sense::click());
                    let is_cmp = state.sections.is_compact();
                    ui.painter().rect(
                        cmp_r,
                        CornerRadius::same(1),
                        if is_cmp { ACCENT_ICE.gamma_multiply(0.25) } else { BG_CONTROL },
                        Stroke::new(1.0, if is_cmp { ACCENT_ICE } else { z_border() }),
                        StrokeKind::Inside,
                    );
                    ui.painter().text(cmp_r.center(), Align2::CENTER_CENTER, "C", FontId::monospace(9.0), if is_cmp { TEXT_HI } else { TEXT_MID });
                    ui.painter().text(col_r.center(), Align2::CENTER_CENTER, if *collapsed { "+" } else { "-" }, FontId::monospace(10.0), TEXT_MID);
                    ui.painter().text(cls_r.center(), Align2::CENTER_CENTER, "x", FontId::monospace(10.0), TEXT_MID);
                    if cmp_resp.clicked() {
                        state.sections.set_compact(!is_cmp);
                        state.fdir_drawer_open = state.sections.fdir;
                    }
                    if col_resp.clicked() {
                        *collapsed = !*collapsed;
                    }
                    if cls_resp.clicked() {
                        *open = false;
                    }

                    if *collapsed {
                        return;
                    }

                    let Some(hw) = flight.sim.vehicle_systems().map(|s| s.hardware.clone()) else {
                        ui.add_space(6.0);
                        ui.label(egui::RichText::new("  Hardware graph disabled in this mode.").monospace().size(10.0).color(TEXT_DIM));
                        ui.add_space(6.0);
                        return;
                    };
                    if !hw.enabled {
                        ui.add_space(6.0);
                        ui.label(egui::RichText::new("  Hardware graph not compiled for this craft.").monospace().size(10.0).color(TEXT_DIM));
                        ui.add_space(6.0);
                        return;
                    }

                    // Internal vertical scroll clamp guarantees window NEVER overlaps navball or clips past screen bottom
                    egui::ScrollArea::vertical()
                        .id_salt("av_bus_body_scroll")
                        .max_height(max_body_h)
                        .auto_shrink([false, true])
                        .show(ui, |ui| {
                            ui.set_width(win_w);
                            // Compact top health strip
                            Frame::new().inner_margin(Margin::symmetric(6, 2)).show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    ui.spacing_mut().item_spacing.x = 6.0;
                                    let pg_ok = hw.power.rail_pgood.iter().filter(|&&x| x).count();
                                    let bus_ok = hw.buses.bus_healthy.iter().filter(|&&x| x).count();
                                    let rail_faults = hw.power.rail_ids.len().saturating_sub(pg_ok);
                                    let sspc_faults = hw.power.sspc_tripped.iter().filter(|&&t| t).count();
                                    let bus_faults = hw.buses.ids.len().saturating_sub(bus_ok);
                                    let anom = (hw.anomaly_queue.len as usize).max(rail_faults + sspc_faults + bus_faults);
                                    ui.label(
                                        egui::RichText::new(format!(
                                            "RAILS PGOOD {pg_ok}/{}  |  BUSES OK {bus_ok}/{}  |  ANOM {anom}  |  CPU {:.1} us",
                                            hw.power.rail_ids.len(),
                                            hw.buses.ids.len(),
                                            hw.last_step_us_total
                                        ))
                                        .monospace()
                                        .size(9.0)
                                        .color(if anom > 0 || pg_ok < hw.power.rail_ids.len() || bus_ok < hw.buses.ids.len() {
                                            ACCENT_WARN
                                        } else {
                                            ACCENT_OK
                                        }),
                                    );
                                });
                            });

                            // Collapsible [v] BUS Manhattan diagram
                            Frame::new().inner_margin(Margin::symmetric(4, 0)).show(ui, |ui| {
                                let bus_summary = format!("LAYER {} · TRUNKS {}", hmi.bus_vp.active_layer, hw.buses.ids.len());
                                if crate::synoptics::draw_collapsible_section_header(
                                    ui,
                                    "BUS",
                                    &bus_summary,
                                    &mut state.sections.bus,
                                    ACCENT_ICE,
                                ) {
                                    // Fit canvas cleanly inside available vertical headroom above navball
                                    let base_h = if hmi.bus_vp.active_layer != "ALL" {
                                        158.0_f32
                                    } else if state.sections.fdir || state.sections.fault_inj {
                                        178.0_f32
                                    } else {
                                        212.0_f32
                                    };
                                    let canvas_h = base_h.min((max_body_h - 104.0).max(132.0));
                                    draw_domain_canvas(
                                        ui,
                                        flight,
                                        hmi,
                                        SchematicDomain::Bus,
                                        canvas_h,
                                        now_s,
                                        is_replay,
                                        true,
                                    );
                                }
                            });

                            // Sync bidirectional cross-probe hardware selection into Component Inspector
                            if let Some((kind, index, ref id)) = hmi.cross_probe.selected_hw {
                                if state.selected.as_ref().is_none_or(|s| s.kind != kind || s.index != index || s.id != *id) {
                                    state.selected = Some(SelectedHardwareNode {
                                        kind,
                                        index,
                                        id: id.clone(),
                                    });
                                }
                            }

                            // Collapsible STATUS / FAULT INJ / FDIR / RAW TELM sections
                            draw_power_radiation_fdir_strip(ui, flight, state, &hw, opacity, win_w);

                            // Compact bottom trunk key (only when BUS diagram is open)
                            if state.sections.bus {
                                Frame::new().inner_margin(Margin::symmetric(6, 2)).show(ui, |ui| {
                                    ui.label(
                                        egui::RichText::new("TRUNKS: 28V[STL] 12V[CYN] 5V[GRN] 3.3V[NEU]  |  CLICK NODE CROSS-PROBE")
                                            .monospace()
                                            .size(8.4)
                                            .color(TEXT_DIM),
                                    );
                                });
                            }
                        });
                });
        });

    Some(area_resp.response.rect)
}

/// Draw the Pin-Level Hardware Component Inspector & Fault Injection Drawer for the selected schematic node.
#[allow(clippy::too_many_arguments)]
pub fn draw_hardware_pin_inspector(
    ctx: &egui::Context,
    screen: Rect,
    flight: &mut LiveFlightSession,
    state: &mut AvionicsSchematicState,
    opacity: f32,
) {
    let Some(sel) = state.selected.clone() else {
        return;
    };
    let Some(hw) = flight.sim.vehicle_systems().map(|s| s.hardware.clone()) else {
        return;
    };
    if !hw.enabled {
        return;
    }

    let card_w = 276.0_f32;
    let default_pos = state.inspector_pos.unwrap_or_else(|| {
        Pos2::new((screen.right() - card_w - 14.0).max(12.0), (screen.top() + 106.0).min(screen.bottom() - 360.0))
    });

    let mut close_clicked = false;
    let mut pending_fault: Option<PinFaultCommand> = None;

    let resp = egui::Area::new(egui::Id::new("zwin_hw_pin_inspector"))
        .default_pos(default_pos)
        .constrain_to(screen.shrink(4.0))
        .movable(true)
        .interactable(true)
        .show(ctx, |ui| {
            Frame::new()
                .fill(z_body(opacity))
                .stroke(Stroke::new(1.0, z_border()))
                .corner_radius(CornerRadius::same(2))
                .inner_margin(Margin::same(0))
                .show(ui, |ui| {
                    ui.set_width(card_w);
                    // Header (18 px)
                    let (hdr, _) = ui.allocate_exact_size(Vec2::new(card_w, 18.0), Sense::hover());
                    ui.painter().rect_filled(hdr, CornerRadius::ZERO, z_header(opacity));
                    ui.painter().line_segment([hdr.left_bottom(), hdr.right_bottom()], Stroke::new(1.0, z_border()));
                    ui.painter().text(
                        Pos2::new(hdr.left() + 6.0, hdr.center().y),
                        Align2::LEFT_CENTER,
                        format!("Component Inspector  |  {}", short_id(&sel.id, 18)),
                        FontId::proportional(11.0),
                        TEXT_HI,
                    );
                    let cls_r = Rect::from_min_size(Pos2::new(hdr.right() - 17.0, hdr.top() + 2.0), Vec2::new(14.0, 14.0));
                    let cls_resp = ui.interact(cls_r, ui.id().with("hw_cls"), Sense::click());
                    ui.painter().text(cls_r.center(), Align2::CENTER_CENTER, "x", FontId::monospace(10.0), TEXT_MID);
                    if cls_resp.clicked() {
                        close_clicked = true;
                    }

                    Frame::new().inner_margin(Margin::symmetric(7, 5)).show(ui, |ui| {
                        ui.spacing_mut().item_spacing.y = 2.0;
                        kv_row(ui, "Node ID", &sel.id, ACCENT_ICE);
                        kv_row(ui, "Kind", &format!("{:?}", sel.kind), TEXT_HI);
                        ui.separator();

                        // Live node-specific telemetry
                        match sel.kind {
                            HardwareTargetKind::PowerRail if sel.index < hw.power.rail_ids.len() => {
                                let i = sel.index;
                                kv_row(ui, "V_in / V_out", &format!("{:.2} V / {:.2} V", hw.power.rail_v_in[i], hw.power.rail_v_out[i]), rail_voltage_color(hw.power.rail_v_out_nom[i]));
                                kv_row(ui, "Load / Eff", &format!("{:.2} A  {:.1}%", hw.power.rail_i_out_a[i], hw.power.rail_eff_live[i] * 100.0), TEXT_HI);
                                kv_row(ui, "PGOOD / Rst", &format!("{} ({} rst)", if hw.power.rail_pgood[i] { "OK" } else { "LOW" }, hw.power.rail_pgood_reset_count[i]), if hw.power.rail_pgood[i] { ACCENT_OK } else { ACCENT_ERR });
                                kv_row(ui, "Temp / Trip", &format!("{:.1} K  {}", hw.power.rail_temp_k[i], if hw.power.rail_thermal_tripped[i] { "TRIPPED" } else { "NOM" }), if hw.power.rail_thermal_tripped[i] { ACCENT_ERR } else { TEXT_MID });
                            }
                            HardwareTargetKind::Sspc if sel.index < hw.power.sspc_ids.len() => {
                                let i = sel.index;
                                kv_row(ui, "State", if hw.power.sspc_tripped[i] { "TRIPPED" } else if hw.power.sspc_closed[i] { "CLOSED" } else { "OPEN" }, if hw.power.sspc_tripped[i] { ACCENT_ERR } else { ACCENT_OK });
                                kv_row(ui, "Current / I2t", &format!("{:.2} A  {:.2} A2s", hw.power.sspc_current_a[i], hw.power.sspc_i2t_accum[i]), TEXT_HI);
                            }
                            HardwareTargetKind::Bus if sel.index < hw.buses.ids.len() => {
                                let i = sel.index;
                                let (ptag, pcol) = bus_proto_tag(hw.buses.protocol[i]);
                                kv_row(ui, "Protocol", ptag, pcol);
                                kv_row(ui, "Util / Rate", &format!("{:.1}%  {:.0} kbps", hw.buses.util_pct[i], hw.buses.bitrate_bps[i] as f64 / 1000.0), TEXT_HI);
                                kv_row(ui, "Frames tx/rx", &format!("{} / {}", hw.buses.frames_tx[i], hw.buses.frames_rx[i]), ACCENT_ICE);
                                kv_row(ui, "Errors / TEC", &format!("{} err  TEC {} / REC {}", hw.buses.error_frames[i], hw.buses.tec[i], hw.buses.rec[i]), if hw.buses.error_frames[i] > 0 { ACCENT_WARN } else { TEXT_MID });
                                kv_row(ui, "120R / SDA", &format!("{}  {}", if hw.buses.terminated_120_ohm[i] { "120R OK" } else { "MISSING" }, if hw.buses.i2c_sda_stuck[i] { "SDA STUCK" } else { "SDA OK" }), if !hw.buses.terminated_120_ohm[i] || hw.buses.i2c_sda_stuck[i] { ACCENT_ERR } else { ACCENT_OK });
                                if hw.buses.protocol[i] == BusProtocol::MilStd1553B {
                                    kv_row(ui, "1553B BC/RT", &format!("{} BC  {} RT  {} BM", hw.buses.mil1553_bc_words[i], hw.buses.mil1553_rt_words[i], hw.buses.mil1553_bm_words[i]), ACCENT_WARN);
                                }
                            }
                            HardwareTargetKind::Actuator if sel.index < hw.actuators.ids.len() => {
                                let i = sel.index;
                                kv_row(ui, "PWM / Current", &format!("{:.1}%  {:.2} A", hw.actuators.pwm_duty[i] * 100.0, hw.actuators.current_a[i]), TEXT_HI);
                                kv_row(ui, "T_drv / Q_drv", &format!("{:.1} K  {:.2} W", hw.actuators.driver_temp_k[i], hw.actuators.driver_heat_w[i]), ACCENT_WARN);
                                kv_row(ui, "Pos / Enc", &format!("{:+.2} deg / {:+.2} deg", hw.actuators.pos_rad[i].to_degrees(), hw.actuators.encoder_pos_rad[i].to_degrees()), ACCENT_ICE);
                                kv_row(ui, "I2t Foldback", &format!("{:.0}%  flags 0x{:02X}", hw.actuators.i2t_foldback_scale[i] * 100.0, hw.actuators.fault_flags[i]), if hw.actuators.fault_flags[i] != 0 { ACCENT_ERR } else { ACCENT_OK });
                            }
                            HardwareTargetKind::Valve if sel.index < hw.valves.valve_ids.len() => {
                                let i = sel.index;
                                kv_row(ui, "Pintle Pos", &format!("{:.1}% (cmd {:.0}%)", hw.valves.valve_pintle_pos[i] * 100.0, hw.valves.valve_cmd_open[i] * 100.0), TEXT_HI);
                                kv_row(ui, "Microswitch", if hw.valves.valve_microswitch_open[i] { "OPEN" } else { "CLOSED" }, if hw.valves.valve_mismatch_active[i] { ACCENT_ERR } else { ACCENT_OK });
                                kv_row(ui, "Mismatch", if hw.valves.valve_mismatch_active[i] { "ACTIVE (LIE)" } else { "NONE" }, if hw.valves.valve_mismatch_active[i] { ACCENT_ERR } else { ACCENT_OK });
                                kv_row(ui, "Coil I / T", &format!("{:.2} A  {:.1} K", hw.valves.valve_coil_current_a[i], hw.valves.valve_coil_temp_k[i]), TEXT_MID);
                            }
                            HardwareTargetKind::BurstDisc if sel.index < hw.valves.bd_ids.len() => {
                                let i = sel.index;
                                kv_row(ui, "State", if hw.valves.bd_ruptured[i] { "RUPTURED (1-SHOT)" } else { "INTACT" }, if hw.valves.bd_ruptured[i] { ACCENT_ERR } else { ACCENT_OK });
                                kv_row(ui, "P / Burst", &format!("{:.1} / {:.1} bar", hw.valves.bd_last_p_bar[i], hw.valves.bd_burst_p_bar[i]), TEXT_HI);
                            }
                            HardwareTargetKind::PyroBank if sel.index < hw.rf_pyro.bank_ids.len() => {
                                let i = sel.index;
                                kv_row(ui, "V_cap / E", &format!("{:.2} V  {:.3} J", hw.rf_pyro.bank_v_cap_v[i], hw.rf_pyro.bank_energy_j[i]), ACCENT_ICE);
                                kv_row(ui, "Status", if hw.rf_pyro.bank_armed[i] { "ARMED" } else { "SAFE" }, ACCENT_WARN);
                            }
                            HardwareTargetKind::PyroInitiator if sel.index < hw.rf_pyro.init_ids.len() => {
                                let i = sel.index;
                                kv_row(ui, "Continuity", &format!("{:?}", hw.rf_pyro.init_continuity[i]), if hw.rf_pyro.init_continuity[i] == PyroContinuity::Healthy { ACCENT_OK } else { ACCENT_ERR });
                                kv_row(ui, "Bridgewire", &format!("{:.2} ohm (nom {:.2})", hw.rf_pyro.init_bw_live_ohm[i], hw.rf_pyro.init_bw_nom_ohm[i]), TEXT_HI);
                            }
                            HardwareTargetKind::Transducer if sel.index < hw.transducers.ids.len() => {
                                let i = sel.index;
                                kv_row(ui, "True / Bus", &format!("{:.3} / {:.3}", hw.transducers.true_val[i], hw.transducers.routed_val[i]), ACCENT_ICE);
                                kv_row(ui, "ADC / dT", &format!("{}  +{:.2} K", hw.transducers.adc_code[i], hw.transducers.self_heat_dt_k[i]), TEXT_HI);
                            }
                            _ => {}
                        }

                        ui.add_space(4.0);
                        ui.separator();
                        let toggle_lbl = if state.fault_drawer_open { "v Pin-Level Fault Injection" } else { "> Pin-Level Fault Injection" };
                        if mini_btn(ui, toggle_lbl, state.fault_drawer_open, card_w - 14.0, 18.0, opacity).clicked() {
                            state.fault_drawer_open = !state.fault_drawer_open;
                        }

                        if state.fault_drawer_open {
                            ui.add_space(3.0);
                            let bw = (card_w - 18.0) * 0.5;
                            let mut row2 = |ui: &mut Ui, a: (&str, PinFaultKind), b: (&str, PinFaultKind)| {
                                ui.horizontal(|ui| {
                                    ui.spacing_mut().item_spacing.x = 4.0;
                                    if fault_btn(ui, a.0, true, bw, opacity).clicked() {
                                        pending_fault = Some(PinFaultCommand::by_index(sel.kind, sel.index, a.1));
                                    }
                                    if fault_btn(ui, b.0, true, bw, opacity).clicked() {
                                        pending_fault = Some(PinFaultCommand::by_index(sel.kind, sel.index, b.1));
                                    }
                                });
                            };
                            row2(ui, ("Short-to-GND", PinFaultKind::ShortToGnd), ("Open Circuit", PinFaultKind::OpenCircuit));
                            row2(ui, ("FET Short", PinFaultKind::FetShort), ("Missing 120R Term", PinFaultKind::Missing120OhmTerm));
                            row2(ui, ("I2C Stuck-SDA", PinFaultKind::I2cStuckSda), ("Bus-Off", PinFaultKind::BusOff));
                            row2(ui, ("Valve Sw Lie", PinFaultKind::ValveMicroswitchLie { forced_open: true }), ("Burst Disc Pop", PinFaultKind::BurstDiscPop));
                            row2(ui, ("LDO Therm Trip", PinFaultKind::LdoThermalTrip), ("Encoder Slip", PinFaultKind::EncoderSlip { slip_deg: 12.0 }));
                            row2(ui, ("Fretting Pin", PinFaultKind::ConnectorFretting), ("SPI CS Conflict", PinFaultKind::SpiCsConflict));
                            row2(ui, ("I2C Addr Collision", PinFaultKind::I2cAddrCollision), ("RTD Open Sense", PinFaultKind::RtdOpenSense));
                            row2(ui, ("CJC Drift", PinFaultKind::CjcDrift { delta_k: 2.5 }), ("SEL Latch-Up", PinFaultKind::SelLatchUp));
                            row2(ui, ("SET Glitch", PinFaultKind::SetGlitch { mv: 45.0 }), ("Check-Valve Chatter", PinFaultKind::CheckValveChatter));
                            row2(ui, ("Trace-Heater Freeze", PinFaultKind::TraceHeaterTrip), ("TID +1 krad", PinFaultKind::TidDose { krad: 1.0 }));
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 4.0;
                                if fault_btn(ui, "Pyro BW Open", true, bw, opacity).clicked() {
                                    pending_fault = Some(PinFaultCommand::by_index(sel.kind, sel.index, PinFaultKind::PyroBridgewireOpen));
                                }
                                if fault_btn(ui, "Repair / Reset", false, bw, opacity).clicked() {
                                    pending_fault = Some(PinFaultCommand::by_index(sel.kind, sel.index, PinFaultKind::Repair));
                                }
                            });
                        }
                    });
                });
        });

    state.inspector_pos = Some(resp.response.rect.min);

    if let Some(cmd) = pending_fault {
        if let Some(sys) = flight.sim.vehicle_systems_mut() {
            let _ = sys.inject_hardware_fault(&cmd);
        }
    }
    if close_clicked {
        state.selected = None;
    }
}

/// Collapsible Phase 14a.4 STATUS / FAULT INJ / FDIR / RAW TELM subsections.
fn draw_power_radiation_fdir_strip(
    ui: &mut Ui,
    flight: &mut LiveFlightSession,
    state: &mut AvionicsSchematicState,
    hw: &sim::systems::hardware::HardwareGraphState,
    opacity: f32,
    win_w: f32,
) {
    let mut pending: Option<PinFaultCommand> = None;
    let mut fdir_toggle: Option<(usize, bool, bool)> = None; // (idx, set_enabled, set_inhibited)

    Frame::new().inner_margin(Margin::symmetric(6, 3)).show(ui, |ui| {
        ui.set_width(win_w - 12.0);
        ui.spacing_mut().item_spacing.y = 2.0;

        // --- [v] STATUS: FSW / PYRO / RAD / SEL PWR CYC ---
        let (fsw_badge, pyro_g, pyro_cnt) = if let Some(sys) = flight.sim.vehicle_systems() {
            (
                sys.flight_computer.architecture_badge().to_owned(),
                sys.sensors.imu.pyroshock_g,
                sys.sensors.imu.pyroshock_event_count,
            )
        } else {
            ("NO FSW".to_owned(), 0.0, 0)
        };
        let status_sum = format!("{fsw_badge} · SEL {}", hw.power.sel_event_count);
        if crate::synoptics::draw_collapsible_section_header(
            ui,
            "STATUS",
            &status_sum,
            &mut state.sections.status,
            ACCENT_ICE,
        ) {
            ui.horizontal(|ui| {
                ui.label(egui::RichText::new("FSW").monospace().size(9.0).color(TEXT_DIM));
                ui.label(egui::RichText::new(&fsw_badge).monospace().size(9.0).color(ACCENT_ICE));
                ui.add_space(8.0);
                ui.label(egui::RichText::new("PYRO PK").monospace().size(9.0).color(TEXT_DIM));
                ui.label(
                    egui::RichText::new(format!("{pyro_g:.1} g  EVT CNT {pyro_cnt}"))
                        .monospace()
                        .size(9.0)
                        .color(if pyro_cnt > 0 { ACCENT_WARN } else { TEXT_HI }),
                );
                ui.add_space(8.0);
                ui.label(egui::RichText::new("RAD").monospace().size(9.0).color(TEXT_DIM));
                ui.label(
                    egui::RichText::new(format!(
                        "TID {:.3} krad  SET {}  SEL {}",
                        hw.power.tid_krad, hw.power.set_event_count, hw.power.sel_event_count
                    ))
                    .monospace()
                    .size(9.0)
                    .color(if hw.power.sel_event_count > 0 { ACCENT_ERR } else if hw.power.set_event_count > 0 { ACCENT_WARN } else { TEXT_HI }),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let sel_hz = Frame::NONE
                        .fill(BG_PANEL)
                        .inner_margin(Margin::symmetric(7, 4))
                        .show(ui, |ui| {
                            if mini_btn(ui, "SEL PWR CYC", false, 88.0, 15.0, opacity).clicked() {
                                if let Some(idx) = hw.power.rail_sel_latched.iter().position(|&x| x) {
                                    pending = Some(PinFaultCommand::by_index(
                                        HardwareTargetKind::PowerRail,
                                        idx,
                                        PinFaultKind::PowerCycle,
                                    ));
                                } else if !hw.power.rail_ids.is_empty() {
                                    pending = Some(PinFaultCommand::by_index(
                                        HardwareTargetKind::PowerRail,
                                        0,
                                        PinFaultKind::PowerCycle,
                                    ));
                                }
                            }
                        });
                    crate::synoptics::paint_hazard_tape_border(ui.painter(), sel_hz.response.rect, 5.0);
                });
            });
        }

        // --- [>] FAULT INJ (default collapsed; 5 px 45-deg hazard tape when open) ---
        if crate::synoptics::draw_collapsible_section_header(
            ui,
            "FAULT INJ",
            "TEST BENCH",
            &mut state.sections.fault_inj,
            HAZARD_YELLOW,
        ) {
            let fi_resp = Frame::NONE
                .fill(BG_PANEL)
                .inner_margin(Margin::symmetric(8, 6))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 3.0;
                        ui.label(
                            egui::RichText::new("FAULT INJ")
                                .monospace()
                                .size(9.0)
                                .color(HAZARD_YELLOW),
                        );
                        let mk = |kind: HardwareTargetKind, fault: PinFaultKind| PinFaultCommand {
                            target_kind: kind,
                            target_index: Some(0),
                            target_id: None,
                            fault,
                        };
                        let buttons: [(&str, PinFaultCommand); 9] = [
                            ("PIN FRET", mk(HardwareTargetKind::Connector, PinFaultKind::ConnectorFretting)),
                            ("SPI CS", mk(HardwareTargetKind::Bus, PinFaultKind::SpiCsConflict)),
                            ("I2C COLL", mk(HardwareTargetKind::Bus, PinFaultKind::I2cAddrCollision)),
                            ("RTD OPEN", mk(HardwareTargetKind::Transducer, PinFaultKind::RtdOpenSense)),
                            ("CJC DRFT", mk(HardwareTargetKind::Transducer, PinFaultKind::CjcDrift { delta_k: 2.5 })),
                            ("SEL LATCH", mk(HardwareTargetKind::PowerRail, PinFaultKind::SelLatchUp)),
                            ("SET GLCH", mk(HardwareTargetKind::PowerRail, PinFaultKind::SetGlitch { mv: 45.0 })),
                            ("CV CHAT", mk(HardwareTargetKind::CheckValve, PinFaultKind::CheckValveChatter)),
                            ("HTR TRIP", mk(HardwareTargetKind::Valve, PinFaultKind::TraceHeaterTrip)),
                        ];
                        for (label, cmd) in buttons {
                            if mini_btn(ui, label, false, (label.len() as f32) * 5.8 + 8.0, 15.0, opacity).clicked() {
                                pending = Some(cmd);
                            }
                        }
                    });
                });
            crate::synoptics::paint_hazard_tape_border(ui.painter(), fi_resp.response.rect, 5.0);
        }

        // --- [v] FDIR (rules / event log, synced with fdir_drawer_open) ---
        let fdir_sum = format!(
            "{} rules · {} trips · q {}",
            hw.fdir.ids.len(),
            hw.fdir.trip_count.iter().sum::<u32>(),
            hw.fdir.event_queue.len
        );
        if crate::synoptics::draw_collapsible_section_header(
            ui,
            "FDIR",
            &fdir_sum,
            &mut state.sections.fdir,
            ACCENT_ICE,
        ) {
            state.fdir_drawer_open = true;
            Frame::NONE
                .fill(BG_PANEL)
                .inner_margin(Margin::symmetric(5, 3))
                .show(ui, |ui| {
                    ui.spacing_mut().item_spacing.y = 1.5;
                    for i in 0..hw.fdir.ids.len() {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 4.0;
                            let en = hw.fdir.enabled[i];
                            let inh = hw.fdir.inhibited[i];
                            let armed = hw.fdir.armed[i];
                            let active = hw.fdir.condition_active[i];
                            let col = if active {
                                ACCENT_ERR
                            } else if inh {
                                ACCENT_INHIB
                            } else if armed && en {
                                ACCENT_OK
                            } else {
                                ACCENT_WARN
                            };
                            ui.label(
                                egui::RichText::new(format!(
                                    "{:<28}  trips={}  {}",
                                    hw.fdir.names[i],
                                    hw.fdir.trip_count[i],
                                    if active { "ACTIVE" } else if inh { "INHIB" } else if !en { "OFF" } else if armed { "ARMED" } else { "SAFE" }
                                ))
                                .monospace()
                                .size(8.6)
                                .color(col),
                            );
                            if mini_btn(ui, if en { "Dis" } else { "En" }, false, 28.0, 14.0, opacity).clicked() {
                                fdir_toggle = Some((i, !en, inh));
                            }
                            if mini_btn(ui, if inh { "Allow" } else { "Inhib" }, false, 40.0, 14.0, opacity).clicked() {
                                fdir_toggle = Some((i, en, !inh));
                            }
                        });
                    }
                    if hw.fdir.event_queue.len > 0 {
                        ui.label(egui::RichText::new("Recent FDIR events:").monospace().size(8.6).color(TEXT_DIM));
                        for e in hw.fdir.event_queue.entries.iter().take(hw.fdir.event_queue.len as usize) {
                            let name = hw.fdir.names.get(e.rule_idx as usize).map(|s| s.as_str()).unwrap_or("?");
                            ui.label(
                                egui::RichText::new(format!("  #{name} -> {:?}", e.action))
                                    .monospace()
                                    .size(8.4)
                                    .color(ACCENT_WARN),
                            );
                        }
                    }
                });
        } else {
            state.fdir_drawer_open = false;
        }

        // --- [>] RAW TELM (default collapsed; all temperatures in K) ---
        if crate::synoptics::draw_collapsible_section_header(
            ui,
            "RAW TELM",
            "PV · BMS · BUS",
            &mut state.show_raw_telm,
            TEXT_MID,
        ) {
            ui.horizontal_wrapped(|ui| {
                ui.label(egui::RichText::new("SOLAR").monospace().size(8.8).color(ACCENT_ICE));
                ui.add_space(4.0);
                if hw.power.pv_ids.is_empty() {
                    ui.label(egui::RichText::new("no PV strings").monospace().size(8.6).color(TEXT_DIM));
                } else {
                    for i in 0..hw.power.pv_ids.len().min(3) {
                        let bypass = hw.power.pv_bypass_active_mask[i];
                        let col = if bypass != 0 { ACCENT_WARN } else { ACCENT_OK };
                        ui.label(
                            egui::RichText::new(format!(
                                "{}:{:.1}V/{:.2}A/{:.0}W{}",
                                hw.power.pv_ids[i],
                                hw.power.pv_v_mppt[i],
                                hw.power.pv_i_mppt[i],
                                hw.power.pv_power_w[i],
                                if bypass != 0 { format!(" BYP:{bypass:02b}") } else { String::new() }
                            ))
                            .monospace()
                            .size(8.6)
                            .color(col),
                        );
                        ui.add_space(4.0);
                    }
                }
            });
            ui.horizontal_wrapped(|ui| {
                ui.label(egui::RichText::new("BMS").monospace().size(8.8).color(ACCENT_ICE));
                ui.add_space(4.0);
                if hw.power.batt_ids.is_empty() {
                    ui.label(egui::RichText::new("no battery groups").monospace().size(8.6).color(TEXT_DIM));
                } else {
                    for i in 0..hw.power.batt_ids.len().min(3) {
                        let col = if hw.power.batt_isolated[i] || hw.power.batt_short_fault[i] {
                            ACCENT_ERR
                        } else if hw.power.batt_bleed_active[i] {
                            ACCENT_WARN
                        } else {
                            ACCENT_OK
                        };
                        ui.label(
                            egui::RichText::new(format!(
                                "{}:{:.2}V {:.0}% {:.1} K{}",
                                hw.power.batt_ids[i],
                                hw.power.batt_v_group[i],
                                hw.power.batt_soc[i] * 100.0,
                                hw.power.batt_ntc_temp_k[i],
                                if hw.power.batt_bleed_active[i] { " BAL" } else { "" }
                            ))
                            .monospace()
                            .size(8.6)
                            .color(col),
                        );
                        ui.add_space(4.0);
                    }
                }
            });
            ui.horizontal_wrapped(|ui| {
                ui.label(egui::RichText::new("BUSES").monospace().size(8.8).color(ACCENT_ICE));
                ui.add_space(8.0);
                for i in 0..hw.buses.ids.len().min(4) {
                    let (ptag, pcol) = bus_proto_tag(hw.buses.protocol[i]);
                    ui.label(
                        egui::RichText::new(format!(
                            "{}[{ptag}] tx{} rx{} e{} {:.0}%",
                            hw.buses.ids[i],
                            hw.buses.frames_tx[i],
                            hw.buses.frames_rx[i],
                            hw.buses.error_frames[i],
                            hw.buses.util_pct[i],
                        ))
                        .monospace()
                        .size(8.5)
                        .color(if hw.buses.error_frames[i] > 0 { ACCENT_WARN } else { pcol }),
                    );
                    ui.add_space(4.0);
                }
            });
        }
    });

    if let Some(cmd) = pending {
        if let Some(sys) = flight.sim.vehicle_systems_mut() {
            let _ = sys.inject_hardware_fault(&cmd);
        }
    }
    if let Some((idx, en, inh)) = fdir_toggle {
        if let Some(sys) = flight.sim.vehicle_systems_mut() {
            if idx < sys.hardware.fdir.enabled.len() {
                sys.hardware.fdir.enabled[idx] = en;
                sys.hardware.fdir.inhibited[idx] = inh;
            }
        }
    }
}
