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
use sim::systems::hardware::{
    BusProtocol, CanBusState, HardwareGraphState, HardwareTargetKind, PinFaultCommand,
    PinFaultKind, PyroContinuity, FAULT_ENCODER_SLIP, FAULT_FET_SHORT, FAULT_JAMMED_GEAR,
    FAULT_OPEN_CIRCUIT, FAULT_OPEN_PHASE, FAULT_SHORT_GND, FAULT_THERMAL_TRIP,
};

use crate::flight::LiveFlightSession;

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

#[derive(Clone, Debug)]
pub struct AvionicsSchematicState {
    pub zoom: f32,
    pub pan: Vec2,
    pub selected: Option<SelectedHardwareNode>,
    pub fault_drawer_open: bool,
    pub fdir_drawer_open: bool,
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
            inspector_pos: None,
        }
    }
}

fn z_body(_opacity: f32) -> Color32 {
    crate::theme::BG_VOID
}

fn z_header(_opacity: f32) -> Color32 {
    crate::theme::BG_HEADER
}

fn z_border() -> Color32 {
    crate::theme::BORDER_HAIRLINE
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

fn mini_btn(ui: &mut Ui, label: &str, active: bool, w: f32, h: f32, opacity: f32) -> egui::Response {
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
    ui.painter().rect(
        rect,
        CornerRadius::same(1),
        bg,
        Stroke::new(1.0, if active || resp.hovered() { Color32::from_rgb(0x6E, 0x73, 0x7B) } else { z_border() }),
        StrokeKind::Inside,
    );
    ui.painter().text(
        rect.center(),
        Align2::CENTER_CENTER,
        label,
        FontId::monospace(9.5),
        if active || resp.hovered() { TEXT_HI } else { TEXT_MID },
    );
    resp
}

fn fault_btn(ui: &mut Ui, label: &str, danger: bool, w: f32, opacity: f32) -> egui::Response {
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, 18.0), Sense::click());
    let a = (opacity.clamp(0.60, 0.98) * 245.0).round() as u8;
    let bg = if danger {
        if resp.hovered() {
            Color32::from_rgba_unmultiplied(128, 44, 40, a)
        } else {
            Color32::from_rgba_unmultiplied(86, 34, 32, a)
        }
    } else if resp.hovered() {
        Color32::from_rgba_unmultiplied(46, 98, 66, a)
    } else {
        Color32::from_rgba_unmultiplied(36, 72, 50, a)
    };
    let border = if danger { ACCENT_ERR } else { ACCENT_OK };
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

struct NodeBox {
    kind: HardwareTargetKind,
    index: usize,
    id: String,
    title: String,
    line1: String,
    line2: String,
    badge: Option<(&'static str, Color32)>,
    accent: Color32,
    faulted: bool,
    bar_frac: Option<(f32, Color32, f32)>, // (frac, color, anim_phase)
    world_rect: Rect,
}

fn build_schematic_layout(hw: &HardwareGraphState) -> (Vec<NodeBox>, Vec<(Pos2, Pos2, Color32, bool)>) {
    let mut nodes: Vec<NodeBox> = Vec::new();
    let mut edges: Vec<(Pos2, Pos2, Color32, bool)> = Vec::new();

    let col_x = [14.0_f32, 166.0, 320.0, 474.0, 628.0];
    let node_w = 136.0_f32;
    let col4_w = 156.0_f32;
    let node_h = 44.0_f32;
    let gap_y = 4.0_f32;
    let top_y = 18.0_f32;

    // Column 0: Power Rails + SSPCs
    let mut rail_rects: Vec<Rect> = Vec::new();
    let mut y0 = top_y;
    for i in 0..hw.power.rail_ids.len() {
        let r = Rect::from_min_size(Pos2::new(col_x[0], y0), Vec2::new(node_w, node_h));
        rail_rects.push(r);
        let v_nom = hw.power.rail_v_out_nom[i];
        let v_out = hw.power.rail_v_out[i];
        let i_out = hw.power.rail_i_out_a[i];
        let pgood = hw.power.rail_pgood[i];
        let therm = hw.power.rail_thermal_tripped[i];
        let short_g = hw.power.rail_short_to_gnd[i];
        let faulted = !pgood || therm || short_g;
        let unpowered = !pgood || v_out.abs() < 0.25 * v_nom.abs();
        let badge = if short_g {
            Some(("SHORT", ACCENT_ERR))
        } else if therm {
            Some(("THERM", ACCENT_ERR))
        } else if unpowered {
            Some(("XX", crate::theme::XX_AMBER))
        } else {
            Some(("PGOOD", ACCENT_OK))
        };
        let accent = if unpowered { crate::theme::XX_AMBER } else { rail_voltage_color(v_nom) };
        nodes.push(NodeBox {
            kind: HardwareTargetKind::PowerRail,
            index: i,
            id: hw.power.rail_ids[i].clone(),
            title: short_id(&hw.power.rail_ids[i], 15),
            line1: if unpowered {
                "XX VDC / XX A".to_owned()
            } else {
                format!("{v_out:.2} VDC / {i_out:.2} A")
            },
            line2: if unpowered {
                format!("NO DATA · NOM {v_nom:.1}V")
            } else {
                format!("NOM {v_nom:.1}V · {:.0} K", hw.power.rail_temp_k[i])
            },
            badge,
            accent,
            faulted,
            bar_frac: if unpowered {
                None
            } else {
                Some(((v_out.abs() / v_nom.abs().max(0.1)).clamp(0.0, 1.0) as f32, accent, 0.0))
            },
            world_rect: r,
        });
        y0 += node_h + gap_y;
    }
    let mut sspc_rects: Vec<Rect> = Vec::new();
    for i in 0..hw.power.sspc_ids.len().min(4) {
        let r = Rect::from_min_size(Pos2::new(col_x[0], y0), Vec2::new(node_w, 42.0));
        sspc_rects.push(r);
        let tripped = hw.power.sspc_tripped[i];
        let closed = hw.power.sspc_closed[i];
        let cur = hw.power.sspc_current_a[i];
        nodes.push(NodeBox {
            kind: HardwareTargetKind::Sspc,
            index: i,
            id: hw.power.sspc_ids[i].clone(),
            title: short_id(&hw.power.sspc_ids[i], 15),
            line1: if tripped {
                format!("{cur:.2}A / {:.1}A · OPEN", hw.power.sspc_i_rated_a[i])
            } else {
                format!("{cur:.2}A / {:.1}A", hw.power.sspc_i_rated_a[i])
            },
            line2: if tripped { "I2t TRIP · LATCHED".into() } else if closed { "CLOSED".into() } else { "OPEN".into() },
            badge: if tripped { Some(("TRIP", ACCENT_ERR)) } else if !closed { Some(("OPEN", ACCENT_WARN)) } else { Some(("SSPC", ACCENT_OK)) },
            accent: if tripped { ACCENT_ERR } else if !closed { ACCENT_WARN } else { ACCENT_ICE },
            faulted: tripped,
            bar_frac: None,
            world_rect: r,
        });
        y0 += 42.0 + gap_y;
    }

    // Column 1: Heterogeneous Buses
    let mut bus_rects: Vec<Rect> = Vec::new();
    let mut y1 = top_y;
    for i in 0..hw.buses.ids.len() {
        let r = Rect::from_min_size(Pos2::new(col_x[1], y1), Vec2::new(node_w, node_h));
        bus_rects.push(r);
        let (ptag, pcol) = bus_proto_tag(hw.buses.protocol[i]);
        let util = hw.buses.util_pct[i];
        let tx = hw.buses.frames_tx[i];
        let err = hw.buses.error_frames[i];
        let bus_off = hw.buses.forced_bus_off[i] || hw.buses.can_state[i] == CanBusState::BusOff;
        let sda = hw.buses.i2c_sda_stuck[i];
        let no_term = !hw.buses.terminated_120_ohm[i]
            && matches!(hw.buses.protocol[i], BusProtocol::Can | BusProtocol::CanFd);
        let parity = hw.buses.rs422_parity_fault[i];
        let faulted = bus_off || sda || no_term || parity || !hw.buses.bus_healthy[i];
        let ridx = hw.buses.rail_idx[i];
        let rail_dead = ridx >= 0
            && (ridx as usize) < hw.power.rail_pgood.len()
            && !hw.power.rail_pgood[ridx as usize];
        let badge = if rail_dead {
            Some(("XX", crate::theme::XX_AMBER))
        } else if bus_off {
            Some(("BUS-OFF", ACCENT_ERR))
        } else if sda {
            Some(("SDA-STUCK", ACCENT_ERR))
        } else if no_term {
            Some(("NO-120R", ACCENT_WARN))
        } else if parity {
            Some(("PARITY", ACCENT_WARN))
        } else {
            Some((ptag, pcol))
        };
        let anim_phase = ((tx % 20) as f32) / 20.0;
        nodes.push(NodeBox {
            kind: HardwareTargetKind::Bus,
            index: i,
            id: hw.buses.ids[i].clone(),
            title: short_id(&hw.buses.ids[i], 14),
            line1: if rail_dead {
                "XX NO DATA".to_owned()
            } else {
                format!("{util:.1}% · {tx} TX")
            },
            line2: if rail_dead {
                "UNPWR RAIL".to_owned()
            } else {
                format!("TEC {} REC {} E{}", hw.buses.tec[i], hw.buses.rec[i], err)
            },
            badge,
            accent: if rail_dead { crate::theme::XX_AMBER } else if faulted { ACCENT_ERR } else { pcol },
            faulted: faulted || rail_dead,
            bar_frac: if rail_dead {
                None
            } else {
                Some(((util / 100.0).clamp(0.06, 1.0) as f32, if faulted { ACCENT_ERR } else { pcol }, anim_phase))
            },
            world_rect: r,
        });
        if ridx >= 0 && (ridx as usize) < rail_rects.len() {
            let src = rail_rects[ridx as usize].right_center();
            let dst = r.left_center();
            let edge_col = if rail_dead {
                crate::theme::XX_AMBER
            } else {
                rail_voltage_color(hw.power.rail_v_out_nom[ridx as usize])
            };
            edges.push((src, dst, edge_col, rail_dead));
        }
        y1 += node_h + gap_y;
    }
    // Redundant partner dashed links between buses
    for i in 0..hw.buses.ids.len() {
        let p = hw.buses.redundant_partner_idx[i];
        if p >= 0 && (p as usize) > i && (p as usize) < bus_rects.len() {
            let a = Pos2::new(bus_rects[i].left() + 8.0, bus_rects[i].bottom());
            let b = Pos2::new(bus_rects[p as usize].left() + 8.0, bus_rects[p as usize].top());
            edges.push((a, b, ACCENT_ICE, true));
        }
    }

    // Column 2: Actuators & Motor Drivers
    let mut y2 = top_y;
    for i in 0..hw.actuators.ids.len() {
        let r = Rect::from_min_size(Pos2::new(col_x[2], y2), Vec2::new(node_w, node_h));
        let ff = hw.actuators.fault_flags[i];
        let fold = hw.actuators.i2t_foldback_scale[i] < 0.99;
        let faulted = ff != 0 || fold;
        let badge = if (ff & FAULT_FET_SHORT) != 0 {
            Some(("FET-SH", ACCENT_ERR))
        } else if (ff & FAULT_THERMAL_TRIP) != 0 {
            Some(("THERM", ACCENT_ERR))
        } else if (ff & FAULT_ENCODER_SLIP) != 0 {
            Some(("SLIP", ACCENT_WARN))
        } else if (ff & FAULT_JAMMED_GEAR) != 0 {
            Some(("JAM", ACCENT_ERR))
        } else if (ff & (FAULT_SHORT_GND | FAULT_OPEN_CIRCUIT | FAULT_OPEN_PHASE)) != 0 {
            Some(("FAULT", ACCENT_ERR))
        } else if fold {
            Some(("I2t", ACCENT_WARN))
        } else {
            Some(("DRV", ACCENT_OK))
        };
        let pwm = hw.actuators.pwm_duty[i];
        let cur = hw.actuators.current_a[i];
        let tdrv = hw.actuators.driver_temp_k[i];
        nodes.push(NodeBox {
            kind: HardwareTargetKind::Actuator,
            index: i,
            id: hw.actuators.ids[i].clone(),
            title: short_id(&hw.actuators.ids[i], 14),
            line1: format!("PWM {:.0}% · {cur:.2}A", pwm * 100.0),
            line2: format!("Tdrv {tdrv:.0}K · {:.2}W", hw.actuators.driver_heat_w[i]),
            badge,
            accent: if faulted { ACCENT_ERR } else { ACCENT_ICE },
            faulted,
            bar_frac: Some((pwm.clamp(0.0, 1.0) as f32, if faulted { ACCENT_ERR } else { ACCENT_WARN }, 0.0)),
            world_rect: r,
        });
        let bidx = hw.actuators.bus_idx[i];
        if bidx >= 0 && (bidx as usize) < bus_rects.len() {
            let (_, pcol) = bus_proto_tag(hw.buses.protocol[bidx as usize]);
            edges.push((bus_rects[bidx as usize].right_center(), r.left_center(), pcol, false));
        }
        y2 += node_h + gap_y;
    }

    // Column 3: Valves, Burst Discs & Regulators
    let mut y3 = top_y;
    for i in 0..hw.valves.valve_ids.len() {
        let r = Rect::from_min_size(Pos2::new(col_x[3], y3), Vec2::new(node_w, node_h));
        let pintle = hw.valves.valve_pintle_pos[i];
        let sw_open = hw.valves.valve_microswitch_open[i];
        let mismatch = hw.valves.valve_mismatch_active[i];
        let jammed = hw.valves.valve_jammed[i];
        let faulted = mismatch || jammed;
        let badge = if mismatch {
            Some(("MISMATCH", ACCENT_ERR))
        } else if jammed {
            Some(("JAMMED", ACCENT_ERR))
        } else if sw_open {
            Some(("OPEN", ACCENT_OK))
        } else {
            Some(("SHUT", TEXT_DIM))
        };
        nodes.push(NodeBox {
            kind: HardwareTargetKind::Valve,
            index: i,
            id: hw.valves.valve_ids[i].clone(),
            title: short_id(&hw.valves.valve_ids[i], 13),
            line1: format!("Pntl {:.0}% · Sw {}", pintle * 100.0, if sw_open { "OPN" } else { "CLS" }),
            line2: format!("Coil {:.2}A · {:.0}K", hw.valves.valve_coil_current_a[i], hw.valves.valve_coil_temp_k[i]),
            badge,
            accent: if mismatch { ACCENT_ERR } else if faulted { ACCENT_WARN } else { ACCENT_OK },
            faulted,
            bar_frac: Some((pintle.clamp(0.0, 1.0) as f32, if mismatch { ACCENT_ERR } else { ACCENT_OK }, 0.0)),
            world_rect: r,
        });
        let bidx = hw.valves.valve_bus_idx[i];
        if bidx >= 0 && (bidx as usize) < bus_rects.len() {
            let (_, pcol) = bus_proto_tag(hw.buses.protocol[bidx as usize]);
            edges.push((bus_rects[bidx as usize].right_center(), r.left_center(), pcol, false));
        }
        y3 += node_h + gap_y;
    }
    for i in 0..hw.valves.bd_ids.len().min(2) {
        let r = Rect::from_min_size(Pos2::new(col_x[3], y3), Vec2::new(node_w, 36.0));
        let pop = hw.valves.bd_ruptured[i];
        nodes.push(NodeBox {
            kind: HardwareTargetKind::BurstDisc,
            index: i,
            id: hw.valves.bd_ids[i].clone(),
            title: short_id(&hw.valves.bd_ids[i], 13),
            line1: format!("{:.1} / {:.0} bar", hw.valves.bd_last_p_bar[i], hw.valves.bd_burst_p_bar[i]),
            line2: if pop { "RUPTURED".into() } else { "INTACT".into() },
            badge: if pop { Some(("POPPED", ACCENT_ERR)) } else { Some(("DISC", ACCENT_OK)) },
            accent: if pop { ACCENT_ERR } else { ACCENT_ICE },
            faulted: pop,
            bar_frac: None,
            world_rect: r,
        });
        y3 += 36.0 + gap_y;
    }

    // Column 4: RF/Pyro & Transducers
    let mut y4 = top_y;
    for i in 0..hw.rf_pyro.bank_ids.len().min(2) {
        let r = Rect::from_min_size(Pos2::new(col_x[4], y4), Vec2::new(col4_w, node_h));
        let v = hw.rf_pyro.bank_v_cap_v[i];
        let e = hw.rf_pyro.bank_energy_j[i];
        let armed = hw.rf_pyro.bank_armed[i];
        nodes.push(NodeBox {
            kind: HardwareTargetKind::PyroBank,
            index: i,
            id: hw.rf_pyro.bank_ids[i].clone(),
            title: short_id(&hw.rf_pyro.bank_ids[i], 14),
            line1: format!("{v:.1}V · {e:.2}J"),
            line2: if armed { "ARMED" } else { "SAFE" }.into(),
            badge: Some((if armed { "ARM" } else { "PYRO" }, if armed { ACCENT_WARN } else { ACCENT_ICE })),
            accent: ACCENT_ICE,
            faulted: false,
            bar_frac: None,
            world_rect: r,
        });
        y4 += node_h + gap_y;
    }
    for i in 0..hw.rf_pyro.init_ids.len().min(2) {
        let r = Rect::from_min_size(Pos2::new(col_x[4], y4), Vec2::new(col4_w, node_h));
        let cont = hw.rf_pyro.init_continuity[i];
        let faulted = matches!(cont, PyroContinuity::Open | PyroContinuity::Short);
        let ctag = if hw.rf_pyro.init_fired[i] {
            "FIRED"
        } else {
            match cont {
                PyroContinuity::Healthy => "BW OK",
                PyroContinuity::Open => "OPEN",
                PyroContinuity::Short => "SHORT",
                PyroContinuity::Fired => "FIRED",
            }
        };
        nodes.push(NodeBox {
            kind: HardwareTargetKind::PyroInitiator,
            index: i,
            id: hw.rf_pyro.init_ids[i].clone(),
            title: short_id(&hw.rf_pyro.init_ids[i], 14),
            line1: format!("{:.2} ohm", hw.rf_pyro.init_bw_live_ohm[i]),
            line2: format!("Req {:.2} J", hw.rf_pyro.init_fire_energy_req_j[i]),
            badge: Some((ctag, if faulted { ACCENT_ERR } else { ACCENT_OK })),
            accent: if faulted { ACCENT_ERR } else { ACCENT_ICE },
            faulted,
            bar_frac: None,
            world_rect: r,
        });
        y4 += node_h + gap_y;
    }
    for i in 0..hw.transducers.ids.len().min(5) {
        let r = Rect::from_min_size(Pos2::new(col_x[4], y4), Vec2::new(col4_w, node_h));
        let faulted = hw.transducers.short_to_gnd[i] || hw.transducers.open_circuit[i] || hw.transducers.stale[i];
        let btag = if hw.transducers.short_to_gnd[i] {
            ("SHORT", ACCENT_ERR)
        } else if hw.transducers.open_circuit[i] {
            ("OPEN", ACCENT_ERR)
        } else if hw.transducers.stale[i] {
            ("STALE", ACCENT_WARN)
        } else {
            ("XDCR", ACCENT_OK)
        };
        nodes.push(NodeBox {
            kind: HardwareTargetKind::Transducer,
            index: i,
            id: hw.transducers.ids[i].clone(),
            title: short_id(&hw.transducers.ids[i], 14),
            line1: format!("Val {:.1} · ADC {}", hw.transducers.routed_val[i], hw.transducers.adc_code[i]),
            line2: format!("dT +{:.2}K", hw.transducers.self_heat_dt_k[i]),
            badge: Some(btag),
            accent: if faulted { ACCENT_ERR } else { ACCENT_ICE },
            faulted,
            bar_frac: None,
            world_rect: r,
        });
        let bidx = hw.transducers.bus_idx[i];
        if bidx >= 0 && (bidx as usize) < bus_rects.len() {
            let (_, pcol) = bus_proto_tag(hw.buses.protocol[bidx as usize]);
            edges.push((bus_rects[bidx as usize].right_center(), r.left_center(), pcol, true));
        }
        y4 += node_h + gap_y;
    }

    (nodes, edges)
}

/// Draw the compact KSP `zTheme` Avionics & Bus Schematic floating window (`TOOLS v`).
#[allow(clippy::too_many_arguments)]
pub fn draw_avionics_schematic_window(
    ctx: &egui::Context,
    screen: Rect,
    flight: &mut LiveFlightSession,
    open: &mut bool,
    collapsed: &mut bool,
    default_pos: Pos2,
    state: &mut AvionicsSchematicState,
    opacity: f32,
) -> Option<Rect> {
    if !*open {
        return None;
    }
    let win_w = 740.0_f32.min(screen.width() - 24.0);
    let mut out_rect = None;

    let area_resp = egui::Area::new(egui::Id::new("zwin_avionics_schematic"))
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
                    ui.set_width(win_w);
                    // Header (18 px, KSP zTheme)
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
                    // Collapse + Close buttons
                    let col_r = Rect::from_min_size(Pos2::new(hdr_rect.right() - 34.0, hdr_rect.top() + 2.0), Vec2::new(14.0, 14.0));
                    let cls_r = Rect::from_min_size(Pos2::new(hdr_rect.right() - 17.0, hdr_rect.top() + 2.0), Vec2::new(14.0, 14.0));
                    let col_resp = ui.interact(col_r, ui.id().with("col"), Sense::click());
                    let cls_resp = ui.interact(cls_r, ui.id().with("cls"), Sense::click());
                    ui.painter().text(col_r.center(), Align2::CENTER_CENTER, if *collapsed { "+" } else { "-" }, FontId::monospace(10.0), TEXT_MID);
                    ui.painter().text(cls_r.center(), Align2::CENTER_CENTER, "x", FontId::monospace(10.0), TEXT_MID);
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

                    // Toolbar strip
                    Frame::new().inner_margin(Margin::symmetric(6, 4)).show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 4.0;
                            if mini_btn(ui, "-", false, 20.0, 17.0, opacity).clicked() {
                                state.zoom = (state.zoom - 0.12).clamp(0.55, 2.0);
                            }
                            ui.label(
                                egui::RichText::new(format!("{:.0}%", state.zoom * 100.0))
                                    .monospace()
                                    .size(9.5)
                                    .color(TEXT_HI),
                            );
                            if mini_btn(ui, "+", false, 20.0, 17.0, opacity).clicked() {
                                state.zoom = (state.zoom + 0.12).clamp(0.55, 2.0);
                            }
                            if mini_btn(ui, "Reset", false, 44.0, 17.0, opacity).clicked() {
                                state.zoom = 0.86;
                                state.pan = Vec2::ZERO;
                            }
                            ui.separator();
                            let pg_ok = hw.power.rail_pgood.iter().filter(|&&x| x).count();
                            let bus_ok = hw.buses.bus_healthy.iter().filter(|&&x| x).count();
                            let rail_faults = hw.power.rail_ids.len().saturating_sub(pg_ok);
                            let sspc_faults = hw.power.sspc_tripped.iter().filter(|&&t| t).count();
                            let bus_faults = hw.buses.ids.len().saturating_sub(bus_ok);
                            let anom = (hw.anomaly_queue.len as usize).max(rail_faults + sspc_faults + bus_faults);
                            ui.label(
                                egui::RichText::new(format!(
                                    "Rails PGOOD {pg_ok}/{}  ·  Buses OK {bus_ok}/{}  ·  Anom {anom}  ·  CPU {:.1} us",
                                    hw.power.rail_ids.len(),
                                    hw.buses.ids.len(),
                                    hw.last_step_us_total
                                ))
                                .monospace()
                                .size(9.5)
                                .color(if anom > 0 || pg_ok < hw.power.rail_ids.len() || bus_ok < hw.buses.ids.len() {
                                    ACCENT_WARN
                                } else {
                                    ACCENT_OK
                                }),
                            );
                        });
                    });

                    // Interactive Schematic Canvas
                    let canvas_h = 262.0_f32.min((screen.height() - 310.0).max(180.0));
                    let (canvas_rect, canvas_resp) = ui.allocate_exact_size(Vec2::new(win_w, canvas_h), Sense::click_and_drag());
                    if canvas_resp.dragged() {
                        state.pan += canvas_resp.drag_delta();
                    }
                    if canvas_resp.hovered() {
                        let scroll = ui.ctx().input(|i| i.raw_scroll_delta.y);
                        if scroll.abs() > 0.1 {
                            state.zoom = (state.zoom + scroll * 0.0015).clamp(0.55, 2.0);
                        }
                    }

                    let painter = ui.painter_at(canvas_rect);
                    painter.rect_filled(canvas_rect, CornerRadius::ZERO, crate::theme::BG_VOID);

                    // Subtle schematic grid
                    let grid_step = (24.0 * state.zoom).max(12.0);
                    let gx0 = canvas_rect.left() + (state.pan.x.rem_euclid(grid_step));
                    let gy0 = canvas_rect.top() + (state.pan.y.rem_euclid(grid_step));
                    let grid_col = Color32::from_rgba_unmultiplied(22, 30, 43, 140);
                    let mut gx = gx0;
                    while gx < canvas_rect.right() {
                        painter.line_segment([Pos2::new(gx, canvas_rect.top()), Pos2::new(gx, canvas_rect.bottom())], Stroke::new(1.0, grid_col));
                        gx += grid_step;
                    }
                    let mut gy = gy0;
                    while gy < canvas_rect.bottom() {
                        painter.line_segment([Pos2::new(canvas_rect.left(), gy), Pos2::new(canvas_rect.right(), gy)], Stroke::new(1.0, grid_col));
                        gy += grid_step;
                    }

                    let to_screen = |p: Pos2| -> Pos2 {
                        Pos2::new(
                            canvas_rect.left() + state.pan.x + p.x * state.zoom,
                            canvas_rect.top() + state.pan.y + p.y * state.zoom,
                        )
                    };
                    let rect_to_screen = |r: Rect| -> Rect {
                        Rect::from_min_max(to_screen(r.min), to_screen(r.max))
                    };

                    // Column headers
                    let col_headers = [
                        (14.0, "POWER RAILS / SSPC"),
                        (166.0, "VIRTUAL BUSES"),
                        (320.0, "ACTUATORS / DRV"),
                        (474.0, "VALVES / FLUID"),
                        (628.0, "RF / PYRO / XDCR"),
                    ];
                    for (cx, label) in col_headers {
                        painter.text(
                            to_screen(Pos2::new(cx, 9.5)),
                            Align2::LEFT_CENTER,
                            label,
                            FontId::monospace((8.8 * state.zoom).clamp(7.5, 13.0)),
                            TEXT_DIM,
                        );
                    }

                    let (nodes, edges) = build_schematic_layout(&hw);

                    // Draw orthogonal Manhattan bus backbones (staggered vertical trunks, dashed on unpowered/secondary drops)
                    for (ei, (src, dst, col, dashed)) in edges.iter().enumerate() {
                        let a = to_screen(*src);
                        let b = to_screen(*dst);
                        let gutter = (b.x - a.x).max(16.0);
                        let lane = ((ei % 5) as f32 - 2.0) * (gutter * 0.08).min(5.0 * state.zoom);
                        let mid_x = (a.x + gutter * 0.5 + lane).clamp(a.x + 4.0, (b.x - 4.0).max(a.x + 4.0));
                        let e_col = Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), if *dashed { 150 } else { 185 });
                        let stroke = Stroke::new((1.25 * state.zoom).clamp(0.9, 2.2), e_col);
                        let m1 = Pos2::new(mid_x, a.y);
                        let m2 = Pos2::new(mid_x, b.y);
                        if *dashed {
                            crate::synoptics::paint_dashed_line(&painter, a, m1, stroke, 4.0, 3.0);
                            crate::synoptics::paint_dashed_line(&painter, m1, m2, stroke, 4.0, 3.0);
                            crate::synoptics::paint_dashed_line(&painter, m2, b, stroke, 4.0, 3.0);
                        } else {
                            painter.line_segment([a, m1], stroke);
                            painter.line_segment([m1, m2], stroke);
                            painter.line_segment([m2, b], stroke);
                            painter.circle_filled(a, 1.8 * state.zoom, e_col);
                            painter.circle_filled(b, 1.8 * state.zoom, e_col);
                        }
                    }

                    // Draw nodes + click-to-inspect
                    let click_pos = if canvas_resp.clicked() { canvas_resp.interact_pointer_pos() } else { None };
                    let fs_title = (9.5 * state.zoom).clamp(8.0, 14.0);
                    let fs_sub = (8.3 * state.zoom).clamp(7.0, 12.0);
                    for node in &nodes {
                        let sr = rect_to_screen(node.world_rect);
                        if !sr.intersects(canvas_rect) {
                            continue;
                        }
                        let is_sel = state.selected.as_ref().is_some_and(|s| s.kind == node.kind && s.index == node.index);
                        let bg = if node.faulted {
                            Color32::from_rgba_unmultiplied(64, 24, 24, 238)
                        } else if is_sel {
                            Color32::from_rgba_unmultiplied(36, 56, 72, 244)
                        } else {
                            Color32::from_rgba_unmultiplied(32, 35, 38, 238)
                        };
                        let border_col = if is_sel {
                            TEXT_HI
                        } else if node.faulted {
                            ACCENT_ERR
                        } else {
                            node.accent
                        };
                        painter.rect(
                            sr,
                            CornerRadius::same(2),
                            bg,
                            Stroke::new(if is_sel || node.faulted { 1.6 } else { 1.0 }, border_col),
                            StrokeKind::Inside,
                        );
                        // Left color stripe
                        let stripe = Rect::from_min_max(sr.min, Pos2::new(sr.left() + 3.0 * state.zoom, sr.bottom()));
                        painter.rect_filled(stripe, CornerRadius::ZERO, node.accent);

                        painter.text(
                            Pos2::new(sr.left() + 6.0 * state.zoom, sr.top() + 8.5 * state.zoom),
                            Align2::LEFT_CENTER,
                            &node.title,
                            FontId::monospace(fs_title),
                            TEXT_HI,
                        );
                        if let Some((btxt, bcol)) = node.badge {
                            painter.text(
                                Pos2::new(sr.right() - 4.0 * state.zoom, sr.top() + 8.5 * state.zoom),
                                Align2::RIGHT_CENTER,
                                btxt,
                                FontId::monospace((7.8 * state.zoom).clamp(6.8, 11.5)),
                                bcol,
                            );
                        }
                        painter.text(
                            Pos2::new(sr.left() + 6.0 * state.zoom, sr.top() + 19.5 * state.zoom),
                            Align2::LEFT_CENTER,
                            &node.line1,
                            FontId::monospace(fs_sub),
                            TEXT_MID,
                        );
                        painter.text(
                            Pos2::new(sr.left() + 6.0 * state.zoom, sr.top() + 30.0 * state.zoom),
                            Align2::LEFT_CENTER,
                            &node.line2,
                            FontId::monospace(fs_sub),
                            TEXT_DIM,
                        );

                        // Animated traffic / PWM / voltage bar along bottom
                        if let Some((frac, bcol, phase)) = node.bar_frac {
                            let bh = (3.5 * state.zoom).max(2.0);
                            let track = Rect::from_min_max(
                                Pos2::new(sr.left() + 4.0 * state.zoom, sr.bottom() - bh - 2.0),
                                Pos2::new(sr.right() - 4.0 * state.zoom, sr.bottom() - 2.0),
                            );
                            painter.rect_filled(track, CornerRadius::ZERO, Color32::from_rgb(20, 22, 24));
                            let fill = Rect::from_min_max(
                                track.min,
                                Pos2::new(track.left() + track.width() * frac.clamp(0.0, 1.0), track.bottom()),
                            );
                            painter.rect_filled(fill, CornerRadius::ZERO, bcol);
                            if phase > 0.0 && fill.width() > 6.0 {
                                let px = track.left() + (track.width() * phase).min(track.width() - 4.0);
                                let pulse = Rect::from_min_size(Pos2::new(px, track.top()), Vec2::new(4.0, bh));
                                painter.rect_filled(pulse, CornerRadius::ZERO, TEXT_HI);
                            }
                        }

                        if let Some(cp) = click_pos {
                            if sr.contains(cp) {
                                state.selected = Some(SelectedHardwareNode {
                                    kind: node.kind,
                                    index: node.index,
                                    id: node.id.clone(),
                                });
                            }
                        }
                    }

                    // Phase 13: Solar / BMS / Radiation / Bus / FDIR compact strip
                    draw_power_radiation_fdir_strip(ui, flight, state, &hw, opacity, win_w);

                    // Bottom legend strip
                    Frame::new().inner_margin(Margin::symmetric(6, 3)).show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.label(
                                egui::RichText::new("RAILS: 28V[STL] 12V[CYN] 5V[GRN] 3.3V[NEU]  |  DRAG PAN  SCROLL ZOOM  CLICK NODE INSPECT")
                                    .monospace()
                                    .size(9.0)
                                    .color(TEXT_DIM),
                            );
                        });
                    });
                });
        });

    out_rect = Some(area_resp.response.rect);
    out_rect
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
                        format!("Component Inspector  ·  {}", short_id(&sel.id, 18)),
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
                                kv_row(ui, "Load / Eff", &format!("{:.2} A · {:.1}%", hw.power.rail_i_out_a[i], hw.power.rail_eff_live[i] * 100.0), TEXT_HI);
                                kv_row(ui, "PGOOD / Rst", &format!("{} ({} rst)", if hw.power.rail_pgood[i] { "OK" } else { "LOW" }, hw.power.rail_pgood_reset_count[i]), if hw.power.rail_pgood[i] { ACCENT_OK } else { ACCENT_ERR });
                                kv_row(ui, "Temp / Trip", &format!("{:.1} K · {}", hw.power.rail_temp_k[i], if hw.power.rail_thermal_tripped[i] { "TRIPPED" } else { "NOM" }), if hw.power.rail_thermal_tripped[i] { ACCENT_ERR } else { TEXT_MID });
                            }
                            HardwareTargetKind::Sspc if sel.index < hw.power.sspc_ids.len() => {
                                let i = sel.index;
                                kv_row(ui, "State", if hw.power.sspc_tripped[i] { "TRIPPED" } else if hw.power.sspc_closed[i] { "CLOSED" } else { "OPEN" }, if hw.power.sspc_tripped[i] { ACCENT_ERR } else { ACCENT_OK });
                                kv_row(ui, "Current / I2t", &format!("{:.2} A · {:.2} A2s", hw.power.sspc_current_a[i], hw.power.sspc_i2t_accum[i]), TEXT_HI);
                            }
                            HardwareTargetKind::Bus if sel.index < hw.buses.ids.len() => {
                                let i = sel.index;
                                let (ptag, pcol) = bus_proto_tag(hw.buses.protocol[i]);
                                kv_row(ui, "Protocol", ptag, pcol);
                                kv_row(ui, "Util / Rate", &format!("{:.1}% · {:.0} kbps", hw.buses.util_pct[i], hw.buses.bitrate_bps[i] as f64 / 1000.0), TEXT_HI);
                                kv_row(ui, "Frames tx/rx", &format!("{} / {}", hw.buses.frames_tx[i], hw.buses.frames_rx[i]), ACCENT_ICE);
                                kv_row(ui, "Errors / TEC", &format!("{} err · TEC {} / REC {}", hw.buses.error_frames[i], hw.buses.tec[i], hw.buses.rec[i]), if hw.buses.error_frames[i] > 0 { ACCENT_WARN } else { TEXT_MID });
                                kv_row(ui, "120R / SDA", &format!("{} · {}", if hw.buses.terminated_120_ohm[i] { "120R OK" } else { "MISSING" }, if hw.buses.i2c_sda_stuck[i] { "SDA STUCK" } else { "SDA OK" }), if !hw.buses.terminated_120_ohm[i] || hw.buses.i2c_sda_stuck[i] { ACCENT_ERR } else { ACCENT_OK });
                                if hw.buses.protocol[i] == BusProtocol::MilStd1553B {
                                    kv_row(ui, "1553B BC/RT", &format!("{} BC · {} RT · {} BM", hw.buses.mil1553_bc_words[i], hw.buses.mil1553_rt_words[i], hw.buses.mil1553_bm_words[i]), ACCENT_WARN);
                                }
                            }
                            HardwareTargetKind::Actuator if sel.index < hw.actuators.ids.len() => {
                                let i = sel.index;
                                kv_row(ui, "PWM / Current", &format!("{:.1}% · {:.2} A", hw.actuators.pwm_duty[i] * 100.0, hw.actuators.current_a[i]), TEXT_HI);
                                kv_row(ui, "T_drv / Q_drv", &format!("{:.1} K · {:.2} W", hw.actuators.driver_temp_k[i], hw.actuators.driver_heat_w[i]), ACCENT_WARN);
                                kv_row(ui, "Pos / Enc", &format!("{:+.2}° / {:+.2}°", hw.actuators.pos_rad[i].to_degrees(), hw.actuators.encoder_pos_rad[i].to_degrees()), ACCENT_ICE);
                                kv_row(ui, "I2t Foldback", &format!("{:.0}% · flags 0x{:02X}", hw.actuators.i2t_foldback_scale[i] * 100.0, hw.actuators.fault_flags[i]), if hw.actuators.fault_flags[i] != 0 { ACCENT_ERR } else { ACCENT_OK });
                            }
                            HardwareTargetKind::Valve if sel.index < hw.valves.valve_ids.len() => {
                                let i = sel.index;
                                kv_row(ui, "Pintle Pos", &format!("{:.1}% (cmd {:.0}%)", hw.valves.valve_pintle_pos[i] * 100.0, hw.valves.valve_cmd_open[i] * 100.0), TEXT_HI);
                                kv_row(ui, "Microswitch", if hw.valves.valve_microswitch_open[i] { "OPEN" } else { "CLOSED" }, if hw.valves.valve_mismatch_active[i] { ACCENT_ERR } else { ACCENT_OK });
                                kv_row(ui, "Mismatch", if hw.valves.valve_mismatch_active[i] { "ACTIVE (LIE)" } else { "NONE" }, if hw.valves.valve_mismatch_active[i] { ACCENT_ERR } else { ACCENT_OK });
                                kv_row(ui, "Coil I / T", &format!("{:.2} A · {:.1} K", hw.valves.valve_coil_current_a[i], hw.valves.valve_coil_temp_k[i]), TEXT_MID);
                            }
                            HardwareTargetKind::BurstDisc if sel.index < hw.valves.bd_ids.len() => {
                                let i = sel.index;
                                kv_row(ui, "State", if hw.valves.bd_ruptured[i] { "RUPTURED (1-SHOT)" } else { "INTACT" }, if hw.valves.bd_ruptured[i] { ACCENT_ERR } else { ACCENT_OK });
                                kv_row(ui, "P / Burst", &format!("{:.1} / {:.1} bar", hw.valves.bd_last_p_bar[i], hw.valves.bd_burst_p_bar[i]), TEXT_HI);
                            }
                            HardwareTargetKind::PyroBank if sel.index < hw.rf_pyro.bank_ids.len() => {
                                let i = sel.index;
                                kv_row(ui, "V_cap / E", &format!("{:.2} V · {:.3} J", hw.rf_pyro.bank_v_cap_v[i], hw.rf_pyro.bank_energy_j[i]), ACCENT_ICE);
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
                                kv_row(ui, "ADC / dT", &format!("{} · +{:.2} K", hw.transducers.adc_code[i], hw.transducers.self_heat_dt_k[i]), TEXT_HI);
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


/// Compact Phase 13 solar IV / BMS / SEL / TID / bus / FDIR strip under the schematic canvas.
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

    Frame::new().inner_margin(Margin::symmetric(6, 4)).show(ui, |ui| {
        ui.set_width(win_w - 2.0);
        // --- Stage 4j Avionics / Pyroshock / Radiation / FSW Badge row ---
        ui.horizontal(|ui| {
            let (fsw_badge, pyro_g, pyro_cnt) = if let Some(sys) = flight.sim.vehicle_systems() {
                (
                    sys.flight_computer.architecture_badge().to_owned(),
                    sys.sensors.imu.pyroshock_g,
                    sys.sensors.imu.pyroshock_event_count,
                )
            } else {
                ("NO FSW".to_owned(), 0.0, 0)
            };
            ui.label(egui::RichText::new("FSW").monospace().size(9.5).color(TEXT_DIM));
            ui.label(egui::RichText::new(fsw_badge).monospace().size(9.5).color(ACCENT_ICE));
            ui.add_space(10.0);
            ui.label(egui::RichText::new("PYRO PK").monospace().size(9.5).color(TEXT_DIM));
            ui.label(
                egui::RichText::new(format!("{pyro_g:.1} g  EVT CNT {pyro_cnt}"))
                    .monospace()
                    .size(9.5)
                    .color(if pyro_cnt > 0 { ACCENT_WARN } else { TEXT_HI }),
            );
            ui.add_space(10.0);
            ui.label(egui::RichText::new("RAD").monospace().size(9.5).color(TEXT_DIM));
            ui.label(
                egui::RichText::new(format!(
                    "TID {:.3} krad  SET {}  SEL {}",
                    hw.power.tid_krad, hw.power.set_event_count, hw.power.sel_event_count
                ))
                .monospace()
                .size(9.5)
                .color(if hw.power.sel_event_count > 0 { ACCENT_ERR } else if hw.power.set_event_count > 0 { ACCENT_WARN } else { TEXT_HI }),
            );
            ui.add_space(10.0);
            if mini_btn(ui, "SEL PWR CYC", false, 92.0, 16.0, opacity).clicked() {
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

        // --- Solar / BMS / Radiation row ---
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new("SOLAR").monospace().size(9.5).color(ACCENT_ICE));
            ui.add_space(4.0);
            if hw.power.pv_ids.is_empty() {
                ui.label(egui::RichText::new("no PV strings").monospace().size(9.0).color(TEXT_DIM));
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
                        .size(9.0)
                        .color(col),
                    );
                    ui.add_space(4.0);
                }
            }
        });
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new("BMS").monospace().size(9.5).color(ACCENT_ICE));
            ui.add_space(4.0);
            if hw.power.batt_ids.is_empty() {
                ui.label(egui::RichText::new("no battery groups").monospace().size(9.0).color(TEXT_DIM));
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
                            "{}:{:.2}V {:.0}% {:.0}°C{}",
                            hw.power.batt_ids[i],
                            hw.power.batt_v_group[i],
                            hw.power.batt_soc[i] * 100.0,
                            hw.power.batt_ntc_temp_k[i] - 273.15,
                            if hw.power.batt_bleed_active[i] { " BAL" } else { "" }
                        ))
                        .monospace()
                        .size(9.0)
                        .color(col),
                    );
                    ui.add_space(4.0);
                }
            }
        });

        // --- Bus stats ---
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new("BUSES").monospace().size(9.5).color(ACCENT_ICE));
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
                    .size(8.8)
                    .color(if hw.buses.error_frames[i] > 0 { ACCENT_WARN } else { pcol }),
                );
                ui.add_space(4.0);
            }
        });

        // --- Hazard-bordered FAULT INJ test-bench strip ---
        let fi_resp = Frame::NONE
            .fill(crate::theme::BG_PANEL)
            .inner_margin(Margin::symmetric(5, 3))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 3.0;
                    ui.label(
                        egui::RichText::new("FAULT INJ")
                            .monospace()
                            .size(9.5)
                            .color(crate::theme::HAZARD_YELLOW),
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
        crate::synoptics::paint_hazard_tape_border(ui.painter(), fi_resp.response.rect, 2.0);

        // --- FDIR drawer ---
        ui.horizontal(|ui| {
            let toggle = if state.fdir_drawer_open { "v FDIR Rules / Event Log" } else { "> FDIR Rules / Event Log" };
            if mini_btn(ui, toggle, state.fdir_drawer_open, 180.0, 16.0, opacity).clicked() {
                state.fdir_drawer_open = !state.fdir_drawer_open;
            }
            ui.label(
                egui::RichText::new(format!(
                    "{} rules · {} trips · queue {}",
                    hw.fdir.ids.len(),
                    hw.fdir.trip_count.iter().sum::<u32>(),
                    hw.fdir.event_queue.len
                ))
                .monospace()
                .size(11.0)
                .color(TEXT_MID),
            );
        });
        if state.fdir_drawer_open {
            Frame::NONE
                .fill(crate::theme::BG_PANEL)
                .inner_margin(Margin::symmetric(5, 3))
                .show(ui, |ui| {
            egui::ScrollArea::vertical()
                .max_height(68.0)
                .show(ui, |ui| {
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
                                    "{}  trips={}  {}",
                                    hw.fdir.names[i],
                                    hw.fdir.trip_count[i],
                                    if active { "ACTIVE" } else if inh { "INHIB" } else if !en { "OFF" } else if armed { "ARMED" } else { "SAFE" }
                                ))
                                .monospace()
                                .size(8.8)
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
                        ui.label(egui::RichText::new("Recent FDIR events:").monospace().size(8.8).color(TEXT_DIM));
                        for e in hw.fdir.event_queue.entries.iter().take(hw.fdir.event_queue.len as usize) {
                            let name = hw.fdir.names.get(e.rule_idx as usize).map(|s| s.as_str()).unwrap_or("?");
                            ui.label(
                                egui::RichText::new(format!("  #{name} -> {:?}", e.action))
                                    .monospace()
                                    .size(8.5)
                                    .color(ACCENT_WARN),
                            );
                        }
                    }
                });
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
