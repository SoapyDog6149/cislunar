//! Standards-compliant zero-alloc vector symbol library (ISA-5.1 / ISO 14617 / IEEE 315 /
//! IEC 60617 / Avionics / RF) drawn strictly via `egui::Painter` with pixel-snapped hairlines.

use egui::{Align2, Color32, CornerRadius, FontId, Painter, Pos2, Rect, Stroke, StrokeKind, Vec2};
use sim::schematics::{CrossingHop, LineClass, SymbolKind};

use crate::theme::{
    ACT_CYAN, BG_PANEL, BG_VOID, BORDER_HAIRLINE, BORDER_STRONG, CAUT_AMBER, DIM_NEUTRAL,
    INHIB_MAGENTA, LABEL_WHITE, NOM_GREEN, TEXT_SECONDARY, WARN_RED, XX_AMBER,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SymbolState {
    NominalIdle,
    ActiveFlow,
    Closed,
    Open,
    InTransit,
    Tripped,
    Short,
    Failed,
    Degraded,
    Chatter,
    FreezeLock,
    Unpowered,
    InvalidXX,
    CmdSwMismatch,
}

impl SymbolState {
    pub const ALL: [SymbolState; 14] = [
        SymbolState::NominalIdle,
        SymbolState::ActiveFlow,
        SymbolState::Closed,
        SymbolState::Open,
        SymbolState::InTransit,
        SymbolState::Tripped,
        SymbolState::Short,
        SymbolState::Failed,
        SymbolState::Degraded,
        SymbolState::Chatter,
        SymbolState::FreezeLock,
        SymbolState::Unpowered,
        SymbolState::InvalidXX,
        SymbolState::CmdSwMismatch,
    ];
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StrokeStyle {
    Solid,
    Heavy,
    Dashed,
    Dotted,
    Double,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StateGlyph {
    None,
    Arrow,
    Bar,
    HollowCircle,
    HalfDiamond,
    CrossX,
    Lightning,
    ExclamTri,
    Diamond,
    Wave,
    Snowflake,
    Slash,
    DoubleX,
    SplitMismatch,
}

#[derive(Clone, Copy, Debug)]
pub struct SymbolStyle {
    pub stroke: Color32,
    pub fill: Color32,
    pub text: Color32,
    pub stroke_style: StrokeStyle,
    pub width: f32,
    pub badge: &'static str,
    pub glyph: StateGlyph,
}

/// Every `SymbolState` maps to a UNIQUE combination of `(stroke_style, badge, glyph)` — strictly
/// colorblind-safe (protanopia / deuteranopia distinguishable without relying on hue).
pub const fn state_style(s: SymbolState) -> SymbolStyle {
    match s {
        SymbolState::NominalIdle => SymbolStyle {
            stroke: BORDER_STRONG,
            fill: BG_PANEL,
            text: LABEL_WHITE,
            stroke_style: StrokeStyle::Solid,
            width: 1.0,
            badge: "NOM",
            glyph: StateGlyph::None,
        },
        SymbolState::ActiveFlow => SymbolStyle {
            stroke: NOM_GREEN,
            fill: Color32::from_rgb(0x11, 0x22, 0x1D),
            text: LABEL_WHITE,
            stroke_style: StrokeStyle::Heavy,
            width: 1.6,
            badge: "ACTV",
            glyph: StateGlyph::Arrow,
        },
        SymbolState::Closed => SymbolStyle {
            stroke: TEXT_SECONDARY,
            fill: Color32::from_rgb(0x1E, 0x27, 0x33),
            text: TEXT_SECONDARY,
            stroke_style: StrokeStyle::Solid,
            width: 1.2,
            badge: "CLSD",
            glyph: StateGlyph::Bar,
        },
        SymbolState::Open => SymbolStyle {
            stroke: NOM_GREEN,
            fill: BG_VOID,
            text: LABEL_WHITE,
            stroke_style: StrokeStyle::Solid,
            width: 1.2,
            badge: "OPEN",
            glyph: StateGlyph::HollowCircle,
        },
        SymbolState::InTransit => SymbolStyle {
            stroke: ACT_CYAN,
            fill: Color32::from_rgb(0x11, 0x20, 0x2B),
            text: ACT_CYAN,
            stroke_style: StrokeStyle::Dashed,
            width: 1.3,
            badge: "TRNS",
            glyph: StateGlyph::HalfDiamond,
        },
        SymbolState::Tripped => SymbolStyle {
            stroke: WARN_RED,
            fill: Color32::from_rgb(0x2B, 0x13, 0x15),
            text: WARN_RED,
            stroke_style: StrokeStyle::Heavy,
            width: 1.7,
            badge: "TRIP",
            glyph: StateGlyph::CrossX,
        },
        SymbolState::Short => SymbolStyle {
            stroke: WARN_RED,
            fill: Color32::from_rgb(0x30, 0x11, 0x14),
            text: WARN_RED,
            stroke_style: StrokeStyle::Double,
            width: 1.6,
            badge: "SHRT",
            glyph: StateGlyph::Lightning,
        },
        SymbolState::Failed => SymbolStyle {
            stroke: WARN_RED,
            fill: Color32::from_rgb(0x2C, 0x12, 0x14),
            text: WARN_RED,
            stroke_style: StrokeStyle::Heavy,
            width: 1.8,
            badge: "FAIL",
            glyph: StateGlyph::ExclamTri,
        },
        SymbolState::Degraded => SymbolStyle {
            stroke: CAUT_AMBER,
            fill: Color32::from_rgb(0x24, 0x1E, 0x10),
            text: CAUT_AMBER,
            stroke_style: StrokeStyle::Dashed,
            width: 1.3,
            badge: "DEGR",
            glyph: StateGlyph::Diamond,
        },
        SymbolState::Chatter => SymbolStyle {
            stroke: CAUT_AMBER,
            fill: Color32::from_rgb(0x24, 0x1D, 0x0F),
            text: CAUT_AMBER,
            stroke_style: StrokeStyle::Dotted,
            width: 1.3,
            badge: "CHAT",
            glyph: StateGlyph::Wave,
        },
        SymbolState::FreezeLock => SymbolStyle {
            stroke: ACT_CYAN,
            fill: Color32::from_rgb(0x10, 0x1E, 0x29),
            text: ACT_CYAN,
            stroke_style: StrokeStyle::Double,
            width: 1.4,
            badge: "FRZ",
            glyph: StateGlyph::Snowflake,
        },
        SymbolState::Unpowered => SymbolStyle {
            stroke: DIM_NEUTRAL,
            fill: BG_VOID,
            text: DIM_NEUTRAL,
            stroke_style: StrokeStyle::Dashed,
            width: 1.0,
            badge: "UNPW",
            glyph: StateGlyph::Slash,
        },
        SymbolState::InvalidXX => SymbolStyle {
            stroke: XX_AMBER,
            fill: BG_VOID,
            text: XX_AMBER,
            stroke_style: StrokeStyle::Dotted,
            width: 1.3,
            badge: "XX",
            glyph: StateGlyph::DoubleX,
        },
        SymbolState::CmdSwMismatch => SymbolStyle {
            stroke: CAUT_AMBER,
            fill: Color32::from_rgb(0x26, 0x1F, 0x10),
            text: CAUT_AMBER,
            stroke_style: StrokeStyle::Heavy,
            width: 1.5,
            badge: "C!=S",
            glyph: StateGlyph::SplitMismatch,
        },
    }
}

/// Pixel-snap a logical coordinate to crisp 1 px physical pixel centers.
#[inline]
pub fn snap(v: f32, ppp: f32) -> f32 {
    let p = ppp.max(1.0);
    ((v * p).round() + 0.5) / p
}

#[inline]
pub fn snap_pos(p: Pos2, ppp: f32) -> Pos2 {
    Pos2::new(snap(p.x, ppp), snap(p.y, ppp))
}

#[inline]
pub fn snap_rect(r: Rect, ppp: f32) -> Rect {
    Rect::from_min_max(snap_pos(r.min, ppp), snap_pos(r.max, ppp))
}

pub const fn line_class_color(lc: LineClass) -> Color32 {
    match lc {
        LineClass::Lox => ACT_CYAN,
        LineClass::Lch4 => NOM_GREEN,
        LineClass::GHe => TEXT_SECONDARY,
        LineClass::Vent => DIM_NEUTRAL,
        LineClass::Signal => DIM_NEUTRAL,
        LineClass::Pwr28v => Color32::from_rgb(0x84, 0xA2, 0xC2), // 28V steel-blue
        LineClass::Pwr12v => ACT_CYAN,                            // 12V cyan
        LineClass::Pwr5v => NOM_GREEN,                            // 5V green
        LineClass::Pwr3v3 => TEXT_SECONDARY,                      // 3.3V neutral slate
        LineClass::Pwr15v => Color32::from_rgb(0x7F, 0xA4, 0xBA),
        LineClass::DataCan => Color32::from_rgb(0x6C, 0xB2, 0xD6),
        LineClass::DataSpw => LABEL_WHITE,
        LineClass::DataI2c => Color32::from_rgb(0x70, 0x92, 0xB6),
        LineClass::DataSpi => NOM_GREEN,
        LineClass::DataRs422 => DIM_NEUTRAL,
        LineClass::DataTsn => ACT_CYAN,
        LineClass::RfCoax => TEXT_SECONDARY,
        LineClass::RfBeam => ACT_CYAN,
        LineClass::Pyro => CAUT_AMBER,
    }
}

pub fn line_class_dash(lc: LineClass) -> Option<(f32, f32)> {
    match lc {
        LineClass::Signal => Some((3.0, 2.5)),
        LineClass::Vent => Some((5.0, 3.0)),
        LineClass::RfBeam => Some((6.0, 3.5)),
        LineClass::DataI2c => Some((4.0, 2.0)),
        LineClass::DataRs422 => Some((6.0, 2.5)),
        _ => None,
    }
}

pub fn draw_styled_rect(painter: &Painter, r: Rect, style: SymbolStyle, radius: u8) {
    let cr = CornerRadius::same(radius);
    painter.rect_filled(r, cr, style.fill);
    match style.stroke_style {
        StrokeStyle::Solid | StrokeStyle::Heavy => {
            painter.rect_stroke(r, cr, Stroke::new(style.width, style.stroke), StrokeKind::Inside);
        }
        StrokeStyle::Double => {
            painter.rect_stroke(r, cr, Stroke::new(1.0, style.stroke), StrokeKind::Inside);
            let inner = r.shrink(2.5);
            if inner.width() > 2.0 && inner.height() > 2.0 {
                painter.rect_stroke(inner, CornerRadius::ZERO, Stroke::new(1.0, style.stroke), StrokeKind::Inside);
            }
        }
        StrokeStyle::Dashed => {
            draw_dashed_seg(painter, r.left_top(), r.right_top(), Stroke::new(style.width, style.stroke), 4.0, 2.5);
            draw_dashed_seg(painter, r.right_top(), r.right_bottom(), Stroke::new(style.width, style.stroke), 4.0, 2.5);
            draw_dashed_seg(painter, r.right_bottom(), r.left_bottom(), Stroke::new(style.width, style.stroke), 4.0, 2.5);
            draw_dashed_seg(painter, r.left_bottom(), r.left_top(), Stroke::new(style.width, style.stroke), 4.0, 2.5);
        }
        StrokeStyle::Dotted => {
            draw_dashed_seg(painter, r.left_top(), r.right_top(), Stroke::new(style.width, style.stroke), 1.8, 2.5);
            draw_dashed_seg(painter, r.right_top(), r.right_bottom(), Stroke::new(style.width, style.stroke), 1.8, 2.5);
            draw_dashed_seg(painter, r.right_bottom(), r.left_bottom(), Stroke::new(style.width, style.stroke), 1.8, 2.5);
            draw_dashed_seg(painter, r.left_bottom(), r.left_top(), Stroke::new(style.width, style.stroke), 1.8, 2.5);
        }
    }
}

pub fn draw_dashed_seg(painter: &Painter, a: Pos2, b: Pos2, stroke: Stroke, dash: f32, gap: f32) {
    let delta = b - a;
    let len = delta.length();
    if len < 0.25 {
        return;
    }
    let dir = delta / len;
    let step = (dash + gap).max(1.0);
    let mut t = 0.0_f32;
    while t < len {
        let t2 = (t + dash).min(len);
        painter.line_segment([a + dir * t, a + dir * t2], stroke);
        t += step;
    }
}

/// Zero-alloc subtle thermal ramp for the 24-ring VR900 Rao bell wall.
pub fn nozzle_ring_color(temp_k: f32) -> Color32 {
    if !temp_k.is_finite() {
        return BORDER_STRONG;
    }
    if temp_k < 400.0 {
        Color32::from_rgb(0x28, 0x33, 0x42) // cold Inconel/Nb
    } else if temp_k < 700.0 {
        let t = ((temp_k - 400.0) / 300.0).clamp(0.0, 1.0);
        lerp_rgb(0x28, 0x33, 0x42, 0x62, 0x4C, 0x3A, t)
    } else if temp_k < 1050.0 {
        let t = ((temp_k - 700.0) / 350.0).clamp(0.0, 1.0);
        lerp_rgb(0x62, 0x4C, 0x3A, 0xB8, 0x6E, 0x26, t)
    } else if temp_k < 1400.0 {
        let t = ((temp_k - 1050.0) / 350.0).clamp(0.0, 1.0);
        lerp_rgb(0xB8, 0x6E, 0x26, 0xEC, 0x9C, 0x36, t)
    } else {
        let t = ((temp_k - 1400.0) / 350.0).clamp(0.0, 1.0);
        lerp_rgb(0xEC, 0x9C, 0x36, 0xFF, 0x5C, 0x5C, t)
    }
}

#[inline]
fn lerp_rgb(r0: u8, g0: u8, b0: u8, r1: u8, g1: u8, b1: u8, t: f32) -> Color32 {
    let f = |a: u8, b: u8| -> u8 { (a as f32 + (b as f32 - a as f32) * t).round() as u8 };
    Color32::from_rgb(f(r0, r1), f(g0, g1), f(b0, b1))
}

pub struct SymbolDrawInput<'a> {
    pub kind: SymbolKind,
    pub rect: Rect,
    pub orient_deg: u16,
    pub state: SymbolState,
    pub label: &'a str,
    pub line1: &'a str,
    pub line2: &'a str,
    pub fill_frac: f32,
    pub slosh_tilt: f32,
    pub slosh_phase: f32,
    pub cmd_open: Option<bool>,
    pub sw_open: Option<bool>,
    pub normally_open: bool,
    pub heater_on: bool,
    pub hazard_guarded: bool,
    pub highlighted: bool,
    pub zoom: f32,
    pub ppp: f32,
    pub nozzle_temps: &'a [f32; 24],
    pub sub_tag: &'a str,
}

fn draw_tri_stroke(p: &Painter, pts: [Pos2; 3], stroke: Stroke) {
    p.line_segment([pts[0], pts[1]], stroke);
    p.line_segment([pts[1], pts[2]], stroke);
    p.line_segment([pts[2], pts[0]], stroke);
}

fn draw_tri_fill(p: &Painter, pts: [Pos2; 3], fill: Color32, stroke: Stroke) {
    p.add(egui::Shape::convex_polygon(vec![pts[0], pts[1], pts[2]], fill, stroke));
}

fn draw_state_glyph(p: &Painter, c: Pos2, r: f32, glyph: StateGlyph, col: Color32) {
    let st = Stroke::new(1.1, col);
    match glyph {
        StateGlyph::None => {}
        StateGlyph::Arrow => {
            p.line_segment([Pos2::new(c.x - r, c.y), Pos2::new(c.x + r, c.y)], st);
            p.line_segment([Pos2::new(c.x + r * 0.2, c.y - r * 0.6), Pos2::new(c.x + r, c.y)], st);
            p.line_segment([Pos2::new(c.x + r * 0.2, c.y + r * 0.6), Pos2::new(c.x + r, c.y)], st);
        }
        StateGlyph::Bar => {
            p.line_segment([Pos2::new(c.x, c.y - r), Pos2::new(c.x, c.y + r)], Stroke::new(1.5, col));
        }
        StateGlyph::HollowCircle => {
            p.circle_stroke(c, r * 0.75, st);
        }
        StateGlyph::HalfDiamond => {
            p.line_segment([Pos2::new(c.x, c.y - r), Pos2::new(c.x + r, c.y)], st);
            p.line_segment([Pos2::new(c.x + r, c.y), Pos2::new(c.x, c.y + r)], st);
            p.line_segment([Pos2::new(c.x, c.y + r), Pos2::new(c.x, c.y - r)], st);
        }
        StateGlyph::CrossX | StateGlyph::DoubleX => {
            p.line_segment([Pos2::new(c.x - r, c.y - r), Pos2::new(c.x + r, c.y + r)], st);
            p.line_segment([Pos2::new(c.x - r, c.y + r), Pos2::new(c.x + r, c.y - r)], st);
        }
        StateGlyph::Lightning => {
            p.line_segment([Pos2::new(c.x + r * 0.3, c.y - r), Pos2::new(c.x - r * 0.4, c.y)], st);
            p.line_segment([Pos2::new(c.x - r * 0.4, c.y), Pos2::new(c.x + r * 0.4, c.y)], st);
            p.line_segment([Pos2::new(c.x + r * 0.4, c.y), Pos2::new(c.x - r * 0.3, c.y + r)], st);
        }
        StateGlyph::ExclamTri => {
            draw_tri_stroke(
                p,
                [
                    Pos2::new(c.x, c.y - r),
                    Pos2::new(c.x + r, c.y + r * 0.8),
                    Pos2::new(c.x - r, c.y + r * 0.8),
                ],
                st,
            );
        }
        StateGlyph::Diamond => {
            let pts = [
                Pos2::new(c.x, c.y - r),
                Pos2::new(c.x + r, c.y),
                Pos2::new(c.x, c.y + r),
                Pos2::new(c.x - r, c.y),
            ];
            for i in 0..4 {
                p.line_segment([pts[i], pts[(i + 1) % 4]], st);
            }
        }
        StateGlyph::Wave => {
            p.line_segment([Pos2::new(c.x - r, c.y), Pos2::new(c.x - r * 0.35, c.y - r * 0.7)], st);
            p.line_segment([Pos2::new(c.x - r * 0.35, c.y - r * 0.7), Pos2::new(c.x + r * 0.35, c.y + r * 0.7)], st);
            p.line_segment([Pos2::new(c.x + r * 0.35, c.y + r * 0.7), Pos2::new(c.x + r, c.y)], st);
        }
        StateGlyph::Snowflake => {
            p.line_segment([Pos2::new(c.x - r, c.y), Pos2::new(c.x + r, c.y)], st);
            p.line_segment([Pos2::new(c.x, c.y - r), Pos2::new(c.x, c.y + r)], st);
            p.line_segment([Pos2::new(c.x - r * 0.7, c.y - r * 0.7), Pos2::new(c.x + r * 0.7, c.y + r * 0.7)], st);
        }
        StateGlyph::Slash => {
            p.line_segment([Pos2::new(c.x - r, c.y + r), Pos2::new(c.x + r, c.y - r)], st);
        }
        StateGlyph::SplitMismatch => {
            p.line_segment([Pos2::new(c.x - r, c.y - r * 0.5), Pos2::new(c.x + r, c.y - r * 0.5)], st);
            p.line_segment([Pos2::new(c.x - r, c.y + r * 0.5), Pos2::new(c.x + r, c.y + r * 0.5)], st);
            p.line_segment([Pos2::new(c.x - r * 0.4, c.y + r), Pos2::new(c.x + r * 0.4, c.y - r)], st);
        }
    }
}

/// Paint any standardized schematic symbol into `inp.rect` (0 heap allocations in hot loops).
pub fn paint_symbol(p: &Painter, inp: &SymbolDrawInput<'_>) {
    let r = snap_rect(inp.rect, inp.ppp);
    let z = inp.zoom.clamp(0.42, 2.2);
    let mut style = state_style(inp.state);
    if inp.highlighted {
        style.stroke = ACT_CYAN;
        style.width = style.width.max(1.8);
    }
    let fs_lg = (8.8 * z).clamp(6.8, 12.0);
    let fs_md = (7.6 * z).clamp(6.2, 10.5);
    let fs_sm = (6.8 * z).clamp(5.8, 9.5);
    let c = r.center();

    if inp.hazard_guarded && !matches!(inp.kind, SymbolKind::ValvePyro | SymbolKind::PyroSquib) {
        p.rect_stroke(r.expand(2.0), CornerRadius::ZERO, Stroke::new(1.0, CAUT_AMBER.gamma_multiply(0.55)), StrokeKind::Outside);
    }

    match inp.kind {
        SymbolKind::CryoTank => {
            // Domed cutaway pressure vessel with liquid level h/R, Housner slosh tilt, and PMD screen
            let dome = (r.height() * 0.19).min(16.0 * z);
            let cr = CornerRadius::same(dome.round() as u8);
            p.rect_filled(r, cr, BG_PANEL);

            // Liquid fill zone clipped to tank inner rect
            let inner = r.shrink(1.5);
            let fill = inp.fill_frac.clamp(0.0, 1.0);
            if fill > 0.01 && inner.height() > 6.0 {
                let is_lox = inp.label.contains("LOX");
                let liq_col = if is_lox {
                    Color32::from_rgb(0x16, 0x39, 0x52)
                } else {
                    Color32::from_rgb(0x16, 0x3A, 0x30)
                };
                let surf_col = if is_lox { ACT_CYAN } else { NOM_GREEN };
                let base_y = inner.bottom() - inner.height() * fill;
                let tilt = (inp.slosh_tilt * 18.0 * z).clamp(-inner.height() * 0.22, inner.height() * 0.22);
                let wave = (inp.slosh_phase.sin() * 2.0 * z) * (inp.slosh_tilt.abs() * 6.0 + 0.1).min(1.0);
                let yl = (base_y - tilt + wave).clamp(inner.top() + 2.0, inner.bottom() - 1.0);
                let yr = (base_y + tilt - wave).clamp(inner.top() + 2.0, inner.bottom() - 1.0);
                let cp = p.with_clip_rect(inner);
                let quad = vec![
                    Pos2::new(inner.left(), yl),
                    Pos2::new(inner.right(), yr),
                    inner.right_bottom(),
                    inner.left_bottom(),
                ];
                cp.add(egui::Shape::convex_polygon(quad, liq_col, Stroke::NONE));
                cp.line_segment([Pos2::new(inner.left(), yl), Pos2::new(inner.right(), yr)], Stroke::new(1.2, surf_col));
            }
            // PMD screen mesh tick at tank outlet
            let pmd_w = (r.width() * 0.24).max(8.0);
            let pmd_y = r.bottom() - 3.5 * z;
            draw_dashed_seg(
                p,
                Pos2::new(c.x - pmd_w * 0.5, pmd_y),
                Pos2::new(c.x + pmd_w * 0.5, pmd_y),
                Stroke::new(1.0, TEXT_SECONDARY),
                2.0,
                1.5,
            );
            p.rect_stroke(r, cr, Stroke::new(style.width.max(1.2), style.stroke), StrokeKind::Inside);
            p.text(Pos2::new(c.x, r.top() + 9.0 * z), Align2::CENTER_CENTER, inp.label, FontId::monospace(fs_md), LABEL_WHITE);
            p.text(Pos2::new(c.x, c.y + 1.0 * z), Align2::CENTER_CENTER, inp.line1, FontId::monospace(fs_lg), if inp.state == SymbolState::InvalidXX { XX_AMBER } else { LABEL_WHITE });
            p.text(Pos2::new(c.x, r.bottom() - 11.0 * z), Align2::CENTER_CENTER, inp.line2, FontId::monospace(fs_sm), TEXT_SECONDARY);
        }

        SymbolKind::Copv => {
            let rad = (r.width().min(r.height()) * 0.45).round() as u8;
            let cr = CornerRadius::same(rad);
            p.rect_filled(r, cr, style.fill);
            // Cross-hatch composite overwrap indicator (2 subtle hairlines)
            let ov_col = BORDER_HAIRLINE.gamma_multiply(0.75);
            p.line_segment([Pos2::new(r.left() + 6.0 * z, r.top() + 14.0 * z), Pos2::new(r.right() - 6.0 * z, r.bottom() - 14.0 * z)], Stroke::new(0.8, ov_col));
            p.line_segment([Pos2::new(r.right() - 6.0 * z, r.top() + 14.0 * z), Pos2::new(r.left() + 6.0 * z, r.bottom() - 14.0 * z)], Stroke::new(0.8, ov_col));
            p.rect_stroke(r, cr, Stroke::new(style.width.max(1.2), style.stroke), StrokeKind::Inside);
            p.text(Pos2::new(c.x, r.top() + 12.0 * z), Align2::CENTER_CENTER, inp.label, FontId::monospace(fs_sm), ACT_CYAN);
            p.text(Pos2::new(c.x, c.y + 1.0 * z), Align2::CENTER_CENTER, inp.line1, FontId::monospace(fs_lg), LABEL_WHITE);
            p.text(Pos2::new(c.x, r.bottom() - 12.0 * z), Align2::CENTER_CENTER, inp.line2, FontId::monospace(fs_sm), TEXT_SECONDARY);
        }

        SymbolKind::ValveSolenoid
        | SymbolKind::ValveMotor
        | SymbolKind::ValveLatch
        | SymbolKind::ValvePyro => {
            let vert = inp.orient_deg == 90 || inp.orient_deg == 270;
            let hw = (if vert { r.height() } else { r.width() }) * 0.36;
            let hh = (if vert { r.width() } else { r.height() }) * 0.34;
            let open = inp.sw_open.unwrap_or(inp.normally_open);
            let mismatch = inp.state == SymbolState::CmdSwMismatch;
            let tri_fill = if mismatch {
                CAUT_AMBER.gamma_multiply(0.35)
            } else if open {
                BG_VOID
            } else {
                TEXT_SECONDARY.gamma_multiply(0.75)
            };
            let v_col = style.stroke;
            if vert {
                draw_tri_fill(p, [Pos2::new(c.x - hh, c.y - hw), Pos2::new(c.x + hh, c.y - hw), c], tri_fill, Stroke::new(1.2, v_col));
                draw_tri_fill(p, [Pos2::new(c.x - hh, c.y + hw), Pos2::new(c.x + hh, c.y + hw), c], tri_fill, Stroke::new(1.2, v_col));
            } else {
                draw_tri_fill(p, [Pos2::new(c.x - hw, c.y - hh), Pos2::new(c.x - hw, c.y + hh), c], tri_fill, Stroke::new(1.2, v_col));
                draw_tri_fill(p, [Pos2::new(c.x + hw, c.y - hh), Pos2::new(c.x + hw, c.y + hh), c], tri_fill, Stroke::new(1.2, v_col));
            }
            if !open && !mismatch {
                let bar_r = hw.max(hh) * 0.7;
                if vert {
                    p.line_segment([Pos2::new(c.x - bar_r, c.y), Pos2::new(c.x + bar_r, c.y)], Stroke::new(1.5, LABEL_WHITE));
                } else {
                    p.line_segment([Pos2::new(c.x, c.y - bar_r), Pos2::new(c.x, c.y + bar_r)], Stroke::new(1.5, LABEL_WHITE));
                }
            }
            if mismatch {
                p.line_segment([Pos2::new(c.x - hw, c.y - hh), Pos2::new(c.x + hw, c.y + hh)], Stroke::new(1.4, CAUT_AMBER));
            }
            // Actuator box (S/M/L/P) mounted perpendicular to flow axis
            let act_tag = match inp.kind {
                SymbolKind::ValveSolenoid => "S",
                SymbolKind::ValveMotor => "M",
                SymbolKind::ValveLatch => "L",
                _ => "P",
            };
            let act_c = if vert {
                Pos2::new(c.x - hh - 6.0 * z, c.y)
            } else {
                Pos2::new(c.x, c.y - hh - 6.0 * z)
            };
            p.line_segment([c, act_c], Stroke::new(1.0, v_col));
            let ar = Rect::from_center_size(act_c, Vec2::splat(9.0 * z));
            p.rect_filled(ar, CornerRadius::ZERO, if inp.kind == SymbolKind::ValvePyro { Color32::from_rgb(0x28, 0x20, 0x0E) } else { BG_PANEL });
            p.rect_stroke(ar, CornerRadius::ZERO, Stroke::new(1.0, if inp.kind == SymbolKind::ValvePyro { CAUT_AMBER } else { v_col }), StrokeKind::Inside);
            p.text(ar.center(), Align2::CENTER_CENTER, act_tag, FontId::monospace(fs_sm), if inp.kind == SymbolKind::ValvePyro { CAUT_AMBER } else { LABEL_WHITE });

            // Label + per-valve live CMD/SW indicators right beside the valve (with dark pill backing)
            let lbl_pos = if vert {
                Pos2::new(r.right() + 3.0 * z, c.y - 4.0 * z)
            } else {
                Pos2::new(c.x, r.bottom() + 4.0 * z)
            };
            let align = if vert { Align2::LEFT_CENTER } else { Align2::CENTER_TOP };
            let pill_bg = BG_VOID.gamma_multiply(0.86);
            let lg = p.layout_no_wrap(inp.label.to_owned(), FontId::monospace(fs_sm), LABEL_WHITE);
            let lrect = align.anchor_size(lbl_pos, lg.size()).expand2(Vec2::new(2.0 * z, 0.8 * z));
            p.rect_filled(lrect, CornerRadius::same(1), pill_bg);
            p.galley(lrect.center() - lg.size() * 0.5, lg, LABEL_WHITE);
            if inp.cmd_open.is_some() || inp.sw_open.is_some() {
                let pip_str = match (inp.cmd_open, inp.sw_open) {
                    (Some(true), Some(true)) => "C:O S:O",
                    (Some(true), Some(false)) => "C:O S:C",
                    (Some(false), Some(true)) => "C:C S:O",
                    (Some(false), Some(false)) => "C:C S:C",
                    (Some(true), None) => "C:O S:-",
                    (Some(false), None) => "C:C S:-",
                    (None, Some(true)) => "C:- S:O",
                    (None, Some(false)) => "C:- S:C",
                    (None, None) => "C:- S:-",
                };
                let pip_col = if mismatch { CAUT_AMBER } else if open { NOM_GREEN } else { DIM_NEUTRAL };
                let pip_pos = if vert {
                    Pos2::new(r.right() + 3.0 * z, c.y + 4.5 * z)
                } else {
                    Pos2::new(c.x, r.bottom() + 12.0 * z)
                };
                let pg = p.layout_no_wrap(pip_str.to_owned(), FontId::monospace(fs_sm * 0.92), pip_col);
                let prect = align.anchor_size(pip_pos, pg.size()).expand2(Vec2::new(2.0 * z, 0.8 * z));
                p.rect_filled(prect, CornerRadius::same(1), pill_bg);
                p.galley(prect.center() - pg.size() * 0.5, pg, pip_col);
            }
            if inp.heater_on {
                p.text(Pos2::new(r.left() - 2.0 * z, r.top() + 2.0 * z), Align2::RIGHT_TOP, "HT", FontId::monospace(fs_sm * 0.85), ACT_CYAN);
            }
        }

        SymbolKind::CheckValve => {
            let vert = inp.orient_deg == 90 || inp.orient_deg == 270;
            let sz = r.height().min(r.width()) * 0.36;
            let col = if inp.state == SymbolState::Chatter { CAUT_AMBER } else { style.stroke };
            p.rect_filled(r, CornerRadius::ZERO, BG_VOID);
            if vert {
                draw_tri_fill(p, [Pos2::new(c.x - sz, c.y - sz), Pos2::new(c.x + sz, c.y - sz), Pos2::new(c.x, c.y + sz * 0.7)], BG_PANEL, Stroke::new(1.1, col));
                p.line_segment([Pos2::new(c.x - sz, c.y + sz * 0.8), Pos2::new(c.x + sz, c.y + sz * 0.8)], Stroke::new(1.4, col));
            } else {
                draw_tri_fill(p, [Pos2::new(c.x - sz, c.y - sz), Pos2::new(c.x - sz, c.y + sz), Pos2::new(c.x + sz * 0.7, c.y)], BG_PANEL, Stroke::new(1.1, col));
                p.line_segment([Pos2::new(c.x + sz * 0.8, c.y - sz), Pos2::new(c.x + sz * 0.8, c.y + sz)], Stroke::new(1.4, col));
            }
            let lg = p.layout_no_wrap(inp.label.to_owned(), FontId::monospace(fs_sm * 0.90), TEXT_SECONDARY);
            let lr = Align2::LEFT_CENTER.anchor_size(Pos2::new(r.right() + 5.5 * z, c.y), lg.size()).expand2(Vec2::new(2.5 * z, 1.2 * z));
            p.rect_filled(lr, CornerRadius::same(1), BG_VOID.gamma_multiply(0.88));
            p.galley(lr.center() - lg.size() * 0.5, lg, TEXT_SECONDARY);
        }

        SymbolKind::PressureRegulator => {
            // ISA-5.1 bowtie + spring-loaded reducing diaphragm dome + live JT outlet temp
            let sz = 7.6 * z;
            draw_tri_fill(p, [Pos2::new(c.x - sz, c.y - sz * 0.7), Pos2::new(c.x - sz, c.y + sz * 0.7), c], BG_PANEL, Stroke::new(1.2, style.stroke));
            draw_tri_fill(p, [Pos2::new(c.x + sz, c.y - sz * 0.7), Pos2::new(c.x + sz, c.y + sz * 0.7), c], BG_PANEL, Stroke::new(1.2, style.stroke));
            let cap_c = Pos2::new(c.x, c.y - sz * 0.95);
            p.line_segment([c, cap_c], Stroke::new(1.0, style.stroke));
            // Diaphragm semicircle
            p.circle_stroke(cap_c, 4.2 * z, Stroke::new(1.1, ACT_CYAN));
            let pill_bg = BG_VOID.gamma_multiply(0.88);
            let l1g = p.layout_no_wrap(inp.line1.to_owned(), FontId::monospace(fs_sm * 0.90), ACT_CYAN);
            let l1r = Align2::CENTER_TOP.anchor_size(Pos2::new(c.x, r.bottom() + 6.0 * z), l1g.size()).expand2(Vec2::new(2.5 * z, 1.2 * z));
            p.rect_filled(l1r, CornerRadius::same(1), pill_bg);
            p.galley(l1r.center() - l1g.size() * 0.5, l1g, ACT_CYAN);
            let lg = p.layout_no_wrap(inp.label.to_owned(), FontId::monospace(fs_sm * 0.90), LABEL_WHITE);
            let lr = Align2::LEFT_CENTER.anchor_size(Pos2::new(r.right() + 6.0 * z, c.y), lg.size()).expand2(Vec2::new(2.5 * z, 1.2 * z));
            p.rect_filled(lr, CornerRadius::same(1), pill_bg);
            p.galley(lr.center() - lg.size() * 0.5, lg, LABEL_WHITE);
        }

        SymbolKind::ReliefValvePrv => {
            // Angled spring relief valve pointing up toward overboard vent
            let sz = 7.2 * z;
            draw_tri_fill(p, [Pos2::new(c.x - sz, c.y + sz), Pos2::new(c.x + sz, c.y + sz), c], if inp.state == SymbolState::ActiveFlow { CAUT_AMBER } else { BG_PANEL }, Stroke::new(1.1, style.stroke));
            draw_tri_fill(p, [Pos2::new(c.x - sz * 0.8, c.y - sz), Pos2::new(c.x + sz * 0.8, c.y - sz), c], BG_VOID, Stroke::new(1.1, style.stroke));
            // Tiny spring zigzag left side
            let sx = c.x - sz - 3.5 * z;
            p.line_segment([Pos2::new(sx, c.y - 4.0 * z), Pos2::new(sx + 2.5 * z, c.y - 1.5 * z)], Stroke::new(0.9, style.stroke));
            p.line_segment([Pos2::new(sx + 2.5 * z, c.y - 1.5 * z), Pos2::new(sx, c.y + 1.5 * z)], Stroke::new(0.9, style.stroke));
            let lg = p.layout_no_wrap(inp.label.to_owned(), FontId::monospace(fs_sm * 0.90), TEXT_SECONDARY);
            let lr = Align2::LEFT_CENTER.anchor_size(Pos2::new(r.right() + 5.5 * z, c.y), lg.size()).expand2(Vec2::new(2.5 * z, 1.2 * z));
            p.rect_filled(lr, CornerRadius::same(1), BG_VOID.gamma_multiply(0.88));
            p.galley(lr.center() - lg.size() * 0.5, lg, TEXT_SECONDARY);
        }

        SymbolKind::BurstDisc => {
            let col = if matches!(inp.state, SymbolState::Failed | SymbolState::Tripped) { WARN_RED } else { style.stroke };
            p.rect_filled(r, CornerRadius::ZERO, BG_VOID);
            p.line_segment([Pos2::new(r.left() + 3.0 * z, r.top() + 2.0 * z), Pos2::new(r.right() - 3.0 * z, r.top() + 2.0 * z)], Stroke::new(1.3, col));
            p.line_segment([Pos2::new(r.left() + 3.0 * z, r.bottom() - 2.0 * z), Pos2::new(r.right() - 3.0 * z, r.bottom() - 2.0 * z)], Stroke::new(1.3, col));
            if matches!(inp.state, SymbolState::Failed | SymbolState::Tripped) {
                p.line_segment([Pos2::new(r.left() + 4.0 * z, c.y), Pos2::new(c.x - 2.0 * z, c.y - 3.0 * z)], Stroke::new(1.2, WARN_RED));
                p.line_segment([Pos2::new(c.x + 2.0 * z, c.y + 3.0 * z), Pos2::new(r.right() - 4.0 * z, c.y)], Stroke::new(1.2, WARN_RED));
            } else {
                draw_dashed_seg(p, Pos2::new(r.left() + 3.0 * z, c.y), Pos2::new(r.right() - 3.0 * z, c.y), Stroke::new(1.2, col), 2.5, 2.0);
            }
            let lg = p.layout_no_wrap(inp.label.to_owned(), FontId::monospace(fs_sm * 0.90), col);
            let lr = Align2::RIGHT_CENTER.anchor_size(Pos2::new(r.left() - 5.5 * z, c.y), lg.size()).expand2(Vec2::new(2.0 * z, 1.0 * z));
            p.rect_filled(lr, CornerRadius::same(1), BG_VOID.gamma_multiply(0.88));
            p.galley(lr.center() - lg.size() * 0.5, lg, col);
        }

        SymbolKind::Filter => {
            let d = 9.0 * z;
            let pts = [
                Pos2::new(c.x, c.y - d),
                Pos2::new(c.x + d, c.y),
                Pos2::new(c.x, c.y + d),
                Pos2::new(c.x - d, c.y),
            ];
            for i in 0..4 {
                p.line_segment([pts[i], pts[(i + 1) % 4]], Stroke::new(1.1, style.stroke));
            }
            draw_dashed_seg(p, Pos2::new(c.x - d + 2.0, c.y), Pos2::new(c.x + d - 2.0, c.y), Stroke::new(1.0, style.stroke), 2.0, 1.5);
            p.text(Pos2::new(r.right() + 4.0 * z, c.y), Align2::LEFT_CENTER, inp.label, FontId::monospace(fs_sm * 0.88), TEXT_SECONDARY);
        }

        SymbolKind::HeatExchanger => {
            let rad = r.width().min(r.height()) * 0.44;
            p.circle_filled(c, rad, BG_PANEL);
            p.circle_stroke(c, rad, Stroke::new(1.1, style.stroke));
            // Coil zigzag
            p.line_segment([Pos2::new(c.x - rad * 0.65, c.y), Pos2::new(c.x - rad * 0.2, c.y - rad * 0.45)], Stroke::new(1.1, ACT_CYAN));
            p.line_segment([Pos2::new(c.x - rad * 0.2, c.y - rad * 0.45), Pos2::new(c.x + rad * 0.2, c.y + rad * 0.45)], Stroke::new(1.1, ACT_CYAN));
            p.line_segment([Pos2::new(c.x + rad * 0.2, c.y + rad * 0.45), Pos2::new(c.x + rad * 0.65, c.y)], Stroke::new(1.1, ACT_CYAN));
            p.text(Pos2::new(c.x, r.top() - 3.0 * z), Align2::CENTER_BOTTOM, inp.label, FontId::monospace(fs_sm * 0.88), TEXT_SECONDARY);
        }

        SymbolKind::RocketEngine => {
            // Smooth Rao-contour bell displaying subtle live 24-ring NozzleThermalState gradient
            let ch_top = r.top() + 2.0 * z;
            let th_y = r.top() + r.height() * 0.26;
            let exit_y = r.bottom() - 2.0 * z;
            let ch_w = r.width() * 0.16;
            let th_w = r.width() * 0.095;
            let ex_w = r.width() * 0.42;

            // Render 12 paired thermal bands (averaging pairs of the 24 rings)
            for b in 0..12usize {
                let s0 = b as f32 / 12.0;
                let s1 = (b + 1) as f32 / 12.0;
                let t_avg = 0.5 * (inp.nozzle_temps[b * 2] + inp.nozzle_temps[(b * 2 + 1).min(23)]);
                let band_col = nozzle_ring_color(t_avg);
                let hw_of = |s: f32| -> f32 {
                    if s < 0.22 {
                        let u = s / 0.22;
                        ch_w + (th_w - ch_w) * u
                    } else {
                        let u = (s - 0.22) / 0.78;
                        th_w + (ex_w - th_w) * (1.0 - (1.0 - u).powf(1.65))
                    }
                };
                let y0 = ch_top + (exit_y - ch_top) * s0;
                let y1 = ch_top + (exit_y - ch_top) * s1;
                let w0 = hw_of(s0);
                let w1 = hw_of(s1);
                let quad = vec![
                    Pos2::new(c.x - w0, y0),
                    Pos2::new(c.x + w0, y0),
                    Pos2::new(c.x + w1, y1),
                    Pos2::new(c.x - w1, y1),
                ];
                p.add(egui::Shape::convex_polygon(quad, band_col, Stroke::NONE));
            }
            // Rao contour outer border (left & right 7-point profile)
            for side in [-1.0_f32, 1.0_f32] {
                let pts = [
                    Pos2::new(c.x + side * ch_w, ch_top),
                    Pos2::new(c.x + side * th_w, th_y),
                    Pos2::new(c.x + side * (th_w + (ex_w - th_w) * 0.34), th_y + (exit_y - th_y) * 0.22),
                    Pos2::new(c.x + side * (th_w + (ex_w - th_w) * 0.65), th_y + (exit_y - th_y) * 0.50),
                    Pos2::new(c.x + side * (th_w + (ex_w - th_w) * 0.87), th_y + (exit_y - th_y) * 0.76),
                    Pos2::new(c.x + side * ex_w, exit_y),
                ];
                for seg in pts.windows(2) {
                    p.line_segment([seg[0], seg[1]], Stroke::new(1.2, style.stroke));
                }
            }
            p.line_segment([Pos2::new(c.x - ch_w, ch_top), Pos2::new(c.x + ch_w, ch_top)], Stroke::new(1.2, style.stroke));
            p.line_segment([Pos2::new(c.x - ex_w, exit_y), Pos2::new(c.x + ex_w, exit_y)], Stroke::new(1.2, style.stroke));
            let pill_bg = BG_VOID.gamma_multiply(0.86);
            let lbl_g = p.layout_no_wrap(inp.label.to_owned(), FontId::monospace(fs_sm), LABEL_WHITE);
            let lbl_pos = Pos2::new(c.x, c.y + 4.0 * z);
            let lbl_bg = Rect::from_center_size(lbl_pos, lbl_g.size() + Vec2::new(6.0 * z, 2.0 * z));
            p.rect_filled(lbl_bg, CornerRadius::same(2), pill_bg);
            p.galley(lbl_bg.center() - lbl_g.size() * 0.5, lbl_g, LABEL_WHITE);
            let l1_g = p.layout_no_wrap(inp.line1.to_owned(), FontId::monospace(fs_sm * 0.92), LABEL_WHITE);
            let l1_pos = Pos2::new(c.x, exit_y - 9.0 * z);
            let l1_bg = Rect::from_center_size(l1_pos, l1_g.size() + Vec2::new(6.0 * z, 2.0 * z));
            p.rect_filled(l1_bg, CornerRadius::same(2), pill_bg);
            p.galley(l1_bg.center() - l1_g.size() * 0.5, l1_g, LABEL_WHITE);
        }

        SymbolKind::RcsQuad => {
            draw_styled_rect(p, r, style, 2);
            // 4 miniature outward nozzle cones on corners
            let ns = 4.0 * z;
            for (ox, oy) in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
                let p_c = Pos2::new(c.x + ox * (r.width() * 0.36), c.y + oy * (r.height() * 0.28));
                draw_tri_stroke(
                    p,
                    [p_c, Pos2::new(p_c.x + ox * ns, p_c.y - ns * 0.45), Pos2::new(p_c.x + ox * ns, p_c.y + ns * 0.45)],
                    Stroke::new(0.9, style.stroke),
                );
            }
            p.text(Pos2::new(c.x, r.top() + 11.0 * z), Align2::CENTER_CENTER, inp.label, FontId::monospace(fs_md), LABEL_WHITE);
            p.text(Pos2::new(c.x, r.bottom() - 10.0 * z), Align2::CENTER_CENTER, inp.line1, FontId::monospace(fs_sm * 0.9), style.text);
        }

        SymbolKind::InstrumentBubble => {
            let rad = (r.width().min(r.height()) * 0.52).max(11.5 * z);
            p.circle_filled(c, rad, BG_PANEL);
            p.circle_stroke(c, rad, Stroke::new(1.0, style.stroke));
            // ISA-5.1 horizontal center bar slightly inset so tag & value have crisp breathing room
            p.line_segment(
                [Pos2::new(c.x - rad + 2.0 * z, c.y), Pos2::new(c.x + rad - 2.0 * z, c.y)],
                Stroke::new(0.7, style.stroke.gamma_multiply(0.8)),
            );
            let tag = if inp.sub_tag.is_empty() { inp.label } else { inp.sub_tag };
            p.text(Pos2::new(c.x, c.y - rad * 0.48), Align2::CENTER_CENTER, tag, FontId::monospace((fs_sm * 0.78).max(5.5)), ACT_CYAN);
            p.text(Pos2::new(c.x, c.y + rad * 0.48), Align2::CENTER_CENTER, inp.line1, FontId::monospace((fs_sm * 0.72).max(5.2)), style.text);
        }

        SymbolKind::VentPort => {
            let col = if inp.state == SymbolState::ActiveFlow { CAUT_AMBER } else { style.stroke };
            p.line_segment([Pos2::new(r.left() + 6.0 * z, r.bottom() - 3.0 * z), Pos2::new(r.right() - 6.0 * z, r.bottom() - 3.0 * z)], Stroke::new(1.2, col));
            for dx in [-8.0_f32, 0.0, 8.0] {
                let x = c.x + dx * z;
                p.line_segment([Pos2::new(x, r.bottom() - 4.0 * z), Pos2::new(x, r.top() + 9.0 * z)], Stroke::new(1.0, col));
                p.line_segment([Pos2::new(x - 2.5 * z, r.top() + 12.0 * z), Pos2::new(x, r.top() + 9.0 * z)], Stroke::new(1.0, col));
                p.line_segment([Pos2::new(x + 2.5 * z, r.top() + 12.0 * z), Pos2::new(x, r.top() + 9.0 * z)], Stroke::new(1.0, col));
            }
            p.text(Pos2::new(c.x, r.top() + 4.0 * z), Align2::CENTER_CENTER, inp.label, FontId::monospace(fs_sm * 0.88), TEXT_SECONDARY);
        }

        SymbolKind::PvArray => {
            draw_styled_rect(p, r, style, 1);
            // Cell diagonal grid + blocking diode glyph on right edge
            let cw = r.width() * 0.74;
            for k in 1..4 {
                let x = r.left() + cw * (k as f32 / 4.0);
                p.line_segment([Pos2::new(x, r.top() + 2.0), Pos2::new(x, r.bottom() - 2.0)], Stroke::new(0.7, BORDER_HAIRLINE));
            }
            let d_x = r.right() - 12.0 * z;
            draw_tri_fill(
                p,
                [Pos2::new(d_x - 3.5 * z, c.y - 3.5 * z), Pos2::new(d_x - 3.5 * z, c.y + 3.5 * z), Pos2::new(d_x + 3.0 * z, c.y)],
                BG_VOID,
                Stroke::new(1.0, ACT_CYAN),
            );
            p.line_segment([Pos2::new(d_x + 3.2 * z, c.y - 3.5 * z), Pos2::new(d_x + 3.2 * z, c.y + 3.5 * z)], Stroke::new(1.1, ACT_CYAN));
            p.text(Pos2::new(r.left() + cw * 0.5, r.top() + 10.0 * z), Align2::CENTER_CENTER, inp.label, FontId::monospace(fs_sm), LABEL_WHITE);
            p.text(Pos2::new(r.left() + cw * 0.5, r.bottom() - 10.0 * z), Align2::CENTER_CENTER, inp.line1, FontId::monospace(fs_sm), style.text);
        }

        SymbolKind::MpptConverter | SymbolKind::DcDcConverter => {
            draw_styled_rect(p, r, style, 2);
            // IEEE 315 converter diagonal line separating input/output zones
            p.line_segment([Pos2::new(r.left() + 4.0, r.bottom() - 4.0), Pos2::new(r.left() + 14.0 * z, r.top() + 4.0)], Stroke::new(0.9, BORDER_HAIRLINE));
            p.text(Pos2::new(c.x + 2.0 * z, r.top() + 11.0 * z), Align2::CENTER_CENTER, inp.label, FontId::monospace(fs_md), LABEL_WHITE);
            p.text(Pos2::new(c.x + 2.0 * z, r.bottom() - 11.0 * z), Align2::CENTER_CENTER, inp.line1, FontId::monospace(fs_sm), if inp.state == SymbolState::InvalidXX { XX_AMBER } else { style.text });
        }

        SymbolKind::BatteryStack => {
            draw_styled_rect(p, r, style, 2);
            // Multi-cell IEEE 315 plates across upper-middle section using proportional slots
            let py = r.top() + r.height() * 0.39;
            let ph = (r.height() * 0.10).min(6.0 * z);
            for k in 0..3 {
                let x = c.x - 16.0 * z + k as f32 * 13.0 * z;
                p.line_segment([Pos2::new(x, py - ph), Pos2::new(x, py + ph)], Stroke::new(1.5, LABEL_WHITE));
                p.line_segment([Pos2::new(x + 5.0 * z, py - ph * 0.52), Pos2::new(x + 5.0 * z, py + ph * 0.52)], Stroke::new(2.2, ACT_CYAN));
            }
            p.text(Pos2::new(c.x, r.top() + r.height() * 0.14), Align2::CENTER_CENTER, inp.label, FontId::monospace(fs_sm), LABEL_WHITE);
            p.text(Pos2::new(c.x, r.top() + r.height() * 0.65), Align2::CENTER_CENTER, inp.line1, FontId::monospace(fs_md), LABEL_WHITE);
            p.text(Pos2::new(c.x, r.top() + r.height() * 0.84), Align2::CENTER_CENTER, inp.line2, FontId::monospace(fs_sm), style.text);
            if inp.hazard_guarded && r.height() >= 68.0 {
                p.text(Pos2::new(c.x, r.bottom() - 6.0 * z), Align2::CENTER_CENTER, "GUARDED", FontId::monospace(fs_sm * 0.80), CAUT_AMBER);
            }
        }

        SymbolKind::Contactor | SymbolKind::BreakerSwitch => {
            draw_styled_rect(p, r, style, 1);
            let closed = matches!(inp.state, SymbolState::Closed | SymbolState::ActiveFlow);
            let tripped = matches!(inp.state, SymbolState::Tripped | SymbolState::Failed);
            let lx = r.left() + 8.0 * z;
            let rx = r.right() - 8.0 * z;
            let by = if inp.kind == SymbolKind::BreakerSwitch { r.bottom() - 8.0 * z } else { c.y + 2.0 * z };
            p.circle_filled(Pos2::new(lx, by), 2.0 * z, style.stroke);
            p.circle_filled(Pos2::new(rx, by), 2.0 * z, style.stroke);
            if tripped {
                p.line_segment([Pos2::new(lx, by), Pos2::new(rx - 3.0 * z, by - 7.0 * z)], Stroke::new(1.3, WARN_RED));
                p.line_segment([Pos2::new(c.x - 3.5 * z, by - 4.5 * z), Pos2::new(c.x + 3.5 * z, by + 2.5 * z)], Stroke::new(1.3, WARN_RED));
                p.line_segment([Pos2::new(c.x - 3.5 * z, by + 2.5 * z), Pos2::new(c.x + 3.5 * z, by - 4.5 * z)], Stroke::new(1.3, WARN_RED));
            } else if closed {
                p.line_segment([Pos2::new(lx, by), Pos2::new(rx, by)], Stroke::new(1.5, NOM_GREEN));
            } else {
                p.line_segment([Pos2::new(lx, by), Pos2::new(rx - 2.0 * z, by - 6.0 * z)], Stroke::new(1.3, DIM_NEUTRAL));
            }
            p.text(Pos2::new(c.x, r.top() + 8.5 * z), Align2::CENTER_CENTER, inp.label, FontId::monospace(fs_sm), if tripped { WARN_RED } else { LABEL_WHITE });
        }

        SymbolKind::Busbar | SymbolKind::BusTrunk => {
            let is_trunk = inp.kind == SymbolKind::BusTrunk;
            let bar_col = if matches!(inp.state, SymbolState::Failed | SymbolState::Tripped | SymbolState::Short) {
                WARN_RED
            } else if matches!(inp.state, SymbolState::Unpowered | SymbolState::InvalidXX) {
                XX_AMBER
            } else if is_trunk {
                style.stroke
            } else {
                Color32::from_rgb(0x84, 0xA2, 0xC2)
            };
            p.rect_filled(r, CornerRadius::ZERO, Color32::from_rgb(0x13, 0x1B, 0x26));
            p.rect_stroke(r, CornerRadius::ZERO, Stroke::new(if is_trunk { 1.3 } else { 2.0 }, bar_col), StrokeKind::Inside);
            if is_trunk {
                // Terminator resistor zig-tick markers at ends when CAN/120R
                if inp.sub_tag == "120R" {
                    p.rect_filled(Rect::from_center_size(Pos2::new(r.left() + 4.0 * z, c.y), Vec2::new(6.0 * z, 6.0 * z)), CornerRadius::ZERO, BG_VOID);
                    p.rect_stroke(Rect::from_center_size(Pos2::new(r.left() + 4.0 * z, c.y), Vec2::new(6.0 * z, 6.0 * z)), CornerRadius::ZERO, Stroke::new(1.0, bar_col), StrokeKind::Inside);
                    p.rect_filled(Rect::from_center_size(Pos2::new(r.right() - 4.0 * z, c.y), Vec2::new(6.0 * z, 6.0 * z)), CornerRadius::ZERO, BG_VOID);
                    p.rect_stroke(Rect::from_center_size(Pos2::new(r.right() - 4.0 * z, c.y), Vec2::new(6.0 * z, 6.0 * z)), CornerRadius::ZERO, Stroke::new(1.0, bar_col), StrokeKind::Inside);
                }
                p.text(Pos2::new(r.left() + 14.0 * z, c.y), Align2::LEFT_CENTER, inp.label, FontId::monospace(fs_sm * 0.92), LABEL_WHITE);
                p.text(Pos2::new(r.right() - 14.0 * z, c.y), Align2::RIGHT_CENTER, inp.line1, FontId::monospace(fs_sm * 0.92), style.text);
            } else {
                p.text(Pos2::new(r.left() + 8.0 * z, c.y), Align2::LEFT_CENTER, inp.label, FontId::monospace(fs_md), LABEL_WHITE);
                p.text(Pos2::new(r.right() - 8.0 * z, c.y), Align2::RIGHT_CENTER, inp.line1, FontId::monospace(fs_md), style.text);
            }
        }

        SymbolKind::SspcFuse => {
            draw_styled_rect(p, r, style, 1);
            // Compact S-curve fuse glyph on left
            let fx = r.left() + 10.0 * z;
            p.line_segment([Pos2::new(fx - 4.0 * z, c.y), Pos2::new(fx - 1.5 * z, c.y - 3.5 * z)], Stroke::new(1.1, style.stroke));
            p.line_segment([Pos2::new(fx - 1.5 * z, c.y - 3.5 * z), Pos2::new(fx + 1.5 * z, c.y + 3.5 * z)], Stroke::new(1.1, style.stroke));
            p.line_segment([Pos2::new(fx + 1.5 * z, c.y + 3.5 * z), Pos2::new(fx + 4.0 * z, c.y)], Stroke::new(1.1, style.stroke));
            p.text(Pos2::new(c.x + 6.0 * z, r.top() + 8.5 * z), Align2::CENTER_CENTER, inp.label, FontId::monospace(fs_sm * 0.88), LABEL_WHITE);
            p.text(Pos2::new(c.x + 6.0 * z, r.bottom() - 7.5 * z), Align2::CENTER_CENTER, inp.line1, FontId::monospace(fs_sm * 0.82), style.text);
        }

        SymbolKind::GroundReturn => {
            let col = TEXT_SECONDARY;
            p.line_segment([Pos2::new(c.x, r.top()), Pos2::new(c.x, r.top() + 9.0 * z)], Stroke::new(1.1, col));
            p.line_segment([Pos2::new(c.x - 10.0 * z, r.top() + 9.0 * z), Pos2::new(c.x + 10.0 * z, r.top() + 9.0 * z)], Stroke::new(1.3, col));
            p.line_segment([Pos2::new(c.x - 6.5 * z, r.top() + 13.5 * z), Pos2::new(c.x + 6.5 * z, r.top() + 13.5 * z)], Stroke::new(1.2, col));
            p.line_segment([Pos2::new(c.x - 3.0 * z, r.top() + 18.0 * z), Pos2::new(c.x + 3.0 * z, r.top() + 18.0 * z)], Stroke::new(1.1, col));
        }

        SymbolKind::FccHost | SymbolKind::AdcClock | SymbolKind::PyroBank | SymbolKind::ActuatorMotor => {
            draw_styled_rect(p, r, style, 2);
            if inp.kind == SymbolKind::ActuatorMotor {
                let mc = Pos2::new(r.left() + 10.5 * z, c.y);
                p.circle_stroke(mc, 5.5 * z, Stroke::new(1.0, style.stroke));
                p.text(mc, Align2::CENTER_CENTER, "M", FontId::monospace(fs_sm * 0.9), LABEL_WHITE);
                p.text(Pos2::new(c.x + 8.5 * z, r.top() + r.height() * 0.24), Align2::CENTER_CENTER, inp.label, FontId::monospace(fs_sm * 0.92), LABEL_WHITE);
                p.text(Pos2::new(c.x + 8.5 * z, r.top() + r.height() * 0.54), Align2::CENTER_CENTER, inp.line1, FontId::monospace(fs_sm * 0.85), TEXT_SECONDARY);
                p.text(Pos2::new(c.x + 8.5 * z, r.top() + r.height() * 0.81), Align2::CENTER_CENTER, inp.line2, FontId::monospace(fs_sm * 0.8), style.text);
            } else {
                p.text(Pos2::new(c.x, r.top() + r.height() * 0.22), Align2::CENTER_CENTER, inp.label, FontId::monospace(fs_md), LABEL_WHITE);
                p.text(Pos2::new(c.x, r.top() + r.height() * 0.52), Align2::CENTER_CENTER, inp.line1, FontId::monospace(fs_sm), if inp.state == SymbolState::InvalidXX { XX_AMBER } else { ACT_CYAN });
                p.text(Pos2::new(c.x, r.top() + r.height() * 0.80), Align2::CENTER_CENTER, inp.line2, FontId::monospace(fs_sm * 0.88), TEXT_SECONDARY);
            }
        }

        SymbolKind::PyroSquib => {
            let rad = r.width().min(r.height()) * 0.45;
            p.circle_filled(c, rad, Color32::from_rgb(0x28, 0x20, 0x0E));
            p.circle_stroke(c, rad, Stroke::new(1.3, CAUT_AMBER));
            p.line_segment([Pos2::new(c.x - rad * 0.6, c.y), Pos2::new(c.x - rad * 0.25, c.y - rad * 0.35)], Stroke::new(1.1, LABEL_WHITE));
            p.line_segment([Pos2::new(c.x - rad * 0.25, c.y - rad * 0.35), Pos2::new(c.x + rad * 0.25, c.y + rad * 0.35)], Stroke::new(1.1, LABEL_WHITE));
            p.line_segment([Pos2::new(c.x + rad * 0.25, c.y + rad * 0.35), Pos2::new(c.x + rad * 0.6, c.y)], Stroke::new(1.1, LABEL_WHITE));
            p.text(Pos2::new(c.x, r.bottom() + 4.0 * z), Align2::CENTER_TOP, inp.label, FontId::monospace(fs_sm * 0.88), CAUT_AMBER);
        }

        SymbolKind::Transducer => {
            let d = r.height().min(r.width()) * 0.42;
            let pts = [
                Pos2::new(c.x, c.y - d),
                Pos2::new(c.x + d * 1.1, c.y),
                Pos2::new(c.x, c.y + d),
                Pos2::new(c.x - d * 1.1, c.y),
            ];
            p.add(egui::Shape::convex_polygon(pts.to_vec(), style.fill, Stroke::new(1.1, style.stroke)));
            p.text(c, Align2::CENTER_CENTER, inp.line1, FontId::monospace(fs_sm * 0.78), style.text);
            p.text(Pos2::new(c.x, r.bottom() + 3.0 * z), Align2::CENTER_TOP, inp.label, FontId::monospace(fs_sm * 0.85), TEXT_SECONDARY);
        }

        SymbolKind::RfTransceiver | SymbolKind::RfAmpSspa => {
            draw_styled_rect(p, r, style, 2);
            if inp.kind == SymbolKind::RfAmpSspa {
                let is_lna = inp.label.contains("LNA");
                let tx = if is_lna {
                    [Pos2::new(r.right() - 10.0 * z, r.top() + 8.0 * z), Pos2::new(r.right() - 10.0 * z, r.bottom() - 8.0 * z), Pos2::new(r.left() + 10.0 * z, c.y)]
                } else {
                    [Pos2::new(r.left() + 10.0 * z, r.top() + 8.0 * z), Pos2::new(r.left() + 10.0 * z, r.bottom() - 8.0 * z), Pos2::new(r.right() - 10.0 * z, c.y)]
                };
                draw_tri_stroke(p, tx, Stroke::new(0.9, BORDER_STRONG));
            }
            p.text(Pos2::new(c.x, r.top() + r.height() * 0.28), Align2::CENTER_CENTER, inp.label, FontId::monospace(fs_md), LABEL_WHITE);
            let l1g = p.layout_no_wrap(inp.line1.to_owned(), FontId::monospace(fs_sm), style.text);
            let l1r = Align2::CENTER_CENTER.anchor_size(Pos2::new(c.x, r.bottom() - r.height() * 0.25), l1g.size()).expand2(Vec2::new(2.5 * z, 0.8 * z));
            p.rect_filled(l1r, CornerRadius::same(1), BG_PANEL.gamma_multiply(0.88));
            p.galley(l1r.center() - l1g.size() * 0.5, l1g, style.text);
        }

        SymbolKind::RfSwitch => {
            draw_styled_rect(p, r, style, 2);
            p.circle_filled(Pos2::new(r.left() + 8.0 * z, c.y), 2.0 * z, ACT_CYAN);
            p.circle_filled(Pos2::new(r.right() - 8.0 * z, r.top() + 11.0 * z), 2.0 * z, NOM_GREEN);
            p.circle_filled(Pos2::new(r.right() - 8.0 * z, r.bottom() - 11.0 * z), 2.0 * z, TEXT_SECONDARY);
            let tgt_y = if inp.sw_open == Some(false) { r.bottom() - 11.0 * z } else { r.top() + 11.0 * z };
            p.line_segment([Pos2::new(r.left() + 8.0 * z, c.y), Pos2::new(r.right() - 8.0 * z, tgt_y)], Stroke::new(1.4, NOM_GREEN));
            p.text(Pos2::new(c.x, r.bottom() + 4.0 * z), Align2::CENTER_TOP, inp.label, FontId::monospace(fs_sm * 0.85), TEXT_SECONDARY);
        }

        SymbolKind::Waveguide => {
            p.rect_filled(r, CornerRadius::ZERO, BG_PANEL);
            p.line_segment([Pos2::new(r.left(), r.top() + 4.0 * z), Pos2::new(r.right(), r.top() + 4.0 * z)], Stroke::new(1.3, style.stroke));
            p.line_segment([Pos2::new(r.left(), r.bottom() - 4.0 * z), Pos2::new(r.right(), r.bottom() - 4.0 * z)], Stroke::new(1.3, style.stroke));
            p.text(c, Align2::CENTER_CENTER, inp.label, FontId::monospace(fs_sm * 0.88), LABEL_WHITE);
        }

        SymbolKind::AntennaDish => {
            let pts = [
                Pos2::new(r.left() + 8.0 * z, r.top() + 5.0 * z),
                Pos2::new(r.left() + 18.0 * z, r.top() + 13.0 * z),
                Pos2::new(r.left() + 21.0 * z, c.y),
                Pos2::new(r.left() + 18.0 * z, r.bottom() - 13.0 * z),
                Pos2::new(r.left() + 8.0 * z, r.bottom() - 5.0 * z),
            ];
            for w in pts.windows(2) {
                p.line_segment([w[0], w[1]], Stroke::new(1.8, style.stroke));
            }
            p.line_segment([Pos2::new(r.left() + 21.0 * z, c.y), Pos2::new(r.right() - 12.0 * z, c.y)], Stroke::new(1.1, style.stroke));
            p.circle_filled(Pos2::new(r.right() - 12.0 * z, c.y), 2.5 * z, style.stroke);
            p.text(Pos2::new(c.x, r.bottom() + 3.0 * z), Align2::CENTER_TOP, inp.label, FontId::monospace(fs_sm * 0.88), style.text);
        }

        SymbolKind::AntennaOmni => {
            for k in 0..4 {
                let x = r.left() + 10.0 * z + k as f32 * 10.5 * z;
                p.line_segment([Pos2::new(x, r.bottom() - 6.0 * z), Pos2::new(x, r.top() + 8.0 * z)], Stroke::new(1.3, style.stroke));
                p.circle_filled(Pos2::new(x, r.top() + 8.0 * z), 2.0 * z, style.stroke);
            }
            p.text(Pos2::new(c.x, r.bottom() + 2.0 * z), Align2::CENTER_TOP, inp.label, FontId::monospace(fs_sm * 0.88), style.text);
        }

        SymbolKind::GroundStation => {
            draw_styled_rect(p, r, style, 2);
            // Mini parabolic dish silhouette inside DSN block
            let dc = Pos2::new(r.left() + 18.0 * z, c.y);
            p.line_segment([Pos2::new(dc.x - 8.0 * z, dc.y + 8.0 * z), Pos2::new(dc.x + 6.0 * z, dc.y - 10.0 * z)], Stroke::new(1.6, style.stroke));
            p.line_segment([Pos2::new(dc.x - 1.0 * z, dc.y - 1.0 * z), Pos2::new(dc.x + 8.0 * z, dc.y + 4.0 * z)], Stroke::new(1.0, ACT_CYAN));
            p.text(Pos2::new(c.x + 12.0 * z, r.top() + 16.0 * z), Align2::CENTER_CENTER, inp.label, FontId::monospace(fs_lg), LABEL_WHITE);
            p.text(Pos2::new(c.x + 12.0 * z, c.y + 2.0 * z), Align2::CENTER_CENTER, inp.line1, FontId::monospace(fs_md), style.text);
            p.text(Pos2::new(c.x + 12.0 * z, r.bottom() - 12.0 * z), Align2::CENTER_CENTER, inp.line2, FontId::monospace(fs_sm), TEXT_SECONDARY);
        }
    }

    // Small state glyph badge on corner for abnormal / faulted states (colorblind safety)
    if !matches!(inp.state, SymbolState::NominalIdle | SymbolState::ActiveFlow | SymbolState::Open | SymbolState::Closed)
        && inp.kind != SymbolKind::Busbar
        && inp.kind != SymbolKind::BusTrunk
    {
        draw_state_glyph(p, Pos2::new(r.right() - 4.0 * z, r.top() + 4.0 * z), 3.6 * z, style.glyph, style.stroke);
    }
}

/// Paint an orthogonal routed edge with hop arcs over non-connected crossings, optional slow
/// flow chevrons (only when active & energized), arrowheads, and inline line-class tag.
#[allow(clippy::too_many_arguments)]
pub fn paint_edge(
    p: &Painter,
    segments: &[([f32; 2], [f32; 2])],
    hops: &[CrossingHop],
    line_class: LineClass,
    energized: bool,
    flow_active: bool,
    highlighted: bool,
    arrow: bool,
    tag: Option<&str>,
    now_s: f64,
    to_screen: impl Fn([f32; 2]) -> Pos2,
    zoom: f32,
) {
    let base_col = line_class_color(line_class);
    let col = if highlighted {
        ACT_CYAN
    } else if !energized {
        DIM_NEUTRAL.gamma_multiply(0.45)
    } else {
        base_col.gamma_multiply(if flow_active { 1.0 } else { 0.80 })
    };
    let width = (if highlighted {
        1.8
    } else if flow_active && energized {
        1.55
    } else {
        1.15
    } * zoom)
        .clamp(0.85, 2.5);
    let stroke = Stroke::new(width, col);
    let dash = if !energized {
        Some((3.5 * zoom, 2.5 * zoom))
    } else {
        line_class_dash(line_class).map(|(a, b)| (a * zoom, b * zoom))
    };

    for (si, seg) in segments.iter().enumerate() {
        let a = to_screen(seg.0);
        let b = to_screen(seg.1);
        let seg_hops_empty = !hops.iter().any(|h| h.seg_idx == si);
        let horiz = (a.y - b.y).abs() < 0.8;

        if seg_hops_empty || !horiz {
            if let Some((d, g)) = dash {
                draw_dashed_seg(p, a, b, stroke, d, g);
            } else {
                p.line_segment([a, b], stroke);
            }
        } else {
            // Split horizontal segment around each CrossingHop with a 5-point semicircular hop arc
            let mut cur_x = a.x;
            let ltr = b.x >= a.x;
            let mut emit_hop = |h: &CrossingHop| {
                let hc = to_screen(h.center);
                let hr = (h.radius * zoom).clamp(2.5, 6.0);
                let hs = if ltr { hc.x - hr } else { hc.x + hr };
                let he = if ltr { hc.x + hr } else { hc.x - hr };
                if let Some((d, g)) = dash {
                    draw_dashed_seg(p, Pos2::new(cur_x, a.y), Pos2::new(hs, a.y), stroke, d, g);
                } else {
                    p.line_segment([Pos2::new(cur_x, a.y), Pos2::new(hs, a.y)], stroke);
                }
                let arc_pts = [
                    Pos2::new(hs, a.y),
                    Pos2::new(hc.x + (hs - hc.x) * 0.6, a.y - hr * 0.78),
                    Pos2::new(hc.x, a.y - hr),
                    Pos2::new(hc.x + (he - hc.x) * 0.6, a.y - hr * 0.78),
                    Pos2::new(he, a.y),
                ];
                for w in arc_pts.windows(2) {
                    p.line_segment([w[0], w[1]], stroke);
                }
                cur_x = he;
            };
            if ltr {
                for h in hops.iter().filter(|h| h.seg_idx == si) {
                    emit_hop(h);
                }
            } else {
                for h in hops.iter().rev().filter(|h| h.seg_idx == si) {
                    emit_hop(h);
                }
            }
            if let Some((d, g)) = dash {
                draw_dashed_seg(p, Pos2::new(cur_x, a.y), b, stroke, d, g);
            } else {
                p.line_segment([Pos2::new(cur_x, a.y), b], stroke);
            }
        }

        // Slow subtle flow chevrons ONLY when flow/current is genuinely active
        if flow_active && energized {
            let len = a.distance(b);
            if len > 24.0 * zoom {
                let dir = (b - a) / len;
                let perp = Vec2::new(-dir.y, dir.x);
                let phase = (now_s * 0.65).fract() as f32;
                let spacing = 36.0 * zoom;
                let mut t = phase * spacing;
                while t < len - 6.0 * zoom {
                    let pt = a + dir * t;
                    let sz = 3.2 * zoom;
                    p.line_segment([pt - dir * sz + perp * sz * 0.65, pt], Stroke::new(1.1, LABEL_WHITE));
                    p.line_segment([pt - dir * sz - perp * sz * 0.65, pt], Stroke::new(1.1, LABEL_WHITE));
                    t += spacing;
                }
            }
        }
    }

    if arrow {
        if let Some(last) = segments.last() {
            let a = to_screen(last.0);
            let b = to_screen(last.1);
            let d = b - a;
            let len = d.length();
            if len > 4.0 {
                let dir = d / len;
                let perp = Vec2::new(-dir.y, dir.x);
                let sz = (4.2 * zoom).clamp(2.5, 6.0);
                draw_tri_fill(p, [b, b - dir * sz + perp * sz * 0.55, b - dir * sz - perp * sz * 0.55], col, Stroke::NONE);
            }
        }
    }

    if let Some(t) = tag {
        if let Some(mid_seg) = segments.get(segments.len() / 2) {
            let a = to_screen(mid_seg.0);
            let b = to_screen(mid_seg.1);
            let mid = Pos2::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y) - 5.0 * zoom);
            p.text(mid, Align2::CENTER_BOTTOM, t, FontId::monospace((6.6 * zoom).clamp(5.8, 9.0)), col);
        }
    }
}

/// Render a complete Symbol & State Legend Sheet (`00_symbol_legend_sheet_1080p.png`).
pub fn draw_symbol_legend_sheet(ui: &mut egui::Ui, rect: Rect) {
    let p = ui.painter();
    p.rect_filled(rect, CornerRadius::ZERO, BG_VOID);
    p.rect_stroke(rect, CornerRadius::ZERO, Stroke::new(1.0, BORDER_HAIRLINE), StrokeKind::Inside);

    // Header band
    let hdr = Rect::from_min_size(rect.min, Vec2::new(rect.width(), 34.0));
    p.rect_filled(hdr, CornerRadius::ZERO, Color32::from_rgb(0x16, 0x1E, 0x2B));
    p.line_segment([hdr.left_bottom(), hdr.right_bottom()], Stroke::new(1.0, BORDER_HAIRLINE));
    p.text(
        Pos2::new(hdr.left() + 14.0, hdr.center().y),
        Align2::LEFT_CENTER,
        "CISLUNAR PHASE 14A.3 — STANDARDIZED VECTOR SYMBOL & STATE LEGEND (ISA-5.1 / ISO 14617 / IEEE 315 / IEC 60617 / MIL-STD-1553B)",
        FontId::monospace(11.0),
        LABEL_WHITE,
    );

    let dummy_temps = [290.0_f32; 24];
    let hot_temps: [f32; 24] = std::array::from_fn(|i| 1520.0 - i as f32 * 36.0);

    let all_symbols = [
        SymbolKind::CryoTank,
        SymbolKind::Copv,
        SymbolKind::ValveSolenoid,
        SymbolKind::ValveMotor,
        SymbolKind::ValveLatch,
        SymbolKind::ValvePyro,
        SymbolKind::CheckValve,
        SymbolKind::PressureRegulator,
        SymbolKind::ReliefValvePrv,
        SymbolKind::BurstDisc,
        SymbolKind::Filter,
        SymbolKind::HeatExchanger,
        SymbolKind::RocketEngine,
        SymbolKind::RcsQuad,
        SymbolKind::InstrumentBubble,
        SymbolKind::VentPort,
        SymbolKind::PvArray,
        SymbolKind::MpptConverter,
        SymbolKind::BatteryStack,
        SymbolKind::Contactor,
        SymbolKind::Busbar,
        SymbolKind::DcDcConverter,
        SymbolKind::SspcFuse,
        SymbolKind::BreakerSwitch,
        SymbolKind::GroundReturn,
        SymbolKind::FccHost,
        SymbolKind::BusTrunk,
        SymbolKind::ActuatorMotor,
        SymbolKind::PyroBank,
        SymbolKind::PyroSquib,
        SymbolKind::AdcClock,
        SymbolKind::Transducer,
        SymbolKind::RfTransceiver,
        SymbolKind::RfAmpSspa,
        SymbolKind::RfSwitch,
        SymbolKind::Waveguide,
        SymbolKind::AntennaDish,
        SymbolKind::AntennaOmni,
        SymbolKind::GroundStation,
    ];

    // Top grid: all 39 vector symbols (10 cols x 4 rows)
    let sx0 = rect.left() + 18.0;
    let sy0 = rect.top() + 50.0;
    let cell_w = (rect.width() - 36.0) / 10.0;
    let cell_h = 108.0_f32;
    p.text(Pos2::new(sx0, sy0 - 4.0), Align2::LEFT_BOTTOM, "SECTION A: STANDARDIZED VECTOR SYMBOLS (39)", FontId::monospace(9.5), ACT_CYAN);
    for (idx, kind) in all_symbols.iter().enumerate() {
        let col = (idx % 10) as f32;
        let row = (idx / 10) as f32;
        let cell = Rect::from_min_size(Pos2::new(sx0 + col * cell_w, sy0 + row * cell_h), Vec2::new(cell_w - 6.0, cell_h - 6.0));
        p.rect_filled(cell, CornerRadius::same(2), BG_PANEL);
        p.rect_stroke(cell, CornerRadius::same(2), Stroke::new(1.0, BORDER_HAIRLINE), StrokeKind::Inside);

        let sym_sz = match kind {
            SymbolKind::Busbar | SymbolKind::BusTrunk => Vec2::new(cell.width() - 18.0, 14.0),
            SymbolKind::CryoTank | SymbolKind::Copv | SymbolKind::RocketEngine | SymbolKind::BatteryStack | SymbolKind::GroundStation => Vec2::new(72.0, 58.0),
            SymbolKind::ValveSolenoid | SymbolKind::ValveMotor | SymbolKind::ValveLatch | SymbolKind::ValvePyro | SymbolKind::CheckValve | SymbolKind::PressureRegulator | SymbolKind::ReliefValvePrv | SymbolKind::BurstDisc | SymbolKind::Filter | SymbolKind::InstrumentBubble => Vec2::new(34.0, 26.0),
            _ => Vec2::new(72.0, 38.0),
        };
        let sr = Rect::from_center_size(Pos2::new(cell.center().x, cell.center().y - 8.0), sym_sz);
        let temps = if *kind == SymbolKind::RocketEngine { &hot_temps } else { &dummy_temps };
        let inp = SymbolDrawInput {
            kind: *kind,
            rect: sr,
            orient_deg: 0,
            state: if *kind == SymbolKind::ValvePyro { SymbolState::Closed } else if *kind == SymbolKind::CryoTank || *kind == SymbolKind::RocketEngine { SymbolState::ActiveFlow } else { SymbolState::NominalIdle },
            label: if *kind == SymbolKind::InstrumentBubble { "PT" } else if *kind == SymbolKind::CryoTank { "LOX" } else if *kind == SymbolKind::RocketEngine { "VR900" } else { kind.legend_label() },
            line1: if *kind == SymbolKind::CryoTank { "82%" } else if *kind == SymbolKind::RocketEngine { "1420K" } else if *kind == SymbolKind::BusTrunk { "120R" } else { "NOM" },
            line2: "3.2b",
            fill_frac: 0.72,
            slosh_tilt: 0.14,
            slosh_phase: 0.6,
            cmd_open: Some(true),
            sw_open: Some(true),
            normally_open: true,
            heater_on: *kind == SymbolKind::ValveLatch,
            hazard_guarded: false,
            highlighted: false,
            zoom: 0.92,
            ppp: 1.25,
            nozzle_temps: temps,
            sub_tag: if *kind == SymbolKind::BusTrunk { "120R" } else if *kind == SymbolKind::InstrumentBubble { "PT" } else { "" },
        };
        paint_symbol(p, &inp);
        p.text(Pos2::new(cell.center().x, cell.bottom() - 8.0), Align2::CENTER_CENTER, kind.legend_label(), FontId::monospace(8.5), TEXT_SECONDARY);
    }

    // Middle strip: all 14 SymbolStates (non-color redundancy matrix)
    let st_y = sy0 + 4.0 * cell_h + 18.0;
    p.text(Pos2::new(sx0, st_y - 4.0), Align2::LEFT_BOTTOM, "SECTION B: DYNAMIC SYMBOL STATE MATRIX (14 STATES — COLOR + STROKE + GLYPH + BADGE)", FontId::monospace(9.5), ACT_CYAN);
    let sw = (rect.width() - 36.0) / 7.0;
    for (i, s) in SymbolState::ALL.iter().enumerate() {
        let col = (i % 7) as f32;
        let row = (i / 7) as f32;
        let st = state_style(*s);
        let br = Rect::from_min_size(Pos2::new(sx0 + col * sw, st_y + row * 68.0), Vec2::new(sw - 8.0, 58.0));
        draw_styled_rect(p, br, st, 2);
        draw_state_glyph(p, Pos2::new(br.left() + 18.0, br.center().y - 6.0), 6.0, st.glyph, st.stroke);
        p.text(Pos2::new(br.left() + 34.0, br.center().y - 6.0), Align2::LEFT_CENTER, st.badge, FontId::monospace(10.0), st.text);
        p.text(Pos2::new(br.left() + 10.0, br.bottom() - 11.0), Align2::LEFT_CENTER, format!("{s:?}"), FontId::monospace(8.0), TEXT_SECONDARY);
    }

    // Bottom strip: line classes + hop crossing vs junction dot + 45° hazard tape sample
    let by = st_y + 158.0;
    p.text(Pos2::new(sx0, by - 4.0), Align2::LEFT_BOTTOM, "SECTION C: LINE CLASSES, HOP CROSSINGS, JUNCTION DOTS & NASA APPENDIX F 45° HAZARD TAPE", FontId::monospace(9.5), ACT_CYAN);
    let classes = [
        LineClass::Lox, LineClass::Lch4, LineClass::GHe, LineClass::Vent, LineClass::Signal,
        LineClass::Pwr28v, LineClass::Pwr12v, LineClass::Pwr5v, LineClass::Pwr3v3, LineClass::DataCan,
        LineClass::DataSpw, LineClass::DataI2c, LineClass::DataSpi, LineClass::DataRs422, LineClass::RfBeam, LineClass::Pyro,
    ];
    for (i, lc) in classes.iter().enumerate() {
        let col = (i % 8) as f32;
        let row = (i / 8) as f32;
        let lx = sx0 + col * 116.0;
        let ly = by + 18.0 + row * 28.0;
        let c = line_class_color(*lc);
        if let Some((d, g)) = line_class_dash(*lc) {
            draw_dashed_seg(p, Pos2::new(lx, ly), Pos2::new(lx + 52.0, ly), Stroke::new(1.8, c), d, g);
        } else {
            p.line_segment([Pos2::new(lx, ly), Pos2::new(lx + 52.0, ly)], Stroke::new(1.8, c));
        }
        p.text(Pos2::new(lx + 58.0, ly), Align2::LEFT_CENTER, lc.tag(), FontId::monospace(9.0), LABEL_WHITE);
    }

    // Hop crossing & junction dot examples
    let ex_x = rect.left() + 970.0;
    let ex_r = Rect::from_min_size(Pos2::new(ex_x, by + 6.0), Vec2::new(220.0, 56.0));
    p.rect_filled(ex_r, CornerRadius::same(2), BG_PANEL);
    p.rect_stroke(ex_r, CornerRadius::same(2), Stroke::new(1.0, BORDER_HAIRLINE), StrokeKind::Inside);
    // Vertical + Hop
    p.line_segment([Pos2::new(ex_x + 42.0, by + 12.0), Pos2::new(ex_x + 42.0, by + 54.0)], Stroke::new(1.4, NOM_GREEN));
    paint_edge(
        p,
        &[([ex_x + 14.0, by + 33.0], [ex_x + 70.0, by + 33.0])],
        &[CrossingHop { seg_idx: 0, center: [ex_x + 42.0, by + 33.0], radius: 5.0 }],
        LineClass::Lox,
        true,
        false,
        false,
        false,
        None,
        0.0,
        |pt| Pos2::new(pt[0], pt[1]),
        1.0,
    );
    p.text(Pos2::new(ex_x + 42.0, by + 56.0), Align2::CENTER_TOP, "HOP", FontId::monospace(8.0), TEXT_SECONDARY);
    // T-junction dot
    p.line_segment([Pos2::new(ex_x + 124.0, by + 33.0), Pos2::new(ex_x + 190.0, by + 33.0)], Stroke::new(1.5, ACT_CYAN));
    p.line_segment([Pos2::new(ex_x + 157.0, by + 33.0), Pos2::new(ex_x + 157.0, by + 52.0)], Stroke::new(1.5, ACT_CYAN));
    p.circle_filled(Pos2::new(ex_x + 157.0, by + 33.0), 3.0, ACT_CYAN);
    p.text(Pos2::new(ex_x + 157.0, by + 56.0), Align2::CENTER_TOP, "TEE", FontId::monospace(8.0), TEXT_SECONDARY);

    // True 45° diagonal hazard tape sample
    let hz_r = Rect::from_min_size(Pos2::new(rect.left() + 1220.0, by + 8.0), Vec2::new(260.0, 52.0));
    p.rect_filled(hz_r, CornerRadius::ZERO, BG_PANEL);
    crate::synoptics::paint_hazard_tape_border(p, hz_r, 6.0);
    p.text(hz_r.center(), Align2::CENTER_CENTER, "45° HAZARD GUARD (NASA APPX F)", FontId::monospace(9.5), LABEL_WHITE);
    let _ = INHIB_MAGENTA;
}
