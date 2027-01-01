//! Phase 14a Aerospace Mission-Critical HMI Synoptic Primitives & Alert State Machine.
//!
//! Grounded in `docs/HMI_DESIGN_SPEC.md` (NASA-STD-3001 Vol. 2 Rev. D Ch. 10 & Appendix F,
//! Airbus ECAM, Boeing EICAS, Lockheed Orion eProc, SpaceX Dragon, ISA-101 / EEMUA 201).
//! Designed for zero per-frame heap allocations in hot `egui` paths.

use egui::{Align2, Color32, CornerRadius, FontId, Pos2, Rect, Sense, Stroke, StrokeKind, Ui, Vec2};

use crate::theme::{
    ACT_CYAN, BG_CONTROL, BG_CONTROL_HOVER, BG_CONTROL_PRESSED, BG_PANEL, BG_VOID, BORDER_HAIRLINE,
    BORDER_STRONG, CAUT_AMBER, DIM_NEUTRAL, HAZARD_YELLOW, INHIB_MAGENTA, LABEL_WHITE, NOM_GREEN,
    RADIUS, TEXT_SECONDARY, WARN_RED, XX_AMBER,
};

// ---------------------------------------------------------------------------
// 1. Alerting & C&W State Machine (NASA F.5.11, F.6.4 + Airbus ECAM)
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum AlertLevel {
    Adv = 1,
    Caut = 2,
    Warn = 3,
}

impl AlertLevel {
    pub const fn code(self) -> &'static str {
        match self {
            AlertLevel::Warn => "WARN",
            AlertLevel::Caut => "CAUT",
            AlertLevel::Adv => "ADV",
        }
    }

    pub const fn color(self) -> Color32 {
        match self {
            AlertLevel::Warn => WARN_RED,
            AlertLevel::Caut => CAUT_AMBER,
            AlertLevel::Adv => CAUT_AMBER,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PhaseInhibit {
    #[default]
    None,
    DescentInhib,
    BurnInhib,
    SafeModeLatch,
}

impl PhaseInhibit {
    pub const fn banner(self) -> Option<&'static str> {
        match self {
            PhaseInhibit::None => None,
            PhaseInhibit::DescentInhib => Some("DESCENT INHIB"),
            PhaseInhibit::BurnInhib => Some("BURN INHIB"),
            PhaseInhibit::SafeModeLatch => Some("SAFE MODE LATCH"),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct AlertEntry {
    pub id: &'static str,
    pub level: AlertLevel,
    pub subsystem: &'static str,
    pub title: &'static str,
    pub action_subsys: &'static str,
    pub action_verb: &'static str,
    pub active: bool,
    pub acked: bool,
    pub suppressed: bool,
    pub inhibited: bool,
    pub confirmed: bool,
    pub first_seen_s: f64,
}

impl AlertEntry {
    const EMPTY: Self = Self {
        id: "",
        level: AlertLevel::Adv,
        subsystem: "",
        title: "",
        action_subsys: "",
        action_verb: "",
        active: false,
        acked: false,
        suppressed: false,
        inhibited: false,
        confirmed: false,
        first_seen_s: 0.0,
    };

    /// NASA-STD-3001 F.5.11.e: unacknowledged L3/L2 alerts flash up to 10.0 s unless ACKed.
    #[inline]
    pub fn is_flashing(&self, now_s: f64) -> bool {
        self.active
            && !self.acked
            && !self.suppressed
            && !self.inhibited
            && matches!(self.level, AlertLevel::Warn | AlertLevel::Caut)
            && (now_s - self.first_seen_s) < 10.0
    }
}

pub const MAX_ALERTS: usize = 16;

/// Zero-alloc fixed-capacity Caution & Warning / ECAM state machine.
#[derive(Clone, Debug)]
pub struct AlertStateMachine {
    pub entries: [AlertEntry; MAX_ALERTS],
    pub len: usize,
    pub phase_inhibit: PhaseInhibit,
    pub silenced: bool,
    pub last_now_s: f64,
}

impl Default for AlertStateMachine {
    fn default() -> Self {
        Self {
            entries: [AlertEntry::EMPTY; MAX_ALERTS],
            len: 0,
            phase_inhibit: PhaseInhibit::None,
            silenced: false,
            last_now_s: 0.0,
        }
    }
}

impl AlertStateMachine {
    /// Synchronized master annunciator flash (3.0 Hz, 50% duty per NASA F.5.11.c).
    #[inline]
    pub fn master_flash_on(now_s: f64) -> bool {
        ((now_s * 3.0).fract()) < 0.5
    }

    /// Synchronized text intensity alternation (0.8 Hz, 70% bright / 30% dim per NASA F.5.11.b/f).
    #[inline]
    pub fn text_flash_bright(now_s: f64) -> bool {
        ((now_s * 0.8).fract()) < 0.7
    }

    /// Begin a telemetry evaluation tick: mark existing entries inactive before re-asserting.
    pub fn begin_tick(&mut self, now_s: f64, phase_inhibit: PhaseInhibit) {
        self.last_now_s = now_s;
        self.phase_inhibit = phase_inhibit;
        for e in &mut self.entries[..self.len] {
            e.active = false;
            e.inhibited = false;
        }
    }

    /// Assert or update an alert for the current tick.
    /// When `phase_inhibit` is `DescentInhib` or `BurnInhib`, L2/L1 non-critical alerts
    /// with `inhibitable = true` are logged to STATUS as `inhibited = true`.
    #[allow(clippy::too_many_arguments)]
    pub fn assert_alert(
        &mut self,
        id: &'static str,
        level: AlertLevel,
        subsystem: &'static str,
        title: &'static str,
        action_subsys: &'static str,
        action_verb: &'static str,
        action_confirmed: bool,
        inhibitable: bool,
    ) {
        let is_inhibited = inhibitable
            && matches!(
                self.phase_inhibit,
                PhaseInhibit::DescentInhib | PhaseInhibit::BurnInhib
            )
            && !matches!(level, AlertLevel::Warn);

        if let Some(existing) = self.entries[..self.len].iter_mut().find(|e| e.id == id) {
            if !existing.active && !existing.confirmed {
                // Re-triggered or continuing alert
            }
            existing.level = level;
            existing.subsystem = subsystem;
            existing.title = title;
            existing.action_subsys = action_subsys;
            existing.action_verb = action_verb;
            existing.active = true;
            existing.inhibited = is_inhibited;
            existing.confirmed = action_confirmed;
            return;
        }

        if self.len < MAX_ALERTS {
            self.entries[self.len] = AlertEntry {
                id,
                level,
                subsystem,
                title,
                action_subsys,
                action_verb,
                active: true,
                acked: false,
                suppressed: false,
                inhibited: is_inhibited,
                confirmed: action_confirmed,
                first_seen_s: self.last_now_s,
            };
            self.len += 1;
            self.silenced = false;
        }
    }

    /// Single-action ACK / SILENCE (NASA F.6.4.k): acknowledges all active alerts and stops flashing.
    pub fn ack_silence(&mut self) {
        self.silenced = true;
        for e in &mut self.entries[..self.len] {
            if e.active {
                e.acked = true;
            }
        }
    }

    /// Toggle individual alert suppression (NASA F.6.4.j); suppressed items appear in STATUS.
    pub fn toggle_suppress(&mut self, id: &str) {
        if let Some(e) = self.entries[..self.len].iter_mut().find(|e| e.id == id) {
            e.suppressed = !e.suppressed;
        }
    }

    /// Recall (unsuppress) all suppressed alerts (ECAM RCL).
    pub fn recall_suppressed(&mut self) {
        for e in &mut self.entries[..self.len] {
            e.suppressed = false;
        }
    }

    /// Count active alerts currently suppressed by the operator.
    pub fn suppressed_count(&self) -> usize {
        self.entries[..self.len]
            .iter()
            .filter(|e| e.active && e.suppressed)
            .count()
    }

    pub fn active_counts(&self) -> (usize, usize, usize, usize) {
        let mut warn = 0;
        let mut caut = 0;
        let mut adv = 0;
        let mut inhib = 0;
        for e in &self.entries[..self.len] {
            if !e.active {
                continue;
            }
            if e.inhibited || e.suppressed {
                inhib += 1;
                continue;
            }
            match e.level {
                AlertLevel::Warn => warn += 1,
                AlertLevel::Caut => caut += 1,
                AlertLevel::Adv => adv += 1,
            }
        }
        (warn, caut, adv, inhib)
    }

    pub fn any_unack_warn(&self, now_s: f64) -> bool {
        self.entries[..self.len]
            .iter()
            .any(|e| e.level == AlertLevel::Warn && e.is_flashing(now_s))
    }

    pub fn any_unack_caut(&self, now_s: f64) -> bool {
        self.entries[..self.len]
            .iter()
            .any(|e| e.level == AlertLevel::Caut && e.is_flashing(now_s))
    }

    pub fn active_slice(&self) -> &[AlertEntry] {
        &self.entries[..self.len]
    }
}

// ---------------------------------------------------------------------------
// 2. Zero-Alloc Fixed-Capacity Rolling Sparkline (30-60 s trends)
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
pub struct RollingSparkline<const N: usize> {
    buf: [f32; N],
    head: usize,
    count: usize,
    last_sample_s: f64,
    sample_period_s: f64,
}

impl<const N: usize> RollingSparkline<N> {
    pub fn new(sample_period_s: f64) -> Self {
        Self {
            buf: [0.0; N],
            head: 0,
            count: 0,
            last_sample_s: -1.0e9,
            sample_period_s: sample_period_s.max(0.05),
        }
    }

    #[inline]
    pub fn push_if_due(&mut self, now_s: f64, val: f32) {
        if !val.is_finite() {
            return;
        }
        if self.count == 0 || (now_s - self.last_sample_s) >= self.sample_period_s || now_s < self.last_sample_s {
            self.push(val);
            self.last_sample_s = now_s;
        }
    }

    #[inline]
    pub fn push(&mut self, val: f32) {
        if N == 0 || !val.is_finite() {
            return;
        }
        self.buf[self.head] = val;
        self.head = (self.head + 1) % N;
        if self.count < N {
            self.count += 1;
        }
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.count
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.count == 0
    }

    #[inline]
    pub fn get(&self, idx: usize) -> f32 {
        let start = if self.count < N { 0 } else { self.head };
        self.buf[(start + idx) % N]
    }

    /// Directional trend: +1 rising, -1 falling, 0 steady.
    pub fn trend_dir(&self, deadband: f32) -> i8 {
        if self.count < 3 {
            return 0;
        }
        let prev = self.get(self.count - 3);
        let curr = self.get(self.count - 1);
        let d = curr - prev;
        if d > deadband {
            1
        } else if d < -deadband {
            -1
        } else {
            0
        }
    }

    pub fn min_max(&self) -> (f32, f32) {
        if self.count == 0 {
            return (0.0, 1.0);
        }
        let mut lo = f32::INFINITY;
        let mut hi = f32::NEG_INFINITY;
        for i in 0..self.count {
            let v = self.get(i);
            lo = lo.min(v);
            hi = hi.max(v);
        }
        if (hi - lo).abs() < 1e-4 {
            (lo - 0.5, hi + 0.5)
        } else {
            (lo, hi)
        }
    }
}

/// Fixed-capacity telemetry trend buffers (zero heap allocations).
#[derive(Clone, Debug)]
pub struct TelemetryTrends {
    pub ullage_p_bar: RollingSparkline<60>,
    pub bus_v: RollingSparkline<60>,
    pub soc_pct: RollingSparkline<60>,
    pub throat_t_k: RollingSparkline<60>,
    pub snr_db: RollingSparkline<60>,
    pub cg_z_m: RollingSparkline<60>,
    pub slosh_w1: RollingSparkline<60>,
}

impl Default for TelemetryTrends {
    fn default() -> Self {
        Self {
            ullage_p_bar: RollingSparkline::new(0.5),
            bus_v: RollingSparkline::new(0.5),
            soc_pct: RollingSparkline::new(0.5),
            throat_t_k: RollingSparkline::new(0.5),
            snr_db: RollingSparkline::new(0.5),
            cg_z_m: RollingSparkline::new(0.5),
            slosh_w1: RollingSparkline::new(0.5),
        }
    }
}

/// Paint a zero-alloc rolling sparkline with optional caution/warning dashed limits (NASA F.5.8).
#[allow(clippy::too_many_arguments)]
pub fn draw_sparkline<const N: usize>(
    ui: &mut Ui,
    title: &str,
    unit: &str,
    ring: &RollingSparkline<N>,
    line_col: Color32,
    caut_limit: Option<f32>,
    warn_limit: Option<f32>,
    width: f32,
    height: f32,
) {
    let w = width.max(112.0);
    let h = height.max(36.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(w, h), Sense::hover());
    let p = ui.painter();

    p.rect_filled(rect, RADIUS, BG_PANEL);
    p.rect_stroke(rect, RADIUS, Stroke::new(1.0_f32, BORDER_HAIRLINE), StrokeKind::Inside);

    // Title + live numeric value + unit header
    p.text(
        Pos2::new(rect.left() + 4.0, rect.top() + 2.0),
        Align2::LEFT_TOP,
        title,
        FontId::monospace(8.2),
        TEXT_SECONDARY,
    );

    if ring.is_empty() {
        p.text(
            Pos2::new(rect.right() - 4.0, rect.top() + 2.0),
            Align2::RIGHT_TOP,
            format!("XX {unit}"),
            FontId::monospace(8.2),
            XX_AMBER,
        );
        p.text(
            rect.center(),
            Align2::CENTER_CENTER,
            "XX",
            FontId::monospace(9.5),
            XX_AMBER,
        );
        return;
    }

    let latest = ring.get(ring.len() - 1);
    let dec = if latest.abs() >= 100.0 { 0 } else if latest.abs() >= 10.0 { 1 } else { 2 };
    let mut val_buf = [0u8; 24];
    let cur_s = write_f64(&mut val_buf, latest as f64, dec);
    let hdr_val = if unit.is_empty() {
        cur_s.to_owned()
    } else {
        format!("{cur_s} {unit}")
    };
    p.text(
        Pos2::new(rect.right() - 4.0, rect.top() + 2.0),
        Align2::RIGHT_TOP,
        hdr_val,
        FontId::monospace(8.2),
        LABEL_WHITE,
    );

    let (mut lo, mut hi) = ring.min_max();
    if let Some(c) = caut_limit {
        lo = lo.min(c);
        hi = hi.max(c);
    }
    if let Some(wl) = warn_limit {
        lo = lo.min(wl);
        hi = hi.max(wl);
    }
    let span = (hi - lo).max(1e-4);

    // Dedicated 40 px left Y-axis gutter outside a crisp inner plot frame (zero min/max overlap or trace collision)
    let y_gutter_w = 40.0_f32;
    let plot_frame = Rect::from_min_max(
        Pos2::new(rect.left() + y_gutter_w, rect.top() + 13.0),
        Pos2::new(rect.right() - 4.0, rect.bottom() - 3.0),
    );
    if plot_frame.width() < 12.0 || plot_frame.height() < 10.0 {
        return;
    }
    p.rect_filled(plot_frame, CornerRadius::ZERO, BG_VOID);
    p.rect_stroke(plot_frame, CornerRadius::ZERO, Stroke::new(0.8, BORDER_HAIRLINE), StrokeKind::Inside);

    let plot = plot_frame.shrink2(Vec2::new(2.0, 2.0));
    let b_dec = if hi.abs().max(lo.abs()) >= 100.0 { 0 } else { 1 };
    let mut hi_buf = [0u8; 24];
    let mut lo_buf = [0u8; 24];
    let hi_s = write_f64(&mut hi_buf, hi as f64, b_dec);
    let lo_s = write_f64(&mut lo_buf, lo as f64, b_dec);
    let gutter_r = plot_frame.left() - 3.0;
    p.text(
        Pos2::new(gutter_r, plot_frame.top()),
        Align2::RIGHT_TOP,
        hi_s,
        FontId::monospace(7.5),
        TEXT_SECONDARY,
    );
    p.text(
        Pos2::new(gutter_r, plot_frame.bottom()),
        Align2::RIGHT_BOTTOM,
        lo_s,
        FontId::monospace(7.5),
        TEXT_SECONDARY,
    );
    let y_of = |v: f32| -> f32 {
        let frac = ((v - lo) / span).clamp(0.0, 1.0);
        plot.bottom() - frac * plot.height()
    };

    if let Some(c) = caut_limit {
        let y = y_of(c);
        paint_dashed_line(
            p,
            Pos2::new(plot.left(), y),
            Pos2::new(plot.right(), y),
            Stroke::new(0.8, CAUT_AMBER.gamma_multiply(0.75)),
            4.0,
            3.0,
        );
    }
    if let Some(wl) = warn_limit {
        let y = y_of(wl);
        paint_dashed_line(
            p,
            Pos2::new(plot.left(), y),
            Pos2::new(plot.right(), y),
            Stroke::new(0.8, WARN_RED.gamma_multiply(0.85)),
            4.0,
            3.0,
        );
    }

    let n = ring.len();
    let dx = if n > 1 {
        plot.width() / (n - 1) as f32
    } else {
        0.0
    };
    let mut prev = Pos2::new(plot.left(), y_of(ring.get(0)));
    for i in 1..n {
        let cur = Pos2::new(plot.left() + i as f32 * dx, y_of(ring.get(i)));
        p.line_segment([prev, cur], Stroke::new(1.3, line_col));
        prev = cur;
    }
    p.circle_filled(prev, 2.0, LABEL_WHITE);
}

/// Compact quiet-dark collapsible subsection bar (`v LABEL` / `> LABEL`) with optional right-aligned summary.
/// Zero heap allocations in the hot draw loop; toggles `*open` on click and returns `*open`.
pub fn draw_collapsible_section_header(
    ui: &mut Ui,
    title: &str,
    summary: &str,
    open: &mut bool,
    accent: Color32,
) -> bool {
    let w = ui.available_width().max(80.0);
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, 16.0), Sense::click());
    if resp.clicked() {
        *open = !*open;
    }
    let p = ui.painter();
    let bg = if resp.hovered() {
        BG_CONTROL_HOVER
    } else if *open {
        crate::theme::BG_HEADER
    } else {
        BG_PANEL
    };
    p.rect_filled(rect, CornerRadius::same(1), bg);
    p.rect_stroke(
        rect,
        CornerRadius::same(1),
        Stroke::new(1.0_f32, if resp.hovered() { BORDER_STRONG } else { BORDER_HAIRLINE }),
        StrokeKind::Inside,
    );
    let chev = if *open { "v" } else { ">" };
    let chev_col = if *open { accent } else { TEXT_SECONDARY };
    p.text(
        Pos2::new(rect.left() + 6.0, rect.center().y),
        Align2::LEFT_CENTER,
        chev,
        FontId::monospace(8.5),
        chev_col,
    );
    p.text(
        Pos2::new(rect.left() + 16.0, rect.center().y),
        Align2::LEFT_CENTER,
        title,
        FontId::monospace(8.5),
        if *open { LABEL_WHITE } else { TEXT_SECONDARY },
    );
    if !summary.is_empty() {
        p.text(
            Pos2::new(rect.right() - 5.0, rect.center().y),
            Align2::RIGHT_CENTER,
            summary,
            FontId::monospace(8.0),
            if *open { DIM_NEUTRAL } else { accent },
        );
    }
    *open
}

// ---------------------------------------------------------------------------
// 3. NASA Appendix F Two-Step Hazard-Tape Guarded Control
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default)]
pub struct HazardGuardSlot {
    pub key: &'static str,
    pub armed_until_s: Option<f64>,
}

#[derive(Clone, Debug, Default)]
pub struct HazardGuardBank {
    slots: [HazardGuardSlot; 16],
    len: usize,
}

impl HazardGuardBank {
    pub fn is_armed(&self, key: &str, now_s: f64) -> bool {
        self.slots[..self.len]
            .iter()
            .find(|s| s.key == key)
            .and_then(|s| s.armed_until_s)
            .map(|until| now_s <= until)
            .unwrap_or(false)
    }

    pub fn arm(&mut self, key: &'static str, now_s: f64, timeout_s: f64) {
        if let Some(s) = self.slots[..self.len].iter_mut().find(|s| s.key == key) {
            s.armed_until_s = Some(now_s + timeout_s);
            return;
        }
        if self.len < self.slots.len() {
            self.slots[self.len] = HazardGuardSlot {
                key,
                armed_until_s: Some(now_s + timeout_s),
            };
            self.len += 1;
        }
    }

    pub fn disarm(&mut self, key: &str) {
        if let Some(s) = self.slots[..self.len].iter_mut().find(|s| s.key == key) {
            s.armed_until_s = None;
        }
    }
}

/// Paint true 45-degree black-and-yellow diagonal hazard-tape border around `rect` (NASA Appendix F).
/// Uses global `(x + y)` stripe phase across all four border strips so corners miter seamlessly.
pub fn paint_hazard_tape_border(painter: &egui::Painter, rect: Rect, thickness: f32) {
    let t = thickness.clamp(4.0, 8.0);
    if rect.width() <= 2.0 * t || rect.height() <= 2.0 * t {
        painter.rect_stroke(rect, CornerRadius::ZERO, Stroke::new(1.0_f32, HAZARD_YELLOW), StrokeKind::Inside);
        return;
    }
    let pitch = 10.0_f32;
    let stripe_w = 5.0_f32;
    let strips = [
        Rect::from_min_max(rect.left_top(), Pos2::new(rect.right(), rect.top() + t)),
        Rect::from_min_max(Pos2::new(rect.left(), rect.bottom() - t), rect.right_bottom()),
        Rect::from_min_max(Pos2::new(rect.left(), rect.top() + t), Pos2::new(rect.left() + t, rect.bottom() - t)),
        Rect::from_min_max(Pos2::new(rect.right() - t, rect.top() + t), Pos2::new(rect.right(), rect.bottom() - t)),
    ];
    // Global constant `c = x + y` defines parallel 45-degree stripes (`y = -x + c`).
    let c_min = ((rect.left() + rect.top() - pitch) / pitch).floor() * pitch;
    let c_max = rect.right() + rect.bottom() + pitch;
    for strip in strips {
        let cp = painter.with_clip_rect(strip);
        cp.rect_filled(strip, CornerRadius::ZERO, BG_VOID);
        let top = strip.top();
        let bot = strip.bottom();
        let mut c = c_min;
        while c <= c_max {
            let quad = vec![
                Pos2::new(c - top, top),
                Pos2::new(c + stripe_w - top, top),
                Pos2::new(c + stripe_w - bot, bot),
                Pos2::new(c - bot, bot),
            ];
            cp.add(egui::Shape::convex_polygon(quad, HAZARD_YELLOW, Stroke::NONE));
            c += pitch;
        }
    }
    // Crisp 1 px hairline frame encapsulating the hazard band.
    painter.rect_stroke(rect, CornerRadius::ZERO, Stroke::new(1.0_f32, BG_VOID), StrokeKind::Inside);
}

/// Two-step NASA Appendix F hazard-guarded button with `CMD` vs `CONF` status pills.
/// Returns `true` only when the operator clicks `CONFIRM` while armed.
#[allow(clippy::too_many_arguments)]
pub fn draw_hazard_guarded_control(
    ui: &mut Ui,
    guards: &mut HazardGuardBank,
    key: &'static str,
    label: &str,
    consequence: &str,
    cmd_state: &str,
    conf_state: &str,
    now_s: f64,
) -> bool {
    let armed = guards.is_armed(key, now_s);
    let mut confirmed = false;

    let frame_resp = egui::Frame::NONE
        .fill(BG_PANEL)
        .inner_margin(egui::Margin::symmetric(8, 6))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 5.0;
                ui.label(
                    egui::RichText::new(label)
                        .font(FontId::monospace(9.5))
                        .color(if armed { HAZARD_YELLOW } else { LABEL_WHITE }),
                );
                ui.label(
                    egui::RichText::new(format!("CMD:{cmd_state}"))
                        .font(FontId::monospace(8.5))
                        .color(ACT_CYAN),
                );
                ui.label(
                    egui::RichText::new(format!("CONF:{conf_state}"))
                        .font(FontId::monospace(8.5))
                        .color(if cmd_state == conf_state {
                            NOM_GREEN
                        } else {
                            CAUT_AMBER
                        }),
                );
                if !armed {
                    if sharp_button(ui, "ARM", false, CAUT_AMBER, 36.0, 17.0).clicked() {
                        guards.arm(key, now_s, 5.0);
                    }
                } else {
                    if sharp_button(ui, "EXEC", true, WARN_RED, 42.0, 17.0).clicked() {
                        guards.disarm(key);
                        confirmed = true;
                    }
                    if sharp_button(ui, "SAFE", false, TEXT_SECONDARY, 38.0, 17.0).clicked() {
                        guards.disarm(key);
                    }
                }
            });
            if armed {
                ui.label(
                    egui::RichText::new(format!("CONSEQ: {consequence}"))
                        .font(FontId::monospace(8.5))
                        .color(HAZARD_YELLOW),
                );
            }
        });
    paint_hazard_tape_border(ui.painter(), frame_resp.response.rect, 5.0);
    confirmed
}

// ---------------------------------------------------------------------------
// 4. Redundant Vector Symbology, Amber XX, ISA-101 Range Bar & Tabular Rows
// ---------------------------------------------------------------------------

/// Crisp rectangular 2 px sharp button (zero pills, zero default egui bevels).
pub fn sharp_button(
    ui: &mut Ui,
    label: &str,
    active: bool,
    accent: Color32,
    w: f32,
    h: f32,
) -> egui::Response {
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, h), Sense::click());
    let bg = if resp.is_pointer_button_down_on() {
        BG_CONTROL_PRESSED
    } else if active {
        accent.gamma_multiply(0.28)
    } else if resp.hovered() {
        BG_CONTROL_HOVER
    } else {
        BG_CONTROL
    };
    let border = if active {
        accent
    } else if resp.hovered() {
        BORDER_STRONG
    } else {
        BORDER_HAIRLINE
    };
    let fg = if active { accent } else { LABEL_WHITE };
    let p = ui.painter();
    p.rect_filled(rect, RADIUS, bg);
    p.rect_stroke(rect, RADIUS, Stroke::new(1.0, border), StrokeKind::Inside);
    p.text(
        rect.center(),
        Align2::CENTER_CENTER,
        label,
        FontId::monospace(9.0),
        fg,
    );
    resp
}

/// Paint redundant geometric alert shape (protanopia/deuteranopia safe).
pub fn paint_alert_glyph(painter: &egui::Painter, center: Pos2, level: AlertLevel, r: f32) {
    match level {
        AlertLevel::Warn => {
            // Filled equilateral triangle pointing up
            let pts = vec![
                Pos2::new(center.x, center.y - r),
                Pos2::new(center.x + r, center.y + r * 0.85),
                Pos2::new(center.x - r, center.y + r * 0.85),
            ];
            painter.add(egui::Shape::convex_polygon(
                pts,
                WARN_RED,
                Stroke::new(1.0, BG_VOID),
            ));
        }
        AlertLevel::Caut => {
            // Filled diamond
            let pts = vec![
                Pos2::new(center.x, center.y - r),
                Pos2::new(center.x + r, center.y),
                Pos2::new(center.x, center.y + r),
                Pos2::new(center.x - r, center.y),
            ];
            painter.add(egui::Shape::convex_polygon(
                pts,
                CAUT_AMBER,
                Stroke::new(1.0, BG_VOID),
            ));
        }
        AlertLevel::Adv => {
            // Hollow square
            let rect = Rect::from_center_size(center, Vec2::splat(r * 1.6));
            painter.rect_stroke(rect, CornerRadius::ZERO, Stroke::new(1.4, CAUT_AMBER), StrokeKind::Inside);
        }
    }
}

/// Zero-heap stack formatter for hot-path numeric labels (returns a view into `buf`).
pub fn write_f64<'a>(buf: &'a mut [u8], value: f64, decimals: usize) -> &'a str {
    use std::io::Write;
    if !value.is_finite() {
        let n = "XX".len().min(buf.len());
        buf[..n].copy_from_slice(b"XX");
        return std::str::from_utf8(&buf[..n]).unwrap_or("XX");
    }
    let mut cur = std::io::Cursor::new(&mut *buf);
    let _ = match decimals {
        0 => write!(cur, "{value:.0}"),
        1 => write!(cur, "{value:.1}"),
        2 => write!(cur, "{value:.2}"),
        3 => write!(cur, "{value:.3}"),
        _ => write!(cur, "{value:.2}"),
    };
    let n = cur.position() as usize;
    std::str::from_utf8(&buf[..n]).unwrap_or("XX")
}

/// Format an optional sensor value into a stack buffer; returns `"XX"` on invalid.
pub fn write_or_xx<'a>(buf: &'a mut [u8], value: Option<f64>, decimals: usize) -> (&'a str, bool) {
    match value {
        Some(v) if v.is_finite() => (write_f64(buf, v, decimals), true),
        _ => {
            let n = "XX".len().min(buf.len());
            buf[..n].copy_from_slice(b"XX");
            (std::str::from_utf8(&buf[..n]).unwrap_or("XX"), false)
        }
    }
}

/// Format an optional sensor value, returning `"XX"` on `None` or non-finite (never `"0.0"`).
/// Prefer [`write_or_xx`] in hot per-frame paths.
pub fn format_or_xx(value: Option<f64>, decimals: usize) -> (String, bool) {
    let mut buf = [0u8; 32];
    let (s, ok) = write_or_xx(&mut buf, value, decimals);
    (s.to_owned(), ok)
}

/// Draw an explicit amber `XX` invalid/stale/unpowered badge.
pub fn draw_invalid_xx(ui: &mut Ui, tag: &str) {
    let (rect, _) = ui.allocate_exact_size(Vec2::new(72.0, 14.0), Sense::hover());
    let p = ui.painter();
    p.rect_filled(rect, RADIUS, BG_VOID);
    p.rect_stroke(rect, RADIUS, Stroke::new(1.0, XX_AMBER), StrokeKind::Inside);
    p.text(
        rect.center(),
        Align2::CENTER_CENTER,
        format!("XX {tag}"),
        FontId::monospace(8.5),
        XX_AMBER,
    );
}

/// Paint a dashed line segment for unpowered/open bus or flow paths (NASA F.5.9.e).
pub fn paint_dashed_line(
    painter: &egui::Painter,
    a: Pos2,
    b: Pos2,
    stroke: Stroke,
    dash: f32,
    gap: f32,
) {
    let delta = b - a;
    let len = delta.length();
    if len <= 1e-3 {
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

/// Paint a crisp P&ID bowtie valve symbol:
/// - open & matched: hollow bowtie in NOM_GREEN
/// - closed & matched: filled bowtie with perpendicular bar in TEXT_SECONDARY
/// - CMD != SW mismatch: amber crossed/hatched bowtie
pub fn paint_valve_symbol(
    painter: &egui::Painter,
    center: Pos2,
    size: f32,
    open: bool,
    mismatch: bool,
) {
    let hw = size * 0.65;
    let hh = size * 0.45;
    let left_tri = vec![
        Pos2::new(center.x - hw, center.y - hh),
        Pos2::new(center.x - hw, center.y + hh),
        center,
    ];
    let right_tri = vec![
        Pos2::new(center.x + hw, center.y - hh),
        Pos2::new(center.x + hw, center.y + hh),
        center,
    ];
    if mismatch {
        painter.add(egui::Shape::convex_polygon(
            left_tri,
            CAUT_AMBER.gamma_multiply(0.35),
            Stroke::new(1.2, CAUT_AMBER),
        ));
        painter.add(egui::Shape::convex_polygon(
            right_tri,
            CAUT_AMBER.gamma_multiply(0.35),
            Stroke::new(1.2, CAUT_AMBER),
        ));
        painter.line_segment(
            [
                Pos2::new(center.x - hw, center.y - hh - 2.0),
                Pos2::new(center.x + hw, center.y + hh + 2.0),
            ],
            Stroke::new(1.3, CAUT_AMBER),
        );
    } else if open {
        painter.add(egui::Shape::convex_polygon(
            left_tri,
            BG_VOID,
            Stroke::new(1.2, NOM_GREEN),
        ));
        painter.add(egui::Shape::convex_polygon(
            right_tri,
            BG_VOID,
            Stroke::new(1.2, NOM_GREEN),
        ));
    } else {
        painter.add(egui::Shape::convex_polygon(
            left_tri,
            TEXT_SECONDARY,
            Stroke::new(1.0, LABEL_WHITE),
        ));
        painter.add(egui::Shape::convex_polygon(
            right_tri,
            TEXT_SECONDARY,
            Stroke::new(1.0, LABEL_WHITE),
        ));
        painter.line_segment(
            [
                Pos2::new(center.x, center.y - hh - 2.0),
                Pos2::new(center.x, center.y + hh + 2.0),
            ],
            Stroke::new(1.4, LABEL_WHITE),
        );
    }
}

/// Draw an ISA-101 operating-range bar with quiet-dark normal band, caution/warning ticks,
/// live marker, vector trend chevron, and amber `XX` fallback when `value_opt` is `None`.
#[allow(clippy::too_many_arguments)]
pub fn draw_isa101_bar(
    ui: &mut Ui,
    label: &str,
    value_opt: Option<f64>,
    decimals: usize,
    unit: &str,
    min: f64,
    max: f64,
    nom_lo: f64,
    nom_hi: f64,
    warn_lo: f64,
    warn_hi: f64,
    trend: i8,
) {
    let w = ui.available_width().max(150.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(w, 17.0), Sense::hover());
    let p = ui.painter();

    // Label left
    p.text(
        Pos2::new(rect.left(), rect.center().y),
        Align2::LEFT_CENTER,
        label,
        FontId::monospace(9.5),
        TEXT_SECONDARY,
    );

    // Value + Unit right
    let (val_str, valid) = format_or_xx(value_opt, decimals);
    let val_col = if !valid {
        XX_AMBER
    } else {
        let v = value_opt.unwrap_or(0.0);
        if v < warn_lo || v > warn_hi {
            WARN_RED
        } else if v < nom_lo || v > nom_hi {
            CAUT_AMBER
        } else {
            LABEL_WHITE
        }
    };

    let unit_x = rect.right();
    p.text(
        Pos2::new(unit_x, rect.center().y),
        Align2::RIGHT_CENTER,
        unit,
        FontId::monospace(8.5),
        ACT_CYAN,
    );
    let val_x = unit_x - (unit.len().max(1) as f32 * 5.6 + 4.0);
    p.text(
        Pos2::new(val_x, rect.center().y),
        Align2::RIGHT_CENTER,
        &val_str,
        FontId::monospace(10.0),
        val_col,
    );

    // Operating-range bar in the middle
    let bar_left = rect.left() + (w * 0.36).clamp(62.0, 96.0);
    let bar_right = (val_x - 46.0).max(bar_left + 32.0);
    let bar = Rect::from_min_max(
        Pos2::new(bar_left, rect.center().y - 4.5),
        Pos2::new(bar_right, rect.center().y + 4.5),
    );
    p.rect_filled(bar, CornerRadius::ZERO, BG_VOID);
    p.rect_stroke(bar, CornerRadius::ZERO, Stroke::new(1.0, BORDER_HAIRLINE), StrokeKind::Inside);

    let span = (max - min).max(1e-6);
    let x_of = |v: f64| -> f32 {
        let f = ((v - min) / span).clamp(0.0, 1.0) as f32;
        bar.left() + f * bar.width()
    };

    // Quiet-dark normal operating band
    let nx0 = x_of(nom_lo);
    let nx1 = x_of(nom_hi);
    p.rect_filled(
        Rect::from_min_max(Pos2::new(nx0, bar.top() + 1.0), Pos2::new(nx1, bar.bottom() - 1.0)),
        CornerRadius::ZERO,
        Color32::from_rgb(0x1D, 0x29, 0x38),
    );

    // Caution & Warning limit ticks
    for tick_v in [nom_lo, nom_hi] {
        let tx = x_of(tick_v);
        p.line_segment(
            [Pos2::new(tx, bar.top()), Pos2::new(tx, bar.bottom())],
            Stroke::new(1.0, CAUT_AMBER.gamma_multiply(0.8)),
        );
    }
    for tick_v in [warn_lo, warn_hi] {
        if tick_v > min && tick_v < max {
            let tx = x_of(tick_v);
            p.line_segment(
                [Pos2::new(tx, bar.top()), Pos2::new(tx, bar.bottom())],
                Stroke::new(1.2, WARN_RED),
            );
        }
    }

    if let Some(v) = value_opt.filter(|v| v.is_finite()) {
        let mx = x_of(v);
        p.line_segment(
            [Pos2::new(mx, bar.top() - 1.0), Pos2::new(mx, bar.bottom() + 1.0)],
            Stroke::new(2.0, val_col),
        );
        // Vector trend chevron right of bar
        let cx = bar.right() + 6.0;
        let cy = rect.center().y;
        if trend > 0 {
            p.line_segment([Pos2::new(cx - 2.5, cy + 2.0), Pos2::new(cx, cy - 2.5)], Stroke::new(1.2, ACT_CYAN));
            p.line_segment([Pos2::new(cx, cy - 2.5), Pos2::new(cx + 2.5, cy + 2.0)], Stroke::new(1.2, ACT_CYAN));
        } else if trend < 0 {
            p.line_segment([Pos2::new(cx - 2.5, cy - 2.0), Pos2::new(cx, cy + 2.5)], Stroke::new(1.2, ACT_CYAN));
            p.line_segment([Pos2::new(cx, cy + 2.5), Pos2::new(cx + 2.5, cy - 2.0)], Stroke::new(1.2, ACT_CYAN));
        } else {
            p.line_segment([Pos2::new(cx - 2.5, cy), Pos2::new(cx + 2.5, cy)], Stroke::new(1.1, DIM_NEUTRAL));
        }
    }
}

/// Tabular row: `LABEL | VALUE | UNIT | LIMIT | STAT` with aligned B612 Mono columns.
#[allow(clippy::too_many_arguments)]
pub fn draw_tabular_row(
    ui: &mut Ui,
    label: &str,
    value_opt: Option<&str>,
    unit: &str,
    limit: &str,
    stat: &str,
    stat_col: Color32,
) {
    let w = ui.available_width().max(180.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(w, 15.0), Sense::hover());
    let p = ui.painter();
    let cy = rect.center().y;

    let (val_text, val_col) = match value_opt {
        Some(v) => (v, LABEL_WHITE),
        None => ("XX", XX_AMBER),
    };

    p.text(Pos2::new(rect.left(), cy), Align2::LEFT_CENTER, label, FontId::monospace(9.0), TEXT_SECONDARY);
    if limit.is_empty() && unit.is_empty() {
        p.text(Pos2::new(rect.left() + w * 0.78, cy), Align2::RIGHT_CENTER, val_text, FontId::monospace(9.0), val_col);
    } else if limit.is_empty() {
        p.text(Pos2::new(rect.left() + w * 0.68, cy), Align2::RIGHT_CENTER, val_text, FontId::monospace(9.0), val_col);
        p.text(Pos2::new(rect.left() + w * 0.70, cy), Align2::LEFT_CENTER, unit, FontId::monospace(8.2), ACT_CYAN);
    } else {
        p.text(Pos2::new(rect.left() + w * 0.48, cy), Align2::RIGHT_CENTER, val_text, FontId::monospace(9.0), val_col);
        if !unit.is_empty() {
            p.text(Pos2::new(rect.left() + w * 0.50, cy), Align2::LEFT_CENTER, unit, FontId::monospace(8.2), ACT_CYAN);
        }
        p.text(Pos2::new(rect.left() + w * 0.80, cy), Align2::RIGHT_CENTER, limit, FontId::monospace(8.2), DIM_NEUTRAL);
    }
    p.text(Pos2::new(rect.right(), cy), Align2::RIGHT_CENTER, stat, FontId::monospace(8.2), stat_col);
}

/// Flat, sharp-edged aerospace slider (2 px radius max, 1 px hairline border, crisp rectangular thumb).
pub fn draw_sharp_slider(
    ui: &mut Ui,
    label: &str,
    value: &mut f32,
    min: f32,
    max: f32,
) -> bool {
    let w = ui.available_width().max(180.0);
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, 16.0), Sense::click_and_drag());
    let p = ui.painter();
    let cy = rect.center().y;

    let lbl_w = 62.0_f32;
    let val_w = 42.0_f32;
    let track = Rect::from_min_max(
        Pos2::new(rect.left() + lbl_w, cy - 4.5),
        Pos2::new(rect.right() - val_w, cy + 4.5),
    );

    let mut changed = false;
    if (resp.clicked() || resp.dragged()) && track.width() > 2.0 {
        if let Some(pos) = resp.interact_pointer_pos() {
            let t = ((pos.x - track.left()) / track.width()).clamp(0.0, 1.0);
            let new_val = min + t * (max - min);
            if (new_val - *value).abs() > 1e-4 {
                *value = new_val;
                changed = true;
            }
        }
    }

    let frac = ((*value - min) / (max - min).max(1e-6)).clamp(0.0, 1.0);
    p.text(Pos2::new(rect.left(), cy), Align2::LEFT_CENTER, label, FontId::monospace(8.8), TEXT_SECONDARY);
    p.rect_filled(track, RADIUS, BG_PANEL);
    if frac > 0.005 {
        let fill = Rect::from_min_size(track.min, Vec2::new(track.width() * frac, track.height()));
        p.rect_filled(fill, RADIUS, ACT_CYAN.gamma_multiply(0.55));
    }
    p.rect_stroke(track, RADIUS, Stroke::new(1.0_f32, BORDER_HAIRLINE), StrokeKind::Inside);

    let thumb_x = track.left() + track.width() * frac;
    let thumb = Rect::from_center_size(Pos2::new(thumb_x, cy), Vec2::new(5.0, 12.0));
    p.rect_filled(thumb, CornerRadius::same(1), LABEL_WHITE);
    p.rect_stroke(thumb, CornerRadius::same(1), Stroke::new(1.0_f32, BG_VOID), StrokeKind::Inside);

    let mut buf = [0u8; 24];
    let v_str = write_f64(&mut buf, (*value * 100.0) as f64, 0);
    p.text(
        Pos2::new(rect.right(), cy),
        Align2::RIGHT_CENTER,
        format!("{v_str}%"),
        FontId::monospace(8.8),
        LABEL_WHITE,
    );
    changed
}

// ---------------------------------------------------------------------------
// 5. Phase 14a Stage 2 Unit Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn alert_state_machine_flash_10s_ack_inhibit_and_confirm() {
        let mut sm = AlertStateMachine::default();
        sm.begin_tick(1.0, PhaseInhibit::None);
        sm.assert_alert(
            "rail_12v_drop",
            AlertLevel::Warn,
            "ELEC",
            "RAIL 12V ACT DROP",
            "BUS TIE",
            "OPEN",
            false,
            false,
        );
        sm.assert_alert(
            "bms_cold",
            AlertLevel::Caut,
            "ELEC",
            "BMS COLD-SOAK INHIB",
            "BATT HTR",
            "ON",
            false,
            true,
        );

        assert_eq!(sm.active_counts(), (1, 1, 0, 0));
        assert!(sm.any_unack_warn(2.0));
        assert!(sm.any_unack_caut(2.0));

        // After 10.0 s without ACK, flash terminates automatically (NASA F.5.11.e)
        assert!(!sm.any_unack_warn(11.1));
        assert!(!sm.any_unack_caut(11.1));

        // Single-action ACK / SILENCE stops flashing immediately
        sm.ack_silence();
        assert!(sm.silenced);
        assert!(!sm.any_unack_warn(2.0));
        assert!(!sm.any_unack_caut(2.0));

        // Phase inhibit logs inhibitable L2 alerts to STATUS while keeping L3 WARN active
        sm.begin_tick(12.0, PhaseInhibit::DescentInhib);
        sm.assert_alert(
            "rail_12v_drop",
            AlertLevel::Warn,
            "ELEC",
            "RAIL 12V ACT DROP",
            "BUS TIE",
            "OPEN",
            true,
            false,
        );
        sm.assert_alert(
            "bms_cold",
            AlertLevel::Caut,
            "ELEC",
            "BMS COLD-SOAK INHIB",
            "BATT HTR",
            "ON",
            false,
            true,
        );
        assert_eq!(sm.active_counts(), (1, 0, 0, 1));
        assert!(sm.active_slice()[0].confirmed);
        assert!(sm.active_slice()[1].inhibited);

        // Individual suppression moves alert to STATUS
        sm.toggle_suppress("rail_12v_drop");
        assert_eq!(sm.active_counts(), (0, 0, 0, 2));
    }

    #[test]
    fn amber_xx_never_formats_invalid_as_zero() {
        assert_eq!(format_or_xx(None, 1), ("XX".to_owned(), false));
        assert_eq!(format_or_xx(Some(f64::NAN), 2), ("XX".to_owned(), false));
        assert_eq!(format_or_xx(Some(f64::INFINITY), 1), ("XX".to_owned(), false));
        assert_eq!(format_or_xx(Some(28.4), 1), ("28.4".to_owned(), true));
    }

    #[test]
    fn hazard_guard_two_step_arm_and_timeout() {
        let mut bank = HazardGuardBank::default();
        assert!(!bank.is_armed("bms_ovrd", 10.0));
        bank.arm("bms_ovrd", 10.0, 5.0);
        assert!(bank.is_armed("bms_ovrd", 12.0));
        assert!(!bank.is_armed("bms_ovrd", 15.1));
        bank.arm("bms_ovrd", 20.0, 5.0);
        bank.disarm("bms_ovrd");
        assert!(!bank.is_armed("bms_ovrd", 21.0));
    }

    #[test]
    fn rolling_sparkline_fixed_capacity_wrap_and_trend() {
        let mut ring = RollingSparkline::<4>::new(1.0);
        assert!(ring.is_empty());
        ring.push(10.0);
        ring.push(11.0);
        ring.push(12.0);
        ring.push(13.0);
        ring.push(14.0); // wraps over 10.0
        assert_eq!(ring.len(), 4);
        assert_eq!(ring.get(0), 11.0);
        assert_eq!(ring.get(3), 14.0);
        assert_eq!(ring.min_max(), (11.0, 14.0));
        assert_eq!(ring.trend_dir(0.2), 1);
    }

    #[test]
    fn hazard_tape_border_renders_true_45_degree_alternating_black_yellow_stripes() {
        let ctx = egui::Context::default();
        let raw = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(160.0, 64.0))),
            ..Default::default()
        };
        let target = Rect::from_min_size(Pos2::ZERO, Vec2::new(160.0, 64.0));
        let full = ctx.run(raw, |ctx| {
            let p = ctx.layer_painter(egui::LayerId::background());
            p.rect_filled(target, CornerRadius::ZERO, BG_PANEL);
            paint_hazard_tape_border(&p, target, 6.0);
        });
        let prims = ctx.tessellate(full.shapes, 1.0);
        let (w, h) = (160usize, 64usize);
        let mut fb = vec![[0u8; 3]; w * h];
        for prim in &prims {
            let egui::epaint::Primitive::Mesh(mesh) = &prim.primitive else { continue };
            let clip = prim.clip_rect;
            let cx0 = clip.min.x.floor().max(0.0) as i32;
            let cy0 = clip.min.y.floor().max(0.0) as i32;
            let cx1 = clip.max.x.ceil().min(w as f32) as i32;
            let cy1 = clip.max.y.ceil().min(h as f32) as i32;
            for tri in mesh.indices.chunks_exact(3) {
                let (v0, v1, v2) = (
                    &mesh.vertices[tri[0] as usize],
                    &mesh.vertices[tri[1] as usize],
                    &mesh.vertices[tri[2] as usize],
                );
                let (x0, y0) = (v0.pos.x, v0.pos.y);
                let (x1, y1) = (v1.pos.x, v1.pos.y);
                let (x2, y2) = (v2.pos.x, v2.pos.y);
                let area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
                if area.abs() < 1e-6 { continue; }
                let inv = 1.0 / area;
                let bx0 = x0.min(x1).min(x2).floor().max(cx0 as f32) as i32;
                let by0 = y0.min(y1).min(y2).floor().max(cy0 as f32) as i32;
                let bx1 = x0.max(x1).max(x2).ceil().min(cx1 as f32) as i32;
                let by1 = y0.max(y1).max(y2).ceil().min(cy1 as f32) as i32;
                for py in by0..by1 {
                    let fy = py as f32 + 0.5;
                    for px in bx0..bx1 {
                        let fx = px as f32 + 0.5;
                        let w0 = ((x1 - fx) * (y2 - fy) - (x2 - fx) * (y1 - fy)) * inv;
                        let w1 = ((x2 - fx) * (y0 - fy) - (x0 - fx) * (y2 - fy)) * inv;
                        let w2 = 1.0 - w0 - w1;
                        if w0 >= -1e-4 && w1 >= -1e-4 && w2 >= -1e-4 {
                            let alpha = v0.color.a() as f32 * w0
                                + v1.color.a() as f32 * w1
                                + v2.color.a() as f32 * w2;
                            if alpha > 128.0 {
                                let r = (v0.color.r() as f32 * w0 + v1.color.r() as f32 * w1 + v2.color.r() as f32 * w2).round() as u8;
                                let g = (v0.color.g() as f32 * w0 + v1.color.g() as f32 * w1 + v2.color.g() as f32 * w2).round() as u8;
                                let b = (v0.color.b() as f32 * w0 + v1.color.b() as f32 * w1 + v2.color.b() as f32 * w2).round() as u8;
                                fb[py as usize * w + px as usize] = [r, g, b];
                            }
                        }
                    }
                }
            }
        }
        let is_yellow = |x: usize, y: usize| -> bool {
            let c = fb[y * w + x];
            c[0] > 180 && c[1] > 140 && c[2] < 100
        };
        let is_dark = |x: usize, y: usize| -> bool {
            let c = fb[y * w + x];
            c[0] < 30 && c[1] < 30 && c[2] < 35
        };
        // All 4 borders must contain both yellow and matte black pixels.
        let top = (1..159).any(|x| is_yellow(x, 3)) && (1..159).any(|x| is_dark(x, 3));
        let bot = (1..159).any(|x| is_yellow(x, 60)) && (1..159).any(|x| is_dark(x, 60));
        let left = (6..58).any(|y| is_yellow(3, y)) && (6..58).any(|y| is_dark(3, y));
        let right = (6..58).any(|y| is_yellow(156, y)) && (6..58).any(|y| is_dark(156, y));
        assert!(top && bot && left && right, "borders missing black/yellow: t={top} b={bot} l={left} r={right}");
        // Interior must have zero yellow bleed.
        for y in 12..52 {
            for x in 12..148 {
                assert!(!is_yellow(x, y), "yellow bleed into interior at ({x},{y})");
            }
        }
        // 45-degree polarity check on top strip: moving (x+2, y-2) stays along stripe; (x+5, y) flips.
        let sample_x = (20..120).find(|&x| is_yellow(x, 4) && !is_yellow(x - 1, 4)).expect("stripe rising edge");
        assert!(is_yellow(sample_x + 2, 2), "expected 45-deg stripe continuity at ({},2)", sample_x + 2);
        assert!(!is_yellow(sample_x + 5, 4), "expected alternating black stripe 5 px right of ({sample_x},4)");
    }
}
