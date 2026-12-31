//! Phase 12 (Track 5): Compact Flight Replay Bar & T-10 s Incident Forensics Strip.

use egui::{Align2, Color32, CornerRadius, FontId, Frame, Margin, Pos2, Rect, Sense, Stroke, Vec2};
use sim::replay::{
    record_sample_incident_replay, scrub_replay_to_time, ReplayFile, ReplayMarkerKind,
    ReplayTelemetrySample,
};

pub const REPLAY_SPEEDS: [f32; 6] = [0.25, 1.0, 2.0, 4.0, 8.0, 16.0];

#[derive(Clone)]
pub struct ReplayUiState {
    pub active: bool,
    pub playing: bool,
    pub speed: f32,
    pub current_t_s: f64,
    pub forensics_open: bool,
    pub replay: Option<ReplayFile>,
    pub current_sample: ReplayTelemetrySample,
    pub last_status: String,
}

impl Default for ReplayUiState {
    fn default() -> Self {
        Self {
            active: false,
            playing: false,
            speed: 1.0,
            current_t_s: 0.0,
            forensics_open: true,
            replay: None,
            current_sample: ReplayTelemetrySample::default(),
            last_status: String::new(),
        }
    }
}

impl ReplayUiState {
    pub fn load_replay(&mut self, rf: ReplayFile) {
        let t0 = rf.header.initial_state.t_s;
        let (_snap, sample) = scrub_replay_to_time(&rf, t0);
        self.current_t_s = t0;
        self.current_sample = sample;
        self.replay = Some(rf);
        self.active = true;
        self.playing = false;
        self.last_status = "Loaded .cslrep".to_owned();
    }

    pub fn scrub_to(&mut self, target_t_s: f64) {
        if let Some(ref rf) = self.replay {
            let t0 = rf.header.initial_state.t_s;
            let t_end = t0 + rf.duration_s;
            let clamped = target_t_s.clamp(t0, t_end);
            let (_snap, sample) = scrub_replay_to_time(rf, clamped);
            self.current_t_s = clamped;
            self.current_sample = sample;
        }
    }

    /// Jump directly to `T - 10 s` before impact/contact with the Incident Forensics panel open.
    pub fn jump_to_incident_forensics(&mut self, craft_id: &str) {
        if self.replay.is_none() {
            let rf = record_sample_incident_replay(craft_id, "live_session");
            self.replay = Some(rf);
        }
        if let Some(ref rf) = self.replay {
            let t_target = rf.incident_forensics_t_s();
            let (_snap, sample) = scrub_replay_to_time(rf, t_target);
            self.current_t_s = t_target;
            self.current_sample = sample;
            self.active = true;
            self.playing = false;
            self.forensics_open = true;
            self.last_status = format!("Incident Forensics T-10 s (t={t_target:.2} s)");
        }
    }

    pub fn tick(&mut self, real_dt_s: f64) {
        if !self.active || !self.playing {
            return;
        }
        let Some(ref rf) = self.replay else {
            return;
        };
        let t_end = rf.header.initial_state.t_s + rf.duration_s;
        let next_t = self.current_t_s + real_dt_s * (self.speed as f64);
        if next_t >= t_end {
            self.scrub_to(t_end);
            self.playing = false;
        } else {
            self.scrub_to(next_t);
        }
    }
}

fn marker_color(m: ReplayMarkerKind) -> Color32 {
    match m {
        ReplayMarkerKind::Ignition | ReplayMarkerKind::Pdi => Color32::from_rgb(92, 210, 148),
        ReplayMarkerKind::UllageWarmFault | ReplayMarkerKind::DustDropout | ReplayMarkerKind::LosAos { .. } => {
            Color32::from_rgb(248, 196, 86)
        }
        ReplayMarkerKind::EdacUe | ReplayMarkerKind::CrushCoreYield | ReplayMarkerKind::VehicleBreakup => {
            Color32::from_rgb(248, 102, 96)
        }
        ReplayMarkerKind::Contact => Color32::from_rgb(122, 196, 248),
        ReplayMarkerKind::FdirAction => Color32::from_rgb(248, 196, 86),
    }
}

/// Render the compact Replay Bar + synchronized T-10 s Incident Forensics strip when active.
pub fn show_replay_bar(
    ctx: &egui::Context,
    screen: Rect,
    state: &mut ReplayUiState,
    opacity: f32,
) {
    if !state.active {
        return;
    }
    let Some(rf) = state.replay.clone() else {
        return;
    };
    let t0 = rf.header.initial_state.t_s;
    let t_end = (t0 + rf.duration_s).max(t0 + 0.1);
    let dur = (t_end - t0).max(0.1);
    let w = (screen.width() - 48.0).min(760.0).max(420.0);
    let pos = Pos2::new((screen.center().x - w * 0.5).max(screen.left() + 12.0), screen.top() + 86.0);
    let bg = Color32::from_rgba_unmultiplied(15, 19, 25, ((opacity.clamp(0.75, 0.96)) * 255.0) as u8);
    let border = Color32::from_rgb(86, 138, 186);

    egui::Area::new(egui::Id::new("cislunar_replay_bar"))
        .fixed_pos(pos)
        .order(egui::Order::Foreground)
        .interactable(true)
        .show(ctx, |ui| {
            Frame::new()
                .fill(bg)
                .stroke(Stroke::new(1.2, border))
                .corner_radius(CornerRadius::same(2))
                .inner_margin(Margin::symmetric(10, 7))
                .show(ui, |ui| {
                    ui.set_min_width(w - 20.0);
                    ui.set_max_width(w - 20.0);
                    ui.spacing_mut().item_spacing.y = 4.0;

                    // Header + playback controls
                    ui.horizontal(|ui| {
                        ui.label(
                            egui::RichText::new("FLIGHT REPLAY")
                                .font(FontId::monospace(11.5))
                                .color(Color32::from_rgb(138, 206, 252)),
                        );
                        ui.label(
                            egui::RichText::new(format!(
                                "[{} · {:.2}s / {:.2}s]",
                                rf.header.craft_id, state.current_t_s, t_end
                            ))
                            .font(FontId::monospace(10.0))
                            .color(Color32::from_rgb(208, 216, 226)),
                        );
                        ui.add_space(6.0);
                        let play_lbl = if state.playing { "PAUSE" } else { "PLAY" };
                        if ui.small_button(play_lbl).clicked() {
                            state.playing = !state.playing;
                        }
                        for &spd in &REPLAY_SPEEDS {
                            let sel = (state.speed - spd).abs() < 1e-3;
                            let txt = if spd < 1.0 {
                                format!("{spd:.2}x")
                            } else {
                                format!("{spd:.0}x")
                            };
                            if ui.selectable_label(sel, egui::RichText::new(txt).font(FontId::monospace(9.5))).clicked() {
                                state.speed = spd;
                            }
                        }
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui.small_button("Close").clicked() {
                                state.active = false;
                                state.playing = false;
                            }
                            if ui.selectable_label(state.forensics_open, "Forensics").clicked() {
                                state.forensics_open = !state.forensics_open;
                            }
                            if ui.small_button("T-10s").clicked() {
                                let t_f = rf.incident_forensics_t_s();
                                state.scrub_to(t_f);
                                state.playing = false;
                            }
                        });
                    });

                    // Timeline scrub bar with color-coded event markers
                    let bar_h = 28.0_f32;
                    let (bar_rect, resp) = ui.allocate_exact_size(
                        Vec2::new(ui.available_width(), bar_h),
                        Sense::click_and_drag(),
                    );
                    if resp.clicked() || resp.dragged() {
                        if let Some(p) = resp.interact_pointer_pos() {
                            let frac = ((p.x - bar_rect.left()) / bar_rect.width().max(1.0)).clamp(0.0, 1.0);
                            state.scrub_to(t0 + (frac as f64) * dur);
                            state.playing = false;
                        }
                    }
                    let painter = ui.painter_at(bar_rect);
                    let track = Rect::from_min_max(
                        Pos2::new(bar_rect.left(), bar_rect.top() + 12.0),
                        Pos2::new(bar_rect.right(), bar_rect.top() + 18.0),
                    );
                    painter.rect_filled(track, 2.0, Color32::from_rgb(30, 38, 48));
                    let cur_frac = ((state.current_t_s - t0) / dur).clamp(0.0, 1.0) as f32;
                    let cur_x = track.left() + cur_frac * track.width();
                    let fill_rect = Rect::from_min_max(track.min, Pos2::new(cur_x, track.max.y));
                    painter.rect_filled(fill_rect, 2.0, Color32::from_rgb(82, 166, 232));

                    for (mt, mk, _detail) in rf.markers() {
                        let mf = ((mt - t0) / dur).clamp(0.0, 1.0) as f32;
                        let mx = track.left() + mf * track.width();
                        let col = marker_color(mk);
                        painter.line_segment(
                            [Pos2::new(mx, bar_rect.top() + 2.0), Pos2::new(mx, bar_rect.bottom() - 2.0)],
                            Stroke::new(1.6, col),
                        );
                        painter.text(
                            Pos2::new(mx + 2.0, bar_rect.top() + 1.0),
                            Align2::LEFT_TOP,
                            mk.short_label(),
                            FontId::monospace(8.5),
                            col,
                        );
                    }
                    // Playhead knob
                    painter.circle_filled(Pos2::new(cur_x, track.center().y), 5.0, Color32::from_rgb(240, 246, 252));

                    // Synchronized Incident Forensics Strip
                    if state.forensics_open {
                        ui.separator();
                        let s = &state.current_sample;
                        let valve_mismatch = s.valve_pintle_open != s.valve_microswitch_open;
                        let lbl = Color32::from_rgb(176, 190, 206);
                        let val = Color32::from_rgb(232, 238, 244);
                        let warn = Color32::from_rgb(250, 196, 84);
                        let err = Color32::from_rgb(255, 114, 108);

                        ui.horizontal_wrapped(|ui| {
                            ui.spacing_mut().item_spacing.x = 12.0;
                            ui.label(egui::RichText::new(format!("PHASE: {}", s.phase)).font(FontId::monospace(10.0)).color(if s.phase == "CRASHED" { err } else { val }));
                            ui.label(egui::RichText::new(format!("HAT: {:.1} m", s.hat_m)).font(FontId::monospace(10.0)).color(val));
                            ui.label(egui::RichText::new(format!("Vd: {:.1} m/s", s.v_down_mps)).font(FontId::monospace(10.0)).color(if s.v_down_mps > 12.0 { warn } else { val }));
                            ui.label(egui::RichText::new(format!("THR: {:.0}%", s.throttle * 100.0)).font(FontId::monospace(10.0)).color(val));
                            ui.label(egui::RichText::new(format!("O/F: {:.2}", s.of_ratio)).font(FontId::monospace(10.0)).color(if s.of_ratio < 3.0 { warn } else { val }));
                        });
                        ui.horizontal_wrapped(|ui| {
                            ui.spacing_mut().item_spacing.x = 12.0;
                            ui.label(egui::RichText::new(format!(
                                "LOX: {:.0} kPa / {:.1} K / {:.0}% ullage",
                                s.lox_p_kpa, s.lox_t_k, s.lox_ullage_pct
                            )).font(FontId::monospace(9.8)).color(if s.lox_t_k > 95.0 { warn } else { lbl }));
                            ui.label(egui::RichText::new(format!(
                                "CH4: {:.0} kPa / {:.1} K / {:.0}% ullage",
                                s.ch4_p_kpa, s.ch4_t_k, s.ch4_ullage_pct
                            )).font(FontId::monospace(9.8)).color(lbl));
                        });
                        ui.horizontal_wrapped(|ui| {
                            ui.spacing_mut().item_spacing.x = 12.0;
                            ui.label(egui::RichText::new(format!(
                                "VALVE Pintle={} / MicroSw={}",
                                if s.valve_pintle_open { "OPEN" } else { "SHUT" },
                                if s.valve_microswitch_open { "OPEN" } else { "SHUT" },
                            )).font(FontId::monospace(9.8)).color(if valve_mismatch { err } else { val }));
                            ui.label(egui::RichText::new(format!(
                                "V_bus A/B: {:.1}V / {:.1}V",
                                s.v_bus_a_v, s.v_bus_b_v
                            )).font(FontId::monospace(9.8)).color(if s.v_bus_a_v < 24.0 { warn } else { val }));
                            ui.label(egui::RichText::new(format!(
                                "EKF Est-Truth: {:.2} m / {:.2} m/s",
                                s.ekf_pos_err_m, s.ekf_vel_err_mps
                            )).font(FontId::monospace(9.8)).color(if s.ekf_pos_err_m > 1.5 { warn } else { lbl }));
                        });
                    }
                });
        });
}
