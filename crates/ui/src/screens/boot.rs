//! `BootLoading` screen: Cislunar branding intro transitioning into a looping
//! cross-fade slideshow of curated public-domain NASA Apollo photographs.

use egui::{Align2, Color32, FontId, Pos2, Rect, Stroke, Ui, Vec2};

use crate::contracts::{LoaderProgress, SplashSlide};

const BRAND_INTRO_S: f32 = 2.4;
const SLIDE_HOLD_S: f32 = 4.8;
const CROSSFADE_S: f32 = 1.2;

/// Visual state for the boot splash slideshow.
#[derive(Debug, Clone)]
pub struct BootSplashState {
    pub elapsed_s: f32,
    pub slides: Vec<SplashSlide>,
}

impl BootSplashState {
    pub fn new(slides: Vec<SplashSlide>) -> Self {
        Self {
            elapsed_s: 0.0,
            slides,
        }
    }

    pub fn tick(&mut self, dt_s: f32) {
        self.elapsed_s += dt_s.max(0.0);
    }

    pub fn reset(&mut self) {
        self.elapsed_s = 0.0;
    }
}

/// Optional action emitted by the boot splash screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BootAction {
    None,
    ContinueToMenu,
}

/// Render the full-viewport boot splash screen.
pub fn show(ui: &mut Ui, state: &BootSplashState, progress: &LoaderProgress) -> BootAction {
    let rect = ui.max_rect();
    let painter = ui.painter_at(rect);

    // Base deep-space background.
    painter.rect_filled(rect, 0.0, Color32::from_rgb(6, 8, 14));

    let in_intro = state.elapsed_s < BRAND_INTRO_S || state.slides.is_empty();
    let mut active_slide: Option<&SplashSlide> = None;

    if !state.slides.is_empty() && state.elapsed_s >= BRAND_INTRO_S {
        let slide_time = state.elapsed_s - BRAND_INTRO_S;
        let cycle = SLIDE_HOLD_S;
        let count = state.slides.len();
        let idx = ((slide_time / cycle).floor() as usize) % count;
        let next_idx = (idx + 1) % count;
        let local_t = slide_time % cycle;

        // Cross-fade factor in [0.0, 1.0] near the end of each slide.
        let fade_out = if local_t > cycle - CROSSFADE_S {
            ((local_t - (cycle - CROSSFADE_S)) / CROSSFADE_S).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let intro_fade = (slide_time / 0.9).clamp(0.0, 1.0);

        let cur = &state.slides[idx];
        let next = &state.slides[next_idx];
        active_slide = Some(if fade_out > 0.5 { next } else { cur });

        // Subtle Ken Burns zoom/drift factor normalized over the slide hold.
        let kb_cur = (local_t / cycle).clamp(0.0, 1.0);
        paint_slide_backdrop(&painter, rect, cur, kb_cur, intro_fade * (1.0 - fade_out));
        if fade_out > 0.0 {
            paint_slide_backdrop(&painter, rect, next, 0.0, intro_fade * fade_out);
        }

        // Gentle dark vignette along bottom for legibility of progress & credit.
        let scrim = Rect::from_min_max(
            Pos2::new(rect.left(), rect.bottom() - 170.0),
            rect.right_bottom(),
        );
        painter.rect_filled(scrim, 0.0, Color32::from_rgba_unmultiplied(4, 6, 12, 195));

        // Slide metadata card (left above progress bar).
        let meta_slide = active_slide.unwrap_or(cur);
        let text_alpha = (intro_fade * 255.0) as u8;
        painter.text(
            Pos2::new(rect.left() + 36.0, rect.bottom() - 108.0),
            Align2::LEFT_BOTTOM,
            &meta_slide.mission,
            FontId::proportional(13.0),
            Color32::from_rgba_unmultiplied(180, 196, 224, text_alpha),
        );
        painter.text(
            Pos2::new(rect.left() + 36.0, rect.bottom() - 80.0),
            Align2::LEFT_BOTTOM,
            &meta_slide.title,
            FontId::proportional(26.0),
            Color32::from_rgba_unmultiplied(242, 245, 252, text_alpha),
        );
        painter.text(
            Pos2::new(rect.left() + 36.0, rect.bottom() - 56.0),
            Align2::LEFT_BOTTOM,
            &meta_slide.description,
            FontId::proportional(13.5),
            Color32::from_rgba_unmultiplied(206, 214, 228, text_alpha),
        );

        // Corner photo credit label (right above progress bar).
        painter.text(
            Pos2::new(rect.right() - 36.0, rect.bottom() - 62.0),
            Align2::RIGHT_BOTTOM,
            format!("{} · {}", meta_slide.photo_id, meta_slide.credit),
            FontId::monospace(11.5),
            Color32::from_rgba_unmultiplied(172, 184, 206, text_alpha),
        );
        painter.text(
            Pos2::new(rect.right() - 36.0, rect.bottom() - 46.0),
            Align2::RIGHT_BOTTOM,
            format!("Placeholder frame — {}", meta_slide.local_path),
            FontId::monospace(10.0),
            Color32::from_rgba_unmultiplied(130, 142, 164, text_alpha),
        );
    }

    // Branding mark: centered during intro, subtly elevated corner mark afterward.
    if in_intro {
        let fade_in = (state.elapsed_s / 0.8).clamp(0.0, 1.0);
        let a = (fade_in * 255.0) as u8;
        let center = rect.center();
        painter.text(
            Pos2::new(center.x, center.y - 16.0),
            Align2::CENTER_CENTER,
            "CISLUNAR",
            FontId::proportional(58.0),
            Color32::from_rgba_unmultiplied(242, 246, 255, a),
        );
        painter.text(
            Pos2::new(center.x, center.y + 32.0),
            Align2::CENTER_CENTER,
            "POWERED DESCENT & LUNAR FLIGHT SIMULATOR",
            FontId::monospace(13.0),
            Color32::from_rgba_unmultiplied(150, 174, 212, a),
        );
    } else {
        painter.text(
            Pos2::new(rect.left() + 36.0, rect.top() + 32.0),
            Align2::LEFT_TOP,
            "CISLUNAR",
            FontId::proportional(20.0),
            Color32::from_rgba_unmultiplied(238, 244, 255, 220),
        );
    }

    // Thin bottom progress bar + stage caption.
    let bar_h = 4.0;
    let bar_margin = 36.0;
    let bar_y = rect.bottom() - 24.0;
    let bar_rect = Rect::from_min_max(
        Pos2::new(rect.left() + bar_margin, bar_y),
        Pos2::new(rect.right() - bar_margin, bar_y + bar_h),
    );
    painter.rect_filled(bar_rect, 2.0, Color32::from_rgb(32, 38, 52));
    let fill_w = bar_rect.width() * progress.fraction.clamp(0.0, 1.0);
    let fill_rect = Rect::from_min_size(bar_rect.min, Vec2::new(fill_w, bar_h));
    painter.rect_filled(fill_rect, 2.0, Color32::from_rgb(104, 168, 242));

    let pct = (progress.fraction.clamp(0.0, 1.0) * 100.0).round() as u32;
    painter.text(
        Pos2::new(bar_rect.left(), bar_rect.top() - 8.0),
        Align2::LEFT_BOTTOM,
        format!("{} ({pct}%)", progress.stage_caption),
        FontId::monospace(11.5),
        Color32::from_rgb(192, 204, 224),
    );

    // Interactive preview control in the top-right corner.
    let mut action = BootAction::None;
    let btn_pos = Pos2::new(rect.right() - 180.0, rect.top() + 26.0);
    egui::Area::new(egui::Id::new("boot_skip_area"))
        .fixed_pos(btn_pos)
        .show(ui.ctx(), |ui| {
            let label = if progress.finished {
                "Enter Cislunar →"
            } else {
                "Skip to Menu →"
            };
            if ui.button(label).clicked() {
                action = BootAction::ContinueToMenu;
            }
        });

    let _ = active_slide;
    action
}

fn paint_slide_backdrop(
    painter: &egui::Painter,
    rect: Rect,
    slide: &SplashSlide,
    kb_progress: f32,
    alpha: f32,
) {
    let a = (alpha.clamp(0.0, 1.0) * 255.0) as u8;
    if a == 0 {
        return;
    }

    let bg = Color32::from_rgba_unmultiplied(
        slide.backdrop_rgb[0],
        slide.backdrop_rgb[1],
        slide.backdrop_rgb[2],
        a,
    );
    painter.rect_filled(rect, 0.0, bg);

    // Subtle animated Ken Burns orbital horizon & glow representing the photo frame.
    let drift_x = (kb_progress - 0.5) * 44.0;
    let drift_y = (kb_progress - 0.5) * 18.0;
    let zoom = 1.0 + kb_progress * 0.06;

    let accent = Color32::from_rgba_unmultiplied(
        slide.accent_rgb[0],
        slide.accent_rgb[1],
        slide.accent_rgb[2],
        ((alpha.clamp(0.0, 1.0)) * 58.0) as u8,
    );
    let glow_center = Pos2::new(
        rect.center().x + drift_x,
        rect.center().y - 40.0 + drift_y,
    );
    let base_r = rect.height().min(rect.width()) * 0.42 * zoom;
    painter.circle_filled(glow_center, base_r * 1.15, accent);
    painter.circle_stroke(
        glow_center,
        base_r * 0.78,
        Stroke::new(
            1.5,
            Color32::from_rgba_unmultiplied(
                slide.accent_rgb[0],
                slide.accent_rgb[1],
                slide.accent_rgb[2],
                ((alpha.clamp(0.0, 1.0)) * 120.0) as u8,
            ),
        ),
    );

    // Minimalist lunar horizon arc drifting gently underneath.
    let horizon_center = Pos2::new(rect.center().x - drift_x * 0.5, rect.bottom() + rect.height() * 0.95);
    painter.circle_filled(
        horizon_center,
        rect.height() * 1.24,
        Color32::from_rgba_unmultiplied(20, 24, 30, ((alpha.clamp(0.0, 1.0)) * 185.0) as u8),
    );
    painter.circle_stroke(
        horizon_center,
        rect.height() * 1.24,
        Stroke::new(
            1.2,
            Color32::from_rgba_unmultiplied(210, 222, 242, ((alpha.clamp(0.0, 1.0)) * 90.0) as u8),
        ),
    );
}
