//! `BootLoading` screen: minimalist full-bleed Apollo splash slideshow with
//! centered "C I S L U N A R" wordmark, ultra-thin progress bar, status line,
//! and quiet corner credit.

use std::path::PathBuf;

use egui::{
    Align2, Color32, ColorImage, FontId, Key, Pos2, Rect, TextureHandle, TextureOptions, Ui, Vec2,
};

use crate::contracts::{LoaderProgress, SplashSlide};

const INITIAL_HOLD_S: f32 = 5.5_f32;
const SLIDE_HOLD_S: f32 = 6.0_f32;
const CROSSFADE_S: f32 = 1.4_f32;

/// Visual state and lazy texture cache for the boot splash slideshow.
pub struct BootSplashState {
    pub elapsed_s: f32,
    pub slides: Vec<SplashSlide>,
    /// Lazy per-slide texture load cache:
    /// `None` = not tried yet, `Some(None)` = missing/decode error,
    /// `Some(Some(tex))` = ready GPU texture.
    textures: Vec<Option<Option<TextureHandle>>>,
}

impl BootSplashState {
    pub fn new(slides: Vec<SplashSlide>) -> Self {
        let len = slides.len();
        Self {
            elapsed_s: 0.0_f32,
            slides,
            textures: vec![None; len],
        }
    }

    pub fn tick(&mut self, dt_s: f32) {
        self.elapsed_s += dt_s.max(0.0_f32);
    }

    pub fn reset(&mut self) {
        self.elapsed_s = 0.0_f32;
    }

    fn ensure_texture(&mut self, ctx: &egui::Context, idx: usize) -> Option<TextureHandle> {
        if idx >= self.slides.len() {
            return None;
        }
        if self.textures[idx].is_none() {
            let loaded = load_slide_texture(ctx, &self.slides[idx]);
            self.textures[idx] = Some(loaded);
        }
        self.textures[idx].as_ref().and_then(|opt| opt.clone())
    }
}

/// Optional action emitted by the boot splash screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BootAction {
    None,
    ContinueToMenu,
}

/// Render the full-viewport boot splash screen.
pub fn show(ui: &mut Ui, state: &mut BootSplashState, progress: &LoaderProgress) -> BootAction {
    let rect = ui.max_rect();
    let painter = ui.painter_at(rect);

    // Base deep-space fill.
    painter.rect_filled(rect, 0.0_f32, Color32::from_rgb(5, 7, 11));

    let mut credit_label = String::new();

    if !state.slides.is_empty() {
        let count = state.slides.len();
        let (idx, next_idx, fade_out, kb_cur) = if state.elapsed_s < INITIAL_HOLD_S {
            let kb = (state.elapsed_s / INITIAL_HOLD_S).clamp(0.0_f32, 1.0_f32);
            let fade = if count > 1 && state.elapsed_s > INITIAL_HOLD_S - CROSSFADE_S {
                ((state.elapsed_s - (INITIAL_HOLD_S - CROSSFADE_S)) / CROSSFADE_S)
                    .clamp(0.0_f32, 1.0_f32)
            } else {
                0.0_f32
            };
            (0_usize, 1_usize % count, fade, kb)
        } else {
            let loop_t = state.elapsed_s - INITIAL_HOLD_S;
            let idx = (1_usize + (loop_t / SLIDE_HOLD_S).floor() as usize) % count;
            let next_idx = (idx + 1_usize) % count;
            let local_t = loop_t % SLIDE_HOLD_S;
            let fade = if count > 1 && local_t > SLIDE_HOLD_S - CROSSFADE_S {
                ((local_t - (SLIDE_HOLD_S - CROSSFADE_S)) / CROSSFADE_S).clamp(0.0_f32, 1.0_f32)
            } else {
                0.0_f32
            };
            let kb = (local_t / SLIDE_HOLD_S).clamp(0.0_f32, 1.0_f32);
            (idx, next_idx, fade, kb)
        };

        let cur_tex = state.ensure_texture(ui.ctx(), idx);
        let next_tex = if fade_out > 0.0_f32 {
            state.ensure_texture(ui.ctx(), next_idx)
        } else {
            None
        };

        paint_slide_layer(
            &painter,
            rect,
            cur_tex.as_ref(),
            kb_cur,
            1.0_f32 - fade_out,
        );
        if fade_out > 0.0_f32 {
            paint_slide_layer(&painter, rect, next_tex.as_ref(), 0.0_f32, fade_out);
        }

        let credit_slide = if fade_out > 0.5_f32 {
            &state.slides[next_idx]
        } else {
            &state.slides[idx]
        };
        credit_label = format_credit(credit_slide);
    } else {
        paint_fallback_space(&painter, rect, 1.0_f32);
    }

    // Subtle smooth dark gradient vignettes at top and bottom for legibility.
    paint_vertical_vignette(&painter, rect);

    // Centered minimalist white wordmark (gentle fade-in over first 0.7s).
    let wordmark_alpha = ((state.elapsed_s / 0.7_f32).clamp(0.0_f32, 1.0_f32) * 255.0_f32) as u8;
    painter.text(
        rect.center(),
        Align2::CENTER_CENTER,
        "C I S L U N A R",
        FontId::proportional(54.0_f32),
        Color32::from_rgba_unmultiplied(255, 255, 255, wordmark_alpha),
    );

    // Sleek ultra-thin translucent progress bar centered near bottom edge.
    let bar_w = (rect.width() * 0.64_f32).clamp(280.0_f32, 860.0_f32);
    let bar_h = 3.0_f32;
    let bar_y = rect.bottom() - 42.0_f32;
    let bar_rect = Rect::from_min_size(
        Pos2::new(rect.center().x - bar_w * 0.5_f32, bar_y),
        Vec2::new(bar_w, bar_h),
    );

    painter.rect_filled(
        bar_rect,
        bar_h * 0.5_f32,
        Color32::from_rgba_unmultiplied(255, 255, 255, 48),
    );
    let fill_w = bar_rect.width() * progress.fraction.clamp(0.0_f32, 1.0_f32);
    if fill_w > 0.0_f32 {
        let fill_rect = Rect::from_min_size(bar_rect.min, Vec2::new(fill_w, bar_h));
        painter.rect_filled(
            fill_rect,
            bar_h * 0.5_f32,
            Color32::from_rgba_unmultiplied(255, 255, 255, 224),
        );
    }

    // Tiny muted monospace status line centered directly above the progress bar.
    let pct = (progress.fraction.clamp(0.0_f32, 1.0_f32) * 100.0_f32).round() as u32;
    let status_text = if progress.finished {
        "Ready — press Space or click to continue".to_owned()
    } else {
        format!("{} ({pct}%)", progress.stage_caption)
    };
    painter.text(
        Pos2::new(rect.center().x, bar_rect.top() - 10.0_f32),
        Align2::CENTER_BOTTOM,
        status_text,
        FontId::monospace(11.0_f32),
        Color32::from_rgba_unmultiplied(216, 222, 232, 178),
    );

    // Tiny muted photo credit in the bottom-right corner.
    if !credit_label.is_empty() {
        painter.text(
            Pos2::new(rect.right() - 24.0_f32, rect.bottom() - 18.0_f32),
            Align2::RIGHT_BOTTOM,
            credit_label,
            FontId::monospace(10.5_f32),
            Color32::from_rgba_unmultiplied(210, 216, 226, 138),
        );
    }

    // Clean, chrome-free skip hotkeys: Escape, Space, or clicking the splash.
    let skip_key = ui.input(|i| i.key_pressed(Key::Escape) || i.key_pressed(Key::Space));
    let clicked = ui
        .interact(rect, ui.id().with("boot_splash_click"), egui::Sense::click())
        .clicked();

    if skip_key || clicked {
        BootAction::ContinueToMenu
    } else {
        BootAction::None
    }
}

fn format_credit(slide: &SplashSlide) -> String {
    let mission_short = slide
        .mission
        .split('·')
        .next()
        .map(str::trim)
        .unwrap_or(&slide.mission);
    format!("{mission_short} · {} · NASA", slide.photo_id)
}

fn paint_slide_layer(
    painter: &egui::Painter,
    rect: Rect,
    texture: Option<&TextureHandle>,
    kb_progress: f32,
    alpha: f32,
) {
    let clamped = alpha.clamp(0.0_f32, 1.0_f32);
    if clamped <= 0.0_f32 {
        return;
    }

    if let Some(tex) = texture {
        let img_size = tex.size_vec2();
        let uv = cover_fit_uv(rect.size(), img_size, 1.0_f32 + kb_progress * 0.04_f32);
        let tint = Color32::from_rgba_unmultiplied(255, 255, 255, (clamped * 255.0_f32) as u8);
        painter.image(tex.id(), rect, uv, tint);
    } else {
        paint_fallback_space(painter, rect, clamped);
    }
}

/// Compute a cover-fit (aspect-fill) UV rect so full-bleed photos never stretch.
fn cover_fit_uv(viewport: Vec2, image: Vec2, zoom: f32) -> Rect {
    if viewport.x <= 0.0_f32 || viewport.y <= 0.0_f32 || image.x <= 0.0_f32 || image.y <= 0.0_f32
    {
        return Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0_f32, 1.0_f32));
    }

    let vp_aspect = viewport.x / viewport.y;
    let img_aspect = image.x / image.y;
    let (mut u_span, mut v_span) = if vp_aspect > img_aspect {
        (1.0_f32, img_aspect / vp_aspect)
    } else {
        (vp_aspect / img_aspect, 1.0_f32)
    };

    let safe_zoom = zoom.max(1.0_f32);
    u_span /= safe_zoom;
    v_span /= safe_zoom;

    let u0 = (1.0_f32 - u_span) * 0.5_f32;
    let v0 = (1.0_f32 - v_span) * 0.5_f32;
    Rect::from_min_max(Pos2::new(u0, v0), Pos2::new(u0 + u_span, v0 + v_span))
}

/// Sleek dark space gradient + subtle horizon glow when local photo files are absent.
fn paint_fallback_space(painter: &egui::Painter, rect: Rect, alpha: f32) {
    let steps: usize = 24;
    let strip_h = rect.height() / steps as f32;
    for i in 0..steps {
        let t = i as f32 / (steps - 1) as f32;
        // Deep charcoal-black zenith transitioning softly to muted slate near horizon.
        let r = (5.0_f32 + t * 9.0_f32) as u8;
        let g = (7.0_f32 + t * 11.0_f32) as u8;
        let b = (11.0_f32 + t * 17.0_f32) as u8;
        let strip = Rect::from_min_size(
            Pos2::new(rect.left(), rect.top() + i as f32 * strip_h),
            Vec2::new(rect.width(), strip_h + 1.0_f32),
        );
        painter.rect_filled(
            strip,
            0.0_f32,
            Color32::from_rgba_unmultiplied(r, g, b, (alpha * 255.0_f32) as u8),
        );
    }

    // Quiet lunar-limb hairline arc near the bottom for visual depth.
    let arc_center = Pos2::new(rect.center().x, rect.bottom() + rect.height() * 1.12_f32);
    let arc_radius = rect.height() * 1.24_f32;
    painter.circle_filled(
        arc_center,
        arc_radius,
        Color32::from_rgba_unmultiplied(8, 10, 14, (alpha * 190.0_f32) as u8),
    );
    painter.circle_stroke(
        arc_center,
        arc_radius,
        egui::Stroke::new(
            1.0_f32,
            Color32::from_rgba_unmultiplied(185, 198, 220, (alpha * 42.0_f32) as u8),
        ),
    );
}

/// Multi-band smooth top and bottom dark vignettes for crisp wordmark & bar contrast.
fn paint_vertical_vignette(painter: &egui::Painter, rect: Rect) {
    let top_h = (rect.height() * 0.22_f32).min(180.0_f32);
    let bot_h = (rect.height() * 0.28_f32).min(220.0_f32);
    let bands: usize = 16;

    let top_step = top_h / bands as f32;
    for i in 0..bands {
        let t = 1.0_f32 - (i as f32 / bands as f32);
        let a = (t * t * 145.0_f32) as u8;
        let strip = Rect::from_min_size(
            Pos2::new(rect.left(), rect.top() + i as f32 * top_step),
            Vec2::new(rect.width(), top_step + 1.0_f32),
        );
        painter.rect_filled(strip, 0.0_f32, Color32::from_rgba_unmultiplied(0, 0, 0, a));
    }

    let bot_step = bot_h / bands as f32;
    for i in 0..bands {
        let t = (i + 1) as f32 / bands as f32;
        let a = (t * t * 185.0_f32) as u8;
        let strip = Rect::from_min_size(
            Pos2::new(rect.left(), rect.bottom() - bot_h + i as f32 * bot_step),
            Vec2::new(rect.width(), bot_step + 1.0_f32),
        );
        painter.rect_filled(strip, 0.0_f32, Color32::from_rgba_unmultiplied(0, 0, 0, a));
    }
}

fn load_slide_texture(ctx: &egui::Context, slide: &SplashSlide) -> Option<TextureHandle> {
    let candidates = [
        PathBuf::from(&slide.local_path),
        PathBuf::from("..").join(&slide.local_path),
        PathBuf::from("../..").join(&slide.local_path),
    ];

    let path = candidates.into_iter().find(|p| p.is_file())?;
    let bytes = std::fs::read(path).ok()?;
    let decoded = image::load_from_memory(&bytes).ok()?;
    let rgba = decoded.to_rgba8();
    let size = [rgba.width() as usize, rgba.height() as usize];
    let color_image = ColorImage::from_rgba_unmultiplied(size, rgba.as_raw());
    Some(ctx.load_texture(
        format!("splash_{}", slide.photo_id),
        color_image,
        TextureOptions::LINEAR,
    ))
}
