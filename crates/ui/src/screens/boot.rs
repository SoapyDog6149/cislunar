//! `BootLoading` screen: minimalist full-bleed color orbital & cislunar splash
//! slideshow with centered "C I S L U N A R" wordmark, ultra-thin progress bar,
//! status line, and quiet corner credit.

use std::path::PathBuf;

use egui::{
    Align2, Color32, ColorImage, FontId, Key, Mesh, Pos2, Rect, Shape, TextureHandle,
    TextureOptions, Ui, Vec2,
};

use crate::contracts::{LoaderProgress, SplashSlide};

/// Dwell duration for slide 0 (Apollo 8 Earthrise) before cross-fading.
pub const INITIAL_HOLD_S: f32 = 5.0_f32;
/// Dwell duration for each subsequent slide (`1..=18`).
pub const SLIDE_HOLD_S: f32 = 3.7_f32;
/// Smooth cross-fade overlap at the end of each slide.
const CROSSFADE_S: f32 = 1.0_f32;

/// Total duration for a single full pass through `slide_count` slides
/// (`INITIAL_HOLD_S` on slide 0 + `SLIDE_HOLD_S` on each remaining slide).
pub fn total_slideshow_duration_s(slide_count: usize) -> f32 {
    if slide_count == 0 {
        0.0_f32
    } else {
        INITIAL_HOLD_S + (slide_count.saturating_sub(1) as f32) * SLIDE_HOLD_S
    }
}

/// Per-slide cover-fit framing parameters in normalized UV space.
#[derive(Debug, Clone, Copy)]
struct SlideFraming {
    /// Horizontal crop bias in `[0.0, 1.0]` (`< 0.5` shifts image right on screen).
    focus_x: f32,
    /// Vertical crop bias in `[0.0, 1.0]` (`> 0.5` shifts image up on screen).
    focus_y: f32,
    /// Base overscan/zoom factor applied before subtle Ken Burns motion.
    base_zoom: f32,
}

impl Default for SlideFraming {
    fn default() -> Self {
        Self {
            focus_x: 0.5_f32,
            focus_y: 0.5_f32,
            base_zoom: 1.0_f32,
        }
    }
}

/// Visual state and lazy texture cache for the boot splash slideshow.
pub struct BootSplashState {
    pub elapsed_s: f32,
    pub slides: Vec<SplashSlide>,
    /// Optional locked slide index used by `--slide <index>` for deterministic
    /// CI/look-dev renders.
    pub locked_slide: Option<usize>,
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
            locked_slide: None,
            textures: vec![None; len],
        }
    }

    /// Lock the splash display to a specific slide index (clamped to valid range).
    pub fn with_locked_slide(mut self, index: usize) -> Self {
        if !self.slides.is_empty() {
            self.locked_slide = Some(index.min(self.slides.len() - 1));
            self.elapsed_s = 1.0_f32;
        }
        self
    }

    pub fn tick(&mut self, dt_s: f32) {
        if self.locked_slide.is_none() {
            self.elapsed_s += dt_s.max(0.0_f32);
        }
    }

    pub fn reset(&mut self) {
        self.locked_slide = None;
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
        let (idx, next_idx, fade_out, kb_cur) = if let Some(locked) = state.locked_slide {
            let i = locked.min(count - 1);
            (i, i, 0.0_f32, 0.0_f32)
        } else if state.elapsed_s < INITIAL_HOLD_S {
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
            let raw_idx = 1_usize + (loop_t / SLIDE_HOLD_S).floor() as usize;
            let idx = raw_idx.min(count - 1);
            let is_last = idx == count - 1;
            let local_t = if is_last {
                (loop_t - (idx - 1) as f32 * SLIDE_HOLD_S).clamp(0.0_f32, SLIDE_HOLD_S)
            } else {
                loop_t % SLIDE_HOLD_S
            };
            let next_idx = if is_last { idx } else { idx + 1_usize };
            let fade = if !is_last && local_t > SLIDE_HOLD_S - CROSSFADE_S {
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

        let cur_framing = slide_framing(&state.slides[idx]);
        let next_framing = slide_framing(&state.slides[next_idx]);

        paint_slide_layer(
            &painter,
            rect,
            cur_tex.as_ref(),
            kb_cur,
            cur_framing,
            1.0_f32 - fade_out,
        );
        if fade_out > 0.0_f32 {
            paint_slide_layer(
                &painter,
                rect,
                next_tex.as_ref(),
                0.0_f32,
                next_framing,
                fade_out,
            );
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

    // Smooth vertex-colored top and bottom dark vignettes (zero banding/seams).
    paint_vertical_vignette(&painter, rect);

    // Centered minimalist white wordmark with soft dark shadow for legibility
    // over bright clouds or sunlit lunar terrain.
    let wordmark_alpha = if state.locked_slide.is_some() {
        1.0_f32
    } else {
        (state.elapsed_s / 0.7_f32).clamp(0.0_f32, 1.0_f32)
    };
    let font = FontId::proportional(54.0_f32);
    let center = rect.center();
    let shadow_soft = Color32::from_rgba_unmultiplied(0, 0, 0, (wordmark_alpha * 64.0_f32) as u8);
    let shadow_core = Color32::from_rgba_unmultiplied(0, 0, 0, (wordmark_alpha * 110.0_f32) as u8);
    for (dx, dy, color) in [
        (0.0_f32, 3.0_f32, shadow_soft),
        (-1.5_f32, 1.5_f32, shadow_soft),
        (1.5_f32, 1.5_f32, shadow_soft),
        (0.0_f32, 1.5_f32, shadow_core),
    ] {
        painter.text(
            Pos2::new(center.x + dx, center.y + dy),
            Align2::CENTER_CENTER,
            "C I S L U N A R",
            font.clone(),
            color,
        );
    }
    painter.text(
        center,
        Align2::CENTER_CENTER,
        "C I S L U N A R",
        font,
        Color32::from_rgba_unmultiplied(255, 255, 255, (wordmark_alpha * 255.0_f32) as u8),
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
        "Starting Cislunar... (100%)".to_owned()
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

/// Per-photo cover-fit framing bias so key orbital subjects stay balanced
/// around the centered `C I S L U N A R` wordmark without awkward cropping.
fn slide_framing(slide: &SplashSlide) -> SlideFraming {
    match slide.photo_id.as_str() {
        // Apollo 8 Earthrise: keep Earth cleanly up and right above wordmark.
        "AS08-14-2383" => SlideFraming {
            focus_x: 0.05_f32,
            focus_y: 0.76_f32,
            base_zoom: 1.18_f32,
        },
        // Apollo 10 Earthrise: slight upward bias to keep lunar horizon visible.
        "AS10-34-5162" => SlideFraming {
            focus_x: 0.5_f32,
            focus_y: 0.62_f32,
            base_zoom: 1.0_f32,
        },
        // Apollo 11 Earthrise over limb: slight upward bias to show lunar limb.
        "AS11-44-6551" => SlideFraming {
            focus_x: 0.5_f32,
            focus_y: 0.65_f32,
            base_zoom: 1.0_f32,
        },
        // Apollo 12 LM Intrepid in orbit: centered with slight downward horizon room.
        "AS12-51-7507" => SlideFraming {
            focus_x: 0.5_f32,
            focus_y: 0.54_f32,
            base_zoom: 1.0_f32,
        },
        // Apollo 16 Earthrise: balanced Earth over curved lunar limb.
        "AS16-120-19187" => SlideFraming {
            focus_x: 0.5_f32,
            focus_y: 0.60_f32,
            base_zoom: 1.0_f32,
        },
        _ => SlideFraming::default(),
    }
}

fn format_credit(slide: &SplashSlide) -> String {
    let mission_short = slide
        .mission
        .split('·')
        .next()
        .map(str::trim)
        .unwrap_or(&slide.mission);
    let agency = slide
        .credit
        .split('·')
        .next()
        .map(str::trim)
        .unwrap_or(&slide.credit);
    let agency_short = if agency.starts_with("NASA") {
        "NASA"
    } else {
        agency
    };
    format!("{mission_short} · {} · {agency_short}", slide.photo_id)
}

fn paint_slide_layer(
    painter: &egui::Painter,
    rect: Rect,
    texture: Option<&TextureHandle>,
    kb_progress: f32,
    framing: SlideFraming,
    alpha: f32,
) {
    let clamped = alpha.clamp(0.0_f32, 1.0_f32);
    if clamped <= 0.0_f32 {
        return;
    }

    if let Some(tex) = texture {
        let img_size = tex.size_vec2();
        let zoom = framing.base_zoom * (1.0_f32 + kb_progress * 0.04_f32);
        let uv = cover_fit_uv(rect.size(), img_size, zoom, framing.focus_x, framing.focus_y);
        let tint = Color32::from_rgba_unmultiplied(255, 255, 255, (clamped * 255.0_f32) as u8);
        painter.image(tex.id(), rect, uv, tint);
    } else {
        paint_fallback_space(painter, rect, clamped);
    }
}

/// Compute a cover-fit (aspect-fill) UV rect so full-bleed photos never stretch.
fn cover_fit_uv(viewport: Vec2, image: Vec2, zoom: f32, focus_x: f32, focus_y: f32) -> Rect {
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

    let u0 = (1.0_f32 - u_span) * focus_x.clamp(0.0_f32, 1.0_f32);
    let v0 = (1.0_f32 - v_span) * focus_y.clamp(0.0_f32, 1.0_f32);
    Rect::from_min_max(Pos2::new(u0, v0), Pos2::new(u0 + u_span, v0 + v_span))
}

/// Sleek dark space gradient + subtle horizon glow when local photo files are absent.
fn paint_fallback_space(painter: &egui::Painter, rect: Rect, alpha: f32) {
    let a = (alpha.clamp(0.0_f32, 1.0_f32) * 255.0_f32) as u8;
    let top = Color32::from_rgba_unmultiplied(5, 7, 11, a);
    let bottom = Color32::from_rgba_unmultiplied(14, 18, 28, a);
    add_vertical_gradient(painter, rect, top, bottom);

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

/// Smooth vertex-colored top and bottom dark vignettes for crisp wordmark & bar contrast.
fn paint_vertical_vignette(painter: &egui::Painter, rect: Rect) {
    let top_h = (rect.height() * 0.22_f32).min(180.0_f32);
    let bot_h = (rect.height() * 0.28_f32).min(220.0_f32);

    let top_rect = Rect::from_min_max(rect.left_top(), Pos2::new(rect.right(), rect.top() + top_h));
    add_vertical_gradient(
        painter,
        top_rect,
        Color32::from_rgba_unmultiplied(0, 0, 0, 145),
        Color32::from_rgba_unmultiplied(0, 0, 0, 0),
    );

    let bot_rect = Rect::from_min_max(
        Pos2::new(rect.left(), rect.bottom() - bot_h),
        rect.right_bottom(),
    );
    add_vertical_gradient(
        painter,
        bot_rect,
        Color32::from_rgba_unmultiplied(0, 0, 0, 0),
        Color32::from_rgba_unmultiplied(0, 0, 0, 190),
    );
}

fn add_vertical_gradient(
    painter: &egui::Painter,
    rect: Rect,
    top_color: Color32,
    bottom_color: Color32,
) {
    let mut mesh = Mesh::default();
    let idx = mesh.vertices.len() as u32;
    mesh.colored_vertex(rect.left_top(), top_color);
    mesh.colored_vertex(rect.right_top(), top_color);
    mesh.colored_vertex(rect.right_bottom(), bottom_color);
    mesh.colored_vertex(rect.left_bottom(), bottom_color);
    mesh.add_triangle(idx, idx + 1, idx + 2);
    mesh.add_triangle(idx, idx + 2, idx + 3);
    painter.add(Shape::mesh(mesh));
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
