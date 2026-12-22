//! `ScenarioLoading` screen: full-bleed real lunar photography matching the
//! selected mission/site (preserving the minimalist boot-splash flair), quiet
//! top-left title, compact icon-labeled flight metadata strip, and an
//! ultra-thin `3 px` bottom progress bar.

use egui::{Align2, Color32, FontId, Pos2, Rect, Shape, Stroke, StrokeKind, TextureHandle, Ui, Vec2};

use crate::contracts::{LoaderProgress, ScenarioManifest, VehicleManifest};
use crate::theme::{self, ACCENT, RADIUS, TEXT_MUTED, TEXT_PRIMARY};

/// Optional action emitted by the scenario loading screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoadingAction {
    None,
    BackToMenu,
    EnterInGame,
}

#[derive(Default)]
pub struct ScenarioLoadingState {
    loaded_path: String,
    texture: Option<TextureHandle>,
}

impl ScenarioLoadingState {
    fn ensure_backdrop(&mut self, ctx: &egui::Context, path: &str) -> Option<&TextureHandle> {
        if self.loaded_path != path {
            self.loaded_path = path.to_owned();
            self.texture = theme::load_local_texture(ctx, path, "scenario_loading_bg_tex");
        }
        self.texture.as_ref()
    }
}

#[derive(Clone, Copy)]
enum MetaIcon {
    Vehicle,
    Target,
    Orbit,
    Illumination,
    Epoch,
}

/// Render the full-bleed scenario loading screen without a central modal box.
pub fn show(
    ui: &mut Ui,
    state: &mut ScenarioLoadingState,
    backdrop_path: &str,
    vehicle: &VehicleManifest,
    scenario: &ScenarioManifest,
    progress: &LoaderProgress,
) -> LoadingAction {
    let rect = ui.max_rect();
    let painter = ui.painter_at(rect);

    // 1. Full-bleed lunar photograph matching selected mission/site.
    if let Some(tex) = state.ensure_backdrop(ui.ctx(), backdrop_path) {
        theme::paint_cover_texture(&painter, rect, tex, 0.5_f32, 0.54_f32, 1.04_f32, 1.0_f32);
    } else {
        theme::paint_fallback_space(&painter, rect);
    }

    // 2. Smooth top and bottom dark vignettes for crisp readability.
    let top_h = (rect.height() * 0.24_f32).min(180.0_f32);
    let bot_h = (rect.height() * 0.34_f32).min(240.0_f32);
    theme::add_vertical_gradient(
        &painter,
        Rect::from_min_max(rect.left_top(), Pos2::new(rect.right(), rect.top() + top_h)),
        Color32::from_rgba_unmultiplied(6, 9, 13, 175),
        Color32::from_rgba_unmultiplied(6, 9, 13, 0),
    );
    theme::add_vertical_gradient(
        &painter,
        Rect::from_min_max(
            Pos2::new(rect.left(), rect.bottom() - bot_h),
            rect.right_bottom(),
        ),
        Color32::from_rgba_unmultiplied(6, 9, 13, 0),
        Color32::from_rgba_unmultiplied(6, 9, 13, 232),
    );

    // 3. Top-left: quiet CISLUNAR + selected mission title.
    let tl = Pos2::new(rect.left() + 36.0_f32, rect.top() + 30.0_f32);
    painter.text(
        tl,
        Align2::LEFT_TOP,
        "C I S L U N A R",
        FontId::proportional(14.0_f32),
        Color32::from_rgba_unmultiplied(234, 236, 239, 196),
    );
    painter.text(
        Pos2::new(tl.x, tl.y + 22.0_f32),
        Align2::LEFT_TOP,
        scenario.display_name.to_uppercase(),
        FontId::proportional(24.0_f32),
        TEXT_PRIMARY,
    );

    // 4. Bottom-left icon-labeled flight metadata strip + loading status line.
    let side_pad = 36.0_f32;
    let bar_y = rect.bottom() - 48.0_f32;
    let bar_rect = Rect::from_min_size(
        Pos2::new(rect.left() + side_pad, bar_y),
        Vec2::new((rect.width() - side_pad * 2.0_f32).max(120.0_f32), 3.0_f32),
    );

    let lat_dir = if scenario.latitude_deg >= 0.0 { "N" } else { "S" };
    let lon_dir = if scenario.longitude_deg >= 0.0 { "E" } else { "W" };
    let coords_text = format!(
        "{:.2}°{lat_dir} {:.2}°{lon_dir}",
        scenario.latitude_deg.abs(),
        scenario.longitude_deg.abs(),
    );
    let alt_text = format!("{:.1} km", scenario.starting_altitude_km);

    let meta_items = [
        (MetaIcon::Vehicle, vehicle.display_name.as_str()),
        (MetaIcon::Target, coords_text.as_str()),
        (MetaIcon::Orbit, alt_text.as_str()),
        (MetaIcon::Illumination, scenario.lighting_summary.as_str()),
        (MetaIcon::Epoch, scenario.epoch_utc.as_str()),
    ];

    let row_cy = bar_rect.top() - 36.0_f32;
    let mut x = bar_rect.left();
    let max_x = bar_rect.right();
    let meta_font = FontId::monospace(10.5_f32);
    let icon_size = 13.0_f32;
    let icon_stroke = Stroke::new(1.25_f32, Color32::from_rgba_unmultiplied(186, 198, 212, 220));
    let item_gap = 18.0_f32;

    for (icon, text) in meta_items {
        let galley = painter.layout_no_wrap(text.to_owned(), meta_font.clone(), TEXT_MUTED);
        let text_w = galley.size().x;
        let text_h = galley.size().y;
        let item_w = icon_size + 6.0_f32 + text_w;
        if x + item_w > max_x && x > bar_rect.left() {
            break;
        }
        let icon_rect = Rect::from_center_size(
            Pos2::new(x + icon_size * 0.5_f32, row_cy),
            Vec2::splat(icon_size),
        );
        paint_meta_icon(&painter, icon_rect, icon, icon_stroke);
        painter.galley(
            Pos2::new(icon_rect.right() + 6.0_f32, row_cy - text_h * 0.5_f32),
            galley,
            TEXT_MUTED,
        );
        x += item_w + item_gap;
    }

    painter.text(
        Pos2::new(bar_rect.left(), bar_rect.top() - 10.0_f32),
        Align2::LEFT_BOTTOM,
        &progress.stage_caption,
        FontId::monospace(11.5_f32),
        TEXT_PRIMARY,
    );

    // 5. Full-width ultra-thin 3 px progress bar with percentage at bottom-right.
    let frac = progress.fraction.clamp(0.0_f32, 1.0_f32);
    let pct = (frac * 100.0_f32).round() as u32;
    painter.rect_filled(
        bar_rect,
        1.5_f32,
        Color32::from_rgba_unmultiplied(255, 255, 255, 44),
    );
    let fill_w = bar_rect.width() * frac;
    if fill_w > 0.0_f32 {
        let fill_rect = Rect::from_min_size(bar_rect.min, Vec2::new(fill_w, bar_rect.height()));
        painter.rect_filled(fill_rect, 1.5_f32, ACCENT);
    }

    painter.text(
        Pos2::new(bar_rect.right(), bar_rect.top() - 10.0_f32),
        Align2::RIGHT_BOTTOM,
        format!("{pct}%"),
        FontId::monospace(11.5_f32),
        TEXT_PRIMARY,
    );

    if progress.finished {
        LoadingAction::EnterInGame
    } else {
        LoadingAction::None
    }
}

/// Draw crisp flat geometric vector icons (1.2–1.5 px strokes, no emojis).
fn paint_meta_icon(painter: &egui::Painter, rect: Rect, icon: MetaIcon, stroke: Stroke) {
    let c = rect.center();
    let r = rect.width() * 0.42_f32;
    match icon {
        MetaIcon::Vehicle => {
            // Minimal Apollo LM / lander glyph
            let asc = Rect::from_center_size(
                Pos2::new(c.x, c.y - 2.4_f32),
                Vec2::new(5.6_f32, 4.0_f32),
            );
            painter.rect_stroke(asc, RADIUS, stroke, StrokeKind::Middle);
            painter.line_segment(
                [Pos2::new(c.x - 4.0_f32, c.y + 0.6_f32), Pos2::new(c.x + 4.0_f32, c.y + 0.6_f32)],
                stroke,
            );
            painter.line_segment(
                [Pos2::new(c.x - 3.2_f32, c.y + 0.6_f32), Pos2::new(c.x - 5.2_f32, c.y + 4.8_f32)],
                stroke,
            );
            painter.line_segment(
                [Pos2::new(c.x + 3.2_f32, c.y + 0.6_f32), Pos2::new(c.x + 5.2_f32, c.y + 4.8_f32)],
                stroke,
            );
            painter.line_segment(
                [Pos2::new(c.x - 6.2_f32, c.y + 4.8_f32), Pos2::new(c.x - 4.2_f32, c.y + 4.8_f32)],
                stroke,
            );
            painter.line_segment(
                [Pos2::new(c.x + 4.2_f32, c.y + 4.8_f32), Pos2::new(c.x + 6.2_f32, c.y + 4.8_f32)],
                stroke,
            );
        }
        MetaIcon::Target => {
            // Guidance target reticle
            painter.circle_stroke(c, r * 0.78_f32, stroke);
            painter.circle_filled(c, 1.1_f32, stroke.color);
            for (dx, dy) in [(1.0_f32, 0.0_f32), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
                let p0 = Pos2::new(c.x + dx * r * 0.55_f32, c.y + dy * r * 0.55_f32);
                let p1 = Pos2::new(c.x + dx * r * 1.12_f32, c.y + dy * r * 1.12_f32);
                painter.line_segment([p0, p1], stroke);
            }
        }
        MetaIcon::Orbit => {
            // Elliptical orbit arc with small orbital node
            let mut pts = Vec::with_capacity(13);
            let tilt = -0.45_f32;
            let (st, ct) = tilt.sin_cos();
            for i in 0..=12 {
                let t = (i as f32 / 12.0_f32) * std::f32::consts::TAU;
                let ex = t.cos() * r * 1.08_f32;
                let ey = t.sin() * r * 0.56_f32;
                pts.push(Pos2::new(c.x + ex * ct - ey * st, c.y + ex * st + ey * ct));
            }
            painter.add(Shape::line(pts, stroke));
            let node_angle = 0.7_f32;
            let nx = node_angle.cos() * r * 1.08_f32;
            let ny = node_angle.sin() * r * 0.56_f32;
            painter.circle_filled(
                Pos2::new(c.x + nx * ct - ny * st, c.y + nx * st + ny * ct),
                1.6_f32,
                stroke.color,
            );
        }
        MetaIcon::Illumination => {
            // Horizon line + low sun arc + short rays
            let hy = c.y + 3.2_f32;
            painter.line_segment([Pos2::new(c.x - 5.8_f32, hy), Pos2::new(c.x + 5.8_f32, hy)], stroke);
            let mut arc = Vec::with_capacity(9);
            let sr = 3.0_f32;
            for i in 0..=8 {
                let a = std::f32::consts::PI + (i as f32 / 8.0_f32) * std::f32::consts::PI;
                arc.push(Pos2::new(c.x + a.cos() * sr, hy + a.sin() * sr));
            }
            painter.add(Shape::line(arc, stroke));
            for a_deg in [-135.0_f32, -90.0_f32, -45.0_f32] {
                let a = a_deg.to_radians();
                let p0 = Pos2::new(c.x + a.cos() * 4.5_f32, hy + a.sin() * 4.5_f32);
                let p1 = Pos2::new(c.x + a.cos() * 6.5_f32, hy + a.sin() * 6.5_f32);
                painter.line_segment([p0, p1], stroke);
            }
        }
        MetaIcon::Epoch => {
            // Minimal clock circle with hands
            painter.circle_stroke(c, r * 0.92_f32, stroke);
            painter.line_segment([c, Pos2::new(c.x, c.y - r * 0.56_f32)], stroke);
            painter.line_segment([c, Pos2::new(c.x + r * 0.44_f32, c.y + r * 0.14_f32)], stroke);
        }
    }
}
