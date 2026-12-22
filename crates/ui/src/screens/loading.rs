//! `ScenarioLoading` screen: full-bleed real lunar photography matching the
//! selected mission/site (preserving the minimalist boot-splash flair), quiet
//! top-left title, monospace flight readout strip, ultra-thin `3 px` bottom
//! progress bar, and subtle `< Back` / `Skip >` ghost links.

use egui::{Align2, Color32, FontId, Pos2, Rect, Sense, TextureHandle, Ui, Vec2};

use crate::contracts::{LoaderProgress, ScenarioManifest, VehicleManifest};
use crate::theme::{self, ACCENT, TEXT_MUTED, TEXT_PRIMARY};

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

    // 4. Bottom-left flight readout strip + human-readable loading status line.
    let side_pad = 36.0_f32;
    let bar_y = rect.bottom() - 48.0_f32;
    let bar_rect = Rect::from_min_size(
        Pos2::new(rect.left() + side_pad, bar_y),
        Vec2::new((rect.width() - side_pad * 2.0_f32).max(120.0_f32), 3.0_f32),
    );

    let lat_dir = if scenario.latitude_deg >= 0.0 { "N" } else { "S" };
    let lon_dir = if scenario.longitude_deg >= 0.0 { "E" } else { "W" };
    let readout = format!(
        "{} | {:.2}°{lat_dir} {:.2}°{lon_dir} | {:.1} km | {} | {}",
        vehicle.display_name,
        scenario.latitude_deg.abs(),
        scenario.longitude_deg.abs(),
        scenario.starting_altitude_km,
        scenario.lighting_summary,
        scenario.epoch_utc
    );

    painter.text(
        Pos2::new(bar_rect.left(), bar_rect.top() - 28.0_f32),
        Align2::LEFT_BOTTOM,
        readout,
        FontId::monospace(10.5_f32),
        TEXT_MUTED,
    );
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

    // 6. Quiet bottom-right `< Back` and `Skip >` ghost links.
    let mut action = LoadingAction::None;

    let skip_label = if progress.finished { "Continue >" } else { "Skip >" };
    let skip_rect = Rect::from_min_size(
        Pos2::new(bar_rect.right() - 78.0_f32, bar_rect.bottom() + 10.0_f32),
        Vec2::new(78.0_f32, 22.0_f32),
    );
    let back_rect = Rect::from_min_size(
        Pos2::new(skip_rect.left() - 74.0_f32, bar_rect.bottom() + 10.0_f32),
        Vec2::new(66.0_f32, 22.0_f32),
    );

    let back_resp = ui.interact(back_rect, ui.id().with("load_back_ghost"), Sense::click());
    painter.text(
        back_rect.center(),
        Align2::CENTER_CENTER,
        "< Back",
        FontId::monospace(10.5_f32),
        if back_resp.hovered() { TEXT_PRIMARY } else { TEXT_MUTED },
    );
    if back_resp.clicked() {
        action = LoadingAction::BackToMenu;
    }

    let skip_resp = ui.interact(skip_rect, ui.id().with("load_skip_ghost"), Sense::click());
    painter.text(
        skip_rect.center(),
        Align2::CENTER_CENTER,
        skip_label,
        FontId::monospace(10.5_f32),
        if skip_resp.hovered() { TEXT_PRIMARY } else { TEXT_MUTED },
    );
    if skip_resp.clicked() {
        action = LoadingAction::EnterInGame;
    }

    action
}
