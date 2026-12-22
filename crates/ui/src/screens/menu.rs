//! X-Plane 12-inspired `MainMenu`: full-bleed orbital hero photo, subtle
//! bottom dark gradient, widely-spaced upper-left `CISLUNAR` wordmark, and a
//! horizontal row of 5 sharp frosted-dark navigation tiles.

use egui::{Align2, Color32, FontId, Pos2, Rect, Sense, Stroke, StrokeKind, TextureHandle, Ui, Vec2};

use crate::contracts::{ScenarioManifest, VehicleManifest};
use crate::theme::{
    self, ACCENT, ACCENT_HOVER, HAIRLINE, PANEL_BG, RADIUS, TEXT_MUTED, TEXT_PRIMARY,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MenuAction {
    None,
    ResumeLastMission,
    NewMission,
    LoadSavedState,
    GuidedTutorials,
    Settings,
    Quit,
}

#[derive(Default)]
pub struct MainMenuState {
    hero_loaded: bool,
    hero_tex: Option<TextureHandle>,
}

impl MainMenuState {
    fn ensure_hero(&mut self, ctx: &egui::Context) -> Option<&TextureHandle> {
        if !self.hero_loaded {
            self.hero_loaded = true;
            self.hero_tex =
                theme::load_local_texture(ctx, "assets/splash/AS08-14-2383.jpg", "menu_hero_tex");
        }
        self.hero_tex.as_ref()
    }
}

#[derive(Clone, Copy)]
enum TileIcon {
    Resume,
    NewMission,
    LoadState,
    Tutorials,
    Settings,
}

pub fn show(
    ui: &mut Ui,
    state: &mut MainMenuState,
    vehicle: &VehicleManifest,
    scenario: &ScenarioManifest,
) -> MenuAction {
    let rect = ui.max_rect();
    let painter = ui.painter_at(rect);

    // 1. Full-bleed orbital hero photo (or clean lunar horizon fallback).
    if let Some(tex) = state.ensure_hero(ui.ctx()) {
        theme::paint_cover_texture(&painter, rect, tex, 0.22_f32, 0.68_f32, 1.12_f32, 1.0_f32);
    } else {
        theme::paint_fallback_space(&painter, rect);
    }

    // 2. Subtle top vignette for crisp wordmark contrast.
    let top_h = (rect.height() * 0.20_f32).min(160.0_f32);
    theme::add_vertical_gradient(
        &painter,
        Rect::from_min_max(rect.left_top(), Pos2::new(rect.right(), rect.top() + top_h)),
        Color32::from_rgba_unmultiplied(6, 9, 13, 150),
        Color32::from_rgba_unmultiplied(6, 9, 13, 0),
    );

    // 3. Dark gradient fade covering bottom ~42% for crisp tile readability.
    let fade_top = rect.bottom() - rect.height() * 0.44_f32;
    theme::add_vertical_gradient(
        &painter,
        Rect::from_min_max(Pos2::new(rect.left(), fade_top), rect.right_bottom()),
        Color32::from_rgba_unmultiplied(8, 11, 16, 0),
        Color32::from_rgba_unmultiplied(8, 11, 16, 226),
    );

    // 4. Upper-left widely-spaced white CISLUNAR wordmark (matches boot splash).
    let wordmark_pos = Pos2::new(rect.left() + 52.0_f32, rect.top() + 44.0_f32);
    painter.text(
        Pos2::new(wordmark_pos.x, wordmark_pos.y + 2.0_f32),
        Align2::LEFT_TOP,
        "C I S L U N A R",
        FontId::proportional(34.0_f32),
        Color32::from_rgba_unmultiplied(0, 0, 0, 120),
    );
    painter.text(
        wordmark_pos,
        Align2::LEFT_TOP,
        "C I S L U N A R",
        FontId::proportional(34.0_f32),
        TEXT_PRIMARY,
    );
    painter.text(
        Pos2::new(wordmark_pos.x + 2.0_f32, wordmark_pos.y + 42.0_f32),
        Align2::LEFT_TOP,
        format!("{}  |  {}", vehicle.display_name, scenario.target_site),
        FontId::monospace(10.5_f32),
        Color32::from_rgba_unmultiplied(210, 218, 228, 165),
    );

    // 5. Horizontal row of 5 sharp vertical frosted-dark tiles near bottom.
    let tile_count = 5usize;
    let gutter = 12.0_f32;
    let max_row_w = (rect.width() - 96.0_f32).clamp(640.0_f32, 980.0_f32);
    let tile_w = (max_row_w - gutter * (tile_count - 1) as f32) / tile_count as f32;
    let tile_h = (rect.height() * 0.27_f32).clamp(160.0_f32, 214.0_f32);
    let row_y = rect.bottom() - tile_h - 62.0_f32;
    let start_x = rect.center().x - max_row_w * 0.5_f32;

    let tiles = [
        (
            "RESUME LAST\nMISSION",
            "Last active state",
            TileIcon::Resume,
            MenuAction::ResumeLastMission,
        ),
        (
            "NEW MISSION",
            "Configure flight",
            TileIcon::NewMission,
            MenuAction::NewMission,
        ),
        (
            "LOAD SAVED\nSTATE",
            "Checkpoints",
            TileIcon::LoadState,
            MenuAction::LoadSavedState,
        ),
        (
            "GUIDED\nTUTORIALS",
            "Descent profiles",
            TileIcon::Tutorials,
            MenuAction::GuidedTutorials,
        ),
        (
            "SETTINGS",
            "Sim & graphics",
            TileIcon::Settings,
            MenuAction::Settings,
        ),
    ];

    let mut action = MenuAction::None;

    for (i, (label, sublabel, icon, tile_action)) in tiles.iter().enumerate() {
        let x = start_x + i as f32 * (tile_w + gutter);
        let tile_rect = Rect::from_min_size(Pos2::new(x, row_y), Vec2::new(tile_w, tile_h));
        let resp = ui.interact(
            tile_rect,
            ui.id().with(("menu_tile", i)),
            Sense::click(),
        );
        let hovered = resp.hovered();

        let fill = if hovered {
            Color32::from_rgba_unmultiplied(24, 32, 42, 238)
        } else {
            PANEL_BG
        };
        let border = if hovered { ACCENT_HOVER } else { HAIRLINE };

        painter.rect_filled(tile_rect, RADIUS, fill);

        // Subtle upper schematic window inside each tile (X-Plane tile split).
        let art_h = tile_rect.height() * 0.58_f32;
        let art_rect = Rect::from_min_size(
            tile_rect.min,
            Vec2::new(tile_rect.width(), art_h),
        );
        theme::add_vertical_gradient(
            &painter,
            art_rect,
            if hovered {
                Color32::from_rgba_unmultiplied(30, 44, 60, 210)
            } else {
                Color32::from_rgba_unmultiplied(22, 30, 40, 195)
            },
            Color32::from_rgba_unmultiplied(12, 16, 22, 220),
        );
        painter.line_segment(
            [art_rect.left_bottom(), art_rect.right_bottom()],
            Stroke::new(1.0_f32, HAIRLINE),
        );

        paint_tile_icon(&painter, art_rect, *icon, hovered);

        // Accent bottom edge on hover.
        if hovered {
            let bar = Rect::from_min_max(
                Pos2::new(tile_rect.left(), tile_rect.bottom() - 2.0_f32),
                tile_rect.right_bottom(),
            );
            painter.rect_filled(bar, 0.0_f32, ACCENT);
        }

        painter.rect_stroke(tile_rect, RADIUS, Stroke::new(1.0_f32, border), StrokeKind::Inside);

        // Crisp left-aligned title & muted subtitle in lower half.
        let text_x = tile_rect.left() + 14.0_f32;
        let text_y = art_rect.bottom() + 14.0_f32;
        painter.text(
            Pos2::new(text_x, text_y),
            Align2::LEFT_TOP,
            *label,
            FontId::proportional(12.5_f32),
            TEXT_PRIMARY,
        );
        painter.text(
            Pos2::new(text_x, tile_rect.bottom() - 14.0_f32),
            Align2::LEFT_BOTTOM,
            *sublabel,
            FontId::monospace(9.5_f32),
            TEXT_MUTED,
        );

        if resp.clicked() {
            action = *tile_action;
        }
    }

    // 6. Small muted "× QUIT" centered underneath the tile row.
    let quit_rect = Rect::from_center_size(
        Pos2::new(rect.center().x, rect.bottom() - 28.0_f32),
        Vec2::new(92.0_f32, 24.0_f32),
    );
    let quit_resp = ui.interact(quit_rect, ui.id().with("menu_quit_btn"), Sense::click());
    let quit_color = if quit_resp.hovered() {
        TEXT_PRIMARY
    } else {
        TEXT_MUTED
    };
    painter.text(
        quit_rect.center(),
        Align2::CENTER_CENTER,
        "× QUIT",
        FontId::monospace(11.0_f32),
        quit_color,
    );
    if quit_resp.clicked() {
        action = MenuAction::Quit;
    }

    action
}

fn paint_tile_icon(painter: &egui::Painter, rect: Rect, icon: TileIcon, hovered: bool) {
    let c = rect.center();
    let fg = if hovered {
        ACCENT_HOVER
    } else {
        Color32::from_rgba_unmultiplied(216, 224, 235, 190)
    };
    let dim = Color32::from_rgba_unmultiplied(255, 255, 255, 38);
    let s = Stroke::new(1.25_f32, fg);
    let ds = Stroke::new(1.0_f32, dim);

    match icon {
        TileIcon::Resume => {
            painter.circle_stroke(c, 22.0_f32, ds);
            painter.circle_stroke(c, 12.0_f32, s);
            let pts = vec![
                Pos2::new(c.x - 4.0_f32, c.y - 6.0_f32),
                Pos2::new(c.x - 4.0_f32, c.y + 6.0_f32),
                Pos2::new(c.x + 6.0_f32, c.y),
            ];
            painter.add(egui::Shape::convex_polygon(pts, fg, Stroke::NONE));
        }
        TileIcon::NewMission => {
            // Clean lander silhouette schematic.
            let body = Rect::from_center_size(Pos2::new(c.x, c.y - 4.0_f32), Vec2::new(16.0_f32, 22.0_f32));
            painter.rect_stroke(body, RADIUS, s, StrokeKind::Inside);
            painter.line_segment([Pos2::new(c.x - 8.0_f32, c.y + 4.0_f32), Pos2::new(c.x - 20.0_f32, c.y + 20.0_f32)], s);
            painter.line_segment([Pos2::new(c.x + 8.0_f32, c.y + 4.0_f32), Pos2::new(c.x + 20.0_f32, c.y + 20.0_f32)], s);
            painter.line_segment([Pos2::new(c.x - 24.0_f32, c.y + 20.0_f32), Pos2::new(c.x - 16.0_f32, c.y + 20.0_f32)], s);
            painter.line_segment([Pos2::new(c.x + 16.0_f32, c.y + 20.0_f32), Pos2::new(c.x + 24.0_f32, c.y + 20.0_f32)], s);
            painter.line_segment([Pos2::new(c.x, c.y + 7.0_f32), Pos2::new(c.x, c.y + 15.0_f32)], ds);
        }
        TileIcon::LoadState => {
            for offset in [-10.0_f32, 0.0_f32, 10.0_f32] {
                let bar = Rect::from_center_size(Pos2::new(c.x, c.y + offset), Vec2::new(34.0_f32, 6.0_f32));
                painter.rect_stroke(bar, RADIUS, if offset == 0.0_f32 { s } else { ds }, StrokeKind::Inside);
            }
        }
        TileIcon::Tutorials => {
            // Descent trajectory arc and target cross.
            let mut prev = Pos2::new(c.x - 26.0_f32, c.y - 16.0_f32);
            for i in 1..=10 {
                let t = i as f32 / 10.0_f32;
                let p = Pos2::new(
                    c.x - 26.0_f32 + t * 50.0_f32,
                    c.y - 16.0_f32 + (t * t) * 34.0_f32,
                );
                painter.line_segment([prev, p], s);
                prev = p;
            }
            let target = Pos2::new(c.x + 24.0_f32, c.y + 18.0_f32);
            painter.circle_stroke(target, 4.0_f32, s);
            painter.line_segment([Pos2::new(c.x - 30.0_f32, c.y + 18.0_f32), Pos2::new(c.x + 30.0_f32, c.y + 18.0_f32)], ds);
        }
        TileIcon::Settings => {
            for (i, pos_t) in [0.30_f32, 0.72_f32, 0.48_f32].iter().enumerate() {
                let y = c.y - 12.0_f32 + i as f32 * 12.0_f32;
                let x0 = c.x - 22.0_f32;
                let x1 = c.x + 22.0_f32;
                painter.line_segment([Pos2::new(x0, y), Pos2::new(x1, y)], ds);
                let kx = x0 + (x1 - x0) * *pos_t;
                let knob = Rect::from_center_size(Pos2::new(kx, y), Vec2::new(6.0_f32, 8.0_f32));
                painter.rect_filled(knob, RADIUS, fg);
            }
        }
    }
}
