//! Wired `Settings` screen synchronized directly with `LiveSimSettings` (`config.toml`)
//! and `render::RenderSettings` (`Low` / `Medium` / `High` / `Ultra`).
//!
//! Every Graphics, Camera, HUD, and Display control is live-wired; Audio mixer sliders
//! (`Master`, `Music`, `SFX`, `Mute`) are persisted to `config.toml` and flagged for Run 3
//! audio playback integration. Dead/stub controls have been removed.

use egui::{
    Align2, Color32, ComboBox, FontId, Pos2, Rect, ScrollArea, Sense, Slider, Stroke, StrokeKind,
    TextureHandle, Ui, UiBuilder, Vec2,
};

use crate::contracts::QualityTier;
use crate::live_settings::LiveSimSettings;
use crate::theme::{
    self, ACCENT, ACCENT_HOVER, ACCENT_SOFT, CARD_BG, CARD_BG_HOVER, HAIRLINE, HAIRLINE_STRONG,
    PANEL_BG, PANEL_BG_DARK, RADIUS, TEXT_MUTED, TEXT_PRIMARY,
};

/// Top-level action returned from `settings::show`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingsAction {
    None,
    BackToMenu,
    Applied,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingsTab {
    Graphics,
    CameraHud,
    Audio,
    Controls,
}

impl SettingsTab {
    pub const ALL: [SettingsTab; 4] = [
        SettingsTab::Graphics,
        SettingsTab::CameraHud,
        SettingsTab::Audio,
        SettingsTab::Controls,
    ];

    fn label(self) -> &'static str {
        match self {
            SettingsTab::Graphics => "Graphics & Display",
            SettingsTab::CameraHud => "Camera & HUD",
            SettingsTab::Audio => "Audio",
            SettingsTab::Controls => "Controls Reference",
        }
    }

    fn subtitle(self) -> &'static str {
        match self {
            SettingsTab::Graphics => "Tier, scale, HDR, bloom & shadows",
            SettingsTab::CameraHud => "FOV, sensitivity, scale & clock",
            SettingsTab::Audio => "Orbital music, RCS & VR900 SFX",
            SettingsTab::Controls => "Live KSP flight & camera keybinds",
        }
    }
}

fn quality_tier_label(t: QualityTier) -> &'static str {
    match t {
        QualityTier::Low => "Low",
        QualityTier::Medium => "Medium",
        QualityTier::High => "High",
        QualityTier::Ultra => "Ultra",
    }
}

fn quality_tier_spec(t: QualityTier) -> &'static str {
    match t {
        QualityTier::Low => "1024² detail · 4× aniso · 1024 CSM · 12 horizon steps · 2× MSAA",
        QualityTier::Medium => "1024² detail · 8× aniso · 2048 CSM · 16 horizon steps · 4× MSAA",
        QualityTier::High => "2048² detail · 16× aniso · 3072 CSM · 24 horizon steps · 4× MSAA",
        QualityTier::Ultra => "2048² detail · 16× aniso · 4096 CSM · 32 horizon steps · 4× MSAA",
    }
}

pub struct SettingsState {
    pub active_tab: SettingsTab,
    pub dirty: bool,
    pub draft: LiveSimSettings,
    pub status_msg: Option<String>,
    applied_flash_frames: u16,
    backdrop_loaded: bool,
    backdrop_tex: Option<TextureHandle>,
}

impl Default for SettingsState {
    fn default() -> Self {
        Self::new()
    }
}

impl SettingsState {
    pub fn new() -> Self {
        Self {
            active_tab: SettingsTab::Graphics,
            dirty: false,
            draft: LiveSimSettings::load_from_disk(),
            status_msg: None,
            applied_flash_frames: 0,
            backdrop_loaded: false,
            backdrop_tex: None,
        }
    }

    pub fn sync_from_live(&mut self, live: &LiveSimSettings) {
        self.draft = live.clamped();
        self.dirty = false;
        self.status_msg = None;
    }

    pub fn apply_to_live(&self, live: &mut LiveSimSettings) {
        *live = self.draft.clamped();
    }

    pub fn reset_defaults(&mut self) {
        let windows = self.draft.windows.clone();
        self.draft = LiveSimSettings::default();
        self.draft.windows = windows;
        self.dirty = true;
        self.status_msg = Some("Defaults staged (click Apply to save)".into());
    }

    fn ensure_backdrop(&mut self, ctx: &egui::Context) -> Option<&TextureHandle> {
        if !self.backdrop_loaded {
            self.backdrop_loaded = true;
            self.backdrop_tex = theme::load_local_texture(
                ctx,
                "assets/splash/AS11-44-6665.jpg",
                "settings_bg_tex",
            );
        }
        self.backdrop_tex.as_ref()
    }
}

pub fn show(ui: &mut Ui, state: &mut SettingsState) -> SettingsAction {
    let rect = ui.max_rect();
    let painter = ui.painter_at(rect);

    if state.applied_flash_frames > 0 {
        state.applied_flash_frames -= 1;
    }

    if let Some(tex) = state.ensure_backdrop(ui.ctx()) {
        theme::paint_cover_texture(&painter, rect, tex, 0.5_f32, 0.5_f32, 1.08_f32, 0.24_f32);
    } else {
        theme::paint_fallback_space(&painter, rect);
    }
    painter.rect_filled(rect, 0.0_f32, Color32::from_rgba_unmultiplied(16, 17, 17, 212));

    let mut action = SettingsAction::None;

    // ── Slim top bar ──────────────────────────────────────────────────────────
    let top_bar_h = 38.0_f32;
    let top_bar = Rect::from_min_size(rect.min, Vec2::new(rect.width(), top_bar_h));
    painter.rect_filled(top_bar, 0.0_f32, Color32::from_rgb(0x20, 0x22, 0x21));
    painter.line_segment(
        [top_bar.left_bottom(), top_bar.right_bottom()],
        Stroke::new(1.0_f32, HAIRLINE),
    );

    let back_rect = Rect::from_min_size(
        Pos2::new(top_bar.left() + 14.0_f32, top_bar.center().y - 12.0_f32),
        Vec2::new(108.0_f32, 24.0_f32),
    );
    let back_resp = ui.interact(back_rect, ui.id().with("set_back"), Sense::click());
    painter.text(
        Pos2::new(back_rect.left() + 4.0_f32, back_rect.center().y),
        Align2::LEFT_CENTER,
        "< Main Menu",
        FontId::proportional(12.5_f32),
        if back_resp.hovered() { TEXT_PRIMARY } else { TEXT_MUTED },
    );
    if back_resp.clicked() {
        action = SettingsAction::BackToMenu;
    }

    painter.text(
        top_bar.center(),
        Align2::CENTER_CENTER,
        "SETTINGS",
        FontId::monospace(13.0_f32),
        TEXT_PRIMARY,
    );

    // ── Content area: left tab rail + right scrollable panel ─────────────────
    let pad = 14.0_f32;
    let gutter = 12.0_f32;
    let bot_bar_h = 50.0_f32;
    let content = Rect::from_min_max(
        Pos2::new(rect.left() + pad, top_bar.bottom() + pad),
        Pos2::new(rect.right() - pad, rect.bottom() - bot_bar_h),
    );
    let rail_w = 224.0_f32.min(content.width() * 0.28_f32).max(168.0_f32);
    let rail_rect = Rect::from_min_size(content.min, Vec2::new(rail_w, content.height()));
    let body_rect = Rect::from_min_max(
        Pos2::new(rail_rect.right() + gutter, content.top()),
        content.right_bottom(),
    );

    let rp = ui.painter_at(rail_rect);
    draw_panel_chrome(&rp, rail_rect, "CATEGORIES");
    let rail_inner = Rect::from_min_max(
        Pos2::new(rail_rect.left() + 8.0_f32, rail_rect.top() + 30.0_f32),
        Pos2::new(rail_rect.right() - 8.0_f32, rail_rect.bottom() - 8.0_f32),
    );
    ui.scope_builder(UiBuilder::new().max_rect(rail_inner), |ui| {
        ui.spacing_mut().item_spacing.y = 4.0_f32;
        for tab in SettingsTab::ALL {
            let active = state.active_tab == tab;
            let (tr, resp) =
                ui.allocate_exact_size(Vec2::new(ui.available_width(), 42.0_f32), Sense::click());
            let tp = ui.painter_at(tr);
            let bg = if active {
                ACCENT_SOFT
            } else if resp.hovered() {
                CARD_BG_HOVER
            } else {
                Color32::TRANSPARENT
            };
            tp.rect_filled(tr, RADIUS, bg);
            if active {
                tp.rect_filled(
                    Rect::from_min_size(tr.min, Vec2::new(2.5_f32, tr.height())),
                    0.0_f32,
                    ACCENT,
                );
            } else if resp.hovered() {
                tp.rect_stroke(tr, RADIUS, Stroke::new(1.0_f32, HAIRLINE), StrokeKind::Inside);
            }
            tp.text(
                Pos2::new(tr.left() + 10.0_f32, tr.top() + 14.0_f32),
                Align2::LEFT_CENTER,
                tab.label(),
                FontId::proportional(11.5_f32),
                if active { TEXT_PRIMARY } else { Color32::from_rgb(206, 210, 214) },
            );
            tp.text(
                Pos2::new(tr.left() + 10.0_f32, tr.top() + 29.0_f32),
                Align2::LEFT_CENTER,
                tab.subtitle(),
                FontId::monospace(8.5_f32),
                TEXT_MUTED,
            );
            if resp.clicked() {
                state.active_tab = tab;
            }
        }
    });

    let bp = ui.painter_at(body_rect);
    draw_panel_chrome(&bp, body_rect, &state.active_tab.label().to_uppercase());
    let body_inner = Rect::from_min_max(
        Pos2::new(body_rect.left() + 14.0_f32, body_rect.top() + 32.0_f32),
        Pos2::new(body_rect.right() - 14.0_f32, body_rect.bottom() - 10.0_f32),
    );
    ui.scope_builder(UiBuilder::new().max_rect(body_inner), |ui| {
        ScrollArea::vertical()
            .id_salt(("settings_body_scroll", state.active_tab as u8))
            .auto_shrink([false, false])
            .show(ui, |ui| match state.active_tab {
                SettingsTab::Graphics => draw_graphics_tab(ui, state),
                SettingsTab::CameraHud => draw_camera_hud_tab(ui, state),
                SettingsTab::Audio => draw_audio_tab(ui, state),
                SettingsTab::Controls => draw_controls_tab(ui),
            });
    });

    // ── Bottom bar: Reset Defaults & Apply ───────────────────────────────────
    let reset_rect = Rect::from_min_size(
        Pos2::new(rect.left() + pad, rect.bottom() - 40.0_f32),
        Vec2::new(132.0_f32, 30.0_f32),
    );
    let reset_resp = ui.interact(reset_rect, ui.id().with("set_reset"), Sense::click());
    painter.rect_filled(
        reset_rect,
        RADIUS,
        if reset_resp.hovered() { CARD_BG_HOVER } else { CARD_BG },
    );
    painter.rect_stroke(
        reset_rect,
        RADIUS,
        Stroke::new(1.0_f32, HAIRLINE_STRONG),
        StrokeKind::Inside,
    );
    painter.text(
        reset_rect.center(),
        Align2::CENTER_CENTER,
        "Reset Defaults",
        FontId::proportional(12.0_f32),
        TEXT_PRIMARY,
    );
    if reset_resp.clicked() {
        state.reset_defaults();
    }

    if state.applied_flash_frames > 0 {
        let msg = state
            .status_msg
            .as_deref()
            .unwrap_or("Saved to config.toml");
        painter.text(
            Pos2::new(rect.right() - pad - 144.0_f32, rect.bottom() - 25.0_f32),
            Align2::RIGHT_CENTER,
            msg,
            FontId::monospace(10.0_f32),
            Color32::from_rgb(138, 206, 152),
        );
    } else if state.dirty {
        painter.text(
            Pos2::new(rect.right() - pad - 144.0_f32, rect.bottom() - 25.0_f32),
            Align2::RIGHT_CENTER,
            "Unsaved changes",
            FontId::monospace(10.0_f32),
            TEXT_MUTED,
        );
    }

    let apply_rect = Rect::from_min_size(
        Pos2::new(rect.right() - pad - 130.0_f32, rect.bottom() - 40.0_f32),
        Vec2::new(130.0_f32, 30.0_f32),
    );
    let apply_resp = ui.interact(apply_rect, ui.id().with("set_apply"), Sense::click());
    painter.rect_filled(
        apply_rect,
        RADIUS,
        if apply_resp.hovered() { ACCENT_HOVER } else { ACCENT },
    );
    painter.text(
        apply_rect.center(),
        Align2::CENTER_CENTER,
        "Apply & Save",
        FontId::proportional(12.0_f32),
        TEXT_PRIMARY,
    );
    if apply_resp.clicked() {
        state.dirty = false;
        state.applied_flash_frames = 180;
        state.status_msg = Some("Applied & saved to config.toml".into());
        action = SettingsAction::Applied;
    }

    action
}

fn draw_panel_chrome(painter: &egui::Painter, rect: Rect, title: &str) {
    painter.rect_filled(rect, RADIUS, PANEL_BG);
    painter.rect_stroke(rect, RADIUS, Stroke::new(1.0_f32, HAIRLINE), StrokeKind::Inside);

    let hdr = Rect::from_min_size(rect.min, Vec2::new(rect.width(), 24.0_f32));
    painter.rect_filled(hdr, RADIUS, PANEL_BG_DARK);
    painter.line_segment([hdr.left_bottom(), hdr.right_bottom()], Stroke::new(1.0_f32, HAIRLINE));
    painter.text(
        Pos2::new(hdr.left() + 10.0_f32, hdr.center().y),
        Align2::LEFT_CENTER,
        title,
        FontId::monospace(10.0_f32),
        TEXT_PRIMARY,
    );
}

fn setting_section(ui: &mut Ui, title: &str) {
    ui.add_space(6.0_f32);
    ui.label(
        egui::RichText::new(title)
            .monospace()
            .size(9.5_f32)
            .color(TEXT_MUTED),
    );
    ui.add_space(4.0_f32);
}

fn setting_row(ui: &mut Ui, label: &str, desc: &str, control: impl FnOnce(&mut Ui)) {
    let row_frame = egui::Frame::NONE
        .fill(Color32::from_rgba_unmultiplied(28, 30, 29, 175))
        .stroke(Stroke::new(1.0_f32, HAIRLINE))
        .corner_radius(RADIUS)
        .inner_margin(egui::Margin::symmetric(10, 6));
    row_frame.show(ui, |ui| {
        ui.set_width(ui.available_width());
        ui.horizontal(|ui| {
            let label_w = (ui.available_width() * 0.50_f32).max(165.0_f32);
            ui.allocate_ui_with_layout(
                Vec2::new(label_w, 32.0_f32),
                egui::Layout::top_down(egui::Align::Min),
                |ui| {
                    ui.label(egui::RichText::new(label).size(11.5_f32).color(TEXT_PRIMARY));
                    ui.label(egui::RichText::new(desc).size(9.5_f32).color(TEXT_MUTED));
                },
            );
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), control);
        });
    });
    ui.add_space(4.0_f32);
}

fn draw_graphics_tab(ui: &mut Ui, state: &mut SettingsState) {
    setting_section(ui, "QUALITY TIER & DISPLAY");

    let tier_desc = quality_tier_spec(state.draft.quality_tier);
    setting_row(ui, "Quality Tier", tier_desc, |ui| {
        ComboBox::from_id_salt("set_gfx_tier")
            .selected_text(quality_tier_label(state.draft.quality_tier))
            .width(140.0_f32)
            .show_ui(ui, |ui| {
                for opt in [
                    QualityTier::Low,
                    QualityTier::Medium,
                    QualityTier::High,
                    QualityTier::Ultra,
                ] {
                    if ui
                        .selectable_value(
                            &mut state.draft.quality_tier,
                            opt,
                            quality_tier_label(opt),
                        )
                        .changed()
                    {
                        state.dirty = true;
                    }
                }
            });
    });

    setting_row(ui, "Display Mode", "Borderless fullscreen or resizable window (F11)", |ui| {
        let label = if state.draft.borderless_fullscreen {
            "Borderless Fullscreen"
        } else {
            "Windowed"
        };
        ComboBox::from_id_salt("set_gfx_mode")
            .selected_text(label)
            .width(160.0_f32)
            .show_ui(ui, |ui| {
                if ui
                    .selectable_value(
                        &mut state.draft.borderless_fullscreen,
                        true,
                        "Borderless Fullscreen",
                    )
                    .changed()
                {
                    state.dirty = true;
                }
                if ui
                    .selectable_value(&mut state.draft.borderless_fullscreen, false, "Windowed")
                    .changed()
                {
                    state.dirty = true;
                }
            });
    });

    setting_row(ui, "Render Scale", "Internal 3D framebuffer resolution multiplier", |ui| {
        ui.spacing_mut().slider_width = 160.0_f32;
        if ui
            .add(
                Slider::new(&mut state.draft.render_scale, 0.50_f32..=1.25_f32)
                    .custom_formatter(|v, _| format!("{:.0}%", v * 100.0)),
            )
            .changed()
        {
            state.dirty = true;
        }
    });

    setting_row(ui, "VSync", "Synchronize present to display refresh (applied on startup)", |ui| {
        let on = state.draft.vsync;
        if ui
            .checkbox(&mut state.draft.vsync, if on { "Enabled" } else { "Off" })
            .changed()
        {
            state.dirty = true;
        }
    });

    setting_row(ui, "Target FPS Cap", "Frame pacing ceiling when VSync is off (0 = uncapped)", |ui| {
        let cap_label = if state.draft.fps_cap == 0 {
            "Uncapped".to_owned()
        } else {
            format!("{} fps", state.draft.fps_cap)
        };
        ComboBox::from_id_salt("set_gfx_fps")
            .selected_text(cap_label)
            .width(140.0_f32)
            .show_ui(ui, |ui| {
                for cap in [30_u32, 60, 120, 144, 0] {
                    let lbl = if cap == 0 {
                        "Uncapped".to_owned()
                    } else {
                        format!("{cap} fps")
                    };
                    if ui
                        .selectable_value(&mut state.draft.fps_cap, cap, lbl)
                        .changed()
                    {
                        state.dirty = true;
                    }
                }
            });
    });

    setting_section(ui, "LUNAR RENDERER & HDR POST-PROCESSING");

    setting_row(ui, "Terrain LOD / SSE Scale", "Scales collar subdivision density and horizon tessellation", |ui| {
        ui.spacing_mut().slider_width = 160.0_f32;
        if ui
            .add(
                Slider::new(&mut state.draft.terrain_lod_scale, 0.50_f32..=1.50_f32)
                    .custom_formatter(|v, _| format!("{:.0}%", v * 100.0)),
            )
            .changed()
        {
            state.dirty = true;
        }
    });

    setting_row(ui, "Shadows (CSM + Horizon)", "Toggle directional shadow cascades and heightfield shadows", |ui| {
        let on = state.draft.fx_shadows;
        if ui
            .checkbox(&mut state.draft.fx_shadows, if on { "Enabled" } else { "Off" })
            .changed()
        {
            state.dirty = true;
        }
    });

    setting_row(ui, "Optical HDR Bloom", "5-mip Karis bloom on >1.15 linear HDR bright limbs, Sun & throat", |ui| {
        let on = state.draft.fx_bloom;
        if ui
            .checkbox(&mut state.draft.fx_bloom, if on { "Enabled" } else { "Off" })
            .changed()
        {
            state.dirty = true;
        }
    });

    setting_row(ui, "Photographic Auto-EV", "Clamped luminance auto-exposure (sunlit orbital / backlit limb)", |ui| {
        let on = state.draft.auto_ev;
        if ui
            .checkbox(&mut state.draft.auto_ev, if on { "Auto-EV" } else { "Manual" })
            .changed()
        {
            state.dirty = true;
        }
    });

    setting_row(ui, "Exposure EV Trim", "Fine exposure bias (-2.0 to +2.0 EV stops)", |ui| {
        ui.spacing_mut().slider_width = 160.0_f32;
        if ui
            .add(
                Slider::new(&mut state.draft.ev_trim, -2.0_f32..=2.0_f32)
                    .custom_formatter(|v, _| format!("{:+.2} EV", v)),
            )
            .changed()
        {
            state.dirty = true;
        }
    });

    setting_row(ui, "PSI Regolith Dust & Plume", "Toggle low-altitude engine dust sheet particles", |ui| {
        let on = state.draft.fx_psi_dust;
        if ui
            .checkbox(&mut state.draft.fx_psi_dust, if on { "Enabled" } else { "Off" })
            .changed()
        {
            state.dirty = true;
        }
    });

    setting_row(ui, "NAC Regional Patches", "Stream 0.5-2 m/px LROC NAC regional cutouts (LRU-capped, global fallback)", |ui| {
        let on = state.draft.nac_patches_enabled;
        if ui
            .checkbox(&mut state.draft.nac_patches_enabled, if on { "Enabled" } else { "Global Only" })
            .changed()
        {
            state.dirty = true;
        }
    });
}

fn draw_camera_hud_tab(ui: &mut Ui, state: &mut SettingsState) {
    setting_section(ui, "FREE CAMERA");

    setting_row(ui, "Vertical Field of View", "Camera vertical FOV (30° to 75°)", |ui| {
        ui.spacing_mut().slider_width = 160.0_f32;
        if ui
            .add(
                Slider::new(&mut state.draft.camera_fov_deg, 30.0_f32..=75.0_f32)
                    .custom_formatter(|v, _| format!("{:.0}°", v)),
            )
            .changed()
        {
            state.dirty = true;
        }
    });

    setting_row(ui, "Mouse Orbit Sensitivity", "RMB orbit drag speed multiplier", |ui| {
        ui.spacing_mut().slider_width = 160.0_f32;
        if ui
            .add(
                Slider::new(&mut state.draft.mouse_sensitivity, 0.30_f32..=2.50_f32)
                    .custom_formatter(|v, _| format!("{:.2}×", v)),
            )
            .changed()
        {
            state.dirty = true;
        }
    });

    setting_row(ui, "Invert Camera Y", "Flip vertical mouse orbit direction", |ui| {
        let inv = state.draft.invert_y;
        if ui
            .checkbox(&mut state.draft.invert_y, if inv { "Inverted" } else { "Normal" })
            .changed()
        {
            state.dirty = true;
        }
    });

    setting_section(ui, "COCKPIT HUD (zTHEME)");

    setting_row(ui, "HUD UI Scale", "Global egui zoom factor for DPI comfort", |ui| {
        ui.spacing_mut().slider_width = 160.0_f32;
        if ui
            .add(
                Slider::new(&mut state.draft.hud_scale, 0.80_f32..=1.25_f32)
                    .custom_formatter(|v, _| format!("{:.0}%", v * 100.0)),
            )
            .changed()
        {
            state.dirty = true;
        }
    });

    setting_row(ui, "Panel Opacity", "Matte charcoal opacity across cockpit HUD & tool windows", |ui| {
        ui.spacing_mut().slider_width = 160.0_f32;
        if ui
            .add(
                Slider::new(&mut state.draft.glass_opacity, 0.45_f32..=0.95_f32)
                    .custom_formatter(|v, _| format!("{:.0}%", v * 100.0)),
            )
            .changed()
        {
            state.dirty = true;
        }
    });

    setting_row(ui, "Default Mission Clock", "Start flight clock in MET or full UTC", |ui| {
        let utc = state.draft.clock_default_utc;
        if ui
            .checkbox(
                &mut state.draft.clock_default_utc,
                if utc { "UTC Date+Time" } else { "MET (T+)" },
            )
            .changed()
        {
            state.dirty = true;
        }
    });

    setting_section(ui, "SPACECRAFT SYSTEMS REALISM");

    setting_row(
        ui,
        "Systems Realism",
        state.draft.realism_preset.description(),
        |ui| {
            ComboBox::from_id_salt("set_systems_realism")
                .selected_text(state.draft.realism_preset.label())
                .width(160.0_f32)
                .show_ui(ui, |ui| {
                    for preset in sim::systems::RealismPreset::ALL {
                        if ui
                            .selectable_value(
                                &mut state.draft.realism_preset,
                                preset,
                                preset.label(),
                            )
                            .on_hover_text(preset.description())
                            .changed()
                        {
                            state.dirty = true;
                        }
                    }
                });
        },
    );

    setting_section(ui, "PHASE 10 ASTRODYNAMICS, HIL & VIRTUAL COCKPIT");

    setting_row(
        ui,
        "Gravity Model / Harmonics Degree",
        "Truncated lunar spherical harmonics + mascons (0 = Keplerian parity, 2 / 8 / 20)",
        |ui| {
            let deg_lbl = match state.draft.gravity_harmonics_degree {
                0 => "0 (Keplerian Parity)",
                2 => "2 (J2 / C22 / S22)",
                8 => "8 (Low-Deg + Mascons)",
                _ => "20 (GRGM1200 + Mascons)",
            };
            ComboBox::from_id_salt("set_gravity_harmonics")
                .selected_text(deg_lbl)
                .width(180.0_f32)
                .show_ui(ui, |ui| {
                    for (deg, lbl) in [
                        (0u8, "0 (Keplerian Parity)"),
                        (2u8, "2 (J2 / C22 / S22)"),
                        (8u8, "8 (Low-Deg + Mascons)"),
                        (20u8, "20 (GRGM1200 + Mascons)"),
                    ] {
                        if ui
                            .selectable_value(&mut state.draft.gravity_harmonics_degree, deg, lbl)
                            .changed()
                        {
                            state.dirty = true;
                        }
                    }
                });
        },
    );

    setting_row(
        ui,
        "CR3BP / N-Body Mode",
        "Opt-in Earth-Moon CR3BP or Earth-Moon-Sun Ephemeris N-Body + SRP",
        |ui| {
            ComboBox::from_id_salt("set_nbody_mode")
                .selected_text(state.draft.nbody_mode.label())
                .width(180.0_f32)
                .show_ui(ui, |ui| {
                    for mode in crate::live_settings::NbodySetting::ALL {
                        if ui
                            .selectable_value(&mut state.draft.nbody_mode, mode, mode.label())
                            .changed()
                        {
                            state.dirty = true;
                        }
                    }
                });
        },
    );

    setting_row(
        ui,
        "HIL Bridge (localhost opt-in)",
        "Bind 127.0.0.1 authenticated NDJSON HIL server for external flight software",
        |ui| {
            let on = state.draft.hil_bridge_enabled;
            if ui
                .checkbox(&mut state.draft.hil_bridge_enabled, if on { "Enabled (127.0.0.1)" } else { "Disabled" })
                .changed()
            {
                state.dirty = true;
            }
        },
    );

    setting_row(
        ui,
        "Virtual Cockpit (IVA Override)",
        "Enable 3D switchboard / DSKY view (C key) on all craft (always on for crewed landers)",
        |ui| {
            let on = state.draft.virtual_cockpit_override;
            if ui
                .checkbox(&mut state.draft.virtual_cockpit_override, if on { "All Craft" } else { "Crewed Only" })
                .changed()
            {
                state.dirty = true;
            }
        },
    );
}

fn draw_audio_tab(ui: &mut Ui, state: &mut SettingsState) {
    setting_section(ui, "AUDIO MIXER (LIVE WIRED — ORBITAL MUSIC + VACUUM RCS & VR900 SFX)");

    setting_row(ui, "Radio Voice Loop", "Delayed (~1.28 s / RTT) Apollo/Artemis mission callouts (muted when occulted)", |ui| {
        let mut active = !state.draft.audio_voice_muted;
        let lbl = if active { "Enabled" } else { "Muted" };
        if ui
            .checkbox(&mut active, lbl)
            .changed()
        {
            state.draft.audio_voice_muted = !active;
            state.dirty = true;
        }
    });

    setting_row(ui, "Mute All Audio", "Immediately mutes orbital soundtrack and spacecraft SFX", |ui| {
        let muted = state.draft.audio_muted;
        if ui
            .checkbox(&mut state.draft.audio_muted, if muted { "Muted" } else { "Active" })
            .changed()
        {
            state.dirty = true;
        }
    });

    ui.add_enabled_ui(!state.draft.audio_muted, |ui| {
        setting_row(ui, "Master Volume", "Live master output gain (persisted in config.toml)", |ui| {
            ui.spacing_mut().slider_width = 160.0_f32;
            if ui
                .add(
                    Slider::new(&mut state.draft.audio_master, 0.0_f32..=1.0_f32)
                        .custom_formatter(|v, _| format!("{:.0}%", v * 100.0)),
                )
                .changed()
            {
                state.dirty = true;
            }
        });

        setting_row(
            ui,
            "Music Volume",
            "Looping CC-BY orbital music from assets/audio/music/ (crossfades on descent)",
            |ui| {
                ui.spacing_mut().slider_width = 160.0_f32;
                if ui
                    .add(
                        Slider::new(&mut state.draft.audio_music, 0.0_f32..=1.0_f32)
                            .custom_formatter(|v, _| format!("{:.0}%", v * 100.0)),
                    )
                    .changed()
                {
                    state.dirty = true;
                }
            },
        );

        setting_row(
            ui,
            "SFX Volume",
            "Hull-transmitted RCS solenoid clicks/gas & VR900 chamber rumble/turbopump",
            |ui| {
                ui.spacing_mut().slider_width = 160.0_f32;
                if ui
                    .add(
                        Slider::new(&mut state.draft.audio_sfx, 0.0_f32..=1.0_f32)
                            .custom_formatter(|v, _| format!("{:.0}%", v * 100.0)),
                    )
                    .changed()
                {
                    state.dirty = true;
                }
            },
        );
    });
}

fn draw_controls_tab(ui: &mut Ui) {
    setting_section(ui, "ACTIVE FLIGHT & CAMERA KEYBINDS");
    let rows = [
        ("Attitude (RCAH)", "W/S Pitch · A/D Yaw · Q/E Roll"),
        ("Main Engine Throttle", "Shift Increase · Ctrl Decrease · Z 100% · X Cut 0%"),
        ("Flight Systems", "T Toggle RCAH · F Hold Invert RCAH · R Toggle RCS"),
        ("RCS Translation", "H/N Forward/Back · J/L Left/Right · I/K Down/Up"),
        ("Orbital Map View", "M Toggle Map View · Tab Focus Moon/Craft · RMB Orbit · Scroll Zoom"),
        ("Free Camera", "RMB Drag Orbit (unclamped) · MMB Drag Pan · Double-MMB Reset CG · Scroll Zoom"),
        ("Virtual Cockpit (IVA)", "C Toggle 3D Switchboard / DSKY View (Crewed Landers)"),
        ("Camera Reset", "` Reset CG Orbit · Arrow Keys Orbit"),
        ("Time Warp", ", / . On-Rails Warp · Alt+, / Alt+. Physics Warp (2×–4×) · / Stop (1×) · Space/P Pause"),
        ("Debug Overlays", "F6 Force/Torque Vectors · F7 Thermal Heatmap · F8 Hardpoints & Gizmos"),
        ("Display & UI", "F2 Hide/Show HUD · F11 / Alt+Enter Fullscreen · Esc Pause Modal"),
    ];
    for (k, v) in rows {
        setting_row(ui, k, "Active binding", |ui| {
            ui.label(egui::RichText::new(v).monospace().size(10.5_f32).color(TEXT_PRIMARY));
        });
    }
}
