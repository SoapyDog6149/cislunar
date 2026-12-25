//! X-Plane 12-inspired `Settings` screen for the 6-DOF lunar simulation:
//! left category rail (`Graphics`, `Audio`, `Physics & Sim`,
//! `Controls & Bindings`, `Controller / HOTAS`), right scrollable panel,
//! slim `< Main Menu` / `SETTINGS` header bar, and bottom `Reset Defaults` /
//! `Apply` bar.

use egui::{
    Align2, Color32, ComboBox, FontId, Pos2, Rect, ScrollArea, Sense, Slider, Stroke, StrokeKind,
    TextureHandle, Ui, UiBuilder, Vec2,
};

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
    Audio,
    Physics,
    Controls,
    Controller,
}

impl SettingsTab {
    pub const ALL: [SettingsTab; 5] = [
        SettingsTab::Graphics,
        SettingsTab::Audio,
        SettingsTab::Physics,
        SettingsTab::Controls,
        SettingsTab::Controller,
    ];

    fn label(self) -> &'static str {
        match self {
            SettingsTab::Graphics => "Graphics",
            SettingsTab::Audio => "Audio",
            SettingsTab::Physics => "Physics & Sim",
            SettingsTab::Controls => "Controls & Bindings",
            SettingsTab::Controller => "Controller / HOTAS",
        }
    }

    fn subtitle(self) -> &'static str {
        match self {
            SettingsTab::Graphics => "Renderer, clipmap & HUD",
            SettingsTab::Audio => "Vacuum acoustics & alarms",
            SettingsTab::Physics => "Integrator & realism",
            SettingsTab::Controls => "Keyboard bindings",
            SettingsTab::Controller => "Axes, deadzone & expo",
        }
    }
}

/// Quality tier aligned with `contracts::QualityTier`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QualityTierOption {
    Low,
    Medium,
    High,
    Ultra,
}

impl QualityTierOption {
    pub const ALL: [QualityTierOption; 4] = [
        QualityTierOption::Low,
        QualityTierOption::Medium,
        QualityTierOption::High,
        QualityTierOption::Ultra,
    ];

    fn label(self) -> &'static str {
        match self {
            QualityTierOption::Low => "Low",
            QualityTierOption::Medium => "Medium",
            QualityTierOption::High => "High",
            QualityTierOption::Ultra => "Ultra",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DisplayMode {
    Windowed,
    Borderless,
    Fullscreen,
}

impl DisplayMode {
    pub const ALL: [DisplayMode; 3] = [
        DisplayMode::Windowed,
        DisplayMode::Borderless,
        DisplayMode::Fullscreen,
    ];

    fn label(self) -> &'static str {
        match self {
            DisplayMode::Windowed => "Windowed",
            DisplayMode::Borderless => "Borderless",
            DisplayMode::Fullscreen => "Fullscreen",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AcousticModel {
    VacuumAuthentic,
    CinematicExternal,
}

impl AcousticModel {
    fn label(self) -> &'static str {
        match self {
            AcousticModel::VacuumAuthentic => "Vacuum Authentic (structure-borne cockpit only)",
            AcousticModel::CinematicExternal => "Cinematic External",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GravityModel {
    PointMass,
    J2Harmonics,
}

impl GravityModel {
    fn label(self) -> &'static str {
        match self {
            GravityModel::PointMass => "Point Mass (spherical)",
            GravityModel::J2Harmonics => "J2 / Harmonics",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CollisionMode {
    RealisticImpact,
    SafeBounce,
}

impl CollisionMode {
    fn label(self) -> &'static str {
        match self {
            CollisionMode::RealisticImpact => "Realistic Impact (destruct / tip-over)",
            CollisionMode::SafeBounce => "Safe Bounce (training)",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RealismPreset {
    Realistic,
    Assisted,
}

impl RealismPreset {
    fn label(self) -> &'static str {
        match self {
            RealismPreset::Realistic => "Realistic",
            RealismPreset::Assisted => "Assisted",
        }
    }
}

#[derive(Debug, Clone)]
pub struct KeyBinding {
    pub category: &'static str,
    pub action: &'static str,
    pub key: String,
}

#[derive(Debug, Clone)]
pub struct AxisBinding {
    pub name: &'static str,
    pub assignment: &'static str,
    pub invert: bool,
    pub value: f32,
}

const KEY_CHOICES: &[&str] = &[
    "W", "S", "A", "D", "Q", "E", "I", "K", "J", "L", "U", "O", "Shift", "Ctrl", "Space", "Tab",
    "P", "R", "C", "T", "G", "B", "F", "X", ",", ".", "Unbound",
];

const AXIS_CHOICES: &[&str] = &[
    "None",
    "Axis 0 (X / Roll)",
    "Axis 1 (Y / Pitch)",
    "Axis 2 (Z / Yaw)",
    "Axis 3 (Throttle)",
    "Axis 4 (Rocker)",
    "Axis 5 (Dial X)",
    "Axis 6 (Dial Y)",
];

const MOCK_DEVICES: &[&str] = &[
    "None (Keyboard Only)",
    "Thrustmaster T.16000M FCS (mock)",
    "VPC MongoosT-50CM3 (mock)",
    "Logitech X56 Rhino HOTAS (mock)",
];

pub struct SettingsState {
    pub active_tab: SettingsTab,
    pub dirty: bool,
    applied_flash_frames: u16,

    // Graphics
    pub quality_tier: QualityTierOption,
    pub display_mode: DisplayMode,
    pub resolution: &'static str,
    pub vsync: bool,
    pub target_fps_cap: u32,
    pub clipmap_detail: f32,
    pub shadow_resolution: u32,
    pub show_perf_overlay: bool,

    // Audio
    pub master_volume: f32,
    pub engine_rcs_volume: f32,
    pub avionics_volume: f32,
    pub acoustic_model: AcousticModel,
    pub muted: bool,

    // Physics & Sim
    pub integrator_hz: u32,
    pub gravity_model: GravityModel,
    pub propellant_depletion: bool,
    pub collision_mode: CollisionMode,
    pub max_time_warp: u32,
    pub realism_preset: RealismPreset,

    // Controls & Bindings
    pub bindings: Vec<KeyBinding>,

    // Controller / HOTAS
    pub selected_device: &'static str,
    pub axes: Vec<AxisBinding>,
    pub deadzone: f32,
    pub expo: f32,

    // Background cache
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
            applied_flash_frames: 0,

            quality_tier: QualityTierOption::High,
            display_mode: DisplayMode::Borderless,
            resolution: "1920x1080",
            vsync: true,
            target_fps_cap: 60,
            clipmap_detail: 0.75_f32,
            shadow_resolution: 2048,
            show_perf_overlay: true,

            master_volume: 0.80_f32,
            engine_rcs_volume: 0.70_f32,
            avionics_volume: 0.85_f32,
            acoustic_model: AcousticModel::VacuumAuthentic,
            muted: false,

            integrator_hz: 200,
            gravity_model: GravityModel::J2Harmonics,
            propellant_depletion: true,
            collision_mode: CollisionMode::RealisticImpact,
            max_time_warp: 25,
            realism_preset: RealismPreset::Realistic,

            bindings: default_bindings(),

            selected_device: MOCK_DEVICES[0],
            axes: default_axes(),
            deadzone: 0.05_f32,
            expo: 0.25_f32,

            backdrop_loaded: false,
            backdrop_tex: None,
        }
    }

    pub fn reset_defaults(&mut self) {
        let tab = self.active_tab;
        let bg_loaded = self.backdrop_loaded;
        let bg_tex = self.backdrop_tex.take();
        *self = Self::new();
        self.active_tab = tab;
        self.backdrop_loaded = bg_loaded;
        self.backdrop_tex = bg_tex;
        self.dirty = true;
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

fn default_bindings() -> Vec<KeyBinding> {
    vec![
        KeyBinding { category: "Flight", action: "Throttle +", key: "Shift".to_owned() },
        KeyBinding { category: "Flight", action: "Throttle -", key: "Ctrl".to_owned() },
        KeyBinding { category: "Flight", action: "Pitch Up / Down", key: "S".to_owned() },
        KeyBinding { category: "Flight", action: "Pitch Nose Down", key: "W".to_owned() },
        KeyBinding { category: "Flight", action: "Yaw Left / Right", key: "Q".to_owned() },
        KeyBinding { category: "Flight", action: "Roll Left / Right", key: "A".to_owned() },
        KeyBinding { category: "Flight", action: "RCS Translate Fwd/Back", key: "I".to_owned() },
        KeyBinding { category: "Flight", action: "RCS Translate Lat/Vert", key: "J".to_owned() },
        KeyBinding { category: "GNC / Mode", action: "RCAH Attitude Hold", key: "T".to_owned() },
        KeyBinding { category: "GNC / Mode", action: "Hold Prograde", key: "K".to_owned() },
        KeyBinding { category: "GNC / Mode", action: "Hold Retrograde", key: "L".to_owned() },
        KeyBinding { category: "GNC / Mode", action: "Stage / Abort", key: "Space".to_owned() },
        KeyBinding { category: "Sim", action: "Pause / Resume", key: "P".to_owned() },
        KeyBinding { category: "Sim", action: "Time-Warp +", key: ".".to_owned() },
        KeyBinding { category: "Sim", action: "Time-Warp -", key: ",".to_owned() },
        KeyBinding { category: "Sim", action: "Cycle Camera", key: "C".to_owned() },
        KeyBinding { category: "Sim", action: "Reset Scenario", key: "R".to_owned() },
    ]
}

fn default_axes() -> Vec<AxisBinding> {
    vec![
        AxisBinding { name: "Throttle", assignment: "Axis 3 (Throttle)", invert: false, value: 0.00 },
        AxisBinding { name: "Pitch", assignment: "Axis 1 (Y / Pitch)", invert: false, value: 0.02 },
        AxisBinding { name: "Roll", assignment: "Axis 0 (X / Roll)", invert: false, value: -0.01 },
        AxisBinding { name: "Yaw", assignment: "Axis 2 (Z / Yaw)", invert: false, value: 0.00 },
        AxisBinding { name: "Translate X", assignment: "None", invert: false, value: 0.00 },
        AxisBinding { name: "Translate Y", assignment: "None", invert: false, value: 0.00 },
        AxisBinding { name: "Translate Z", assignment: "None", invert: false, value: 0.00 },
    ]
}

pub fn show(ui: &mut Ui, state: &mut SettingsState) -> SettingsAction {
    let rect = ui.max_rect();
    let painter = ui.painter_at(rect);

    if state.applied_flash_frames > 0 {
        state.applied_flash_frames -= 1;
    }

    if let Some(tex) = state.ensure_backdrop(ui.ctx()) {
        theme::paint_cover_texture(&painter, rect, tex, 0.5_f32, 0.5_f32, 1.08_f32, 0.28_f32);
    } else {
        theme::paint_fallback_space(&painter, rect);
    }
    painter.rect_filled(rect, 0.0_f32, Color32::from_rgba_unmultiplied(8, 11, 16, 188));

    let mut action = SettingsAction::None;

    // ── Slim top bar ──────────────────────────────────────────────────────────
    let top_bar_h = 40.0_f32;
    let top_bar = Rect::from_min_size(rect.min, Vec2::new(rect.width(), top_bar_h));
    painter.rect_filled(top_bar, 0.0_f32, Color32::from_rgba_unmultiplied(12, 16, 22, 240));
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
    let rail_w = 220.0_f32.min(content.width() * 0.28_f32).max(160.0_f32);
    let rail_rect = Rect::from_min_size(content.min, Vec2::new(rail_w, content.height()));
    let body_rect = Rect::from_min_max(
        Pos2::new(rail_rect.right() + gutter, content.top()),
        content.right_bottom(),
    );

    // Left tab rail
    let rp = ui.painter_at(rail_rect);
    draw_panel_chrome(&rp, rail_rect, "CATEGORIES");
    let rail_inner = Rect::from_min_max(
        Pos2::new(rail_rect.left() + 8.0_f32, rail_rect.top() + 34.0_f32),
        Pos2::new(rail_rect.right() - 8.0_f32, rail_rect.bottom() - 8.0_f32),
    );
    ui.scope_builder(UiBuilder::new().max_rect(rail_inner), |ui| {
        ui.spacing_mut().item_spacing.y = 4.0_f32;
        for tab in SettingsTab::ALL {
            let active = state.active_tab == tab;
            let (tr, resp) =
                ui.allocate_exact_size(Vec2::new(ui.available_width(), 44.0_f32), Sense::click());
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
                Pos2::new(tr.left() + 12.0_f32, tr.top() + 15.0_f32),
                Align2::LEFT_CENTER,
                tab.label(),
                FontId::proportional(12.0_f32),
                if active { TEXT_PRIMARY } else { Color32::from_rgb(206, 212, 220) },
            );
            tp.text(
                Pos2::new(tr.left() + 12.0_f32, tr.top() + 31.0_f32),
                Align2::LEFT_CENTER,
                tab.subtitle(),
                FontId::monospace(9.0_f32),
                TEXT_MUTED,
            );
            if resp.clicked() {
                state.active_tab = tab;
            }
        }
    });

    // Right scrollable settings panel
    let bp = ui.painter_at(body_rect);
    draw_panel_chrome(&bp, body_rect, &state.active_tab.label().to_uppercase());
    let body_inner = Rect::from_min_max(
        Pos2::new(body_rect.left() + 16.0_f32, body_rect.top() + 36.0_f32),
        Pos2::new(body_rect.right() - 16.0_f32, body_rect.bottom() - 12.0_f32),
    );
    ui.scope_builder(UiBuilder::new().max_rect(body_inner), |ui| {
        ScrollArea::vertical()
            .id_salt(("settings_body_scroll", state.active_tab as u8))
            .auto_shrink([false, false])
            .show(ui, |ui| match state.active_tab {
                SettingsTab::Graphics => draw_graphics_tab(ui, state),
                SettingsTab::Audio => draw_audio_tab(ui, state),
                SettingsTab::Physics => draw_physics_tab(ui, state),
                SettingsTab::Controls => draw_controls_tab(ui, state),
                SettingsTab::Controller => draw_controller_tab(ui, state),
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
        painter.text(
            Pos2::new(rect.right() - pad - 144.0_f32, rect.bottom() - 25.0_f32),
            Align2::RIGHT_CENTER,
            "Settings applied (session)",
            FontId::monospace(10.0_f32),
            Color32::from_rgb(132, 198, 238),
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
        "Apply",
        FontId::proportional(12.5_f32),
        TEXT_PRIMARY,
    );
    if apply_resp.clicked() {
        state.dirty = false;
        state.applied_flash_frames = 180;
        action = SettingsAction::Applied;
    }

    action
}

fn draw_panel_chrome(painter: &egui::Painter, rect: Rect, title: &str) {
    painter.rect_filled(rect, RADIUS, PANEL_BG);
    painter.rect_stroke(rect, RADIUS, Stroke::new(1.0_f32, HAIRLINE), StrokeKind::Inside);

    let hdr = Rect::from_min_size(rect.min, Vec2::new(rect.width(), 26.0_f32));
    painter.rect_filled(hdr, RADIUS, PANEL_BG_DARK);
    painter.line_segment([hdr.left_bottom(), hdr.right_bottom()], Stroke::new(1.0_f32, HAIRLINE));
    painter.text(
        Pos2::new(hdr.left() + 12.0_f32, hdr.center().y),
        Align2::LEFT_CENTER,
        title,
        FontId::monospace(10.5_f32),
        TEXT_PRIMARY,
    );
}

fn setting_section(ui: &mut Ui, title: &str) {
    ui.add_space(6.0_f32);
    ui.label(
        egui::RichText::new(title)
            .monospace()
            .size(10.0_f32)
            .color(TEXT_MUTED),
    );
    ui.add_space(6.0_f32);
}

fn setting_row(ui: &mut Ui, label: &str, desc: &str, control: impl FnOnce(&mut Ui)) {
    let row_frame = egui::Frame::NONE
        .fill(Color32::TRANSPARENT)
        .stroke(Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(255, 255, 255, 14)))
        .corner_radius(RADIUS)
        .inner_margin(egui::Margin::symmetric(12, 8));
    row_frame.show(ui, |ui| {
        ui.set_width(ui.available_width());
        ui.horizontal(|ui| {
            let label_w = (ui.available_width() * 0.46_f32).max(160.0_f32);
            ui.allocate_ui_with_layout(
                Vec2::new(label_w, 34.0_f32),
                egui::Layout::top_down(egui::Align::Min),
                |ui| {
                    ui.label(egui::RichText::new(label).size(12.0_f32).color(TEXT_PRIMARY));
                    ui.label(egui::RichText::new(desc).size(10.0_f32).color(TEXT_MUTED));
                },
            );
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), control);
        });
    });
    ui.add_space(4.0_f32);
}

fn draw_graphics_tab(ui: &mut Ui, state: &mut SettingsState) {
    setting_section(ui, "DISPLAY & QUALITY");

    setting_row(ui, "Quality Tier", "Preset mapped to contracts::QualityTier", |ui| {
        ComboBox::from_id_salt("set_gfx_tier")
            .selected_text(state.quality_tier.label())
            .width(150.0_f32)
            .show_ui(ui, |ui| {
                for opt in QualityTierOption::ALL {
                    if ui
                        .selectable_value(&mut state.quality_tier, opt, opt.label())
                        .changed()
                    {
                        state.dirty = true;
                    }
                }
            });
    });

    setting_row(ui, "Display Mode", "Viewport presentation mode", |ui| {
        ComboBox::from_id_salt("set_gfx_mode")
            .selected_text(state.display_mode.label())
            .width(150.0_f32)
            .show_ui(ui, |ui| {
                for opt in DisplayMode::ALL {
                    if ui
                        .selectable_value(&mut state.display_mode, opt, opt.label())
                        .changed()
                    {
                        state.dirty = true;
                    }
                }
            });
    });

    setting_row(ui, "Resolution", "Backbuffer target dimensions", |ui| {
        ComboBox::from_id_salt("set_gfx_res")
            .selected_text(state.resolution)
            .width(150.0_f32)
            .show_ui(ui, |ui| {
                for res in ["1280x720", "1600x900", "1920x1080", "2560x1440", "3840x2160"] {
                    if ui.selectable_value(&mut state.resolution, res, res).changed() {
                        state.dirty = true;
                    }
                }
            });
    });

    setting_row(ui, "VSync", "Synchronize swaps to monitor refresh", |ui| {
        let vsync = state.vsync;
        if ui.checkbox(&mut state.vsync, if vsync { "Enabled" } else { "Off" }).changed() {
            state.dirty = true;
        }
    });

    setting_row(ui, "Target FPS Cap", "Frame pacing ceiling (0 = uncapped)", |ui| {
        let cap_label = if state.target_fps_cap == 0 {
            "Uncapped".to_owned()
        } else {
            format!("{} fps", state.target_fps_cap)
        };
        ComboBox::from_id_salt("set_gfx_fps")
            .selected_text(cap_label)
            .width(150.0_f32)
            .show_ui(ui, |ui| {
                for cap in [30_u32, 60, 120, 144, 0] {
                    let lbl = if cap == 0 {
                        "Uncapped".to_owned()
                    } else {
                        format!("{cap} fps")
                    };
                    if ui
                        .selectable_value(&mut state.target_fps_cap, cap, lbl)
                        .changed()
                    {
                        state.dirty = true;
                    }
                }
            });
    });

    setting_section(ui, "LUNAR RENDERER");

    setting_row(ui, "Terrain Clipmap Detail", "DEM tessellation bias across orbital altitudes", |ui| {
        ui.spacing_mut().slider_width = 160.0_f32;
        if ui
            .add(
                Slider::new(&mut state.clipmap_detail, 0.25_f32..=1.0_f32)
                    .custom_formatter(|v, _| format!("{:.0}%", v * 100.0)),
            )
            .changed()
        {
            state.dirty = true;
        }
    });

    setting_row(ui, "Shadow Resolution", "Directional sun shadow map size (regolith craters)", |ui| {
        ComboBox::from_id_salt("set_gfx_shadow")
            .selected_text(format!("{} px", state.shadow_resolution))
            .width(150.0_f32)
            .show_ui(ui, |ui| {
                for sz in [1024_u32, 2048, 4096] {
                    if ui
                        .selectable_value(&mut state.shadow_resolution, sz, format!("{sz} px"))
                        .changed()
                    {
                        state.dirty = true;
                    }
                }
            });
    });

    setting_row(ui, "Telemetry / FPS Overlay", "Show frame time & solver diagnostics in-game", |ui| {
        let show_perf_overlay = state.show_perf_overlay;
        if ui
            .checkbox(
                &mut state.show_perf_overlay,
                if show_perf_overlay { "Visible" } else { "Hidden" },
            )
            .changed()
        {
            state.dirty = true;
        }
    });
}

fn draw_audio_tab(ui: &mut Ui, state: &mut SettingsState) {
    setting_section(ui, "LEVELS");

    setting_row(ui, "Master Mute", "Silence all simulation audio buses", |ui| {
        let muted = state.muted;
        if ui
            .checkbox(&mut state.muted, if muted { "Muted" } else { "Active" })
            .changed()
        {
            state.dirty = true;
        }
    });

    ui.add_enabled_ui(!state.muted, |ui| {
        setting_row(ui, "Master Volume", "Global output gain", |ui| {
            ui.spacing_mut().slider_width = 180.0_f32;
            if ui
                .add(
                    Slider::new(&mut state.master_volume, 0.0_f32..=1.0_f32)
                        .custom_formatter(|v, _| format!("{:.0}%", v * 100.0)),
                )
                .changed()
            {
                state.dirty = true;
            }
        });

        setting_row(ui, "Main Engine / RCS Thrusters", "Propulsion rumble & solenoid valve transients", |ui| {
            ui.spacing_mut().slider_width = 180.0_f32;
            if ui
                .add(
                    Slider::new(&mut state.engine_rcs_volume, 0.0_f32..=1.0_f32)
                        .custom_formatter(|v, _| format!("{:.0}%", v * 100.0)),
                )
                .changed()
            {
                state.dirty = true;
            }
        });

        setting_row(ui, "Avionics & GNC Callouts", "Master caution tones, radar lock & altitude callouts", |ui| {
            ui.spacing_mut().slider_width = 180.0_f32;
            if ui
                .add(
                    Slider::new(&mut state.avionics_volume, 0.0_f32..=1.0_f32)
                        .custom_formatter(|v, _| format!("{:.0}%", v * 100.0)),
                )
                .changed()
            {
                state.dirty = true;
            }
        });
    });

    setting_section(ui, "ACOUSTIC PROPAGATION");

    setting_row(
        ui,
        "Acoustic Model",
        "External sound attenuation in lunar vacuum",
        |ui| {
            ComboBox::from_id_salt("set_audio_model")
                .selected_text(state.acoustic_model.label())
                .width(290.0_f32)
                .show_ui(ui, |ui| {
                    for m in [AcousticModel::VacuumAuthentic, AcousticModel::CinematicExternal] {
                        if ui
                            .selectable_value(&mut state.acoustic_model, m, m.label())
                            .changed()
                        {
                            state.dirty = true;
                        }
                    }
                });
        },
    );
}

fn draw_physics_tab(ui: &mut Ui, state: &mut SettingsState) {
    setting_section(ui, "SOLVER & REALISM");

    setting_row(ui, "Realism Preset", "Quick switch between flight-certified and assisted physics", |ui| {
        ComboBox::from_id_salt("set_phys_preset")
            .selected_text(state.realism_preset.label())
            .width(180.0_f32)
            .show_ui(ui, |ui| {
                for p in [RealismPreset::Realistic, RealismPreset::Assisted] {
                    if ui
                        .selectable_value(&mut state.realism_preset, p, p.label())
                        .changed()
                    {
                        if p == RealismPreset::Realistic {
                            state.propellant_depletion = true;
                            state.collision_mode = CollisionMode::RealisticImpact;
                        }
                        state.dirty = true;
                    }
                }
            });
    });

    setting_row(ui, "Integrator Sub-Step Rate", "6-DOF RK4 fixed physics rate per second", |ui| {
        ComboBox::from_id_salt("set_phys_hz")
            .selected_text(format!("{} Hz", state.integrator_hz))
            .width(180.0_f32)
            .show_ui(ui, |ui| {
                for hz in [100_u32, 200, 400] {
                    if ui
                        .selectable_value(&mut state.integrator_hz, hz, format!("{hz} Hz"))
                        .changed()
                    {
                        state.dirty = true;
                    }
                }
            });
    });

    setting_row(ui, "Gravity Model", "Orbital perturbation fidelity around the Moon", |ui| {
        ComboBox::from_id_salt("set_phys_grav")
            .selected_text(state.gravity_model.label())
            .width(180.0_f32)
            .show_ui(ui, |ui| {
                for g in [GravityModel::PointMass, GravityModel::J2Harmonics] {
                    if ui
                        .selectable_value(&mut state.gravity_model, g, g.label())
                        .changed()
                    {
                        state.dirty = true;
                    }
                }
            });
    });

    let locked_prop = state.realism_preset == RealismPreset::Realistic;
    setting_row(
        ui,
        "Propellant Depletion & CG Shift",
        if locked_prop {
            "Locked ON under Realistic preset"
        } else {
            "Burn tanks and shift vehicle mass/inertia dynamically"
        },
        |ui| {
            ui.add_enabled_ui(!locked_prop, |ui| {
                let propellant_depletion = state.propellant_depletion;
                if ui
                    .checkbox(
                        &mut state.propellant_depletion,
                        if propellant_depletion { "Enabled" } else { "Infinite" },
                    )
                    .changed()
                {
                    state.dirty = true;
                }
            });
        },
    );

    setting_row(ui, "Terrain Collision Mode", "Surface contact & leg-impact failure handling", |ui| {
        ComboBox::from_id_salt("set_phys_col")
            .selected_text(state.collision_mode.label())
            .width(240.0_f32)
            .show_ui(ui, |ui| {
                for c in [CollisionMode::RealisticImpact, CollisionMode::SafeBounce] {
                    if ui
                        .selectable_value(&mut state.collision_mode, c, c.label())
                        .changed()
                    {
                        state.dirty = true;
                    }
                }
            });
    });

    setting_row(ui, "Max Time-Warp", "Highest allowed simulation acceleration multiplier", |ui| {
        ComboBox::from_id_salt("set_phys_warp")
            .selected_text(format!("{}×", state.max_time_warp))
            .width(180.0_f32)
            .show_ui(ui, |ui| {
                for w in [1_u32, 5, 10, 25, 50] {
                    if ui
                        .selectable_value(&mut state.max_time_warp, w, format!("{w}×"))
                        .changed()
                    {
                        state.dirty = true;
                    }
                }
            });
    });
}

fn draw_controls_tab(ui: &mut Ui, state: &mut SettingsState) {
    // Detect duplicate keys (excluding "Unbound").
    let mut key_counts = std::collections::HashMap::<&str, usize>::new();
    for b in &state.bindings {
        if b.key != "Unbound" {
            *key_counts.entry(b.key.as_str()).or_insert(0) += 1;
        }
    }
    let conflicts: Vec<bool> = state
        .bindings
        .iter()
        .map(|b| b.key != "Unbound" && key_counts.get(b.key.as_str()).copied().unwrap_or(0) > 1)
        .collect();

    let total_conflicts = conflicts.iter().filter(|&&c| c).count();
    if total_conflicts > 0 {
        let warn_frame = egui::Frame::NONE
            .fill(Color32::from_rgba_unmultiplied(120, 74, 24, 52))
            .stroke(Stroke::new(1.0_f32, Color32::from_rgb(201, 138, 58)))
            .corner_radius(RADIUS)
            .inner_margin(egui::Margin::symmetric(10, 6));
        warn_frame.show(ui, |ui| {
            ui.label(
                egui::RichText::new(format!(
                    "[!] {total_conflicts} binding entries share a key — resolve conflicts before flight"
                ))
                .monospace()
                .size(10.0_f32)
                .color(Color32::from_rgb(232, 198, 122)),
            );
        });
        ui.add_space(6.0_f32);
    }

    let mut current_cat = "";
    for (idx, binding) in state.bindings.iter_mut().enumerate() {
        if binding.category != current_cat {
            current_cat = binding.category;
            setting_section(ui, &current_cat.to_uppercase());
        }
        let is_conflict = conflicts[idx];
        let row_stroke = if is_conflict {
            Stroke::new(1.0_f32, Color32::from_rgb(201, 138, 58))
        } else {
            Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(255, 255, 255, 14))
        };
        let row_fill = if is_conflict {
            Color32::from_rgba_unmultiplied(120, 74, 24, 34)
        } else {
            Color32::TRANSPARENT
        };
        egui::Frame::NONE
            .fill(row_fill)
            .stroke(row_stroke)
            .corner_radius(RADIUS)
            .inner_margin(egui::Margin::symmetric(12, 6))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.horizontal(|ui| {
                    let act_w = (ui.available_width() * 0.52_f32).max(160.0_f32);
                    ui.allocate_ui_with_layout(
                        Vec2::new(act_w, 22.0_f32),
                        egui::Layout::left_to_right(egui::Align::Center),
                        |ui| {
                            ui.label(
                                egui::RichText::new(binding.action)
                                    .size(11.5_f32)
                                    .color(TEXT_PRIMARY),
                            );
                        },
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ComboBox::from_id_salt(("set_key_bind", idx))
                            .selected_text(&binding.key)
                            .width(120.0_f32)
                            .show_ui(ui, |ui| {
                                for k in KEY_CHOICES {
                                    if ui
                                        .selectable_value(&mut binding.key, (*k).to_owned(), *k)
                                        .changed()
                                    {
                                        state.dirty = true;
                                    }
                                }
                            });
                        if is_conflict {
                            ui.add_space(6.0_f32);
                            ui.label(
                                egui::RichText::new("[!] Conflict")
                                    .monospace()
                                    .size(9.5_f32)
                                    .color(Color32::from_rgb(232, 198, 122)),
                            );
                        }
                    });
                });
            });
        ui.add_space(3.0_f32);
    }
}

fn draw_controller_tab(ui: &mut Ui, state: &mut SettingsState) {
    setting_section(ui, "DEVICE (GILRS-READY)");

    setting_row(
        ui,
        "Active Device",
        "Mock enumeration placeholder until gilrs backend is wired",
        |ui| {
            ComboBox::from_id_salt("set_hotas_dev")
                .selected_text(state.selected_device)
                .width(250.0_f32)
                .show_ui(ui, |ui| {
                    for dev in MOCK_DEVICES {
                        if ui
                            .selectable_value(&mut state.selected_device, dev, *dev)
                            .changed()
                        {
                            state.dirty = true;
                        }
                    }
                });
        },
    );

    setting_section(ui, "CURVES & RESPONSE");

    setting_row(ui, "Center Deadzone", "Suppress small stick drift near neutral", |ui| {
        ui.spacing_mut().slider_width = 180.0_f32;
        if ui
            .add(
                Slider::new(&mut state.deadzone, 0.0_f32..=0.25_f32)
                    .custom_formatter(|v, _| format!("{:.0}%", v * 100.0)),
            )
            .changed()
        {
            state.dirty = true;
        }
    });

    setting_row(ui, "Exponential Curve", "Soften authority near center for terminal hover", |ui| {
        ui.spacing_mut().slider_width = 180.0_f32;
        if ui
            .add(
                Slider::new(&mut state.expo, 0.0_f32..=0.80_f32)
                    .custom_formatter(|v, _| format!("{:.2}", v)),
            )
            .changed()
        {
            state.dirty = true;
        }
    });

    setting_section(ui, "AXIS ASSIGNMENTS & LIVE READOUT");

    for (idx, axis) in state.axes.iter_mut().enumerate() {
        egui::Frame::NONE
            .fill(Color32::TRANSPARENT)
            .stroke(Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(255, 255, 255, 14)))
            .corner_radius(RADIUS)
            .inner_margin(egui::Margin::symmetric(12, 7))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.horizontal(|ui| {
                    ui.allocate_ui_with_layout(
                        Vec2::new(110.0_f32, 22.0_f32),
                        egui::Layout::left_to_right(egui::Align::Center),
                        |ui| {
                            ui.label(
                                egui::RichText::new(axis.name)
                                    .size(11.5_f32)
                                    .color(TEXT_PRIMARY),
                            );
                        },
                    );
                    ComboBox::from_id_salt(("set_axis_assign", idx))
                        .selected_text(axis.assignment)
                        .width(156.0_f32)
                        .show_ui(ui, |ui| {
                            for opt in AXIS_CHOICES {
                                if ui
                                    .selectable_value(&mut axis.assignment, opt, *opt)
                                    .changed()
                                {
                                    state.dirty = true;
                                }
                            }
                        });
                    if ui.checkbox(&mut axis.invert, "Invert").changed() {
                        state.dirty = true;
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let shown = if axis.invert { -axis.value } else { axis.value };
                        ui.label(
                            egui::RichText::new(format!("{shown:+.2}"))
                                .monospace()
                                .size(10.0_f32)
                                .color(TEXT_MUTED),
                        );
                        let (bar_rect, _) = ui.allocate_exact_size(Vec2::new(110.0_f32, 10.0_f32), Sense::hover());
                        let bp = ui.painter_at(bar_rect);
                        bp.rect_filled(bar_rect, 1.0_f32, PANEL_BG_DARK);
                        bp.rect_stroke(bar_rect, 1.0_f32, Stroke::new(1.0_f32, HAIRLINE), StrokeKind::Inside);
                        let mid_x = bar_rect.center().x;
                        bp.line_segment(
                            [Pos2::new(mid_x, bar_rect.top()), Pos2::new(mid_x, bar_rect.bottom())],
                            Stroke::new(1.0_f32, HAIRLINE_STRONG),
                        );
                        let x = (mid_x + shown.clamp(-1.0, 1.0) * (bar_rect.width() * 0.5_f32 - 2.0_f32))
                            .clamp(bar_rect.left() + 2.0_f32, bar_rect.right() - 2.0_f32);
                        let fill_r = Rect::from_min_max(
                            Pos2::new(x.min(mid_x), bar_rect.top() + 2.0_f32),
                            Pos2::new(x.max(mid_x), bar_rect.bottom() - 2.0_f32),
                        );
                        bp.rect_filled(fill_r, 0.0_f32, ACCENT);
                    });
                });
            });
        ui.add_space(3.0_f32);
    }
}
