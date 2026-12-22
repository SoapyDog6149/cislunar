//! X-Plane 12-inspired `MissionConfig` (scenario selection) screen:
//! slim top bar, two-column desktop layout (`~60%` VEHICLE grid left,
//! `~40%` scrollable LANDING SITE / START SITUATION / ILLUMINATION / EPOCH cards right),
//! and a single flat `#1E7BB8` `Launch Mission` button at bottom-right.

use std::path::PathBuf;
use std::sync::mpsc::{Receiver, TryRecvError};

use egui::{
    Align2, Color32, ColorImage, ComboBox, DragValue, FontId, Pos2, Rect, ScrollArea, Sense,
    Slider, Stroke, StrokeKind, TextEdit, TextureHandle, TextureOptions, Ui, UiBuilder, Vec2,
};

use crate::contracts::{ScenarioManifest, VehicleManifest};
use crate::mock::{
    EpochPreset, LandingSiteEntry, OrbitalElements, StartPhase, VehicleCatalogEntry,
    VehicleSilhouette, catalog_sites, catalog_vehicles, epoch_presets,
};
use crate::theme::{
    self, ACCENT, ACCENT_HOVER, ACCENT_SOFT, CARD_BG, CARD_BG_HOVER, HAIRLINE, HAIRLINE_STRONG,
    PANEL_BG, PANEL_BG_DARK, RADIUS, TEXT_MUTED, TEXT_PRIMARY,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConfigAction {
    None,
    BackToMenu,
    LaunchMission,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SiteSort {
    Name,
    Id,
    Latitude,
}

impl SiteSort {
    fn label(self) -> &'static str {
        match self {
            SiteSort::Name => "Sort: Name",
            SiteSort::Id => "Sort: ID",
            SiteSort::Latitude => "Sort: Latitude",
        }
    }
}

pub struct MissionConfigState {
    pub vehicles: Vec<VehicleCatalogEntry>,
    pub sites: Vec<LandingSiteEntry>,
    pub presets: Vec<EpochPreset>,
    pub selected_vehicle_idx: usize,
    /// `None` means no landing site is preloaded into the guidance computer.
    pub selected_site_idx: Option<usize>,
    /// Manual or site-linked selenographic latitude (`-90..=90°`).
    pub manual_lat_deg: f64,
    /// Manual or site-linked selenographic longitude (`-180..=180°`).
    pub manual_lon_deg: f64,

    pub start_phase: StartPhase,
    pub orbital: OrbitalElements,
    pub orbital_advanced_open: bool,

    /// Solar elevation angle in degrees (`-90.0..=90.0`, slider `0.0..=90.0`).
    pub solar_elevation_deg: f32,
    pub illum_manual_override: bool,

    // Editable UTC epoch
    pub epoch_year: i32,
    pub epoch_month: u32,
    pub epoch_day: u32,
    pub epoch_hour: u32,
    pub epoch_minute: u32,

    // Filters
    pub filter_class: String,
    pub filter_propulsion: String,
    pub filter_program: String,
    pub vehicle_search: String,
    pub site_search: String,
    pub site_sort: SiteSort,

    // Lazy texture caches
    backdrop_loaded: bool,
    backdrop_tex: Option<TextureHandle>,
    lunar_map_spawned: bool,
    lunar_map_rx: Option<Receiver<Option<ColorImage>>>,
    lunar_map_tex: Option<TextureHandle>,
    vehicle_thumbs: Vec<Option<Option<TextureHandle>>>,
}

impl Default for MissionConfigState {
    fn default() -> Self {
        Self::new()
    }
}

impl MissionConfigState {
    pub fn new() -> Self {
        let vehicles = catalog_vehicles();
        let sites = catalog_sites();
        let presets = epoch_presets();
        let thumb_count = vehicles.len();
        let (lat, lon) = sites
            .first()
            .map(|s| (s.latitude_deg, s.longitude_deg))
            .unwrap_or((0.0, 0.0));
        let mut state = Self {
            vehicles,
            sites,
            presets,
            selected_vehicle_idx: 0,
            selected_site_idx: Some(0), // Reiner Gamma
            manual_lat_deg: lat,
            manual_lon_deg: lon,
            start_phase: StartPhase::Pdi15km,
            orbital: OrbitalElements::default(),
            orbital_advanced_open: false,
            solar_elevation_deg: 8.4_f32,
            illum_manual_override: false,
            epoch_year: 2026,
            epoch_month: 3,
            epoch_day: 14,
            epoch_hour: 4,
            epoch_minute: 12,
            filter_class: "All Classes".to_owned(),
            filter_propulsion: "All Propulsion".to_owned(),
            filter_program: "All Programs".to_owned(),
            vehicle_search: String::new(),
            site_search: String::new(),
            site_sort: SiteSort::Id,
            backdrop_loaded: false,
            backdrop_tex: None,
            lunar_map_spawned: false,
            lunar_map_rx: None,
            lunar_map_tex: None,
            vehicle_thumbs: vec![None; thumb_count],
        };
        state.recompute_solar_elevation();
        state
    }

    pub fn selected_vehicle(&self) -> VehicleManifest {
        let idx = self
            .selected_vehicle_idx
            .min(self.vehicles.len().saturating_sub(1));
        self.vehicles[idx].manifest.clone()
    }

    pub fn selected_site(&self) -> &LandingSiteEntry {
        let idx = self
            .selected_site_idx
            .unwrap_or(0)
            .min(self.sites.len().saturating_sub(1));
        &self.sites[idx]
    }

    pub fn apply_preset(&mut self, preset: EpochPreset) {
        self.epoch_year = preset.year;
        self.epoch_month = preset.month;
        self.epoch_day = preset.day;
        self.epoch_hour = preset.hour;
        self.epoch_minute = preset.minute;
        self.illum_manual_override = false;
        self.recompute_solar_elevation();
    }

    /// Lightweight synodic-period approximation of solar elevation at the active coordinates.
    pub fn recompute_solar_elevation(&mut self) {
        if self.illum_manual_override {
            return;
        }
        let jd = utc_to_julian_date(
            self.epoch_year,
            self.epoch_month,
            self.epoch_day,
            self.epoch_hour,
            self.epoch_minute,
        );
        // Reference New Moon: 2000-01-06 18:14 UTC (JD 2451550.25972)
        const SYNODIC_DAYS: f64 = 29.530_588_853;
        const REF_NEW_MOON_JD: f64 = 2_451_550.259_72;
        let phase = ((jd - REF_NEW_MOON_JD) / SYNODIC_DAYS).rem_euclid(1.0);
        // Subsolar selenographic longitude: New Moon -> 180°, Full Moon -> 0°.
        let subsolar_lon_deg = (180.0 - phase * 360.0).rem_euclid(360.0);
        let subsolar_lon = if subsolar_lon_deg > 180.0 {
            subsolar_lon_deg - 360.0
        } else {
            subsolar_lon_deg
        };
        let lat_r = self.manual_lat_deg.to_radians();
        let dlon_r = (self.manual_lon_deg - subsolar_lon).to_radians();
        let sin_elev = (lat_r.cos() * dlon_r.cos()).clamp(-1.0, 1.0);
        self.solar_elevation_deg = sin_elev.asin().to_degrees() as f32;
    }

    pub fn lighting_summary(&self) -> String {
        let e = self.solar_elevation_deg;
        if e < 0.0_f32 {
            format!("Lunar Night · {e:.1}°")
        } else {
            let band = if e < 10.0_f32 {
                "Low Sun"
            } else if e < 24.0_f32 {
                "Mid Sun"
            } else {
                "High Sun"
            };
            let desc = if e < 12.0_f32 {
                "Grazing"
            } else if e < 28.0_f32 {
                "Slanted"
            } else {
                "Direct"
            };
            format!("{band} · {e:.1}° {desc}")
        }
    }

    pub fn epoch_utc_string(&self) -> String {
        format!(
            "{:04}-{:02}-{:02} {:02}:{:02} UTC",
            self.epoch_year, self.epoch_month, self.epoch_day, self.epoch_hour, self.epoch_minute
        )
    }

    pub fn lunar_solar_time_string(&self) -> String {
        let jd = utc_to_julian_date(
            self.epoch_year,
            self.epoch_month,
            self.epoch_day,
            self.epoch_hour,
            self.epoch_minute,
        );
        const SYNODIC_DAYS: f64 = 29.530_588_853;
        const REF_NEW_MOON_JD: f64 = 2_451_550.259_72;
        let phase = ((jd - REF_NEW_MOON_JD) / SYNODIC_DAYS).rem_euclid(1.0);
        let subsolar_lon = 180.0 - phase * 360.0;
        let lst_hours = (12.0 + (self.manual_lon_deg - subsolar_lon) / 15.0).rem_euclid(24.0);
        let h = lst_hours.floor() as u32;
        let m = ((lst_hours - h as f64) * 60.0).round() as u32 % 60;
        let phase_pct = (0.5 * (1.0 - (phase * std::f64::consts::TAU).cos()) * 100.0).round();
        format!("LST {h:02}:{m:02}  ·  {phase_pct:.0}% Illum")
    }

    pub fn build_scenario_manifest(&self) -> ScenarioManifest {
        let (id_prefix, site_name, target_site) = match self.selected_site_idx {
            Some(idx) if idx < self.sites.len() => {
                let s = &self.sites[idx];
                (
                    s.id.to_lowercase(),
                    s.name.to_owned(),
                    format!("{} ({})", s.name, s.region),
                )
            }
            _ => (
                "free-flight".to_owned(),
                "No Target".to_owned(),
                format!(
                    "{:.2}°{} {:.2}°{}",
                    self.manual_lat_deg.abs(),
                    if self.manual_lat_deg >= 0.0 { "N" } else { "S" },
                    self.manual_lon_deg.abs(),
                    if self.manual_lon_deg >= 0.0 { "E" } else { "W" },
                ),
            ),
        };
        let phase_id = match self.start_phase {
            StartPhase::SpawnInOrbit => "orbit",
            StartPhase::Poi120km => "poi",
            StartPhase::Pdi15km => "pdi",
            StartPhase::HighGate => "hg",
            StartPhase::LowGate => "lg",
            StartPhase::TerminalHover => "hover",
        };
        let start_alt_km = match self.start_phase {
            StartPhase::SpawnInOrbit => self.orbital.perilune_alt_km,
            other => other.altitude_km(),
        };
        ScenarioManifest {
            id: format!("{id_prefix}-{phase_id}"),
            display_name: format!("{site_name} · {}", self.start_phase.short_label()),
            target_site,
            latitude_deg: self.manual_lat_deg,
            longitude_deg: self.manual_lon_deg,
            epoch_utc: self.epoch_utc_string(),
            starting_altitude_km: start_alt_km,
            lighting_summary: self.lighting_summary(),
        }
    }

    fn ensure_backdrop(&mut self, ctx: &egui::Context) -> Option<&TextureHandle> {
        if !self.backdrop_loaded {
            self.backdrop_loaded = true;
            self.backdrop_tex = theme::load_local_texture(
                ctx,
                "assets/splash/AS11-44-6665.jpg",
                "mission_config_bg_tex",
            );
        }
        self.backdrop_tex.as_ref()
    }

    /// Decode and downscale the 21.7 MB LRO WAC global mosaic on a background
    /// thread so frame 1 renders instantaneously with the stylized lunar fallback.
    fn ensure_lunar_map(&mut self, ctx: &egui::Context) -> Option<TextureHandle> {
        if !self.lunar_map_spawned {
            self.lunar_map_spawned = true;
            let rel = "assets/lunar/global/wac_global_16ppd_0_360.png";
            let candidates = [
                PathBuf::from(rel),
                PathBuf::from("..").join(rel),
                PathBuf::from("../..").join(rel),
            ];
            if let Some(path) = candidates.into_iter().find(|p| p.is_file()) {
                let (tx, rx) = std::sync::mpsc::channel();
                self.lunar_map_rx = Some(rx);
                std::thread::spawn(move || {
                    let result = (|| -> Option<ColorImage> {
                        let bytes = std::fs::read(path).ok()?;
                        let decoded = image::load_from_memory(&bytes).ok()?;
                        let rgba = decoded.to_rgba8();
                        let max_w = 1024_u32;
                        let max_h = 512_u32;
                        let resized = if rgba.width() > max_w || rgba.height() > max_h {
                            image::imageops::resize(
                                &rgba,
                                max_w,
                                max_h,
                                image::imageops::FilterType::Triangle,
                            )
                        } else {
                            rgba
                        };
                        let size = [resized.width() as usize, resized.height() as usize];
                        Some(ColorImage::from_rgba_unmultiplied(size, resized.as_raw()))
                    })();
                    let _ = tx.send(result);
                });
            }
        }

        if let Some(rx) = self.lunar_map_rx.as_ref() {
            match rx.try_recv() {
                Ok(Some(color_image)) => {
                    self.lunar_map_tex = Some(ctx.load_texture(
                        "lunar_global_map_tex",
                        color_image,
                        TextureOptions::LINEAR,
                    ));
                    self.lunar_map_rx = None;
                    ctx.request_repaint();
                }
                Ok(None) | Err(TryRecvError::Disconnected) => {
                    self.lunar_map_rx = None;
                }
                Err(TryRecvError::Empty) => {}
            }
        }

        self.lunar_map_tex.clone()
    }

    fn ensure_vehicle_thumb(&mut self, ctx: &egui::Context, idx: usize) -> Option<TextureHandle> {
        if idx >= self.vehicles.len() {
            return None;
        }
        if self.vehicle_thumbs[idx].is_none() {
            let entry = &self.vehicles[idx];
            let tex = theme::load_local_texture(
                ctx,
                entry.thumbnail_path,
                &format!("vehicle_thumb_{}", entry.manifest.id),
            );
            self.vehicle_thumbs[idx] = Some(tex);
        }
        self.vehicle_thumbs[idx].as_ref().and_then(|o| o.clone())
    }
}

/// Convert civil UTC date/time to Julian Date (valid for Gregorian dates).
fn utc_to_julian_date(year: i32, month: u32, day: u32, hour: u32, minute: u32) -> f64 {
    let mut y = year;
    let mut m = month as i32;
    if m <= 2 {
        y -= 1;
        m += 12;
    }
    let a = y / 100;
    let b = 2 - a + a / 4;
    let day_frac = (hour as f64 + minute as f64 / 60.0) / 24.0;
    (365.25 * (y + 4716) as f64).floor()
        + (30.6001 * (m + 1) as f64).floor()
        + day as f64
        + day_frac
        + b as f64
        - 1524.5
}

fn format_thousands(val: u64) -> String {
    let s = val.to_string();
    let mut out = String::with_capacity(s.len() + s.len() / 3);
    for (i, ch) in s.chars().rev().enumerate() {
        if i > 0 && i % 3 == 0 {
            out.push(',');
        }
        out.push(ch);
    }
    out.chars().rev().collect()
}

pub fn show(ui: &mut Ui, state: &mut MissionConfigState) -> ConfigAction {
    let rect = ui.max_rect();
    let painter = ui.painter_at(rect);

    // Subtle darkened lunar orbital backdrop.
    if let Some(tex) = state.ensure_backdrop(ui.ctx()) {
        theme::paint_cover_texture(&painter, rect, tex, 0.5_f32, 0.5_f32, 1.08_f32, 0.34_f32);
    } else {
        theme::paint_fallback_space(&painter, rect);
    }
    painter.rect_filled(rect, 0.0_f32, Color32::from_rgba_unmultiplied(8, 11, 16, 178));

    let mut action = ConfigAction::None;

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
    let back_resp = ui.interact(back_rect, ui.id().with("cfg_back"), Sense::click());
    painter.text(
        Pos2::new(back_rect.left() + 4.0_f32, back_rect.center().y),
        Align2::LEFT_CENTER,
        "< Main Menu",
        FontId::proportional(12.5_f32),
        if back_resp.hovered() { TEXT_PRIMARY } else { TEXT_MUTED },
    );
    if back_resp.clicked() {
        action = ConfigAction::BackToMenu;
    }

    painter.text(
        top_bar.center(),
        Align2::CENTER_CENTER,
        "Mission Configuration",
        FontId::proportional(14.0_f32),
        TEXT_PRIMARY,
    );

    // ── Two-column content area (~60% left, ~40% right, 12 px gutter) ─────────
    let pad = 14.0_f32;
    let gutter = 12.0_f32;
    let bot_btn_space = 50.0_f32;
    let content = Rect::from_min_max(
        Pos2::new(rect.left() + pad, top_bar.bottom() + pad),
        Pos2::new(rect.right() - pad, rect.bottom() - bot_btn_space),
    );
    let left_w = ((content.width() - gutter) * 0.60_f32).floor().max(120.0_f32);
    let left_rect = Rect::from_min_size(content.min, Vec2::new(left_w, content.height().max(120.0_f32)));
    let right_rect = Rect::from_min_max(
        Pos2::new(left_rect.right() + gutter, content.top()),
        content.right_bottom(),
    );

    // Left column: VEHICLE
    draw_vehicle_panel(ui, left_rect, state);

    // Right column: scrollable stack of LANDING SITE, START SITUATION, ILLUMINATION, EPOCH / UTC
    let lunar_map_tex = state.ensure_lunar_map(ui.ctx());
    ui.scope_builder(UiBuilder::new().max_rect(right_rect), |ui| {
        ScrollArea::vertical()
            .id_salt("cfg_right_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                ui.spacing_mut().item_spacing.y = 10.0_f32;
                draw_site_card(ui, state, lunar_map_tex.as_ref());
                draw_situation_card(ui, state);
                draw_illumination_card(ui, state);
                draw_epoch_card(ui, state);
            });
    });

    // ── Clean bottom-right Launch Mission button (no repeating summary bar) ───
    let launch_rect = Rect::from_min_size(
        Pos2::new(rect.right() - pad - 156.0_f32, rect.bottom() - 42.0_f32),
        Vec2::new(156.0_f32, 32.0_f32),
    );
    let launch_resp = ui.interact(launch_rect, ui.id().with("cfg_launch"), Sense::click());
    painter.rect_filled(
        launch_rect,
        RADIUS,
        if launch_resp.hovered() { ACCENT_HOVER } else { ACCENT },
    );
    painter.text(
        launch_rect.center(),
        Align2::CENTER_CENTER,
        "Launch Mission",
        FontId::proportional(13.0_f32),
        TEXT_PRIMARY,
    );
    if launch_resp.clicked() {
        action = ConfigAction::LaunchMission;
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

fn draw_card_frame(ui: &mut Ui, title: &str, body: impl FnOnce(&mut Ui)) {
    let inner_frame = egui::Frame::NONE
        .fill(PANEL_BG)
        .stroke(Stroke::new(1.0_f32, HAIRLINE))
        .corner_radius(RADIUS);
    inner_frame.show(ui, |ui| {
        ui.set_width(ui.available_width());
        let (hdr, _) =
            ui.allocate_exact_size(Vec2::new(ui.available_width(), 24.0_f32), Sense::hover());
        let hp = ui.painter_at(hdr);
        hp.rect_filled(hdr, RADIUS, PANEL_BG_DARK);
        hp.line_segment([hdr.left_bottom(), hdr.right_bottom()], Stroke::new(1.0_f32, HAIRLINE));
        hp.text(
            Pos2::new(hdr.left() + 10.0_f32, hdr.center().y),
            Align2::LEFT_CENTER,
            title,
            FontId::monospace(10.0_f32),
            TEXT_PRIMARY,
        );
        egui::Frame::NONE
            .inner_margin(egui::Margin::symmetric(10, 8))
            .show(ui, body);
    });
}

fn draw_vehicle_panel(ui: &mut Ui, rect: Rect, state: &mut MissionConfigState) {
    let painter = ui.painter_at(rect);
    draw_panel_chrome(&painter, rect, "VEHICLE");

    let inner = Rect::from_min_max(
        Pos2::new(rect.left() + 12.0_f32, rect.top() + 36.0_f32),
        Pos2::new(rect.right() - 12.0_f32, rect.bottom() - 12.0_f32),
    );

    let ctx = ui.ctx().clone();
    ui.scope_builder(UiBuilder::new().max_rect(inner), |ui| {
        // Filter bar: All Classes, Propulsion (chemical notation), Program, Search
        ui.horizontal(|ui| {
            ComboBox::from_id_salt("cfg_filter_class")
                .selected_text(&state.filter_class)
                .width(120.0_f32)
                .show_ui(ui, |ui| {
                    for opt in [
                        "All Classes",
                        "Commercial Lander",
                        "Crewed Lander",
                        "Cargo Lander",
                        "Micro Lander",
                        "Precision Lander",
                    ] {
                        ui.selectable_value(&mut state.filter_class, opt.to_owned(), opt);
                    }
                });

            ComboBox::from_id_salt("cfg_filter_prop")
                .selected_text(&state.filter_propulsion)
                .width(110.0_f32)
                .show_ui(ui, |ui| {
                    for opt in ["All Propulsion", "CH4/LOX", "NTO/MMH", "LH2/LOX"] {
                        ui.selectable_value(&mut state.filter_propulsion, opt.to_owned(), opt);
                    }
                });

            ComboBox::from_id_salt("cfg_filter_prog")
                .selected_text(&state.filter_program)
                .width(100.0_f32)
                .show_ui(ui, |ui| {
                    for opt in ["All Programs", "CLPS", "Apollo", "Commercial", "JAXA"] {
                        ui.selectable_value(&mut state.filter_program, opt.to_owned(), opt);
                    }
                });

            let rem = (ui.available_width() - 4.0_f32).max(90.0_f32);
            ui.add(
                TextEdit::singleline(&mut state.vehicle_search)
                    .hint_text("Search")
                    .desired_width(rem),
            );
        });

        // Filtered indices
        let query = state.vehicle_search.trim().to_lowercase();
        let filtered: Vec<usize> = state
            .vehicles
            .iter()
            .enumerate()
            .filter(|(_, v)| {
                let class_ok =
                    state.filter_class == "All Classes" || v.vehicle_class == state.filter_class;
                let prop_ok = state.filter_propulsion == "All Propulsion"
                    || v.propulsion == state.filter_propulsion;
                let prog_ok =
                    state.filter_program == "All Programs" || v.program == state.filter_program;
                let search_ok = query.is_empty()
                    || v.card_title.to_lowercase().contains(&query)
                    || v.manifest.agency_or_operator.to_lowercase().contains(&query);
                class_ok && prop_ok && prog_ok && search_ok
            })
            .map(|(i, _)| i)
            .collect();

        ui.add_space(6.0_f32);
        ui.label(
            egui::RichText::new(format!("{} vehicles", filtered.len()))
                .monospace()
                .size(10.5_f32)
                .color(TEXT_MUTED),
        );
        ui.add_space(8.0_f32);

        ScrollArea::vertical()
            .id_salt("cfg_vehicle_scroll")
            .show(ui, |ui| {
                let avail_w = ui.available_width();
                let cols = if avail_w >= 520.0_f32 { 3 } else { 2 };
                let card_gap = 10.0_f32;
                let card_w = ((avail_w - card_gap * (cols - 1) as f32) / cols as f32).max(80.0_f32);
                let card_h = 152.0_f32;

                for row in filtered.chunks(cols) {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = card_gap;
                        for &idx in row {
                            let selected = state.selected_vehicle_idx == idx;
                            let thumb = state.ensure_vehicle_thumb(&ctx, idx);
                            let entry = &state.vehicles[idx];
                            let (card_rect, resp) =
                                ui.allocate_exact_size(Vec2::new(card_w, card_h), Sense::click());
                            let cp = ui.painter_at(card_rect);

                            let fill = if selected {
                                Color32::from_rgba_unmultiplied(24, 42, 60, 240)
                            } else if resp.hovered() {
                                CARD_BG_HOVER
                            } else {
                                CARD_BG
                            };
                            let border = if selected {
                                ACCENT
                            } else if resp.hovered() {
                                HAIRLINE_STRONG
                            } else {
                                HAIRLINE
                            };

                            cp.rect_filled(card_rect, RADIUS, fill);
                            cp.rect_stroke(
                                card_rect,
                                RADIUS,
                                Stroke::new(if selected { 1.5_f32 } else { 1.0_f32 }, border),
                                StrokeKind::Inside,
                            );

                            // Title only — no Planned/Active/IM-3 status badges.
                            cp.text(
                                Pos2::new(card_rect.left() + 10.0_f32, card_rect.top() + 10.0_f32),
                                Align2::LEFT_TOP,
                                entry.card_title,
                                FontId::proportional(12.5_f32),
                                TEXT_PRIMARY,
                            );

                            // Render 3D model PNG thumbnail if present, else minimal orthographic placeholder.
                            let art_rect = Rect::from_min_max(
                                Pos2::new(card_rect.left() + 10.0_f32, card_rect.top() + 34.0_f32),
                                Pos2::new(card_rect.right() - 10.0_f32, card_rect.bottom() - 32.0_f32),
                            );
                            if let Some(tex) = thumb.as_ref() {
                                paint_contain_texture(&cp, art_rect, tex);
                            } else {
                                paint_lander_silhouette(&cp, art_rect, entry.silhouette, selected);
                            }

                            // Chemical propulsion + starting delta-V at bottom-left.
                            let dv = entry.starting_delta_v_mps().max(0.0).round() as u64;
                            cp.text(
                                Pos2::new(card_rect.left() + 10.0_f32, card_rect.bottom() - 11.0_f32),
                                Align2::LEFT_BOTTOM,
                                format!("{} · ΔV {} m/s", entry.propulsion, format_thousands(dv)),
                                FontId::monospace(9.5_f32),
                                TEXT_MUTED,
                            );

                            if resp.clicked() {
                                state.selected_vehicle_idx = idx;
                            }
                        }
                    });
                    ui.add_space(card_gap);
                }
            });
    });
}

fn draw_site_card(ui: &mut Ui, state: &mut MissionConfigState, lunar_map_tex: Option<&TextureHandle>) {
    draw_card_frame(ui, "LANDING SITE", |ui| {
        ui.label(
            egui::RichText::new("Preloads guidance computer target (optional)")
                .size(10.0_f32)
                .color(TEXT_MUTED),
        );
        ui.add_space(4.0_f32);

        // Search + Sort row
        ui.horizontal(|ui| {
            let search_w = (ui.available_width() - 112.0_f32).max(80.0_f32);
            ui.add(
                TextEdit::singleline(&mut state.site_search)
                    .hint_text("Search site or ID")
                    .desired_width(search_w),
            );
            ComboBox::from_id_salt("cfg_site_sort")
                .selected_text(state.site_sort.label())
                .width(102.0_f32)
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut state.site_sort, SiteSort::Id, SiteSort::Id.label());
                    ui.selectable_value(&mut state.site_sort, SiteSort::Name, SiteSort::Name.label());
                    ui.selectable_value(
                        &mut state.site_sort,
                        SiteSort::Latitude,
                        SiteSort::Latitude.label(),
                    );
                });
        });

        ui.add_space(4.0_f32);

        // Sort & filter sites
        let query = state.site_search.trim().to_lowercase();
        let mut indices: Vec<usize> = state
            .sites
            .iter()
            .enumerate()
            .filter(|(_, s)| {
                query.is_empty()
                    || s.name.to_lowercase().contains(&query)
                    || s.id.to_lowercase().contains(&query)
                    || s.terrain_class.to_lowercase().contains(&query)
            })
            .map(|(i, _)| i)
            .collect();
        match state.site_sort {
            SiteSort::Name => indices.sort_by(|&a, &b| state.sites[a].name.cmp(state.sites[b].name)),
            SiteSort::Id => indices.sort_by(|&a, &b| state.sites[a].id.cmp(state.sites[b].id)),
            SiteSort::Latitude => indices.sort_by(|&a, &b| {
                state.sites[b]
                    .latitude_deg
                    .partial_cmp(&state.sites[a].latitude_deg)
                    .unwrap_or(std::cmp::Ordering::Equal)
            }),
        }

        ScrollArea::vertical()
            .id_salt("cfg_site_scroll")
            .max_height(112.0_f32)
            .show(ui, |ui| {
                // `None` row
                let none_selected = state.selected_site_idx.is_none();
                let (nr, nresp) =
                    ui.allocate_exact_size(Vec2::new(ui.available_width(), 22.0_f32), Sense::click());
                let np = ui.painter_at(nr);
                let nbg = if none_selected {
                    ACCENT_SOFT
                } else if nresp.hovered() {
                    Color32::from_rgba_unmultiplied(255, 255, 255, 14)
                } else {
                    Color32::TRANSPARENT
                };
                np.rect_filled(nr, 0.0_f32, nbg);
                if none_selected {
                    np.rect_filled(Rect::from_min_size(nr.min, Vec2::new(2.0_f32, nr.height())), 0.0_f32, ACCENT);
                }
                np.text(
                    Pos2::new(nr.left() + 6.0_f32, nr.center().y),
                    Align2::LEFT_CENTER,
                    "None (no guidance target)",
                    FontId::proportional(11.0_f32),
                    if none_selected { TEXT_PRIMARY } else { TEXT_MUTED },
                );
                if nresp.clicked() {
                    state.selected_site_idx = None;
                }

                for (row_i, &idx) in indices.iter().enumerate() {
                    let s = &state.sites[idx];
                    let selected = state.selected_site_idx == Some(idx);
                    let (r, resp) = ui.allocate_exact_size(
                        Vec2::new(ui.available_width(), 22.0_f32),
                        Sense::click(),
                    );
                    let rp = ui.painter_at(r);

                    let bg = if selected {
                        ACCENT_SOFT
                    } else if resp.hovered() {
                        Color32::from_rgba_unmultiplied(255, 255, 255, 14)
                    } else if row_i % 2 == 1 {
                        Color32::from_rgba_unmultiplied(255, 255, 255, 5)
                    } else {
                        Color32::TRANSPARENT
                    };
                    rp.rect_filled(r, 0.0_f32, bg);
                    if selected {
                        rp.rect_filled(
                            Rect::from_min_size(r.min, Vec2::new(2.0_f32, r.height())),
                            0.0_f32,
                            ACCENT,
                        );
                    }

                    let cid = r.left() + r.width() * 0.48_f32;
                    let cll = r.left() + r.width() * 0.64_f32;
                    rp.text(
                        Pos2::new(r.left() + 6.0_f32, r.center().y),
                        Align2::LEFT_CENTER,
                        s.name,
                        FontId::proportional(11.0_f32),
                        if selected {
                            TEXT_PRIMARY
                        } else {
                            Color32::from_rgb(212, 218, 226)
                        },
                    );
                    rp.text(
                        Pos2::new(cid, r.center().y),
                        Align2::LEFT_CENTER,
                        s.id,
                        FontId::monospace(9.5_f32),
                        if selected { ACCENT_HOVER } else { TEXT_MUTED },
                    );
                    rp.text(
                        Pos2::new(cll, r.center().y),
                        Align2::LEFT_CENTER,
                        s.short_coords,
                        FontId::monospace(9.0_f32),
                        TEXT_MUTED,
                    );

                    if resp.clicked() {
                        state.selected_site_idx = Some(idx);
                        state.manual_lat_deg = s.latitude_deg;
                        state.manual_lon_deg = s.longitude_deg;
                        state.recompute_solar_elevation();
                    }
                }
            });

        ui.add_space(6.0_f32);

        // Manual Latitude / Longitude inputs
        let mut coords_changed = false;
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("Lat").monospace().size(10.0_f32).color(TEXT_MUTED));
            coords_changed |= ui
                .add(
                    DragValue::new(&mut state.manual_lat_deg)
                        .speed(0.1)
                        .range(-90.0..=90.0)
                        .suffix("°")
                        .fixed_decimals(2),
                )
                .changed();
            ui.add_space(8.0_f32);
            ui.label(egui::RichText::new("Lon").monospace().size(10.0_f32).color(TEXT_MUTED));
            coords_changed |= ui
                .add(
                    DragValue::new(&mut state.manual_lon_deg)
                        .speed(0.1)
                        .range(-180.0..=180.0)
                        .suffix("°")
                        .fixed_decimals(2),
                )
                .changed();
        });

        ui.add_space(6.0_f32);

        // Compact 2D equirectangular lunar surface map with clickable pin
        let map_w = ui.available_width().max(60.0_f32);
        let map_h = (map_w * 0.34_f32).clamp(84.0_f32, 118.0_f32);
        let (map_rect, map_resp) =
            ui.allocate_exact_size(Vec2::new(map_w, map_h), Sense::click_and_drag());
        if (map_resp.clicked() || map_resp.dragged())
            && state.selected_site_idx.is_some()
            && map_rect.width() > 0.0_f32
            && map_rect.height() > 0.0_f32
        {
            if let Some(pos) = map_resp.interact_pointer_pos() {
                let u = ((pos.x - map_rect.left()) / map_rect.width()).clamp(0.0_f32, 1.0_f32);
                let v = ((pos.y - map_rect.top()) / map_rect.height()).clamp(0.0_f32, 1.0_f32);
                state.manual_lon_deg = (u as f64 * 360.0 - 180.0).clamp(-180.0, 180.0);
                state.manual_lat_deg = (90.0 - v as f64 * 180.0).clamp(-90.0, 90.0);
                coords_changed = true;
            }
        }
        if coords_changed {
            state.recompute_solar_elevation();
        }
        paint_lunar_map(
            &ui.painter_at(map_rect),
            map_rect,
            lunar_map_tex,
            state.selected_site_idx.is_some(),
            state.manual_lat_deg,
            state.manual_lon_deg,
        );
    });
}

fn draw_situation_card(ui: &mut Ui, state: &mut MissionConfigState) {
    draw_card_frame(ui, "START SITUATION", |ui| {
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("Phase").size(11.0_f32).color(TEXT_MUTED));
            ComboBox::from_id_salt("cfg_start_phase")
                .selected_text(state.start_phase.label())
                .width((ui.available_width() - 4.0_f32).max(140.0_f32))
                .show_ui(ui, |ui| {
                    for phase in StartPhase::ALL {
                        ui.selectable_value(&mut state.start_phase, phase, phase.label());
                    }
                });
        });

        if state.start_phase == StartPhase::SpawnInOrbit {
            ui.add_space(6.0_f32);
            let mut apsides_changed = false;
            ui.horizontal(|ui| {
                ui.label(egui::RichText::new("Apolune").size(10.5_f32).color(TEXT_MUTED));
                apsides_changed |= ui
                    .add(
                        DragValue::new(&mut state.orbital.apolune_alt_km)
                            .speed(1.0)
                            .range(0.0..=50_000.0)
                            .suffix(" km")
                            .fixed_decimals(1),
                    )
                    .changed();
                ui.add_space(10.0_f32);
                ui.label(egui::RichText::new("Perilune").size(10.5_f32).color(TEXT_MUTED));
                apsides_changed |= ui
                    .add(
                        DragValue::new(&mut state.orbital.perilune_alt_km)
                            .speed(1.0)
                            .range(0.0..=50_000.0)
                            .suffix(" km")
                            .fixed_decimals(1),
                    )
                    .changed();
            });
            if apsides_changed {
                state.orbital.sync_from_apsides();
            }

            ui.add_space(4.0_f32);
            let toggle_label = if state.orbital_advanced_open {
                "▾ Advanced Orbital Elements"
            } else {
                "▸ Advanced Orbital Elements"
            };
            if ui
                .selectable_label(state.orbital_advanced_open, egui::RichText::new(toggle_label).monospace().size(10.0_f32))
                .clicked()
            {
                state.orbital_advanced_open = !state.orbital_advanced_open;
            }

            if state.orbital_advanced_open {
                ui.add_space(4.0_f32);
                let mut ae_changed = false;
                egui::Grid::new("cfg_orbital_grid")
                    .num_columns(4)
                    .spacing([8.0_f32, 4.0_f32])
                    .show(ui, |ui| {
                        ui.label(egui::RichText::new("a").monospace().size(10.0_f32).color(TEXT_MUTED));
                        ae_changed |= ui
                            .add(
                                DragValue::new(&mut state.orbital.semi_major_axis_km)
                                    .speed(1.0)
                                    .range(1737.4..=60_000.0)
                                    .suffix(" km")
                                    .fixed_decimals(1),
                            )
                            .changed();
                        ui.label(egui::RichText::new("e").monospace().size(10.0_f32).color(TEXT_MUTED));
                        ae_changed |= ui
                            .add(
                                DragValue::new(&mut state.orbital.eccentricity)
                                    .speed(0.001)
                                    .range(0.0..=0.95)
                                    .fixed_decimals(4),
                            )
                            .changed();
                        ui.end_row();

                        ui.label(egui::RichText::new("i").monospace().size(10.0_f32).color(TEXT_MUTED));
                        ui.add(
                            DragValue::new(&mut state.orbital.inclination_deg)
                                .speed(0.5)
                                .range(0.0..=180.0)
                                .suffix("°")
                                .fixed_decimals(1),
                        );
                        ui.label(egui::RichText::new("Ω").monospace().size(10.0_f32).color(TEXT_MUTED));
                        ui.add(
                            DragValue::new(&mut state.orbital.raan_deg)
                                .speed(0.5)
                                .range(0.0..=360.0)
                                .suffix("°")
                                .fixed_decimals(1),
                        );
                        ui.end_row();

                        ui.label(egui::RichText::new("ω").monospace().size(10.0_f32).color(TEXT_MUTED));
                        ui.add(
                            DragValue::new(&mut state.orbital.arg_perilune_deg)
                                .speed(0.5)
                                .range(0.0..=360.0)
                                .suffix("°")
                                .fixed_decimals(1),
                        );
                        ui.label(egui::RichText::new("ν").monospace().size(10.0_f32).color(TEXT_MUTED));
                        ui.add(
                            DragValue::new(&mut state.orbital.true_anomaly_deg)
                                .speed(0.5)
                                .range(0.0..=360.0)
                                .suffix("°")
                                .fixed_decimals(1),
                        );
                        ui.end_row();
                    });
                if ae_changed {
                    state.orbital.sync_from_ae();
                }
            }
        }
    });
}

fn draw_illumination_card(ui: &mut Ui, state: &mut MissionConfigState) {
    draw_card_frame(ui, "ILLUMINATION", |ui| {
        ui.horizontal(|ui| {
            ui.label(
                egui::RichText::new(state.lighting_summary())
                    .size(12.5_f32)
                    .color(TEXT_PRIMARY),
            );
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .checkbox(&mut state.illum_manual_override, "Manual Override")
                    .changed()
                    && !state.illum_manual_override
                {
                    state.recompute_solar_elevation();
                }
            });
        });

        ui.add_space(4.0_f32);
        ui.add_enabled_ui(state.illum_manual_override, |ui| {
            ui.spacing_mut().slider_width = (ui.available_width() - 8.0_f32).max(120.0_f32);
            ui.add(
                Slider::new(&mut state.solar_elevation_deg, -10.0_f32..=90.0_f32)
                    .show_value(false),
            );
        });
    });
}

fn draw_epoch_card(ui: &mut Ui, state: &mut MissionConfigState) {
    draw_card_frame(ui, "EPOCH / UTC", |ui| {
        // Historical presets dropdown
        let mut chosen_preset: Option<EpochPreset> = None;
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("Preset").size(10.5_f32).color(TEXT_MUTED));
            ComboBox::from_id_salt("cfg_epoch_preset")
                .selected_text(state.epoch_utc_string())
                .width((ui.available_width() - 4.0_f32).max(160.0_f32))
                .show_ui(ui, |ui| {
                    for preset in &state.presets {
                        if ui.selectable_label(false, preset.label).clicked() {
                            chosen_preset = Some(*preset);
                        }
                    }
                });
        });
        if let Some(p) = chosen_preset {
            state.apply_preset(p);
        }

        ui.add_space(5.0_f32);

        // Directly editable UTC date/time fields
        let mut changed = false;
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 3.0_f32;
            changed |= ui
                .add(DragValue::new(&mut state.epoch_year).range(1959..=2100).speed(1))
                .changed();
            ui.label("-");
            changed |= ui
                .add(DragValue::new(&mut state.epoch_month).range(1..=12).speed(0.2))
                .changed();
            ui.label("-");
            changed |= ui
                .add(DragValue::new(&mut state.epoch_day).range(1..=31).speed(0.2))
                .changed();
            ui.add_space(6.0_f32);
            changed |= ui
                .add(DragValue::new(&mut state.epoch_hour).range(0..=23).speed(0.2))
                .changed();
            ui.label(":");
            changed |= ui
                .add(DragValue::new(&mut state.epoch_minute).range(0..=59).speed(0.5))
                .changed();
            ui.label(egui::RichText::new("UTC").monospace().size(9.5_f32).color(TEXT_MUTED));
        });
        if changed {
            state.recompute_solar_elevation();
        }

        ui.add_space(2.0_f32);
        ui.label(
            egui::RichText::new(state.lunar_solar_time_string())
                .monospace()
                .size(10.0_f32)
                .color(TEXT_MUTED),
        );
    });
}

/// Paint an equirectangular lunar map (`-180°..+180°` lon, `+90°..-90°` lat) with pin.
fn paint_lunar_map(
    painter: &egui::Painter,
    rect: Rect,
    texture: Option<&TextureHandle>,
    show_pin: bool,
    lat_deg: f64,
    lon_deg: f64,
) {
    painter.rect_filled(rect, RADIUS, Color32::from_rgb(16, 19, 24));

    if let Some(tex) = texture {
        // `wac_global_16ppd_0_360.png` spans 0°..360°E; split so 0° sits centered.
        let mid_x = rect.center().x;
        let left_half = Rect::from_min_max(rect.min, Pos2::new(mid_x, rect.bottom()));
        let right_half = Rect::from_min_max(Pos2::new(mid_x, rect.top()), rect.max);
        let tint = Color32::from_rgb(205, 210, 218);
        painter.image(
            tex.id(),
            left_half,
            Rect::from_min_max(Pos2::new(0.5, 0.0), Pos2::new(1.0, 1.0)),
            tint,
        );
        painter.image(
            tex.id(),
            right_half,
            Rect::from_min_max(Pos2::new(0.0, 0.0), Pos2::new(0.5, 1.0)),
            tint,
        );
    } else {
        // Clean stylized lunar highland/maria fallback canvas.
        painter.rect_filled(rect, RADIUS, Color32::from_rgb(44, 48, 54));
        let mare_color = Color32::from_rgba_unmultiplied(20, 23, 28, 175);
        for (lon, lat, rx, ry) in [
            (-50.0_f32, 15.0_f32, 0.11_f32, 0.22_f32), // Oceanus Procellarum
            (-16.0, 33.0, 0.08, 0.14),                  // Mare Imbrium
            (18.0, 28.0, 0.055, 0.10),                  // Mare Serenitatis
            (31.0, 8.0, 0.06, 0.11),                    // Mare Tranquillitatis
            (59.0, 17.0, 0.035, 0.07),                  // Mare Crisium
            (-22.0, -21.0, 0.055, 0.09),                // Mare Nubium
        ] {
            let cx = rect.left() + ((lon + 180.0) / 360.0) * rect.width();
            let cy = rect.top() + ((90.0 - lat) / 180.0) * rect.height();
            painter.add(egui::epaint::EllipseShape::filled(
                Pos2::new(cx, cy),
                Vec2::new(rx * rect.width(), ry * rect.height()),
                mare_color,
            ));
        }
    }

    // Subtle lat/lon graticule.
    let grid = Stroke::new(0.6_f32, Color32::from_rgba_unmultiplied(255, 255, 255, 36));
    for lon in [-120.0_f32, -60.0, 0.0, 60.0, 120.0] {
        let x = rect.left() + ((lon + 180.0) / 360.0) * rect.width();
        painter.line_segment([Pos2::new(x, rect.top()), Pos2::new(x, rect.bottom())], grid);
    }
    for lat in [-45.0_f32, 0.0, 45.0] {
        let y = rect.top() + ((90.0 - lat) / 180.0) * rect.height();
        painter.line_segment([Pos2::new(rect.left(), y), Pos2::new(rect.right(), y)], grid);
    }

    // Active pin marker.
    if show_pin {
        let u = ((lon_deg + 180.0) / 360.0).clamp(0.0, 1.0) as f32;
        let v = ((90.0 - lat_deg) / 180.0).clamp(0.0, 1.0) as f32;
        let p = Pos2::new(rect.left() + u * rect.width(), rect.top() + v * rect.height());
        let crosshair = Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(38, 140, 206, 175));
        painter.line_segment([Pos2::new(p.x - 8.0, p.y), Pos2::new(p.x + 8.0, p.y)], crosshair);
        painter.line_segment([Pos2::new(p.x, p.y - 8.0), Pos2::new(p.x, p.y + 8.0)], crosshair);
        painter.circle_filled(p, 3.5_f32, ACCENT_HOVER);
        painter.circle_stroke(p, 3.5_f32, Stroke::new(1.0_f32, TEXT_PRIMARY));
    }

    painter.rect_stroke(rect, RADIUS, Stroke::new(1.0_f32, HAIRLINE), StrokeKind::Inside);
}

/// Paint a vehicle thumbnail texture aspect-fit (`contain`) inside `rect`.
fn paint_contain_texture(painter: &egui::Painter, rect: Rect, tex: &TextureHandle) {
    let img = tex.size_vec2();
    if img.x <= 0.0 || img.y <= 0.0 || rect.width() <= 0.0 || rect.height() <= 0.0 {
        return;
    }
    let scale = (rect.width() / img.x).min(rect.height() / img.y);
    let draw_size = img * scale;
    let draw_rect = Rect::from_center_size(rect.center(), draw_size);
    let uv = Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0));
    painter.image(tex.id(), draw_rect, uv, Color32::WHITE);
}

fn paint_lander_silhouette(
    painter: &egui::Painter,
    rect: Rect,
    kind: VehicleSilhouette,
    selected: bool,
) {
    let c = rect.center();
    let fg = if selected {
        TEXT_PRIMARY
    } else {
        Color32::from_rgba_unmultiplied(210, 218, 228, 175)
    };
    let dim = Color32::from_rgba_unmultiplied(255, 255, 255, 40);
    let s = Stroke::new(1.25_f32, fg);
    let ds = Stroke::new(1.0_f32, dim);

    let gy = c.y + 24.0_f32;
    painter.line_segment([Pos2::new(c.x - 42.0_f32, gy), Pos2::new(c.x + 42.0_f32, gy)], ds);

    match kind {
        VehicleSilhouette::NovaC => {
            let body = Rect::from_center_size(Pos2::new(c.x, c.y - 4.0_f32), Vec2::new(20.0_f32, 34.0_f32));
            painter.rect_filled(body, RADIUS, Color32::from_rgba_unmultiplied(255, 255, 255, 16));
            painter.rect_stroke(body, RADIUS, s, StrokeKind::Inside);
            painter.line_segment([Pos2::new(body.left(), body.top() + 8.0_f32), Pos2::new(body.right(), body.top() + 8.0_f32)], ds);
            for dx in [-1.0_f32, 1.0_f32] {
                painter.line_segment([Pos2::new(c.x + dx * 10.0_f32, c.y + 6.0_f32), Pos2::new(c.x + dx * 26.0_f32, gy)], s);
                painter.line_segment([Pos2::new(c.x + dx * 10.0_f32, c.y + 13.0_f32), Pos2::new(c.x + dx * 19.0_f32, gy)], ds);
                painter.line_segment([Pos2::new(c.x + dx * 29.0_f32, gy), Pos2::new(c.x + dx * 23.0_f32, gy)], s);
            }
            painter.line_segment([Pos2::new(c.x - 4.0_f32, body.bottom()), Pos2::new(c.x - 6.0_f32, body.bottom() + 6.0_f32)], s);
            painter.line_segment([Pos2::new(c.x + 4.0_f32, body.bottom()), Pos2::new(c.x + 6.0_f32, body.bottom() + 6.0_f32)], s);
        }
        VehicleSilhouette::ApolloLm => {
            let desc = Rect::from_center_size(Pos2::new(c.x, c.y + 6.0_f32), Vec2::new(34.0_f32, 16.0_f32));
            let asc = Rect::from_center_size(Pos2::new(c.x, c.y - 10.0_f32), Vec2::new(26.0_f32, 16.0_f32));
            painter.rect_filled(desc, RADIUS, Color32::from_rgba_unmultiplied(255, 255, 255, 14));
            painter.rect_stroke(desc, RADIUS, s, StrokeKind::Inside);
            painter.rect_stroke(asc, RADIUS, s, StrokeKind::Inside);
            for dx in [-1.0_f32, 1.0_f32] {
                painter.line_segment([Pos2::new(c.x + dx * 17.0_f32, c.y + 2.0_f32), Pos2::new(c.x + dx * 34.0_f32, gy)], s);
                painter.line_segment([Pos2::new(c.x + dx * 38.0_f32, gy), Pos2::new(c.x + dx * 30.0_f32, gy)], s);
            }
        }
        VehicleSilhouette::BlueMoon => {
            let tank = Rect::from_center_size(Pos2::new(c.x, c.y - 8.0_f32), Vec2::new(30.0_f32, 30.0_f32));
            painter.rect_filled(tank, RADIUS, Color32::from_rgba_unmultiplied(255, 255, 255, 14));
            painter.rect_stroke(tank, RADIUS, s, StrokeKind::Inside);
            for dx in [-1.0_f32, 1.0_f32] {
                painter.line_segment([Pos2::new(c.x + dx * 15.0_f32, c.y + 4.0_f32), Pos2::new(c.x + dx * 32.0_f32, gy)], s);
                painter.line_segment([Pos2::new(c.x + dx * 36.0_f32, gy), Pos2::new(c.x + dx * 28.0_f32, gy)], s);
            }
        }
        VehicleSilhouette::Griffin => {
            let deck = Rect::from_center_size(Pos2::new(c.x, c.y + 2.0_f32), Vec2::new(40.0_f32, 14.0_f32));
            painter.rect_filled(deck, RADIUS, Color32::from_rgba_unmultiplied(255, 255, 255, 14));
            painter.rect_stroke(deck, RADIUS, s, StrokeKind::Inside);
            let box_top = Rect::from_center_size(Pos2::new(c.x, c.y - 10.0_f32), Vec2::new(20.0_f32, 10.0_f32));
            painter.rect_stroke(box_top, RADIUS, ds, StrokeKind::Inside);
            for dx in [-1.0_f32, 1.0_f32] {
                painter.line_segment([Pos2::new(c.x + dx * 18.0_f32, c.y + 9.0_f32), Pos2::new(c.x + dx * 30.0_f32, gy)], s);
            }
        }
        VehicleSilhouette::HakutoR => {
            let body = Rect::from_center_size(Pos2::new(c.x, c.y), Vec2::new(22.0_f32, 22.0_f32));
            painter.rect_filled(body, RADIUS, Color32::from_rgba_unmultiplied(255, 255, 255, 14));
            painter.rect_stroke(body, RADIUS, s, StrokeKind::Inside);
            for dx in [-1.0_f32, 1.0_f32] {
                painter.line_segment([Pos2::new(c.x + dx * 11.0_f32, c.y + 7.0_f32), Pos2::new(c.x + dx * 22.0_f32, gy)], s);
            }
        }
        VehicleSilhouette::Slim => {
            let body = Rect::from_center_size(Pos2::new(c.x, c.y + 2.0_f32), Vec2::new(28.0_f32, 14.0_f32));
            painter.rect_filled(body, RADIUS, Color32::from_rgba_unmultiplied(255, 255, 255, 14));
            painter.rect_stroke(body, RADIUS, s, StrokeKind::Inside);
            painter.line_segment([Pos2::new(body.left(), body.top()), Pos2::new(body.right(), body.bottom())], ds);
            for dx in [-1.0_f32, 1.0_f32] {
                painter.line_segment([Pos2::new(c.x + dx * 10.0_f32, c.y + 9.0_f32), Pos2::new(c.x + dx * 18.0_f32, gy)], s);
            }
        }
    }
}
