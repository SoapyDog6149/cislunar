//! X-Plane 12-inspired `MissionConfig` (scenario selection) screen:
//! slim top bar, two-column desktop layout (`~64%` VEHICLE grid left,
//! `~36%` stacked LANDING SITE / ILLUMINATION / EPOCH cards right),
//! and a single flat `#1E7BB8` `Launch Mission` button at bottom-right.

use egui::{
    Align2, Color32, ComboBox, FontId, Frame, Margin, Pos2, Rect, ScrollArea, Sense, Slider,
    Stroke, StrokeKind, TextEdit, TextureHandle, Ui, UiBuilder, Vec2,
};

use crate::contracts::{ScenarioManifest, VehicleManifest};
use crate::mock::{
    LandingSiteEntry, StartPhase, VehicleCatalogEntry, VehicleSilhouette, catalog_sites,
    catalog_vehicles,
};
use crate::theme::{
    self, ACCENT, ACCENT_HOVER, ACCENT_SOFT, CARD_BG, CARD_BG_HOVER, HAIRLINE, HAIRLINE_STRONG,
    PANEL_BG, PANEL_BG_DARK, RADIUS, STATUS_ACTIVE, TEXT_DIM, TEXT_MUTED, TEXT_PRIMARY,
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
    pub selected_vehicle_idx: usize,
    pub selected_site_idx: usize,
    pub start_phase: StartPhase,
    /// Solar elevation angle in degrees (`1.0..=45.0`).
    pub solar_elevation_deg: f32,
    /// Days offset from base epoch `2026-03-14 04:12 UTC` (`0.0..=29.53`).
    pub epoch_offset_days: f32,

    // Filters
    pub filter_class: String,
    pub filter_propulsion: String,
    pub filter_program: String,
    pub vehicle_search: String,
    pub site_search: String,
    pub site_sort: SiteSort,

    backdrop_loaded: bool,
    backdrop_tex: Option<TextureHandle>,
}

impl Default for MissionConfigState {
    fn default() -> Self {
        Self::new()
    }
}

impl MissionConfigState {
    pub fn new() -> Self {
        Self {
            vehicles: catalog_vehicles(),
            sites: catalog_sites(),
            selected_vehicle_idx: 0, // Nova-C IM-3
            selected_site_idx: 0,    // Reiner Gamma
            start_phase: StartPhase::Pdi15km,
            solar_elevation_deg: 8.4_f32,
            epoch_offset_days: 0.0_f32,
            filter_class: "All Classes".to_owned(),
            filter_propulsion: "All Propulsion".to_owned(),
            filter_program: "All Programs".to_owned(),
            vehicle_search: String::new(),
            site_search: String::new(),
            site_sort: SiteSort::Id,
            backdrop_loaded: false,
            backdrop_tex: None,
        }
    }

    pub fn selected_vehicle(&self) -> VehicleManifest {
        self.vehicles[self.selected_vehicle_idx.min(self.vehicles.len() - 1)]
            .manifest
            .clone()
    }

    pub fn selected_site(&self) -> &LandingSiteEntry {
        &self.sites[self.selected_site_idx.min(self.sites.len() - 1)]
    }

    pub fn lighting_summary(&self) -> String {
        let e = self.solar_elevation_deg;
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

    pub fn epoch_utc_string(&self) -> String {
        // Base epoch: 2026-03-14 04:12 UTC.
        let total_minutes = (4_i64 * 60 + 12) + (self.epoch_offset_days * 1440.0_f32).round() as i64;
        let day_offset = total_minutes.div_euclid(1440);
        let min_of_day = total_minutes.rem_euclid(1440);
        let hour = min_of_day / 60;
        let minute = min_of_day % 60;

        let base_day = 14 + day_offset;
        let (month, day) = if base_day <= 31 {
            ("03", base_day)
        } else {
            ("04", base_day - 31)
        };
        format!("2026-{month}-{day:02} {hour:02}:{minute:02} UTC")
    }

    pub fn lunar_solar_time_string(&self) -> String {
        // Derived approximate local lunar solar time from synodic phase + longitude.
        let site = self.selected_site();
        let lon_hours = site.longitude_deg / 15.0;
        let phase_hours = (self.epoch_offset_days as f64 / 29.53059) * 24.0;
        let lst = (6.0 + phase_hours + lon_hours).rem_euclid(24.0);
        let h = lst.floor() as u32;
        let m = ((lst - h as f64) * 60.0).round() as u32 % 60;
        format!("LST {h:02}:{m:02}  (Day {:+.1}d)", self.epoch_offset_days)
    }

    pub fn build_scenario_manifest(&self) -> ScenarioManifest {
        let site = self.selected_site();
        ScenarioManifest {
            id: format!("{}-{}", site.id.to_lowercase(), match self.start_phase {
                StartPhase::Poi120km => "poi",
                StartPhase::Pdi15km => "pdi",
                StartPhase::HighGate => "hg",
                StartPhase::LowGate => "lg",
                StartPhase::TerminalHover => "hover",
            }),
            display_name: format!("{} · {}", site.name, self.start_phase.short_label()),
            target_site: format!("{} ({})", site.name, site.region),
            latitude_deg: site.latitude_deg,
            longitude_deg: site.longitude_deg,
            epoch_utc: self.epoch_utc_string(),
            starting_altitude_km: self.start_phase.altitude_km(),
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

    // ── Bottom action bar ─────────────────────────────────────────────────────
    let bot_bar_h = 56.0_f32;
    let bot_bar = Rect::from_min_max(
        Pos2::new(rect.left(), rect.bottom() - bot_bar_h),
        rect.right_bottom(),
    );
    painter.rect_filled(bot_bar, 0.0_f32, Color32::from_rgba_unmultiplied(11, 15, 20, 240));
    painter.line_segment(
        [bot_bar.left_top(), bot_bar.right_top()],
        Stroke::new(1.0_f32, HAIRLINE),
    );

    // Selected mission compact summary at bottom-left.
    let sel_v = &state.vehicles[state.selected_vehicle_idx];
    let sel_s = &state.sites[state.selected_site_idx];
    let summary = format!(
        "{}  |  {} ({})  |  {}  |  {}  |  {}",
        sel_v.manifest.display_name,
        sel_s.name,
        sel_s.short_coords,
        state.start_phase.short_label(),
        state.lighting_summary(),
        state.epoch_utc_string()
    );
    painter.text(
        Pos2::new(bot_bar.left() + 18.0_f32, bot_bar.center().y),
        Align2::LEFT_CENTER,
        summary,
        FontId::monospace(10.5_f32),
        TEXT_MUTED,
    );

    // Single flat rectangular #1E7BB8 Launch Mission button (no glow).
    let launch_rect = Rect::from_min_size(
        Pos2::new(bot_bar.right() - 168.0_f32, bot_bar.center().y - 17.0_f32),
        Vec2::new(150.0_f32, 34.0_f32),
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

    // ── Two-column content area (~64% left, ~36% right, 12 px gutter) ─────────
    let pad = 14.0_f32;
    let gutter = 12.0_f32;
    let content = Rect::from_min_max(
        Pos2::new(rect.left() + pad, top_bar.bottom() + pad),
        Pos2::new(rect.right() - pad, bot_bar.top() - pad),
    );
    let left_w = ((content.width() - gutter) * 0.64_f32).floor();
    let left_rect = Rect::from_min_size(content.min, Vec2::new(left_w, content.height()));
    let right_rect = Rect::from_min_max(
        Pos2::new(left_rect.right() + gutter, content.top()),
        content.right_bottom(),
    );

    // Left column: VEHICLE
    draw_vehicle_panel(ui, left_rect, state);

    // Right column: LANDING SITE + ILLUMINATION + EPOCH / UTC
    let card_gap = 12.0_f32;
    let illum_h = 98.0_f32;
    let epoch_h = 98.0_f32;
    let site_h = (right_rect.height() - illum_h - epoch_h - card_gap * 2.0_f32).max(160.0_f32);

    let site_rect = Rect::from_min_size(right_rect.min, Vec2::new(right_rect.width(), site_h));
    let illum_rect = Rect::from_min_size(
        Pos2::new(right_rect.left(), site_rect.bottom() + card_gap),
        Vec2::new(right_rect.width(), illum_h),
    );
    let epoch_rect = Rect::from_min_size(
        Pos2::new(right_rect.left(), illum_rect.bottom() + card_gap),
        Vec2::new(right_rect.width(), epoch_h),
    );

    draw_site_panel(ui, site_rect, state);
    draw_illumination_card(ui, illum_rect, state);
    draw_epoch_card(ui, epoch_rect, state);

    action
}

fn draw_panel_chrome(painter: &egui::Painter, rect: Rect, title: &str) {
    painter.rect_filled(rect, RADIUS, PANEL_BG);
    painter.rect_stroke(rect, RADIUS, Stroke::new(1.0_f32, HAIRLINE), StrokeKind::Inside);

    let hdr = Rect::from_min_size(rect.min, Vec2::new(rect.width(), 28.0_f32));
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

fn draw_vehicle_panel(ui: &mut Ui, rect: Rect, state: &mut MissionConfigState) {
    let painter = ui.painter_at(rect);
    draw_panel_chrome(&painter, rect, "VEHICLE");

    let inner = Rect::from_min_max(
        Pos2::new(rect.left() + 12.0_f32, rect.top() + 38.0_f32),
        Pos2::new(rect.right() - 12.0_f32, rect.bottom() - 12.0_f32),
    );

    ui.scope_builder(UiBuilder::new().max_rect(inner), |ui| {
        // Filter bar: All Classes, Propulsion, Program, Search
        ui.horizontal(|ui| {
            ComboBox::from_id_salt("cfg_filter_class")
                .selected_text(&state.filter_class)
                .width(124.0_f32)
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
                .width(114.0_f32)
                .show_ui(ui, |ui| {
                    for opt in ["All Propulsion", "Methalox", "Hypergolic", "Hydrolox"] {
                        ui.selectable_value(&mut state.filter_propulsion, opt.to_owned(), opt);
                    }
                });

            ComboBox::from_id_salt("cfg_filter_prog")
                .selected_text(&state.filter_program)
                .width(104.0_f32)
                .show_ui(ui, |ui| {
                    for opt in ["All Programs", "CLPS", "Apollo", "Commercial", "JAXA"] {
                        ui.selectable_value(&mut state.filter_program, opt.to_owned(), opt);
                    }
                });

            let rem = (ui.available_width() - 4.0_f32).max(110.0_f32);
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
                    || v.manifest.display_name.to_lowercase().contains(&query)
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
                let cols = if avail_w >= 540.0_f32 { 3 } else { 2 };
                let card_gap = 10.0_f32;
                let card_w = (avail_w - card_gap * (cols - 1) as f32) / cols as f32;
                let card_h = 152.0_f32;

                for row in filtered.chunks(cols) {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = card_gap;
                        for &idx in row {
                            let selected = state.selected_vehicle_idx == idx;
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

                            // Title row.
                            cp.text(
                                Pos2::new(card_rect.left() + 10.0_f32, card_rect.top() + 10.0_f32),
                                Align2::LEFT_TOP,
                                &entry.manifest.display_name,
                                FontId::proportional(12.0_f32),
                                TEXT_PRIMARY,
                            );

                            // Status tag.
                            let badge_color = if entry.active { STATUS_ACTIVE } else { TEXT_DIM };
                            cp.text(
                                Pos2::new(card_rect.left() + 10.0_f32, card_rect.top() + 27.0_f32),
                                Align2::LEFT_TOP,
                                entry.status_badge,
                                FontId::monospace(9.5_f32),
                                badge_color,
                            );

                            // Crisp wireframe/silhouette schematic in center.
                            let art_rect = Rect::from_min_max(
                                Pos2::new(card_rect.left() + 8.0_f32, card_rect.top() + 44.0_f32),
                                Pos2::new(card_rect.right() - 8.0_f32, card_rect.bottom() - 34.0_f32),
                            );
                            paint_lander_silhouette(&cp, art_rect, entry.silhouette, selected);

                            // Spec line at bottom-left.
                            cp.text(
                                Pos2::new(card_rect.left() + 10.0_f32, card_rect.bottom() - 12.0_f32),
                                Align2::LEFT_BOTTOM,
                                format!("{} · {:.0} kg", entry.propulsion, entry.manifest.dry_mass_kg),
                                FontId::monospace(9.5_f32),
                                TEXT_MUTED,
                            );

                            // Inline Configure pill button on active selected tile.
                            if selected {
                                let cfg_btn = Rect::from_min_size(
                                    Pos2::new(card_rect.right() - 78.0_f32, card_rect.bottom() - 28.0_f32),
                                    Vec2::new(68.0_f32, 20.0_f32),
                                );
                                cp.rect_filled(cfg_btn, RADIUS, PANEL_BG_DARK);
                                cp.rect_stroke(cfg_btn, RADIUS, Stroke::new(1.0_f32, HAIRLINE_STRONG), StrokeKind::Inside);
                                cp.text(
                                    cfg_btn.center(),
                                    Align2::CENTER_CENTER,
                                    "Configure",
                                    FontId::proportional(10.0_f32),
                                    TEXT_PRIMARY,
                                );
                            }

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

fn draw_site_panel(ui: &mut Ui, rect: Rect, state: &mut MissionConfigState) {
    let painter = ui.painter_at(rect);
    draw_panel_chrome(&painter, rect, "LANDING SITE");

    let inner = Rect::from_min_max(
        Pos2::new(rect.left() + 12.0_f32, rect.top() + 36.0_f32),
        Pos2::new(rect.right() - 12.0_f32, rect.bottom() - 10.0_f32),
    );

    ui.scope_builder(UiBuilder::new().max_rect(inner), |ui| {
        // Search + Sort row
        ui.horizontal(|ui| {
            let search_w = (ui.available_width() - 122.0_f32).max(100.0_f32);
            ui.add(
                TextEdit::singleline(&mut state.site_search)
                    .hint_text("Search site or ID")
                    .desired_width(search_w),
            );
            ComboBox::from_id_salt("cfg_site_sort")
                .selected_text(state.site_sort.label())
                .width(110.0_f32)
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

        ui.add_space(6.0_f32);

        // Table header
        let hdr_h = 20.0_f32;
        let (hdr_rect, _) = ui.allocate_exact_size(Vec2::new(ui.available_width(), hdr_h), Sense::hover());
        let hp = ui.painter_at(hdr_rect);
        hp.rect_filled(hdr_rect, 0.0_f32, PANEL_BG_DARK);
        hp.line_segment([hdr_rect.left_bottom(), hdr_rect.right_bottom()], Stroke::new(1.0_f32, HAIRLINE));
        let col_id_x = hdr_rect.left() + hdr_rect.width() * 0.48_f32;
        let col_ll_x = hdr_rect.left() + hdr_rect.width() * 0.64_f32;
        hp.text(Pos2::new(hdr_rect.left() + 6.0_f32, hdr_rect.center().y), Align2::LEFT_CENTER, "SITE NAME", FontId::monospace(9.5_f32), TEXT_MUTED);
        hp.text(Pos2::new(col_id_x, hdr_rect.center().y), Align2::LEFT_CENTER, "ID", FontId::monospace(9.5_f32), TEXT_MUTED);
        hp.text(Pos2::new(col_ll_x, hdr_rect.center().y), Align2::LEFT_CENTER, "LAT / LON", FontId::monospace(9.5_f32), TEXT_MUTED);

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

        let scroll_h = (ui.available_height() - 34.0_f32).max(68.0_f32);
        ScrollArea::vertical()
            .id_salt("cfg_site_scroll")
            .max_height(scroll_h)
            .show(ui, |ui| {
                for (row_i, &idx) in indices.iter().enumerate() {
                    let s = &state.sites[idx];
                    let selected = state.selected_site_idx == idx;
                    let (r, resp) = ui.allocate_exact_size(Vec2::new(ui.available_width(), 24.0_f32), Sense::click());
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
                        let bar = Rect::from_min_size(r.min, Vec2::new(2.0_f32, r.height()));
                        rp.rect_filled(bar, 0.0_f32, ACCENT);
                    }

                    let cid = r.left() + r.width() * 0.48_f32;
                    let cll = r.left() + r.width() * 0.64_f32;
                    rp.text(Pos2::new(r.left() + 6.0_f32, r.center().y), Align2::LEFT_CENTER, s.name, FontId::proportional(11.5_f32), if selected { TEXT_PRIMARY } else { Color32::from_rgb(212, 218, 226) });
                    rp.text(Pos2::new(cid, r.center().y), Align2::LEFT_CENTER, s.id, FontId::monospace(10.0_f32), if selected { ACCENT_HOVER } else { TEXT_MUTED });
                    rp.text(Pos2::new(cll, r.center().y), Align2::LEFT_CENTER, s.short_coords, FontId::monospace(9.5_f32), TEXT_MUTED);

                    if resp.clicked() {
                        state.selected_site_idx = idx;
                    }
                }
            });

        ui.add_space(6.0_f32);
        ui.horizontal(|ui| {
            ui.label(
                egui::RichText::new("Start Phase")
                    .size(11.5_f32)
                    .color(TEXT_MUTED),
            );
            ComboBox::from_id_salt("cfg_start_phase")
                .selected_text(state.start_phase.label())
                .width((ui.available_width() - 4.0_f32).max(140.0_f32))
                .show_ui(ui, |ui| {
                    for phase in StartPhase::ALL {
                        ui.selectable_value(&mut state.start_phase, phase, phase.label());
                    }
                });
        });
    });
}

fn draw_illumination_card(ui: &mut Ui, rect: Rect, state: &mut MissionConfigState) {
    let painter = ui.painter_at(rect);
    draw_panel_chrome(&painter, rect, "ILLUMINATION");

    // Subtle tonal lunar-horizon backdrop representing solar grazing angle.
    let body = Rect::from_min_max(Pos2::new(rect.left() + 1.0_f32, rect.top() + 29.0_f32), Pos2::new(rect.right() - 1.0_f32, rect.bottom() - 1.0_f32));
    let sun_t = ((state.solar_elevation_deg - 1.0_f32) / 44.0_f32).clamp(0.0_f32, 1.0_f32);
    let top_luma = (14.0_f32 + sun_t * 28.0_f32) as u8;
    theme::add_vertical_gradient(
        &painter,
        body,
        Color32::from_rgba_unmultiplied(top_luma, top_luma + 5, top_luma + 12, 210),
        Color32::from_rgba_unmultiplied(10, 13, 18, 235),
    );

    painter.text(
        Pos2::new(body.center().x, body.top() + 20.0_f32),
        Align2::CENTER_CENTER,
        state.lighting_summary(),
        FontId::proportional(14.0_f32),
        TEXT_PRIMARY,
    );

    let slider_rect = Rect::from_min_max(
        Pos2::new(body.left() + 14.0_f32, body.bottom() - 26.0_f32),
        Pos2::new(body.right() - 14.0_f32, body.bottom() - 6.0_f32),
    );
    ui.scope_builder(UiBuilder::new().max_rect(slider_rect), |ui| {
        ui.spacing_mut().slider_width = slider_rect.width();
        ui.add(
            Slider::new(&mut state.solar_elevation_deg, 1.0_f32..=45.0_f32)
                .show_value(false),
        );
    });
}

fn draw_epoch_card(ui: &mut Ui, rect: Rect, state: &mut MissionConfigState) {
    let painter = ui.painter_at(rect);
    draw_panel_chrome(&painter, rect, "EPOCH / UTC");

    let body = Rect::from_min_max(Pos2::new(rect.left() + 1.0_f32, rect.top() + 29.0_f32), Pos2::new(rect.right() - 1.0_f32, rect.bottom() - 1.0_f32));
    theme::add_vertical_gradient(
        &painter,
        body,
        Color32::from_rgba_unmultiplied(18, 24, 34, 215),
        Color32::from_rgba_unmultiplied(10, 14, 19, 235),
    );

    painter.text(
        Pos2::new(body.center().x, body.top() + 16.0_f32),
        Align2::CENTER_CENTER,
        state.epoch_utc_string(),
        FontId::monospace(13.0_f32),
        TEXT_PRIMARY,
    );
    painter.text(
        Pos2::new(body.center().x, body.top() + 33.0_f32),
        Align2::CENTER_CENTER,
        state.lunar_solar_time_string(),
        FontId::monospace(10.0_f32),
        TEXT_MUTED,
    );

    let slider_rect = Rect::from_min_max(
        Pos2::new(body.left() + 14.0_f32, body.bottom() - 26.0_f32),
        Pos2::new(body.right() - 14.0_f32, body.bottom() - 6.0_f32),
    );
    ui.scope_builder(UiBuilder::new().max_rect(slider_rect), |ui| {
        ui.spacing_mut().slider_width = slider_rect.width();
        ui.add(
            Slider::new(&mut state.epoch_offset_days, 0.0_f32..=29.53_f32)
                .show_value(false),
        );
    });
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

    // Subtle ground horizon tick.
    let gy = c.y + 24.0_f32;
    painter.line_segment([Pos2::new(c.x - 42.0_f32, gy), Pos2::new(c.x + 42.0_f32, gy)], ds);

    match kind {
        VehicleSilhouette::NovaC => {
            // Tall hexagonal cylinder + 6 splayed legs.
            let body = Rect::from_center_size(Pos2::new(c.x, c.y - 4.0_f32), Vec2::new(20.0_f32, 34.0_f32));
            painter.rect_filled(body, RADIUS, Color32::from_rgba_unmultiplied(255, 255, 255, 16));
            painter.rect_stroke(body, RADIUS, s, StrokeKind::Inside);
            painter.line_segment([Pos2::new(body.left(), body.top() + 8.0_f32), Pos2::new(body.right(), body.top() + 8.0_f32)], ds);
            for dx in [-1.0_f32, 1.0_f32] {
                painter.line_segment([Pos2::new(c.x + dx * 10.0_f32, c.y + 6.0_f32), Pos2::new(c.x + dx * 26.0_f32, gy)], s);
                painter.line_segment([Pos2::new(c.x + dx * 10.0_f32, c.y + 13.0_f32), Pos2::new(c.x + dx * 19.0_f32, gy)], ds);
                painter.line_segment([Pos2::new(c.x + dx * 29.0_f32, gy), Pos2::new(c.x + dx * 23.0_f32, gy)], s);
            }
            // Nozzle bell.
            painter.line_segment([Pos2::new(c.x - 4.0_f32, body.bottom()), Pos2::new(c.x - 6.0_f32, body.bottom() + 6.0_f32)], s);
            painter.line_segment([Pos2::new(c.x + 4.0_f32, body.bottom()), Pos2::new(c.x + 6.0_f32, body.bottom() + 6.0_f32)], s);
        }
        VehicleSilhouette::ApolloLm => {
            // Wide descent stage octagon + boxy ascent stage + 4 wide legs.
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
            // Heavy vertical tank + wide truss legs.
            let tank = Rect::from_center_size(Pos2::new(c.x, c.y - 8.0_f32), Vec2::new(30.0_f32, 30.0_f32));
            painter.rect_filled(tank, RADIUS, Color32::from_rgba_unmultiplied(255, 255, 255, 14));
            painter.rect_stroke(tank, RADIUS, s, StrokeKind::Inside);
            for dx in [-1.0_f32, 1.0_f32] {
                painter.line_segment([Pos2::new(c.x + dx * 15.0_f32, c.y + 4.0_f32), Pos2::new(c.x + dx * 32.0_f32, gy)], s);
                painter.line_segment([Pos2::new(c.x + dx * 36.0_f32, gy), Pos2::new(c.x + dx * 28.0_f32, gy)], s);
            }
        }
        VehicleSilhouette::Griffin => {
            // Low wide platform deck.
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
            // Compact cube lander with slim angled legs.
            let body = Rect::from_center_size(Pos2::new(c.x, c.y), Vec2::new(22.0_f32, 22.0_f32));
            painter.rect_filled(body, RADIUS, Color32::from_rgba_unmultiplied(255, 255, 255, 14));
            painter.rect_stroke(body, RADIUS, s, StrokeKind::Inside);
            for dx in [-1.0_f32, 1.0_f32] {
                painter.line_segment([Pos2::new(c.x + dx * 11.0_f32, c.y + 7.0_f32), Pos2::new(c.x + dx * 22.0_f32, gy)], s);
            }
        }
        VehicleSilhouette::Slim => {
            // Cantilevered horizontal/tilted precision lander silhouette.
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
