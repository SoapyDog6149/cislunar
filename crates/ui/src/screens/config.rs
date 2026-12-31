//! X-Plane 12-inspired `MissionConfig` (scenario selection) screen:
//! slim top bar, two-column desktop layout (`~62%` VEHICLE grid or `Configure`
//! sub-view left, `~38%` scrollable LANDING SITE / START SITUATION /
//! ILLUMINATION / EPOCH cards right), and a single flat `#1E7BB8`
//! `Launch Mission` button at bottom-right.

use std::path::PathBuf;
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::thread::JoinHandle;

use egui::{
    Align2, Color32, ColorImage, ComboBox, DragValue, FontId, Pos2, Rect, ScrollArea, Sense,
    Shape, Slider, Stroke, StrokeKind, TextEdit, TextureHandle, TextureOptions, Ui, UiBuilder,
    Vec2,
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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MapZoomMode {
    Wide,
    Site,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CustomizeTab {
    Overview,
    MassPropellant,
    Failures,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FailureTrigger {
    AtAltitudeM,
    AtTimeS,
}

impl FailureTrigger {
    fn label(self) -> &'static str {
        match self {
            FailureTrigger::AtAltitudeM => "At alt (m)",
            FailureTrigger::AtTimeS => "At T+ (s)",
        }
    }
}

#[derive(Debug, Clone)]
pub struct FailureConfig {
    pub name: &'static str,
    pub enabled: bool,
    pub trigger: FailureTrigger,
    pub value: f64,
}

fn default_failures() -> Vec<FailureConfig> {
    vec![
        FailureConfig {
            name: "Engine Gimbal Lock",
            enabled: false,
            trigger: FailureTrigger::AtAltitudeM,
            value: 2500.0,
        },
        FailureConfig {
            name: "TRN / Lidar Dropout",
            enabled: false,
            trigger: FailureTrigger::AtAltitudeM,
            value: 800.0,
        },
        FailureConfig {
            name: "IMU Drift Spike",
            enabled: false,
            trigger: FailureTrigger::AtTimeS,
            value: 120.0,
        },
        FailureConfig {
            name: "Star Tracker Sun Blind",
            enabled: false,
            trigger: FailureTrigger::AtTimeS,
            value: 45.0,
        },
        FailureConfig {
            name: "RCS Jet Failed Off",
            enabled: false,
            trigger: FailureTrigger::AtAltitudeM,
            value: 150.0,
        },
        FailureConfig {
            name: "Throttle Limited",
            enabled: false,
            trigger: FailureTrigger::AtAltitudeM,
            value: 1200.0,
        },
    ]
}

/// Curated lunar cartographic landmark (`Wide` 3D globe & `Site` 2D map).
#[derive(Clone, Copy)]
struct LunarLandmark {
    name: &'static str,
    lat_deg: f64,
    lon_deg: f64,
    /// `0` = major mare/ocean (shown widely), `1` = prominent crater/pole, `2` = Apollo/site.
    priority: u8,
    is_point: bool,
}

const LUNAR_LANDMARKS: &[LunarLandmark] = &[
    // Major maria
    LunarLandmark { name: "Oceanus Procellarum", lat_deg: 18.4, lon_deg: -57.4, priority: 0, is_point: false },
    LunarLandmark { name: "Mare Imbrium", lat_deg: 32.8, lon_deg: -15.6, priority: 0, is_point: false },
    LunarLandmark { name: "Mare Serenitatis", lat_deg: 28.0, lon_deg: 17.5, priority: 0, is_point: false },
    LunarLandmark { name: "Mare Tranquillitatis", lat_deg: 8.5, lon_deg: 31.4, priority: 0, is_point: false },
    LunarLandmark { name: "Mare Crisium", lat_deg: 17.0, lon_deg: 59.1, priority: 0, is_point: false },
    LunarLandmark { name: "Mare Foecunditatis", lat_deg: -7.8, lon_deg: 51.3, priority: 0, is_point: false },
    LunarLandmark { name: "Mare Nectaris", lat_deg: -15.2, lon_deg: 35.5, priority: 1, is_point: false },
    LunarLandmark { name: "Mare Nubium", lat_deg: -21.3, lon_deg: -16.6, priority: 0, is_point: false },
    LunarLandmark { name: "Mare Humorum", lat_deg: -24.4, lon_deg: -38.6, priority: 1, is_point: false },
    LunarLandmark { name: "Mare Cognitum", lat_deg: -10.5, lon_deg: -22.3, priority: 1, is_point: false },
    // Notable craters, swirls & pole
    LunarLandmark { name: "Reiner Gamma", lat_deg: 7.59, lon_deg: -58.73, priority: 1, is_point: true },
    LunarLandmark { name: "Tycho", lat_deg: -43.31, lon_deg: -11.36, priority: 1, is_point: true },
    LunarLandmark { name: "Copernicus", lat_deg: 9.62, lon_deg: -20.08, priority: 1, is_point: true },
    LunarLandmark { name: "Kepler", lat_deg: 8.12, lon_deg: -38.01, priority: 2, is_point: true },
    LunarLandmark { name: "Aristarchus", lat_deg: 23.73, lon_deg: -47.49, priority: 2, is_point: true },
    LunarLandmark { name: "Clavius", lat_deg: -58.4, lon_deg: -14.4, priority: 2, is_point: true },
    LunarLandmark { name: "Plato", lat_deg: 51.6, lon_deg: -9.3, priority: 2, is_point: true },
    LunarLandmark { name: "Grimaldi", lat_deg: -5.2, lon_deg: -68.6, priority: 2, is_point: true },
    LunarLandmark { name: "Shackleton", lat_deg: -89.67, lon_deg: 0.0, priority: 1, is_point: true },
    // Apollo landing sites
    LunarLandmark { name: "Apollo 11", lat_deg: 0.67, lon_deg: 23.47, priority: 2, is_point: true },
    LunarLandmark { name: "Apollo 12", lat_deg: -3.01, lon_deg: -23.42, priority: 2, is_point: true },
    LunarLandmark { name: "Apollo 14", lat_deg: -3.65, lon_deg: -17.47, priority: 2, is_point: true },
    LunarLandmark { name: "Apollo 15", lat_deg: 26.13, lon_deg: 3.63, priority: 2, is_point: true },
    LunarLandmark { name: "Apollo 16", lat_deg: -8.97, lon_deg: 15.50, priority: 2, is_point: true },
    LunarLandmark { name: "Apollo 17", lat_deg: 20.19, lon_deg: 30.77, priority: 2, is_point: true },
];

fn find_asset_path(candidates: &[String]) -> Option<PathBuf> {
    candidates.iter().find_map(|rel| {
        let p = PathBuf::from(rel);
        if p.is_file() {
            return Some(p);
        }
        for base in [PathBuf::from(".."), PathBuf::from("../..")] {
            let cand = base.join(rel);
            if cand.is_file() {
                return Some(cand);
            }
        }
        if let Ok(exe) = std::env::current_exe() {
            let mut cur = exe.parent();
            for _ in 0..5 {
                if let Some(dir) = cur {
                    let cand = dir.join(rel);
                    if cand.is_file() {
                        return Some(cand);
                    }
                    cur = dir.parent();
                } else {
                    break;
                }
            }
        }
        None
    })
}

fn decode_image_rgba(path: &PathBuf, max_w: u32, max_h: u32) -> Option<(u32, u32, Vec<u8>)> {
    let bytes = std::fs::read(path).ok()?;
    let decoded = image::load_from_memory(&bytes).ok()?;
    let rgba = decoded.to_rgba8();
    let resized = if rgba.width() > max_w || rgba.height() > max_h {
        let scale = (max_w as f32 / rgba.width().max(1) as f32)
            .min(max_h as f32 / rgba.height().max(1) as f32);
        let nw = ((rgba.width() as f32 * scale).round() as u32).max(1);
        let nh = ((rgba.height() as f32 * scale).round() as u32).max(1);
        image::imageops::resize(&rgba, nw, nh, image::imageops::FilterType::Triangle)
    } else {
        rgba
    };
    let (w, h) = (resized.width(), resized.height());
    Some((w, h, resized.into_raw()))
}

struct DecodedImage {
    width: u32,
    height: u32,
    rgba: Vec<u8>,
}

/// Non-blocking background image loader slot with optional synchronous preload.
struct AsyncTexture {
    spawned: bool,
    done: bool,
    rx: Option<Receiver<Option<DecodedImage>>>,
    worker: Option<JoinHandle<()>>,
    pending_img: Option<DecodedImage>,
    tex: Option<TextureHandle>,
    cache_key: String,
    candidates: Vec<String>,
    max_w: u32,
    max_h: u32,
}

impl AsyncTexture {
    fn new(
        cache_key: String,
        candidates: Vec<String>,
        max_w: u32,
        max_h: u32,
    ) -> Self {
        Self {
            spawned: false,
            done: false,
            rx: None,
            worker: None,
            pending_img: None,
            tex: None,
            cache_key,
            candidates,
            max_w,
            max_h,
        }
    }

    fn spawn(&mut self) {
        if self.spawned {
            return;
        }
        self.spawned = true;
        if let Some(path) = find_asset_path(&self.candidates) {
            let (tx, rx) = mpsc::channel();
            self.rx = Some(rx);
            let max_w = self.max_w;
            let max_h = self.max_h;
            self.worker = Some(std::thread::spawn(move || {
                let res = decode_image_rgba(&path, max_w, max_h).map(|(width, height, rgba)| {
                    DecodedImage {
                        width,
                        height,
                        rgba,
                    }
                });
                let _ = tx.send(res);
            }));
        } else {
            self.done = true;
        }
    }

    fn preload_blocking(&mut self) {
        if self.done {
            return;
        }
        if !self.spawned {
            self.spawned = true;
            if let Some(path) = find_asset_path(&self.candidates) {
                self.pending_img =
                    decode_image_rgba(&path, self.max_w, self.max_h).map(|(width, height, rgba)| {
                        DecodedImage {
                            width,
                            height,
                            rgba,
                        }
                    });
            }
            self.done = true;
            return;
        }
        if let Some(rx) = self.rx.take() {
            if let Ok(opt) = rx.recv() {
                self.pending_img = opt;
            }
        }
        if let Some(handle) = self.worker.take() {
            let _ = handle.join();
        }
        self.done = true;
    }

    fn poll(&mut self, ctx: &egui::Context) -> Option<TextureHandle> {
        self.spawn();
        if let Some(rx) = self.rx.as_ref() {
            match rx.try_recv() {
                Ok(opt) => {
                    self.pending_img = opt;
                    self.rx = None;
                    self.worker = None;
                    self.done = true;
                    ctx.request_repaint();
                }
                Err(TryRecvError::Disconnected) => {
                    self.rx = None;
                    self.worker = None;
                    self.done = true;
                    ctx.request_repaint();
                }
                Err(TryRecvError::Empty) => {
                    ctx.request_repaint();
                }
            }
        }
        if let Some(img) = self.pending_img.take() {
            let ci = ColorImage::from_rgba_unmultiplied(
                [img.width as usize, img.height as usize],
                &img.rgba,
            );
            self.tex = Some(ctx.load_texture(
                self.cache_key.clone(),
                ci,
                TextureOptions::LINEAR,
            ));
            ctx.request_repaint();
        }
        self.tex.clone()
    }

    fn is_ready(&self) -> bool {
        self.done
    }
}

/// Shared LRO WAC mosaic decoded once for both the 2D `Site` map and 3D `Wide` globe.
struct LunarMapAsset {
    spawned: bool,
    done: bool,
    rx: Option<Receiver<Option<DecodedImage>>>,
    worker: Option<JoinHandle<()>>,
    raw: Option<DecodedImage>,
    tex_2d: Option<TextureHandle>,
    tex_globe: Option<TextureHandle>,
    globe_cache_key: Option<(i32, i32, i32, i32, i32, bool, u32, u32)>,
}

impl LunarMapAsset {
    fn new() -> Self {
        Self {
            spawned: false,
            done: false,
            rx: None,
            worker: None,
            raw: None,
            tex_2d: None,
            tex_globe: None,
            globe_cache_key: None,
        }
    }

    fn spawn(&mut self) {
        if self.spawned {
            return;
        }
        self.spawned = true;
        let candidates = ["assets/lunar/global/wac_global_16ppd_0_360.png".to_owned()];
        if let Some(path) = find_asset_path(&candidates) {
            let (tx, rx) = mpsc::channel();
            self.rx = Some(rx);
            self.worker = Some(std::thread::spawn(move || {
                let res = decode_image_rgba(&path, 1024, 512).map(|(width, height, rgba)| {
                    DecodedImage {
                        width,
                        height,
                        rgba,
                    }
                });
                let _ = tx.send(res);
            }));
        } else {
            self.done = true;
        }
    }

    fn preload_blocking(&mut self) {
        if self.done {
            return;
        }
        if !self.spawned {
            self.spawned = true;
            let candidates = ["assets/lunar/global/wac_global_16ppd_0_360.png".to_owned()];
            if let Some(path) = find_asset_path(&candidates) {
                self.raw =
                    decode_image_rgba(&path, 1024, 512).map(|(width, height, rgba)| DecodedImage {
                        width,
                        height,
                        rgba,
                    });
            }
            self.done = true;
            return;
        }
        if let Some(rx) = self.rx.take() {
            if let Ok(opt) = rx.recv() {
                self.raw = opt;
            }
        }
        if let Some(handle) = self.worker.take() {
            let _ = handle.join();
        }
        self.done = true;
    }

    fn poll(&mut self, ctx: &egui::Context) {
        self.spawn();
        if let Some(rx) = self.rx.as_ref() {
            match rx.try_recv() {
                Ok(opt) => {
                    self.raw = opt;
                    self.rx = None;
                    self.worker = None;
                    self.done = true;
                    self.globe_cache_key = None;
                    ctx.request_repaint();
                }
                Err(TryRecvError::Disconnected) => {
                    self.rx = None;
                    self.worker = None;
                    self.done = true;
                    ctx.request_repaint();
                }
                Err(TryRecvError::Empty) => {
                    ctx.request_repaint();
                }
            }
        }
        if self.tex_2d.is_none() {
            if let Some(img) = self.raw.as_ref() {
                let ci = ColorImage::from_rgba_unmultiplied(
                    [img.width as usize, img.height as usize],
                    &img.rgba,
                );
                self.tex_2d = Some(ctx.load_texture(
                    "lunar_global_map_tex",
                    ci,
                    TextureOptions::LINEAR,
                ));
                ctx.request_repaint();
            }
        }
    }

    fn is_ready(&self) -> bool {
        self.done
    }

    /// Render or reuse a cached CPU ray-traced 3D Moon globe texture.
    #[allow(clippy::too_many_arguments)]
    fn get_or_render_globe(
        &mut self,
        ctx: &egui::Context,
        view_lat_deg: f64,
        view_lon_deg: f64,
        sun_lat_deg: f64,
        sun_lon_deg: f64,
        cam_dist_rm: f64,
        night_fill: bool,
        out_w: u32,
        out_h: u32,
    ) -> TextureHandle {
        let key = (
            (view_lat_deg * 4.0).round() as i32,
            (view_lon_deg * 4.0).round() as i32,
            (sun_lat_deg * 2.0).round() as i32,
            (sun_lon_deg * 2.0).round() as i32,
            (cam_dist_rm * 100.0).round() as i32,
            night_fill,
            out_w,
            out_h,
        );
        if self.globe_cache_key == Some(key) {
            if let Some(tex) = &self.tex_globe {
                return tex.clone();
            }
        }
        let ci = render_3d_moon_globe(
            self.raw.as_ref(),
            view_lat_deg,
            view_lon_deg,
            sun_lat_deg,
            sun_lon_deg,
            cam_dist_rm,
            night_fill,
            out_w,
            out_h,
        );
        let tex = match &mut self.tex_globe {
            Some(existing) => {
                existing.set(ci, TextureOptions::LINEAR);
                existing.clone()
            }
            None => {
                let t = ctx.load_texture("lunar_globe_3d_tex", ci, TextureOptions::LINEAR);
                self.tex_globe = Some(t.clone());
                t
            }
        };
        self.globe_cache_key = Some(key);
        tex
    }
}

/// Requested scroll target inside the right-hand configuration `ScrollArea`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RightScrollTarget {
    Top,
    StartSituation,
    EpochUtc,
}

pub struct MissionConfigState {
    pub vehicles: Vec<VehicleCatalogEntry>,
    pub sites: Vec<LandingSiteEntry>,
    pub presets: Vec<EpochPreset>,
    pub selected_vehicle_idx: usize,
    /// `None` means no preset landing site is selected.
    pub selected_site_idx: Option<usize>,
    /// Whether the pin is currently visible on the lunar map.
    pub manual_pin_active: bool,
    /// Manual or site-linked selenographic latitude (`-90..=90°`).
    pub manual_lat_deg: f64,
    /// Manual or site-linked selenographic longitude (`-180..=180°`).
    pub manual_lon_deg: f64,
    pub map_mode: MapZoomMode,
    pub map_center_lat: f64,
    pub map_center_lon: f64,
    /// Camera distance from Moon center in lunar radii (bounded 1.28..=5.5 R_moon).
    pub globe_cam_dist: f64,
    pub globe_cam_dist_target: f64,
    /// Soft headlight/ambient fill lifting the Moon's dark night side for easy crater selection.
    pub globe_night_fill: bool,
    /// Used by `--demo-tour` to visibly display the map right-click context menu.
    pub map_context_menu_demo: bool,
    map_ctx_coords: Option<(f64, f64)>,

    pub start_phase: StartPhase,
    pub orbital: OrbitalElements,
    pub orbital_advanced_open: bool,
    pub pending_right_scroll: Option<RightScrollTarget>,
    pending_right_scroll_frames: u8,

    /// Solar elevation angle in degrees (`-90.0..=90.0`).
    pub solar_elevation_deg: f32,
    pub illum_manual_override: bool,

    // Editable UTC epoch
    pub epoch_year: i32,
    pub epoch_month: u32,
    pub epoch_day: u32,
    pub epoch_hour: u32,
    pub epoch_minute: u32,

    // Configure sub-view state
    pub customize_open: bool,
    pub customize_tab: CustomizeTab,
    pub start_hot: bool,
    pub main_prop_pct: f32,
    pub rcs_prop_pct: f32,
    pub payload_override_kg: f64,
    pub cg_offset_m: [f64; 3],
    pub failures: Vec<FailureConfig>,
    pub realism_preset: sim::systems::RealismPreset,

    // Filters
    pub filter_class: String,
    pub filter_propulsion: String,
    pub filter_program: String,
    pub vehicle_search: String,
    pub site_search: String,
    pub site_sort: SiteSort,

    // Non-blocking texture caches
    backdrop_loaded: bool,
    backdrop_tex: Option<TextureHandle>,
    lunar_map: LunarMapAsset,
    vehicle_thumbs: Vec<AsyncTexture>,
}

impl Default for MissionConfigState {
    fn default() -> Self {
        Self::new()
    }
}

impl MissionConfigState {
    pub fn new() -> Self {
        let mut vehicles: Vec<VehicleCatalogEntry> = Vec::new();
        // Discover data-driven craft packages from `crafts/*/` first (visible crafts only).
        if let Ok(reg) = sim::craft::CraftRegistry::discover_default() {
            let mut discovered: Vec<&sim::craft::CraftPackage> = reg.visible_crafts();
            // Guarantee `nova_c` stays at index 0 and `nova_c_yocto` right beside it at index 1.
            discovered.sort_by_key(|p| {
                let prio = match p.manifest.id.as_str() {
                    "nova_c" => 0u8,
                    "nova_c_yocto" => 1u8,
                    _ => 2u8,
                };
                (prio, p.manifest.id.clone())
            });
            for pkg in discovered {
                vehicles.push(VehicleCatalogEntry::from_craft_package(pkg));
            }
        }
        // Append remaining catalog entries without duplicating any discovered craft package.
        for fallback in catalog_vehicles() {
            let dup = vehicles.iter().any(|v| {
                v.craft_id.is_some() && v.craft_id == fallback.craft_id
                    || v.manifest.id == fallback.manifest.id
            });
            if !dup {
                vehicles.push(fallback);
            }
        }
        // Rename "Apollo LM (Descent)" / "Apollo LM Descent" -> "Apollo LM" everywhere in UI.
        for v in &mut vehicles {
            if v.card_title.contains("Apollo LM") {
                v.card_title = "Apollo LM".to_owned();
            }
            if v.manifest.display_name.contains("Apollo LM") {
                v.manifest.display_name = "Apollo LM".to_owned();
            }
        }

        let sites = catalog_sites();
        let presets = epoch_presets();
        let init_payload = vehicles
            .first()
            .map(|v| v.manifest.payload_mass_kg)
            .unwrap_or(0.0);
        let (lat, lon) = sites
            .first()
            .map(|s| (s.latitude_deg, s.longitude_deg))
            .unwrap_or((0.0, 0.0));
        let vehicle_thumbs = vehicles
            .iter()
            .map(|entry| {
                let mut candidates = vec![entry.thumbnail_path.clone()];
                if let Some(cid) = entry.craft_id.as_deref() {
                    candidates.push(format!("crafts/{cid}/thumbnail.png"));
                }
                if entry.silhouette == VehicleSilhouette::NovaC {
                    candidates.push("docs/refs/im3_gold_front.png".to_owned());
                }
                AsyncTexture::new(
                    format!("vehicle_thumb_{}", entry.manifest.id),
                    candidates,
                    640,
                    640,
                )
            })
            .collect();

        let mut state = Self {
            vehicles,
            sites,
            presets,
            selected_vehicle_idx: 0,
            selected_site_idx: Some(0), // Reiner Gamma
            manual_pin_active: true,
            manual_lat_deg: lat,
            manual_lon_deg: lon,
            map_mode: MapZoomMode::Wide,
            map_center_lat: 5.0,
            map_center_lon: -18.0,
            globe_cam_dist: 2.65,
            globe_cam_dist_target: 2.65,
            globe_night_fill: false,
            map_context_menu_demo: false,
            map_ctx_coords: None,
            start_phase: StartPhase::Pdi15km,
            orbital: OrbitalElements::default(),
            orbital_advanced_open: false,
            pending_right_scroll: None,
            pending_right_scroll_frames: 0,
            solar_elevation_deg: 8.4_f32,
            illum_manual_override: false,
            epoch_year: 2026,
            epoch_month: 3,
            epoch_day: 14,
            epoch_hour: 4,
            epoch_minute: 12,
            customize_open: false,
            customize_tab: CustomizeTab::Overview,
            start_hot: true,
            main_prop_pct: 100.0_f32,
            rcs_prop_pct: 100.0_f32,
            payload_override_kg: init_payload,
            cg_offset_m: [0.0, 0.0, 0.12],
            failures: default_failures(),
            realism_preset: sim::systems::RealismPreset::Realistic,
            filter_class: "All Classes".to_owned(),
            filter_propulsion: "All Propulsion".to_owned(),
            filter_program: "All Programs".to_owned(),
            vehicle_search: String::new(),
            site_search: String::new(),
            site_sort: SiteSort::Id,
            backdrop_loaded: false,
            backdrop_tex: None,
            lunar_map: LunarMapAsset::new(),
            vehicle_thumbs,
        };
        state.recompute_solar_elevation();
        state
    }

    /// Start background decoding of the LRO WAC global map and vehicle thumbnails immediately.
    pub fn kick_off_preload(&mut self) {
        self.lunar_map.spawn();
        for thumb in &mut self.vehicle_thumbs {
            thumb.spawn();
        }
    }

    /// Synchronously ensure map & vehicle thumbnails are decoded (used for CI screenshot flags).
    pub fn preload_blocking(&mut self) {
        self.lunar_map.preload_blocking();
        for thumb in &mut self.vehicle_thumbs {
            thumb.preload_blocking();
        }
    }

    /// Poll background asset decodes and upload finished textures to GPU immediately.
    pub fn poll_preload(&mut self, ctx: &egui::Context) {
        self.lunar_map.poll(ctx);
        for thumb in &mut self.vehicle_thumbs {
            let _ = thumb.poll(ctx);
        }
    }

    /// True once both the lunar global mosaic and vehicle thumbnail threads have completed.
    pub fn assets_ready(&self) -> bool {
        self.lunar_map.is_ready() && self.vehicle_thumbs.iter().all(AsyncTexture::is_ready)
    }

    pub fn select_vehicle(&mut self, idx: usize) {
        let clamped = idx.min(self.vehicles.len().saturating_sub(1));
        self.selected_vehicle_idx = clamped;
        if let Some(entry) = self.vehicles.get(clamped) {
            self.payload_override_kg = entry.manifest.payload_mass_kg;
            self.main_prop_pct = 100.0_f32;
            self.rcs_prop_pct = 100.0_f32;
        }
    }

    /// Select a craft by its `crafts/<craft_id>/` identifier (fallback to index 0).
    pub fn select_craft_by_id(&mut self, craft_id: &str) {
        if let Some(idx) = self.vehicles.iter().position(|v| {
            v.craft_id.as_deref() == Some(craft_id) || v.manifest.id == craft_id
        }) {
            self.select_vehicle(idx);
        }
    }

    /// Active craft folder ID for `CraftRegistry` lookup (defaults to `"nova_c"`).
    pub fn selected_craft_id(&self) -> String {
        let idx = self
            .selected_vehicle_idx
            .min(self.vehicles.len().saturating_sub(1));
        self.vehicles
            .get(idx)
            .and_then(|v| v.craft_id.clone())
            .unwrap_or_else(|| "nova_c".to_owned())
    }

    pub fn select_site(&mut self, idx: usize) {
        if let Some(s) = self.sites.get(idx) {
            self.selected_site_idx = Some(idx);
            self.manual_pin_active = true;
            self.manual_lat_deg = s.latitude_deg;
            self.manual_lon_deg = s.longitude_deg;
            self.map_center_lat = s.latitude_deg;
            self.map_center_lon = s.longitude_deg;
            self.recompute_solar_elevation();
        }
    }

    pub fn selected_vehicle(&self) -> VehicleManifest {
        let idx = self
            .selected_vehicle_idx
            .min(self.vehicles.len().saturating_sub(1));
        let mut m = self.vehicles[idx].manifest.clone();
        m.propellant_mass_kg *= (self.main_prop_pct.clamp(0.0, 100.0) / 100.0) as f64;
        m.payload_mass_kg = self.payload_override_kg.max(0.0);
        m
    }

    pub fn current_propellant_kg(&self) -> f64 {
        let idx = self
            .selected_vehicle_idx
            .min(self.vehicles.len().saturating_sub(1));
        let base = self.vehicles[idx].manifest.propellant_mass_kg;
        base * (self.main_prop_pct.clamp(0.0, 100.0) / 100.0) as f64
    }

    pub fn current_wet_mass_kg(&self) -> f64 {
        let idx = self
            .selected_vehicle_idx
            .min(self.vehicles.len().saturating_sub(1));
        let dry = self.vehicles[idx].manifest.dry_mass_kg;
        dry + self.payload_override_kg.max(0.0) + self.current_propellant_kg()
    }

    pub fn current_delta_v_mps(&self) -> f64 {
        const G0: f64 = 9.80665;
        let idx = self
            .selected_vehicle_idx
            .min(self.vehicles.len().saturating_sub(1));
        let entry = &self.vehicles[idx];
        let m_dry = (entry.manifest.dry_mass_kg + self.payload_override_kg.max(0.0)).max(1.0);
        let m_wet = m_dry + self.current_propellant_kg().max(0.0);
        G0 * entry.manifest.nozzle_isp_s * (m_wet / m_dry).ln()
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

    pub fn request_right_scroll(&mut self, target: RightScrollTarget) {
        self.pending_right_scroll = Some(target);
        self.pending_right_scroll_frames = 2;
    }

    pub fn apply_preset_index(&mut self, idx: usize) {
        if let Some(p) = self.presets.get(idx).copied() {
            self.apply_preset(p);
        }
    }

    /// Subsolar selenographic `(lat_deg, lon_deg)` derived from the current `EPOCH / UTC`.
    fn subsolar_lat_lon_from_epoch(&self) -> (f64, f64) {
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
        let subsolar_lon = wrap_lon_180(180.0 - phase * 360.0);

        // Approximate subsolar selenographic latitude (±1.5424° lunar obliquity to the ecliptic).
        let days_j2000 = jd - 2_451_545.0;
        let omega_deg = (125.04452 - 0.052_953_764_8 * days_j2000).rem_euclid(360.0);
        let sun_ecl_lon = (280.460 + 0.985_647_4 * days_j2000).rem_euclid(360.0);
        let subsolar_lat = 1.5424 * (sun_ecl_lon - omega_deg).to_radians().sin();
        (subsolar_lat, subsolar_lon)
    }

    /// Subsolar `(lat, lon)` used for lighting the 3D orbital Moon globe.
    fn globe_sun_lat_lon(&self) -> (f64, f64) {
        if self.illum_manual_override {
            // Sweep the terminator relative to the active pin when Manual Override is enabled.
            let elev = (self.solar_elevation_deg as f64).clamp(-89.0, 89.0);
            let subsolar_lon = wrap_lon_180(self.manual_lon_deg - (90.0 - elev));
            (self.manual_lat_deg * 0.25, subsolar_lon)
        } else {
            self.subsolar_lat_lon_from_epoch()
        }
    }

    /// Recompute solar elevation at the active coordinates from the true subsolar point.
    pub fn recompute_solar_elevation(&mut self) {
        if self.illum_manual_override {
            return;
        }
        let (subsolar_lat, subsolar_lon) = self.subsolar_lat_lon_from_epoch();
        let lat_r = self.manual_lat_deg.to_radians();
        let slat_r = subsolar_lat.to_radians();
        let dlon_r = (self.manual_lon_deg - subsolar_lon).to_radians();
        let sin_elev = (lat_r.sin() * slat_r.sin() + lat_r.cos() * slat_r.cos() * dlon_r.cos())
            .clamp(-1.0, 1.0);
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

    pub fn current_epoch_jd(&self) -> f64 {
        sim::ephemeris::julian_day_utc(
            self.epoch_year,
            self.epoch_month,
            self.epoch_day,
            self.epoch_hour,
            self.epoch_minute,
            0.0,
        )
    }

    pub fn set_epoch_from_jd(&mut self, jd_utc: f64) {
        // Meeus Julian Date -> Gregorian calendar UTC (exact for 1900..2199).
        let jd = jd_utc + 0.5;
        let z = jd.floor() as i64;
        let f = jd - (z as f64);
        let a = if z < 2_299_161 {
            z
        } else {
            let alpha = (((z as f64) - 1_867_216.25) / 36_524.25).floor() as i64;
            z + 1 + alpha - alpha / 4
        };
        let b = a + 1524;
        let c = (((b as f64) - 122.1) / 365.25).floor() as i64;
        let d = (365.25 * (c as f64)).floor() as i64;
        let e = (((b - d) as f64) / 30.6001).floor() as i64;
        let day = (b - d - (30.6001 * (e as f64)).floor() as i64) as u32;
        let month = if e < 14 { (e - 1) as u32 } else { (e - 13) as u32 };
        let year = if month > 2 { (c - 4716) as i32 } else { (c - 4715) as i32 };
        let total_mins = (f * 1440.0).round() as u32;
        let hour = (total_mins / 60).min(23);
        let minute = total_mins % 60;
        self.epoch_year = year.clamp(1959, 2100);
        self.epoch_month = month.clamp(1, 12);
        self.epoch_day = day.clamp(1, 31);
        self.epoch_hour = hour;
        self.epoch_minute = minute;
        self.illum_manual_override = false;
        self.recompute_solar_elevation();
    }

    pub fn apply_epoch_now(&mut self) {
        let unix_s = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_secs_f64())
            .unwrap_or(1_773_461_520.0);
        self.set_epoch_from_jd(2_440_587.5 + unix_s / 86_400.0);
    }

    pub fn apply_epoch_artemis_ii(&mut self) {
        self.epoch_year = 2026;
        self.epoch_month = 4;
        self.epoch_day = 6;
        self.epoch_hour = 18;
        self.epoch_minute = 0;
        self.illum_manual_override = false;
        self.recompute_solar_elevation();
    }

    /// Search one lunar synodic cycle from the current JD for local Dawn / Noon / Dusk / Night / Full Earth.
    pub fn apply_epoch_quick_search(&mut self, mode: &str) {
        let base_jd = self.current_epoch_jd();
        let lat_r = self.manual_lat_deg.to_radians();
        let lon_r = self.manual_lon_deg.to_radians();
        let site_up = [
            lat_r.cos() * lon_r.cos(),
            lat_r.sin(),
            lat_r.cos() * lon_r.sin(),
        ];
        let mut best_jd = base_jd;
        let mut best_score = f64::NEG_INFINITY;
        let steps = 296; // ~2.4 h resolution across 29.53 d
        let mut prev_elev = None;
        for i in 0..=steps {
            let jd = base_jd + (i as f64 / steps as f64) * 29.5306;
            let sky = sim::ephemeris::lunar_sky(jd);
            let dot = (sky.sun_dir[0] * site_up[0]
                + sky.sun_dir[1] * site_up[1]
                + sky.sun_dir[2] * site_up[2])
                .clamp(-1.0, 1.0);
            let elev_deg = dot.asin().to_degrees();
            let rising = prev_elev.map(|p| elev_deg >= p).unwrap_or(true);
            prev_elev = Some(elev_deg);
            let score = match mode {
                "dawn" => {
                    if rising {
                        -(elev_deg - 12.0).abs()
                    } else {
                        -1_000.0 - (elev_deg - 12.0).abs()
                    }
                }
                "noon" => elev_deg,
                "dusk" => {
                    if !rising {
                        -(elev_deg - 12.0).abs()
                    } else {
                        -1_000.0 - (elev_deg - 12.0).abs()
                    }
                }
                "night" => -elev_deg,
                "full_earth" => sky.earth_illuminated_fraction,
                _ => elev_deg,
            };
            if score > best_score {
                best_score = score;
                best_jd = jd;
            }
        }
        self.set_epoch_from_jd(best_jd);
    }

    pub fn epoch_utc_string(&self) -> String {
        format!(
            "{:04}-{:02}-{:02} {:02}:{:02} UTC",
            self.epoch_year, self.epoch_month, self.epoch_day, self.epoch_hour, self.epoch_minute
        )
    }

    pub fn lunar_solar_time_string(&self) -> String {
        let jd = self.current_epoch_jd();
        let sky = sim::ephemeris::lunar_sky(jd);
        const SYNODIC_DAYS: f64 = 29.530_588_853;
        const REF_NEW_MOON_JD: f64 = 2_451_550.259_72;
        let phase = ((jd - REF_NEW_MOON_JD) / SYNODIC_DAYS).rem_euclid(1.0);
        let subsolar_lon = 180.0 - phase * 360.0;
        let lst_hours = (12.0 + (self.manual_lon_deg - subsolar_lon) / 15.0).rem_euclid(24.0);
        let h = lst_hours.floor() as u32;
        let m = ((lst_hours - h as f64) * 60.0).round() as u32 % 60;
        let moon_pct = (sky.moon_illuminated_fraction * 100.0).round();
        let earth_pct = (sky.earth_illuminated_fraction * 100.0).round();
        format!(
            "LST {h:02}:{m:02} · Moon {moon_pct:.0}% ({}) · Earth {earth_pct:.0}% ({})",
            sky.moon_phase_name(),
            sky.earth_phase_name(),
        )
    }

    /// Preview currently visible DSN ground station for the selected site and UTC epoch.
    pub fn dsn_visibility_preview(&self) -> (String, bool) {
        let jd = self.current_epoch_jd();
        let sky = sim::ephemeris::lunar_sky(jd);
        let lat_r = self.manual_lat_deg.to_radians();
        let lon_r = self.manual_lon_deg.to_radians();
        let r = sim::constants::MOON_RADIUS_M + 100_000.0;
        let pos_mci = [
            r * lat_r.cos() * lon_r.cos(),
            r * lat_r.sin(),
            r * lat_r.cos() * lon_r.sin(),
        ];
        // Nearside vs farside quick lunar-horizon check at selected site altitude.
        let earth_dir = glam::DVec3::from_array(sky.earth_dir);
        let site_up = glam::DVec3::from_array(pos_mci).normalize();
        if site_up.dot(earth_dir) < -0.15 {
            return ("DSN: LUNAR OCCULTED (Far Side)".to_owned(), false);
        }
        let dsn_eval = sim::systems::dsn::select_best_station_with_sky(
            &sky,
            pos_mci,
            sim::systems::dsn::CommBand::X,
            10.0,
            24.0,
            0.0,
            false,
            "",
        );
        if let Some(st) = dsn_eval {
            (
                format!(
                    "DSN: {} ({}, {:.0}m) · el {:.1}° · margin {:+.1} dB",
                    st.id, st.complex, st.dish_diameter_m, st.elevation_deg, st.link_margin_db
                ),
                true,
            )
        } else {
            ("DSN: NO STATION ABOVE MASK".to_owned(), false)
        }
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
                if self.manual_pin_active {
                    "Custom Target".to_owned()
                } else {
                    "No Target".to_owned()
                },
                format!(
                    "{:.4}°{} {:.4}°{}",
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
            StartPhase::SpawnInOrbit => self.orbital.periapsis_alt_km,
            other => other.altitude_km(),
        };
        let base_jd = utc_to_julian_date(
            self.epoch_year,
            self.epoch_month,
            self.epoch_day,
            self.epoch_hour,
            self.epoch_minute,
        );
        let resolved_jd = if self.illum_manual_override {
            sim::ephemeris::find_epoch_for_site_sun_elev_deg(
                base_jd,
                self.manual_lat_deg,
                self.manual_lon_deg.rem_euclid(360.0),
                self.solar_elevation_deg as f64,
            )
        } else {
            base_jd
        };
        ScenarioManifest {
            id: format!("{id_prefix}-{phase_id}"),
            display_name: format!("{site_name} · {}", self.start_phase.short_label()),
            target_site,
            latitude_deg: self.manual_lat_deg,
            longitude_deg: self.manual_lon_deg,
            epoch_utc: sim::ephemeris::format_jd_utc(resolved_jd),
            epoch_jd_utc: Some(resolved_jd),
            illum_manual_override: self.illum_manual_override,
            solar_elevation_deg: self.solar_elevation_deg as f64,
            starting_altitude_km: start_alt_km,
            lighting_summary: self.lighting_summary(),
            start_phase_id: phase_id.to_owned(),
            apoapsis_alt_km: self.orbital.apoapsis_alt_km,
            periapsis_alt_km: self.orbital.periapsis_alt_km,
            inclination_deg: self.orbital.inclination_deg,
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

    fn poll_vehicle_thumb(&mut self, ctx: &egui::Context, idx: usize) -> Option<TextureHandle> {
        self.vehicle_thumbs.get_mut(idx)?.poll(ctx)
    }
}

fn vehicle_manufacturer(entry: &VehicleCatalogEntry) -> &'static str {
    match entry.silhouette {
        VehicleSilhouette::NovaC => "Intuitive Machines",
        VehicleSilhouette::ApolloLm => "Grumman Aerospace",
        VehicleSilhouette::BlueMoon => "Blue Origin",
        VehicleSilhouette::Griffin => "Astrobotic Technology",
        VehicleSilhouette::HakutoR => "ispace",
        VehicleSilhouette::Slim => "JAXA / Mitsubishi Electric",
    }
}

/// Wrap any longitude in degrees to `[-180, 180]`.
fn wrap_lon_180(lon: f64) -> f64 {
    let mut w = (lon + 180.0).rem_euclid(360.0) - 180.0;
    if w <= -180.0 {
        w += 360.0;
    }
    w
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

    // Poll preloaded assets right away so textures are ready on frame 1.
    state.poll_preload(ui.ctx());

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

    // ── Two-column content area (~62% left, ~38% right, 12 px gutter) ─────────
    let pad = 14.0_f32;
    let gutter = 12.0_f32;
    let bot_btn_space = 50.0_f32;
    let content = Rect::from_min_max(
        Pos2::new(rect.left() + pad, top_bar.bottom() + pad),
        Pos2::new(rect.right() - pad, rect.bottom() - bot_btn_space),
    );
    let left_w = ((content.width() - gutter) * 0.62_f32).floor().max(120.0_f32);
    let left_rect = Rect::from_min_size(content.min, Vec2::new(left_w, content.height().max(120.0_f32)));
    let right_rect = Rect::from_min_max(
        Pos2::new(left_rect.right() + gutter, content.top()),
        content.right_bottom(),
    );

    // Left column: VEHICLE grid OR X-Plane-inspired Configure sub-view
    if state.customize_open {
        draw_customize_panel(ui, left_rect, state);
    } else {
        draw_vehicle_panel(ui, left_rect, state);
    }

    // Right column: scrollable stack of LANDING SITE, START SITUATION, ILLUMINATION, EPOCH / UTC
    let scroll_target = state.pending_right_scroll;
    ui.scope_builder(UiBuilder::new().max_rect(right_rect), |ui| {
        ScrollArea::vertical()
            .id_salt("cfg_right_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                ui.spacing_mut().item_spacing.y = 10.0_f32;
                let site_rect = ui.scope(|ui| draw_site_card(ui, state)).response.rect;
                let situation_rect = ui.scope(|ui| draw_situation_card(ui, state)).response.rect;
                draw_illumination_card(ui, state);
                let epoch_rect = ui.scope(|ui| draw_epoch_card(ui, state)).response.rect;
                draw_realism_card(ui, state);

                match scroll_target {
                    Some(RightScrollTarget::Top) => {
                        ui.scroll_to_rect(site_rect, Some(egui::Align::TOP));
                    }
                    Some(RightScrollTarget::StartSituation) => {
                        ui.scroll_to_rect(situation_rect, Some(egui::Align::TOP));
                    }
                    Some(RightScrollTarget::EpochUtc) => {
                        ui.scroll_to_rect(epoch_rect, Some(egui::Align::BOTTOM));
                    }
                    None => {}
                }
            });
    });
    if scroll_target.is_some() && state.pending_right_scroll == scroll_target {
        if state.pending_right_scroll_frames > 1 {
            state.pending_right_scroll_frames -= 1;
            ui.ctx().request_repaint();
        } else {
            state.pending_right_scroll = None;
            state.pending_right_scroll_frames = 0;
        }
    }

    // ── Clean bottom-right Launch Mission button ──────────────────────────────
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
                let card_h = 160.0_f32;

                let mut pending_select: Option<usize> = None;
                let mut pending_customize: Option<usize> = None;

                for row in filtered.chunks(cols) {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = card_gap;
                        for &idx in row {
                            let selected = state.selected_vehicle_idx == idx;
                            let thumb = state.poll_vehicle_thumb(&ctx, idx);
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

                            // Title + locked pre-launch Flight Computer architecture badge.
                            cp.text(
                                Pos2::new(card_rect.left() + 10.0_f32, card_rect.top() + 8.0_f32),
                                Align2::LEFT_TOP,
                                &entry.card_title,
                                FontId::proportional(12.5_f32),
                                TEXT_PRIMARY,
                            );
                            let fc_col = if entry.flight_computer_short.contains("YOCTO") {
                                Color32::from_rgb(132, 206, 242)
                            } else if entry.flight_computer_short.contains("AGC") {
                                Color32::from_rgb(230, 178, 92)
                            } else {
                                ACCENT_SOFT
                            };
                            cp.text(
                                Pos2::new(card_rect.right() - 10.0_f32, card_rect.top() + 10.0_f32),
                                Align2::RIGHT_TOP,
                                &entry.flight_computer_short,
                                FontId::monospace(8.5_f32),
                                fc_col,
                            );

                            // Real 3D model render thumbnail when available, else minimal orthographic placeholder.
                            let art_rect = Rect::from_min_max(
                                Pos2::new(card_rect.left() + 10.0_f32, card_rect.top() + 28.0_f32),
                                Pos2::new(card_rect.right() - 10.0_f32, card_rect.bottom() - 42.0_f32),
                            );
                            if let Some(tex) = thumb.as_ref() {
                                paint_contain_texture(&cp, art_rect, tex);
                            } else {
                                paint_lander_silhouette(&cp, art_rect, entry.silhouette, selected);
                            }

                            // Chemical propulsion + starting delta-V + locked FCC / power summary at bottom-left.
                            let dv = entry.starting_delta_v_mps().max(0.0).round() as u64;
                            let text_right = if selected {
                                (card_rect.right() - 84.0_f32).max(card_rect.left() + 60.0_f32)
                            } else {
                                card_rect.right() - 10.0_f32
                            };
                            let text_clip = Rect::from_min_max(
                                Pos2::new(card_rect.left() + 8.0_f32, card_rect.bottom() - 40.0_f32),
                                Pos2::new(text_right, card_rect.bottom() - 4.0_f32),
                            );
                            let tp = ui.painter_at(text_clip);
                            let pkg_line = if entry.model_path.is_empty() {
                                format!("FCC: {}", entry.flight_computer_label)
                            } else {
                                format!(
                                    "{} · {}tex {}jnt {}hw",
                                    entry.model_path.trim_end_matches('/'),
                                    entry.texture_count,
                                    entry.rigging_joint_count,
                                    entry.hardware_node_count
                                )
                            };
                            tp.text(
                                Pos2::new(card_rect.left() + 10.0_f32, card_rect.bottom() - 22.0_f32),
                                Align2::LEFT_BOTTOM,
                                format!("{} · ΔV {} m/s · {} RCS", entry.propulsion, format_thousands(dv), entry.rcs_count),
                                FontId::monospace(8.5_f32),
                                TEXT_MUTED,
                            );
                            tp.text(
                                Pos2::new(card_rect.left() + 10.0_f32, card_rect.bottom() - 9.0_f32),
                                Align2::LEFT_BOTTOM,
                                pkg_line,
                                FontId::monospace(9.0_f32),
                                Color32::from_rgb(138, 152, 168),
                            );

                            // Explicit bottom-right `Configure` button on selected craft card.
                            let mut configure_clicked = false;
                            if selected {
                                let cfg_btn = Rect::from_min_size(
                                    Pos2::new(card_rect.right() - 78.0_f32, card_rect.bottom() - 28.0_f32),
                                    Vec2::new(68.0_f32, 20.0_f32),
                                );
                                let cfg_resp = ui.interact(
                                    cfg_btn,
                                    ui.id().with(("cfg_open_customize", idx)),
                                    Sense::click(),
                                );
                                cp.rect_filled(
                                    cfg_btn,
                                    RADIUS,
                                    if cfg_resp.hovered() { ACCENT_HOVER } else { ACCENT },
                                );
                                cp.text(
                                    cfg_btn.center(),
                                    Align2::CENTER_CENTER,
                                    "Configure",
                                    FontId::proportional(10.0_f32),
                                    TEXT_PRIMARY,
                                );
                                if cfg_resp.clicked() {
                                    configure_clicked = true;
                                    pending_customize = Some(idx);
                                }
                            }

                            if !configure_clicked && resp.clicked() {
                                pending_select = Some(idx);
                            }
                        }
                    });
                    ui.add_space(card_gap);
                }

                if let Some(idx) = pending_customize {
                    state.select_vehicle(idx);
                    state.customize_open = true;
                    state.customize_tab = CustomizeTab::Overview;
                } else if let Some(idx) = pending_select {
                    state.select_vehicle(idx);
                }
            });
    });
}

fn draw_customize_panel(ui: &mut Ui, rect: Rect, state: &mut MissionConfigState) {
    let painter = ui.painter_at(rect);
    draw_panel_chrome(&painter, rect, "VEHICLE");

    let idx = state
        .selected_vehicle_idx
        .min(state.vehicles.len().saturating_sub(1));
    let thumb = state.poll_vehicle_thumb(ui.ctx(), idx);

    let bot_bar_h = 44.0_f32;
    let body_rect = Rect::from_min_max(
        Pos2::new(rect.left() + 14.0_f32, rect.top() + 34.0_f32),
        Pos2::new(rect.right() - 14.0_f32, rect.bottom() - bot_bar_h - 6.0_f32),
    );
    let bot_rect = Rect::from_min_max(
        Pos2::new(rect.left() + 1.0_f32, rect.bottom() - bot_bar_h),
        Pos2::new(rect.right() - 1.0_f32, rect.bottom() - 1.0_f32),
    );

    let bp = ui.painter_at(bot_rect);
    bp.rect_filled(bot_rect, 0.0_f32, PANEL_BG_DARK);
    bp.line_segment(
        [bot_rect.left_top(), bot_rect.right_top()],
        Stroke::new(1.0_f32, HAIRLINE),
    );

    ui.scope_builder(UiBuilder::new().max_rect(body_rect), |ui| {
        ui.horizontal(|ui| {
            let back_btn = egui::Button::new(
                egui::RichText::new("< Back to List")
                    .size(11.0_f32)
                    .color(TEXT_PRIMARY),
            )
            .fill(CARD_BG)
            .stroke(Stroke::new(1.0_f32, HAIRLINE))
            .corner_radius(RADIUS);
            if ui.add(back_btn).clicked() {
                state.customize_open = false;
            }
            ui.add_space(10.0_f32);
            let title = state.vehicles[idx].card_title.to_uppercase();
            ui.label(
                egui::RichText::new(title)
                    .size(15.5_f32)
                    .strong()
                    .color(TEXT_PRIMARY),
            );
            if state.customize_tab != CustomizeTab::Overview {
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let ov_btn = egui::Button::new(
                        egui::RichText::new("Overview")
                            .size(10.5_f32)
                            .color(TEXT_PRIMARY),
                    )
                    .fill(CARD_BG)
                    .stroke(Stroke::new(1.0_f32, HAIRLINE))
                    .corner_radius(RADIUS);
                    if ui.add(ov_btn).clicked() {
                        state.customize_tab = CustomizeTab::Overview;
                    }
                });
            }
        });

        ui.add_space(8.0_f32);

        match state.customize_tab {
            CustomizeTab::Overview => {
                let entry = &state.vehicles[idx];
                let preview_h = (ui.available_height() * 0.52_f32).clamp(140.0_f32, 260.0_f32);
                let (art_rect, _) = ui.allocate_exact_size(
                    Vec2::new(ui.available_width(), preview_h),
                    Sense::hover(),
                );
                let ap = ui.painter_at(art_rect);
                ap.rect_filled(art_rect, RADIUS, Color32::from_rgba_unmultiplied(10, 14, 19, 175));
                ap.rect_stroke(art_rect, RADIUS, Stroke::new(1.0_f32, HAIRLINE), StrokeKind::Inside);

                let inner_art = art_rect.shrink(14.0_f32);
                if let Some(tex) = thumb.as_ref() {
                    paint_contain_texture(&ap, inner_art, tex);
                } else {
                    paint_lander_silhouette(&ap, inner_art, entry.silhouette, true);
                }

                ui.add_space(12.0_f32);

                let dv_live = state.current_delta_v_mps().max(0.0).round() as u64;
                let wet_kg = state.current_wet_mass_kg().round() as u64;
                egui::Grid::new("cfg_cust_specs")
                    .num_columns(2)
                    .spacing([28.0_f32, 6.0_f32])
                    .show(ui, |ui| {
                        spec_row(ui, "CLASS", &entry.vehicle_class);
                        spec_row(ui, "MANUFACTURER", vehicle_manufacturer(entry));
                        spec_row(ui, "PROPULSION", &entry.propulsion);
                        spec_row(
                            ui,
                            "DRY MASS",
                            &format!("{} kg", format_thousands(entry.manifest.dry_mass_kg.round() as u64)),
                        );
                        spec_row(
                            ui,
                            "WET MASS",
                            &format!("{} kg", format_thousands(wet_kg)),
                        );
                        spec_row(
                            ui,
                            "STARTING ΔV",
                            &format!("{} m/s", format_thousands(dv_live)),
                        );
                        spec_row(
                            ui,
                            "THRUST / ISP",
                            &format!(
                                "{} N  ·  {:.0} s",
                                format_thousands(entry.manifest.main_engine_thrust_n.round() as u64),
                                entry.manifest.nozzle_isp_s
                            ),
                        );
                        spec_row(
                            ui,
                            "RCS / SYSTEMS",
                            &format!("{} thrusters  ·  {}", entry.rcs_count, entry.power_comms_summary),
                        );
                        spec_row(ui, "DEFAULT REALISM", &entry.realism_default);
                        if !entry.model_path.is_empty() {
                            spec_row(ui, "MODEL PATH", &entry.model_path);
                            spec_row(
                                ui,
                                "PACKAGE",
                                &format!(
                                    "{} tex · {} joints · {} hw nodes",
                                    entry.texture_count,
                                    entry.rigging_joint_count,
                                    entry.hardware_node_count
                                ),
                            );
                        }
                    });
            }
            CustomizeTab::MassPropellant => {
                ui.label(
                    egui::RichText::new("MASS, CG & PROPELLANT")
                        .monospace()
                        .size(11.0_f32)
                        .color(TEXT_MUTED),
                );
                ui.add_space(10.0_f32);

                let max_payload = (state.vehicles[idx].manifest.payload_mass_kg * 2.5).max(500.0);
                egui::Grid::new("cfg_mass_grid")
                    .num_columns(2)
                    .spacing([20.0_f32, 10.0_f32])
                    .show(ui, |ui| {
                        ui.label(egui::RichText::new("Main Propellant").size(11.5_f32).color(TEXT_MUTED));
                        ui.add(
                            Slider::new(&mut state.main_prop_pct, 0.0_f32..=100.0_f32)
                                .suffix("%")
                                .fixed_decimals(1),
                        );
                        ui.end_row();

                        let rcs_cfg_lbl = state
                            .vehicles
                            .get(state.selected_vehicle_idx)
                            .map(|v| format!("{} RCS", v.rcs_species))
                            .unwrap_or_else(|| "GHe RCS".to_owned());
                        ui.label(egui::RichText::new(rcs_cfg_lbl).size(11.5_f32).color(TEXT_MUTED));
                        ui.add(
                            Slider::new(&mut state.rcs_prop_pct, 0.0_f32..=100.0_f32)
                                .suffix("%")
                                .fixed_decimals(1),
                        );
                        ui.end_row();

                        ui.label(egui::RichText::new("Payload Mass").size(11.5_f32).color(TEXT_MUTED));
                        ui.add(
                            Slider::new(&mut state.payload_override_kg, 0.0..=max_payload)
                                .suffix(" kg")
                                .fixed_decimals(0),
                        );
                        ui.end_row();

                        ui.label(egui::RichText::new("CG Offset (m)").size(11.5_f32).color(TEXT_MUTED));
                        ui.horizontal(|ui| {
                            for (axis, val) in ["X", "Y", "Z"].iter().zip(state.cg_offset_m.iter_mut()) {
                                ui.label(egui::RichText::new(*axis).monospace().size(10.0_f32).color(TEXT_MUTED));
                                ui.add_sized(
                                    [68.0_f32, 20.0_f32],
                                    DragValue::new(val)
                                        .speed(0.01)
                                        .range(-1.5..=1.5)
                                        .fixed_decimals(2),
                                );
                            }
                        });
                        ui.end_row();
                    });

                ui.add_space(18.0_f32);
                let frame = egui::Frame::NONE
                    .fill(PANEL_BG_DARK)
                    .stroke(Stroke::new(1.0_f32, HAIRLINE))
                    .corner_radius(RADIUS)
                    .inner_margin(egui::Margin::symmetric(14, 10));
                frame.show(ui, |ui| {
                    egui::Grid::new("cfg_mass_readout")
                        .num_columns(2)
                        .spacing([28.0_f32, 6.0_f32])
                        .show(ui, |ui| {
                            spec_row(
                                ui,
                                "PROPELLANT MASS",
                                &format!("{} kg", format_thousands(state.current_propellant_kg().round() as u64)),
                            );
                            spec_row(
                                ui,
                                "COMPUTED WET MASS",
                                &format!("{} kg", format_thousands(state.current_wet_mass_kg().round() as u64)),
                            );
                            spec_row(
                                ui,
                                "STARTING ΔV (LIVE)",
                                &format!("{} m/s", format_thousands(state.current_delta_v_mps().max(0.0).round() as u64)),
                            );
                        });
                });
            }
            CustomizeTab::Failures => {
                ui.label(
                    egui::RichText::new("GNC & PROPULSION FAULT INJECTION")
                        .monospace()
                        .size(11.0_f32)
                        .color(TEXT_MUTED),
                );
                ui.add_space(8.0_f32);

                // Uniform neutral background for unticked rows; ONLY ticked/enabled faults highlight.
                ScrollArea::vertical()
                    .id_salt("cfg_failures_scroll")
                    .show(ui, |ui| {
                        const COL_GAP: f32 = 8.0_f32;
                        const ROW_PAD_X: i8 = 6;
                        const COL_ARM: f32 = 34.0_f32;
                        const COL_TRIG: f32 = 116.0_f32;
                        const COL_THRESH: f32 = 96.0_f32;
                        let inner_w = (ui.available_width() - (ROW_PAD_X as f32 * 2.0 + 2.0)).max(0.0_f32);
                        let col_name =
                            (inner_w - COL_ARM - COL_TRIG - COL_THRESH - COL_GAP * 3.0_f32).max(140.0_f32);

                        // Header row uses identical Frame margins, border width, and fixed column boxes as rows.
                        let hdr_frame = egui::Frame::NONE
                            .fill(Color32::TRANSPARENT)
                            .stroke(Stroke::new(1.0_f32, Color32::TRANSPARENT))
                            .corner_radius(RADIUS)
                            .inner_margin(egui::Margin::symmetric(ROW_PAD_X, 2));
                        hdr_frame.show(ui, |ui| {
                            ui.set_width(inner_w);
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = COL_GAP;
                                for (w, title) in [
                                    (COL_ARM, "ARM"),
                                    (col_name, "FAULT"),
                                    (COL_TRIG, "TRIGGER"),
                                    (COL_THRESH, "THRESHOLD"),
                                ] {
                                    ui.allocate_ui_with_layout(
                                        Vec2::new(w, 18.0_f32),
                                        egui::Layout::left_to_right(egui::Align::Center),
                                        |ui| {
                                            ui.label(
                                                egui::RichText::new(title)
                                                    .monospace()
                                                    .size(9.5_f32)
                                                    .color(TEXT_MUTED),
                                            );
                                        },
                                    );
                                }
                            });
                        });
                        ui.add_space(4.0_f32);

                        for (fi, fault) in state.failures.iter_mut().enumerate() {
                            let row_fill = if fault.enabled {
                                ACCENT_SOFT
                            } else {
                                Color32::TRANSPARENT
                            };
                            let row_stroke = if fault.enabled {
                                Stroke::new(1.0_f32, ACCENT)
                            } else {
                                Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(255, 255, 255, 16))
                            };
                            let row_frame = egui::Frame::NONE
                                .fill(row_fill)
                                .stroke(row_stroke)
                                .corner_radius(RADIUS)
                                .inner_margin(egui::Margin::symmetric(ROW_PAD_X, 5));
                            row_frame.show(ui, |ui| {
                                ui.set_width(inner_w);
                                ui.horizontal(|ui| {
                                    ui.spacing_mut().item_spacing.x = COL_GAP;
                                    ui.allocate_ui_with_layout(
                                        Vec2::new(COL_ARM, 20.0_f32),
                                        egui::Layout::left_to_right(egui::Align::Center),
                                        |ui| {
                                            ui.add(egui::Checkbox::without_text(&mut fault.enabled));
                                        },
                                    );
                                    ui.allocate_ui_with_layout(
                                        Vec2::new(col_name, 20.0_f32),
                                        egui::Layout::left_to_right(egui::Align::Center),
                                        |ui| {
                                            ui.label(
                                                egui::RichText::new(fault.name)
                                                    .size(11.5_f32)
                                                    .color(if fault.enabled { TEXT_PRIMARY } else { TEXT_MUTED }),
                                            );
                                        },
                                    );
                                    ui.allocate_ui_with_layout(
                                        Vec2::new(COL_TRIG, 20.0_f32),
                                        egui::Layout::left_to_right(egui::Align::Center),
                                        |ui| {
                                            ComboBox::from_id_salt(("cfg_fail_trig", fi))
                                                .selected_text(fault.trigger.label())
                                                .width((COL_TRIG - 4.0_f32).max(60.0_f32))
                                                .show_ui(ui, |ui| {
                                                    ui.selectable_value(
                                                        &mut fault.trigger,
                                                        FailureTrigger::AtAltitudeM,
                                                        FailureTrigger::AtAltitudeM.label(),
                                                    );
                                                    ui.selectable_value(
                                                        &mut fault.trigger,
                                                        FailureTrigger::AtTimeS,
                                                        FailureTrigger::AtTimeS.label(),
                                                    );
                                                });
                                        },
                                    );
                                    let suffix = match fault.trigger {
                                        FailureTrigger::AtAltitudeM => " m",
                                        FailureTrigger::AtTimeS => " s",
                                    };
                                    ui.allocate_ui_with_layout(
                                        Vec2::new(COL_THRESH, 20.0_f32),
                                        egui::Layout::left_to_right(egui::Align::Center),
                                        |ui| {
                                            ui.add_sized(
                                                [(COL_THRESH - 4.0_f32).max(60.0_f32), 20.0_f32],
                                                DragValue::new(&mut fault.value)
                                                    .speed(10.0)
                                                    .range(0.0..=50_000.0)
                                                    .suffix(suffix)
                                                    .fixed_decimals(0),
                                            );
                                        },
                                    );
                                });
                            });
                            ui.add_space(3.0_f32);
                        }
                    });
            }
        }
    });

    // Bottom sub-tab buttons + `Start hot` checkbox.
    let bot_inner = bot_rect.shrink2(Vec2::new(12.0_f32, 6.0_f32));
    ui.scope_builder(UiBuilder::new().max_rect(bot_inner), |ui| {
        ui.horizontal_centered(|ui| {
            let mass_active = state.customize_tab == CustomizeTab::MassPropellant;
            let mass_btn = egui::Button::new(
                egui::RichText::new("Mass, CG & Propellant")
                    .size(11.0_f32)
                    .color(TEXT_PRIMARY),
            )
            .fill(if mass_active { ACCENT_HOVER } else { ACCENT })
            .stroke(Stroke::NONE)
            .corner_radius(RADIUS);
            if ui.add(mass_btn).clicked() {
                state.customize_tab = if mass_active {
                    CustomizeTab::Overview
                } else {
                    CustomizeTab::MassPropellant
                };
            }

            let fail_active = state.customize_tab == CustomizeTab::Failures;
            let fail_btn = egui::Button::new(
                egui::RichText::new("Failures")
                    .size(11.0_f32)
                    .color(TEXT_PRIMARY),
            )
            .fill(if fail_active { ACCENT_HOVER } else { ACCENT })
            .stroke(Stroke::NONE)
            .corner_radius(RADIUS);
            if ui.add(fail_btn).clicked() {
                state.customize_tab = if fail_active {
                    CustomizeTab::Overview
                } else {
                    CustomizeTab::Failures
                };
            }

            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.checkbox(
                    &mut state.start_hot,
                    egui::RichText::new("Start hot (avionics & tanks armed)")
                        .size(11.0_f32)
                        .color(TEXT_PRIMARY),
                );
            });
        });
    });
}

fn spec_row(ui: &mut Ui, label: &str, value: &str) {
    ui.label(
        egui::RichText::new(label)
            .monospace()
            .size(10.0_f32)
            .color(TEXT_MUTED),
    );
    ui.label(
        egui::RichText::new(value)
            .monospace()
            .size(11.5_f32)
            .color(TEXT_PRIMARY),
    );
    ui.end_row();
}

fn draw_site_card(ui: &mut Ui, state: &mut MissionConfigState) {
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

        // Uniform neutral background for unselected rows (NO zebra striping).
        ScrollArea::vertical()
            .id_salt("cfg_site_scroll")
            .max_height(132.0_f32)
            .show(ui, |ui| {
                let none_selected = state.selected_site_idx.is_none() && !state.manual_pin_active;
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
                    np.rect_filled(
                        Rect::from_min_size(nr.min, Vec2::new(2.0_f32, nr.height())),
                        0.0_f32,
                        ACCENT,
                    );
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
                    state.manual_pin_active = false;
                }

                for &idx in &indices {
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
                            Color32::from_rgb(206, 212, 220)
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
                        state.manual_pin_active = true;
                        state.manual_lat_deg = s.latitude_deg;
                        state.manual_lon_deg = s.longitude_deg;
                        state.map_center_lat = s.latitude_deg;
                        state.map_center_lon = s.longitude_deg;
                        state.recompute_solar_elevation();
                    }
                }
            });

        ui.add_space(6.0_f32);

        // Wider high-precision manual Latitude / Longitude inputs (never clip)
        let mut coords_changed = false;
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("Lat").monospace().size(10.0_f32).color(TEXT_MUTED));
            coords_changed |= ui
                .add_sized(
                    [106.0_f32, 20.0_f32],
                    DragValue::new(&mut state.manual_lat_deg)
                        .speed(0.05)
                        .range(-90.0..=90.0)
                        .suffix("°")
                        .fixed_decimals(4),
                )
                .changed();
            ui.add_space(10.0_f32);
            ui.label(egui::RichText::new("Lon").monospace().size(10.0_f32).color(TEXT_MUTED));
            coords_changed |= ui
                .add_sized(
                    [108.0_f32, 20.0_f32],
                    DragValue::new(&mut state.manual_lon_deg)
                        .speed(0.05)
                        .range(-180.0..=180.0)
                        .suffix("°")
                        .fixed_decimals(4),
                )
                .changed();
        });

        ui.add_space(6.0_f32);

        // Interactive lunar map:
        // - `Wide`: locked-zoom 3D orbital Moon globe with directional sun lighting, pan/rotate,
        //           ray-sphere double-click pin, near-side landmark labels.
        // - `Site`: 2D equirectangular zoomed crop (±15°), drag-to-pan, double-click pin, labels.
        let map_w = ui.available_width().max(80.0_f32);
        let map_h = match state.map_mode {
            MapZoomMode::Wide => (map_w * 0.56_f32).clamp(150.0_f32, 230.0_f32),
            MapZoomMode::Site => (map_w * 0.42_f32).clamp(112.0_f32, 162.0_f32),
        };
        let (map_rect, map_resp) =
            ui.allocate_exact_size(Vec2::new(map_w, map_h), Sense::click_and_drag());

        let toggle_rect = Rect::from_min_size(
            Pos2::new(map_rect.right() - 88.0_f32, map_rect.top() + 6.0_f32),
            Vec2::new(82.0_f32, 18.0_f32),
        );
        let site_btn = Rect::from_min_size(toggle_rect.min, Vec2::new(41.0_f32, 18.0_f32));
        let wide_btn = Rect::from_min_size(
            Pos2::new(toggle_rect.left() + 41.0_f32, toggle_rect.top()),
            Vec2::new(41.0_f32, 18.0_f32),
        );

        let site_resp = ui.interact(site_btn, ui.id().with("map_mode_site"), Sense::click());
        let wide_resp = ui.interact(wide_btn, ui.id().with("map_mode_wide"), Sense::click());
        let toggle_clicked = site_resp.clicked() || wide_resp.clicked();
        if site_resp.clicked() {
            state.map_mode = MapZoomMode::Site;
            state.map_center_lat = state.manual_lat_deg;
            state.map_center_lon = state.manual_lon_deg;
        } else if wide_resp.clicked() {
            state.map_mode = MapZoomMode::Wide;
        }

        // Side-edge night-side lighting toggle button on the left edge of the globe viewport.
        let light_btn = Rect::from_min_size(
            Pos2::new(map_rect.left() + 8.0_f32, map_rect.center().y - 13.0_f32),
            Vec2::new(26.0_f32, 26.0_f32),
        );
        let light_resp = ui
            .interact(light_btn, ui.id().with("globe_night_light_btn"), Sense::click())
            .on_hover_text("Toggle night-side illumination fill");
        if light_resp.clicked() {
            state.globe_night_fill = !state.globe_night_fill;
        }
        let overlay_clicked = toggle_clicked || light_resp.clicked();

        // Bounded smooth scroll zoom in/out for 3D Moon globe (1.28..=5.5 R_moon).
        if state.map_mode == MapZoomMode::Wide && map_resp.hovered() {
            let scroll_y = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll_y.abs() > 0.1_f32 {
                let factor = (1.0 - (scroll_y as f64) * 0.0028).clamp(0.75, 1.35);
                state.globe_cam_dist_target = (state.globe_cam_dist_target * factor).clamp(1.28, 5.5);
                ui.ctx().request_repaint();
            }
        }
        let dt_zoom = ui.input(|i| i.stable_dt).clamp(0.001, 0.1) as f64;
        if (state.globe_cam_dist - state.globe_cam_dist_target).abs() > 1e-4 {
            let alpha = 1.0 - (-dt_zoom * 14.0).exp();
            state.globe_cam_dist += (state.globe_cam_dist_target - state.globe_cam_dist) * alpha;
            ui.ctx().request_repaint();
        } else {
            state.globe_cam_dist = state.globe_cam_dist_target;
        }

        // Handle drag-to-pan / rotate & double-click pin placement.
        let base_globe_r = (map_rect.height().min(map_rect.width() * 0.72_f32) * 0.44_f32).max(20.0_f32);
        let globe_r = (base_globe_r * (2.65_f64 / state.globe_cam_dist) as f32).max(16.0_f32);
        let globe_center = map_rect.center();

        if !overlay_clicked
            && map_resp.dragged()
            && map_rect.width() > 0.0_f32
            && map_rect.height() > 0.0_f32
        {
            let delta = map_resp.drag_delta();
            match state.map_mode {
                MapZoomMode::Wide => {
                    let deg_per_px = 110.0 / (globe_r * 2.0) as f64;
                    state.map_center_lon =
                        wrap_lon_180(state.map_center_lon - delta.x as f64 * deg_per_px);
                    state.map_center_lat =
                        (state.map_center_lat + delta.y as f64 * deg_per_px).clamp(-85.0, 85.0);
                }
                MapZoomMode::Site => {
                    let d_lon = -(delta.x as f64 / map_rect.width() as f64) * 30.0;
                    let d_lat = (delta.y as f64 / map_rect.height() as f64) * 30.0;
                    state.map_center_lon = wrap_lon_180(state.map_center_lon + d_lon);
                    state.map_center_lat = (state.map_center_lat + d_lat).clamp(-90.0, 90.0);
                }
            }
        }

        if !overlay_clicked && map_resp.double_clicked() {
            if let Some(pos) = map_resp.interact_pointer_pos() {
                if let Some((lat, lon)) = pointer_to_lat_lon(
                    pos,
                    map_rect,
                    globe_center,
                    globe_r,
                    state.map_mode,
                    state.map_center_lat,
                    state.map_center_lon,
                ) {
                    state.manual_lat_deg = lat;
                    state.manual_lon_deg = lon;
                    state.manual_pin_active = true;
                    coords_changed = true;
                }
            }
        }

        if map_resp.secondary_clicked() {
            if let Some(pos) = map_resp.interact_pointer_pos() {
                state.map_ctx_coords = pointer_to_lat_lon(
                    pos,
                    map_rect,
                    globe_center,
                    globe_r,
                    state.map_mode,
                    state.map_center_lat,
                    state.map_center_lon,
                );
            }
        }

        map_resp.context_menu(|ui| {
            if ui.button("Drop Pin Here").clicked() {
                if let Some((lat, lon)) = state.map_ctx_coords {
                    state.manual_lat_deg = lat;
                    state.manual_lon_deg = lon;
                    state.manual_pin_active = true;
                    coords_changed = true;
                }
                ui.close_menu();
            }
            if ui.button("Center on Pin").clicked() {
                state.map_center_lat = state.manual_lat_deg;
                state.map_center_lon = state.manual_lon_deg;
                ui.close_menu();
            }
            if ui.button("Reset View").clicked() {
                state.map_mode = MapZoomMode::Wide;
                state.map_center_lat = 5.0;
                state.map_center_lon = -18.0;
                ui.close_menu();
            }
            ui.separator();
            if ui.button("Clear Pin (None)").clicked() {
                state.selected_site_idx = None;
                state.manual_pin_active = false;
                ui.close_menu();
            }
        });

        if coords_changed {
            state.recompute_solar_elevation();
        }

        let mp = ui.painter_at(map_rect);
        match state.map_mode {
            MapZoomMode::Wide => {
                let (sun_lat, sun_lon) = state.globe_sun_lat_lon();
                // Phase 4E: enforce strict 1:1 isotropic lunar globe aspect ratio matching map_rect.
                let out_h = 260_u32;
                let aspect = (map_w / map_h.max(1.0_f32)).clamp(0.5_f32, 3.5_f32);
                let out_w = ((out_h as f32) * aspect).round().clamp(160.0_f32, 760.0_f32) as u32;
                let globe_tex = state.lunar_map.get_or_render_globe(
                    ui.ctx(),
                    state.map_center_lat,
                    state.map_center_lon,
                    sun_lat,
                    sun_lon,
                    state.globe_cam_dist,
                    state.globe_night_fill,
                    out_w,
                    out_h,
                );
                let orbit_opt = if state.start_phase == StartPhase::SpawnInOrbit {
                    Some(&state.orbital)
                } else {
                    None
                };
                paint_lunar_globe_3d(
                    &mp,
                    map_rect,
                    &globe_tex,
                    globe_center,
                    globe_r,
                    state.map_center_lat,
                    state.map_center_lon,
                    state.manual_pin_active,
                    state.manual_lat_deg,
                    state.manual_lon_deg,
                    orbit_opt,
                    toggle_rect,
                );
                let light_bg = if light_resp.is_pointer_button_down_on() {
                    theme::BUTTON_PRESSED_BG
                } else if state.globe_night_fill {
                    Color32::from_rgba_unmultiplied(30, 123, 184, 220)
                } else if light_resp.hovered() {
                    Color32::from_rgba_unmultiplied(28, 38, 52, 230)
                } else {
                    Color32::from_rgba_unmultiplied(14, 20, 28, 210)
                };
                let light_stroke = if light_resp.is_pointer_button_down_on() {
                    Stroke::new(1.3_f32, theme::BUTTON_PRESSED_BORDER)
                } else if state.globe_night_fill {
                    Stroke::new(1.2_f32, Color32::from_rgb(138, 210, 255))
                } else {
                    Stroke::new(1.0_f32, HAIRLINE_STRONG)
                };
                mp.rect_filled(light_btn, 6.0_f32, light_bg);
                mp.rect_stroke(light_btn, 6.0_f32, light_stroke, StrokeKind::Inside);
                let lc = light_btn.center();
                let icon_col = if state.globe_night_fill {
                    Color32::from_rgb(255, 228, 130)
                } else {
                    TEXT_PRIMARY
                };
                mp.circle_filled(lc, 4.2_f32, icon_col);
                for r_i in 0..8 {
                    let ang = (r_i as f32) * std::f32::consts::FRAC_PI_4;
                    let p0 = Pos2::new(lc.x + ang.cos() * 6.0_f32, lc.y + ang.sin() * 6.0_f32);
                    let p1 = Pos2::new(lc.x + ang.cos() * 8.6_f32, lc.y + ang.sin() * 8.6_f32);
                    mp.line_segment([p0, p1], Stroke::new(1.3_f32, icon_col));
                }
            }
            MapZoomMode::Site => {
                let (lon_min, lon_max, lat_min, lat_max) =
                    map_site_bounds(state.map_center_lat, state.map_center_lon);
                let tex_2d = state.lunar_map.tex_2d.as_ref();
                paint_lunar_map_2d(
                    &mp,
                    map_rect,
                    tex_2d,
                    state.manual_pin_active,
                    state.manual_lat_deg,
                    state.manual_lon_deg,
                    lon_min,
                    lon_max,
                    lat_min,
                    lat_max,
                    toggle_rect,
                );
            }
        }

        // Crisp `Site | Wide` toggle overlay
        mp.rect_filled(toggle_rect, RADIUS, Color32::from_rgba_unmultiplied(11, 15, 20, 224));
        mp.rect_stroke(toggle_rect, RADIUS, Stroke::new(1.0_f32, HAIRLINE_STRONG), StrokeKind::Inside);
        let active_rect = match state.map_mode {
            MapZoomMode::Site => site_btn,
            MapZoomMode::Wide => wide_btn,
        };
        mp.rect_filled(active_rect, RADIUS, ACCENT);
        mp.text(
            site_btn.center(),
            Align2::CENTER_CENTER,
            "Site",
            FontId::monospace(9.0_f32),
            if state.map_mode == MapZoomMode::Site { TEXT_PRIMARY } else { TEXT_MUTED },
        );
        mp.text(
            wide_btn.center(),
            Align2::CENTER_CENTER,
            "Wide",
            FontId::monospace(9.0_f32),
            if state.map_mode == MapZoomMode::Wide { TEXT_PRIMARY } else { TEXT_MUTED },
        );

        // Visible right-click context menu overlay for `--demo-tour`.
        if state.map_context_menu_demo {
            let menu_w = 132.0_f32;
            let menu_h = 92.0_f32;
            let menu_origin = Pos2::new(
                (map_rect.center().x + 8.0_f32).min(map_rect.right() - menu_w - 6.0_f32),
                (map_rect.center().y - 16.0_f32).max(map_rect.top() + 26.0_f32),
            );
            let menu_rect = Rect::from_min_size(menu_origin, Vec2::new(menu_w, menu_h));
            mp.rect_filled(menu_rect, RADIUS, Color32::from_rgba_unmultiplied(14, 19, 26, 248));
            mp.rect_stroke(menu_rect, RADIUS, Stroke::new(1.0_f32, HAIRLINE_STRONG), StrokeKind::Inside);
            let items = [
                ("Drop Pin Here", true),
                ("Center on Pin", false),
                ("Reset View", false),
                ("Clear Pin (None)", false),
            ];
            for (i, (label, hi)) in items.iter().enumerate() {
                let y = menu_rect.top() + 6.0_f32 + i as f32 * 20.5_f32;
                let ir = Rect::from_min_size(
                    Pos2::new(menu_rect.left() + 4.0_f32, y),
                    Vec2::new(menu_w - 8.0_f32, 18.0_f32),
                );
                if *hi {
                    mp.rect_filled(ir, RADIUS, ACCENT);
                }
                if i == 3 {
                    mp.line_segment(
                        [Pos2::new(menu_rect.left() + 6.0_f32, y - 1.5_f32), Pos2::new(menu_rect.right() - 6.0_f32, y - 1.5_f32)],
                        Stroke::new(1.0_f32, HAIRLINE),
                    );
                }
                mp.text(
                    Pos2::new(ir.left() + 8.0_f32, ir.center().y),
                    Align2::LEFT_CENTER,
                    *label,
                    FontId::proportional(10.5_f32),
                    TEXT_PRIMARY,
                );
            }
        }
    });
}

fn map_site_bounds(center_lat: f64, center_lon: f64) -> (f64, f64, f64, f64) {
    const HALF_SPAN: f64 = 15.0;
    let mut lat_min = center_lat - HALF_SPAN;
    let mut lat_max = center_lat + HALF_SPAN;
    if lat_min < -90.0 {
        lat_min = -90.0;
        lat_max = -90.0 + HALF_SPAN * 2.0;
    } else if lat_max > 90.0 {
        lat_max = 90.0;
        lat_min = 90.0 - HALF_SPAN * 2.0;
    }
    (center_lon - HALF_SPAN, center_lon + HALF_SPAN, lat_min, lat_max)
}

fn pointer_to_lat_lon(
    pos: Pos2,
    map_rect: Rect,
    globe_center: Pos2,
    globe_r: f32,
    mode: MapZoomMode,
    center_lat_deg: f64,
    center_lon_deg: f64,
) -> Option<(f64, f64)> {
    match mode {
        MapZoomMode::Wide => {
            let nx = ((pos.x - globe_center.x) / globe_r) as f64;
            let ny = ((globe_center.y - pos.y) / globe_r) as f64;
            let r2 = nx * nx + ny * ny;
            if r2 > 1.0 {
                return None;
            }
            let nz = (1.0 - r2).sqrt();
            let (lat, lon) = cam_to_selenographic(nx, ny, nz, center_lat_deg, center_lon_deg);
            Some((lat, lon))
        }
        MapZoomMode::Site => {
            if map_rect.width() <= 0.0_f32 || map_rect.height() <= 0.0_f32 {
                return None;
            }
            let (lon_min, lon_max, lat_min, lat_max) = map_site_bounds(center_lat_deg, center_lon_deg);
            let u = ((pos.x - map_rect.left()) / map_rect.width()).clamp(0.0_f32, 1.0_f32) as f64;
            let v = ((pos.y - map_rect.top()) / map_rect.height()).clamp(0.0_f32, 1.0_f32) as f64;
            Some((
                (lat_max - v * (lat_max - lat_min)).clamp(-90.0, 90.0),
                wrap_lon_180(lon_min + u * (lon_max - lon_min)),
            ))
        }
    }
}

/// Convert selenographic `(lat, lon)` to unit vector `(x, y, z)` where `+Z` faces (0°N, 0°E),
/// `+X` points east (0°N, 90°E), and `+Y` points north (+90°N).
fn selenographic_to_vec(lat_deg: f64, lon_deg: f64) -> (f64, f64, f64) {
    let lat = lat_deg.to_radians();
    let lon = lon_deg.to_radians();
    let cl = lat.cos();
    (cl * lon.sin(), lat.sin(), cl * lon.cos())
}

/// Rotate camera-space point `(nx, ny, nz)` (`+Z` toward viewer, `+X` right, `+Y` up)
/// into selenographic `(lat_deg, lon_deg)` given camera center `(view_lat, view_lon)`.
fn cam_to_selenographic(nx: f64, ny: f64, nz: f64, view_lat_deg: f64, view_lon_deg: f64) -> (f64, f64) {
    let vlat = view_lat_deg.to_radians();
    let vlon = view_lon_deg.to_radians();
    let (slat, clat) = vlat.sin_cos();
    let (slon, clon) = vlon.sin_cos();
    // Pitch around X (tilt north/south) then yaw around Y (east/west).
    let y1 = ny * clat + nz * slat;
    let z1 = -ny * slat + nz * clat;
    let wx = nx * clon + z1 * slon;
    let wy = y1;
    let wz = -nx * slon + z1 * clon;
    let lat = wy.clamp(-1.0, 1.0).asin().to_degrees();
    let lon = wx.atan2(wz).to_degrees();
    (lat.clamp(-90.0, 90.0), wrap_lon_180(lon))
}

/// Project selenographic `(lat, lon)` to camera-space `(nx, ny, nz)`.
fn selenographic_to_cam(lat_deg: f64, lon_deg: f64, view_lat_deg: f64, view_lon_deg: f64) -> (f64, f64, f64) {
    let (wx, wy, wz) = selenographic_to_vec(lat_deg, lon_deg);
    let vlat = view_lat_deg.to_radians();
    let vlon = view_lon_deg.to_radians();
    let (slat, clat) = vlat.sin_cos();
    let (slon, clon) = vlon.sin_cos();
    // Inverse yaw around Y then inverse pitch around X.
    let x1 = wx * clon - wz * slon;
    let z1 = wx * slon + wz * clon;
    let nx = x1;
    let ny = wy * clat - z1 * slat;
    let nz = wy * slat + z1 * clat;
    (nx, ny, nz)
}

/// Render a locked-zoom 3D Moon sphere with real LRO WAC sampling & directional sun shading.
#[allow(clippy::too_many_arguments)]
fn render_3d_moon_globe(
    raw: Option<&DecodedImage>,
    view_lat_deg: f64,
    view_lon_deg: f64,
    sun_lat_deg: f64,
    sun_lon_deg: f64,
    cam_dist_rm: f64,
    night_fill: bool,
    out_w: u32,
    out_h: u32,
) -> ColorImage {
    let w = out_w.max(64) as usize;
    let h = out_h.max(64) as usize;
    let mut pixels = vec![Color32::from_rgb(7, 10, 15); w * h];

    let cx = w as f64 * 0.5;
    let cy = h as f64 * 0.5;
    let base_r = (h as f64).min(w as f64 * 0.72) * 0.44;
    let r = (base_r * (2.65 / cam_dist_rm.clamp(1.28, 5.5))).max(16.0);
    let inv_r = 1.0 / r.max(1.0);

    let (sx, sy, sz) = selenographic_to_vec(sun_lat_deg, sun_lon_deg);
    let vlat = view_lat_deg.to_radians();
    let vlon = view_lon_deg.to_radians();
    let (slat, clat) = vlat.sin_cos();
    let (slon, clon) = vlon.sin_cos();

    for py in 0..h {
        let ny = (cy - (py as f64 + 0.5)) * inv_r;
        let ny2 = ny * ny;
        if ny2 > 1.04 {
            continue;
        }
        for px in 0..w {
            let nx = ((px as f64 + 0.5) - cx) * inv_r;
            let r2 = nx * nx + ny2;
            if r2 > 1.02 {
                continue;
            }
            // Anti-aliased limb feather over 1 px.
            let dist = r2.sqrt();
            let alpha = ((1.015 - dist) / 0.025).clamp(0.0, 1.0);
            let clamped_r2 = r2.min(1.0);
            let nz = (1.0 - clamped_r2).sqrt();

            // Rotate camera normal into Moon-fixed coordinates.
            let y1 = ny * clat + nz * slat;
            let z1 = -ny * slat + nz * clat;
            let wx = nx * clon + z1 * slon;
            let wy = y1;
            let wz = -nx * slon + z1 * clon;

            let lat_r = wy.clamp(-1.0, 1.0).asin();
            let lon_r = wx.atan2(wz);

            // Sample LRO WAC albedo (0°..360°E equirectangular) or fallback highland/maria shading.
            let base = if let Some(img) = raw {
                let u_deg = lon_r.to_degrees().rem_euclid(360.0);
                let u = u_deg / 360.0;
                let v = (0.5 - lat_r / std::f64::consts::PI).clamp(0.0, 1.0);
                sample_bilinear_gray(img, u, v)
            } else {
                // Simple procedural highland/maria fallback so globe always looks lunar.
                let l_deg = lat_r.to_degrees();
                let o_deg = lon_r.to_degrees();
                let mare = ((o_deg + 25.0).to_radians().sin() * (l_deg - 12.0).to_radians().cos()).max(0.0);
                0.62 - 0.25 * mare
            };

            // Lambert + Lommel-Seeliger-lite photometric response + readable earthshine floor.
            let ndl = (wx * sx + wy * sy + wz * sz).max(0.0);
            let ndv = nz.max(0.05);
            let ls = if ndl > 0.0 {
                ndl / (ndl + ndv).max(0.15)
            } else {
                0.0
            };
            let mut lit = 0.22 + 0.56 * ndl + 0.34 * ls;
            if night_fill {
                let fill = 0.44 + 0.32 * ndv;
                lit = lit.max(fill);
            }
            let val = (base * lit).clamp(0.0, 1.0);
            let r_c = (val * 242.0) as u8;
            let g_c = (val * 244.0) as u8;
            let b_c = (val * 250.0) as u8;

            // Blend softly into space background at the limb.
            let bg_r = 7.0;
            let bg_g = 10.0;
            let bg_b = 15.0;
            pixels[py * w + px] = Color32::from_rgb(
                (bg_r + (r_c as f64 - bg_r) * alpha) as u8,
                (bg_g + (g_c as f64 - bg_g) * alpha) as u8,
                (bg_b + (b_c as f64 - bg_b) * alpha) as u8,
            );
        }
    }

    ColorImage {
        size: [w, h],
        pixels,
    }
}

fn sample_bilinear_gray(img: &DecodedImage, u: f64, v: f64) -> f64 {
    let w = img.width as usize;
    let h = img.height as usize;
    if w == 0 || h == 0 {
        return 0.5;
    }
    let fx = u.rem_euclid(1.0) * w as f64;
    let fy = v.clamp(0.0, 1.0) * (h - 1) as f64;
    let x0 = fx.floor() as usize % w;
    let x1 = (x0 + 1) % w;
    let y0 = fy.floor() as usize;
    let y1 = (y0 + 1).min(h - 1);
    let tx = fx - fx.floor();
    let ty = fy - fy.floor();

    let lum = |x: usize, y: usize| -> f64 {
        let i = (y * w + x) * 4;
        if i + 2 < img.rgba.len() {
            (img.rgba[i] as f64 * 0.299
                + img.rgba[i + 1] as f64 * 0.587
                + img.rgba[i + 2] as f64 * 0.114)
                / 255.0
        } else {
            0.5
        }
    };
    let a = lum(x0, y0) * (1.0 - tx) + lum(x1, y0) * tx;
    let b = lum(x0, y1) * (1.0 - tx) + lum(x1, y1) * tx;
    a * (1.0 - ty) + b * ty
}

#[allow(clippy::too_many_arguments)]
fn vec_to_cam(wx: f64, wy: f64, wz: f64, view_lat_deg: f64, view_lon_deg: f64) -> (f64, f64, f64) {
    let vlat = view_lat_deg.to_radians();
    let vlon = view_lon_deg.to_radians();
    let (slat, clat) = vlat.sin_cos();
    let (slon, clon) = vlon.sin_cos();
    let x1 = wx * clon - wz * slon;
    let z1 = wx * slon + wz * clon;
    let nx = x1;
    let ny = wy * clat - z1 * slat;
    let nz = wy * slat + z1 * clat;
    (nx, ny, nz)
}

/// Fixed true physical orbital radius in lunar radii (R_moon), independent of camera zoom,
/// fullscreen aspect ratio, or site selection (zero artificial ballooning).
fn visual_orbit_radius(alt_km: f64) -> f64 {
    ((1737.4 + alt_km) / 1737.4).clamp(0.45, 4.5)
}

/// Project a Keplerian orbital point at true anomaly `nu_rad` into camera-space `(cx, cy, cz)`
/// scaled by `visual_orbit_radius`.
fn orbital_point_cam(
    orb: &OrbitalElements,
    nu_rad: f64,
    view_lat_deg: f64,
    view_lon_deg: f64,
) -> (f64, f64, f64) {
    const LUNAR_RADIUS_KM: f64 = 1737.4;
    let a = orb.semi_major_axis_km.max(100.0);
    let e = orb.eccentricity.clamp(0.0, 0.95);
    let r_km = a * (1.0 - e * e) / (1.0 + e * nu_rad.cos()).max(0.05);
    let vis_r = visual_orbit_radius(r_km - LUNAR_RADIUS_KM);

    let inc = orb.inclination_deg.to_radians();
    let raan = orb.raan_deg.to_radians();
    let argp = orb.arg_periapsis_deg.to_radians();
    let u = argp + nu_rad;

    let (s_raan, c_raan) = raan.sin_cos();
    let (s_inc, c_inc) = inc.sin_cos();
    let (s_u, c_u) = u.sin_cos();

    // Standard inertial frame: +X toward (0°N, 0°E), +Y toward (0°N, 90°E), +Z toward North Pole.
    let ix = c_raan * c_u - s_raan * s_u * c_inc;
    let iy = s_raan * c_u + c_raan * s_u * c_inc;
    let iz = s_u * s_inc;

    // Map to globe frame: wx = east (+Y), wy = north (+Z), wz = sub-Earth (+X).
    let (nx, ny, nz) = vec_to_cam(iy, iz, ix, view_lat_deg, view_lon_deg);
    (nx * vis_r, ny * vis_r, nz * vis_r)
}

fn paint_lunar_globe_3d(
    painter: &egui::Painter,
    rect: Rect,
    globe_tex: &TextureHandle,
    center: Pos2,
    radius: f32,
    view_lat_deg: f64,
    view_lon_deg: f64,
    show_pin: bool,
    pin_lat_deg: f64,
    pin_lon_deg: f64,
    orbit: Option<&OrbitalElements>,
    avoid_rect: Rect,
) {
    painter.rect_filled(rect, RADIUS, Color32::from_rgb(7, 10, 15));
    painter.image(
        globe_tex.id(),
        rect,
        Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)),
        Color32::WHITE,
    );

    // No decorative white limb circle stroke: the anti-aliased sunlit limb reads naturally against space.

    // Reserve clearance around toggle overlay and active pin marker so labels never crowd them.
    let mut placed: Vec<Rect> = vec![avoid_rect.expand(4.0_f32)];
    let pin_screen = if show_pin {
        let (nx, ny, nz) = selenographic_to_cam(pin_lat_deg, pin_lon_deg, view_lat_deg, view_lon_deg);
        if nz > 0.02 {
            let p = Pos2::new(center.x + nx as f32 * radius, center.y - ny as f32 * radius);
            placed.push(Rect::from_center_size(p, Vec2::new(28.0_f32, 22.0_f32)));
            Some(p)
        } else {
            None
        }
    } else {
        None
    };

    // Draw back-side (occluded) orbital arc behind the Moon disc.
    if let Some(orb) = orbit {
        const SEGMENTS: usize = 96;
        let back_stroke = Stroke::new(0.85_f32, Color32::from_rgba_unmultiplied(38, 140, 206, 62));
        for i in 0..SEGMENTS {
            if i % 2 == 1 {
                continue;
            }
            let nu0 = (i as f64 / SEGMENTS as f64) * std::f64::consts::TAU;
            let nu1 = ((i + 1) as f64 / SEGMENTS as f64) * std::f64::consts::TAU;
            let (x0, y0, z0) = orbital_point_cam(orb, nu0, view_lat_deg, view_lon_deg);
            let (x1, y1, z1) = orbital_point_cam(orb, nu1, view_lat_deg, view_lon_deg);
            let occ0 = z0 < 0.0 && (x0 * x0 + y0 * y0) < 1.0;
            let occ1 = z1 < 0.0 && (x1 * x1 + y1 * y1) < 1.0;
            if occ0 || occ1 {
                let p0 = Pos2::new(center.x + x0 as f32 * radius, center.y - y0 as f32 * radius);
                let p1 = Pos2::new(center.x + x1 as f32 * radius, center.y - y1 as f32 * radius);
                painter.line_segment([p0, p1], back_stroke);
            }
        }
    }

    // Projected cartographic labels strictly inside the visible Moon disc (`radius * 0.92`).
    let label_disc = Some((center, radius * 0.92_f32));
    for lm in LUNAR_LANDMARKS {
        if lm.priority > 2 {
            continue;
        }
        let (nx, ny, nz) = selenographic_to_cam(lm.lat_deg, lm.lon_deg, view_lat_deg, view_lon_deg);
        let min_z = if lm.priority == 0 { 0.30 } else { 0.42 };
        if nz < min_z {
            continue;
        }
        let p = Pos2::new(center.x + nx as f32 * radius, center.y - ny as f32 * radius);
        if !rect.shrink(6.0_f32).contains(p) {
            continue;
        }
        let font_size = if lm.priority == 0 { 8.5_f32 } else { 8.0_f32 };
        let fg = if lm.priority == 0 {
            Color32::from_rgba_unmultiplied(214, 222, 232, 200)
        } else {
            Color32::from_rgba_unmultiplied(190, 200, 214, 185)
        };
        draw_halo_label(
            painter,
            p,
            lm.name,
            lm.is_point,
            font_size,
            fg,
            rect,
            label_disc,
            &mut placed,
        );
    }

    // Draw front-side (visible) orbital arc + Ap / Pe / true anomaly markers.
    if let Some(orb) = orbit {
        const SEGMENTS: usize = 96;
        let front_stroke = Stroke::new(1.6_f32, ACCENT_HOVER);
        for i in 0..SEGMENTS {
            let nu0 = (i as f64 / SEGMENTS as f64) * std::f64::consts::TAU;
            let nu1 = ((i + 1) as f64 / SEGMENTS as f64) * std::f64::consts::TAU;
            let (x0, y0, z0) = orbital_point_cam(orb, nu0, view_lat_deg, view_lon_deg);
            let (x1, y1, z1) = orbital_point_cam(orb, nu1, view_lat_deg, view_lon_deg);
            let occ0 = z0 < 0.0 && (x0 * x0 + y0 * y0) < 1.0;
            let occ1 = z1 < 0.0 && (x1 * x1 + y1 * y1) < 1.0;
            if !occ0 && !occ1 {
                let p0 = Pos2::new(center.x + x0 as f32 * radius, center.y - y0 as f32 * radius);
                let p1 = Pos2::new(center.x + x1 as f32 * radius, center.y - y1 as f32 * radius);
                painter.line_segment([p0, p1], front_stroke);
            }
        }

        let markers = [
            ("Pe", 0.0_f64, Color32::from_rgb(132, 214, 174)),
            ("Ap", std::f64::consts::PI, Color32::from_rgb(232, 201, 122)),
            ("v", orb.true_anomaly_deg.to_radians(), TEXT_PRIMARY),
        ];
        for (lbl, nu, col) in markers {
            let (cx, cy, cz) = orbital_point_cam(orb, nu, view_lat_deg, view_lon_deg);
            let occluded = cz < 0.0 && (cx * cx + cy * cy) < 1.0;
            if !occluded {
                let mp = Pos2::new(center.x + cx as f32 * radius, center.y - cy as f32 * radius);
                if rect.shrink(3.0_f32).contains(mp) {
                    painter.circle_filled(mp, 3.0_f32, col);
                    painter.circle_stroke(mp, 3.0_f32, Stroke::new(0.8_f32, Color32::from_rgb(10, 14, 19)));
                    if lbl != "v" {
                        draw_halo_label(
                            painter,
                            mp,
                            lbl,
                            true,
                            8.0_f32,
                            col,
                            rect,
                            None,
                            &mut placed,
                        );
                    }
                }
            }
        }

        // Phase 4E: true unscaled 3D Keplerian orbit (removed "orbit alt scaled" label).
    }

    // Active pin marker projected onto the visible hemisphere.
    if let Some(p) = pin_screen {
        let crosshair = Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(38, 140, 206, 200));
        painter.line_segment([Pos2::new(p.x - 9.0, p.y), Pos2::new(p.x + 9.0, p.y)], crosshair);
        painter.line_segment([Pos2::new(p.x, p.y - 9.0), Pos2::new(p.x, p.y + 9.0)], crosshair);
        painter.circle_filled(p, 3.8_f32, ACCENT_HOVER);
        painter.circle_stroke(p, 3.8_f32, Stroke::new(1.1_f32, TEXT_PRIMARY));
    }

    painter.rect_stroke(rect, RADIUS, Stroke::new(1.0_f32, HAIRLINE), StrokeKind::Inside);
}

#[allow(clippy::too_many_arguments)]
fn paint_lunar_map_2d(
    painter: &egui::Painter,
    rect: Rect,
    texture: Option<&TextureHandle>,
    show_pin: bool,
    lat_deg: f64,
    lon_deg: f64,
    lon_min: f64,
    lon_max: f64,
    lat_min: f64,
    lat_max: f64,
    avoid_rect: Rect,
) {
    painter.rect_filled(rect, RADIUS, Color32::from_rgb(16, 19, 24));

    let lon_span = (lon_max - lon_min).max(1e-6);
    let lat_span = (lat_max - lat_min).max(1e-6);
    let v0 = ((90.0 - lat_max) / 180.0).clamp(0.0, 1.0) as f32;
    let v1 = ((90.0 - lat_min) / 180.0).clamp(0.0, 1.0) as f32;

    if let Some(tex) = texture {
        let tint = Color32::from_rgb(205, 210, 218);
        for (seg_min, seg_max, tex_l0, tex_l1) in longitude_texture_segments(lon_min, lon_max) {
            let x0 = rect.left() + ((seg_min - lon_min) / lon_span) as f32 * rect.width();
            let x1 = rect.left() + ((seg_max - lon_min) / lon_span) as f32 * rect.width();
            let seg_rect = Rect::from_min_max(Pos2::new(x0, rect.top()), Pos2::new(x1, rect.bottom()));

            let u0 = (tex_l0 / 360.0).clamp(0.0, 1.0) as f32;
            let u1 = (tex_l1 / 360.0).clamp(0.0, 1.0) as f32;
            painter.image(
                tex.id(),
                seg_rect,
                Rect::from_min_max(Pos2::new(u0, v0), Pos2::new(u1.max(u0 + 0.0005), v1)),
                tint,
            );
        }
    } else {
        painter.rect_filled(rect, RADIUS, Color32::from_rgb(44, 48, 54));
    }

    // Subtle 10° graticule in Site mode.
    let grid = Stroke::new(0.6_f32, Color32::from_rgba_unmultiplied(255, 255, 255, 36));
    let mut g_lon = (lon_min / 10.0).ceil() * 10.0;
    while g_lon < lon_max {
        let x = rect.left() + ((g_lon - lon_min) / lon_span) as f32 * rect.width();
        painter.line_segment([Pos2::new(x, rect.top()), Pos2::new(x, rect.bottom())], grid);
        g_lon += 10.0;
    }
    let mut g_lat = (lat_min / 10.0).ceil() * 10.0;
    while g_lat < lat_max {
        let y = rect.top() + ((lat_max - g_lat) / lat_span) as f32 * rect.height();
        painter.line_segment([Pos2::new(rect.left(), y), Pos2::new(rect.right(), y)], grid);
        g_lat += 10.0;
    }

    // Cartographic landmark labels inside zoomed `Site` view.
    let mut placed: Vec<Rect> = vec![avoid_rect.expand(4.0_f32)];
    for lm in LUNAR_LANDMARKS {
        let mut lm_lon = lm.lon_deg;
        while lm_lon < lon_min {
            lm_lon += 360.0;
        }
        while lm_lon > lon_max {
            lm_lon -= 360.0;
        }
        if lm_lon < lon_min || lm_lon > lon_max || lm.lat_deg < lat_min || lm.lat_deg > lat_max {
            continue;
        }
        let u = ((lm_lon - lon_min) / lon_span) as f32;
        let v = ((lat_max - lm.lat_deg) / lat_span) as f32;
        let p = Pos2::new(rect.left() + u * rect.width(), rect.top() + v * rect.height());
        let fg = Color32::from_rgba_unmultiplied(218, 224, 234, 215);
        draw_halo_label(painter, p, lm.name, lm.is_point, 9.0_f32, fg, rect, None, &mut placed);
    }

    // Active pin marker.
    if show_pin {
        let mut pin_lon = lon_deg;
        while pin_lon < lon_min {
            pin_lon += 360.0;
        }
        while pin_lon > lon_max {
            pin_lon -= 360.0;
        }
        if pin_lon >= lon_min && pin_lon <= lon_max && lat_deg >= lat_min && lat_deg <= lat_max {
            let u = ((pin_lon - lon_min) / lon_span).clamp(0.0, 1.0) as f32;
            let v = ((lat_max - lat_deg) / lat_span).clamp(0.0, 1.0) as f32;
            let p = Pos2::new(rect.left() + u * rect.width(), rect.top() + v * rect.height());
            let crosshair = Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(38, 140, 206, 200));
            painter.line_segment([Pos2::new(p.x - 9.0, p.y), Pos2::new(p.x + 9.0, p.y)], crosshair);
            painter.line_segment([Pos2::new(p.x, p.y - 9.0), Pos2::new(p.x, p.y + 9.0)], crosshair);
            painter.circle_filled(p, 3.5_f32, ACCENT_HOVER);
            painter.circle_stroke(p, 3.5_f32, Stroke::new(1.0_f32, TEXT_PRIMARY));
        }
    }

    painter.rect_stroke(rect, RADIUS, Stroke::new(1.0_f32, HAIRLINE), StrokeKind::Inside);
}

#[allow(clippy::too_many_arguments)]
fn draw_halo_label(
    painter: &egui::Painter,
    pos: Pos2,
    text: &str,
    is_point: bool,
    font_size: f32,
    color: Color32,
    bounds: Rect,
    disc: Option<(Pos2, f32)>,
    placed: &mut Vec<Rect>,
) {
    let font = FontId::proportional(font_size);
    let galley = painter.layout_no_wrap(text.to_owned(), font, color);
    let size = galley.size();
    let label_pos = if is_point {
        Pos2::new(pos.x + 5.0_f32, pos.y - size.y * 0.5_f32)
    } else {
        Pos2::new(pos.x - size.x * 0.5_f32, pos.y - size.y * 0.5_f32)
    };
    let box_rect = Rect::from_min_size(label_pos, size).expand2(Vec2::new(2.5_f32, 1.0_f32));
    if !bounds.contains(box_rect.min) || !bounds.contains(box_rect.max) {
        return;
    }
    if let Some((disc_center, disc_r)) = disc {
        let corners = [
            box_rect.left_top(),
            box_rect.right_top(),
            box_rect.left_bottom(),
            box_rect.right_bottom(),
        ];
        if corners.iter().any(|c| (*c - disc_center).length() > disc_r) {
            return;
        }
    }
    if placed.iter().any(|r| r.intersects(box_rect)) {
        return;
    }
    placed.push(box_rect);

    if is_point {
        painter.circle_filled(pos, 1.8_f32, color);
    }
    painter.rect_filled(
        box_rect,
        2.0_f32,
        Color32::from_rgba_unmultiplied(6, 9, 13, 165),
    );
    painter.galley(label_pos, galley, color);
}

fn draw_situation_card(ui: &mut Ui, state: &mut MissionConfigState) {
    draw_card_frame(ui, "START SITUATION", |ui| {
        let prev_phase = state.start_phase;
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
        if state.start_phase == StartPhase::SpawnInOrbit && prev_phase != StartPhase::SpawnInOrbit {
            state.request_right_scroll(RightScrollTarget::StartSituation);
        }

        if state.start_phase == StartPhase::SpawnInOrbit {
            ui.add_space(6.0_f32);
            let mut apsides_changed = false;
            egui::Grid::new("cfg_apsides_grid")
                .num_columns(2)
                .spacing([14.0_f32, 5.0_f32])
                .show(ui, |ui| {
                    ui.label(egui::RichText::new("Apoapsis altitude (km)").size(10.5_f32).color(TEXT_MUTED));
                    apsides_changed |= ui
                        .add_sized(
                            [124.0_f32, 20.0_f32],
                            DragValue::new(&mut state.orbital.apoapsis_alt_km)
                                .speed(1.0)
                                .range(0.0..=50_000.0)
                                .suffix(" km")
                                .fixed_decimals(2),
                        )
                        .changed();
                    ui.end_row();

                    ui.label(egui::RichText::new("Periapsis altitude (km)").size(10.5_f32).color(TEXT_MUTED));
                    apsides_changed |= ui
                        .add_sized(
                            [124.0_f32, 20.0_f32],
                            DragValue::new(&mut state.orbital.periapsis_alt_km)
                                .speed(1.0)
                                .range(0.0..=50_000.0)
                                .suffix(" km")
                                .fixed_decimals(2),
                        )
                        .changed();
                    ui.end_row();
                });
            if apsides_changed {
                state.orbital.sync_from_apsides();
            }

            ui.add_space(6.0_f32);
            let toggle_label = if state.orbital_advanced_open {
                "▾ Advanced Orbital Elements"
            } else {
                "▸ Advanced Orbital Elements"
            };
            if ui
                .selectable_label(
                    state.orbital_advanced_open,
                    egui::RichText::new(toggle_label).monospace().size(10.0_f32),
                )
                .clicked()
            {
                state.orbital_advanced_open = !state.orbital_advanced_open;
                if state.orbital_advanced_open {
                    state.request_right_scroll(RightScrollTarget::StartSituation);
                }
            }

            if state.orbital_advanced_open {
                ui.add_space(5.0_f32);
                let mut ae_changed = false;
                egui::Grid::new("cfg_orbital_grid")
                    .num_columns(2)
                    .spacing([14.0_f32, 5.0_f32])
                    .show(ui, |ui| {
                        ui.label(egui::RichText::new("Semi-major axis (km)").size(10.5_f32).color(TEXT_MUTED));
                        ae_changed |= ui
                            .add_sized(
                                [124.0_f32, 20.0_f32],
                                DragValue::new(&mut state.orbital.semi_major_axis_km)
                                    .speed(1.0)
                                    .range(1737.4..=60_000.0)
                                    .suffix(" km")
                                    .fixed_decimals(2),
                            )
                            .changed();
                        ui.end_row();

                        ui.label(egui::RichText::new("Eccentricity").size(10.5_f32).color(TEXT_MUTED));
                        ae_changed |= ui
                            .add_sized(
                                [124.0_f32, 20.0_f32],
                                DragValue::new(&mut state.orbital.eccentricity)
                                    .speed(0.001)
                                    .range(0.0..=0.95)
                                    .fixed_decimals(4),
                            )
                            .changed();
                        ui.end_row();

                        ui.label(egui::RichText::new("Inclination (°)").size(10.5_f32).color(TEXT_MUTED));
                        ui.add_sized(
                            [124.0_f32, 20.0_f32],
                            DragValue::new(&mut state.orbital.inclination_deg)
                                .speed(0.5)
                                .range(0.0..=180.0)
                                .suffix("°")
                                .fixed_decimals(2),
                        );
                        ui.end_row();

                        ui.label(egui::RichText::new("Longitude of ascending node (°)").size(10.5_f32).color(TEXT_MUTED));
                        ui.add_sized(
                            [124.0_f32, 20.0_f32],
                            DragValue::new(&mut state.orbital.raan_deg)
                                .speed(0.5)
                                .range(0.0..=360.0)
                                .suffix("°")
                                .fixed_decimals(2),
                        );
                        ui.end_row();

                        ui.label(egui::RichText::new("Argument of periapsis (°)").size(10.5_f32).color(TEXT_MUTED));
                        ui.add_sized(
                            [124.0_f32, 20.0_f32],
                            DragValue::new(&mut state.orbital.arg_periapsis_deg)
                                .speed(0.5)
                                .range(0.0..=360.0)
                                .suffix("°")
                                .fixed_decimals(2),
                        );
                        ui.end_row();

                        ui.label(egui::RichText::new("True anomaly (°)").size(10.5_f32).color(TEXT_MUTED));
                        ui.add_sized(
                            [124.0_f32, 20.0_f32],
                            DragValue::new(&mut state.orbital.true_anomaly_deg)
                                .speed(0.5)
                                .range(0.0..=360.0)
                                .suffix("°")
                                .fixed_decimals(2),
                        );
                        ui.end_row();
                    });
                if ae_changed {
                    state.orbital.sync_from_ae();
                }
            }

            // Non-blocking orbital reachability & subsurface periapsis warnings.
            let warn_stroke = Stroke::new(1.0_f32, Color32::from_rgb(201, 138, 58));
            let warn_fill = Color32::from_rgba_unmultiplied(110, 68, 22, 46);
            let warn_fg = Color32::from_rgb(232, 198, 122);
            if state.orbital.periapsis_alt_km < 0.0 {
                ui.add_space(6.0_f32);
                egui::Frame::NONE
                    .fill(warn_fill)
                    .stroke(warn_stroke)
                    .corner_radius(RADIUS)
                    .inner_margin(egui::Margin::symmetric(8, 5))
                    .show(ui, |ui| {
                        ui.label(
                            egui::RichText::new(format!(
                                "[!] Subsurface periapsis ({:.1} km): impacting trajectory",
                                state.orbital.periapsis_alt_km
                            ))
                            .monospace()
                            .size(9.5_f32)
                            .color(warn_fg),
                        );
                    });
            }
            let has_target = state.selected_site_idx.is_some() || state.manual_pin_active;
            if has_target {
                let inc_deg = state.orbital.inclination_deg;
                let i_eff = if inc_deg > 90.0 { 180.0 - inc_deg } else { inc_deg };
                let req_lat = state.manual_lat_deg.abs();
                if req_lat > i_eff + 0.05 {
                    ui.add_space(5.0_f32);
                    egui::Frame::NONE
                        .fill(warn_fill)
                        .stroke(warn_stroke)
                        .corner_radius(RADIUS)
                        .inner_margin(egui::Margin::symmetric(8, 5))
                        .show(ui, |ui| {
                            ui.label(
                                egui::RichText::new(format!(
                                    "[!] Inclination {:.1}° cannot overfly {:.2}° lat (needs ≥ {:.1}°; plane change required)",
                                    inc_deg, state.manual_lat_deg, req_lat
                                ))
                                .monospace()
                                .size(9.5_f32)
                                .color(warn_fg),
                            );
                        });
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
                    .size(12.0_f32)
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

        let diag_w = ui.available_width().max(120.0_f32);
        let (diag_rect, _) = ui.allocate_exact_size(Vec2::new(diag_w, 92.0_f32), Sense::hover());
        paint_sun_diagram(&ui.painter_at(diag_rect), diag_rect, state.solar_elevation_deg);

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

fn draw_realism_card(ui: &mut Ui, state: &mut MissionConfigState) {
    draw_card_frame(ui, "SYSTEMS REALISM", |ui| {
        ui.horizontal(|ui| {
            ui.label(
                egui::RichText::new("Fidelity Preset")
                    .size(11.0_f32)
                    .color(TEXT_MUTED),
            );
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ComboBox::from_id_salt("cfg_realism_preset")
                    .selected_text(state.realism_preset.label())
                    .width(136.0_f32)
                    .show_ui(ui, |ui| {
                        for preset in sim::systems::RealismPreset::ALL {
                            ui.selectable_value(
                                &mut state.realism_preset,
                                preset,
                                preset.label(),
                            )
                            .on_hover_text(preset.description());
                        }
                    });
            });
        });
        ui.add_space(2.0_f32);
        ui.label(
            egui::RichText::new(state.realism_preset.description())
                .monospace()
                .size(9.0_f32)
                .color(TEXT_MUTED),
        );
    });
}

fn paint_sun_diagram(painter: &egui::Painter, rect: Rect, elevation_deg: f32) {
    let sky_bg = Color32::from_rgb(11, 15, 20);
    painter.rect_filled(rect, RADIUS, sky_bg);

    let horizon_y = rect.bottom() - 24.0_f32;
    let cx = rect.left() + rect.width() * 0.34_f32;
    let arc_r = (horizon_y - rect.top() - 12.0_f32).clamp(28.0_f32, 54.0_f32);
    let sun_color = Color32::from_rgb(232, 201, 122); // #E8C97A warm muted amber

    // Dark lunar regolith ground strip below horizon.
    let ground_rect = Rect::from_min_max(
        Pos2::new(rect.left() + 1.0_f32, horizon_y),
        Pos2::new(rect.right() - 1.0_f32, rect.bottom() - 1.0_f32),
    );
    let is_day = elevation_deg >= 0.0_f32;
    let ground_col = if is_day {
        Color32::from_rgb(38, 42, 48)
    } else {
        Color32::from_rgb(22, 27, 36)
    };
    painter.rect_filled(ground_rect, 0.0_f32, ground_col);

    // Subtle dashed 0°–90° elevation arc + tick marks (0°, 30°, 60°, 90°).
    let arc_stroke = Stroke::new(0.8_f32, Color32::from_rgba_unmultiplied(180, 194, 212, 68));
    for seg in 0..18 {
        if seg % 2 == 1 {
            continue;
        }
        let a0 = std::f32::consts::PI - (seg as f32 / 18.0_f32) * std::f32::consts::FRAC_PI_2;
        let a1 = std::f32::consts::PI - ((seg + 1) as f32 / 18.0_f32) * std::f32::consts::FRAC_PI_2;
        let p0 = Pos2::new(cx + a0.cos() * arc_r, horizon_y - a0.sin() * arc_r);
        let p1 = Pos2::new(cx + a1.cos() * arc_r, horizon_y - a1.sin() * arc_r);
        painter.line_segment([p0, p1], arc_stroke);
    }
    for tick_deg in [0_i32, 30, 60, 90] {
        let a = std::f32::consts::PI - (tick_deg as f32).to_radians();
        let inner = Pos2::new(cx + a.cos() * (arc_r - 3.0_f32), horizon_y - a.sin() * (arc_r - 3.0_f32));
        let outer = Pos2::new(cx + a.cos() * (arc_r + 3.0_f32), horizon_y - a.sin() * (arc_r + 3.0_f32));
        painter.line_segment([inner, outer], Stroke::new(0.9_f32, Color32::from_rgba_unmultiplied(200, 210, 224, 95)));
    }

    // Shaped lunar ridge / crater lip seated on the horizon.
    let crest_x = cx + 6.0_f32;
    let crest_h = 13.0_f32;
    let ridge_pts = vec![
        Pos2::new(crest_x - 28.0_f32, horizon_y),
        Pos2::new(crest_x - 16.0_f32, horizon_y - 6.0_f32),
        Pos2::new(crest_x, horizon_y - crest_h),
        Pos2::new(crest_x + 9.0_f32, horizon_y - 4.5_f32),
        Pos2::new(crest_x + 18.0_f32, horizon_y),
    ];
    painter.add(Shape::convex_polygon(
        ridge_pts.clone(),
        if is_day {
            Color32::from_rgb(56, 62, 70)
        } else {
            Color32::from_rgb(30, 35, 44)
        },
        Stroke::NONE,
    ));
    painter.add(Shape::line(
        ridge_pts,
        Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(210, 218, 228, 125)),
    ));

    if is_day {
        let clamped_el = elevation_deg.clamp(0.0_f32, 90.0_f32);
        let elev_r = clamped_el.to_radians();
        let sun_a = std::f32::consts::PI - elev_r;
        let sun_pos = Pos2::new(cx + sun_a.cos() * arc_r, horizon_y - sun_a.sin() * arc_r);

        // Grazing ray across ridge crest and shadow wedge scaled by cot(elevation).
        let cot = (elev_r.cos() / elev_r.sin().max(0.06_f32)).max(0.0_f32);
        let shadow_len = (crest_h * cot).min(rect.right() - crest_x - 8.0_f32);
        let shadow_tip = Pos2::new(crest_x + shadow_len, horizon_y);
        painter.line_segment(
            [sun_pos, shadow_tip],
            Stroke::new(0.9_f32, Color32::from_rgba_unmultiplied(232, 201, 122, 125)),
        );
        let wedge = vec![
            Pos2::new(crest_x, horizon_y - crest_h),
            Pos2::new(crest_x, horizon_y),
            shadow_tip,
        ];
        painter.add(Shape::convex_polygon(
            wedge,
            Color32::from_rgba_unmultiplied(5, 7, 11, 185),
            Stroke::NONE,
        ));
        painter.rect_filled(
            Rect::from_min_max(
                Pos2::new(crest_x, horizon_y),
                Pos2::new(shadow_tip.x, horizon_y + 5.0_f32),
            ),
            0.0_f32,
            Color32::from_rgba_unmultiplied(4, 6, 9, 235),
        );

        // Crisp amber Sun disc with 8 short radial tick rays (zero neon glow).
        for k in 0..8 {
            let ray_a = (k as f32) * std::f32::consts::FRAC_PI_4;
            let r0 = 6.2_f32;
            let r1 = 8.6_f32;
            painter.line_segment(
                [
                    Pos2::new(sun_pos.x + ray_a.cos() * r0, sun_pos.y + ray_a.sin() * r0),
                    Pos2::new(sun_pos.x + ray_a.cos() * r1, sun_pos.y + ray_a.sin() * r1),
                ],
                Stroke::new(1.0_f32, sun_color),
            );
        }
        painter.circle_filled(sun_pos, 4.4_f32, sun_color);

        let phase_tag = if clamped_el < 10.0_f32 {
            "LOW GRAZING"
        } else if clamped_el < 24.0_f32 {
            "MID SUN"
        } else {
            "HIGH SUN"
        };
        painter.text(
            Pos2::new(rect.right() - 10.0_f32, rect.top() + 14.0_f32),
            Align2::RIGHT_CENTER,
            format!("EL +{clamped_el:.1}°"),
            FontId::monospace(10.5_f32),
            sun_color,
        );
        painter.text(
            Pos2::new(rect.right() - 10.0_f32, rect.top() + 28.0_f32),
            Align2::RIGHT_CENTER,
            phase_tag,
            FontId::monospace(8.5_f32),
            TEXT_MUTED,
        );
    } else {
        // Lunar night: Sun clearly below the horizon line with dashed vertical connector.
        let night_pos = Pos2::new(cx - arc_r * 0.68_f32, horizon_y + 12.0_f32);
        let top_pt = Pos2::new(night_pos.x, horizon_y);
        painter.line_segment(
            [top_pt, Pos2::new(night_pos.x, night_pos.y - 4.5_f32)],
            Stroke::new(0.9_f32, Color32::from_rgba_unmultiplied(150, 166, 188, 120)),
        );
        painter.circle_stroke(
            night_pos,
            4.2_f32,
            Stroke::new(1.1_f32, Color32::from_rgb(138, 152, 174)),
        );
        painter.rect_filled(
            Rect::from_min_max(
                Pos2::new(rect.left() + 1.0_f32, horizon_y),
                Pos2::new(rect.right() - 1.0_f32, horizon_y + 5.0_f32),
            ),
            0.0_f32,
            Color32::from_rgba_unmultiplied(6, 9, 14, 175),
        );
        painter.text(
            Pos2::new(rect.right() - 10.0_f32, rect.top() + 14.0_f32),
            Align2::RIGHT_CENTER,
            format!("EL {elevation_deg:.1}°"),
            FontId::monospace(10.5_f32),
            Color32::from_rgb(164, 178, 198),
        );
        painter.text(
            Pos2::new(rect.right() - 10.0_f32, rect.top() + 28.0_f32),
            Align2::RIGHT_CENTER,
            "BELOW HORIZON",
            FontId::monospace(8.5_f32),
            TEXT_MUTED,
        );
    }

    // Crisp HORIZON line & label.
    painter.line_segment(
        [Pos2::new(rect.left() + 4.0_f32, horizon_y), Pos2::new(rect.right() - 4.0_f32, horizon_y)],
        Stroke::new(1.1_f32, HAIRLINE_STRONG),
    );
    painter.text(
        Pos2::new(rect.right() - 10.0_f32, ground_rect.bottom() - 8.0_f32),
        Align2::RIGHT_CENTER,
        "HORIZON",
        FontId::monospace(8.0_f32),
        Color32::from_rgba_unmultiplied(186, 196, 210, 145),
    );
    painter.rect_stroke(rect, RADIUS, Stroke::new(1.0_f32, HAIRLINE), StrokeKind::Inside);
}

fn draw_epoch_card(ui: &mut Ui, state: &mut MissionConfigState) {
    draw_card_frame(ui, "EPOCH / UTC", |ui| {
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

        ui.add_space(4.0_f32);
        // 7 Quick UTC Presets (Now, Local Dawn, Local Noon, Local Dusk, Lunar Night, Full Earth, Artemis II)
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = Vec2::new(4.0_f32, 3.0_f32);
            let chips: [(&str, &str); 7] = [
                ("Now", "now"),
                ("Local Dawn", "dawn"),
                ("Local Noon", "noon"),
                ("Local Dusk", "dusk"),
                ("Lunar Night", "night"),
                ("Full Earth", "full_earth"),
                ("Artemis II", "artemis_ii"),
            ];
            for (lbl, key) in chips {
                let btn = ui.add(
                    egui::Button::new(egui::RichText::new(lbl).monospace().size(9.5_f32).color(TEXT_PRIMARY))
                        .min_size(Vec2::new(0.0, 19.0)),
                );
                if btn.clicked() {
                    match key {
                        "now" => state.apply_epoch_now(),
                        "artemis_ii" => state.apply_epoch_artemis_ii(),
                        mode => state.apply_epoch_quick_search(mode),
                    }
                }
            }
        });

        ui.add_space(5.0_f32);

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

        ui.add_space(3.0_f32);
        ui.label(
            egui::RichText::new(state.lunar_solar_time_string())
                .monospace()
                .size(9.5_f32)
                .color(TEXT_MUTED),
        );
        let (dsn_str, dsn_ok) = state.dsn_visibility_preview();
        ui.label(
            egui::RichText::new(dsn_str)
                .monospace()
                .size(9.5_f32)
                .color(if dsn_ok {
                    Color32::from_rgb(120, 204, 142)
                } else {
                    Color32::from_rgb(230, 174, 78)
                }),
        );
    });
}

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


/// Split `[lon_min, lon_max]` into non-wrapping `[0°, 360°]` equirectangular texture segments.
/// Guards against IEEE 754 `(-eps).rem_euclid(360.0) == 360.0` stalling at the prime meridian.
fn longitude_texture_segments(lon_min: f64, lon_max: f64) -> Vec<(f64, f64, f64, f64)> {
    let mut out = Vec::new();
    let mut cursor = lon_min;
    let mut guard = 0usize;
    while cursor < lon_max - 1e-6 && guard < 16 {
        guard += 1;
        let mut tex_l0 = cursor.rem_euclid(360.0);
        if tex_l0 >= 360.0 - 1e-9 {
            tex_l0 = 0.0;
        }
        let step = (360.0 - tex_l0).max(1e-3);
        let seg_max = (cursor + step).min(lon_max);
        let tex_l1 = (tex_l0 + (seg_max - cursor)).min(360.0);
        out.push((cursor, seg_max, tex_l0, tex_l1));
        cursor = seg_max;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn longitude_segments_do_not_hang_across_prime_meridian() {
        for center_lon in [14.54_f64, 0.0, -14.54, 14.9999999999, 179.0, -179.0] {
            let (lon_min, lon_max, _, _) = map_site_bounds(-11.8250, center_lon);
            let segs = longitude_texture_segments(lon_min, lon_max);
            assert!(!segs.is_empty(), "expected segments for center_lon={center_lon}");
            assert!(segs.len() <= 2, "expected <= 2 segments for 30 deg span, got {}", segs.len());
            assert!((segs.first().unwrap().0 - lon_min).abs() < 1e-9);
            assert!((segs.last().unwrap().1 - lon_max).abs() < 1e-6);
            for &(_, _, tl0, tl1) in &segs {
                assert!(tl0 >= 0.0 && tl0 < 360.0);
                assert!(tl1 > tl0 && tl1 <= 360.0);
            }
        }
    }
}


#[cfg(test)]
mod phase4e_selector_tests {
    use super::*;

    #[test]
    fn lunar_globe_disk_is_isotropic_one_to_one() {
        let out_h = 260_u32;
        let out_w = ((out_h as f32) * (650.0_f32 / 280.0_f32)).round() as u32;
        let img = render_3d_moon_globe(None, 7.5, -58.9, 10.0, -58.9, 2.65, true, out_w, out_h);
        let bg = Color32::from_rgb(7, 10, 15);
        let (mut min_x, mut max_x, mut min_y, mut max_y) = (usize::MAX, 0usize, usize::MAX, 0usize);
        for y in 0..img.size[1] {
            for x in 0..img.size[0] {
                if img.pixels[y * img.size[0] + x] != bg {
                    min_x = min_x.min(x);
                    max_x = max_x.max(x);
                    min_y = min_y.min(y);
                    max_y = max_y.max(y);
                }
            }
        }
        let disk_w = (max_x - min_x + 1) as i32;
        let disk_h = (max_y - min_y + 1) as i32;
        assert!(disk_w > 100 && disk_h > 100, "disk too small: {disk_w}x{disk_h}");
        assert!(
            (disk_w - disk_h).abs() <= 1,
            "lunar globe disk must be 1:1 circular, got {disk_w}x{disk_h}"
        );
    }

    #[test]
    fn keplerian_orbit_100x120_is_true_unscaled_radius() {
        let rp = visual_orbit_radius(100.0);
        let ra = visual_orbit_radius(120.0);
        assert!((rp - 1.057557).abs() < 0.001, "expected 1.0576 R_moon, got {rp}");
        assert!((ra - 1.069069).abs() < 0.001, "expected 1.0691 R_moon, got {ra}");
    }
}
