//! Phase 4F Run 3 — Interactive KSP-Style Orbital Map View (`M` key).
//!
//! Renders a detailed 1:1 isotropic 3D lunar globe via `LookdevSession` (`LookdevView::Orbital`,
//! live ephemeris `L_sun` albedo/terminator, Earth, starfield) with pixel-locked true-scale 3D
//! Keplerian trajectory overlay, analytic lunar-sphere depth occlusion (solid near arc / dashed
//! occluded far arc), `Ap`/`Pe` and `AN`/`DN` annotations, suborbital surface impact marker,
//! active landing-site pin, and toggleable subtle lunar landmark/crater labels.

use egui::{Align2, Color32, CornerRadius, FontId, Pos2, Rect, Sense, Shape, Stroke, StrokeKind, Ui, Vec2};
use glam::DVec3;
use render::LookdevCameraPose;
use sim::constants::MOON_RADIUS_M;
use sim::constants::MOON_MU_M3_S2;
use sim::maneuver::{evaluate_maneuver_node, pnr_basis, ManeuverNode, ManeuverPreview, SoiCrossing};
use sim::monte_carlo::{run_monte_carlo, MonteCarloConfig, MonteCarloSummary};
use sim::orbit::{full_orbital_elements, propagate_kepler, sample_orbit_trajectory, FullOrbitalElements};

/// Focus target for the Map View orbital camera.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MapFocus {
    Moon,
    Craft,
}

impl MapFocus {
    pub fn label(self) -> &'static str {
        match self {
            MapFocus::Moon => "MOON",
            MapFocus::Craft => "CRAFT",
        }
    }
}

/// Active pull handle axis on the 3D Map View Maneuver Node gizmo.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ManeuverHandleAxis {
    Prograde,
    Retrograde,
    Normal,
    AntiNormal,
    RadialOut,
    RadialIn,
}

/// Collapsible subsection state for the Map View Maneuver Node Editor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ManeuverSections {
    pub inputs: bool,
    pub burn: bool,
}

impl Default for ManeuverSections {
    fn default() -> Self {
        Self {
            inputs: true,
            burn: true,
        }
    }
}

impl ManeuverSections {
    pub fn is_compact(&self) -> bool {
        !self.inputs
    }
    pub fn set_compact(&mut self, compact: bool) {
        if compact {
            self.inputs = false;
            self.burn = true;
        } else {
            *self = Self::default();
        }
    }
}

/// Interactive camera & display state for Map View (`M`).
#[derive(Debug, Clone)]
pub struct MapViewState {
    pub active: bool,
    pub focus: MapFocus,
    /// Camera azimuth around Lunar North Pole (+Y), degrees east of +X.
    pub yaw_deg: f64,
    /// Camera elevation above lunar equatorial plane, degrees in [-82, +82].
    pub pitch_deg: f64,
    /// Camera distance from active focus target in metres (log-zoom).
    pub distance_m: f64,
    /// Vertical field of view (degrees) matched verbatim between 3D GPU render & 2D vector overlay.
    pub fovy_deg: f32,
    /// Toggleable subtle lunar crater & mare labels.
    pub show_crater_labels: bool,
    /// Whether initial framing has been seeded from craft/Sun geometry.
    pub initialized: bool,
    /// Whether `Orbit Info` was auto-opened on entering Map View.
    pub auto_opened_orbit_info: bool,
    /// Phase 10: Active planned Maneuver Node (click trajectory or `+ Node` to place).
    pub maneuver_node: Option<ManeuverNode>,
    /// Phase 10: Cached post-burn preview for the active Maneuver Node.
    pub maneuver_preview: Option<ManeuverPreview>,
    /// Phase 10: One-click `Align RCAH to Node` target lock indicator.
    pub rcah_node_locked: bool,
    /// Phase 10: Currently dragged PNR pull handle on the Map View viewport.
    pub dragging_handle: Option<ManeuverHandleAxis>,
    /// Phase 10: Toggleable Monte Carlo `3σ` landing ellipse overlay.
    pub show_3sigma_ellipse: bool,
    /// Phase 10: Cached or JSON-loaded `3σ` landing dispersal summary.
    pub mc_summary: Option<MonteCarloSummary>,
    /// Phase 14a.4: Collapsible subsection state for the Maneuver Node Editor.
    pub maneuver_sec: ManeuverSections,
}

impl Default for MapViewState {
    fn default() -> Self {
        Self {
            active: false,
            focus: MapFocus::Moon,
            yaw_deg: -58.0,
            pitch_deg: 22.0,
            distance_m: 8_800_000.0,
            fovy_deg: 38.0,
            show_crater_labels: true,
            initialized: false,
            auto_opened_orbit_info: false,
            maneuver_node: None,
            maneuver_preview: None,
            rcah_node_locked: false,
            dragging_handle: None,
            show_3sigma_ellipse: false,
            mc_summary: None,
            maneuver_sec: ManeuverSections::default(),
        }
    }
}

impl MapViewState {
    /// Load a `3σ` dispersal summary from a Stage 1 `mc_dispersal` JSON report, or compute one
    /// deterministically off-render (< 0.2 ms for 200 runs) if none is loaded yet.
    pub fn ensure_mc_summary(
        &mut self,
        site_lat_deg: f64,
        site_lon_deg: f64,
        site_name: &str,
        craft_id: &str,
    ) -> &MonteCarloSummary {
        let needs_rebuild = match &self.mc_summary {
            Some(s) => {
                (s.target_lat_deg - site_lat_deg).abs() > 1e-3
                    || (s.target_lon_deg - site_lon_deg).abs() > 1e-3
            }
            None => true,
        };
        if needs_rebuild {
            let mut cfg = MonteCarloConfig::default();
            cfg.num_runs = 200;
            cfg.seed = 42;
            cfg.craft_id = craft_id.to_owned();
            cfg.site_name = site_name.to_owned();
            cfg.target_lat_deg = site_lat_deg;
            cfg.target_lon_deg = site_lon_deg;
            let (_, summary) = run_monte_carlo(&cfg);
            self.mc_summary = Some(summary);
        }
        self.mc_summary.as_ref().expect("mc_summary initialized")
    }

    /// Load a `MonteCarloSummary` directly from a `mc_dispersal` JSON file.
    pub fn load_mc_summary_json(&mut self, path: &std::path::Path) -> Result<(), String> {
        let raw = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
        #[derive(serde::Deserialize)]
        struct Wrapper {
            summary: MonteCarloSummary,
        }
        if let Ok(w) = serde_json::from_str::<Wrapper>(&raw) {
            self.mc_summary = Some(w.summary);
            return Ok(());
        }
        let s: MonteCarloSummary = serde_json::from_str(&raw).map_err(|e| e.to_string())?;
        self.mc_summary = Some(s);
        Ok(())
    }

    /// Place a default maneuver node ahead on the current orbit.
    pub fn place_maneuver_node(&mut self, t_epoch_s: f64, dv_pnr_mps: [f64; 3]) {
        self.maneuver_node = Some(ManeuverNode {
            id: 1,
            name: "MN-1".to_owned(),
            t_epoch_s,
            dv_pnr_mps,
            finite_burn: true,
        });
        self.rcah_node_locked = false;
    }
}

impl MapViewState {
    /// Frame the 1:1 lunar globe, live sunlit terminator, and full spacecraft orbit cleanly.
    pub fn reset_framing(&mut self, craft_pos_mci: [f64; 3], craft_vel_mci: [f64; 3], jd_utc: f64) {
        let p = DVec3::from_array(craft_pos_mci);
        let elems = full_orbital_elements(craft_pos_mci, craft_vel_mci, MOON_RADIUS_M);
        let sky = sim::ephemeris::lunar_sky(jd_utc);
        let sun = DVec3::from_array(sky.sun_dir).normalize_or(DVec3::X);

        // Frame the spacecraft hemisphere cleanly (including high-latitude South Pole sites like Nobile)
        // while keeping a slight angular offset toward the Sun so the terminator reads clearly.
        let craft_dir = p.normalize_or(DVec3::X);
        let craft_lat = craft_dir.y.clamp(-1.0, 1.0).asin().to_degrees();
        let blend = if craft_lat.abs() > 50.0 {
            (craft_dir * 0.84 + sun * 0.16).normalize_or(craft_dir)
        } else {
            (craft_dir * 0.58 + sun * 0.42).normalize_or(craft_dir)
        };
        let yaw = blend.z.atan2(blend.x).to_degrees();
        let pitch = if craft_lat.abs() > 50.0 {
            (craft_lat * 0.78).clamp(-72.0, 72.0)
        } else {
            (blend.y.clamp(-0.9, 0.9).asin().to_degrees() * 0.55 + 20.0).clamp(-68.0, 68.0)
        };

        self.focus = MapFocus::Moon;
        self.yaw_deg = yaw;
        self.pitch_deg = pitch;

        // Fit apoapsis + Moon cleanly inside 38 deg vertical FOV with generous HUD breathing room.
        let max_r = if elems.apoapsis_alt_m.is_finite() && elems.apoapsis_alt_m > 0.0 {
            (MOON_RADIUS_M + elems.apoapsis_alt_m).max(p.length())
        } else {
            p.length().max(MOON_RADIUS_M * 1.15)
        };
        let half_fov = (self.fovy_deg as f64 * 0.5).to_radians().tan();
        let fit_dist = (max_r / (half_fov * 0.58)).clamp(5_200_000.0, 22_000_000.0);
        self.distance_m = fit_dist;
        self.initialized = true;
    }

    pub fn orbit(&mut self, dx_px: f32, dy_px: f32, sensitivity: f32, invert_y: bool) {
        let sens = sensitivity.clamp(0.3, 2.5) as f64;
        let y_sign = if invert_y { 1.0 } else { -1.0 };
        self.yaw_deg = (self.yaw_deg + dx_px as f64 * 0.28 * sens).rem_euclid(360.0);
        self.pitch_deg = (self.pitch_deg + dy_px as f64 * 0.24 * sens * y_sign).clamp(-82.0, 82.0);
    }

    pub fn zoom(&mut self, scroll_delta: f32) {
        let factor = (-scroll_delta as f64 * 0.0018).exp();
        let (min_d, max_d) = match self.focus {
            MapFocus::Moon => (2_400_000.0, 38_000_000.0),
            MapFocus::Craft => (180_000.0, 28_000_000.0),
        };
        self.distance_m = (self.distance_m * factor).clamp(min_d, max_d);
    }

    pub fn toggle_focus(&mut self) {
        self.focus = match self.focus {
            MapFocus::Moon => {
                self.distance_m = self.distance_m.clamp(350_000.0, 9_500_000.0);
                MapFocus::Craft
            }
            MapFocus::Craft => {
                self.distance_m = self.distance_m.clamp(4_500_000.0, 24_000_000.0);
                MapFocus::Moon
            }
        };
    }

    /// Build exact `LookdevCameraPose` + matching analytic projection basis for Map View.
    pub fn build_camera(
        &self,
        craft_pos_mci: [f64; 3],
        jd_utc: f64,
    ) -> (LookdevCameraPose, MapCameraBasis) {
        let target = match self.focus {
            MapFocus::Moon => DVec3::ZERO,
            MapFocus::Craft => DVec3::from_array(craft_pos_mci),
        };
        let yaw = self.yaw_deg.to_radians();
        let pitch = self.pitch_deg.to_radians();
        let cp = pitch.cos();
        let dir = DVec3::new(cp * yaw.cos(), pitch.sin(), cp * yaw.sin()).normalize();
        let eye = target + dir * self.distance_m;
        let up_hint = DVec3::Y;

        let sky = sim::ephemeris::lunar_sky(jd_utc);
        let sun_dir = glam::Vec3::new(
            sky.sun_dir[0] as f32,
            sky.sun_dir[1] as f32,
            sky.sun_dir[2] as f32,
        )
        .normalize();

        let z_near = ((self.distance_m - MOON_RADIUS_M) * 0.02).clamp(2_000.0, 120_000.0) as f32;

        let pose = LookdevCameraPose {
            eye,
            target,
            up: Some(up_hint),
            z_near,
            fovy_deg: self.fovy_deg,
            sun_dir: Some(sun_dir),
            ambient: Some(0.011),
            exposure: Some(2.35),
        };
        let basis = MapCameraBasis::new(eye, target, up_hint, self.fovy_deg as f64);
        (pose, basis)
    }
}

/// Exact right-handed perspective camera matching `render::camera::look_at_camera_relative`
/// and `render::camera::perspective_reversed_z`.
#[derive(Debug, Clone, Copy)]
pub struct MapCameraBasis {
    pub eye: DVec3,
    pub forward: DVec3,
    pub right: DVec3,
    pub cam_up: DVec3,
    pub fovy_rad: f64,
}

impl MapCameraBasis {
    pub fn new(eye: DVec3, target: DVec3, up_hint: DVec3, fovy_deg: f64) -> Self {
        let forward = (target - eye).normalize_or(DVec3::NEG_Z);
        let right_raw = forward.cross(up_hint);
        let right = if right_raw.length_squared() > 1e-10 {
            right_raw.normalize()
        } else {
            DVec3::X
        };
        let cam_up = right.cross(forward).normalize_or(DVec3::Y);
        Self {
            eye,
            forward,
            right,
            cam_up,
            fovy_rad: fovy_deg.to_radians(),
        }
    }

    /// Project a 3D MCI point (metres) into egui screen coordinates inside `viewport`.
    /// Returns `(screen_pos, forward_depth_m)` when the point is strictly in front of the camera.
    pub fn project(&self, world_mci: DVec3, viewport: Rect) -> Option<(Pos2, f64)> {
        let rel = world_mci - self.eye;
        let depth = rel.dot(self.forward);
        if depth <= 10.0 {
            return None;
        }
        let aspect = (viewport.width() / viewport.height().max(1.0)) as f64;
        let f = 1.0 / (self.fovy_rad * 0.5).tan();
        let vx = rel.dot(self.right);
        let vy = rel.dot(self.cam_up);
        let ndc_x = (vx * (f / aspect)) / depth;
        let ndc_y = (vy * f) / depth;
        if !ndc_x.is_finite() || !ndc_y.is_finite() {
            return None;
        }
        let sx = viewport.left() + ((ndc_x * 0.5 + 0.5) as f32) * viewport.width();
        let sy = viewport.top() + ((0.5 - ndc_y * 0.5) as f32) * viewport.height();
        Some((Pos2::new(sx, sy), depth))
    }

    /// Analytic ray-sphere occlusion test against the lunar globe (`R = moon_radius_m`).
    /// Returns `true` when the segment from `self.eye` to `world_mci` intersects the Moon sphere
    /// strictly before reaching `world_mci` (so the point lies behind the lunar disc).
    pub fn is_occluded_by_moon(&self, world_mci: DVec3, moon_radius_m: f64) -> bool {
        let d = world_mci - self.eye;
        let a = d.length_squared();
        if a < 1.0 {
            return false;
        }
        // Slight inset (0.9985 R) ensures surface pins/labels on the front limb are never self-occluded.
        let r_occ = moon_radius_m * 0.9985;
        let b = 2.0 * self.eye.dot(d);
        let c = self.eye.length_squared() - r_occ * r_occ;
        let disc = b * b - 4.0 * a * c;
        if disc <= 0.0 {
            return false;
        }
        let sq = disc.sqrt();
        let t1 = (-b - sq) / (2.0 * a);
        let t2 = (-b + sq) / (2.0 * a);
        (t1 > 1e-4 && t1 < 0.996) || (t2 > 1e-4 && t2 < 0.996)
    }
}

/// Curated lunar landmarks and craters for toggleable subtle Map View labels.
pub struct MapLandmark {
    pub name: &'static str,
    pub lat_deg: f64,
    pub lon_east_deg: f64,
    pub is_mare: bool,
}

pub const MAP_LANDMARKS: &[MapLandmark] = &[
    // South polar & Artemis/IM craters
    MapLandmark { name: "Nobile Crater", lat_deg: -85.2, lon_east_deg: 53.5, is_mare: false },
    MapLandmark { name: "de Gerlache Crater", lat_deg: -88.5, lon_east_deg: -87.1, is_mare: false },
    MapLandmark { name: "Shackleton", lat_deg: -89.67, lon_east_deg: 0.0, is_mare: false },
    MapLandmark { name: "Malapert A", lat_deg: -80.4, lon_east_deg: 1.4, is_mare: false },
    // Major craters & swirl
    MapLandmark { name: "Reiner Gamma", lat_deg: 7.59, lon_east_deg: -58.73, is_mare: false },
    MapLandmark { name: "Tycho", lat_deg: -43.31, lon_east_deg: -11.36, is_mare: false },
    MapLandmark { name: "Copernicus", lat_deg: 9.62, lon_east_deg: -20.08, is_mare: false },
    MapLandmark { name: "Clavius", lat_deg: -58.4, lon_east_deg: -14.4, is_mare: false },
    MapLandmark { name: "Plato", lat_deg: 51.6, lon_east_deg: -9.3, is_mare: false },
    MapLandmark { name: "Aristarchus", lat_deg: 23.73, lon_east_deg: -47.49, is_mare: false },
    MapLandmark { name: "Kepler", lat_deg: 8.12, lon_east_deg: -38.01, is_mare: false },
    MapLandmark { name: "Grimaldi", lat_deg: -5.2, lon_east_deg: -68.6, is_mare: false },
    MapLandmark { name: "Tsiolkovskiy", lat_deg: -20.4, lon_east_deg: 129.1, is_mare: false },
    MapLandmark { name: "Orientale Basin", lat_deg: -19.4, lon_east_deg: -92.8, is_mare: true },
    // Major Maria
    MapLandmark { name: "Oceanus Procellarum", lat_deg: 18.4, lon_east_deg: -57.4, is_mare: true },
    MapLandmark { name: "Mare Imbrium", lat_deg: 32.8, lon_east_deg: -15.6, is_mare: true },
    MapLandmark { name: "Mare Tranquillitatis", lat_deg: 8.5, lon_east_deg: 31.4, is_mare: true },
    MapLandmark { name: "Mare Serenitatis", lat_deg: 28.0, lon_east_deg: 17.5, is_mare: true },
    MapLandmark { name: "Mare Crisium", lat_deg: 17.0, lon_east_deg: 59.1, is_mare: true },
    MapLandmark { name: "Mare Nubium", lat_deg: -21.3, lon_east_deg: -16.6, is_mare: true },
    MapLandmark { name: "Mare Fecunditatis", lat_deg: -7.8, lon_east_deg: 51.3, is_mare: true },
];

pub fn lat_lon_to_mci(lat_deg: f64, lon_east_deg: f64, radius_m: f64) -> DVec3 {
    let lat = lat_deg.to_radians();
    let lon = lon_east_deg.to_radians();
    DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()) * radius_m
}

pub fn fmt_map_alt(alt_m: f64) -> String {
    if !alt_m.is_finite() {
        "ESC".to_owned()
    } else if alt_m.abs() >= 10_000.0 {
        format!("{:.1} km", alt_m / 1_000.0)
    } else {
        format!("{:.0} m", alt_m)
    }
}

pub fn fmt_map_eta(secs: Option<f64>) -> String {
    let Some(s) = secs else {
        return "--:--".to_owned();
    };
    if !s.is_finite() || s < 0.0 {
        return "--:--".to_owned();
    }
    let total = s.round() as u64;
    let h = total / 3600;
    let m = (total % 3600) / 60;
    let sec = total % 60;
    if h > 0 {
        format!("T-{h}h {:02}m {:02}s", m, sec)
    } else {
        format!("T-{m:02}m {sec:02}s")
    }
}

pub fn fmt_period(secs: Option<f64>) -> String {
    let Some(s) = secs else {
        return "Hyperbolic".to_owned();
    };
    if !s.is_finite() || s <= 0.0 {
        return "Hyperbolic".to_owned();
    }
    let total = s.round() as u64;
    let h = total / 3600;
    let m = (total % 3600) / 60;
    let sec = total % 60;
    if h > 0 {
        format!("{h}h {m:02}m {sec:02}s")
    } else {
        format!("{m:02}m {sec:02}s")
    }
}

/// Read-only environmental and vehicle context for the quiet-dark Map View overlay.
#[derive(Clone, Copy, Debug)]
pub struct MapEnvContext<'a> {
    pub craft_label: &'a str,
    pub earth_dir_mci: Option<[f64; 3]>,
    pub sun_dir_mci: Option<[f64; 3]>,
    pub dsn_station: &'a str,
    pub dsn_link_live: bool,
    pub usable_prop_kg: f64,
}

impl Default for MapEnvContext<'_> {
    fn default() -> Self {
        Self {
            craft_label: "VEHICLE",
            earth_dir_mci: None,
            sun_dir_mci: None,
            dsn_station: "DSN",
            dsn_link_live: false,
            usable_prop_kg: 150.0,
        }
    }
}

/// Paint the complete 3D orbital vector overlay (backwards-compatible wrapper with default `MapEnvContext`).
#[allow(clippy::too_many_arguments)]
pub fn paint_map_overlay(
    ui: &mut Ui,
    viewport: Rect,
    basis: &MapCameraBasis,
    craft_pos_mci: [f64; 3],
    craft_vel_mci: [f64; 3],
    site_lat_deg: f64,
    site_lon_deg: f64,
    site_name: &str,
    t_now_s: f64,
    mass_kg: f64,
    thrust_n: f64,
    isp_s: f64,
    map_state: &mut MapViewState,
) -> FullOrbitalElements {
    let env = MapEnvContext::default();
    paint_map_overlay_ex(
        ui,
        viewport,
        basis,
        craft_pos_mci,
        craft_vel_mci,
        site_lat_deg,
        site_lon_deg,
        site_name,
        t_now_s,
        mass_kg,
        thrust_n,
        isp_s,
        map_state,
        &env,
    )
}

/// Paint the quiet-dark aerospace 3D orbital vector overlay (occluded trajectory, `Ap`/`Pe`,
/// `AN`/`DN`, suborbital impact marker, landing-site pin, DSN LOS arc, Sun limb terminator,
/// decluttered non-overlapping badges, and maneuver node planner).
#[allow(clippy::too_many_arguments)]
pub fn paint_map_overlay_ex(
    ui: &mut Ui,
    viewport: Rect,
    basis: &MapCameraBasis,
    craft_pos_mci: [f64; 3],
    craft_vel_mci: [f64; 3],
    site_lat_deg: f64,
    site_lon_deg: f64,
    site_name: &str,
    t_now_s: f64,
    mass_kg: f64,
    thrust_n: f64,
    isp_s: f64,
    map_state: &mut MapViewState,
    env: &MapEnvContext<'_>,
) -> FullOrbitalElements {
    use crate::theme::{
        ACT_CYAN, BG_VOID, BORDER_STRONG, CAUT_AMBER, DIM_NEUTRAL, LABEL_WHITE, NOM_GREEN,
        TEXT_SECONDARY, WARN_RED, XX_AMBER,
    };

    let p = ui.painter_at(viewport);
    let ppp = ui.ctx().pixels_per_point().max(1.0);
    let elems = full_orbital_elements(craft_pos_mci, craft_vel_mci, MOON_RADIUS_M);
    let traj = sample_orbit_trajectory(craft_pos_mci, craft_vel_mci, MOON_RADIUS_M, 240);

    // 1. Subtle lunar solar terminator arc + SUB-SOLAR limb chevron when sun_dir_mci provided.
    if let Some(s_arr) = env.sun_dir_mci {
        let s_dir = DVec3::from_array(s_arr).normalize_or_zero();
        if s_dir.length_squared() > 0.5 {
            let ref_up = if s_dir.y.abs() < 0.9 { DVec3::Y } else { DVec3::X };
            let u = s_dir.cross(ref_up).normalize();
            let v = s_dir.cross(u).normalize();
            let segs = 64usize;
            let mut prev_term: Option<Pos2> = None;
            let mut term_dash = 0.0_f32;
            for i in 0..=segs {
                let th = (i as f64 / segs as f64) * std::f64::consts::TAU;
                let pt3 = (u * th.cos() + v * th.sin()) * (MOON_RADIUS_M + 1200.0);
                let occ = basis.is_occluded_by_moon(pt3, MOON_RADIUS_M);
                if let Some((sp, _)) = basis.project(pt3, viewport) {
                    if !occ {
                        if let Some(pr) = prev_term {
                            let d = pr.distance(sp);
                            if d > 0.5 && d < 120.0 {
                                if ((term_dash / 6.0).floor() as i32) % 2 == 0 {
                                    p.line_segment([pr, sp], Stroke::new(1.0, BORDER_STRONG));
                                }
                                term_dash += d;
                            }
                        }
                        prev_term = Some(sp);
                    } else {
                        prev_term = None;
                    }
                } else {
                    prev_term = None;
                }
            }
            // Sun limb tick along s_dir
            let sub_pt = s_dir * (MOON_RADIUS_M + 1_800.0);
            let outer_pt = s_dir * (MOON_RADIUS_M * 1.24);
            if let (Some((sa, _)), Some((sb, _))) = (basis.project(sub_pt, viewport), basis.project(outer_pt, viewport)) {
                let dir2 = (sb - sa).normalized();
                if dir2.length_sq() > 0.5 && viewport.contains(sa) {
                    let tip = sa + dir2 * 26.0;
                    p.line_segment([sa, tip], Stroke::new(1.0, CAUT_AMBER));
                    let perp = Vec2::new(-dir2.y, dir2.x);
                    p.line_segment([tip, tip - dir2 * 5.0 + perp * 3.5], Stroke::new(1.0, CAUT_AMBER));
                    p.line_segment([tip, tip - dir2 * 5.0 - perp * 3.5], Stroke::new(1.0, CAUT_AMBER));
                    p.text(
                        tip + dir2 * 6.0,
                        Align2::CENTER_CENTER,
                        "SUN",
                        FontId::monospace(8.0),
                        CAUT_AMBER,
                    );
                }
            }
        }
    }

    // 2. True-scale 3D Keplerian trajectory (muted non-alarm #5CA6C8 1.5 px bound, CAUT_AMBER 1.6 px suborbital; NO glow!).
    let near_color = if elems.is_suborbital {
        CAUT_AMBER
    } else {
        Color32::from_rgb(0x5C, 0xA6, 0xC8)
    };
    let near_w = if elems.is_suborbital { 1.6_f32 } else { 1.5_f32 };
    let far_color = BORDER_STRONG;

    let mut near_run: Vec<Pos2> = Vec::new();
    let mut far_dash_acc = 0.0_f32;
    for pair in traj.windows(2) {
        let a3 = DVec3::from_array(pair[0]);
        let b3 = DVec3::from_array(pair[1]);
        let mid3 = (a3 + b3) * 0.5;
        let occluded = basis.is_occluded_by_moon(mid3, MOON_RADIUS_M);
        let Some((sa, _)) = basis.project(a3, viewport) else {
            if near_run.len() >= 2 {
                p.add(Shape::line(near_run.clone(), Stroke::new(near_w, near_color)));
            }
            near_run.clear();
            continue;
        };
        let Some((sb, _)) = basis.project(b3, viewport) else {
            if near_run.len() >= 2 {
                p.add(Shape::line(near_run.clone(), Stroke::new(near_w, near_color)));
            }
            near_run.clear();
            continue;
        };

        if occluded {
            if near_run.len() >= 2 {
                p.add(Shape::line(near_run.clone(), Stroke::new(near_w, near_color)));
            }
            near_run.clear();
            let seg_len = sa.distance(sb);
            if seg_len > 0.25 && seg_len < 400.0 {
                if (far_dash_acc % 10.0) < 5.0 {
                    p.line_segment([sa, sb], Stroke::new(1.1, far_color));
                }
                far_dash_acc += seg_len;
            }
        } else {
            if near_run.is_empty() {
                near_run.push(sa);
            }
            near_run.push(sb);
        }
    }
    if near_run.len() >= 2 {
        p.add(Shape::line(near_run, Stroke::new(near_w, near_color)));
    }

    // Screen-space badge & obstacle collision tracker (mission/orbital callouts always take priority over landmarks).
    let mut placed_badges: Vec<Rect> = Vec::with_capacity(32);
    // Reserve HUD chrome zones so orbital callouts never collide with fixed flight-deck overlays.
    placed_badges.push(Rect::from_min_max(
        Pos2::new(viewport.left(), viewport.top()),
        Pos2::new((viewport.left() + 476.0).min(viewport.right()), viewport.top() + 92.0),
    ));
    placed_badges.push(Rect::from_min_max(
        Pos2::new(viewport.center().x - 216.0, viewport.top()),
        Pos2::new(viewport.center().x + 216.0, viewport.top() + 114.0),
    ));
    placed_badges.push(crate::screens::hud::navball_cluster_rect(viewport).expand(6.0));
    placed_badges.push(crate::screens::hud::control_input_rect(viewport).expand(6.0));
    placed_badges.push(Rect::from_min_max(
        Pos2::new((viewport.right() - 242.0).max(viewport.left()), viewport.top() + 96.0),
        Pos2::new(viewport.right(), (viewport.top() + 490.0).min(viewport.bottom())),
    ));
    if map_state.maneuver_node.is_some() {
        placed_badges.push(Rect::from_min_max(
            Pos2::new(viewport.left(), viewport.top() + 92.0),
            Pos2::new((viewport.left() + 286.0).min(viewport.right()), (viewport.top() + 450.0).min(viewport.bottom())),
        ));
    }

    let moon_center_2d = basis
        .project(DVec3::ZERO, viewport)
        .map(|(mc, _)| mc)
        .unwrap_or_else(|| viewport.center());

    // Pre-reserve the active Maneuver Node's PNR pull-handle halo so other badges avoid the 6 drag knobs.
    if let Some(ref node) = map_state.maneuver_node {
        let dt_node = (node.t_epoch_s - t_now_s).max(0.0);
        let (r_node, _) = propagate_kepler(craft_pos_mci, craft_vel_mci, dt_node, MOON_MU_M3_S2);
        if let Some((sn, _)) = basis.project(DVec3::from_array(r_node), viewport) {
            if viewport.contains(sn) {
                placed_badges.push(Rect::from_center_size(sn, Vec2::new(108.0, 108.0)));
            }
        }
    }

    // Helper: outward radial unit vector from lunar disc center so left-limb & right-limb labels fan cleanly outward.
    let outward_from_moon = |sp: Pos2| -> Vec2 {
        let v = sp - moon_center_2d;
        if v.length_sq() > 16.0 {
            v.normalized()
        } else {
            Vec2::new(1.0, -0.35).normalized()
        }
    };

    // 3. Ascending & Descending Node markers (TEXT_SECONDARY neutral slate, ZERO lavender/purple).
    for (tag, pos_opt) in [("AN", elems.an_pos_mci), ("DN", elems.dn_pos_mci)] {
        if let Some(pos_arr) = pos_opt {
            let pos3 = DVec3::from_array(pos_arr);
            let occ = basis.is_occluded_by_moon(pos3, MOON_RADIUS_M);
            if let Some((sp, _)) = basis.project(pos3, viewport) {
                if viewport.shrink(24.0).contains(sp) {
                    let col = if occ { TEXT_SECONDARY } else { LABEL_WHITE };
                    draw_diamond(&p, sp, 4.0, col);
                    p.line_segment([Pos2::new(sp.x - 6.5, sp.y), Pos2::new(sp.x + 6.5, sp.y)], Stroke::new(1.0, col));
                    let lbl_r = Rect::from_min_size(Pos2::new(sp.x + 7.0, sp.y - 7.0), Vec2::new(20.0, 14.0));
                    p.text(
                        Pos2::new(sp.x + 8.0, sp.y),
                        Align2::LEFT_CENTER,
                        tag,
                        FontId::monospace(9.0),
                        col,
                    );
                    placed_badges.push(lbl_r.expand(2.0));
                }
            }
        }
    }

    // 4. Live Spacecraft sharp vector chevron + DSN LOS arc + active `env.craft_label` (highest badge priority).
    let craft3 = DVec3::from_array(craft_pos_mci);
    let craft_occ = basis.is_occluded_by_moon(craft3, MOON_RADIUS_M);
    if let Some((sp, _)) = basis.project(craft3, viewport) {
        if viewport.contains(sp) {
            // DSN Line-Of-Sight vector arc toward Earth
            if let Some(e_arr) = env.earth_dir_mci {
                let e_dir = DVec3::from_array(e_arr).normalize_or_zero();
                if e_dir.length_squared() > 0.5 {
                    let far_pt = craft3 + e_dir * (MOON_RADIUS_M * 0.95);
                    if let Some((se, _)) = basis.project(far_pt, viewport) {
                        let d2 = (se - sp).normalized();
                        if d2.length_sq() > 0.5 {
                            let los_len = 86.0_f32;
                            let los_end = sp + d2 * los_len;
                            let los_col = if env.dsn_link_live { NOM_GREEN } else { XX_AMBER };
                            if env.dsn_link_live {
                                p.line_segment([sp + d2 * 10.0, los_end], Stroke::new(1.1, los_col));
                            } else {
                                crate::synoptics::paint_dashed_line(&p, sp + d2 * 10.0, los_end, Stroke::new(1.1, los_col), 4.0, 3.0);
                            }
                            let los_lbl = if env.dsn_link_live {
                                format!("LOS {}", env.dsn_station)
                            } else {
                                "LOS OCC".to_owned()
                            };
                            let los_pos = los_end + d2 * 6.0;
                            p.text(
                                los_pos,
                                Align2::LEFT_CENTER,
                                &los_lbl,
                                FontId::monospace(8.0),
                                los_col,
                            );
                            placed_badges.push(Rect::from_min_size(
                                Pos2::new(los_pos.x - 2.0, los_pos.y - 7.0),
                                Vec2::new(los_lbl.len() as f32 * 5.2 + 6.0, 14.0),
                            ));
                        }
                    }
                }
            }

            // Projected velocity direction for sharp oriented chevron
            let v3 = DVec3::from_array(craft_vel_mci);
            let mut dir2 = Vec2::new(1.0, 0.0);
            if v3.length() > 1.0 {
                let ahead = craft3 + v3.normalize() * (MOON_RADIUS_M * 0.08);
                if let Some((sa, _)) = basis.project(ahead, viewport) {
                    let d = (sa - sp).normalized();
                    if d.length_sq() > 0.5 {
                        dir2 = d;
                    }
                }
            }
            let perp = Vec2::new(-dir2.y, dir2.x);
            let col = if craft_occ { TEXT_SECONDARY } else { LABEL_WHITE };
            let accent = if craft_occ { TEXT_SECONDARY } else { ACT_CYAN };
            let chev = vec![
                sp + dir2 * 8.5,
                sp - dir2 * 5.5 + perp * 5.5,
                sp - dir2 * 2.5,
                sp - dir2 * 5.5 - perp * 5.5,
            ];
            p.add(Shape::convex_polygon(chev, col, Stroke::new(1.0, BG_VOID)));
            p.line_segment([sp + dir2 * 9.5, sp + dir2 * 19.0], Stroke::new(1.2, accent));

            let rad = outward_from_moon(sp);
            let pref = if rad.x < 0.0 {
                Vec2::new(-146.0, -48.0)
            } else {
                Vec2::new(22.0, -42.0)
            };
            draw_map_badge_avoid(
                &p,
                &mut placed_badges,
                viewport,
                sp,
                pref,
                env.craft_label,
                &fmt_map_alt(craft3.length() - MOON_RADIUS_M),
                accent,
                craft_occ,
                ppp,
            );
        }
    }

    // 5. Annotated Ap & Pe markers (altitude + time-to), placed outward from lunar limb.
    if let Some(ap_arr) = elems.ap_pos_mci {
        let ap3 = DVec3::from_array(ap_arr);
        let occ = basis.is_occluded_by_moon(ap3, MOON_RADIUS_M);
        if let Some((sp, _)) = basis.project(ap3, viewport) {
            if viewport.shrink(16.0).contains(sp) {
                let col = if occ { TEXT_SECONDARY } else { ACT_CYAN };
                draw_apsis_pin(&p, sp, "Ap", col);
                let detail = format!("{}  {}", fmt_map_alt(elems.apoapsis_alt_m), fmt_map_eta(elems.time_to_ap_s));
                let rad = outward_from_moon(sp);
                let pref = if rad.x < 0.0 {
                    Vec2::new(-150.0, -34.0)
                } else {
                    Vec2::new(24.0, -40.0)
                };
                draw_map_badge_avoid(&p, &mut placed_badges, viewport, sp, pref, "AP", &detail, col, occ, ppp);
            }
        }
    }

    if !elems.is_suborbital {
        if let Some(pe_arr) = elems.pe_pos_mci {
            let pe3 = DVec3::from_array(pe_arr);
            let occ = basis.is_occluded_by_moon(pe3, MOON_RADIUS_M);
            if let Some((sp, _)) = basis.project(pe3, viewport) {
                if viewport.shrink(16.0).contains(sp) {
                    let col = if occ { TEXT_SECONDARY } else { NOM_GREEN };
                    draw_apsis_pin(&p, sp, "Pe", col);
                    let detail = format!("{}  {}", fmt_map_alt(elems.periapsis_alt_m), fmt_map_eta(elems.time_to_pe_s));
                    let rad = outward_from_moon(sp);
                    let pref = if rad.x < 0.0 {
                        Vec2::new(-154.0, 22.0)
                    } else {
                        Vec2::new(24.0, 22.0)
                    };
                    draw_map_badge_avoid(&p, &mut placed_badges, viewport, sp, pref, "PE", &detail, col, occ, ppp);
                }
            }
        }
    }

    // 6. Suborbital surface impact marker (`IMPACT` crosshair + ETA).
    if let Some(imp_arr) = elems.impact_pos_mci {
        let imp3 = DVec3::from_array(imp_arr);
        let occ = basis.is_occluded_by_moon(imp3, MOON_RADIUS_M);
        if let Some((sp, _)) = basis.project(imp3, viewport) {
            if viewport.shrink(14.0).contains(sp) {
                let col = if occ { CAUT_AMBER } else { WARN_RED };
                let s = 6.0_f32;
                p.line_segment([Pos2::new(sp.x - s, sp.y - s), Pos2::new(sp.x + s, sp.y + s)], Stroke::new(1.6, col));
                p.line_segment([Pos2::new(sp.x - s, sp.y + s), Pos2::new(sp.x + s, sp.y - s)], Stroke::new(1.6, col));
                p.circle_stroke(sp, 8.5, Stroke::new(1.1, col));
                let detail = format!("SURFACE  {}", fmt_map_eta(elems.time_to_impact_s));
                draw_map_badge_avoid(&p, &mut placed_badges, viewport, sp, Vec2::new(20.0, -24.0), "IMPACT", &detail, col, occ, ppp);
            }
        }
    }

    // 7. Active Landing Site pin on lunar surface (routed through draw_map_badge_avoid).
    let site_pos3 = lat_lon_to_mci(site_lat_deg, site_lon_deg, MOON_RADIUS_M);
    let site_occ = basis.is_occluded_by_moon(site_pos3, MOON_RADIUS_M);
    if let Some((sp, _)) = basis.project(site_pos3, viewport) {
        if viewport.contains(sp) {
            let pin_col = if site_occ { TEXT_SECONDARY } else { NOM_GREEN };
            p.circle_stroke(sp, 5.5, Stroke::new(1.2, pin_col));
            p.line_segment([Pos2::new(sp.x - 8.5, sp.y), Pos2::new(sp.x - 3.5, sp.y)], Stroke::new(1.0, pin_col));
            p.line_segment([Pos2::new(sp.x + 3.5, sp.y), Pos2::new(sp.x + 8.5, sp.y)], Stroke::new(1.0, pin_col));
            p.line_segment([Pos2::new(sp.x, sp.y - 8.5), Pos2::new(sp.x, sp.y - 3.5)], Stroke::new(1.0, pin_col));
            p.line_segment([Pos2::new(sp.x, sp.y + 3.5), Pos2::new(sp.x, sp.y + 8.5)], Stroke::new(1.0, pin_col));
            let short_site = site_name.split('(').next().unwrap_or(site_name).trim();
            let pref = if sp.x < moon_center_2d.x {
                Vec2::new(22.0, -30.0)
            } else {
                Vec2::new(22.0, -22.0)
            };
            draw_map_badge_avoid(
                &p,
                &mut placed_badges,
                viewport,
                sp,
                pref,
                "SITE",
                short_site,
                pin_col,
                site_occ,
                ppp,
            );
        }
    }

    // 8. Phase 10/11: Toggleable Monte Carlo 3-sigma landing ellipse overlay.
    if map_state.show_3sigma_ellipse {
        let summary = map_state
            .ensure_mc_summary(site_lat_deg, site_lon_deg, site_name, "nova_c")
            .clone();
        paint_3sigma_ellipse_with_avoid(&p, viewport, basis, &summary, &mut placed_badges);
    }

    // 9. Phase 10: Click anywhere on the live trajectory to place a Maneuver Node.
    let pointer_click = ui.ctx().input(|i| {
        if i.pointer.primary_clicked() && !ui.ctx().is_pointer_over_area() {
            i.pointer.interact_pos()
        } else {
            None
        }
    });
    if let Some(click_pos) = pointer_click {
        if viewport.contains(click_pos) && map_state.dragging_handle.is_none() {
            let mut best_dist = 14.0_f32;
            let mut best_idx: Option<usize> = None;
            for (idx, pt) in traj.iter().enumerate() {
                if let Some((sp, _)) = basis.project(DVec3::from_array(*pt), viewport) {
                    let d = sp.distance(click_pos);
                    if d < best_dist {
                        best_dist = d;
                        best_idx = Some(idx);
                    }
                }
            }
            if let Some(idx) = best_idx {
                let period = elems.period_s.unwrap_or(7200.0).clamp(300.0, 86_400.0);
                let frac = (idx as f64 / traj.len().max(1) as f64).clamp(0.02, 0.95);
                let t_node = t_now_s + frac * period;
                let existing_dv = map_state
                    .maneuver_node
                    .as_ref()
                    .map(|n| n.dv_pnr_mps)
                    .unwrap_or([-18.0, 0.0, 0.0]);
                map_state.place_maneuver_node(t_node, existing_dv);
            }
        }
    }

    // 10. Phase 10/14a.4: Active Maneuver Node, 6 PNR pull handles (zero lavender!), and dashed post-burn arc.
    if let Some(mut node) = map_state.maneuver_node.clone() {
        let dt_node = (node.t_epoch_s - t_now_s).max(0.0);
        let (r_node, v_node) = propagate_kepler(craft_pos_mci, craft_vel_mci, dt_node, MOON_MU_M3_S2);
        let preview = evaluate_maneuver_node(
            craft_pos_mci,
            craft_vel_mci,
            t_now_s,
            &node,
            mass_kg.max(100.0),
            thrust_n.max(100.0),
            isp_s.max(100.0),
            160,
        );

        // 10a. Post-burn dashed trajectory preview (ACT_CYAN nominal, CAUT_AMBER on predicted impact).
        let post_col = if preview.impact_predicted { CAUT_AMBER } else { ACT_CYAN };
        let post_far = if preview.impact_predicted {
            CAUT_AMBER.gamma_multiply(0.42)
        } else {
            BORDER_STRONG
        };
        let mut dash_acc = 0.0_f32;
        for pair in preview.trajectory_mci.windows(2) {
            let a3 = DVec3::from_array(pair[0]);
            let b3 = DVec3::from_array(pair[1]);
            let occ = basis.is_occluded_by_moon((a3 + b3) * 0.5, MOON_RADIUS_M);
            if let (Some((sa, _)), Some((sb, _))) = (basis.project(a3, viewport), basis.project(b3, viewport)) {
                let seg_len = sa.distance(sb);
                if seg_len < 0.25 || seg_len > viewport.width() * 0.85 {
                    continue;
                }
                let on_dash = ((dash_acc / 7.5).floor() as i32) % 2 == 0;
                dash_acc += seg_len;
                if on_dash {
                    p.line_segment([sa, sb], Stroke::new(if occ { 1.1 } else { 1.8 }, if occ { post_far } else { post_col }));
                }
            }
        }

        // Post-burn surface impact pin if predicted (routed cleanly below/away from AP on right limb)
        if preview.impact_predicted {
            if let Some(last_pt) = preview.trajectory_mci.last() {
                if let Some((sp, _)) = basis.project(DVec3::from_array(*last_pt), viewport) {
                    if viewport.shrink(14.0).contains(sp) {
                        let imp_col = WARN_RED;
                        p.circle_stroke(sp, 7.0, Stroke::new(1.2, imp_col));
                        p.line_segment([Pos2::new(sp.x - 4.5, sp.y - 4.5), Pos2::new(sp.x + 4.5, sp.y + 4.5)], Stroke::new(1.4, imp_col));
                        p.line_segment([Pos2::new(sp.x - 4.5, sp.y + 4.5), Pos2::new(sp.x + 4.5, sp.y - 4.5)], Stroke::new(1.4, imp_col));
                        let pref = if sp.x >= moon_center_2d.x {
                            Vec2::new(22.0, 32.0)
                        } else {
                            Vec2::new(-160.0, 32.0)
                        };
                        draw_map_badge_avoid(
                            &p,
                            &mut placed_badges,
                            viewport,
                            sp,
                            pref,
                            "POST IMPACT",
                            &fmt_map_eta(preview.impact_time_s),
                            imp_col,
                            false,
                            ppp,
                        );
                    }
                }
            }
        }

        // 10b. Node marker + 6 PNR pull handles (+N -> LABEL_WHITE, -N -> TEXT_SECONDARY).
        let node3 = DVec3::from_array(r_node);
        if let Some((sn, _)) = basis.project(node3, viewport) {
            if viewport.contains(sn) {
                p.circle_stroke(sn, 9.5, Stroke::new(1.4, post_col));
                draw_diamond(&p, sn, 4.5, post_col);
                let (p_dir, n_dir, r_dir) = pnr_basis(r_node, v_node);
                let arm_m = (node3.length() * 0.14).max(260_000.0);
                let handles = [
                    (ManeuverHandleAxis::Prograde, DVec3::from_array(p_dir), "+P", NOM_GREEN, 0usize, 1.0_f64),
                    (ManeuverHandleAxis::Retrograde, -DVec3::from_array(p_dir), "-P", CAUT_AMBER, 0usize, -1.0_f64),
                    (ManeuverHandleAxis::Normal, DVec3::from_array(n_dir), "+N", LABEL_WHITE, 1usize, 1.0_f64),
                    (ManeuverHandleAxis::AntiNormal, -DVec3::from_array(n_dir), "-N", TEXT_SECONDARY, 1usize, -1.0_f64),
                    (ManeuverHandleAxis::RadialOut, DVec3::from_array(r_dir), "+R", ACT_CYAN, 2usize, 1.0_f64),
                    (ManeuverHandleAxis::RadialIn, -DVec3::from_array(r_dir), "-R", Color32::from_rgb(0x4C, 0xA6, 0xCC), 2usize, -1.0_f64),
                ];

                let ptr_down = ui.ctx().input(|i| i.pointer.primary_down());
                let ptr_pos = ui.ctx().input(|i| i.pointer.interact_pos());
                let ptr_delta = ui.ctx().input(|i| i.pointer.delta());
                if !ptr_down {
                    map_state.dragging_handle = None;
                }

                for (axis, dir3, tag, col, comp_idx, sign) in handles {
                    let tip3 = node3 + dir3 * arm_m;
                    if let Some((st, _)) = basis.project(tip3, viewport) {
                        let d2 = (st - sn).normalized();
                        if d2.length_sq() < 0.25 {
                            continue;
                        }
                        let handle_pos = sn + d2 * 34.0;
                        p.line_segment([sn + d2 * 9.5, handle_pos], Stroke::new(1.2, col));
                        let active = map_state.dragging_handle == Some(axis);
                        p.circle_filled(handle_pos, if active { 7.0 } else { 5.5 }, col);
                        p.circle_stroke(handle_pos, if active { 8.5 } else { 6.5 }, Stroke::new(1.0, BG_VOID));
                        p.text(
                            handle_pos + d2 * 13.0,
                            Align2::CENTER_CENTER,
                            tag,
                            FontId::monospace(8.5),
                            col,
                        );
                        if let Some(pp) = ptr_pos {
                            if ptr_down && map_state.dragging_handle.is_none() && pp.distance(handle_pos) <= 11.0 {
                                map_state.dragging_handle = Some(axis);
                            }
                        }
                        if map_state.dragging_handle == Some(axis) && ptr_delta.length_sq() > 0.01 {
                            let proj_px = ptr_delta.dot(d2) as f64;
                            node.dv_pnr_mps[comp_idx] = (node.dv_pnr_mps[comp_idx] + proj_px * 0.45 * sign).clamp(-2500.0, 2500.0);
                        }
                    }
                }

                let soi_tag = match preview.soi_crossing {
                    SoiCrossing::None => "",
                    SoiCrossing::LunarEscape => " | ESCAPE",
                    SoiCrossing::LunarCapture => " | CAPTURE",
                };
                let mn_pref = if sn.x < moon_center_2d.x {
                    Vec2::new(-164.0, -76.0)
                } else {
                    Vec2::new(62.0, -68.0)
                };
                draw_map_badge_avoid(
                    &p,
                    &mut placed_badges,
                    viewport,
                    sn,
                    mn_pref,
                    &node.name,
                    &format!("{:.1} m/s  {:.1}s{}", preview.dv_mag_mps, preview.burn_duration_s, soi_tag),
                    post_col,
                    false,
                    ppp,
                );
            }
        }
        map_state.maneuver_node = Some(node);
        map_state.maneuver_preview = Some(preview);
    } else {
        map_state.maneuver_preview = None;
        map_state.dragging_handle = None;
    }

    // 11. Toggleable subtle lunar crater & mare labels LAST (lower priority than mission/orbital callouts;
    //     offset slightly or suppressed cleanly if colliding with any placed mission badge or HUD obstacle).
    if map_state.show_crater_labels {
        let mut placed_landmarks: Vec<Rect> = Vec::with_capacity(24);
        let safe_rect = viewport.shrink2(Vec2::new(64.0, 56.0));
        for lm in MAP_LANDMARKS {
            let pos3 = lat_lon_to_mci(lm.lat_deg, lm.lon_east_deg, MOON_RADIUS_M);
            let to_eye = (basis.eye - pos3).normalize_or_zero();
            let surf_n = pos3.normalize_or_zero();
            if surf_n.dot(to_eye) < 0.16 || basis.is_occluded_by_moon(pos3, MOON_RADIUS_M) {
                continue;
            }
            let Some((sp, _)) = basis.project(pos3, viewport) else {
                continue;
            };
            if !safe_rect.contains(sp) {
                continue;
            }
            let est_w = lm.name.len() as f32 * 5.8 + 14.0;
            let offsets = [0.0_f32, -15.0_f32, 15.0_f32];
            let mut chosen: Option<(Pos2, Rect)> = None;
            for dy in offsets {
                let lbl_pos = Pos2::new(sp.x + 6.0, sp.y + dy);
                let lbl_rect = Rect::from_min_size(Pos2::new(sp.x + 4.0, sp.y + dy - 7.0), Vec2::new(est_w, 14.0));
                let collides_mission = placed_badges.iter().any(|r| r.expand(7.0).intersects(lbl_rect));
                let collides_lm = placed_landmarks.iter().any(|r| r.expand(4.0).intersects(lbl_rect));
                if !collides_mission && !collides_lm && safe_rect.contains(lbl_rect.center()) {
                    chosen = Some((lbl_pos, lbl_rect));
                    break;
                }
            }
            let Some((lbl_pos, lbl_rect)) = chosen else {
                continue;
            };
            placed_landmarks.push(lbl_rect);

            let fg = if lm.is_mare {
                DIM_NEUTRAL
            } else {
                TEXT_SECONDARY
            };
            if !lm.is_mare {
                p.circle_filled(sp, 1.8, TEXT_SECONDARY);
            }
            if (lbl_pos.y - sp.y).abs() > 4.0 {
                p.line_segment([sp, Pos2::new(lbl_pos.x - 2.0, lbl_pos.y)], Stroke::new(0.8, DIM_NEUTRAL.gamma_multiply(0.6)));
            }
            p.text(
                Pos2::new(lbl_pos.x + 1.0, lbl_pos.y + 1.0),
                Align2::LEFT_CENTER,
                lm.name,
                FontId::monospace(if lm.is_mare { 8.5 } else { 9.0 }),
                BG_VOID,
            );
            p.text(
                lbl_pos,
                Align2::LEFT_CENTER,
                lm.name,
                FontId::monospace(if lm.is_mare { 8.5 } else { 9.0 }),
                fg,
            );
        }
    }

    elems
}

fn draw_diamond(p: &egui::Painter, c: Pos2, r: f32, col: Color32) {
    let pts = vec![
        Pos2::new(c.x, c.y - r),
        Pos2::new(c.x + r, c.y),
        Pos2::new(c.x, c.y + r),
        Pos2::new(c.x - r, c.y),
    ];
    p.add(Shape::convex_polygon(pts, col, Stroke::new(1.0, crate::theme::BG_VOID)));
}

fn draw_apsis_pin(p: &egui::Painter, c: Pos2, _tag: &str, col: Color32) {
    let pts = vec![
        Pos2::new(c.x, c.y),
        Pos2::new(c.x - 5.0, c.y - 10.0),
        Pos2::new(c.x + 5.0, c.y - 10.0),
    ];
    p.add(Shape::convex_polygon(pts, col, Stroke::new(1.0, crate::theme::BG_VOID)));
    p.circle_filled(c, 2.4, crate::theme::LABEL_WHITE);
}

fn draw_map_badge(
    p: &egui::Painter,
    pos: Pos2,
    tag: &str,
    detail: &str,
    accent: Color32,
    occluded: bool,
    ppp: f32,
) {
    let text = format!("{tag}  {detail}");
    let w = (text.len() as f32 * 5.8 + 12.0).max(52.0);
    let r = crate::schematics::snap_rect(Rect::from_min_size(pos, Vec2::new(w, 16.0)), ppp);
    let bg = if occluded {
        crate::theme::BG_VOID
    } else {
        crate::theme::BG_PANEL
    };
    let border_col = if occluded {
        crate::theme::BORDER_STRONG
    } else {
        accent
    };
    let tag_col = if occluded {
        crate::theme::TEXT_SECONDARY
    } else {
        accent
    };
    p.rect(
        r,
        crate::theme::RADIUS,
        bg,
        Stroke::new(1.0, border_col),
        StrokeKind::Inside,
    );
    p.text(
        Pos2::new(r.left() + 5.0, r.center().y),
        Align2::LEFT_CENTER,
        tag,
        FontId::monospace(9.0),
        tag_col,
    );
    let tag_w = tag.len() as f32 * 5.8 + 9.0;
    p.text(
        Pos2::new(r.left() + tag_w, r.center().y),
        Align2::LEFT_CENTER,
        detail,
        FontId::monospace(8.5),
        if occluded {
            crate::theme::TEXT_SECONDARY
        } else {
            crate::theme::LABEL_WHITE
        },
    );
}

/// Deterministic multi-ring radial + vertically staggered Map View badge placement solver.
/// Returns `(chosen_rect, had_collision)`.
pub(crate) fn place_map_badge_rect(
    anchor: Pos2,
    preferred: Vec2,
    size: Vec2,
    safe: Rect,
    placed: &[Rect],
    pad: f32,
) -> (Rect, bool) {
    let w = size.x;
    let h = size.y;
    let clamp_rect = |off: Vec2| -> Rect {
        let pos = Pos2::new(
            (anchor.x + off.x).clamp(safe.left(), (safe.right() - w).max(safe.left())),
            (anchor.y + off.y).clamp(safe.top(), (safe.bottom() - h).max(safe.top())),
        );
        Rect::from_min_size(pos, size)
    };
    let overlap_area = |cand: Rect| -> f32 {
        let mut area = 0.0_f32;
        for r in placed {
            let ex = r.expand(pad);
            if ex.intersects(cand) {
                let inter = ex.intersect(cand);
                area += inter.width().max(0.0) * inter.height().max(0.0);
            }
        }
        area
    };

    let opp_x = if preferred.x >= 0.0 { -w - 18.0 } else { 20.0 };
    let mut candidates: [Vec2; 38] = [Vec2::ZERO; 38];
    let mut n = 0usize;
    let mut push = |v: Vec2| {
        if n < candidates.len() {
            candidates[n] = v;
            n += 1;
        }
    };

    // Tier 1: preferred + vertical staggers on same side
    push(preferred);
    for dy in [-24.0, 24.0, -48.0, 48.0, -72.0, 72.0, -96.0, 96.0] {
        push(Vec2::new(preferred.x, preferred.y + dy));
    }
    // Tier 2: opposite horizontal side + vertical staggers
    for dy in [0.0, -24.0, 24.0, -48.0, 48.0, -72.0, 72.0] {
        push(Vec2::new(opp_x, preferred.y + dy));
    }
    // Tier 3: concentric radial rings (36, 72, 114 px) across 8 compass directions
    let dirs = [
        Vec2::new(1.0, -0.45),
        Vec2::new(1.0, 0.45),
        Vec2::new(-1.0, -0.45),
        Vec2::new(-1.0, 0.45),
        Vec2::new(0.0, -1.0),
        Vec2::new(0.0, 1.0),
        Vec2::new(1.0, 0.0),
    ];
    for rad in [42.0_f32, 82.0_f32, 126.0_f32] {
        for d in dirs {
            let dn = d.normalized();
            let ox = if dn.x < -0.15 {
                dn.x * rad - w
            } else if dn.x > 0.15 {
                dn.x * rad
            } else {
                -w * 0.5
            };
            let oy = dn.y * rad - h * 0.5;
            push(Vec2::new(ox, oy));
        }
    }

    let mut best_rect = clamp_rect(preferred);
    let mut best_overlap = f32::INFINITY;
    let mut best_dist = f32::INFINITY;

    for off in &candidates[..n] {
        let cand = clamp_rect(*off);
        let ov = overlap_area(cand);
        let dist = anchor.distance(cand.center());
        if ov <= 0.0 {
            return (cand, false);
        }
        if ov < best_overlap - 0.5 || ((ov - best_overlap).abs() <= 0.5 && dist < best_dist) {
            best_overlap = ov;
            best_dist = dist;
            best_rect = cand;
        }
    }
    (best_rect, true)
}

#[allow(clippy::too_many_arguments)]
fn draw_map_badge_avoid(
    p: &egui::Painter,
    placed: &mut Vec<Rect>,
    viewport: Rect,
    anchor: Pos2,
    preferred: Vec2,
    tag: &str,
    detail: &str,
    accent: Color32,
    occluded: bool,
    ppp: f32,
) {
    let text = format!("{tag}  {detail}");
    let w = (text.len() as f32 * 5.8 + 12.0).max(52.0);
    let h = 16.0_f32;
    let safe = viewport.shrink2(Vec2::new(10.0, 44.0));
    let (chosen, _) = place_map_badge_rect(anchor, preferred, Vec2::new(w, h), safe, placed, 6.0);

    // Draw clean angled 2-segment leader line + anchor dot whenever badge is offset from its pin
    let edge_pt = Pos2::new(
        if chosen.center().x >= anchor.x { chosen.left() } else { chosen.right() },
        chosen.center().y,
    );
    if anchor.distance(edge_pt) > 14.0 {
        let elbow_x = if chosen.center().x >= anchor.x {
            (chosen.left() - 8.0).max(anchor.x)
        } else {
            (chosen.right() + 8.0).min(anchor.x)
        };
        let elbow = Pos2::new(elbow_x, chosen.center().y);
        let lead_col = if occluded {
            crate::theme::TEXT_SECONDARY.gamma_multiply(0.75)
        } else {
            accent.gamma_multiply(0.78)
        };
        p.line_segment([anchor, elbow], Stroke::new(1.0, lead_col));
        p.line_segment([elbow, edge_pt], Stroke::new(1.0, lead_col));
        p.circle_filled(anchor, 2.0, lead_col);
    }
    draw_map_badge(p, chosen.min, tag, detail, accent, occluded, ppp);
    placed.push(chosen);
}

/// Paint the Monte Carlo 3-sigma landing dispersion ellipse projected onto the lunar surface sphere.
pub fn paint_3sigma_ellipse(
    p: &egui::Painter,
    viewport: Rect,
    basis: &MapCameraBasis,
    summary: &MonteCarloSummary,
) {
    let mut placed = Vec::new();
    paint_3sigma_ellipse_with_avoid(p, viewport, basis, summary, &mut placed);
}

fn paint_3sigma_ellipse_with_avoid(
    p: &egui::Painter,
    viewport: Rect,
    basis: &MapCameraBasis,
    summary: &MonteCarloSummary,
    placed: &mut Vec<Rect>,
) {
    use crate::theme::{NOM_GREEN, TEXT_SECONDARY};

    let center3 = lat_lon_to_mci(summary.center_lat_deg, summary.center_lon_deg, MOON_RADIUS_M);
    let occ = basis.is_occluded_by_moon(center3, MOON_RADIUS_M);
    let Some((sc, depth)) = basis.project(center3, viewport) else {
        return;
    };
    if !viewport.expand(40.0).contains(sc) {
        return;
    }
    let up = center3.normalize_or(DVec3::Y);
    let east = DVec3::Y.cross(up).normalize_or(DVec3::X);
    let north = up.cross(east).normalize_or(DVec3::Z);
    let az = summary.azimuth_deg.to_radians();
    let major_dir = north * az.cos() + east * az.sin();
    let minor_dir = east * az.cos() - north * az.sin();

    let min_vis_m = (depth * 0.026).clamp(summary.semi_major_m, 175_000.0);
    let scale = if summary.semi_major_m < min_vis_m && summary.semi_major_m > 1.0 {
        min_vis_m / summary.semi_major_m
    } else {
        1.0
    };
    let a_m = summary.semi_major_m * scale;
    let b_m = (summary.semi_minor_m * scale).max(a_m * 0.36);

    let project_ring = |ra: f64, rb: f64| -> Vec<Pos2> {
        let segs = 64usize;
        let mut pts: Vec<Pos2> = Vec::with_capacity(segs + 1);
        for i in 0..=segs {
            let th = (i as f64 / segs as f64) * std::f64::consts::TAU;
            let offset = major_dir * (ra * th.cos()) + minor_dir * (rb * th.sin());
            let pt3 = (center3 + offset).normalize() * (MOON_RADIUS_M + 350.0);
            if let Some((sp, _)) = basis.project(pt3, viewport) {
                pts.push(sp);
            }
        }
        pts
    };

    let ring_3s = project_ring(a_m, b_m);
    let ring_1s = project_ring(a_m * 0.38, b_m * 0.38);
    let col = if occ { TEXT_SECONDARY } else { NOM_GREEN };
    let fill = NOM_GREEN.gamma_multiply(if occ { 0.10 } else { 0.20 });
    let fill_1s = NOM_GREEN.gamma_multiply(if occ { 0.14 } else { 0.26 });
    if ring_3s.len() >= 4 {
        let mut poly = ring_3s[..ring_3s.len() - 1].to_vec();
        let mut area2 = 0.0_f32;
        for w in poly.windows(2) {
            area2 += w[0].x * w[1].y - w[1].x * w[0].y;
        }
        if area2 < 0.0 {
            poly.reverse();
        }
        p.add(Shape::convex_polygon(poly, fill, Stroke::NONE));
        for pair in ring_3s.windows(2) {
            p.line_segment([pair[0], pair[1]], Stroke::new(1.5, col));
        }
    }
    if ring_1s.len() >= 4 {
        let mut poly1 = ring_1s[..ring_1s.len() - 1].to_vec();
        let mut area2 = 0.0_f32;
        for w in poly1.windows(2) {
            area2 += w[0].x * w[1].y - w[1].x * w[0].y;
        }
        if area2 < 0.0 {
            poly1.reverse();
        }
        p.add(Shape::convex_polygon(poly1, fill_1s, Stroke::NONE));
        for (idx, pair) in ring_1s.windows(2).enumerate() {
            if idx % 2 == 0 {
                p.line_segment([pair[0], pair[1]], Stroke::new(1.0, col));
            }
        }
    }
    if let (Some((ma0, _)), Some((ma1, _))) = (
        basis.project((center3 - major_dir * a_m).normalize() * (MOON_RADIUS_M + 350.0), viewport),
        basis.project((center3 + major_dir * a_m).normalize() * (MOON_RADIUS_M + 350.0), viewport),
    ) {
        p.line_segment([ma0, ma1], Stroke::new(1.0, col.gamma_multiply(0.55)));
    }
    if let (Some((mi0, _)), Some((mi1, _))) = (
        basis.project((center3 - minor_dir * b_m).normalize() * (MOON_RADIUS_M + 350.0), viewport),
        basis.project((center3 + minor_dir * b_m).normalize() * (MOON_RADIUS_M + 350.0), viewport),
    ) {
        p.line_segment([mi0, mi1], Stroke::new(1.0, col.gamma_multiply(0.55)));
    }
    p.circle_filled(sc, 2.5, col);
    let ppp = p.ctx().pixels_per_point().max(1.0);
    draw_map_badge_avoid(
        p,
        placed,
        viewport,
        sc,
        Vec2::new(22.0, 28.0),
        "3s ELLIPSE",
        &format!(
            "{:.0}x{:.0} m  az {:.0} deg ({:.0}% ok)",
            summary.semi_major_m, summary.semi_minor_m, summary.azimuth_deg, summary.touchdown_success_pct
        ),
        col,
        occ,
        ppp,
    );
}

/// Compact quiet-dark Map View controls strip (focus switch Moon/Craft, Labels toggle, Reset View, M exit hint).
pub fn draw_map_controls_bar(
    ctx: &egui::Context,
    screen: Rect,
    map_state: &mut MapViewState,
    craft_pos_mci: [f64; 3],
    craft_vel_mci: [f64; 3],
    t_now_s: f64,
    jd_utc: f64,
    _opacity: f32,
) {
    let pos = Pos2::new(screen.left() + 10.0, screen.top() + 56.0);
    egui::Area::new(egui::Id::new("hud_map_view_controls"))
        .fixed_pos(pos)
        .interactable(true)
        .show(ctx, |ui| {
            egui::Frame::new()
                .fill(crate::theme::BG_VOID)
                .stroke(Stroke::new(1.0, crate::theme::BORDER_HAIRLINE))
                .corner_radius(crate::theme::RADIUS)
                .inner_margin(egui::Margin::symmetric(7, 4))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 5.0;
                        ui.label(
                            egui::RichText::new("MAP VIEW [M]")
                                .font(FontId::monospace(9.5))
                                .color(crate::theme::ACT_CYAN),
                        );
                        ui.separator();
                        let moon_btn = mini_map_btn(ui, "Moon", map_state.focus == MapFocus::Moon, 46.0);
                        if moon_btn.clicked() {
                            map_state.focus = MapFocus::Moon;
                            map_state.distance_m = map_state.distance_m.clamp(4_500_000.0, 24_000_000.0);
                        }
                        let craft_btn = mini_map_btn(ui, "Craft", map_state.focus == MapFocus::Craft, 48.0);
                        if craft_btn.clicked() {
                            map_state.focus = MapFocus::Craft;
                            map_state.distance_m = map_state.distance_m.clamp(350_000.0, 9_500_000.0);
                        }
                        let lbl_btn = mini_map_btn(ui, "Labels", map_state.show_crater_labels, 54.0);
                        if lbl_btn.clicked() {
                            map_state.show_crater_labels = !map_state.show_crater_labels;
                        }
                        if mini_map_btn(ui, "Reset", false, 46.0).clicked() {
                            map_state.reset_framing(craft_pos_mci, craft_vel_mci, jd_utc);
                        }
                        ui.separator();
                        let has_node = map_state.maneuver_node.is_some();
                        if mini_map_btn(ui, if has_node { "Clear Node" } else { "+ Node" }, has_node, 66.0).clicked() {
                            if has_node {
                                map_state.maneuver_node = None;
                                map_state.maneuver_preview = None;
                                map_state.rcah_node_locked = false;
                            } else {
                                map_state.place_maneuver_node(t_now_s + 420.0, [-18.0, 0.0, 0.0]);
                            }
                        }
                        if mini_map_btn(ui, "3s Ellipse", map_state.show_3sigma_ellipse, 66.0).clicked() {
                            map_state.show_3sigma_ellipse = !map_state.show_3sigma_ellipse;
                        }
                    });
                });
        });
}

/// Compact Maneuver Node Editor panel (backwards-compatible wrapper).
pub fn draw_maneuver_node_editor(
    ctx: &egui::Context,
    screen: Rect,
    map_state: &mut MapViewState,
    t_now_s: f64,
    opacity: f32,
) -> bool {
    draw_maneuver_node_editor_ex(ctx, screen, map_state, t_now_s, 150.0, opacity)
}

/// Quiet-dark Maneuver Node Editor with collapsible `DV / EPOCH` and `BURN` sections,
/// `PROP REQ` ISA-101 bar, and 5 px 45° diagonal hazard tape guarding `ALIGN RCAH` / `CLEAR NODE`.
pub fn draw_maneuver_node_editor_ex(
    ctx: &egui::Context,
    screen: Rect,
    map_state: &mut MapViewState,
    t_now_s: f64,
    usable_prop_kg: f64,
    _opacity: f32,
) -> bool {
    use crate::theme::{
        ACT_CYAN, BG_PANEL, BG_VOID, BORDER_HAIRLINE, CAUT_AMBER, LABEL_WHITE, NOM_GREEN, RADIUS,
        TEXT_SECONDARY, WARN_RED,
    };

    let mut align_rcah = false;
    let Some(mut node) = map_state.maneuver_node.clone() else {
        return false;
    };
    let preview = map_state.maneuver_preview.clone();
    let w = 266.0_f32;
    let pos = Pos2::new(screen.left() + 10.0, screen.top() + 94.0);
    let mut delete_node = false;
    let is_cmp = map_state.maneuver_sec.is_compact();
    let mut cmp_clicked = false;

    egui::Area::new(egui::Id::new("hud_maneuver_node_editor"))
        .fixed_pos(pos)
        .interactable(true)
        .show(ctx, |ui| {
            egui::Frame::new()
                .fill(BG_VOID)
                .stroke(Stroke::new(1.0, BORDER_HAIRLINE))
                .corner_radius(RADIUS)
                .inner_margin(egui::Margin::symmetric(8, 6))
                .show(ui, |ui| {
                    ui.set_min_width(w - 16.0);
                    ui.set_max_width(w - 16.0);
                    ui.spacing_mut().item_spacing.y = 3.0;

                    ui.horizontal(|ui| {
                        ui.label(
                            egui::RichText::new(format!("MANEUVER NODE | {}", node.name))
                                .font(FontId::monospace(9.5))
                                .color(ACT_CYAN),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if mini_map_btn(ui, "x", false, 18.0).clicked() {
                                delete_node = true;
                            }
                            if mini_map_btn(ui, "C", is_cmp, 18.0).clicked() {
                                cmp_clicked = true;
                            }
                        });
                    });

                    let mut dt_s = (node.t_epoch_s - t_now_s).max(0.0);
                    let dv_sum = format!("T-{:.0}s  P:{:+.1}", dt_s, node.dv_pnr_mps[0]);
                    if crate::synoptics::draw_collapsible_section_header(
                        ui,
                        "DV / EPOCH",
                        &dv_sum,
                        &mut map_state.maneuver_sec.inputs,
                        ACT_CYAN,
                    ) {
                        ui.horizontal(|ui| {
                            ui.label(egui::RichText::new("T-Minus").font(FontId::monospace(9.0)).color(TEXT_SECONDARY));
                            ui.add(egui::DragValue::new(&mut dt_s).speed(5.0).range(0.0..=86_400.0).suffix(" s"));
                            ui.checkbox(&mut node.finite_burn, egui::RichText::new("Finite").font(FontId::monospace(9.0)));
                        });
                        node.t_epoch_s = t_now_s + dt_s;

                        for (idx, lbl, col) in [
                            (0usize, "Prograde  ", NOM_GREEN),
                            (1usize, "Normal    ", LABEL_WHITE),
                            (2usize, "Radial Out", ACT_CYAN),
                        ] {
                            ui.horizontal(|ui| {
                                ui.label(egui::RichText::new(lbl).font(FontId::monospace(9.0)).color(col));
                                ui.add(
                                    egui::DragValue::new(&mut node.dv_pnr_mps[idx])
                                        .speed(0.5)
                                        .range(-2500.0..=2500.0)
                                        .fixed_decimals(1)
                                        .suffix(" m/s"),
                                );
                            });
                        }
                    }

                    let burn_sum = if let Some(ref prev) = preview {
                        format!("{:.1} m/s  {:.1}s", prev.dv_mag_mps, prev.burn_duration_s)
                    } else {
                        "READY".to_owned()
                    };
                    if crate::synoptics::draw_collapsible_section_header(
                        ui,
                        "BURN",
                        &burn_sum,
                        &mut map_state.maneuver_sec.burn,
                        CAUT_AMBER,
                    ) {
                        if let Some(ref prev) = preview {
                            let row = |ui: &mut Ui, k: &str, v: &str, col: Color32| {
                                ui.horizontal(|ui| {
                                    ui.label(egui::RichText::new(k).font(FontId::monospace(9.0)).color(TEXT_SECONDARY));
                                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                        ui.label(egui::RichText::new(v).font(FontId::monospace(9.0)).color(col));
                                    });
                                });
                            };
                            row(ui, "Total dV / Burn", &format!("{:.1} m/s  {:.1} s", prev.dv_mag_mps, prev.burn_duration_s), CAUT_AMBER);
                            let avail = usable_prop_kg.max(1.0);
                            crate::synoptics::draw_isa101_bar(
                                ui,
                                "PROP REQ",
                                Some(prev.prop_mass_kg),
                                1,
                                "kg",
                                0.0,
                                avail,
                                0.0,
                                avail * 0.75,
                                0.0,
                                avail * 0.92,
                                0,
                            );
                            row(
                                ui,
                                "Post Ap / Pe",
                                &format!("{} / {}", fmt_map_alt(prev.post_apoapsis_alt_m), fmt_map_alt(prev.post_periapsis_alt_m)),
                                ACT_CYAN,
                            );
                            let soi_str = match prev.soi_crossing {
                                SoiCrossing::None => if prev.impact_predicted { "SURFACE IMPACT" } else { "BOUND LUNAR ORBIT" },
                                SoiCrossing::LunarEscape => "LUNAR SOI ESCAPE",
                                SoiCrossing::LunarCapture => "LUNAR CAPTURE",
                            };
                            row(
                                ui,
                                "Trajectory",
                                soi_str,
                                if prev.impact_predicted || prev.soi_crossing == SoiCrossing::LunarEscape {
                                    WARN_RED
                                } else {
                                    NOM_GREEN
                                },
                            );
                        }

                        ui.add_space(4.0);
                        let hz_resp = egui::Frame::NONE
                            .fill(BG_PANEL)
                            .inner_margin(egui::Margin::symmetric(8, 6))
                            .show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    ui.spacing_mut().item_spacing.x = 5.0;
                                    let lock_lbl = if map_state.rcah_node_locked {
                                        "RCAH ALIGNED"
                                    } else {
                                        "ALIGN RCAH"
                                    };
                                    if mini_map_btn(ui, lock_lbl, map_state.rcah_node_locked, 134.0).clicked() {
                                        map_state.rcah_node_locked = true;
                                        align_rcah = true;
                                    }
                                    if mini_map_btn(ui, "CLEAR NODE", false, 84.0).clicked() {
                                        delete_node = true;
                                    }
                                });
                            });
                        crate::synoptics::paint_hazard_tape_border(ui.painter(), hz_resp.response.rect, 5.0);
                    }
                });
        });

    if cmp_clicked {
        map_state.maneuver_sec.set_compact(!is_cmp);
    }
    if delete_node {
        map_state.maneuver_node = None;
        map_state.maneuver_preview = None;
        map_state.rcah_node_locked = false;
    } else {
        map_state.maneuver_node = Some(node);
    }
    align_rcah
}

fn mini_map_btn(ui: &mut Ui, label: &str, active: bool, w: f32) -> egui::Response {
    let (r, resp) = ui.allocate_exact_size(Vec2::new(w, 18.0), Sense::click());
    let bg = if active {
        crate::theme::ACT_CYAN.gamma_multiply(0.22)
    } else if resp.hovered() {
        crate::theme::BG_CONTROL_HOVER
    } else {
        crate::theme::BG_CONTROL
    };
    let border = if active {
        crate::theme::ACT_CYAN
    } else if resp.hovered() {
        crate::theme::BORDER_STRONG
    } else {
        crate::theme::BORDER_HAIRLINE
    };
    ui.painter().rect(r, crate::theme::RADIUS, bg, Stroke::new(1.0, border), StrokeKind::Inside);
    ui.painter().text(
        r.center(),
        Align2::CENTER_CENTER,
        label,
        FontId::monospace(9.0),
        if active || resp.hovered() {
            crate::theme::LABEL_WHITE
        } else {
            crate::theme::TEXT_SECONDARY
        },
    );
    resp
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim::constants::MOON_MU_M3_S2;

    #[test]
    fn ap_pe_projection_and_sphere_occlusion_work_accurately() {
        let rp = MOON_RADIUS_M + 300_000.0;
        let ra = MOON_RADIUS_M + 1_380_000.0;
        let a = 0.5 * (rp + ra);
        let vp = (MOON_MU_M3_S2 * (2.0 / rp - 1.0 / a)).sqrt();
        let inc = 28.5_f64.to_radians();

        // Periapsis at +X, Apoapsis at -X.
        let r0 = [rp, 0.0, 0.0];
        let v0 = [0.0, vp * inc.sin(), vp * inc.cos()];
        let elems = full_orbital_elements(r0, v0, MOON_RADIUS_M);
        let ap = DVec3::from_array(elems.ap_pos_mci.expect("ap pos"));
        let pe = DVec3::from_array(elems.pe_pos_mci.expect("pe pos"));

        // Camera positioned at (+10_000 km, +2_000 km, 0) looking at Moon origin:
        // Pe (+X) is strictly on the NEAR side (unoccluded);
        // Ap (-X) lies behind/above Moon depending on camera elevation -> test both equatorial (occluded) and elevated (visible)!
        let viewport = Rect::from_min_size(Pos2::ZERO, Vec2::new(1536.0, 864.0));

        // 1. Equatorial camera along +X: Pe is right in front of Moon (unoccluded),
        //    Ap is directly behind Moon along -X (strictly occluded!).
        let basis_eq = MapCameraBasis::new(DVec3::new(10_000_000.0, 0.0, 0.0), DVec3::ZERO, DVec3::Y, 38.0);
        assert!(
            !basis_eq.is_occluded_by_moon(pe, MOON_RADIUS_M),
            "near-side Pe must NOT be occluded"
        );
        assert!(
            basis_eq.is_occluded_by_moon(ap, MOON_RADIUS_M),
            "far-side Ap directly behind lunar disc MUST be occluded"
        );

        // 2. Oblique orbital camera at (+0, +3_500 km, +9_000 km): BOTH Ap (-X) and Pe (+X)
        //    project inside the 1536x864 viewport on opposite left/right sides of the Moon, unoccluded.
        let basis_ob = MapCameraBasis::new(
            DVec3::new(0.0, 3_500_000.0, 9_000_000.0),
            DVec3::ZERO,
            DVec3::Y,
            38.0,
        );
        let (sp_ap, d_ap) = basis_ob.project(ap, viewport).expect("Ap projects");
        let (sp_pe, d_pe) = basis_ob.project(pe, viewport).expect("Pe projects");
        assert!(viewport.contains(sp_ap), "Ap {:?} must project inside viewport", sp_ap);
        assert!(viewport.contains(sp_pe), "Pe {:?} must project inside viewport", sp_pe);
        assert!(d_ap > 0.0 && d_pe > 0.0);
        assert!(
            (sp_ap.x - sp_pe.x).abs() > 300.0,
            "Ap ({:.1}) and Pe ({:.1}) must sit on opposite sides of Moon",
            sp_ap.x,
            sp_pe.x
        );
        assert!(!basis_ob.is_occluded_by_moon(ap, MOON_RADIUS_M));
        assert!(!basis_ob.is_occluded_by_moon(pe, MOON_RADIUS_M));
    }

    #[test]
    fn suborbital_map_projection_places_impact_marker_on_visible_front_face() {
        let r_sub = [MOON_RADIUS_M + 14_000.0, 0.0, 0.0];
        let v_sub = [0.0, 0.0, 1_420.0];
        let elems = full_orbital_elements(r_sub, v_sub, MOON_RADIUS_M);
        assert!(elems.is_suborbital);
        let imp = DVec3::from_array(elems.impact_pos_mci.expect("impact marker"));
        // Camera looking from front-east (+X, +Z) sees impact point on front hemisphere unoccluded.
        let eye = imp.normalize() * 6_500_000.0;
        let basis = MapCameraBasis::new(eye, DVec3::ZERO, DVec3::Y, 38.0);
        let viewport = Rect::from_min_size(Pos2::ZERO, Vec2::new(1536.0, 864.0));
        let (sp, _) = basis.project(imp, viewport).expect("impact projects");
        assert!(viewport.contains(sp));
        assert!(
            !basis.is_occluded_by_moon(imp, MOON_RADIUS_M),
            "front-hemisphere impact marker must not self-occlude"
        );
    }

    #[test]
    fn map_badge_placer_produces_zero_pairwise_overlaps_on_crowded_limb() {
        let viewport = Rect::from_min_size(Pos2::ZERO, Vec2::new(1536.0, 864.0));
        let safe = viewport.shrink2(Vec2::new(10.0, 44.0));
        let mut obstacles = vec![
            crate::screens::hud::navball_cluster_rect(viewport).expand(6.0),
            crate::screens::hud::control_input_rect(viewport).expand(6.0),
            Rect::from_min_max(Pos2::new(0.0, 0.0), Pos2::new(476.0, 92.0)),
            Rect::from_min_max(Pos2::new(1294.0, 96.0), Pos2::new(1536.0, 490.0)),
            // PNR pull-handle halo around a maneuver node on the left limb
            Rect::from_center_size(Pos2::new(520.0, 420.0), Vec2::new(108.0, 108.0)),
        ];
        let obstacle_count = obstacles.len();

        // Simulate crowded left limb (NOVA-C, PE, SITE, 3s ELLIPSE, MN-1) + right limb (AP, POST IMPACT)
        let specs = [
            (Pos2::new(526.0, 408.0), Vec2::new(-146.0, -48.0), Vec2::new(118.0, 16.0)),
            (Pos2::new(518.0, 426.0), Vec2::new(-154.0, 22.0), Vec2::new(124.0, 16.0)),
            (Pos2::new(534.0, 442.0), Vec2::new(22.0, -30.0), Vec2::new(128.0, 16.0)),
            (Pos2::new(536.0, 446.0), Vec2::new(22.0, 28.0), Vec2::new(186.0, 16.0)),
            (Pos2::new(520.0, 420.0), Vec2::new(-164.0, -76.0), Vec2::new(132.0, 16.0)),
            (Pos2::new(1010.0, 430.0), Vec2::new(24.0, -40.0), Vec2::new(124.0, 16.0)),
            (Pos2::new(1016.0, 444.0), Vec2::new(22.0, 32.0), Vec2::new(134.0, 16.0)),
        ];
        for (idx, (anchor, pref, sz)) in specs.into_iter().enumerate() {
            let (rect, collided) = place_map_badge_rect(anchor, pref, sz, safe, &obstacles, 6.0);
            assert!(
                !collided,
                "Badge #{idx} at {anchor:?} should find a collision-free slot, got {rect:?}"
            );
            obstacles.push(rect);
        }
        let placed = &obstacles[obstacle_count..];
        for i in 0..placed.len() {
            for j in (i + 1)..placed.len() {
                assert!(
                    !placed[i].intersects(placed[j]),
                    "Placed badges #{i} ({:?}) and #{j} ({:?}) must not overlap",
                    placed[i],
                    placed[j]
                );
            }
            for (k, obs) in obstacles[..obstacle_count].iter().enumerate() {
                assert!(
                    !placed[i].intersects(*obs),
                    "Placed badge #{i} ({:?}) must not overlap HUD/PNR obstacle #{k} ({:?})",
                    placed[i],
                    obs
                );
            }
        }
    }
}
