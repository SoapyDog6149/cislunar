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
use sim::orbit::{full_orbital_elements, sample_orbit_trajectory, FullOrbitalElements};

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
        }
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
        let y_sign = if invert_y { -1.0 } else { 1.0 };
        self.yaw_deg = (self.yaw_deg - dx_px as f64 * 0.28 * sens).rem_euclid(360.0);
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

/// Paint the complete 3D orbital vector overlay (occluded trajectory, `Ap`/`Pe`, `AN`/`DN`,
/// suborbital impact marker, active landing-site pin, toggleable subtle crater labels, and craft)
/// directly onto the full-screen Map View viewport.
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
    map_state: &MapViewState,
) -> FullOrbitalElements {
    let p = ui.painter_at(viewport);
    let elems = full_orbital_elements(craft_pos_mci, craft_vel_mci, MOON_RADIUS_M);
    let traj = sample_orbit_trajectory(craft_pos_mci, craft_vel_mci, MOON_RADIUS_M, 240);

    // 1. Toggleable subtle lunar crater & mare labels (front-hemisphere only, collision-checked).
    if map_state.show_crater_labels {
        let mut placed: Vec<Rect> = Vec::with_capacity(24);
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
            let lbl_rect = Rect::from_min_size(Pos2::new(sp.x + 5.0, sp.y - 7.0), Vec2::new(est_w, 14.0));
            if placed.iter().any(|r| r.expand(3.0).intersects(lbl_rect)) {
                continue;
            }
            placed.push(lbl_rect);

            let fg = if lm.is_mare {
                Color32::from_rgba_unmultiplied(188, 200, 214, 148)
            } else {
                Color32::from_rgba_unmultiplied(216, 224, 234, 182)
            };
            if !lm.is_mare {
                p.circle_filled(sp, 2.0, Color32::from_rgba_unmultiplied(186, 206, 224, 175));
            }
            // Subtle dark halo for crisp contrast over both bright highlands and dark maria
            p.text(
                Pos2::new(sp.x + 7.0, sp.y + 1.0),
                Align2::LEFT_CENTER,
                lm.name,
                FontId::monospace(if lm.is_mare { 8.5 } else { 9.0 }),
                Color32::from_rgba_unmultiplied(8, 10, 12, 195),
            );
            p.text(
                Pos2::new(sp.x + 6.0, sp.y),
                Align2::LEFT_CENTER,
                lm.name,
                FontId::monospace(if lm.is_mare { 8.5 } else { 9.0 }),
                fg,
            );
        }
    }

    // 2. True-scale 3D Keplerian trajectory with analytic lunar sphere occlusion:
    //    Solid bright arc on near side; dashed subtle arc behind Moon.
    let near_color = if elems.is_suborbital {
        Color32::from_rgb(242, 168, 72)
    } else {
        Color32::from_rgb(86, 204, 242)
    };
    let near_glow = if elems.is_suborbital {
        Color32::from_rgba_unmultiplied(242, 168, 72, 54)
    } else {
        Color32::from_rgba_unmultiplied(86, 204, 242, 52)
    };
    let far_color = if elems.is_suborbital {
        Color32::from_rgba_unmultiplied(236, 160, 74, 86)
    } else {
        Color32::from_rgba_unmultiplied(104, 186, 220, 88)
    };

    let mut near_run: Vec<Pos2> = Vec::new();
    let mut far_dash_acc = 0.0_f32;
    for pair in traj.windows(2) {
        let a3 = DVec3::from_array(pair[0]);
        let b3 = DVec3::from_array(pair[1]);
        let mid3 = (a3 + b3) * 0.5;
        let occluded = basis.is_occluded_by_moon(mid3, MOON_RADIUS_M);
        let Some((sa, _)) = basis.project(a3, viewport) else {
            if near_run.len() >= 2 {
                p.add(Shape::line(near_run.clone(), Stroke::new(4.2, near_glow)));
                p.add(Shape::line(near_run.clone(), Stroke::new(1.85, near_color)));
            }
            near_run.clear();
            continue;
        };
        let Some((sb, _)) = basis.project(b3, viewport) else {
            if near_run.len() >= 2 {
                p.add(Shape::line(near_run.clone(), Stroke::new(4.2, near_glow)));
                p.add(Shape::line(near_run.clone(), Stroke::new(1.85, near_color)));
            }
            near_run.clear();
            continue;
        };

        if occluded {
            if near_run.len() >= 2 {
                p.add(Shape::line(near_run.clone(), Stroke::new(4.2, near_glow)));
                p.add(Shape::line(near_run.clone(), Stroke::new(1.85, near_color)));
            }
            near_run.clear();
            let seg_len = sa.distance(sb);
            if seg_len > 0.25 && seg_len < 400.0 {
                let phase = (far_dash_acc % 12.0) < 6.0;
                if phase {
                    p.line_segment([sa, sb], Stroke::new(1.3, far_color));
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
        p.add(Shape::line(near_run.clone(), Stroke::new(4.2, near_glow)));
        p.add(Shape::line(near_run, Stroke::new(1.85, near_color)));
    }

    // 3. Active Landing Site pin on lunar surface.
    let site_pos3 = lat_lon_to_mci(site_lat_deg, site_lon_deg, MOON_RADIUS_M);
    let site_occ = basis.is_occluded_by_moon(site_pos3, MOON_RADIUS_M);
    if let Some((sp, _)) = basis.project(site_pos3, viewport) {
        if viewport.contains(sp) {
            let alpha = if site_occ { 95 } else { 235 };
            let pin_col = Color32::from_rgba_unmultiplied(110, 224, 148, alpha);
            p.circle_stroke(sp, 5.5, Stroke::new(1.4, pin_col));
            p.line_segment([Pos2::new(sp.x - 8.5, sp.y), Pos2::new(sp.x - 3.5, sp.y)], Stroke::new(1.2, pin_col));
            p.line_segment([Pos2::new(sp.x + 3.5, sp.y), Pos2::new(sp.x + 8.5, sp.y)], Stroke::new(1.2, pin_col));
            p.line_segment([Pos2::new(sp.x, sp.y - 8.5), Pos2::new(sp.x, sp.y - 3.5)], Stroke::new(1.2, pin_col));
            p.line_segment([Pos2::new(sp.x, sp.y + 3.5), Pos2::new(sp.x, sp.y + 8.5)], Stroke::new(1.2, pin_col));
            let short_site = site_name.split('(').next().unwrap_or(site_name).trim();
            draw_map_badge(
                &p,
                Pos2::new(sp.x + 10.0, sp.y - 10.0),
                "SITE",
                short_site,
                Color32::from_rgba_unmultiplied(110, 224, 148, alpha),
                site_occ,
            );
        }
    }

    // 4. Ascending & Descending Node markers (when meaningful & above surface).
    for (tag, pos_opt) in [("AN", elems.an_pos_mci), ("DN", elems.dn_pos_mci)] {
        if let Some(pos_arr) = pos_opt {
            let pos3 = DVec3::from_array(pos_arr);
            let occ = basis.is_occluded_by_moon(pos3, MOON_RADIUS_M);
            if let Some((sp, _)) = basis.project(pos3, viewport) {
                if viewport.shrink(24.0).contains(sp) {
                    let a = if occ { 95 } else { 225 };
                    let col = Color32::from_rgba_unmultiplied(206, 114, 228, a);
                    draw_diamond(&p, sp, 4.5, col);
                    p.text(
                        Pos2::new(sp.x + 7.0, sp.y),
                        Align2::LEFT_CENTER,
                        tag,
                        FontId::monospace(9.5),
                        col,
                    );
                }
            }
        }
    }

    // 5. Annotated Ap & Pe markers (altitude + time-to).
    if let Some(ap_arr) = elems.ap_pos_mci {
        let ap3 = DVec3::from_array(ap_arr);
        let occ = basis.is_occluded_by_moon(ap3, MOON_RADIUS_M);
        if let Some((sp, _)) = basis.project(ap3, viewport) {
            if viewport.shrink(16.0).contains(sp) {
                let a = if occ { 105 } else { 242 };
                let col = Color32::from_rgba_unmultiplied(92, 206, 244, a);
                draw_apsis_pin(&p, sp, "Ap", col);
                let detail = format!("{}  {}", fmt_map_alt(elems.apoapsis_alt_m), fmt_map_eta(elems.time_to_ap_s));
                draw_map_badge(&p, Pos2::new(sp.x + 12.0, sp.y - 16.0), "Ap", &detail, col, occ);
            }
        }
    }

    if !elems.is_suborbital {
        if let Some(pe_arr) = elems.pe_pos_mci {
            let pe3 = DVec3::from_array(pe_arr);
            let occ = basis.is_occluded_by_moon(pe3, MOON_RADIUS_M);
            if let Some((sp, _)) = basis.project(pe3, viewport) {
                if viewport.shrink(16.0).contains(sp) {
                    let a = if occ { 105 } else { 242 };
                    let col = Color32::from_rgba_unmultiplied(158, 224, 96, a);
                    draw_apsis_pin(&p, sp, "Pe", col);
                    let detail = format!("{}  {}", fmt_map_alt(elems.periapsis_alt_m), fmt_map_eta(elems.time_to_pe_s));
                    draw_map_badge(&p, Pos2::new(sp.x + 12.0, sp.y + 4.0), "Pe", &detail, col, occ);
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
                let a = if occ { 120 } else { 248 };
                let col = Color32::from_rgba_unmultiplied(244, 98, 72, a);
                let s = 6.5_f32;
                p.line_segment([Pos2::new(sp.x - s, sp.y - s), Pos2::new(sp.x + s, sp.y + s)], Stroke::new(2.0, col));
                p.line_segment([Pos2::new(sp.x - s, sp.y + s), Pos2::new(sp.x + s, sp.y - s)], Stroke::new(2.0, col));
                p.circle_stroke(sp, 9.0, Stroke::new(1.3, col));
                let detail = format!("SURFACE  {}", fmt_map_eta(elems.time_to_impact_s));
                draw_map_badge(&p, Pos2::new(sp.x + 13.0, sp.y - 12.0), "IMPACT", &detail, col, occ);
            }
        }
    }

    // 7. Live Spacecraft marker (always prominent).
    let craft3 = DVec3::from_array(craft_pos_mci);
    let craft_occ = basis.is_occluded_by_moon(craft3, MOON_RADIUS_M);
    if let Some((sp, _)) = basis.project(craft3, viewport) {
        if viewport.contains(sp) {
            let a = if craft_occ { 145 } else { 255 };
            let col = Color32::from_rgba_unmultiplied(248, 248, 250, a);
            let ring = Color32::from_rgba_unmultiplied(242, 134, 52, a);
            p.circle_stroke(sp, 8.5, Stroke::new(1.6, ring));
            draw_diamond(&p, sp, 4.5, col);
            // Velocity heading tick
            let v3 = DVec3::from_array(craft_vel_mci);
            if v3.length() > 1.0 {
                let ahead = craft3 + v3.normalize() * (MOON_RADIUS_M * 0.08);
                if let Some((sa, _)) = basis.project(ahead, viewport) {
                    let dir2 = (sa - sp).normalized();
                    if dir2.length_sq() > 0.5 {
                        p.line_segment([sp + dir2 * 8.5, sp + dir2 * 18.0], Stroke::new(1.5, ring));
                    }
                }
            }
            draw_map_badge(&p, Pos2::new(sp.x + 12.0, sp.y - 18.0), "NOVA-C", &fmt_map_alt(craft3.length() - MOON_RADIUS_M), ring, craft_occ);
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
    p.add(Shape::convex_polygon(pts, col, Stroke::new(1.0, Color32::from_rgb(16, 18, 20))));
}

fn draw_apsis_pin(p: &egui::Painter, c: Pos2, tag: &str, col: Color32) {
    let pts = vec![
        Pos2::new(c.x, c.y),
        Pos2::new(c.x - 5.5, c.y - 11.0),
        Pos2::new(c.x + 5.5, c.y - 11.0),
    ];
    p.add(Shape::convex_polygon(pts, col, Stroke::new(1.0, Color32::from_rgb(16, 18, 20))));
    p.circle_filled(c, 2.8, Color32::WHITE);
    let _ = tag;
}

fn draw_map_badge(
    p: &egui::Painter,
    pos: Pos2,
    tag: &str,
    detail: &str,
    accent: Color32,
    occluded: bool,
) {
    let text = format!("{tag}  {detail}");
    let w = (text.len() as f32 * 5.9 + 12.0).max(52.0);
    let r = Rect::from_min_size(pos, Vec2::new(w, 16.0));
    let bg_a = if occluded { 155 } else { 228 };
    p.rect(
        r,
        CornerRadius::same(1),
        Color32::from_rgba_unmultiplied(0x1B, 0x1D, 0x1A, bg_a),
        Stroke::new(1.0, accent),
        StrokeKind::Inside,
    );
    p.text(
        Pos2::new(r.left() + 5.0, r.center().y),
        Align2::LEFT_CENTER,
        tag,
        FontId::monospace(9.5),
        accent,
    );
    let tag_w = tag.len() as f32 * 6.0 + 9.0;
    p.text(
        Pos2::new(r.left() + tag_w, r.center().y),
        Align2::LEFT_CENTER,
        detail,
        FontId::monospace(9.0),
        if occluded {
            Color32::from_rgba_unmultiplied(200, 204, 210, 175)
        } else {
            Color32::from_rgb(232, 234, 236)
        },
    );
}

/// Compact Map View controls strip (focus switch Moon/Craft, Labels toggle, Reset View, M exit hint).
pub fn draw_map_controls_bar(
    ctx: &egui::Context,
    screen: Rect,
    map_state: &mut MapViewState,
    craft_pos_mci: [f64; 3],
    craft_vel_mci: [f64; 3],
    jd_utc: f64,
    opacity: f32,
) {
    let pos = Pos2::new(screen.left() + 10.0, screen.top() + 56.0);
    let a = (opacity.max(0.90) * 255.0).round() as u8;
    egui::Area::new(egui::Id::new("hud_map_view_controls"))
        .fixed_pos(pos)
        .interactable(true)
        .show(ctx, |ui| {
            egui::Frame::new()
                .fill(Color32::from_rgba_unmultiplied(0x20, 0x22, 0x1F, a))
                .stroke(Stroke::new(1.0, Color32::from_rgb(0x4A, 0x4E, 0x54)))
                .corner_radius(CornerRadius::same(1))
                .inner_margin(egui::Margin::symmetric(7, 4))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 5.0;
                        ui.label(
                            egui::RichText::new("MAP VIEW [M]")
                                .font(FontId::monospace(10.0))
                                .color(Color32::from_rgb(156, 200, 232)),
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
                    });
                });
        });
}

fn mini_map_btn(ui: &mut Ui, label: &str, active: bool, w: f32) -> egui::Response {
    let (r, resp) = ui.allocate_exact_size(Vec2::new(w, 18.0), Sense::click());
    let bg = if active {
        Color32::from_rgb(0x2E, 0x53, 0x6B)
    } else if resp.hovered() {
        Color32::from_rgb(0x4C, 0x50, 0x56)
    } else {
        Color32::from_rgb(0x3B, 0x3E, 0x42)
    };
    let border = if active {
        Color32::from_rgb(0x6E, 0x73, 0x7B)
    } else {
        Color32::from_rgb(0x4A, 0x4E, 0x54)
    };
    ui.painter().rect(r, CornerRadius::same(1), bg, Stroke::new(1.0, border), StrokeKind::Inside);
    ui.painter().text(
        r.center(),
        Align2::CENTER_CENTER,
        label,
        FontId::monospace(9.5),
        if active || resp.hovered() {
            Color32::from_rgb(232, 234, 236)
        } else {
            Color32::from_rgb(174, 178, 184)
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
}
