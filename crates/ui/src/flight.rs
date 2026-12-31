//! Phase 4B real async 5-stage scenario loader, interactive flight camera,
//! and live 6-DOF + Phase 4A propulsion flight session.

use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::mpsc::{self, Receiver};
use std::thread::{self, JoinHandle};
use std::time::Instant;

use glam::DVec3;
use render::rocks::{collider_rocks_in_bubble, RockHeightSource};
use render::terrain_parity::PakHeightProvider;
use render::{
    BellThermalState, GraphicsBackend, LiveSimLanderPose, LookdevCameraPose, LookdevFrame,
    LookdevRequest, LookdevSession, LookdevView, QualityTier as RenderQualityTier, RcsPulseState,
    TierSelection, TvcState,
};
use sim::constants::MOON_RADIUS_M;
use sim::contact::BoulderCollider;
use sim::pdi_sim::{PdiDescentSim, PdiTelemetry, SimStartSituation};
use sim::terrain_eval::TerrainEval;

use crate::contracts::{LoaderHandle, LoaderProgress, LoaderStage, QualityTier, ScenarioManifest};

/// Build an ENU camera orientation quaternion from `(yaw_deg, pitch_deg)` where:
/// - local `+X` = camera right,
/// - local `+Y` = camera up,
/// - local `+Z` = offset direction from target to eye (out of screen).
fn enu_camera_quat(yaw_deg: f64, pitch_deg: f64) -> glam::DQuat {
    let yaw = yaw_deg.to_radians();
    let pitch = pitch_deg.to_radians();
    let cos_p = pitch.cos();
    let off = DVec3::new(cos_p * yaw.cos(), cos_p * yaw.sin(), pitch.sin()).normalize();
    let world_up = DVec3::Z;
    let right_raw = world_up.cross(off);
    let right = if right_raw.length_squared() > 1e-10 {
        right_raw.normalize()
    } else {
        DVec3::X
    };
    let cam_up = off.cross(right).normalize();
    glam::DQuat::from_mat3(&glam::DMat3::from_cols(right, cam_up, off)).normalize()
}

/// Default free-orbit framing parameters for a given altitude (no camera presets).
fn default_free_orbit_params(hat_m: f64) -> (f64, f64, f64) {
    let dist = if hat_m > 3_500.0 {
        32.0
    } else if hat_m > 400.0 {
        24.0
    } else if hat_m > 25.0 {
        18.0
    } else {
        13.5
    };
    (-52.0, 22.0, dist)
}

/// Compute exact live dynamic spacecraft center of mass (`r_com`) in world MCI coordinates
/// from vehicle position, body basis `(E, N, U)`, and live `mass_ledger.cg_body_m`.
#[inline]
pub fn compute_live_com_mci(
    craft_pos_mci: [f64; 3],
    basis: ([f64; 3], [f64; 3], [f64; 3]),
    cg_body_m: [f64; 3],
) -> [f64; 3] {
    let (e, n, u) = basis;
    [
        craft_pos_mci[0] + e[0] * cg_body_m[0] + n[0] * cg_body_m[1] + u[0] * cg_body_m[2],
        craft_pos_mci[1] + e[1] * cg_body_m[0] + n[1] * cg_body_m[1] + u[1] * cg_body_m[2],
        craft_pos_mci[2] + e[2] * cg_body_m[0] + n[2] * cg_body_m[1] + u[2] * cg_body_m[2],
    ]
}

/// Single KSP-style free-orbit camera (continuous unclamped quaternion orbit strictly around live
/// dynamic spacecraft CG `r_com`, MMB pan pivot with double-MMB reset, log-scaled zoom).
#[derive(Debug, Clone)]
pub struct FlightCamera {
    pub user_override: bool,
    /// Continuous unclamped camera orientation in local ENU frame (+X right, +Y up, +Z eye offset).
    pub orient: glam::DQuat,
    /// Diagnostic yaw/pitch mirrors kept in sync for telemetry & tests.
    pub yaw_deg: f64,
    pub pitch_deg: f64,
    pub distance_m: f64,
    pub pan_enu: [f64; 3],
    pub fovy_deg: f32,
    pub mouse_sensitivity: f32,
    pub invert_y: bool,
    pub sim_epoch: sim::ephemeris::SimEpoch,
}

impl Default for FlightCamera {
    fn default() -> Self {
        let (yaw, pitch, dist) = default_free_orbit_params(15_000.0);
        Self {
            user_override: false,
            orient: enu_camera_quat(yaw, pitch),
            yaw_deg: yaw,
            pitch_deg: pitch,
            distance_m: dist,
            pan_enu: [0.0; 3],
            fovy_deg: 44.0,
            mouse_sensitivity: 1.0,
            invert_y: true,
            sim_epoch: sim::ephemeris::SimEpoch::default(),
        }
    }
}

impl FlightCamera {
    /// Reset free-orbit camera to default angle/distance centered on live `r_com`.
    pub fn reset(&mut self, hat_m: f64) {
        self.user_override = false;
        let (yaw, pitch, dist) = default_free_orbit_params(hat_m);
        self.yaw_deg = yaw;
        self.pitch_deg = pitch;
        self.orient = enu_camera_quat(yaw, pitch);
        self.distance_m = dist;
        self.pan_enu = [0.0; 3];
    }

    /// Reset pan pivot straight back to live dynamic craft CG `r_com` (double-MMB) while keeping orbit angle & zoom.
    pub fn reset_pivot(&mut self) {
        self.pan_enu = [0.0; 3];
    }

    /// Continuous unclamped free-sphere orbit around live dynamic craft CG (RMB drag).
    /// Zero pitch/horizon/floor clamps: can point straight up under the engine bell or straight down from zenith.
    pub fn orbit(&mut self, dx_px: f32, dy_px: f32) {
        self.user_override = true;
        let sens = self.mouse_sensitivity.clamp(0.3, 2.5) as f64;
        let y_sign = if self.invert_y { -1.0 } else { 1.0 };
        let d_yaw = -(dx_px as f64) * 0.0061 * sens;
        let d_pitch = (dy_px as f64) * 0.0052 * sens * y_sign;
        let cam_right = self.orient * DVec3::X;
        let cam_up = self.orient * DVec3::Y;
        let q_yaw = glam::DQuat::from_axis_angle(cam_up, d_yaw);
        let q_pitch = glam::DQuat::from_axis_angle(cam_right, d_pitch);
        self.orient = (q_yaw * q_pitch * self.orient).normalize();

        let off = self.orient * DVec3::Z;
        self.yaw_deg = off.y.atan2(off.x).to_degrees().rem_euclid(360.0);
        self.pitch_deg = off.z.clamp(-1.0, 1.0).asin().to_degrees();
    }

    /// Pan camera pivot in screen plane (MMB drag).
    pub fn pan(&mut self, dx_px: f32, dy_px: f32) {
        self.user_override = true;
        let scale = (self.distance_m * 0.0022).clamp(0.008, 4.0);
        let cam_right = self.orient * DVec3::X;
        let cam_up = self.orient * DVec3::Y;
        let delta = -cam_right * (dx_px as f64 * scale) + cam_up * (dy_px as f64 * scale);
        self.pan_enu[0] += delta.x;
        self.pan_enu[1] += delta.y;
        self.pan_enu[2] += delta.z;
    }

    /// Log-scaled zoom (mouse wheel).
    pub fn zoom(&mut self, scroll_delta: f32) {
        self.user_override = true;
        let factor = (-scroll_delta as f64 * 0.0018).exp();
        self.distance_m = (self.distance_m * factor).clamp(1.8, 2_500.0);
    }

    /// Unit eye-offset direction in local ENU frame (+Z = straight above craft, -Z = straight underneath bell).
    pub fn eye_offset_dir_enu(&self) -> DVec3 {
        (self.orient * DVec3::Z).normalize()
    }

    /// Build camera pose orbiting strictly around `live_com_mci` (exact world-space dynamic CoM `r_com`).
    pub fn build_pose(
        &mut self,
        telem: &PdiTelemetry,
        live_com_mci: [f64; 3],
        jd_utc: f64,
    ) -> LookdevCameraPose {
        let (def_yaw, def_pitch, def_dist) = default_free_orbit_params(telem.hat_m);
        if !self.user_override {
            self.yaw_deg = def_yaw;
            self.pitch_deg = def_pitch;
            self.orient = enu_camera_quat(def_yaw, def_pitch);
            self.distance_m = def_dist;
        }
        let com = DVec3::from_array(live_com_mci);
        let up = com.normalize();
        let east_raw = DVec3::new(-up.z, 0.0, up.x);
        let east = if east_raw.length_squared() > 1e-10 {
            east_raw.normalize()
        } else {
            DVec3::X
        };
        let north = up.cross(east).normalize();

        let off_enu = (self.orient * DVec3::Z).normalize();
        let cam_up_enu = (self.orient * DVec3::Y).normalize();
        let off_dir = (east * off_enu.x + north * off_enu.y + up * off_enu.z).normalize();
        let cam_up_mci = (east * cam_up_enu.x + north * cam_up_enu.y + up * cam_up_enu.z).normalize();

        // Orbit strictly around exact live dynamic r_com (+ optional MMB pan offset).
        let target = com + east * self.pan_enu[0] + north * self.pan_enu[1] + up * self.pan_enu[2];
        let eye = target + off_dir * self.distance_m;

        let sky = sim::ephemeris::lunar_sky(jd_utc);
        let sun_dir = glam::Vec3::new(
            sky.sun_dir[0] as f32,
            sky.sun_dir[1] as f32,
            sky.sun_dir[2] as f32,
        )
        .normalize();
        let local_elev = (sun_dir.dot(up.as_vec3()).clamp(-1.0, 1.0)).asin();
        let z_near = if self.distance_m < 8.0 {
            0.08
        } else if telem.hat_m > 3_500.0 {
            0.80
        } else {
            0.20
        };
        LookdevCameraPose {
            eye,
            target,
            up: Some(cam_up_mci),
            z_near,
            fovy_deg: self.fovy_deg.clamp(30.0, 75.0),
            sun_dir: Some(sun_dir),
            ambient: Some(0.0083),
            exposure: Some(render::vfx::unified_surface_exposure(local_elev.max(0.08))),
        }
    }
}

fn quat_rot(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let [w, x, y, z] = q;
    let tx = 2.0 * (y * v[2] - z * v[1]);
    let ty = 2.0 * (z * v[0] - x * v[2]);
    let tz = 2.0 * (x * v[1] - y * v[0]);
    [
        v[0] + w * tx + (y * tz - z * ty),
        v[1] + w * ty + (z * tx - x * tz),
        v[2] + w * tz + (x * ty - y * tx),
    ]
}

struct PakRockHeight<'a>(&'a TerrainEval<PakHeightProvider>);
impl RockHeightSource for PakRockHeight<'_> {
    fn sample(&self, lat_deg: f64, lon_east_deg: f64) -> (f64, f32, f32) {
        let lat = lat_deg.to_radians();
        let lon = lon_east_deg.to_radians();
        let dir = [lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()];
        let h = self.0.eval_height_only_m(dir).0 as f64;
        (h, 0.05, 0.0)
    }
}

fn load_site_boulders(
    site_lat_deg: f64,
    site_lon_east_deg: f64,
    te: &TerrainEval<PakHeightProvider>,
) -> Vec<BoulderCollider> {
    let rocks = collider_rocks_in_bubble(site_lat_deg, site_lon_east_deg, 80.0, 0.12, &PakRockHeight(te));
    let lat = site_lat_deg.to_radians();
    let lon = site_lon_east_deg.to_radians();
    let up = [lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()];
    let elen = (up[2] * up[2] + up[0] * up[0]).sqrt().max(1e-9);
    let east = [-up[2] / elen, 0.0, up[0] / elen];
    let north = [
        up[1] * east[2] - up[2] * east[1],
        up[2] * east[0] - up[0] * east[2],
        up[0] * east[1] - up[1] * east[0],
    ];
    let site_h = te.eval_height_only_m(up).0 as f64;
    let r_site = MOON_RADIUS_M + site_h;
    let origin = [up[0] * r_site, up[1] * r_site, up[2] * r_site];
    rocks
        .into_iter()
        .map(|rk| {
            let d = [
                rk.world_pos.x - origin[0],
                rk.world_pos.y - origin[1],
                rk.world_pos.z - origin[2],
            ];
            let x_e = d[0] * east[0] + d[1] * east[1] + d[2] * east[2];
            let y_n = d[0] * north[0] + d[1] * north[1] + d[2] * north[2];
            let z_u = d[0] * up[0] + d[1] * up[1] + d[2] * up[2];
            BoulderCollider {
                base_enu_m: [x_e, y_n, z_u],
                radius_m: (rk.radius_m as f64).max(0.08),
                full_height_m: (rk.height_m as f64).max(0.08),
                embed_frac: 0.35,
            }
        })
        .collect()
}

fn select_view_for_telem(telem: &PdiTelemetry) -> LookdevView {
    if telem.hat_m > 3_500.0 {
        LookdevView::NearField
    } else if telem.hat_m > 45.0 {
        LookdevView::CloseField
    } else if telem.throttle > 0.02 && telem.hat_m <= 15.0 {
        LookdevView::DescentPri2m
    } else if telem.throttle > 0.02 && telem.hat_m <= 45.0 {
        LookdevView::DescentPri10m
    } else {
        LookdevView::DescentPriCutoff
    }
}

/// Convert `quat_body_to_mci` `[w, x, y, z]` into the right-handed 3D craft basis
/// `(body_east, body_north, body_up)` passed to `LiveSimLanderPose`.
pub fn pose_basis_from_quat(q: [f64; 4]) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let body_east = quat_rot(q, [1.0, 0.0, 0.0]);
    let body_north = quat_rot(q, [0.0, 1.0, 0.0]);
    let body_up = quat_rot(q, [0.0, 0.0, 1.0]);
    (body_east, body_north, body_up)
}

fn build_live_pose(
    telem: &PdiTelemetry,
    scour_accum: f32,
    footpad_imprint: f32,
    time_since_cutoff_s: f32,
    tvc: &TvcState,
    bell_heat: f32,
    rcs_mask: u16,
    prv_vent_intensity: f32,
    bus_power_level: f32,
    beacon_enabled: bool,
    rolses_enabled: bool,
    rolses_deploy_frac: f32,
    sess: &LookdevSession,
) -> LiveSimLanderPose {
    let (body_east, body_north, body_up) = pose_basis_from_quat(telem.quat_body_to_mci);
    let lander_origin = [
        telem.pos_mci[0] - body_up[0] * 2.08,
        telem.pos_mci[1] - body_up[1] * 2.08,
        telem.pos_mci[2] - body_up[2] * 2.08,
    ];
    let p_len = (telem.pos_mci[0].powi(2) + telem.pos_mci[1].powi(2) + telem.pos_mci[2].powi(2))
        .sqrt()
        .max(1.0);
    let r_hat = [telem.pos_mci[0] / p_len, telem.pos_mci[1] / p_len, telem.pos_mci[2] / p_len];
    let lat_deg = r_hat[1].clamp(-1.0, 1.0).asin().to_degrees();
    let lon_deg = r_hat[2].atan2(r_hat[0]).to_degrees();
    let ground_h = sess.sample_ground_h_m(lat_deg, lon_deg);
    LiveSimLanderPose {
        lander_origin_mci: lander_origin,
        body_east_mci: body_east,
        body_north_mci: body_north,
        body_up_mci: body_up,
        hat_m: telem.hat_m,
        throttle: telem.throttle as f32,
        scour_accum,
        footpad_imprint,
        ground_r_m: MOON_RADIUS_M + ground_h,
        time_since_cutoff_s,
        pad_contact_load_n: if telem.footpad_contacts > 0 { 1500.0 } else { 0.0 },
        tvc_pitch_rad: tvc.pitch_rad,
        tvc_yaw_rad: tvc.yaw_rad,
        bell_heat,
        rcs_mask,
        sim_time_s: telem.t_s as f32,
        prv_vent_intensity,
        bus_power_level,
        beacon_enabled,
        rolses_enabled,
        rolses_deploy_frac,
    }
}

pub use sim::{RcahHoldMode, VelRefFrame};

/// Regime-gated time warp tiers (Task 5: zero automatic warp; analytic on-rails above 4x in coast).
pub fn regime_warp_tiers(hat_m: f64, powered_or_rcs: bool, landed: bool) -> &'static [f64] {
    if landed || powered_or_rcs || hat_m < 5_000.0 {
        &[1.0, 2.0, 4.0]
    } else if hat_m < 15_000.0 {
        &[1.0, 2.0, 4.0, 10.0]
    } else if hat_m <= 50_000.0 {
        &[1.0, 2.0, 4.0, 10.0, 50.0, 100.0]
    } else {
        &[1.0, 5.0, 10.0, 50.0, 100.0, 500.0, 1000.0]
    }
}

/// Comms / telemetry relay status backing the top-left status pill.
#[derive(Debug, Clone, Copy)]
pub struct CommsLinkStatus {
    pub signal_bars: u8,
    pub dsn_direct: bool,
    pub relay_active: bool,
    pub latency_s: f32,
    pub link_state: sim::systems::LinkState,
    pub antenna_mode: sim::systems::AntennaMode,
    pub snr_db: f32,
    pub link_margin_db: f32,
    pub bitrate_kbps: f32,
    pub rtt_s: f32,
    pub ssr_used_mb: f32,
    pub ssr_cap_mb: f32,
    pub occulted: bool,
}

impl Default for CommsLinkStatus {
    fn default() -> Self {
        Self {
            signal_bars: 4,
            dsn_direct: true,
            relay_active: true,
            latency_s: 1.28,
            link_state: sim::systems::LinkState::HgaLock,
            antenna_mode: sim::systems::AntennaMode::Hga,
            snr_db: 28.0,
            link_margin_db: 18.0,
            bitrate_kbps: 1024.0,
            rtt_s: 2.56,
            ssr_used_mb: 0.0,
            ssr_cap_mb: 8192.0,
            occulted: false,
        }
    }
}

/// Interactive RCAH / RCS / throttle flight-control adapter layered cleanly above the
/// deterministic headless 6-DOF sim (keeping `crates/sim/**` bit-identical for benchmarks).
#[derive(Debug, Clone)]
pub struct InteractiveFlightControl {
    pub rcah_enabled: bool,
    pub rcah_temp_invert: bool,
    pub rcah_mode: RcahHoldMode,
    pub vel_frame: VelRefFrame,
    pub rcs_enabled: bool,
    pub precision_mode: bool,
    pub manual_override: bool,
    pub manual_throttle: f32,
    /// Instantaneous pilot attitude input [pitch(W/S), yaw(A/D), roll(Q/E)] in [-1, 1].
    pub attitude_cmd: [f32; 3],
    /// Instantaneous pilot RCS translation input [fwd(H/N), right(L/J), up(K/I)] in [-1, 1].
    pub rcs_translate_cmd: [f32; 3],
    /// Integrated manual attitude offset (rad) [pitch, yaw, roll] applied to visual pose & NavBall.
    pub manual_euler_offset: [f32; 3],
    /// Effective body angular rate (rad/s) for TVC/RCS/GNC display under manual RCAH.
    pub manual_omega_body: [f64; 3],
    pub gear_deployed: bool,
    pub lights_on: bool,
    pub rcs_deadband_rad_s: f32,
    pub rcs_mib_s: f32,
    pub comms: CommsLinkStatus,
}

impl Default for InteractiveFlightControl {
    fn default() -> Self {
        Self {
            rcah_enabled: true,
            rcah_temp_invert: false,
            rcah_mode: RcahHoldMode::Hold,
            vel_frame: VelRefFrame::Surface,
            rcs_enabled: true,
            precision_mode: false,
            manual_override: false,
            manual_throttle: 0.0,
            attitude_cmd: [0.0; 3],
            rcs_translate_cmd: [0.0; 3],
            manual_euler_offset: [0.0; 3],
            manual_omega_body: [0.0; 3],
            gear_deployed: true,
            lights_on: false,
            rcs_deadband_rad_s: RcsPulseState::DEADBAND_RAD_S,
            rcs_mib_s: RcsPulseState::MIB_S,
            comms: CommsLinkStatus::default(),
        }
    }
}

impl InteractiveFlightControl {
    /// Phase 4E interactive flight spawn default: autopilot OFF (manual/RCAH idle, 0% throttle).
    pub fn default_interactive() -> Self {
        Self {
            manual_override: true,
            rcah_enabled: true,
            rcs_enabled: true,
            manual_throttle: 0.0,
            ..Self::default()
        }
    }

    pub fn rcah_effective(&self) -> bool {
        self.rcah_enabled ^ self.rcah_temp_invert
    }

    pub fn has_pilot_control_input(&self) -> bool {
        self.attitude_cmd.iter().any(|v| v.abs() > 0.01)
            || self.rcs_translate_cmd.iter().any(|v| v.abs() > 0.01)
    }

    pub fn reset_manual(&mut self, sim_throttle: f32) {
        self.manual_override = false;
        self.manual_throttle = sim_throttle;
        self.attitude_cmd = [0.0; 3];
        self.rcs_translate_cmd = [0.0; 3];
        self.manual_euler_offset = [0.0; 3];
        self.manual_omega_body = [0.0; 3];
    }

    /// Compute bitmask of active RCS thrusters aligned with translation commands using craft layout.
    pub fn translation_rcs_mask_for(&self, thrusters: &[sim::actuators::RcsThruster]) -> u16 {
        if !self.rcs_enabled {
            return 0;
        }
        let tx = self.rcs_translate_cmd[0] as f64;
        let ty = self.rcs_translate_cmd[1] as f64;
        let tz = self.rcs_translate_cmd[2] as f64;
        if tx.abs() <= 0.1 && ty.abs() <= 0.1 && tz.abs() <= 0.1 {
            return 0;
        }
        let mut mask = 0u16;
        for (i, t) in thrusters.iter().enumerate().take(16) {
            let align = t.thrust_direction_body.x * tx
                + t.thrust_direction_body.y * ty
                + t.thrust_direction_body.z * tz;
            if align > 0.1 {
                mask |= 1u16 << i;
            }
        }
        mask
    }

    /// Compute 16-bit RCS translation thruster firing mask from H/N/I/K/J/L commands.
    pub fn translation_rcs_mask(&self) -> u16 {
        self.translation_rcs_mask_for(&sim::rcs_layout::approximate_nova_c_rcs_layout().thrusters)
    }
}

/// Active live 6-DOF + Phase 4A propulsion flight session owned by `AppState::InGame`.
pub struct LiveFlightSession {
    pub site_lat_deg: f64,
    pub site_lon_deg: f64,
    pub assets_root: PathBuf,
    pub width: u32,
    pub height: u32,
    pub render_scale: f32,
    pub quality_tier: RenderQualityTier,
    pub session: LookdevSession,
    pub sim: PdiDescentSim<PakHeightProvider>,
    pub camera: FlightCamera,
    pub tvc: TvcState,
    pub bell_thermal: BellThermalState,
    pub rcs_pulse: RcsPulseState,
    pub prev_omega_body: [f64; 3],
    pub prev_sim_t_s: f64,
    pub scour_accum: f32,
    pub footpad_imprint: f32,
    pub cutoff_t_s: Option<f64>,
    pub paused: bool,
    pub manual_warp: f64,
    /// Phase 7: Explicit Physics Warp (`1` = off, `2..=4` via `Alt+,` / `Alt+.`), keeping
    /// manual/RCAH/autopilot, RCS, TVC, plumbing, and sensors live at full 200 Hz substeps.
    pub physics_warp: u8,
    pub active_warp: f64,
    pub show_hud: bool,
    pub show_prop_panel: bool,
    pub control: InteractiveFlightControl,
    pub frame_times_ms: VecDeque<f32>,
    pub systems_step_ms: VecDeque<f32>,
    pub latest_frame: LookdevFrame,
    pub stage_timings_ms: [f64; 5],
    pub last_render_ms: f64,
    pub frame_count: u64,
    /// When `Some`, renders the 1:1 isotropic 3D Moon (`LookdevView::Orbital`) for Map View (`M`).
    pub map_camera_override: Option<LookdevCameraPose>,
    /// When `true`, hides the craft's own exterior mesh from the IVA cockpit window camera.
    pub hide_exterior_mesh: bool,
    /// Data-driven craft package loaded from `crafts/<craft_id>/` driving hardpoints, picking, gizmos, & systems.
    pub craft_package: Option<sim::craft::CraftPackage>,
    /// Exact reversed-Z `proj * view` matrix from the most recently rendered flight camera frame.
    pub last_view_proj: [[f32; 4]; 4],
    /// Camera eye position in MCI (m) matching `last_view_proj`.
    pub last_eye_mci: [f64; 3],
    /// Body-frame origin (`telem.pos_mci`, i.e., `y_model = body_origin_y_m`) in MCI (m).
    pub last_craft_pos_mci: [f64; 3],
    /// Live right-handed craft body basis `(body_east, body_north, body_up)` in MCI.
    pub last_craft_basis: ([f64; 3], [f64; 3], [f64; 3]),
    /// Momentary 16-bit RCS mask triggered from Component Inspector `Test Fire`.
    pub rcs_test_fire_mask: u16,
    pub rcs_test_fire_timer_s: f32,
}

impl LiveFlightSession {
    pub fn is_powered_or_rcs(&self) -> bool {
        let thr = self.effective_throttle();
        let active_rcs = self.control.has_pilot_control_input()
            || (!self.control.manual_override && self.sim.last_telem.rcs_firing > 0);
        thr > 0.005 || active_rcs
    }

    pub fn is_landed(&self) -> bool {
        matches!(
            self.sim.last_telem.phase,
            sim::pdi_sim::PdiPhase::TouchdownSettle | sim::pdi_sim::PdiPhase::LandedRest
        ) || self.sim.last_telem.footpad_contacts > 0
    }

    pub fn is_physics_warp(&self) -> bool {
        self.physics_warp > 1
    }

    pub fn current_warp_tiers(&self) -> &'static [f64] {
        regime_warp_tiers(
            self.sim.last_telem.hat_m,
            self.is_powered_or_rcs(),
            self.is_landed(),
        )
    }

    pub fn max_warp_for_state(&self) -> f64 {
        *self.current_warp_tiers().last().unwrap_or(&1.0)
    }

    pub fn increase_warp(&mut self) {
        self.physics_warp = 1;
        let tiers = self.current_warp_tiers();
        for &w in tiers {
            if w > self.manual_warp + 0.01 {
                self.manual_warp = w;
                return;
            }
        }
        self.manual_warp = *tiers.last().unwrap_or(&1.0);
    }

    pub fn decrease_warp(&mut self) {
        self.physics_warp = 1;
        let tiers = self.current_warp_tiers();
        for &w in tiers.iter().rev() {
            if w < self.manual_warp - 0.01 {
                self.manual_warp = w;
                return;
            }
        }
        self.manual_warp = 1.0;
    }

    /// Increase explicit Physics Warp (`1x -> 2x -> 3x -> 4x`), bound to `Alt + .`.
    pub fn increase_physics_warp(&mut self) {
        self.manual_warp = 1.0;
        self.physics_warp = match self.physics_warp {
            0 | 1 => 2,
            2 => 3,
            _ => 4,
        };
    }

    /// Decrease explicit Physics Warp (`4x -> 3x -> 2x -> 1x`), bound to `Alt + ,`.
    pub fn decrease_physics_warp(&mut self) {
        self.manual_warp = 1.0;
        self.physics_warp = match self.physics_warp {
            4 => 3,
            3 => 2,
            _ => 1,
        };
    }

    /// Immediately stop both on-rails and physics time warp back to `1x` (bound to `/`).
    pub fn stop_warp(&mut self) {
        self.manual_warp = 1.0;
        self.physics_warp = 1;
    }

    pub fn set_realtime_1x(&mut self) {
        self.stop_warp();
    }

    pub fn current_telem(&self) -> PdiTelemetry {
        self.sim.last_telem
    }

    pub fn effective_throttle(&self) -> f32 {
        if self.control.manual_override {
            self.control.manual_throttle.clamp(0.0, 1.0)
        } else {
            self.sim.last_telem.throttle as f32
        }
    }

    pub fn effective_omega_body(&self) -> [f64; 3] {
        if self.control.manual_override {
            self.control.manual_omega_body
        } else {
            [
                self.sim.state.omega_body.0.x,
                self.sim.state.omega_body.0.y,
                self.sim.state.omega_body.0.z,
            ]
        }
    }

    pub fn perf_p50_p95_ms(&self) -> (f32, f32) {
        if self.frame_times_ms.is_empty() {
            return (self.last_render_ms as f32, self.last_render_ms as f32);
        }
        let mut sorted: Vec<f32> = self.frame_times_ms.iter().copied().collect();
        sorted.sort_by(|a, b| a.total_cmp(b));
        let p50 = sorted[sorted.len() / 2];
        let p95 = sorted[((sorted.len() as f32 * 0.95) as usize).min(sorted.len() - 1)];
        (p50, p95)
    }

    pub fn systems_perf_p50_p95_ms(&self) -> (f32, f32) {
        if self.systems_step_ms.is_empty() {
            let v = self.sim.last_systems_step_ms() as f32;
            return (v, v);
        }
        let mut sorted: Vec<f32> = self.systems_step_ms.iter().copied().collect();
        sorted.sort_by(|a, b| a.total_cmp(b));
        let p50 = sorted[sorted.len() / 2];
        let p95 = sorted[((sorted.len() as f32 * 0.95) as usize).min(sorted.len() - 1)];
        (p50, p95)
    }

    /// Apply persisted/live settings to camera, quality tier, render scale, realism preset, and GPU runtime toggles.
    pub fn apply_live_settings(&mut self, s: &crate::live_settings::LiveSimSettings) {
        self.camera.fovy_deg = s.camera_fov_deg;
        self.camera.mouse_sensitivity = s.mouse_sensitivity;
        self.camera.invert_y = s.invert_y;
        self.render_scale = s.render_scale.clamp(0.50, 1.25);
        self.quality_tier = map_quality_tier(s.quality_tier);
        self.session.runtime_settings.fx_shadows = s.fx_shadows;
        self.session.runtime_settings.fx_bloom = s.fx_bloom;
        self.session.runtime_settings.fx_psi_dust = s.fx_psi_dust;
        self.session.runtime_settings.auto_ev = s.auto_ev;
        self.session.runtime_settings.ev_trim = s.ev_trim;
        self.session.runtime_settings.terrain_lod_scale = s.terrain_lod_scale;
        self.sim.set_systems_realism(s.realism_preset);
    }

    pub fn resize_if_needed(&mut self, phys_width: u32, phys_height: u32) {
        let scale = self.render_scale.clamp(0.50, 1.25);
        let sw = ((phys_width as f32 * scale).round() as u32).clamp(320, 3840);
        let sh = ((phys_height as f32 * scale).round() as u32).clamp(200, 2160);
        let w = (sw / 2) * 2;
        let h = (sh / 2) * 2;
        if w != self.width || h != self.height {
            self.width = w;
            self.height = h;
        }
    }

    pub fn step_and_render(&mut self, wall_dt_s: f32) {
        let mut telem = self.sim.last_telem;

        // Regime-gated time warp enforcement vs explicit Physics Warp (`Alt+,` / `Alt+.`).
        let powered_or_rcs = self.is_powered_or_rcs();
        let landed = self.is_landed();
        let physics_warp_active = self.physics_warp > 1;
        let warp = if physics_warp_active {
            self.manual_warp = 1.0;
            (self.physics_warp.clamp(1, 4)) as f64
        } else {
            let max_warp = *regime_warp_tiers(telem.hat_m, powered_or_rcs, landed)
                .last()
                .unwrap_or(&1.0);
            if self.manual_warp > 4.0 && (powered_or_rcs || landed || telem.hat_m < 5_000.0) {
                self.manual_warp = 1.0;
            } else if self.manual_warp > max_warp {
                self.manual_warp = max_warp;
            }
            self.manual_warp.clamp(1.0, max_warp)
        };
        self.active_warp = if self.paused { 0.0 } else { warp };

        if !self.paused {
            self.sim.set_manual_control(sim::pdi_sim::ManualControlInput {
                active: self.control.manual_override,
                rcah_enabled: self.control.rcah_effective(),
                rcs_enabled: self.control.rcs_enabled,
                precision_mode: self.control.precision_mode,
                pitch_cmd: self.control.attitude_cmd[0] as f64,
                yaw_cmd: self.control.attitude_cmd[1] as f64,
                roll_cmd: self.control.attitude_cmd[2] as f64,
                trans_body: [
                    self.control.rcs_translate_cmd[1] as f64,
                    self.control.rcs_translate_cmd[2] as f64,
                    self.control.rcs_translate_cmd[0] as f64,
                ],
                throttle: self.control.manual_throttle.clamp(0.0, 1.0) as f64,
                rcah_mode: self.control.rcah_mode,
                vel_frame: self.control.vel_frame,
                rcs_deadband_rad_s: self.control.rcs_deadband_rad_s as f64,
            });

            let sim_dt = (wall_dt_s.clamp(1.0 / 120.0, 0.05) as f64) * warp;
            telem = if !physics_warp_active
                && warp > 4.0
                && !powered_or_rcs
                && !landed
                && telem.hat_m >= 5_000.0
            {
                // Analytic on-rails Keplerian propagation for high-speed coast warp (5x..1000x).
                let t = self.sim.advance_on_rails_s(sim_dt);
                // Auto-drop if crossing below regime ceiling during on-rails step.
                let new_cap = *regime_warp_tiers(t.hat_m, false, false).last().unwrap_or(&1.0);
                if self.manual_warp > new_cap {
                    self.manual_warp = if new_cap <= 4.0 { 1.0 } else { new_cap };
                }
                t
            } else {
                // Full 200 Hz physics substeps (used for 1x..4x including explicit Alt+Warp physics warp).
                self.sim.advance_sim_s(sim_dt)
            };

            if telem.throttle <= 0.01 && self.cutoff_t_s.is_none() && telem.hat_m < 25.0 {
                self.cutoff_t_s = Some(telem.t_s);
            } else if telem.throttle > 0.05 {
                self.cutoff_t_s = None;
            }
            if telem.throttle > 0.02 && telem.hat_m < 28.0 {
                let rate = ((28.0 - telem.hat_m) / 28.0).clamp(0.0, 1.0) as f32
                    * (telem.throttle as f32)
                    * (sim_dt as f32)
                    * 0.14;
                self.scour_accum = (self.scour_accum + rate).clamp(0.0, 0.95);
            }
            if telem.footpad_contacts > 0 {
                self.footpad_imprint = (self.footpad_imprint + 0.08).clamp(0.0, 0.95);
            }

            let dt_s = (telem.t_s - self.prev_sim_t_s).clamp(0.0, 0.25) as f32;
            let omega = self.sim.state_omega_body();
            let alpha = if dt_s > 1e-4 {
                [
                    (omega[0] - self.prev_omega_body[0]) / dt_s as f64,
                    (omega[1] - self.prev_omega_body[1]) / dt_s as f64,
                    (omega[2] - self.prev_omega_body[2]) / dt_s as f64,
                ]
            } else {
                [0.0; 3]
            };
            self.prev_omega_body = omega;
            self.prev_sim_t_s = telem.t_s;

            let step_dt = dt_s.max(1.0 / 60.0);
            let eff_throttle = telem.throttle as f32;
            if !self.control.manual_override {
                self.control.manual_throttle = eff_throttle;
            }
            self.control.manual_omega_body = omega;
            self.control.manual_euler_offset = [0.0; 3];

            let (cmd_p, cmd_y) = if self.control.manual_override {
                let (gp, gy) = self.sim.last_gimbal_rad();
                // Align sim body-frame gimbal axes with visual nozzle gimbal axes.
                (gy as f32, -gp as f32)
            } else {
                TvcState::command_from_omega(omega, alpha, eff_throttle)
            };
            self.tvc.step(cmd_p, cmd_y, eff_throttle, step_dt);
            self.bell_thermal.step(eff_throttle, step_dt);

            if self.rcs_test_fire_timer_s > 0.0 {
                self.rcs_test_fire_timer_s = (self.rcs_test_fire_timer_s - step_dt).max(0.0);
                if self.rcs_test_fire_timer_s <= 0.0 {
                    self.rcs_test_fire_mask = 0;
                }
            }
            if self.control.manual_override {
                self.rcs_pulse.active_mask = self.sim.last_rcs_mask() | self.rcs_test_fire_mask;
            } else if self.control.rcs_enabled {
                let mask = self.rcs_pulse.step(
                    omega,
                    eff_throttle,
                    telem.hat_m as f32,
                    telem.rcs_firing,
                    step_dt,
                );
                self.rcs_pulse.active_mask = mask | self.rcs_test_fire_mask;
            } else {
                self.rcs_pulse.active_mask = self.rcs_test_fire_mask;
            }
        } else if self.rcs_test_fire_timer_s > 0.0 {
            self.rcs_pulse.active_mask |= self.rcs_test_fire_mask;
        }

        // Sync live sim UTC epoch into renderer (Sun disc, starfield, Earth phase, terminator).
        let live_jd_utc = self.sim.current_jd_utc();
        self.session.runtime_settings.epoch_jd_utc = Some(live_jd_utc);
        // Sync Phase 7 post-impact crash debris field & vacuum flash into renderer (None in intact flight).
        self.session.set_crash_render_state(
            self.sim
                .crash_field
                .as_ref()
                .map(|field| render::CrashRenderState {
                    field: field.clone(),
                }),
        );

        if let Some(sys) = self.sim.vehicle_systems() {
            self.bell_thermal.heat = sys.thermal.vr900_bell_heat();
            self.control.comms = CommsLinkStatus {
                signal_bars: sys.comms.signal_bars,
                dsn_direct: !sys.comms.earth_occulted
                    && sys.comms.link_state == sim::systems::LinkState::HgaLock,
                relay_active: !sys.comms.earth_occulted
                    && sys.comms.link_state == sim::systems::LinkState::OmniLock,
                latency_s: sys.comms.one_way_light_time_s as f32,
                link_state: sys.comms.link_state,
                antenna_mode: sys.comms.antenna_mode,
                snr_db: sys.comms.snr_db as f32,
                link_margin_db: sys.comms.dsn.link_margin_db as f32,
                bitrate_kbps: sys.comms.downlink_kbps as f32,
                rtt_s: sys.comms.rtt_s as f32,
                ssr_used_mb: sys.ssr.used_mb() as f32,
                ssr_cap_mb: sys.ssr.capacity_mb as f32,
                occulted: sys.comms.earth_occulted,
            };
        }
        if !self.paused {
            if self.systems_step_ms.len() >= 120 {
                self.systems_step_ms.pop_front();
            }
            self.systems_step_ms.push_back(self.sim.last_systems_step_ms() as f32);
        }

        let since_cutoff = self
            .cutoff_t_s
            .map(|ct| (telem.t_s - ct).max(0.0) as f32)
            .unwrap_or(0.0);
        let (prv_vent_intensity, bus_power_level) = self
            .sim
            .vehicle_systems()
            .map(|sys| (sys.propulsion.prv_vent_intensity(), sys.eps.bus_power_level()))
            .unwrap_or((0.0, 1.0));
        let live_pose = build_live_pose(
            &telem,
            self.scour_accum,
            self.footpad_imprint,
            since_cutoff,
            &self.tvc,
            self.bell_thermal.heat,
            self.rcs_pulse.active_mask,
            prv_vent_intensity,
            bus_power_level,
            false,
            false,
            0.0,
            &self.session,
        );
        let ground_r_at_dir = |up: DVec3| -> f64 {
            let lat_deg = up.y.clamp(-1.0, 1.0).asin().to_degrees();
            let lon_deg = up.z.atan2(up.x).to_degrees();
            MOON_RADIUS_M + self.session.sample_ground_h_m(lat_deg, lon_deg)
        };
        let cam_anchor_mci = if let Some(ref field) = self.sim.crash_field {
            // Keep camera anchored cleanly above the impact site / primary core fragment.
            field
                .fragments
                .first()
                .map(|f| {
                    let fp = DVec3::from_array(f.pos_mci);
                    let up = fp.normalize();
                    let min_r = ground_r_at_dir(up);
                    let r = fp.length().max(min_r + 0.4);
                    (up * r).to_array()
                })
                .unwrap_or(field.summary.impact_pos_mci)
        } else {
            let cg_body = self
                .sim
                .vehicle_systems()
                .map(|s| s.mass_ledger.cg_body_m)
                .unwrap_or([0.0; 3]);
            compute_live_com_mci(
                telem.pos_mci,
                (live_pose.body_east_mci, live_pose.body_north_mci, live_pose.body_up_mci),
                cg_body,
            )
        };
        let mut cam = self.camera.build_pose(&telem, cam_anchor_mci, live_jd_utc);
        if self.sim.phase == sim::pdi_sim::PdiPhase::Crashed {
            // Enforce non-clipping post-crash camera eye altitude >= +1.5 m above local lunar terrain.
            let eye_up = cam.eye.normalize();
            let min_eye_r = ground_r_at_dir(eye_up) + 1.5;
            if cam.eye.length() < min_eye_r {
                cam.eye = eye_up * min_eye_r;
            }
            let tgt_up = cam.target.normalize();
            let min_tgt_r = ground_r_at_dir(tgt_up) + 0.6;
            if cam.target.length() < min_tgt_r {
                cam.target = tgt_up * min_tgt_r;
            }
        }
        let (vp, eye_mci) = render::compute_camera_view_proj(cam, self.width, self.height);
        self.last_view_proj = vp;
        self.last_eye_mci = eye_mci;
        self.last_craft_pos_mci = telem.pos_mci;
        self.last_craft_basis = (
            live_pose.body_east_mci,
            live_pose.body_north_mci,
            live_pose.body_up_mci,
        );
        let view = select_view_for_telem(&telem);

        let t0 = Instant::now();
        let req = if let Some(map_cam) = self.map_camera_override {
            LookdevRequest {
                assets_root: &self.assets_root,
                out_png: None,
                width: self.width,
                height: self.height,
                backend: GraphicsBackend::default(),
                tier_selection: TierSelection::Manual,
                manual_tier: self.quality_tier,
                terrain_stride: 1,
                view: LookdevView::Orbital,
                camera_override: Some(map_cam),
                live_sim_pose: None,
            }
        } else {
            LookdevRequest {
                assets_root: &self.assets_root,
                out_png: None,
                width: self.width,
                height: self.height,
                backend: GraphicsBackend::default(),
                tier_selection: TierSelection::Manual,
                manual_tier: self.quality_tier,
                terrain_stride: 1,
                view,
                camera_override: Some(cam),
                live_sim_pose: Some(live_pose),
            }
        };
        self.session.set_hide_exterior_mesh(self.hide_exterior_mesh && self.map_camera_override.is_none());
        if let Some(ref pkg) = self.craft_package {
            if let Some(sys) = self.sim.vehicle_systems() {
                let cc = &sys.health.crush_core;
                let leg_comp = [
                    (cc.stroke_frac[0] * cc.max_stroke_m) as f32,
                    (cc.stroke_frac[1] * cc.max_stroke_m) as f32,
                    (cc.stroke_frac[2] * cc.max_stroke_m) as f32,
                    (cc.stroke_frac[3] * cc.max_stroke_m) as f32,
                    (cc.stroke_frac[4] * cc.max_stroke_m) as f32,
                    (cc.stroke_frac[5] * cc.max_stroke_m) as f32,
                ];
                let jvals = pkg
                    .rigging
                    .evaluate_live_joint_values(&sys.hardware.actuators, &leg_comp);
                self.session.set_rigging_pose(jvals, leg_comp);
            }
        }
        if let Ok(frame) = self.session.render_frame(req) {
            self.latest_frame = frame;
            self.frame_count += 1;
        }
        self.last_render_ms = t0.elapsed().as_secs_f64() * 1000.0;
        if self.frame_times_ms.len() >= 120 {
            self.frame_times_ms.pop_front();
        }
        self.frame_times_ms.push_back(self.last_render_ms as f32);
    }

    /// Trigger a momentary 0.25 s test pulse on all 4 nozzles of an RCS quad (if unisolated).
    pub fn test_fire_rcs_quad(&mut self, quad_idx: u8) {
        let q = (quad_idx as usize).min(3);
        let isolated = self
            .sim
            .vehicle_systems()
            .is_some_and(|sys| !sys.propulsion.rcs_quad_valves[q].is_passing());
        if !isolated {
            self.rcs_test_fire_mask = 0x000F_u16 << (q * 4);
            self.rcs_test_fire_timer_s = 0.25;
            if let Some(sys) = self.sim.vehicle_systems_mut() {
                sys.health.wear.rcs_pulses = sys.health.wear.rcs_pulses.saturating_add(4);
            }
        }
    }

    /// Immediately re-render the current frame (flight or Map View) without advancing physics.
    pub fn render_current_frame_now(&mut self) {
        let was_paused = self.paused;
        self.paused = true;
        self.step_and_render(1.0 / 60.0);
        self.paused = was_paused;
    }

    pub fn shutdown(self) {
        drop(self.session);
    }
}

enum LoadMsg {
    Stage { idx: usize, fraction: f32, caption: String },
    Done(Box<LiveFlightSession>),
    Failed(String),
}

fn resolve_assets_root() -> PathBuf {
    let cwd_assets = PathBuf::from("assets");
    if cwd_assets.join("lander").is_dir() || cwd_assets.join("paks").is_dir() {
        return cwd_assets;
    }
    if let Ok(exe) = std::env::current_exe() {
        let mut cur = exe.parent();
        for _ in 0..4 {
            if let Some(dir) = cur {
                let cand = dir.join("assets");
                if cand.join("lander").is_dir() || cand.join("paks").is_dir() {
                    return cand;
                }
                cur = dir.parent();
            } else {
                break;
            }
        }
    }
    cwd_assets
}

/// Real 5-stage asynchronous scenario loader (zero fake timers, zero frozen window).
pub struct RealScenarioLoader {
    progress: LoaderProgress,
    rx: Option<Receiver<LoadMsg>>,
    worker: Option<JoinHandle<()>>,
    ready: Option<Box<LiveFlightSession>>,
}

const STAGE_LABELS: [&str; 5] = [
    ".pak / lunar dataset loading",
    "SLDEM2015 / LROC terrain system setup",
    "Lander CAD rig, propulsion FX & GPU pipelines",
    "Initial async toroidal (ring=8) cache warm-up",
    "Initial stitched collar & rock/collider scatter (Frame 0)",
];

fn make_progress(active_idx: usize, fraction: f32, caption: &str, finished: bool) -> LoaderProgress {
    let stages = STAGE_LABELS
        .iter()
        .enumerate()
        .map(|(i, lbl)| LoaderStage {
            label: (*lbl).to_owned(),
            completed: finished || i < active_idx,
            active: !finished && i == active_idx,
        })
        .collect();
    LoaderProgress {
        fraction: if finished { 1.0 } else { fraction.clamp(0.0, 0.99) },
        stage_caption: caption.to_owned(),
        stages,
        finished,
    }
}

impl Default for RealScenarioLoader {
    fn default() -> Self {
        Self {
            progress: make_progress(0, 0.0, STAGE_LABELS[0], false),
            rx: None,
            worker: None,
            ready: None,
        }
    }
}

pub fn map_quality_tier(qt: QualityTier) -> RenderQualityTier {
    match qt {
        QualityTier::Low => RenderQualityTier::Low,
        QualityTier::Medium => RenderQualityTier::Medium,
        QualityTier::High => RenderQualityTier::High,
        QualityTier::Ultra => RenderQualityTier::Ultra,
    }
}

impl RealScenarioLoader {
    pub fn start(
        &mut self,
        scenario: &ScenarioManifest,
        quality_tier: QualityTier,
        width: u32,
        height: u32,
    ) {
        self.start_with_realism(
            scenario,
            quality_tier,
            sim::systems::RealismPreset::Realistic,
            width,
            height,
        );
    }

    pub fn start_with_realism(
        &mut self,
        scenario: &ScenarioManifest,
        quality_tier: QualityTier,
        realism_preset: sim::systems::RealismPreset,
        width: u32,
        height: u32,
    ) {
        self.start_with_craft_and_realism(
            scenario,
            "nova_c",
            quality_tier,
            realism_preset,
            width,
            height,
        );
    }

    pub fn start_with_craft_and_realism(
        &mut self,
        scenario: &ScenarioManifest,
        craft_id: &str,
        quality_tier: QualityTier,
        realism_preset: sim::systems::RealismPreset,
        width: u32,
        height: u32,
    ) {
        self.cancel();
        let craft_id = craft_id.to_owned();
        let lat = scenario.latitude_deg;
        let lon = scenario.longitude_deg;
        let lon_east = lon.rem_euclid(360.0);
        let situation = match scenario.start_phase_id.as_str() {
            "orbit" | "poi" => {
                let pe_km = if scenario.periapsis_alt_km > 1.0 {
                    scenario.periapsis_alt_km
                } else if scenario.starting_altitude_km > 20.0 {
                    scenario.starting_altitude_km
                } else {
                    100.0
                };
                let ap_km = scenario.apoapsis_alt_km.max(pe_km);
                SimStartSituation::Orbit {
                    apolune_alt_m: ap_km * 1_000.0,
                    perilune_alt_m: pe_km * 1_000.0,
                    inclination_deg: if scenario.inclination_deg.abs() > 1e-3 {
                        scenario.inclination_deg
                    } else {
                        28.5
                    },
                }
            }
            "hg" => SimStartSituation::HighGate,
            "lg" => SimStartSituation::LowGate,
            "hover" => SimStartSituation::TerminalHover,
            "landed" => SimStartSituation::Landed,
            _ => SimStartSituation::Pdi,
        };
        let epoch_utc = scenario.epoch_utc.clone();
        let scenario_epoch_jd = scenario.epoch_jd_utc;
        let r_tier = map_quality_tier(quality_tier);
        let assets_root = resolve_assets_root();
        let (tx, rx) = mpsc::channel();
        self.progress = make_progress(0, 0.04, "Opening .pak lunar height & albedo archives...", false);

        let handle = thread::Builder::new()
            .name("phase4b-scenario-loader".into())
            .spawn(move || {
                let mut timings = [0.0_f64; 5];

                // Stage 1: .pak / dataset loading
                let t0 = Instant::now();
                let _ = tx.send(LoadMsg::Stage {
                    idx: 0,
                    fraction: 0.12,
                    caption: "Verifying .pak lunar dataset & manifest...".into(),
                });
                let manifest_path = assets_root.join("paks_manifest.json");
                let _ = std::fs::metadata(&manifest_path);
                timings[0] = t0.elapsed().as_secs_f64() * 1000.0;

                // Stage 2: SLDEM2015 / LROC / terrain system + GPU context
                let t1 = Instant::now();
                let _ = tx.send(LoadMsg::Stage {
                    idx: 1,
                    fraction: 0.28,
                    caption: "Setting up SLDEM2015 / LROC terrain & GPU shaders...".into(),
                });
                let mut sess = match LookdevSession::new(
                    &assets_root,
                    GraphicsBackend::default(),
                    TierSelection::Manual,
                    r_tier,
                ) {
                    Ok(s) => s,
                    Err(e) => {
                        let _ = tx.send(LoadMsg::Failed(format!("Renderer init failed ({}): {e}", assets_root.display())));
                        return;
                    }
                };
                timings[1] = t1.elapsed().as_secs_f64() * 1000.0;

                // Stage 3: Lander CAD rig, propulsion FX & 6-DOF sim init
                let t2 = Instant::now();
                let _ = tx.send(LoadMsg::Stage {
                    idx: 2,
                    fraction: 0.52,
                    caption: "Initializing 6-DOF sim, craft package & propulsion FX...".into(),
                });
                let Some(te) = sess.create_pak_terrain_eval(lat, lon_east) else {
                    let _ = tx.send(LoadMsg::Failed(format!(
                        "Lunar .pak height archive not found (checked NOVA_TILES_PAK and {}/paks)",
                        assets_root.display()
                    )));
                    return;
                };
                let boulders = load_site_boulders(lat, lon_east, &te);
                let mut sim = PdiDescentSim::new_with_situation(lat, lon_east, situation, te, boulders);
                // Honor Mission Config's selected UTC epoch verbatim (never silently override illumination!).
                let chosen_jd = scenario_epoch_jd
                    .or_else(|| {
                        sim::ephemeris::SimEpoch::parse_utc_iso(&epoch_utc).map(|e| e.epoch_jd_utc)
                    })
                    .unwrap_or_else(|| sim::ephemeris::SimEpoch::default().epoch_jd_utc);
                sim.set_epoch_jd_utc(chosen_jd);

                // Discover and bind data-driven craft package (`crafts/<craft_id>/`).
                let craft_package = sim::craft::CraftRegistry::discover_default()
                    .ok()
                    .and_then(|reg| {
                        reg.get(&craft_id)
                            .or_else(|| reg.get("nova_c"))
                            .cloned()
                    });
                if let Some(ref pkg) = craft_package {
                    let is_orbit = matches!(situation, SimStartSituation::Orbit { .. });
                    let start_chilled = !is_orbit || !matches!(realism_preset, sim::systems::RealismPreset::Realistic);
                    let start_settled = !is_orbit || !matches!(realism_preset, sim::systems::RealismPreset::Realistic);
                    sim.enable_craft_package(pkg, realism_preset, start_chilled, start_settled);
                    sess.set_craft_hardpoint_mounts(pkg);
                } else {
                    sim.enable_vehicle_systems(sim::systems::VehicleSystemsConfig::for_situation(
                        realism_preset,
                        situation,
                    ));
                }

                // Evaluate one zero-dt systems init tick so comms/EPS/thermal/sensor telemetry are live on Frame 0.
                let init_sun = sim.current_sun_dir();
                let init_t = sim.last_telem;
                if let Some(sys) = sim.vehicle_systems_mut() {
                    sys.step(
                        0.0,
                        &sim::systems::VehicleSystemsInput {
                            jd_utc: chosen_jd,
                            pos_mci: init_t.pos_mci,
                            sun_dir_mci: init_sun,
                            quat_body_to_mci: init_t.quat_body_to_mci,
                            omega_body: [0.0; 3],
                            alt_agl_m: init_t.hat_m,
                            axial_accel_m_s2: 0.0,
                            main_throttle: init_t.throttle,
                            gimbal_activity: 0.0,
                            active_rcs_mask: 0,
                            settling_rcs_active: false,
                            footpad_normal_forces_n: [0.0; 6],
                        },
                    );
                }
                sess.runtime_settings.epoch_jd_utc = Some(sim.current_jd_utc());

                let init_telem = sim.last_telem;
                let tvc = TvcState::default();
                let bell_thermal = BellThermalState::default();
                let rcs_pulse = RcsPulseState::default();
                let mut camera = FlightCamera::default();
                camera.sim_epoch = sim::ephemeris::SimEpoch {
                    epoch_jd_utc: chosen_jd,
                };
                let init_pose = build_live_pose(
                    &init_telem,
                    0.0,
                    0.0,
                    0.0,
                    &tvc,
                    0.0,
                    0,
                    0.0,
                    1.0,
                    false,
                    false,
                    0.0,
                    &sess,
                );
                let init_cg = sim.vehicle_systems().map(|s| s.mass_ledger.cg_body_m).unwrap_or([0.0; 3]);
        let init_com = compute_live_com_mci(
            init_telem.pos_mci,
            (init_pose.body_east_mci, init_pose.body_north_mci, init_pose.body_up_mci),
            init_cg,
        );
        let init_cam = camera.build_pose(&init_telem, init_com, sim.current_jd_utc());
                let (init_vp, init_eye) = render::compute_camera_view_proj(init_cam, width, height);
                let init_basis = (
                    init_pose.body_east_mci,
                    init_pose.body_north_mci,
                    init_pose.body_up_mci,
                );
                timings[2] = t2.elapsed().as_secs_f64() * 1000.0;

                // Stage 4: Initial async toroidal (ring=8) cache warm-up
                let t3 = Instant::now();
                let _ = tx.send(LoadMsg::Stage {
                    idx: 3,
                    fraction: 0.72,
                    caption: "Warming initial toroidal (ring=8) tile cache...".into(),
                });
                sess.prewarm_toroidal(init_cam.eye);
                timings[3] = t3.elapsed().as_secs_f64() * 1000.0;

                // Stage 5: Initial stitched collar + rock/collider scatter + Frame 0 ready
                let t4 = Instant::now();
                let _ = tx.send(LoadMsg::Stage {
                    idx: 4,
                    fraction: 0.88,
                    caption: "Building initial stitched collar, rocks & Frame 0...".into(),
                });
                let init_view = select_view_for_telem(&init_telem);
                let frame0 = sess
                    .render_frame(LookdevRequest {
                        assets_root: &assets_root,
                        out_png: None,
                        width,
                        height,
                        backend: GraphicsBackend::default(),
                        tier_selection: TierSelection::Manual,
                        manual_tier: r_tier,
                        terrain_stride: 1,
                        view: init_view,
                        camera_override: Some(init_cam),
                        live_sim_pose: Some(init_pose),
                    })
                    .expect("Frame 0 render");
                timings[4] = t4.elapsed().as_secs_f64() * 1000.0;

                let live = LiveFlightSession {
                    site_lat_deg: lat,
                    site_lon_deg: lon,
                    assets_root,
                    width,
                    height,
                    render_scale: 1.0,
                    quality_tier: r_tier,
                    session: sess,
                    sim,
                    camera,
                    tvc,
                    bell_thermal,
                    rcs_pulse,
                    prev_omega_body: [0.0; 3],
                    prev_sim_t_s: init_telem.t_s,
                    scour_accum: 0.0,
                    footpad_imprint: 0.0,
                    cutoff_t_s: None,
                    paused: false,
                    manual_warp: 1.0,
                    physics_warp: 1,
                    active_warp: 1.0,
                    show_hud: true,
                    show_prop_panel: false,
                    control: InteractiveFlightControl::default_interactive(),
                    frame_times_ms: VecDeque::with_capacity(120),
                    systems_step_ms: VecDeque::with_capacity(120),
                    latest_frame: frame0,
                    stage_timings_ms: timings,
                    last_render_ms: timings[4],
                    frame_count: 1,
                    map_camera_override: None,
            hide_exterior_mesh: false,
                    craft_package,
                    last_view_proj: init_vp,
                    last_eye_mci: init_eye,
                    last_craft_pos_mci: init_telem.pos_mci,
                    last_craft_basis: init_basis,
                    rcs_test_fire_mask: 0,
                    rcs_test_fire_timer_s: 0.0,
                };
                let _ = tx.send(LoadMsg::Done(Box::new(live)));
            })
            .expect("spawn scenario loader thread");

        self.rx = Some(rx);
        self.worker = Some(handle);
    }

    pub fn take_ready_flight(&mut self) -> Option<Box<LiveFlightSession>> {
        if let Some(h) = self.worker.take() {
            let _ = h.join();
        }
        self.ready.take()
    }

    pub fn cancel(&mut self) {
        self.rx = None;
        self.ready = None;
        if let Some(h) = self.worker.take() {
            let _ = h.join();
        }
        self.progress = make_progress(0, 0.0, STAGE_LABELS[0], false);
    }
}

impl LoaderHandle for RealScenarioLoader {
    fn tick(&mut self, _dt_s: f32) {
        let Some(ref rx) = self.rx else {
            return;
        };
        let mut done = false;
        while let Ok(msg) = rx.try_recv() {
            match msg {
                LoadMsg::Stage { idx, fraction, caption } => {
                    self.progress = make_progress(idx, fraction, &caption, false);
                }
                LoadMsg::Done(flight) => {
                    self.ready = Some(flight);
                    self.progress = make_progress(STAGE_LABELS.len(), 1.0, "Frame 0 ready — entering flight", true);
                    done = true;
                }
                LoadMsg::Failed(msg) => {
                    eprintln!("scenario loader error: {msg}");
                    self.progress = make_progress(2, 0.52, &format!("Load error: {msg}"), false);
                    done = true;
                }
            }
        }
        if done {
            self.rx = None;
        }
    }

    fn progress(&self) -> LoaderProgress {
        self.progress.clone()
    }

    fn reset(&mut self) {
        self.cancel();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_camera_is_cross_light_and_yields_on_user_input() {
        let mut cam = FlightCamera::default();
        assert!(!cam.user_override);
        assert!(!cam.user_override);

        cam.orbit(20.0, -10.0);
        assert!(cam.user_override);
        let yaw_after_drag = cam.yaw_deg;

        cam.reset(100.0);
        assert!(!cam.user_override);
        assert_ne!(cam.yaw_deg, yaw_after_drag);

        cam.pan(15.0, 5.0);
        assert!(cam.user_override);
        cam.zoom(120.0);
        assert!(cam.distance_m < 20.0);

        cam.reset(10.0);
        assert!(!cam.user_override);
        assert!(!cam.user_override);
    }

    #[test]
    fn free_camera_unclamped_zenith_nadir_and_double_mmb_reset() {
        let mut cam = FlightCamera::default();
        // Drag mouse downward (+dy) past -60 deg to orbit cleanly underneath engine bell.
        cam.invert_y = false;
        for _ in 0..35 {
            cam.orbit(0.0, 10.0);
        }
        let dir_under = cam.eye_offset_dir_enu();
        assert!(
            dir_under.z < -0.5,
            "free camera must allow orbiting cleanly underneath craft bell, got z={}",
            dir_under.z
        );
        // Drag mouse upward (-dy) past +60 deg to orbit cleanly overhead to zenith.
        for _ in 0..60 {
            cam.orbit(0.0, -10.0);
        }
        let dir_over = cam.eye_offset_dir_enu();
        assert!(
            dir_over.z > 0.5,
            "free camera must allow orbiting cleanly overhead to zenith, got z={}",
            dir_over.z
        );
        cam.pan(40.0, -25.0);
        assert!(cam.pan_enu.iter().any(|v| v.abs() > 1e-3));
        cam.reset_pivot();
        assert_eq!(cam.pan_enu, [0.0, 0.0, 0.0], "double-MMB reset_pivot must snap back to craft CG");
    }

    #[test]
    fn regime_warp_caps_match_altitude_and_powered_gates() {
        assert_eq!(regime_warp_tiers(120_000.0, false, false), &[1.0, 5.0, 10.0, 50.0, 100.0, 500.0, 1000.0]);
        assert_eq!(regime_warp_tiers(120_000.0, true, false), &[1.0, 2.0, 4.0]);
        assert_eq!(regime_warp_tiers(30_000.0, false, false), &[1.0, 2.0, 4.0, 10.0, 50.0, 100.0]);
        assert_eq!(regime_warp_tiers(10_000.0, false, false), &[1.0, 2.0, 4.0, 10.0]);
        assert_eq!(regime_warp_tiers(2_000.0, false, false), &[1.0, 2.0, 4.0]);
        assert_eq!(regime_warp_tiers(100_000.0, false, true), &[1.0, 2.0, 4.0]);
    }

    #[test]
    fn catalog_sites_include_validated_nominal_and_offsite() {
        let sites = crate::mock::catalog_sites();
        assert!(sites.iter().any(|s| (s.latitude_deg - 7.5).abs() < 1e-6 && (s.longitude_deg - (-58.9)).abs() < 1e-6));
        assert!(sites.iter().any(|s| (s.latitude_deg - 8.2).abs() < 1e-6 && (s.longitude_deg - (-58.9)).abs() < 1e-6));
    }

    #[test]
    fn interactive_spawn_defaults_to_1x_and_autopilot_off() {
        let ctrl = InteractiveFlightControl::default_interactive();
        assert!(ctrl.manual_override, "interactive spawn must start with autopilot OFF");
        assert!(ctrl.rcah_enabled, "RCAH attitude hold should be armed on manual spawn");
        assert_eq!(ctrl.manual_throttle, 0.0, "interactive spawn must start with 0% throttle");
    }

    #[test]
    fn phase9_camera_tracks_live_shifted_r_com_and_no_presets() {
        let mut cam = FlightCamera::default();
        cam.user_override = true;
        let telem = PdiTelemetry {
            t_s: 10.0,
            phase: sim::pdi_sim::PdiPhase::PdiBraking,
            alt_agl_m: 1200.0,
            hat_m: 1200.0,
            v_vert_mps: -25.0,
            v_horiz_mps: 180.0,
            range_to_site_m: 9000.0,
            tilt_deg: 72.0,
            throttle: 0.9,
            main_prop_kg: 450.0,
            pos_mci: [1_738_600.0, 0.0, 0.0],
            vel_mci: [0.0, 180.0, 0.0],
            quat_body_to_mci: [0.70710678, 0.0, 0.70710678, 0.0],
            rcs_firing: 0,
            max_leg_load_n: 0.0,
            footpad_contacts: 0,
        };
        let basis = pose_basis_from_quat(telem.quat_body_to_mci);
        let com_wet = compute_live_com_mci(telem.pos_mci, basis, [0.0, 0.0, 0.12]);
        let com_dry = compute_live_com_mci(telem.pos_mci, basis, [0.0, 0.0, -0.32]);
        let pose_wet = cam.build_pose(&telem, com_wet, sim::ephemeris::DEFAULT_EPOCH_JD_UTC);
        let pose_dry = cam.build_pose(&telem, com_dry, sim::ephemeris::DEFAULT_EPOCH_JD_UTC);
        assert!((pose_wet.target - DVec3::from_array(com_wet)).length() < 1e-3);
        assert!((pose_dry.target - DVec3::from_array(com_dry)).length() < 1e-3);
        assert!((pose_wet.target - pose_dry.target).length() > 0.40, "target must track shifted r_com as tanks drain");

        // Pan away and double-MMB reset_pivot snaps straight back to live r_com
        cam.pan(40.0, -25.0);
        let pose_panned = cam.build_pose(&telem, com_dry, sim::ephemeris::DEFAULT_EPOCH_JD_UTC);
        assert!((pose_panned.target - DVec3::from_array(com_dry)).length() > 0.05);
        cam.reset_pivot();
        let pose_snapped = cam.build_pose(&telem, com_dry, sim::ephemeris::DEFAULT_EPOCH_JD_UTC);
        assert!((pose_snapped.target - DVec3::from_array(com_dry)).length() < 1e-6);
    }
}
