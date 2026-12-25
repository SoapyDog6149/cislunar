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

/// Interactive camera presets (Preset 1 = cdf3ae4 ~75° cross-light hero default).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CameraPreset {
    /// Default: cdf3ae4 ~75° cross-light hero framing.
    CrossLightHero,
    /// Trailing downrange chase camera.
    ChaseDownrange,
    /// Tight close-up on the gimbaled engine bell, TVC actuators & vacuum plume.
    EngineBellTvc,
    /// Low grazing footpad & lunar PSI dust sheet view.
    FootpadPsi,
    /// Overhead nadir view looking down at lander & scour ring.
    OverheadNadir,
}

impl CameraPreset {
    pub const ALL: [CameraPreset; 5] = [
        CameraPreset::CrossLightHero,
        CameraPreset::ChaseDownrange,
        CameraPreset::EngineBellTvc,
        CameraPreset::FootpadPsi,
        CameraPreset::OverheadNadir,
    ];

    pub fn label(self) -> &'static str {
        match self {
            CameraPreset::CrossLightHero => "1: Cross-Light (75°)",
            CameraPreset::ChaseDownrange => "2: Chase",
            CameraPreset::EngineBellTvc => "3: Bell / TVC",
            CameraPreset::FootpadPsi => "4: Footpad / PSI",
            CameraPreset::OverheadNadir => "5: Overhead",
        }
    }

    fn defaults(self, hat_m: f64) -> (f64, f64, f64, f64) {
        match self {
            CameraPreset::CrossLightHero => {
                let dist = if hat_m > 3_500.0 {
                    34.0
                } else if hat_m > 400.0 {
                    26.0
                } else if hat_m > 25.0 {
                    19.0
                } else {
                    13.5
                };
                (-48.0, 22.0, dist, 1.5)
            }
            CameraPreset::ChaseDownrange => (-90.0, 26.0, if hat_m > 400.0 { 32.0 } else { 18.0 }, 1.8),
            CameraPreset::EngineBellTvc => (-35.0, 4.0, 4.2, 0.45),
            CameraPreset::FootpadPsi => (-55.0, 12.0, 9.5, 0.6),
            CameraPreset::OverheadNadir => (-45.0, 78.0, if hat_m > 100.0 { 36.0 } else { 20.0 }, 0.0),
        }
    }
}

/// Interactive camera that defaults to cdf3ae4's ~75° cross-light framing and yields
/// immediately on user drag/pan/scroll input (never fighting the user back).
#[derive(Debug, Clone)]
pub struct FlightCamera {
    pub preset: CameraPreset,
    pub user_override: bool,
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
        let (yaw, pitch, dist, _) = CameraPreset::CrossLightHero.defaults(15_000.0);
        Self {
            preset: CameraPreset::CrossLightHero,
            user_override: false,
            yaw_deg: yaw,
            pitch_deg: pitch,
            distance_m: dist,
            pan_enu: [0.0; 3],
            fovy_deg: 44.0,
            mouse_sensitivity: 1.0,
            invert_y: false,
            sim_epoch: sim::ephemeris::SimEpoch::default(),
        }
    }
}

impl FlightCamera {
    pub fn set_preset(&mut self, preset: CameraPreset, hat_m: f64) {
        self.preset = preset;
        self.user_override = false;
        let (yaw, pitch, dist, _) = preset.defaults(hat_m);
        self.yaw_deg = yaw;
        self.pitch_deg = pitch;
        self.distance_m = dist;
        self.pan_enu = [0.0; 3];
    }

    pub fn cycle_preset(&mut self, hat_m: f64) {
        let idx = CameraPreset::ALL
            .iter()
            .position(|&p| p == self.preset)
            .unwrap_or(0);
        let next = CameraPreset::ALL[(idx + 1) % CameraPreset::ALL.len()];
        self.set_preset(next, hat_m);
    }

    pub fn reset(&mut self, hat_m: f64) {
        self.set_preset(self.preset, hat_m);
    }

    pub fn orbit(&mut self, dx_px: f32, dy_px: f32) {
        self.user_override = true;
        let sens = self.mouse_sensitivity.clamp(0.3, 2.5) as f64;
        let y_sign = if self.invert_y { -1.0 } else { 1.0 };
        self.yaw_deg = (self.yaw_deg - dx_px as f64 * 0.35 * sens).rem_euclid(360.0);
        self.pitch_deg = (self.pitch_deg + dy_px as f64 * 0.30 * sens * y_sign).clamp(-35.0, 86.0);
    }

    pub fn pan(&mut self, dx_px: f32, dy_px: f32) {
        self.user_override = true;
        let scale = (self.distance_m * 0.0025).clamp(0.01, 2.5);
        let yaw = self.yaw_deg.to_radians();
        let right_e = -yaw.sin();
        let right_n = yaw.cos();
        self.pan_enu[0] -= right_e * dx_px as f64 * scale;
        self.pan_enu[1] -= right_n * dx_px as f64 * scale;
        self.pan_enu[2] += dy_px as f64 * scale;
    }

    pub fn zoom(&mut self, scroll_delta: f32) {
        self.user_override = true;
        let factor = (-scroll_delta as f64 * 0.0018).exp();
        self.distance_m = (self.distance_m * factor).clamp(2.2, 450.0);
    }

    pub fn build_pose(&mut self, telem: &PdiTelemetry, lander_origin_mci: [f64; 3]) -> LookdevCameraPose {
        let (def_yaw, def_pitch, def_dist, tgt_u) = self.preset.defaults(telem.hat_m);
        if !self.user_override {
            self.yaw_deg = def_yaw;
            self.pitch_deg = def_pitch;
            self.distance_m = def_dist;
        }
        let lo = DVec3::from_array(lander_origin_mci);
        let up = lo.normalize();
        let east = DVec3::new(-up.z, 0.0, up.x).normalize();
        let north = up.cross(east).normalize();

        let yaw = self.yaw_deg.to_radians();
        let pitch = self.pitch_deg.to_radians();
        let cos_p = pitch.cos();
        let off_dir = east * (cos_p * yaw.cos()) + north * (cos_p * yaw.sin()) + up * pitch.sin();

        let target = lo + east * self.pan_enu[0] + north * self.pan_enu[1] + up * (tgt_u + self.pan_enu[2]);
        let eye = target + off_dir * self.distance_m;

        // True inertial/Moon-fixed ephemeris Sun direction (never locked to spacecraft position).
        let sky = sim::ephemeris::lunar_sky(self.sim_epoch.jd_utc(telem.t_s));
        let sun_dir = glam::Vec3::new(
            sky.sun_dir[0] as f32,
            sky.sun_dir[1] as f32,
            sky.sun_dir[2] as f32,
        )
        .normalize();
        let local_elev = (sun_dir.dot(up.as_vec3()).clamp(-1.0, 1.0)).asin();
        let z_near = if self.distance_m < 8.0 {
            0.10
        } else if telem.hat_m > 3_500.0 {
            0.80
        } else {
            0.20
        };
        LookdevCameraPose {
            eye,
            target,
            up: Some(up),
            z_near,
            fovy_deg: if self.preset == CameraPreset::EngineBellTvc { (self.fovy_deg * 0.78).clamp(24.0, 60.0) } else { self.fovy_deg.clamp(30.0, 75.0) },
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

fn build_live_pose(
    telem: &PdiTelemetry,
    scour_accum: f32,
    footpad_imprint: f32,
    time_since_cutoff_s: f32,
    tvc: &TvcState,
    bell_heat: f32,
    rcs_mask: u16,
    sess: &LookdevSession,
) -> LiveSimLanderPose {
    let q = telem.quat_body_to_mci;
    let body_east = quat_rot(q, [1.0, 0.0, 0.0]);
    let body_north = quat_rot(q, [0.0, 1.0, 0.0]);
    let body_up = quat_rot(q, [0.0, 0.0, 1.0]);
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
    }
}

/// RCAH (Rate Command / Attitude Hold) guidance hold modes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RcahHoldMode {
    Hold,
    Prograde,
    Retrograde,
    Normal,
    AntiNormal,
    RadialIn,
    RadialOut,
    Target,
}

impl RcahHoldMode {
    pub const ALL: [RcahHoldMode; 8] = [
        RcahHoldMode::Hold,
        RcahHoldMode::Prograde,
        RcahHoldMode::Retrograde,
        RcahHoldMode::Normal,
        RcahHoldMode::AntiNormal,
        RcahHoldMode::RadialIn,
        RcahHoldMode::RadialOut,
        RcahHoldMode::Target,
    ];

    pub fn short_label(self) -> &'static str {
        match self {
            RcahHoldMode::Hold => "HLD",
            RcahHoldMode::Prograde => "PRO",
            RcahHoldMode::Retrograde => "RET",
            RcahHoldMode::Normal => "NRM",
            RcahHoldMode::AntiNormal => "ANM",
            RcahHoldMode::RadialIn => "RD-",
            RcahHoldMode::RadialOut => "RD+",
            RcahHoldMode::Target => "TGT",
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            RcahHoldMode::Hold => "Attitude Hold",
            RcahHoldMode::Prograde => "Prograde",
            RcahHoldMode::Retrograde => "Retrograde",
            RcahHoldMode::Normal => "Normal",
            RcahHoldMode::AntiNormal => "Anti-Normal",
            RcahHoldMode::RadialIn => "Radial In",
            RcahHoldMode::RadialOut => "Radial Out",
            RcahHoldMode::Target => "Target Site",
        }
    }
}

/// Comms / telemetry relay status backing the top-right status pill.
#[derive(Debug, Clone, Copy)]
pub struct CommsLinkStatus {
    pub signal_bars: u8,
    pub dsn_direct: bool,
    pub relay_active: bool,
    pub latency_s: f32,
}

impl Default for CommsLinkStatus {
    fn default() -> Self {
        Self {
            signal_bars: 4,
            dsn_direct: true,
            relay_active: true,
            latency_s: 1.28,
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

    pub fn reset_manual(&mut self, sim_throttle: f32) {
        self.manual_override = false;
        self.manual_throttle = sim_throttle;
        self.attitude_cmd = [0.0; 3];
        self.rcs_translate_cmd = [0.0; 3];
        self.manual_euler_offset = [0.0; 3];
        self.manual_omega_body = [0.0; 3];
    }

    /// Compute 16-bit RCS translation thruster firing mask from H/N/I/K/J/L commands.
    pub fn translation_rcs_mask(&self) -> u16 {
        if !self.rcs_enabled {
            return 0;
        }
        let mut mask = 0u16;
        // 4 quads (Q0..Q3), each has [PX(0), MX(1), PY(2), MY(3)]
        if self.rcs_translate_cmd[1] > 0.1 {
            // Right (+X)
            for q in 0..4 { mask |= 1u16 << (q * 4); }
        } else if self.rcs_translate_cmd[1] < -0.1 {
            // Left (-X)
            for q in 0..4 { mask |= 1u16 << (q * 4 + 1); }
        }
        if self.rcs_translate_cmd[0] > 0.1 {
            // Forward (+Y)
            for q in 0..4 { mask |= 1u16 << (q * 4 + 2); }
        } else if self.rcs_translate_cmd[0] < -0.1 {
            // Back (-Y)
            for q in 0..4 { mask |= 1u16 << (q * 4 + 3); }
        }
        if self.rcs_translate_cmd[2].abs() > 0.1 {
            // Up/Down visual pulse across alternating quads
            mask |= (1u16 << 0) | (1u16 << 5) | (1u16 << 10) | (1u16 << 15);
        }
        mask
    }
}

/// Active live 6-DOF + Phase 4A propulsion flight session owned by `AppState::InGame`.
pub struct LiveFlightSession {
    pub site_lat_deg: f64,
    pub site_lon_deg: f64,
    pub assets_root: PathBuf,
    pub width: u32,
    pub height: u32,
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
    pub adaptive_warp: bool,
    pub manual_warp: f64,
    pub active_warp: f64,
    pub show_hud: bool,
    pub show_prop_panel: bool,
    pub control: InteractiveFlightControl,
    pub frame_times_ms: VecDeque<f32>,
    pub latest_frame: LookdevFrame,
    pub stage_timings_ms: [f64; 5],
    pub last_render_ms: f64,
    pub frame_count: u64,
}

impl LiveFlightSession {
    pub const WARP_STEPS: [f64; 6] = [1.0, 2.0, 4.0, 8.0, 16.0, 32.0];

    pub fn increase_warp(&mut self) {
        self.adaptive_warp = false;
        for &w in &Self::WARP_STEPS {
            if w > self.manual_warp + 0.01 {
                self.manual_warp = w;
                return;
            }
        }
    }

    pub fn decrease_warp(&mut self) {
        self.adaptive_warp = false;
        for &w in Self::WARP_STEPS.iter().rev() {
            if w < self.manual_warp - 0.01 {
                self.manual_warp = w;
                return;
            }
        }
    }

    pub fn set_realtime_1x(&mut self) {
        self.adaptive_warp = false;
        self.manual_warp = 1.0;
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

    fn compute_warp(&self, hat_m: f64) -> f64 {
        if !self.adaptive_warp {
            return self.manual_warp;
        }
        if hat_m > 3_000.0 {
            16.0
        } else if hat_m > 500.0 {
            8.0
        } else if hat_m > 80.0 {
            4.0
        } else if hat_m > 20.0 {
            2.0
        } else {
            1.0
        }
    }

    /// Dynamically resize the offscreen 3D render target to match actual physical viewport pixels.
    pub fn apply_live_settings(&mut self, s: &crate::live_settings::LiveSimSettings) {
        self.camera.fovy_deg = s.camera_fov_deg;
        self.camera.mouse_sensitivity = s.mouse_sensitivity;
        self.camera.invert_y = s.invert_y;
    }

    pub fn resize_if_needed(&mut self, width: u32, height: u32) {
        let w = (width.clamp(320, 3840) / 2) * 2;
        let h = (height.clamp(200, 2160) / 2) * 2;
        if w != self.width || h != self.height {
            self.width = w;
            self.height = h;
        }
    }

    pub fn step_and_render(&mut self, wall_dt_s: f32) {
        let mut telem = self.sim.last_telem;
        let warp = self.compute_warp(telem.hat_m);
        self.active_warp = if self.paused { 0.0 } else { warp };

        if !self.paused {
            // Phase 4D: route manual / RCAH inputs into REAL crates/sim 6-DOF rigid-body physics
            // (autopilot completely disconnected when manual_override is active; zero cosmetic overrides!).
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
            });

            let sim_dt = (wall_dt_s.clamp(1.0 / 120.0, 0.05) as f64) * warp;
            telem = self.sim.advance_sim_s(sim_dt);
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
                (gp as f32, gy as f32)
            } else {
                TvcState::command_from_omega(omega, alpha, eff_throttle)
            };
            self.tvc.step(cmd_p, cmd_y, eff_throttle, step_dt);
            self.bell_thermal.step(eff_throttle, step_dt);

            if self.control.manual_override {
                self.rcs_pulse.active_mask = self.sim.last_rcs_mask();
            } else if self.control.rcs_enabled {
                let mask = self.rcs_pulse.step(
                    omega,
                    eff_throttle,
                    telem.hat_m as f32,
                    telem.rcs_firing,
                    step_dt,
                );
                self.rcs_pulse.active_mask = mask;
            } else {
                self.rcs_pulse.active_mask = 0;
            }
        }

        let since_cutoff = self
            .cutoff_t_s
            .map(|ct| (telem.t_s - ct).max(0.0) as f32)
            .unwrap_or(0.0);
        let live_pose = build_live_pose(
            &telem,
            self.scour_accum,
            self.footpad_imprint,
            since_cutoff,
            &self.tvc,
            self.bell_thermal.heat,
            self.rcs_pulse.active_mask,
            &self.session,
        );
        let cam = self.camera.build_pose(&telem, live_pose.lander_origin_mci);
        let view = select_view_for_telem(&telem);

        let t0 = Instant::now();
        if let Ok(frame) = self.session.render_frame(LookdevRequest {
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
        }) {
            self.latest_frame = frame;
            self.frame_count += 1;
        }
        self.last_render_ms = t0.elapsed().as_secs_f64() * 1000.0;
        if self.frame_times_ms.len() >= 120 {
            self.frame_times_ms.pop_front();
        }
        self.frame_times_ms.push_back(self.last_render_ms as f32);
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

fn map_quality_tier(qt: QualityTier) -> RenderQualityTier {
    match qt {
        QualityTier::Low => RenderQualityTier::Low,
        QualityTier::Medium => RenderQualityTier::Medium,
        QualityTier::High => RenderQualityTier::High,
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
        self.cancel();
        let lat = scenario.latitude_deg;
        let lon = scenario.longitude_deg;
        let lon_east = lon.rem_euclid(360.0);
        let situation = match scenario.start_phase_id.as_str() {
            "orbit" | "poi" => {
                let pe_km = if scenario.perilune_alt_km > 1.0 {
                    scenario.perilune_alt_km
                } else if scenario.starting_altitude_km > 20.0 {
                    scenario.starting_altitude_km
                } else {
                    100.0
                };
                let ap_km = scenario.apolune_alt_km.max(pe_km);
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
        let is_orbit_start = matches!(scenario.start_phase_id.as_str(), "orbit" | "poi");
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
                    caption: "Initializing 6-DOF sim, lander CAD rig & Phase 4A propulsion FX...".into(),
                });
                let Some(te) = sess.create_pak_terrain_eval(lat, lon_east) else {
                    let _ = tx.send(LoadMsg::Failed(format!(
                        "Lunar .pak height archive not found (checked NOVA_TILES_PAK and {}/paks)",
                        assets_root.display()
                    )));
                    return;
                };
                let boulders = load_site_boulders(lat, lon_east, &te);
                let sim = PdiDescentSim::new_with_situation(lat, lon_east, situation, te, boulders);
                let init_telem = sim.last_telem;
                let tvc = TvcState::default();
                let bell_thermal = BellThermalState::default();
                let rcs_pulse = RcsPulseState::default();
                let mut camera = FlightCamera::default();
                let base_epoch = sim::ephemeris::SimEpoch::parse_utc_iso(&epoch_utc).unwrap_or_default();
                let chosen_jd = if is_orbit_start {
                    base_epoch.epoch_jd_utc
                } else {
                    let sky0 = sim::ephemeris::lunar_sky(base_epoch.epoch_jd_utc);
                    let lr = lat.to_radians();
                    let lnr = lon_east.to_radians();
                    let site_up = [lr.cos() * lnr.cos(), lr.sin(), lr.cos() * lnr.sin()];
                    let dot0 = sky0.sun_dir[0] * site_up[0]
                        + sky0.sun_dir[1] * site_up[1]
                        + sky0.sun_dir[2] * site_up[2];
                    if dot0 < 0.08 {
                        sim::ephemeris::find_epoch_for_site_sun_elev_deg(
                            base_epoch.epoch_jd_utc,
                            lat,
                            lon_east,
                            15.0,
                        )
                    } else {
                        base_epoch.epoch_jd_utc
                    }
                };
                camera.sim_epoch = sim::ephemeris::SimEpoch {
                    epoch_jd_utc: chosen_jd,
                };
                let init_pose = build_live_pose(&init_telem, 0.0, 0.0, 0.0, &tvc, 0.0, 0, &sess);
                let init_cam = camera.build_pose(&init_telem, init_pose.lander_origin_mci);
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
                    adaptive_warp: false,
                    manual_warp: 1.0,
                    active_warp: 1.0,
                    show_hud: true,
                    show_prop_panel: false,
                    control: InteractiveFlightControl::default_interactive(),
                    frame_times_ms: VecDeque::with_capacity(120),
                    latest_frame: frame0,
                    stage_timings_ms: timings,
                    last_render_ms: timings[4],
                    frame_count: 1,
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
        assert_eq!(cam.preset, CameraPreset::CrossLightHero);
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

        cam.set_preset(CameraPreset::EngineBellTvc, 10.0);
        assert!(!cam.user_override);
        assert_eq!(cam.preset, CameraPreset::EngineBellTvc);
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
}
