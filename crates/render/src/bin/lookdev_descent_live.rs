//! Step 10 live closed-loop 6-DOF PDI -> Touchdown -> Post-Landing Rest runner.
//!
//! Runs the real 200 Hz / 400 Hz 6-DOF rigid-body simulation (`sim::pdi_sim::PdiDescentSim`)
//! against the live global L8 .pak `TerrainEval` and deterministic global boulder colliders,
//! driving the persistent `LookdevSession` renderer, `plume.rs`, `pri_dust.rs`, dynamic
//! scour/footpad imprints, and HUD directly from live physics telemetry.
//!
//! Modes:
//!   - Default (windowed): real-time / adaptive-warp live window + simultaneous H.264 MP4 capture.
//!   - `--headless-sim`: full headless PDI -> Touchdown -> Rest physics + GPU collar 6-pad clearance
//!     verification report (no video encoding).
//!   - `--headless`: offscreen live 6-DOF render + finalized H.264 MP4 + key altitude PNGs.
//!   - `--realtime`: strict 1x wall-clock pacing (for RTX 3060 30-60 fps benchmarking).
//!   - `--time-warp N`: constant Nx simulation speed.
//!   - `--adaptive-warp` (default): 30x high-altitude braking -> 8x approach -> 2x low approach ->
//!     1x real-time below 40 m through touchdown and 6-leg settling.
//!   - `--site LAT,LON`: land anywhere on the Moon with zero pad-specific tuning.

use std::collections::HashMap;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::Arc;
use std::time::{Duration, Instant};

use render::{
    recommended_bake_frames, render_legacy_hud_box, render_pdi_hud_box, sample_descent_at,
    BellThermalState, CompletedReadback, DescentSite, GraphicsBackend, LiveSimLanderPose,
    LookdevCameraPose, RcsPulseState, TvcState,
    LookdevRequest, LookdevSession, LookdevView, QualityTier, TierSelection,
};
use sim::constants::MOON_RADIUS_M;
use sim::pdi_sim::{PdiDescentSim, PdiPhase, PdiTelemetry};
use sim::terrain_eval::TerrainEval;
use winit::application::ApplicationHandler;
use winit::event::WindowEvent;
use winit::event_loop::{ActiveEventLoop, ControlFlow, EventLoop};
use winit::window::{Window, WindowId};

#[derive(Clone, Copy, Debug, PartialEq)]
enum WarpMode {
    Realtime,
    Fixed(f64),
    Adaptive,
}

impl WarpMode {
    fn rate_for(self, telem: &PdiTelemetry) -> f64 {
        match self {
            WarpMode::Realtime => 1.0,
            WarpMode::Fixed(w) => w.max(0.1),
            WarpMode::Adaptive => {
                if telem.phase == PdiPhase::LandedRest
                    || telem.phase == PdiPhase::TouchdownSettle
                    || telem.hat_m < 45.0
                {
                    1.0
                } else if telem.hat_m < 300.0 {
                    2.0
                } else if telem.hat_m < 3_000.0 {
                    8.0
                } else {
                    30.0
                }
            }
        }
    }
}

struct CliConfig {
    assets: PathBuf,
    out_dir: PathBuf,
    site: (f64, f64),
    width: u32,
    height: u32,
    explicit_size: bool,
    capture_fps: f64,
    warp: WarpMode,
    headless_sim: bool,
    headless: bool,
    legacy_path: bool,
    legacy_duration_s: f64,
    max_frames: Option<usize>,
    /// Save keyframe PNGs only (PDI, 8.5k, 4.0k, 2.5k, 1.33k, 556m, 167m, PRI_2M, CUTOFF).
    save_keyframes: bool,
    /// Explicit legacy flag to dump every rendered frame as a PNG (never enabled by --save-pngs).
    save_all_pngs: bool,
    save_closeup: bool,
}

fn parse_site_str(raw: &str) -> Option<(f64, f64)> {
    let mut parts = raw.split(',');
    let lat: f64 = parts.next()?.trim().parse().ok()?;
    let lon: f64 = parts.next()?.trim().parse().ok()?;
    if lat.is_finite() && lon.is_finite() && (-90.0..=90.0).contains(&lat) {
        Some((lat, lon))
    } else {
        None
    }
}

fn parse_site_env() -> Option<(f64, f64)> {
    let raw = std::env::var("NOVA_DESCENT_SITE").ok()?;
    parse_site_str(&raw)
}

fn parse_cli() -> CliConfig {
    let raw_args: Vec<String> = std::env::args().skip(1).collect();
    let mut cfg = CliConfig {
        assets: PathBuf::from("assets"),
        out_dir: PathBuf::from("step10_live"),
        site: parse_site_env().unwrap_or((7.5, -58.9)),
        width: 1920,
        height: 1080,
        explicit_size: false,
        capture_fps: 30.0,
        warp: WarpMode::Adaptive,
        headless_sim: false,
        headless: std::env::var("NOVA_DESCENT_HEADLESS").as_deref() == Ok("1"),
        legacy_path: false,
        legacy_duration_s: 36.0,
        max_frames: None,
        save_keyframes: false,
        save_all_pngs: false,
        save_closeup: std::env::var("NOVA_DESCENT_CLOSEUP").as_deref() == Ok("1"),
    };

    let mut pos: Vec<String> = Vec::new();
    let mut i = 0;
    while i < raw_args.len() {
        match raw_args[i].as_str() {
            "--assets" if i + 1 < raw_args.len() => {
                cfg.assets = PathBuf::from(&raw_args[i + 1]);
                i += 2;
            }
            "--out" if i + 1 < raw_args.len() => {
                cfg.out_dir = PathBuf::from(&raw_args[i + 1]);
                i += 2;
            }
            "--site" if i + 1 < raw_args.len() => {
                if let Some(s) = parse_site_str(&raw_args[i + 1]) {
                    cfg.site = s;
                } else {
                    eprintln!("invalid --site '{}', expected LAT,LON", raw_args[i + 1]);
                    std::process::exit(2);
                }
                i += 2;
            }
            "--width" if i + 1 < raw_args.len() => {
                cfg.width = raw_args[i + 1].parse().unwrap_or(1920);
                cfg.explicit_size = true;
                i += 2;
            }
            "--height" if i + 1 < raw_args.len() => {
                cfg.height = raw_args[i + 1].parse().unwrap_or(1080);
                cfg.explicit_size = true;
                i += 2;
            }
            "--fps" if i + 1 < raw_args.len() => {
                cfg.capture_fps = raw_args[i + 1].parse().unwrap_or(30.0);
                i += 2;
            }
            "--realtime" => {
                cfg.warp = WarpMode::Realtime;
                i += 1;
            }
            "--adaptive-warp" => {
                cfg.warp = WarpMode::Adaptive;
                i += 1;
            }
            "--time-warp" if i + 1 < raw_args.len() => {
                let w: f64 = raw_args[i + 1].parse().unwrap_or(10.0);
                cfg.warp = WarpMode::Fixed(w);
                i += 2;
            }
            "--headless-sim" => {
                cfg.headless_sim = true;
                i += 1;
            }
            "--headless" => {
                cfg.headless = true;
                i += 1;
            }
            "--legacy-path" => {
                cfg.legacy_path = true;
                i += 1;
            }
            "--max-frames" if i + 1 < raw_args.len() => {
                cfg.max_frames = raw_args[i + 1].parse().ok();
                i += 2;
            }
            "--save-pngs" | "--save-keyframes" => {
                cfg.save_keyframes = true;
                i += 1;
            }
            "--save-all-pngs" => {
                cfg.save_all_pngs = true;
                i += 1;
            }
            "--closeup" => {
                cfg.save_closeup = true;
                i += 1;
            }
            "--help" | "-h" => {
                eprintln!(
                    "Usage: lookdev_descent_live [--assets DIR] [--out DIR] [--site LAT,LON]                      [--width W] [--height H] [--fps F] [--realtime | --adaptive-warp | --time-warp N]                      [--headless | --headless-sim] [--max-frames N] [--save-pngs | --save-keyframes | --save-all-pngs] [--closeup] [--legacy-path]"
                );
                std::process::exit(0);
            }
            other => {
                pos.push(other.to_string());
                i += 1;
            }
        }
    }

    // Backward-compatible positional args: [assets] [out_dir] [duration_s] [w] [h] [fps] [frames]
    if let Some(a) = pos.first() {
        cfg.assets = PathBuf::from(a);
    }
    if let Some(o) = pos.get(1) {
        cfg.out_dir = PathBuf::from(o);
    }
    if let Some(d) = pos.get(2).and_then(|s| s.parse().ok()) {
        cfg.legacy_duration_s = d;
    }
    if let Some(w) = pos.get(3).and_then(|s| s.parse().ok()) {
        cfg.width = w;
        cfg.explicit_size = true;
    }
    if let Some(h) = pos.get(4).and_then(|s| s.parse().ok()) {
        cfg.height = h;
        cfg.explicit_size = true;
    }
    if let Some(f) = pos.get(5).and_then(|s| s.parse().ok()) {
        cfg.capture_fps = f;
    }
    if let Some(n) = pos.get(6).and_then(|s| s.parse().ok()) {
        cfg.max_frames = Some(n);
    }
    cfg
}

struct Mp4Recorder {
    child: Child,
    path: PathBuf,
    width: u32,
    height: u32,
    frames_written: usize,
    stderr_log: PathBuf,
    finished: bool,
}

impl Drop for Mp4Recorder {
    fn drop(&mut self) {
        if !self.finished {
            // Ensure ffmpeg never hangs or leaks on early exit / panic / error.
            drop(self.child.stdin.take());
            let _ = self.child.kill();
            let _ = self.child.wait();
        }
    }
}

impl Mp4Recorder {
    fn start(out_dir: &Path, width: u32, height: u32, fps: f64) -> Result<Self, String> {
        if !width.is_multiple_of(2) || !height.is_multiple_of(2) {
            return Err(format!(
                "MP4 capture needs even width/height for yuv420p, got {width}x{height}"
            ));
        }
        let path = out_dir.join("descent_live.mp4");
        let ffmpeg = find_ffmpeg()?;
        let stderr_path = out_dir.join("ffmpeg_stderr.log");
        let stderr_log = std::fs::File::create(&stderr_path)
            .map_err(|e| format!("create ffmpeg_stderr.log: {e}"))?;
        let size = format!("{width}x{height}");
        let fps_s = format!("{fps:.3}");
        let mut child = Command::new(&ffmpeg)
            .args([
                "-y",
                "-f",
                "rawvideo",
                "-pix_fmt",
                "rgba",
                "-s:v",
                &size,
                "-r",
                &fps_s,
                "-i",
                "pipe:0",
                "-an",
                "-c:v",
                "libx264",
                "-pix_fmt",
                "yuv420p",
                "-preset",
                "veryfast",
                "-crf",
                "18",
                "-movflags",
                "+faststart",
                path.to_str()
                    .ok_or_else(|| "mp4 path is not UTF-8".to_string())?,
            ])
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .stderr(Stdio::from(stderr_log))
            .spawn()
            .map_err(|e| {
                format!(
                    "spawn ffmpeg ({}): {e}. Install ffmpeg and ensure it is on PATH.",
                    ffmpeg.display()
                )
            })?;
        let _ = child
            .stdin
            .as_mut()
            .ok_or_else(|| "ffmpeg stdin missing".to_string())?;
        eprintln!(
            "mp4 recorder: {} via {} ({}x{} @ {:.3} fps)",
            path.display(),
            ffmpeg.display(),
            width,
            height,
            fps
        );
        Ok(Self {
            child,
            path,
            width,
            height,
            frames_written: 0,
            stderr_log: stderr_path,
            finished: false,
        })
    }

    fn write_rgba(&mut self, rgba: &[u8]) -> Result<(), String> {
        let expect = (self.width as usize) * (self.height as usize) * 4;
        if rgba.len() != expect {
            return Err(format!(
                "rgba len {} != expected {expect} for {}x{}",
                rgba.len(),
                self.width,
                self.height
            ));
        }
        let stdin = self
            .child
            .stdin
            .as_mut()
            .ok_or_else(|| "ffmpeg stdin closed".to_string())?;
        if let Err(e) = stdin.write_all(rgba) {
            let tail = read_stderr_tail(&self.stderr_log);
            return Err(format!(
                "ffmpeg write frame {}: {e}; stderr tail:
{tail}",
                self.frames_written
            ));
        }
        self.frames_written += 1;
        Ok(())
    }

    fn finish(mut self) -> Result<(PathBuf, u64, usize), String> {
        self.finished = true;
        drop(self.child.stdin.take());
        let status = self
            .child
            .wait()
            .map_err(|e| format!("wait ffmpeg: {e}"))?;
        if !status.success() {
            let tail = read_stderr_tail(&self.stderr_log);
            return Err(format!(
                "ffmpeg exited {:?}; stderr tail:
{tail}",
                status.code()
            ));
        }
        let len = std::fs::metadata(&self.path).map(|m| m.len()).unwrap_or(0);
        if len < 64 {
            return Err(format!("ffmpeg wrote empty/truncated MP4 ({len} bytes)"));
        }
        Ok((self.path.clone(), len, self.frames_written))
    }
}

fn read_stderr_tail(path: &Path) -> String {
    let err = std::fs::read_to_string(path).unwrap_or_default();
    if err.len() > 2000 {
        err[err.len() - 2000..].to_string()
    } else {
        err
    }
}

fn find_ffmpeg() -> Result<PathBuf, String> {
    let candidates: Vec<PathBuf> = {
        let mut v = vec![PathBuf::from("ffmpeg")];
        if cfg!(windows) {
            let local = std::env::var_os("LOCALAPPDATA").map(PathBuf::from);
            let pf = std::env::var_os("ProgramFiles").map(PathBuf::from);
            if let Some(p) = local {
                v.push(p.join("Microsoft/WinGet/Links/ffmpeg.exe"));
                v.push(p.join("Programs/ffmpeg/bin/ffmpeg.exe"));
            }
            if let Some(p) = pf {
                v.push(p.join("ffmpeg/bin/ffmpeg.exe"));
                v.push(p.join("Gyan/FFmpeg/bin/ffmpeg.exe"));
            }
            v.push(PathBuf::from(r"C:fmpeginfmpeg.exe"));
        } else {
            v.push(PathBuf::from("/usr/bin/ffmpeg"));
            v.push(PathBuf::from("/usr/local/bin/ffmpeg"));
        }
        v
    };
    for c in &candidates {
        let mut cmd = Command::new(c);
        cmd.arg("-version")
            .stdout(Stdio::null())
            .stderr(Stdio::null());
        if cmd.status().map(|s| s.success()).unwrap_or(false) {
            return Ok(c.clone());
        }
    }
    Err(
        "ffmpeg not found on PATH (needed for descent_live.mp4). Install ffmpeg, then re-run."
            .into(),
    )
}


struct PakRockHeight<'a>(&'a TerrainEval<render::terrain_parity::PakHeightProvider>);
impl render::rocks::RockHeightSource for PakRockHeight<'_> {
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
    te: &TerrainEval<render::terrain_parity::PakHeightProvider>,
) -> Vec<sim::contact::BoulderCollider> {
    let rocks = render::rocks::collider_rocks_in_bubble(
        site_lat_deg,
        site_lon_east_deg,
        80.0,
        0.12,
        &PakRockHeight(te),
    );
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
            sim::contact::BoulderCollider {
                base_enu_m: [x_e, y_n, z_u],
                radius_m: (rk.radius_m as f64).max(0.08),
                full_height_m: (rk.height_m as f64).max(0.08),
                embed_frac: 0.35,
            }
        })
        .collect()
}

fn process_rss_mb() -> Option<f64> {
    #[cfg(target_os = "linux")]
    {
        let s = std::fs::read_to_string("/proc/self/status").ok()?;
        for line in s.lines() {
            if let Some(rest) = line.strip_prefix("VmRSS:") {
                let kb: f64 = rest.split_whitespace().next()?.parse().ok()?;
                return Some(kb / 1024.0);
            }
        }
    }
    None
}

fn quat_rot(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let tx = 2.0 * (q[2] * v[2] - q[3] * v[1]);
    let ty = 2.0 * (q[3] * v[0] - q[1] * v[2]);
    let tz = 2.0 * (q[1] * v[1] - q[2] * v[0]);
    [
        v[0] + q[0] * tx + (q[2] * tz - q[3] * ty),
        v[1] + q[0] * ty + (q[3] * tx - q[1] * tz),
        v[2] + q[0] * tz + (q[1] * ty - q[2] * tx),
    ]
}

fn build_live_pose_and_camera(
    telem: &PdiTelemetry,
    scour_accum: f32,
    footpad_imprint: f32,
    time_since_cutoff_s: f32,
    tvc: &TvcState,
    bell_heat: f32,
    rcs_mask: u16,
    sess: &LookdevSession,
) -> (LookdevView, LookdevCameraPose, LiveSimLanderPose) {
    let q = telem.quat_body_to_mci;
    let body_east = quat_rot(q, [1.0, 0.0, 0.0]);
    let body_north = quat_rot(q, [0.0, 1.0, 0.0]);
    let body_up = quat_rot(q, [0.0, 0.0, 1.0]);
    // CoM is 2.08 m above footpad sole; lander mesh y=0 is at footpad soles (+0.0181 m)
    let lander_origin = [
        telem.pos_mci[0] - body_up[0] * 2.08,
        telem.pos_mci[1] - body_up[1] * 2.08,
        telem.pos_mci[2] - body_up[2] * 2.08,
    ];
    let p_len = (telem.pos_mci[0].powi(2) + telem.pos_mci[1].powi(2) + telem.pos_mci[2].powi(2))
        .sqrt()
        .max(1.0);
    let r_hat = [
        telem.pos_mci[0] / p_len,
        telem.pos_mci[1] / p_len,
        telem.pos_mci[2] / p_len,
    ];
    let lat_deg = r_hat[1].clamp(-1.0, 1.0).asin().to_degrees();
    let lon_deg = r_hat[2].atan2(r_hat[0]).to_degrees();
    let ground_h = sess.sample_ground_h_m(lat_deg, lon_deg);
    let ground_r = MOON_RADIUS_M + ground_h;

    let live_pose = LiveSimLanderPose {
        lander_origin_mci: lander_origin,
        body_east_mci: body_east,
        body_north_mci: body_north,
        body_up_mci: body_up,
        hat_m: telem.hat_m,
        throttle: telem.throttle as f32,
        scour_accum,
        footpad_imprint,
        ground_r_m: ground_r,
        time_since_cutoff_s,
        pad_contact_load_n: if telem.footpad_contacts > 0 { 1500.0 } else { 0.0 },
        tvc_pitch_rad: tvc.pitch_rad,
        tvc_yaw_rad: tvc.yaw_rad,
        bell_heat,
        rcs_mask,
        sim_time_s: telem.t_s as f32,
        prv_vent_intensity: 0.0,
        bus_power_level: 1.0,
        beacon_enabled: false,
            rolses_enabled: false,
            rolses_deploy_frac: 0.0,
    };

    // Local ENU frame at live lander position
    let elen = (r_hat[2] * r_hat[2] + r_hat[0] * r_hat[0]).sqrt().max(1e-9);
    let east = [-r_hat[2] / elen, 0.0, r_hat[0] / elen];
    let north = [
        r_hat[1] * east[2] - r_hat[2] * east[1],
        r_hat[2] * east[0] - r_hat[0] * east[2],
        r_hat[0] * east[1] - r_hat[1] * east[0],
    ];

    // Smooth cinematic chase camera scaled to live HAT.
    // CloseField extends down to 45 m so mid-approach (120-400 m) keeps a wide
    // shadow volume; DescentPriCutoff 24 m cascade painted a bright circular
    // halo / grey smudge / outer arc under the lander at 120-167 m.
    let view = if telem.hat_m > 3_500.0 {
        LookdevView::NearField
    } else if telem.hat_m > 45.0 {
        LookdevView::CloseField
    } else if telem.throttle > 0.02 && telem.hat_m <= 15.0 {
        LookdevView::DescentPri2m
    } else if telem.throttle > 0.02 && telem.hat_m <= 45.0 {
        LookdevView::DescentPri10m
    } else {
        LookdevView::DescentPriCutoff
    };

    // Smoothly transition from high-alt PDI chase framing to ~75 deg cross-lit hero framing
    // below 1500 m HAT so sun (from -0.447 E, +0.894 N) comes from upper-left and casts crisp
    // elongated lander + boulder shadows sideways across the frame.
    let (base_e, base_n, dist_u, z_near, fovy_deg) = if telem.hat_m > 3_500.0 {
        (16.0_f64, -28.0_f64, 14.0_f64, 1.0_f32, 48.0_f32)
    } else if telem.hat_m > 400.0 {
        (14.0, -22.0, 11.0, 0.5, 45.0)
    } else if telem.hat_m > 25.0 {
        (11.0, -16.0, 7.5, 0.25, 42.0)
    } else {
        (9.5, -13.5, 4.8, 0.20, 40.0)
    };
    let cross_t = ((1500.0 - telem.hat_m) / 1100.0).clamp(0.0, 1.0);
    let cross_w = cross_t * cross_t * (3.0 - 2.0 * cross_t);
    let base_r = (base_e * base_e + base_n * base_n).sqrt();
    let base_ang = base_n.atan2(base_e);
    // Target ~75 deg cross-light: cam_horiz = (-0.748 E, -0.663 N) -> sun from upper-left.
    let cross_ang = (-0.663_f64).atan2(-0.748_f64);
    let mut d_ang = cross_ang - base_ang;
    if d_ang > std::f64::consts::PI {
        d_ang -= std::f64::consts::TAU;
    } else if d_ang < -std::f64::consts::PI {
        d_ang += std::f64::consts::TAU;
    }
    let cam_ang = base_ang + d_ang * cross_w;
    let dist_e = base_r * cam_ang.cos();
    let dist_n = base_r * cam_ang.sin();

    let mut eye = [
        lander_origin[0] + east[0] * dist_e + north[0] * dist_n + r_hat[0] * dist_u,
        lander_origin[1] + east[1] * dist_e + north[1] * dist_n + r_hat[1] * dist_u,
        lander_origin[2] + east[2] * dist_e + north[2] * dist_n + r_hat[2] * dist_u,
    ];
    let target = [
        lander_origin[0] + body_up[0] * 1.4,
        lander_origin[1] + body_up[1] * 1.4,
        lander_origin[2] + body_up[2] * 1.4,
    ];
    // Guarantee eye is strictly above local terrain
    let eye_len = (eye[0] * eye[0] + eye[1] * eye[1] + eye[2] * eye[2]).sqrt().max(1.0);
    let eye_dir = [eye[0] / eye_len, eye[1] / eye_len, eye[2] / eye_len];
    let eye_lat = eye_dir[1].clamp(-1.0, 1.0).asin().to_degrees();
    let eye_lon = eye_dir[2].atan2(eye_dir[0]).to_degrees();
    let eye_ground_r = MOON_RADIUS_M + sess.sample_ground_h_m(eye_lat, eye_lon) + 2.2;
    if eye_len < eye_ground_r {
        eye = [
            eye_dir[0] * eye_ground_r,
            eye_dir[1] * eye_ground_r,
            eye_dir[2] * eye_ground_r,
        ];
    }

    let elev = 15.0_f64.to_radians();
    let side_raw = [
        -east[0] * 8.0 + north[0] * 16.0,
        -east[1] * 8.0 + north[1] * 16.0,
        -east[2] * 8.0 + north[2] * 16.0,
    ];
    let slen = (side_raw[0].powi(2) + side_raw[1].powi(2) + side_raw[2].powi(2))
        .sqrt()
        .max(1e-9);
    let side = [side_raw[0] / slen, side_raw[1] / slen, side_raw[2] / slen];
    let sun_dir = [
        (r_hat[0] * elev.sin() + side[0] * elev.cos()) as f32,
        (r_hat[1] * elev.sin() + side[1] * elev.cos()) as f32,
        (r_hat[2] * elev.sin() + side[2] * elev.cos()) as f32,
    ];
    let cam = LookdevCameraPose {
        eye: glam::DVec3::from_array(eye),
        target: glam::DVec3::from_array(target),
        up: Some(glam::DVec3::from_array(r_hat)),
        z_near,
        fovy_deg,
        sun_dir: Some(glam::Vec3::from_array(sun_dir)),
        ambient: Some(0.0083),
        exposure: Some(render::vfx::unified_surface_exposure(elev as f32)),
    };
    (view, cam, live_pose)
}

struct LiveApp {
    window: Option<Arc<Window>>,
    wgpu_surface: Option<wgpu::Surface<'static>>,
    surface_config: Option<wgpu::SurfaceConfiguration>,
    cfg: CliConfig,
    frames_dir: PathBuf,
    saved_keyframes: std::collections::HashSet<&'static str>,
    pending_keyframes: HashMap<usize, Vec<&'static str>>,
    index: usize,
    session: Option<LookdevSession>,
    pdi_sim: Option<PdiDescentSim<render::terrain_parity::PakHeightProvider>>,
    scour_accum: f32,
    footpad_imprint: f32,
    tvc_state: TvcState,
    bell_thermal: BellThermalState,
    rcs_pulse: RcsPulseState,
    prev_omega_body: [f64; 3],
    prev_sim_t_s: f64,
    cutoff_t_s: Option<f64>,
    rest_hold_frames: usize,
    logged_settled_clearance: bool,
    settled_pose_cache: Option<LiveSimLanderPose>,
    saved_closeup_done: bool,
    kf_threads: Vec<std::thread::JoinHandle<()>>,
    frame_times_ms: Vec<f64>,
    recorder: Option<Mp4Recorder>,
    timing_log: Option<std::fs::File>,
    wall_start: Option<Instant>,
    last_present: Instant,
    min_frame_dt: Duration,
    finished: bool,
    hold_until: Option<Instant>,
    adapter_name: String,
    backend_name: String,
    title_base: String,
    fatal: Option<String>,
}

impl LiveApp {
    fn ensure_session_and_sim(&mut self) -> Result<(), String> {
        if self.session.is_none() {
            let manual_tier = std::env::var("NOVA_LOOKDEV_TIER")
                .ok()
                .and_then(|s| QualityTier::parse(&s))
                .unwrap_or(QualityTier::Medium);
            let t_init = Instant::now();
            let requested_msaa: u32 = std::env::var("NOVA_MSAA")
                .ok()
                .and_then(|s| s.parse().ok())
                .unwrap_or(4);
            let sess = LookdevSession::new_with_msaa(
                &self.cfg.assets,
                GraphicsBackend::Dx12,
                TierSelection::Manual,
                manual_tier,
                requested_msaa,
            )
            .map_err(|e| format!("init LookdevSession: {e}"))?;
            eprintln!(
                "persistent LookdevSession ready in {:.1} ms (msaa={}x)",
                t_init.elapsed().as_secs_f64() * 1000.0,
                sess.sample_count()
            );
            self.session = Some(sess);
        }
        if !self.cfg.legacy_path && self.pdi_sim.is_none() {
            let te = self
                .session
                .as_ref()
                .and_then(|s| s.create_pak_terrain_eval(self.cfg.site.0, self.cfg.site.1))
                .ok_or_else(|| {
                    "L8 .pak TerrainEval required for closed-loop 6-DOF PDI sim (set NOVA_TILES_PAK)".to_string()
                })?;
            let boulders = load_site_boulders(self.cfg.site.0, self.cfg.site.1, &te);
            let sim = PdiDescentSim::new(self.cfg.site.0, self.cfg.site.1, te, boulders);
            eprintln!(
                "6-DOF PdiDescentSim initialized: site=({:.3},{:.3}) pdi_alt={:.1}m pdi_v={:.1}m/s",
                self.cfg.site.0, self.cfg.site.1, sim.pdi_alt_m, sim.pdi_speed_mps
            );
            // Pre-warm fixed 2-slot live toroidal atlas at initial PDI eye so frame 0 has no 2s spike.
            if let Some(sess) = self.session.as_mut() {
                let init_telem = sim.last_telem;
                let (_, init_cam, _) = build_live_pose_and_camera(&init_telem, 0.0, 0.0, 0.0, &TvcState::default(), 0.0, 0, sess);
                sess.prewarm_toroidal(init_cam.eye);
            }
            self.pdi_sim = Some(sim);
        }
        Ok(())
    }

    fn ensure_recorder(&mut self) -> Result<(), String> {
        if self.recorder.is_some() {
            return Ok(());
        }
        self.recorder = Some(Mp4Recorder::start(
            &self.cfg.out_dir,
            self.cfg.width,
            self.cfg.height,
            self.cfg.capture_fps,
        )?);
        Ok(())
    }

    fn is_done(&self) -> bool {
        if let Some(max_f) = self.cfg.max_frames
            && self.index >= max_f
        {
            return true;
        }
        if self.cfg.legacy_path {
            let total = self
                .cfg
                .max_frames
                .unwrap_or_else(|| recommended_bake_frames(self.cfg.legacy_duration_s));
            return self.index >= total;
        }
        self.rest_hold_frames >= (self.cfg.capture_fps * 1.5).round().max(3.0) as usize
    }

    fn consume_completed(&mut self, completed: Vec<CompletedReadback>) -> Result<(f64, f64), String> {
        let mut ff_ms = 0.0_f64;
        let mut kf_ms = 0.0_f64;
        for done in completed {
            let fi = done.frame_index;
            if self.cfg.save_all_pngs {
                let t_k = Instant::now();
                let png_path = self.frames_dir.join(format!("frame_{fi:04}.png"));
                let rgba_copy = done.rgba.clone();
                let (w, h) = (done.width, done.height);
                self.kf_threads.push(std::thread::spawn(move || {
                    if let Some(img) = image::RgbaImage::from_raw(w, h, rgba_copy) {
                        let _ = img.save(&png_path);
                    }
                }));
                kf_ms += t_k.elapsed().as_secs_f64() * 1000.0;
            } else if let Some(names) = self.pending_keyframes.remove(&fi) {
                let t_k = Instant::now();
                let rgba_arc = std::sync::Arc::new(done.rgba.clone());
                let (w, h) = (done.width, done.height);
                for name in names {
                    let png_path = self.frames_dir.join(name);
                    let buf = std::sync::Arc::clone(&rgba_arc);
                    self.kf_threads.push(std::thread::spawn(move || {
                        if let Some(img) = image::RgbaImage::from_raw(w, h, (*buf).clone()) {
                            if let Err(e) = img.save(&png_path) {
                                eprintln!("keyframe save failed {name}: {e}");
                            } else {
                                eprintln!("saved keyframe {name} -> {} (frame=#{fi})", png_path.display());
                            }
                        }
                    }));
                }
                kf_ms += t_k.elapsed().as_secs_f64() * 1000.0;
            }
            if let Some(rec) = self.recorder.as_mut() {
                let t_f = Instant::now();
                rec.write_rgba(&done.rgba)?;
                ff_ms += t_f.elapsed().as_secs_f64() * 1000.0;
            }
        }
        Ok((ff_ms, kf_ms))
    }

    fn render_next(&mut self) -> Result<(), String> {
        self.ensure_session_and_sim()?;
        self.ensure_recorder()?;
        let i = self.index;
        let manual_tier = std::env::var("NOVA_LOOKDEV_TIER")
            .ok()
            .and_then(|s| QualityTier::parse(&s))
            .unwrap_or(QualityTier::Medium);
        let t0 = Instant::now();
        let t_sim = Instant::now();

        let (view, cam, live_pose, hud_box, log_line) = if self.cfg.legacy_path {
            let total = self
                .cfg
                .max_frames
                .unwrap_or_else(|| recommended_bake_frames(self.cfg.legacy_duration_s));
            let u = if total <= 1 {
                0.0
            } else {
                i as f64 / (total - 1) as f64
            };
            let gh = self
                .session
                .as_ref()
                .unwrap()
                .sample_ground_h_m(self.cfg.site.0, self.cfg.site.1);
            let site = DescentSite {
                lat_deg: self.cfg.site.0,
                lon_east_deg: self.cfg.site.1,
                ground_h_m: gh,
            };
            let (view, pose, telem) = sample_descent_at(u, self.cfg.legacy_duration_s, site);
            if self.cfg.save_keyframes && i == 0 && self.saved_keyframes.insert("pdi_15.25km.png") {
                self.pending_keyframes.entry(i).or_default().push("pdi_15.25km.png");
            }
            let hud_box = render_legacy_hud_box(self.cfg.height, &telem);
            let line = format!(
                "frame={i} mode=legacy u={u:.5} alt_m={:.2} hat_m={:.2} vrate={:.2} gs={:.2} thr={:.3} view={}",
                telem.altitude_agl_m,
                telem.lander_hat_m,
                telem.vertical_rate_m_s,
                telem.groundspeed_m_s,
                telem.throttle,
                telem.view_label
            );
            (view, pose, None, hud_box, line)
        } else {
            // Closed-loop 6-DOF PDI -> Touchdown -> Rest physics step
            let sim = self.pdi_sim.as_mut().unwrap();
            let prev = sim.last_telem;
            let warp = self.cfg.warp.rate_for(&prev);
            let dt_sim = if i == 0 {
                0.0
            } else {
                warp / self.cfg.capture_fps.max(1.0)
            };
            let telem = if dt_sim > 0.0 {
                sim.advance_sim_s(dt_sim)
            } else {
                prev
            };
            if telem.throttle > 0.02 && telem.hat_m < 30.0 {
                let rate = telem.throttle as f32
                    * (1.0 - (telem.hat_m as f32 / 30.0)).clamp(0.0, 1.0)
                    * (dt_sim as f32)
                    * 0.12;
                self.scour_accum = (self.scour_accum + rate).clamp(0.0, 0.95);
            }
            if telem.footpad_contacts > 0 {
                self.footpad_imprint = (self.footpad_imprint + 0.25).clamp(0.0, 0.85);
            }
            if telem.throttle <= 0.01 && self.cutoff_t_s.is_none() && telem.t_s > 10.0 {
                self.cutoff_t_s = Some(telem.t_s);
            }
            let since_cutoff = self
                .cutoff_t_s
                .map(|t0| (telem.t_s - t0).max(0.0) as f32)
                .unwrap_or(0.0);
            if telem.phase == PdiPhase::LandedRest {
                self.rest_hold_frames += 1;
            }
            if self.cfg.save_keyframes {
                let mut to_save: Vec<&'static str> = Vec::new();
                if i == 0 && self.saved_keyframes.insert("pdi_15.25km.png") {
                    to_save.push("pdi_15.25km.png");
                }
                if telem.range_to_site_m <= 206_500.0 && self.saved_keyframes.insert("rng_206km.png") {
                    to_save.push("rng_206km.png");
                }
                const ALT_GATES: [(&str, f64); 8] = [
                    ("alt_8.5km.png", 8_500.0),
                    ("alt_4.0km.png", 4_000.0),
                    ("alt_2.5km.png", 2_500.0),
                    ("alt_1.33km.png", 1_330.0),
                    ("alt_556m.png", 556.0),
                    ("alt_167m.png", 167.0),
                    ("alt_120m.png", 120.0),
                    ("pri_2m.png", 2.5),
                ];
                for &(name, gate_m) in &ALT_GATES {
                    if telem.hat_m <= gate_m && self.saved_keyframes.insert(name) {
                        to_save.push(name);
                    }
                }
                if (telem.phase == PdiPhase::LandedRest
                    || (telem.phase == PdiPhase::TouchdownSettle && telem.throttle <= 0.01))
                    && self.saved_keyframes.insert("cutoff_0m.png")
                {
                    to_save.push("cutoff_0m.png");
                }
                // Post-settle HUD parity with final touchdown metrics (tilt/range).
                if telem.phase == PdiPhase::LandedRest
                    && self.rest_hold_frames >= 2
                    && self.saved_keyframes.insert("settled.png")
                {
                    to_save.push("settled.png");
                }
                if !to_save.is_empty() {
                    self.pending_keyframes.insert(i, to_save);
                }
            }
            let dt_s = (telem.t_s - self.prev_sim_t_s).clamp(0.0, 0.25) as f32;
            let omega = self.pdi_sim.as_ref().map(|p| [
                p.state.omega_body.0.x,
                p.state.omega_body.0.y,
                p.state.omega_body.0.z,
            ]).unwrap_or([0.0; 3]);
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
            let (cmd_p, cmd_y) = TvcState::command_from_omega(omega, alpha, telem.throttle as f32);
            self.tvc_state.step(cmd_p, cmd_y, telem.throttle as f32, dt_s.max(1.0 / 60.0));
            self.bell_thermal.step(telem.throttle as f32, dt_s.max(1.0 / 60.0));
            let rcs_mask = self.rcs_pulse.step(
                omega,
                telem.throttle as f32,
                telem.hat_m as f32,
                telem.rcs_firing,
                dt_s.max(1.0 / 60.0),
            );
            let (view, cam, live_pose) = build_live_pose_and_camera(
                &telem,
                self.scour_accum,
                self.footpad_imprint,
                since_cutoff,
                &self.tvc_state,
                self.bell_thermal.heat,
                rcs_mask,
                self.session.as_ref().unwrap(),
            );
            let hud_box = render_pdi_hud_box(self.cfg.height, &telem, warp);
            let line = format!(
                "frame={i} mode=6dof t={:.2}s warp={:.1}x phase={} alt_m={:.2} hat_m={:.2} vv={:.2} vh={:.2} rng={:.1} thr={:.3} prop={:.1} tilt={:.2}",
                telem.t_s,
                warp,
                telem.phase.as_str(),
                telem.alt_agl_m,
                telem.hat_m,
                telem.v_vert_mps,
                telem.v_horiz_mps,
                telem.range_to_site_m,
                telem.throttle,
                telem.main_prop_kg,
                telem.tilt_deg
            );
            if telem.phase == PdiPhase::LandedRest {
                self.settled_pose_cache = Some(live_pose.clone());
            }
            (view, cam, Some(live_pose), hud_box, line)
        };
        let sim_ms = t_sim.elapsed().as_secs_f64() * 1000.0;

        // One-time post-touchdown (settled) CPU/GPU footpad clearance parity check (live per-frame seating stays 0.00 ms).
        if !self.logged_settled_clearance && self.rest_hold_frames >= 1 {
            if let (Some(sim), Some(sess)) = (self.pdi_sim.as_ref(), self.session.as_mut()) {
                let summary = sim.summary();
                let gpu_check = sess.measure_settled_gpu_clearance(
                    sim.last_telem.pos_mci,
                    sim.last_telem.quat_body_to_mci,
                );
                let sim_mm = summary.settled_footpad_clearance_mm;
                let min_clear = sim_mm.iter().copied().fold(f64::INFINITY, f64::min);
                let max_clear = sim_mm.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                let msg = if let Some((gpu_mm, max_diff_mm)) = gpu_check {
                    format!(
                        "SETTLED_FOOTPAD_CLEARANCE cpu_gpu_max_diff_mm={:.3} min_clear_mm={:.2} max_clear_mm={:.2} sim_mm=[{:+.2},{:+.2},{:+.2},{:+.2},{:+.2},{:+.2}] gpu_mm=[{:+.2},{:+.2},{:+.2},{:+.2},{:+.2},{:+.2}]",
                        max_diff_mm,
                        min_clear,
                        max_clear,
                        sim_mm[0], sim_mm[1], sim_mm[2], sim_mm[3], sim_mm[4], sim_mm[5],
                        gpu_mm[0], gpu_mm[1], gpu_mm[2], gpu_mm[3], gpu_mm[4], gpu_mm[5]
                    )
                } else {
                    format!(
                        "SETTLED_FOOTPAD_CLEARANCE cpu_gpu_max_diff_mm=n/a min_clear_mm={:.2} max_clear_mm={:.2} sim_mm=[{:+.2},{:+.2},{:+.2},{:+.2},{:+.2},{:+.2}]",
                        min_clear, max_clear,
                        sim_mm[0], sim_mm[1], sim_mm[2], sim_mm[3], sim_mm[4], sim_mm[5]
                    )
                };
                eprintln!("{msg}");
                if let Some(log) = self.timing_log.as_mut() {
                    let _ = writeln!(log, "{msg}");
                }
                self.logged_settled_clearance = true;
            }
        }

        let req = LookdevRequest {
            assets_root: &self.cfg.assets,
            out_png: None,
            width: self.cfg.width,
            height: self.cfg.height,
            backend: GraphicsBackend::Dx12,
            tier_selection: TierSelection::Manual,
            manual_tier,
            terrain_stride: 1,
            view,
            camera_override: Some(cam),
            live_sim_pose: live_pose,
        };
        let surface_arg = match (&self.wgpu_surface, &self.surface_config) {
            (Some(surf), Some(cfg)) => Some((surf, cfg)),
            _ => None,
        };
        let live_res = self
            .session
            .as_mut()
            .unwrap()
            .render_frame_live(
                req,
                Some((hud_box.0, hud_box.1, &hud_box.2)),
                surface_arg,
                Some(i),
            )
            .map_err(|e| format!("render frame {i}: {e}"))?;

        if self.adapter_name.is_empty() {
            self.adapter_name = live_res.adapter_name;
            self.backend_name = live_res.backend_name;
            self.title_base = format!(
                "Cislunar Step 10 6-DOF Live — {} / {} ({}x{} {}xMSAA)",
                self.adapter_name,
                self.backend_name,
                self.cfg.width,
                self.cfg.height,
                self.session.as_ref().map(|s| s.sample_count()).unwrap_or(1)
            );
            eprintln!(
                "adapter={} backend={} tier={} size={}x{} msaa={}x",
                self.adapter_name,
                self.backend_name,
                live_res.tier.as_str(),
                self.cfg.width,
                self.cfg.height,
                self.session.as_ref().map(|s| s.sample_count()).unwrap_or(1)
            );
            if let Some(w) = &self.window {
                w.set_title(&self.title_base);
            }
        }
        if let Some(w) = &self.window {
            w.set_title(&format!("{}  [frame {}]", self.title_base, i + 1));
        }

        let (ffmpeg_ms, kf_ms) = self.consume_completed(live_res.completed)?;
        let render_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let tm = live_res.timings;
        self.frame_times_ms.push(render_ms);
        let spike_note = if self.frame_times_ms.len() >= 5 {
            let mut prev = self.frame_times_ms[..self.frame_times_ms.len() - 1].to_vec();
            prev.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            let med = prev[prev.len() / 2];
            if render_ms > med * 2.0 && render_ms > 40.0 {
                format!(" SPIKE({:.1}x med={:.1}ms)", render_ms / med.max(0.1), med)
            } else {
                String::new()
            }
        } else {
            String::new()
        };
        let rss_s = process_rss_mb()
            .map(|mb| format!(" rss={mb:.0}MB"))
            .unwrap_or_default();
        let stages = format!(
            "stages[sim={:.1} tor={:.1} hz={:.1} col={:.1} cr={:.1} rk={:.1} ld={:.1} prep={:.1} enc={:.1} hud={:.1} acq={:.1} sub={:.1} prs={:.1} rb={:.1} poll={:.1} ff={:.1} kf={:.1}]",
            sim_ms,
            tm.toroidal_ms,
            tm.horizon_ms,
            tm.collar_ms,
            tm.camrel_ms,
            tm.rocks_ms,
            tm.lander_ms,
            tm.prep_ms,
            tm.enc_ms,
            tm.hud_ms,
            tm.acq_ms,
            tm.gpu_submit_ms,
            tm.present_ms,
            tm.readback_wait_ms,
            tm.poll_ms,
            ffmpeg_ms,
            kf_ms
        );
        eprintln!("live #{i} render_ms={render_ms:.1} {stages}{rss_s}{spike_note} {log_line}");

        let wall_s = self
            .wall_start
            .get_or_insert_with(Instant::now)
            .elapsed()
            .as_secs_f64();
        if let Some(log) = self.timing_log.as_mut() {
            let _ = writeln!(
                log,
                "wall_s={wall_s:.3} render_ms={render_ms:.2} {stages}{rss_s}{spike_note} {log_line}"
            );
        }

        self.index += 1;
        self.last_present = Instant::now();
        Ok(())
    }

    fn finish_capture(&mut self) {
        if let Some(sess) = self.session.as_mut() {
            match sess.drain_readback_ring() {
                Ok(remaining) => {
                    if let Err(e) = self.consume_completed(remaining) {
                        eprintln!("drain readback error: {e}");
                        self.fatal = Some(e);
                    }
                }
                Err(e) => {
                    eprintln!("drain readback ring failed: {e}");
                    self.fatal = Some(format!("drain readback ring: {e}"));
                }
            }
        }
        for h in self.kf_threads.drain(..) {
            let _ = h.join();
        }
        if self.cfg.save_closeup && !self.saved_closeup_done {
            self.saved_closeup_done = true;
            if let Some(sess) = self.session.as_mut() {
                let manual_tier = std::env::var("NOVA_LOOKDEV_TIER")
                    .ok()
                    .and_then(|s| QualityTier::parse(&s))
                    .unwrap_or(QualityTier::Medium);
                let (pose, live_sp) = if let Some(sp) = self.settled_pose_cache.clone() {
                    let lo = glam::DVec3::from_array(sp.lander_origin_mci);
                    let r_hat = lo.normalize();
                    let elen = (r_hat.z * r_hat.z + r_hat.x * r_hat.x).sqrt().max(1e-9);
                    let east = glam::DVec3::new(-r_hat.z / elen, 0.0, r_hat.x / elen);
                    let north = r_hat.cross(east);
                    let b_up = glam::DVec3::from_array(sp.body_up_mci).normalize();
                    // ~75 deg cross-lit closeup (same ~6.9 m distance): sun from upper-left, shadows sweep right.
                    let eye = lo - east * 5.18 - north * 4.60 + r_hat * 1.45;
                    let target = lo + b_up * 0.55;
                    let elev = 15.0_f64.to_radians();
                    let side = (-east * 8.0 + north * 16.0).normalize();
                    let sun_dir = (r_hat * elev.sin() + side * elev.cos()).as_vec3();
                    let cam = LookdevCameraPose {
                        eye,
                        target,
                        up: Some(r_hat),
                        z_near: 0.15,
                        fovy_deg: 36.0,
                        sun_dir: Some(sun_dir),
                        ambient: Some(0.0083),
                        exposure: Some(render::vfx::unified_surface_exposure(elev as f32)),
                    };
                    (cam, Some(sp))
                } else {
                    let site = DescentSite {
                        lat_deg: self.cfg.site.0,
                        lon_east_deg: self.cfg.site.1,
                        ground_h_m: sess.sample_ground_h_m(self.cfg.site.0, self.cfg.site.1),
                    };
                    (build_closeup_pose(site), None)
                };
                let req = LookdevRequest {
                    assets_root: &self.cfg.assets,
                    out_png: None,
                    width: self.cfg.width,
                    height: self.cfg.height,
                    backend: GraphicsBackend::Dx12,
                    tier_selection: TierSelection::Manual,
                    manual_tier,
                    terrain_stride: 1,
                    view: LookdevView::FootpadCloseup,
                    camera_override: Some(pose),
                    live_sim_pose: live_sp,
                };
                match sess.render_frame(req) {
                    Ok(frame) => {
                        let p = self.frames_dir.join("footpad_closeup.png");
                        if let Some(img) = image::RgbaImage::from_raw(self.cfg.width, self.cfg.height, frame.rgba) {
                            let _ = img.save(&p);
                            eprintln!(
                                "saved live settled footpad closeup ({}x{}) -> {}",
                                self.cfg.width,
                                self.cfg.height,
                                p.display()
                            );
                        }
                    }
                    Err(e) => eprintln!("live settled footpad closeup failed: {e}"),
                }
            }
        }
        if let Some(rec) = self.recorder.take() {
            match rec.finish() {
                Ok((path, len, n)) => {
                    let play_s = n as f64 / self.cfg.capture_fps.max(1e-6);
                    let wall_s = self
                        .wall_start
                        .map(|t| t.elapsed().as_secs_f64())
                        .unwrap_or(0.0);
                    eprintln!(
                        "recorded {} ({} bytes) frames={n} mp4_timeline={play_s:.2}s wall_render={wall_s:.2}s fps={:.2}",
                        path.display(),
                        len,
                        self.cfg.capture_fps
                    );
                }
                Err(e) => {
                    eprintln!("mp4 finalize failed: {e}");
                    self.fatal = Some(e);
                }
            }
        }
        if let Some(ref sess) = self.session {
            let (hits, misses, skipped) = sess.collar_cache_stats();
            let active = hits + misses;
            let hit_pct = if active > 0 {
                (hits as f64) * 100.0 / (active as f64)
            } else {
                100.0
            };
            eprintln!(
                "collar cache summary: hits={hits} misses={misses} skipped_high_alt={skipped} hit_rate={hit_pct:.1}%"
            );
        }
        if !self.frame_times_ms.is_empty() {
            let mut sorted = self.frame_times_ms.clone();
            sorted.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            let pct = |p: f64| -> f64 {
                let idx = ((sorted.len() - 1) as f64 * p).round() as usize;
                sorted[idx.min(sorted.len() - 1)]
            };
            let p50 = pct(0.50);
            let p95 = pct(0.95);
            let p99 = pct(0.99);
            eprintln!(
                "persistent-context frame times (n={}): p50={p50:.1} ms p95={p95:.1} ms p99={p99:.1} ms (min={:.1} ms, max={:.1} ms)",
                sorted.len(),
                sorted[0],
                sorted[sorted.len() - 1]
            );
            if let Some(log) = self.timing_log.as_mut() {
                let _ = writeln!(
                    log,
                    "# stats_ms n={} p50={p50:.2} p95={p95:.2} p99={p99:.2} min={:.2} max={:.2}",
                    sorted.len(),
                    sorted[0],
                    sorted[sorted.len() - 1]
                );
            }
        }
        if let Some(ref sim) = self.pdi_sim {
            let s = sim.summary();
            eprintln!(
                "PDI_SIM_SUMMARY site=({:.3},{:.3}) landed={} T={:.2}s td={:.2}s prop_used={:.2}kg rem={:.2}kg offset={:.2}m td_vv={:.2}m/s td_vh={:.2}m/s peak_F={:.0}N tilt={:.2}deg nan={}",
                s.site_lat_deg,
                s.site_lon_east_deg,
                s.landed_rest,
                s.flight_duration_s,
                s.touchdown_t_s,
                s.prop_used_kg,
                s.prop_remaining_kg,
                s.landing_offset_m,
                s.touchdown_v_vert_mps,
                s.touchdown_v_horiz_mps,
                s.peak_leg_load_n,
                s.settled_tilt_deg,
                s.any_non_finite
            );
        }
        if let Some(mut log) = self.timing_log.take() {
            let _ = writeln!(log, "# done frames={}", self.index);
            let _ = log.flush();
        }
        self.finished = true;
        self.hold_until = Some(Instant::now() + Duration::from_secs(2));
    }
}

impl ApplicationHandler for LiveApp {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.window.is_some() {
            return;
        }
        if let Err(e) = self.ensure_session_and_sim() {
            eprintln!("init session failed: {e}");
            self.fatal = Some(e);
            event_loop.exit();
            return;
        }
        let attrs = Window::default_attributes()
            .with_title(self.title_base.clone())
            .with_inner_size(winit::dpi::PhysicalSize::new(self.cfg.width, self.cfg.height));
        let window = match event_loop.create_window(attrs) {
            Ok(w) => Arc::new(w),
            Err(e) => {
                self.fatal = Some(format!("create window: {e}"));
                event_loop.exit();
                return;
            }
        };
        let phys = window.inner_size();
        // Match native DPI-aware physical window dimensions (even for yuv420p MP4).
        let native_w = (phys.width.max(2) / 2) * 2;
        let native_h = (phys.height.max(2) / 2) * 2;
        if !self.cfg.explicit_size && native_w >= 320 && native_h >= 240 {
            self.cfg.width = native_w;
            self.cfg.height = native_h;
        }
        let gpu = self.session.as_ref().unwrap().gpu();
        let surface = match gpu.instance.create_surface(window.clone()) {
            Ok(s) => s,
            Err(e) => {
                self.fatal = Some(format!("wgpu create_surface: {e}"));
                event_loop.exit();
                return;
            }
        };
        let caps = surface.get_capabilities(&gpu.adapter);
        let format = caps
            .formats
            .iter()
            .copied()
            .find(|f| f.is_srgb())
            .unwrap_or_else(|| caps.formats[0]);
        let present_mode = [
            wgpu::PresentMode::Mailbox,
            wgpu::PresentMode::Immediate,
            wgpu::PresentMode::Fifo,
        ]
        .into_iter()
        .find(|m| caps.present_modes.contains(m))
        .unwrap_or(wgpu::PresentMode::Fifo);
        let alpha_mode = caps.alpha_modes[0];
        let surf_cfg = wgpu::SurfaceConfiguration {
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            format,
            width: phys.width.max(1),
            height: phys.height.max(1),
            present_mode,
            alpha_mode,
            view_formats: vec![],
            desired_maximum_frame_latency: 2,
        };
        surface.configure(&gpu.device, &surf_cfg);
        eprintln!(
            "native wgpu swapchain configured: {}x{} (render={}x{}) format={:?} present_mode={:?} scale={:.2}",
            surf_cfg.width,
            surf_cfg.height,
            self.cfg.width,
            self.cfg.height,
            surf_cfg.format,
            surf_cfg.present_mode,
            window.scale_factor()
        );
        self.window = Some(window);
        self.wgpu_surface = Some(surface);
        self.surface_config = Some(surf_cfg);
        self.last_present = Instant::now();
        if let Err(e) = self.ensure_recorder() {
            eprintln!("mp4 recorder failed: {e}");
            self.fatal = Some(e);
            event_loop.exit();
            return;
        }
        event_loop.set_control_flow(ControlFlow::Poll);
    }

    fn window_event(&mut self, event_loop: &ActiveEventLoop, _id: WindowId, event: WindowEvent) {
        match event {
            WindowEvent::CloseRequested => {
                if !self.finished {
                    self.finish_capture();
                }
                event_loop.exit();
            }
            WindowEvent::Resized(new_size) => {
                if new_size.width > 0
                    && new_size.height > 0
                    && let (Some(sess), Some(surf), Some(cfg)) = (
                        self.session.as_ref(),
                        self.wgpu_surface.as_ref(),
                        self.surface_config.as_mut(),
                    )
                {
                    cfg.width = new_size.width;
                    cfg.height = new_size.height;
                    surf.configure(&sess.gpu().device, cfg);
                }
                if let Some(w) = &self.window {
                    w.request_redraw();
                }
            }
            _ => {}
        }
    }

    fn about_to_wait(&mut self, event_loop: &ActiveEventLoop) {
        if interrupted() && !self.finished {
            eprintln!("interrupted (Ctrl-C/SIGTERM): finalizing MP4 after {} frames", self.index);
            self.finish_capture();
            event_loop.exit();
            return;
        }
        if self.fatal.is_some() {
            event_loop.exit();
            return;
        }
        if self.finished {
            if self
                .hold_until
                .map(|t| Instant::now() >= t)
                .unwrap_or(true)
            {
                event_loop.exit();
            } else if let Some(t) = self.hold_until {
                event_loop.set_control_flow(ControlFlow::WaitUntil(t));
            }
            return;
        }
        if self.window.is_none() {
            return;
        }
        if self.index > 0 && self.last_present.elapsed() < self.min_frame_dt {
            event_loop.set_control_flow(ControlFlow::WaitUntil(
                self.last_present + self.min_frame_dt,
            ));
            return;
        }
        if self.is_done() {
            self.finish_capture();
            if let Some(t) = self.hold_until {
                event_loop.set_control_flow(ControlFlow::WaitUntil(t));
            }
            return;
        }
        match self.render_next() {
            Ok(()) => {
                if let Some(w) = &self.window {
                    w.request_redraw();
                }
                event_loop.set_control_flow(ControlFlow::Poll);
            }
            Err(e) => {
                eprintln!("live render failed: {e}");
                self.fatal = Some(e);
                self.finish_capture();
                event_loop.exit();
            }
        }
    }
}

fn build_closeup_pose(site: DescentSite) -> LookdevCameraPose {
    let lat = site.lat_deg.to_radians();
    let lon = site.lon_east_deg.to_radians();
    let dir = [lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()];
    let r = MOON_RADIUS_M + site.ground_h_m;
    let sx = dir[0] * r;
    let sy = dir[1] * r;
    let sz = dir[2] * r;
    let elen = (dir[2] * dir[2] + dir[0] * dir[0]).sqrt().max(1e-9);
    let east = [-dir[2] / elen, 0.0, dir[0] / elen];
    let north = [
        dir[1] * east[2] - dir[2] * east[1],
        dir[2] * east[0] - dir[0] * east[2],
        dir[0] * east[1] - dir[1] * east[0],
    ];
    let eye = [
        sx + dir[0] * 0.85 + east[0] * 5.6 + north[0] * 3.1,
        sy + dir[1] * 0.85 + east[1] * 5.6 + north[1] * 3.1,
        sz + dir[2] * 0.85 + east[2] * 5.6 + north[2] * 3.1,
    ];
    let target = [
        sx + dir[0] * 0.48,
        sy + dir[1] * 0.48,
        sz + dir[2] * 0.48,
    ];
    let elev = 15.0_f64.to_radians();
    let side_raw = [
        -east[0] * 8.0 + north[0] * 16.0,
        -east[1] * 8.0 + north[1] * 16.0,
        -east[2] * 8.0 + north[2] * 16.0,
    ];
    let slen = (side_raw[0].powi(2) + side_raw[1].powi(2) + side_raw[2].powi(2))
        .sqrt()
        .max(1e-9);
    let side = [side_raw[0] / slen, side_raw[1] / slen, side_raw[2] / slen];
    let sun_dir = [
        (dir[0] * elev.sin() + side[0] * elev.cos()) as f32,
        (dir[1] * elev.sin() + side[1] * elev.cos()) as f32,
        (dir[2] * elev.sin() + side[2] * elev.cos()) as f32,
    ];
    LookdevCameraPose {
        eye: glam::DVec3::from_array(eye),
        target: glam::DVec3::from_array(target),
        up: Some(glam::DVec3::from_array(dir)),
        z_near: 0.15,
        fovy_deg: 36.0,
        sun_dir: Some(glam::Vec3::from_array(sun_dir)),
        ambient: Some(0.0083),
        exposure: Some(render::vfx::unified_surface_exposure(elev as f32)),
    }
}

fn run_headless_sim(cfg: &CliConfig) {
    let t0 = Instant::now();
    let manual_tier = std::env::var("NOVA_LOOKDEV_TIER")
        .ok()
        .and_then(|s| QualityTier::parse(&s))
        .unwrap_or(QualityTier::Medium);
    let mut sess = LookdevSession::new(
        &cfg.assets,
        GraphicsBackend::Dx12,
        TierSelection::Manual,
        manual_tier,
    )
    .unwrap_or_else(|e| {
        eprintln!("init LookdevSession failed: {e}");
        std::process::exit(1);
    });
    let te: TerrainEval<render::terrain_parity::PakHeightProvider> = sess
        .create_pak_terrain_eval(cfg.site.0, cfg.site.1)
        .unwrap_or_else(|| {
            eprintln!("L8 .pak TerrainEval missing (set NOVA_TILES_PAK)");
            std::process::exit(1);
        });
    let boulders = load_site_boulders(cfg.site.0, cfg.site.1, &te);
    let mut sim = PdiDescentSim::new(cfg.site.0, cfg.site.1, te, boulders);
    let summary = sim.run_to_rest(1_500.0);
    let sim_wall_s = t0.elapsed().as_secs_f64();

    // Measure settled 6-footpad signed clearance above rendered GPU collar triangles + CPU/GPU delta
    let gpu_check = sess.measure_settled_gpu_clearance(
        sim.last_telem.pos_mci,
        sim.last_telem.quat_body_to_mci,
    );

    println!("=== HEADLESS 6-DOF PDI -> TOUCHDOWN -> REST REPORT ===");
    println!(
        "site:                 ({:.4} deg N, {:.4} deg E)",
        summary.site_lat_deg, summary.site_lon_east_deg
    );
    println!("landed_rest:          {}", summary.landed_rest);
    println!("any_non_finite:       {}", summary.any_non_finite);
    println!("pdi_altitude_m:       {:.2}", summary.pdi_alt_m);
    println!("pdi_speed_mps:        {:.2}", summary.pdi_speed_mps);
    println!("flight_duration_s:    {:.2}", summary.flight_duration_s);
    println!("touchdown_t_s:        {:.2}", summary.touchdown_t_s);
    println!("prop_used_kg:         {:.2}", summary.prop_used_kg);
    println!("prop_remaining_kg:    {:.2}", summary.prop_remaining_kg);
    println!("landing_offset_m:     {:.2}", summary.landing_offset_m);
    println!("touchdown_v_vert_mps: {:.3}", summary.touchdown_v_vert_mps);
    println!("touchdown_v_horiz_mps:{:.3}", summary.touchdown_v_horiz_mps);
    println!("peak_leg_load_n:      {:.1}", summary.peak_leg_load_n);
    println!(
        "peak_leg_loads_6_n:   [{:.1}, {:.1}, {:.1}, {:.1}, {:.1}, {:.1}]",
        summary.peak_leg_loads_n[0],
        summary.peak_leg_loads_n[1],
        summary.peak_leg_loads_n[2],
        summary.peak_leg_loads_n[3],
        summary.peak_leg_loads_n[4],
        summary.peak_leg_loads_n[5]
    );
    println!("max_tilt_deg:         {:.2}", summary.max_tilt_deg);
    println!("settled_tilt_deg:     {:.3}", summary.settled_tilt_deg);
    println!("settled_speed_mps:    {:.4}", summary.settled_speed_mps);
    println!(
        "sim_contact_pad_mm:   [{:+.2}, {:+.2}, {:+.2}, {:+.2}, {:+.2}, {:+.2}]",
        summary.settled_footpad_clearance_mm[0],
        summary.settled_footpad_clearance_mm[1],
        summary.settled_footpad_clearance_mm[2],
        summary.settled_footpad_clearance_mm[3],
        summary.settled_footpad_clearance_mm[4],
        summary.settled_footpad_clearance_mm[5]
    );
    if let Some((gpu_mm, max_diff_mm)) = gpu_check {
        println!(
            "gpu_collar_pad_mm:    [{:+.2}, {:+.2}, {:+.2}, {:+.2}, {:+.2}, {:+.2}]",
            gpu_mm[0], gpu_mm[1], gpu_mm[2], gpu_mm[3], gpu_mm[4], gpu_mm[5]
        );
        println!("cpu_gpu_max_diff_mm:  {:.3}", max_diff_mm);
    }
    println!("wall_time_s:          {:.2}", sim_wall_s);

    if !summary.landed_rest || summary.any_non_finite || summary.settled_tilt_deg > 25.0 {
        std::process::exit(1);
    }
}

/// Set by the Ctrl-C / SIGTERM / console-close handler. The render loops poll it and finalize
/// the MP4 (moov atom) cleanly instead of dying with an unfinished recording.
static INTERRUPTED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

fn interrupted() -> bool {
    INTERRUPTED.load(std::sync::atomic::Ordering::SeqCst)
}

#[cfg(unix)]
fn install_interrupt_handler() {
    extern "C" fn on_signal(_sig: i32) {
        INTERRUPTED.store(true, std::sync::atomic::Ordering::SeqCst);
    }
    unsafe extern "C" {
        fn signal(sig: i32, handler: extern "C" fn(i32)) -> usize;
    }
    const SIGINT: i32 = 2;
    const SIGTERM: i32 = 15;
    // SAFETY: the handler only stores to a lock-free atomic, which is async-signal-safe.
    unsafe {
        signal(SIGINT, on_signal);
        signal(SIGTERM, on_signal);
    }
}

#[cfg(windows)]
fn install_interrupt_handler() {
    unsafe extern "system" fn on_ctrl(_ctrl_type: u32) -> i32 {
        INTERRUPTED.store(true, std::sync::atomic::Ordering::SeqCst);
        1 // handled: keep the process alive until the MP4 is finalized
    }
    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn SetConsoleCtrlHandler(
            handler: Option<unsafe extern "system" fn(u32) -> i32>,
            add: i32,
        ) -> i32;
    }
    // SAFETY: the handler only stores to a lock-free atomic.
    unsafe {
        SetConsoleCtrlHandler(Some(on_ctrl), 1);
    }
}

#[cfg(not(any(unix, windows)))]
fn install_interrupt_handler() {}

fn main() {
    let cfg = parse_cli();
    install_interrupt_handler();

    if cfg.headless_sim {
        run_headless_sim(&cfg);
        return;
    }

    if let Err(e) = find_ffmpeg() {
        eprintln!("{e}");
        std::process::exit(1);
    }

    std::fs::create_dir_all(&cfg.out_dir).unwrap_or_else(|e| {
        eprintln!("mkdir {}: {e}", cfg.out_dir.display());
        std::process::exit(1);
    });
    let frames_dir = cfg.out_dir.join("frames");
    std::fs::create_dir_all(&frames_dir).unwrap_or_else(|e| {
        eprintln!("mkdir frames: {e}");
        std::process::exit(1);
    });
    let timing_path = cfg.out_dir.join("capture_timing.txt");
    let mut timing_log = std::fs::File::create(&timing_path).unwrap_or_else(|e| {
        eprintln!("create {}: {e}", timing_path.display());
        std::process::exit(1);
    });
    let _ = writeln!(
        timing_log,
        "# lookdev_descent_live Step 10 6-DOF closed-loop capture
# site=({:.4},{:.4}) size={}x{} fps={:.2} warp={:?} legacy={}",
        cfg.site.0, cfg.site.1, cfg.width, cfg.height, cfg.capture_fps, cfg.warp, cfg.legacy_path
    );

    let capture_fps = cfg.capture_fps;
    let out_dir = cfg.out_dir.clone();
    let headless = cfg.headless;
    let save_closeup = cfg.save_closeup;

    let mut app = LiveApp {
        window: None,
        wgpu_surface: None,
        surface_config: None,
        cfg,
        frames_dir,
        saved_keyframes: std::collections::HashSet::new(),
        pending_keyframes: HashMap::new(),
        index: 0,
        session: None,
        pdi_sim: None,
        scour_accum: 0.0,
        footpad_imprint: 0.0,
        tvc_state: TvcState::default(),
        bell_thermal: BellThermalState::default(),
        rcs_pulse: RcsPulseState::default(),
        prev_omega_body: [0.0; 3],
        prev_sim_t_s: 0.0,
        cutoff_t_s: None,
        rest_hold_frames: 0,
        logged_settled_clearance: false,
        settled_pose_cache: None,
        saved_closeup_done: false,
        kf_threads: Vec::new(),
        frame_times_ms: Vec::new(),
        recorder: None,
        timing_log: Some(timing_log),
        wall_start: None,
        last_present: Instant::now(),
        min_frame_dt: Duration::from_secs_f64(1.0 / capture_fps.max(1.0)),
        finished: false,
        hold_until: None,
        adapter_name: String::new(),
        backend_name: String::new(),
        title_base: "Cislunar Step 10 6-DOF Live".into(),
        fatal: None,
    };

    if headless {
        while !app.is_done() {
            if interrupted() {
                eprintln!("interrupted (Ctrl-C/SIGTERM): finalizing MP4 after {} frames", app.index);
                break;
            }
            if let Err(e) = app.render_next() {
                eprintln!("headless render failed: {e}");
                app.finish_capture();
                std::process::exit(1);
            }
        }
        let _ = save_closeup;
        app.finish_capture();
        if let Some(err) = app.fatal {
            eprintln!("headless capture fatal: {err}");
            std::process::exit(1);
        }
        return;
    }

    let event_loop = EventLoop::new().expect("event loop");
    event_loop.set_control_flow(ControlFlow::Poll);
    eprintln!("opening window — live 6-DOF PDI -> Touchdown render+present+mp4 capture…");
    if let Err(e) = event_loop.run_app(&mut app) {
        eprintln!("window event loop ended with error: {e}");
        std::process::exit(2);
    }
    if let Some(err) = app.fatal {
        eprintln!("exiting with capture/render error: {err}");
        std::process::exit(1);
    }
    let mp4 = out_dir.join("descent_live.mp4");
    if mp4.is_file() {
        eprintln!("done — {}", mp4.display());
    }
}
