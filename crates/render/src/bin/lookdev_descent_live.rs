//! Step 10 live descent player: open a window, render each descent frame while
//! the window runs, present it, and pipe the same RGBA into ffmpeg for H.264 MP4.
//!
//! Capture is simultaneous with the on-screen window: there is no pre-bake of the
//! full sequence before the window opens. Telemetry (altitude, vertical rate,
//! groundspeed, HAT, throttle) comes from the interpolated lookdev descent path
//! — not the 6-DOF sim — and is burned into every frame so the MP4 matches the
//! overlay.
//!
//! Timing: the MP4 uses a fixed `capture_fps` (each produced frame is one MP4
//! frame). Wall-clock render can be slower than real time; when a frame takes
//! longer than `1/capture_fps`, the window still shows it as soon as it is
//! ready. See `capture_timing.txt` in the output directory.

use std::io::Write;
use std::num::NonZeroU32;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::Arc;
use std::time::{Duration, Instant};

use render::{
    burn_telemetry, recommended_bake_frames, sample_descent_at, DescentSite, GraphicsBackend,
    LookdevCameraPose, LookdevRequest, LookdevSession, LookdevView, QualityTier, TierSelection,
};
use softbuffer::{Context, Surface};
use winit::application::ApplicationHandler;
use winit::event::WindowEvent;
use winit::event_loop::{ActiveEventLoop, ControlFlow, EventLoop};
use winit::window::{Window, WindowId};

struct Mp4Recorder {
    child: Child,
    path: PathBuf,
    width: u32,
    height: u32,
    frames_written: usize,
    stderr_log: PathBuf,
}

impl Mp4Recorder {
    fn start(out_dir: &Path, width: u32, height: u32, fps: f64) -> Result<Self, String> {
        // libx264 yuv420p needs even dimensions.
        if width % 2 != 0 || height % 2 != 0 {
            return Err(format!(
                "MP4 capture needs even width/height for yuv420p, got {width}x{height}"
            ));
        }
        let path = out_dir.join("descent_live.mp4");
        let ffmpeg = find_ffmpeg()?;
        let stderr_log = std::fs::File::create(out_dir.join("ffmpeg_stderr.log"))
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
                path.to_str().ok_or_else(|| "mp4 path is not UTF-8".to_string())?,
            ])
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            // Log to a file, not a pipe. A piped stderr that nobody reads fills
            // its buffer, ffmpeg blocks writing to it, and finish()'s wait() then
            // deadlocks (seen on Windows after the last frame).
            .stderr(Stdio::from(stderr_log))
            .spawn()
            .map_err(|e| {
                format!(
                    "spawn ffmpeg ({}): {e}. Install ffmpeg and ensure it is on PATH.",
                    ffmpeg.display()
                )
            })?;
        // Ensure stdin is present.
        let _ = child
            .stdin
            .as_mut()
            .ok_or_else(|| "ffmpeg stdin missing".to_string())?;
        eprintln!(
            "mp4 recorder: {} via {} ({}x{} @ {:.3} fps, fixed-fps timeline)",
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
            stderr_log: out_dir.join("ffmpeg_stderr.log"),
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
        stdin
            .write_all(rgba)
            .map_err(|e| format!("ffmpeg write frame {}: {e}", self.frames_written))?;
        self.frames_written += 1;
        Ok(())
    }

    fn finish(mut self) -> Result<(PathBuf, u64, usize), String> {
        // Close stdin so ffmpeg drains and finalizes the MP4.
        drop(self.child.stdin.take());
        let status = self
            .child
            .wait()
            .map_err(|e| format!("wait ffmpeg: {e}"))?;
        if !status.success() {
            let mut err = String::new();
            let _ = std::fs::read_to_string(&self.stderr_log).map(|s| err = s);
            let tail = if err.len() > 2000 {
                &err[err.len() - 2000..]
            } else {
                err.as_str()
            };
            return Err(format!(
                "ffmpeg exited {:?}; stderr tail:\n{tail}",
                status.code()
            ));
        }
        let len = std::fs::metadata(&self.path)
            .map(|m| m.len())
            .unwrap_or(0);
        Ok((self.path, len, self.frames_written))
    }
}

fn find_ffmpeg() -> Result<PathBuf, String> {
    // Prefer PATH. On Windows also probe common install locations.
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
            v.push(PathBuf::from(
                r"C:\ffmpeg\bin\ffmpeg.exe",
            ));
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

fn present_rgba(
    window: &Window,
    surface: &mut Surface<Arc<Window>, Arc<Window>>,
    rgba: &[u8],
    src_w: u32,
    src_h: u32,
) {
    let size = window.inner_size();
    let w = NonZeroU32::new(size.width.max(1)).unwrap();
    let h = NonZeroU32::new(size.height.max(1)).unwrap();
    surface.resize(w, h).expect("surface resize");
    let mut buffer = surface.buffer_mut().expect("buffer");
    let dw = size.width as usize;
    let dh = size.height as usize;
    let sw = src_w as usize;
    let sh = src_h as usize;
    for y in 0..dh {
        let sy = y * sh / dh;
        for x in 0..dw {
            let sx = x * sw / dw;
            let i = (sy * sw + sx) * 4;
            let r = rgba[i] as u32;
            let g = rgba[i + 1] as u32;
            let b = rgba[i + 2] as u32;
            buffer[y * dw + x] = (r << 16) | (g << 8) | b;
        }
    }
    buffer.present().expect("present");
}

struct LiveApp {
    window: Option<Arc<Window>>,
    context: Option<Context<Arc<Window>>>,
    surface: Option<Surface<Arc<Window>, Arc<Window>>>,
    assets: PathBuf,
    out_dir: PathBuf,
    frames_dir: PathBuf,
    width: u32,
    height: u32,
    duration_s: f64,
    frame_count: usize,
    capture_fps: f64,
    index: usize,
    session: Option<LookdevSession>,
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
    fn ensure_recorder(&mut self) -> Result<(), String> {
        if self.recorder.is_some() {
            return Ok(());
        }
        self.recorder = Some(Mp4Recorder::start(
            &self.out_dir,
            self.width,
            self.height,
            self.capture_fps,
        )?);
        Ok(())
    }

    fn render_next(&mut self) -> Result<(), String> {
        self.ensure_recorder()?;
        let i = self.index;
        let u = if self.frame_count == 1 {
            0.0
        } else {
            i as f64 / (self.frame_count - 1) as f64
        };
        let manual_tier_pre = std::env::var("NOVA_LOOKDEV_TIER")
            .ok()
            .and_then(|s| QualityTier::parse(&s))
            .unwrap_or(QualityTier::Medium);
        if self.session.is_none() {
            let t_init = Instant::now();
            let sess = LookdevSession::new(
                &self.assets,
                GraphicsBackend::Dx12,
                TierSelection::Manual,
                manual_tier_pre,
            )
            .map_err(|e| format!("init LookdevSession: {e}"))?;
            eprintln!(
                "persistent LookdevSession ready in {:.1} ms (reused across all {} frames)",
                t_init.elapsed().as_secs_f64() * 1000.0,
                self.frame_count
            );
            self.session = Some(sess);
        }
        let site = if let Some((lat, lon)) = parse_site_env() {
            let gh = self.session.as_ref().unwrap().sample_ground_h_m(lat, lon);
            DescentSite { lat_deg: lat, lon_east_deg: lon, ground_h_m: gh }
        } else {
            let mut s = DescentSite { lat_deg: 7.5, lon_east_deg: -58.9, ground_h_m: -1_765.0 };
            s.ground_h_m = self.session.as_ref().unwrap().sample_ground_h_m(s.lat_deg, s.lon_east_deg);
            s
        };
        let (view, pose, telem) = sample_descent_at(u, self.duration_s, site);
        let t0 = Instant::now();
        eprintln!(
            "live {:>2}/{} u={u:.3} alt={:.1}m view={} vspeed={:.1}",
            i + 1,
            self.frame_count,
            telem.altitude_agl_m,
            telem.view_label,
            telem.vertical_rate_m_s
        );

        let manual_tier = std::env::var("NOVA_LOOKDEV_TIER")
            .ok()
            .and_then(|s| QualityTier::parse(&s))
            .unwrap_or(QualityTier::Medium);
        if self.session.is_none() {
            let t_init = Instant::now();
            let sess = LookdevSession::new(
                &self.assets,
                GraphicsBackend::Dx12,
                TierSelection::Manual,
                manual_tier,
            )
            .map_err(|e| format!("init LookdevSession: {e}"))?;
            eprintln!(
                "persistent LookdevSession ready in {:.1} ms (reused across all {} frames)",
                t_init.elapsed().as_secs_f64() * 1000.0,
                self.frame_count
            );
            self.session = Some(sess);
        }
        let req = LookdevRequest {
            assets_root: &self.assets,
            out_png: None,
            width: self.width,
            height: self.height,
            backend: GraphicsBackend::Dx12,
            tier_selection: TierSelection::Manual,
            manual_tier,
            terrain_stride: 1,
            view,
            camera_override: Some(pose),
        };

        let frame = self
            .session
            .as_mut()
            .unwrap()
            .render_frame(req)
            .map_err(|e| format!("render frame {i}: {e}"))?;
        if self.adapter_name.is_empty() {
            self.adapter_name = frame.adapter_name.clone();
            self.backend_name = frame.backend_name.clone();
            self.title_base = format!(
                "Cislunar Step 10 live — {} / {}",
                self.adapter_name, self.backend_name
            );
            eprintln!(
                "adapter={} backend={} tier={}",
                self.adapter_name,
                self.backend_name,
                frame.settings.tier.as_str()
            );
            if let Some(w) = &self.window {
                w.set_title(&self.title_base);
            }
        }

        let mut rgba = frame.rgba;
        burn_telemetry(&mut rgba, self.width, &telem);
        let render_ms = t0.elapsed().as_secs_f64() * 1000.0;
        self.frame_times_ms.push(render_ms);

        // Present the same pixels the MP4 will contain.
        if let (Some(window), Some(surface)) = (self.window.clone(), self.surface.as_mut()) {
            present_rgba(&window, surface, &rgba, self.width, self.height);
            window.set_title(&format!(
                "{}  [{}/{}]",
                self.title_base,
                i + 1,
                self.frame_count
            ));
        }

        let png_path = self.frames_dir.join(format!("frame_{i:04}.png"));
        image::RgbaImage::from_raw(self.width, self.height, rgba.clone())
            .ok_or_else(|| "rgba size mismatch".to_string())?
            .save(&png_path)
            .map_err(|e| format!("save {png_path:?}: {e}"))?;

        self.recorder
            .as_mut()
            .ok_or_else(|| "recorder missing".to_string())?
            .write_rgba(&rgba)?;

        let wall_s = self
            .wall_start
            .get_or_insert_with(Instant::now)
            .elapsed()
            .as_secs_f64();
        if let Some(log) = self.timing_log.as_mut() {
            let _ = writeln!(
                log,
                "frame={i} u={u:.6} wall_s={wall_s:.3} render_ms={render_ms:.1} alt_m={:.2} vrate={:.2} gs={:.2} hat_m={:.2} throttle={:.3} view={}",
                telem.altitude_agl_m,
                telem.vertical_rate_m_s,
                telem.groundspeed_m_s,
                telem.lander_hat_m,
                telem.throttle,
                telem.view_label
            );
        }

        self.index += 1;
        self.last_present = Instant::now();
        Ok(())
    }

    fn finish_capture(&mut self) {
        if let Some(rec) = self.recorder.take() {
            match rec.finish() {
                Ok((path, len, n)) => {
                    let play_s = n as f64 / self.capture_fps.max(1e-6);
                    let wall_s = self
                        .wall_start
                        .map(|t| t.elapsed().as_secs_f64())
                        .unwrap_or(0.0);
                    eprintln!(
                        "recorded {} ({} bytes) frames={n} mp4_timeline≈{play_s:.1}s wall_render≈{wall_s:.1}s capture_fps={:.3} (fixed-fps; not claimed real-time)",
                        path.display(),
                        len,
                        self.capture_fps
                    );
                    if wall_s > play_s * 1.05 {
                        eprintln!(
                            "note: wall-clock render ({wall_s:.1}s) slower than MP4 timeline ({play_s:.1}s); window showed frames as produced"
                        );
                    }
                }
                Err(e) => {
                    eprintln!("mp4 finalize failed: {e}");
                    self.fatal = Some(e);
                }
            }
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
        if let Some(mut log) = self.timing_log.take() {
            let _ = writeln!(
                log,
                "# done frames={} capture_fps={:.3} duration_path_s={:.3}",
                self.frame_count, self.capture_fps, self.duration_s
            );
            let _ = log.flush();
        }
        self.finished = true;
        self.hold_until = Some(Instant::now() + Duration::from_secs(2));
        eprintln!("live capture complete — holding window ~2s");
    }
}

impl ApplicationHandler for LiveApp {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.window.is_some() {
            return;
        }
        let attrs = Window::default_attributes()
            .with_title(self.title_base.clone())
            .with_inner_size(winit::dpi::PhysicalSize::new(self.width, self.height));
        let window = Arc::new(
            event_loop
                .create_window(attrs)
                .expect("create window"),
        );
        let context = Context::new(window.clone()).expect("softbuffer context");
        let surface = Surface::new(&context, window.clone()).expect("softbuffer surface");
        self.window = Some(window);
        self.context = Some(context);
        self.surface = Some(surface);
        self.last_present = Instant::now();
        // Start ffmpeg as soon as the window exists so capture runs with the UI.
        if let Err(e) = self.ensure_recorder() {
            eprintln!("mp4 recorder failed: {e}");
            self.fatal = Some(e);
            event_loop.exit();
            return;
        }
        // Kick the first frame on the next about_to_wait.
        event_loop.set_control_flow(ControlFlow::Poll);
    }

    fn window_event(&mut self, event_loop: &ActiveEventLoop, _id: WindowId, event: WindowEvent) {
        match event {
            WindowEvent::CloseRequested => {
                if !self.finished {
                    // Best-effort finalize if the user closes mid-run.
                    self.finish_capture();
                }
                event_loop.exit();
            }
            WindowEvent::RedrawRequested => {
                // Redraws are driven after each newly rendered frame; nothing else to do.
            }
            WindowEvent::Resized(_) => {
                if let Some(w) = &self.window {
                    w.request_redraw();
                }
            }
            _ => {}
        }
    }

    fn about_to_wait(&mut self, event_loop: &ActiveEventLoop) {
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

        // Pace only when rendering is faster than capture_fps; never delay showing
        // a frame that took longer than the interval.
        if self.index > 0 && self.last_present.elapsed() < self.min_frame_dt {
            event_loop.set_control_flow(ControlFlow::WaitUntil(
                self.last_present + self.min_frame_dt,
            ));
            return;
        }

        if self.index >= self.frame_count {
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
                // Still try to finalize any partial MP4.
                self.finish_capture();
                event_loop.exit();
            }
        }
    }
}


fn parse_site_env() -> Option<(f64, f64)> {
    let raw = std::env::var("NOVA_DESCENT_SITE").ok()?;
    let mut parts = raw.split(',');
    let lat: f64 = parts.next()?.trim().parse().ok()?;
    let lon: f64 = parts.next()?.trim().parse().ok()?;
    Some((lat, lon))
}

fn build_closeup_pose(site: DescentSite) -> LookdevCameraPose {
    let lat = site.lat_deg.to_radians();
    let lon = site.lon_east_deg.to_radians();
    let dir = [lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()];
    let r = 1_737_400.0 + site.ground_h_m;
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
    let slen = (side_raw[0] * side_raw[0] + side_raw[1] * side_raw[1] + side_raw[2] * side_raw[2]).sqrt().max(1e-9);
    let side = [side_raw[0] / slen, side_raw[1] / slen, side_raw[2] / slen];
    let sun_dir = [
        (dir[0] * elev.sin() + side[0] * elev.cos()) as f32,
        (dir[1] * elev.sin() + side[1] * elev.cos()) as f32,
        (dir[2] * elev.sin() + side[2] * elev.cos()) as f32,
    ];
    LookdevCameraPose {
        eye: glam::DVec3::from_array(eye),
        target: glam::DVec3::from_array(target),
        z_near: 0.15,
        fovy_deg: 36.0,
        sun_dir: Some(glam::Vec3::from_array(sun_dir)),
        ambient: Some(0.0083),
        exposure: Some(render::vfx::unified_surface_exposure(elev as f32)),
    }
}

fn main() {
    let mut args = std::env::args().skip(1);
    let assets = args
        .next()
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("assets"));
    let out_dir = args
        .next()
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("step10_live"));
    let duration_s: f64 = args
        .next()
        .and_then(|s| s.parse().ok())
        .unwrap_or(36.0);
    let width: u32 = args.next().and_then(|s| s.parse().ok()).unwrap_or(1280);
    let height: u32 = args.next().and_then(|s| s.parse().ok()).unwrap_or(720);
    let capture_fps: f64 = args.next().and_then(|s| s.parse().ok()).unwrap_or(12.0);
    let frame_count = args
        .next()
        .and_then(|s| s.parse().ok())
        .unwrap_or_else(|| recommended_bake_frames(duration_s));

    // Fail fast before opening a window if ffmpeg is missing.
    if let Err(e) = find_ffmpeg() {
        eprintln!("{e}");
        std::process::exit(1);
    }

    std::fs::create_dir_all(&out_dir).unwrap_or_else(|e| {
        eprintln!("mkdir {}: {e}", out_dir.display());
        std::process::exit(1);
    });
    let frames_dir = out_dir.join("frames");
    std::fs::create_dir_all(&frames_dir).unwrap_or_else(|e| {
        eprintln!("mkdir frames: {e}");
        std::process::exit(1);
    });
    let timing_path = out_dir.join("capture_timing.txt");
    let mut timing_log = std::fs::File::create(&timing_path).unwrap_or_else(|e| {
        eprintln!("create {}: {e}", timing_path.display());
        std::process::exit(1);
    });
    let _ = writeln!(
        timing_log,
        "# lookdev_descent_live simultaneous window+mp4 capture\n# mp4 uses fixed capture_fps; wall times are render wall-clock\n# capture_fps={capture_fps:.6} duration_path_s={duration_s:.3} frames={frame_count} size={width}x{height}"
    );

    eprintln!(
        "lookdev_descent_live: assets={} out={} duration={duration_s}s {}x{} frames={frame_count} capture_fps={capture_fps} (simultaneous window+mp4)",
        assets.display(),
        out_dir.display(),
        width,
        height
    );

    let mut app = LiveApp {
        window: None,
        context: None,
        surface: None,
        assets,
        out_dir: out_dir.clone(),
        frames_dir,
        width,
        height,
        duration_s,
        frame_count,
        capture_fps,
        index: 0,
        session: None,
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
        title_base: "Cislunar Step 10 live".into(),
        fatal: None,
    };

    if std::env::var("NOVA_DESCENT_HEADLESS").as_deref() == Ok("1") {
        for _ in 0..app.frame_count {
            if let Err(e) = app.render_next() {
                eprintln!("headless render failed: {e}");
                app.finish_capture();
                std::process::exit(1);
            }
        }
        if std::env::var("NOVA_DESCENT_CLOSEUP").as_deref() == Ok("1") {
            if let Some(sess) = app.session.as_mut() {
                let site = if let Some((lat, lon)) = parse_site_env() {
                    DescentSite { lat_deg: lat, lon_east_deg: lon, ground_h_m: sess.sample_ground_h_m(lat, lon) }
                } else {
                    let mut s = DescentSite { lat_deg: 7.5, lon_east_deg: -58.9, ground_h_m: -1_765.0 };
                    s.ground_h_m = sess.sample_ground_h_m(s.lat_deg, s.lon_east_deg);
                    s
                };
                let pose = build_closeup_pose(site);
                let manual_tier = std::env::var("NOVA_LOOKDEV_TIER")
                    .ok()
                    .and_then(|s| QualityTier::parse(&s))
                    .unwrap_or(QualityTier::Medium);
                let req = LookdevRequest {
                    assets_root: &app.assets,
                    out_png: None,
                    width: app.width,
                    height: app.height,
                    backend: GraphicsBackend::Dx12,
                    tier_selection: TierSelection::Manual,
                    manual_tier,
                    terrain_stride: 1,
                    view: LookdevView::FootpadCloseup,
                    camera_override: Some(pose),
                };
                match sess.render_frame(req) {
                    Ok(frame) => {
                        let p = app.frames_dir.join("footpad_closeup.png");
                        image::RgbaImage::from_raw(app.width, app.height, frame.rgba)
                            .expect("closeup rgba")
                            .save(&p)
                            .expect("save footpad_closeup.png");
                        eprintln!("saved footpad closeup -> {}", p.display());
                    }
                    Err(e) => eprintln!("footpad closeup failed: {e}"),
                }
            }
        }
        app.finish_capture();
        if let Some(err) = app.fatal {
            eprintln!("headless capture fatal: {err}");
            std::process::exit(1);
        }
        return;
    }

    let event_loop = EventLoop::new().expect("event loop");
    event_loop.set_control_flow(ControlFlow::Poll);
    eprintln!("opening window — render+present+mp4 capture run together…");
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
