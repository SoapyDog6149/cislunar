//! Step 10 live descent player: bake continuous lookdev path, play in a window, record GIF.
//!
//! Telemetry (altitude, vertical rate, groundspeed, HAT, throttle) comes from the
//! interpolated lookdev descent path — not the 6-DOF sim. Values are burned into
//! every frame so the recording matches the on-screen overlay.

use std::num::NonZeroU32;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use gif::{Encoder, Frame, Repeat};
use render::{
    burn_telemetry, recommended_bake_frames, render_lookdev_frame, sample_descent, GraphicsBackend,
    LookdevRequest, QualityTier, TierSelection,
};
use softbuffer::{Context, Surface};
use winit::application::ApplicationHandler;
use winit::event::WindowEvent;
use winit::event_loop::{ActiveEventLoop, ControlFlow, EventLoop};
use winit::window::{Window, WindowId};

struct BakedFrame {
    rgba: Vec<u8>,
    width: u32,
    height: u32,
}

fn bake_frames(
    assets: &Path,
    out_dir: &Path,
    width: u32,
    height: u32,
    duration_s: f64,
    frame_count: usize,
) -> Result<(Vec<BakedFrame>, String, String), String> {
    std::fs::create_dir_all(out_dir).map_err(|e| format!("mkdir {out_dir:?}: {e}"))?;
    let frames_dir = out_dir.join("frames");
    std::fs::create_dir_all(&frames_dir).map_err(|e| format!("mkdir frames: {e}"))?;

    let mut frames = Vec::with_capacity(frame_count);
    let mut adapter_name = String::new();
    let mut backend_name = String::new();

    for i in 0..frame_count {
        let u = if frame_count == 1 {
            0.0
        } else {
            i as f64 / (frame_count - 1) as f64
        };
        let (view, pose, telem) = sample_descent(u, duration_s);
        eprintln!(
            "bake {:>2}/{frame_count} u={u:.3} alt={:.1}m view={} vspeed={:.1}",
            i + 1,
            telem.altitude_agl_m,
            telem.view_label,
            telem.vertical_rate_m_s
        );

        let req = LookdevRequest {
            assets_root: assets,
            out_png: None,
            width,
            height,
            backend: GraphicsBackend::Dx12,
            tier_selection: TierSelection::Manual,
            manual_tier: std::env::var("NOVA_LOOKDEV_TIER")
                .ok()
                .and_then(|s| QualityTier::parse(&s))
                .unwrap_or(QualityTier::Medium),
            terrain_stride: 1,
            view,
            camera_override: Some(pose),
        };

        let frame = render_lookdev_frame(req).map_err(|e| format!("render frame {i}: {e}"))?;
        if adapter_name.is_empty() {
            adapter_name = frame.adapter_name.clone();
            backend_name = frame.backend_name.clone();
            eprintln!(
                "adapter={} backend={} tier={}",
                adapter_name,
                backend_name,
                frame.settings.tier.as_str()
            );
        }

        let mut rgba = frame.rgba;
        burn_telemetry(&mut rgba, width, &telem);

        let png_path = frames_dir.join(format!("frame_{i:04}.png"));
        image::RgbaImage::from_raw(width, height, rgba.clone())
            .ok_or_else(|| "rgba size mismatch".to_string())?
            .save(&png_path)
            .map_err(|e| format!("save {png_path:?}: {e}"))?;

        frames.push(BakedFrame { rgba, width, height });
    }

    Ok((frames, adapter_name, backend_name))
}

fn write_gif(path: &Path, frames: &[BakedFrame], play_fps: f64) -> Result<(), String> {
    let file = std::fs::File::create(path).map_err(|e| format!("create gif: {e}"))?;
    let (w, h) = (frames[0].width, frames[0].height);
    let mut enc =
        Encoder::new(file, w as u16, h as u16, &[]).map_err(|e| format!("gif encoder: {e}"))?;
    enc.set_repeat(Repeat::Finite(1))
        .map_err(|e| format!("gif repeat: {e}"))?;
    let delay_cs = ((100.0 / play_fps).round() as u16).max(2);

    for (i, fr) in frames.iter().enumerate() {
        // gif crate wants owned Frame from RGB; convert RGBA -> RGB8 palette frame via rgba
        let mut rgba = fr.rgba.clone();
        // gif::Frame::from_rgba_speed needs mut buffer
        let mut frame = Frame::from_rgba_speed(w as u16, h as u16, &mut rgba, 10);
        frame.delay = delay_cs;
        enc.write_frame(&frame)
            .map_err(|e| format!("gif frame {i}: {e}"))?;
    }
    Ok(())
}

struct PlayerApp {
    window: Option<Arc<Window>>,
    context: Option<Context<Arc<Window>>>,
    surface: Option<Surface<Arc<Window>, Arc<Window>>>,
    frames: Vec<BakedFrame>,
    index: usize,
    last_present: Instant,
    frame_dt: Duration,
    finished: bool,
    title_base: String,
}

impl ApplicationHandler for PlayerApp {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.window.is_some() {
            return;
        }
        let attrs = Window::default_attributes()
            .with_title(self.title_base.clone())
            .with_inner_size(winit::dpi::PhysicalSize::new(
                self.frames[0].width,
                self.frames[0].height,
            ));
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
        self.present();
    }

    fn window_event(&mut self, event_loop: &ActiveEventLoop, _id: WindowId, event: WindowEvent) {
        match event {
            WindowEvent::CloseRequested => {
                event_loop.exit();
            }
            WindowEvent::RedrawRequested => {
                self.present();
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
        if self.finished {
            // Keep last frame up; exit shortly after.
            return;
        }
        if self.last_present.elapsed() >= self.frame_dt {
            if self.index + 1 < self.frames.len() {
                self.index += 1;
                self.last_present = Instant::now();
                if let Some(w) = &self.window {
                    let fr = &self.frames[self.index];
                    w.set_title(&format!(
                        "{}  [{}/{}]",
                        self.title_base,
                        self.index + 1,
                        self.frames.len()
                    ));
                    w.request_redraw();
                    let _ = fr;
                }
            } else {
                self.finished = true;
                eprintln!("playback complete");
                // Leave window open ~2s then exit.
                event_loop.set_control_flow(ControlFlow::WaitUntil(
                    Instant::now() + Duration::from_secs(2),
                ));
            }
        } else {
            let next = self.last_present + self.frame_dt;
            event_loop.set_control_flow(ControlFlow::WaitUntil(next));
        }
        if self.finished && self.last_present.elapsed() > Duration::from_secs(2) {
            event_loop.exit();
        }
    }
}

impl PlayerApp {
    fn present(&mut self) {
        let Some(window) = self.window.clone() else {
            return;
        };
        let Some(surface) = self.surface.as_mut() else {
            return;
        };
        let fr = &self.frames[self.index];
        let size = window.inner_size();
        let w = NonZeroU32::new(size.width.max(1)).unwrap();
        let h = NonZeroU32::new(size.height.max(1)).unwrap();
        surface.resize(w, h).expect("surface resize");
        let mut buffer = surface.buffer_mut().expect("buffer");
        // Nearest blit from baked frame into window buffer (0xXRGB softbuffer).
        let dw = size.width as usize;
        let dh = size.height as usize;
        let sw = fr.width as usize;
        let sh = fr.height as usize;
        for y in 0..dh {
            let sy = y * sh / dh;
            for x in 0..dw {
                let sx = x * sw / dw;
                let i = (sy * sw + sx) * 4;
                let r = fr.rgba[i] as u32;
                let g = fr.rgba[i + 1] as u32;
                let b = fr.rgba[i + 2] as u32;
                buffer[y * dw + x] = (r << 16) | (g << 8) | b;
            }
        }
        buffer.present().expect("present");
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
    let play_fps: f64 = args.next().and_then(|s| s.parse().ok()).unwrap_or(12.0);
    let frame_count = args
        .next()
        .and_then(|s| s.parse().ok())
        .unwrap_or_else(|| recommended_bake_frames(duration_s));

    eprintln!(
        "lookdev_descent_live: assets={} out={} duration={duration_s}s {}x{} bake_frames={frame_count} play_fps={play_fps}",
        assets.display(),
        out_dir.display(),
        width,
        height
    );

    let (frames, adapter, backend) =
        bake_frames(&assets, &out_dir, width, height, duration_s, frame_count)
            .unwrap_or_else(|e| {
                eprintln!("bake failed: {e}");
                std::process::exit(1);
            });

    let gif_path = out_dir.join("descent_live.gif");
    write_gif(&gif_path, &frames, play_fps).unwrap_or_else(|e| {
        eprintln!("gif record failed: {e}");
        std::process::exit(1);
    });
    let gif_len = std::fs::metadata(&gif_path).map(|m| m.len()).unwrap_or(0);
    eprintln!(
        "recorded {} ({} bytes) frames={} duration_play≈{:.1}s adapter={} backend={}",
        gif_path.display(),
        gif_len,
        frames.len(),
        frames.len() as f64 / play_fps,
        adapter,
        backend
    );

    let title = format!("Cislunar Step 10 live — {adapter} / {backend}");
    let mut app = PlayerApp {
        window: None,
        context: None,
        surface: None,
        frames,
        index: 0,
        last_present: Instant::now(),
        frame_dt: Duration::from_secs_f64(1.0 / play_fps.max(1.0)),
        finished: false,
        title_base: title,
    };

    let event_loop = EventLoop::new().expect("event loop");
    event_loop.set_control_flow(ControlFlow::Poll);
    eprintln!("opening window for live playback…");
    if let Err(e) = event_loop.run_app(&mut app) {
        eprintln!("window event loop ended with error: {e}");
        eprintln!(
            "recording still available at {} — window may be unavailable from this session",
            gif_path.display()
        );
        std::process::exit(2);
    }
}
