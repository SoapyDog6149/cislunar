//! Phase 12 Stage 1 Captures:
//! 1. Replay Bar & Incident Forensics (T-10 s pre-crash scrub with event markers & telemetry)
//! 2. 3D Virtual Cockpit (C) sharpened exterior window + quantitative terrain gradient audit
//! 3. Cold/warm LookdevSession PSO init timing helper (--pso-only)

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::time::Instant;

use egui::{Context, FontDefinitions, RawInput, Rect, TextureId, TexturesDelta, pos2, vec2};
use glam::DVec3;
use image::{ImageBuffer, Rgba};

use ui::contracts::QualityTier;
use std::time::Duration;
use sim::systems::RealismPreset;
use ui::contracts::LoaderHandle;
use ui::flight::RealScenarioLoader;
use ui::live_settings::LiveSimSettings;
use ui::mock::{default_scenario, default_vehicle};
use ui::screens::hud::{self, HudState};

fn composite_over(dst: &mut [u8], src: [u8; 4]) {
    let a = src[3] as u32;
    if a == 0 { return; }
    if a == 255 {
        dst.copy_from_slice(&src);
        return;
    }
    let inv = 255 - a;
    for c in 0..3 {
        dst[c] = ((src[c] as u32 * a + dst[c] as u32 * inv + 127) / 255) as u8;
    }
    dst[3] = 255;
}

fn rasterize_egui(
    ctx: &Context,
    textures: &mut HashMap<TextureId, (usize, usize, Vec<u8>)>,
    phys_w: u32,
    phys_h: u32,
    ppp: f32,
    mut build_ui: impl FnMut(&Context, &mut egui::Ui),
) -> ImageBuffer<Rgba<u8>, Vec<u8>> {
    let raw_input = RawInput {
        screen_rect: Some(Rect::from_min_size(
            pos2(0.0, 0.0),
            vec2(phys_w as f32 / ppp, phys_h as f32 / ppp),
        )),
        ..Default::default()
    };
    let full = ctx.run(raw_input, |ctx| {
        egui::CentralPanel::default()
            .frame(egui::Frame::NONE.fill(egui::Color32::from_rgb(8, 10, 14)))
            .show(ctx, |ui| build_ui(ctx, ui));
    });
    apply_tex_delta(textures, &full.textures_delta);
    let primitives = ctx.tessellate(full.shapes, ppp);
    let mut img = ImageBuffer::from_pixel(phys_w, phys_h, Rgba([8, 10, 14, 255]));
    let w_i = phys_w as i32;
    let h_i = phys_h as i32;
    for prim in primitives {
        let egui::epaint::Primitive::Mesh(mesh) = prim.primitive else { continue };
        let clip = prim.clip_rect;
        let cx0 = (clip.min.x * ppp).floor().max(0.0) as i32;
        let cy0 = (clip.min.y * ppp).floor().max(0.0) as i32;
        let cx1 = (clip.max.x * ppp).ceil().min(phys_w as f32) as i32;
        let cy1 = (clip.max.y * ppp).ceil().min(phys_h as f32) as i32;
        let tex = textures.get(&mesh.texture_id);
        for tri in mesh.indices.chunks_exact(3) {
            let v0 = &mesh.vertices[tri[0] as usize];
            let v1 = &mesh.vertices[tri[1] as usize];
            let v2 = &mesh.vertices[tri[2] as usize];
            let x0 = v0.pos.x * ppp; let y0 = v0.pos.y * ppp;
            let x1 = v1.pos.x * ppp; let y1 = v1.pos.y * ppp;
            let x2 = v2.pos.x * ppp; let y2 = v2.pos.y * ppp;
            let area = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0);
            if area.abs() < 1e-4 { continue; }
            let inv_area = 1.0 / area;
            let min_x = x0.min(x1).min(x2).floor().max(cx0 as f32) as i32;
            let max_x = x0.max(x1).max(x2).ceil().min((cx1 - 1) as f32) as i32;
            let min_y = y0.min(y1).min(y2).floor().max(cy0 as f32) as i32;
            let max_y = y0.max(y1).max(y2).ceil().min((cy1 - 1) as f32) as i32;
            for py in min_y..=max_y {
                if py < 0 || py >= h_i { continue; }
                let fy = py as f32 + 0.5;
                for px in min_x..=max_x {
                    if px < 0 || px >= w_i { continue; }
                    let fx = px as f32 + 0.5;
                    let w0 = ((x1 - fx) * (y2 - fy) - (y1 - fy) * (x2 - fx)) * inv_area;
                    let w1 = ((x2 - fx) * (y0 - fy) - (y2 - fy) * (x0 - fx)) * inv_area;
                    let w2 = 1.0 - w0 - w1;
                    if w0 < -1e-4 || w1 < -1e-4 || w2 < -1e-4 { continue; }
                    let c0 = v0.color.to_array(); let c1 = v1.color.to_array(); let c2 = v2.color.to_array();
                    let mut rgba = [
                        (c0[0] as f32 * w0 + c1[0] as f32 * w1 + c2[0] as f32 * w2).clamp(0.0, 255.0) as u8,
                        (c0[1] as f32 * w0 + c1[1] as f32 * w1 + c2[1] as f32 * w2).clamp(0.0, 255.0) as u8,
                        (c0[2] as f32 * w0 + c1[2] as f32 * w1 + c2[2] as f32 * w2).clamp(0.0, 255.0) as u8,
                        (c0[3] as f32 * w0 + c1[3] as f32 * w1 + c2[3] as f32 * w2).clamp(0.0, 255.0) as u8,
                    ];
                    if let Some((tw, th, tdata)) = tex {
                        let u = (v0.uv.x * w0 + v1.uv.x * w1 + v2.uv.x * w2).clamp(0.0, 1.0);
                        let v = (v0.uv.y * w0 + v1.uv.y * w1 + v2.uv.y * w2).clamp(0.0, 1.0);
                        let tx = ((u * (*tw as f32)).floor() as usize).min(tw.saturating_sub(1));
                        let ty = ((v * (*th as f32)).floor() as usize).min(th.saturating_sub(1));
                        let off = (ty * *tw + tx) * 4;
                        for c in 0..4 {
                            rgba[c] = ((rgba[c] as u32 * tdata[off + c] as u32 + 127) / 255) as u8;
                        }
                    }
                    let dst = img.get_pixel_mut(px as u32, py as u32);
                    composite_over(&mut dst.0, rgba);
                }
            }
        }
    }
    img
}

fn apply_tex_delta(textures: &mut HashMap<TextureId, (usize, usize, Vec<u8>)>, delta: &TexturesDelta) {
    for (id, img_delta) in &delta.set {
        let (w, h, pixels) = match &img_delta.image {
            egui::ImageData::Color(c) => {
                let mut v = Vec::with_capacity(c.pixels.len() * 4);
                for p in &c.pixels { v.extend_from_slice(&p.to_array()); }
                (c.size[0], c.size[1], v)
            }
            egui::ImageData::Font(f) => {
                let mut v = Vec::with_capacity(f.pixels.len() * 4);
                for p in f.srgba_pixels(None) { v.extend_from_slice(&p.to_array()); }
                (f.size[0], f.size[1], v)
            }
        };
        if let Some(pos) = img_delta.pos {
            if let Some((tw, _th, dst)) = textures.get_mut(id) {
                for y in 0..h {
                    let row_dst = ((pos[1] + y) * *tw + pos[0]) * 4;
                    let row_src = y * w * 4;
                    dst[row_dst..row_dst + w * 4].copy_from_slice(&pixels[row_src..row_src + w * 4]);
                }
            }
        } else {
            textures.insert(*id, (w, h, pixels));
        }
    }
    for id in &delta.free {
        textures.remove(id);
    }
}

fn compute_window_gradient(img: &ImageBuffer<Rgba<u8>, Vec<u8>>) -> (f64, f64) {
    // Central IVA cockpit exterior window region (upper-center third of 1920x1080)
    let x0 = (img.width() as f64 * 0.30) as u32;
    let x1 = (img.width() as f64 * 0.70) as u32;
    let y0 = (img.height() as f64 * 0.14) as u32;
    let y1 = (img.height() as f64 * 0.48) as u32;
    let mut sum_dx = 0.0_f64;
    let mut sum_dy = 0.0_f64;
    let mut n = 0u64;
    let lum = |p: &Rgba<u8>| 0.2126 * p[0] as f64 + 0.7152 * p[1] as f64 + 0.0722 * p[2] as f64;
    for y in y0..(y1.saturating_sub(1)) {
        for x in x0..(x1.saturating_sub(1)) {
            let l00 = lum(img.get_pixel(x, y));
            let l10 = lum(img.get_pixel(x + 1, y));
            let l01 = lum(img.get_pixel(x, y + 1));
            sum_dx += (l10 - l00).abs();
            sum_dy += (l01 - l00).abs();
            n += 1;
        }
    }
    (sum_dx / n.max(1) as f64, sum_dy / n.max(1) as f64)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let pso_only = args.iter().any(|a| a == "--pso-only");
    let out_dir = args
        .windows(2)
        .find(|w| w[0] == "--out-dir")
        .map(|w| PathBuf::from(&w[1]))
        .unwrap_or_else(|| PathBuf::from("logs/phase12_stage1_captures"));

    let assets_root = Path::new("assets").to_path_buf();
    if pso_only {
        let t_init = Instant::now();
        let _sess = render::LookdevSession::new(
            &assets_root,
            render::GraphicsBackend::default(),
            render::TierSelection::Manual,
            render::QualityTier::High,
        )
        .expect("LookdevSession::new");
        let init_ms = t_init.elapsed().as_secs_f64() * 1e3;
        println!("LOOKDEV_SESSION_INIT_MS={init_ms:.1}");
        return;
    }

    let mut scenario = default_scenario();
    let vehicle = default_vehicle();
    let mut live_settings = LiveSimSettings::default();
    live_settings.quality_tier = QualityTier::High;
    live_settings.virtual_cockpit_override = true;

    let t_init = Instant::now();
    let mut loader = RealScenarioLoader::default();
    loader.start_with_craft_and_realism(
        &scenario,
        "nova_c_im3",
        QualityTier::High,
        RealismPreset::Realistic,
        1920,
        1080,
    );
    loop {
        loader.tick(1.0 / 60.0);
        if loader.progress().finished {
            break;
        }
        std::thread::sleep(Duration::from_millis(25));
    }
    let mut flight = *loader.take_ready_flight().expect("live flight session");
    let init_ms = t_init.elapsed().as_secs_f64() * 1e3;
    println!("LOOKDEV_SESSION_INIT_MS={init_ms:.1}");

    std::fs::create_dir_all(&out_dir).expect("create out_dir");
    let ctx = Context::default();
    ctx.set_fonts(FontDefinitions::default());
    let mut textures: HashMap<TextureId, (usize, usize, Vec<u8>)> = HashMap::new();
    let phys_w = 1920u32;
    let phys_h = 1080u32;
    let ppp = 1.25_f32;
    let mut viewport_tex: Option<egui::TextureHandle> = None;

    // Step to ~2.36 km HAT oblique descent view
    for _ in 0..80 {
        flight.sim.advance_sim_s(0.05);
    }

    // 1) Replay Bar & T-10 s Incident Forensics Capture
    {
        flight.hide_exterior_mesh = false;
        flight.render_current_frame_now();
        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.replay.jump_to_incident_forensics("nova_c_im3");
        // Scrub slightly forward to T-3s after valve/EDAC fault so pintle vs microswitch mismatch is clearly visible
        if let Some(ref rf) = hud_state.replay.replay {
            let t_fault = (rf.duration_s - 3.0).max(0.0);
            hud_state.replay.scrub_to(t_fault);
        }
        let img = rasterize_egui(&ctx, &mut textures, phys_w, phys_h, ppp, |ctx, ui| {
            let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
        });
        let p = out_dir.join("01_replay_bar_forensics_t10s_1080p.png");
        img.save(&p).expect("save replay capture");
        println!("SAVED {}", p.display());
    }

    // 2) 3D Virtual Cockpit (C) Sharpened Exterior Window Capture + Gradient Metric
    {
        let cur_pos = DVec3::from_array(flight.current_telem().pos_mci);
        let up = cur_pos.normalize();
        let east = DVec3::Y.cross(up).normalize();
        flight.camera.user_override = true;
        flight.camera.distance_m = 16.0;
        let _ = (east, &mut scenario);
        flight.hide_exterior_mesh = true;
        flight.render_current_frame_now();
        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.cockpit.active = true;
        hud_state.cockpit.last_action = "PHASE 12 IVA SHARP WINDOW".to_owned();
        let img = rasterize_egui(&ctx, &mut textures, phys_w, phys_h, ppp, |ctx, ui| {
            let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
        });
        let (dx, dy) = compute_window_gradient(&img);
        let p = out_dir.join("02_virtual_cockpit_sharp_window_1080p.png");
        img.save(&p).expect("save cockpit capture");
        println!("COCKPIT_WINDOW_GRADIENT dx={dx:.3} dy={dy:.3} saved={}", p.display());
        flight.hide_exterior_mesh = false;
    }
}
