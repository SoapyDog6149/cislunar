//! Headless 1920x1080 (125% DPI / 1536x864 logical) Phase 4F Run 2 zTheme Cockpit & Pause Modal capture tool.
//!
//! Runs the real `ui::screens::hud::show` egui layout over a real `LiveFlightSession` (with optional
//! high-tier 1920x1080 3D backdrop PNG) and rasterizes every egui `ClippedPrimitive` into crisp PNGs:
//!   - `07a_ztheme_cockpit_1080p.png`
//!   - `07b_pause_revert_flight_1080p.png`

use std::collections::HashMap;
use std::path::PathBuf;

use egui::{ClippedPrimitive, Color32, Context, Pos2, RawInput, Rect, TextureId, Vec2};
use ui::contracts::{LoaderHandle, QualityTier};
use ui::flight::{RcahHoldMode, RealScenarioLoader, VelRefFrame};
use ui::live_settings::LiveSimSettings;
use ui::mock::{default_scenario, default_vehicle};
use ui::screens::hud::{self, HudState, PauseSubView};
use ui::theme;

struct TexImage {
    w: usize,
    h: usize,
    rgba: Vec<u8>,
}

impl TexImage {
    fn from_image_data(data: &egui::ImageData) -> Self {
        match data {
            egui::ImageData::Color(c) => {
                let mut rgba = Vec::with_capacity(c.pixels.len() * 4);
                for p in &c.pixels {
                    rgba.extend_from_slice(&p.to_array());
                }
                Self {
                    w: c.size[0],
                    h: c.size[1],
                    rgba,
                }
            }
            egui::ImageData::Font(f) => {
                let mut rgba = Vec::with_capacity(f.pixels.len() * 4);
                for c in f.srgba_pixels(None) {
                    rgba.extend_from_slice(&c.to_array());
                }
                Self {
                    w: f.size[0],
                    h: f.size[1],
                    rgba,
                }
            }
        }
    }

    fn apply_patch(&mut self, pos: [usize; 2], patch: &TexImage) {
        for py in 0..patch.h {
            let dy = pos[1] + py;
            if dy >= self.h {
                continue;
            }
            for px in 0..patch.w {
                let dx = pos[0] + px;
                if dx >= self.w {
                    continue;
                }
                let si = (py * patch.w + px) * 4;
                let di = (dy * self.w + dx) * 4;
                self.rgba[di..di + 4].copy_from_slice(&patch.rgba[si..si + 4]);
            }
        }
    }

    fn sample_bilinear(&self, u: f32, v: f32) -> [f32; 4] {
        if self.w == 0 || self.h == 0 {
            return [1.0, 1.0, 1.0, 1.0];
        }
        let fx = (u * self.w as f32 - 0.5).clamp(0.0, (self.w - 1) as f32);
        let fy = (v * self.h as f32 - 0.5).clamp(0.0, (self.h - 1) as f32);
        let x0 = fx.floor() as usize;
        let y0 = fy.floor() as usize;
        let x1 = (x0 + 1).min(self.w - 1);
        let y1 = (y0 + 1).min(self.h - 1);
        let tx = fx - x0 as f32;
        let ty = fy - y0 as f32;
        let px = |x: usize, y: usize| -> [f32; 4] {
            let i = (y * self.w + x) * 4;
            [
                self.rgba[i] as f32 / 255.0,
                self.rgba[i + 1] as f32 / 255.0,
                self.rgba[i + 2] as f32 / 255.0,
                self.rgba[i + 3] as f32 / 255.0,
            ]
        };
        let c00 = px(x0, y0);
        let c10 = px(x1, y0);
        let c01 = px(x0, y1);
        let c11 = px(x1, y1);
        let mut out = [0.0_f32; 4];
        for c in 0..4 {
            let top = c00[c] + (c10[c] - c00[c]) * tx;
            let bot = c01[c] + (c11[c] - c01[c]) * tx;
            out[c] = top + (bot - top) * ty;
        }
        out
    }
}

fn rasterize_egui(
    width: usize,
    height: usize,
    ppp: f32,
    primitives: &[ClippedPrimitive],
    textures: &HashMap<TextureId, TexImage>,
) -> Vec<u8> {
    let mut fb = vec![0u8; width * height * 4];
    for p in fb.chunks_exact_mut(4) {
        p[3] = 255;
    }

    for cp in primitives {
        let egui::epaint::Primitive::Mesh(mesh) = &cp.primitive else {
            continue;
        };
        let tex = textures.get(&mesh.texture_id);
        let clip_min_x = (cp.clip_rect.min.x * ppp).floor().max(0.0) as i32;
        let clip_min_y = (cp.clip_rect.min.y * ppp).floor().max(0.0) as i32;
        let clip_max_x = (cp.clip_rect.max.x * ppp).ceil().min(width as f32) as i32;
        let clip_max_y = (cp.clip_rect.max.y * ppp).ceil().min(height as f32) as i32;
        if clip_min_x >= clip_max_x || clip_min_y >= clip_max_y {
            continue;
        }

        for tri in mesh.indices.chunks_exact(3) {
            let v0 = mesh.vertices[tri[0] as usize];
            let v1 = mesh.vertices[tri[1] as usize];
            let v2 = mesh.vertices[tri[2] as usize];

            let x0 = v0.pos.x * ppp;
            let y0 = v0.pos.y * ppp;
            let x1 = v1.pos.x * ppp;
            let y1 = v1.pos.y * ppp;
            let x2 = v2.pos.x * ppp;
            let y2 = v2.pos.y * ppp;

            let area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
            if area.abs() < 1e-4 {
                continue;
            }
            let inv_area = 1.0 / area;

            let min_x = x0.min(x1).min(x2).floor().max(clip_min_x as f32) as i32;
            let max_x = x0.max(x1).max(x2).ceil().min((clip_max_x - 1) as f32) as i32;
            let min_y = y0.min(y1).min(y2).floor().max(clip_min_y as f32) as i32;
            let max_y = y0.max(y1).max(y2).ceil().min((clip_max_y - 1) as f32) as i32;

            let c0 = color32_premul(v0.color);
            let c1 = color32_premul(v1.color);
            let c2 = color32_premul(v2.color);

            for py in min_y..=max_y {
                let sy = py as f32 + 0.5;
                for px in min_x..=max_x {
                    let sx = px as f32 + 0.5;
                    let w0 = ((x1 - sx) * (y2 - sy) - (x2 - sx) * (y1 - sy)) * inv_area;
                    let w1 = ((x2 - sx) * (y0 - sy) - (x0 - sx) * (y2 - sy)) * inv_area;
                    let w2 = 1.0 - w0 - w1;
                    if w0 < -1e-4 || w1 < -1e-4 || w2 < -1e-4 {
                        continue;
                    }
                    let u = v0.uv.x * w0 + v1.uv.x * w1 + v2.uv.x * w2;
                    let v = v0.uv.y * w0 + v1.uv.y * w1 + v2.uv.y * w2;
                    let vc = [
                        c0[0] * w0 + c1[0] * w1 + c2[0] * w2,
                        c0[1] * w0 + c1[1] * w1 + c2[1] * w2,
                        c0[2] * w0 + c1[2] * w1 + c2[2] * w2,
                        c0[3] * w0 + c1[3] * w1 + c2[3] * w2,
                    ];
                    let tc = tex
                        .map(|t| t.sample_bilinear(u, v))
                        .unwrap_or([1.0, 1.0, 1.0, 1.0]);
                    // egui uses premultiplied RGBA for both vertex colors and texture samples.
                    let sr = (vc[0] * tc[0]).clamp(0.0, 1.0);
                    let sg = (vc[1] * tc[1]).clamp(0.0, 1.0);
                    let sb = (vc[2] * tc[2]).clamp(0.0, 1.0);
                    let sa = (vc[3] * tc[3]).clamp(0.0, 1.0);
                    if sa <= 0.001 && sr <= 0.001 && sg <= 0.001 && sb <= 0.001 {
                        continue;
                    }
                    let idx = (py as usize * width + px as usize) * 4;
                    let inv_a = 1.0 - sa;
                    let dr = fb[idx] as f32 / 255.0;
                    let dg = fb[idx + 1] as f32 / 255.0;
                    let db = fb[idx + 2] as f32 / 255.0;
                    fb[idx] = ((sr + dr * inv_a) * 255.0).round().clamp(0.0, 255.0) as u8;
                    fb[idx + 1] = ((sg + dg * inv_a) * 255.0).round().clamp(0.0, 255.0) as u8;
                    fb[idx + 2] = ((sb + db * inv_a) * 255.0).round().clamp(0.0, 255.0) as u8;
                    fb[idx + 3] = 255;
                }
            }
        }
    }
    fb
}

fn color32_premul(c: Color32) -> [f32; 4] {
    let [r, g, b, a] = c.to_array();
    [r as f32 / 255.0, g as f32 / 255.0, b as f32 / 255.0, a as f32 / 255.0]
}

use ui::screens::settings::{self, SettingsState, SettingsTab};

fn run_egui_capture(
    ctx: &Context,
    textures: &mut HashMap<TextureId, TexImage>,
    phys_w: usize,
    phys_h: usize,
    ppp: f32,
    out_path: &std::path::Path,
    mut draw_fn: impl FnMut(&Context, &mut egui::Ui),
) {
    let log_w = phys_w as f32 / ppp;
    let log_h = phys_h as f32 / ppp;
    let mut last_prims = Vec::new();
    for _ in 0..3 {
        let mut raw = RawInput::default();
        raw.screen_rect = Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(log_w, log_h)));
        raw.viewports
            .entry(egui::ViewportId::ROOT)
            .or_default()
            .native_pixels_per_point = Some(ppp);
        let out = ctx.run(raw, |ctx| {
            egui::CentralPanel::default()
                .frame(egui::Frame::NONE)
                .show(ctx, |ui| {
                    draw_fn(ctx, ui);
                });
        });
        for (id, delta) in &out.textures_delta.set {
            let patch = TexImage::from_image_data(&delta.image);
            if let Some(pos) = delta.pos {
                if let Some(existing) = textures.get_mut(id) {
                    existing.apply_patch(pos, &patch);
                }
            } else {
                textures.insert(*id, patch);
            }
        }
        for id in &out.textures_delta.free {
            textures.remove(id);
        }
        last_prims = ctx.tessellate(out.shapes, ppp);
    }

    let rgba = rasterize_egui(phys_w, phys_h, ppp, &last_prims, textures);
    image::save_buffer(
        out_path,
        &rgba,
        phys_w as u32,
        phys_h as u32,
        image::ColorType::Rgba8,
    )
    .expect("save HUD PNG");
    println!("wrote {}", out_path.display());
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let out_dir = PathBuf::from(args.get(1).map(|s| s.as_str()).unwrap_or("/tmp/phase4f_hud"));
    let backdrop_opt = args.get(2).map(PathBuf::from);
    std::fs::create_dir_all(&out_dir).expect("mkdir out_dir");

    let phys_w = 1920usize;
    let phys_h = 1080usize;
    let ppp = 1.25_f32; // Exact Windows 125% DPI (1536x864 logical / 1920x1080 physical)

    let vehicle = default_vehicle();
    let mut scenario = default_scenario();
    scenario.start_phase_id = "orbit".to_owned();
    scenario.apoapsis_alt_km = 1380.0;
    scenario.periapsis_alt_km = 1374.0;
    scenario.starting_altitude_km = 1374.0;
    scenario.inclination_deg = 28.5;
    scenario.target_site = "Reiner Gamma (Oceanus Procellarum)".to_owned();

    let mut loader = RealScenarioLoader::default();
    loader.start(&scenario, QualityTier::High, phys_w as u32, phys_h as u32);
    while !loader.progress().finished {
        loader.tick(0.05);
        std::thread::sleep(std::time::Duration::from_millis(50));
    }
    let mut flight = loader.take_ready_flight().expect("ready flight");
    // Step briefly with RET hold engaged so telemetry, NavBall, and live 3D craft attitude align 1:1.
    flight.control.manual_override = true;
    flight.control.rcah_enabled = true;
    flight.control.rcah_mode = RcahHoldMode::Retrograde;
    flight.control.vel_frame = VelRefFrame::Orbital;
    flight.control.rcs_enabled = true;
    flight.manual_warp = 1.0;
    flight.active_warp = 1.0;
    flight.width = phys_w as u32;
    flight.height = phys_h as u32;
    // Frame the horizontal orbital lander closely enough to inspect hull markings & NavBall attitude match.
    flight.camera.user_override = true;
    flight.camera.distance_m = 13.5;

    if let Some(bp) = backdrop_opt {
        if bp.is_file() {
            let img = image::open(&bp).expect("open backdrop").to_rgba8();
            flight.latest_frame.width = img.width();
            flight.latest_frame.height = img.height();
            flight.latest_frame.rgba = img.into_raw();
        } else {
            flight.render_current_frame_now();
        }
    } else {
        flight.render_current_frame_now();
    }

    let ctx = Context::default();
    theme::apply_theme(&ctx);
    let mut live_settings = LiveSimSettings::default();
    live_settings.clock_default_utc = true;
    live_settings.glass_opacity = 0.90;

    let mut hud_state = HudState::default();
    hud_state.windows_initialized = true;
    hud_state.clock_initialized = true;
    hud_state.show_utc = true;
    hud_state.win_delta_v = true;
    hud_state.win_autopilot = true;
    hud_state.win_gnc = true;

    let mut viewport_tex = None;
    let mut textures: HashMap<TextureId, TexImage> = HashMap::new();

    // 1. 07a — Live attitude-aligned zTheme cockpit HUD (Tilt=90° horizontal craft + matte backing + full-size KM drum)
    hud_state.pause_modal_open = false;
    hud_state.map_view.active = false;
    flight.paused = false;
    run_egui_capture(
        &ctx,
        &mut textures,
        phys_w,
        phys_h,
        ppp,
        &out_dir.join("07a_ztheme_cockpit_1080p.png"),
        |ctx, ui| {
            let _ = hud::show(
                ctx,
                ui,
                &vehicle,
                &scenario,
                &mut flight,
                &mut hud_state,
                &mut live_settings,
                &mut viewport_tex,
            );
        },
    );

    // 2. 07b — Pause modal showing PAUSED warp readout (never 0x/1000x) and Revert Flight
    hud_state.pause_modal_open = true;
    hud_state.pause_subview = PauseSubView::Menu;
    flight.paused = true;
    run_egui_capture(
        &ctx,
        &mut textures,
        phys_w,
        phys_h,
        ppp,
        &out_dir.join("07b_pause_revert_flight_1080p.png"),
        |ctx, ui| {
            let _ = hud::show(
                ctx,
                ui,
                &vehicle,
                &scenario,
                &mut flight,
                &mut hud_state,
                &mut live_settings,
                &mut viewport_tex,
            );
        },
    );

    // 3. 08a — Map View (M) in lunar orbit: 1:1 3D Moon, true-scale occluded Keplerian orbit,
    //    Ap/Pe/AN/DN markers, toggleable crater labels, and compact zTheme Orbit Info window.
    hud_state.pause_modal_open = false;
    flight.paused = false;
    hud_state.win_delta_v = false;
    hud_state.win_autopilot = false;
    hud_state.win_gnc = false;
    hud_state.win_orbit_info = true;
    hud_state.map_view.active = true;
    hud_state.map_view.show_crater_labels = true;
    let orb_telem = flight.current_telem();
    let orb_jd = flight.sim.current_jd_utc();
    hud_state.map_view.reset_framing(orb_telem.pos_mci, orb_telem.vel_mci, orb_jd);
    let (map_pose, _) = hud_state.map_view.build_camera(orb_telem.pos_mci, orb_jd);
    flight.map_camera_override = Some(map_pose);
    flight.render_current_frame_now();

    run_egui_capture(
        &ctx,
        &mut textures,
        phys_w,
        phys_h,
        ppp,
        &out_dir.join("08a_map_view_orbit_1080p.png"),
        |ctx, ui| {
            let _ = hud::show(
                ctx,
                ui,
                &vehicle,
                &scenario,
                &mut flight,
                &mut hud_state,
                &mut live_settings,
                &mut viewport_tex,
            );
        },
    );

    // 4. 08b — Map View (M) suborbital / PDI trajectory showing the red-orange surface IMPACT marker!
    let mut sub_scenario = default_scenario();
    sub_scenario.start_phase_id = "pdi".to_owned();
    sub_scenario.target_site = "Nobile Crater Rim (South Pole)".to_owned();
    sub_scenario.latitude_deg = -85.2;
    sub_scenario.longitude_deg = 53.5;

    let mut sub_loader = RealScenarioLoader::default();
    sub_loader.start(&sub_scenario, QualityTier::High, phys_w as u32, phys_h as u32);
    while !sub_loader.progress().finished {
        sub_loader.tick(0.05);
        std::thread::sleep(std::time::Duration::from_millis(50));
    }
    let mut sub_flight = sub_loader.take_ready_flight().expect("ready suborbital flight");
    sub_flight.control.vel_frame = VelRefFrame::Orbital;
    sub_flight.width = phys_w as u32;
    sub_flight.height = phys_h as u32;
    // Advance briefly through PDI so the vehicle is clearly on a suborbital descending arc to surface impact.
    for _ in 0..30 {
        sub_flight.sim.advance_sim_s(2.0);
    }
    let sub_telem = sub_flight.current_telem();
    let sub_jd = sub_flight.sim.current_jd_utc();
    let mut sub_hud = HudState::default();
    sub_hud.windows_initialized = true;
    sub_hud.clock_initialized = true;
    sub_hud.show_utc = true;
    sub_hud.win_orbit_info = true;
    sub_hud.map_view.active = true;
    sub_hud.map_view.show_crater_labels = true;
    sub_hud.map_view.reset_framing(sub_telem.pos_mci, sub_telem.vel_mci, sub_jd);
    // Use Craft focus mode to showcase south-polar Nobile / de Gerlache craters & suborbital IMPACT marker
    // cleanly above the NavBall.
    sub_hud.map_view.focus = ui::map_view::MapFocus::Craft;
    sub_hud.map_view.pitch_deg = -72.0;
    sub_hud.map_view.distance_m = 2_400_000.0;
    let (sub_pose, _) = sub_hud.map_view.build_camera(sub_telem.pos_mci, sub_jd);
    sub_flight.map_camera_override = Some(sub_pose);
    sub_flight.render_current_frame_now();

    let mut sub_vp_tex = None;
    run_egui_capture(
        &ctx,
        &mut textures,
        phys_w,
        phys_h,
        ppp,
        &out_dir.join("08b_map_view_suborbital_impact_1080p.png"),
        |ctx, ui| {
            let _ = hud::show(
                ctx,
                ui,
                &vehicle,
                &sub_scenario,
                &mut sub_flight,
                &mut sub_hud,
                &mut live_settings,
                &mut sub_vp_tex,
            );
        },
    );

    // 5. 09 — Settings Audio tab showing Audio LIVE / WIRED (zero Deferred labels)
    let mut settings_state = SettingsState::new();
    settings_state.sync_from_live(&live_settings);
    settings_state.active_tab = SettingsTab::Audio;
    run_egui_capture(
        &ctx,
        &mut textures,
        phys_w,
        phys_h,
        ppp,
        &out_dir.join("09_settings_audio_wired_1080p.png"),
        |_ctx, ui| {
            let _ = settings::show(ui, &mut settings_state);
        },
    );

    flight.shutdown();
    sub_flight.shutdown();
}
