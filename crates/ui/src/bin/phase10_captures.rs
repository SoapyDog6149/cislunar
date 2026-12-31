//! Phase 10 Verification Captures, Plots & Audits (1920x1080 @ 125% DPI, .pak-only).

use std::collections::HashMap;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use egui::{ClippedPrimitive, Color32, Context, Pos2, RawInput, Rect, TextureId, Vec2};
use glam::{DMat3, DQuat, DVec3};
use sim::constants::{MOON_MU_M3_S2, MOON_RADIUS_M};
use sim::craft::CraftRegistry;
use sim::ephemeris::julian_day_utc;
use sim::gravity::LunarHarmonicsTable;
use sim::pdi_sim::{ManualControlInput, PdiPhase};
use sim::systems::comms::GroundCommandKind;
use sim::systems::{
    CommsTxMode, EpsStepInput, LinkState, RealismPreset, VehicleSystemsConfig, VehicleSystemsState,
};
use ui::contracts::{LoaderHandle, QualityTier};
use ui::flight::{LiveFlightSession, RealScenarioLoader};
use ui::live_settings::LiveSimSettings;
use ui::mock::{default_scenario, default_vehicle};
use ui::screens::hud::{self, HudState};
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
                Self { w: c.size[0], h: c.size[1], rgba }
            }
            egui::ImageData::Font(f) => {
                let mut rgba = Vec::with_capacity(f.pixels.len() * 4);
                for c in f.srgba_pixels(None) {
                    rgba.extend_from_slice(&c.to_array());
                }
                Self { w: f.size[0], h: f.size[1], rgba }
            }
        }
    }

    fn apply_patch(&mut self, pos: [usize; 2], patch: &TexImage) {
        for py in 0..patch.h {
            let dy = pos[1] + py;
            if dy >= self.h { continue; }
            for px in 0..patch.w {
                let dx = pos[0] + px;
                if dx >= self.w { continue; }
                let si = (py * patch.w + px) * 4;
                let di = (dy * self.w + dx) * 4;
                self.rgba[di..di + 4].copy_from_slice(&patch.rgba[si..si + 4]);
            }
        }
    }

    fn sample_bilinear(&self, u: f32, v: f32) -> [f32; 4] {
        if self.w == 0 || self.h == 0 { return [1.0; 4]; }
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
        let (c00, c10, c01, c11) = (px(x0, y0), px(x1, y0), px(x0, y1), px(x1, y1));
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
    primitives: &[ClippedPrimitive],
    textures: &HashMap<TextureId, TexImage>,
    w: u32,
    h: u32,
    ppp: f32,
) -> Vec<u8> {
    let mut fb = vec![0u8; (w * h * 4) as usize];
    for i in (0..fb.len()).step_by(4) {
        fb[i] = 8; fb[i + 1] = 10; fb[i + 2] = 14; fb[i + 3] = 255;
    }
    for prim in primitives {
        let egui::epaint::Primitive::Mesh(mesh) = &prim.primitive else { continue; };
        let clip = prim.clip_rect;
        let cx0 = (clip.min.x * ppp).floor().max(0.0) as i32;
        let cy0 = (clip.min.y * ppp).floor().max(0.0) as i32;
        let cx1 = (clip.max.x * ppp).ceil().min(w as f32) as i32;
        let cy1 = (clip.max.y * ppp).ceil().min(h as f32) as i32;
        if cx0 >= cx1 || cy0 >= cy1 { continue; }
        let tex = textures.get(&mesh.texture_id);
        for tri in mesh.indices.chunks_exact(3) {
            let (v0, v1, v2) = (
                &mesh.vertices[tri[0] as usize],
                &mesh.vertices[tri[1] as usize],
                &mesh.vertices[tri[2] as usize],
            );
            let (x0, y0) = (v0.pos.x * ppp, v0.pos.y * ppp);
            let (x1, y1) = (v1.pos.x * ppp, v1.pos.y * ppp);
            let (x2, y2) = (v2.pos.x * ppp, v2.pos.y * ppp);
            let area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
            if area.abs() < 1e-6 { continue; }
            let inv_area = 1.0 / area;
            let bx0 = x0.min(x1).min(x2).floor().max(cx0 as f32) as i32;
            let by0 = y0.min(y1).min(y2).floor().max(cy0 as f32) as i32;
            let bx1 = x0.max(x1).max(x2).ceil().min(cx1 as f32) as i32;
            let by1 = y0.max(y1).max(y2).ceil().min(cy1 as f32) as i32;
            let to_f = |c: Color32| -> [f32; 4] {
                [c.r() as f32 / 255.0, c.g() as f32 / 255.0, c.b() as f32 / 255.0, c.a() as f32 / 255.0]
            };
            let (c0, c1, c2) = (to_f(v0.color), to_f(v1.color), to_f(v2.color));
            for py in by0..by1 {
                let fy = py as f32 + 0.5;
                for px in bx0..bx1 {
                    let fx = px as f32 + 0.5;
                    let w0 = ((x1 - fx) * (y2 - fy) - (x2 - fx) * (y1 - fy)) * inv_area;
                    let w1 = ((x2 - fx) * (y0 - fy) - (x0 - fx) * (y2 - fy)) * inv_area;
                    let w2 = 1.0 - w0 - w1;
                    if w0 < -1e-4 || w1 < -1e-4 || w2 < -1e-4 { continue; }
                    let u = v0.uv.x * w0 + v1.uv.x * w1 + v2.uv.x * w2;
                    let v = v0.uv.y * w0 + v1.uv.y * w1 + v2.uv.y * w2;
                    let ts = tex.map(|t| t.sample_bilinear(u, v)).unwrap_or([1.0; 4]);
                    let vc = [
                        c0[0] * w0 + c1[0] * w1 + c2[0] * w2,
                        c0[1] * w0 + c1[1] * w1 + c2[1] * w2,
                        c0[2] * w0 + c1[2] * w1 + c2[2] * w2,
                        c0[3] * w0 + c1[3] * w1 + c2[3] * w2,
                    ];
                    let sa = (vc[3] * ts[3]).clamp(0.0, 1.0);
                    if sa <= 1e-4 { continue; }
                    let sr = (vc[0] * ts[0]).clamp(0.0, 1.0);
                    let sg = (vc[1] * ts[1]).clamp(0.0, 1.0);
                    let sb = (vc[2] * ts[2]).clamp(0.0, 1.0);
                    let idx = ((py as u32 * w + px as u32) * 4) as usize;
                    let dr = fb[idx] as f32 / 255.0;
                    let dg = fb[idx + 1] as f32 / 255.0;
                    let db = fb[idx + 2] as f32 / 255.0;
                    fb[idx] = ((sr * sa + dr * (1.0 - sa)) * 255.0).round().clamp(0.0, 255.0) as u8;
                    fb[idx + 1] = ((sg * sa + dg * (1.0 - sa)) * 255.0).round().clamp(0.0, 255.0) as u8;
                    fb[idx + 2] = ((sb * sa + db * (1.0 - sa)) * 255.0).round().clamp(0.0, 255.0) as u8;
                    fb[idx + 3] = 255;
                }
            }
        }
    }
    fb
}

fn run_egui_capture<F>(
    ctx: &Context,
    textures: &mut HashMap<TextureId, TexImage>,
    phys_w: u32,
    phys_h: u32,
    ppp: f32,
    out_path: &Path,
    mut draw_ui: F,
) -> Vec<u8>
where
    F: FnMut(&Context, &mut egui::Ui),
{
    let logical_w = phys_w as f32 / ppp;
    let logical_h = phys_h as f32 / ppp;
    let mut last_prims = Vec::new();
    for pass in 0..4 {
        let mut raw = RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(logical_w, logical_h))),
            time: Some(pass as f64 * 0.05),
            ..Default::default()
        };
        raw.viewports.entry(egui::ViewportId::ROOT).or_default().native_pixels_per_point = Some(ppp);
        let full = ctx.run(raw, |ctx| {
            egui::CentralPanel::default()
                .frame(egui::Frame::NONE)
                .show(ctx, |ui| draw_ui(ctx, ui));
        });
        for (id, delta) in &full.textures_delta.set {
            let patch = TexImage::from_image_data(&delta.image);
            if let Some(pos) = delta.pos {
                if let Some(existing) = textures.get_mut(id) {
                    existing.apply_patch(pos, &patch);
                    continue;
                }
            }
            textures.insert(*id, patch);
        }
        last_prims = ctx.tessellate(full.shapes, ppp);
        for id in &full.textures_delta.free {
            textures.remove(id);
        }
    }
    let fb = rasterize_egui(&last_prims, textures, phys_w, phys_h, ppp);
    let img = image::RgbaImage::from_raw(phys_w, phys_h, fb.clone()).expect("valid rgba");
    img.save(out_path).expect("save png");
    eprintln!("[phase10_captures] saved {}", out_path.display());
    fb
}

fn enu_basis(lat_deg: f64, lon_east_deg: f64) -> (DVec3, DVec3, DVec3) {
    let lat = lat_deg.to_radians();
    let lon = lon_east_deg.to_radians();
    let up = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()).normalize();
    let east = DVec3::new(-lon.sin(), 0.0, lon.cos()).normalize();
    let north = up.cross(east).normalize();
    (east, north, up)
}

fn upright_quat(east: DVec3, north: DVec3, up: DVec3) -> [f64; 4] {
    let q = DQuat::from_mat3(&DMat3::from_cols(east, north, up)).normalize();
    [q.w, q.x, q.y, q.z]
}

fn set_craft_state(
    flight: &mut LiveFlightSession,
    pos_mci: [f64; 3],
    vel_mci: [f64; 3],
    quat_b2m: [f64; 4],
    hat_m: f64,
) {
    flight.sim.state.position_mci =
        sim::frames::Position(sim::frames::Vec3::new(pos_mci[0], pos_mci[1], pos_mci[2]));
    flight.sim.state.velocity_mci =
        sim::frames::Velocity(sim::frames::Vec3::new(vel_mci[0], vel_mci[1], vel_mci[2]));
    if let Some(att) = sim::frames::BodyAttitude::from_components(
        quat_b2m[0], quat_b2m[1], quat_b2m[2], quat_b2m[3],
    ) {
        flight.sim.state.attitude = att;
    }
    flight.sim.last_telem.pos_mci = pos_mci;
    flight.sim.last_telem.vel_mci = vel_mci;
    flight.sim.last_telem.quat_body_to_mci = quat_b2m;
    flight.sim.last_telem.hat_m = hat_m;
    flight.sim.last_telem.alt_agl_m = hat_m;
    let up = DVec3::from_array(pos_mci).normalize();
    let v = DVec3::from_array(vel_mci);
    let vv = v.dot(up);
    let vh = (v - up * vv).length();
    flight.sim.last_telem.v_vert_mps = vv;
    flight.sim.last_telem.v_horiz_mps = vh;
}

fn set_camera_from_mci(
    flight: &mut LiveFlightSession,
    craft_pos: [f64; 3],
    eye_offset_mci: DVec3,
    up_mci: DVec3,
    dist_m: f64,
) {
    let up = DVec3::from_array(craft_pos).normalize();
    let east_raw = DVec3::new(-up.z, 0.0, up.x);
    let east = if east_raw.length_squared() > 1e-10 { east_raw.normalize() } else { DVec3::X };
    let north = up.cross(east).normalize();
    let off = eye_offset_mci.normalize();
    let off_enu = DVec3::new(off.dot(east), off.dot(north), off.dot(up)).normalize();
    let up_ref_enu = DVec3::new(up_mci.dot(east), up_mci.dot(north), up_mci.dot(up)).normalize();
    let right_raw = up_ref_enu.cross(off_enu);
    let right_enu = if right_raw.length_squared() > 1e-10 {
        right_raw.normalize()
    } else {
        DVec3::X
    };
    let cam_up_enu = off_enu.cross(right_enu).normalize();
    flight.camera.orient = DQuat::from_mat3(&DMat3::from_cols(right_enu, cam_up_enu, off_enu)).normalize();
    flight.camera.distance_m = dist_m;
    flight.camera.pan_enu = [0.0; 3];
    flight.camera.user_override = true;
}



fn draw_line_plot(
    out_path: &Path,
    title: &str,
    x_label: &str,
    y_label: &str,
    series: &[(&str, [u8; 3], Vec<(f64, f64)>)],
) {
    let w = 1280u32;
    let h = 720u32;
    let mut img = image::RgbaImage::from_pixel(w, h, image::Rgba([18, 20, 22, 255]));
    let ml = 92i32;
    let mr = 40i32;
    let mt = 56i32;
    let mb = 74i32;
    let pw = (w as i32 - ml - mr).max(1);
    let ph = (h as i32 - mt - mb).max(1);

    for y in mt..(mt + ph) {
        for x in ml..(ml + pw) {
            img.put_pixel(x as u32, y as u32, image::Rgba([26, 29, 32, 255]));
        }
    }
    for i in 0..=5 {
        let gy = mt + (ph * i) / 5;
        let gx = ml + (pw * i) / 5;
        for x in ml..(ml + pw) {
            img.put_pixel(x as u32, gy as u32, image::Rgba([46, 51, 56, 255]));
        }
        for y in mt..(mt + ph) {
            img.put_pixel(gx as u32, y as u32, image::Rgba([46, 51, 56, 255]));
        }
    }

    let mut xmin = f64::INFINITY;
    let mut xmax = f64::NEG_INFINITY;
    let mut ymin = f64::INFINITY;
    let mut ymax = f64::NEG_INFINITY;
    for (_, _, pts) in series {
        for &(x, y) in pts {
            if x.is_finite() && y.is_finite() {
                xmin = xmin.min(x);
                xmax = xmax.max(x);
                ymin = ymin.min(y);
                ymax = ymax.max(y);
            }
        }
    }
    if !xmin.is_finite() || (xmax - xmin).abs() < 1e-9 {
        xmin = 0.0;
        xmax = 1.0;
    }
    if !ymin.is_finite() || (ymax - ymin).abs() < 1e-9 {
        ymin -= 1.0;
        ymax += 1.0;
    }
    let ypad = (ymax - ymin) * 0.08;
    ymin -= ypad;
    ymax += ypad;

    let map_pt = |x: f64, y: f64| -> (i32, i32) {
        let fx = ((x - xmin) / (xmax - xmin)).clamp(0.0, 1.0);
        let fy = ((y - ymin) / (ymax - ymin)).clamp(0.0, 1.0);
        (
            ml + (fx * pw as f64).round() as i32,
            mt + ph - (fy * ph as f64).round() as i32,
        )
    };

    for (_, col, pts) in series {
        let px_col = image::Rgba([col[0], col[1], col[2], 255]);
        for pair in pts.windows(2) {
            let (x0, y0) = map_pt(pair[0].0, pair[0].1);
            let (x1, y1) = map_pt(pair[1].0, pair[1].1);
            let steps = (x1 - x0).abs().max((y1 - y0).abs()).max(1);
            for s in 0..=steps {
                let t = s as f32 / steps as f32;
                let px = (x0 as f32 + (x1 - x0) as f32 * t).round() as i32;
                let py = (y0 as f32 + (y1 - y0) as f32 * t).round() as i32;
                for dy in -1..=1 {
                    for dx in -1..=1 {
                        let nx = px + dx;
                        let ny = py + dy;
                        if nx >= ml && nx < ml + pw && ny >= mt && ny < mt + ph {
                            img.put_pixel(nx as u32, ny as u32, px_col);
                        }
                    }
                }
            }
        }
    }

    let ctx = Context::default();
    theme::apply_theme(&ctx);
    let mut textures: HashMap<TextureId, TexImage> = HashMap::new();
    let bg_rgba = img.into_raw();
    let bg_tex = ctx.load_texture(
        "plot_bg",
        egui::ColorImage::from_rgba_unmultiplied([w as usize, h as usize], &bg_rgba),
        egui::TextureOptions::LINEAR,
    );
    let _ = run_egui_capture(&ctx, &mut textures, w, h, 1.0, out_path, |_ctx, ui| {
        let r = Rect::from_min_size(Pos2::ZERO, Vec2::new(w as f32, h as f32));
        ui.painter().image(bg_tex.id(), r, Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)), Color32::WHITE);
        ui.painter().text(
            Pos2::new(w as f32 * 0.5, 26.0),
            egui::Align2::CENTER_CENTER,
            title,
            egui::FontId::monospace(16.0),
            Color32::from_rgb(232, 234, 236),
        );
        ui.painter().text(
            Pos2::new(w as f32 * 0.5, h as f32 - 22.0),
            egui::Align2::CENTER_CENTER,
            x_label,
            egui::FontId::monospace(13.0),
            Color32::from_rgb(192, 198, 206),
        );
        ui.painter().text(
            Pos2::new(14.0, 26.0),
            egui::Align2::LEFT_CENTER,
            y_label,
            egui::FontId::monospace(12.5),
            Color32::from_rgb(174, 210, 236),
        );
        for i in 0..=5 {
            let fy = i as f64 / 5.0;
            let yv = ymax - fy * (ymax - ymin);
            let py = mt as f32 + (ph as f32) * (i as f32 / 5.0);
            ui.painter().text(
                Pos2::new(ml as f32 - 8.0, py),
                egui::Align2::RIGHT_CENTER,
                format!("{yv:.2}"),
                egui::FontId::monospace(11.0),
                Color32::from_rgb(196, 200, 206),
            );
            let xv = xmin + fy * (xmax - xmin);
            let px = ml as f32 + (pw as f32) * (i as f32 / 5.0);
            ui.painter().text(
                Pos2::new(px, (mt + ph) as f32 + 18.0),
                egui::Align2::CENTER_CENTER,
                format!("{xv:.1}"),
                egui::FontId::monospace(11.0),
                Color32::from_rgb(196, 200, 206),
            );
        }
        let mut ly = mt as f32 + 16.0;
        for (name, col, _) in series {
            let c = Color32::from_rgb(col[0], col[1], col[2]);
            ui.painter().line_segment(
                [Pos2::new((ml + pw) as f32 - 280.0, ly), Pos2::new((ml + pw) as f32 - 256.0, ly)],
                egui::Stroke::new(3.0, c),
            );
            ui.painter().text(
                Pos2::new((ml + pw) as f32 - 248.0, ly),
                egui::Align2::LEFT_CENTER,
                *name,
                egui::FontId::monospace(12.0),
                Color32::from_rgb(232, 234, 236),
            );
            ly += 19.0;
        }
    });
}

fn main() {
    let out_dir = std::env::args()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/tmp/phase10_captures"));
    std::fs::create_dir_all(&out_dir).expect("create out_dir");

    let phys_w = 1920u32;
    let phys_h = 1080u32;
    let ppp = 1.25_f32;
    let scenario = default_scenario();
    let vehicle = default_vehicle();

    let mut live_settings = LiveSimSettings::default();
    live_settings.quality_tier = QualityTier::High;
    live_settings.hud_scale = 1.0;
    live_settings.glass_opacity = 0.90;
    live_settings.realism_preset = RealismPreset::Realistic;
    live_settings.selected_craft_id = "nova_c_im3".to_owned();

    let mut loader = RealScenarioLoader::default();
    loader.start_with_craft_and_realism(
        &scenario,
        "nova_c_im3",
        QualityTier::High,
        RealismPreset::Realistic,
        phys_w,
        phys_h,
    );
    loop {
        loader.tick(1.0 / 60.0);
        if loader.progress().finished {
            break;
        }
        std::thread::sleep(Duration::from_millis(25));
    }
    let mut flight = *loader.take_ready_flight().expect("live flight session");
    let mut viewport_tex: Option<egui::TextureHandle> = None;
    let reg = CraftRegistry::discover_default().expect("discover crafts");

    let ctx = Context::default();
    theme::apply_theme(&ctx);
    let mut textures: HashMap<TextureId, TexImage> = HashMap::new();
    let mut frame_ms: Vec<f64> = Vec::new();
    let mut timing_log = String::new();

    // ── Shot 1: Apollo Earth Close-up + Horizon Pair (1080p) ───────────────────────────
    {
        let jd = julian_day_utc(2026, 1, 17, 0, 0, 0.0);
        flight.session.runtime_settings.epoch_jd_utc = Some(jd);
        let make_req = || render::LookdevRequest {
            assets_root: Path::new("assets"),
            out_png: None,
            width: phys_w,
            height: phys_h,
            backend: render::GraphicsBackend::default(),
            tier_selection: render::TierSelection::Manual,
            manual_tier: render::QualityTier::High,
            terrain_stride: 1,
            view: render::LookdevView::EarthLimb,
            camera_override: None,
            live_sim_pose: None,
        };
        unsafe { std::env::set_var("NOVA_EARTH_AIM", "0"); }
        unsafe { std::env::set_var("NOVA_EARTH_FOVY", "20.0"); }
        let t0 = Instant::now();
        let horizon_rgba = flight.session.render_frame(make_req()).expect("Earth horizon").rgba;
        frame_ms.push(t0.elapsed().as_secs_f64() * 1000.0);

        unsafe { std::env::set_var("NOVA_EARTH_AIM", "1"); }
        unsafe { std::env::set_var("NOVA_EARTH_FOVY", "4.2"); }
        let t1 = Instant::now();
        let close_rgba = flight.session.render_frame(make_req()).expect("Earth close-up").rgba;
        let dt_ms = t1.elapsed().as_secs_f64() * 1000.0;
        frame_ms.push(dt_ms);
        unsafe { std::env::remove_var("NOVA_EARTH_AIM"); }
        unsafe { std::env::remove_var("NOVA_EARTH_FOVY"); }

        let mut pair = vec![0u8; (phys_w * phys_h * 4) as usize];
        let half_w = (phys_w / 2) as usize;
        for y in 0..phys_h as usize {
            for x in 0..half_w {
                let sx = x + half_w / 2;
                let si = (y * phys_w as usize + sx) * 4;
                let di_l = (y * phys_w as usize + x) * 4;
                let di_r = (y * phys_w as usize + (x + half_w)) * 4;
                pair[di_l..di_l + 4].copy_from_slice(&close_rgba[si..si + 4]);
                pair[di_r..di_r + 4].copy_from_slice(&horizon_rgba[si..si + 4]);
            }
        }
        for y in 0..phys_h as usize {
            for dx in 0..2 {
                let di = (y * phys_w as usize + (half_w + dx)) * 4;
                pair[di..di + 4].copy_from_slice(&[74, 78, 84, 255]);
            }
        }
        let pair_tex = ctx.load_texture(
            "earth_pair",
            egui::ColorImage::from_rgba_unmultiplied([phys_w as usize, phys_h as usize], &pair),
            egui::TextureOptions::LINEAR,
        );
        run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("01_earth_apollo_closeup_and_horizon_1080p.png"), |_ctx, ui| {
            let r = ui.max_rect();
            ui.painter().image(pair_tex.id(), r, Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)), Color32::WHITE);
            let src_tag = if Path::new("assets/earth/albedo_8k.bc7").is_file() && Path::new("assets/earth/clouds_8k.bc4").is_file() {
                "REAL_ASSETS_8K"
            } else {
                "PROCEDURAL_FALLBACK"
            };
            ui.painter().text(Pos2::new(16.0, 18.0), egui::Align2::LEFT_CENTER, format!("PHASE 11 APOLLO EARTH v2 - CLOSE-UP [{src_tag} | 8K BMNG BATHY | SEAMLESS BC4 CLOUDS | RAYLEIGH/MIE]"), egui::FontId::monospace(10.0), Color32::from_rgb(232, 234, 236));
            ui.painter().text(Pos2::new(r.center().x + 16.0, 18.0), egui::Align2::LEFT_CENTER, "PHASE 11 APOLLO 8 EARTHRISE HORIZON (HORIZONTAL LUNAR LIMB + RISING EARTH)", egui::FontId::monospace(10.0), Color32::from_rgb(232, 234, 236));
        });
        timing_log.push_str(&format!("Shot 1 (Apollo Earth Pair): close_ms={dt_ms:.1}\n"));
    }

    // ── Shot 2: Map View (M) Maneuver Node Editor + NRHO Arc + 3-Sigma Ellipse ─────────
    {
        let jd_map = julian_day_utc(2026, 3, 14, 14, 0, 0.0);
        flight.session.runtime_settings.epoch_jd_utc = Some(jd_map);
        let rp = MOON_RADIUS_M + 100_000.0;
        let ra = MOON_RADIUS_M + 420_000.0;
        let a = 0.5 * (rp + ra);
        let vp = (MOON_MU_M3_S2 * (2.0 / rp - 1.0 / a)).sqrt();
        let (east, north, up) = enu_basis(0.0, 0.0);
        set_craft_state(&mut flight, [rp, 0.0, 0.0], [0.0, vp * 0.45, vp * 0.893], upright_quat(east, north, up), 100_000.0);

        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.map_view.active = true;
        hud_state.map_view.reset_framing(flight.current_telem().pos_mci, flight.current_telem().vel_mci, jd_map);
        hud_state.map_view.distance_m = 11_500_000.0;
        hud_state.map_view.show_nrho_arc = true;
        hud_state.map_view.show_3sigma_ellipse = true;
        hud_state.map_view.place_maneuver_node(flight.current_telem().t_s + 650.0, [-32.5, 6.0, -4.0]);
        hud_state.win_orbit_info = true;
        let (map_pose, _) = hud_state.map_view.build_camera(flight.current_telem().pos_mci, jd_map);
        flight.map_camera_override = Some(map_pose);
        let t0 = Instant::now();
        flight.render_current_frame_now();
        let dt_ms = t0.elapsed().as_secs_f64() * 1000.0;
        frame_ms.push(dt_ms);
        run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("02_map_view_maneuver_nrho_3sigma_1080p.png"), |ctx, ui| {
            let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
        });
        flight.map_camera_override = None;
        timing_log.push_str(&format!("Shot 2 (Map View Maneuver+NRHO+3sigma): render_ms={dt_ms:.1}\n"));
    }

    // ── Shot 3: Apollo LM Block II 3D Virtual Cockpit (C) + Live DSKY ──────────────────
    {
        let apollo_pkg = reg.get("apollo_lm_block2").expect("apollo_lm_block2").clone();
        flight.craft_package = Some(apollo_pkg.clone());
        flight.sim.enable_craft_package(&apollo_pkg, RealismPreset::Realistic, true, true);
        let (east, north, up) = enu_basis(7.5, -58.9);
        let gh = flight.session.sample_ground_h_m(7.5, -58.9);
        let pos = (up * (MOON_RADIUS_M + gh + 2_400.0)).to_array();
        set_craft_state(&mut flight, pos, (-up * 18.5 + east * 42.0).to_array(), upright_quat(east, north, up), 2_400.0);
        set_camera_from_mci(&mut flight, pos, -east * 0.8 + up * 0.35, up, 16.0);
        let t0 = Instant::now();
        flight.render_current_frame_now();
        let dt_ms = t0.elapsed().as_secs_f64() * 1000.0;
        frame_ms.push(dt_ms);

        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.cockpit.active = true;
        hud_state.cockpit.last_action = "DSKY V16 N68 · P64 APPROACH MON".to_owned();
        if let Some(sys) = flight.sim.vehicle_systems_mut() {
            sys.flight_computer.vintage_vm.dsky_prog = 64;
            sys.flight_computer.vintage_vm.dsky_verb = 16;
            sys.flight_computer.vintage_vm.dsky_noun = 68;
        }
        run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("03_virtual_cockpit_dsky_apollo_lm_1080p.png"), |ctx, ui| {
            let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
        });
        timing_log.push_str(&format!("Shot 3 (3D Virtual Cockpit + DSKY): render_ms={dt_ms:.1}\n"));
    }

    // ── Shot 3b: Yocto Serial Console (<user>@<host>, EKF, EDAC, fswctl reload) ────────
    {
        let yocto_pkg = reg.get("nova_c_im3_yocto").expect("nova_c_im3_yocto").clone();
        flight.craft_package = Some(yocto_pkg.clone());
        flight.sim.enable_craft_package(&yocto_pkg, RealismPreset::Realistic, true, true);
        if let Some(sys) = flight.sim.vehicle_systems_mut() {
            sys.flight_computer.bus.edac.ce_count = 3;
            sys.flight_computer.bus.edac.scrub_cycles = 12;
            sys.flight_computer.ekf.est.star_tracker_locked = true;
            sys.flight_computer.ekf.est.pos_sigma_m = 1.4;
            sys.flight_computer.send_yocto_console_command("fswctl status");
            sys.flight_computer.send_yocto_console_command("fswctl reload");
            sys.flight_computer.send_yocto_console_command("ps");
        }
        let t0 = Instant::now();
        flight.render_current_frame_now();
        let dt_ms = t0.elapsed().as_secs_f64() * 1000.0;
        frame_ms.push(dt_ms);
        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.win_flight_computer = true;
        hud_state.yocto_console_open = true;
        live_settings.hil_bridge_enabled = true;
        run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("03b_yocto_serial_console_ekf_edac_1080p.png"), |ctx, ui| {
            let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
        });
        live_settings.hil_bridge_enabled = false;
        timing_log.push_str(&format!("Shot 3b (Yocto Serial Console + EKF/EDAC/HIL): render_ms={dt_ms:.1}\n"));
    }

    // ── Shot 4: Light-Time Cmd Queue + Bus A/B 2-RC Sag + Stratified Cryo + PAUSED / 4x ──
    {
        let nova_pkg = reg.get("nova_c_im3").expect("nova_c_im3").clone();
        flight.craft_package = Some(nova_pkg.clone());
        flight.sim.enable_craft_package(&nova_pkg, RealismPreset::Realistic, true, true);
        let t_now = flight.current_telem().t_s;
        if let Some(sys) = flight.sim.vehicle_systems_mut() {
            sys.comms.earth_occulted = false;
            sys.comms.link_state = LinkState::HgaLock;
            sys.comms.signal_bars = 4;
            sys.comms.dsn.any_station_visible = true;
            sys.comms.dsn.active_station_id = "DSS-24".to_owned();
            sys.comms.dsn.active_complex = "Goldstone".to_owned();
            sys.comms.dsn.link_margin_db = 9.4;
            sys.comms.dsn.snr_db = 14.2;
            sys.comms.dsn.rtt_s = 2.56;
            let _ = sys.comms.cmd_queue.enqueue(GroundCommandKind::Settle, t_now, 0.84, LinkState::HgaLock);
            sys.eps.battery.v_rc1_v = 0.48;
            sys.eps.battery.v_rc2_v = 0.34;
            sys.eps.bus_a_voltage_v = 27.1;
            sys.eps.bus_b_voltage_v = 27.2;
            sys.eps.bus_tie_closed = true;
            sys.propulsion.lox.ullage_temp_k = 104.0;
            sys.propulsion.lox.last_strat_mix_dp_bar = -0.18;
        }
        flight.paused = true;
        flight.active_warp = 0.0;
        let t0 = Instant::now();
        flight.render_current_frame_now();
        let dt_ms = t0.elapsed().as_secs_f64() * 1000.0;
        frame_ms.push(dt_ms);
        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.dsn_popup_open = true;
        hud_state.win_eps_power = true;
        hud_state.win_prop_cryo = true;
        hud_state.win_sim_perf = true;
        live_settings.windows.insert("eps_power".into(), ui::live_settings::FloatingWindowState { open: true, collapsed: false, pos: Some([10.0, 354.0]) });
        live_settings.windows.insert("prop_cryo".into(), ui::live_settings::FloatingWindowState { open: true, collapsed: false, pos: Some([1268.0, 46.0]) });
        live_settings.windows.insert("sim_perf".into(), ui::live_settings::FloatingWindowState { open: true, collapsed: false, pos: Some([1268.0, 500.0]) });
        run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("04_light_time_eps_2rc_prop_strat_1080p.png"), |ctx, ui| {
            let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
        });
        flight.paused = false;
        timing_log.push_str(&format!("Shot 4 (Light-Time + 2-RC Sag + Cryo + PAUSED): render_ms={dt_ms:.1}\n"));
    }

    // ── Shot 4b: Brightened VEHICLE DESTROYED Modal + Settled Wreckage ─────────────────
    {
        let (east, north, up) = enu_basis(7.5, -58.9);
        let gh = flight.session.sample_ground_h_m(7.5, -58.9);
        let pos = (up * (MOON_RADIUS_M + gh + 2.4)).to_array();
        let vel = (-up * 22.0 + east * 6.5).to_array();
        let q = upright_quat(east, north, up);
        set_craft_state(&mut flight, pos, vel, q, 2.4);
        flight.control.manual_override = true;
        flight.sim.set_manual_control(ManualControlInput { throttle: 0.0, ..Default::default() });
        flight.paused = false;
        for _ in 0..240 {
            flight.sim.advance_sim_s(0.05);
            if flight.sim.crash_field.as_ref().is_some_and(|f| f.all_settled) {
                break;
            }
        }
        flight.paused = true;
        let anchor = flight.sim.crash_field.as_ref().map(|f| f.summary.impact_pos_mci).unwrap_or(pos);
        set_camera_from_mci(&mut flight, anchor, east * 0.65 - north * 0.55 + up * 0.52, up, 16.5);
        let t0 = Instant::now();
        flight.render_current_frame_now();
        let dt_ms = t0.elapsed().as_secs_f64() * 1000.0;
        frame_ms.push(dt_ms);
        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("04b_vehicle_destroyed_bright_modal_1080p.png"), |ctx, ui| {
            let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
        });
        flight.sim.crash_field = None;
        flight.sim.phase = PdiPhase::PdiBraking;
        timing_log.push_str(&format!("Shot 4b (Bright VEHICLE DESTROYED + Settled Debris): render_ms={dt_ms:.1}\n"));
    }

    // ── Shot 5: 14-day Mascon/Harmonics Precession Plot ────────────────────────────────
    {
        let table = LunarHarmonicsTable::builtin_grgm1200();
        let r0 = [MOON_RADIUS_M + 100_000.0, 0.0, 0.0];
        let v_circ = (MOON_MU_M3_S2 / r0[0]).sqrt();
        let inc = 60.0_f64.to_radians();
        let v0 = [0.0, v_circ * inc.cos(), v_circ * inc.sin()];

        let mut rh = r0;
        let mut vh = v0;
        let mut rk = r0;
        let mut vk = v0;
        let dt = 60.0_f64;
        let steps = ((14.0 * 86_400.0) / dt) as usize;

        let raan_deg = |r: [f64; 3], v: [f64; 3]| -> f64 {
            let hx = r[1] * v[2] - r[2] * v[1];
            let hy = r[2] * v[0] - r[0] * v[2];
            (-hy).atan2(hx).to_degrees()
        };
        let raan0 = raan_deg(r0, v0);
        let mut pts_h = Vec::new();
        let mut pts_k = Vec::new();
        for s in 0..=steps {
            let t_s = s as f64 * dt;
            if s % 120 == 0 {
                let day = t_s / 86_400.0;
                let mut dh = raan_deg(rh, vh) - raan0;
                while dh > 180.0 { dh -= 360.0; }
                while dh < -180.0 { dh += 360.0; }
                let mut dk = raan_deg(rk, vk) - raan0;
                while dk > 180.0 { dk -= 360.0; }
                while dk < -180.0 { dk += 360.0; }
                pts_h.push((day, dh));
                pts_k.push((day, dk));
            }
            let ah = table.acceleration_mci(sim::frames::Vec3::new(rh[0], rh[1], rh[2]), t_s, 8, true, true);
            let aha = [ah.x, ah.y, ah.z];
            for i in 0..3 { vh[i] += aha[i] * dt; rh[i] += vh[i] * dt; }
            let ak = table.acceleration_mci(sim::frames::Vec3::new(rk[0], rk[1], rk[2]), t_s, 0, false, false);
            let aka = [ak.x, ak.y, ak.z];
            for i in 0..3 { vk[i] += aka[i] * dt; rk[i] += vk[i] * dt; }
        }
        draw_line_plot(
            &out_dir.join("05_mascon_precession_14d_plot.png"),
            "14-Day Lunar Mascon (GRGM1200 Deg 8 + Mascons) RAAN Precession vs Keplerian",
            "Mission Elapsed Time (days)",
            "Delta RAAN (deg)",
            &[
                ("GRGM1200 Deg 8 + Mascons", [120, 224, 142], pts_h),
                ("Pure Keplerian (Deg 0 Parity)", [156, 200, 232], pts_k),
            ],
        );
    }

    // ── Shot 5b: 2-RC Battery Sag & 2-Zone Stratified Cryo Plot ────────────────────────
    {
        let mut sys = VehicleSystemsState::new(VehicleSystemsConfig::default());
        let mut v_pts = Vec::new();
        let mut p_pts = Vec::new();
        let p0 = sys.propulsion.lox.pressure_bar;
        for s in 0..240 {
            let t = s as f64 * 0.5;
            let peak_load = (35.0..95.0).contains(&t);
            let inp = EpsStepInput {
                sun_dir_body: [0.0, 0.0, 1.0],
                eclipse_vis: 0.0,
                array_temp_k: 220.0,
                battery_temp_k: 290.0,
                heater_demand_w: if peak_load { 420.0 } else { 40.0 },
                cryocooler_demand_w: if peak_load { 180.0 } else { 20.0 },
                comms_mode: if peak_load { CommsTxMode::HighRateTx } else { CommsTxMode::Standby },
                alt_agl_m: 15_000.0,
                active_rcs_count: if peak_load { 4 } else { 0 },
                main_thrusting: peak_load,
                gimbal_activity: if peak_load { 0.85 } else { 0.0 },
                met_s: t,
            };
            sys.eps.step(0.5, RealismPreset::Realistic, inp);
            let settling_a = if (70.0..85.0).contains(&t) { 1.5 } else { 0.0 };
            sys.propulsion.lox.step_stratification(45.0, settling_a, 0.5, true);
            v_pts.push((t, sys.eps.battery.bus_voltage_v));
            p_pts.push((t, (sys.propulsion.lox.pressure_bar - p0) * 15.0 + 27.5));
        }
        draw_line_plot(
            &out_dir.join("05b_eps_2rc_sag_and_cryo_plot.png"),
            "2-RC Thevenin Battery Voltage Sag & 2-Zone Stratified Cryo Settling Shift",
            "Time (s)  [Peak TVC/Tx: 35..95 s | Ullage Settling Pulse: 70..85 s]",
            "Bus Voltage (V) / Scaled Cryo dP",
            &[
                ("EPS Bus Voltage (2-RC Sag + Recovery)", [246, 198, 78], v_pts),
                ("Stratified LOX Pressure Shift (scaled)", [120, 204, 240], p_pts),
            ],
        );
    }

    // ── Shot 5c: NAC Regional Patch Loader Verification Report ─────────────────────────
    {
        let mut cache = render::nac_patch::NacPatchCache::new(Path::new("/tmp/nonexistent_nac_root"), 16 * 1024 * 1024);
        let fallback_ok = cache.get_or_load("nobile_rim").is_none();
        let w_center = render::nac_patch::radial_feather_weight(0.0, 0.25);
        let w_mid = render::nac_patch::radial_feather_weight(0.85, 0.25);
        let w_edge = render::nac_patch::radial_feather_weight(1.0, 0.25);
        let report = format!(
            "Phase 10 LROC NAC Regional Patch Loader Verification Report\n             ===========================================================\n             - LRU VRAM Cache Cap: 16 MiB (strictly bounded VRAM)\n             - Missing-pack graceful fallback: {} (returns None cleanly; renderer falls back to global LRO WAC/LDEM .pak)\n             - Radial feather blend weights (feather_frac=0.25): center={:.3}, rim_blend={:.3}, edge={:.3}\n             - CLI builder: cargo run --release -p assets-tooling --bin pack_lroc_nac\n",
            if fallback_ok { "PASS" } else { "FAIL" },
            w_center,
            w_mid,
            w_edge,
        );
        std::fs::write(out_dir.join("05c_nac_patch_verification_report.txt"), report).expect("write nac report");
    }

    frame_ms.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let p50 = frame_ms.get(frame_ms.len() / 2).copied().unwrap_or(0.0);
    let p95 = frame_ms.get((frame_ms.len() * 95) / 100).copied().unwrap_or(p50);
    let mut f = std::fs::File::create(out_dir.join("timing_summary.txt")).expect("create timing_summary");
    writeln!(f, "Phase 10 1080p Capture Timing Summary ({} frames)", frame_ms.len()).ok();
    writeln!(f, "p50 = {:.2} ms  ({:.1} FPS)", p50, if p50 > 0.0 { 1000.0 / p50 } else { 0.0 }).ok();
    writeln!(f, "p95 = {:.2} ms  ({:.1} FPS)", p95, if p95 > 0.0 { 1000.0 / p95 } else { 0.0 }).ok();
    writeln!(f, "\n{}", timing_log).ok();
    eprintln!("[phase10_captures] DONE — p50={p50:.2} ms, p95={p95:.2} ms -> {}", out_dir.display());
}
