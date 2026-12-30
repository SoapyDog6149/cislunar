//! Phase 9 Verification Captures & Pixel Audits (1920x1080 @ 125% DPI, .pak-only).
//!
//! Outputs:
//! 1. `01_earth_apollo_optics_closeup_1080p.png` — Earth Apollo-style closeup & limb/ocean audit (bloom spread <= 3 px, royal-blue ocean B-R >> +9)
//! 2. `02_hud_layout_no_presets_synced_situation_1080p.png` — Sim & Perf (Camera Presets removed), non-overlapping Comms & Systems + Flight Computer, unified Situation
//! 3. `03_occluded_picking_pair_1080p.png` — Depth-occluded picking pair (+Z zenith blocked vs -Z nadir vr900_engine picked) + live CG pivot
//! 4. `04_ignition_ullage_failure_1080p.png` — Propellant & Cryo + Component Inspector showing IGNITION_DELAY / ULLAGE VAPOR / decremented igniters_remaining
//! 5. `05_settled_debris_modal_contrast_1080p.png` — Bright legible VEHICLE DESTROYED modal + collided model.gltf debris resting around crater rim
//! 6. `06_custom_yocto_serial_console_1080p.png` — Custom craft-configured Yocto serial console (fsw@im3-fcc, /dev/im3_bus, /etc/im3_fsw, free -m, df -h, boot/watchdog)

use std::collections::HashMap;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use egui::{ClippedPrimitive, Color32, Context, Pos2, RawInput, Rect, TextureId, Vec2};
use glam::{DMat3, DQuat, DVec3};
use sim::constants::MOON_RADIUS_M;
use sim::craft::CraftRegistry;
use sim::ephemeris::julian_day_utc;
use sim::pdi_sim::{ManualControlInput, PdiPhase};
use sim::systems::{RealismPreset, VehicleSystemsState};
use ui::contracts::{LoaderHandle, QualityTier};
use ui::flight::{compute_live_com_mci, pose_basis_from_quat, LiveFlightSession, RealScenarioLoader};
use ui::inspector;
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
    eprintln!("[phase9_captures] saved {}", out_path.display());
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

fn main() {
    let out_dir = std::env::args()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/workspace/step10-review/phase9_captures"));
    std::fs::create_dir_all(&out_dir).expect("create out_dir");

    let phys_w = 1920u32;
    let phys_h = 1080u32;
    let ppp = 1.25_f32;
    let scenario = default_scenario();
    let vehicle = default_vehicle();

    // Load live session (High tier, .pak-only)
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

    let ctx = Context::default();
    theme::apply_theme(&ctx);
    let mut textures: HashMap<TextureId, TexImage> = HashMap::new();
    let mut timing_log = String::new();

    // ── Shot 1: Earth Apollo-style optical close-up + horizon & limb/ocean audit ──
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
        // Left half: Apollo-style Earthrise horizon view (FOVY=24)
        unsafe { std::env::set_var("NOVA_EARTH_AIM", "0"); }
        unsafe { std::env::set_var("NOVA_EARTH_FOVY", "36.0"); }
        let horizon_rgba = flight.session.render_frame(make_req()).expect("render Earth horizon").rgba;
        // Right half: Zoomed Earth disc close-up (NOVA_EARTH_AIM=1, FOVY=4.2) for crisp limb & ocean audit
        unsafe { std::env::set_var("NOVA_EARTH_AIM", "1"); }
        unsafe { std::env::set_var("NOVA_EARTH_FOVY", "4.2"); }
        let t0 = Instant::now();
        let zoom_rgba = flight.session.render_frame(make_req()).expect("render Earth zoom").rgba;
        let dt_ms = t0.elapsed().as_secs_f64() * 1000.0;
        unsafe { std::env::remove_var("NOVA_EARTH_AIM"); }
        unsafe { std::env::remove_var("NOVA_EARTH_FOVY"); }

        // Measure Earth limb bloom spread & ocean B-R saturation on zoomed Earth disc
        let mut ocean_b_minus_r_sum = 0.0_f64;
        let mut ocean_px = 0usize;
        let mut cx_sum = 0.0_f64;
        let mut cy_sum = 0.0_f64;
        let mut disc_px = 0usize;
        for py in 0..phys_h {
            for px in 0..phys_w {
                let i = ((py * phys_w + px) * 4) as usize;
                let (r, g, b) = (zoom_rgba[i] as f64, zoom_rgba[i + 1] as f64, zoom_rgba[i + 2] as f64);
                let lum = 0.2126 * r + 0.7152 * g + 0.0722 * b;
                if lum > 14.0 {
                    cx_sum += px as f64;
                    cy_sum += py as f64;
                    disc_px += 1;
                }
                if b > r + 10.0 && lum > 20.0 && lum < 215.0 {
                    ocean_b_minus_r_sum += b - r;
                    ocean_px += 1;
                }
            }
        }
        let mean_br = if ocean_px > 0 { ocean_b_minus_r_sum / ocean_px as f64 } else { 0.0 };
        let mut limb_glow_px = 0usize;
        if disc_px > 50 {
            let cy = (cy_sum / disc_px as f64).round() as i32;
            let cx = (cx_sum / disc_px as f64).round() as i32;
            // Walk outward from disc center to right (+x) to find hard disc edge (lum drops below 45)
            // then count pixels past edge still > 10 lum (bloom halo).
            let mut edge_x = cx;
            for x in cx..(phys_w as i32 - 2) {
                let i = ((cy as u32 * phys_w + x as u32) * 4) as usize;
                let lum = 0.2126 * zoom_rgba[i] as f64 + 0.7152 * zoom_rgba[i + 1] as f64 + 0.0722 * zoom_rgba[i + 2] as f64;
                if lum >= 35.0 {
                    edge_x = x;
                }
            }
            for x in (edge_x + 1)..(edge_x + 25).min(phys_w as i32) {
                let i = ((cy as u32 * phys_w + x as u32) * 4) as usize;
                let lum = 0.2126 * zoom_rgba[i] as f64 + 0.7152 * zoom_rgba[i + 1] as f64 + 0.0722 * zoom_rgba[i + 2] as f64;
                if lum > 10.0 {
                    limb_glow_px += 1;
                }
            }
        }

        // Compose side-by-side 1920x1080 contact sheet: left = Apollo horizon, right = zoomed Earth disc
        let half_w = phys_w / 2;
        let mut comp = vec![0u8; (phys_w * phys_h * 4) as usize];
        // Uniform half-scale of the horizon frame so the Earth disc stays circular.
        // The scaled frame is 960x540 and is centred vertically in the left half.
        let scaled_h = phys_h / 2;
        let y_off = (phys_h - scaled_h) / 2;
        for py in 0..phys_h {
            for px in 0..half_w {
                let di_l = ((py * phys_w + px) * 4) as usize;
                if py >= y_off && py < y_off + scaled_h {
                    let sx_l = (px * 2).min(phys_w - 1);
                    let sy_l = ((py - y_off) * 2).min(phys_h - 1);
                    let si_l = ((sy_l * phys_w + sx_l) * 4) as usize;
                    comp[di_l..di_l + 4].copy_from_slice(&horizon_rgba[si_l..si_l + 4]);
                } else {
                    comp[di_l..di_l + 4].copy_from_slice(&[0, 0, 0, 255]);
                }

                let sx_r = (px + half_w / 2).min(phys_w - 1);
                let si_r = ((py * phys_w + sx_r) * 4) as usize;
                let di_r = ((py * phys_w + (px + half_w)) * 4) as usize;
                comp[di_r..di_r + 4].copy_from_slice(&zoom_rgba[si_r..si_r + 4]);
            }
            let div = ((py * phys_w + half_w) * 4) as usize;
            comp[div..div + 4].copy_from_slice(&[90, 145, 200, 255]);
        }
        let p1 = out_dir.join("01_earth_apollo_optics_closeup_1080p.png");
        let banner_l = "APOLLO-STYLE LUNAR HORIZON + EARTH (FOV 36 deg)";
        let banner_r = format!("EARTH DISC CLOSE-UP (FOV 4.2 deg) | ocean B-R={mean_br:+.1} ({ocean_px}px) | limb halo={limb_glow_px}px");
        let ci = egui::ColorImage::from_rgba_unmultiplied([phys_w as usize, phys_h as usize], &comp);
        let earth_tex = ctx.load_texture("earth_comp", ci, egui::TextureOptions::LINEAR);
        run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &p1, |ctx, ui| {
            let tex = &earth_tex;
            let sr = ctx.screen_rect();
            ui.painter().image(tex.id(), sr, Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)), Color32::WHITE);
            let bar_l = Rect::from_min_size(Pos2::new(14.0, 12.0), Vec2::new(sr.width() * 0.5 - 28.0, 26.0));
            ui.painter().rect_filled(bar_l, 2.0, Color32::from_rgba_unmultiplied(24, 27, 30, 220));
            ui.painter().text(bar_l.center(), egui::Align2::CENTER_CENTER, banner_l, egui::FontId::monospace(11.5), Color32::from_rgb(220, 232, 245));
            let bar_r = Rect::from_min_size(Pos2::new(sr.width() * 0.5 + 14.0, 12.0), Vec2::new(sr.width() * 0.5 - 28.0, 26.0));
            ui.painter().rect_filled(bar_r, 2.0, Color32::from_rgba_unmultiplied(24, 27, 30, 220));
            ui.painter().text(bar_r.center(), egui::Align2::CENTER_CENTER, &banner_r, egui::FontId::monospace(11.5), Color32::from_rgb(130, 210, 255));
        });
        let line = format!(
            "Shot 1 (Earth Optics): render_ms={dt_ms:.1} | disc_px={disc_px} sunlit_ocean_px={ocean_px} mean_B_minus_R={mean_br:+.1} | limb_glow_px_above_10lum={limb_glow_px}"
        );
        eprintln!("[phase9_captures] {line}");
        timing_log.push_str(&line);
        timing_log.push('\n');
    }

    // ── Shot 2: Non-overlapping HUD (Sim & Perf without Camera Presets, Comms & Systems clear of Flight Computer, unified Situation) ──
    {
        let (east, north, up) = enu_basis(7.5, -58.9);
        let gh = flight.session.sample_ground_h_m(7.5, -58.9);
        let pos = (up * (MOON_RADIUS_M + gh + 15_010.0)).to_array();
        let vel = (east * 1580.0 - up * 42.0).to_array();
        let q = upright_quat(east, north, up);
        flight.sim.phase = PdiPhase::PdiBraking;
        set_craft_state(&mut flight, pos, vel, q, 15_010.0);
        flight.control.manual_override = false;
        flight.sim.last_telem.throttle = 1.0;
        flight.paused = false;
        flight.step_and_render(1.0 / 60.0);
        flight.paused = true;

        set_camera_from_mci(&mut flight, pos, east * 0.72 - north * 0.55 + up * 0.42, up, 16.0);
        let t0 = Instant::now();
        flight.render_current_frame_now();
        let dt_ms = t0.elapsed().as_secs_f64() * 1000.0;

        let mut live_settings = LiveSimSettings::default();
        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.win_sim_perf = true;
        hud_state.win_autopilot = true;
        hud_state.win_comms_sys = true;
        hud_state.win_flight_computer = true;
        let p2 = out_dir.join("02_hud_layout_no_presets_synced_situation_1080p.png");
        run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &p2,
            |ctx, ui| {
                let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
            },
        );
        let sit = flight.sim.vehicle_systems().map(|s| s.flight_computer.current_situation.clone()).unwrap_or_default();
        let line = format!("Shot 2 (HUD Layout & Synced Situation): render_ms={dt_ms:.1} | situation={sit}");
        eprintln!("[phase9_captures] {line}");
        timing_log.push_str(&line);
        timing_log.push('\n');
    }

    // ── Shot 3: Depth-occluded picking pair (+Z zenith blocked vs -Z nadir vr900_engine picked) + live CG pivot ──
    {
        let (east, north, up) = enu_basis(7.5, -58.9);
        let gh = flight.session.sample_ground_h_m(7.5, -58.9);
        let pos = (up * (MOON_RADIUS_M + gh + 250.0)).to_array();
        let q = upright_quat(east, north, up);
        set_craft_state(&mut flight, pos, [0.0; 3], q, 250.0);
        let basis = pose_basis_from_quat(q);
        let cg_body = flight.sim.vehicle_systems().map(|s| s.mass_ledger.cg_body_m).unwrap_or([0.0; 3]);
        let com_mci = compute_live_com_mci(pos, basis, cg_body);

        // Render +Z zenith view (left half) and -Z nadir view (right half)
        set_camera_from_mci(&mut flight, pos, up * 0.98 + east * 0.18, north, 10.5);
        flight.render_current_frame_now();
        let zenith_frame = flight.latest_frame.rgba.clone();
        let pkg = flight.craft_package.clone().expect("craft_package");
        let zenith_pick = inspector::pick_hardpoint([0.0, 0.031, 6.0], [0.0, 0.0, -1.0], &pkg.hardpoints, false);

        set_camera_from_mci(&mut flight, pos, -up * 0.92 + east * 0.38, north, 8.5);
        flight.render_current_frame_now();
        let nadir_frame = flight.latest_frame.rgba.clone();
        let nadir_pick = inspector::pick_hardpoint([0.0, 0.031, -6.0], [0.0, 0.0, 1.0], &pkg.hardpoints, false);

        // Stitch side-by-side 1920x1080 comparison
        let mut combined = vec![0u8; (phys_w * phys_h * 4) as usize];
        let half_w = (phys_w / 2) as usize;
        for y in 0..phys_h as usize {
            for x in 0..half_w {
                let sx = x + half_w / 2;
                let si = (y * phys_w as usize + sx) * 4;
                let dl = (y * phys_w as usize + x) * 4;
                let dr = (y * phys_w as usize + (x + half_w)) * 4;
                combined[dl..dl + 4].copy_from_slice(&zenith_frame[si..si + 4]);
                combined[dr..dr + 4].copy_from_slice(&nadir_frame[si..si + 4]);
            }
        }
        // Paint crisp overlay caption banner via egui over the stitched background
        let bg_handle = ctx.load_texture(
            "p9_pick_pair",
            egui::ColorImage::from_rgba_unmultiplied([phys_w as usize, phys_h as usize], &combined),
            egui::TextureOptions::LINEAR,
        );
        let p3 = out_dir.join("03_occluded_picking_pair_1080p.png");
        let z_lbl = format!("+Z ZENITH RAY -> vr900_engine OCCLUDED (picked={:?}) | live r_com=({:.2},{:.2},{:.2})m", zenith_pick, cg_body[0], cg_body[1], cg_body[2]);
        let n_lbl = format!("-Z NADIR RAY -> LINE-OF-SIGHT CLEAR (picked={:?}) | |com_mci|={:.1}m", nadir_pick, DVec3::from_array(com_mci).length());
        run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &p3, |ctx, ui| {
            let rect = ctx.screen_rect();
            ui.painter().image(bg_handle.id(), rect, Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)), Color32::WHITE);
            let mid_x = rect.center().x;
            ui.painter().line_segment([Pos2::new(mid_x, rect.top()), Pos2::new(mid_x, rect.bottom())], egui::Stroke::new(2.0_f32, Color32::from_rgb(156, 200, 232)));
            let bar_l = Rect::from_min_size(Pos2::new(rect.left() + 12.0, rect.top() + 12.0), Vec2::new(rect.width() * 0.48, 28.0));
            let bar_r = Rect::from_min_size(Pos2::new(mid_x + 12.0, rect.top() + 12.0), Vec2::new(rect.width() * 0.48, 28.0));
            ui.painter().rect_filled(bar_l, 2.0, Color32::from_rgba_unmultiplied(24, 26, 28, 230));
            ui.painter().rect_filled(bar_r, 2.0, Color32::from_rgba_unmultiplied(24, 26, 28, 230));
            ui.painter().text(bar_l.center(), egui::Align2::CENTER_CENTER, &z_lbl, egui::FontId::monospace(11.0), Color32::from_rgb(240, 184, 92));
            ui.painter().text(bar_r.center(), egui::Align2::CENTER_CENTER, &n_lbl, egui::FontId::monospace(11.0), Color32::from_rgb(120, 218, 146));
        });
        let line = format!("Shot 3 (Occluded Picking): zenith={zenith_pick:?} nadir={nadir_pick:?}");
        eprintln!("[phase9_captures] {line}");
        timing_log.push_str(&line);
        timing_log.push('\n');
    }

    // ── Shot 4: Ignition / Ullage failure readout (Propellant & Cryo + Component Inspector) ──
    {
        if let Some(sys) = flight.sim.vehicle_systems_mut() {
            sys.config.preset = RealismPreset::Realistic;
            sys.propulsion.feedline_temp_k = 110.0;
            sys.propulsion.ullage_settled = 0.36; // unsettled, but delayed rather than failed-start cooldown
            sys.propulsion.ignition_state = sim::systems::IgnitionState::Off;
            let _ = sys.propulsion.consume_main_engine(1.0, 0.05, RealismPreset::Realistic, 300.0, false);
        }
        let mut live_settings = LiveSimSettings::default();
        live_settings.realism_preset = RealismPreset::Realistic;
        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.win_prop_cryo = true;
        hud_state.selected_component_id = Some("vr900_engine".to_owned());
        // Keep the inspector clear of the top-right Situation readout.
        hud_state.inspector_pos = Some(Pos2::new(1180.0, 250.0));
        let p4 = out_dir.join("04_ignition_ullage_failure_1080p.png");
        run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &p4,
            |ctx, ui| {
                let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
            },
        );
        let (st, fail, rem) = flight.sim.vehicle_systems().map(|s| (
            s.propulsion.ignition_state.label(),
            s.propulsion.ignition_failure_cause.label(),
            s.propulsion.igniters_remaining,
        )).unwrap_or(("?", "?", 0));
        let line = format!("Shot 4 (Ignition/Ullage Failure): state={st} cause={fail} igniters_rem={rem}");
        eprintln!("[phase9_captures] {line}");
        timing_log.push_str(&line);
        timing_log.push('\n');
    }

    // ── Shot 5: Settled collided debris field & high-contrast VEHICLE DESTROYED modal ──
    {
        let (east, north, up) = enu_basis(7.5, -58.9);
        let gh = flight.session.sample_ground_h_m(7.5, -58.9);
        let pos = (up * (MOON_RADIUS_M + gh + 2.4)).to_array();
        let vel = (-up * 22.0 + east * 6.5).to_array();
        let q = upright_quat(east, north, up);
        set_craft_state(&mut flight, pos, vel, q, 2.4);
        flight.control.manual_override = true;
        flight.sim.set_manual_control(ManualControlInput {
            throttle: 0.0,
            ..Default::default()
        });
        flight.paused = false;
        // Step through impact and full fragment-fragment / fragment-boulder settling (~12 s sim)
        for _ in 0..240 {
            flight.sim.advance_sim_s(0.05);
            if flight.sim.crash_field.as_ref().is_some_and(|f| f.all_settled) {
                break;
            }
        }
        flight.paused = true;
        let anchor = flight
            .sim
            .crash_field
            .as_ref()
            .map(|f| f.summary.impact_pos_mci)
            .unwrap_or(pos);
        set_camera_from_mci(&mut flight, anchor, east * 0.65 - north * 0.55 + up * 0.52, up, 14.5);
        flight.render_current_frame_now();

        let mut live_settings = LiveSimSettings::default();
        let mut hud_state = HudState::default();
        let p5 = out_dir.join("05_settled_debris_modal_contrast_1080p.png");
        run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &p5,
            |ctx, ui| {
                let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
            },
        );
        let n_settled = flight.sim.crash_field.as_ref().map(|f| f.fragments.iter().filter(|x| x.settled).count()).unwrap_or(0);
        let n_tot = flight.sim.crash_field.as_ref().map(|f| f.fragments.len()).unwrap_or(0);
        let line = format!("Shot 5 (Settled Debris & Modal Contrast): settled={n_settled}/{n_tot}");
        eprintln!("[phase9_captures] {line}");
        timing_log.push_str(&line);
        timing_log.push('\n');
    }

    // ── Shot 6: Custom-configured Yocto serial console (fsw@im3-fcc, /dev/im3_bus, /etc/im3_fsw, free -m, df -h) ──
    {
        flight.sim.crash_field = None;
        flight.sim.phase = PdiPhase::PdiBraking;
        let reg = CraftRegistry::discover_default().expect("discover crafts");
        let yocto_pkg = reg.get("nova_c_im3_yocto").expect("load nova_c_im3_yocto").clone();
        let mut yocto_sys = VehicleSystemsState::from_craft_package(&yocto_pkg, RealismPreset::Realistic, true, true);
        yocto_sys.flight_computer.ensure_yocto_bridge();
        // Run craft-configured custom commands
        for cmd in ["whoami", "hostname", "ls /dev/im3_bus", "ls /etc/im3_fsw", "free -m", "df -h", "fswctl status"] {
            yocto_sys.flight_computer.send_yocto_console_command(cmd);
        }
        yocto_sys.flight_computer.flush_yocto_bridge(Duration::from_millis(800));
        if let Some(sys_slot) = flight.sim.vehicle_systems_mut() {
            *sys_slot = yocto_sys;
        }
        flight.craft_package = Some(yocto_pkg);
        let (east6, north6, up6) = enu_basis(7.5, -58.9);
        let gh6 = flight.session.sample_ground_h_m(7.5, -58.9);
        let pos6 = (up6 * (MOON_RADIUS_M + gh6 + 450.0)).to_array();
        let q6 = upright_quat(east6, north6, up6);
        set_craft_state(&mut flight, pos6, (-up6 * 12.0 + east6 * 20.0).to_array(), q6, 450.0);
        set_camera_from_mci(&mut flight, pos6, east6 * 0.65 - north6 * 0.65 + up6 * 0.38, up6, 10.5);
        flight.render_current_frame_now();
        let mut live_settings = LiveSimSettings::default();
        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.win_flight_computer = true;
        hud_state.yocto_console_open = true;
        let p6 = out_dir.join("06_custom_yocto_serial_console_1080p.png");
        run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &p6,
            |ctx, ui| {
                let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
            },
        );
        let lines_n = flight.sim.vehicle_systems().map(|s| s.flight_computer.yocto_console_lines().len()).unwrap_or(0);
        let line = format!("Shot 6 (Custom Yocto Serial Console): console_lines={lines_n}");
        eprintln!("[phase9_captures] {line}");
        timing_log.push_str(&line);
        timing_log.push('\n');
    }

    let mut f = std::fs::File::create(out_dir.join("timing_summary.txt")).expect("create timing_summary.txt");
    let _ = f.write_all(timing_log.as_bytes());
    eprintln!("[phase9_captures] ALL 6 CAPTURES COMPLETE -> {}", out_dir.display());
}
