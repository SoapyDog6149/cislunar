//! Phase 14a.3 — Standards-Compliant Interactive Schematics & HMI captures at 1920x1080.
//!
//! Supports `--init-synth-pak <dir>` to generate a minimal lossless 6-face L0 `height_l0_l8.pak`
//! so `RealScenarioLoader` runs deterministically without external lunar terrain archives.

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant};

use egui::{Align2, ClippedPrimitive, Color32, Context, FontId, Pos2, RawInput, Rect, TextureId, Vec2};
use sim::schematics::{load_or_generate_for_craft, SchematicDomain};
use sim::systems::hardware::{HardwareTargetKind, PinFaultCommand, PinFaultKind};
use sim::systems::RealismPreset;
use ui::contracts::{LoaderHandle, QualityTier};
use ui::flight::{LiveFlightSession, RealScenarioLoader};
use ui::live_settings::{FloatingWindowState, LiveSimSettings};
use ui::mock::{default_scenario, default_vehicle};
use ui::schematics::{
    compile_bindings, draw_schematic_canvas, draw_symbol_legend_sheet, CrossProbeState,
    SchematicViewportState,
};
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
                Self {
                    w: c.size[0],
                    h: c.size[1],
                    rgba,
                }
            }
            egui::ImageData::Font(f) => {
                let mut rgba = Vec::with_capacity(f.pixels.len() * 4);
                for a in &f.pixels {
                    let v = (*a * 255.0) as u8;
                    rgba.extend_from_slice(&[255, 255, 255, v]);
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
        for row in 0..patch.h {
            let dy = pos[1] + row;
            if dy >= self.h {
                break;
            }
            for col in 0..patch.w {
                let dx = pos[0] + col;
                if dx >= self.w {
                    break;
                }
                let si = (row * patch.w + col) * 4;
                let di = (dy * self.w + dx) * 4;
                self.rgba[di..di + 4].copy_from_slice(&patch.rgba[si..si + 4]);
            }
        }
    }

    fn sample_bilinear(&self, u: f32, v: f32) -> [f32; 4] {
        if self.w == 0 || self.h == 0 {
            return [1.0; 4];
        }
        let x = (u.clamp(0.0, 1.0) * (self.w as f32 - 1.0)).max(0.0);
        let y = (v.clamp(0.0, 1.0) * (self.h as f32 - 1.0)).max(0.0);
        let x0 = x.floor() as usize;
        let y0 = y.floor() as usize;
        let x1 = (x0 + 1).min(self.w - 1);
        let y1 = (y0 + 1).min(self.h - 1);
        let fx = x - x0 as f32;
        let fy = y - y0 as f32;
        let samp = |xx: usize, yy: usize| -> [f32; 4] {
            let i = (yy * self.w + xx) * 4;
            [
                self.rgba[i] as f32 / 255.0,
                self.rgba[i + 1] as f32 / 255.0,
                self.rgba[i + 2] as f32 / 255.0,
                self.rgba[i + 3] as f32 / 255.0,
            ]
        };
        let c00 = samp(x0, y0);
        let c10 = samp(x1, y0);
        let c01 = samp(x0, y1);
        let c11 = samp(x1, y1);
        let mut out = [0.0; 4];
        for i in 0..4 {
            let a = c00[i] * (1.0 - fx) + c10[i] * fx;
            let b = c01[i] * (1.0 - fx) + c11[i] * fx;
            out[i] = a * (1.0 - fy) + b * fy;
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
        fb[i] = 10;
        fb[i + 1] = 14;
        fb[i + 2] = 20;
        fb[i + 3] = 255;
    }
    for prim in primitives {
        let egui::epaint::Primitive::Mesh(mesh) = &prim.primitive else {
            continue;
        };
        let clip = prim.clip_rect;
        let cx0 = (clip.min.x * ppp).floor().max(0.0) as i32;
        let cy0 = (clip.min.y * ppp).floor().max(0.0) as i32;
        let cx1 = (clip.max.x * ppp).ceil().min(w as f32) as i32;
        let cy1 = (clip.max.y * ppp).ceil().min(h as f32) as i32;
        if cx0 >= cx1 || cy0 >= cy1 {
            continue;
        }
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
            if area.abs() < 1e-6 {
                continue;
            }
            let inv_area = 1.0 / area;
            let bx0 = x0.min(x1).min(x2).floor().max(cx0 as f32) as i32;
            let by0 = y0.min(y1).min(y2).floor().max(cy0 as f32) as i32;
            let bx1 = x0.max(x1).max(x2).ceil().min(cx1 as f32) as i32;
            let by1 = y0.max(y1).max(y2).ceil().min(cy1 as f32) as i32;
            let to_f = |c: Color32| -> [f32; 4] {
                [
                    c.r() as f32 / 255.0,
                    c.g() as f32 / 255.0,
                    c.b() as f32 / 255.0,
                    c.a() as f32 / 255.0,
                ]
            };
            let (c0, c1, c2) = (to_f(v0.color), to_f(v1.color), to_f(v2.color));
            for py in by0..by1 {
                let fy = py as f32 + 0.5;
                for px in bx0..bx1 {
                    let fx = px as f32 + 0.5;
                    let w0 = ((x1 - fx) * (y2 - fy) - (x2 - fx) * (y1 - fy)) * inv_area;
                    let w1 = ((x2 - fx) * (y0 - fy) - (x0 - fx) * (y2 - fy)) * inv_area;
                    let w2 = 1.0 - w0 - w1;
                    if w0 < -1e-4 || w1 < -1e-4 || w2 < -1e-4 {
                        continue;
                    }
                    let u = v0.uv.x * w0 + v1.uv.x * w1 + v2.uv.x * w2;
                    let v = v0.uv.y * w0 + v1.uv.y * w1 + v2.uv.y * w2;
                    let ts = tex.map(|t| t.sample_bilinear(u, v)).unwrap_or([1.0; 4]);
                    let vc = [
                        c0[0] * w0 + c1[0] * w1 + c2[0] * w2,
                        c0[1] * w0 + c1[1] * w1 + c2[1] * w2,
                        c0[2] * w0 + c1[2] * w1 + c2[2] * w2,
                        c0[3] * w0 + c1[3] * w1 + c2[3] * w2,
                    ];
                    let a = (vc[3] * ts[3]).clamp(0.0, 1.0);
                    if a <= 1e-4 {
                        continue;
                    }
                    let di = ((py as u32 * w + px as u32) * 4) as usize;
                    let dst = &mut fb[di..di + 4];
                    let inv = 1.0 - a;
                    dst[0] = ((dst[0] as f32) * inv + vc[0] * ts[0] * a * 255.0).round() as u8;
                    dst[1] = ((dst[1] as f32) * inv + vc[1] * ts[1] * a * 255.0).round() as u8;
                    dst[2] = ((dst[2] as f32) * inv + vc[2] * ts[2] * a * 255.0).round() as u8;
                    dst[3] = 255;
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
            time: Some(pass as f64 * 0.12 + 0.5),
            ..Default::default()
        };
        raw.viewports
            .entry(egui::ViewportId::ROOT)
            .or_default()
            .native_pixels_per_point = Some(ppp);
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
    eprintln!("[phase14a3] saved {}", out_path.display());
    fb
}

fn simulate_colorblind(rgba: &[u8], mode: &str) -> Vec<u8> {
    let (l0, l1, l2, m0, m1, m2, s0, s1, s2) = match mode {
        "protanopia" => (0.56667, 0.43333, 0.0, 0.55833, 0.44167, 0.0, 0.0, 0.24167, 0.75833),
        _ => (0.625, 0.375, 0.0, 0.70, 0.30, 0.0, 0.0, 0.30, 0.70),
    };
    let mut out = rgba.to_vec();
    for px in out.chunks_exact_mut(4) {
        let r = px[0] as f32 / 255.0;
        let g = px[1] as f32 / 255.0;
        let b = px[2] as f32 / 255.0;
        let nr = (l0 * r + l1 * g + l2 * b).clamp(0.0, 1.0);
        let ng = (m0 * r + m1 * g + m2 * b).clamp(0.0, 1.0);
        let nb = (s0 * r + s1 * g + s2 * b).clamp(0.0, 1.0);
        px[0] = (nr * 255.0).round() as u8;
        px[1] = (ng * 255.0).round() as u8;
        px[2] = (nb * 255.0).round() as u8;
    }
    out
}

fn save_rgba(path: &Path, w: u32, h: u32, rgba: Vec<u8>) {
    let img = image::RgbaImage::from_raw(w, h, rgba).expect("valid rgba");
    img.save(path).expect("save png");
    eprintln!("[phase14a3] saved {}", path.display());
}

fn init_synth_pak(dir: &Path) {
    use render::pak::{compress_tile, TileKey, TileKind, TilePakWriter, HEIGHT_TILE_DIM};
    std::fs::create_dir_all(dir).expect("create synth pak dir");
    let pak_path = dir.join("height_l0_l8.pak");
    let mut raw = vec![0u8; HEIGHT_TILE_DIM * HEIGHT_TILE_DIM * 2];
    for ch in raw.chunks_exact_mut(2) {
        let b = 32768u16.to_le_bytes();
        ch[0] = b[0];
        ch[1] = b[1];
    }
    let (comp, codec) = compress_tile(TileKind::HeightR16, &raw, 1).expect("compress synth L0 tile");
    let mut writer = TilePakWriter::create(&pak_path).expect("create height_l0_l8.pak");
    for face in 0u8..6 {
        let key = TileKey::new(TileKind::HeightR16, 0, face, 0, 0);
        writer
            .write_compressed_entry(key, &comp, raw.len() as u32, codec)
            .expect("write L0 face");
    }
    let (bytes, count) = writer.finish().expect("finish synth pak");
    eprintln!(
        "[phase14a3] initialized synth pak {} ({count} L0 faces, {bytes} B)",
        pak_path.display()
    );
}

fn load_flight(craft_id: &str, phys_w: u32, phys_h: u32) -> LiveFlightSession {
    let scenario = default_scenario();
    let mut loader = RealScenarioLoader::default();
    loader.start_with_craft_and_realism(
        &scenario,
        craft_id,
        QualityTier::High,
        RealismPreset::Realistic,
        phys_w,
        phys_h,
    );
    let started = Instant::now();
    loop {
        loader.tick(1.0 / 60.0);
        let prog = loader.progress();
        if prog.stage_caption.starts_with("Load error:") {
            panic!("RealScenarioLoader failed for {craft_id}: {}", prog.stage_caption);
        }
        if prog.finished {
            break;
        }
        if started.elapsed() > Duration::from_secs(180) {
            panic!(
                "RealScenarioLoader timed out (>180 s) for {craft_id}: {:.0}% '{}'",
                prog.fraction * 100.0,
                prog.stage_caption
            );
        }
        thread::sleep(Duration::from_millis(25));
    }
    *loader.take_ready_flight().expect("live flight session")
}

fn find_rail_idx(sys: &sim::systems::VehicleSystemsState, needle: &str) -> Option<usize> {
    sys.hardware
        .power
        .rail_ids
        .iter()
        .position(|id| id.to_ascii_lowercase().contains(needle))
}

fn make_2x2_before_after(
    ctx: &Context,
    textures: &mut HashMap<TextureId, TexImage>,
    ppp: f32,
    out_path: &Path,
    before_dir: &Path,
    after_dir: &Path,
    phys_w: u32,
    phys_h: u32,
) {
    let b_multi = before_dir.join("02_multifault_cw_prop_elec_bus_1080p.png");
    let b_bus = before_dir.join("05_bus_avionics_schematic_1080p.png");
    let a_prop = after_dir.join("01_prop_pid_idle_vs_active_burn_1080p.png");
    let a_eps = after_dir.join("02_eps_sld_1080p.png");
    let a_bus = after_dir.join("03_bus_orthogonal_all_1080p.png");
    let a_multi = after_dir.join("05_multifault_overview_1080p.png");

    let mut canvas = image::RgbaImage::from_pixel(phys_w, phys_h, image::Rgba([0x0A, 0x0E, 0x14, 0xFF]));
    let cell_w = phys_w / 2 - 6;
    let hdr_h = 30u32;
    let cell_h = phys_h / 2 - 6 - hdr_h;

    let blit_crop = |dst: &mut image::RgbaImage, path: &Path, crop: (u32, u32, u32, u32), dx: u32, dy: u32| {
        if let Ok(img) = image::open(path) {
            let rgba = img.to_rgba8();
            let cw = crop.2.min(rgba.width().saturating_sub(crop.0)).max(1);
            let ch = crop.3.min(rgba.height().saturating_sub(crop.1)).max(1);
            let sub = image::imageops::crop_imm(&rgba, crop.0, crop.1, cw, ch).to_image();
            let resized = image::imageops::resize(&sub, cell_w, cell_h, image::imageops::FilterType::Lanczos3);
            image::imageops::overlay(dst, &resized, dx as i64, dy as i64);
        }
    };

    // Row 0: PROP & EPS (left half = BEFORE 0c1c2ab crop, right half = AFTER 14a.3)
    blit_crop(&mut canvas, &b_multi, (0, 35, 370, 610), 2, hdr_h + 2);
    let mut tr = image::RgbaImage::from_pixel(cell_w, cell_h, image::Rgba([0x0A, 0x0E, 0x14, 0xFF]));
    if let Ok(p_img) = image::open(&a_prop) {
        let rgba = p_img.to_rgba8();
        let sub = image::imageops::crop_imm(&rgba, 960, 0, 960, 1080).to_image();
        let rs = image::imageops::resize(&sub, cell_w / 2 - 2, cell_h, image::imageops::FilterType::Lanczos3);
        image::imageops::overlay(&mut tr, &rs, 0, 0);
    }
    if let Ok(e_img) = image::open(&a_eps) {
        let rgba = e_img.to_rgba8();
        let sub = image::imageops::crop_imm(&rgba, 460, 40, 960, 980).to_image();
        let rs = image::imageops::resize(&sub, cell_w / 2 - 2, cell_h, image::imageops::FilterType::Lanczos3);
        image::imageops::overlay(&mut tr, &rs, (cell_w / 2 + 2) as i64, 0);
    }
    image::imageops::overlay(&mut canvas, &tr, (phys_w / 2 + 4) as i64, (hdr_h + 2) as i64);

    // Row 1: BUS spiderweb vs orthogonal Manhattan + 45° hazard tape
    blit_crop(&mut canvas, &b_bus, (340, 290, 960, 660), 2, phys_h / 2 + hdr_h + 4);
    blit_crop(&mut canvas, &a_bus, (440, 185, 1020, 780), phys_w / 2 + 4, phys_h / 2 + hdr_h + 4);
    let _ = a_multi;

    let color_img = egui::ColorImage::from_rgba_unmultiplied(
        [phys_w as usize, phys_h as usize],
        canvas.as_raw(),
    );
    let bg_tex = ctx.load_texture("before_after_bg", color_img, egui::TextureOptions::LINEAR);
    let hw_log = (phys_w as f32 / ppp) * 0.5;
    let hh_log = (phys_h as f32 / ppp) * 0.5;
    let hdr_log = hdr_h as f32 / ppp;

    run_egui_capture(ctx, textures, phys_w, phys_h, ppp, out_path, |_ctx, ui| {
        let full = ui.max_rect();
        let p = ui.painter();
        p.image(
            bg_tex.id(),
            full,
            Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)),
            Color32::WHITE,
        );
        let headers = [
            (Rect::from_min_size(Pos2::new(0.0, 0.0), Vec2::new(hw_log - 1.0, hdr_log)), "BEFORE 0c1c2ab: PROP + EPS", theme::TEXT_SECONDARY),
            (Rect::from_min_size(Pos2::new(hw_log + 1.0, 0.0), Vec2::new(hw_log - 1.0, hdr_log)), "AFTER 14a.3: PROP P&ID + IEEE 315 EPS", theme::ACT_CYAN),
            (Rect::from_min_size(Pos2::new(0.0, hh_log + 1.0), Vec2::new(hw_log - 1.0, hdr_log)), "BEFORE 0c1c2ab: BUS SPIDERWEB + DASHED BOX", theme::TEXT_SECONDARY),
            (Rect::from_min_size(Pos2::new(hw_log + 1.0, hh_log + 1.0), Vec2::new(hw_log - 1.0, hdr_log)), "AFTER 14a.3: ORTHOGONAL BUS + 45° HAZARD TAPE", theme::ACT_CYAN),
        ];
        for (hr, label, col) in headers {
            p.rect_filled(hr, egui::CornerRadius::ZERO, theme::BG_HEADER);
            p.line_segment(
                [hr.left_bottom(), hr.right_bottom()],
                egui::Stroke::new(1.0, theme::BORDER_HAIRLINE),
            );
            p.text(
                Pos2::new(hr.left() + 10.0, hr.center().y),
                Align2::LEFT_CENTER,
                label,
                FontId::monospace(10.0),
                col,
            );
        }
        p.line_segment(
            [Pos2::new(0.0, hh_log), Pos2::new(full.right(), hh_log)],
            egui::Stroke::new(2.0, theme::ACT_CYAN),
        );
        p.line_segment(
            [Pos2::new(hw_log, 0.0), Pos2::new(hw_log, full.bottom())],
            egui::Stroke::new(2.0, theme::ACT_CYAN),
        );
    });
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() >= 3 && args[1] == "--init-synth-pak" {
        init_synth_pak(Path::new(&args[2]));
        return;
    }

    let out_dir = PathBuf::from(
        args.get(1)
            .map(String::as_str)
            .unwrap_or("/tmp/phase14a3_captures"),
    );
    std::fs::create_dir_all(&out_dir).expect("out_dir");

    let phys_w = 1920u32;
    let phys_h = 1080u32;
    let ppp = 1.25_f32;
    let ctx = Context::default();
    theme::apply_theme(&ctx);
    let mut textures: HashMap<TextureId, TexImage> = HashMap::new();

    // ── 00 Symbol Legend Sheet (all symbols × all 14 SymbolStates) ──
    run_egui_capture(
        &ctx,
        &mut textures,
        phys_w,
        phys_h,
        ppp,
        &out_dir.join("00_symbol_legend_sheet_1080p.png"),
        |_ctx, ui| {
            let full = ui.max_rect();
            draw_symbol_legend_sheet(ui, full);
        },
    );

    let scenario = default_scenario();
    let vehicle = default_vehicle();
    let mut live_settings = LiveSimSettings::default();
    live_settings.quality_tier = QualityTier::High;
    live_settings.hud_scale = 1.0;
    live_settings.glass_opacity = 0.92;
    live_settings.realism_preset = RealismPreset::Realistic;
    live_settings.selected_craft_id = "nova_c".to_owned();

    let mut flight = load_flight("nova_c", phys_w, phys_h);
    let mut viewport_tex: Option<egui::TextureHandle> = None;

    // Seed 24 s of telemetry history for rolling sparklines
    let mut seeded_hmi = ui::hmi_panels::HmiHudState::default();
    for _ in 0..48 {
        let _ = flight.sim.advance_sim_s(0.5);
        ui::hmi_panels::update_hmi_telemetry_and_alerts(&flight, &mut seeded_hmi);
    }

    // ── 01 PROP P&ID Idle vs Active Burn side-by-side ──
    {
        let pkg = flight.craft_package.clone().expect("nova_c package");
        let sch = load_or_generate_for_craft(&pkg).expect("nova_c schematics");
        let mut idle_sys = flight.sim.vehicle_systems().expect("sys").clone();
        idle_sys.nozzle_thermal.temp_k.fill(290.0);
        idle_sys.propulsion.slosh.disp_m = [0.0, 0.0];
        if let Some(n) = idle_sys.thermal.nodes.iter_mut().find(|n| n.id == sim::systems::thermal::ThermalNodeId::Vr900Chamber) {
            n.temp_k = 290.0;
        }
        let idle_binds = compile_bindings(&sch.prop, &idle_sys);

        let mut burn_sys = idle_sys.clone();
        burn_sys.propulsion.lox.manual_vent = false;
        burn_sys.propulsion.slosh.disp_m = [0.10, -0.09];
        burn_sys.mass_ledger.slosh_omega_rad_s = 2.4;
        if let Some(n) = burn_sys.thermal.nodes.iter_mut().find(|n| n.id == sim::systems::thermal::ThermalNodeId::Vr900Chamber) {
            n.temp_k = 1420.0;
        }
        for i in 0..burn_sys.nozzle_thermal.temp_k.len() {
            let f = i as f32 / (burn_sys.nozzle_thermal.temp_k.len() - 1) as f32;
            burn_sys.nozzle_thermal.temp_k[i] = 1520.0 - f * 740.0;
        }
        for i in 0..burn_sys.hardware.valves.valve_ids.len() {
            let id = &burn_sys.hardware.valves.valve_ids[i];
            if id.contains("lv_") || id.contains("tv_") {
                burn_sys.hardware.valves.valve_cmd_open[i] = 1.0;
                burn_sys.hardware.valves.valve_pintle_pos[i] = 0.85;
                burn_sys.hardware.valves.valve_microswitch_open[i] = true;
            }
        }
        let burn_binds = compile_bindings(&sch.prop, &burn_sys);

        let mut vp_l = SchematicViewportState::default();
        let mut vp_r = SchematicViewportState::default();
        let mut cp_l = CrossProbeState::default();
        let mut cp_r = CrossProbeState::default();
        run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &out_dir.join("01_prop_pid_idle_vs_active_burn_1080p.png"),
            |_ctx, ui| {
                let full = ui.max_rect().shrink(8.0);
                let hw = (full.width() - 10.0) * 0.5;
                let left_r = Rect::from_min_size(full.min, Vec2::new(hw, full.height()));
                let right_r = Rect::from_min_size(Pos2::new(full.left() + hw + 10.0, full.top()), Vec2::new(hw, full.height()));
                ui.allocate_new_ui(egui::UiBuilder::new().max_rect(left_r), |ui| {
                    ui.label(egui::RichText::new("PROP P&ID  |  IDLE (THROTTLE 0%, QUIET-DARK)").font(FontId::monospace(10.0)).color(theme::TEXT_SECONDARY));
                    ui.add_space(4.0);
                    let _ = draw_schematic_canvas(ui, SchematicDomain::Prop, &sch, &idle_binds, &idle_sys, &mut vp_l, &mut cp_l, full.height() - 62.0, 0.0, 12.0, false, true);
                });
                ui.allocate_new_ui(egui::UiBuilder::new().max_rect(right_r), |ui| {
                    ui.label(egui::RichText::new("PROP P&ID  |  ACTIVE BURN (85% THR, SLOSH, 24-RING NOZZLE THERMAL)").font(FontId::monospace(10.0)).color(theme::ACT_CYAN));
                    ui.add_space(4.0);
                    let _ = draw_schematic_canvas(ui, SchematicDomain::Prop, &sch, &burn_binds, &burn_sys, &mut vp_r, &mut cp_r, full.height() - 62.0, 0.85, 12.4, false, true);
                });
            },
        );
    }

    // Inject multi-fault state for 02..05c captures
    if let Some(sys) = flight.sim.vehicle_systems_mut() {
        let r12_idx = find_rail_idx(sys, "12").unwrap_or(0);
        let _ = sys.inject_hardware_fault(&PinFaultCommand::by_index(
            HardwareTargetKind::PowerRail,
            r12_idx,
            PinFaultKind::SelLatchUp,
        ));
        for _ in 0..40 {
            let _ = sys.hardware.step(0.005, &sim::systems::hardware::HardwareStepInput::default());
        }
        let _ = sys.inject_hardware_fault(&PinFaultCommand::by_index(
            HardwareTargetKind::PowerRail,
            r12_idx,
            PinFaultKind::ShortToGnd,
        ));
        if let Some(tvc_idx) = sys.hardware.power.sspc_ids.iter().position(|x| x == "sspc_tvc") {
            let _ = sys.inject_hardware_fault(&PinFaultCommand::by_index(
                HardwareTargetKind::Sspc,
                tvc_idx,
                PinFaultKind::ShortToGnd,
            ));
        }
        for _ in 0..30 {
            let _ = sys.hardware.step(0.005, &sim::systems::hardware::HardwareStepInput::default());
        }
        sys.eps.battery.temp_k = 266.0;
        sys.eps.battery.cold_charge_lockout = true;
        sys.eps.battery.plating_degradation_count = 3;
        sys.eps.battery.cold_charge_inhibit_override = false;
    }
    for _ in 0..12 {
        let _ = flight.sim.advance_sim_s(0.5);
        if let Some(sys) = flight.sim.vehicle_systems_mut() {
            let r12_idx = find_rail_idx(sys, "12").unwrap_or(0);
            let _ = sys.inject_hardware_fault(&PinFaultCommand::by_index(
                HardwareTargetKind::PowerRail,
                r12_idx,
                PinFaultKind::ShortToGnd,
            ));
            let _ = sys.hardware.step(0.005, &sim::systems::hardware::HardwareStepInput::default());
            sys.eps.battery.temp_k = 266.0;
            sys.eps.battery.cold_charge_lockout = true;
            sys.eps.battery.plating_degradation_count = 3;
            sys.eps.battery.cold_charge_inhibit_override = false;
        }
        ui::hmi_panels::update_hmi_telemetry_and_alerts(&flight, &mut seeded_hmi);
    }
    flight.sim.last_telem.alt_agl_m = 1200.0;
    flight.sim.last_telem.hat_m = 1200.0;
    flight.sim.last_telem.v_vert_mps = -25.0;
    flight.control.attitude_cmd = [0.42, -0.18, 0.04];

    // ── 02 EPS / Power Expanded IEEE 315 SLD ──
    {
        live_settings.windows.clear();
        live_settings.windows.insert("eps_power".into(), FloatingWindowState { open: true, collapsed: false, pos: Some([390.0, 146.0]) });
        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.win_eps_power = true;
        hud_state.hmi.trends = seeded_hmi.trends.clone();
        hud_state.hmi.elec_vp.expanded = true;
        hud_state.hmi.cw_drawer_open = false;
        run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("02_eps_sld_1080p.png"), |ctx, ui| {
            let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
        });
    }

    // ── 03 BUS Orthogonal ALL (RAW TELM collapsed, all 7 FDIR rules visible) ──
    {
        live_settings.windows.clear();
        live_settings.windows.insert("avionics_schematic".into(), FloatingWindowState { open: true, collapsed: false, pos: Some([384.0, 148.0]) });
        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.win_avionics_schematic = true;
        hud_state.avionics_schematic.fdir_drawer_open = true;
        hud_state.avionics_schematic.show_raw_telm = false;
        hud_state.hmi.trends = seeded_hmi.trends.clone();
        hud_state.hmi.cw_drawer_open = false;
        run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("03_bus_orthogonal_all_1080p.png"), |ctx, ui| {
            let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
        });
    }

    // ── 03b BUS Layer Filter (ACT/VLV active) ──
    {
        live_settings.windows.clear();
        live_settings.windows.insert("avionics_schematic".into(), FloatingWindowState { open: true, collapsed: false, pos: Some([384.0, 148.0]) });
        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.win_avionics_schematic = true;
        hud_state.avionics_schematic.fdir_drawer_open = true;
        hud_state.avionics_schematic.show_raw_telm = false;
        hud_state.hmi.bus_vp.active_layer = "ACT/VLV".to_owned();
        hud_state.hmi.trends = seeded_hmi.trends.clone();
        hud_state.hmi.cw_drawer_open = false;
        run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("03b_bus_layer_filter_1080p.png"), |ctx, ui| {
            let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
        });
    }

    // ── 04 COMM RF Block Expanded ──
    {
        live_settings.windows.clear();
        live_settings.windows.insert("comms_sys".into(), FloatingWindowState { open: true, collapsed: false, pos: Some([390.0, 148.0]) });
        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.win_comms_sys = true;
        hud_state.comms_fault_drawer_open = true;
        hud_state.hmi.comm_vp.expanded = true;
        hud_state.hmi.trends = seeded_hmi.trends.clone();
        hud_state.hmi.cw_drawer_open = false;
        run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("04_comm_rf_block_1080p.png"), |ctx, ui| {
            let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
        });
    }

    // ── 05 Multi-Fault Overview + Cross-Probe + C&W + 45° Hazard Tape + Restyled PITCH/YAW/ROLL ──
    let multi_fault_rgba = {
        let ctx05 = Context::default();
        theme::apply_theme(&ctx05);
        let mut tex05: HashMap<TextureId, TexImage> = HashMap::new();
        let mut vp_tex05: Option<egui::TextureHandle> = None;
        let mut s05 = live_settings.clone();
        s05.windows.clear();
        s05.windows.insert("prop_cryo".into(), FloatingWindowState { open: true, collapsed: false, pos: Some([8.0, 38.0]) });
        s05.windows.insert("avionics_schematic".into(), FloatingWindowState { open: true, collapsed: false, pos: Some([370.0, 294.0]) });
        s05.windows.insert("eps_power".into(), FloatingWindowState { open: true, collapsed: false, pos: Some([1166.0, 38.0]) });
        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.win_prop_cryo = true;
        hud_state.win_eps_power = true;
        hud_state.win_avionics_schematic = true;
        hud_state.avionics_schematic.fdir_drawer_open = false;
        hud_state.hmi.trends = seeded_hmi.trends.clone();
        hud_state.hmi.cw_drawer_open = true;
        hud_state.hmi.cw_tab = ui::hmi_panels::CwDrawerTab::Alerts;
        // Pre-populate cross-probe highlight on rail_12v_act across all open synoptics without covering EPS
        if let (Some(pkg), Some(sys)) = (flight.craft_package.as_ref(), flight.sim.vehicle_systems()) {
            hud_state.hmi.schematics_cache.ensure_loaded(pkg, sys);
            if let (Some(sch), Some(binds)) = (
                hud_state.hmi.schematics_cache.schematics.as_ref(),
                hud_state.hmi.schematics_cache.bindings(SchematicDomain::Elec),
            ) {
                let diag = sch.diagram(SchematicDomain::Elec);
                if let Some(idx) = diag.find_node_idx("rail_12v_act") {
                    let hw_tgt = binds.nodes.get(idx).and_then(|b| b.hw_target);
                    hud_state.hmi.cross_probe.select_node(diag, idx, hw_tgt);
                    hud_state.hmi.cross_probe.selected_hardpoint_id = None;
                    hud_state.hmi.cross_probe.selected_hw = None;
                }
            }
        }
        ui::hmi_panels::update_hmi_telemetry_and_alerts(&flight, &mut hud_state.hmi);
        run_egui_capture(&ctx05, &mut tex05, phys_w, phys_h, ppp, &out_dir.join("05_multifault_overview_1080p.png"), |ctx, ui| {
            let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut s05, &mut vp_tex05);
        })
    };

    // ── 05b / 05c Colorblind Simulations ──
    save_rgba(&out_dir.join("05b_multifault_protanopia_1080p.png"), phys_w, phys_h, simulate_colorblind(&multi_fault_rgba, "protanopia"));
    save_rgba(&out_dir.join("05c_multifault_deuteranopia_1080p.png"), phys_w, phys_h, simulate_colorblind(&multi_fault_rgba, "deuteranopia"));

    // ── Local 100% DPI Check (1920x1080 logical, NOT uploaded to Drive) ──
    {
        let ctx100 = Context::default();
        theme::apply_theme(&ctx100);
        let mut tex100: HashMap<TextureId, TexImage> = HashMap::new();
        let mut vp_tex100: Option<egui::TextureHandle> = None;
        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.win_prop_cryo = true;
        hud_state.win_eps_power = true;
        hud_state.win_avionics_schematic = true;
        hud_state.hmi.trends = seeded_hmi.trends.clone();
        hud_state.hmi.cw_drawer_open = true;
        if let (Some(pkg), Some(sys)) = (flight.craft_package.as_ref(), flight.sim.vehicle_systems()) {
            hud_state.hmi.schematics_cache.ensure_loaded(pkg, sys);
            if let (Some(sch), Some(binds)) = (
                hud_state.hmi.schematics_cache.schematics.as_ref(),
                hud_state.hmi.schematics_cache.bindings(SchematicDomain::Elec),
            ) {
                let diag = sch.diagram(SchematicDomain::Elec);
                if let Some(idx) = diag.find_node_idx("rail_12v_act") {
                    let hw_tgt = binds.nodes.get(idx).and_then(|b| b.hw_target);
                    hud_state.hmi.cross_probe.select_node(diag, idx, hw_tgt);
                    hud_state.hmi.cross_probe.selected_hardpoint_id = None;
                    hud_state.hmi.cross_probe.selected_hw = None;
                }
            }
        }
        ui::hmi_panels::update_hmi_telemetry_and_alerts(&flight, &mut hud_state.hmi);
        let mut s100 = live_settings.clone();
        s100.windows.clear();
        s100.windows.insert("prop_cryo".into(), FloatingWindowState { open: true, collapsed: false, pos: Some([10.0, 42.0]) });
        s100.windows.insert("avionics_schematic".into(), FloatingWindowState { open: true, collapsed: false, pos: Some([378.0, 310.0]) });
        s100.windows.insert("eps_power".into(), FloatingWindowState { open: true, collapsed: false, pos: Some([1162.0, 46.0]) });
        run_egui_capture(&ctx100, &mut tex100, phys_w, phys_h, 1.0, Path::new("/tmp/phase14a3_dpi100_check.png"), |ctx, ui| {
            let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut s100, &mut vp_tex100);
        });
    }

    // ── 06 Map View (orbital overlay + aligned 3D lunar globe + maneuver node + 3s ellipse + Orbit Info) ──
    {
        live_settings.windows.clear();
        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.map_view.active = true;
        hud_state.map_view.show_3sigma_ellipse = true;
        hud_state.map_view.show_crater_labels = true;
        let live_telem = flight.current_telem();
        let live_jd = flight.sim.current_jd_utc();
        hud_state.map_view.reset_framing(live_telem.pos_mci, live_telem.vel_mci, live_jd);
        let (map_pose, _) = hud_state.map_view.build_camera(live_telem.pos_mci, live_jd);
        flight.map_camera_override = Some(map_pose);
        flight.paused = true;
        flight.step_and_render(1.0 / 60.0);
        hud_state.map_view.place_maneuver_node(flight.current_telem().t_s + 420.0, [-18.0, 6.0, 4.0]);
        hud_state.win_orbit_info = true;
        run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("06_map_view_1080p.png"), |ctx, ui| {
            let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
        });
        flight.map_camera_override = None;
    }

    // ── 07 Auto-Gen Fallback Craft (apollo_lm_block2 — ZERO schematics.toml, pure-CPU load!) ──
    {
        let reg = sim::craft::CraftRegistry::discover_default().expect("discover crafts/");
        let lm_pkg = reg.get("apollo_lm_block2").expect("apollo_lm_block2 package");
        let lm_sch = load_or_generate_for_craft(lm_pkg).expect("apollo_lm_block2 auto-gen schematics");
        let lm_sys = sim::systems::VehicleSystemsState::from_craft_package(
            lm_pkg,
            RealismPreset::Realistic,
            true,
            true,
        );
        let b_prop = compile_bindings(&lm_sch.prop, &lm_sys);
        let b_elec = compile_bindings(&lm_sch.elec, &lm_sys);
        let b_bus = compile_bindings(&lm_sch.bus, &lm_sys);
        let b_comm = compile_bindings(&lm_sch.comm, &lm_sys);
        let mut vps = [
            SchematicViewportState::default(),
            SchematicViewportState::default(),
            SchematicViewportState::default(),
            SchematicViewportState::default(),
        ];
        let mut cp = CrossProbeState::default();
        run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &out_dir.join("07_autogen_fallback_craft_1080p.png"),
            |_ctx, ui| {
                let full = ui.max_rect().shrink(8.0);
                let top_h = 20.0;
                ui.painter().text(
                    Pos2::new(full.left() + 4.0, full.top() + 8.0),
                    Align2::LEFT_CENTER,
                    format!("AUTO-GEN FALLBACK  |  {} ({})  |  NO schematics.toml  |  SOURCE: {}", lm_pkg.manifest.display_name.to_ascii_uppercase(), lm_pkg.manifest.id, lm_sch.source.short_label()),
                    FontId::monospace(10.0),
                    theme::ACT_CYAN,
                );
                let cw = (full.width() - 10.0) * 0.5;
                let ch = (full.height() - top_h - 10.0) * 0.5;
                let items = [
                    (0, SchematicDomain::Prop, &b_prop, full.left(), full.top() + top_h),
                    (1, SchematicDomain::Elec, &b_elec, full.left() + cw + 10.0, full.top() + top_h),
                    (2, SchematicDomain::Bus, &b_bus, full.left(), full.top() + top_h + ch + 10.0),
                    (3, SchematicDomain::Comm, &b_comm, full.left() + cw + 10.0, full.top() + top_h + ch + 10.0),
                ];
                for (vi, dom, binds, x, y) in items {
                    let cell = Rect::from_min_size(Pos2::new(x, y), Vec2::new(cw, ch));
                    ui.allocate_new_ui(egui::UiBuilder::new().max_rect(cell), |ui| {
                        let _ = draw_schematic_canvas(ui, dom, &lm_sch, binds, &lm_sys, &mut vps[vi], &mut cp, ch - 44.0, 0.0, 8.0, false, true);
                    });
                }
            },
        );
    }

    // ── 08 Before (0c1c2ab) vs After (14a.3) Comparison Sheet ──
    make_2x2_before_after(
        &ctx,
        &mut textures,
        ppp,
        &out_dir.join("08_before_after_0c1c2ab_vs_14a3_1080p.png"),
        Path::new("/tmp/phase14a3_baselines/ui_0c1c2ab"),
        &out_dir,
        phys_w,
        phys_h,
    );

    eprintln!("PHASE14A3_UI_CAPTURES_DONE -> {}", out_dir.display());
}
