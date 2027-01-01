//! Phase 14a Stage 3 — Aerospace HMI captures at 1920x1080 / 125% DPI (1536x864 logical).

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::Duration;

use egui::{ClippedPrimitive, Color32, Context, Pos2, RawInput, Rect, TextureId, Vec2};
use sim::systems::RealismPreset;
use sim::systems::hardware::{HardwareTargetKind, PinFaultCommand, PinFaultKind};
use ui::contracts::{LoaderHandle, QualityTier};
use ui::flight::RealScenarioLoader;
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
            time: Some(pass as f64 * 0.05),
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
    eprintln!("[phase14a_ui_captures] saved {}", out_path.display());
    fb
}

fn simulate_colorblind(rgba: &[u8], mode: &str) -> Vec<u8> {
    // Brettel / Viénot-style linear approximations for protanopia / deuteranopia.
    let (l0, l1, l2, m0, m1, m2, s0, s1, s2) = match mode {
        "protanopia" => (
            0.56667, 0.43333, 0.0, 0.55833, 0.44167, 0.0, 0.0, 0.24167, 0.75833,
        ),
        _ => (
            0.625, 0.375, 0.0, 0.70, 0.30, 0.0, 0.0, 0.30, 0.70,
        ),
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
    eprintln!("[phase14a_ui_captures] saved {}", path.display());
}

fn find_rail_idx(sys: &sim::systems::VehicleSystemsState, needle: &str) -> Option<usize> {
    sys.hardware
        .power
        .rail_ids
        .iter()
        .position(|id| id.to_ascii_lowercase().contains(needle))
}

fn main() {
    let out_dir = PathBuf::from(
        std::env::args()
            .nth(1)
            .unwrap_or_else(|| "/workspace/phase14a_capt_out".into()),
    );
    std::fs::create_dir_all(&out_dir).expect("out_dir");

    let phys_w = 1920u32;
    let phys_h = 1080u32;
    let ppp = 1.25_f32;
    let ctx = Context::default();
    theme::apply_theme(&ctx);
    let mut textures: HashMap<TextureId, TexImage> = HashMap::new();

    let scenario = default_scenario();
    let vehicle = default_vehicle();
    let mut live_settings = LiveSimSettings::default();
    live_settings.quality_tier = QualityTier::High;
    live_settings.hud_scale = 1.0;
    live_settings.glass_opacity = 0.92;
    live_settings.realism_preset = RealismPreset::Realistic;
    live_settings.selected_craft_id = "nova_c".to_owned();

    let mut loader = RealScenarioLoader::default();
    loader.start_with_craft_and_realism(
        &scenario,
        "nova_c",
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
        thread::sleep(Duration::from_millis(25));
    }
    let mut flight = *loader.take_ready_flight().expect("live flight session");
    let mut viewport_tex: Option<egui::TextureHandle> = None;

    // Step 48 ticks (24 s of simulated time) so rolling sparklines have real trend traces.
    let mut seeded_hmi = ui::hmi_panels::HmiHudState::default();
    for _ in 0..48 {
        let _ = flight.sim.advance_sim_s(0.5);
        ui::hmi_panels::update_hmi_telemetry_and_alerts(&flight, &mut seeded_hmi);
    }
    flight.render_current_frame_now();

    // ── 01 Nominal quiet-dark Overview ──
    {
        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.win_craft_info = true;
        hud_state.win_sim_perf = true;
        hud_state.win_gnc = true;
        hud_state.hmi.trends = seeded_hmi.trends.clone();
        hud_state.hmi.cw_drawer_open = false;
        run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &out_dir.join("01_nominal_overview_1080p.png"),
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
    }

    // Inject multi-fault:
    // 1) SEL latch-up on rail_12v_act (logs SEL=1 & FDIR trip), then
    // 2) ShortToGnd on rail_12v_act so rail_12v_act genuinely stays dropped (amber XX on BUS & ELEC)
    //    while rail_3v3_fcc / Linux FSW remains alive (PGOOD).
    // 3) BMS cold-soak lockout + plating count = 3.
    if let Some(sys) = flight.sim.vehicle_systems_mut() {
        let r12_idx = find_rail_idx(sys, "12").unwrap_or(0);
        let _ = sys.inject_hardware_fault(&PinFaultCommand::by_index(
            HardwareTargetKind::PowerRail,
            r12_idx,
            PinFaultKind::SelLatchUp,
        ));
        for _ in 0..40 {
            let _ = sys
                .hardware
                .step(0.005, &sim::systems::hardware::HardwareStepInput::default());
        }
        let _ = sys.inject_hardware_fault(&PinFaultCommand::by_index(
            HardwareTargetKind::PowerRail,
            r12_idx,
            PinFaultKind::ShortToGnd,
        ));
        // Also trip sspc_tvc I2t curve so C&W [WARN] SSPC I2T TRIP and Bus schematic sspc_tvc TRIP/OPEN reconcile 1:1.
        if let Some(tvc_idx) = sys.hardware.power.sspc_ids.iter().position(|x| x == "sspc_tvc") {
            let _ = sys.inject_hardware_fault(&PinFaultCommand::by_index(
                HardwareTargetKind::Sspc,
                tvc_idx,
                PinFaultKind::ShortToGnd,
            ));
        }
        for _ in 0..30 {
            let _ = sys
                .hardware
                .step(0.005, &sim::systems::hardware::HardwareStepInput::default());
        }
        sys.eps.battery.temp_k = 266.0;
        sys.eps.battery.cold_charge_lockout = true;
        sys.eps.battery.plating_degradation_count = 3;
        sys.eps.battery.cold_charge_inhibit_override = false;
    }
    // Step 12 more ticks (6 s) to capture post-fault trend movement while preserving rail_12v_act drop & cold-soak.
    for _ in 0..12 {
        let _ = flight.sim.advance_sim_s(0.5);
        if let Some(sys) = flight.sim.vehicle_systems_mut() {
            let r12_idx = find_rail_idx(sys, "12").unwrap_or(0);
            let _ = sys.inject_hardware_fault(&PinFaultCommand::by_index(
                HardwareTargetKind::PowerRail,
                r12_idx,
                PinFaultKind::ShortToGnd,
            ));
            let _ = sys
                .hardware
                .step(0.005, &sim::systems::hardware::HardwareStepInput::default());
            sys.eps.battery.temp_k = 266.0;
            sys.eps.battery.cold_charge_lockout = true;
            sys.eps.battery.plating_degradation_count = 3;
            sys.eps.battery.cold_charge_inhibit_override = false;
        }
        ui::hmi_panels::update_hmi_telemetry_and_alerts(&flight, &mut seeded_hmi);
    }
    // Force DESCENT INHIB banner: AGL in (0.5, 2500) and descending.
    flight.sim.last_telem.alt_agl_m = 1200.0;
    flight.sim.last_telem.hat_m = 1200.0;
    flight.sim.last_telem.v_vert_mps = -25.0;
    flight.render_current_frame_now();

    // Non-overlapping defaults at 1536×864 logical (125% DPI).
    live_settings.windows.insert(
        "prop_cryo".into(),
        ui::live_settings::FloatingWindowState {
            open: true,
            collapsed: false,
            pos: Some([8.0, 38.0]),
        },
    );
    live_settings.windows.insert(
        "eps_power".into(),
        ui::live_settings::FloatingWindowState {
            open: true,
            collapsed: false,
            pos: Some([1248.0, 44.0]),
        },
    );
    live_settings.windows.insert(
        "avionics_schematic".into(),
        ui::live_settings::FloatingWindowState {
            open: true,
            collapsed: false,
            pos: Some([298.0, 294.0]),
        },
    );
    live_settings.windows.insert(
        "comms_sys".into(),
        ui::live_settings::FloatingWindowState {
            open: true,
            collapsed: false,
            pos: Some([1248.0, 44.0]),
        },
    );

    // ── 02 Multi-fault Master C&W / ELEC / PROP / BUS view ──
    let multi_fault_rgba = {
        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.win_prop_cryo = true;
        hud_state.win_eps_power = true;
        hud_state.win_avionics_schematic = true;
        hud_state.hmi.trends = seeded_hmi.trends.clone();
        hud_state.hmi.cw_drawer_open = true;
        hud_state.hmi.cw_tab = ui::hmi_panels::CwDrawerTab::Alerts;
        ui::hmi_panels::update_hmi_telemetry_and_alerts(&flight, &mut hud_state.hmi);

        run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &out_dir.join("02_multifault_cw_prop_elec_bus_1080p.png"),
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
        )
    };

    // Colorblind passes of multi-fault
    save_rgba(
        &out_dir.join("02b_multifault_protanopia_1080p.png"),
        phys_w,
        phys_h,
        simulate_colorblind(&multi_fault_rgba, "protanopia"),
    );
    save_rgba(
        &out_dir.join("02c_multifault_deuteranopia_1080p.png"),
        phys_w,
        phys_h,
        simulate_colorblind(&multi_fault_rgba, "deuteranopia"),
    );

    // ── Individual synoptic captures ──
    for (name, open_fn) in [
        (
            "03_prop_synoptic_1080p.png",
            (|h: &mut HudState| {
                h.win_prop_cryo = true;
                h.win_eps_power = false;
                h.win_comms_sys = false;
                h.win_avionics_schematic = false;
            }) as fn(&mut HudState),
        ),
        (
            "04_elec_synoptic_1080p.png",
            |h: &mut HudState| {
                h.win_prop_cryo = false;
                h.win_eps_power = true;
                h.win_comms_sys = false;
                h.win_avionics_schematic = false;
            },
        ),
        (
            "05_bus_avionics_schematic_1080p.png",
            |h: &mut HudState| {
                h.win_prop_cryo = false;
                h.win_eps_power = false;
                h.win_comms_sys = false;
                h.win_avionics_schematic = true;
                h.avionics_schematic.fdir_drawer_open = true;
                h.avionics_schematic.fault_drawer_open = true;
            },
        ),
        (
            "06_comm_synoptic_1080p.png",
            |h: &mut HudState| {
                h.win_prop_cryo = false;
                h.win_eps_power = false;
                h.win_comms_sys = true;
                h.win_avionics_schematic = false;
            },
        ),
    ] {
        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.hmi.trends = seeded_hmi.trends.clone();
        open_fn(&mut hud_state);
        hud_state.hmi.cw_drawer_open = true;
        run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &out_dir.join(name),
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
    }

    // ── Side-by-side Before (b6ef08e) vs After (Phase 14a) Avionics & Bus Schematic ──
    let before_path = out_dir.join("05_bus_avionics_BEFORE_b6ef08e_1080p.png");
    let after_path = out_dir.join("05_bus_avionics_schematic_1080p.png");
    if before_path.exists() && after_path.exists() {
        if let (Ok(bef), Ok(aft)) = (image::open(&before_path), image::open(&after_path)) {
            let bef_rgba = bef.to_rgba8();
            let aft_rgba = aft.to_rgba8();
            let half_w = phys_w / 2;
            let bef_crop = image::imageops::resize(&bef_rgba, half_w, phys_h, image::imageops::FilterType::Lanczos3);
            let aft_crop = image::imageops::resize(&aft_rgba, half_w, phys_h, image::imageops::FilterType::Lanczos3);
            let mut comp = image::RgbaImage::new(phys_w, phys_h);
            image::imageops::overlay(&mut comp, &bef_crop, 0, 0);
            image::imageops::overlay(&mut comp, &aft_crop, half_w as i64, 0);
            // 2 px center divider line
            for y in 0..phys_h {
                comp.put_pixel(half_w.saturating_sub(1), y, image::Rgba([0x56, 0xCC, 0xF2, 0xFF]));
                comp.put_pixel(half_w, y, image::Rgba([0x56, 0xCC, 0xF2, 0xFF]));
            }
            let sbs_path = out_dir.join("05_bus_BEFORE_AFTER_side_by_side_1080p.png");
            comp.save(&sbs_path).expect("save side-by-side");
            eprintln!("[phase14a_ui_captures] saved {}", sbs_path.display());
        }
    }

    // ── Component Inspector ──
    {
        let mut hud_state = HudState::default();
        hud_state.windows_initialized = true;
        hud_state.inspector_fault_open = true;
        if let Some(pkg) = flight.craft_package.clone() {
            if let Some(hp) = pkg.hardpoints.components.first() {
                hud_state.selected_component_id = Some(hp.id.clone());
            }
        }
        run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &out_dir.join("07_component_inspector_1080p.png"),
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
    }

    eprintln!("PHASE14A_UI_CAPTURES_DONE -> {}", out_dir.display());
}
