//! Phase 7 — Headless 1920x1080 (125% DPI / 1536x864 logical) captures, Earth-phase pixel audit,
//! CEA combustion anchor verification, and 200 Hz / 1000x CPU benchmarks:
//!   1. `01a_vr900_bell_0deg_1080p.png` — VR900 combustion chamber <-> bell close-up at 0 deg TVC
//!   2. `01b_vr900_bell_tvc_5p5deg_1080p.png` — VR900 close-up at +5.5 deg pitch / +5.5 deg yaw TVC
//!   3. `02a_clean_launch_f8_off_1080p.png` — Clean fresh launch (F8 off, dynamic Region, SRF speed match)
//!   4. `02b_f8_hardpoints_outward_rcs_1080p.png` — F8 Hardpoints & Gizmos (outward-only RCS, de-cluttered)
//!   5. `03a_mission_config_utc_artemis2_1080p.png` — Mission Config UTC picker + Artemis II Flyby preview
//!   6. `03b_artemis2_earth_phase_dsn_popup_1080p.png` — Artemis II Earth disc in sky + clickable DSN Popup
//!   7. `04_sensor_feed_and_flight_computer_1080p.png` — Sensor / Camera Feed + Flight Computer windows
//!   8. `05a_crash_vacuum_flash_debris_1080p.png` — High-velocity crash vacuum flash + mid-air debris
//!   9. `05b_crash_settled_debris_modal_1080p.png` — Settled debris field + VEHICLE DESTROYED modal

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::time::Instant;

use egui::{ClippedPrimitive, Color32, Context, Pos2, RawInput, Rect, TextureId, Vec2};
use glam::{DMat3, DQuat, DVec3};
use sim::constants::MOON_RADIUS_M;
use sim::craft::CraftRegistry;
use sim::ephemeris::{julian_day_utc, lunar_sky, DEFAULT_EPOCH_JD_UTC};
use sim::systems::combustion_db::{CombustionDatabase, CombustionQuery};
use sim::systems::{
    CommBand, EquilibriumMode, RealismPreset, VehicleSystemsExtInput, VehicleSystemsInput,
    VehicleSystemsState,
};
use ui::contracts::{LoaderHandle, QualityTier};
use ui::flight::{LiveFlightSession, RealScenarioLoader};
use ui::live_settings::LiveSimSettings;
use ui::mock::{default_scenario, default_vehicle};
use ui::screens::config::{self, MissionConfigState};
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

fn color32_premul(c: Color32) -> [f32; 4] {
    let [r, g, b, a] = c.to_array();
    [
        r as f32 / 255.0,
        g as f32 / 255.0,
        b as f32 / 255.0,
        a as f32 / 255.0,
    ]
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

            let min_x = x0.min(x1).min(x2).floor().max(clip_min_x as f32) as i32;
            let max_x = x0.max(x1).max(x2).ceil().min(clip_max_x as f32) as i32;
            let min_y = y0.min(y1).min(y2).floor().max(clip_min_y as f32) as i32;
            let max_y = y0.max(y1).max(y2).ceil().min(clip_max_y as f32) as i32;
            if min_x >= max_x || min_y >= max_y {
                continue;
            }

            let area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
            if area.abs() < 1e-6 {
                continue;
            }
            let inv_area = 1.0 / area;

            let c0 = color32_premul(v0.color);
            let c1 = color32_premul(v1.color);
            let c2 = color32_premul(v2.color);

            for py in min_y..max_y {
                let fy = py as f32 + 0.5;
                for px in min_x..max_x {
                    let fx = px as f32 + 0.5;
                    let w0 = ((x1 - fx) * (y2 - fy) - (x2 - fx) * (y1 - fy)) * inv_area;
                    let w1 = ((x2 - fx) * (y0 - fy) - (x0 - fx) * (y2 - fy)) * inv_area;
                    let w2 = 1.0 - w0 - w1;
                    if w0 < -1e-4 || w1 < -1e-4 || w2 < -1e-4 {
                        continue;
                    }

                    let mut src = [
                        c0[0] * w0 + c1[0] * w1 + c2[0] * w2,
                        c0[1] * w0 + c1[1] * w1 + c2[1] * w2,
                        c0[2] * w0 + c1[2] * w1 + c2[2] * w2,
                        c0[3] * w0 + c1[3] * w1 + c2[3] * w2,
                    ];
                    if let Some(t) = tex {
                        let u = v0.uv.x * w0 + v1.uv.x * w1 + v2.uv.x * w2;
                        let v = v0.uv.y * w0 + v1.uv.y * w1 + v2.uv.y * w2;
                        let ts = t.sample_bilinear(u, v);
                        src[0] *= ts[0];
                        src[1] *= ts[1];
                        src[2] *= ts[2];
                        src[3] *= ts[3];
                    }

                    let idx = (py as usize * width + px as usize) * 4;
                    let inv_a = (1.0 - src[3]).clamp(0.0, 1.0);
                    let dr = fb[idx] as f32 / 255.0;
                    let dg = fb[idx + 1] as f32 / 255.0;
                    let db = fb[idx + 2] as f32 / 255.0;
                    fb[idx] = ((src[0] + dr * inv_a).clamp(0.0, 1.0) * 255.0).round() as u8;
                    fb[idx + 1] = ((src[1] + dg * inv_a).clamp(0.0, 1.0) * 255.0).round() as u8;
                    fb[idx + 2] = ((src[2] + db * inv_a).clamp(0.0, 1.0) * 255.0).round() as u8;
                    fb[idx + 3] = 255;
                }
            }
        }
    }
    fb
}

fn save_rgba_png(path: &Path, width: u32, height: u32, rgba: &[u8]) {
    if let Some(parent) = path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    let img = image::RgbaImage::from_raw(width, height, rgba.to_vec())
        .expect("valid rgba dimensions");
    img.save(path).expect("save png");
}

fn run_egui_capture_passes(
    ctx: &Context,
    textures: &mut HashMap<TextureId, TexImage>,
    phys_w: u32,
    phys_h: u32,
    ppp: f32,
    passes: usize,
    out_path: &Path,
    mut draw_fn: impl FnMut(&Context, &mut egui::Ui),
) {
    let screen_rect = Rect::from_min_size(
        Pos2::ZERO,
        Vec2::new(phys_w as f32 / ppp, phys_h as f32 / ppp),
    );
    let mut last_prims = Vec::new();
    for pass in 0..passes.max(1) {
        let raw = RawInput {
            screen_rect: Some(screen_rect),
            time: Some(pass as f64 * 0.05),
            ..Default::default()
        };
        let full = ctx.run(raw, |ctx| {
            egui::CentralPanel::default()
                .frame(egui::Frame::NONE)
                .show(ctx, |ui| {
                    draw_fn(ctx, ui);
                });
        });
        for (id, delta) in &full.textures_delta.set {
            let img = TexImage::from_image_data(&delta.image);
            if let Some(pos) = delta.pos {
                if let Some(existing) = textures.get_mut(id) {
                    existing.apply_patch(pos, &img);
                } else {
                    textures.insert(*id, img);
                }
            } else {
                textures.insert(*id, img);
            }
        }
        last_prims = ctx.tessellate(full.shapes, ppp);
        for id in &full.textures_delta.free {
            textures.remove(id);
        }
    }
    let fb = rasterize_egui(phys_w as usize, phys_h as usize, ppp, &last_prims, textures);
    save_rgba_png(out_path, phys_w, phys_h, &fb);
    println!("CAPTURED: {} ({phys_w}x{phys_h})", out_path.display());
}

fn run_egui_capture(
    ctx: &Context,
    textures: &mut HashMap<TextureId, TexImage>,
    phys_w: u32,
    phys_h: u32,
    ppp: f32,
    out_path: &Path,
    draw_fn: impl FnMut(&Context, &mut egui::Ui),
) {
    run_egui_capture_passes(ctx, textures, phys_w, phys_h, ppp, 3, out_path, draw_fn);
}

fn build_quat_body_to_mci(east: DVec3, north: DVec3, up: DVec3) -> [f64; 4] {
    let m = DMat3::from_cols(east.normalize(), north.normalize(), up.normalize());
    let q = DQuat::from_mat3(&m).normalize();
    [q.w, q.x, q.y, q.z]
}

fn set_craft_state(
    flight: &mut LiveFlightSession,
    pos_mci: [f64; 3],
    vel_mci: [f64; 3],
    quat_wxyz: [f64; 4],
    hat_m: f64,
) {
    flight.sim.state.position_mci =
        sim::frames::Position(sim::frames::Vec3::new(pos_mci[0], pos_mci[1], pos_mci[2]));
    flight.sim.state.velocity_mci =
        sim::frames::Velocity(sim::frames::Vec3::new(vel_mci[0], vel_mci[1], vel_mci[2]));
    if let Some(att) = sim::frames::BodyAttitude::from_components(
        quat_wxyz[0],
        quat_wxyz[1],
        quat_wxyz[2],
        quat_wxyz[3],
    ) {
        flight.sim.state.attitude = att;
    }
    flight.sim.last_telem.pos_mci = pos_mci;
    flight.sim.last_telem.vel_mci = vel_mci;
    flight.sim.last_telem.quat_body_to_mci = quat_wxyz;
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
    craft_pos_mci: [f64; 3],
    eye_dir_mci: DVec3,
    up_hint_mci: DVec3,
    dist_m: f64,
) {
    let lo = DVec3::from_array(craft_pos_mci);
    let up = lo.normalize();
    let east_raw = DVec3::new(-up.z, 0.0, up.x);
    let east = if east_raw.length_squared() > 1e-10 {
        east_raw.normalize()
    } else {
        DVec3::X
    };
    let north = up.cross(east).normalize();
    let off = eye_dir_mci.normalize();
    let off_enu = DVec3::new(off.dot(east), off.dot(north), off.dot(up)).normalize();
    let up_ref_enu = DVec3::new(
        up_hint_mci.dot(east),
        up_hint_mci.dot(north),
        up_hint_mci.dot(up),
    )
    .normalize();
    let right_raw = up_ref_enu.cross(off_enu);
    let right = if right_raw.length_squared() > 1e-10 {
        right_raw.normalize()
    } else {
        DVec3::X
    };
    let cam_up = off_enu.cross(right).normalize();
    flight.camera.user_override = true;
    flight.camera.orient = DQuat::from_mat3(&DMat3::from_cols(right, cam_up, off_enu)).normalize();
    flight.camera.distance_m = dist_m;
    flight.camera.pan_enu = [0.0, 0.0, 0.0];
}

fn bench_phase7_systems_and_cea() {
    println!("=== PHASE 7 COMBUSTION DB ANCHOR ACCURACY & CPU BENCHMARKS ===");
    let db = CombustionDatabase::global();
    for (mix, of, pc, eps) in [
        ("lox_lch4", 3.5, 45.0, 80.0),
        ("lox_lh2", 6.0, 60.0, 80.0),
        ("mmh_nto", 1.65, 20.0, 60.0),
        ("n2h4", 1.0, 15.0, 50.0),
        ("ghe_cold_gas", 1.0, 12.0, 50.0),
        ("gn2_cold_gas", 1.0, 12.0, 50.0),
    ] {
        let sh = db.query(&CombustionQuery {
            mixture_id: mix,
            of_ratio: of,
            pc_bar: pc,
            t_inlet_k: 110.0,
            eps_area: eps,
            p_amb_bar: 0.0,
            mode: EquilibriumMode::Shifting,
        });
        let fr = db.query(&CombustionQuery {
            mixture_id: mix,
            of_ratio: of,
            pc_bar: pc,
            t_inlet_k: 110.0,
            eps_area: eps,
            p_amb_bar: 0.0,
            mode: EquilibriumMode::Frozen,
        });
        println!(
            "CEA_ANCHOR | {:12} | O/F={:4.2} Pc={:4.1}b eps={:3.0} | Shift: c*={:6.1} Tc={:6.0}K Isp={:5.1}s | Froz: Isp={:5.1}s | CO2={:.2} H2O={:.2} CO={:.2}",
            mix, of, pc, eps, sh.c_star_m_s, sh.t_chamber_k, sh.isp_s, fr.isp_s,
            sh.exhaust.co2, sh.exhaust.h2o, sh.exhaust.co
        );
    }

    let reg = CraftRegistry::discover_default().expect("discover crafts");
    let pkg = reg.get("nova_c_im3").expect("nova_c_im3");
    let mut sys = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    let sky = lunar_sky(DEFAULT_EPOCH_JD_UTC);
    let inp = VehicleSystemsInput {
        jd_utc: DEFAULT_EPOCH_JD_UTC,
        pos_mci: [MOON_RADIUS_M + 15_000.0, 0.0, 0.0],
        sun_dir_mci: sky.sun_dir,
        quat_body_to_mci: [1.0, 0.0, 0.0, 0.0],
        omega_body: [0.01, -0.02, 0.005],
        alt_agl_m: 15_000.0,
        axial_accel_m_s2: 2.1,
        main_throttle: 0.75,
        gimbal_activity: 0.15,
        active_rcs_mask: 0x0003,
        settling_rcs_active: false,
        footpad_normal_forces_n: [0.0; 6],
    };
    let ext = VehicleSystemsExtInput::default();
    for _ in 0..50 {
        sys.step_with_ext(0.005, &inp, &ext);
    }
    let mut times_200 = Vec::with_capacity(400);
    for _ in 0..400 {
        let t0 = Instant::now();
        sys.step_with_ext(0.005, &inp, &ext);
        times_200.push(t0.elapsed().as_secs_f64() * 1000.0);
    }
    times_200.sort_by(|a, b| a.total_cmp(b));
    println!(
        "PHASE7_CPU_200HZ: p50={:.4} ms p95={:.4} ms max={:.4} ms (budget < 0.25 ms)",
        times_200[200], times_200[380], times_200[399]
    );

    let mut sys_w = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    let mut times_1000x = Vec::with_capacity(400);
    let mut inp_w = inp;
    inp_w.main_throttle = 0.0;
    inp_w.active_rcs_mask = 0;
    for i in 0..400 {
        inp_w.jd_utc = DEFAULT_EPOCH_JD_UTC + (i as f64) * (16.67 / 86_400.0);
        let t0 = Instant::now();
        sys_w.step_with_ext(16.67, &inp_w, &ext);
        times_1000x.push(t0.elapsed().as_secs_f64() * 1000.0);
    }
    times_1000x.sort_by(|a, b| a.total_cmp(b));
    println!(
        "PHASE7_CPU_1000X: p50={:.4} ms p95={:.4} ms max={:.4} ms (budget < 0.25 ms)",
        times_1000x[200], times_1000x[380], times_1000x[399]
    );

    println!("=== PHASE 7 EARTH PHASE & DSN HANDOVER VERIFICATION TABLE ===");
    let epochs = [
        ("New Moon (2026-03-19 01:23)", julian_day_utc(2026, 3, 19, 1, 23, 0.0)),
        ("First Qtr (2026-03-25 19:18)", julian_day_utc(2026, 3, 25, 19, 18, 0.0)),
        ("Full Moon (2026-04-02 02:12)", julian_day_utc(2026, 4, 2, 2, 12, 0.0)),
        ("Last Qtr  (2026-04-10 04:52)", julian_day_utc(2026, 4, 10, 4, 52, 0.0)),
        ("Jan 2026  (2026-01-10 12:00)", julian_day_utc(2026, 1, 10, 12, 0, 0.0)),
        ("ArtemisII (2026-04-06 18:00)", julian_day_utc(2026, 4, 6, 18, 0, 0.0)),
    ];
    for (lbl, jd) in epochs {
        let sk = lunar_sky(jd);
        let pos = [
            sk.earth_dir[0] * (MOON_RADIUS_M + 100_000.0),
            sk.earth_dir[1] * (MOON_RADIUS_M + 100_000.0),
            sk.earth_dir[2] * (MOON_RADIUS_M + 100_000.0),
        ];
        let best = sim::systems::dsn::select_best_station_with_sky(
            &sk,
            pos,
            CommBand::X,
            10.0,
            24.0,
            0.0,
            false,
            "",
        );
        let sta_desc = best
            .map(|s| format!("{} ({}, el={:.1}°, m={:+.1}dB)", s.id, s.complex, s.elevation_deg, s.link_margin_db))
            .unwrap_or_else(|| "NONE".to_owned());
        println!(
            "EARTH_PHASE | {:28} | Moon={:5.1}% ({:15}) | Earth={:5.1}% ({:15}) | sum={:.4} | DSN={}",
            lbl,
            sk.moon_illuminated_fraction * 100.0,
            sk.moon_phase_name(),
            sk.earth_illuminated_fraction * 100.0,
            sk.earth_phase_name(),
            sk.moon_illuminated_fraction + sk.earth_illuminated_fraction,
            sta_desc
        );
    }
}

fn main() {
    let mut out_dir = PathBuf::from("phase7_captures_out");
    let args: Vec<String> = std::env::args().collect();
    let mut i = 1;
    while i < args.len() {
        if args[i] == "--out-dir" && i + 1 < args.len() {
            out_dir = PathBuf::from(&args[i + 1]);
            i += 2;
        } else {
            i += 1;
        }
    }
    let _ = std::fs::create_dir_all(&out_dir);
    bench_phase7_systems_and_cea();

    let phys_w = 1920u32;
    let phys_h = 1080u32;
    let ppp = 1.25_f32;
    let ctx = Context::default();
    theme::apply_theme(&ctx);
    let mut textures: HashMap<TextureId, TexImage> = HashMap::new();

    // ── Capture 3a: Mission Config UTC Picker + Artemis II Flyby Preset ──
    {
        let mut cfg_state = MissionConfigState::new();
        cfg_state.preload_blocking();
        cfg_state.select_craft_by_id("nova_c_im3");
        cfg_state.apply_epoch_artemis_ii();
        let mut pass_idx = 0usize;
        run_egui_capture_passes(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            8,
            &out_dir.join("03a_mission_config_utc_artemis2_1080p.png"),
            |_ctx, ui| {
                if pass_idx < 4 {
                    cfg_state.request_right_scroll(ui::screens::config::RightScrollTarget::EpochUtc);
                }
                pass_idx += 1;
                let _ = config::show(ui, &mut cfg_state);
            },
        );
    }

    // Boot live Vulkan flight session with Nova-C IM-3 at Reiner Gamma
    let scenario = default_scenario();
    let vehicle = default_vehicle();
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
        std::thread::sleep(std::time::Duration::from_millis(25));
    }
    let mut flight = *loader.take_ready_flight().expect("ready live flight");
    flight.paused = true;
    let mut live_settings = LiveSimSettings::default();
    live_settings.realism_preset = RealismPreset::Realistic;
    flight.apply_live_settings(&live_settings);

    let mut hud_state = HudState::default();
    hud_state.windows_initialized = true;
    let mut viewport_tex: Option<egui::TextureHandle> = None;

    // Explicitly synchronize sim & renderer to sunlit epoch `2026-01-10 12:00 UTC` (known crisp cross-light)
    let jd_im3 = julian_day_utc(2026, 1, 10, 12, 0, 0.0);
    flight.sim.set_epoch_jd_utc(jd_im3);
    flight.session.runtime_settings.epoch_jd_utc = Some(jd_im3);
    let sky_im3 = lunar_sky(jd_im3);
    let sun_dir = DVec3::from_array(sky_im3.sun_dir).normalize();
    let earth_dir = DVec3::from_array(sky_im3.earth_dir).normalize();
    let orth_sun = (sun_dir - earth_dir * sun_dir.dot(earth_dir)).normalize();
    let up_site = (earth_dir * 0.31 + orth_sun * 0.95).normalize();
    let pos_site = (up_site * (MOON_RADIUS_M + 500.0)).to_array();
    let vel_site = (orth_sun * 38.0 - up_site * 14.0).to_array();

    let earth_horiz = (earth_dir - up_site * earth_dir.dot(up_site)).normalize();
    let north_0 = -earth_horiz;
    let east_base = north_0.cross(up_site).normalize();
    let q_upright = build_quat_body_to_mci(east_base, north_0, up_site);

    // ── Capture 1a & 1b: Fixed VR900 Chamber <-> Nozzle Bell Close-Up (0° and ±5.5° TVC) ──
    set_craft_state(&mut flight, pos_site, [0.0; 3], q_upright, 500.0);
    flight.control.manual_override = true;
    flight.control.manual_throttle = 0.0;
    flight.sim.last_telem.throttle = 0.0;
    flight.bell_thermal.heat = 0.25;
    flight.rcs_pulse.active_mask = 0;

    // Frame VR900 throat/collar/nozzle bell on sunlit side (`y_model ≈ 0.80 m`, pan_enu.z = -1.28 from CG 2.08 m)
    let sun_side = (sun_dir - up_site * sun_dir.dot(up_site)).normalize();
    let eye_bell = (sun_side * 0.90 + east_base * 0.35 - up_site * 0.25).normalize();
    set_camera_from_mci(&mut flight, pos_site, eye_bell, up_site, 2.25);
    flight.camera.pan_enu = [0.0, 0.0, -1.28];
    flight.tvc.pitch_rad = 0.0;
    flight.tvc.yaw_rad = 0.0;
    flight.render_current_frame_now();
    save_rgba_png(
        &out_dir.join("01a_vr900_bell_0deg_1080p.png"),
        flight.latest_frame.width,
        flight.latest_frame.height,
        &flight.latest_frame.rgba,
    );
    println!("CAPTURED: {} (VR900 0° TVC)", out_dir.join("01a_vr900_bell_0deg_1080p.png").display());

    flight.tvc.pitch_rad = 5.5_f32.to_radians();
    flight.tvc.yaw_rad = 5.5_f32.to_radians();
    flight.bell_thermal.heat = 0.72;
    flight.render_current_frame_now();
    save_rgba_png(
        &out_dir.join("01b_vr900_bell_tvc_5p5deg_1080p.png"),
        flight.latest_frame.width,
        flight.latest_frame.height,
        &flight.latest_frame.rgba,
    );
    println!("CAPTURED: {} (VR900 +5.5°/+5.5° TVC)", out_dir.join("01b_vr900_bell_tvc_5p5deg_1080p.png").display());
    flight.tvc.pitch_rad = 0.0;
    flight.tvc.yaw_rad = 0.0;

    // ── Capture 2a: Clean Fresh Launch (F8 OFF, Dynamic Region, SRF speed match) ──
    set_craft_state(&mut flight, pos_site, vel_site, q_upright, 500.0);
    if let Some(sys) = flight.sim.vehicle_systems_mut() {
        for _ in 0..10 {
            sys.step_with_ext(
                0.05,
                &VehicleSystemsInput {
                    jd_utc: jd_im3,
                    pos_mci: pos_site,
                    sun_dir_mci: sun_dir.to_array(),
                    quat_body_to_mci: q_upright,
                    omega_body: [0.0; 3],
                    alt_agl_m: 500.0,
                    axial_accel_m_s2: 1.62,
                    main_throttle: 0.45,
                    gimbal_activity: 0.0,
                    active_rcs_mask: 0,
                    settling_rcs_active: false,
                    footpad_normal_forces_n: [0.0; 6],
                },
                &VehicleSystemsExtInput::default(),
            );
        }
    }
    let eye_front34 = (east_base * 0.62 - north_0 * 0.70 + up_site * 0.34).normalize();
    set_camera_from_mci(&mut flight, pos_site, eye_front34, up_site, 9.0);
    flight.render_current_frame_now();
    hud_state.show_hardpoint_gizmos = false;
    hud_state.dsn_popup_open = false;
    run_egui_capture(
        &ctx,
        &mut textures,
        phys_w,
        phys_h,
        ppp,
        &out_dir.join("02a_clean_launch_f8_off_1080p.png"),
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

    // ── Capture 2b: F8 Hardpoints & Gizmos (outward-only RCS + de-cluttered labels) ──
    flight.rcs_test_fire_mask = 0x000F;
    flight.rcs_test_fire_timer_s = 1.0;
    flight.rcs_pulse.active_mask = 0x000F;
    flight.render_current_frame_now();
    hud_state.show_hardpoint_gizmos = true;
    run_egui_capture(
        &ctx,
        &mut textures,
        phys_w,
        phys_h,
        ppp,
        &out_dir.join("02b_f8_hardpoints_outward_rcs_1080p.png"),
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
    hud_state.show_hardpoint_gizmos = false;
    flight.rcs_test_fire_mask = 0;
    flight.rcs_pulse.active_mask = 0;

    // ── Capture 3b: Artemis II Epoch (2026-04-06 18:00 UTC) + Earth Disc in Sky + Clickable DSN Popup ──
    let jd_art2 = julian_day_utc(2026, 4, 6, 18, 0, 0.0);
    let sky_art2 = lunar_sky(jd_art2);
    let sun_art2 = DVec3::from_array(sky_art2.sun_dir).normalize();
    let earth_art2 = DVec3::from_array(sky_art2.earth_dir).normalize();
    flight.sim.set_epoch_jd_utc(jd_art2);
    flight.session.runtime_settings.epoch_jd_utc = Some(jd_art2);

    // Place craft on nearside limb with Earth ~22 deg above horizon so Earth disc sits prominently in upper sky!
    let orth_a2 = (sun_art2 - earth_art2 * sun_art2.dot(earth_art2)).normalize();
    let up_a2 = (earth_art2 * 0.37 + orth_a2 * 0.93).normalize();
    let pos_a2 = (up_a2 * (MOON_RADIUS_M + 12_000.0)).to_array();
    let eh_a2 = (earth_art2 - up_a2 * earth_art2.dot(up_a2)).normalize();
    let north_a2 = -eh_a2;
    let east_a2 = north_a2.cross(up_a2).normalize();
    let q_a2 = build_quat_body_to_mci(east_a2, north_a2, up_a2);
    set_craft_state(&mut flight, pos_a2, [0.0; 3], q_a2, 12_000.0);
    if let Some(sys) = flight.sim.vehicle_systems_mut() {
        sys.step_with_ext(
            0.05,
            &VehicleSystemsInput {
                jd_utc: jd_art2,
                pos_mci: pos_a2,
                sun_dir_mci: sun_art2.to_array(),
                quat_body_to_mci: q_a2,
                omega_body: [0.0; 3],
                alt_agl_m: 12_000.0,
                axial_accel_m_s2: 0.0,
                main_throttle: 0.0,
                gimbal_activity: 0.0,
                active_rcs_mask: 0,
                settling_rcs_active: false,
                footpad_normal_forces_n: [0.0; 6],
            },
            &VehicleSystemsExtInput::default(),
        );
    }

    // Dedicated narrow-FOV Earth disc render to verify rendered Earth lit pixel fraction against ephemeris!
    {
        let eye_e = DVec3::from_array(pos_a2) + up_a2 * 20.0;
        let tgt_e = eye_e + earth_art2 * 1000.0;
        let cam_earth = render::LookdevCameraPose {
            eye: eye_e,
            target: tgt_e,
            up: Some(up_a2),
            z_near: 1.0,
            fovy_deg: 4.0,
            sun_dir: Some(glam::Vec3::new(sun_art2.x as f32, sun_art2.y as f32, sun_art2.z as f32)),
            ambient: Some(0.0),
            exposure: Some(1.0),
        };
        if let Ok(eframe) = flight.session.render_frame(render::LookdevRequest {
            assets_root: &flight.assets_root,
            out_png: None,
            width: 512,
            height: 512,
            backend: render::GraphicsBackend::default(),
            tier_selection: render::TierSelection::Manual,
            manual_tier: flight.quality_tier,
            terrain_stride: 1,
            view: render::LookdevView::Orbital,
            camera_override: Some(cam_earth),
            live_sim_pose: None,
        }) {
            let mut disc_px = 0usize;
            let mut lit_px = 0usize;
            let cx = 256.0_f64;
            let cy = 256.0_f64;
            let r_est = (sky_art2.earth_angular_diameter_rad.to_degrees() * 0.5 / 2.0) * 256.0;
            for py in 0..512 {
                for px in 0..512 {
                    let dx = px as f64 - cx;
                    let dy = py as f64 - cy;
                    if dx * dx + dy * dy <= (r_est * 0.96).powi(2) {
                        disc_px += 1;
                        let idx = (py * 512 + px) * 4;
                        let lum = 0.2126 * eframe.rgba[idx] as f64
                            + 0.7152 * eframe.rgba[idx + 1] as f64
                            + 0.0722 * eframe.rgba[idx + 2] as f64;
                        if lum > 12.0 {
                            lit_px += 1;
                        }
                    }
                }
            }
            let rendered_frac = if disc_px > 0 { lit_px as f64 / disc_px as f64 } else { 0.0 };
            println!(
                "ARTEMIS2_EARTH_PIXEL_AUDIT: jd={:.4} analytical_earth_lit={:.3} ({}) rendered_earth_lit={:.3} (lit={}/{} px)",
                jd_art2,
                sky_art2.earth_illuminated_fraction,
                sky_art2.earth_phase_name(),
                rendered_frac,
                lit_px,
                disc_px
            );
        }
    }

    // Point camera from behind craft looking directly past the lander toward Earth!
    let eye_toward_earth = (-earth_art2 * 0.94 + east_a2 * 0.28 - up_a2 * 0.16).normalize();
    set_camera_from_mci(&mut flight, pos_a2, eye_toward_earth, up_a2, 9.8);
    flight.camera.pan_enu = [0.0, 0.0, 0.45];
    flight.render_current_frame_now();
    hud_state.show_utc = true;
    hud_state.dsn_popup_open = true;
    run_egui_capture(
        &ctx,
        &mut textures,
        phys_w,
        phys_h,
        ppp,
        &out_dir.join("03b_artemis2_earth_phase_dsn_popup_1080p.png"),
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
    hud_state.dsn_popup_open = false;

    // ── Capture 4: Sensor / Camera Feed + Flight Computer Windows ──
    flight.sim.set_epoch_jd_utc(jd_im3);
    flight.session.runtime_settings.epoch_jd_utc = Some(jd_im3);
    set_craft_state(&mut flight, pos_site, vel_site, q_upright, 500.0);
    if let Some(sys) = flight.sim.vehicle_systems_mut() {
        sys.flight_computer
            .set_backend(sim::flight_computer::FlightComputerBackend::PosixFlightOs);
        for _ in 0..20 {
            sys.step_with_ext(
                0.05,
                &VehicleSystemsInput {
                    jd_utc: jd_im3,
                    pos_mci: pos_site,
                    sun_dir_mci: sun_dir.to_array(),
                    quat_body_to_mci: q_upright,
                    omega_body: [0.04, -0.03, 0.01],
                    alt_agl_m: 500.0,
                    axial_accel_m_s2: 1.8,
                    main_throttle: 0.4,
                    gimbal_activity: 0.05,
                    active_rcs_mask: 0,
                    settling_rcs_active: false,
                    footpad_normal_forces_n: [0.0; 6],
                },
                &VehicleSystemsExtInput::default(),
            );
        }
    }
    set_camera_from_mci(&mut flight, pos_site, eye_front34, up_site, 9.2);
    flight.render_current_frame_now();
    hud_state.win_sensor_feed = true;
    hud_state.win_flight_computer = true;
    hud_state.sensor_feed.selected_camera_idx = 0; // cam_hazard
    hud_state.sensor_feed.last_render_frame = u64::MAX;
    run_egui_capture(
        &ctx,
        &mut textures,
        phys_w,
        phys_h,
        ppp,
        &out_dir.join("04_sensor_feed_and_flight_computer_1080p.png"),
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
    hud_state.win_sensor_feed = false;
    hud_state.win_flight_computer = false;

    // ── Captures 5a & 5b: High-Velocity Crash Sequence (Sunlit Reiner Gamma + Flash & Settled Debris) ──
    let jd_crash_sun = sim::ephemeris::find_epoch_for_site_sun_elev_deg(
        julian_day_utc(2026, 3, 1, 0, 0, 0.0),
        scenario.latitude_deg,
        scenario.longitude_deg,
        24.0,
    );
    flight.sim.set_epoch_jd_utc(jd_crash_sun);
    flight.session.runtime_settings.epoch_jd_utc = Some(jd_crash_sun);

    let lat_r = scenario.latitude_deg.to_radians();
    let lon_r = scenario.longitude_deg.to_radians();
    let site_up = DVec3::new(lat_r.cos() * lon_r.cos(), lat_r.sin(), lat_r.cos() * lon_r.sin()).normalize();
    let site_east = DVec3::new(-site_up.z, 0.0, site_up.x).normalize();
    let site_north = site_up.cross(site_east).normalize();
    let g_h = flight.session.sample_ground_h_m(scenario.latitude_deg, scenario.longitude_deg);
    let r_start = MOON_RADIUS_M + g_h + 18.0;
    let crash_pos = (site_up * r_start).to_array();
    let crash_vel = (site_east * 12.0 - site_up * 38.0).to_array();
    let q_crash = build_quat_body_to_mci(site_east, site_north, site_up);
    set_craft_state(&mut flight, crash_pos, crash_vel, q_crash, 18.0);
    flight.control.manual_override = true;
    flight.control.manual_throttle = 0.0;
    flight.paused = false;

    // Step until catastrophic impact triggers, then advance ~0.22 s for mid-air flash + scattering debris!
    for _ in 0..200 {
        flight.sim.advance_sim_s(0.02);
        if flight.sim.phase == sim::pdi_sim::PdiPhase::Crashed {
            break;
        }
    }
    assert_eq!(
        flight.sim.phase,
        sim::pdi_sim::PdiPhase::Crashed,
        "High-velocity impact must trigger PdiPhase::Crashed"
    );
    flight.sim.advance_sim_s(0.22);
    flight.paused = true;
    let impact_p = flight
        .sim
        .crash_field
        .as_ref()
        .map(|f| f.summary.impact_pos_mci)
        .unwrap_or(crash_pos);
    let eye_crash = (site_east * 0.62 - site_north * 0.62 + site_up * 0.48).normalize();
    set_camera_from_mci(&mut flight, impact_p, eye_crash, site_up, 22.0);
    flight.render_current_frame_now();
    // Capture 5a cleanly showing vacuum kinetic flash + LOX/LCH4 deflagration + mid-air debris over sunlit terrain
    save_rgba_png(
        &out_dir.join("05a_crash_vacuum_flash_debris_1080p.png"),
        flight.latest_frame.width,
        flight.latest_frame.height,
        &flight.latest_frame.rgba,
    );
    println!(
        "CAPTURED: {} (crash vacuum flash + mid-air debris)",
        out_dir.join("05a_crash_vacuum_flash_debris_1080p.png").display()
    );

    // Advance up to 40 s of 200 Hz ballistic physics until all 20 debris fragments settle on sunlit lunar terrain!
    flight.paused = false;
    for _ in 0..80 {
        flight.sim.advance_sim_s(0.5);
        if flight
            .sim
            .crash_field
            .as_ref()
            .is_some_and(|f| f.all_settled)
        {
            break;
        }
    }
    if let Some(ref f) = flight.sim.crash_field {
        let settled = f.fragments.iter().filter(|fr| fr.settled).count();
        println!(
            "CRASH_SETTLED_CHECK: elapsed={:.2}s frags={} settled={} all_settled={}",
            f.elapsed_s, f.fragments.len(), settled, f.all_settled
        );
    }
    flight.paused = true;
    let eye_settled = (site_east * 0.45 - site_north * 0.55 + site_up * 0.70).normalize();
    set_camera_from_mci(&mut flight, impact_p, eye_settled, site_up, 62.0);
    flight.render_current_frame_now();
    run_egui_capture(
        &ctx,
        &mut textures,
        phys_w,
        phys_h,
        ppp,
        &out_dir.join("05b_crash_settled_debris_modal_1080p.png"),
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

    flight.shutdown();
}
