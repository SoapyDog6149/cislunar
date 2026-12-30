//! Phase 6 — Headless 1920x1080 (125% DPI / 1536x864 logical) captures & CPU benchmarks:
//!   1. `01a_hardpoints_gizmos_front34_1080p.png` — Front 3/4 with Hardpoints & Gizmos 3D overlay
//!   2. `01b_hardpoints_gizmos_aft_underside_1080p.png` — Underside/aft with Hardpoints & Gizmos overlay
//!   3. `02a_inspector_rcs_quad_1080p.png` — Live Component Inspector on `rcs_q0` + wireframe highlight
//!   4. `02b_inspector_lox_tank_1080p.png` — Live Component Inspector on `tank_lox`
//!   5. `02c_inspector_hga_1080p.png` — Live Component Inspector on `hga_dish` + beam cone
//!   6. `02d_inspector_lidar_1080p.png` — Live Component Inspector on `lidar_trn` + FOV cone + slant range
//!   7. `03a_attitude_0deg_1080p.png` — Nominal 0° attitude (Solar high, HGA LOCK, LiDAR LOCK)
//!   8. `03b_attitude_180deg_1080p.png` — Flipped 180° attitude (Solar drops, HGA BODY MASK->OMNI, LiDAR NO RET)
//!   9. `04_mission_config_craft_selector_1080p.png` — Dynamic Mission Config Craft Selector with `thumbnail.png`

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::time::Instant;

use egui::{ClippedPrimitive, Color32, Context, Pos2, RawInput, Rect, TextureId, Vec2};
use glam::{DMat3, DQuat, DVec3};
use sim::constants::MOON_RADIUS_M;
use sim::craft::CraftRegistry;
use sim::ephemeris::{lunar_sky, DEFAULT_EPOCH_JD_UTC};
use sim::systems::{
    RealismPreset, VehicleSystemsExtInput, VehicleSystemsInput, VehicleSystemsState,
};
use ui::contracts::{LoaderHandle, QualityTier};
use ui::flight::{LiveFlightSession, RcahHoldMode, RealScenarioLoader, VelRefFrame};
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

fn run_egui_capture(
    ctx: &Context,
    textures: &mut HashMap<TextureId, TexImage>,
    phys_w: usize,
    phys_h: usize,
    ppp: f32,
    out_path: &Path,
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
    .expect("save capture PNG");
    println!("wrote {}", out_path.display());
}

fn percentile_ms(samples: &mut [f64], p: f64) -> f64 {
    samples.sort_by(|a, b| a.total_cmp(b));
    let idx = ((samples.len() as f64 * p) as usize).min(samples.len().saturating_sub(1));
    samples[idx]
}

fn run_phase6_cpu_benchmark() {
    let reg = CraftRegistry::discover_default().expect("discover crafts");
    let pkg = reg.get("nova_c_im3").expect("nova_c_im3");
    let jd = DEFAULT_EPOCH_JD_UTC;
    let sky = lunar_sky(jd);
    let r_orb = MOON_RADIUS_M + 100_000.0;
    let pos_mci = [r_orb, 0.0, 0.0];
    let q_ident = [1.0, 0.0, 0.0, 0.0];
    let inp = VehicleSystemsInput {
        jd_utc: jd,
        pos_mci,
        sun_dir_mci: sky.sun_dir,
        quat_body_to_mci: q_ident,
        omega_body: [0.02, -0.01, 0.005],
        alt_agl_m: 1_200.0,
        axial_accel_m_s2: 2.1,
        main_throttle: 0.65,
        gimbal_activity: 0.25,
        active_rcs_mask: 0x0003,
        settling_rcs_active: false,
        footpad_normal_forces_n: [0.0; 6],
    };
    let ext = VehicleSystemsExtInput {
        alpha_body: [0.05, -0.03, 0.01],
        terrain_ground_h_m: -120.0,
        landed_contacts: 0,
        rw_torque_req_body_nm: [0.0; 3],
        sim_phase_tag: None,
    };

    // 200 Hz descent physics (dt = 0.005 s)
    let mut sys_200 = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    for _ in 0..50 {
        sys_200.step_with_ext(0.005, &inp, &ext);
    }
    let mut samples_200 = Vec::with_capacity(2000);
    for _ in 0..2000 {
        let t0 = Instant::now();
        sys_200.step_with_ext(0.005, &inp, &ext);
        samples_200.push(t0.elapsed().as_secs_f64() * 1000.0);
    }
    let p50_200 = percentile_ms(&mut samples_200, 0.50);
    let p95_200 = percentile_ms(&mut samples_200, 0.95);

    // 1000x orbital warp (dt = 16.67 s per 60 Hz frame)
    let mut sys_warp = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    let mut inp_warp = inp;
    inp_warp.alt_agl_m = 100_000.0;
    inp_warp.main_throttle = 0.0;
    inp_warp.active_rcs_mask = 0;
    for _ in 0..50 {
        sys_warp.step_with_ext(16.6667, &inp_warp, &ext);
    }
    let mut samples_warp = Vec::with_capacity(1000);
    for _ in 0..1000 {
        let t0 = Instant::now();
        sys_warp.step_with_ext(16.6667, &inp_warp, &ext);
        samples_warp.push(t0.elapsed().as_secs_f64() * 1000.0);
    }
    let p50_warp = percentile_ms(&mut samples_warp, 0.50);
    let p95_warp = percentile_ms(&mut samples_warp, 0.95);

    println!(
        "PHASE6_CPU_200HZ_MS: p50={p50_200:.4} p95={p95_200:.4} (target < 0.15 ms)"
    );
    println!(
        "PHASE6_CPU_1000X_WARP_MS: p50={p50_warp:.4} p95={p95_warp:.4} (target < 0.20 ms)"
    );
}

fn wait_for_flight(loader: &mut RealScenarioLoader) -> Box<LiveFlightSession> {
    loop {
        loader.tick(1.0 / 60.0);
        if loader.progress().finished {
            return loader.take_ready_flight().expect("flight ready");
        }
        std::thread::sleep(std::time::Duration::from_millis(15));
    }
}

fn set_camera_from_mci(
    flight: &mut LiveFlightSession,
    pos_mci: [f64; 3],
    eye_dir_mci: DVec3,
    cam_up_hint: DVec3,
    dist_m: f64,
) {
    let up = DVec3::from_array(pos_mci).normalize();
    let east_raw = DVec3::new(-up.z, 0.0, up.x);
    let east = if east_raw.length_squared() > 1e-10 {
        east_raw.normalize()
    } else {
        DVec3::X
    };
    let north = up.cross(east).normalize();

    let off = eye_dir_mci.normalize();
    let off_enu = DVec3::new(off.dot(east), off.dot(north), off.dot(up)).normalize();
    let up_enu_hint = DVec3::new(cam_up_hint.dot(east), cam_up_hint.dot(north), cam_up_hint.dot(up));
    let mut right_enu = up_enu_hint.cross(off_enu);
    if right_enu.length_squared() < 1e-8 {
        right_enu = DVec3::Z.cross(off_enu);
    }
    if right_enu.length_squared() < 1e-8 {
        right_enu = DVec3::X;
    }
    let right_enu = right_enu.normalize();
    let cam_up_enu = off_enu.cross(right_enu).normalize();

    flight.camera.user_override = true;
    flight.camera.orient = DQuat::from_mat3(&DMat3::from_cols(right_enu, cam_up_enu, off_enu)).normalize();
    flight.camera.distance_m = dist_m;
    flight.camera.pan_enu = [0.0; 3];
}

fn build_quat_body_to_mci(east: DVec3, north: DVec3, up: DVec3) -> [f64; 4] {
    let q = DQuat::from_mat3(&DMat3::from_cols(east.normalize(), north.normalize(), up.normalize()))
        .normalize();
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
}

fn main() {
    let mut out_dir = PathBuf::from("phase6_captures_out");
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
    std::fs::create_dir_all(&out_dir).expect("create out_dir");

    run_phase6_cpu_benchmark();

    let phys_w = 1920usize;
    let phys_h = 1080usize;
    let ppp = 1.25_f32; // 1536x864 logical (125% Windows laptop DPI)

    let ctx = Context::default();
    theme::apply_theme(&ctx);
    let mut textures: HashMap<TextureId, TexImage> = HashMap::new();

    // ── Capture 4: Mission Config Craft Selector showing dynamic `crafts/nova_c_im3/thumbnail.png` ──
    {
        let mut cfg = MissionConfigState::new();
        cfg.preload_blocking();
        assert_eq!(cfg.selected_craft_id(), "nova_c_im3");
        run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &out_dir.join("04_mission_config_craft_selector_1080p.png"),
            |_ctx, ui| {
                let _ = config::show(ui, &mut cfg);
            },
        );
    }

    // ── Launch real Nova-C IM-3 craft package at Reiner Gamma 500 m AGL ──
    let mut scenario = default_scenario();
    scenario.start_phase_id = "lg".to_owned();
    scenario.latitude_deg = 7.5;
    scenario.longitude_deg = -58.9;
    scenario.epoch_utc = "2026-01-10T12:00:00Z".to_owned();
    scenario.epoch_jd_utc = sim::ephemeris::SimEpoch::parse_utc_iso(&scenario.epoch_utc)
        .map(|e| e.epoch_jd_utc);
    let vehicle = default_vehicle();

    let mut loader = RealScenarioLoader::default();
    loader.start_with_craft_and_realism(
        &scenario,
        "nova_c_im3",
        QualityTier::Medium,
        RealismPreset::Realistic,
        phys_w as u32,
        phys_h as u32,
    );
    let mut flight = wait_for_flight(&mut loader);
    assert!(flight.craft_package.is_some(), "CraftPackage must be loaded");
    flight.control.manual_override = true;
    flight.control.rcah_enabled = true;
    flight.control.rcah_mode = RcahHoldMode::Hold;
    flight.control.vel_frame = VelRefFrame::Surface;
    flight.control.rcs_enabled = true;
    flight.manual_warp = 1.0;
    flight.active_warp = 1.0;
    flight.width = phys_w as u32;
    flight.height = phys_h as u32;

    let mut live_settings = LiveSimSettings::default();
    live_settings.quality_tier = QualityTier::Medium;
    live_settings.realism_preset = RealismPreset::Realistic;
    live_settings.clock_default_utc = true;
    live_settings.glass_opacity = 0.90;

    let mut hud_state = HudState::default();
    hud_state.windows_initialized = true;
    hud_state.clock_initialized = true;
    hud_state.show_utc = true;
    let mut viewport_tex = None;

    // Position 500 m above a sunlit nearside spot where Earth sits ~18° above horizon (ideal for HGA boresight)
    // and Sun is high (~55° elevation) for strong solar array output and crisp lighting.
    let jd = flight.sim.current_jd_utc();
    let sky = lunar_sky(jd);
    let sun_dir = DVec3::from_array(sky.sun_dir).normalize();
    let earth_dir = DVec3::from_array(sky.earth_dir).normalize();
    let orth_sun = (sun_dir - earth_dir * sun_dir.dot(earth_dir)).normalize();
    // up_site · earth_dir = sin(18°) ≈ 0.31 -> Earth is 18° above local horizon (matches HGA +10° cant cleanly!)
    let up_site = (earth_dir * 0.31 + orth_sun * 0.95).normalize();
    let r_site = MOON_RADIUS_M + 500.0;
    let pos_site = (up_site * r_site).to_array();
    let vel_site = [0.0, 0.0, 0.0];

    // Attitude 0° (nominal approach): upright with 25° starboard-up roll so:
    //  - `-Y_body` (HGA boresight `(0.17,-0.97,0.17)`) faces Earth directly -> HGA LOCK (~1075 kbps)
    //  - `-Z_body` (LiDAR) is 25° off-nadir -> LOCK (~550 m slant range)
    //  - `st_a` (`+0.866 X, +0.500 Y`) clears 18° lunar limb keep-out -> StarT LOCK
    //  - Top & starboard solar arrays face Sun -> high solar W!
    let earth_horiz = (earth_dir - up_site * earth_dir.dot(up_site)).normalize();
    let north_0 = -earth_horiz;
    let east_base = north_0.cross(up_site).normalize();
    let roll_rad = 25.0_f64.to_radians();
    let east_0 = (east_base * roll_rad.cos() + up_site * roll_rad.sin()).normalize();
    let up_0 = east_0.cross(north_0).normalize();
    let q_0deg = build_quat_body_to_mci(east_0, north_0, up_0);

    // Attitude 180° (inverted & turned away from Earth/Sun):
    //  - `-Z_body` (LiDAR) points to deep space -> NO RET
    //  - `-Y_body` (HGA) faces opposite Earth -> BODY MASK -> OMNI LOCK (~9 kbps)
    //  - Solar panels face away from Sun -> ~0 W!
    let q_180deg = build_quat_body_to_mci(-east_base, -north_0, -up_site);

    let step_sys_for_attitude = |flight: &mut LiveFlightSession, q: [f64; 4], steps: usize, dt: f64| {
        if let Some(sys) = flight.sim.vehicle_systems_mut() {
            for _ in 0..steps {
                sys.step_with_ext(
                    dt,
                    &VehicleSystemsInput {
                        jd_utc: jd,
                        pos_mci: pos_site,
                        sun_dir_mci: sun_dir.to_array(),
                        quat_body_to_mci: q,
                        omega_body: [0.0; 3],
                        alt_agl_m: 500.0,
                        axial_accel_m_s2: 1.62,
                        main_throttle: 0.0,
                        gimbal_activity: 0.0,
                        active_rcs_mask: 0,
                        settling_rcs_active: false,
                        footpad_normal_forces_n: [0.0; 6],
                    },
                    &VehicleSystemsExtInput {
                        alpha_body: [0.0; 3],
                        terrain_ground_h_m: 0.0,
                        landed_contacts: 0,
                        rw_torque_req_body_nm: [0.0; 3],
                        sim_phase_tag: None,
                    },
                );
            }
        }
    };

    // ── Capture 1a: Hardpoints & Gizmos Front 3/4 (+ RCS Q0 firing) ──
    set_craft_state(&mut flight, pos_site, vel_site, q_0deg, 500.0);
    step_sys_for_attitude(&mut flight, q_0deg, 10, 10.0);
    flight.rcs_test_fire_mask = 0x000F; // RCS Q0 firing so bright amber arrows light up!
    flight.rcs_test_fire_timer_s = 1.0;
    flight.rcs_pulse.active_mask = 0x000F;
    let eye_front34 = (east_0 * 0.65 - north_0 * 0.68 + up_site * 0.34).normalize();
    set_camera_from_mci(&mut flight, pos_site, eye_front34, up_site, 8.6);
    flight.render_current_frame_now();
    hud_state.show_hardpoint_gizmos = true;
    hud_state.selected_component_id = None;
    run_egui_capture(
        &ctx,
        &mut textures,
        phys_w,
        phys_h,
        ppp,
        &out_dir.join("01a_hardpoints_gizmos_front34_1080p.png"),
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

    // ── Capture 1b: Hardpoints & Gizmos Underside / Aft 3/4 ──
    let eye_aft_under = (-east_0 * 0.52 + north_0 * 0.68 - up_site * 0.52).normalize();
    set_camera_from_mci(&mut flight, pos_site, eye_aft_under, up_site, 8.8);
    flight.render_current_frame_now();
    run_egui_capture(
        &ctx,
        &mut textures,
        phys_w,
        phys_h,
        ppp,
        &out_dir.join("01b_hardpoints_gizmos_aft_underside_1080p.png"),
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

    // ── Capture 2a/2b/2c/2d: Live Right-Click Component Inspector cards ──
    set_camera_from_mci(&mut flight, pos_site, eye_front34, up_site, 8.4);
    flight.render_current_frame_now();
    hud_state.show_hardpoint_gizmos = false;

    for (comp_id, show_cone, pos, fname) in [
        ("rcs_q0", false, Pos2::new(980.0, 140.0), "02a_inspector_rcs_quad_1080p.png"),
        ("tank_lox", false, Pos2::new(980.0, 140.0), "02b_inspector_lox_tank_1080p.png"),
        ("hga_dish", true, Pos2::new(980.0, 140.0), "02c_inspector_hga_1080p.png"),
        ("lidar_trn", true, Pos2::new(980.0, 140.0), "02d_inspector_lidar_1080p.png"),
    ] {
        hud_state.selected_component_id = Some(comp_id.to_owned());
        hud_state.inspector_pinned = true;
        hud_state.inspector_pos = Some(pos);
        hud_state.inspector_show_fov_cone = show_cone;
        hud_state.inspector_fault_open = false;
        run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &out_dir.join(fname),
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

    // ── Capture 3a vs 3b: Contrasting 0° vs 180° Craft Attitudes with all 4 zTheme windows ──
    hud_state.selected_component_id = None;
    hud_state.inspector_pinned = false;
    hud_state.show_hardpoint_gizmos = false;
    hud_state.win_prop_cryo = true;
    hud_state.win_eps_power = true;
    hud_state.win_thermal_tcs = true;
    hud_state.win_comms_sys = true;
    flight.rcs_test_fire_mask = 0;
    flight.rcs_test_fire_timer_s = 0.0;
    flight.rcs_pulse.active_mask = 0;

    // 0° Attitude
    set_craft_state(&mut flight, pos_site, vel_site, q_0deg, 500.0);
    step_sys_for_attitude(&mut flight, q_0deg, 30, 30.0);
    if let Some(sys) = flight.sim.vehicle_systems() {
        let lidar_ret = sys.sensors.rangefinders.iter().any(|r| r.has_return);
        println!(
            "ATTITUDE_0DEG: solar={:.1}W link={:?} kbps={:.0} hga_mask={} lidar_ret={} st_valid={}",
            sys.eps.solar_w,
            sys.comms.link_state,
            sys.comms.downlink_kbps,
            sys.comms.hga_body_masked,
            lidar_ret,
            sys.sensors.star_tracker.valid
        );
    }
    set_camera_from_mci(&mut flight, pos_site, eye_front34, up_site, 9.8);
    flight.render_current_frame_now();
    run_egui_capture(
        &ctx,
        &mut textures,
        phys_w,
        phys_h,
        ppp,
        &out_dir.join("03a_attitude_0deg_1080p.png"),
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

    // 180° Attitude (upside down & turned away; pan_enu z=-4.16 centers inverted lander CG in viewport!)
    set_craft_state(&mut flight, pos_site, vel_site, q_180deg, 500.0);
    step_sys_for_attitude(&mut flight, q_180deg, 30, 30.0);
    if let Some(sys) = flight.sim.vehicle_systems() {
        let lidar_ret = sys.sensors.rangefinders.iter().any(|r| r.has_return);
        println!(
            "ATTITUDE_180DEG: solar={:.1}W link={:?} kbps={:.0} hga_mask={} lidar_ret={} st_valid={}",
            sys.eps.solar_w,
            sys.comms.link_state,
            sys.comms.downlink_kbps,
            sys.comms.hga_body_masked,
            lidar_ret,
            sys.sensors.star_tracker.valid
        );
    }
    set_camera_from_mci(&mut flight, pos_site, eye_front34, up_site, 9.8);
    flight.camera.pan_enu = [0.0, 0.0, -4.16];
    flight.render_current_frame_now();
    run_egui_capture(
        &ctx,
        &mut textures,
        phys_w,
        phys_h,
        ppp,
        &out_dir.join("03b_attitude_180deg_1080p.png"),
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
