//! Phase 5 — Headless 1920x1080 (125% DPI / 1536x864 logical) spacecraft systems captures,
//! 28-day lunar day/night soak CSV export, and subsystem CPU step-cost benchmark.
//!
//! Outputs (into `--out-dir`):
//!   1. `01_cockpit_realistic_4windows_1080p.png` — sunlit cockpit, Realistic preset, all 4 zTheme windows open
//!   2. `02_lunar_eclipse_umbra_1080p.png` — lunar umbra eclipse (0 W solar, battery discharge, heaters on)
//!   3. `03_farside_occulted_prv_vent_1080p.png` — far-side OCC blackout + active PRV boiloff vent wisp
//!   4. `04_multiday_soak_28d.csv` — 14-day sunlit + 14-day lunar-night soak time series

use std::collections::HashMap;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::Instant;

use egui::{ClippedPrimitive, Color32, Context, Pos2, RawInput, Rect, TextureId, Vec2};
use sim::constants::MOON_RADIUS_M;
use sim::ephemeris::{lunar_sky, DEFAULT_EPOCH_JD_UTC};
use sim::systems::{
    RealismPreset, VehicleSystemsConfig, VehicleSystemsInput, VehicleSystemsState,
};
use ui::contracts::{LoaderHandle, QualityTier};
use ui::flight::{RcahHoldMode, RealScenarioLoader, VelRefFrame};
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

fn run_cpu_benchmark_and_soak(out_dir: &Path) {
    // 1. CPU step-cost benchmark: 2,000 steps @ 200 Hz + 2,000 steps @ 1000x warp (dt=16.67s)
    let r = MOON_RADIUS_M + 100_000.0;
    let sun = [1.0, 0.0, 0.0];
    let inp = VehicleSystemsInput {
        jd_utc: DEFAULT_EPOCH_JD_UTC,
        pos_mci: [r, 0.0, 0.0],
        sun_dir_mci: sun,
        quat_body_to_mci: [1.0, 0.0, 0.0, 0.0],
        omega_body: [0.002, -0.001, 0.0],
        alt_agl_m: 100_000.0,
        axial_accel_m_s2: 0.0,
        main_throttle: 0.0,
        gimbal_activity: 0.0,
        active_rcs_mask: 0x0011,
        settling_rcs_active: false,
        footpad_normal_forces_n: [0.0; 6],
    };

    let mut sys_200 = VehicleSystemsState::new(VehicleSystemsConfig::default());
    let mut t_200 = Vec::with_capacity(2000);
    for i in 0..2000 {
        let mut s_inp = inp;
        s_inp.jd_utc = DEFAULT_EPOCH_JD_UTC + (i as f64 * 0.005) / 86_400.0;
        let t0 = Instant::now();
        sys_200.step(0.005, &s_inp);
        t_200.push(t0.elapsed().as_secs_f64() * 1000.0);
    }

    let mut sys_warp = VehicleSystemsState::new(VehicleSystemsConfig::default());
    let mut t_warp = Vec::with_capacity(2000);
    for i in 0..2000 {
        let mut s_inp = inp;
        s_inp.jd_utc = DEFAULT_EPOCH_JD_UTC + (i as f64 * 16.6667) / 86_400.0;
        let t0 = Instant::now();
        sys_warp.step(16.6667, &s_inp);
        t_warp.push(t0.elapsed().as_secs_f64() * 1000.0);
    }

    println!(
        "SYSTEMS_CPU_200HZ p50={:.4} ms  p95={:.4} ms  (n=2000)",
        percentile_ms(&mut t_200, 0.50),
        percentile_ms(&mut t_200, 0.95)
    );
    println!(
        "SYSTEMS_CPU_1000X p50={:.4} ms  p95={:.4} ms  (n=2000, dt=16.67s)",
        percentile_ms(&mut t_warp, 0.50),
        percentile_ms(&mut t_warp, 0.95)
    );

    // 2. 28-day soak CSV (14 days sunlit + 14 days lunar night, 300 s steps, sample every 30 min = 6 steps)
    let csv_path = out_dir.join("04_multiday_soak_28d.csv");
    let mut f = std::fs::File::create(&csv_path).expect("create soak CSV");
    writeln!(
        f,
        "day,sunlit,t_hull_k,t_bat_k,t_lox_k,t_lch4_k,p_lox_bar,p_lch4_bar,boiloff_lox_kg,boiloff_lch4_kg,soc_pct,v_bus_v,heater_w"
    )
    .expect("write CSV header");

    let mut sys = VehicleSystemsState::new(VehicleSystemsConfig::default());
    let r_surf = MOON_RADIUS_M + 100.0;
    let sun_y = [0.0, 1.0, 0.0];
    let dt = 300.0;
    let steps_per_14d = (14 * 86_400) / 300;
    let mut rows = 0usize;
    for i in 0..(2 * steps_per_14d) {
        let sunlit = i < steps_per_14d;
        let pos = if sunlit {
            [0.0, r_surf, 0.0]
        } else {
            [0.0, -r_surf, 0.0]
        };
        let jd = DEFAULT_EPOCH_JD_UTC + (i as f64 * dt) / 86_400.0;
        let s_inp = VehicleSystemsInput {
            jd_utc: jd,
            pos_mci: pos,
            sun_dir_mci: sun_y,
            quat_body_to_mci: [1.0, 0.0, 0.0, 0.0],
            omega_body: [0.0; 3],
            alt_agl_m: 100.0,
            axial_accel_m_s2: 1.62,
            main_throttle: 0.0,
            gimbal_activity: 0.0,
            active_rcs_mask: 0,
            settling_rcs_active: false,
            footpad_normal_forces_n: [0.0; 6],
        };
        sys.step(dt, &s_inp);
        if i % 6 == 0 {
            let day = ((i + 1) as f64 * dt) / 86_400.0;
            writeln!(
                f,
                "{day:.4},{},{:.3},{:.3},{:.3},{:.3},{:.4},{:.4},{:.4},{:.4},{:.2},{:.3},{:.2}",
                u8::from(sunlit),
                sys.thermal.temp_k(sim::systems::ThermalNodeId::OuterHullMli),
                sys.thermal.temp_k(sim::systems::ThermalNodeId::BatteryPack),
                sys.thermal.temp_k(sim::systems::ThermalNodeId::LoxTank),
                sys.thermal.temp_k(sim::systems::ThermalNodeId::Lch4Tank),
                sys.propulsion.lox.pressure_bar,
                sys.propulsion.lch4.pressure_bar,
                sys.propulsion.lox.cumulative_boiloff_kg,
                sys.propulsion.lch4.cumulative_boiloff_kg,
                sys.eps.battery.soc * 100.0,
                sys.eps.battery.bus_voltage_v,
                sys.thermal.total_heater_w
            )
            .expect("write soak row");
            rows += 1;
        }
    }
    println!(
        "wrote {} ({rows} rows; final LOX boiloff={:.2} kg, LCH4 boiloff={:.2} kg, SoC={:.1}%)",
        csv_path.display(),
        sys.propulsion.lox.cumulative_boiloff_kg,
        sys.propulsion.lch4.cumulative_boiloff_kg,
        sys.eps.battery.soc * 100.0
    );
}

fn wait_for_flight(loader: &mut RealScenarioLoader) -> ui::flight::LiveFlightSession {
    while !loader.progress().finished {
        loader.tick(0.05);
        std::thread::sleep(std::time::Duration::from_millis(50));
    }
    *loader.take_ready_flight().expect("ready flight")
}

fn set_orbit_state(
    flight: &mut ui::flight::LiveFlightSession,
    pos_mci: [f64; 3],
    vel_mci: [f64; 3],
    quat_wxyz: [f64; 4],
) {
    flight.sim.state.position_mci =
        sim::frames::Position(sim::frames::Vec3::new(pos_mci[0], pos_mci[1], pos_mci[2]));
    flight.sim.state.velocity_mci =
        sim::frames::Velocity(sim::frames::Vec3::new(vel_mci[0], vel_mci[1], vel_mci[2]));
    if let Some(att) =
        sim::frames::BodyAttitude::from_components(quat_wxyz[0], quat_wxyz[1], quat_wxyz[2], quat_wxyz[3])
    {
        flight.sim.state.attitude = att;
    }
    flight.sim.last_telem.pos_mci = pos_mci;
    flight.sim.last_telem.vel_mci = vel_mci;
    flight.sim.last_telem.quat_body_to_mci = quat_wxyz;
}

fn norm3(v: [f64; 3]) -> [f64; 3] {
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1e-12);
    [v[0] / l, v[1] / l, v[2] / l]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Build unit `[w, x, y, z]` quaternion mapping body `+Y` (dorsal solar panel axis) to `sun_dir`
/// while keeping body `+Z` (visual lander up) roughly aligned with `up_hint`.
fn quat_sun_dorsal(sun_dir: [f64; 3], up_hint: [f64; 3]) -> [f64; 4] {
    let by = glam::DVec3::from_array(norm3(sun_dir));
    let mut bx = glam::DVec3::from_array(cross3(by.to_array(), norm3(up_hint)));
    if bx.length_squared() < 1e-6 {
        bx = by.cross(glam::DVec3::X);
    }
    bx = bx.normalize();
    let bz = bx.cross(by).normalize();
    let q = glam::DQuat::from_mat3(&glam::DMat3::from_cols(bx, by, bz)).normalize();
    [q.w, q.x, q.y, q.z]
}

/// Orient `FlightCamera` in local ENU frame from a desired world-space eye offset direction.
fn set_camera_from_mci(
    flight: &mut ui::flight::LiveFlightSession,
    pos_mci: [f64; 3],
    eye_dir_mci: [f64; 3],
    up_hint_mci: [f64; 3],
    distance_m: f64,
) {
    let up = glam::DVec3::from_array(norm3(pos_mci));
    let east_raw = glam::DVec3::new(-up.z, 0.0, up.x);
    let east = if east_raw.length_squared() > 1e-10 {
        east_raw.normalize()
    } else {
        glam::DVec3::X
    };
    let north = up.cross(east).normalize();
    let to_enu = |v: [f64; 3]| -> glam::DVec3 {
        let gv = glam::DVec3::from_array(v);
        glam::DVec3::new(gv.dot(east), gv.dot(north), gv.dot(up))
    };
    let off = to_enu(eye_dir_mci).normalize();
    let mut cam_up_hint = to_enu(up_hint_mci).normalize();
    if cam_up_hint.cross(off).length_squared() < 1e-6 {
        cam_up_hint = glam::DVec3::Z;
    }
    let right = cam_up_hint.cross(off).normalize();
    let cam_up = off.cross(right).normalize();
    flight.camera.user_override = true;
    flight.camera.orient = glam::DQuat::from_mat3(&glam::DMat3::from_cols(right, cam_up, off)).normalize();
    flight.camera.yaw_deg = off.y.atan2(off.x).to_degrees().rem_euclid(360.0);
    flight.camera.pitch_deg = off.z.clamp(-1.0, 1.0).asin().to_degrees();
    flight.camera.distance_m = distance_m;
}

fn parse_tier(s: &str) -> QualityTier {
    match s.to_ascii_lowercase().as_str() {
        "low" => QualityTier::Low,
        "medium" | "med" => QualityTier::Medium,
        "high" => QualityTier::High,
        "ultra" => QualityTier::Ultra,
        other => panic!("Unknown --tier {other:?} (expected low|medium|high|ultra)"),
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut out_dir = PathBuf::from("phase5_captures");
    let mut tier = QualityTier::High;
    let mut i = 0;
    while i < args.len() {
        if args[i] == "--out-dir" && i + 1 < args.len() {
            out_dir = PathBuf::from(&args[i + 1]);
            i += 2;
        } else if args[i] == "--tier" && i + 1 < args.len() {
            tier = parse_tier(&args[i + 1]);
            i += 2;
        } else {
            out_dir = PathBuf::from(&args[i]);
            i += 1;
        }
    }
    std::fs::create_dir_all(&out_dir).expect("mkdir out_dir");

    run_cpu_benchmark_and_soak(&out_dir);

    let phys_w = 1920usize;
    let phys_h = 1080usize;
    let ppp = 1.25_f32; // Exact Windows 125% DPI (1536x864 logical / 1920x1080 physical)

    let vehicle = default_vehicle();
    let mut scenario = default_scenario();
    scenario.start_phase_id = "orbit".to_owned();
    scenario.apoapsis_alt_km = 120.0;
    scenario.periapsis_alt_km = 100.0;
    scenario.starting_altitude_km = 100.0;
    scenario.inclination_deg = 28.5;
    scenario.target_site = "Reiner Gamma (Oceanus Procellarum)".to_owned();
    // Last Quarter Moon: sun_dir ~ perpendicular to earth_dir so eclipse still has live DSN & far-side is sunlit!
    let lq_jd = sim::ephemeris::julian_day_utc(2026, 1, 10, 12, 0, 0.0);
    scenario.epoch_jd_utc = Some(lq_jd);
    scenario.epoch_utc = "2026-01-10T12:00:00Z".to_owned();

    let mut loader = RealScenarioLoader::default();
    loader.start_with_realism(
        &scenario,
        tier,
        RealismPreset::Realistic,
        phys_w as u32,
        phys_h as u32,
    );
    let mut flight = wait_for_flight(&mut loader);
    flight.control.manual_override = true;
    flight.control.rcah_enabled = true;
    flight.control.rcah_mode = RcahHoldMode::Retrograde;
    flight.control.vel_frame = VelRefFrame::Orbital;
    flight.control.rcs_enabled = true;
    flight.manual_warp = 1.0;
    flight.active_warp = 1.0;
    flight.width = phys_w as u32;
    flight.height = phys_h as u32;

    let ctx = Context::default();
    theme::apply_theme(&ctx);
    let mut live_settings = LiveSimSettings::default();
    live_settings.quality_tier = tier;
    live_settings.realism_preset = RealismPreset::Realistic;
    live_settings.clock_default_utc = true;
    live_settings.glass_opacity = 0.90;

    let mut hud_state = HudState::default();
    hud_state.windows_initialized = true;
    hud_state.clock_initialized = true;
    hud_state.show_utc = true;
    hud_state.win_prop_cryo = true;
    hud_state.win_eps_power = true;
    hud_state.win_thermal_tcs = true;
    hud_state.win_comms_sys = true;
    let mut viewport_tex = None;
    let mut textures: HashMap<TextureId, TexImage> = HashMap::new();

    // Capture 1: Sunlit cockpit (Realistic preset) with all 4 new zTheme windows open & unclipped
    let jd = flight.sim.current_jd_utc();
    let sky = lunar_sky(jd);
    let r_orb = MOON_RADIUS_M + 100_000.0;
    let sun_dir = norm3(sky.sun_dir);
    let earth_dir = norm3(sky.earth_dir);
    let sun_earth_dot = sun_dir[0] * earth_dir[0] + sun_dir[1] * earth_dir[1] + sun_dir[2] * earth_dir[2];
    println!(
        "EPOCH 2026-01-10T12:00:00Z jd={jd:.4} sun·earth={sun_earth_dot:.3} (deg={:.1})",
        sun_earth_dot.clamp(-1.0, 1.0).acos().to_degrees()
    );

    let p1_dir = norm3([
        0.71 * sun_dir[0] + 0.71 * earth_dir[0],
        0.71 * sun_dir[1] + 0.71 * earth_dir[1],
        0.71 * sun_dir[2] + 0.71 * earth_dir[2],
    ]);
    let p1 = [p1_dir[0] * r_orb, p1_dir[1] * r_orb, p1_dir[2] * r_orb];
    let v_orb = (sim::constants::MOON_MU_M3_S2 / r_orb).sqrt();
    let v1_dir = norm3(cross3(p1_dir, [0.0, 1.0, 0.0]));
    let v1 = [v1_dir[0] * v_orb, v1_dir[1] * v_orb, v1_dir[2] * v_orb];
    let q_sun = quat_sun_dorsal(sun_dir, p1_dir);
    set_orbit_state(&mut flight, p1, v1, q_sun);
    if let Some(sys) = flight.sim.vehicle_systems_mut() {
        for _ in 0..10 {
            sys.step(
                30.0,
                &VehicleSystemsInput {
                    jd_utc: jd,
                    pos_mci: p1,
                    sun_dir_mci: sun_dir,
                    quat_body_to_mci: q_sun,
                    omega_body: [0.0; 3],
                    alt_agl_m: 100_000.0,
                    axial_accel_m_s2: 0.0,
                    main_throttle: 0.0,
                    gimbal_activity: 0.0,
                    active_rcs_mask: 0,
                    settling_rcs_active: false,
                    footpad_normal_forces_n: [0.0; 6],
                },
            );
        }
        println!(
            "CAPTURE1 sunlit solar={:.1}W load={:.1}W net={:.1}W ecl={:.2} occulted={} link={:?}",
            sys.eps.solar_w,
            sys.eps.total_load_w,
            sys.eps.net_w,
            sys.eps.eclipse_vis,
            sys.comms.earth_occulted,
            sys.comms.link_state
        );
        assert!(sys.eps.solar_w > 100.0, "expected sunlit solar generation >100 W");
        assert!(!sys.comms.earth_occulted, "expected live DSN link in Capture 1");
    }
    let body_up1 = glam::DQuat::from_xyzw(q_sun[1], q_sun[2], q_sun[3], q_sun[0]) * glam::DVec3::Z;
    set_camera_from_mci(
        &mut flight,
        p1,
        norm3([
            sun_dir[0] * 0.65 + earth_dir[0] * 0.55 + p1_dir[0] * 0.35,
            sun_dir[1] * 0.65 + earth_dir[1] * 0.55 + p1_dir[1] * 0.35,
            sun_dir[2] * 0.65 + earth_dir[2] * 0.55 + p1_dir[2] * 0.35,
        ]),
        body_up1.to_array(),
        10.5,
    );
    flight.render_current_frame_now();
    run_egui_capture(
        &ctx,
        &mut textures,
        phys_w,
        phys_h,
        ppp,
        &out_dir.join("01_cockpit_realistic_4windows_1080p.png"),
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

    // Capture 2: Lunar umbra eclipse (0 W solar, discharging battery, survival heaters active, live DSN)
    let p_ecl_dir = norm3([
        -0.92 * sun_dir[0] + 0.39 * earth_dir[0],
        -0.92 * sun_dir[1] + 0.39 * earth_dir[1],
        -0.92 * sun_dir[2] + 0.39 * earth_dir[2],
    ]);
    let p_ecl = [p_ecl_dir[0] * r_orb, p_ecl_dir[1] * r_orb, p_ecl_dir[2] * r_orb];
    let v_ecl_dir = norm3(cross3(p_ecl_dir, [0.0, 1.0, 0.0]));
    let v_ecl = [v_ecl_dir[0] * v_orb, v_ecl_dir[1] * v_orb, v_ecl_dir[2] * v_orb];
    let q_ecl = quat_sun_dorsal(sun_dir, p_ecl_dir);
    set_orbit_state(&mut flight, p_ecl, v_ecl, q_ecl);
    if let Some(sys) = flight.sim.vehicle_systems_mut() {
        // Cool battery slightly below thermostat turn-on (279 K) so heaters fire visibly in umbra.
        sys.thermal.nodes[sim::systems::ThermalNodeId::BatteryPack as usize].temp_k = 276.5;
        sys.thermal.nodes[sim::systems::ThermalNodeId::AvionicsBay as usize].temp_k = 263.5;
        sys.step(
            10.0,
            &VehicleSystemsInput {
                jd_utc: jd,
                pos_mci: p_ecl,
                sun_dir_mci: sun_dir,
                quat_body_to_mci: q_ecl,
                omega_body: [0.0; 3],
                alt_agl_m: 100_000.0,
                axial_accel_m_s2: 0.0,
                main_throttle: 0.0,
                gimbal_activity: 0.0,
                active_rcs_mask: 0,
                settling_rcs_active: false,
                footpad_normal_forces_n: [0.0; 6],
            },
        );
        println!(
            "CAPTURE2 eclipse ecl={:.3} solar={:.2}W load={:.1}W heaters={:.1}W occulted={} link={:?} kbps={:.0}",
            sys.eps.eclipse_vis,
            sys.eps.solar_w,
            sys.eps.total_load_w,
            sys.thermal.total_heater_w,
            sys.comms.earth_occulted,
            sys.comms.link_state,
            sys.comms.downlink_kbps
        );
        assert!(sys.eps.eclipse_vis < 0.05, "expected lunar umbra (ecl < 0.05)");
        assert!(sys.eps.solar_w < 1.0, "expected ~0 W solar in umbra");
        assert!(sys.thermal.total_heater_w > 1.0, "expected survival heaters active in umbra");
        assert!(!sys.comms.earth_occulted, "expected live DSN link during eclipse");
    }
    let body_up2 = glam::DQuat::from_xyzw(q_ecl[1], q_ecl[2], q_ecl[3], q_ecl[0]) * glam::DVec3::Z;
    let eye_ecl = (glam::DVec3::from_array(earth_dir) * 0.84 + body_up2 * 0.54).normalize();
    set_camera_from_mci(&mut flight, p_ecl, eye_ecl.to_array(), body_up2.to_array(), 10.5);
    flight.render_current_frame_now();
    run_egui_capture(
        &ctx,
        &mut textures,
        phys_w,
        phys_h,
        ppp,
        &out_dir.join("02_lunar_eclipse_umbra_1080p.png"),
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

    // Capture 3: Far-side Earth-occulted blackout (OCC) + backlit PRV boiloff vent wisps in vacuum
    let p_far_dir = norm3([
        -0.95 * earth_dir[0] + 0.31 * sun_dir[0],
        -0.95 * earth_dir[1] + 0.31 * sun_dir[1],
        -0.95 * earth_dir[2] + 0.31 * sun_dir[2],
    ]);
    let p_far = [p_far_dir[0] * r_orb, p_far_dir[1] * r_orb, p_far_dir[2] * r_orb];
    let v_far_dir = norm3(cross3(p_far_dir, [0.0, 1.0, 0.0]));
    let v_far = [v_far_dir[0] * v_orb, v_far_dir[1] * v_orb, v_far_dir[2] * v_orb];
    let q_far = quat_sun_dorsal(sun_dir, p_far_dir);
    set_orbit_state(&mut flight, p_far, v_far, q_far);
    if let Some(sys) = flight.sim.vehicle_systems_mut() {
        sys.command_manual_vent(true);
        sys.step(
            2.0,
            &VehicleSystemsInput {
                jd_utc: jd,
                pos_mci: p_far,
                sun_dir_mci: sun_dir,
                quat_body_to_mci: q_far,
                omega_body: [0.0; 3],
                alt_agl_m: 100_000.0,
                axial_accel_m_s2: 0.0,
                main_throttle: 0.0,
                gimbal_activity: 0.0,
                active_rcs_mask: 0,
                settling_rcs_active: false,
                footpad_normal_forces_n: [0.0; 6],
            },
        );
        let vent_i = sys.propulsion.prv_vent_intensity();
        println!(
            "CAPTURE3 farside occulted={} kbps={:.1} link={:?} ecl={:.2} prv_vent={:.3}",
            sys.comms.earth_occulted,
            sys.comms.downlink_kbps,
            sys.comms.link_state,
            sys.eps.eclipse_vis,
            vent_i
        );
        assert!(sys.comms.earth_occulted, "expected Earth occultation on far side");
        assert!(sys.comms.downlink_kbps < 0.01, "expected 0 kbps while occulted");
        assert!(vent_i > 0.3, "expected active PRV vent intensity > 0.3, got {vent_i}");
    }
    // Side-on view looking slightly upward across the horizon into starry space so BOTH backlit PRV wisps pop!
    let fq = glam::DQuat::from_xyzw(q_far[1], q_far[2], q_far[3], q_far[0]);
    let body_north_far = fq * glam::DVec3::Y;
    let body_up_far = fq * glam::DVec3::Z;
    let eye_far = (body_north_far * 0.92 - glam::DVec3::from_array(p_far_dir) * 0.34).normalize();
    set_camera_from_mci(&mut flight, p_far, eye_far.to_array(), body_up_far.to_array(), 9.0);
    flight.render_current_frame_now();
    run_egui_capture(
        &ctx,
        &mut textures,
        phys_w,
        phys_h,
        ppp,
        &out_dir.join("03_farside_occulted_prv_vent_1080p.png"),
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
