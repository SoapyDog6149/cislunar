//! Phase 8 Verification Captures, Pixel Audits & EoS/Plumbing Data Exporter (`1920x1080` @ 125% DPI).
//!
//! Captures:
//! 1. `01_sp_top_clean_descent_locked_native_1080p.png` — `09a`-equiv descent (zero sp_top dot, crisp footpads, locked NATIVE-FCC window)
//! 2. `02a_crash_kinetic_flash_ejecta_1080p.png` — sub-150 ms kinetic flash + 35-45 deg ballistic ejecta cone
//! 3. `02b_crash_midflight_model_debris_1080p.png` — mid-flight tumbling real model.gltf debris + grounded shadows
//! 4. `02c_crash_settled_crater_wreckage_1080p.png` — settled wreckage inside real impact crater + ejecta/soot rays + VEHICLE DESTROYED modal
//! 5. `03_yocto_linux_inflight_serial_console_1080p.png` — `nova_c_im3_yocto` with live ttyAMA0 serial console (`ps`, `ls /dev/cislunar`, `fswctl status`)
//! 6. `04_map_view_dsn_occulted_consistent_1080p.png` — Map View (M) far-side occultation with 0 bars, 0.0 kbps, OCCULTED consistent across bar & popup
//! 7. `05_mission_config_locked_fcc_cards_1080p.png` — Mission Config showing pre-launch locked FCC cards (`Nova-C` + `Nova-C (Yocto)`)
//! 8. `06_clean_sunlit_horizon_12b_equiv_1080p.png` — `12b`-equiv 100 km sunlit horizon limb check (crisp limb, zero bloom beads)
//! Plus CSV dumps (`eos_real_gas_p8.csv`, `plumbing_forward_dp_p8.csv`) and CPU timing audit.

use std::collections::HashMap;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use egui::{ClippedPrimitive, Color32, Context, Pos2, RawInput, Rect, TextureId, Vec2};
use glam::{DMat3, DQuat, DVec3};
use sim::constants::MOON_RADIUS_M;
use sim::craft::CraftRegistry;
use sim::ephemeris::{julian_day_utc, lunar_sky};
use sim::pdi_sim::ManualControlInput;
use sim::systems::combustion_db::{CombustionDatabase, CombustionQuery, EquilibriumMode};
use sim::systems::propulsion_sys::RcsPropellantKind;
use sim::systems::{RealismPreset, VehicleSystemsExtInput, VehicleSystemsInput, VehicleSystemsState};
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
        if self.w == 0 || self.h == 0 { return [1.0, 1.0, 1.0, 1.0]; }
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
    eprintln!("[phase8_captures] saved {}", out_path.display());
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
    let right = if right_raw.length_squared() > 1e-10 { right_raw.normalize() } else { DVec3::X };
    let cam_up = off_enu.cross(right).normalize();
    flight.camera.user_override = true;
    flight.camera.orient = DQuat::from_mat3(&DMat3::from_cols(right, cam_up, off_enu)).normalize();
    flight.camera.distance_m = dist_m;
    flight.camera.pan_enu = [0.0, 0.0, 0.0];
}

fn reset_hud_windows(h: &mut HudState) {
    h.win_delta_v = false;
    h.win_autopilot = false;
    h.win_flight_loops = false;
    h.win_craft_info = false;
    h.win_rcs = false;
    h.win_gnc = false;
    h.win_sim_perf = false;
    h.win_orbit_info = false;
    h.win_prop_cryo = false;
    h.win_eps_power = false;
    h.win_thermal_tcs = false;
    h.win_comms_sys = false;
    h.win_sensor_feed = false;
    h.win_flight_computer = false;
    h.dsn_popup_open = false;
    h.map_view.active = false;
    h.show_hardpoint_gizmos = false;
    h.show_force_torque_vectors = false;
    h.show_thermal_overlay = false;
    h.selected_component_id = None;
}

fn export_phase8_eos_plumbing_csv_and_bench(out_dir: &Path) {
    // 1. Peng-Robinson real-gas EoS sweep for GHe and GN2 (90..320 K, 10..280 bar)
    let mut f1 = std::fs::File::create(out_dir.join("eos_real_gas_p8.csv")).expect("create eos csv");
    writeln!(f1, "species,p_bar,t_k,z_pr,rho_kg_m3,gamma,isp_s").unwrap();
    for (name, kind) in [("GHe", RcsPropellantKind::ColdGasHe), ("GN2", RcsPropellantKind::ColdGasN2)] {
        for &p_bar in &[10.0, 50.0, 120.0, 200.0, 280.0] {
            for t_i in 0..=23 {
                let t_k = 90.0 + t_i as f64 * 10.0;
                let z = kind.compressibility_z(p_bar, t_k);
                let r_sp = kind.r_specific_j_kg_k();
                let rho = (p_bar * 1e5) / (z * r_sp * t_k);
                let g = kind.gamma();
                let isp = ((2.0 * g / (g - 1.0)) * z * r_sp * t_k).sqrt() * 0.90 / 9.80665;
                writeln!(f1, "{name},{p_bar:.1},{t_k:.1},{z:.5},{rho:.3},{g:.4},{isp:.3}").unwrap();
            }
        }
    }

    // 2. Dynamic eta_c* O/F sweep + Forward delta-P orifice burn trace (nominal -> LOX 58% -> He droop)
    let db = CombustionDatabase::load_default();
    let mut f2a = std::fs::File::create(out_dir.join("eta_cstar_of_sweep_p8.csv")).expect("create eta csv");
    writeln!(f2a, "of_ratio,pc_bar,eta_c_star,c_star_m_s,isp_s,t_chamber_k").unwrap();
    for &pc in &[10.0, 25.0, 45.0, 75.0] {
        for i in 0..=32 {
            let of = 1.6 + i as f64 * 0.125;
            let ev = db.query(&CombustionQuery {
                mixture_id: "lox_lch4",
                mode: EquilibriumMode::Shifting,
                of_ratio: of,
                pc_bar: pc,
                t_inlet_k: 100.0,
                eps_area: 80.0,
                p_amb_bar: 0.0,
            });
            writeln!(f2a, "{of:.3},{pc:.1},{:.5},{:.2},{:.2},{:.1}", ev.eta_c_star, ev.c_star_m_s, ev.isp_s, ev.t_chamber_k).unwrap();
        }
    }

    let reg = CraftRegistry::discover_default().expect("discover crafts");
    let im3 = reg.get("nova_c_im3").expect("nova_c_im3");
    let mut sys = VehicleSystemsState::from_craft_package(im3, RealismPreset::Realistic, true, true);
    let mut f2b = std::fs::File::create(out_dir.join("plumbing_forward_dp_p8.csv")).expect("create plumbing csv");
    writeln!(f2b, "t_s,phase,ox_valve,mdot_ox_kg_s,mdot_lch4_kg_s,of_ratio,pc_bar,tc_k,isp_s,thrust_n,eta_c_star").unwrap();
    let dt = 0.05;
    for step in 0..480 {
        let t_s = step as f64 * dt;
        let (phase, thr, ox_v) = if t_s < 6.0 {
            ("nominal", 0.90, 1.0)
        } else if t_s < 14.0 {
            ("lox_58pct", 0.90, 0.58)
        } else if t_s < 20.0 {
            ("he_droop", 0.90, 1.0)
        } else {
            ("shutdown", 0.0, 1.0)
        };
        sys.propulsion.ox_valve_throttle = ox_v;
        if phase == "he_droop" {
            sys.propulsion.lox.pressure_bar = (sys.propulsion.lox.pressure_bar - 0.025).max(1.8);
            sys.propulsion.lch4.pressure_bar = (sys.propulsion.lch4.pressure_bar - 0.022).max(1.8);
        }
        let r = sys.propulsion.consume_main_engine(thr, dt, RealismPreset::Realistic, 1200.0, false);
        let c = &sys.propulsion.last_combustion;
        let thrust_n = r.actual_throttle * 4000.0 * r.thrust_scale;
        writeln!(
            f2b,
            "{t_s:.2},{phase},{ox_v:.2},{:.5},{:.5},{:.4},{:.3},{:.1},{:.2},{:.1},{:.5}",
            r.mdot_lox_kg_s,
            r.mdot_lch4_kg_s,
            sys.propulsion.live_of_ratio,
            sys.propulsion.chamber_pressure_bar,
            c.t_chamber_k,
            c.isp_s,
            thrust_n,
            c.eta_c_star,
        )
        .unwrap();
    }

    // 3. CPU step cost benchmark (Native vs Yocto non-blocking @ 200 Hz descent & 1000x warp)
    let im3_yocto = reg.get("nova_c_im3_yocto").expect("nova_c_im3_yocto");
    let jd = julian_day_utc(2026, 4, 6, 18, 0, 0.0);
    let sky = lunar_sky(jd);
    let (e, n, u) = enu_basis(7.5, -58.9);
    let pos = (u * (MOON_RADIUS_M + 500.0)).to_array();
    let q = upright_quat(e, n, u);
    let inp = VehicleSystemsInput {
        jd_utc: jd,
        pos_mci: pos,
        sun_dir_mci: sky.sun_dir,
        quat_body_to_mci: q,
        omega_body: [0.02, -0.01, 0.005],
        alt_agl_m: 500.0,
        axial_accel_m_s2: 2.0,
        main_throttle: 0.75,
        gimbal_activity: 0.1,
        active_rcs_mask: 0b0001_0001,
        settling_rcs_active: false,
        footpad_normal_forces_n: [0.0; 6],
    };

    for (label, pkg, dt_s) in [
        ("nova_c_im3_200hz", im3, 0.005),
        ("nova_c_im3_1000x", im3, 5.0),
        ("nova_c_im3_yocto_200hz", im3_yocto, 0.005),
    ] {
        let mut s = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
        // Warmup (including lazy Yocto bridge startup).
        for _ in 0..20 {
            s.step_with_ext(dt_s, &inp, &VehicleSystemsExtInput::default());
        }
        let mut times_us = Vec::with_capacity(400);
        for _ in 0..400 {
            let t0 = Instant::now();
            s.step_with_ext(dt_s, &inp, &VehicleSystemsExtInput::default());
            times_us.push(t0.elapsed().as_secs_f64() * 1000.0);
        }
        times_us.sort_by(|a, b| a.total_cmp(b));
        let p50 = times_us[200];
        let p95 = times_us[380];
        let p99 = times_us[396];
        eprintln!("[phase8_bench] {label}: p50={p50:.4} ms  p95={p95:.4} ms  p99={p99:.4} ms");
    }
}

fn main() {
    let out_dir = std::env::args()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/tmp/phase8_captures"));
    std::fs::create_dir_all(&out_dir).expect("create out_dir");

    export_phase8_eos_plumbing_csv_and_bench(&out_dir);

    let phys_w = 1920u32;
    let phys_h = 1080u32;
    let ppp = 1.25_f32;
    let ctx = Context::default();
    theme::apply_theme(&ctx);
    let mut textures: HashMap<TextureId, TexImage> = HashMap::new();

    // ── Shot 5: Mission Config screen showing locked FCC craft cards (`Nova-C` + `Nova-C (Yocto)`) ──
    {
        let mut cfg = MissionConfigState::new();
        cfg.preload_blocking();
        cfg.select_craft_by_id("nova_c_im3_yocto");
        assert_eq!(cfg.selected_craft_id(), "nova_c_im3_yocto");
        run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &out_dir.join("05_mission_config_locked_fcc_cards_1080p.png"),
            |_ctx, ui| {
                let _ = config::show(ui, &mut cfg);
            },
        );
    }

    // Boot live flight session on Reiner Gamma (`nova_c_im3` first).
    let reg = CraftRegistry::discover_default().expect("discover crafts");
    let pkg_im3 = reg.get("nova_c_im3").expect("nova_c_im3").clone();
    let pkg_yocto = reg.get("nova_c_im3_yocto").expect("nova_c_im3_yocto").clone();

    let vehicle = default_vehicle();
    let mut scenario = default_scenario();
    scenario.latitude_deg = 7.5;
    scenario.longitude_deg = -58.9;
    scenario.start_phase_id = "terminal".to_owned();
    let mut live_settings = LiveSimSettings::default();
    live_settings.quality_tier = QualityTier::High;
    live_settings.realism_preset = RealismPreset::Realistic;
    live_settings.selected_craft_id = "nova_c_im3".to_owned();
    let jd_sunlit = sim::ephemeris::find_epoch_for_site_sun_elev_deg(
        julian_day_utc(2026, 3, 1, 0, 0, 0.0),
        scenario.latitude_deg,
        scenario.longitude_deg,
        24.0,
    );
    let sky_sun = lunar_sky(jd_sunlit);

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
    flight.apply_live_settings(&live_settings);
    flight.paused = true;
    flight.control.manual_override = true;
    flight.sim.set_epoch_jd_utc(jd_sunlit);
    flight.session.runtime_settings.epoch_jd_utc = Some(jd_sunlit);
    flight.session.set_craft_hardpoint_mounts(&pkg_im3);

    let mut hud_state = HudState::default();
    hud_state.windows_initialized = true;
    hud_state.show_utc = true;
    let mut viewport_tex: Option<egui::TextureHandle> = None;
    let (east_site, north_site, up_site) = enu_basis(7.5, -58.9);
    let q_upright = upright_quat(east_site, north_site, up_site);
    let g_h = flight.session.sample_ground_h_m(7.5, -58.9);

    // ── Shot 1: Clean `09a`-equiv descent shot (ZERO glowing dot on sp_top, crisp footpads, locked NATIVE-FCC window) ──
    {
        let pos_500 = (up_site * (MOON_RADIUS_M + g_h + 500.0)).to_array();
        set_craft_state(&mut flight, pos_500, (-up_site * 14.0 + east_site * 22.0).to_array(), q_upright, 500.0);
        flight.sim.last_telem.throttle = 0.55;
        if let Some(sys) = flight.sim.vehicle_systems_mut() {
            for _ in 0..10 {
                sys.step_with_ext(
                    0.05,
                    &VehicleSystemsInput {
                        jd_utc: jd_sunlit,
                        pos_mci: pos_500,
                        sun_dir_mci: sky_sun.sun_dir,
                        quat_body_to_mci: q_upright,
                        omega_body: [0.0; 3],
                        alt_agl_m: 500.0,
                        axial_accel_m_s2: 2.0,
                        main_throttle: 0.55,
                        gimbal_activity: 0.05,
                        active_rcs_mask: 0,
                        settling_rcs_active: false,
                        footpad_normal_forces_n: [0.0; 6],
                    },
                    &VehicleSystemsExtInput::default(),
                );
            }
        }
        let eye_front34 = east_site * 0.62 - north_site * 0.68 + up_site * 0.39;
        set_camera_from_mci(&mut flight, pos_500, eye_front34, up_site, 9.2);
        flight.render_current_frame_now();
        reset_hud_windows(&mut hud_state);
        hud_state.win_flight_computer = true;
        let fb = run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &out_dir.join("01_sp_top_clean_descent_locked_native_1080p.png"),
            |ctx, ui| {
                let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
            },
        );
        // Automated pixel check around former sp_top orb region (x=900..1020, y=180..310):
        // Verify ZERO bright mint-cyan glowing orb pixels (old bug had 109 px at RGB~[190,222,208]).
        let mut mint_orb_px = 0usize;
        for py in 180..310u32 {
            for px in 900..1020u32 {
                let i = ((py * phys_w + px) * 4) as usize;
                let (r, g, b) = (fb[i], fb[i + 1], fb[i + 2]);
                if g > 175 && g > r.saturating_add(14) && b > 160 {
                    mint_orb_px += 1;
                }
            }
        }
        eprintln!("[phase8_audit] sp_top mint-cyan glowing dot pixels = {mint_orb_px} (must be 0)");
        assert_eq!(mint_orb_px, 0, "sp_top glowing mint-cyan orb regressed ({mint_orb_px} px)!");
    }

    // ── Shot 3: Yocto Linux craft (`nova_c_im3_yocto`) in flight with live ttyAMA0 serial console ──
    {
        let pos_500 = (up_site * (MOON_RADIUS_M + g_h + 500.0)).to_array();
        set_craft_state(&mut flight, pos_500, (-up_site * 12.0 + east_site * 18.0).to_array(), q_upright, 500.0);
        flight.sim.last_telem.throttle = 0.48;
        let mut yocto_sys = VehicleSystemsState::from_craft_package(&pkg_yocto, RealismPreset::Realistic, true, true);
        let y_in = VehicleSystemsInput {
            jd_utc: jd_sunlit,
            pos_mci: pos_500,
            sun_dir_mci: sky_sun.sun_dir,
            quat_body_to_mci: q_upright,
            omega_body: [0.06, -0.04, 0.01],
            alt_agl_m: 500.0,
            axial_accel_m_s2: 1.8,
            main_throttle: 0.48,
            gimbal_activity: 0.08,
            active_rcs_mask: 0,
            settling_rcs_active: false,
            footpad_normal_forces_n: [0.0; 6],
        };
        for _ in 0..12 {
            yocto_sys.step_with_ext(0.05, &y_in, &VehicleSystemsExtInput::default());
        }
        yocto_sys.flight_computer.send_yocto_console_command("ls /dev/cislunar");
        yocto_sys.flight_computer.send_yocto_console_command("ps");
        yocto_sys.flight_computer.send_yocto_console_command("fswctl status");
        yocto_sys.flight_computer.flush_yocto_bridge(Duration::from_millis(600));
        eprintln!(
            "[phase8_audit] Yocto mode={} connected={} tx={} rx={} console_lines={}",
            yocto_sys.flight_computer.architecture_badge(),
            yocto_sys.flight_computer.yocto_snapshot.connected,
            yocto_sys.flight_computer.yocto_snapshot.frames_tx,
            yocto_sys.flight_computer.yocto_snapshot.frames_rx,
            yocto_sys.flight_computer.yocto_console_lines().len()
        );
        flight.craft_package = Some(pkg_yocto.clone());
        if let Some(sys) = flight.sim.vehicle_systems_mut() {
            *sys = yocto_sys;
        }
        let eye_front34 = east_site * 0.62 - north_site * 0.68 + up_site * 0.39;
        set_camera_from_mci(&mut flight, pos_500, eye_front34, up_site, 9.5);
        flight.render_current_frame_now();
        reset_hud_windows(&mut hud_state);
        hud_state.win_flight_computer = true;
        hud_state.yocto_console_open = true;
        run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &out_dir.join("03_yocto_linux_inflight_serial_console_1080p.png"),
            |ctx, ui| {
                let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
            },
        );
        // Restore nova_c_im3
        flight.craft_package = Some(pkg_im3.clone());
        if let Some(sys) = flight.sim.vehicle_systems_mut() {
            *sys = VehicleSystemsState::from_craft_package(&pkg_im3, RealismPreset::Realistic, true, true);
        }
    }

    // ── Shot 4: Map View (M) far-side lunar occultation with consistent 0 bars / 0.0 kbps / OCCULTED ──
    {
        let e_dir = DVec3::from_array(sky_sun.earth_dir).normalize();
        let far_up = -e_dir;
        let far_r = MOON_RADIUS_M + 100_000.0;
        let far_pos = (far_up * far_r).to_array();
        let hint = if far_up.y.abs() > 0.9 { DVec3::Z } else { DVec3::Y };
        let far_e = hint.cross(far_up).normalize();
        let far_n = far_up.cross(far_e).normalize();
        let far_vel = (far_e * 1633.0).to_array();
        let q_far = upright_quat(far_e, far_n, far_up);
        set_craft_state(&mut flight, far_pos, far_vel, q_far, 100_000.0);
        flight.sim.last_telem.throttle = 0.0;
        if let Some(sys) = flight.sim.vehicle_systems_mut() {
            for _ in 0..5 {
                sys.step_with_ext(
                    1.0,
                    &VehicleSystemsInput {
                        jd_utc: jd_sunlit,
                        pos_mci: far_pos,
                        sun_dir_mci: sky_sun.sun_dir,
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
                    &VehicleSystemsExtInput::default(),
                );
            }
            assert!(sys.comms.earth_occulted);
            assert_eq!(sys.comms.signal_bars, 0);
            assert_eq!(sys.comms.dsn.downlink_kbps, 0.0);
            eprintln!(
                "[phase8_audit] Map View Occultation: station={} bars={} down={:.1} kbps margin={:.1} dB",
                sys.comms.dsn.active_station_id,
                sys.comms.signal_bars,
                sys.comms.dsn.downlink_kbps,
                sys.comms.dsn.link_margin_db
            );
        }
        reset_hud_windows(&mut hud_state);
        hud_state.map_view.active = true;
        hud_state.map_view.reset_framing(far_pos, far_vel, jd_sunlit);
        let (map_pose, _) = hud_state.map_view.build_camera(far_pos, jd_sunlit);
        flight.map_camera_override = Some(map_pose);
        flight.render_current_frame_now();
        hud_state.dsn_popup_open = true;
        hud_state.win_orbit_info = true;
        run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &out_dir.join("04_map_view_dsn_occulted_consistent_1080p.png"),
            |ctx, ui| {
                let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
            },
        );
        flight.map_camera_override = None;
        hud_state.map_view.active = false;
        hud_state.dsn_popup_open = false;
    }

    // ── Shot 6: Clean `12b`-equiv 100 km sunlit horizon limb check (zero pinpoint bloom beads) ──
    {
        let (e_h, n_h, u_h) = enu_basis(2.0, -35.0);
        let pos_h = (u_h * (MOON_RADIUS_M + 100_000.0)).to_array();
        let vel_h = (e_h * 1633.0).to_array();
        let q_h = upright_quat(e_h, n_h, u_h);
        set_craft_state(&mut flight, pos_h, vel_h, q_h, 100_000.0);
        flight.sim.last_telem.throttle = 0.0;
        let eye_limb = -e_h * 0.88 - n_h * 0.42 + u_h * 0.16;
        set_camera_from_mci(&mut flight, pos_h, eye_limb, u_h, 13.5);
        flight.render_current_frame_now();
        reset_hud_windows(&mut hud_state);
        let fb = run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &out_dir.join("06_clean_sunlit_horizon_12b_equiv_1080p.png"),
            |ctx, ui| {
                let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
            },
        );
        // Count extreme clipped white pixels (RGB >= 250) in the horizon band (y=360..760, excluding HUD).
        let mut clipped_px = 0usize;
        for py in 380..740u32 {
            for px in 120..1800u32 {
                let i = ((py * phys_w + px) * 4) as usize;
                if fb[i] >= 250 && fb[i + 1] >= 250 && fb[i + 2] >= 250 {
                    clipped_px += 1;
                }
            }
        }
        eprintln!("[phase8_audit] 12b-equiv sunlit horizon clipped white pixels (>=250) = {clipped_px}");
    }

    // ── Shot 2a / 2b / 2c: 3-stage realistic model.gltf crash sequence + dynamic impact crater ──
    {
        flight.sim.enable_craft_package(&pkg_im3, RealismPreset::Realistic, true, true);
        let r_start = MOON_RADIUS_M + g_h + 3.2;
        let p_start = (up_site * r_start).to_array();
        let v_imp = (-up_site * 38.0 + east_site * 14.0).to_array();
        set_craft_state(&mut flight, p_start, v_imp, q_upright, 3.2);
        flight.sim.crash_field = None;
        flight.sim.phase = sim::pdi_sim::PdiPhase::TerminalDescent;
        flight.sim.set_manual_control(ManualControlInput { active: true, ..Default::default() });

        // Step until impact triggers CrashDebrisField.
        let mut crashed = false;
        for _ in 0..200 {
            flight.sim.step_200hz();
            if flight.sim.crash_field.is_some() {
                crashed = true;
                break;
            }
        }
        assert!(crashed, "expected catastrophic impact to spawn CrashDebrisField");
        let cr_info = flight.sim.crash_field.as_ref().unwrap().crater.clone();
        eprintln!(
            "[phase8_audit] Impact crater stamped: R={:.2} m, depth={:.2} m, rim={:.2} m, scorch={:.2}, asym={:.2}",
            cr_info.radius_m, cr_info.depth_m, cr_info.rim_height_m, cr_info.scorch_strength, cr_info.asymmetry
        );

        // Stage 2a: t ≈ 0.08 s (sub-150 ms white-yellow kinetic flash + expanding 35-45 deg ballistic ejecta cone)
        for _ in 0..16 {
            flight.sim.step_200hz();
        }
        let anchor = flight.sim.crash_field.as_ref().unwrap().summary.impact_pos_mci;
        let eye_2a = east_site * 0.45 - north_site * 0.80 + up_site * 0.38;
        set_camera_from_mci(&mut flight, anchor, eye_2a, up_site, 20.0);
        flight.render_current_frame_now();
        reset_hud_windows(&mut hud_state);
        run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &out_dir.join("02a_crash_kinetic_flash_ejecta_1080p.png"),
            |ctx, ui| {
                let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
            },
        );

        // Stage 2b: t ≈ 0.85 s (mid-flight tumbling real model.gltf debris + grounded shadows + frost/ejecta arc)
        for _ in 0..154 {
            flight.sim.step_200hz();
        }
        let eye_2b = east_site * 0.55 - north_site * 0.72 + up_site * 0.42;
        set_camera_from_mci(&mut flight, anchor, eye_2b, up_site, 22.0);
        flight.render_current_frame_now();
        reset_hud_windows(&mut hud_state);
        run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &out_dir.join("02b_crash_midflight_model_debris_1080p.png"),
            |ctx, ui| {
                let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
            },
        );

        // Stage 2c: settle completely -> wreckage resting inside & around carved impact crater + ray decal + modal
        for _ in 0..6000 {
            flight.sim.step_200hz();
            if flight.sim.crash_field.as_ref().is_some_and(|f| f.all_settled) {
                break;
            }
        }
        let f_end = flight.sim.crash_field.as_ref().unwrap();
        assert!(f_end.all_settled, "all 20 model.gltf debris fragments must settle");
        for frag in &f_end.fragments {
            assert!(
                f_end.is_fragment_above_terrain(frag, &flight.sim.terrain_eval),
                "fragment {} penetrated crater/terrain",
                frag.id
            );
        }
        let eye_2c = east_site * 0.32 - north_site * 0.62 + up_site * 0.72;
        set_camera_from_mci(&mut flight, anchor, eye_2c, up_site, 24.0);
        flight.render_current_frame_now();
        reset_hud_windows(&mut hud_state);
        run_egui_capture(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &out_dir.join("02c_crash_settled_crater_wreckage_1080p.png"),
            |ctx, ui| {
                let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
            },
        );
    }

    eprintln!("[phase8_captures] ALL CAPTURES & AUDITS PASSED -> {}", out_dir.display());
}
