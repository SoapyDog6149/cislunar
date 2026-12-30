//! Phase 7 Showcase — 15 Expanded 1920x1080 In-Sim Screenshots (zero duplication of `phase7_vulkan_07a1710`).
//! Read-only instrumentation on top of `07a1710`: zero changes to sim, render, or ui library behavior.

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use egui::{ClippedPrimitive, Color32, Context, Pos2, RawInput, Rect, TextureId, Vec2};
use glam::{DMat3, DQuat, DVec3};
use sim::constants::MOON_RADIUS_M;
use sim::craft::CraftRegistry;
use sim::ephemeris::{format_jd_utc, julian_day_utc, lunar_sky};
use sim::systems::{RealismPreset, VehicleSystemsExtInput, VehicleSystemsInput, VehicleSystemsState};
use ui::contracts::{LoaderHandle, QualityTier};
use ui::flight::{LiveFlightSession, RealScenarioLoader};
use ui::live_settings::LiveSimSettings;
use ui::mock::{default_scenario, default_vehicle, VehicleCatalogEntry};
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

fn save_rgba_png(path: &Path, w: u32, h: u32, rgba: &[u8]) {
    let img = image::RgbaImage::from_raw(w, h, rgba.to_vec()).expect("valid rgba");
    img.save(path).expect("save png");
}

fn run_egui_capture<F>(
    ctx: &Context,
    textures: &mut HashMap<TextureId, TexImage>,
    phys_w: u32,
    phys_h: u32,
    ppp: f32,
    out_path: &Path,
    draw_ui: F,
) where
    F: FnMut(&Context, &mut egui::Ui),
{
    run_egui_capture_with_keys(ctx, textures, phys_w, phys_h, ppp, out_path, &[], draw_ui);
}

fn run_egui_capture_with_keys<F>(
    ctx: &Context,
    textures: &mut HashMap<TextureId, TexImage>,
    phys_w: u32,
    phys_h: u32,
    ppp: f32,
    out_path: &Path,
    keys_held: &[egui::Key],
    mut draw_ui: F,
) where
    F: FnMut(&Context, &mut egui::Ui),
{
    let logical_w = phys_w as f32 / ppp;
    let logical_h = phys_h as f32 / ppp;
    let mut last_prims = Vec::new();
    for pass in 0..4 {
        let mut events = Vec::new();
        if pass == 0 {
            for &k in keys_held {
                events.push(egui::Event::Key {
                    key: k,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: egui::Modifiers::NONE,
                });
            }
        }
        let mut raw = RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(logical_w, logical_h))),
            time: Some(pass as f64 * 0.05),
            events,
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
    // Release any held keys cleanly on a final empty input pass
    if !keys_held.is_empty() {
        let events: Vec<egui::Event> = keys_held
            .iter()
            .map(|&k| egui::Event::Key {
                key: k,
                physical_key: None,
                pressed: false,
                repeat: false,
                modifiers: egui::Modifiers::NONE,
            })
            .collect();
        let raw = RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(logical_w, logical_h))),
            time: Some(0.25),
            events,
            ..Default::default()
        };
        let _ = ctx.run(raw, |_| {});
    }
    let fb = rasterize_egui(&last_prims, textures, phys_w, phys_h, ppp);
    save_rgba_png(out_path, phys_w, phys_h, &fb);
    println!("CAPTURED: {} ({}x{})", out_path.display(), phys_w, phys_h);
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
        quat_wxyz[0], quat_wxyz[1], quat_wxyz[2], quat_wxyz[3],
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
    let up = DVec3::from_array(craft_pos_mci).normalize();
    let east_raw = DVec3::new(-up.z, 0.0, up.x);
    let east = if east_raw.length_squared() > 1e-10 { east_raw.normalize() } else { DVec3::X };
    let north = up.cross(east).normalize();
    let off = eye_dir_mci.normalize();
    let off_enu = DVec3::new(off.dot(east), off.dot(north), off.dot(up)).normalize();
    let up_ref_enu = DVec3::new(up_hint_mci.dot(east), up_hint_mci.dot(north), up_hint_mci.dot(up)).normalize();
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
    h.show_hardpoint_gizmos = false;
    h.show_force_torque_vectors = false;
    h.show_thermal_overlay = false;
    h.selected_component_id = None;
    h.map_view.active = false;
}

fn main() {
    let mut out_dir = PathBuf::from("phase7_showcase_shots");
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
    std::fs::create_dir_all(&out_dir).expect("create out dir");

    let phys_w = 1920u32;
    let phys_h = 1080u32;
    let ppp = 1.25_f32;
    let ctx = Context::default();
    theme::apply_theme(&ctx);
    let mut textures: HashMap<TextureId, TexImage> = HashMap::new();

    let vehicle = default_vehicle();
    let mut scenario = default_scenario();
    scenario.start_phase_id = "terminal".to_owned();
    let mut live_settings = LiveSimSettings::default();
    live_settings.quality_tier = QualityTier::High;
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
        std::thread::sleep(std::time::Duration::from_millis(25));
    }
    let mut flight = *loader.take_ready_flight().expect("live flight session");
    flight.apply_live_settings(&live_settings);
    flight.paused = true;
    flight.control.manual_override = true;
    flight.sim.set_manual_control(sim::pdi_sim::ManualControlInput {
        active: true,
        rcah_enabled: true,
        rcs_enabled: true,
        ..Default::default()
    });
    let mut viewport_tex: Option<egui::TextureHandle> = None;
    let mut hud_state = HudState::default();
    hud_state.windows_initialized = true;
    hud_state.show_utc = true;

    let jd_sunlit = sim::ephemeris::find_epoch_for_site_sun_elev_deg(
        julian_day_utc(2026, 3, 1, 0, 0, 0.0),
        scenario.latitude_deg,
        scenario.longitude_deg,
        24.0,
    );
    flight.sim.set_epoch_jd_utc(jd_sunlit);
    flight.session.runtime_settings.epoch_jd_utc = Some(jd_sunlit);
    let sky_sun = lunar_sky(jd_sunlit);

    let lat = scenario.latitude_deg.to_radians();
    let lon = scenario.longitude_deg.to_radians();
    let up_site = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()).normalize();
    let east_site = DVec3::new(-up_site.z, 0.0, up_site.x).normalize();
    let north_site = up_site.cross(east_site).normalize();
    let ground_h = flight.session.sample_ground_h_m(scenario.latitude_deg, scenario.longitude_deg);
    let pos_500 = (up_site * (MOON_RADIUS_M + ground_h + 500.0)).to_array();
    let q_up = DQuat::from_rotation_arc(DVec3::Z, up_site);
    let q_upright = [q_up.w, q_up.x, q_up.y, q_up.z];
    let eye_front34 = (east_site * 0.62 + north_site * 0.56 + up_site * 0.40).normalize();

    let reg = CraftRegistry::discover_default().expect("discover crafts");
    let pkg_probe = reg.get("_test_probe").expect("_test_probe");

    let only_fixes = std::env::args().any(|a| a == "--only-fixes");
    let only_11b_13 = std::env::args().any(|a| a == "--only-11b-13");

    // ── Shot 06: Propellant & Cryo + Craft Info + RCS Info + VR900 Component Inspector (off-nominal O/F + GHe) ──
    if !only_11b_13 {
    set_craft_state(&mut flight, pos_500, (-up_site * 12.0 + east_site * 18.0).to_array(), q_upright, 500.0);
    flight.sim.last_telem.throttle = 0.82;
    if let Some(sys) = flight.sim.vehicle_systems_mut() {
        sys.propulsion.ullage_settled = 1.0;
        sys.propulsion.feedline_temp_k = 104.0;
        sys.propulsion.ox_valve_throttle = 0.68; // induce live off-nominal O/F shift
        sys.propulsion.fuel_valve_throttle = 1.0;
        for _ in 0..40 {
            let res = sys.propulsion.consume_main_engine(0.82, 0.05, RealismPreset::Realistic, 1450.0, false);
            sys.step_with_ext(
                0.05,
                &VehicleSystemsInput {
                    jd_utc: jd_sunlit,
                    pos_mci: pos_500,
                    sun_dir_mci: sky_sun.sun_dir,
                    quat_body_to_mci: q_upright,
                    omega_body: [0.02, -0.01, 0.01],
                    alt_agl_m: 500.0,
                    axial_accel_m_s2: 2.3,
                    main_throttle: res.actual_throttle,
                    gimbal_activity: 0.2,
                    active_rcs_mask: 0x0005,
                    settling_rcs_active: false,
                    footpad_normal_forces_n: [0.0; 6],
                },
                &VehicleSystemsExtInput::default(),
            );
        }
    }
    set_camera_from_mci(&mut flight, pos_500, eye_front34, up_site, 9.6);
    flight.render_current_frame_now();
    reset_hud_windows(&mut hud_state);
    hud_state.win_prop_cryo = true;
    hud_state.win_craft_info = true;
    hud_state.win_rcs = true;
    hud_state.selected_component_id = Some("vr900_engine".to_owned());
    hud_state.inspector_pos = Some(Pos2::new(1010.0, 128.0));
    run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("06_prop_cryo_inspector_cea_ghe_1080p.png"), |ctx, ui| {
        let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
    });
    if let Some(sys) = flight.sim.vehicle_systems_mut() {
        sys.propulsion.ox_valve_throttle = 1.0;
    }
    }

    // ── Shot 07: 6-Epoch Earth Disc Tiles (for 2x3 contact sheet compositing) ──
    if !only_fixes && !only_11b_13 {
        let tiles_dir = out_dir.join("_earth_tiles");
        std::fs::create_dir_all(&tiles_dir).expect("create tiles dir");
        let epochs = [
            ("01_new_moon", "New Moon", julian_day_utc(2026, 3, 19, 1, 23, 0.0)),
            ("02_first_qtr", "First Quarter", julian_day_utc(2026, 3, 25, 19, 18, 0.0)),
            ("03_full_moon", "Full Moon", julian_day_utc(2026, 4, 2, 2, 12, 0.0)),
            ("04_last_qtr", "Last Quarter", julian_day_utc(2026, 4, 10, 4, 52, 0.0)),
            ("05_jan_2026", "Jan 2026 Ref", julian_day_utc(2026, 1, 10, 12, 0, 0.0)),
            ("06_artemis2", "Artemis II", julian_day_utc(2026, 4, 6, 18, 0, 0.0)),
        ];
        let mut meta = String::from("key,label,utc,moon_pct,earth_pct,rendered_pct,lit_px,disc_px\n");
        for (key, lbl, jd) in epochs {
            flight.sim.set_epoch_jd_utc(jd);
            flight.session.runtime_settings.epoch_jd_utc = Some(jd);
            let sk = lunar_sky(jd);
            let edir = DVec3::from_array(sk.earth_dir).normalize();
            let sdir = DVec3::from_array(sk.sun_dir).normalize();
            let eye_e = edir * (MOON_RADIUS_M + 100_000.0);
            let cam_earth = render::LookdevCameraPose {
                eye: eye_e,
                target: eye_e + edir * 1000.0,
                up: Some(DVec3::Y),
                z_near: 1.0,
                fovy_deg: 3.6,
                sun_dir: Some(glam::Vec3::new(sdir.x as f32, sdir.y as f32, sdir.z as f32)),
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
                let r_est = (sk.earth_angular_diameter_rad.to_degrees() * 0.5 / 1.8) * 256.0;
                for py in 0..512 {
                    for px in 0..512 {
                        let dx = px as f64 - 256.0;
                        let dy = py as f64 - 256.0;
                        if dx * dx + dy * dy <= (r_est * 0.96).powi(2) {
                            disc_px += 1;
                            let idx = (py * 512 + px) * 4;
                            let lum = 0.2126 * eframe.rgba[idx] as f64
                                + 0.7152 * eframe.rgba[idx + 1] as f64
                                + 0.0722 * eframe.rgba[idx + 2] as f64;
                            if lum > 12.0 { lit_px += 1; }
                        }
                    }
                }
                let r_pct = if disc_px > 0 { lit_px as f64 / disc_px as f64 * 100.0 } else { 0.0 };
                save_rgba_png(&tiles_dir.join(format!("{key}.png")), 512, 512, &eframe.rgba);
                meta.push_str(&format!(
                    "{key},{lbl},{},{:.1},{:.1},{:.1},{lit_px},{disc_px}\n",
                    format_jd_utc(jd),
                    sk.moon_illuminated_fraction * 100.0,
                    sk.earth_illuminated_fraction * 100.0,
                    r_pct
                ));
                println!("EARTH_TILE: {key} moon={:.1}% earth={:.1}% rendered={:.1}%", sk.moon_illuminated_fraction * 100.0, sk.earth_illuminated_fraction * 100.0, r_pct);
            }
        }
        std::fs::write(tiles_dir.join("meta.csv"), meta).expect("write earth meta");
        flight.sim.set_epoch_jd_utc(jd_sunlit);
        flight.session.runtime_settings.epoch_jd_utc = Some(jd_sunlit);
    }

    // ── Shot 08a: Sensor / Camera Feed switched to SCALPSS (RGB) ──
    if !only_fixes && !only_11b_13 {
        set_craft_state(&mut flight, pos_500, (-up_site * 8.0 + east_site * 12.0).to_array(), q_upright, 500.0);
        flight.sim.last_telem.throttle = 0.45;
        set_camera_from_mci(&mut flight, pos_500, eye_front34, up_site, 9.2);
        flight.render_current_frame_now();
        reset_hud_windows(&mut hud_state);
        hud_state.win_sensor_feed = true;
        hud_state.sensor_feed.selected_camera_idx = 1; // cam_scalpss (RGB)
        hud_state.sensor_feed.last_render_frame = u64::MAX;
        run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("08a_sensor_feed_scalpss_1080p.png"), |ctx, ui| {
            let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
        });

        // ── Shot 08b: Sensor / Camera Feed switched to LWIR at < 20 m HAT (plume dust LiDAR dropout + hot bell) ──
        let pos_12m = (up_site * (MOON_RADIUS_M + ground_h + 12.0)).to_array();
        set_craft_state(&mut flight, pos_12m, (-up_site * 2.2 + east_site * 1.0).to_array(), q_upright, 12.0);
        flight.sim.last_telem.throttle = 0.62;
        if let Some(sys) = flight.sim.vehicle_systems_mut() {
            sys.step_with_ext(
                0.05,
                &VehicleSystemsInput {
                    jd_utc: jd_sunlit,
                    pos_mci: pos_12m,
                    sun_dir_mci: sky_sun.sun_dir,
                    quat_body_to_mci: q_upright,
                    omega_body: [0.01, -0.01, 0.005],
                    alt_agl_m: 12.0,
                    axial_accel_m_s2: 2.0,
                    main_throttle: 0.62,
                    gimbal_activity: 0.1,
                    active_rcs_mask: 0,
                    settling_rcs_active: false,
                    footpad_normal_forces_n: [0.0; 6],
                },
                &VehicleSystemsExtInput::default(),
            );
        }
        set_camera_from_mci(&mut flight, pos_12m, eye_front34, up_site, 9.8);
        flight.render_current_frame_now();
        reset_hud_windows(&mut hud_state);
        hud_state.win_sensor_feed = true;
        hud_state.sensor_feed.selected_camera_idx = 2; // cam_lwir_nav
        hud_state.sensor_feed.last_render_frame = u64::MAX;
        run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("08b_sensor_feed_lwir_dust_1080p.png"), |ctx, ui| {
            let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
        });

        // ── Shot 09a: Flight Computer Native mode + craft-configured Situation state machine ──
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
        set_camera_from_mci(&mut flight, pos_500, eye_front34, up_site, 9.2);
        flight.render_current_frame_now();
        reset_hud_windows(&mut hud_state);
        hud_state.win_flight_computer = true;
        run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("09a_fc_native_and_situation_1080p.png"), |ctx, ui| {
            let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
        });
    }

    // ── Shot 09b & Shot 13: _test_probe (N2H4 + 3 RW + AGC-VM + non-overlapping Craft Info & Prop/Cryo) ──
    let saved_sys = flight.sim.vehicle_systems().cloned();
    let saved_pkg = flight.craft_package.clone();
    {
        set_craft_state(&mut flight, pos_500, (-up_site * 14.0 + east_site * 22.0).to_array(), q_upright, 500.0);
        let mut tp_sys = VehicleSystemsState::from_craft_package(pkg_probe, RealismPreset::Realistic, true, true);
        tp_sys.flight_computer.bus.inject_seu();
        for _ in 0..25 {
            tp_sys.step_with_ext(
                0.05,
                &VehicleSystemsInput {
                    jd_utc: jd_sunlit,
                    pos_mci: pos_500,
                    sun_dir_mci: sky_sun.sun_dir,
                    quat_body_to_mci: q_upright,
                    omega_body: [0.03, -0.02, 0.01],
                    alt_agl_m: 500.0,
                    axial_accel_m_s2: 1.2,
                    main_throttle: 0.4,
                    gimbal_activity: 0.1,
                    active_rcs_mask: 0x0003,
                    settling_rcs_active: false,
                    footpad_normal_forces_n: [0.0; 6],
                },
                &VehicleSystemsExtInput::default(),
            );
        }
        if let Some(s) = flight.sim.vehicle_systems_mut() {
            *s = tp_sys;
        }
        flight.craft_package = Some(pkg_probe.clone());
    }
    let tp_veh = VehicleCatalogEntry::from_craft_package(pkg_probe).manifest;
    if !only_fixes && !only_11b_13 {
        reset_hud_windows(&mut hud_state);
        hud_state.win_flight_computer = true;
        run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("09b_fc_agc_vm_and_seu_1080p.png"), |ctx, ui| {
            let _ = hud::show(ctx, ui, &tp_veh, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
        });
    }

    // Shot 13: Fresh HudState + Context so NavBall texture uploads cleanly AND Craft Info sits below Flight Computer!
    set_camera_from_mci(&mut flight, pos_500, eye_front34, up_site, 9.2);
    flight.render_current_frame_now();
    live_settings.windows.insert(
        "craft_info".to_owned(),
        ui::live_settings::FloatingWindowState {
            open: true,
            collapsed: false,
            pos: Some([1280.0, 355.0]),
        },
    );
    live_settings.windows.insert(
        "flight_computer".to_owned(),
        ui::live_settings::FloatingWindowState {
            open: true,
            collapsed: false,
            pos: Some([1280.0, 46.0]),
        },
    );
    let mut hud_13 = HudState::default();
    hud_13.windows_initialized = true;
    hud_13.show_utc = true;
    hud_13.win_craft_info = true;
    hud_13.win_prop_cryo = true;
    hud_13.win_flight_computer = true;
    let ctx_13 = Context::default();
    theme::apply_theme(&ctx_13);
    let mut tex_13: HashMap<TextureId, TexImage> = HashMap::new();
    let mut vtex_13: Option<egui::TextureHandle> = None;
    run_egui_capture(&ctx_13, &mut tex_13, phys_w, phys_h, ppp, &out_dir.join("13_test_probe_flight_1080p.png"), |ctx, ui| {
        let _ = hud::show(ctx, ui, &tp_veh, &scenario, &mut flight, &mut hud_13, &mut live_settings, &mut vtex_13);
    });
    live_settings.windows.remove("craft_info");
    live_settings.windows.remove("flight_computer");

    // Restore nova_c_im3
    if let (Some(dst), Some(src)) = (flight.sim.vehicle_systems_mut(), saved_sys) {
        *dst = src;
    }
    flight.craft_package = saved_pkg;

    // ── Shot 10a / 10b / 10c / 11a ──
    let pos_land = (up_site * (MOON_RADIUS_M + ground_h + 1.88)).to_array();
    if !only_11b_13 {
        set_craft_state(&mut flight, pos_500, (-up_site * 16.0 + east_site * 24.0).to_array(), q_upright, 500.0);
        flight.control.manual_override = true;
        flight.control.manual_throttle = 0.85;
        flight.control.attitude_cmd = [0.65, -0.45, 0.35];
        flight.sim.set_manual_control(sim::pdi_sim::ManualControlInput {
            active: true,
            throttle: 0.85,
            pitch_cmd: 0.65,
            yaw_cmd: -0.45,
            roll_cmd: 0.35,
            rcah_enabled: false,
            rcs_enabled: true,
            ..Default::default()
        });
        flight.sim.advance_sim_s(0.06);
        let pos_after_step = flight.sim.last_telem.pos_mci;
        set_camera_from_mci(&mut flight, pos_after_step, eye_front34, up_site, 8.8);
        flight.render_current_frame_now();
        if !only_fixes {
            reset_hud_windows(&mut hud_state);
            hud_state.show_force_torque_vectors = true;
            run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("10a_f6_force_torque_vectors_1080p.png"), |ctx, ui| {
                let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
            });

            reset_hud_windows(&mut hud_state);
            hud_state.show_thermal_overlay = true;
            hud_state.win_thermal_tcs = true;
            run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("10b_f7_thermal_heatmap_1080p.png"), |ctx, ui| {
                let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
            });
        }

        // Shot 10c: Active PHYS 4x Physics Warp Badge + LIVE held W/D/E manual deflection bars!
        flight.paused = false;
        flight.physics_warp = 4;
        flight.render_current_frame_now();
        reset_hud_windows(&mut hud_state);
        run_egui_capture_with_keys(
            &ctx,
            &mut textures,
            phys_w,
            phys_h,
            ppp,
            &out_dir.join("10c_phys_warp_4x_badge_1080p.png"),
            &[egui::Key::W, egui::Key::D, egui::Key::E],
            |ctx, ui| {
                let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
            },
        );
        flight.physics_warp = 1;
        flight.paused = true;
        flight.control.attitude_cmd = [0.0; 3];
        flight.sim.set_manual_control(sim::pdi_sim::ManualControlInput::default());

        // ── Shot 11a: Recoverable Hard Landing (tilted craft ON surface + crush-core stroke + leak in Component Inspector) ──
        let q_tilt = q_up * DQuat::from_rotation_x(0.15) * DQuat::from_rotation_y(-0.10);
        set_craft_state(&mut flight, pos_land, [0.0; 3], [q_tilt.w, q_tilt.x, q_tilt.y, q_tilt.z], 0.0);
        flight.sim.last_telem.throttle = 0.0;
        flight.sim.phase = sim::pdi_sim::PdiPhase::LandedRest;
        if let Some(sys) = flight.sim.vehicle_systems_mut() {
            sys.health.crush_core.record_contact([36_000.0, 31_000.0, 29_000.0, 18_000.0, 12_000.0, 8_000.0], 0.12);
            sys.health.wear.hard_landings += 1;
            sys.propulsion.rcs_quad_valves[0].state = sim::systems::propulsion_sys::ValveState::Leaking;
            sys.step_with_ext(
                0.05,
                &VehicleSystemsInput {
                    jd_utc: jd_sunlit,
                    pos_mci: pos_land,
                    sun_dir_mci: sky_sun.sun_dir,
                    quat_body_to_mci: [q_tilt.w, q_tilt.x, q_tilt.y, q_tilt.z],
                    omega_body: [0.0; 3],
                    alt_agl_m: 0.0,
                    axial_accel_m_s2: 1.62,
                    main_throttle: 0.0,
                    gimbal_activity: 0.0,
                    active_rcs_mask: 0,
                    settling_rcs_active: false,
                    footpad_normal_forces_n: [920.0, 780.0, 640.0, 260.0, 140.0, 80.0],
                },
                &VehicleSystemsExtInput::default(),
            );
        }
        set_camera_from_mci(&mut flight, pos_land, (east_site * 0.72 + north_site * 0.45 + up_site * 0.28).normalize(), up_site, 9.2);
        flight.render_current_frame_now();
        reset_hud_windows(&mut hud_state);
        hud_state.selected_component_id = Some("leg_0".to_owned());
        hud_state.inspector_pos = Some(Pos2::new(1010.0, 128.0));
        run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("11a_hard_landing_crush_core_1080p.png"), |ctx, ui| {
            let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
        });
    }

    // ── Shot 11b: Wide Elevated Shot over 20 Settled Debris Fragments (tight scatter so fragments are clearly visible!) ──
    {
        flight.sim.set_epoch_jd_utc(jd_sunlit);
        flight.session.runtime_settings.epoch_jd_utc = Some(jd_sunlit);
        // 14.5 m/s vertical + 4.5 m/s horizontal triggers full 20-fragment catastrophic breakup within a compact ~15-35 m debris field!
        let pos_imp = (up_site * (MOON_RADIUS_M + ground_h + 6.0)).to_array();
        let vel_imp = (-up_site * 14.5 + east_site * 4.5).to_array();
        set_craft_state(&mut flight, pos_imp, vel_imp, q_upright, 6.0);
        flight.sim.phase = sim::pdi_sim::PdiPhase::TerminalDescent;
        flight.sim.crash_field = None;
        flight.control.manual_override = true;
        flight.control.manual_throttle = 0.0;
        flight.paused = false;
        for _ in 0..80 {
            flight.sim.advance_sim_s(0.5);
            if flight.sim.crash_field.as_ref().is_some_and(|f| f.all_settled) {
                break;
            }
        }
        flight.paused = true;
        let (anchor, look_dir, dist) = if let Some(ref f) = flight.sim.crash_field {
            let settled = f.fragments.iter().filter(|fr| fr.settled).count();
            // Pick bus_core (heaviest chunk) and orient camera from behind it toward its nearest neighbors
            let core = f.fragments.iter().find(|fr| fr.id == "bus_core").or_else(|| f.fragments.first());
            let c = core.map(|fr| DVec3::from_array(fr.pos_mci)).unwrap_or(DVec3::from_array(pos_land));
            let mut nearest_dir = east_site;
            let mut best_d = f64::MAX;
            for fr in &f.fragments {
                if fr.id == "bus_core" { continue; }
                let d = DVec3::from_array(fr.pos_mci) - c;
                let len = d.length();
                if len > 1.0 && len < best_d {
                    best_d = len;
                    nearest_dir = d.normalize();
                }
            }
            println!("SHOWCASE_11B_DEBRIS: frags={} settled={} all_settled={} nearest_neighbor_m={:.1}", f.fragments.len(), settled, f.all_settled, best_d);
            // Place camera slightly behind bus_core looking toward the nearest neighbor debris across the terrain!
            let back = (-nearest_dir * 0.78 + up_site * 0.56 + north_site * 0.25).normalize();
            let target_pt = c + nearest_dir * (best_d.min(18.0) * 0.35);
            (target_pt.to_array(), back, 14.5_f64)
        } else {
            (pos_land, (east_site * 0.45 - north_site * 0.58 + up_site * 0.68).normalize(), 16.0_f64)
        };
        flight.sim.last_telem.pos_mci = anchor;
        set_camera_from_mci(&mut flight, anchor, look_dir, up_site, dist);
        flight.render_current_frame_now();
        save_rgba_png(
            &out_dir.join("11b_crash_debris_field_wide_1080p.png"),
            flight.latest_frame.width,
            flight.latest_frame.height,
            &flight.latest_frame.rgba,
        );
        println!("CAPTURED: {} (wide debris field dist={:.1}m)", out_dir.join("11b_crash_debris_field_wide_1080p.png").display(), dist);
        flight.sim.crash_field = None;
    }

    // ── Shot 12a & 12b + Shot 14 (skip when --only-fixes or --only-11b-13) ──
    if !only_fixes && !only_11b_13 {
        flight.sim.phase = sim::pdi_sim::PdiPhase::Orbit;
        let r_llo = MOON_RADIUS_M + 100_000.0;
        let v_orb = (sim::constants::MOON_MU_M3_S2 / r_llo).sqrt();
        for (fname, lat_d, lon_d) in [
            ("12a_region_overflight_a_1080p.png", 9.6_f64, -20.1_f64),
            ("12b_region_overflight_b_1080p.png", 8.5_f64, 28.0_f64),
        ] {
            let la = lat_d.to_radians();
            let lo = lon_d.to_radians();
            let up_o = DVec3::new(la.cos() * lo.cos(), la.sin(), la.cos() * lo.sin()).normalize();
            let ea_o = DVec3::new(-up_o.z, 0.0, up_o.x).normalize();
            let no_o = up_o.cross(ea_o).normalize();
            let pos_o = (up_o * r_llo).to_array();
            let vel_o = (ea_o * v_orb).to_array();
            let qo = DQuat::from_rotation_arc(DVec3::Z, ea_o);
            set_craft_state(&mut flight, pos_o, vel_o, [qo.w, qo.x, qo.y, qo.z], 100_000.0);
            set_camera_from_mci(&mut flight, pos_o, (no_o * 0.72 + up_o * 0.45 - ea_o * 0.35).normalize(), up_o, 11.5);
            flight.render_current_frame_now();
            reset_hud_windows(&mut hud_state);
            hud_state.win_gnc = true;
            run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join(fname), |ctx, ui| {
                let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
            });
        }

        let jd_a2 = julian_day_utc(2026, 4, 6, 18, 0, 0.0);
        flight.sim.set_epoch_jd_utc(jd_a2);
        flight.session.runtime_settings.epoch_jd_utc = Some(jd_a2);
        let sk = lunar_sky(jd_a2);
        let edir = DVec3::from_array(sk.earth_dir).normalize();
        let up_far = (-edir * 0.96 + DVec3::Y * 0.28).normalize();
        let ea_far = DVec3::new(-up_far.z, 0.0, up_far.x).normalize();
        let pos_far = (up_far * r_llo).to_array();
        let vel_far = (ea_far * v_orb).to_array();
        let qf = DQuat::from_rotation_arc(DVec3::Z, ea_far);
        set_craft_state(&mut flight, pos_far, vel_far, [qf.w, qf.x, qf.y, qf.z], 100_000.0);
        if let Some(sys) = flight.sim.vehicle_systems_mut() {
            sys.step_with_ext(
                0.5,
                &VehicleSystemsInput {
                    jd_utc: jd_a2,
                    pos_mci: pos_far,
                    sun_dir_mci: sk.sun_dir,
                    quat_body_to_mci: [qf.w, qf.x, qf.y, qf.z],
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
        flight.render_current_frame_now();
        reset_hud_windows(&mut hud_state);
        hud_state.map_view.active = true;
        hud_state.win_orbit_info = true;
        hud_state.dsn_popup_open = true;
        run_egui_capture(&ctx, &mut textures, phys_w, phys_h, ppp, &out_dir.join("14_map_view_dsn_occultation_1080p.png"), |ctx, ui| {
            let _ = hud::show(ctx, ui, &vehicle, &scenario, &mut flight, &mut hud_state, &mut live_settings, &mut viewport_tex);
        });
        hud_state.map_view.active = false;
    }

    println!("ALL_SHOWCASE_CAPTURES_COMPLETE");
}
