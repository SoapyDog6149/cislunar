//! Dedicated Phase 4A box Vulkan verification captures:
//! 1. Bell exit seam close-up at 100% and 40% thrust
//! 2. Max-deflection TVC gimbal frame (5.5 deg + coaxial plume + actuator struts)
//! 3. RCS pitch/roll pulse firing against black sky
//! 4. PSI dust sheet + scour ring at HAT = 20 m, 5 m, 1 m, and SETTLED (persistent scour + cooling glow)
//! 5. 12-frame low-altitude slow-mo burst (for ffmpeg MP4) + box timing delta.

use std::path::PathBuf;
use std::time::Instant;

use glam::DVec3;
use render::{
    GraphicsBackend, LiveSimLanderPose, LookdevCameraPose, LookdevRequest, LookdevSession,
    LookdevView, QualityTier, TierSelection, TVC_MAX_DEFLECTION_RAD,
};

fn save_png(path: &std::path::Path, w: u32, h: u32, rgba: &[u8]) {
    let img = image::RgbaImage::from_raw(w, h, rgba.to_vec()).expect("rgba size");
    img.save(path).expect("save png");
}

fn main() {
    let out_dir = PathBuf::from(
        std::env::args()
            .nth(1)
            .unwrap_or_else(|| "/workspace/step10-review/phase4a_captures".into()),
    );
    std::fs::create_dir_all(&out_dir).expect("mkdir out_dir");
    let assets_root = PathBuf::from("assets");

    let w = 1280u32;
    let h = 720u32;
    let mut sess = LookdevSession::new(
        &assets_root,
        GraphicsBackend::default(),
        TierSelection::Auto,
        QualityTier::Medium,
    )
    .expect("LookdevSession::new");

    // Nominal site (7.5 N, -58.9 E)
    let lat = 7.5_f64.to_radians();
    let lon = (-58.9_f64).to_radians();
    let up = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()).normalize();
    let east = DVec3::new(-up.z, 0.0, up.x).normalize();
    let north = up.cross(east).normalize();
    let ground_h = sess.sample_ground_h_m(7.5, -58.9);
    let ground_r = 1_737_400.0_f64 + ground_h;

    let elev = 15.0_f64.to_radians();
    let sun_side = (-east * 0.4472 + north * 0.8944).normalize();
    let sun_dir = (up * elev.sin() + sun_side * elev.cos()).as_vec3();
    let exposure = render::vfx::unified_surface_exposure(elev as f32);

    let make_pose = |hat_m: f64,
                     throttle: f32,
                     tvc_p: f32,
                     tvc_y: f32,
                     bell_heat: f32,
                     rcs_mask: u16,
                     scour: f32,
                     foot: f32,
                     cutoff_s: f32,
                     t_s: f32|
     -> LiveSimLanderPose {
        let lo = up * (ground_r + hat_m);
        LiveSimLanderPose {
            lander_origin_mci: lo.to_array(),
            body_east_mci: east.to_array(),
            body_north_mci: north.to_array(),
            body_up_mci: up.to_array(),
            hat_m,
            throttle,
            scour_accum: scour,
            footpad_imprint: foot,
            ground_r_m: ground_r,
            time_since_cutoff_s: cutoff_s,
            pad_contact_load_n: if hat_m <= 0.05 { 1800.0 } else { 0.0 },
            tvc_pitch_rad: tvc_p,
            tvc_yaw_rad: tvc_y,
            bell_heat,
            rcs_mask,
            sim_time_s: t_s,
            prv_vent_intensity: 0.0,
            bus_power_level: 1.0,
            beacon_enabled: false,
            rolses_enabled: false,
            rolses_deploy_frac: 0.0,
        }
    };

    let render_shot = |sess: &mut LookdevSession,
                       name: &str,
                       view: LookdevView,
                       pose: LiveSimLanderPose,
                       eye_off: (f64, f64, f64),
                       tgt_off: (f64, f64, f64),
                       fovy_deg: f32|
     -> f64 {
        let lo = DVec3::from_array(pose.lander_origin_mci);
        let eye = lo + east * eye_off.0 + north * eye_off.1 + up * eye_off.2;
        let target = lo + east * tgt_off.0 + north * tgt_off.1 + up * tgt_off.2;
        let cam = LookdevCameraPose {
            eye,
            target,
            up: Some(up),
            z_near: 0.12,
            fovy_deg,
            sun_dir: Some(sun_dir),
            ambient: Some(0.0083),
            exposure: Some(exposure),
        };
        let t0 = Instant::now();
        let frame = sess
            .render_frame(LookdevRequest {
                assets_root: &assets_root,
                out_png: None,
                width: w,
                height: h,
                backend: GraphicsBackend::default(),
                tier_selection: TierSelection::Auto,
                manual_tier: QualityTier::Medium,
                terrain_stride: 1,
                view,
                camera_override: Some(cam),
                live_sim_pose: Some(pose),
            })
            .expect("render_frame");
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        let p = out_dir.join(name);
        save_png(&p, frame.width, frame.height, &frame.rgba);
        println!("CAPTURED {name} ({ms:.1} ms)");
        ms
    };

    // 1. Bell exit seam close-ups at 100% and 40% thrust (tight side-low framing)
    let _ = render_shot(
        &mut sess,
        "01_bell_seam_100pct.png",
        LookdevView::DescentPri10m,
        make_pose(12.0, 1.0, 0.0, 0.0, 0.95, 0, 0.2, 0.0, 0.0, 1.0),
        (2.4, -1.6, 0.10),
        (0.0, 0.0, 0.35),
        32.0,
    );
    let _ = render_shot(
        &mut sess,
        "02_bell_seam_40pct.png",
        LookdevView::DescentPri10m,
        make_pose(12.0, 0.40, 0.0, 0.0, 0.62, 0, 0.2, 0.0, 0.0, 1.5),
        (2.4, -1.6, 0.10),
        (0.0, 0.0, 0.35),
        32.0,
    );

    // 2. Max-deflection TVC gimbal frame (5.5 deg pitch+yaw cone boundary)
    let max_a = TVC_MAX_DEFLECTION_RAD * std::f32::consts::FRAC_1_SQRT_2;
    let _ = render_shot(
        &mut sess,
        "03_tvc_max_deflection.png",
        LookdevView::DescentPri10m,
        make_pose(12.0, 0.90, max_a, max_a, 0.90, 0, 0.2, 0.0, 0.0, 2.0),
        (2.6, -1.4, 0.35),
        (0.0, 0.0, 0.45),
        32.0,
    );

    // 3. RCS pitch/roll pulse firing clearly visible against black sky (camera slightly below bus looking up)
    // Roll couple Q0_MY + Q1_PX + Q2_MX + Q3_PY -> bits 3, 4, 9, 14
    let rcs_roll_mask: u16 = (1 << 3) | (1 << 4) | (1 << 9) | (1 << 14);
    let _ = render_shot(
        &mut sess,
        "04_rcs_pulse_black_sky.png",
        LookdevView::CloseField,
        make_pose(80.0, 0.0, 0.0, 0.0, 0.18, rcs_roll_mask, 0.0, 0.0, 1.5, 3.0),
        (6.8, -5.0, 1.2),
        (0.0, 0.0, 3.3),
        38.0,
    );

    // 4. PSI dust sheet + scour ring at HAT = 20 m, 5 m, 1 m, and SETTLED (persistent scour + cooling glow)
    let _ = render_shot(
        &mut sess,
        "05_psi_hat_20m.png",
        LookdevView::DescentPri10m,
        make_pose(20.0, 0.72, 0.03, -0.02, 0.85, 0, 0.25, 0.0, 0.0, 4.0),
        (14.0, -18.0, -4.0),
        (0.0, 0.0, -8.0),
        46.0,
    );
    let ms_psi = render_shot(
        &mut sess,
        "06_psi_hat_5m.png",
        LookdevView::DescentPri2m,
        make_pose(5.0, 0.65, 0.04, -0.03, 0.82, (1 << 3) | (1 << 14), 0.65, 0.0, 0.0, 5.0),
        (9.5, -11.5, 3.5),
        (0.0, 0.0, -1.5),
        44.0,
    );
    let _ = render_shot(
        &mut sess,
        "07_psi_hat_1m.png",
        LookdevView::DescentPri2m,
        make_pose(1.0, 0.55, 0.02, 0.01, 0.78, 0, 0.90, 0.0, 0.0, 6.0),
        (8.5, -9.5, 2.8),
        (0.0, 0.0, 0.4),
        42.0,
    );
    let ms_settled = render_shot(
        &mut sess,
        "08_settled_scour_cooling.png",
        LookdevView::DescentPriCutoff,
        make_pose(0.0, 0.0, 0.0, 0.0, 0.32, 0, 0.92, 0.85, 3.5, 9.5),
        (6.5, -7.5, 2.2),
        (0.0, 0.0, 0.9),
        40.0,
    );
    println!("TIMING_DELTA psi_5m={ms_psi:.1}ms settled_no_fx={ms_settled:.1}ms delta={:+.1}ms", ms_psi - ms_settled);

    // 5. 10-frame low-altitude slow-mo burst (HAT 6m -> 1m, TVC sweep, staccato RCS pulses, dust advection)
    let burst_dir = out_dir.join("slowmo_frames");
    std::fs::create_dir_all(&burst_dir).expect("mkdir slowmo");
    for fi in 0..10u32 {
        let u = fi as f32 / 9.0;
        let hat = 6.0 - 4.8 * u as f64;
        let tvc_p = (u * std::f32::consts::TAU).sin() * TVC_MAX_DEFLECTION_RAD * 0.85;
        let tvc_y = (u * std::f32::consts::TAU).cos() * TVC_MAX_DEFLECTION_RAD * 0.65;
        let rcs = if fi % 3 == 0 { rcs_roll_mask } else { 0 };
        let pose = make_pose(hat, 0.62, tvc_p, tvc_y, 0.84, rcs, 0.50 + 0.40 * u, 0.0, 0.0, 10.0 + u * 2.5);
        let name = format!("slowmo_frames/f_{fi:02}.png");
        let _ = render_shot(
            &mut sess,
            &name,
            LookdevView::DescentPri2m,
            pose,
            (8.5, -10.0, 3.0),
            (0.0, 0.0, 0.0),
            44.0,
        );
    }
}
