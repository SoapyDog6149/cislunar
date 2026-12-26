//! Render Phase 3 look-dev PNGs (near-field heightfield, 30 km descent, or orbital whole Moon).

use std::path::PathBuf;

use render::{
    render_lookdev_png, GraphicsBackend, LookdevCameraPose, LookdevRequest, LookdevView,
    QualityTier, TierSelection,
};

fn parse_size_env() -> (u32, u32) {
    if let Ok(s) = std::env::var("NOVA_LOOKDEV_SIZE") {
        let parts: Vec<&str> = s.split('x').collect();
        if parts.len() == 2 {
            if let (Ok(w), Ok(h)) = (parts[0].parse::<u32>(), parts[1].parse::<u32>()) {
                if w >= 64 && h >= 64 {
                    return (w, h);
                }
            }
        }
    }
    (1280, 720)
}

fn build_preset(mode: &str) -> (LookdevView, Option<LookdevCameraPose>, Option<render::LiveSimLanderPose>) {
    let mut camera_override: Option<LookdevCameraPose> = None;
    let view = match mode {
        "orbital" | "orbit" | "globe" => LookdevView::Orbital,
        "earth" | "earth_limb" => LookdevView::EarthLimb,
        "close" | "near_close" | "low" => LookdevView::CloseField,
        "pad" | "lander" | "plume" => LookdevView::LanderPad,
        "pad_crosslit" | "crosslit" => LookdevView::LanderPadCrosslit,
        "boulder_field" | "boulders" => LookdevView::BoulderField,
        "descent_vfx" | "descent" | "vfx" => LookdevView::DescentVfx,
        "descent_pri_10m" | "pri_10m" => LookdevView::DescentPri10m,
        "descent_pri_2m" | "pri_2m" => LookdevView::DescentPri2m,
        "descent_pri_cutoff" | "pri_cutoff" => LookdevView::DescentPriCutoff,
        "footpad_closeup" | "closeup" => LookdevView::FootpadCloseup,
        "llo" | "low_orbit" | "lowlunar" => LookdevView::LowLunarOrbit,
        "lowsun_limb" | "orbital_lowsun" | "limb_lowsun" => LookdevView::LowSunLimb,
        "near_lowsun" | "lowsun" | "near15" => LookdevView::NearFieldLowSun,
        "near_lowsun_upright" | "lowsun_upright" => LookdevView::NearFieldLowSunUpright,
        "30km" | "alt_30km" => {
            let lat = 7.5_f64.to_radians();
            let lon = (-58.9_f64).to_radians();
            let r_moon = 1_737_400.0_f64;
            let up = glam::DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let east = glam::DVec3::new(-up.z, 0.0, up.x).normalize();
            let north = up.cross(east);
            let eye = up * (r_moon + 30_000.0);
            let target = up * r_moon - east * 24_000.0 + north * 42_000.0;
            let elev = 15.0_f64.to_radians();
            let side = (-east * 8.0 + north * 16.0).normalize();
            let sun_dir = (up * elev.sin() + side * elev.cos()).as_vec3();
            camera_override = Some(LookdevCameraPose {
                eye,
                target,
                up: Some(up),
                z_near: 50.0,
                fovy_deg: 48.0,
                sun_dir: Some(sun_dir),
                ambient: Some(0.0083),
                exposure: Some(render::vfx::unified_surface_exposure(elev as f32)),
            });
            LookdevView::NearField
        }
        "nobile" => {
            // South Pole Nobile Crater Rim (-85.20 S, 53.50 E): sunlit foreground shelf (+607 m)
            // overlooking the deep -1,305 m Nobile bowl toward the massive +4,500..+5,540 m northern rim peaks.
            let lat = (-85.20_f64).to_radians();
            let lon = 53.50_f64.to_radians();
            let r_moon = 1_737_400.0_f64;
            let up = glam::DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let east = glam::DVec3::new(-up.z, 0.0, up.x).normalize();
            let north = east.cross(up).normalize();
            let eye = up * (r_moon + 2_400.0) + east * 3_500.0 - north * 2_000.0;
            let target = up * (r_moon + 1_300.0) - east * 6_500.0 + north * 24_000.0;
            let elev = 6.8_f64.to_radians();
            // Cross-light from ESE casts long jagged rim-cast shadows across the deep inner bowl
            // while illuminating the sunlit Nobile wall & foreground rim without 255 clipping.
            let side = (east * 0.90 - north * 0.44).normalize();
            let sun_dir = (up * elev.sin() + side * elev.cos()).as_vec3();
            camera_override = Some(LookdevCameraPose {
                eye,
                target,
                up: Some(up),
                z_near: 10.0,
                fovy_deg: 44.0,
                sun_dir: Some(sun_dir),
                ambient: Some(0.0083),
                exposure: Some(1.68),
            });
            LookdevView::NearField
        }
        "pdi_13_87km" => {
            // 13.87 km PDI_BRAKING oblique view (HDG ~268 deg, west-looking over Reiner Gamma).
            let lat = 7.5_f64.to_radians();
            let lon = (-58.9_f64).to_radians();
            let r_moon = 1_737_400.0_f64;
            let up = glam::DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let east = glam::DVec3::new(-up.z, 0.0, up.x).normalize();
            let north = up.cross(east);
            let eye = up * (r_moon + 13_870.0) + east * 8_000.0;
            let target = up * (r_moon - 1_200.0) - east * 26_000.0 - north * 1_200.0;
            let elev = 14.5_f64.to_radians();
            let side = (east * 0.68 + north * 0.73).normalize();
            let sun_dir = (up * elev.sin() + side * elev.cos()).as_vec3();
            camera_override = Some(LookdevCameraPose {
                eye,
                target,
                up: Some(up),
                z_near: 25.0,
                fovy_deg: 50.0,
                sun_dir: Some(sun_dir),
                ambient: Some(0.0083),
                exposure: Some(render::vfx::unified_surface_exposure(elev as f32)),
            });
            LookdevView::NearField
        }
        "orbital_1200km" => {
            let lat = 7.5_f64.to_radians();
            let lon = (-58.9_f64).to_radians();
            let r_moon = 1_737_400.0_f64;
            let up = glam::DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let east = glam::DVec3::new(-up.z, 0.0, up.x).normalize();
            let north = up.cross(east);
            let eye = up * (r_moon + 1_200_000.0);
            let target = glam::DVec3::ZERO;
            let sun_dir = (up * 0.62 + east * 0.72 + north * 0.31).normalize().as_vec3();
            camera_override = Some(LookdevCameraPose {
                eye,
                target,
                up: Some(north),
                z_near: 500.0,
                fovy_deg: 46.0,
                sun_dir: Some(sun_dir),
                ambient: Some(0.0083),
                exposure: Some(2.35),
            });
            LookdevView::LowLunarOrbit
        }
        "orbital_4684km" => {
            // 4,684 km half-lit terminator view matching image_f11853.jpg to verify zero nightside normal-bleed.
            let lat = 12.0_f64.to_radians();
            let lon = (-35.0_f64).to_radians();
            let r_moon = 1_737_400.0_f64;
            let up = glam::DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let east = glam::DVec3::new(-up.z, 0.0, up.x).normalize();
            let north = up.cross(east);
            let eye = up * (r_moon + 4_684_000.0);
            let target = glam::DVec3::ZERO;
            let sun_dir = (east * 0.96 + north * 0.14 - up * 0.24).normalize().as_vec3();
            camera_override = Some(LookdevCameraPose {
                eye,
                target,
                up: Some(north),
                z_near: 2_000.0,
                fovy_deg: 46.0,
                sun_dir: Some(sun_dir),
                ambient: Some(0.0083),
                exposure: Some(2.55),
            });
            LookdevView::LowLunarOrbit
        }
        "eclipse_craft" => {
            let lat = 7.5_f64.to_radians();
            let lon = (-58.9_f64).to_radians();
            let r_moon = 1_737_400.0_f64;
            let up = glam::DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let east = glam::DVec3::new(-up.z, 0.0, up.x).normalize();
            let north = up.cross(east);
            let craft_r = r_moon + 100_000.0;
            let craft = up * craft_r;
            let eye = craft + east * 7.5 + north * 4.5 + up * 2.2;
            let sun_dir = (-up * 0.98 + east * 0.20).normalize().as_vec3();
            camera_override = Some(LookdevCameraPose {
                eye,
                target: craft + up * 1.4,
                up: Some(up),
                z_near: 0.25,
                fovy_deg: 44.0,
                sun_dir: Some(sun_dir),
                ambient: Some(0.0083),
                exposure: Some(2.70),
            });
            LookdevView::LanderPad
        }
        "bell_closeup" | "bell_throat_up" => LookdevView::LanderPad,
        _ => LookdevView::NearField,
    };

    let mut live_sim_pose: Option<render::LiveSimLanderPose> = None;
    if matches!(mode, "eclipse_craft" | "bell_closeup" | "bell_throat_up") {
        let lat = 7.5_f64.to_radians();
        let lon = (-58.9_f64).to_radians();
        let r_moon = 1_737_400.0_f64;
        let up = glam::DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
        let east = glam::DVec3::new(-up.z, 0.0, up.x).normalize();
        let north = up.cross(east);
        let craft_alt = if mode == "eclipse_craft" { 100_000.0 } else { 101_850.0 };
        let craft = up * (r_moon + craft_alt);
        if mode == "bell_closeup" {
            let eye = craft + east * 1.45 - up * 1.15 + north * 0.75;
            let sun_dir = (east * 0.80 + up * 0.48 + north * 0.35).normalize().as_vec3();
            camera_override = Some(LookdevCameraPose {
                eye,
                target: craft + up * 0.55,
                up: Some(up),
                z_near: 0.12,
                fovy_deg: 38.0,
                sun_dir: Some(sun_dir),
                ambient: Some(0.0083),
                exposure: Some(2.60),
            });
        } else if mode == "bell_throat_up" {
            let eye = craft - up * 1.85 + east * 0.10 + north * 0.08;
            let sun_dir = (east * 0.80 + up * 0.48 + north * 0.35).normalize().as_vec3();
            camera_override = Some(LookdevCameraPose {
                eye,
                target: craft + up * 0.55,
                up: Some(north),
                z_near: 0.12,
                fovy_deg: 34.0,
                sun_dir: Some(sun_dir),
                ambient: Some(0.0083),
                exposure: Some(2.60),
            });
        }
        let is_eclipse = mode == "eclipse_craft";
        live_sim_pose = Some(render::LiveSimLanderPose {
            lander_origin_mci: craft.to_array(),
            body_east_mci: east.to_array(),
            body_north_mci: north.to_array(),
            body_up_mci: up.to_array(),
            hat_m: craft_alt,
            throttle: if is_eclipse { 0.0 } else { 1.0 },
            scour_accum: 0.0,
            footpad_imprint: 0.0,
            ground_r_m: r_moon,
            time_since_cutoff_s: if is_eclipse { 60.0 } else { 0.0 },
            pad_contact_load_n: 0.0,
            tvc_pitch_rad: 0.0,
            tvc_yaw_rad: 0.0,
            bell_heat: if is_eclipse { 0.0 } else { 1.0 },
            rcs_mask: 0,
            sim_time_s: 42.0,
        });
    }
    (view, camera_override, live_sim_pose)
}

fn main() {
    let args_vec: Vec<String> = std::env::args().skip(1).collect();
    let manual_tier = std::env::var("NOVA_LOOKDEV_TIER")
        .ok()
        .and_then(|s| QualityTier::parse(&s))
        .unwrap_or(QualityTier::Medium);

    if args_vec.first().map(|s| s.as_str()) == Some("--batch") {
        let assets = PathBuf::from(args_vec.get(1).map(|s| s.as_str()).unwrap_or("assets"));
        let mut session = render::LookdevSession::new(
            &assets,
            GraphicsBackend::Dx12,
            TierSelection::Manual,
            manual_tier,
        )
        .expect("init LookdevSession");
        let (def_w, def_h) = parse_size_env();
        for spec in args_vec.iter().skip(2) {
            // Format: mode=out.png or mode=out.png@WxH
            let (mode, rest) = spec.split_once('=').expect("expected mode=out.png[@WxH]");
            let (out_s, (w, h)) = if let Some((p, sz)) = rest.rsplit_once('@') {
                let (ws, hs) = sz.split_once('x').expect("expected WxH");
                (p, (ws.parse::<u32>().unwrap(), hs.parse::<u32>().unwrap()))
            } else {
                (rest, (def_w, def_h))
            };
            let out = PathBuf::from(out_s);
            let (view, camera_override, live_sim_pose) = build_preset(mode);
            let req = LookdevRequest {
                assets_root: &assets,
                out_png: Some(&out),
                width: w,
                height: h,
                backend: GraphicsBackend::Dx12,
                tier_selection: TierSelection::Manual,
                manual_tier,
                terrain_stride: 1,
                view,
                camera_override,
                live_sim_pose,
            };
            match session.render_frame(req) {
                Ok(frame) => {
                    println!(
                        "ok view={mode:?} size={}x{} tier={} -> {}",
                        w,
                        h,
                        frame.settings.tier.as_str(),
                        out.display()
                    );
                }
                Err(e) => {
                    eprintln!("lookdev_frame batch failed on {mode}: {e}");
                    std::process::exit(1);
                }
            }
        }
        return;
    }

    let out = args_vec
        .first()
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("target/lookdev_frame.png"));
    let assets = args_vec
        .get(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("assets"));
    let mode = args_vec.get(2).cloned().unwrap_or_else(|| "near".into());
    let stride: u32 = args_vec.get(3).and_then(|s| s.parse().ok()).unwrap_or(1);
    let (width, height) = parse_size_env();
    let (view, camera_override, live_sim_pose) = build_preset(&mode);

    let req = LookdevRequest {
        assets_root: &assets,
        out_png: Some(&out),
        width,
        height,
        backend: GraphicsBackend::Dx12,
        tier_selection: TierSelection::Manual,
        manual_tier,
        terrain_stride: stride,
        view,
        camera_override,
        live_sim_pose,
    };

    match render_lookdev_png(req) {
        Ok(settings) => {
            println!(
                "ok view={mode:?} size={}x{} tier={} stride={} -> {}",
                width,
                height,
                settings.tier.as_str(),
                stride,
                out.display()
            );
        }
        Err(e) => {
            eprintln!("lookdev_frame failed: {e}");
            std::process::exit(1);
        }
    }
}
