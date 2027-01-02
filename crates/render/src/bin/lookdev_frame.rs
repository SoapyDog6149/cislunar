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

fn build_preset(
    mode: &str,
) -> (
    LookdevView,
    Option<LookdevCameraPose>,
    Option<render::LiveSimLanderPose>,
    Option<f64>,
) {
    let mut camera_override: Option<LookdevCameraPose> = None;
    let mut epoch_jd: Option<f64> = None;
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
            let north = east.cross(up).normalize();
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
            let north = up.cross(east);
            let eye = up * (r_moon + 2_400.0) + east * 3_500.0 - north * 2_000.0;
            let target = up * (r_moon + 1_300.0) - east * 6_500.0 + north * 24_000.0;
            let elev = 6.8_f64.to_radians();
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
                exposure: Some(2.40),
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
            let north = east.cross(up).normalize();
            let eye = up * (r_moon + 13_870.0) + east * 8_000.0;
            let target = up * (r_moon - 1_200.0) - east * 26_000.0 - north * 1_200.0;
            let elev = 18.0_f64.to_radians();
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
                exposure: Some(2.40),
            });
            LookdevView::NearField
        }
        "close_overhead" => {
            // Close overhead grazing-light surface frame matching high-res regolith/crater reference.
            let lat = 7.5_f64.to_radians();
            let lon = (-58.9_f64).to_radians();
            let r_moon = 1_737_400.0_f64;
            let up = glam::DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let east = glam::DVec3::new(-up.z, 0.0, up.x).normalize();
            let north = east.cross(up).normalize();
            let surface = up * (r_moon - 1_765.0);
            let eye = surface + up * 165.0 - east * 32.0 - north * 18.0;
            let target = surface + east * 14.0 + north * 8.0;
            let elev = 12.0_f64.to_radians();
            let side = (east * 0.86 + north * 0.51).normalize();
            let sun_dir = (up * elev.sin() + side * elev.cos()).as_vec3();
            camera_override = Some(LookdevCameraPose {
                eye,
                target,
                up: Some(north),
                z_near: 1.5,
                fovy_deg: 46.0,
                sun_dir: Some(sun_dir),
                ambient: Some(0.0083),
                exposure: Some(2.40),
            });
            LookdevView::CloseField
        }
        "orbital_1200km" => {
            let lat = 7.5_f64.to_radians();
            let lon = (-58.9_f64).to_radians();
            let r_moon = 1_737_400.0_f64;
            let up = glam::DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let east = glam::DVec3::new(-up.z, 0.0, up.x).normalize();
            let north = east.cross(up).normalize();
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
                exposure: Some(2.40),
            });
            LookdevView::Orbital
        }
        "orbital_4684km" => {
            let lat = 12.0_f64.to_radians();
            let lon = (-35.0_f64).to_radians();
            let r_moon = 1_737_400.0_f64;
            let up = glam::DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let east = glam::DVec3::new(-up.z, 0.0, up.x).normalize();
            let north = east.cross(up).normalize();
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
                exposure: Some(2.40),
            });
            LookdevView::Orbital
        }
        "utc_epoch_a" | "utc_epoch_b" => {
            // Two distinct UTC epochs (7 days apart) proving real ephemeris L_sun & terminator shift.
            let jd = if mode == "utc_epoch_a" {
                sim::ephemeris::julian_day_utc(2027, 2, 15, 14, 22, 0.0)
            } else {
                sim::ephemeris::julian_day_utc(2027, 2, 22, 14, 22, 0.0)
            };
            epoch_jd = Some(jd);
            let sky = sim::ephemeris::lunar_sky(jd);
            let lat = 7.5_f64.to_radians();
            let lon = (-35.0_f64).to_radians();
            let r_moon = 1_737_400.0_f64;
            let up = glam::DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let east = glam::DVec3::new(-up.z, 0.0, up.x).normalize();
            let north = east.cross(up).normalize();
            let eye = up * (r_moon + 3_200_000.0);
            let target = glam::DVec3::ZERO;
            let sun_dir = glam::Vec3::from_array(sky.sun_dir.map(|v| v as f32)).normalize();
            camera_override = Some(LookdevCameraPose {
                eye,
                target,
                up: Some(north),
                z_near: 1_500.0,
                fovy_deg: 42.0,
                sun_dir: Some(sun_dir),
                ambient: Some(0.0083),
                exposure: Some(2.40),
            });
            LookdevView::Orbital
        }
        "sunlit_orbital_horizon"
        | "backlit_limb"
        | "sun_glare"
        | "sun_occluded"
        | "eclipse_craft"
        | "bell_closeup"
        | "bell_throat_up" => LookdevView::LanderPad,
        _ => LookdevView::NearField,
    };

    let mut live_sim_pose: Option<render::LiveSimLanderPose> = None;
    if matches!(
        mode,
        "sunlit_orbital_horizon"
            | "backlit_limb"
            | "sun_glare"
            | "sun_occluded"
            | "eclipse_craft"
            | "bell_closeup"
            | "bell_throat_up"
    ) {
        let lat = 7.5_f64.to_radians();
        let lon = (-58.9_f64).to_radians();
        let r_moon = 1_737_400.0_f64;
        let up = glam::DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
        let east = glam::DVec3::new(-up.z, 0.0, up.x).normalize();
        let north = east.cross(up).normalize();
        let craft_alt = match mode {
            "sunlit_orbital_horizon" => 85_000.0,
            "backlit_limb" => 110_000.0,
            "sun_glare" | "sun_occluded" => 100_000.0,
            "eclipse_craft" => 100_000.0,
            _ => 101_850.0,
        };
        let craft = up * (r_moon + craft_alt);
        let mut throttle = 0.0_f32;
        let mut bell_heat = 0.0_f32;
        match mode {
            "sunlit_orbital_horizon" => {
                // Bright sunlit spacecraft over fractured lunar horizon (matching sunlit orbital reference).
                let eye = craft + east * 7.8 + north * 4.2 + up * 4.6;
                let target = craft + up * 1.1 - east * 2.2 - up * 1.4;
                let sun_dir = (up * 0.54 + east * 0.62 - north * 0.56).normalize().as_vec3();
                camera_override = Some(LookdevCameraPose {
                    eye,
                    target,
                    up: Some(up),
                    z_near: 0.25,
                    fovy_deg: 46.0,
                    sun_dir: Some(sun_dir),
                    ambient: Some(0.0083),
                    exposure: Some(2.40),
                });
            }
            "backlit_limb" => {
                // Dark silhouetted spacecraft in front of bright backlit sunlit lunar limb + HDR optical bloom.
                // Camera sits on the shadowed side looking past Nova-C toward the bright sunlit limb:
                // sun_dir points away from camera and slightly downward onto the far limb so the camera-facing
                // hull is in deep shadow (p50 ~ 0-10) while the horizon below/behind glows brightly.
                let look_dir = (-east * 0.94 - up * 0.34).normalize();
                let eye = craft - look_dir * 8.4 + up * 1.1;
                let target = craft + look_dir * 2.0 + up * 1.3;
                // Far-limb point along look_dir (~600 km along -east) has surface normal tilted toward -east,
                // so sun_dir = (-east * 0.92 + up * 0.28) directly illuminates the far limb while backlighting craft!
                let sun_dir = (-east * 0.96 - up * 0.10 + north * 0.08).normalize().as_vec3();
                camera_override = Some(LookdevCameraPose {
                    eye,
                    target,
                    up: Some(up),
                    z_near: 0.25,
                    fovy_deg: 44.0,
                    sun_dir: Some(sun_dir),
                    ambient: Some(0.0083),
                    exposure: Some(2.40),
                });
            }
            "sun_glare" => {
                // Visible 0.53-deg HDR Sun disc + crisp vacuum corona/glare above lunar limb.
                let sun_dir = (east * 0.92 + up * 0.36 + north * 0.14).normalize().as_vec3();
                let sun_d = glam::DVec3::new(sun_dir.x as f64, sun_dir.y as f64, sun_dir.z as f64);
                let eye = craft - sun_d * 10.5 - north * 2.8 + up * 0.8;
                let target = craft + sun_d * 12.0 + up * 2.2;
                camera_override = Some(LookdevCameraPose {
                    eye,
                    target,
                    up: Some(up),
                    z_near: 0.25,
                    fovy_deg: 48.0,
                    sun_dir: Some(sun_dir),
                    ambient: Some(0.0083),
                    exposure: Some(2.40),
                });
            }
            "sun_occluded" => {
                // Sun tucked behind the Moon limb -> depth occlusion cleanly extinguishes Sun disc & glare (0%).
                let sun_dir = (east * 0.86 - up * 0.50 + north * 0.10).normalize().as_vec3();
                let sun_d = glam::DVec3::new(sun_dir.x as f64, sun_dir.y as f64, sun_dir.z as f64);
                let eye = craft - sun_d * 10.5 - north * 2.8 + up * 1.5;
                let target = craft + sun_d * 12.0 + up * 1.8;
                camera_override = Some(LookdevCameraPose {
                    eye,
                    target,
                    up: Some(up),
                    z_near: 0.25,
                    fovy_deg: 48.0,
                    sun_dir: Some(sun_dir),
                    ambient: Some(0.0083),
                    exposure: Some(2.40),
                });
            }
            "eclipse_craft" => {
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
                    exposure: Some(2.40),
                });
            }
            "bell_closeup" => {
                throttle = 1.0;
                bell_heat = 1.0;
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
                    exposure: Some(2.40),
                });
            }
            "bell_throat_up" => {
                throttle = 1.0;
                bell_heat = 1.0;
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
                    exposure: Some(2.40),
                });
            }
            _ => {}
        }
        // Right-handed lander basis: model_to_camera_relative_pad maps (x, y, z) -> east*x + up*y - body_north*z.
        // Because (east x up) points north (+Y), setting body_north = up.cross(east) = -(east x up) ensures
        // det([east, up, -body_north]) = +1.0 so bus decals ("INTUITIVE MACHINES") read left-to-right.
        let body_north_rh = up.cross(east).normalize();
        live_sim_pose = Some(render::LiveSimLanderPose {
            lander_origin_mci: craft.to_array(),
            body_east_mci: east.to_array(),
            body_north_mci: body_north_rh.to_array(),
            body_up_mci: up.to_array(),
            hat_m: craft_alt,
            throttle,
            scour_accum: 0.0,
            footpad_imprint: 0.0,
            ground_r_m: r_moon,
            time_since_cutoff_s: if throttle > 0.0 { 0.0 } else { 60.0 },
            pad_contact_load_n: 0.0,
            tvc_pitch_rad: 0.0,
            tvc_yaw_rad: 0.0,
            bell_heat,
            rcs_mask: 0,
            sim_time_s: 42.0,
            prv_vent_intensity: 0.0,
            bus_power_level: 1.0,
            beacon_enabled: false,
        });
    }
    (view, camera_override, live_sim_pose, epoch_jd)
}

fn earth_prox_preset(mode: &str) -> Option<render::earth_volumetrics::EarthProximityCamera> {
    use glam::{DVec3, Vec3};
    use render::earth_volumetrics::{lat_lon_to_ecef_dir, EarthProximityCamera};

    match mode {
        "earth_leo_clouds" => {
            let lat = 24.5_f64;
            let lon = -75.0_f64;
            let up = lat_lon_to_ecef_dir(lat.to_radians(), lon.to_radians());
            let target_dir = lat_lon_to_ecef_dir(35.5_f64.to_radians(), (-76.5_f64).to_radians());
            let sun_dir = lat_lon_to_ecef_dir(32.0_f64.to_radians(), (-55.0_f64).to_radians());
            Some(EarthProximityCamera {
                label: "01_earth_leo_volumetric_clouds",
                lat_deg: lat,
                lon_deg: lon,
                alt_m: 520_000.0,
                target_ecef_dir: target_dir,
                target_alt_m: -120_000.0,
                up_hint: Some(up),
                sun_dir_ecef: Vec3::new(sun_dir.x as f32, sun_dir.y as f32, sun_dir.z as f32).normalize(),
                fovy_deg: 54.0,
                z_near: 250.0,
                coverage_bias: 0.08,
                density_scale: 1.0,
                sun_scale: 3.1,
                ev_scale: 1.0,
                manual_exposure: 1.48,
                bloom_enabled: true,
                bloom_strength: 0.04,
                night_boost: 0.0,
                ksc_active: false,
                ksc_local_cumulus_boost: 0.0,
                cloud_alt_bias_m: 0.0,
                max_march_len_m: 200_000.0,
                warmup_frames: 24,
                anim_time_s: 0.0,
            })
        }
        "earth_night_terminator" => {
            let lat = 38.5_f64;
            let lon = 14.5_f64;
            let up = lat_lon_to_ecef_dir(lat.to_radians(), lon.to_radians());
            let target_dir = lat_lon_to_ecef_dir(48.5_f64.to_radians(), (-1.0_f64).to_radians());
            let sun_dir = lat_lon_to_ecef_dir(6.0_f64.to_radians(), (-102.0_f64).to_radians());
            Some(EarthProximityCamera {
                label: "02_earth_night_terminator_citylights",
                lat_deg: lat,
                lon_deg: lon,
                alt_m: 680_000.0,
                target_ecef_dir: target_dir,
                target_alt_m: -90_000.0,
                up_hint: Some(up),
                sun_dir_ecef: Vec3::new(sun_dir.x as f32, sun_dir.y as f32, sun_dir.z as f32).normalize(),
                fovy_deg: 54.0,
                z_near: 300.0,
                coverage_bias: 0.02,
                density_scale: 0.95,
                sun_scale: 3.1,
                ev_scale: 1.0,
                manual_exposure: 1.55,
                bloom_enabled: true,
                bloom_strength: 0.05,
                night_boost: 0.56,
                ksc_active: false,
                ksc_local_cumulus_boost: 0.0,
                cloud_alt_bias_m: 0.0,
                max_march_len_m: 190_000.0,
                warmup_frames: 24,
                anim_time_s: 0.0,
            })
        }
        "earth_ksc_clouds" => {
            let lat = 28.34_f64;
            let lon = -80.74_f64;
            let up = lat_lon_to_ecef_dir(lat.to_radians(), lon.to_radians());
            let east = DVec3::new(-up.y, up.x, 0.0).normalize();
            let north = up.cross(east).normalize();
            let target_dir = lat_lon_to_ecef_dir(28.66_f64.to_radians(), (-80.52_f64).to_radians());
            let sun_d = (up * 0.46 + east * 0.70 - north * 0.54).normalize();
            Some(EarthProximityCamera {
                label: "03_earth_ksc_low_alt_and_cloud_traversal",
                lat_deg: lat,
                lon_deg: lon,
                alt_m: 3_800.0,
                target_ecef_dir: target_dir,
                target_alt_m: 900.0,
                up_hint: Some(up),
                sun_dir_ecef: Vec3::new(sun_d.x as f32, sun_d.y as f32, sun_d.z as f32).normalize(),
                fovy_deg: 52.0,
                z_near: 10.0,
                coverage_bias: 0.04,
                density_scale: 1.15,
                sun_scale: 3.1,
                ev_scale: 1.0,
                manual_exposure: 1.32,
                bloom_enabled: true,
                bloom_strength: 0.04,
                night_boost: 0.0,
                ksc_active: true,
                ksc_local_cumulus_boost: 1.0,
                cloud_alt_bias_m: 0.0,
                max_march_len_m: 95_000.0,
                warmup_frames: 24,
                anim_time_s: 0.0,
            })
        }
        _ => None,
    }
}

fn run_earth_prox_capture(out: &std::path::Path, assets: &std::path::Path, mode: &str, w: u32, h: u32) -> bool {
    let Some(mut cam) = earth_prox_preset(mode) else {
        return false;
    };
    if let Ok(wf) = std::env::var("NOVA_CLOUD_WARMUP") {
        if let Ok(n) = wf.parse::<u32>() {
            cam.warmup_frames = n.max(1);
        }
    }
    let ctx = render::GpuContext::init(
        GraphicsBackend::VulkanDebugOnly,
        TierSelection::Manual,
        QualityTier::Medium,
    )
    .expect("init Vulkan GpuContext for earth_prox");
    let mut er = render::earth_volumetrics::EarthProximityRenderer::new(
        std::sync::Arc::new(ctx.device),
        std::sync::Arc::new(ctx.queue),
        assets,
        w,
        h,
    )
    .expect("init EarthProximityRenderer");
    let (rgba, telem) = er.render_capture(&cam).expect("render earth_prox capture");
    if let Some(parent) = out.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    image::save_buffer(out, &rgba, w, h, image::ColorType::Rgba8).expect("save earth_prox PNG");
    telem.print_stdout();
    println!("ok view={mode:?} size={w}x{h} -> {}", out.display());
    true
}

fn main() {
    let raw_args: Vec<String> = std::env::args().skip(1).collect();
    let mut manual_tier = std::env::var("NOVA_LOOKDEV_TIER")
        .ok()
        .and_then(|s| QualityTier::parse(&s))
        .unwrap_or(QualityTier::Medium);
    let mut ev_trim = 0.0_f32;
    let mut auto_ev = true;
    let mut fx_bloom = true;
    let mut args_vec: Vec<String> = Vec::new();
    let mut i = 0;
    while i < raw_args.len() {
        match raw_args[i].as_str() {
            "--tier" if i + 1 < raw_args.len() => {
                if let Some(t) = QualityTier::parse(&raw_args[i + 1]) {
                    manual_tier = t;
                }
                i += 2;
            }
            "--ev-trim" if i + 1 < raw_args.len() => {
                if let Ok(v) = raw_args[i + 1].parse::<f32>() {
                    ev_trim = v;
                }
                i += 2;
            }
            "--no-auto-ev" => {
                auto_ev = false;
                i += 1;
            }
            "--no-bloom" => {
                fx_bloom = false;
                i += 1;
            }
            _ => {
                args_vec.push(raw_args[i].clone());
                i += 1;
            }
        }
    }

    if args_vec.first().map(|s| s.as_str()) != Some("--batch") {
        let mode_peek = args_vec.get(2).map(|s| s.as_str()).unwrap_or("");
        if earth_prox_preset(mode_peek).is_some() {
            let out = args_vec
                .first()
                .map(PathBuf::from)
                .unwrap_or_else(|| PathBuf::from("target/earth_prox.png"));
            let assets = args_vec
                .get(1)
                .map(PathBuf::from)
                .unwrap_or_else(|| PathBuf::from("assets"));
            let (w, h) = parse_size_env();
            run_earth_prox_capture(&out, &assets, mode_peek, w, h);
            return;
        }
    }

    if args_vec.first().map(|s| s.as_str()) == Some("--batch") {
        let assets = PathBuf::from(args_vec.get(1).map(|s| s.as_str()).unwrap_or("assets"));
        let mut session = render::LookdevSession::new(
            &assets,
            GraphicsBackend::Dx12,
            TierSelection::Manual,
            manual_tier,
        )
        .expect("init LookdevSession");
        session.runtime_settings.instant_ev = true;
        session.runtime_settings.auto_ev = auto_ev;
        session.runtime_settings.ev_trim = ev_trim;
        session.runtime_settings.fx_bloom = fx_bloom;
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
            let (view, camera_override, live_sim_pose, epoch_jd) = build_preset(mode);
            session.runtime_settings.epoch_jd_utc = epoch_jd;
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
            let t0 = std::time::Instant::now();
            match session.render_frame(req) {
                Ok(frame) => {
                    println!(
                        "ok view={mode:?} size={}x{} tier={} ms={:.1} -> {}",
                        w,
                        h,
                        frame.settings.tier.as_str(),
                        t0.elapsed().as_secs_f64() * 1e3,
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
    let (view, camera_override, live_sim_pose, epoch_jd) = build_preset(&mode);

    let mut session = render::LookdevSession::new(
        &assets,
        GraphicsBackend::Dx12,
        TierSelection::Manual,
        manual_tier,
    )
    .expect("init LookdevSession");
    session.runtime_settings.instant_ev = true;
    session.runtime_settings.auto_ev = auto_ev;
    session.runtime_settings.ev_trim = ev_trim;
    session.runtime_settings.fx_bloom = fx_bloom;
    session.runtime_settings.epoch_jd_utc = epoch_jd;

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

    let t0 = std::time::Instant::now();
    match session.render_frame(req) {
        Ok(frame) => {
            println!(
                "ok view={mode:?} size={}x{} tier={} stride={} ms={:.1} -> {}",
                width,
                height,
                frame.settings.tier.as_str(),
                stride,
                t0.elapsed().as_secs_f64() * 1e3,
                out.display()
            );
        }
        Err(e) => {
            eprintln!("lookdev_frame failed: {e}");
            std::process::exit(1);
        }
    }
}
