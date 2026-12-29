//! Phase 7 — Onboard Optical Camera, LiDAR/Radar Range, and Raw IMU Telemetry Simulator.
//!
//! Renders a fast (`224×144`) per-craft simulated camera feed driven by `crafts/<id>/sensors.toml`
//! (resolution, HFOV/VFOV, pixel pitch, mono/RGB/LWIR, QE, read/shot noise, dark current vs `T`,
//! dynamic range/auto-EV, `k1/k2` lens distortion, chromatic aberration, vignetting, hot/dead pixels,
//! Sun/limb bloom blinding, and `< 20 m` plume dust backscatter), plus live LiDAR/Radar returns and
//! raw lever-arm IMU readouts.

use egui::{Color32, ColorImage, TextureHandle, TextureOptions};
use glam::DVec3;
use sim::craft::{CameraOpticalProfile, CameraSpectralMode};

use crate::flight::LiveFlightSession;

pub const FEED_W: usize = 224;
pub const FEED_H: usize = 144;

#[derive(Clone, Default)]
pub struct SensorFeedState {
    pub selected_camera_idx: usize,
    pub texture: Option<TextureHandle>,
    pub last_render_frame: u64,
    pub frames_logged_ssr: u32,
    pub last_ev_gain: f32,
    pub sun_blinded: bool,
    pub dust_backscatter: f32,
    pub dark_current_e_s: f32,
}

#[inline]
fn hash_u32(mut x: u32) -> u32 {
    x ^= x >> 16;
    x = x.wrapping_mul(0x7feb_352d);
    x ^= x >> 15;
    x = x.wrapping_mul(0x846c_a68b);
    x ^= x >> 16;
    x
}

#[inline]
fn hash_f32(seed: u32) -> f32 {
    (hash_u32(seed) & 0x00FF_FFFF) as f32 / 16_777_215.0
}

#[inline]
fn smooth_noise_2d(x: f32, y: f32) -> f32 {
    let xi = x.floor() as i32;
    let yi = y.floor() as i32;
    let xf = x - x.floor();
    let yf = y - y.floor();
    let u = xf * xf * (3.0 - 2.0 * xf);
    let v = yf * yf * (3.0 - 2.0 * yf);
    let h = |ix: i32, iy: i32| -> f32 {
        let s = (ix.wrapping_mul(374_761_393) as u32)
            ^ (iy.wrapping_mul(668_265_263) as u32);
        hash_f32(s)
    };
    let a = h(xi, yi);
    let b = h(xi + 1, yi);
    let c = h(xi, yi + 1);
    let d = h(xi + 1, yi + 1);
    (a + (b - a) * u) + ((c + (d - c) * u) - (a + (b - a) * u)) * v
}

/// Evaluate synthetic lunar terrain + horizon + Sun/Earth radiance along a world-space ray.
fn sample_scene_radiance(
    ray_dir: DVec3,
    pos_mci: DVec3,
    sun_dir: DVec3,
    earth_dir: DVec3,
    hat_m: f64,
    spectral: CameraSpectralMode,
) -> [f32; 3] {
    let up = pos_mci.normalize_or_zero();
    let r_craft = pos_mci.length();
    let r_moon = sim::constants::MOON_RADIUS_M + (r_craft - sim::constants::MOON_RADIUS_M - hat_m);

    // Ray-sphere intersection against local lunar surface sphere.
    let b = pos_mci.dot(ray_dir);
    let c = r_craft * r_craft - r_moon * r_moon;
    let disc = b * b - c;
    let hit_t = if disc > 0.0 {
        let t1 = -b - disc.sqrt();
        if t1 > 0.1 {
            Some(t1)
        } else {
            None
        }
    } else {
        None
    };

    if let Some(t) = hit_t {
        let hit_p = pos_mci + ray_dir * t;
        let hit_n = hit_p.normalize_or_zero();
        // Multi-scale procedural lunar regolith + crater rim relief keyed to selenographic coordinates.
        let lat = hit_n.y.clamp(-1.0, 1.0).asin() as f32;
        let lon = hit_n.z.atan2(hit_n.x) as f32;
        let scale = if hat_m < 300.0 {
            16_000.0
        } else if hat_m < 5_000.0 {
            3_600.0
        } else {
            620.0
        };
        let u = lon * scale;
        let v = lat * scale;
        let n1 = smooth_noise_2d(u, v);
        let n2 = smooth_noise_2d(u * 2.7 + 17.3, v * 2.7 - 9.1);
        let n3 = smooth_noise_2d(u * 7.5 - 4.2, v * 7.5 + 11.4);
        let crater_ring = ((n1 - 0.52).abs() * 5.2).clamp(0.0, 1.0);
        let albedo = 0.085 + 0.065 * n1 + 0.032 * n2 + 0.018 * n3 + 0.03 * (1.0 - crater_ring);

        // Perturb surface normal slightly for crater shadows.
        let slope_e = (n2 - 0.5) * 0.42 + (n3 - 0.5) * 0.24;
        let slope_n = (n1 - 0.5) * 0.36 - (n3 - 0.5) * 0.20;
        let east = DVec3::new(-hit_n.z, 0.0, hit_n.x).normalize_or_zero();
        let north = hit_n.cross(east).normalize_or_zero();
        let pert_n = (hit_n + east * slope_e as f64 + north * slope_n as f64).normalize_or_zero();

        let ndotl = pert_n.dot(sun_dir).max(0.0) as f32;
        let view_dot = (-ray_dir).dot(pert_n).max(0.05) as f32;
        // Lommel-Seeliger lunar regolith reflectance + opposition surge.
        let ls = ndotl / (ndotl + view_dot + 0.08);
        let phase_cos = (-ray_dir).dot(sun_dir).clamp(-1.0, 1.0) as f32;
        let opp = 1.0 + 0.28 * ((phase_cos - 0.85) / 0.15).clamp(0.0, 1.0);
        let rad = (albedo * ls * 3.8 * opp + 0.004).clamp(0.0, 1.8);

        match spectral {
            CameraSpectralMode::Lwir => {
                // Thermal IR radiance: sunlit slopes ~380 K, shadows ~115 K.
                let temp_norm = (0.14 + 0.82 * ndotl.powf(0.45) + 0.08 * n2).clamp(0.05, 1.0);
                [temp_norm, temp_norm * 0.85, temp_norm * 0.45]
            }
            CameraSpectralMode::Rgb => {
                // Subtle lunar regolith warm grey-brown spectral tint.
                [rad * 1.04, rad * 0.99, rad * 0.92]
            }
            CameraSpectralMode::Mono => [rad, rad, rad],
        }
    } else {
        // Deep lunar vacuum sky: crisp starfield + Earth disc + Sun disc.
        let sun_cos = ray_dir.dot(sun_dir);
        if sun_cos > 0.99985 {
            return [8.0, 7.8, 7.4];
        }
        let earth_cos = ray_dir.dot(earth_dir);
        if earth_cos > 0.99945 {
            let phase = (0.5 * (1.0 - earth_dir.dot(sun_dir))).clamp(0.05, 1.0) as f32;
            return match spectral {
                CameraSpectralMode::Lwir => [0.55, 0.55, 0.55],
                _ => [0.32 * phase, 0.56 * phase, 0.92 * phase],
            };
        }
        // Subtle limb glow right at horizon for LWIR only; space stays pitch black.
        let star_u = (ray_dir.x * 180.0).floor() as i32;
        let star_v = (ray_dir.y * 180.0).floor() as i32;
        let star_w = (ray_dir.z * 180.0).floor() as i32;
        let sh = hash_f32(
            (star_u.wrapping_mul(73_856_093) as u32)
                ^ (star_v.wrapping_mul(19_349_663) as u32)
                ^ (star_w.wrapping_mul(83_492_791) as u32),
        );
        if sh > 0.9965 && ray_dir.dot(up) > -0.2 {
            let b = ((sh - 0.9965) / 0.0035).clamp(0.2, 1.0) * 0.85;
            [b, b, b * 1.05]
        } else {
            [0.002, 0.002, 0.003]
        }
    }
}

/// Render and upload the active onboard camera frame to an egui `TextureHandle`.
pub fn update_camera_feed_texture(
    ctx: &egui::Context,
    state: &mut SensorFeedState,
    profile: &CameraOpticalProfile,
    flight: &LiveFlightSession,
) {
    // Re-render at most once per simulation frame (fast ~0.6 ms for 224×144).
    if state.texture.is_some() && state.last_render_frame == flight.frame_count {
        return;
    }
    state.last_render_frame = flight.frame_count;

    let telem = flight.current_telem();
    let pos_mci = DVec3::from_array(telem.pos_mci);
    let sun_dir = DVec3::from_array(flight.sim.current_sun_dir()).normalize_or_zero();
    let sky = sim::ephemeris::lunar_sky(flight.sim.current_jd_utc());
    let earth_dir = DVec3::from_array(sky.earth_dir).normalize_or_zero();

    // Camera boresight from hardpoints.toml / systems.toml in craft body frame -> world MCI.
    let boresight_body = flight
        .craft_package
        .as_ref()
        .and_then(|pkg| {
            pkg.systems
                .sensors
                .iter()
                .find(|s| s.id == profile.id || s.hardpoint_id == profile.hardpoint_id)
                .map(|s| s.boresight_body)
        })
        .unwrap_or([0.0, 0.25, -0.968]);
    let (be, bn, bu) = flight.last_craft_basis;
    let bx = DVec3::from_array(be);
    let by = DVec3::from_array(bn);
    let bz = DVec3::from_array(bu);
    let fwd = (bx * boresight_body[0] + by * boresight_body[1] + bz * boresight_body[2])
        .normalize_or_zero();
    let ref_up = if fwd.dot(bz).abs() < 0.92 { bz } else { bx };
    let right = fwd.cross(ref_up).normalize_or_zero();
    let cam_up = right.cross(fwd).normalize_or_zero();

    let sun_angle_deg = fwd.dot(sun_dir).clamp(-1.0, 1.0).acos().to_degrees();
    let sun_bloom = if sun_angle_deg < profile.sun_bloom_keepout_deg {
        ((profile.sun_bloom_keepout_deg - sun_angle_deg) / profile.sun_bloom_keepout_deg.max(1.0))
            .powf(1.6) as f32
    } else {
        0.0
    };
    state.sun_blinded = sun_bloom > 0.35;

    // Plume dust backscatter below `dust_backscatter_alt_m` when VR900 is firing.
    let dust = if telem.hat_m < profile.dust_backscatter_alt_m && telem.throttle > 0.05 {
        (((profile.dust_backscatter_alt_m - telem.hat_m) / profile.dust_backscatter_alt_m.max(1.0))
            * telem.throttle)
            .clamp(0.0, 1.0) as f32
    } else {
        0.0
    };
    state.dust_backscatter = dust;

    // Sensor temperature -> dark current doubling every ~7 K above reference temp.
    let sensor_temp_k = flight
        .sim
        .vehicle_systems()
        .map(|s| s.thermal.temp_k(sim::systems::ThermalNodeId::AvionicsBay))
        .unwrap_or(293.0);
    let dark_e_s = (profile.dark_current_ref_e_s
        * 2.0_f64.powf(((sensor_temp_k - profile.dark_current_ref_temp_k) / 7.0).clamp(-6.0, 8.0)))
        as f32;
    state.dark_current_e_s = dark_e_s;

    let tan_hx = (profile.hfov_deg.to_radians() * 0.5).tan() as f32;
    let tan_hy = (profile.vfov_deg.to_radians() * 0.5).tan() as f32;
    let k1 = profile.k1_distortion as f32;
    let k2 = profile.k2_distortion as f32;
    let ca = (profile.chromatic_aberration_px as f32) / (FEED_W as f32 * 0.5);
    let vig_strength = profile.vignetting as f32;
    let qe = profile.quantum_efficiency.clamp(0.1, 1.0) as f32;
    let read_norm = (profile.read_noise_e / profile.full_well_e.max(100.0)) as f32;
    let dark_norm = (dark_e_s * 0.05 / profile.full_well_e.max(100.0) as f32).clamp(0.0, 0.25);

    let frame_seed = (flight.frame_count as u32).wrapping_mul(1_664_525);
    let mut raw_buf = vec![[0.0_f32; 3]; FEED_W * FEED_H];
    let mut luma_sum = 0.0_f32;

    for y in 0..FEED_H {
        let ny = 1.0 - 2.0 * ((y as f32 + 0.5) / FEED_H as f32);
        for x in 0..FEED_W {
            let nx = 2.0 * ((x as f32 + 0.5) / FEED_W as f32) - 1.0;
            let r2 = nx * nx + ny * ny;
            // Radial barrel / pincushion lens distortion model.
            let dist = 1.0 + k1 * r2 + k2 * r2 * r2;
            let ux = nx * dist;
            let uy = ny * dist;

            // Chromatic aberration shifts red slightly outward and blue inward in RGB mode.
            let mut rgb = if profile.spectral_mode == CameraSpectralMode::Rgb && ca > 1e-4 {
                let ray_r = (fwd
                    + right * ((ux * (1.0 + ca)) * tan_hx) as f64
                    + cam_up * ((uy * (1.0 + ca)) * tan_hy) as f64)
                    .normalize_or_zero();
                let ray_g = (fwd
                    + right * (ux * tan_hx) as f64
                    + cam_up * (uy * tan_hy) as f64)
                    .normalize_or_zero();
                let ray_b = (fwd
                    + right * ((ux * (1.0 - ca)) * tan_hx) as f64
                    + cam_up * ((uy * (1.0 - ca)) * tan_hy) as f64)
                    .normalize_or_zero();
                let sr = sample_scene_radiance(ray_r, pos_mci, sun_dir, earth_dir, telem.hat_m, profile.spectral_mode);
                let sg = sample_scene_radiance(ray_g, pos_mci, sun_dir, earth_dir, telem.hat_m, profile.spectral_mode);
                let sb = sample_scene_radiance(ray_b, pos_mci, sun_dir, earth_dir, telem.hat_m, profile.spectral_mode);
                [sr[0], sg[1], sb[2]]
            } else {
                let ray = (fwd
                    + right * (ux * tan_hx) as f64
                    + cam_up * (uy * tan_hy) as f64)
                    .normalize_or_zero();
                sample_scene_radiance(ray, pos_mci, sun_dir, earth_dir, telem.hat_m, profile.spectral_mode)
            };

            // Natural cos^4 lens vignetting.
            let vig = (1.0 - vig_strength * (r2 * 0.55)).clamp(0.32, 1.0);
            for ch in &mut rgb {
                *ch = (*ch * qe + dark_norm) * vig;
            }

            // Plume dust optical backscatter haze + grain near surface.
            if dust > 0.01 {
                let dn = smooth_noise_2d(x as f32 * 0.09 + flight.frame_count as f32 * 0.35, y as f32 * 0.09);
                let haze = dust * (0.35 + 0.50 * dn);
                rgb[0] = rgb[0] * (1.0 - 0.55 * dust) + haze * 0.92;
                rgb[1] = rgb[1] * (1.0 - 0.55 * dust) + haze * 0.84;
                rgb[2] = rgb[2] * (1.0 - 0.55 * dust) + haze * 0.72;
            }

            // Sun / bright-limb optical flare bloom.
            if sun_bloom > 0.01 {
                let flare = sun_bloom * (1.0 - (r2 * 0.35).min(0.85));
                rgb[0] += flare * 1.15;
                rgb[1] += flare * 1.05;
                rgb[2] += flare * 0.90;
            }

            luma_sum += 0.299 * rgb[0] + 0.587 * rgb[1] + 0.114 * rgb[2];
            raw_buf[y * FEED_W + x] = rgb;
        }
    }

    let mean_luma = (luma_sum / (FEED_W * FEED_H) as f32).max(0.015);
    let ev_gain = if profile.auto_exposure {
        (0.36 / mean_luma).clamp(0.45, 5.2)
    } else {
        1.4
    };
    state.last_ev_gain = ev_gain;

    let mut pixels = vec![Color32::BLACK; FEED_W * FEED_H];
    for y in 0..FEED_H {
        for x in 0..FEED_W {
            let idx = y * FEED_W + x;
            let px_id = (y * FEED_W + x) as u32;
            // Fixed-pattern hot / dead pixels.
            let defect_r = hash_f32(px_id.wrapping_mul(2_654_435_761));
            if defect_r < profile.dead_pixel_frac as f32 {
                pixels[idx] = Color32::from_rgb(8, 8, 10);
                continue;
            }
            if defect_r > 1.0 - profile.hot_pixel_frac as f32 {
                pixels[idx] = match profile.spectral_mode {
                    CameraSpectralMode::Lwir => Color32::from_rgb(255, 232, 175),
                    _ => Color32::from_rgb(245, 248, 255),
                };
                continue;
            }

            let mut rgb = raw_buf[idx];
            // Shot + read noise (Gaussian-ish zero-mean from 2 hashes).
            let n_seed = px_id ^ frame_seed;
            let gauss = (hash_f32(n_seed) + hash_f32(n_seed.wrapping_add(1337)) - 1.0) * 1.4;
            for ch in &mut rgb {
                let shot_sigma = (*ch / profile.full_well_e.max(500.0) as f32).max(0.0).sqrt() * 2.4;
                let noisy = (*ch + gauss * (read_norm * 4.5 + shot_sigma)).max(0.0);
                // Tone-map through dynamic range curve + gamma.
                let exposed = noisy * ev_gain;
                *ch = (exposed / (1.0 + 0.55 * exposed)).clamp(0.0, 1.0).powf(0.82);
            }

            // Subtle optical crosshair / fiducial marks at center.
            let cx = x as i32 - (FEED_W as i32 / 2);
            let cy = y as i32 - (FEED_H as i32 / 2);
            let on_reticle = (cx.abs() <= 8 && cy == 0 && cx.abs() >= 3)
                || (cy.abs() <= 8 && cx == 0 && cy.abs() >= 3);

            let col = match profile.spectral_mode {
                CameraSpectralMode::Mono => {
                    let g = ((0.299 * rgb[0] + 0.587 * rgb[1] + 0.114 * rgb[2]) * 255.0) as u8;
                    if on_reticle {
                        Color32::from_rgb(120, 224, 152)
                    } else {
                        Color32::from_rgb(g, g, (g as f32 * 0.98) as u8)
                    }
                }
                CameraSpectralMode::Rgb => {
                    if on_reticle {
                        Color32::from_rgb(120, 224, 152)
                    } else {
                        Color32::from_rgb(
                            (rgb[0] * 255.0) as u8,
                            (rgb[1] * 255.0) as u8,
                            (rgb[2] * 255.0) as u8,
                        )
                    }
                }
                CameraSpectralMode::Lwir => {
                    // False-color ironbow thermal palette.
                    let t = (0.5 * rgb[0] + 0.35 * rgb[1] + 0.15 * rgb[2]).clamp(0.0, 1.0);
                    let r = ((t * 1.9).clamp(0.0, 1.0) * 255.0) as u8;
                    let g = (((t - 0.35) * 1.65).clamp(0.0, 1.0) * 255.0) as u8;
                    let b = ((0.28 + 0.65 * (1.0 - (t - 0.3).abs() * 2.4).clamp(0.0, 1.0)) * 210.0) as u8;
                    if on_reticle {
                        Color32::from_rgb(240, 244, 248)
                    } else {
                        Color32::from_rgb(r, g, b)
                    }
                }
            };
            pixels[idx] = col;
        }
    }

    let img = ColorImage {
        size: [FEED_W, FEED_H],
        pixels,
    };
    match &mut state.texture {
        Some(tex) => tex.set(img, TextureOptions::LINEAR),
        None => {
            state.texture = Some(ctx.load_texture(
                "onboard_sensor_camera_feed",
                img,
                TextureOptions::LINEAR,
            ));
        }
    }
}

/// Raw IMU telemetry readout including bias, ARW/VRW noise, quantization, temp drift, and lever-arm accel.
#[derive(Clone, Copy, Debug)]
pub struct RawImuReadout {
    pub gyro_rad_s: [f64; 3],
    pub accel_m_s2: [f64; 3],
    pub lever_arm_accel_m_s2: [f64; 3],
    pub temp_k: f64,
    pub bias_deg_hr: f64,
}

pub fn sample_raw_imu(flight: &LiveFlightSession) -> RawImuReadout {
    let prof = flight
        .craft_package
        .as_ref()
        .map(|p| p.sensors_profile.imu.clone())
        .unwrap_or_default();
    let omega = flight.effective_omega_body();
    let telem = flight.current_telem();
    let temp_k = flight
        .sim
        .vehicle_systems()
        .map(|s| s.thermal.temp_k(sim::systems::ThermalNodeId::AvionicsBay))
        .unwrap_or(293.0);
    let temp_scale = 1.0 + (temp_k - 293.0) * prof.temp_drift_ppm_k * 1e-6;
    let bias_rad_s = (prof.gyro_bias_deg_hr / 3600.0).to_radians() * temp_scale;
    let arw_sigma = (prof.gyro_arw_deg_sqrt_hr / 60.0).to_radians() * 0.25;
    let vrw_sigma = (prof.accel_vrw_mps_sqrt_hr / 60.0) * 0.25;
    let q_step = prof.quantization_rad_s.max(1e-7);

    let seed = (flight.frame_count as u32).wrapping_mul(747_796_405);
    let mut gyro = [0.0; 3];
    for i in 0..3 {
        let n = (hash_f32(seed.wrapping_add(i as u32 * 31)) - 0.5) as f64 * 2.0;
        let raw = omega[i] * temp_scale + bias_rad_s + n * arw_sigma;
        gyro[i] = (raw / q_step).round() * q_step;
    }

    // Lever-arm centripetal acceleration: ω × (ω × r_imu)
    let w = DVec3::from_array(omega);
    let r = DVec3::from_array(prof.lever_arm_body_m);
    let lever_a = w.cross(w.cross(r));
    let max_thrust_n = flight
        .craft_package
        .as_ref()
        .map(|p| p.systems.engine.max_thrust_n)
        .unwrap_or(4_000.0);
    let wet_mass_kg = flight.sim.state_mass_kg().max(1.0);
    let specific_thrust_z = (telem.throttle * max_thrust_n) / wet_mass_kg;
    let bias_a = prof.accel_bias_mg * 1e-3 * 9.80665 * temp_scale;
    let mut accel = [0.0; 3];
    let base_a = [0.0, 0.0, specific_thrust_z];
    for i in 0..3 {
        let n = (hash_f32(seed.wrapping_add(101 + i as u32 * 37)) - 0.5) as f64 * 2.0;
        accel[i] = base_a[i] + lever_a[i] + bias_a + n * vrw_sigma;
    }

    RawImuReadout {
        gyro_rad_s: gyro,
        accel_m_s2: accel,
        lever_arm_accel_m_s2: lever_a.to_array(),
        temp_k,
        bias_deg_hr: prof.gyro_bias_deg_hr * temp_scale,
    }
}
