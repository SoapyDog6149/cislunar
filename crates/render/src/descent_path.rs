//! Continuous Step 10 descent path: interpolates accepted lookdev camera keyframes.
//!
//! Telemetry (altitude, vertical rate, throttle) is derived from this interpolated
//! path — not from the 6-DOF sim. Lander hover / PRI mode follows the nearest
//! lookdev view band so plume and pad shading stay on the accepted visual path.

use glam::{DVec3, Vec3};

use crate::lookdev::{LookdevCameraPose, LookdevView};
use crate::moon_globe::MOON_RADIUS_M;
use crate::terrain::{REINER_LAT_DEG, REINER_LON_EAST_DEG};

/// Live telemetry printed on the Step 10 window / burned into the recording.
#[derive(Clone, Copy, Debug)]
pub struct DescentTelemetry {
    /// Seconds along the replay.
    pub time_s: f64,
    /// Camera / vehicle AGL used for the path (metres).
    pub altitude_agl_m: f64,
    /// Vertical rate from the path derivative (m/s). Negative is descent.
    pub vertical_rate_m_s: f64,
    /// Horizontal speed of the camera eye along the path (m/s).
    pub groundspeed_m_s: f64,
    /// Lookdev lander hover / HAT for the active view band (metres).
    pub lander_hat_m: f64,
    /// Throttle fraction implied by the active PRI / pad band.
    pub throttle: f64,
    /// Active lookdev band name (for the overlay).
    pub view_label: &'static str,
}

#[derive(Clone, Copy)]
struct Keyframe {
    u: f64,
    alt_agl_m: f64,
    view: LookdevView,
    eye_up: f64,
    eye_east: f64,
    eye_north: f64,
    tgt_up: f64,
    tgt_east: f64,
    tgt_north: f64,
    z_near: f32,
    fovy_deg: f32,
    /// 0 = LLO key-light, 1 = 15° PRI cross-lit, 2 = 10° upright cross-lit.
    sun_kind: u8,
    site_radius_offset_m: f64,
    throttle: f64,
    lander_hat_m: f64,
    view_label: &'static str,
}

fn site_frame(site_radius_offset_m: f64) -> (DVec3, DVec3, DVec3, DVec3) {
    let lat = REINER_LAT_DEG.to_radians();
    let lon = REINER_LON_EAST_DEG.to_radians();
    let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
    let surface = dir * (MOON_RADIUS_M + site_radius_offset_m);
    let east = DVec3::new(-dir.z, 0.0, dir.x).normalize();
    let north = dir.cross(east).normalize();
    (surface, dir, east, north)
}

fn crosslit_sun(elev_deg: f32, kind: u8) -> Vec3 {
    let lat = REINER_LAT_DEG.to_radians();
    let lon = REINER_LON_EAST_DEG.to_radians();
    let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
    let east = DVec3::new(-dir.z, 0.0, dir.x).normalize();
    let north = dir.cross(east).normalize();
    let face = Vec3::new(dir.x as f32, dir.y as f32, dir.z as f32).normalize();
    let east_f = Vec3::new(east.x as f32, east.y as f32, east.z as f32).normalize();
    let north_f = Vec3::new(north.x as f32, north.y as f32, north.z as f32).normalize();
    match kind {
        2 => {
            let elev = elev_deg.to_radians();
            let side = (-east_f * 0.25 + north_f * 0.97).normalize();
            (face * elev.sin() + side * elev.cos()).normalize()
        }
        1 => {
            let elev = elev_deg.to_radians();
            let side = (-east_f * 8.0 + north_f * 16.0).normalize();
            (face * elev.sin() + side * elev.cos()).normalize()
        }
        _ => (face + Vec3::new(0.32, 0.20, -0.14)).normalize(),
    }
}

fn keyframes() -> [Keyframe; 7] {
    [
        Keyframe {
            u: 0.0,
            alt_agl_m: 100_000.0,
            view: LookdevView::LowLunarOrbit,
            eye_up: 100_000.0,
            eye_east: 80_000.0,
            eye_north: 12_000.0,
            tgt_up: 0.0,
            tgt_east: -2_000.0,
            tgt_north: 0.0,
            z_near: 800.0,
            fovy_deg: 42.0,
            sun_kind: 0,
            site_radius_offset_m: -1_765.0,
            throttle: 0.0,
            lander_hat_m: 0.0,
            view_label: "llo_100km",
        },
        Keyframe {
            u: 0.22,
            alt_agl_m: 12_000.0,
            view: LookdevView::NearFieldLowSunUpright,
            eye_up: 12_000.0,
            eye_east: 24_000.0,
            eye_north: 2_500.0,
            tgt_up: 0.0,
            tgt_east: -500.0,
            tgt_north: 0.0,
            z_near: 150.0,
            fovy_deg: 46.0,
            sun_kind: 2,
            site_radius_offset_m: -1_765.0,
            throttle: 0.0,
            lander_hat_m: 0.0,
            view_label: "near_12km",
        },
        Keyframe {
            u: 0.40,
            alt_agl_m: 2_500.0,
            view: LookdevView::CloseField,
            eye_up: 2_500.0,
            eye_east: 1_800.0,
            eye_north: 400.0,
            tgt_up: 0.0,
            tgt_east: 200.0,
            tgt_north: 0.0,
            z_near: 5.0,
            fovy_deg: 50.0,
            sun_kind: 0,
            site_radius_offset_m: -1_765.0,
            throttle: 0.0,
            lander_hat_m: 0.0,
            view_label: "close_2_5km",
        },
        Keyframe {
            u: 0.58,
            alt_agl_m: 50.0,
            view: LookdevView::DescentPri10m,
            eye_up: 28.0,
            eye_east: 55.0,
            eye_north: 28.0,
            tgt_up: 8.0,
            tgt_east: 0.0,
            tgt_north: 0.0,
            z_near: 0.6,
            fovy_deg: 42.0,
            sun_kind: 1,
            site_radius_offset_m: -1_767.9,
            throttle: 0.65,
            lander_hat_m: 10.0,
            view_label: "approach_50m",
        },
        Keyframe {
            u: 0.74,
            alt_agl_m: 10.0,
            view: LookdevView::DescentPri10m,
            eye_up: 8.5,
            eye_east: 25.0,
            eye_north: 12.0,
            tgt_up: 7.2,
            tgt_east: 0.0,
            tgt_north: 0.0,
            z_near: 0.45,
            fovy_deg: 42.0,
            sun_kind: 1,
            site_radius_offset_m: -1_767.9,
            throttle: 0.65,
            lander_hat_m: 10.0,
            view_label: "pri_10m",
        },
        Keyframe {
            u: 0.88,
            alt_agl_m: 2.0,
            view: LookdevView::DescentPri2m,
            eye_up: 4.2,
            eye_east: 17.5,
            eye_north: 8.5,
            tgt_up: 3.1,
            tgt_east: 0.0,
            tgt_north: 0.0,
            z_near: 0.35,
            fovy_deg: 42.0,
            sun_kind: 1,
            site_radius_offset_m: -1_767.9,
            throttle: 0.60,
            lander_hat_m: 2.0,
            view_label: "pri_2m",
        },
        Keyframe {
            u: 1.0,
            alt_agl_m: 0.0,
            view: LookdevView::DescentPriCutoff,
            eye_up: 4.2,
            eye_east: 17.5,
            eye_north: 8.5,
            tgt_up: 2.1,
            tgt_east: 0.0,
            tgt_north: 0.0,
            z_near: 0.35,
            fovy_deg: 42.0,
            sun_kind: 1,
            site_radius_offset_m: -1_767.9,
            throttle: 0.0,
            lander_hat_m: 0.0,
            view_label: "cutoff",
        },
    ]
}

fn lerp(a: f64, b: f64, t: f64) -> f64 {
    a + (b - a) * t
}

fn sample_keys(u: f64) -> (Keyframe, Keyframe, f64) {
    let keys = keyframes();
    let u = u.clamp(0.0, 1.0);
    for i in 0..keys.len() - 1 {
        if u <= keys[i + 1].u || i + 1 == keys.len() - 1 {
            let a = keys[i];
            let b = keys[i + 1];
            let span = (b.u - a.u).max(1e-9);
            let t = ((u - a.u) / span).clamp(0.0, 1.0);
            return (a, b, t);
        }
    }
    let last = keys[keys.len() - 1];
    (last, last, 0.0)
}

fn pose_from_key(k: Keyframe) -> (DVec3, DVec3, Vec3) {
    let (surface, dir, east, north) = site_frame(k.site_radius_offset_m);
    let eye = surface + dir * k.eye_up + east * k.eye_east + north * k.eye_north;
    let target = surface + dir * k.tgt_up + east * k.tgt_east + north * k.tgt_north;
    let elev = if k.sun_kind == 2 {
        10.0
    } else if k.sun_kind == 1 {
        15.0
    } else {
        0.0
    };
    let sun = crosslit_sun(elev, k.sun_kind);
    (eye, target, sun)
}

fn eye_at(u: f64) -> (DVec3, f64) {
    let (a, b, t) = sample_keys(u);
    let eye = pose_from_key(a).0.lerp(pose_from_key(b).0, t);
    let alt = lerp(a.alt_agl_m, b.alt_agl_m, t);
    (eye, alt)
}

/// One sample of the continuous descent at normalised parameter `u` in [0, 1].
pub fn sample_descent(u: f64, duration_s: f64) -> (LookdevView, LookdevCameraPose, DescentTelemetry) {
    let (a, b, t) = sample_keys(u);
    let (eye_a, tgt_a, sun_a) = pose_from_key(a);
    let (eye_b, tgt_b, sun_b) = pose_from_key(b);
    let eye = eye_a.lerp(eye_b, t);
    let target = tgt_a.lerp(tgt_b, t);
    let sun = sun_a.lerp(sun_b, t as f32).normalize();
    let z_near = lerp(a.z_near as f64, b.z_near as f64, t) as f32;
    let fovy_deg = lerp(a.fovy_deg as f64, b.fovy_deg as f64, t) as f32;
    let alt = lerp(a.alt_agl_m, b.alt_agl_m, t);
    let view = if t < 0.5 { a.view } else { b.view };
    let view_label = if t < 0.5 { a.view_label } else { b.view_label };
    let throttle = lerp(a.throttle, b.throttle, t);
    let lander_hat_m = lerp(a.lander_hat_m, b.lander_hat_m, t);

    let du = 1.0 / (duration_s.max(1.0) * 30.0);
    let u0 = (u - du).clamp(0.0, 1.0);
    let u1 = (u + du).clamp(0.0, 1.0);
    let (eye0, alt0) = eye_at(u0);
    let (eye1, alt1) = eye_at(u1);
    let dt = (u1 - u0) * duration_s;
    let vertical_rate_m_s = if dt > 1e-9 { (alt1 - alt0) / dt } else { 0.0 };
    let (_, _, east, north) = site_frame(a.site_radius_offset_m);
    let groundspeed_m_s = if dt > 1e-9 {
        let d = eye1 - eye0;
        let he = d.dot(east);
        let hn = d.dot(north);
        (he * he + hn * hn).sqrt() / dt
    } else {
        0.0
    };

    let pose = LookdevCameraPose {
        eye,
        target,
        z_near,
        fovy_deg,
        sun_dir: Some(sun),
        ambient: Some(0.0083),
        exposure: None,
    };
    let telem = DescentTelemetry {
        time_s: u * duration_s,
        altitude_agl_m: alt,
        vertical_rate_m_s,
        groundspeed_m_s,
        lander_hat_m,
        throttle,
        view_label,
    };
    (view, pose, telem)
}

/// Bake about one path-second per frame (clamped).
pub fn recommended_bake_frames(duration_s: f64) -> usize {
    duration_s.round().clamp(24.0, 72.0) as usize
}
