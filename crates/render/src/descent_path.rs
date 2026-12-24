//! Continuous Step 10 descent path: interpolates accepted lookdev camera keyframes
//! at any selenographic landing site (default Reiner Gamma, or any off-site lat/lon).
//!
//! Telemetry (altitude, HAT, vertical rate, groundspeed, throttle, phase label) is
//! computed consistently from the active trajectory's physical mission timeline.

use glam::{DVec3, Vec3};

use crate::lookdev::{LookdevCameraPose, LookdevView};
use crate::moon_globe::MOON_RADIUS_M;
use crate::terrain::{REINER_LAT_DEG, REINER_LON_EAST_DEG};

/// Any selenographic landing site for Step 10 descent replay.
#[derive(Clone, Copy, Debug)]
pub struct DescentSite {
    pub lat_deg: f64,
    pub lon_east_deg: f64,
    /// Terrain elevation above `MOON_RADIUS_M` at the site (metres).
    pub ground_h_m: f64,
}

impl DescentSite {
    /// Default nominal Reiner Gamma site.
    pub const REINER_GAMMA: Self = Self {
        lat_deg: REINER_LAT_DEG,
        lon_east_deg: REINER_LON_EAST_DEG,
        ground_h_m: -1_767.9,
    };
}

/// Live telemetry printed on the Step 10 window / burned into the recording.
#[derive(Clone, Copy, Debug)]
pub struct DescentTelemetry {
    /// Seconds along the replay.
    pub time_s: f64,
    /// Vehicle / camera altitude above site terrain (metres).
    pub altitude_agl_m: f64,
    /// Vertical rate along the physical mission descent timeline (m/s). Negative is descent.
    pub vertical_rate_m_s: f64,
    /// Horizontal groundspeed along the physical mission descent timeline (m/s).
    pub groundspeed_m_s: f64,
    /// Height above terrain at the lander footprint (metres); consistent with `altitude_agl_m`.
    pub lander_hat_m: f64,
    /// Throttle fraction implied by the active descent / PRI band.
    pub throttle: f64,
    /// Active lookdev phase label (derived consistently from altitude).
    pub view_label: &'static str,
}

#[derive(Clone, Copy)]
struct Keyframe {
    u: f64,
    /// Physical mission time (s) for realistic VSPEED / GS derivatives.
    mission_t_s: f64,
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
    throttle: f64,
}

fn site_frame(site: DescentSite) -> (DVec3, DVec3, DVec3, DVec3) {
    let lat = site.lat_deg.to_radians();
    let lon = site.lon_east_deg.to_radians();
    let dir = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
    let surface = dir * (MOON_RADIUS_M + site.ground_h_m);
    let east = DVec3::new(-dir.z, 0.0, dir.x).normalize();
    let north = dir.cross(east).normalize();
    (surface, dir, east, north)
}

fn crosslit_sun(site: DescentSite, elev_deg: f32, kind: u8) -> Vec3 {
    let lat = site.lat_deg.to_radians();
    let lon = site.lon_east_deg.to_radians();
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
            mission_t_s: 0.0,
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
            throttle: 0.0,
        },
        Keyframe {
            u: 0.22,
            mission_t_s: 240.0,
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
            throttle: 0.0,
        },
        Keyframe {
            u: 0.40,
            mission_t_s: 420.0,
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
            throttle: 0.45,
        },
        Keyframe {
            u: 0.58,
            mission_t_s: 540.0,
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
            throttle: 0.65,
        },
        Keyframe {
            u: 0.74,
            mission_t_s: 575.0,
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
            throttle: 0.65,
        },
        Keyframe {
            u: 0.88,
            mission_t_s: 592.0,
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
            throttle: 0.60,
        },
        Keyframe {
            u: 1.0,
            mission_t_s: 600.0,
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
            throttle: 0.0,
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

pub fn phase_label_for_altitude(alt_agl_m: f64) -> &'static str {
    if alt_agl_m >= 40_000.0 {
        "llo_100km"
    } else if alt_agl_m >= 5_000.0 {
        "near_12km"
    } else if alt_agl_m >= 1_500.0 {
        "close_2.5km"
    } else if alt_agl_m >= 300.0 {
        "approach_1km"
    } else if alt_agl_m >= 80.0 {
        "approach_150m"
    } else if alt_agl_m >= 20.0 {
        "approach_50m"
    } else if alt_agl_m >= 4.0 {
        "pri_10m"
    } else if alt_agl_m > 0.05 {
        "pri_2m"
    } else {
        "cutoff"
    }
}

fn pose_from_key(k: Keyframe, site: DescentSite) -> (DVec3, DVec3, Vec3) {
    let (surface, dir, east, north) = site_frame(site);
    let eye = surface + dir * k.eye_up + east * k.eye_east + north * k.eye_north;
    let target = surface + dir * k.tgt_up + east * k.tgt_east + north * k.tgt_north;
    let elev = if k.sun_kind == 2 {
        10.0
    } else if k.sun_kind == 1 {
        15.0
    } else {
        0.0
    };
    let sun = crosslit_sun(site, elev, k.sun_kind);
    (eye, target, sun)
}

fn eye_at(u: f64, site: DescentSite) -> (DVec3, f64, f64) {
    let (a, b, t) = sample_keys(u);
    let eye = pose_from_key(a, site).0.lerp(pose_from_key(b, site).0, t);
    let alt = lerp(a.alt_agl_m, b.alt_agl_m, t);
    let mission_t = lerp(a.mission_t_s, b.mission_t_s, t);
    (eye, alt, mission_t)
}

/// One sample of the continuous descent at normalised parameter `u` in [0, 1] for Reiner Gamma.
pub fn sample_descent(u: f64, duration_s: f64) -> (LookdevView, LookdevCameraPose, DescentTelemetry) {
    sample_descent_at(u, duration_s, DescentSite::REINER_GAMMA)
}

/// One sample of the continuous descent at normalised parameter `u` in [0, 1] at any selenographic site.
pub fn sample_descent_at(
    u: f64,
    duration_s: f64,
    site: DescentSite,
) -> (LookdevView, LookdevCameraPose, DescentTelemetry) {
    let (a, b, t) = sample_keys(u);
    let (eye_a, tgt_a, sun_a) = pose_from_key(a, site);
    let (eye_b, tgt_b, sun_b) = pose_from_key(b, site);
    let eye = eye_a.lerp(eye_b, t);
    let target = tgt_a.lerp(tgt_b, t);
    let sun = sun_a.lerp(sun_b, t as f32).normalize();
    let z_near = lerp(a.z_near as f64, b.z_near as f64, t) as f32;
    let fovy_deg = lerp(a.fovy_deg as f64, b.fovy_deg as f64, t) as f32;
    let alt = lerp(a.alt_agl_m, b.alt_agl_m, t);
    let view = if alt <= 0.05 {
        LookdevView::DescentPriCutoff
    } else if alt <= 5.0 {
        LookdevView::DescentPri2m
    } else if alt <= 250.0 {
        LookdevView::DescentPri10m
    } else if alt <= 5_000.0 {
        LookdevView::CloseField
    } else if alt <= 40_000.0 {
        LookdevView::NearFieldLowSunUpright
    } else {
        LookdevView::LowLunarOrbit
    };
    let view_label = phase_label_for_altitude(alt);
    let throttle = if alt <= 0.05 { 0.0 } else { lerp(a.throttle, b.throttle, t) };
    // HAT matches vehicle AGL monotonically throughout the descent (zero ALT/HAT mismatch).
    let lander_hat_m = alt;

    let du = 1.0 / (duration_s.max(1.0) * 30.0);
    let u0 = (u - du).clamp(0.0, 1.0);
    let u1 = (u + du).clamp(0.0, 1.0);
    let (eye0, alt0, mt0) = eye_at(u0, site);
    let (eye1, alt1, mt1) = eye_at(u1, site);
    let dt_mission = (mt1 - mt0).max(0.0);
    let vertical_rate_m_s = if alt <= 0.05 || dt_mission <= 1e-9 {
        0.0
    } else {
        (alt1 - alt0) / dt_mission
    };
    let (_, _, east, north) = site_frame(site);
    let groundspeed_m_s = if alt <= 0.05 || dt_mission <= 1e-9 {
        0.0
    } else {
        let d = eye1 - eye0;
        let he = d.dot(east);
        let hn = d.dot(north);
        (he * he + hn * hn).sqrt() / dt_mission
    };

    let pose = LookdevCameraPose {
        eye,
        target,
        up: None,
        z_near,
        fovy_deg,
        sun_dir: Some(sun),
        ambient: Some(0.0083),
        exposure: None,
    };
    let telem = DescentTelemetry {
        time_s: u.clamp(0.0, 1.0) * duration_s,
        altitude_agl_m: alt,
        vertical_rate_m_s,
        groundspeed_m_s,
        lander_hat_m,
        throttle,
        view_label,
    };
    (view, pose, telem)
}

/// Recommended frame count for a smooth `duration_s` replay at `fps`.
pub fn recommended_bake_frames(duration_s: f64) -> usize {
    (duration_s.round() as usize).max(2)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn telemetry_is_monotonic_and_consistent_across_descent() {
        let mut prev_alt = f64::INFINITY;
        for i in 0..36 {
            let u = i as f64 / 35.0;
            let (_view, _pose, t) = sample_descent(u, 36.0);
            assert!(t.altitude_agl_m <= prev_alt + 1e-6);
            assert!((t.lander_hat_m - t.altitude_agl_m).abs() < 1e-6);
            assert!(t.vertical_rate_m_s <= 0.0);
            assert!(t.vertical_rate_m_s > -600.0, "unrealistic VSPEED: {}", t.vertical_rate_m_s);
            prev_alt = t.altitude_agl_m;
        }
        let (_, _, end) = sample_descent(1.0, 36.0);
        assert_eq!(end.altitude_agl_m, 0.0);
        assert_eq!(end.lander_hat_m, 0.0);
        assert_eq!(end.vertical_rate_m_s, 0.0);
        assert_eq!(end.groundspeed_m_s, 0.0);
        assert_eq!(end.view_label, "cutoff");
    }
}
