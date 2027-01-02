//! Phase 14b Stage 2: Earth-Proximity Physics Environment.
//!
//! Covers:
//! - WGS84 oblate ellipsoid (`a`, `f`, `b`, `e²`, `ω_E`) & `J2–J4` zonal Earth gravity
//! - Dynamic `f64` Earth–Moon–Sun n-body state with SOI handover hysteresis (`EARTH ↔ MOON`)
//! - US Standard Atmosphere 1976 (`0–86 km`) + smooth thermosphere (`86–1,000 km`, `F10.7`)
//! - Nozzle ambient backpressure (`F = F_vac - P_a * A_e`, overexpansion/flow-separation flag)
//! - Van Allen dipole `L`-shell radiation belts (inner proton + outer electron) -> `TID`/`SET`/`SEL`
//! - Earth land terrain vs. ocean splashdown (`ρ_w = 1,025 kg/m³`, buoyancy, slamming drag,
//!   Apollo Stable-I/II righting torque) with sub-stepped semi-implicit stability
//! - Fixed-capacity zero-alloc debris pool (`MAX_DEBRIS = 64`)
//!
//! All hot-path stepping functions perform zero heap allocations.

use serde::{Deserialize, Serialize};

use crate::ephemeris::{earth_orientation, moon_geocentric_ecliptic, sun_geocentric_ecliptic, JD_J2000};
use crate::nbody::{AU_M, EARTH_MU_M3_S2 as NBODY_EARTH_MU, SUN_MU_M3_S2};
use crate::constants::{G0_M_S2, MOON_MU_M3_S2};

// ---------------------------------------------------------------------------
// WGS84 & Earth Gravitational Constants
// ---------------------------------------------------------------------------

pub const WGS84_A_M: f64 = 6_378_137.0;
pub const WGS84_F: f64 = 1.0 / 298.257_223_563;
pub const WGS84_B_M: f64 = WGS84_A_M * (1.0 - WGS84_F);
pub const WGS84_E2: f64 = 2.0 * WGS84_F - WGS84_F * WGS84_F;
pub const EARTH_OMEGA_RAD_S: f64 = 7.292_115e-5;
pub const EARTH_MU_M3_S2: f64 = NBODY_EARTH_MU; // 3.986_004_418e14
pub const EARTH_J2: f64 = 1.082_626_68e-3;
pub const EARTH_J3: f64 = -2.532_656_48e-6;
pub const EARTH_J4: f64 = -1.619_621_59e-6;

/// Standard Apollo lunar-return Entry Interface altitude (400,000 ft = 121.92 km).
pub const EARTH_EI_ALT_M: f64 = 121_920.0;
/// Earth–Moon Laplace SOI handover hysteresis thresholds (m).
pub const SOI_EARTH_TO_MOON_M: f64 = 64_000_000.0;
pub const SOI_MOON_TO_EARTH_M: f64 = 68_500_000.0;
/// Mean seawater density (kg/m³).
pub const SEAWATER_RHO_KG_M3: f64 = 1_025.0;
/// Universal gas constant (J/(mol·K)) and dry-air molar mass (kg/mol).
const R_GAS_AIR: f64 = 287.052_87;
const GAMMA_AIR: f64 = 1.4;
const DEG: f64 = core::f64::consts::PI / 180.0;

/// Active primary gravitational body for `f64` cislunar propagation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum PrimaryBody {
    Earth,
    Moon,
}

impl PrimaryBody {
    pub const fn label(self) -> &'static str {
        match self {
            PrimaryBody::Earth => "EARTH",
            PrimaryBody::Moon => "MOON",
        }
    }
}

// ---------------------------------------------------------------------------
// Small Stack-Only Vector Helpers
// ---------------------------------------------------------------------------

#[inline]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn norm3(a: [f64; 3]) -> f64 {
    dot3(a, a).sqrt()
}

#[inline]
fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
fn scale3(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

#[inline]
fn quat_norm(q: [f64; 4]) -> [f64; 4] {
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if n < 1e-12 || !n.is_finite() {
        [1.0, 0.0, 0.0, 0.0]
    } else {
        [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
    }
}

#[inline]
fn quat_rot(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let u = [q[1], q[2], q[3]];
    let s = q[0];
    let uv = cross3(u, v);
    let uuv = cross3(u, uv);
    [
        v[0] + 2.0 * (s * uv[0] + uuv[0]),
        v[1] + 2.0 * (s * uv[1] + uuv[1]),
        v[2] + 2.0 * (s * uv[2] + uuv[2]),
    ]
}

// ---------------------------------------------------------------------------
// WGS84 Coordinates & Frame Transforms (ECI J2000 <-> ECEF)
// ---------------------------------------------------------------------------

/// Geodetic (latitude rad, longitude east rad, altitude m above WGS84 ellipsoid) -> ECEF (m).
#[inline]
pub fn geodetic_to_ecef(lat_rad: f64, lon_rad: f64, alt_m: f64) -> [f64; 3] {
    let (sl, cl) = lat_rad.sin_cos();
    let (so, co) = lon_rad.sin_cos();
    let n = WGS84_A_M / (1.0 - WGS84_E2 * sl * sl).sqrt();
    [
        (n + alt_m) * cl * co,
        (n + alt_m) * cl * so,
        (n * (1.0 - WGS84_E2) + alt_m) * sl,
    ]
}

/// ECEF (m) -> WGS84 geodetic `(lat_rad, lon_rad, alt_m)` via Bowring + 3 Newton refinements.
pub fn ecef_to_geodetic(r_ecef: [f64; 3]) -> (f64, f64, f64) {
    let x = r_ecef[0];
    let y = r_ecef[1];
    let z = r_ecef[2];
    let p = (x * x + y * y).sqrt();
    let lon = y.atan2(x);
    if p < 1e-6 {
        let lat = if z >= 0.0 {
            core::f64::consts::FRAC_PI_2
        } else {
            -core::f64::consts::FRAC_PI_2
        };
        return (lat, lon, z.abs() - WGS84_B_M);
    }
    let ep2 = (WGS84_A_M * WGS84_A_M - WGS84_B_M * WGS84_B_M) / (WGS84_B_M * WGS84_B_M);
    let theta = (z * WGS84_A_M).atan2(p * WGS84_B_M);
    let (st, ct) = theta.sin_cos();
    let mut lat = (z + ep2 * WGS84_B_M * st * st * st)
        .atan2(p - WGS84_E2 * WGS84_A_M * ct * ct * ct);
    for _ in 0..4 {
        let sl = lat.sin();
        let n = WGS84_A_M / (1.0 - WGS84_E2 * sl * sl).sqrt();
        lat = (z + WGS84_E2 * n * sl).atan2(p);
    }
    let sl = lat.sin();
    let n = WGS84_A_M / (1.0 - WGS84_E2 * sl * sl).sqrt();
    let alt = if lat.abs() > 1.4 {
        z / sl - n * (1.0 - WGS84_E2)
    } else {
        p / lat.cos() - n
    };
    (lat, lon, alt)
}

/// Outward WGS84 geodetic surface normal at `(lat_rad, lon_rad)` in ECEF.
#[inline]
pub fn wgs84_up_ecef(lat_rad: f64, lon_rad: f64) -> [f64; 3] {
    let (sl, cl) = lat_rad.sin_cos();
    let (so, co) = lon_rad.sin_cos();
    [cl * co, cl * so, sl]
}

/// Compute Earth inertial->ECEF rotation angle (sidereal prime meridian W, rad) at `jd_utc`.
#[inline]
pub fn earth_sidereal_angle_rad(jd_utc: f64) -> f64 {
    earth_orientation(jd_utc).prime_meridian_deg.rem_euclid(360.0) * DEG
}

/// Rotate an ECI J2000 vector into rotating WGS84 ECEF at `jd_utc`.
#[inline]
pub fn eci_to_ecef(v_eci: [f64; 3], jd_utc: f64) -> [f64; 3] {
    let w = earth_sidereal_angle_rad(jd_utc);
    let (sw, cw) = w.sin_cos();
    [
        cw * v_eci[0] + sw * v_eci[1],
        -sw * v_eci[0] + cw * v_eci[1],
        v_eci[2],
    ]
}

/// Rotate a WGS84 ECEF vector into ECI J2000 at `jd_utc`.
#[inline]
pub fn ecef_to_eci(v_ecef: [f64; 3], jd_utc: f64) -> [f64; 3] {
    let w = earth_sidereal_angle_rad(jd_utc);
    let (sw, cw) = w.sin_cos();
    [
        cw * v_ecef[0] - sw * v_ecef[1],
        sw * v_ecef[0] + cw * v_ecef[1],
        v_ecef[2],
    ]
}

/// Atmosphere-relative velocity (co-rotating with Earth) in ECI (m/s).
#[inline]
pub fn earth_atmo_rel_vel_eci(r_eci: [f64; 3], v_eci: [f64; 3]) -> [f64; 3] {
    // v_atmo = omega_E x r_eci = [-omega*y, +omega*x, 0]
    let v_atmo = [-EARTH_OMEGA_RAD_S * r_eci[1], EARTH_OMEGA_RAD_S * r_eci[0], 0.0];
    sub3(v_eci, v_atmo)
}

// ---------------------------------------------------------------------------
// Earth J2–J4 Zonal Gravity & Moon/Sun ECI Ephemeris
// ---------------------------------------------------------------------------

/// Geocentric Earth gravitational acceleration in ECI J2000 (m/s²) with optional `J2–J4`.
#[inline]
pub fn earth_gravity_eci(r_eci: [f64; 3], include_j2_j4: bool) -> [f64; 3] {
    let x = r_eci[0];
    let y = r_eci[1];
    let z = r_eci[2];
    let r2 = x * x + y * y + z * z;
    if r2 < 1.0 {
        return [0.0; 3];
    }
    let r = r2.sqrt();
    let inv_r3 = 1.0 / (r2 * r);
    let mu_r3 = -EARTH_MU_M3_S2 * inv_r3;
    let mut ax = mu_r3 * x;
    let mut ay = mu_r3 * y;
    let mut az = mu_r3 * z;

    if include_j2_j4 {
        let re_r = WGS84_A_M / r;
        let re_r2 = re_r * re_r;
        let z_r = z / r;
        let z_r2 = z_r * z_r;
        let z_r4 = z_r2 * z_r2;

        // J2 zonal term
        let c2 = 1.5 * EARTH_J2 * mu_r3 * re_r2;
        let f2_xy = 1.0 - 5.0 * z_r2;
        let f2_z = 3.0 - 5.0 * z_r2;
        ax += c2 * x * f2_xy;
        ay += c2 * y * f2_xy;
        az += c2 * z * f2_z;

        // J3 zonal term
        let c3 = 2.5 * EARTH_J3 * EARTH_MU_M3_S2 * re_r2 * re_r / (r2 * r2);
        let f3_xy = (3.0 - 7.0 * z_r2) * z_r;
        ax -= c3 * x * f3_xy;
        ay -= c3 * y * f3_xy;
        let f3_z = 6.0 * z_r2 - 7.0 * z_r4 - 0.6;
        az -= c3 * r * f3_z;

        // J4 zonal term
        let c4 = -0.625 * EARTH_J4 * EARTH_MU_M3_S2 * re_r2 * re_r2 / (r2 * r2 * r);
        let f4_xy = 3.0 - 42.0 * z_r2 + 63.0 * z_r4;
        let f4_z = 15.0 - 70.0 * z_r2 + 63.0 * z_r4;
        ax += c4 * x * f4_xy;
        ay += c4 * y * f4_xy;
        az += c4 * z * f4_z;
    }

    [ax, ay, az]
}

/// Moon geocentric position in ECI J2000 (m) from Meeus ch. 47.
pub fn moon_pos_eci(jd_utc: f64) -> [f64; 3] {
    let t = (jd_utc - JD_J2000) / 36_525.0;
    let eps = (23.439_291_1 - 0.013_004_2 * t) * DEG;
    let (lon_deg, lat_deg, dist_km) = moon_geocentric_ecliptic(jd_utc);
    let (sl, cl) = (lon_deg * DEG).sin_cos();
    let (sb, cb) = (lat_deg * DEG).sin_cos();
    let d_m = dist_km * 1_000.0;
    let xe = d_m * cb * cl;
    let ye = d_m * cb * sl;
    let ze = d_m * sb;
    let (se, ce) = eps.sin_cos();
    [xe, ye * ce - ze * se, ye * se + ze * ce]
}

/// Moon geocentric position (m) and velocity (m/s) in ECI J2000 via symmetric 30 s central diff.
pub fn moon_state_eci(jd_utc: f64) -> ([f64; 3], [f64; 3]) {
    let r = moon_pos_eci(jd_utc);
    let dt_s = 30.0;
    let dt_jd = dt_s / 86_400.0;
    let rp = moon_pos_eci(jd_utc + dt_jd);
    let rm = moon_pos_eci(jd_utc - dt_jd);
    let v = scale3(sub3(rp, rm), 0.5 / dt_s);
    (r, v)
}

/// Sun geocentric position (m) in ECI J2000.
pub fn sun_pos_eci(jd_utc: f64) -> [f64; 3] {
    let t = (jd_utc - JD_J2000) / 36_525.0;
    let eps = (23.439_291_1 - 0.013_004_2 * t) * DEG;
    let (lon_deg, dist_au) = sun_geocentric_ecliptic(jd_utc);
    let (sl, cl) = (lon_deg * DEG).sin_cos();
    let d_m = dist_au * AU_M;
    let xe = d_m * cl;
    let ye = d_m * sl;
    let (se, ce) = eps.sin_cos();
    [xe, ye * ce, ye * se]
}

/// Third-body tidal acceleration: `mu * ((r3 - r)/|r3 - r|^3 - r3/|r3|^3)`.
#[inline]
fn tidal_accel(r: [f64; 3], r3: [f64; 3], mu3: f64) -> [f64; 3] {
    let d = sub3(r3, r);
    let d2 = dot3(d, d);
    let r3_2 = dot3(r3, r3);
    if d2 < 1.0 || r3_2 < 1.0 {
        return [0.0; 3];
    }
    let inv_d3 = 1.0 / (d2 * d2.sqrt());
    let inv_r3_3 = 1.0 / (r3_2 * r3_2.sqrt());
    [
        mu3 * (d[0] * inv_d3 - r3[0] * inv_r3_3),
        mu3 * (d[1] * inv_d3 - r3[1] * inv_r3_3),
        mu3 * (d[2] * inv_d3 - r3[2] * inv_r3_3),
    ]
}

// ---------------------------------------------------------------------------
// Dynamic Cislunar N-Body State & SOI Handover Hysteresis
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct CislunarState {
    pub primary: PrimaryBody,
    /// Position in active primary inertial frame (ECI if `Earth`, MCI if `Moon`), m.
    pub pos_m: [f64; 3],
    /// Velocity in active primary inertial frame, m/s.
    pub vel_mps: [f64; 3],
    /// Current Julian date UTC.
    pub jd_utc: f64,
    /// Elapsed simulation time (s).
    pub t_s: f64,
}

impl CislunarState {
    pub fn pos_vel_eci(&self) -> ([f64; 3], [f64; 3]) {
        match self.primary {
            PrimaryBody::Earth => (self.pos_m, self.vel_mps),
            PrimaryBody::Moon => {
                let (rm, vm) = moon_state_eci(self.jd_utc);
                (add3(self.pos_m, rm), add3(self.vel_mps, vm))
            }
        }
    }

    pub fn pos_vel_mci(&self) -> ([f64; 3], [f64; 3]) {
        match self.primary {
            PrimaryBody::Moon => (self.pos_m, self.vel_mps),
            PrimaryBody::Earth => {
                let (rm, vm) = moon_state_eci(self.jd_utc);
                (sub3(self.pos_m, rm), sub3(self.vel_mps, vm))
            }
        }
    }

    /// Distance from Moon center (m).
    pub fn moon_dist_m(&self) -> f64 {
        match self.primary {
            PrimaryBody::Moon => norm3(self.pos_m),
            PrimaryBody::Earth => norm3(sub3(self.pos_m, moon_pos_eci(self.jd_utc))),
        }
    }

    /// Distance from Earth center (m).
    pub fn earth_dist_m(&self) -> f64 {
        match self.primary {
            PrimaryBody::Earth => norm3(self.pos_m),
            PrimaryBody::Moon => norm3(add3(self.pos_m, moon_pos_eci(self.jd_utc))),
        }
    }

    /// WGS84 geodetic `(lat_rad, lon_rad, alt_m)` above Earth ellipsoid.
    pub fn earth_geodetic(&self) -> (f64, f64, f64) {
        let (r_eci, _) = self.pos_vel_eci();
        let r_ecef = eci_to_ecef(r_eci, self.jd_utc);
        ecef_to_geodetic(r_ecef)
    }

    /// Camera-relative `f32` offset from `eye_m` in the active primary frame.
    #[inline]
    pub fn camera_rel_f32(&self, eye_m: [f64; 3]) -> [f32; 3] {
        [
            (self.pos_m[0] - eye_m[0]) as f32,
            (self.pos_m[1] - eye_m[1]) as f32,
            (self.pos_m[2] - eye_m[2]) as f32,
        ]
    }

    /// Check Laplace SOI hysteresis (`64,000 km` -> Moon, `68,500 km` -> Earth).
    /// Returns `Some((old, new))` if a handover occurred.
    pub fn check_soi_handover(&mut self) -> Option<(PrimaryBody, PrimaryBody)> {
        let r_moon = self.moon_dist_m();
        match self.primary {
            PrimaryBody::Earth if r_moon < SOI_EARTH_TO_MOON_M => {
                let (rm, vm) = moon_state_eci(self.jd_utc);
                self.pos_m = sub3(self.pos_m, rm);
                self.vel_mps = sub3(self.vel_mps, vm);
                self.primary = PrimaryBody::Moon;
                Some((PrimaryBody::Earth, PrimaryBody::Moon))
            }
            PrimaryBody::Moon if r_moon > SOI_MOON_TO_EARTH_M => {
                let (rm, vm) = moon_state_eci(self.jd_utc);
                self.pos_m = add3(self.pos_m, rm);
                self.vel_mps = add3(self.vel_mps, vm);
                self.primary = PrimaryBody::Earth;
                Some((PrimaryBody::Moon, PrimaryBody::Earth))
            }
            _ => None,
        }
    }
}

/// Gravitational n-body acceleration (Earth `J2–J4` + Moon + Sun) in the active primary frame.
pub fn cislunar_gravity_accel(primary: PrimaryBody, pos_m: [f64; 3], jd_utc: f64) -> [f64; 3] {
    let r_moon_eci = moon_pos_eci(jd_utc);
    let r_sun_eci = sun_pos_eci(jd_utc);
    match primary {
        PrimaryBody::Earth => {
            let a_e = earth_gravity_eci(pos_m, true);
            let a_m = tidal_accel(pos_m, r_moon_eci, MOON_MU_M3_S2);
            let a_s = tidal_accel(pos_m, r_sun_eci, SUN_MU_M3_S2);
            add3(add3(a_e, a_m), a_s)
        }
        PrimaryBody::Moon => {
            let r2 = dot3(pos_m, pos_m);
            let r = r2.sqrt().max(1.0);
            let a_m = scale3(pos_m, -MOON_MU_M3_S2 / (r2 * r));
            let r_earth_mci = scale3(r_moon_eci, -1.0);
            let r_sun_mci = sub3(r_sun_eci, r_moon_eci);
            let a_e = tidal_accel(pos_m, r_earth_mci, EARTH_MU_M3_S2);
            let a_s = tidal_accel(pos_m, r_sun_mci, SUN_MU_M3_S2);
            add3(add3(a_m, a_e), a_s)
        }
    }
}

/// Single RK4 step in the active primary frame with zero allocations and SOI handover check.
pub fn step_cislunar_rk4(
    state: &mut CislunarState,
    dt_s: f64,
    accel_ext_mps2: [f64; 3],
) -> Option<(PrimaryBody, PrimaryBody)> {
    let jd0 = state.jd_utc;
    let r0 = state.pos_m;
    let v0 = state.vel_mps;
    let p = state.primary;
    let inv_day = 1.0 / 86_400.0;

    let k1_r = v0;
    let k1_v = add3(cislunar_gravity_accel(p, r0, jd0), accel_ext_mps2);

    let r2 = add3(r0, scale3(k1_r, 0.5 * dt_s));
    let v2 = add3(v0, scale3(k1_v, 0.5 * dt_s));
    let jd_mid = jd0 + 0.5 * dt_s * inv_day;
    let k2_r = v2;
    let k2_v = add3(cislunar_gravity_accel(p, r2, jd_mid), accel_ext_mps2);

    let r3 = add3(r0, scale3(k2_r, 0.5 * dt_s));
    let v3 = add3(v0, scale3(k2_v, 0.5 * dt_s));
    let k3_r = v3;
    let k3_v = add3(cislunar_gravity_accel(p, r3, jd_mid), accel_ext_mps2);

    let r4 = add3(r0, scale3(k3_r, dt_s));
    let v4 = add3(v0, scale3(k3_v, dt_s));
    let jd1 = jd0 + dt_s * inv_day;
    let k4_r = v4;
    let k4_v = add3(cislunar_gravity_accel(p, r4, jd1), accel_ext_mps2);

    for i in 0..3 {
        state.pos_m[i] = r0[i] + (dt_s / 6.0) * (k1_r[i] + 2.0 * k2_r[i] + 2.0 * k3_r[i] + k4_r[i]);
        state.vel_mps[i] = v0[i] + (dt_s / 6.0) * (k1_v[i] + 2.0 * k2_v[i] + 2.0 * k3_v[i] + k4_v[i]);
    }
    state.jd_utc = jd1;
    state.t_s += dt_s;
    state.check_soi_handover()
}

// ---------------------------------------------------------------------------
// US Standard Atmosphere 1976 (0–86 km) + Smooth Thermosphere (86–1,000 km)
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct AtmoSample {
    pub alt_m: f64,
    pub rho_kg_m3: f64,
    pub pressure_pa: f64,
    pub temp_k: f64,
    pub speed_of_sound_mps: f64,
    pub mean_free_path_m: f64,
    pub mach: f64,
    pub q_dyn_pa: f64,
    pub knudsen: f64,
}

// US76 geopotential base altitudes (m), temperatures (K), lapse rates (K/m), pressures (Pa)
const US76_H_M: [f64; 8] = [
    0.0, 11_000.0, 20_000.0, 32_000.0, 47_000.0, 51_000.0, 71_000.0, 84_852.0,
];
const US76_T_K: [f64; 7] = [288.15, 216.65, 216.65, 228.65, 270.65, 270.65, 214.65];
const US76_L_K_M: [f64; 7] = [-0.0065, 0.0, 0.0010, 0.0028, 0.0, -0.0028, -0.0020];
const US76_P_PA: [f64; 7] = [
    101_325.0,
    22_632.063_973,
    5_474.888_669,
    868.018_684,
    110.906_305,
    66.938_873,
    3.956_420,
];

/// Evaluate US Standard Atmosphere 1976 (`0–86 km`) + smooth thermosphere (`86–1,000 km`).
/// Zero heap allocations.
pub fn sample_earth_atmosphere(
    alt_m: f64,
    rel_speed_mps: f64,
    char_len_m: f64,
    f107: f64,
) -> AtmoSample {
    let z = alt_m.max(0.0);
    if z > 1_000_000.0 {
        return AtmoSample {
            alt_m,
            rho_kg_m3: 0.0,
            pressure_pa: 0.0,
            temp_k: 1_000.0,
            speed_of_sound_mps: 300.0,
            mean_free_path_m: 1e12,
            mach: 0.0,
            q_dyn_pa: 0.0,
            knudsen: 1e12,
        };
    }

    let r0 = 6_356_766.0;
    let h_gp = (r0 * z) / (r0 + z); // geopotential altitude (m)

    let (temp_k, pressure_pa, rho_kg_m3) = if h_gp <= 84_852.0 {
        let mut idx = 6usize;
        for i in 0..7 {
            if h_gp < US76_H_M[i + 1] {
                idx = i;
                break;
            }
        }
        let dh = h_gp - US76_H_M[idx];
        let tb = US76_T_K[idx];
        let lb = US76_L_K_M[idx];
        let pb = US76_P_PA[idx];
        let t = tb + lb * dh;
        let p = if lb.abs() < 1e-12 {
            pb * (-G0_M_S2 * dh / (R_GAS_AIR * tb)).exp()
        } else {
            pb * (t / tb).powf(-G0_M_S2 / (R_GAS_AIR * lb))
        };
        let rho = p / (R_GAS_AIR * t);
        (t, p, rho)
    } else {
        // Smooth thermosphere extension anchored at US76 86 km geometric boundary
        // (T_86 ≈ 186.87 K, p_86 ≈ 0.3734 Pa, rho_86 ≈ 6.958e-6 kg/m³).
        let z_km = (z * 1e-3).max(86.0);
        let t_inf = (750.0 + 2.2 * (f107 - 70.0)).clamp(650.0, 1_600.0);
        let t_86 = 186.8673;
        let p_86 = 0.373_38;
        let rho_86 = 6.957_88e-6;
        let t = t_inf - (t_inf - t_86) * (-0.0125 * (z_km - 86.0)).exp();
        // Monotonic piecewise exponential matching US76/NRLMSISE-00 magnitude
        // from 86 km (6.96e-6) -> 120 km (~2.2e-8) -> 200 km (~2.6e-10) -> 400 km (~3.2e-12).
        let dz = z_km - 86.0;
        let t_scale = (1_000.0 / t_inf).clamp(0.65, 1.45);
        let ln_decay = (0.170 * dz.min(34.0)
            + 0.055 * (dz - 34.0).clamp(0.0, 80.0)
            + 0.022 * (dz - 114.0).clamp(0.0, 200.0)
            + 0.012 * (dz - 314.0).max(0.0))
            * (0.85 + 0.15 * t_scale);
        let rho = rho_86 * (-ln_decay).exp();
        // Smooth blend at high thermosphere for lighter atomic oxygen / helium species
        let m_eff = 28.964 - 12.964 * (1.0 - (-dz / 140.0).exp());
        let p = (rho * (8_314.462_618 / m_eff) * t).max(1e-18).min(p_86);
        (t, p, rho)
    };

    let a_sound = (GAMMA_AIR * R_GAS_AIR * temp_k.max(1.0)).sqrt();
    let mach = rel_speed_mps.abs() / a_sound;
    let q_dyn = 0.5 * rho_kg_m3 * rel_speed_mps * rel_speed_mps;
    // Mean free path λ = 1 / (sqrt(2) * π * d² * n), d ≈ 3.7e-10 m for air
    let m_mol = 4.8096e-26; // kg/molecule (28.964 g/mol)
    let n_dens = rho_kg_m3 / m_mol;
    let mfp = if n_dens > 1e-12 {
        1.0 / (core::f64::consts::SQRT_2 * core::f64::consts::PI * (3.7e-10_f64).powi(2) * n_dens)
    } else {
        1e12
    };
    let kn = mfp / char_len_m.max(0.05);

    AtmoSample {
        alt_m,
        rho_kg_m3,
        pressure_pa,
        temp_k,
        speed_of_sound_mps: a_sound,
        mean_free_path_m: mfp,
        mach,
        q_dyn_pa: q_dyn,
        knudsen: kn,
    }
}

// ---------------------------------------------------------------------------
// Nozzle Ambient Backpressure
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct NozzleBackpressureResult {
    pub thrust_n: f64,
    pub isp_eff_s: f64,
    pub pe_over_pa: f64,
    pub flow_separation_warn: bool,
}

/// Compute net nozzle thrust with ambient backpressure: `F = F_vac - P_a * A_e`.
/// Strictly exact `F = F_vac` in lunar vacuum (`p_ambient_pa == 0.0`).
#[inline]
pub fn nozzle_thrust_with_backpressure(
    f_vac_n: f64,
    isp_vac_s: f64,
    p_ambient_pa: f64,
    exit_area_m2: f64,
    p_exit_pa: f64,
) -> NozzleBackpressureResult {
    if p_ambient_pa <= 0.0 {
        return NozzleBackpressureResult {
            thrust_n: f_vac_n,
            isp_eff_s: isp_vac_s,
            pe_over_pa: f64::INFINITY,
            flow_separation_warn: false,
        };
    }
    let thrust_n = (f_vac_n - p_ambient_pa * exit_area_m2.max(0.0)).max(0.0);
    let frac = if f_vac_n > 1e-6 { thrust_n / f_vac_n } else { 0.0 };
    let pe_over_pa = p_exit_pa / p_ambient_pa;
    NozzleBackpressureResult {
        thrust_n,
        isp_eff_s: isp_vac_s * frac,
        pe_over_pa,
        flow_separation_warn: pe_over_pa < 0.35,
    }
}

// ---------------------------------------------------------------------------
// Van Allen Radiation Belts (Dipole McIlwain L-Shell)
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct VanAllenSample {
    pub l_shell: f64,
    pub mag_lat_rad: f64,
    pub proton_flux_cm2_s: f64,
    pub electron_flux_cm2_s: f64,
    pub tid_krad_per_day: f64,
    pub set_rate_mult: f64,
    pub sel_rate_mult: f64,
}

/// Evaluate dipole Van Allen inner proton (`L ≈ 1.2–2.5`) and outer electron (`L ≈ 3.0–7.0`) belts.
/// Zero heap allocations.
pub fn sample_van_allen_belts(r_ecef_m: [f64; 3]) -> VanAllenSample {
    let r = norm3(r_ecef_m).max(WGS84_A_M);
    let r_re = r / WGS84_A_M;
    // Approximate geomagnetic dipole axis tilted 10.8° toward 72° W
    let tilt = 10.8 * DEG;
    let lon_m = -72.0 * DEG;
    let m_hat = [tilt.sin() * lon_m.cos(), tilt.sin() * lon_m.sin(), tilt.cos()];
    let sin_lam = (dot3(r_ecef_m, m_hat) / r).clamp(-1.0, 1.0);
    let mag_lat_rad = sin_lam.asin();
    let cos2 = (1.0 - sin_lam * sin_lam).max(0.02);
    let l_shell = (r_re / cos2).clamp(1.0, 20.0);

    // Equatorially trapped intensity modulated by cos^4(mag_lat) and atmospheric loss below ~450 km
    let alt_m = r - WGS84_A_M;
    let atmo_cut = ((alt_m - 180_000.0) / 320_000.0).clamp(0.0, 1.0);
    let trap_env = atmo_cut * atmo_cut;
    let lat_env = cos2 * cos2;
    let inner_p = (-(l_shell - 1.55).powi(2) / (2.0 * 0.22_f64.powi(2))).exp() * lat_env * trap_env;
    let outer_e = (-(l_shell - 4.40).powi(2) / (2.0 * 0.92_f64.powi(2))).exp() * lat_env * trap_env;

    let proton_flux = if r_re < 3.2 { inner_p * 1.2e5 } else { 0.0 };
    let electron_flux = outer_e * 3.5e6;

    // Realistic spacecraft Al-shielded dose rate (peaking ~15 krad/day in heart of inner belt)
    let tid_krad_per_day = inner_p * 18.0 + outer_e * 4.5 + 0.004;
    let set_rate_mult = 1.0 + inner_p * 85.0 + outer_e * 18.0;
    let sel_rate_mult = 1.0 + inner_p * 42.0 + outer_e * 6.0;

    VanAllenSample {
        l_shell,
        mag_lat_rad,
        proton_flux_cm2_s: proton_flux,
        electron_flux_cm2_s: electron_flux,
        tid_krad_per_day,
        set_rate_mult,
        sel_rate_mult,
    }
}

// ---------------------------------------------------------------------------
// Earth Land Terrain & Ocean Splashdown Contact Solver
// ---------------------------------------------------------------------------

pub trait EarthTerrainProvider {
    /// Terrain height above WGS84 sea level (`h > 0` land, `h ≤ 0` ocean bathymetry), m.
    fn height_m(&self, lat_rad: f64, lon_rad: f64) -> f64;
}

/// Deterministic zero-alloc analytic Earth elevation provider with exact regional patch overrides
/// for KSC `LC-39A`, Pacific splashdown ocean, and Rocky Mountains.
#[derive(Clone, Copy, Debug, Default)]
pub struct AnalyticEarthTerrain;

impl EarthTerrainProvider for AnalyticEarthTerrain {
    fn height_m(&self, lat_rad: f64, lon_rad: f64) -> f64 {
        let lat_d = lat_rad.to_degrees();
        let lon_d = lon_rad.to_degrees();

        // Regional patch 1: Cape Canaveral / KSC LC-39A (28.608° N, -80.604° E)
        if (lat_d - 28.608).abs() < 0.35 && (lon_d + 80.604).abs() < 0.35 {
            let d = ((lat_d - 28.608).powi(2) + (lon_d + 80.604).powi(2)).sqrt();
            return if d < 0.05 { 4.8 } else { (4.5 - 12.0 * d).max(-2.0) };
        }
        // Regional patch 2: Apollo 11 Pacific splashdown (13.3° N, -169.1° E)
        if (lat_d - 13.3).abs() < 8.0 && (lon_d + 169.1).abs() < 8.0 {
            return -4_800.0;
        }
        // Regional patch 3: Rocky Mountains (39.6° N, -106.0° E)
        if (lat_d - 39.6).abs() < 1.5 && (lon_d + 106.0).abs() < 1.5 {
            let ridge = (lat_rad * 240.0).sin() * (lon_rad * 210.0).cos() * 480.0;
            return (3_450.0 + ridge).max(1_800.0);
        }

        // Broad procedural continent/ocean approximation for fallback
        let n = (lat_rad * 3.0).sin() * (lon_rad * 2.0 + 0.5).cos()
            + 0.45 * (lat_rad * 7.0 - 0.3).cos() * (lon_rad * 5.0).sin();
        if n > 0.38 {
            (n - 0.38) * 2_200.0
        } else {
            (n - 0.38) * 4_500.0
        }
    }
}

/// Local ENU rigid-body state for Earth land impact / ocean splashdown contact.
#[derive(Clone, Copy, Debug)]
pub struct EarthSurfaceContactState {
    pub pos_enu_m: [f64; 3],
    pub vel_enu_mps: [f64; 3],
    /// Unit quaternion `(w, x, y, z)` body -> ENU (`+Z` up).
    pub quat: [f64; 4],
    pub omega_body: [f64; 3],
    pub mass_kg: f64,
    pub inertia_diag: [f64; 3],
    pub radius_m: f64,
    /// Displaced volume for full submersion (m³). Apollo CM ≈ 6.2 m³.
    pub volume_m3: f64,
    pub on_ocean: bool,
    pub on_land: bool,
    pub stable_ii_inverted: bool,
    pub crush_or_breakup: bool,
    pub peak_impact_g: f64,
    pub max_submerge_m: f64,
}

impl EarthSurfaceContactState {
    pub fn apollo_cm_water(alt_agl_m: f64, vz_mps: f64, vx_mps: f64) -> Self {
        Self {
            pos_enu_m: [0.0, 0.0, alt_agl_m],
            vel_enu_mps: [vx_mps, 0.0, vz_mps],
            quat: [1.0, 0.0, 0.0, 0.0],
            omega_body: [0.0; 3],
            mass_kg: 5_560.0,
            inertia_diag: [6_400.0, 6_400.0, 7_800.0],
            radius_m: 1.956,
            volume_m3: 8.6,
            on_ocean: false,
            on_land: false,
            stable_ii_inverted: false,
            crush_or_breakup: false,
            peak_impact_g: 0.0,
            max_submerge_m: 0.0,
        }
    }

    /// Tilt of body `+Z` axis from local vertical `+Z` (degrees).
    pub fn tilt_deg(&self) -> f64 {
        let up_b = quat_rot(self.quat, [0.0, 0.0, 1.0]);
        up_b[2].clamp(-1.0, 1.0).acos().to_degrees()
    }
}

/// Sub-stepped (`8×` near surface) Earth land/ocean contact step. Zero allocations.
pub fn step_earth_surface_contact(
    s: &mut EarthSurfaceContactState,
    terrain_h_m: f64,
    lat_rad: f64,
    slope_normal_enu: [f64; 3],
    righting_bags_active: bool,
    dt_s: f64,
    breakup_vel_mps: f64,
) {
    let substeps = if s.pos_enu_m[2] - terrain_h_m.max(0.0) < 50.0 { 8 } else { 1 };
    let h = dt_s / substeps as f64;
    let is_ocean = terrain_h_m <= 0.0;
    let surface_z = if is_ocean { 0.0 } else { terrain_h_m };

    // Centrifugal relief from Earth rotation (small, ~0.034 m/s² at equator)
    let g_eff = G0_M_S2 - EARTH_OMEGA_RAD_S * EARTH_OMEGA_RAD_S * WGS84_A_M * lat_rad.cos().powi(2);

    let n_len = norm3(slope_normal_enu).max(1e-9);
    let n_hat = scale3(slope_normal_enu, 1.0 / n_len);

    for _ in 0..substeps {
        let mut f_enu = [0.0, 0.0, -s.mass_kg * g_eff];
        let mut tau_body = [0.0; 3];
        let depth = surface_z - (s.pos_enu_m[2] - s.radius_m * 0.55);

        if depth > 0.0 {
            if is_ocean {
                s.on_ocean = true;
                s.on_land = false;
                s.max_submerge_m = s.max_submerge_m.max(depth);
                let sub_frac = (depth / (s.radius_m * 1.4)).clamp(0.0, 1.0);
                let f_buoy = SEAWATER_RHO_KG_M3 * s.volume_m3 * sub_frac * g_eff;
                // Gentle wave bobbing height modulation
                let vz = s.vel_enu_mps[2];
                // Hydrodynamic slamming drag (quadratic + linear) preventing orbital water-bounce
                let c_slam_lin = 9_500.0 * sub_frac;
                let area = core::f64::consts::PI * s.radius_m * s.radius_m;
                let c_slam_quad = 0.5 * SEAWATER_RHO_KG_M3 * area * 1.35 * sub_frac;
                let f_drag_z = -c_slam_lin * vz - c_slam_quad * vz * vz.abs();
                let f_drag_x = -0.5 * SEAWATER_RHO_KG_M3 * (area * 0.45 * sub_frac) * s.vel_enu_mps[0] * s.vel_enu_mps[0].abs()
                    - 4_200.0 * sub_frac * s.vel_enu_mps[0];
                let f_drag_y = -0.5 * SEAWATER_RHO_KG_M3 * (area * 0.45 * sub_frac) * s.vel_enu_mps[1] * s.vel_enu_mps[1].abs()
                    - 4_200.0 * sub_frac * s.vel_enu_mps[1];

                f_enu[0] += f_drag_x;
                f_enu[1] += f_drag_y;
                f_enu[2] += f_buoy + f_drag_z;

                // Apollo Stable-I (upright 0 deg) vs Stable-II (~155 deg) hydrostatic righting torque
                let up_b = quat_rot(s.quat, [0.0, 0.0, 1.0]);
                let tilt_rad = up_b[2].clamp(-1.0, 1.0).acos();
                s.stable_ii_inverted = tilt_rad > 110.0 * DEG;

                let torque_axis_enu = cross3(up_b, [0.0, 0.0, 1.0]);
                let k_restore = if s.stable_ii_inverted && !righting_bags_active {
                    // Metastable inverted well near ~155 deg
                    let err_ii = tilt_rad - 155.0 * DEG;
                    -22_000.0 * err_ii
                } else {
                    // Positive righting torque toward Stable-I upright (boosted by righting bags)
                    let mult = if righting_bags_active { 2.4 } else { 1.0 };
                    38_000.0 * mult * sub_frac * tilt_rad.sin()
                };
                // Transform ENU restoring torque into body frame via q*
                let q_conj = [s.quat[0], -s.quat[1], -s.quat[2], -s.quat[3]];
                let t_dir = quat_rot(q_conj, torque_axis_enu);
                let t_dir_n = norm3(t_dir);
                if t_dir_n > 1e-6 {
                    tau_body[0] += (t_dir[0] / t_dir_n) * k_restore;
                    tau_body[1] += (t_dir[1] / t_dir_n) * k_restore;
                }
                // Heavy hydrodynamic rotational damping
                for i in 0..3 {
                    tau_body[i] -= 18_500.0 * sub_frac * s.omega_body[i];
                }
            } else {
                // Solid land contact (spring-damper + Coulomb friction + crush flag)
                s.on_land = true;
                s.on_ocean = false;
                let v_n = dot3(s.vel_enu_mps, n_hat);
                if -v_n > breakup_vel_mps {
                    s.crush_or_breakup = true;
                }
                let k_n = 2.6e5 * (s.mass_kg / 5_560.0).max(0.25);
                let c_n = 4.2e4 * (s.mass_kg / 5_560.0).max(0.25);
                let fn_mag = (k_n * depth - c_n * v_n).max(0.0);
                f_enu = add3(f_enu, scale3(n_hat, fn_mag));

                // Tangential Coulomb friction
                let v_t = sub3(s.vel_enu_mps, scale3(n_hat, v_n));
                let vt_mag = norm3(v_t);
                if vt_mag > 1e-4 {
                    let f_fric = (0.65 * fn_mag).min(s.mass_kg * vt_mag / h);
                    f_enu = sub3(f_enu, scale3(v_t, f_fric / vt_mag));
                }
                for i in 0..3 {
                    tau_body[i] -= 6_000.0 * s.omega_body[i];
                }
            }
        }

        let acc = scale3(f_enu, 1.0 / s.mass_kg.max(1.0));
        let g_inst = norm3(acc) / G0_M_S2;
        if g_inst.is_finite() {
            s.peak_impact_g = s.peak_impact_g.max(g_inst);
        }

        // Semi-implicit Euler update for numerical stability under stiff water/chute impulses
        for i in 0..3 {
            s.vel_enu_mps[i] += acc[i] * h;
            if !s.vel_enu_mps[i].is_finite() {
                s.vel_enu_mps[i] = 0.0;
            }
            s.pos_enu_m[i] += s.vel_enu_mps[i] * h;
            s.omega_body[i] += (tau_body[i] / s.inertia_diag[i].max(1.0)) * h;
            s.omega_body[i] = s.omega_body[i].clamp(-20.0, 20.0);
        }
        // Clamp hard floor penetration on solid land to avoid tunneling
        if !is_ocean && s.pos_enu_m[2] < surface_z + s.radius_m * 0.2 {
            s.pos_enu_m[2] = surface_z + s.radius_m * 0.2;
            if s.vel_enu_mps[2] < 0.0 {
                s.vel_enu_mps[2] *= -0.05;
            }
        }

        let dq = [
            0.0,
            0.5 * h * s.omega_body[0],
            0.5 * h * s.omega_body[1],
            0.5 * h * s.omega_body[2],
        ];
        let qd = quat_mul(s.quat, dq);
        s.quat = quat_norm([
            s.quat[0] + qd[0],
            s.quat[1] + qd[1],
            s.quat[2] + qd[2],
            s.quat[3] + qd[3],
        ]);
    }
}

// ---------------------------------------------------------------------------
// Fixed-Capacity Zero-Alloc Debris Pool (SoA)
// ---------------------------------------------------------------------------

pub const MAX_DEBRIS: usize = 64;

/// Fixed-capacity Structure-of-Arrays debris pool (`0` heap allocations at runtime).
#[derive(Clone, Debug)]
pub struct DebrisPool {
    pub active: [bool; MAX_DEBRIS],
    pub tag_id: [u16; MAX_DEBRIS],
    pub pos_m: [[f64; 3]; MAX_DEBRIS],
    pub vel_mps: [[f64; 3]; MAX_DEBRIS],
    pub mass_kg: [f64; MAX_DEBRIS],
    pub radius_m: [f64; MAX_DEBRIS],
    pub cd: [f64; MAX_DEBRIS],
    pub heat_k: [f64; MAX_DEBRIS],
    pub age_s: [f64; MAX_DEBRIS],
    pub max_life_s: [f64; MAX_DEBRIS],
    pub is_hot_ember: [bool; MAX_DEBRIS],
    next_slot: usize,
}

impl Default for DebrisPool {
    fn default() -> Self {
        Self::new()
    }
}

impl DebrisPool {
    pub const fn new() -> Self {
        Self {
            active: [false; MAX_DEBRIS],
            tag_id: [0; MAX_DEBRIS],
            pos_m: [[0.0; 3]; MAX_DEBRIS],
            vel_mps: [[0.0; 3]; MAX_DEBRIS],
            mass_kg: [1.0; MAX_DEBRIS],
            radius_m: [0.3; MAX_DEBRIS],
            cd: [1.2; MAX_DEBRIS],
            heat_k: [300.0; MAX_DEBRIS],
            age_s: [0.0; MAX_DEBRIS],
            max_life_s: [60.0; MAX_DEBRIS],
            is_hot_ember: [false; MAX_DEBRIS],
            next_slot: 0,
        }
    }

    /// Spawn a debris fragment in O(1) without heap allocation (ring-overwrites oldest if full).
    #[allow(clippy::too_many_arguments)]
    pub fn spawn(
        &mut self,
        tag_id: u16,
        pos_m: [f64; 3],
        vel_mps: [f64; 3],
        mass_kg: f64,
        radius_m: f64,
        cd: f64,
        heat_k: f64,
        max_life_s: f64,
        is_hot_ember: bool,
    ) -> usize {
        let mut slot = self.next_slot;
        for off in 0..MAX_DEBRIS {
            let idx = (self.next_slot + off) % MAX_DEBRIS;
            if !self.active[idx] {
                slot = idx;
                break;
            }
        }
        self.active[slot] = true;
        self.tag_id[slot] = tag_id;
        self.pos_m[slot] = pos_m;
        self.vel_mps[slot] = vel_mps;
        self.mass_kg[slot] = mass_kg.max(0.05);
        self.radius_m[slot] = radius_m.max(0.02);
        self.cd[slot] = cd.clamp(0.2, 2.5);
        self.heat_k[slot] = heat_k;
        self.age_s[slot] = 0.0;
        self.max_life_s[slot] = max_life_s.max(0.5);
        self.is_hot_ember[slot] = is_hot_ember;
        self.next_slot = (slot + 1) % MAX_DEBRIS;
        slot
    }

    pub fn active_count(&self) -> usize {
        self.active.iter().filter(|&&a| a).count()
    }

    /// Step all active debris fragments under Earth gravity + US76 drag + Sutton–Graves heating.
    /// Zero allocations.
    pub fn step_earth_eci(&mut self, dt_s: f64) {
        for i in 0..MAX_DEBRIS {
            if !self.active[i] {
                continue;
            }
            self.age_s[i] += dt_s;
            if self.age_s[i] >= self.max_life_s[i] {
                self.active[i] = false;
                continue;
            }
            let r = self.pos_m[i];
            let v = self.vel_mps[i];
            let r_mag = norm3(r);
            let alt = r_mag - WGS84_A_M;
            if alt <= 0.0 {
                self.active[i] = false;
                continue;
            }
            let mut acc = earth_gravity_eci(r, false);
            let v_rel = earth_atmo_rel_vel_eci(r, v);
            let speed = norm3(v_rel);
            if alt < 200_000.0 && speed > 1.0 {
                let atmo = sample_earth_atmosphere(alt, speed, self.radius_m[i] * 2.0, 140.0);
                let area = core::f64::consts::PI * self.radius_m[i] * self.radius_m[i];
                let a_drag = (0.5 * atmo.rho_kg_m3 * speed * speed * self.cd[i] * area)
                    / self.mass_kg[i];
                let inv_v = 1.0 / speed;
                acc[0] -= a_drag * v_rel[0] * inv_v;
                acc[1] -= a_drag * v_rel[1] * inv_v;
                acc[2] -= a_drag * v_rel[2] * inv_v;

                let q_sg = 1.7415e-4 * (atmo.rho_kg_m3 / self.radius_m[i]).sqrt() * speed.powi(3);
                let t_eq = (q_sg / (0.85 * 5.670_374e-8)).powf(0.25).min(4_000.0);
                self.heat_k[i] += (t_eq - self.heat_k[i]) * (dt_s * 0.8).min(1.0);
                self.is_hot_ember[i] = self.heat_k[i] > 1_100.0;
            }
            for k in 0..3 {
                self.vel_mps[i][k] += acc[k] * dt_s;
                self.pos_m[i][k] += self.vel_mps[i][k] * dt_s;
            }
        }
    }
}
