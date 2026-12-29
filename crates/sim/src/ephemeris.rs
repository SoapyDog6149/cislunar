//! Earth in the lunar sky from simulated date/time.
//!
//! Approach follows how RSS/Kopernicus and KSA place bodies: an epoch plus
//! elapsed time, orbital position from elements/series at that time, and body
//! orientation from sidereal rotation, pole tilt and prime meridian. Unlike a
//! fixed Kepler orbit, the lunar position here uses the Meeus periodic series,
//! which carries the main solar perturbations, so it does not drift away from
//! its epoch the way RSS Kepler elements do.
//!
//! Frames:
//! - Inertial: ICRF equatorial (approximated by mean equator/equinox of date;
//!   precession since J2000 is ~0.37 deg in 2026 and is not applied).
//! - Moon body-fixed (IAU): +Z lunar north pole, +X prime meridian.
//! - Render world (Moon body-fixed): +Y lunar north, +X lon 0, +Z lon 90E.
//!   render = (iau_x, iau_z, iau_y).
//!
//! Sources:
//! - Moon geocentric position: Meeus, Astronomical Algorithms, ch. 47,
//!   tables 47.A/47.B, as tabulated in PyMeeus (LGPL) — coefficients only.
//!   https://pymeeus.readthedocs.io/en/stable/_modules/pymeeus/Moon.html
//! - Sun: Meeus ch. 25 low precision.
//! - Orientation: IAU 2009 Earth/Moon rotation elements as carried in NAIF
//!   pck00011.tpc. https://naif.jpl.nasa.gov/pub/naif/generic_kernels/pck/pck00011.tpc
//!
//! Time: UTC is treated as TDB (error < 70 s, < 0.01 deg of lunar motion).

/// Julian date of J2000.0 (2000-01-01 12:00).
pub const JD_J2000: f64 = 2_451_545.0;

pub const EARTH_RADIUS_M: f64 = 6_371_000.0;

/// Default simulation epoch. ASSUMPTION: the sim had no calendar epoch.
/// 2026-01-01 00:00 UTC.
pub const DEFAULT_EPOCH_JD_UTC: f64 = 2_461_041.5;

const DEG: f64 = core::f64::consts::PI / 180.0;

pub type V3 = [f64; 3];

fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}
fn unit(a: V3) -> V3 {
    let n = norm(a);
    [a[0] / n, a[1] / n, a[2] / n]
}
fn scale(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Julian date (UTC) from a proleptic Gregorian calendar date.
pub fn julian_day_utc(year: i32, month: u32, day: u32, hour: u32, min: u32, sec: f64) -> f64 {
    let (y, m) = if month <= 2 {
        (year - 1, month as i32 + 12)
    } else {
        (year, month as i32)
    };
    let a = (y as f64 / 100.0).floor();
    let b = 2.0 - a + (a / 4.0).floor();
    let day_frac = (hour as f64 + min as f64 / 60.0 + sec / 3600.0) / 24.0;
    (365.25 * (y as f64 + 4716.0)).floor()
        + (30.6001 * (m as f64 + 1.0)).floor()
        + day as f64
        + day_frac
        + b
        - 1524.5
}

/// Exact inverse Julian date to proleptic Gregorian UTC timestamp:
/// `"YYYY-MM-DD HH:MM:SS UTC"` (Meeus, Astronomical Algorithms, Ch. 7).
pub fn format_jd_utc(jd_utc: f64) -> String {
    // Round to nearest whole second first so 59.6 s carries cleanly to :00.
    let total_half_jd = jd_utc + 0.5;
    let total_sec_from_day = ((total_half_jd - total_half_jd.floor()) * 86_400.0).round() as i64;
    let (z_base, sec_of_day) = if total_sec_from_day >= 86_400 {
        (total_half_jd.floor() as i64 + 1, total_sec_from_day - 86_400)
    } else {
        (total_half_jd.floor() as i64, total_sec_from_day.max(0))
    };
    let a = if z_base < 2_299_161 {
        z_base
    } else {
        let alpha = ((z_base as f64 - 1_867_216.25) / 36_524.25).floor() as i64;
        z_base + 1 + alpha - alpha.div_euclid(4)
    };
    let b = a + 1524;
    let c = ((b as f64 - 122.1) / 365.25).floor() as i64;
    let d = (365.25 * c as f64).floor() as i64;
    let e = ((b - d) as f64 / 30.6001).floor() as i64;
    let day = b - d - (30.6001 * e as f64).floor() as i64;
    let month = if e < 14 { e - 1 } else { e - 13 };
    let year = if month > 2 { c - 4716 } else { c - 4715 };
    let hour = sec_of_day / 3600;
    let min = (sec_of_day % 3600) / 60;
    let sec = sec_of_day % 60;
    format!("{year:04}-{month:02}-{day:02} {hour:02}:{min:02}:{sec:02} UTC")
}

/// Simulation clock: epoch plus elapsed simulation seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimEpoch {
    pub epoch_jd_utc: f64,
}

impl Default for SimEpoch {
    fn default() -> Self {
        Self {
            epoch_jd_utc: DEFAULT_EPOCH_JD_UTC,
        }
    }
}

impl SimEpoch {
    pub fn jd_utc(&self, sim_time_s: f64) -> f64 {
        self.epoch_jd_utc + sim_time_s / 86_400.0
    }

    /// Parse `"YYYY-MM-DD HH:MM UTC"` or `"YYYY-MM-DDTHH:MM:SSZ"` into a `SimEpoch`.
    pub fn parse_utc_iso(raw: &str) -> Option<Self> {
        let s = raw.trim().trim_end_matches("UTC").trim_end_matches('Z').trim();
        let (date_s, time_s) = s.split_once('T').or_else(|| s.split_once(' '))?;
        let mut dp = date_s.split('-');
        let year: i32 = dp.next()?.parse().ok()?;
        let month: u32 = dp.next()?.parse().ok()?;
        let day: u32 = dp.next()?.parse().ok()?;
        let mut tp = time_s.split(':');
        let hour: u32 = tp.next()?.parse().ok()?;
        let min: u32 = tp.next()?.parse().ok()?;
        let sec: f64 = tp.next().and_then(|x| x.parse().ok()).unwrap_or(0.0);
        if !(1..=12).contains(&month) || !(1..=31).contains(&day) || hour > 23 || min > 59 {
            return None;
        }
        Some(Self {
            epoch_jd_utc: julian_day_utc(year, month, day, hour, min, sec),
        })
    }
}

/// Mean lunar radius (m) for spherical umbra/penumbra eclipse geometry.
pub const LUNAR_OCCULT_RADIUS_M: f64 = 1_737_400.0;
/// Solar angular half-radius as seen from 1 AU (rad, ~0.266 deg).
pub const SOLAR_HALF_ANGLE_RAD: f64 = 0.00465;

/// Analytical spherical lunar umbra/penumbra solar visibility in [0.0, 1.0].
/// Returns 1.0 when the spacecraft is on the sunlit side or clear of the lunar limb,
/// 0.0 inside deep lunar umbra, and smoothly interpolates across the solar disc penumbra.
pub fn lunar_solar_visibility(pos_mci: V3, sun_dir_mci: V3) -> f64 {
    let sun = unit(sun_dir_mci);
    let b = dot(pos_mci, sun);
    if b >= 0.0 {
        return 1.0;
    }
    let t_ca = -b;
    let r2 = dot(pos_mci, pos_mci);
    let d_perp = (r2 - b * b).max(0.0).sqrt();
    let theta_limb = (d_perp - LUNAR_OCCULT_RADIUS_M) / t_ca.max(1.0);
    let t = ((theta_limb + SOLAR_HALF_ANGLE_RAD) / (2.0 * SOLAR_HALF_ANGLE_RAD)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Find the nearest Julian date (within one synodic month of `base_jd`) where the Sun
/// rises to `target_elev_deg` above the local horizon at `(site_lat_deg, site_lon_east_deg)`.
pub fn find_epoch_for_site_sun_elev_deg(
    base_jd: f64,
    site_lat_deg: f64,
    site_lon_east_deg: f64,
    target_elev_deg: f64,
) -> f64 {
    let lat = site_lat_deg * DEG;
    let lon = site_lon_east_deg * DEG;
    let site_up = [lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()];
    let target_sin = (target_elev_deg * DEG).sin();
    let eval_sin = |jd: f64| -> f64 { dot(lunar_sky(jd).sun_dir, site_up) };

    // Polar sites may never reach high elevation; pick the maximum-elevation epoch near base_jd.
    let step_d = 0.25_f64;
    let steps = (30.0 / step_d) as i32;
    let mut best_rise: Option<f64> = None;
    let mut best_jd = base_jd;
    let mut best_sin = -2.0_f64;
    let mut prev_jd = base_jd;
    let mut prev_val = eval_sin(prev_jd);
    if prev_val > best_sin {
        best_sin = prev_val;
        best_jd = prev_jd;
    }
    for k in 1..=steps {
        let jd = base_jd + (k as f64) * step_d;
        let val = eval_sin(jd);
        if val > best_sin {
            best_sin = val;
            best_jd = jd;
        }
        if prev_val <= target_sin && val >= target_sin {
            let mut lo = prev_jd;
            let mut hi = jd;
            for _ in 0..24 {
                let mid = 0.5 * (lo + hi);
                if eval_sin(mid) < target_sin {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            best_rise = Some(0.5 * (lo + hi));
            break;
        }
        prev_jd = jd;
        prev_val = val;
    }
    best_rise.unwrap_or(best_jd)
}

// ---------------------------------------------------------------- Moon position

/// Meeus table 47.A: D, M, M', F, Sigma l (1e-6 deg), Sigma r (1e-3 km).
const MOON_LR: [[f64; 6]; 60] = [
    [0.0, 0.0, 1.0, 0.0, 6288774.0, -20905355.0],
    [2.0, 0.0, -1.0, 0.0, 1274027.0, -3699111.0],
    [2.0, 0.0, 0.0, 0.0, 658314.0, -2955968.0],
    [0.0, 0.0, 2.0, 0.0, 213618.0, -569925.0],
    [0.0, 1.0, 0.0, 0.0, -185116.0, 48888.0],
    [0.0, 0.0, 0.0, 2.0, -114332.0, -3149.0],
    [2.0, 0.0, -2.0, 0.0, 58793.0, 246158.0],
    [2.0, -1.0, -1.0, 0.0, 57066.0, -152138.0],
    [2.0, 0.0, 1.0, 0.0, 53322.0, -170733.0],
    [2.0, -1.0, 0.0, 0.0, 45758.0, -204586.0],
    [0.0, 1.0, -1.0, 0.0, -40923.0, -129620.0],
    [1.0, 0.0, 0.0, 0.0, -34720.0, 108743.0],
    [0.0, 1.0, 1.0, 0.0, -30383.0, 104755.0],
    [2.0, 0.0, 0.0, -2.0, 15327.0, 10321.0],
    [0.0, 0.0, 1.0, 2.0, -12528.0, 0.0],
    [0.0, 0.0, 1.0, -2.0, 10980.0, 79661.0],
    [4.0, 0.0, -1.0, 0.0, 10675.0, -34782.0],
    [0.0, 0.0, 3.0, 0.0, 10034.0, -23210.0],
    [4.0, 0.0, -2.0, 0.0, 8548.0, -21636.0],
    [2.0, 1.0, -1.0, 0.0, -7888.0, 24208.0],
    [2.0, 1.0, 0.0, 0.0, -6766.0, 30824.0],
    [1.0, 0.0, -1.0, 0.0, -5163.0, -8379.0],
    [1.0, 1.0, 0.0, 0.0, 4987.0, -16675.0],
    [2.0, -1.0, 1.0, 0.0, 4036.0, -12831.0],
    [2.0, 0.0, 2.0, 0.0, 3994.0, -10445.0],
    [4.0, 0.0, 0.0, 0.0, 3861.0, -11650.0],
    [2.0, 0.0, -3.0, 0.0, 3665.0, 14403.0],
    [0.0, 1.0, -2.0, 0.0, -2689.0, -7003.0],
    [2.0, 0.0, -1.0, 2.0, -2602.0, 0.0],
    [2.0, -1.0, -2.0, 0.0, 2390.0, 10056.0],
    [1.0, 0.0, 1.0, 0.0, -2348.0, 6322.0],
    [2.0, -2.0, 0.0, 0.0, 2236.0, -9884.0],
    [0.0, 1.0, 2.0, 0.0, -2120.0, 5751.0],
    [0.0, 2.0, 0.0, 0.0, -2069.0, 0.0],
    [2.0, -2.0, -1.0, 0.0, 2048.0, -4950.0],
    [2.0, 0.0, 1.0, -2.0, -1773.0, 4130.0],
    [2.0, 0.0, 0.0, 2.0, -1595.0, 0.0],
    [4.0, -1.0, -1.0, 0.0, 1215.0, -3958.0],
    [0.0, 0.0, 2.0, 2.0, -1110.0, 0.0],
    [3.0, 0.0, -1.0, 0.0, -892.0, 3258.0],
    [2.0, 1.0, 1.0, 0.0, -810.0, 2616.0],
    [4.0, -1.0, -2.0, 0.0, 759.0, -1897.0],
    [0.0, 2.0, -1.0, 0.0, -713.0, -2117.0],
    [2.0, 2.0, -1.0, 0.0, -700.0, 2354.0],
    [2.0, 1.0, -2.0, 0.0, 691.0, 0.0],
    [2.0, -1.0, 0.0, -2.0, 596.0, 0.0],
    [4.0, 0.0, 1.0, 0.0, 549.0, -1423.0],
    [0.0, 0.0, 4.0, 0.0, 537.0, -1117.0],
    [4.0, -1.0, 0.0, 0.0, 520.0, -1571.0],
    [1.0, 0.0, -2.0, 0.0, -487.0, -1739.0],
    [2.0, 1.0, 0.0, -2.0, -399.0, 0.0],
    [0.0, 0.0, 2.0, -2.0, -381.0, -4421.0],
    [1.0, 1.0, 1.0, 0.0, 351.0, 0.0],
    [3.0, 0.0, -2.0, 0.0, -340.0, 0.0],
    [4.0, 0.0, -3.0, 0.0, 330.0, 0.0],
    [2.0, -1.0, 2.0, 0.0, 327.0, 0.0],
    [0.0, 2.0, 1.0, 0.0, -323.0, 1165.0],
    [1.0, 1.0, -1.0, 0.0, 299.0, 0.0],
    [2.0, 0.0, 3.0, 0.0, 294.0, 0.0],
    [2.0, 0.0, -1.0, -2.0, 0.0, 8752.0],
];

/// Meeus table 47.B: D, M, M', F, Sigma b (1e-6 deg).
const MOON_B: [[f64; 5]; 60] = [
    [0.0, 0.0, 0.0, 1.0, 5128122.0],
    [0.0, 0.0, 1.0, 1.0, 280602.0],
    [0.0, 0.0, 1.0, -1.0, 277693.0],
    [2.0, 0.0, 0.0, -1.0, 173237.0],
    [2.0, 0.0, -1.0, 1.0, 55413.0],
    [2.0, 0.0, -1.0, -1.0, 46271.0],
    [2.0, 0.0, 0.0, 1.0, 32573.0],
    [0.0, 0.0, 2.0, 1.0, 17198.0],
    [2.0, 0.0, 1.0, -1.0, 9266.0],
    [0.0, 0.0, 2.0, -1.0, 8822.0],
    [2.0, -1.0, 0.0, -1.0, 8216.0],
    [2.0, 0.0, -2.0, -1.0, 4324.0],
    [2.0, 0.0, 1.0, 1.0, 4200.0],
    [2.0, 1.0, 0.0, -1.0, -3359.0],
    [2.0, -1.0, -1.0, 1.0, 2463.0],
    [2.0, -1.0, 0.0, 1.0, 2211.0],
    [2.0, -1.0, -1.0, -1.0, 2065.0],
    [0.0, 1.0, -1.0, -1.0, -1870.0],
    [4.0, 0.0, -1.0, -1.0, 1828.0],
    [0.0, 1.0, 0.0, 1.0, -1794.0],
    [0.0, 0.0, 0.0, 3.0, -1749.0],
    [0.0, 1.0, -1.0, 1.0, -1565.0],
    [1.0, 0.0, 0.0, 1.0, -1491.0],
    [0.0, 1.0, 1.0, 1.0, -1475.0],
    [0.0, 1.0, 1.0, -1.0, -1410.0],
    [0.0, 1.0, 0.0, -1.0, -1344.0],
    [1.0, 0.0, 0.0, -1.0, -1335.0],
    [0.0, 0.0, 3.0, 1.0, 1107.0],
    [4.0, 0.0, 0.0, -1.0, 1021.0],
    [4.0, 0.0, -1.0, 1.0, 833.0],
    [0.0, 0.0, 1.0, -3.0, 777.0],
    [4.0, 0.0, -2.0, 1.0, 671.0],
    [2.0, 0.0, 0.0, -3.0, 607.0],
    [2.0, 0.0, 2.0, -1.0, 596.0],
    [2.0, -1.0, 1.0, -1.0, 491.0],
    [2.0, 0.0, -2.0, 1.0, -451.0],
    [0.0, 0.0, 3.0, -1.0, 439.0],
    [2.0, 0.0, 2.0, 1.0, 422.0],
    [2.0, 0.0, -3.0, -1.0, 421.0],
    [2.0, 1.0, -1.0, 1.0, -366.0],
    [2.0, 1.0, 0.0, 1.0, -351.0],
    [4.0, 0.0, 0.0, 1.0, 331.0],
    [2.0, -1.0, 1.0, 1.0, 315.0],
    [2.0, -2.0, 0.0, -1.0, 302.0],
    [0.0, 0.0, 1.0, 3.0, -283.0],
    [2.0, 1.0, 1.0, -1.0, -229.0],
    [1.0, 1.0, 0.0, -1.0, 223.0],
    [1.0, 1.0, 0.0, 1.0, 223.0],
    [0.0, 1.0, -2.0, -1.0, -220.0],
    [2.0, 1.0, -1.0, -1.0, -220.0],
    [1.0, 0.0, 1.0, 1.0, -185.0],
    [2.0, -1.0, -2.0, -1.0, 181.0],
    [0.0, 1.0, 2.0, 1.0, -177.0],
    [4.0, 0.0, -2.0, -1.0, 176.0],
    [4.0, -1.0, -1.0, -1.0, 166.0],
    [1.0, 0.0, 1.0, -1.0, -164.0],
    [4.0, 0.0, 1.0, -1.0, 132.0],
    [1.0, 0.0, -1.0, -1.0, -119.0],
    [4.0, -1.0, 0.0, -1.0, 115.0],
    [2.0, -2.0, 0.0, 1.0, 107.0],
];

/// Geocentric Moon: ecliptic longitude (deg), latitude (deg), distance (km),
/// referred to the mean equinox of date.
pub fn moon_geocentric_ecliptic(jd: f64) -> (f64, f64, f64) {
    let t = (jd - JD_J2000) / 36_525.0;
    let lp = 218.316_447_7
        + (481_267.881_234_21 + (-0.001_578_6 + (1.0 / 538_841.0 - t / 65_194_000.0) * t) * t) * t;
    let d = 297.850_192_1
        + (445_267.111_403_4 + (-0.001_881_9 + (1.0 / 545_868.0 - t / 113_065_000.0) * t) * t) * t;
    let m = 357.529_109_2 + (35_999.050_290_9 + (-0.000_153_6 + t / 24_490_000.0) * t) * t;
    let mp = 134.963_396_4
        + (477_198.867_505_5 + (0.008_741_4 + (1.0 / 69_699.9 + t / 14_712_000.0) * t) * t) * t;
    let f = 93.272_095_0
        + (483_202.017_523_3 + (-0.003_653_9 + (-1.0 / 3_526_000.0 + t / 863_310_000.0) * t) * t)
            * t;
    let a1 = (119.75 + 131.849 * t) * DEG;
    let a2 = (53.09 + 479_264.290 * t) * DEG;
    let a3 = (313.45 + 481_266.484 * t) * DEG;
    let e = 1.0 + (-0.002_516 - 0.000_007_4 * t) * t;
    let (dr, mr, mpr, fr, lpr) = (d * DEG, m * DEG, mp * DEG, f * DEG, lp * DEG);

    let ecc_factor = |cm: f64| match cm.abs() {
        1.0 => e,
        2.0 => e * e,
        _ => 1.0,
    };
    let mut sl = 0.0;
    let mut sr = 0.0;
    for r in MOON_LR.iter() {
        let arg = r[0] * dr + r[1] * mr + r[2] * mpr + r[3] * fr;
        let k = ecc_factor(r[1]);
        sl += r[4] * k * arg.sin();
        sr += r[5] * k * arg.cos();
    }
    sl += 3958.0 * a1.sin() + 1962.0 * (lpr - fr).sin() + 318.0 * a2.sin();
    let mut sb = 0.0;
    for r in MOON_B.iter() {
        let arg = r[0] * dr + r[1] * mr + r[2] * mpr + r[3] * fr;
        sb += r[4] * ecc_factor(r[1]) * arg.sin();
    }
    sb += -2235.0 * lpr.sin()
        + 382.0 * a3.sin()
        + 175.0 * (a1 - fr).sin()
        + 175.0 * (a1 + fr).sin()
        + 127.0 * (lpr - mpr).sin()
        - 115.0 * (lpr + mpr).sin();
    ((lp + sl / 1e6).rem_euclid(360.0), sb / 1e6, 385_000.56 + sr / 1e3)
}

/// Sun geocentric ecliptic longitude (deg) and distance (au), mean equinox of date.
pub fn sun_geocentric_ecliptic(jd: f64) -> (f64, f64) {
    let t = (jd - JD_J2000) / 36_525.0;
    let l0 = 280.466_46 + 36_000.769_83 * t + 0.000_303_2 * t * t;
    let m = (357.529_11 + 35_999.050_29 * t - 0.000_153_7 * t * t) * DEG;
    let c = (1.914_602 - 0.004_817 * t - 0.000_014 * t * t) * m.sin()
        + (0.019_993 - 0.000_101 * t) * (2.0 * m).sin()
        + 0.000_289 * (3.0 * m).sin();
    let true_lon = l0 + c;
    let nu = m + c * DEG;
    let ecc = 0.016_708_634 - 0.000_042_037 * t - 0.000_000_126_7 * t * t;
    let r = 1.000_001_018 * (1.0 - ecc * ecc) / (1.0 + ecc * nu.cos());
    (true_lon.rem_euclid(360.0), r)
}

fn obliquity_rad(jd: f64) -> f64 {
    let t = (jd - JD_J2000) / 36_525.0;
    (23.439_291_1 - 0.013_004_2 * t) * DEG
}

fn ecliptic_to_equatorial(v: V3, eps: f64) -> V3 {
    [
        v[0],
        v[1] * eps.cos() - v[2] * eps.sin(),
        v[1] * eps.sin() + v[2] * eps.cos(),
    ]
}

fn ecliptic_dir(lon_deg: f64, lat_deg: f64) -> V3 {
    let (l, b) = (lon_deg * DEG, lat_deg * DEG);
    [b.cos() * l.cos(), b.cos() * l.sin(), b.sin()]
}

// ---------------------------------------------------------------- orientation

/// Body orientation: pole RA/Dec and prime meridian W, degrees, ICRF.
#[derive(Clone, Copy, Debug)]
pub struct BodyOrientation {
    pub pole_ra_deg: f64,
    pub pole_dec_deg: f64,
    pub prime_meridian_deg: f64,
}

/// IAU Earth-Moon nutation/precession angles E1..E13 (deg), argument days past J2000.
fn earth_moon_angles(d: f64) -> [f64; 13] {
    let c = [
        (125.045, -0.052_992_1),
        (250.089, -0.105_984_2),
        (260.008, 13.012_000_9),
        (176.625, 13.340_715_4),
        (357.529, 0.985_600_3),
        (311.589, 26.405_708_4),
        (134.963, 13.064_993_0),
        (276.617, 0.328_714_6),
        (34.226, 1.748_487_7),
        (15.134, -0.158_976_3),
        (119.743, 0.003_609_6),
        (239.961, 0.164_357_3),
        (25.053, 12.959_008_8),
    ];
    let mut out = [0.0; 13];
    for (o, (a, b)) in out.iter_mut().zip(c.iter()) {
        *o = (a + b * d) * DEG;
    }
    out
}

/// Moon orientation, IAU 2009 (NAIF pck00011), including libration terms.
pub fn moon_orientation(jd: f64) -> BodyOrientation {
    let d = jd - JD_J2000;
    let t = d / 36_525.0;
    let e = earth_moon_angles(d);
    let ra_c = [
        -3.8787, -0.1204, 0.0700, -0.0172, 0.0, 0.0072, 0.0, 0.0, 0.0, -0.0052, 0.0, 0.0, 0.0043,
    ];
    let dec_c = [
        1.5419, 0.0239, -0.0278, 0.0068, 0.0, -0.0029, 0.0009, 0.0, 0.0, 0.0008, 0.0, 0.0, -0.0009,
    ];
    let pm_c = [
        3.5610, 0.1208, -0.0642, 0.0158, 0.0252, -0.0066, -0.0047, -0.0046, 0.0028, 0.0052,
        0.0040, 0.0019, -0.0044,
    ];
    let mut ra = 269.9949 + 0.0031 * t;
    let mut dec = 66.5392 + 0.0130 * t;
    let mut w = 38.3213 + 13.176_358_15 * d - 1.4e-12 * d * d;
    for i in 0..13 {
        ra += ra_c[i] * e[i].sin();
        dec += dec_c[i] * e[i].cos();
        w += pm_c[i] * e[i].sin();
    }
    BodyOrientation {
        pole_ra_deg: ra,
        pole_dec_deg: dec,
        prime_meridian_deg: w,
    }
}

/// Earth orientation, IAU 2009 (NAIF pck00011). W rate 360.9856235 deg/day.
pub fn earth_orientation(jd: f64) -> BodyOrientation {
    let d = jd - JD_J2000;
    let t = d / 36_525.0;
    BodyOrientation {
        pole_ra_deg: -0.641 * t,
        pole_dec_deg: 90.0 - 0.557 * t,
        prime_meridian_deg: 190.147 + 360.985_623_5 * d,
    }
}

/// Inertial -> body-fixed rotation (IAU): rows are body +X (prime meridian),
/// +Y (90E), +Z (north pole), expressed in inertial coordinates.
fn inertial_to_body(o: &BodyOrientation) -> [V3; 3] {
    let a = o.pole_ra_deg * DEG;
    let d = o.pole_dec_deg * DEG;
    let w = o.prime_meridian_deg * DEG;
    let z = [d.cos() * a.cos(), d.cos() * a.sin(), d.sin()];
    // Ascending node of the body equator on the ICRF equator is at RA = alpha + 90.
    let node = [-a.sin(), a.cos(), 0.0];
    let y_eq = cross(z, node); // 90 deg east of the node, in the body equator
    let x = [
        node[0] * w.cos() + y_eq[0] * w.sin(),
        node[1] * w.cos() + y_eq[1] * w.sin(),
        node[2] * w.cos() + y_eq[2] * w.sin(),
    ];
    let y = cross(z, x);
    [x, y, z]
}

fn apply(m: &[V3; 3], v: V3) -> V3 {
    [dot(m[0], v), dot(m[1], v), dot(m[2], v)]
}

/// IAU body axes (x, y, z) -> render Moon-fixed axes (+X lon0, +Y north, +Z lon90E).
fn iau_to_render(v: V3) -> V3 {
    [v[0], v[2], v[1]]
}

// ---------------------------------------------------------------- sky state

/// Earth and Sun as seen from the Moon at one simulated time, in the render's
/// Moon body-fixed frame.
#[derive(Clone, Copy, Debug)]
pub struct LunarSky {
    pub jd_utc: f64,
    /// Unit vector from the Moon toward Earth.
    pub earth_dir: V3,
    /// Unit vector from the Moon toward the Sun.
    pub sun_dir: V3,
    /// Earth-Moon centre distance (m).
    pub earth_distance_m: f64,
    /// Apparent angular diameter of Earth (rad).
    pub earth_angular_diameter_rad: f64,
    /// Fraction of Earth's disk illuminated as seen from the Moon, 0..1.
    pub earth_illuminated_fraction: f64,
    /// Fraction of Moon's disk illuminated as seen from Earth, 0..1 (= 1 - earth_illuminated_fraction).
    pub moon_illuminated_fraction: f64,
    /// Earth's body axes in the render frame: prime meridian, 90E, north pole.
    pub earth_axis_x: V3,
    pub earth_axis_y: V3,
    pub earth_axis_z: V3,
    /// Selenographic lon/lat (deg) of the sub-Earth point.
    pub sub_earth_lon_deg: f64,
    pub sub_earth_lat_deg: f64,
}

impl LunarSky {
    pub fn earth_phase_name(&self) -> &'static str {
        let f = self.earth_illuminated_fraction;
        if f < 0.04 {
            "New Earth"
        } else if f < 0.42 {
            "Crescent Earth"
        } else if f < 0.58 {
            "Quarter Earth"
        } else if f < 0.96 {
            "Gibbous Earth"
        } else {
            "Full Earth"
        }
    }

    pub fn moon_phase_name(&self) -> &'static str {
        let f = self.moon_illuminated_fraction;
        if f < 0.04 {
            "New Moon"
        } else if f < 0.42 {
            "Crescent Moon"
        } else if f < 0.58 {
            "Quarter Moon"
        } else if f < 0.96 {
            "Gibbous Moon"
        } else {
            "Full Moon"
        }
    }
}

pub fn lunar_sky(jd_utc: f64) -> LunarSky {
    let eps = obliquity_rad(jd_utc);
    let (mlon, mlat, mdist_km) = moon_geocentric_ecliptic(jd_utc);
    let moon_geo = ecliptic_to_equatorial(scale(ecliptic_dir(mlon, mlat), mdist_km * 1000.0), eps);
    let (slon, sdist_au) = sun_geocentric_ecliptic(jd_utc);
    let sun_geo = ecliptic_to_equatorial(scale(ecliptic_dir(slon, 0.0), sdist_au * 1.495_978_707e11), eps);

    // Moon-centred inertial vectors.
    let earth_mci = scale(moon_geo, -1.0);
    let sun_mci = sub(sun_geo, moon_geo);

    let moon_rot = inertial_to_body(&moon_orientation(jd_utc));
    let earth_fixed = iau_to_render(apply(&moon_rot, unit(earth_mci)));
    let sun_fixed = iau_to_render(apply(&moon_rot, unit(sun_mci)));

    // Earth body axes in inertial -> Moon-fixed render frame.
    let earth_rot = inertial_to_body(&earth_orientation(jd_utc));
    let to_moon_fixed = |axis_inertial: V3| iau_to_render(apply(&moon_rot, axis_inertial));
    // Row i of earth_rot is Earth body axis i in inertial coords.
    let ex = to_moon_fixed(earth_rot[0]);
    let ey = to_moon_fixed(earth_rot[1]);
    let ez = to_moon_fixed(earth_rot[2]);

    let dist = norm(moon_geo);
    // Phase angle at Earth between Sun and Moon.
    let cos_phase = dot(unit(sun_geo), unit(moon_geo));
    let earth_lit = 0.5 * (1.0 + cos_phase);
    let moon_lit = 0.5 * (1.0 - dot(unit(sun_mci), unit(moon_geo)));
    LunarSky {
        jd_utc,
        earth_dir: earth_fixed,
        sun_dir: sun_fixed,
        earth_distance_m: dist,
        earth_angular_diameter_rad: 2.0 * (EARTH_RADIUS_M / dist).asin(),
        earth_illuminated_fraction: earth_lit,
        moon_illuminated_fraction: moon_lit,
        earth_axis_x: ex,
        earth_axis_y: ey,
        earth_axis_z: ez,
        sub_earth_lon_deg: earth_fixed[2].atan2(earth_fixed[0]) / DEG,
        sub_earth_lat_deg: earth_fixed[1].asin() / DEG,
    }
}


/// Unit vector in ICRS/J2000 equatorial coordinates from right ascension and declination.
pub fn icrs_unit(ra_rad: f64, dec_rad: f64) -> V3 {
    [
        dec_rad.cos() * ra_rad.cos(),
        dec_rad.cos() * ra_rad.sin(),
        dec_rad.sin(),
    ]
}

/// Transform an ICRS/J2000 direction into the Moon body-fixed **render** frame
/// (same axes as `lunar_sky`: +X lon0, +Y north, +Z lon90E).
///
/// Stars are fixed in inertial space. The apparent sky from the Moon is this
/// transform applied with the IAU lunar orientation at `jd_utc` (libration included).
pub fn moon_fixed_from_icrs(jd_utc: f64, ra_rad: f64, dec_rad: f64) -> V3 {
    let moon_rot = inertial_to_body(&moon_orientation(jd_utc));
    iau_to_render(apply(&moon_rot, icrs_unit(ra_rad, dec_rad)))
}

/// IAU inertial→body rows for the Moon at `jd_utc` (for batch star transforms).
/// Use with [`moon_fixed_dir`].
pub fn moon_iau_inertial_to_body(jd_utc: f64) -> [V3; 3] {
    inertial_to_body(&moon_orientation(jd_utc))
}

/// `iau_to_render(apply(moon_iau_inertial_to_body, v_icrs))`.
pub fn moon_fixed_dir(moon_rot: &[V3; 3], v_icrs: V3) -> V3 {
    iau_to_render(apply(moon_rot, v_icrs))
}


#[cfg(test)]
mod tests {
    use super::*;
    fn angle_deg(a: V3, b: V3) -> f64 {
        (dot(unit(a), unit(b)).clamp(-1.0, 1.0)).acos() / DEG
    }

    #[test]
    fn julian_day_known_dates() {
        assert!((julian_day_utc(2000, 1, 1, 12, 0, 0.0) - JD_J2000).abs() < 1e-9);
        assert!((julian_day_utc(2026, 1, 1, 0, 0, 0.0) - DEFAULT_EPOCH_JD_UTC).abs() < 1e-9);
    }

    #[test]
    fn meeus_moon_example_1992_apr_12() {
        let jd = julian_day_utc(1992, 4, 12, 0, 0, 0.0);
        let (lon, lat, dist) = moon_geocentric_ecliptic(jd);
        assert!((lon - 133.162_655).abs() < 1e-4, "lon {lon}");
        assert!((lat + 3.229_126).abs() < 1e-4, "lat {lat}");
        assert!((dist - 368_409.7).abs() < 0.1, "dist {dist}");
    }

    #[test]
    fn earth_stays_on_near_side_and_librates() {
        let epoch = SimEpoch::default();
        let mut max_sep = 0.0f64;
        let mut min_sep = 90.0f64;
        // Two sidereal months, daily samples.
        for day in 0..56 {
            let s = lunar_sky(epoch.jd_utc(day as f64 * 86_400.0));
            let sep = angle_deg(s.earth_dir, [1.0, 0.0, 0.0]);
            assert!(s.earth_dir[0] > 0.0, "Earth behind the Moon on day {day}");
            assert!(sep < 12.0, "sub-Earth {sep} deg from lon0/lat0 on day {day}");
            max_sep = max_sep.max(sep);
            min_sep = min_sep.min(sep);
        }
        // Libration moves the sub-Earth point by several degrees.
        assert!(max_sep - min_sep > 2.0, "libration span {}", max_sep - min_sep);
    }

    #[test]
    fn angular_size_about_1_9_deg() {
        let s = lunar_sky(DEFAULT_EPOCH_JD_UTC);
        let deg = s.earth_angular_diameter_rad / DEG;
        assert!((1.75..2.05).contains(&deg), "diameter {deg}");
    }

    #[test]
    fn phase_cycles_over_a_synodic_month() {
        let epoch = SimEpoch::default();
        let mut lo = 1.0f64;
        let mut hi = 0.0f64;
        for h in 0..(30 * 24) {
            let k = lunar_sky(epoch.jd_utc(h as f64 * 3600.0)).earth_illuminated_fraction;
            lo = lo.min(k);
            hi = hi.max(k);
        }
        assert!(lo < 0.05 && hi > 0.95, "phase range {lo}..{hi}");
    }

    #[test]
    fn earth_phase_is_opposite_moon_phase_geometry() {
        // Illuminated fraction changes between two times ~1 week apart.
        let a = lunar_sky(DEFAULT_EPOCH_JD_UTC);
        let b = lunar_sky(DEFAULT_EPOCH_JD_UTC + 7.0);
        assert!(
            (a.earth_illuminated_fraction - b.earth_illuminated_fraction).abs() > 0.1,
            "{} vs {}",
            a.earth_illuminated_fraction,
            b.earth_illuminated_fraction
        );
    }

    #[test]
    fn earth_phase_grows_after_new_earth() {
        // Day 3 is near new Earth (full Moon); the following days Earth waxes.
        let k3 = lunar_sky(DEFAULT_EPOCH_JD_UTC + 3.0).earth_illuminated_fraction;
        let k7 = lunar_sky(DEFAULT_EPOCH_JD_UTC + 7.0).earth_illuminated_fraction;
        let k10 = lunar_sky(DEFAULT_EPOCH_JD_UTC + 10.0).earth_illuminated_fraction;
        assert!(k3 < 0.02, "k3 {k3}");
        assert!(k7 > k3 && k10 > k7, "{k3} {k7} {k10}");
        // 2026-01-03 10:03 UTC is full Moon: Earth seen from the Moon is new.
        let kf = lunar_sky(julian_day_utc(2026, 1, 3, 10, 3, 0.0)).earth_illuminated_fraction;
        assert!(kf < 0.01, "full moon earth fraction {kf}");
    }

    #[test]
    fn earth_texture_rotates_about_once_per_day() {
        // Sub-Moon longitude on Earth: direction from Earth to Moon in Earth frame.
        let sub_lon = |jd: f64| {
            let s = lunar_sky(jd);
            let to_moon = scale(s.earth_dir, -1.0);
            dot(to_moon, s.earth_axis_y).atan2(dot(to_moon, s.earth_axis_x)) / DEG
        };
        let l0 = sub_lon(DEFAULT_EPOCH_JD_UTC);
        let l1 = sub_lon(DEFAULT_EPOCH_JD_UTC + 0.25);
        let mut dl = (l1 - l0).rem_euclid(360.0);
        if dl > 180.0 {
            dl -= 360.0;
        }
        // Earth rotates eastward, so the sub-Moon longitude moves westward
        // by ~90 deg in 6 h (minus the Moon's orbital motion, ~3 deg).
        assert!(dl < -75.0 && dl > -95.0, "delta lon {dl}");
    }

    #[test]
    fn earth_axes_orthonormal_and_pole_near_ecliptic_tilt() {
        let s = lunar_sky(DEFAULT_EPOCH_JD_UTC);
        for a in [s.earth_axis_x, s.earth_axis_y, s.earth_axis_z] {
            assert!((norm(a) - 1.0).abs() < 1e-9);
        }
        assert!(dot(s.earth_axis_x, s.earth_axis_z).abs() < 1e-9);
        // The render frame (+X lon0, +Y north, +Z lon90E) swaps the IAU Y/Z
        // axes, so the mapped triad is left-handed; only alignment matters.
        let c = cross(s.earth_axis_x, s.earth_axis_y);
        assert!(angle_deg(c, scale(s.earth_axis_z, -1.0)) < 1e-4);
    }

    #[test]
    fn star_dir_rotates_with_lunar_sidereal_motion() {
        // Same ICRS star at two epochs a quarter sidereal month apart must move
        // on the sky in the Moon-fixed frame (Moon rotates under fixed stars).
        let ra = 0.0_f64;
        let dec = 0.0_f64;
        let jd0 = DEFAULT_EPOCH_JD_UTC;
        let jd1 = jd0 + 6.0; // ~1/4 of 27.3 d sidereal month
        let a = moon_fixed_from_icrs(jd0, ra, dec);
        let b = moon_fixed_from_icrs(jd1, ra, dec);
        let dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        assert!(dot < 0.98, "expected noticeable sky motion, dot={dot}");
        // Norms stay unit.
        for v in [a, b] {
            let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            assert!((n - 1.0).abs() < 1e-12, "n={n}");
        }
    }

    #[test]
    fn moon_fixed_dir_matches_from_icrs() {
        let jd = DEFAULT_EPOCH_JD_UTC;
        let ra = 1.2_f64;
        let dec = -0.4_f64;
        let rot = moon_iau_inertial_to_body(jd);
        let a = moon_fixed_from_icrs(jd, ra, dec);
        let b = moon_fixed_dir(&rot, icrs_unit(ra, dec));
        for i in 0..3 {
            assert!((a[i] - b[i]).abs() < 1e-12);
        }
    }

    #[test]
    fn low_inclination_llo_full_orbit_day_night_eclipse_cycle() {
        // Propagate a low-inclination (i = 5 deg) 100x120 km LLO for one full ~118.7 min period
        // against lunar gravity and Meeus/IAU-2009 ephemeris, proving passage through:
        //   dayside (dot > 0.5, vis == 1.0) -> night (dot < -0.5) -> umbra eclipse (vis < 0.01) -> dayside.
        const MU_MOON: f64 = 4.9048695e12;
        let rp = LUNAR_OCCULT_RADIUS_M + 100_000.0;
        let ra = LUNAR_OCCULT_RADIUS_M + 120_000.0;
        let a = 0.5 * (rp + ra);
        let period_s = 2.0 * core::f64::consts::PI * (a * a * a / MU_MOON).sqrt();
        assert!((period_s / 60.0 - 118.7).abs() < 0.5, "period min = {}", period_s / 60.0);

        let epoch = SimEpoch::parse_utc_iso("2026-03-14 04:12 UTC").expect("parse epoch");
        let s0 = lunar_sky(epoch.jd_utc(0.0)).sun_dir;
        // Build an orbital plane tilted 5 deg to the lunar equator, passing over sub-solar longitude.
        let inc = 5.0_f64 * DEG;
        let sun_lon = s0[2].atan2(s0[0]);
        let r0_dir = [
            inc.cos() * sun_lon.cos(),
            inc.sin(),
            inc.cos() * sun_lon.sin(),
        ];
        // Normal to orbit plane tilted 5 deg so line of nodes aligns near the Sun.
        let orbit_n = unit([
            -inc.sin() * sun_lon.cos(),
            inc.cos(),
            -inc.sin() * sun_lon.sin(),
        ]);
        let v_dir = unit(cross(orbit_n, r0_dir));
        let vp = (MU_MOON * (2.0 / rp - 1.0 / a)).sqrt();

        let mut pos = scale(r0_dir, rp);
        let mut vel = scale(v_dir, vp);
        let dt = 10.0_f64;
        let steps = (period_s / dt).ceil() as usize;

        let mut saw_day = false;
        let mut saw_night = false;
        let mut saw_eclipse = false;
        let mut returned_day = false;
        let mut max_dot = -2.0_f64;
        let mut min_dot = 2.0_f64;
        let mut min_vis = 2.0_f64;

        let accel = |p: V3| -> V3 {
            let r2 = dot(p, p);
            let r = r2.sqrt();
            scale(p, -MU_MOON / (r2 * r))
        };

        for k in 0..=steps {
            let t_s = (k as f64) * dt;
            let sun = lunar_sky(epoch.jd_utc(t_s)).sun_dir;
            let d = dot(unit(pos), sun);
            let vis = lunar_solar_visibility(pos, sun);
            max_dot = max_dot.max(d);
            min_dot = min_dot.min(d);
            min_vis = min_vis.min(vis);
            if k < steps / 4 && d > 0.5 && (vis - 1.0).abs() < 1e-12 {
                saw_day = true;
            }
            if d < -0.5 {
                saw_night = true;
            }
            if vis < 0.01 {
                saw_eclipse = true;
            }
            if k > (steps * 3) / 4 && saw_night && d > 0.5 && (vis - 1.0).abs() < 1e-12 {
                returned_day = true;
            }
            // Velocity-Verlet step
            let a0 = accel(pos);
            let p_next = [
                pos[0] + vel[0] * dt + 0.5 * a0[0] * dt * dt,
                pos[1] + vel[1] * dt + 0.5 * a0[1] * dt * dt,
                pos[2] + vel[2] * dt + 0.5 * a0[2] * dt * dt,
            ];
            let a1 = accel(p_next);
            vel = [
                vel[0] + 0.5 * (a0[0] + a1[0]) * dt,
                vel[1] + 0.5 * (a0[1] + a1[1]) * dt,
                vel[2] + 0.5 * (a0[2] + a1[2]) * dt,
            ];
            pos = p_next;
        }
        assert!(
            saw_day && saw_night && saw_eclipse && returned_day,
            "LLO cycle incomplete: day={saw_day} night={saw_night} eclipse={saw_eclipse} ret={returned_day} dot=[{min_dot:.3}, {max_dot:.3}] min_vis={min_vis:.4}"
        );
    }

    #[test]
    fn format_jd_utc_round_trips_and_carries_cleanly() {
        let cases = [
            "2026-03-14 04:12:00 UTC",
            "2026-03-21 16:45:00 UTC",
            "2024-02-29 23:59:59 UTC",
            "2026-12-31 23:59:59 UTC",
            "2000-01-01 12:00:00 UTC",
        ];
        for s in cases {
            let ep = SimEpoch::parse_utc_iso(s).expect("parse");
            assert_eq!(format_jd_utc(ep.epoch_jd_utc), s);
        }
        // Carry test: 2026-12-31 23:59:59.7 -> 2027-01-01 00:00:00 UTC
        let jd = julian_day_utc(2026, 12, 31, 23, 59, 59.7);
        assert_eq!(format_jd_utc(jd), "2027-01-01 00:00:00 UTC");
    }
}
