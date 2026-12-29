//! Osculating Keplerian helpers for DOI gates (point-mass Moon).

use crate::constants::MOON_MU_M3_S2;
use crate::frames::{MoonCentered, Position, Vec3, Velocity};

/// Osculating orbital elements from position/velocity (two-body).
#[derive(Clone, Copy, Debug)]
pub struct OsculatingElements {
    pub sma_m: f64,
    pub eccentricity: f64,
    pub periapsis_radius_m: f64,
    pub apoapsis_radius_m: f64,
    pub radial_rate_m_s: f64,
    pub speed_m_s: f64,
}

impl OsculatingElements {
    pub fn periapsis_altitude_m(&self, moon_radius_m: f64) -> f64 {
        self.periapsis_radius_m - moon_radius_m
    }
    pub fn apoapsis_altitude_m(&self, moon_radius_m: f64) -> f64 {
        self.apoapsis_radius_m - moon_radius_m
    }
}

pub fn osculating(
    r: Position<MoonCentered>,
    v: Velocity<MoonCentered>,
) -> OsculatingElements {
    let r_vec = r.0;
    let v_vec = v.0;
    let rm = r_vec.norm();
    let speed = v_vec.norm();
    let radial_rate = if rm > 0.0 {
        r_vec.dot(v_vec) / rm
    } else {
        0.0
    };
    let h = r_vec.cross(v_vec);
    let hm = h.norm();
    let mu = MOON_MU_M3_S2;
    // eccentricity vector
    let e_vec = if rm > 0.0 && hm > 0.0 {
        v_vec.cross(h).scale(1.0 / mu) - r_vec.scale(1.0 / rm)
    } else {
        Vec3::ZERO
    };
    let e = e_vec.norm();
    let energy = 0.5 * speed * speed - mu / rm;
    let sma = if energy < 0.0 {
        -mu / (2.0 * energy)
    } else {
        f64::INFINITY
    };
    let (rp, ra) = if e < 1.0 && sma.is_finite() {
        (sma * (1.0 - e), sma * (1.0 + e))
    } else if hm > 0.0 {
        // parabolic/hyperbolic: rp = h²/μ / (1+e)
        let p = hm * hm / mu;
        (p / (1.0 + e), f64::INFINITY)
    } else {
        (rm, rm)
    };
    OsculatingElements {
        sma_m: sma,
        eccentricity: e,
        periapsis_radius_m: rp,
        apoapsis_radius_m: ra,
        radial_rate_m_s: radial_rate,
        speed_m_s: speed,
    }
}

/// Analytic ΔV (m/s) to go from circular altitude `circ_alt` to an ellipse with
/// periapsis altitude `pe_alt` and apoapsis = circular altitude (burn at apo).
pub fn doi_delta_v_analytic(moon_radius_m: f64, circ_alt_m: f64, pe_alt_m: f64) -> f64 {
    let ra = moon_radius_m + circ_alt_m;
    let rp = moon_radius_m + pe_alt_m;
    let a = 0.5 * (ra + rp);
    let v_circ = (MOON_MU_M3_S2 / ra).sqrt();
    let v_a = (MOON_MU_M3_S2 * (2.0 / ra - 1.0 / a)).sqrt();
    v_circ - v_a
}

fn stumpff_c(z: f64) -> f64 {
    if z > 1e-6 {
        (1.0 - z.sqrt().cos()) / z
    } else if z < -1e-6 {
        ((-z).sqrt().cosh() - 1.0) / (-z)
    } else {
        0.5 - z / 24.0 + z * z / 720.0 - z * z * z / 40_320.0
    }
}

fn stumpff_s(z: f64) -> f64 {
    if z > 1e-6 {
        let s = z.sqrt();
        (s - s.sin()) / (s * s * s)
    } else if z < -1e-6 {
        let s = (-z).sqrt();
        (s.sinh() - s) / (s * s * s)
    } else {
        1.0 / 6.0 - z / 120.0 + z * z / 5_040.0 - z * z * z / 362_880.0
    }
}

fn propagate_kepler_step(r0: [f64; 3], v0: [f64; 3], dt_s: f64, mu: f64) -> ([f64; 3], [f64; 3]) {
    if dt_s.abs() < 1e-12 {
        return (r0, v0);
    }
    let r0_m = (r0[0] * r0[0] + r0[1] * r0[1] + r0[2] * r0[2]).sqrt();
    if r0_m < 1.0 || mu <= 0.0 {
        return (r0, v0);
    }
    let v0_sq = v0[0] * v0[0] + v0[1] * v0[1] + v0[2] * v0[2];
    let rv0 = r0[0] * v0[0] + r0[1] * v0[1] + r0[2] * v0[2];
    let sqrt_mu = mu.sqrt();
    let alpha = 2.0 / r0_m - v0_sq / mu; // 1 / a (>0 elliptical, 0 parabolic, <0 hyperbolic)

    // Initial guess for universal anomaly chi (Curtis Algorithm 3.3).
    let mut chi = if alpha > 1e-12 {
        sqrt_mu * dt_s.abs() * alpha * dt_s.signum()
    } else if alpha < -1e-12 {
        let a = 1.0 / alpha;
        let denom = rv0 + dt_s.signum() * (-mu * a).sqrt() * (1.0 - r0_m * alpha);
        let ratio = (-2.0 * mu * alpha * dt_s) / denom.abs().max(1e-9);
        dt_s.signum() * (-a).sqrt() * ratio.max(1e-12).ln()
    } else {
        let h_x = r0[1] * v0[2] - r0[2] * v0[1];
        let h_y = r0[2] * v0[0] - r0[0] * v0[2];
        let h_z = r0[0] * v0[1] - r0[1] * v0[0];
        let h = (h_x * h_x + h_y * h_y + h_z * h_z).sqrt().max(1.0);
        let p = h * h / mu;
        let s = 0.5 * (std::f64::consts::FRAC_PI_2 - (3.0 * (mu / (p * p * p)).sqrt() * dt_s).atan());
        let w = (s.tan().cbrt()).atan();
        p.sqrt() * 2.0 / (2.0 * w).tan()
    };

    let rv0_s = rv0 / sqrt_mu;
    for _ in 0..64 {
        let chi2 = chi * chi;
        let z = alpha * chi2;
        let c = stumpff_c(z);
        let s = stumpff_s(z);
        let f_val = rv0_s * chi2 * c + (1.0 - alpha * r0_m) * chi2 * chi * s + r0_m * chi
            - sqrt_mu * dt_s;
        let df_val = rv0_s * chi * (1.0 - alpha * chi2 * s)
            + (1.0 - alpha * r0_m) * chi2 * c
            + r0_m;
        if df_val.abs() < 1e-15 {
            break;
        }
        let dchi = f_val / df_val;
        chi -= dchi;
        if dchi.abs() <= 1e-12 * chi.abs().max(1.0) {
            break;
        }
    }

    let chi2 = chi * chi;
    let z = alpha * chi2;
    let c = stumpff_c(z);
    let s = stumpff_s(z);

    let f = 1.0 - chi2 * c / r0_m;
    let g = dt_s - chi2 * chi * s / sqrt_mu;
    let r = [
        f * r0[0] + g * v0[0],
        f * r0[1] + g * v0[1],
        f * r0[2] + g * v0[2],
    ];
    let r_m = (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]).sqrt().max(1.0);
    let f_dot = sqrt_mu / (r_m * r0_m) * (alpha * chi2 * chi * s - chi);
    let g_dot = 1.0 - chi2 * c / r_m;
    let v = [
        f_dot * r0[0] + g_dot * v0[0],
        f_dot * r0[1] + g_dot * v0[1],
        f_dot * r0[2] + g_dot * v0[2],
    ];
    (r, v)
}

/// Analytic two-body universal-variable Keplerian propagator in `f64`.
/// Sub-steps large `dt_s` (above ~1/4 period) for guaranteed convergence on
/// circular, elliptical, and hyperbolic trajectories.
pub fn propagate_kepler(r0: [f64; 3], v0: [f64; 3], dt_s: f64, mu: f64) -> ([f64; 3], [f64; 3]) {
    if dt_s.abs() < 1e-12 {
        return (r0, v0);
    }
    let r0_m = (r0[0] * r0[0] + r0[1] * r0[1] + r0[2] * r0[2]).sqrt().max(1.0);
    let v0_sq = v0[0] * v0[0] + v0[1] * v0[1] + v0[2] * v0[2];
    let alpha = 2.0 / r0_m - v0_sq / mu;
    let max_step = if alpha > 1e-12 {
        let a = 1.0 / alpha;
        let period = std::f64::consts::TAU * (a * a * a / mu).sqrt();
        (period * 0.25).max(1.0)
    } else {
        dt_s.abs().max(1.0)
    };
    let steps = (dt_s.abs() / max_step).ceil().clamp(1.0, 2048.0) as usize;
    let h = dt_s / steps as f64;
    let (mut r, mut v) = (r0, v0);
    for _ in 0..steps {
        let (rn, vn) = propagate_kepler_step(r, v, h, mu);
        r = rn;
        v = vn;
    }
    (r, v)
}

/// Complete two-body Keplerian orbital elements and 3D MCI landmark positions
/// (Y-up Moon-Centered Inertial frame: `+Y` Lunar North Pole, `+X` `0° E`, `+Z` `90° E`).
#[derive(Clone, Copy, Debug)]
pub struct FullOrbitalElements {
    pub speed_mps: f64,
    pub apoapsis_alt_m: f64,
    pub periapsis_alt_m: f64,
    pub period_s: Option<f64>,
    pub time_to_ap_s: Option<f64>,
    pub time_to_pe_s: Option<f64>,
    pub sma_m: f64,
    pub inclination_deg: f64,
    pub eccentricity: f64,
    pub lan_deg: f64,
    pub arg_pe_deg: f64,
    pub true_anomaly_deg: f64,
    pub is_suborbital: bool,
    pub ap_pos_mci: Option<[f64; 3]>,
    pub pe_pos_mci: Option<[f64; 3]>,
    pub an_pos_mci: Option<[f64; 3]>,
    pub dn_pos_mci: Option<[f64; 3]>,
    pub impact_pos_mci: Option<[f64; 3]>,
    pub time_to_impact_s: Option<f64>,
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn norm3(a: [f64; 3]) -> f64 {
    dot3(a, a).sqrt()
}

fn scale3(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn unit3(a: [f64; 3], fallback: [f64; 3]) -> [f64; 3] {
    let n = norm3(a);
    if n > 1e-12 {
        scale3(a, 1.0 / n)
    } else {
        fallback
    }
}

/// Compute full classical orbital elements, `Ap`/`Pe`/`AN`/`DN` 3D MCI positions,
/// and suborbital surface impact point (when `periapsis_alt_m < 0`).
pub fn full_orbital_elements(
    r_mci: [f64; 3],
    v_mci: [f64; 3],
    moon_radius_m: f64,
) -> FullOrbitalElements {
    let mu = MOON_MU_M3_S2;
    let rm = norm3(r_mci).max(1.0);
    let speed = norm3(v_mci);
    let r_hat = scale3(r_mci, 1.0 / rm);

    let h = cross3(r_mci, v_mci);
    let hm = norm3(h);
    let p_semi = (hm * hm) / mu;

    // Prograde orbital pole in Y-up MCI (`+X = 0°E`, `+Z = 90°E`, `+Y = North Pole`):
    // eastward equatorial orbit has `r × v` along `-Y`, so `k_orb = -h_hat` points `+Y`.
    let k_orb = if hm > 1e-6 {
        scale3(h, -1.0 / hm)
    } else {
        [0.0, 1.0, 0.0]
    };
    let pole = [0.0, 1.0, 0.0];
    let inc_rad = k_orb[1].clamp(-1.0, 1.0).acos();
    let inclination_deg = inc_rad.to_degrees();

    // Ascending node vector (`y = 0`, crossing northward `vy > 0`): `k_orb × pole`.
    let n_vec = cross3(k_orb, pole);
    let nm = norm3(n_vec);
    let n_hat = if nm > 1e-6 {
        scale3(n_vec, 1.0 / nm)
    } else {
        [1.0, 0.0, 0.0]
    };
    let lan_deg = if nm > 1e-6 {
        n_hat[2].atan2(n_hat[0]).to_degrees().rem_euclid(360.0)
    } else {
        0.0
    };

    // Eccentricity vector pointing toward periapsis.
    let e_vec = if hm > 1e-6 {
        sub3(scale3(cross3(v_mci, h), 1.0 / mu), r_hat)
    } else {
        scale3(r_hat, -1.0)
    };
    let e = norm3(e_vec);

    let energy = 0.5 * speed * speed - mu / rm;
    let sma = if energy.abs() > 1e-12 {
        -mu / (2.0 * energy)
    } else {
        f64::INFINITY
    };

    let (rp, ra) = if e < 1.0 - 1e-9 && sma.is_finite() && sma > 0.0 {
        (sma * (1.0 - e), sma * (1.0 + e))
    } else if hm > 1e-6 {
        (p_semi / (1.0 + e), f64::INFINITY)
    } else {
        // Purely radial trajectory: apoapsis is max height, periapsis is 0 (center of Moon).
        let r_max = if energy < 0.0 { -mu / energy } else { f64::INFINITY };
        (0.0, r_max)
    };

    // In-plane basis: `p_hat` toward periapsis, `q_hat = p_hat × k_orb` along prograde motion.
    let p_hat = if e > 1e-7 {
        scale3(e_vec, 1.0 / e)
    } else if nm > 1e-6 {
        n_hat
    } else {
        r_hat
    };
    let q_hat = unit3(cross3(p_hat, k_orb), [0.0, 0.0, 1.0]);

    let n_perp = unit3(cross3(n_hat, k_orb), q_hat);
    let arg_pe_deg = if e > 1e-7 && nm > 1e-6 {
        dot3(p_hat, n_perp)
            .atan2(dot3(p_hat, n_hat))
            .to_degrees()
            .rem_euclid(360.0)
    } else if e > 1e-7 {
        p_hat[2].atan2(p_hat[0]).to_degrees().rem_euclid(360.0)
    } else {
        0.0
    };

    let nu_rad = dot3(r_hat, q_hat)
        .atan2(dot3(r_hat, p_hat))
        .rem_euclid(std::f64::consts::TAU);
    let true_anomaly_deg = nu_rad.to_degrees();

    let is_elliptic = e < 1.0 - 1e-7 && sma.is_finite() && sma > 0.0;
    let period_s = if is_elliptic {
        Some(std::f64::consts::TAU * (sma * sma * sma / mu).sqrt())
    } else {
        None
    };

    // Mean anomaly and time to Ap / Pe for elliptical orbits (quadrant-safe atan2).
    let (time_to_ap_s, time_to_pe_s, mean_anom_now) = if let Some(period) = period_s {
        let ecc_anom = ((1.0 - e * e).max(0.0).sqrt() * nu_rad.sin())
            .atan2(e + nu_rad.cos())
            .rem_euclid(std::f64::consts::TAU);
        let mean_anom = (ecc_anom - e * ecc_anom.sin()).rem_euclid(std::f64::consts::TAU);
        let n_motion = std::f64::consts::TAU / period;
        let d_pe = (std::f64::consts::TAU - mean_anom).rem_euclid(std::f64::consts::TAU);
        let d_ap = (std::f64::consts::PI - mean_anom).rem_euclid(std::f64::consts::TAU);
        (Some(d_ap / n_motion), Some(d_pe / n_motion), Some(mean_anom))
    } else {
        (None, None, None)
    };

    let ap_pos_mci = if is_elliptic && ra.is_finite() {
        Some(scale3(p_hat, -ra))
    } else {
        None
    };
    let pe_pos_mci = if rp > 1.0 && rp.is_finite() {
        Some(scale3(p_hat, rp))
    } else {
        None
    };

    // Ascending / descending nodes (meaningful when inclination is between 0.5° and 179.5°).
    let (an_pos_mci, dn_pos_mci) = if (0.5..=179.5).contains(&inclination_deg) && hm > 1e-6 {
        let nu_an = (-arg_pe_deg.to_radians()).rem_euclid(std::f64::consts::TAU);
        let nu_dn = (std::f64::consts::PI - arg_pe_deg.to_radians()).rem_euclid(std::f64::consts::TAU);
        let d_an = 1.0 + e * nu_an.cos();
        let d_dn = 1.0 + e * nu_dn.cos();
        let an = if d_an > 1e-4 {
            let r_an = p_semi / d_an;
            (r_an > moon_radius_m * 0.999).then(|| scale3(n_hat, r_an))
        } else {
            None
        };
        let dn = if d_dn > 1e-4 {
            let r_dn = p_semi / d_dn;
            (r_dn > moon_radius_m * 0.999).then(|| scale3(n_hat, -r_dn))
        } else {
            None
        };
        (an, dn)
    } else {
        (None, None)
    };

    let is_suborbital = rp < moon_radius_m;

    // Suborbital surface impact point and ETA (descending branch where r(nu) == moon_radius_m).
    let (impact_pos_mci, time_to_impact_s) = if is_suborbital && rm > moon_radius_m + 5.0 {
        if hm > 1e-4 && e > 1e-6 {
            let cos_nu_imp = ((p_semi / moon_radius_m) - 1.0) / e;
            if (-1.0..=1.0).contains(&cos_nu_imp) {
                // Descending impact is in (PI, 2*PI) where dr/dt < 0.
                let nu_imp = std::f64::consts::TAU - cos_nu_imp.acos();
                let imp_dir = add3(scale3(p_hat, nu_imp.cos()), scale3(q_hat, nu_imp.sin()));
                let imp_pos = scale3(unit3(imp_dir, r_hat), moon_radius_m);
                let dt_imp = if let (Some(period), Some(m_now)) = (period_s, mean_anom_now) {
                    let e_imp = ((1.0 - e * e).max(0.0).sqrt() * nu_imp.sin())
                        .atan2(e + nu_imp.cos())
                        .rem_euclid(std::f64::consts::TAU);
                    let m_imp = (e_imp - e * e_imp.sin()).rem_euclid(std::f64::consts::TAU);
                    let dm = (m_imp - m_now).rem_euclid(std::f64::consts::TAU);
                    Some(dm / (std::f64::consts::TAU / period))
                } else {
                    None
                };
                (Some(imp_pos), dt_imp)
            } else {
                (Some(scale3(r_hat, moon_radius_m)), None)
            }
        } else {
            // Nearly vertical drop: impact right beneath craft.
            let imp_pos = scale3(r_hat, moon_radius_m);
            let vr = dot3(r_hat, v_mci);
            let g_local = mu / (rm * rm);
            let h_alt = (rm - moon_radius_m).max(0.0);
            let disc = (vr * vr + 2.0 * g_local * h_alt).max(0.0);
            let dt = (vr + disc.sqrt()) / g_local.max(1e-6);
            (Some(imp_pos), Some(dt.max(0.0)))
        }
    } else {
        (None, None)
    };

    FullOrbitalElements {
        speed_mps: speed,
        apoapsis_alt_m: ra - moon_radius_m,
        periapsis_alt_m: rp - moon_radius_m,
        period_s,
        time_to_ap_s,
        time_to_pe_s,
        sma_m: sma,
        inclination_deg,
        eccentricity: e,
        lan_deg,
        arg_pe_deg,
        true_anomaly_deg,
        is_suborbital,
        ap_pos_mci,
        pe_pos_mci,
        an_pos_mci,
        dn_pos_mci,
        impact_pos_mci,
        time_to_impact_s,
    }
}

/// Sample a true-scale 3D Keplerian orbit polyline in MCI metres.
///
/// - For closed non-impacting orbits: returns `samples + 1` points covering the full 360° loop.
/// - For suborbital trajectories: returns points along the forward arc from the current
///   spacecraft position down to the surface impact point (`r == moon_radius_m`).
pub fn sample_orbit_trajectory(
    r_mci: [f64; 3],
    v_mci: [f64; 3],
    moon_radius_m: f64,
    samples: usize,
) -> Vec<[f64; 3]> {
    let n_pts = samples.clamp(24, 512);
    let mu = MOON_MU_M3_S2;
    let elems = full_orbital_elements(r_mci, v_mci, moon_radius_m);
    let rm = norm3(r_mci).max(1.0);
    let r_hat = scale3(r_mci, 1.0 / rm);
    let h = cross3(r_mci, v_mci);
    let hm = norm3(h);

    if hm < 1e-4 {
        // Pure vertical trajectory: draw line from current position down to surface impact.
        let mut pts = Vec::with_capacity(16);
        let target = scale3(r_hat, moon_radius_m);
        for i in 0..=15 {
            let t = i as f64 / 15.0;
            pts.push([
                r_mci[0] + (target[0] - r_mci[0]) * t,
                r_mci[1] + (target[1] - r_mci[1]) * t,
                r_mci[2] + (target[2] - r_mci[2]) * t,
            ]);
        }
        return pts;
    }

    let p_semi = (hm * hm) / mu;
    let k_orb = scale3(h, -1.0 / hm);
    let e_vec = sub3(scale3(cross3(v_mci, h), 1.0 / mu), r_hat);
    let e = elems.eccentricity;
    let p_hat = if e > 1e-7 {
        scale3(e_vec, 1.0 / e)
    } else {
        r_hat
    };
    let q_hat = unit3(cross3(p_hat, k_orb), [0.0, 0.0, 1.0]);
    let nu_now = elems.true_anomaly_deg.to_radians();

    if !elems.is_suborbital && e < 1.0 - 1e-7 {
        // Full closed elliptical orbit starting at current true anomaly.
        let mut pts = Vec::with_capacity(n_pts + 1);
        for i in 0..=n_pts {
            let nu = nu_now + std::f64::consts::TAU * (i as f64 / n_pts as f64);
            let r_len = p_semi / (1.0 + e * nu.cos()).max(1e-5);
            let dir = add3(scale3(p_hat, nu.cos()), scale3(q_hat, nu.sin()));
            pts.push(scale3(dir, r_len));
        }
        return pts;
    }

    if elems.is_suborbital && rm > moon_radius_m + 5.0 && e > 1e-6 {
        let cos_nu_imp = (((p_semi / moon_radius_m) - 1.0) / e).clamp(-1.0, 1.0);
        let nu_imp = std::f64::consts::TAU - cos_nu_imp.acos();
        let dnu = (nu_imp - nu_now).rem_euclid(std::f64::consts::TAU);
        let mut pts = Vec::with_capacity(n_pts + 1);
        for i in 0..=n_pts {
            let nu = nu_now + dnu * (i as f64 / n_pts as f64);
            let r_len = (p_semi / (1.0 + e * nu.cos()).max(1e-5)).max(moon_radius_m);
            let dir = add3(scale3(p_hat, nu.cos()), scale3(q_hat, nu.sin()));
            pts.push(scale3(dir, r_len));
        }
        return pts;
    }

    // Hyperbolic / escape arc: propagate forward & backward over a finite span.
    let mut pts = Vec::with_capacity(n_pts + 1);
    let span_s = 7_200.0;
    for i in 0..=n_pts {
        let dt = -0.25 * span_s + span_s * (i as f64 / n_pts as f64);
        let (rp, _) = propagate_kepler(r_mci, v_mci, dt, mu);
        if norm3(rp) >= moon_radius_m * 0.995 {
            pts.push(rp);
        }
    }
    pts
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constants::MOON_RADIUS_M;

    #[test]
    fn kepler_1000x_propagation_conserves_energy_and_closes_orbit() {
        let rp = MOON_RADIUS_M + 100_000.0;
        let ra = MOON_RADIUS_M + 120_000.0;
        let a = 0.5 * (rp + ra);
        let mu = MOON_MU_M3_S2;
        let vp = (mu * (2.0 / rp - 1.0 / a)).sqrt();
        let period = std::f64::consts::TAU * (a * a * a / mu).sqrt();

        let r0 = [rp, 0.0, 0.0];
        let v0 = [0.0, 0.0, vp];
        let e0 = 0.5 * vp * vp - mu / rp;
        let h0 = rp * vp;

        // Step with dt = 50 s (equivalent to 1000x warp at 20 fps) across 1 and 5 orbits.
        for orbits in [1usize, 5usize] {
            let total = period * orbits as f64;
            let mut r = r0;
            let mut v = v0;
            let mut t = 0.0;
            while t < total {
                let dt = (total - t).min(50.0);
                let (rn, vn) = propagate_kepler(r, v, dt, mu);
                r = rn;
                v = vn;
                t += dt;
            }
            let dr = ((r[0] - r0[0]).powi(2) + (r[1] - r0[1]).powi(2) + (r[2] - r0[2]).powi(2)).sqrt();
            let rm = (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]).sqrt();
            let vm2 = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
            let e1 = 0.5 * vm2 - mu / rm;
            let hx = r[1] * v[2] - r[2] * v[1];
            let hy = r[2] * v[0] - r[0] * v[2];
            let hz = r[0] * v[1] - r[1] * v[0];
            let h1 = (hx * hx + hy * hy + hz * hz).sqrt();
            assert!(dr < 0.5, "{orbits} orbits closure dr={dr:.6} m");
            assert!(((e1 - e0) / e0).abs() < 1e-9, "energy drift {}", (e1 - e0) / e0);
            assert!(((h1 - h0) / h0).abs() < 1e-9, "h drift {}", (h1 - h0) / h0);
        }
    }

    #[test]
    fn full_orbital_elements_recover_inclination_apsides_and_suborbital_impact() {
        let rp = MOON_RADIUS_M + 100_000.0;
        let ra = MOON_RADIUS_M + 300_000.0;
        let a = 0.5 * (rp + ra);
        let mu = MOON_MU_M3_S2;
        let vp = (mu * (2.0 / rp - 1.0 / a)).sqrt();
        let inc_deg = 28.5_f64;
        let inc = inc_deg.to_radians();
        // Start at periapsis on equator at 0° E, heading eastward & northward at 28.5° inclination.
        let r0 = [rp, 0.0, 0.0];
        let v0 = [0.0, vp * inc.sin(), vp * inc.cos()];

        let el = full_orbital_elements(r0, v0, MOON_RADIUS_M);
        assert!((el.inclination_deg - inc_deg).abs() < 1e-4, "inc={}", el.inclination_deg);
        assert!((el.periapsis_alt_m - 100_000.0).abs() < 1.0, "pe={}", el.periapsis_alt_m);
        assert!((el.apoapsis_alt_m - 300_000.0).abs() < 1.0, "ap={}", el.apoapsis_alt_m);
        assert!(!el.is_suborbital);
        assert!(el.ap_pos_mci.is_some() && el.pe_pos_mci.is_some());
        assert!(el.an_pos_mci.is_some() && el.dn_pos_mci.is_some());
        assert!(el.impact_pos_mci.is_none());
        let pts = sample_orbit_trajectory(r0, v0, MOON_RADIUS_M, 128);
        assert_eq!(pts.len(), 129);

        // Suborbital PDI-like state: 15 km altitude, slower than circular speed -> impact marker!
        let r_sub = [MOON_RADIUS_M + 15_000.0, 0.0, 0.0];
        let v_sub = [0.0, 0.0, 1_450.0];
        let el_sub = full_orbital_elements(r_sub, v_sub, MOON_RADIUS_M);
        assert!(el_sub.is_suborbital);
        let imp = el_sub.impact_pos_mci.expect("suborbital impact marker");
        let imp_r = (imp[0] * imp[0] + imp[1] * imp[1] + imp[2] * imp[2]).sqrt();
        assert!((imp_r - MOON_RADIUS_M).abs() < 10.0, "impact must lie on Moon surface, r={imp_r}");
        assert!(el_sub.time_to_impact_s.unwrap_or(0.0) > 10.0);
    }
}
