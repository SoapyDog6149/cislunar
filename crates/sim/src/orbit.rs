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
}
