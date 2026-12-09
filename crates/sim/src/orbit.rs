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
