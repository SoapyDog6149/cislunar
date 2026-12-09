//! Lunar gravity models for assumption toggles.
//!
//! - Point mass: handoff μ.
//! - GRAIL low-degree: GRGM1200A C20, C30, C22, S22 (fully normalized → unnormalized).
//! - Mascons: **TBD** — positions/masses not specified in the reachable handoff text.

use crate::config::GravityMode;
use crate::constants::{MOON_MU_M3_S2, MOON_SIDEREAL_RATE_RAD_S};
use crate::frames::{MoonCentered, Vec3};

/// GRAIL GRGM1200A reference radius (m). Harmonic terms only; geometric
/// altitude still uses `constants::MOON_RADIUS_M` (1_737_400).
pub const GRAIL_R_REF_M: f64 = 1_738_000.0;

/// Fully-normalized coefficients from `gggrx_1200a_sha.tab` (GRGM1200A):
/// ```text
/// (2,0) C̄20 = -9.0884339347424299e-05
/// (2,2) C̄22 =  3.4673096470696298e-05  S̄22 = 9.0791898343722900e-10
/// (3,0) C̄30 = -3.1973308084610398e-06
/// ```
/// Unnormalized: C_nm = C̄_nm · N_nm,
/// N_nm = √[(2−δ₀ₘ)(2n+1)(n−m)!/(n+m)!].
#[derive(Clone, Copy, Debug)]
pub struct GrailLowDegree {
    pub mu_m3_s2: f64,
    pub r_ref_m: f64,
    pub c20: f64,
    pub c30: f64,
    pub c22: f64,
    pub s22: f64,
}

impl GrailLowDegree {
    pub fn grgm1200a_low_degree() -> Self {
        let n20 = 5.0_f64.sqrt();
        let n22 = (5.0_f64 / 12.0).sqrt();
        let n30 = 7.0_f64.sqrt();
        let cbar20 = -9.088_433_934_742_429_9e-5;
        let cbar22 = 3.467_309_647_069_629_8e-5;
        let sbar22 = 9.079_189_834_372_290_0e-10;
        let cbar30 = -3.197_330_808_461_039_8e-6;
        Self {
            mu_m3_s2: MOON_MU_M3_S2,
            r_ref_m: GRAIL_R_REF_M,
            c20: cbar20 * n20,
            c30: cbar30 * n30,
            c22: cbar22 * n22,
            s22: sbar22 * n22,
        }
    }

    pub fn j2(self) -> f64 {
        -self.c20
    }
    pub fn j3(self) -> f64 {
        -self.c30
    }
}

/// Gravity field + optional sidereal rotation of the Moon-fixed frame.
#[derive(Clone, Copy, Debug)]
pub struct GravityModel {
    pub mode: GravityMode,
    pub lunar_sidereal_rotation: bool,
    pub grail: GrailLowDegree,
}

impl GravityModel {
    pub fn from_toggles(mode: GravityMode, lunar_sidereal_rotation: bool) -> Self {
        Self {
            mode,
            lunar_sidereal_rotation,
            grail: GrailLowDegree::grgm1200a_low_degree(),
        }
    }

    pub fn point_mass() -> Self {
        Self::from_toggles(GravityMode::PointMass, false)
    }

    /// Mascon table is not populated (TBD).
    pub fn mascons_available(self) -> bool {
        false
    }

    /// Acceleration in MCI (m/s²) at position `r_mci` and time `t_s`.
    pub fn acceleration(&self, r_mci: Vec3<MoonCentered>, t_s: f64) -> Vec3<MoonCentered> {
        match self.mode {
            GravityMode::PointMass => point_mass(r_mci, self.grail.mu_m3_s2),
            GravityMode::GrailLowDegree | GravityMode::GrailPlusMascons => {
                // Mascons: identical to low-degree until positions are specified.
                let r_fixed = if self.lunar_sidereal_rotation {
                    rotate_about_z(r_mci, -MOON_SIDEREAL_RATE_RAD_S * t_s)
                } else {
                    r_mci
                };
                let a_fixed = grail_low_degree_accel(r_fixed, &self.grail);
                if self.lunar_sidereal_rotation {
                    rotate_about_z(a_fixed, MOON_SIDEREAL_RATE_RAD_S * t_s)
                } else {
                    a_fixed
                }
            }
        }
    }
}

fn point_mass(pos: Vec3<MoonCentered>, mu: f64) -> Vec3<MoonCentered> {
    let r2 = pos.dot(pos);
    if r2 == 0.0 {
        return Vec3::ZERO;
    }
    let r = r2.sqrt();
    pos.scale(-mu / (r2 * r))
}

fn rotate_about_z(v: Vec3<MoonCentered>, angle: f64) -> Vec3<MoonCentered> {
    let (s, c) = angle.sin_cos();
    Vec3::new(c * v.x - s * v.y, s * v.x + c * v.y, v.z)
}

/// Unnormalized spherical-harmonic acceleration: point mass + J2 + J3 + C22/S22.
///
/// J2/J3: Vallado-style closed forms. C22/S22: potential
/// `V = μ Re² r^{-5} · 3 [C22(x²−y²) + S22(2xy)]`, then `a = ∇V`.
fn grail_low_degree_accel(r: Vec3<MoonCentered>, g: &GrailLowDegree) -> Vec3<MoonCentered> {
    let x = r.x;
    let y = r.y;
    let z = r.z;
    let r2 = x * x + y * y + z * z;
    if r2 == 0.0 {
        return Vec3::ZERO;
    }
    let rm = r2.sqrt();
    let mu = g.mu_m3_s2;
    let re = g.r_ref_m;
    let zr = z / rm;
    let j2 = -g.c20;
    let j3 = -g.c30;

    // Point mass
    let mut ax = -mu * x / (r2 * rm);
    let mut ay = -mu * y / (r2 * rm);
    let mut az = -mu * z / (r2 * rm);

    // J2 — Vallado: factor uses μ/r³ (= μ/(r²·r)), not μ/r².
    let mur3 = mu / (r2 * rm);
    let f2 = 1.5 * j2 * (re / rm).powi(2) * mur3;
    ax += f2 * x * (5.0 * zr * zr - 1.0);
    ay += f2 * y * (5.0 * zr * zr - 1.0);
    az += f2 * z * (5.0 * zr * zr - 3.0);

    // J3 (Vallado-style, μ/r³)
    let f3 = 0.5 * j3 * (re / rm).powi(3) * mur3;
    ax += f3 * 5.0 * x * (7.0 * zr.powi(3) - 3.0 * zr);
    ay += f3 * 5.0 * y * (7.0 * zr.powi(3) - 3.0 * zr);
    az += f3 * 3.0 * rm * (35.0 / 3.0 * zr.powi(4) - 10.0 * zr * zr + 1.0);

    // C22 / S22: V = 3 μ Re² r^{-5} [C22(x²−y²) + S22(2xy)]
    let vcoeff = mu * re * re / (rm.powi(5));
    let txx = g.c22 * (x * x - y * y) + g.s22 * (2.0 * x * y);
    let dt_dx = 2.0 * g.c22 * x + 2.0 * g.s22 * y;
    let dt_dy = -2.0 * g.c22 * y + 2.0 * g.s22 * x;
    ax += 3.0 * vcoeff * dt_dx - 15.0 * vcoeff * txx * x / r2;
    ay += 3.0 * vcoeff * dt_dy - 15.0 * vcoeff * txx * y / r2;
    az += -15.0 * vcoeff * txx * z / r2;

    Vec3::new(ax, ay, az)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grail_j2_near_2p03e4() {
        let g = GrailLowDegree::grgm1200a_low_degree();
        assert!((g.j2() - 2.032e-4).abs() < 1e-6, "J2={}", g.j2());
    }

    #[test]
    fn point_mass_matches_inverse_square() {
        let g = GravityModel::point_mass();
        let r = Vec3::new(MOON_MU_M3_S2.powf(1.0 / 3.0), 0.0, 0.0); // arbitrary
        let a = g.acceleration(r, 0.0);
        let expect = -MOON_MU_M3_S2 / r.norm().powi(2);
        assert!((a.x - expect).abs() < 1e-6);
        assert!(a.y.abs() < 1e-12 && a.z.abs() < 1e-12);
    }

    #[test]
    fn grail_adds_perturbation_off_equator() {
        let g = GravityModel::from_toggles(GravityMode::GrailLowDegree, false);
        let r = Vec3::new(1_800_000.0, 0.0, 200_000.0);
        let a_pm = point_mass(r, MOON_MU_M3_S2);
        let a = g.acceleration(r, 0.0);
        let diff = (a - a_pm).norm();
        assert!(diff > 1e-6, "expected J2/J3 perturbation, diff={diff}");
        assert!(diff < 1.0, "perturbation should be small vs lunar g, diff={diff}");
    }

    #[test]
    fn mascons_flagged_unavailable() {
        let g = GravityModel::from_toggles(GravityMode::GrailPlusMascons, true);
        assert!(!g.mascons_available());
    }
}
