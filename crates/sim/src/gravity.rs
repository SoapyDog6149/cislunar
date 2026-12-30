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


// ---------------------------------------------------------------------------
// Phase 10: Opt-in High-Order Lunar Spherical Harmonics (Pines / Cunningham)
//           & Documented Mascon Point-Mass Anomalies
// ---------------------------------------------------------------------------

use serde::{Deserialize, Serialize};

/// Single spherical harmonic coefficient entry (n, m, C_nm, S_nm).
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct HarmonicCoeff {
    pub n: usize,
    pub m: usize,
    pub c: f64,
    pub s: f64,
}

/// Subsurface lunar mascon point-mass anomaly in Moon-fixed coordinates.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MasconAnomaly {
    pub name: String,
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub depth_m: f64,
    pub gm_m3_s2: f64,
}

impl MasconAnomaly {
    /// Position of the buried mascon center in Moon-fixed Cartesian coordinates (m).
    pub fn position_moon_fixed_m(&self, r_surface_m: f64) -> [f64; 3] {
        let r = (r_surface_m - self.depth_m).max(100_000.0);
        let lat = self.lat_deg.to_radians();
        let lon = self.lon_deg.to_radians();
        let cl = lat.cos();
        [r * cl * lon.cos(), r * cl * lon.sin(), r * lat.sin()]
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
struct HarmonicsTomlFile {
    #[serde(default = "default_lunar_mu")]
    mu_m3_s2: f64,
    #[serde(default = "default_grail_r_ref")]
    r_ref_m: f64,
    #[serde(default = "default_true")]
    normalized: bool,
    #[serde(default)]
    harmonics: Vec<HarmonicCoeff>,
    #[serde(default)]
    mascons: Vec<MasconAnomaly>,
}

fn default_lunar_mu() -> f64 {
    MOON_MU_M3_S2
}
fn default_grail_r_ref() -> f64 {
    GRAIL_R_REF_M
}
fn default_true() -> bool {
    true
}

/// Dense lower-triangular table of unnormalized Stokes coefficients + mascons
/// for singularity-free Pines (1973) evaluation up to arbitrary degree/order.
#[derive(Clone, Debug)]
pub struct LunarHarmonicsTable {
    pub mu_m3_s2: f64,
    pub r_ref_m: f64,
    pub max_degree: usize,
    /// Unnormalized C_nm indexed by idx(n, m) = n*(n+1)/2 + m.
    c_unnorm: Vec<f64>,
    /// Unnormalized S_nm indexed by idx(n, m) = n*(n+1)/2 + m.
    s_unnorm: Vec<f64>,
    pub mascons: Vec<MasconAnomaly>,
    mascon_pos_fixed: Vec<[f64; 3]>,
}

#[inline]
fn tri_idx(n: usize, m: usize) -> usize {
    n * (n + 1) / 2 + m
}

/// Conversion factor N_nm such that `C_unnorm = C_bar * N_nm`,
/// where `N_nm = sqrt((2 - delta_0m) * (2n + 1) * (n - m)! / (n + m)!)`.
fn norm_to_unnorm_factor(n: usize, m: usize) -> f64 {
    let k = if m == 0 { 1.0 } else { 2.0 };
    // Compute (n-m)! / (n+m)! iteratively to avoid f64 overflow at degree 20+.
    let mut ratio = 1.0_f64;
    for j in (n - m + 1)..=(n + m) {
        ratio /= j as f64;
    }
    (k * (2 * n + 1) as f64 * ratio).sqrt()
}

impl LunarHarmonicsTable {
    /// Built-in GRGM1200A / LP165P lunar harmonics + 8 documented mascons.
    pub fn builtin_grgm1200() -> Self {
        const BUILTIN_TOML: &str = include_str!("../../../data/gravity/lunar_harmonics.toml");
        Self::from_toml_str(BUILTIN_TOML).expect("built-in lunar_harmonics.toml must parse")
    }

    /// Load from a TOML file (data/gravity/lunar_harmonics.toml schema).
    pub fn from_toml_str(src: &str) -> Result<Self, String> {
        let parsed: HarmonicsTomlFile =
            toml::from_str(src).map_err(|e| format!("harmonics TOML parse error: {e}"))?;
        Ok(Self::from_coeffs(
            parsed.mu_m3_s2,
            parsed.r_ref_m,
            parsed.normalized,
            &parsed.harmonics,
            parsed.mascons,
        ))
    }

    /// Load from an LP165P / GRGM1200 CSV / whitespace-delimited SHA table:
    /// each non-comment line has `n, m, C_nm, S_nm` (optionally followed by sigmas).
    pub fn from_csv_str(
        src: &str,
        mu_m3_s2: f64,
        r_ref_m: f64,
        normalized: bool,
        mascons: Vec<MasconAnomaly>,
    ) -> Result<Self, String> {
        let mut coeffs = Vec::new();
        for (line_no, raw) in src.lines().enumerate() {
            let line = raw.trim();
            if line.is_empty() || line.starts_with('#') || line.starts_with("n,") {
                continue;
            }
            let parts: Vec<&str> = line
                .split(|c: char| c == ',' || c.is_whitespace())
                .filter(|s| !s.is_empty())
                .collect();
            if parts.len() < 4 {
                return Err(format!("CSV line {}: expected >=4 columns", line_no + 1));
            }
            let n: usize = parts[0]
                .parse()
                .map_err(|e| format!("CSV line {} n: {e}", line_no + 1))?;
            let m: usize = parts[1]
                .parse()
                .map_err(|e| format!("CSV line {} m: {e}", line_no + 1))?;
            let c: f64 = parts[2]
                .parse()
                .map_err(|e| format!("CSV line {} c: {e}", line_no + 1))?;
            let s: f64 = parts[3]
                .parse()
                .map_err(|e| format!("CSV line {} s: {e}", line_no + 1))?;
            if m <= n {
                coeffs.push(HarmonicCoeff { n, m, c, s });
            }
        }
        Ok(Self::from_coeffs(mu_m3_s2, r_ref_m, normalized, &coeffs, mascons))
    }

    pub fn from_coeffs(
        mu_m3_s2: f64,
        r_ref_m: f64,
        normalized: bool,
        coeffs: &[HarmonicCoeff],
        mascons: Vec<MasconAnomaly>,
    ) -> Self {
        let max_degree = coeffs.iter().map(|c| c.n).max().unwrap_or(0);
        let len = (max_degree + 1) * (max_degree + 2) / 2;
        let mut c_unnorm = vec![0.0; len];
        let mut s_unnorm = vec![0.0; len];
        if !c_unnorm.is_empty() {
            c_unnorm[0] = 1.0; // C_00 = 1
        }
        for h in coeffs {
            if h.m > h.n {
                continue;
            }
            let factor = if normalized {
                norm_to_unnorm_factor(h.n, h.m)
            } else {
                1.0
            };
            let idx = tri_idx(h.n, h.m);
            c_unnorm[idx] = h.c * factor;
            s_unnorm[idx] = h.s * factor;
        }
        let mascon_pos_fixed = mascons
            .iter()
            .map(|mc| mc.position_moon_fixed_m(crate::constants::MOON_RADIUS_M))
            .collect();
        Self {
            mu_m3_s2,
            r_ref_m,
            max_degree,
            c_unnorm,
            s_unnorm,
            mascons,
            mascon_pos_fixed,
        }
    }

    /// Singularity-free Pines (1973) spherical harmonic acceleration in Moon-fixed frame,
    /// truncated to `active_degree` (0 = point mass only), plus optional mascons.
    pub fn acceleration_moon_fixed(
        &self,
        r_fixed: [f64; 3],
        active_degree: usize,
        include_mascons: bool,
    ) -> [f64; 3] {
        let x = r_fixed[0];
        let y = r_fixed[1];
        let z = r_fixed[2];
        let r2 = x * x + y * y + z * z;
        if r2 < 1.0 {
            return [0.0; 3];
        }
        let r = r2.sqrt();
        let inv_r = 1.0 / r;
        let deg = active_degree.min(self.max_degree);

        // Point-mass term
        let pm = -self.mu_m3_s2 / (r2 * r);
        let mut ax = pm * x;
        let mut ay = pm * y;
        let mut az = pm * z;

        if deg >= 2 {
            // Pines unit direction cosines (s, t, u) = (x/r, y/r, z/r)
            let s = x * inv_r;
            let t = y * inv_r;
            let u = z * inv_r;
            let rho = self.r_ref_m * inv_r;

            // Recurrence for R_m = Re((s + i t)^m), I_m = Im((s + i t)^m)
            let mut r_m = vec![0.0_f64; deg + 2];
            let mut i_m = vec![0.0_f64; deg + 2];
            r_m[0] = 1.0;
            for m in 1..=deg {
                r_m[m] = s * r_m[m - 1] - t * i_m[m - 1];
                i_m[m] = s * i_m[m - 1] + t * r_m[m - 1];
            }

            // Unnormalized Helmholtz polynomials A_{n,m}(u) = d^m P_n(u) / du^m
            // Stored in a flat (deg+2) x (deg+2) array.
            let stride = deg + 2;
            let mut a = vec![0.0_f64; stride * stride];
            a[0] = 1.0;
            // Diagonal: A_{m,m} = (2m - 1) * A_{m-1,m-1}
            for m in 1..=deg + 1 {
                a[m * stride + m] = (2 * m - 1) as f64 * a[(m - 1) * stride + (m - 1)];
            }
            // Sub-diagonal: A_{m+1,m} = u * (2m + 1) * A_{m,m}
            for m in 0..=deg {
                a[(m + 1) * stride + m] = u * (2 * m + 1) as f64 * a[m * stride + m];
            }
            // Vertical recurrence: (n - m) A_{n,m} = (2n - 1) u A_{n-1,m} - (n + m - 1) A_{n-2,m}
            for m in 0..=deg {
                for n in (m + 2)..=(deg + 1) {
                    let denom = (n - m) as f64;
                    a[n * stride + m] = ((2 * n - 1) as f64 * u * a[(n - 1) * stride + m]
                        - (n + m - 1) as f64 * a[(n - 2) * stride + m])
                        / denom;
                }
            }

            // Pines sums a1, a2, a3, a4 (for n >= 2)
            let mut a1 = 0.0_f64;
            let mut a2 = 0.0_f64;
            let mut a3 = 0.0_f64;
            let mut a4 = 0.0_f64;

            let mut rho_n = rho; // will hold rho^n inside loop
            let scale0 = self.mu_m3_s2 / (self.r_ref_m * self.r_ref_m);
            for n in 2..=deg {
                rho_n *= rho; // rho^n
                let pref = scale0 * rho_n * rho * rho; // (mu / R^2) * (R/r)^(n+2)
                for m in 0..=n {
                    let idx = tri_idx(n, m);
                    let c_nm = self.c_unnorm[idx];
                    let s_nm = self.s_unnorm[idx];
                    if c_nm == 0.0 && s_nm == 0.0 {
                        continue;
                    }
                    let d_nm = c_nm * r_m[m] + s_nm * i_m[m];
                    let a_nm = a[n * stride + m];
                    let a_nm1 = a[n * stride + (m + 1)];
                    if m > 0 {
                        let e_nm = c_nm * r_m[m - 1] + s_nm * i_m[m - 1];
                        let f_nm = s_nm * r_m[m - 1] - c_nm * i_m[m - 1];
                        let mf = m as f64;
                        a1 += pref * mf * a_nm * e_nm;
                        a2 += pref * mf * a_nm * f_nm;
                    }
                    a3 += pref * a_nm1 * d_nm;
                    a4 -= pref * ((n + m + 1) as f64 * a_nm + u * a_nm1) * d_nm;
                }
            }

            ax += a1 + s * a4;
            ay += a2 + t * a4;
            az += a3 + u * a4;
        }

        // Optional subsurface mascon point-mass perturbations
        if include_mascons {
            for (mc, pos) in self.mascons.iter().zip(self.mascon_pos_fixed.iter()) {
                let dx = x - pos[0];
                let dy = y - pos[1];
                let dz = z - pos[2];
                let d2 = dx * dx + dy * dy + dz * dz;
                if d2 > 1e4 {
                    let inv_d3 = 1.0 / (d2 * d2.sqrt());
                    ax -= mc.gm_m3_s2 * dx * inv_d3;
                    ay -= mc.gm_m3_s2 * dy * inv_d3;
                    az -= mc.gm_m3_s2 * dz * inv_d3;
                }
            }
        }

        [ax, ay, az]
    }

    /// Evaluate acceleration in MCI frame with Moon sidereal rotation at time `t_s`.
    pub fn acceleration_mci(
        &self,
        r_mci: Vec3<MoonCentered>,
        t_s: f64,
        active_degree: usize,
        include_mascons: bool,
        lunar_sidereal_rotation: bool,
    ) -> Vec3<MoonCentered> {
        let r_fixed = if lunar_sidereal_rotation {
            rotate_about_z(r_mci, -MOON_SIDEREAL_RATE_RAD_S * t_s)
        } else {
            r_mci
        };
        let a = self.acceleration_moon_fixed(
            [r_fixed.x, r_fixed.y, r_fixed.z],
            active_degree,
            include_mascons,
        );
        let a_vec = Vec3::new(a[0], a[1], a[2]);
        if lunar_sidereal_rotation {
            rotate_about_z(a_vec, MOON_SIDEREAL_RATE_RAD_S * t_s)
        } else {
            a_vec
        }
    }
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
