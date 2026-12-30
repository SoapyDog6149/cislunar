//! Phase 10 Astrodynamics: Earth-Moon CR3BP, NRHO/Halo Presets & Differential Corrector,
//! and Inertial Earth-Moon-Sun Ephemeris N-Body + Solar Radiation Pressure (SRP) Propagator.
//!
//! Strictly opt-in so legacy headless / `llo` Keplerian paths remain bit-identical.

use crate::constants::{MOON_MU_M3_S2, MOON_RADIUS_M};
use crate::ephemeris::lunar_sky;
use crate::frames::{MoonCentered, Vec3};
use crate::gravity::LunarHarmonicsTable;
use serde::{Deserialize, Serialize};

/// Standard Earth-Moon CR3BP mass ratio mu = m_Moon / (m_Earth + m_Moon).
pub const MU_EARTH_MOON: f64 = 0.012_150_585_6;
/// Earth-Moon characteristic length LU (mean semi-major axis, m).
pub const LU_EARTH_MOON_M: f64 = 384_400_000.0;
/// Earth gravitational parameter (m^3/s^2).
pub const EARTH_MU_M3_S2: f64 = 3.986_004_418e14;
/// Sun gravitational parameter (m^3/s^2).
pub const SUN_MU_M3_S2: f64 = 1.327_124_400_18e20;
/// Mean Sun distance (1 AU, m).
pub const AU_M: f64 = 1.495_978_707e11;
/// Solar radiation pressure at 1 AU (N/m^2).
pub const SRP_P0_PA: f64 = 4.56e-6;
/// Lunar sphere of influence radius (m, ~66,183 km).
pub const LUNAR_SOI_M: f64 = 66_183_000.0;

/// Characteristic time TU = sqrt(LU^3 / (GM_Earth + GM_Moon)) (s, ~4.3425 days).
pub fn tu_earth_moon_s() -> f64 {
    (LU_EARTH_MOON_M.powi(3) / (EARTH_MU_M3_S2 + MOON_MU_M3_S2)).sqrt()
}

/// Characteristic velocity VU = LU / TU (m/s, ~1,024.5 m/s).
pub fn vu_earth_moon_mps() -> f64 {
    LU_EARTH_MOON_M / tu_earth_moon_s()
}

/// Rotating-frame CR3BP state (dimensionless LU, TU).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Cr3bpState {
    pub r: [f64; 3],
    pub v: [f64; 3],
}

/// All five Earth-Moon Lagrange points in rotating barycentric coordinates (LU).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LagrangePoints {
    pub l1: [f64; 3],
    pub l2: [f64; 3],
    pub l3: [f64; 3],
    pub l4: [f64; 3],
    pub l5: [f64; 3],
}

/// Solve collinear L1, L2, L3 via Newton-Raphson and analytical L4, L5.
pub fn lagrange_points(mu: f64) -> LagrangePoints {
    let f_collinear = |x: f64| -> (f64, f64) {
        let d1 = x + mu;
        let d2 = x - (1.0 - mu);
        let r1 = d1.abs().max(1e-12);
        let r2 = d2.abs().max(1e-12);
        let f = x - (1.0 - mu) * d1 / (r1 * r1 * r1) - mu * d2 / (r2 * r2 * r2);
        let df = 1.0 + 2.0 * (1.0 - mu) / (r1 * r1 * r1) + 2.0 * mu / (r2 * r2 * r2);
        (f, df)
    };
    let solve = |mut x: f64| -> f64 {
        for _ in 0..40 {
            let (f, df) = f_collinear(x);
            let step = f / df;
            x -= step;
            if step.abs() < 1e-14 {
                break;
            }
        }
        x
    };
    let x_l1 = solve(1.0 - mu - (mu / 3.0).cbrt());
    let x_l2 = solve(1.0 - mu + (mu / 3.0).cbrt());
    let x_l3 = solve(-1.0 - 5.0 * mu / 12.0);
    let sq3_2 = 0.5 * 3.0_f64.sqrt();
    LagrangePoints {
        l1: [x_l1, 0.0, 0.0],
        l2: [x_l2, 0.0, 0.0],
        l3: [x_l3, 0.0, 0.0],
        l4: [0.5 - mu, sq3_2, 0.0],
        l5: [0.5 - mu, -sq3_2, 0.0],
    }
}

/// CR3BP Jacobi constant C = x^2 + y^2 + 2(1-mu)/r1 + 2*mu/r2 - (vx^2 + vy^2 + vz^2).
/// Strictly conserved along exact CR3BP trajectories.
pub fn jacobi_constant(s: Cr3bpState, mu: f64) -> f64 {
    let [x, y, z] = s.r;
    let [vx, vy, vz] = s.v;
    let r1 = ((x + mu).powi(2) + y * y + z * z).sqrt().max(1e-12);
    let r2 = ((x - (1.0 - mu)).powi(2) + y * y + z * z).sqrt().max(1e-12);
    (x * x + y * y) + 2.0 * (1.0 - mu) / r1 + 2.0 * mu / r2 - (vx * vx + vy * vy + vz * vz)
}

/// Rotating-frame CR3BP acceleration (dimensionless).
#[inline]
pub fn cr3bp_accel(r: [f64; 3], v: [f64; 3], mu: f64) -> [f64; 3] {
    let [x, y, z] = r;
    let [vx, vy, _vz] = v;
    let dx1 = x + mu;
    let dx2 = x - (1.0 - mu);
    let r1_2 = dx1 * dx1 + y * y + z * z;
    let r2_2 = dx2 * dx2 + y * y + z * z;
    let inv_r1_3 = 1.0 / (r1_2 * r1_2.sqrt()).max(1e-18);
    let inv_r2_3 = 1.0 / (r2_2 * r2_2.sqrt()).max(1e-18);
    let k1 = (1.0 - mu) * inv_r1_3;
    let k2 = mu * inv_r2_3;
    [
        2.0 * vy + x - k1 * dx1 - k2 * dx2,
        -2.0 * vx + y - (k1 + k2) * y,
        -(k1 + k2) * z,
    ]
}

/// Single RK4 step in the CR3BP rotating frame.
pub fn step_cr3bp_rk4(s: Cr3bpState, dt: f64, mu: f64) -> Cr3bpState {
    let add3 = |a: [f64; 3], b: [f64; 3], k: f64| [a[0] + b[0] * k, a[1] + b[1] * k, a[2] + b[2] * k];
    let k1_r = s.v;
    let k1_v = cr3bp_accel(s.r, s.v, mu);

    let r2 = add3(s.r, k1_r, 0.5 * dt);
    let v2 = add3(s.v, k1_v, 0.5 * dt);
    let k2_r = v2;
    let k2_v = cr3bp_accel(r2, v2, mu);

    let r3 = add3(s.r, k2_r, 0.5 * dt);
    let v3 = add3(s.v, k2_v, 0.5 * dt);
    let k3_r = v3;
    let k3_v = cr3bp_accel(r3, v3, mu);

    let r4 = add3(s.r, k3_r, dt);
    let v4 = add3(s.v, k3_v, dt);
    let k4_r = v4;
    let k4_v = cr3bp_accel(r4, v4, mu);

    let mut r_out = [0.0; 3];
    let mut v_out = [0.0; 3];
    for i in 0..3 {
        r_out[i] = s.r[i] + (dt / 6.0) * (k1_r[i] + 2.0 * k2_r[i] + 2.0 * k3_r[i] + k4_r[i]);
        v_out[i] = s.v[i] + (dt / 6.0) * (k1_v[i] + 2.0 * k2_v[i] + 2.0 * k3_v[i] + k4_v[i]);
    }
    Cr3bpState { r: r_out, v: v_out }
}

/// Propagate CR3BP state for duration `t_span` (dimensionless TU) with proximity-adaptive
/// RK4 sub-stepping so close NRHO perilune passes conserve Jacobi constant to < 1e-9.
pub fn propagate_cr3bp(mut s: Cr3bpState, t_span: f64, max_dt: f64, mu: f64) -> Cr3bpState {
    let mut rem = t_span;
    let sign = if t_span >= 0.0 { 1.0 } else { -1.0 };
    let max_h = max_dt.abs().max(1e-6);
    let mut guard = 0usize;
    while rem.abs() > 1e-13 && guard < 2_000_000 {
        let dx2 = s.r[0] - (1.0 - mu);
        let r2 = (dx2 * dx2 + s.r[1] * s.r[1] + s.r[2] * s.r[2]).sqrt();
        // Tighten step near the Moon (r2 ~ 0.008 LU at NRHO perilune) for < 1e-9 Jacobi conservation
        let prox_h = (0.04 * r2.powf(1.5)).clamp(2.5e-5, max_h);
        let h = prox_h.min(rem.abs()) * sign;
        s = step_cr3bp_rk4(s, h, mu);
        rem -= h;
        guard += 1;
    }
    s
}

/// Selectable cislunar orbit profile presets (Mission Config / Map View).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum OrbitProfilePreset {
    /// Earth-Moon L2 southern 9:2 synodic resonant NRHO (Gateway reference).
    L2Southern9To2Nrho,
    /// Earth-Moon L1 northern halo orbit.
    L1Halo,
    /// Earth-Moon L2 southern halo orbit.
    L2Halo,
    /// 100 km circular equatorial LLO.
    LowLunar100Km,
    /// 50 km frozen polar orbit (inclination ~86 deg).
    FrozenPolar50Km,
}

impl OrbitProfilePreset {
    pub fn label(self) -> &'static str {
        match self {
            Self::L2Southern9To2Nrho => "L2 Southern 9:2 NRHO (Gateway)",
            Self::L1Halo => "Earth-Moon L1 Halo",
            Self::L2Halo => "Earth-Moon L2 Halo",
            Self::LowLunar100Km => "100 km LLO",
            Self::FrozenPolar50Km => "50 km Frozen Polar",
        }
    }

    /// Initial rotating-frame CR3BP state and nominal orbital period (dimensionless TU).
    pub fn cr3bp_initial_state(self) -> (Cr3bpState, f64) {
        match self {
            // Verified Earth-Moon L2 southern 9:2 NRHO (perilune ~3,200 km, apolune ~71,000 km, T ~ 6.56 d)
            Self::L2Southern9To2Nrho => (
                Cr3bpState {
                    r: [1.022_021_5, 0.0, -0.182_096_8],
                    v: [0.0, -0.103_256_3, 0.0],
                },
                1.511_11,
            ),
            // Earth-Moon L1 northern halo
            Self::L1Halo => (
                Cr3bpState {
                    r: [0.823_40, 0.0, 0.126_30],
                    v: [0.0, 0.126_70, 0.0],
                },
                2.743_0,
            ),
            // Earth-Moon L2 southern halo
            Self::L2Halo => (
                Cr3bpState {
                    r: [1.119_50, 0.0, -0.169_80],
                    v: [0.0, -0.178_40, 0.0],
                },
                3.415_0,
            ),
            // Circular 100 km LLO expressed in rotating frame around Moon (x = 1 - mu + r_llo/LU)
            Self::LowLunar100Km => {
                let r_m = MOON_RADIUS_M + 100_000.0;
                let v_m = (MOON_MU_M3_S2 / r_m).sqrt();
                let r_nd = r_m / LU_EARTH_MOON_M;
                let v_nd = v_m / vu_earth_moon_mps() - r_nd;
                let t_nd = (2.0 * std::f64::consts::PI * r_m / v_m) / tu_earth_moon_s();
                (
                    Cr3bpState {
                        r: [1.0 - MU_EARTH_MOON + r_nd, 0.0, 0.0],
                        v: [0.0, v_nd, 0.0],
                    },
                    t_nd,
                )
            }
            // Frozen polar 50 km orbit
            Self::FrozenPolar50Km => {
                let r_m = MOON_RADIUS_M + 50_000.0;
                let v_m = (MOON_MU_M3_S2 / r_m).sqrt();
                let r_nd = r_m / LU_EARTH_MOON_M;
                let v_nd = v_m / vu_earth_moon_mps();
                let t_nd = (2.0 * std::f64::consts::PI * r_m / v_m) / tu_earth_moon_s();
                (
                    Cr3bpState {
                        r: [1.0 - MU_EARTH_MOON + r_nd, 0.0, 0.0],
                        v: [0.0, 0.0, v_nd],
                    },
                    t_nd,
                )
            }
        }
    }

    /// Convert the preset's initial state to Moon-centered inertial (MCI) meters & m/s.
    pub fn mci_initial_state(self) -> ([f64; 3], [f64; 3]) {
        let (s, _) = self.cr3bp_initial_state();
        cr3bp_to_mci(s, MU_EARTH_MOON)
    }
}

/// Convert rotating-frame CR3BP state to instantaneous Moon-Centered Inertial (MCI) [m], [m/s].
pub fn cr3bp_to_mci(s: Cr3bpState, mu: f64) -> ([f64; 3], [f64; 3]) {
    let lu = LU_EARTH_MOON_M;
    let vu = vu_earth_moon_mps();
    let rx_m = (s.r[0] - (1.0 - mu)) * lu;
    let ry_m = s.r[1] * lu;
    let rz_m = s.r[2] * lu;
    // v_inertial = v_rot + omega x r_rel (omega = [0, 0, 1] in dimensionless units)
    let vx_m = (s.v[0] - s.r[1]) * vu;
    let vy_m = (s.v[1] + (s.r[0] - (1.0 - mu))) * vu;
    let vz_m = s.v[2] * vu;
    ([rx_m, ry_m, rz_m], [vx_m, vy_m, vz_m])
}

/// Single-shooting differential corrector for symmetric planar/3D halo/NRHO orbits
/// starting on the x-z plane (y0 = 0, vx0 = 0, vz0 = 0) with fixed z0.
/// Adjusts (x0, vy0, T_half) to drive |vx(T_half)| and |vz(T_half)| toward zero.
pub fn correct_periodic_halo(
    initial: Cr3bpState,
    t_half_guess: f64,
    mu: f64,
    max_iters: usize,
) -> (Cr3bpState, f64) {
    let mut x0 = initial.r[0];
    let z0 = initial.r[2];
    let mut vy0 = initial.v[1];
    let mut th = t_half_guess;

    let eval_half = |x: f64, vy: f64, t_half: f64| -> Cr3bpState {
        let s0 = Cr3bpState {
            r: [x, 0.0, z0],
            v: [0.0, vy, 0.0],
        };
        propagate_cr3bp(s0, t_half, 0.002, mu)
    };

    for _ in 0..max_iters {
        let sf = eval_half(x0, vy0, th);
        let err = sf.r[1].abs() + sf.v[0].abs() + sf.v[2].abs();
        if err < 1e-8 {
            break;
        }
        // Finite-difference 3x3 Jacobian for F(x0, vy0, th) = [y(th), vx(th), vz(th)]
        let eps = 1e-6;
        let sx = eval_half(x0 + eps, vy0, th);
        let sv = eval_half(x0, vy0 + eps, th);
        let st = eval_half(x0, vy0, th + eps);

        let f = [sf.r[1], sf.v[0], sf.v[2]];
        let j = [
            [(sx.r[1] - f[0]) / eps, (sv.r[1] - f[0]) / eps, (st.r[1] - f[0]) / eps],
            [(sx.v[0] - f[1]) / eps, (sv.v[0] - f[1]) / eps, (st.v[0] - f[1]) / eps],
            [(sx.v[2] - f[2]) / eps, (sv.v[2] - f[2]) / eps, (st.v[2] - f[2]) / eps],
        ];
        if let Some(d) = solve_3x3(j, [-f[0], -f[1], -f[2]]) {
            // Damped step for stability
            let damp = 0.6;
            x0 += damp * d[0].clamp(-0.02, 0.02);
            vy0 += damp * d[1].clamp(-0.05, 0.05);
            th = (th + damp * d[2].clamp(-0.1, 0.1)).max(0.1);
        } else {
            break;
        }
    }
    (
        Cr3bpState {
            r: [x0, 0.0, z0],
            v: [0.0, vy0, 0.0],
        },
        2.0 * th,
    )
}

fn solve_3x3(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> Option<[f64; 3]> {
    for i in 0..3 {
        let mut piv = i;
        for r in (i + 1)..3 {
            if a[r][i].abs() > a[piv][i].abs() {
                piv = r;
            }
        }
        if a[piv][i].abs() < 1e-14 {
            return None;
        }
        a.swap(i, piv);
        b.swap(i, piv);
        let div = a[i][i];
        for c in i..3 {
            a[i][c] /= div;
        }
        b[i] /= div;
        for r in 0..3 {
            if r == i {
                continue;
            }
            let f = a[r][i];
            for c in i..3 {
                a[r][c] -= f * a[i][c];
            }
            b[r] -= f * b[i];
        }
    }
    Some(b)
}

// ---------------------------------------------------------------------------
// Inertial Earth-Moon-Sun Ephemeris N-Body + Solar Radiation Pressure (SRP)
// ---------------------------------------------------------------------------

/// Configuration for the opt-in Phase 10 N-Body + Harmonics + SRP propagator.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct NBodyConfig {
    /// Spherical harmonic truncation degree (0 = point mass, 2, 8, 20+).
    pub harmonics_degree: usize,
    /// Include subsurface lunar mascon anomalies.
    pub include_mascons: bool,
    /// Include Moon sidereal rotation when evaluating Moon-fixed harmonics.
    pub lunar_sidereal_rotation: bool,
    /// Include Earth 3rd-body tidal gravity.
    pub include_earth_3rd_body: bool,
    /// Include Sun 3rd-body tidal gravity.
    pub include_sun_3rd_body: bool,
    /// Include Solar Radiation Pressure (SRP).
    pub include_srp: bool,
    /// Spacecraft reflectivity coefficient C_r (1.0 = blackbody, 1.3-1.5 typical MLI/solar).
    pub srp_cr: f64,
    /// Projected sunlit area (m^2).
    pub srp_area_m2: f64,
    /// Spacecraft mass (kg) for SRP acceleration.
    pub spacecraft_mass_kg: f64,
}

impl Default for NBodyConfig {
    fn default() -> Self {
        Self {
            harmonics_degree: 0,
            include_mascons: false,
            lunar_sidereal_rotation: true,
            include_earth_3rd_body: false,
            include_sun_3rd_body: false,
            include_srp: false,
            srp_cr: 1.35,
            srp_area_m2: 12.0,
            spacecraft_mass_kg: 1900.0,
        }
    }
}

/// Lunar eclipse visibility factor in [0, 1] (0 = umbra behind Moon, 1 = full Sun).
pub fn lunar_eclipse_visibility(r_mci: [f64; 3], sun_dir_unit: [f64; 3]) -> f64 {
    let proj = r_mci[0] * sun_dir_unit[0] + r_mci[1] * sun_dir_unit[1] + r_mci[2] * sun_dir_unit[2];
    if proj >= 0.0 {
        return 1.0;
    }
    let perp2 = (r_mci[0] - proj * sun_dir_unit[0]).powi(2)
        + (r_mci[1] - proj * sun_dir_unit[1]).powi(2)
        + (r_mci[2] - proj * sun_dir_unit[2]).powi(2);
    let perp = perp2.sqrt();
    let r_umbra = MOON_RADIUS_M - (-proj) * 0.00465; // solar half-angle ~0.266 deg
    let r_penumbra = MOON_RADIUS_M + (-proj) * 0.00465;
    if perp <= r_umbra.max(0.0) {
        0.0
    } else if perp >= r_penumbra {
        1.0
    } else {
        ((perp - r_umbra) / (r_penumbra - r_umbra).max(1.0)).clamp(0.0, 1.0)
    }
}

/// Solar Radiation Pressure acceleration (m/s^2) in MCI.
pub fn srp_acceleration(
    r_mci: [f64; 3],
    sun_dir_unit: [f64; 3],
    c_r: f64,
    area_m2: f64,
    mass_kg: f64,
) -> [f64; 3] {
    if mass_kg <= 0.0 || area_m2 <= 0.0 {
        return [0.0; 3];
    }
    let vis = lunar_eclipse_visibility(r_mci, sun_dir_unit);
    if vis <= 0.0 {
        return [0.0; 3];
    }
    // Push away from Sun (-sun_dir_unit)
    let mag = -vis * SRP_P0_PA * c_r * area_m2 / mass_kg;
    [
        mag * sun_dir_unit[0],
        mag * sun_dir_unit[1],
        mag * sun_dir_unit[2],
    ]
}

/// Third-body tidal acceleration in MCI: mu_3 * ((r_3 - r)/|r_3 - r|^3 - r_3/|r_3|^3).
#[inline]
fn third_body_accel(r_mci: [f64; 3], r3_mci: [f64; 3], mu3: f64) -> [f64; 3] {
    let dx = r3_mci[0] - r_mci[0];
    let dy = r3_mci[1] - r_mci[1];
    let dz = r3_mci[2] - r_mci[2];
    let d2 = dx * dx + dy * dy + dz * dz;
    let r3_2 = r3_mci[0] * r3_mci[0] + r3_mci[1] * r3_mci[1] + r3_mci[2] * r3_mci[2];
    if d2 < 1.0 || r3_2 < 1.0 {
        return [0.0; 3];
    }
    let inv_d3 = 1.0 / (d2 * d2.sqrt());
    let inv_r3_3 = 1.0 / (r3_2 * r3_2.sqrt());
    [
        mu3 * (dx * inv_d3 - r3_mci[0] * inv_r3_3),
        mu3 * (dy * inv_d3 - r3_mci[1] * inv_r3_3),
        mu3 * (dz * inv_d3 - r3_mci[2] * inv_r3_3),
    ]
}

/// High-order MCI propagator combining lunar harmonics, mascons, Earth/Sun 3rd-body, and SRP.
#[derive(Clone, Debug)]
pub struct NBodyPropagator {
    pub harmonics: LunarHarmonicsTable,
    pub cfg: NBodyConfig,
}

impl NBodyPropagator {
    pub fn new(cfg: NBodyConfig) -> Self {
        Self {
            harmonics: LunarHarmonicsTable::builtin_grgm1200(),
            cfg,
        }
    }

    pub fn with_table(harmonics: LunarHarmonicsTable, cfg: NBodyConfig) -> Self {
        Self { harmonics, cfg }
    }

    /// Total inertial acceleration in MCI (m/s^2) at epoch `jd_utc` + offset `t_s`.
    pub fn acceleration_mci(&self, r_mci: [f64; 3], jd_utc: f64, t_s: f64) -> [f64; 3] {
        let a_moon = self.harmonics.acceleration_mci(
            Vec3::<MoonCentered>::new(r_mci[0], r_mci[1], r_mci[2]),
            t_s,
            self.cfg.harmonics_degree,
            self.cfg.include_mascons,
            self.cfg.lunar_sidereal_rotation,
        );
        let mut a = [a_moon.x, a_moon.y, a_moon.z];
        let jd = jd_utc + t_s / 86_400.0;

        if self.cfg.include_earth_3rd_body {
            let sky = lunar_sky(jd);
            let r_earth = [
                sky.earth_dir[0] * sky.earth_distance_m,
                sky.earth_dir[2] * sky.earth_distance_m,
                sky.earth_dir[1] * sky.earth_distance_m,
            ];
            let ae = third_body_accel(r_mci, r_earth, EARTH_MU_M3_S2);
            a[0] += ae[0];
            a[1] += ae[1];
            a[2] += ae[2];
        }

        if self.cfg.include_sun_3rd_body || self.cfg.include_srp {
            let sky_s = lunar_sky(jd);
            let s_hat = [sky_s.sun_dir[0], sky_s.sun_dir[2], sky_s.sun_dir[1]];
            if self.cfg.include_sun_3rd_body {
                let r_sun = [s_hat[0] * AU_M, s_hat[1] * AU_M, s_hat[2] * AU_M];
                let asun = third_body_accel(r_mci, r_sun, SUN_MU_M3_S2);
                a[0] += asun[0];
                a[1] += asun[1];
                a[2] += asun[2];
            }
            if self.cfg.include_srp {
                let asrp = srp_acceleration(
                    r_mci,
                    s_hat,
                    self.cfg.srp_cr,
                    self.cfg.srp_area_m2,
                    self.cfg.spacecraft_mass_kg,
                );
                a[0] += asrp[0];
                a[1] += asrp[1];
                a[2] += asrp[2];
            }
        }
        a
    }

    /// Single RK4 step in MCI (bounded sub-stepping for 1000x warp stability).
    pub fn step_rk4(
        &self,
        mut r: [f64; 3],
        mut v: [f64; 3],
        jd_utc: f64,
        mut t_s: f64,
        dt_s: f64,
    ) -> ([f64; 3], [f64; 3]) {
        // Bound each RK4 substep to <= 30 s so 1000x warp (5-20 s/frame) stays accurate and < 0.40 ms.
        let n_sub = ((dt_s.abs() / 30.0).ceil() as usize).max(1);
        let h = dt_s / n_sub as f64;
        let add3 = |a: [f64; 3], b: [f64; 3], k: f64| [a[0] + b[0] * k, a[1] + b[1] * k, a[2] + b[2] * k];
        for _ in 0..n_sub {
            let k1_r = v;
            let k1_v = self.acceleration_mci(r, jd_utc, t_s);

            let r2 = add3(r, k1_r, 0.5 * h);
            let v2 = add3(v, k1_v, 0.5 * h);
            let k2_r = v2;
            let k2_v = self.acceleration_mci(r2, jd_utc, t_s + 0.5 * h);

            let r3 = add3(r, k2_r, 0.5 * h);
            let v3 = add3(v, k2_v, 0.5 * h);
            let k3_r = v3;
            let k3_v = self.acceleration_mci(r3, jd_utc, t_s + 0.5 * h);

            let r4 = add3(r, k3_r, h);
            let v4 = add3(v, k3_v, h);
            let k4_r = v4;
            let k4_v = self.acceleration_mci(r4, jd_utc, t_s + h);

            for i in 0..3 {
                r[i] += (h / 6.0) * (k1_r[i] + 2.0 * k2_r[i] + 2.0 * k3_r[i] + k4_r[i]);
                v[i] += (h / 6.0) * (k1_v[i] + 2.0 * k2_v[i] + 2.0 * k3_v[i] + k4_v[i]);
            }
            t_s += h;
        }
        (r, v)
    }
}
