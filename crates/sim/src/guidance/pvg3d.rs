//! 3D Primer Vector Guidance (Lawden / PEG-style).
//!
//! Handoff §4.1:
//! - Primer `p(t) = p0 + ṗ0 t`, `u = p / ‖p‖`
//! - 4-point Gauss–Legendre for Δv_T and Δr_T (with propellant burnout cutoff)
//! - Damped Newton–Raphson on `(p0, ṗ0, t_go)` using gimbal-lock-free tangent-plane
//!   updates on `S²` and tolerance-scaled residuals/normal equations
//! - Transversality `H(t_f) = −ṗ0·v_f + p(t_f)·g(r_f) + ‖p(t_f)‖ T/m_f = 0`
//!
//! Gravity over the burn is treated as **constant** at the current position
//! (classic PEG approximation). Mass depletes with constant thrust and Isp.

use crate::constants::{DRY_MASS_KG, G0_M_S2, VR900_ISP_S};
use crate::frames::{MoonCentered, Vec3};

/// 4-point Gauss–Legendre nodes/weights on [-1, 1].
const GL4_XI: [f64; 4] = [
    -0.861_136_311_594_052_6,
    -0.339_981_043_584_856_3,
    0.339_981_043_584_856_3,
    0.861_136_311_594_052_6,
];
const GL4_W: [f64; 4] = [
    0.347_854_845_137_453_85,
    0.652_145_154_862_546_1,
    0.652_145_154_862_546_1,
    0.347_854_845_137_453_85,
];

const MIN_T_GO_S: f64 = 0.5;

#[derive(Clone, Copy, Debug)]
pub struct Pvg3dProblem {
    pub r0: Vec3<MoonCentered>,
    pub v0: Vec3<MoonCentered>,
    pub r_target: Vec3<MoonCentered>,
    pub v_target: Vec3<MoonCentered>,
    pub mass0_kg: f64,
    pub thrust_n: f64,
    pub isp_s: f64,
    /// Gravity acceleration used as constant over the burn (m/s², MCI).
    pub g_mci: Vec3<MoonCentered>,
}

impl Pvg3dProblem {
    pub fn ve(&self) -> f64 {
        self.isp_s * G0_M_S2
    }
    pub fn mdot(&self) -> f64 {
        self.thrust_n / self.ve()
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Pvg3dSolution {
    pub p0: Vec3<MoonCentered>,
    pub pdot0: Vec3<MoonCentered>,
    pub t_go_s: f64,
    pub h_tf: f64,
    pub r_err_m: f64,
    pub v_err_m_s: f64,
    pub iterations: usize,
    pub status: PvgSolveStatus,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PvgSolveStatus {
    Converged,
    MaxIterations,
    SingularJacobian,
    InvalidTgo,
}

#[derive(Clone, Copy, Debug)]
pub struct Pvg3dSolver {
    pub max_iter: usize,
    pub tol_r_m: f64,
    pub tol_v_m_s: f64,
    pub tol_h: f64,
    pub damp: f64,
}

impl Default for Pvg3dSolver {
    fn default() -> Self {
        Self {
            max_iter: 40,
            tol_r_m: 50.0,
            tol_v_m_s: 0.5,
            tol_h: 1e-3,
            damp: 0.5,
        }
    }
}

fn primer_at(p0: Vec3<MoonCentered>, pdot0: Vec3<MoonCentered>, t: f64) -> Vec3<MoonCentered> {
    p0 + pdot0.scale(t)
}

fn unit(v: Vec3<MoonCentered>) -> Vec3<MoonCentered> {
    let n = v.norm();
    if n < 1e-15 {
        Vec3::new(0.0, 0.0, 1.0)
    } else {
        v.scale(1.0 / n)
    }
}

/// Orthonormal tangent-plane basis `(e1, e2)` perpendicular to unit vector `p0`.
/// Eliminates spherical-coordinate gimbal lock near `p0 = ±Z`.
fn tangent_basis(p0: Vec3<MoonCentered>) -> (Vec3<MoonCentered>, Vec3<MoonCentered>) {
    let u = unit(p0);
    let helper = if u.x.abs() < 0.9 {
        Vec3::new(1.0, 0.0, 0.0)
    } else {
        Vec3::new(0.0, 1.0, 0.0)
    };
    let e1 = unit(helper - u.scale(helper.dot(u)));
    let e2 = u.cross(e1);
    (e1, e2)
}

fn apply_tangent_step(
    p0: Vec3<MoonCentered>,
    pdot0: Vec3<MoonCentered>,
    t_go: f64,
    e1: Vec3<MoonCentered>,
    e2: Vec3<MoonCentered>,
    d: [f64; 6],
) -> (Vec3<MoonCentered>, Vec3<MoonCentered>, f64) {
    let np0 = unit(p0 + e1.scale(d[0]) + e2.scale(d[1]));
    let npdot = Vec3::new(pdot0.x + d[2], pdot0.y + d[3], pdot0.z + d[4]);
    let nt = (t_go + d[5]).max(MIN_T_GO_S);
    (np0, npdot, nt)
}

fn dry_mass_floor(mass0: f64) -> f64 {
    if mass0 > DRY_MASS_KG {
        DRY_MASS_KG
    } else {
        (0.1 * mass0).max(1.0)
    }
}

fn burnout_time_s(mass0: f64, mdot: f64) -> f64 {
    if mdot <= 0.0 {
        return f64::INFINITY;
    }
    let m_dry = dry_mass_floor(mass0);
    ((mass0 - m_dry) / mdot).max(0.0)
}

/// Thrust integrals via 4-point Gauss–Legendre on [0, min(t_go, t_burn)].
/// Returns (Δv, Δr) where
/// Δv = ∫ a(t) u(t) dt,  Δr = ∫ (t_go − t) a(t) u(t) dt,
/// a(t) = T / (m0 − ṁ t) while propellant remains, 0 after burnout.
pub fn thrust_integrals_gl4(
    p0: Vec3<MoonCentered>,
    pdot0: Vec3<MoonCentered>,
    t_go: f64,
    mass0: f64,
    thrust: f64,
    mdot: f64,
) -> (Vec3<MoonCentered>, Vec3<MoonCentered>) {
    let t_burn = burnout_time_s(mass0, mdot);
    let t_eff = t_go.min(t_burn).max(0.0);
    if t_eff <= 0.0 || thrust <= 0.0 {
        return (Vec3::ZERO, Vec3::ZERO);
    }
    let m_dry = dry_mass_floor(mass0);
    let half = 0.5 * t_eff;
    let mut dv = Vec3::<MoonCentered>::ZERO;
    let mut dr = Vec3::<MoonCentered>::ZERO;
    for i in 0..4 {
        let t = half * (GL4_XI[i] + 1.0);
        let w = GL4_W[i] * half;
        let m = (mass0 - mdot * t).max(m_dry);
        let a = thrust / m;
        let u = unit(primer_at(p0, pdot0, t));
        let au = u.scale(a);
        dv = dv + au.scale(w);
        dr = dr + au.scale(w * (t_go - t));
    }
    (dv, dr)
}

fn predict(
    prob: &Pvg3dProblem,
    p0: Vec3<MoonCentered>,
    pdot0: Vec3<MoonCentered>,
    t_go: f64,
) -> (Vec3<MoonCentered>, Vec3<MoonCentered>, f64, f64) {
    let mdot = prob.mdot();
    let t_burn = burnout_time_s(prob.mass0_kg, mdot);
    let m_dry = dry_mass_floor(prob.mass0_kg);
    let (dv, dr) = thrust_integrals_gl4(p0, pdot0, t_go, prob.mass0_kg, prob.thrust_n, mdot);
    let g = prob.g_mci;
    let v_f = prob.v0 + g.scale(t_go) + dv;
    let r_f = prob.r0 + prob.v0.scale(t_go) + g.scale(0.5 * t_go * t_go) + dr;
    let m_f = (prob.mass0_kg - mdot * t_go.min(t_burn)).max(m_dry);
    let p_f = primer_at(p0, pdot0, t_go);
    let p_f_n = p_f.norm();
    let a_tf = if t_go <= t_burn {
        prob.thrust_n / m_f
    } else {
        0.0
    };
    // H(tf) = −ṗ0 · v_f + p(tf) · g + ‖p(tf)‖ T/m_f
    let h = -pdot0.dot(v_f) + p_f.dot(g) + p_f_n * a_tf;
    (r_f, v_f, h, m_f)
}

/// Raw residual: [r−r_t (3), v−v_t (3), H] (7).
fn residual7(
    prob: &Pvg3dProblem,
    p0: Vec3<MoonCentered>,
    pdot0: Vec3<MoonCentered>,
    t_go: f64,
) -> [f64; 7] {
    let (r_f, v_f, h, _) = predict(prob, p0, pdot0, t_go);
    let dr = r_f - prob.r_target;
    let dv = v_f - prob.v_target;
    [dr.x, dr.y, dr.z, dv.x, dv.y, dv.z, h]
}

fn scale7(f: [f64; 7], s: [f64; 7]) -> [f64; 7] {
    let mut out = [0.0; 7];
    for i in 0..7 {
        out[i] = f[i] / s[i];
    }
    out
}

fn norm_slice(v: &[f64]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

/// Finite-difference Jacobian of scaled 7-residual w.r.t. local tangent-plane
/// coordinates `[d1, d2, dpdot_x, dpdot_y, dpdot_z, dt_go]`.
/// Always perturbs `t_go` positively from clamped `t_go >= MIN_T_GO_S` so
/// column 5 never collapses to zero.
fn fd_jacobian7_scaled(
    prob: &Pvg3dProblem,
    p0: Vec3<MoonCentered>,
    pdot0: Vec3<MoonCentered>,
    t_go: f64,
    e1: Vec3<MoonCentered>,
    e2: Vec3<MoonCentered>,
    scales: [f64; 7],
) -> [[f64; 6]; 7] {
    let f0 = scale7(residual7(prob, p0, pdot0, t_go), scales);
    let mut j = [[0.0; 6]; 7];
    let eps = 1e-7;
    let base_mag = [1.0, 1.0, pdot0.x.abs(), pdot0.y.abs(), pdot0.z.abs(), t_go.abs()];
    for k in 0..6 {
        let step = eps * (1.0 + base_mag[k]);
        let mut d = [0.0; 6];
        d[k] = step;
        let (p0p, pdot0p, t_gop) = apply_tangent_step(p0, pdot0, t_go, e1, e2, d);
        let fp = scale7(residual7(prob, p0p, pdot0p, t_gop), scales);
        for i in 0..7 {
            j[i][k] = (fp[i] - f0[i]) / step;
        }
    }
    j
}

fn solve_linear6(j: [[f64; 6]; 6], f: [f64; 6]) -> Option<[f64; 6]> {
    let mut a = [[0.0; 7]; 6];
    for i in 0..6 {
        for k in 0..6 {
            a[i][k] = j[i][k];
        }
        a[i][6] = -f[i];
    }
    for col in 0..6 {
        let mut piv = col;
        let mut best = a[col][col].abs();
        for r in (col + 1)..6 {
            if a[r][col].abs() > best {
                best = a[r][col].abs();
                piv = r;
            }
        }
        if best < 1e-14 {
            return None;
        }
        a.swap(piv, col);
        for r in (col + 1)..6 {
            let factor = a[r][col] / a[col][col];
            for c in col..7 {
                a[r][c] -= factor * a[col][c];
            }
        }
    }
    let mut x = [0.0; 6];
    for i in (0..6).rev() {
        let mut s = a[i][6];
        for k in (i + 1)..6 {
            s -= a[i][k] * x[k];
        }
        x[i] = s / a[i][i];
    }
    Some(x)
}

/// Scaled least-squares for 7 residuals × 6 unknowns: (JᵀJ + λI)Δ = −Jᵀf.
fn solve_normal7x6_full(j: [[f64; 6]; 7], f: [f64; 7]) -> Option<[f64; 6]> {
    let mut a = [[0.0; 7]; 6];
    for i in 0..6 {
        for k in 0..6 {
            let mut s = 0.0;
            for r in 0..7 {
                s += j[r][i] * j[r][k];
            }
            a[i][k] = s;
        }
        // Small Tikhonov regularization for numerical conditioning.
        a[i][i] += 1e-12;
        let mut rhs = 0.0;
        for r in 0..7 {
            rhs += j[r][i] * (-f[r]);
        }
        a[i][6] = rhs;
    }
    for col in 0..6 {
        let mut piv = col;
        let mut best = a[col][col].abs();
        for r in (col + 1)..6 {
            if a[r][col].abs() > best {
                best = a[r][col].abs();
                piv = r;
            }
        }
        if best < 1e-14 {
            return None;
        }
        a.swap(piv, col);
        for r in (col + 1)..6 {
            let factor = a[r][col] / a[col][col];
            for c in col..7 {
                a[r][c] -= factor * a[col][c];
            }
        }
    }
    let mut x = [0.0; 6];
    for i in (0..6).rev() {
        let mut s = a[i][6];
        for k in (i + 1)..6 {
            s -= a[i][k] * x[k];
        }
        x[i] = s / a[i][i];
    }
    Some(x)
}

impl Pvg3dSolver {
    fn residual_scales(&self) -> [f64; 7] {
        let sr = self.tol_r_m.max(1e-6);
        let sv = self.tol_v_m_s.max(1e-6);
        let sh = self.tol_h.max(1e-9);
        [sr, sr, sr, sv, sv, sv, sh]
    }

    /// Evaluate r/v/H residuals without iterating (for GL4 consistency checks).
    pub fn evaluate(
        prob: &Pvg3dProblem,
        p0: Vec3<MoonCentered>,
        pdot0: Vec3<MoonCentered>,
        t_go: f64,
    ) -> (f64, f64, f64) {
        let f = residual7(prob, unit(p0), pdot0, t_go);
        let r_err = Vec3::<MoonCentered>::new(f[0], f[1], f[2]).norm();
        let v_err = Vec3::<MoonCentered>::new(f[3], f[4], f[5]).norm();
        (r_err, v_err, f[6])
    }

    /// Newton on (r,v) only with free `t_go` (6 tolerance-scaled residuals).
    /// Uses gimbal-lock-free tangent-plane steps on `p0`.
    pub fn solve_rv(
        &self,
        prob: &Pvg3dProblem,
        p0_guess: Vec3<MoonCentered>,
        pdot_guess: Vec3<MoonCentered>,
        t_go_guess: f64,
    ) -> Pvg3dSolution {
        let scales = self.residual_scales();
        let mut p0 = unit(p0_guess);
        let mut pdot0 = pdot_guess;
        let mut t_go = t_go_guess.max(MIN_T_GO_S);
        let mut status = PvgSolveStatus::MaxIterations;
        let mut iters = 0;

        for it in 0..self.max_iter {
            iters = it + 1;
            let f7_raw = residual7(prob, p0, pdot0, t_go);
            let r_err = Vec3::<MoonCentered>::new(f7_raw[0], f7_raw[1], f7_raw[2]).norm();
            let v_err = Vec3::<MoonCentered>::new(f7_raw[3], f7_raw[4], f7_raw[5]).norm();
            if r_err < self.tol_r_m && v_err < self.tol_v_m_s {
                status = PvgSolveStatus::Converged;
                break;
            }
            let f7_s = scale7(f7_raw, scales);
            let f6 = [f7_s[0], f7_s[1], f7_s[2], f7_s[3], f7_s[4], f7_s[5]];
            let (e1, e2) = tangent_basis(p0);
            let j7 = fd_jacobian7_scaled(prob, p0, pdot0, t_go, e1, e2, scales);
            let mut j6 = [[0.0; 6]; 6];
            for i in 0..6 {
                j6[i] = j7[i];
            }
            let Some(dx) = solve_linear6(j6, f6) else {
                status = PvgSolveStatus::SingularJacobian;
                break;
            };
            let mut damp = self.damp;
            let f_norm = norm_slice(&f6);
            let mut accepted = false;
            for _ in 0..10 {
                let mut step = [0.0; 6];
                for k in 0..6 {
                    step[k] = damp * dx[k];
                }
                let (np0, npdot, nt) = apply_tangent_step(p0, pdot0, t_go, e1, e2, step);
                let fp = scale7(residual7(prob, np0, npdot, nt), scales);
                let n1 = norm_slice(&fp[..6]);
                if n1 < f_norm {
                    p0 = np0;
                    pdot0 = npdot;
                    t_go = nt;
                    accepted = true;
                    break;
                }
                damp *= 0.5;
            }
            if !accepted {
                break;
            }
        }
        let f7 = residual7(prob, p0, pdot0, t_go);
        let r_err = Vec3::<MoonCentered>::new(f7[0], f7[1], f7[2]).norm();
        let v_err = Vec3::<MoonCentered>::new(f7[3], f7[4], f7[5]).norm();
        let h_tf = f7[6];
        if r_err < self.tol_r_m && v_err < self.tol_v_m_s {
            status = PvgSolveStatus::Converged;
        }
        Pvg3dSolution {
            p0,
            pdot0,
            t_go_s: t_go,
            h_tf,
            r_err_m: r_err,
            v_err_m_s: v_err,
            iterations: iters,
            status,
        }
    }

    pub fn solve(
        &self,
        prob: &Pvg3dProblem,
        p0_guess: Vec3<MoonCentered>,
        pdot_guess: Vec3<MoonCentered>,
        t_go_guess: f64,
    ) -> Pvg3dSolution {
        let scales = self.residual_scales();
        let mut p0 = unit(p0_guess);
        let mut pdot0 = pdot_guess;
        let mut t_go = t_go_guess.max(MIN_T_GO_S);
        let mut status = PvgSolveStatus::MaxIterations;
        let mut iters = 0;

        for it in 0..self.max_iter {
            iters = it + 1;
            if t_go <= 1e-3 {
                status = PvgSolveStatus::InvalidTgo;
                break;
            }
            let f_raw = residual7(prob, p0, pdot0, t_go);
            let r_err = Vec3::<MoonCentered>::new(f_raw[0], f_raw[1], f_raw[2]).norm();
            let v_err = Vec3::<MoonCentered>::new(f_raw[3], f_raw[4], f_raw[5]).norm();
            let h_tf = f_raw[6];
            if r_err < self.tol_r_m && v_err < self.tol_v_m_s && h_tf.abs() < self.tol_h {
                status = PvgSolveStatus::Converged;
                break;
            }
            let f_s = scale7(f_raw, scales);
            let (e1, e2) = tangent_basis(p0);
            let j_s = fd_jacobian7_scaled(prob, p0, pdot0, t_go, e1, e2, scales);
            let Some(dx) = solve_normal7x6_full(j_s, f_s) else {
                status = PvgSolveStatus::SingularJacobian;
                break;
            };
            let mut damp = self.damp;
            let f_norm = norm_slice(&f_s);
            let mut accepted = false;
            for _ in 0..10 {
                let mut step = [0.0; 6];
                for k in 0..6 {
                    step[k] = damp * dx[k];
                }
                let (np0, npdot, nt) = apply_tangent_step(p0, pdot0, t_go, e1, e2, step);
                let f1_s = scale7(residual7(prob, np0, npdot, nt), scales);
                let n1 = norm_slice(&f1_s);
                if n1 < f_norm {
                    p0 = np0;
                    pdot0 = npdot;
                    t_go = nt;
                    accepted = true;
                    break;
                }
                damp *= 0.5;
            }
            if !accepted {
                break;
            }
        }
        let f = residual7(prob, p0, pdot0, t_go);
        let r_err = Vec3::<MoonCentered>::new(f[0], f[1], f[2]).norm();
        let v_err = Vec3::<MoonCentered>::new(f[3], f[4], f[5]).norm();
        let h_tf = f[6];
        if r_err < self.tol_r_m && v_err < self.tol_v_m_s && h_tf.abs() < self.tol_h {
            status = PvgSolveStatus::Converged;
        }
        Pvg3dSolution {
            p0,
            pdot0,
            t_go_s: t_go,
            h_tf,
            r_err_m: r_err,
            v_err_m_s: v_err,
            iterations: iters,
            status,
        }
    }

    /// Steering unit vector at time `t` along the burn.
    pub fn steering_u(sol: &Pvg3dSolution, t: f64) -> Vec3<MoonCentered> {
        unit(primer_at(sol.p0, sol.pdot0, t))
    }
}

/// Convenience: build a short braking problem with analytic constant-g truth
/// for unit tests (uniform g, known primer).
pub fn make_uniform_g_braking_case() -> (Pvg3dProblem, Vec3<MoonCentered>, Vec3<MoonCentered>, f64) {
    // Flat-planet style in MCI coordinates: g = −g z-hat, thrust mostly +z/+x mix.
    let g = Vec3::<MoonCentered>::new(0.0, 0.0, -1.62);
    let thrust = 4_000.0;
    let mass0 = 1_900.0;
    let isp = VR900_ISP_S;
    let t_go = 40.0;
    let p0 = unit(Vec3::new(0.2, 0.0, 1.0));
    let pdot0 = Vec3::new(0.01, 0.0, -0.005);
    let r0 = Vec3::new(0.0, 0.0, 20_000.0);
    let v0 = Vec3::new(200.0, 0.0, -40.0);
    let mdot = thrust / (isp * G0_M_S2);
    let (dv, dr) = thrust_integrals_gl4(p0, pdot0, t_go, mass0, thrust, mdot);
    let v_t = v0 + g.scale(t_go) + dv;
    let r_t = r0 + v0.scale(t_go) + g.scale(0.5 * t_go * t_go) + dr;
    let prob = Pvg3dProblem {
        r0,
        v0,
        r_target: r_t,
        v_target: v_t,
        mass0_kg: mass0,
        thrust_n: thrust,
        isp_s: isp,
        g_mci: g,
    };
    (prob, p0, pdot0, t_go)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pvg3d_no_gimbal_lock_at_z_pole() {
        let g = Vec3::<MoonCentered>::new(0.0, 0.0, -1.62);
        let thrust = 4_000.0;
        let mass0 = 1_900.0;
        let isp = VR900_ISP_S;
        let t_go = 30.0;
        // Exact +Z pole where spherical (theta, phi) has gimbal lock.
        let p0 = Vec3::new(0.0, 0.0, 1.0);
        let pdot0 = Vec3::new(0.005, -0.003, 0.0);
        let r0 = Vec3::new(0.0, 0.0, 10_000.0);
        let v0 = Vec3::new(50.0, -20.0, -30.0);
        let mdot = thrust / (isp * G0_M_S2);
        let (dv, dr) = thrust_integrals_gl4(p0, pdot0, t_go, mass0, thrust, mdot);
        let prob = Pvg3dProblem {
            r0,
            v0,
            r_target: r0 + v0.scale(t_go) + g.scale(0.5 * t_go * t_go) + dr,
            v_target: v0 + g.scale(t_go) + dv,
            mass0_kg: mass0,
            thrust_n: thrust,
            isp_s: isp,
            g_mci: g,
        };
        let solver = Pvg3dSolver::default();
        let sol = solver.solve_rv(
            &prob,
            Vec3::new(0.0, 0.0, 1.0),
            pdot0 + Vec3::new(0.002, 0.001, 0.0),
            t_go * 1.1,
        );
        assert_eq!(sol.status, PvgSolveStatus::Converged);
        assert!(sol.r_err_m < solver.tol_r_m);
        assert!(sol.v_err_m_s < solver.tol_v_m_s);
    }

    #[test]
    fn pvg3d_respects_propellant_burnout_during_t_go() {
        let thrust = 4_000.0;
        let mass0 = 1_900.0;
        let isp = VR900_ISP_S;
        let ve = isp * G0_M_S2;
        let mdot = thrust / ve;
        let p0 = Vec3::new(0.0, 0.0, 1.0);
        // t_go = 5000 s is far beyond propellant burnout.
        let (dv, _) = thrust_integrals_gl4(p0, Vec3::ZERO, 5_000.0, mass0, thrust, mdot);
        let dv_rocket = ve * (mass0 / DRY_MASS_KG).ln();
        assert!(
            (dv.norm() - dv_rocket).abs() / dv_rocket < 0.01,
            "burnout dv {} should match rocket equation {}",
            dv.norm(),
            dv_rocket
        );
    }
}
