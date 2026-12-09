//! 3D Primer Vector Guidance (Lawden / PEG-style).
//!
//! Handoff §4.1:
//! - Primer `p(t) = p0 + ṗ0 t`, `u = p / ‖p‖`
//! - 4-point Gauss–Legendre for Δv_T and Δr_T
//! - Damped Newton–Raphson on `(p0, ṗ0, t_go)`
//! - Transversality `H(t_f) = −ṗ0·v_f + p(t_f)·g(r_f) + ‖p(t_f)‖ T/m_f = 0`
//!
//! Gravity over the burn is treated as **constant** at the current position
//! (classic PEG approximation). Mass depletes with constant thrust and Isp.

use crate::constants::{G0_M_S2, VR900_ISP_S};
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

/// Thrust integrals via 4-point Gauss–Legendre on [0, t_go].
/// Returns (Δv, Δr) where
/// Δv = ∫ a(t) u(t) dt,  Δr = ∫ (t_go − t) a(t) u(t) dt,
/// a(t) = T / (m0 − ṁ t).
pub fn thrust_integrals_gl4(
    p0: Vec3<MoonCentered>,
    pdot0: Vec3<MoonCentered>,
    t_go: f64,
    mass0: f64,
    thrust: f64,
    mdot: f64,
) -> (Vec3<MoonCentered>, Vec3<MoonCentered>) {
    let half = 0.5 * t_go;
    let mut dv = Vec3::<MoonCentered>::ZERO;
    let mut dr = Vec3::<MoonCentered>::ZERO;
    for i in 0..4 {
        let t = half * (GL4_XI[i] + 1.0);
        let w = GL4_W[i] * half;
        let m = (mass0 - mdot * t).max(1.0);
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
    let (dv, dr) = thrust_integrals_gl4(p0, pdot0, t_go, prob.mass0_kg, prob.thrust_n, mdot);
    let g = prob.g_mci;
    let v_f = prob.v0 + g.scale(t_go) + dv;
    let r_f = prob.r0 + prob.v0.scale(t_go) + g.scale(0.5 * t_go * t_go) + dr;
    let m_f = (prob.mass0_kg - mdot * t_go).max(1.0);
    let p_f = primer_at(p0, pdot0, t_go);
    let p_f_n = p_f.norm();
    // H(tf) = −ṗ0 · v_f + p(tf) · g + ‖p(tf)‖ T/m_f
    let h = -pdot0.dot(v_f) + p_f.dot(g) + p_f_n * (prob.thrust_n / m_f);
    (r_f, v_f, h, m_f)
}

/// Residual: [r−r_t (3), v−v_t (3), H, ‖p0‖−1] (8). Decision: [p0(3), ṗ0(3), t_go] (7)
/// with ‖p0‖−1 closing the scale. We use 7 residuals: r(3), v(3), H and project p0 onto
/// the unit sphere each iteration (scale removed from the Newton state).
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

/// Decision state: (θ, φ, ṗx, ṗy, ṗz, t_go) — unit primer via spherical angles.
fn pack6(p0: Vec3<MoonCentered>, pdot0: Vec3<MoonCentered>, t_go: f64) -> [f64; 6] {
    let u = unit(p0);
    let theta = u.z.clamp(-1.0, 1.0).acos();
    let phi = u.y.atan2(u.x);
    [theta, phi, pdot0.x, pdot0.y, pdot0.z, t_go]
}

fn unpack6(x: [f64; 6]) -> (Vec3<MoonCentered>, Vec3<MoonCentered>, f64) {
    let (sth, cth) = x[0].sin_cos();
    let (sph, cph) = x[1].sin_cos();
    let p0 = Vec3::new(sth * cph, sth * sph, cth);
    let pdot0 = Vec3::new(x[2], x[3], x[4]);
    (p0, pdot0, x[5])
}

fn fd_jacobian6(prob: &Pvg3dProblem, x: [f64; 6]) -> [[f64; 6]; 7] {
    let (p0, pdot0, t_go) = unpack6(x);
    let f0 = residual7(prob, p0, pdot0, t_go);
    let mut j = [[0.0; 6]; 7];
    let eps = 1e-7;
    for k in 0..6 {
        let mut xp = x;
        let step = eps * (1.0 + xp[k].abs());
        xp[k] += step;
        let (p0p, pdot0p, t_gop) = unpack6(xp);
        if t_gop <= 1e-3 {
            continue;
        }
        let fp = residual7(prob, p0p, pdot0p, t_gop);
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

/// Least-squares for 7 residuals × 6 unknowns: (JᵀJ)Δ = −Jᵀf.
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

/// Least-squares: solve (JᵀJ) Δ = −Jᵀ f for 6×7 J.
impl Pvg3dSolver {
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

    /// Newton on (r,v) only with free `t_go` (6 residuals). Used to verify the
    /// GL4 + NR loop on a manufactured fixed-primer case where `H(tf)` is not
    /// necessarily zero. Full transversality solve is [`solve`].
    pub fn solve_rv(
        &self,
        prob: &Pvg3dProblem,
        p0_guess: Vec3<MoonCentered>,
        pdot_guess: Vec3<MoonCentered>,
        t_go_guess: f64,
    ) -> Pvg3dSolution {
        let mut p0 = unit(p0_guess);
        let mut pdot0 = pdot_guess;
        let mut t_go = t_go_guess.max(1.0);
        let mut status = PvgSolveStatus::MaxIterations;
        let mut iters = 0;
        let mut h_tf = 0.0;
        let mut r_err = f64::INFINITY;
        let mut v_err = f64::INFINITY;
        for it in 0..self.max_iter {
            iters = it + 1;
            let f7 = residual7(prob, p0, pdot0, t_go);
            r_err = Vec3::<MoonCentered>::new(f7[0], f7[1], f7[2]).norm();
            v_err = Vec3::<MoonCentered>::new(f7[3], f7[4], f7[5]).norm();
            h_tf = f7[6];
            if r_err < self.tol_r_m && v_err < self.tol_v_m_s {
                status = PvgSolveStatus::Converged;
                break;
            }
            let f = [f7[0], f7[1], f7[2], f7[3], f7[4], f7[5]];
            let x = pack6(p0, pdot0, t_go);
            let mut j = [[0.0; 6]; 6];
            let eps = 1e-7;
            for k in 0..6 {
                let mut xp = x;
                let step = eps * (1.0 + xp[k].abs());
                xp[k] += step;
                let (p0p, pdot0p, t_gop) = unpack6(xp);
                if t_gop <= 1e-3 {
                    continue;
                }
                let fp = residual7(prob, p0p, pdot0p, t_gop);
                for i in 0..6 {
                    j[i][k] = (fp[i] - f[i]) / step;
                }
            }
            let Some(dx) = solve_linear6(j, f) else {
                status = PvgSolveStatus::SingularJacobian;
                break;
            };
            let mut damp = self.damp;
            let f_norm = f.iter().map(|v| v * v).sum::<f64>().sqrt();
            let mut accepted = false;
            for _ in 0..8 {
                let mut xn = x;
                for k in 0..6 {
                    xn[k] += damp * dx[k];
                }
                if xn[5] < 0.5 {
                    xn[5] = 0.5;
                }
                let (np0, npdot, nt) = unpack6(xn);
                let fp = residual7(prob, np0, npdot, nt);
                let n1 = fp[..6].iter().map(|v| v * v).sum::<f64>().sqrt();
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
                let mut xn = x;
                for k in 0..6 {
                    xn[k] += 0.05 * self.damp * dx[k];
                }
                if xn[5] < 0.5 {
                    xn[5] = 0.5;
                }
                let (np0, npdot, nt) = unpack6(xn);
                p0 = np0;
                pdot0 = npdot;
                t_go = nt;
            }
        }
        let f7 = residual7(prob, p0, pdot0, t_go);
        r_err = Vec3::<MoonCentered>::new(f7[0], f7[1], f7[2]).norm();
        v_err = Vec3::<MoonCentered>::new(f7[3], f7[4], f7[5]).norm();
        h_tf = f7[6];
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

    pub fn solve(&self, prob: &Pvg3dProblem, p0_guess: Vec3<MoonCentered>, pdot_guess: Vec3<MoonCentered>, t_go_guess: f64) -> Pvg3dSolution {
        let mut p0 = unit(p0_guess);
        let mut pdot0 = pdot_guess;
        let mut t_go = t_go_guess.max(1.0);
        let mut status = PvgSolveStatus::MaxIterations;
        let mut iters = 0;
        let mut h_tf = 0.0;
        let mut r_err = f64::INFINITY;
        let mut v_err = f64::INFINITY;
        for it in 0..self.max_iter {
            iters = it + 1;
            if t_go <= 1e-3 {
                status = PvgSolveStatus::InvalidTgo;
                break;
            }
            let f = residual7(prob, p0, pdot0, t_go);
            r_err = Vec3::<MoonCentered>::new(f[0], f[1], f[2]).norm();
            v_err = Vec3::<MoonCentered>::new(f[3], f[4], f[5]).norm();
            h_tf = f[6];
            if r_err < self.tol_r_m && v_err < self.tol_v_m_s && h_tf.abs() < self.tol_h {
                status = PvgSolveStatus::Converged;
                break;
            }
            let x = pack6(p0, pdot0, t_go);
            let j = fd_jacobian6(prob, x);
            let Some(dx) = solve_normal7x6_full(j, f) else {
                status = PvgSolveStatus::SingularJacobian;
                break;
            };
            let mut damp = self.damp;
            let f_norm = f.iter().map(|v| v * v).sum::<f64>().sqrt();
            let mut accepted = false;
            for _ in 0..8 {
                let mut xn = x;
                for k in 0..6 {
                    xn[k] += damp * dx[k];
                }
                if xn[5] < 0.5 {
                    xn[5] = 0.5;
                }
                let (np0, npdot, nt) = unpack6(xn);
                let f1 = residual7(prob, np0, npdot, nt);
                let n1 = f1.iter().map(|v| v * v).sum::<f64>().sqrt();
                if n1 < f_norm * 1.05 {
                    p0 = np0;
                    pdot0 = npdot;
                    t_go = nt;
                    accepted = true;
                    break;
                }
                damp *= 0.5;
            }
            if !accepted {
                let mut xn = x;
                for k in 0..6 {
                    xn[k] += 0.05 * self.damp * dx[k];
                }
                if xn[5] < 0.5 {
                    xn[5] = 0.5;
                }
                let (np0, npdot, nt) = unpack6(xn);
                p0 = np0;
                pdot0 = npdot;
                t_go = nt;
            }
        }
        let f = residual7(prob, p0, pdot0, t_go);
        r_err = Vec3::<MoonCentered>::new(f[0], f[1], f[2]).norm();
        v_err = Vec3::<MoonCentered>::new(f[3], f[4], f[5]).norm();
        h_tf = f[6];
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
    pub fn steering_u(
        sol: &Pvg3dSolution,
        t: f64,
    ) -> Vec3<MoonCentered> {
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
