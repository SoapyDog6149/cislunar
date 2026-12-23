//! 2D bilinear-tangent steering — planar / uniform-gravity baseline (plan §13).
//!
//! `tan θ(t) = (a + b t) / (1 + c t)` in the orbital plane. Out-of-plane command is
//! identically zero. Labelled as the uniform-gravity optimal baseline
//! (https://doi.org/10.2514/6.2010-8026); lunar inverse-square / GRAIL departs from that.
//!
//! Primer in-plane: `p_x = s(1 + c t)`, `p_z = s(a + b t)` with default `s = −1`
//! (braking half-plane). The third MCI component along the orbit normal is 0.

use crate::frames::{MoonCentered, Vec3};

#[derive(Clone, Copy, Debug)]
pub struct Bilinear2dSolution {
    pub a: f64,
    pub b: f64,
    pub c: f64,
    pub sign: f64,
    pub t_go_s: f64,
    /// Orbital-plane basis at freeze: e_x downrange (along v projected), e_z radial-ish up.
    pub e_downrange: Vec3<MoonCentered>,
    pub e_lift: Vec3<MoonCentered>,
    pub e_normal: Vec3<MoonCentered>,
}

impl Bilinear2dSolution {
    /// Unit thrust direction in MCI at time `t` (out-of-plane = 0).
    pub fn steering_u(&self, t: f64) -> Vec3<MoonCentered> {
        let px = self.sign * (1.0 + self.c * t);
        let pz = self.sign * (self.a + self.b * t);
        let n = (px * px + pz * pz).sqrt().max(1e-15);
        let ux = px / n;
        let uz = pz / n;
        self.e_downrange.scale(ux) + self.e_lift.scale(uz)
    }
}

/// Build the LVLH-like plane from position/velocity: normal = r×v, downrange = v_horiz.
pub fn orbital_plane_basis(
    r: Vec3<MoonCentered>,
    v: Vec3<MoonCentered>,
) -> (Vec3<MoonCentered>, Vec3<MoonCentered>, Vec3<MoonCentered>) {
    let e_normal = r.cross(v).normalized();
    let e_radial = r.normalized();
    // Downrange: horizontal along track (v with radial removed), fallback to normal×radial.
    let v_h = v - e_radial.scale(v.dot(e_radial));
    let e_downrange = if v_h.norm() > 1e-6 {
        v_h.normalized()
    } else {
        e_normal.cross(e_radial).normalized()
    };
    // Lift in-plane "up" ≈ radial projected orthogonal to downrange (for braking θ from +x).
    let e_lift = e_normal.cross(e_downrange).normalized();
    (e_downrange, e_lift, e_normal)
}

/// Instantaneous bilinear steering in the current orbital plane.
pub fn bilinear_steering_plane(
    r: Vec3<MoonCentered>,
    v: Vec3<MoonCentered>,
    a: f64,
    b: f64,
    c: f64,
    sign: f64,
    t: f64,
) -> Vec3<MoonCentered> {
    let sol = Bilinear2dSolution {
        a,
        b,
        c,
        sign,
        t_go_s: 0.0,
        e_downrange: orbital_plane_basis(r, v).0,
        e_lift: orbital_plane_basis(r, v).1,
        e_normal: orbital_plane_basis(r, v).2,
    };
    let u = sol.steering_u(t);
    // Hard guarantee: out-of-plane component killed.
    let n = sol.e_normal;
    u - n.scale(u.dot(n))
}

#[derive(Clone, Copy, Debug)]
pub struct Bilinear2dSolver {
    pub max_iter: usize,
    pub damp: f64,
}

impl Default for Bilinear2dSolver {
    fn default() -> Self {
        Self {
            max_iter: 30,
            damp: 0.5,
        }
    }
}

impl Bilinear2dSolver {
    /// Fit (a,b,c,t_go) so a planar uniform-g prediction hits (x_f, z_f, vx_f, vz_f)
    /// in the freeze plane. Uses the same GL4 thrust integrals as 3D PVG but with
    /// out-of-plane primer component fixed at 0.
    pub fn solve_planar_gate(
        &self,
        r0: Vec3<MoonCentered>,
        v0: Vec3<MoonCentered>,
        mass0: f64,
        thrust: f64,
        isp: f64,
        g_plane: f64,
        target_downrange_m: f64,
        target_lift_m: f64,
        target_vd_m_s: f64,
        target_vl_m_s: f64,
        guess: [f64; 4], // a,b,c,t_go
    ) -> Option<Bilinear2dSolution> {
        use crate::constants::G0_M_S2;
        use crate::guidance::pvg3d::thrust_integrals_gl4;

        let (e_d, e_l, e_n) = orbital_plane_basis(r0, v0);
        // Uniform-g direction toward −r (magnitude g_plane).
        let g_mci = (-r0.normalized()).scale(g_plane);

        let mut x = guess;
        x[3] = x[3].max(1.0);
        let mdot = thrust / (isp * G0_M_S2);
        // Scale position (m) and velocity (m/s) residuals independently so the
        // linear system and stopping criteria do not mix incompatible units.
        const POS_SCALE_M: f64 = 50.0;
        const VEL_SCALE_M_S: f64 = 0.5;
        let scales = [POS_SCALE_M, POS_SCALE_M, VEL_SCALE_M_S, VEL_SCALE_M_S];

        for _ in 0..self.max_iter {
            x[3] = x[3].max(1.0);
            let (a, b, c, t_go) = (x[0], x[1], x[2], x[3]);
            let sign = -1.0;
            // Map bilinear to a 3D primer in plane: p = sign*(1+c t) e_d + sign*(a+b t) e_l
            let p0 = e_d.scale(sign) + e_l.scale(sign * a);
            let pdot0 = e_d.scale(sign * c) + e_l.scale(sign * b);
            let (dv, dr) = thrust_integrals_gl4(p0, pdot0, t_go, mass0, thrust, mdot);
            let v_f = v0 + g_mci.scale(t_go) + dv;
            let r_f = r0 + v0.scale(t_go) + g_mci.scale(0.5 * t_go * t_go) + dr;
            // Project into plane coordinates relative to start.
            let dr_vec = r_f - r0;
            let xd = dr_vec.dot(e_d);
            let xl = dr_vec.dot(e_l);
            let vd = v_f.dot(e_d);
            let vl = v_f.dot(e_l);
            let res_raw = [
                xd - target_downrange_m,
                xl - target_lift_m,
                vd - target_vd_m_s,
                vl - target_vl_m_s,
            ];
            let r_err = (res_raw[0].powi(2) + res_raw[1].powi(2)).sqrt();
            let v_err = (res_raw[2].powi(2) + res_raw[3].powi(2)).sqrt();
            if r_err < 5.0 && v_err < 0.5 {
                return Some(Bilinear2dSolution {
                    a,
                    b,
                    c,
                    sign,
                    t_go_s: t_go,
                    e_downrange: e_d,
                    e_lift: e_l,
                    e_normal: e_n,
                });
            }
            let f0 = [
                res_raw[0] / scales[0],
                res_raw[1] / scales[1],
                res_raw[2] / scales[2],
                res_raw[3] / scales[3],
            ];
            // Scaled FD Jacobian 4×4; x[3] is clamped >= 1.0 before FD and
            // perturbed positively so column 3 never collapses to zero.
            let mut j = [[0.0; 4]; 4];
            for k in 0..4 {
                let mut xp = x;
                let step = 1e-5 * (1.0 + xp[k].abs());
                xp[k] += step;
                let (a2, b2, c2, t2) = (xp[0], xp[1], xp[2], xp[3]);
                let p0b = e_d.scale(sign) + e_l.scale(sign * a2);
                let pdot0b = e_d.scale(sign * c2) + e_l.scale(sign * b2);
                let (dvb, drb) = thrust_integrals_gl4(p0b, pdot0b, t2, mass0, thrust, mdot);
                let v_fb = v0 + g_mci.scale(t2) + dvb;
                let r_fb = r0 + v0.scale(t2) + g_mci.scale(0.5 * t2 * t2) + drb;
                let drb_vec = r_fb - r0;
                let fp = [
                    (drb_vec.dot(e_d) - target_downrange_m) / scales[0],
                    (drb_vec.dot(e_l) - target_lift_m) / scales[1],
                    (v_fb.dot(e_d) - target_vd_m_s) / scales[2],
                    (v_fb.dot(e_l) - target_vl_m_s) / scales[3],
                ];
                for i in 0..4 {
                    j[i][k] = (fp[i] - f0[i]) / step;
                }
            }
            // Solve J Δ = −f
            let Some(dx) = solve4(j, f0) else {
                return None;
            };
            for k in 0..4 {
                x[k] -= self.damp * dx[k];
            }
            if x[3] < 1.0 {
                x[3] = 1.0;
            }
        }
        None
    }
}

fn solve4(j: [[f64; 4]; 4], f: [f64; 4]) -> Option<[f64; 4]> {
    let mut a = [[0.0; 5]; 4];
    for i in 0..4 {
        for k in 0..4 {
            a[i][k] = j[i][k];
        }
        a[i][4] = f[i];
    }
    for col in 0..4 {
        let mut piv = col;
        let mut best = a[col][col].abs();
        for r in (col + 1)..4 {
            if a[r][col].abs() > best {
                best = a[r][col].abs();
                piv = r;
            }
        }
        if best < 1e-14 {
            return None;
        }
        a.swap(piv, col);
        for r in (col + 1)..4 {
            let factor = a[r][col] / a[col][col];
            for c in col..5 {
                a[r][c] -= factor * a[col][c];
            }
        }
    }
    let mut x = [0.0; 4];
    for i in (0..4).rev() {
        let mut s = a[i][4];
        for k in (i + 1)..4 {
            s -= a[i][k] * x[k];
        }
        x[i] = s / a[i][i];
    }
    Some(x)
}

/// Assert helper: steering has negligible out-of-plane component.
pub fn out_of_plane_fraction(u: Vec3<MoonCentered>, e_normal: Vec3<MoonCentered>) -> f64 {
    u.dot(e_normal).abs()
}
