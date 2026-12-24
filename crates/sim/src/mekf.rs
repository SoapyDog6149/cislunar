//! 15-state Multiplicative Extended Kalman Filter (Phase 2/3).
//!
//! State error: δr(3), δv(3), δθ(3), b_g(3), b_a(3).
//! Attitude uses the multiplicative (Rodrigues) error; nominal attitude is a
//! unit quaternion, error is the 3-vector small-angle part.
//!
//! Handoff sensors (3-beam NDL, 100 Hz IMU, star tracker, optical TRN) are
//! fused at the interface level. **Flight noise numbers were not in the
//! reachable handoff** — when noise is enabled, the sigmas below are clearly
//! labelled **ASSUMED**, not flight data.
//! Ideal-sensor mode injects truth with zero noise for consistency tests.

use crate::dynamics::VehicleState;
use crate::frames::{Attitude, Body, BodyAttitude, MoonCentered, Vec3};

/// ASSUMED measurement / process sigmas (SI). Not flight data.
pub mod assumed_noise {
    pub const GYRO_RW_RAD_S_SQRT_HZ: f64 = 1e-4;
    pub const ACCEL_RW_M_S2_SQRT_HZ: f64 = 1e-3;
    pub const STAR_TRACKER_RAD: f64 = 1e-4;
    pub const TRN_POS_M: f64 = 50.0;
}

const N: usize = 15;

#[derive(Clone, Debug)]
pub struct Mekf {
    pub q: BodyAttitude,
    pub r_mci: Vec3<MoonCentered>,
    pub v_mci: Vec3<MoonCentered>,
    pub gyro_bias: Vec3<Body>,
    pub accel_bias: Vec3<Body>,
    pub p: [[f64; N]; N],
    pub use_assumed_noise: bool,
    /// When true (STRESS), skip measurement updates on a simple schedule.
    pub sensor_dropouts: bool,
    pub update_count: u64,
}

impl Mekf {
    pub fn from_truth(state: &VehicleState, use_assumed_noise: bool, sensor_dropouts: bool) -> Self {
        let mut p = [[0.0; N]; N];
        for i in 0..3 {
            p[i][i] = 1.0;
            p[3 + i][3 + i] = 0.01;
            p[6 + i][6 + i] = 1e-6;
            p[9 + i][9 + i] = 1e-8;
            p[12 + i][12 + i] = 1e-6;
        }
        Self {
            q: state.attitude,
            r_mci: state.position_mci.0,
            v_mci: state.velocity_mci.0,
            gyro_bias: Vec3::ZERO,
            accel_bias: Vec3::ZERO,
            p,
            use_assumed_noise,
            sensor_dropouts,
            update_count: 0,
        }
    }

    /// IMU predict with specific force and gyro in body, propagating full
    /// 15x15 error-state covariance via `P ← Φ P Φᵀ + Q`.
    pub fn predict_imu(
        &mut self,
        gyro_body: Vec3<Body>,
        accel_body: Vec3<Body>,
        gravity_mci: Vec3<MoonCentered>,
        dt: f64,
    ) {
        let w = gyro_body - self.gyro_bias;
        let a_b = accel_body - self.accel_bias;

        // Build discrete-time error-state transition Φ = I + F dt (+ ½ dt² coupling for r)
        // using pre-update attitude R (Body -> MCI).
        let r_mat = quat_to_rot_mat(self.q);
        let a_skew = skew(a_b);
        let w_skew = skew(w);
        let r_a_skew = mat3_mul(r_mat, a_skew);

        let mut phi = [[0.0; N]; N];
        for i in 0..N {
            phi[i][i] = 1.0;
        }
        // δr_{k+1} = δr + dt δv - 0.5 dt² R [a_b]_× δθ - 0.5 dt² R δb_a
        // δv_{k+1} = δv - dt R [a_b]_× δθ - dt R δb_a
        // δθ_{k+1} = (I - dt [w]_×) δθ - dt δb_g
        let half_dt2 = 0.5 * dt * dt;
        for i in 0..3 {
            phi[i][3 + i] = dt;
            phi[6 + i][9 + i] = -dt;
            for j in 0..3 {
                phi[i][6 + j] = -half_dt2 * r_a_skew[i][j];
                phi[i][12 + j] = -half_dt2 * r_mat[i][j];
                phi[3 + i][6 + j] = -dt * r_a_skew[i][j];
                phi[3 + i][12 + j] = -dt * r_mat[i][j];
                phi[6 + i][6 + j] -= dt * w_skew[i][j];
            }
        }

        // Nominal state propagation.
        let (dqw, dqx, dqy, dqz) = quat_deriv(self.q, w);
        self.q.w += dqw * dt;
        self.q.x += dqx * dt;
        self.q.y += dqy * dt;
        self.q.z += dqz * dt;
        self.q.renormalize();

        let a_mci = self.q.rotate(a_b) + gravity_mci;
        self.r_mci = self.r_mci + self.v_mci.scale(dt) + a_mci.scale(0.5 * dt * dt);
        self.v_mci = self.v_mci + a_mci.scale(dt);

        // Covariance propagation: P ← Φ P Φᵀ + Q, symmetrized.
        let mut tmp = [[0.0; N]; N];
        for i in 0..N {
            for k in 0..N {
                let pik = phi[i][k];
                if pik == 0.0 {
                    continue;
                }
                for j in 0..N {
                    tmp[i][j] += pik * self.p[k][j];
                }
            }
        }
        let mut p_next = [[0.0; N]; N];
        for i in 0..N {
            for j in 0..=i {
                let mut sum = 0.0;
                for k in 0..N {
                    sum += tmp[i][k] * phi[j][k];
                }
                p_next[i][j] = sum;
                p_next[j][i] = sum;
            }
        }

        let q_pos = if self.use_assumed_noise { 0.01 * dt } else { 1e-12 };
        let q_vel = if self.use_assumed_noise {
            assumed_noise::ACCEL_RW_M_S2_SQRT_HZ.powi(2) * dt
        } else {
            1e-12
        };
        let q_att = if self.use_assumed_noise {
            assumed_noise::GYRO_RW_RAD_S_SQRT_HZ.powi(2) * dt
        } else {
            1e-16
        };
        let q_bg = if self.use_assumed_noise { 1e-12 * dt } else { 1e-18 };
        let q_ba = if self.use_assumed_noise { 1e-10 * dt } else { 1e-16 };
        for i in 0..3 {
            p_next[i][i] += q_pos;
            p_next[3 + i][3 + i] += q_vel;
            p_next[6 + i][6 + i] += q_att;
            p_next[9 + i][9 + i] += q_bg;
            p_next[12 + i][12 + i] += q_ba;
        }
        self.p = p_next;
    }

    /// Scalar Joseph-form Kalman update for direct observation of state index `m`
    /// (`H = e_mᵀ`, measurement variance `r_var`, residual `innov = z - x_m`).
    /// Returns the 15-element error-state correction `dx = K * innov`.
    fn scalar_joseph_update(&mut self, m: usize, innov: f64, r_var: f64) -> [f64; N] {
        let s = (self.p[m][m] + r_var).max(1e-30);
        let mut k = [0.0; N];
        for i in 0..N {
            k[i] = self.p[i][m] / s;
        }
        let mut dx = [0.0; N];
        for i in 0..N {
            dx[i] = k[i] * innov;
        }

        // Joseph form: P_new = (I - K H) P (I - K H)ᵀ + K R Kᵀ
        // For H = e_mᵀ, let B = (I - K e_mᵀ) P, so B[i][j] = P[i][j] - K[i] P[m][j].
        // Then P_new[i][j] = B[i][j] - B[i][m] K[j] + K[i] r_var K[j].
        let mut b = [[0.0; N]; N];
        for i in 0..N {
            let ki = k[i];
            for j in 0..N {
                b[i][j] = self.p[i][j] - ki * self.p[m][j];
            }
        }
        let mut p_new = [[0.0; N]; N];
        for i in 0..N {
            for j in 0..=i {
                let v = b[i][j] - b[i][m] * k[j] + k[i] * r_var * k[j];
                p_new[i][j] = v;
                p_new[j][i] = v;
            }
        }
        self.p = p_new;
        dx
    }

    fn inject_error_state(&mut self, dx: &[f64; N]) {
        self.r_mci.x += dx[0];
        self.r_mci.y += dx[1];
        self.r_mci.z += dx[2];
        self.v_mci.x += dx[3];
        self.v_mci.y += dx[4];
        self.v_mci.z += dx[5];
        if let Some(dq) =
            Attitude::<Body, Body>::from_components(1.0, 0.5 * dx[6], 0.5 * dx[7], 0.5 * dx[8])
        {
            self.q = self.q.then_after(dq);
            self.q.renormalize();
        }
        self.gyro_bias.x += dx[9];
        self.gyro_bias.y += dx[10];
        self.gyro_bias.z += dx[11];
        self.accel_bias.x += dx[12];
        self.accel_bias.y += dx[13];
        self.accel_bias.z += dx[14];
    }

    /// Absolute position / velocity update (TRN stand-in) using Joseph form.
    pub fn update_absolute_nav(
        &mut self,
        r_meas: Vec3<MoonCentered>,
        v_meas: Vec3<MoonCentered>,
        step_index: u64,
    ) {
        self.update_count += 1;
        if self.sensor_dropouts && (step_index % 40 < 8) {
            return;
        }
        let r_sig = if self.use_assumed_noise {
            assumed_noise::TRN_POS_M
        } else {
            1e-9
        };
        let v_sig = if self.use_assumed_noise { 0.1 } else { 1e-9 };
        let r_var = r_sig * r_sig;
        let v_var = v_sig * v_sig;

        for i in 0..3 {
            let r_comp = [r_meas.x, r_meas.y, r_meas.z][i];
            let est = [self.r_mci.x, self.r_mci.y, self.r_mci.z][i];
            let dx = self.scalar_joseph_update(i, r_comp - est, r_var);
            self.inject_error_state(&dx);
        }
        for i in 0..3 {
            let v_comp = [v_meas.x, v_meas.y, v_meas.z][i];
            let est_v = [self.v_mci.x, self.v_mci.y, self.v_mci.z][i];
            let dx = self.scalar_joseph_update(3 + i, v_comp - est_v, v_var);
            self.inject_error_state(&dx);
        }
    }

    /// Star-tracker multiplicative attitude update using full small-angle
    /// residual `δθ ≈ 2 * vec(q⁻¹ ⊗ q_meas)` and Joseph-form covariance update.
    pub fn update_star_tracker(&mut self, q_meas: BodyAttitude, step_index: u64) {
        if self.sensor_dropouts && (step_index % 40 < 8) {
            return;
        }
        let sig = if self.use_assumed_noise {
            assumed_noise::STAR_TRACKER_RAD
        } else {
            1e-12
        };
        let r_var = sig * sig;

        // Recompute residual sequentially across the 3 attitude axes using the
        // full small-angle vector 2 * vec(q_err) so unity gain corrects 100% of δθ.
        let q_err = self.q.inverse().then_after(q_meas);
        let mut e = Vec3::<Body>::new(q_err.x, q_err.y, q_err.z);
        if q_err.w < 0.0 {
            e = e.scale(-1.0);
        }
        let dtheta_meas = e.scale(2.0);
        let innov = [dtheta_meas.x, dtheta_meas.y, dtheta_meas.z];
        let mut dx_total = [0.0; N];
        for i in 0..3 {
            // Remaining innovation along axis i after prior axes' cross-corrections.
            let rem = innov[i] - dx_total[6 + i];
            let dx = self.scalar_joseph_update(6 + i, rem, r_var);
            for j in 0..N {
                dx_total[j] += dx[j];
            }
        }
        self.inject_error_state(&dx_total);
    }

    pub fn position_error_m(&self, truth: &VehicleState) -> f64 {
        (self.r_mci - truth.position_mci.0).norm()
    }
    pub fn velocity_error_m_s(&self, truth: &VehicleState) -> f64 {
        (self.v_mci - truth.velocity_mci.0).norm()
    }
    pub fn attitude_error_rad(&self, truth: &VehicleState) -> f64 {
        let qe = self.q.inverse().then_after(truth.attitude);
        let mut v = Vec3::<Body>::new(qe.x, qe.y, qe.z);
        if qe.w < 0.0 {
            v = v.scale(-1.0);
        }
        2.0 * v.norm()
    }
}

fn quat_deriv(q: BodyAttitude, w: Vec3<Body>) -> (f64, f64, f64, f64) {
    let (qw, qx, qy, qz) = (q.w, q.x, q.y, q.z);
    let (wx, wy, wz) = (w.x, w.y, w.z);
    (
        0.5 * (-qx * wx - qy * wy - qz * wz),
        0.5 * (qw * wx + qy * wz - qz * wy),
        0.5 * (qw * wy + qz * wx - qx * wz),
        0.5 * (qw * wz + qx * wy - qy * wx),
    )
}

fn quat_to_rot_mat(q: BodyAttitude) -> [[f64; 3]; 3] {
    let (w, x, y, z) = (q.w, q.x, q.y, q.z);
    [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ]
}

fn skew(v: Vec3<Body>) -> [[f64; 3]; 3] {
    [[0.0, -v.z, v.y], [v.z, 0.0, -v.x], [-v.y, v.x, 0.0]]
}

fn mat3_mul(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut c = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            c[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    c
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn star_tracker_unity_gain_and_psd_covariance() {
        let mut truth = VehicleState::wet_circular_100km();
        let mut mekf = Mekf::from_truth(&truth, false, false);
        // Introduce a small 10 mrad attitude perturbation to truth.
        let angle = 0.01_f64;
        let dq = Attitude::<Body, Body>::from_components(
            (0.5 * angle).cos(),
            (0.5 * angle).sin(),
            0.0,
            0.0,
        )
        .unwrap();
        truth.attitude = truth.attitude.then_after(dq);
        truth.attitude.renormalize();

        // Single ideal star-tracker update should correct ~100% (not 50%) of the error.
        mekf.update_star_tracker(truth.attitude, 1);
        let err = mekf.attitude_error_rad(&truth);
        assert!(err < 1e-4, "expected near-zero error after unity-gain update, got {err}");

        // Covariance must remain symmetric and have non-negative diagonal (Joseph PSD).
        for i in 0..N {
            assert!(mekf.p[i][i] >= 0.0, "negative variance at p[{i}][{i}]");
            for j in 0..N {
                assert!(
                    (mekf.p[i][j] - mekf.p[j][i]).abs() < 1e-15,
                    "asymmetric covariance at ({i},{j})"
                );
            }
        }
    }

    #[test]
    fn predict_imu_makes_gyro_and_accel_biases_observable() {
        let mut truth = VehicleState::wet_circular_100km();
        truth.velocity_mci = crate::frames::Velocity(Vec3::ZERO);
        let mut mekf = Mekf::from_truth(&truth, true, false);
        // Give initial bias uncertainty so biases are estimable.
        for i in 0..3 {
            mekf.p[9 + i][9 + i] = 1e-4;
            mekf.p[12 + i][12 + i] = 1e-2;
        }
        let true_bg = Vec3::<Body>::new(0.002, -0.001, 0.0015);
        let true_ba = Vec3::<Body>::new(0.05, -0.03, 0.02);
        let g = Vec3::<MoonCentered>::ZERO;
        let dt = 0.1;

        // Stationary truth: measured gyro = true_bg, measured accel = true_ba.
        for step in 1..=200 {
            mekf.predict_imu(true_bg, true_ba, g, dt);
            mekf.update_star_tracker(truth.attitude, step);
            mekf.update_absolute_nav(truth.position_mci.0, truth.velocity_mci.0, step);
        }
        let bg_err = (mekf.gyro_bias - true_bg).norm();
        let ba_err = (mekf.accel_bias - true_ba).norm();
        assert!(bg_err < 2e-4, "gyro bias not observed: est={:?}, err={bg_err}", mekf.gyro_bias);
        assert!(ba_err < 1e-2, "accel bias not observed: est={:?}, err={ba_err}", mekf.accel_bias);
    }
}
