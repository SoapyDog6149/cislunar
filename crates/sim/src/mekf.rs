//! 15-state Multiplicative Extended Kalman Filter (Phase 2).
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
//!
//! Not tested in Phase 2: full coupled F P Fᵀ propagation, NDL beam geometry,
//! optical TRN map-matching, or Monte Carlo noise tuning.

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

    /// IMU predict with specific force and gyro in body.
    pub fn predict_imu(
        &mut self,
        gyro_body: Vec3<Body>,
        accel_body: Vec3<Body>,
        gravity_mci: Vec3<MoonCentered>,
        dt: f64,
    ) {
        let w = gyro_body - self.gyro_bias;
        let a_b = accel_body - self.accel_bias;
        let (dqw, dqx, dqy, dqz) = quat_deriv(self.q, w);
        self.q.w += dqw * dt;
        self.q.x += dqx * dt;
        self.q.y += dqy * dt;
        self.q.z += dqz * dt;
        self.q.renormalize();

        let a_mci = self.q.rotate(a_b) + gravity_mci;
        self.r_mci = self.r_mci + self.v_mci.scale(dt) + a_mci.scale(0.5 * dt * dt);
        self.v_mci = self.v_mci + a_mci.scale(dt);

        let q_pos = if self.use_assumed_noise { 0.01 * dt } else { 1e-12 };
        let q_vel = if self.use_assumed_noise { 0.01 * dt } else { 1e-12 };
        let q_att = if self.use_assumed_noise {
            assumed_noise::GYRO_RW_RAD_S_SQRT_HZ.powi(2) * dt
        } else {
            1e-16
        };
        for i in 0..3 {
            self.p[i][i] += q_pos;
            self.p[3 + i][3 + i] += q_vel;
            self.p[6 + i][6 + i] += q_att;
        }
    }

    /// Absolute position / velocity update (TRN stand-in).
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

        for i in 0..3 {
            let r_comp = [r_meas.x, r_meas.y, r_meas.z][i];
            let est = [self.r_mci.x, self.r_mci.y, self.r_mci.z][i];
            let innov = r_comp - est;
            let s = self.p[i][i] + r_sig * r_sig;
            let k = self.p[i][i] / s;
            let corr = k * innov;
            match i {
                0 => self.r_mci.x += corr,
                1 => self.r_mci.y += corr,
                _ => self.r_mci.z += corr,
            }
            self.p[i][i] *= 1.0 - k;

            let v_comp = [v_meas.x, v_meas.y, v_meas.z][i];
            let est_v = [self.v_mci.x, self.v_mci.y, self.v_mci.z][i];
            let innov_v = v_comp - est_v;
            let sv = self.p[3 + i][3 + i] + v_sig * v_sig;
            let kv = self.p[3 + i][3 + i] / sv;
            match i {
                0 => self.v_mci.x += kv * innov_v,
                1 => self.v_mci.y += kv * innov_v,
                _ => self.v_mci.z += kv * innov_v,
            }
            self.p[3 + i][3 + i] *= 1.0 - kv;
        }
    }

    /// Star-tracker multiplicative attitude update.
    pub fn update_star_tracker(&mut self, q_meas: BodyAttitude, step_index: u64) {
        if self.sensor_dropouts && (step_index % 40 < 8) {
            return;
        }
        let q_err = self.q.inverse().then_after(q_meas);
        let mut e = Vec3::<Body>::new(q_err.x, q_err.y, q_err.z);
        if q_err.w < 0.0 {
            e = e.scale(-1.0);
        }
        let sig = if self.use_assumed_noise {
            assumed_noise::STAR_TRACKER_RAD
        } else {
            1e-12
        };
        // Combined small-angle correction from the three attitude states.
        let mut dtheta = Vec3::<Body>::ZERO;
        for i in 0..3 {
            let innov = [e.x, e.y, e.z][i];
            let s = self.p[6 + i][6 + i] + sig * sig;
            let k = self.p[6 + i][6 + i] / s;
            let dt_i = k * innov;
            match i {
                0 => dtheta.x = dt_i,
                1 => dtheta.y = dt_i,
                _ => dtheta.z = dt_i,
            }
            self.p[6 + i][6 + i] *= 1.0 - k;
        }
        // q ← q ⊗ δq(dθ)
        if let Some(dq) =
            Attitude::<Body, Body>::from_components(1.0, 0.5 * dtheta.x, 0.5 * dtheta.y, 0.5 * dtheta.z)
        {
            self.q = self.q.then_after(dq);
            self.q.renormalize();
        }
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
