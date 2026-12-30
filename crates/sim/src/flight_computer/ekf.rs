//! Phase 10 Onboard Flight Computer Error-State EKF.
//!
//! Strictly separates simulation ground truth from `fcc_est_state`:
//! fuses noisy, biased, lever-arm `imu0`, `lidar0`/`radar0`, and `st0` packets.
//! Under IMU bias + blinded Star Tracker, `|est - truth|` visibly drifts until re-acquisition.

use serde::{Deserialize, Serialize};

/// Onboard flight-computer estimated navigation state (separate from ground truth).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct FccEstimatedState {
    pub pos_mci_m: [f64; 3],
    pub vel_mci_mps: [f64; 3],
    /// Unit quaternion [w, x, y, z] body -> MCI.
    pub q_body_to_mci: [f64; 4],
    /// Estimated gyro bias in body frame (rad/s).
    pub gyro_bias_rad_s: [f64; 3],
    /// Estimated accel bias in body frame (m/s^2).
    pub accel_bias_m_s2: [f64; 3],
    /// 1-sigma position uncertainty (m).
    pub pos_sigma_m: f64,
    /// 1-sigma attitude uncertainty (rad).
    pub att_sigma_rad: f64,
    pub star_tracker_locked: bool,
    pub lidar_locked: bool,
    pub updates_st: u64,
    pub updates_lidar: u64,
}

impl Default for FccEstimatedState {
    fn default() -> Self {
        Self {
            pos_mci_m: [1_837_400.0, 0.0, 0.0],
            vel_mci_mps: [0.0, 1_633.0, 0.0],
            q_body_to_mci: [1.0, 0.0, 0.0, 0.0],
            gyro_bias_rad_s: [0.0; 3],
            accel_bias_m_s2: [0.0; 3],
            pos_sigma_m: 1.0,
            att_sigma_rad: 1e-4,
            star_tracker_locked: true,
            lidar_locked: false,
            updates_st: 0,
            updates_lidar: 0,
        }
    }
}

/// Raw sensor packet delivered over the virtual bus to the onboard EKF.
#[derive(Clone, Copy, Debug, Default)]
pub struct ImuPacket {
    /// Measured angular rate in body frame (rad/s), including true bias + noise.
    pub omega_body_rad_s: [f64; 3],
    /// Measured specific force in body frame (m/s^2), including lever-arm & bias.
    pub specific_force_body_m_s2: [f64; 3],
    /// IMU lever arm from CG in body frame (m).
    pub lever_arm_body_m: [f64; 3],
}

/// Lightweight error-state quaternion/position EKF running inside the Flight Computer.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OnboardEkf {
    pub est: FccEstimatedState,
    /// Diagonal error covariance proxies: [pos_var_m2, vel_var_m2_s2, att_var_rad2, bg_var]
    pub p_pos_m2: f64,
    pub p_vel_m2_s2: f64,
    pub p_att_rad2: f64,
    pub p_bg_rad2_s2: f64,
    /// Process noise parameters
    pub gyro_arw_rad_sqrt_s: f64,
    pub accel_vrw_mps_sqrt_s: f64,
    pub st_meas_sigma_rad: f64,
    pub lidar_meas_sigma_m: f64,
}

impl Default for OnboardEkf {
    fn default() -> Self {
        Self {
            est: FccEstimatedState::default(),
            p_pos_m2: 4.0,
            p_vel_m2_s2: 0.04,
            p_att_rad2: 1e-6,
            p_bg_rad2_s2: 1e-8,
            gyro_arw_rad_sqrt_s: 2.0e-4,
            accel_vrw_mps_sqrt_s: 1.5e-3,
            st_meas_sigma_rad: 2.5e-4,
            lidar_meas_sigma_m: 0.35,
        }
    }
}

impl OnboardEkf {
    pub fn from_initial(pos_mci: [f64; 3], vel_mci: [f64; 3], q_wxyz: [f64; 4]) -> Self {
        let mut s = Self::default();
        s.est.pos_mci_m = pos_mci;
        s.est.vel_mci_mps = vel_mci;
        s.est.q_body_to_mci = quat_norm(q_wxyz);
        s
    }

    /// IMU strapdown propagation with lever-arm compensation and covariance growth.
    pub fn predict_imu(&mut self, imu: &ImuPacket, grav_mci_m_s2: [f64; 3], dt_s: f64) {
        if dt_s <= 0.0 {
            return;
        }
        // Bias-corrected angular rate
        let w = [
            imu.omega_body_rad_s[0] - self.est.gyro_bias_rad_s[0],
            imu.omega_body_rad_s[1] - self.est.gyro_bias_rad_s[1],
            imu.omega_body_rad_s[2] - self.est.gyro_bias_rad_s[2],
        ];
        // Propagate quaternion q_dot = 0.5 * q * [0, w]
        let dq = quat_from_rotvec([w[0] * dt_s, w[1] * dt_s, w[2] * dt_s]);
        self.est.q_body_to_mci = quat_norm(quat_mul(self.est.q_body_to_mci, dq));

        // Remove centripetal lever-arm term w x (w x r_lever) and accel bias
        let w_x_r = cross3(w, imu.lever_arm_body_m);
        let centrip = cross3(w, w_x_r);
        let f_body = [
            imu.specific_force_body_m_s2[0] - centrip[0] - self.est.accel_bias_m_s2[0],
            imu.specific_force_body_m_s2[1] - centrip[1] - self.est.accel_bias_m_s2[1],
            imu.specific_force_body_m_s2[2] - centrip[2] - self.est.accel_bias_m_s2[2],
        ];
        let f_mci = quat_rotate(self.est.q_body_to_mci, f_body);
        let a_mci = [
            f_mci[0] + grav_mci_m_s2[0],
            f_mci[1] + grav_mci_m_s2[1],
            f_mci[2] + grav_mci_m_s2[2],
        ];

        for i in 0..3 {
            self.est.pos_mci_m[i] += self.est.vel_mci_mps[i] * dt_s + 0.5 * a_mci[i] * dt_s * dt_s;
            self.est.vel_mci_mps[i] += a_mci[i] * dt_s;
        }

        // Covariance propagation
        self.p_att_rad2 += (self.gyro_arw_rad_sqrt_s * self.gyro_arw_rad_sqrt_s + self.p_bg_rad2_s2 * dt_s) * dt_s;
        self.p_bg_rad2_s2 += 1e-11 * dt_s;
        self.p_vel_m2_s2 += self.accel_vrw_mps_sqrt_s * self.accel_vrw_mps_sqrt_s * dt_s + self.p_att_rad2 * 2.0 * dt_s;
        self.p_pos_m2 += self.p_vel_m2_s2 * dt_s * dt_s + 0.02 * dt_s;

        self.est.pos_sigma_m = self.p_pos_m2.sqrt();
        self.est.att_sigma_rad = self.p_att_rad2.sqrt();
    }

    /// Star Tracker (`st0`) attitude update. Skipped when blinded (Sun/plume/dust/occultation).
    pub fn update_star_tracker(&mut self, q_meas_wxyz: [f64; 4], blinded: bool, dt_since_last_s: f64) {
        self.est.star_tracker_locked = !blinded;
        if blinded {
            return;
        }
        let q_m = quat_norm(q_meas_wxyz);
        let q_err = quat_mul(quat_conj(self.est.q_body_to_mci), q_m);
        let err_vec = quat_to_small_rotvec(q_err);

        let r_var = self.st_meas_sigma_rad * self.st_meas_sigma_rad;
        let k_att = (self.p_att_rad2 / (self.p_att_rad2 + r_var)).clamp(0.05, 0.92);
        let corr = [err_vec[0] * k_att, err_vec[1] * k_att, err_vec[2] * k_att];
        self.est.q_body_to_mci = quat_norm(quat_mul(self.est.q_body_to_mci, quat_from_rotvec(corr)));
        self.p_att_rad2 = ((1.0 - k_att) * self.p_att_rad2).max(r_var * 0.25);

        // Coupled gyro-bias correction from innovation
        if dt_since_last_s > 1e-3 {
            let k_bg = (0.04 * k_att).clamp(0.0, 0.15);
            for i in 0..3 {
                self.est.gyro_bias_rad_s[i] -= (err_vec[i] / dt_since_last_s.max(0.05)) * k_bg;
                self.est.gyro_bias_rad_s[i] = self.est.gyro_bias_rad_s[i].clamp(-0.05, 0.05);
            }
            self.p_bg_rad2_s2 = (self.p_bg_rad2_s2 * (1.0 - 0.5 * k_bg)).max(1e-10);
        }

        self.est.att_sigma_rad = self.p_att_rad2.sqrt();
        self.est.updates_st = self.est.updates_st.saturating_add(1);
    }

    /// LiDAR / Radar (`lidar0` / `radar0`) radial altitude & range-rate update.
    pub fn update_lidar_altitude(&mut self, measured_radius_m: f64, valid: bool) {
        self.est.lidar_locked = valid;
        if !valid || measured_radius_m <= 1000.0 {
            return;
        }
        let r_est = (self.est.pos_mci_m[0].powi(2)
            + self.est.pos_mci_m[1].powi(2)
            + self.est.pos_mci_m[2].powi(2))
        .sqrt()
        .max(1.0);
        let innov = measured_radius_m - r_est;
        let r_var = self.lidar_meas_sigma_m * self.lidar_meas_sigma_m;
        let k_pos = (self.p_pos_m2 / (self.p_pos_m2 + r_var)).clamp(0.05, 0.90);
        let u = [
            self.est.pos_mci_m[0] / r_est,
            self.est.pos_mci_m[1] / r_est,
            self.est.pos_mci_m[2] / r_est,
        ];
        for i in 0..3 {
            self.est.pos_mci_m[i] += u[i] * innov * k_pos;
        }
        self.p_pos_m2 = ((1.0 - k_pos) * self.p_pos_m2).max(r_var * 0.25);
        self.est.pos_sigma_m = self.p_pos_m2.sqrt();
        self.est.updates_lidar = self.est.updates_lidar.saturating_add(1);
    }

    /// Attitude error angle (rad) between estimated quaternion and truth quaternion.
    pub fn attitude_error_rad(&self, truth_q_wxyz: [f64; 4]) -> f64 {
        let q_err = quat_mul(quat_conj(self.est.q_body_to_mci), quat_norm(truth_q_wxyz));
        2.0 * q_err[0].abs().clamp(0.0, 1.0).acos()
    }

    /// Position error norm (m) between estimated MCI position and truth.
    pub fn position_error_m(&self, truth_pos_mci: [f64; 3]) -> f64 {
        let dx = self.est.pos_mci_m[0] - truth_pos_mci[0];
        let dy = self.est.pos_mci_m[1] - truth_pos_mci[1];
        let dz = self.est.pos_mci_m[2] - truth_pos_mci[2];
        (dx * dx + dy * dy + dz * dz).sqrt()
    }
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn quat_norm(q: [f64; 4]) -> [f64; 4] {
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if n < 1e-12 {
        [1.0, 0.0, 0.0, 0.0]
    } else {
        [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
    }
}

fn quat_conj(q: [f64; 4]) -> [f64; 4] {
    [q[0], -q[1], -q[2], -q[3]]
}

fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

fn quat_from_rotvec(v: [f64; 3]) -> [f64; 4] {
    let th = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if th < 1e-10 {
        quat_norm([1.0, 0.5 * v[0], 0.5 * v[1], 0.5 * v[2]])
    } else {
        let half = 0.5 * th;
        let s = half.sin() / th;
        [half.cos(), v[0] * s, v[1] * s, v[2] * s]
    }
}

fn quat_to_small_rotvec(q: [f64; 4]) -> [f64; 3] {
    let sign = if q[0] < 0.0 { -1.0 } else { 1.0 };
    let v = [q[1] * sign, q[2] * sign, q[3] * sign];
    let v_norm = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if v_norm < 1e-10 {
        [2.0 * v[0], 2.0 * v[1], 2.0 * v[2]]
    } else {
        let angle = 2.0 * v_norm.atan2((q[0] * sign).abs());
        let scale = angle / v_norm;
        [v[0] * scale, v[1] * scale, v[2] * scale]
    }
}

fn quat_rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let qv = [0.0, v[0], v[1], v[2]];
    let r = quat_mul(quat_mul(q, qv), quat_conj(q));
    [r[1], r[2], r[3]]
}
