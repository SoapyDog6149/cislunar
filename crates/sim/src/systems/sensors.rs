//! Lightweight GNC sensor availability, keep-out cones, power gating, and drift hooks.

use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SensorKind {
    Imu,
    StarTracker,
    AltimeterTrn,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ImuState {
    pub powered: bool,
    pub healthy: bool,
    pub drift_deg: f64,
    pub gyro_bias_deg_h: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct StarTrackerState {
    pub powered: bool,
    pub healthy: bool,
    pub valid: bool,
    pub sun_angle_deg: f64,
    pub limb_angle_deg: f64,
    pub blind_reason: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AltimeterTrnState {
    pub powered: bool,
    pub healthy: bool,
    pub radar_valid: bool,
    pub lidar_trn_valid: bool,
    pub max_radar_alt_m: f64,
    pub max_trn_alt_m: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SensorsState {
    pub imu: ImuState,
    pub star_tracker: StarTrackerState,
    pub altimeter_trn: AltimeterTrnState,
}

impl Default for SensorsState {
    fn default() -> Self {
        Self {
            imu: ImuState {
                powered: true,
                healthy: true,
                drift_deg: 0.0,
                gyro_bias_deg_h: 0.015,
            },
            star_tracker: StarTrackerState {
                powered: true,
                healthy: true,
                valid: true,
                sun_angle_deg: 75.0,
                limb_angle_deg: 65.0,
                blind_reason: None,
            },
            altimeter_trn: AltimeterTrnState {
                powered: true,
                healthy: true,
                radar_valid: false,
                lidar_trn_valid: false,
                max_radar_alt_m: 25_000.0,
                max_trn_alt_m: 5_000.0,
            },
        }
    }
}

impl SensorsState {
    pub fn step(
        &mut self,
        dt_s: f64,
        avionics_powered: bool,
        trn_powered: bool,
        alt_agl_m: f64,
        pos_mci: [f64; 3],
        sun_dir_mci: [f64; 3],
        quat_body_to_mci: [f64; 4],
    ) {
        self.imu.powered = avionics_powered;
        self.star_tracker.powered = avionics_powered;
        self.altimeter_trn.powered = trn_powered;

        // Star tracker boresight along body +Y (dorsal)
        let st_dir = quat_rotate(quat_body_to_mci, [0.0, 1.0, 0.0]);
        let sun_dot = (st_dir[0] * sun_dir_mci[0] + st_dir[1] * sun_dir_mci[1] + st_dir[2] * sun_dir_mci[2]).clamp(-1.0, 1.0);
        let sun_ang = sun_dot.acos().to_degrees();
        let rn = (pos_mci[0] * pos_mci[0] + pos_mci[1] * pos_mci[1] + pos_mci[2] * pos_mci[2]).sqrt().max(1.0);
        let nadir = [-pos_mci[0] / rn, -pos_mci[1] / rn, -pos_mci[2] / rn];
        let nadir_dot = (st_dir[0] * nadir[0] + st_dir[1] * nadir[1] + st_dir[2] * nadir[2]).clamp(-1.0, 1.0);
        let limb_ang = nadir_dot.acos().to_degrees();

        self.star_tracker.sun_angle_deg = sun_ang;
        self.star_tracker.limb_angle_deg = limb_ang;
        if !self.star_tracker.powered || !self.star_tracker.healthy {
            self.star_tracker.valid = false;
            self.star_tracker.blind_reason = Some(if !self.star_tracker.healthy { "FAILED".into() } else { "NO PWR".into() });
        } else if sun_ang < 28.0 {
            self.star_tracker.valid = false;
            self.star_tracker.blind_reason = Some("SUN BLIND".into());
        } else if limb_ang < 18.0 {
            self.star_tracker.valid = false;
            self.star_tracker.blind_reason = Some("LIMB BLIND".into());
        } else {
            self.star_tracker.valid = true;
            self.star_tracker.blind_reason = None;
        }

        // IMU drift accumulates slowly when star tracker cannot aid/reset attitude solution.
        if self.imu.powered && self.imu.healthy {
            if self.star_tracker.valid {
                self.imu.drift_deg *= (-dt_s / 30.0).exp();
            } else {
                self.imu.drift_deg += self.imu.gyro_bias_deg_h * (dt_s / 3_600.0);
            }
        }

        self.altimeter_trn.radar_valid =
            trn_powered && self.altimeter_trn.healthy && alt_agl_m <= self.altimeter_trn.max_radar_alt_m;
        self.altimeter_trn.lidar_trn_valid =
            trn_powered && self.altimeter_trn.healthy && alt_agl_m <= self.altimeter_trn.max_trn_alt_m;
    }
}

fn quat_rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let t = [
        2.0 * (q[2] * v[2] - q[3] * v[1]),
        2.0 * (q[3] * v[0] - q[1] * v[2]),
        2.0 * (q[1] * v[1] - q[2] * v[0]),
    ];
    [
        v[0] + q[0] * t[0] + (q[2] * t[2] - q[3] * t[1]),
        v[1] + q[0] * t[1] + (q[3] * t[0] - q[1] * t[2]),
        v[2] + q[0] * t[2] + (q[1] * t[1] - q[2] * t[0]),
    ]
}
