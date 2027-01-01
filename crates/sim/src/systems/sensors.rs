//! GNC sensor suite: multi-star-tracker with accurate lunar limb keep-out (`asin(R/r)`),
//! boresight-raycasted LiDAR & radar altimeter (`NO RETURN` / slant range / incidence),
//! optical hazard/landing cameras, and lever-arm drifting IMU.

use serde::{Deserialize, Serialize};

use crate::constants::MOON_RADIUS_M;
use crate::craft::SensorDefKind;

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
    #[serde(default = "default_imu_pos")]
    pub pos_body_m: [f64; 3],
    #[serde(default)]
    pub lever_arm_accel_body_m_s2: [f64; 3],
    /// Instantaneous pyroshock ring-down residual (g) after hold-down fire.
    #[serde(default)]
    pub pyroshock_g: f64,
    /// Latched counter of pyroshock hold-down firing events.
    #[serde(default)]
    pub pyroshock_event_count: u32,
    #[serde(default)]
    pub coning_sculling_accum_rad: f64,
}

fn default_imu_pos() -> [f64; 3] {
    [0.18, 0.21, 1.46]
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
pub struct StarTrackerUnit {
    pub id: String,
    pub hardpoint_id: String,
    pub boresight_body: [f64; 3],
    pub fov_deg: f64,
    pub sun_keepout_deg: f64,
    pub limb_keepout_deg: f64,
    pub powered: bool,
    pub healthy: bool,
    pub valid: bool,
    pub sun_angle_deg: f64,
    pub limb_angle_deg: f64,
    pub blind_reason: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RangefinderUnit {
    pub id: String,
    pub hardpoint_id: String,
    pub kind: SensorDefKind,
    pub pos_body_m: [f64; 3],
    pub boresight_body: [f64; 3],
    pub fov_deg: f64,
    pub max_range_m: f64,
    pub powered: bool,
    pub healthy: bool,
    pub has_return: bool,
    pub slant_range_m: Option<f64>,
    pub off_nadir_deg: f64,
    pub incidence_deg: f64,
    pub noise_sigma_m: f64,
    pub status: String,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OpticalCameraUnit {
    pub id: String,
    pub hardpoint_id: String,
    pub boresight_body: [f64; 3],
    pub fov_deg: f64,
    pub max_range_m: f64,
    pub sun_keepout_deg: f64,
    pub powered: bool,
    pub healthy: bool,
    pub blinded: bool,
    pub blind_reason: Option<String>,
    pub sun_angle_deg: f64,
    pub data_rate_kbps: f64,
    pub active_data_kbps: f64,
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
    #[serde(default)]
    pub star_trackers: Vec<StarTrackerUnit>,
    #[serde(default)]
    pub rangefinders: Vec<RangefinderUnit>,
    #[serde(default)]
    pub cameras: Vec<OpticalCameraUnit>,
    #[serde(default)]
    pub total_sensor_data_kbps: f64,
}

impl Default for SensorsState {
    fn default() -> Self {
        Self {
            imu: ImuState {
                powered: true,
                healthy: true,
                drift_deg: 0.0,
                gyro_bias_deg_h: 0.015,
                pos_body_m: default_imu_pos(),
                lever_arm_accel_body_m_s2: [0.0; 3],
                pyroshock_g: 0.0,
                pyroshock_event_count: 0,
                coning_sculling_accum_rad: 0.0,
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
            star_trackers: Vec::new(),
            rangefinders: Vec::new(),
            cameras: Vec::new(),
            total_sensor_data_kbps: 0.0,
        }
    }
}

impl SensorsState {
    pub fn from_craft(pkg: &crate::craft::CraftPackage) -> Self {
        let mut s = Self::default();
        let mut max_radar = 25_000.0_f64;
        let mut max_trn = 5_000.0_f64;
        for d in &pkg.systems.sensors {
            let b = normalize3(d.boresight_body);
            match d.kind {
                SensorDefKind::Imu => {
                    s.imu.pos_body_m = d.pos_body_m;
                    if d.gyro_bias_deg_h > 0.0 {
                        s.imu.gyro_bias_deg_h = d.gyro_bias_deg_h;
                    }
                }
                SensorDefKind::StarTracker => {
                    s.star_trackers.push(StarTrackerUnit {
                        id: d.id.clone(),
                        hardpoint_id: d.hardpoint_id.clone(),
                        boresight_body: b,
                        fov_deg: d.fov_deg.max(4.0),
                        sun_keepout_deg: if d.sun_keepout_deg > 0.0 {
                            d.sun_keepout_deg
                        } else {
                            28.0
                        },
                        limb_keepout_deg: if d.limb_keepout_deg > 0.0 {
                            d.limb_keepout_deg
                        } else {
                            18.0
                        },
                        powered: true,
                        healthy: true,
                        valid: true,
                        sun_angle_deg: 75.0,
                        limb_angle_deg: 65.0,
                        blind_reason: None,
                    });
                }
                SensorDefKind::Lidar | SensorDefKind::Radar => {
                    if d.kind == SensorDefKind::Radar && d.max_range_m > 0.0 {
                        max_radar = d.max_range_m;
                    }
                    if d.kind == SensorDefKind::Lidar && d.max_range_m > 0.0 {
                        max_trn = d.max_range_m;
                    }
                    s.rangefinders.push(RangefinderUnit {
                        id: d.id.clone(),
                        hardpoint_id: d.hardpoint_id.clone(),
                        kind: d.kind,
                        pos_body_m: d.pos_body_m,
                        boresight_body: b,
                        fov_deg: d.fov_deg.max(0.5),
                        max_range_m: d.max_range_m.max(100.0),
                        powered: true,
                        healthy: true,
                        has_return: false,
                        slant_range_m: None,
                        off_nadir_deg: 0.0,
                        incidence_deg: 0.0,
                        noise_sigma_m: 0.0,
                        status: "INIT".to_owned(),
                    });
                }
                SensorDefKind::OpticalCamera => {
                    s.cameras.push(OpticalCameraUnit {
                        id: d.id.clone(),
                        hardpoint_id: d.hardpoint_id.clone(),
                        boresight_body: b,
                        fov_deg: d.fov_deg.max(5.0),
                        max_range_m: d.max_range_m.max(100.0),
                        sun_keepout_deg: if d.sun_keepout_deg > 0.0 {
                            d.sun_keepout_deg
                        } else {
                            18.0
                        },
                        powered: true,
                        healthy: true,
                        blinded: false,
                        blind_reason: None,
                        sun_angle_deg: 90.0,
                        data_rate_kbps: d.data_rate_kbps.max(0.0),
                        active_data_kbps: 0.0,
                    });
                }
            }
        }
        s.altimeter_trn.max_radar_alt_m = max_radar;
        s.altimeter_trn.max_trn_alt_m = max_trn;
        s
    }

    #[allow(clippy::too_many_arguments)]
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
        self.step_detailed(
            dt_s,
            avionics_powered,
            trn_powered,
            alt_agl_m,
            pos_mci,
            sun_dir_mci,
            quat_body_to_mci,
            [0.0; 3],
            [0.0; 3],
            [0.0; 3],
            0.0,
        );
    }

    #[allow(clippy::too_many_arguments)]
    pub fn step_detailed(
        &mut self,
        dt_s: f64,
        avionics_powered: bool,
        trn_powered: bool,
        alt_agl_m: f64,
        pos_mci: [f64; 3],
        sun_dir_mci: [f64; 3],
        quat_body_to_mci: [f64; 4],
        omega_body: [f64; 3],
        alpha_body: [f64; 3],
        cg_body_m: [f64; 3],
        terrain_ground_h_m: f64,
    ) {
        self.imu.powered = avionics_powered;
        self.star_tracker.powered = avionics_powered;
        self.altimeter_trn.powered = trn_powered;

        // 1. IMU lever-arm acceleration: omega x (omega x r) + alpha x r
        let r_lever = [
            self.imu.pos_body_m[0] - cg_body_m[0],
            self.imu.pos_body_m[1] - cg_body_m[1],
            self.imu.pos_body_m[2] - cg_body_m[2],
        ];
        let wxr = cross3(omega_body, r_lever);
        let centripetal = cross3(omega_body, wxr);
        let tangential = cross3(alpha_body, r_lever);
        self.imu.lever_arm_accel_body_m_s2 = [
            centripetal[0] + tangential[0],
            centripetal[1] + tangential[1],
            centripetal[2] + tangential[2],
        ];

        let sun_hat = normalize3(sun_dir_mci);
        let r_norm = norm3(pos_mci).max(MOON_RADIUS_M);
        let nadir = [-pos_mci[0] / r_norm, -pos_mci[1] / r_norm, -pos_mci[2] / r_norm];
        let moon_half_deg = (MOON_RADIUS_M / r_norm).clamp(0.0, 1.0).asin().to_degrees();

        // 2. Star trackers (accurate Moon angular radius limb keep-out)
        if !self.star_trackers.is_empty() {
            let mut best_valid: Option<usize> = None;
            for (idx, st) in self.star_trackers.iter_mut().enumerate() {
                st.powered = avionics_powered;
                let dir_w = quat_rotate(quat_body_to_mci, st.boresight_body);
                let sun_ang = dot3(dir_w, sun_hat).clamp(-1.0, 1.0).acos().to_degrees();
                let nadir_ang = dot3(dir_w, nadir).clamp(-1.0, 1.0).acos().to_degrees();
                let limb_clear_deg = nadir_ang - moon_half_deg;
                st.sun_angle_deg = sun_ang;
                st.limb_angle_deg = limb_clear_deg;
                if !st.powered || !st.healthy || !self.star_tracker.healthy {
                    st.valid = false;
                    st.blind_reason = Some(if !st.healthy || !self.star_tracker.healthy {
                        "FAILED".into()
                    } else {
                        "NO PWR".into()
                    });
                } else if sun_ang < st.sun_keepout_deg {
                    st.valid = false;
                    st.blind_reason = Some("SUN BLIND".into());
                } else if limb_clear_deg < st.limb_keepout_deg {
                    st.valid = false;
                    st.blind_reason = Some("LIMB BLIND".into());
                } else {
                    st.valid = true;
                    st.blind_reason = None;
                    if best_valid.is_none() {
                        best_valid = Some(idx);
                    }
                }
            }
            let mirror = best_valid.unwrap_or(0);
            let m = &self.star_trackers[mirror];
            self.star_tracker.valid = m.valid;
            self.star_tracker.sun_angle_deg = m.sun_angle_deg;
            self.star_tracker.limb_angle_deg = m.limb_angle_deg;
            self.star_tracker.blind_reason = m.blind_reason.clone();
        } else {
            let st_dir = quat_rotate(quat_body_to_mci, [0.0, 1.0, 0.0]);
            let sun_ang = dot3(st_dir, sun_hat).clamp(-1.0, 1.0).acos().to_degrees();
            let nadir_ang = dot3(st_dir, nadir).clamp(-1.0, 1.0).acos().to_degrees();
            let limb_clear_deg = nadir_ang - moon_half_deg;
            self.star_tracker.sun_angle_deg = sun_ang;
            self.star_tracker.limb_angle_deg = limb_clear_deg;
            if !self.star_tracker.powered || !self.star_tracker.healthy {
                self.star_tracker.valid = false;
                self.star_tracker.blind_reason = Some(if !self.star_tracker.healthy {
                    "FAILED".into()
                } else {
                    "NO PWR".into()
                });
            } else if sun_ang < 28.0 {
                self.star_tracker.valid = false;
                self.star_tracker.blind_reason = Some("SUN BLIND".into());
            } else if limb_clear_deg < 18.0 {
                self.star_tracker.valid = false;
                self.star_tracker.blind_reason = Some("LIMB BLIND".into());
            } else {
                self.star_tracker.valid = true;
                self.star_tracker.blind_reason = None;
            }
        }

        // 3. IMU drift accumulates when no star tracker provides valid aiding.
        if self.imu.powered && self.imu.healthy {
            if self.star_tracker.valid {
                self.imu.drift_deg *= (-dt_s / 30.0).exp();
            } else {
                self.imu.drift_deg += self.imu.gyro_bias_deg_h * (dt_s / 3_600.0);
            }
        }

        // 4. Boresight-raycasted LiDAR & Radar Altimeter against local lunar sphere.
        let r_eff = MOON_RADIUS_M + terrain_ground_h_m;
        let mut total_kbps = 0.0;
        if !self.rangefinders.is_empty() {
            let mut radar_ok = false;
            let mut lidar_ok = false;
            for rf in &mut self.rangefinders {
                rf.powered = trn_powered;
                let off_body = quat_rotate(quat_body_to_mci, rf.pos_body_m);
                let ray_o = [
                    pos_mci[0] + off_body[0],
                    pos_mci[1] + off_body[1],
                    pos_mci[2] + off_body[2],
                ];
                let ray_d = normalize3(quat_rotate(quat_body_to_mci, rf.boresight_body));
                rf.off_nadir_deg = dot3(ray_d, nadir).clamp(-1.0, 1.0).acos().to_degrees();

                if !rf.powered || !rf.healthy || !self.altimeter_trn.healthy {
                    rf.has_return = false;
                    rf.slant_range_m = None;
                    rf.status = if !rf.healthy || !self.altimeter_trn.healthy {
                        "FAILED".into()
                    } else {
                        "NO PWR".into()
                    };
                    continue;
                }

                // Ray-sphere intersection: |o + t*d|^2 = r_eff^2
                let b = dot3(ray_o, ray_d);
                let c = dot3(ray_o, ray_o) - r_eff * r_eff;
                let disc = b * b - c;
                if disc < 0.0 {
                    rf.has_return = false;
                    rf.slant_range_m = None;
                    rf.incidence_deg = 90.0;
                    rf.status = "NO RETURN".into();
                } else {
                    let t_hit = -b - disc.sqrt();
                    if t_hit <= 0.0 {
                        rf.has_return = false;
                        rf.slant_range_m = None;
                        rf.incidence_deg = 90.0;
                        rf.status = "NO RETURN".into();
                    } else if t_hit > rf.max_range_m {
                        rf.has_return = false;
                        rf.slant_range_m = None;
                        rf.incidence_deg = 0.0;
                        rf.status = "OUT OF RANGE".into();
                    } else {
                        let hit = [
                            ray_o[0] + ray_d[0] * t_hit,
                            ray_o[1] + ray_d[1] * t_hit,
                            ray_o[2] + ray_d[2] * t_hit,
                        ];
                        let n_surf = normalize3(hit);
                        let cos_inc = (-dot3(ray_d, n_surf)).clamp(0.0, 1.0);
                        let inc_deg = cos_inc.acos().to_degrees();
                        rf.incidence_deg = inc_deg;
                        if inc_deg > 72.0 {
                            rf.has_return = false;
                            rf.slant_range_m = None;
                            rf.status = "NO RETURN".into();
                        } else {
                            rf.has_return = true;
                            rf.slant_range_m = Some(t_hit);
                            rf.noise_sigma_m = (0.05 + 0.0012 * t_hit) / cos_inc.max(0.25);
                            rf.status = "LOCK".into();
                            if rf.kind == SensorDefKind::Radar {
                                radar_ok = true;
                                total_kbps += 16.0;
                            } else {
                                lidar_ok = true;
                                total_kbps += 120.0;
                            }
                        }
                    }
                }
            }
            self.altimeter_trn.radar_valid = radar_ok;
            self.altimeter_trn.lidar_trn_valid = lidar_ok;
        } else {
            self.altimeter_trn.radar_valid =
                trn_powered && self.altimeter_trn.healthy && alt_agl_m <= self.altimeter_trn.max_radar_alt_m;
            self.altimeter_trn.lidar_trn_valid =
                trn_powered && self.altimeter_trn.healthy && alt_agl_m <= self.altimeter_trn.max_trn_alt_m;
        }

        // 5. Optical cameras (sun blinding + nadir terrain visibility + SSR data rate)
        for cam in &mut self.cameras {
            cam.powered = avionics_powered;
            let dir_w = normalize3(quat_rotate(quat_body_to_mci, cam.boresight_body));
            let sun_ang = dot3(dir_w, sun_hat).clamp(-1.0, 1.0).acos().to_degrees();
            let off_nadir = dot3(dir_w, nadir).clamp(-1.0, 1.0).acos().to_degrees();
            cam.sun_angle_deg = sun_ang;
            if !cam.powered || !cam.healthy {
                cam.blinded = true;
                cam.blind_reason = Some(if !cam.healthy { "FAILED".into() } else { "NO PWR".into() });
                cam.active_data_kbps = 0.0;
            } else if sun_ang < cam.sun_keepout_deg {
                cam.blinded = true;
                cam.blind_reason = Some("SUN BLIND".into());
                cam.active_data_kbps = 0.0;
            } else {
                cam.blinded = false;
                cam.blind_reason = None;
                cam.active_data_kbps = if off_nadir < 80.0 && alt_agl_m <= cam.max_range_m {
                    cam.data_rate_kbps
                } else {
                    0.0
                };
                total_kbps += cam.active_data_kbps;
            }
        }
        self.total_sensor_data_kbps = total_kbps;
    }
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn norm3(v: [f64; 3]) -> f64 {
    dot3(v, v).sqrt()
}

fn normalize3(v: [f64; 3]) -> [f64; 3] {
    let n = norm3(v);
    if n > 1e-12 {
        [v[0] / n, v[1] / n, v[2] / n]
    } else {
        [0.0, 0.0, -1.0]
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

impl SensorsState {
    /// Brief high-g damped pyroshock into IMU (leg hold-down frangibolt).
    pub fn inject_pyroshock(&mut self, peak_g: f64) {
        if peak_g > 0.0 {
            self.imu.pyroshock_g = self.imu.pyroshock_g.max(peak_g);
            self.imu.pyroshock_event_count = self.imu.pyroshock_event_count.saturating_add(1);
        }
    }

    pub fn decay_pyroshock(&mut self, dt_s: f64) {
        if dt_s <= 0.0 {
            return;
        }
        let damp = (-dt_s * 25.0).exp();
        self.imu.pyroshock_g *= damp;
        if self.imu.pyroshock_g < 0.05 {
            self.imu.pyroshock_g = 0.0;
        }
    }
}
