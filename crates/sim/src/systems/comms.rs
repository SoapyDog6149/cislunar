//! Real Earth-Moon communications link budget: ephemeris Earth vector, spherical lunar
//! horizon occultation (far-side blackout), HGA/LGA pointing error, free-space path loss,
//! SNR (dB), bitrate (kbps), light-time latency (~1.28 s one-way / ~2.56 s RTT), and SSR drain.

use serde::{Deserialize, Serialize};

use crate::constants::MOON_RADIUS_M;
use crate::ephemeris::lunar_sky;
use crate::systems::campaign_contract::ScienceBuffer;

const SPEED_OF_LIGHT_M_S: f64 = 299_792_458.0;
const X_BAND_FREQ_HZ: f64 = 8.42e9;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum AntennaMode {
    Hga,
    Lga,
}

impl AntennaMode {
    pub const fn short_label(self) -> &'static str {
        match self {
            AntennaMode::Hga => "HGA",
            AntennaMode::Lga => "LGA",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum CommsTxMode {
    Standby,
    Rx,
    LowRateTx,
    HighRateTx,
}

impl CommsTxMode {
    pub const fn short_label(self) -> &'static str {
        match self {
            CommsTxMode::Standby => "STBY",
            CommsTxMode::Rx => "RX",
            CommsTxMode::LowRateTx => "LOW",
            CommsTxMode::HighRateTx => "HIGH",
        }
    }

    pub const fn power_w(self) -> f64 {
        match self {
            CommsTxMode::Standby => 8.0,
            CommsTxMode::Rx => 18.0,
            CommsTxMode::LowRateTx => 42.0,
            CommsTxMode::HighRateTx => 95.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LinkState {
    HgaLock,
    OmniLock,
    Occulted,
    NoPower,
    Standby,
    PlasmaBlackout,
}

impl LinkState {
    pub const fn badge_label(self) -> &'static str {
        match self {
            LinkState::HgaLock => "HGA",
            LinkState::OmniLock => "OMNI",
            LinkState::Occulted => "OCC",
            LinkState::NoPower => "LOS",
            LinkState::Standby => "STBY",
            LinkState::PlasmaBlackout => "BLK",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CommsState {
    pub antenna_mode: AntennaMode,
    pub tx_mode: CommsTxMode,
    pub link_state: LinkState,
    pub hga_gimbal_jammed: bool,
    pub earth_occulted: bool,
    pub earth_range_m: f64,
    pub earth_dir_mci: [f64; 3],
    pub pointing_error_deg: f64,
    pub fspl_db: f64,
    pub snr_db: f64,
    pub downlink_kbps: f64,
    pub one_way_light_time_s: f64,
    pub rtt_s: f64,
    pub signal_bars: u8,
    #[serde(default = "default_hga_pos")]
    pub hga_pos_body_m: [f64; 3],
    #[serde(default = "default_hga_bore")]
    pub hga_boresight_body: [f64; 3],
    #[serde(default = "default_dish_d")]
    pub dish_diameter_m: f64,
    #[serde(default = "default_hga_gain")]
    pub hga_gain_dbi: f64,
    #[serde(default = "default_lga_gain")]
    pub lga_gain_dbi: f64,
    #[serde(default = "default_beamwidth")]
    pub beamwidth_3db_deg: f64,
    #[serde(default = "default_gimbal_cone")]
    pub gimbal_max_cone_deg: f64,
    #[serde(default = "default_gimbal_slew")]
    pub gimbal_slew_deg_s: f64,
    #[serde(default)]
    pub gimbal_az_deg: f64,
    #[serde(default)]
    pub gimbal_el_deg: f64,
    #[serde(default)]
    pub hga_gimbal_limited: bool,
    #[serde(default)]
    pub hga_body_masked: bool,
    #[serde(default)]
    pub earth_dir_body: [f64; 3],
    #[serde(default = "default_comms_hull_r")]
    pub hull_radius_m: f64,
    #[serde(default = "default_comms_hull_xy")]
    pub hull_center_xy_m: [f64; 2],
    #[serde(default = "default_comms_hull_zmin")]
    pub hull_z_min_m: f64,
    #[serde(default = "default_comms_hull_zmax")]
    pub hull_z_max_m: f64,
    #[serde(default)]
    pub band: crate::systems::dsn::CommBand,
    #[serde(default)]
    pub dsn: crate::systems::dsn::DsnLinkSnapshot,
    #[serde(default)]
    pub last_handover_jd_utc: f64,
    /// Phase 10: Live Earth -> Moon light-time ground command queue.
    #[serde(default)]
    pub cmd_queue: GroundCommandQueue,
}

fn default_hga_pos() -> [f64; 3] {
    [0.303, -0.754, 1.335]
}
fn default_hga_bore() -> [f64; 3] {
    [0.170, -0.970, 0.170]
}
fn default_dish_d() -> f64 {
    0.35
}
fn default_hga_gain() -> f64 {
    27.5
}
fn default_lga_gain() -> f64 {
    3.0
}
fn default_beamwidth() -> f64 {
    3.5
}
fn default_gimbal_cone() -> f64 {
    55.0
}
fn default_gimbal_slew() -> f64 {
    12.0
}
fn default_comms_hull_r() -> f64 {
    0.72
}
fn default_comms_hull_xy() -> [f64; 2] {
    [0.0, 0.031]
}
fn default_comms_hull_zmin() -> f64 {
    -1.10
}
fn default_comms_hull_zmax() -> f64 {
    2.05
}


// ---------------------------------------------------------------------------
// Phase 10: Light-Time Delayed Ground Command Queue (Earth -> Moon ~1.28 s)
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum GroundCommandKind {
    Vent(String),
    Chill,
    Settle,
    Isolate(String),
    Breaker { branch: String, closed: bool },
    Mode(String),
    FswReload,
    HoldVector([f64; 3]),
    Custom(String),
}

impl GroundCommandKind {
    pub fn label(&self) -> String {
        match self {
            Self::Vent(t) => format!("VENT {t}"),
            Self::Chill => "CHILLDOWN".to_owned(),
            Self::Settle => "ULLAGE SETTLE (+H)".to_owned(),
            Self::Isolate(v) => format!("ISOLATE {v}"),
            Self::Breaker { branch, closed } => {
                format!("BREAKER {branch} {}", if *closed { "CLOSE" } else { "OPEN" })
            }
            Self::Mode(m) => format!("MODE {m}"),
            Self::FswReload => "fswctl reload".to_owned(),
            Self::HoldVector(_) => "HOLD VECTOR".to_owned(),
            Self::Custom(s) => s.clone(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum CommandQueueStatus {
    InFlight,
    Delivered,
    BlockedOcculted,
    DirectLocal,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct QueuedGroundCommand {
    pub id: u64,
    pub kind: GroundCommandKind,
    pub sent_at_s: f64,
    pub deliver_at_s: f64,
    pub status: CommandQueueStatus,
}

/// Earth -> Moon light-time command delay queue (~1.28 s nominal one-way),
/// blocked during MOON OCCULTED / LOS unless Direct Local Override is enabled.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct GroundCommandQueue {
    pub direct_local_override: bool,
    pub next_id: u64,
    pub in_flight: Vec<QueuedGroundCommand>,
    pub recent_log: Vec<QueuedGroundCommand>,
    pub blocked_count: u32,
    pub delivered_count: u32,
}

impl GroundCommandQueue {
    /// Enqueue a ground command. Returns the queued entry (with status BlockedOcculted if no uplink).
    pub fn enqueue(
        &mut self,
        kind: GroundCommandKind,
        t_now_s: f64,
        one_way_light_time_s: f64,
        link_state: LinkState,
    ) -> QueuedGroundCommand {
        self.next_id = self.next_id.saturating_add(1);
        let id = self.next_id;

        if self.direct_local_override {
            let entry = QueuedGroundCommand {
                id,
                kind,
                sent_at_s: t_now_s,
                deliver_at_s: t_now_s,
                status: CommandQueueStatus::DirectLocal,
            };
            self.in_flight.push(entry.clone());
            return entry;
        }

        let blocked = matches!(
            link_state,
            LinkState::Occulted
                | LinkState::NoPower
                | LinkState::Standby
                | LinkState::PlasmaBlackout
        );
        if blocked {
            self.blocked_count = self.blocked_count.saturating_add(1);
            let entry = QueuedGroundCommand {
                id,
                kind,
                sent_at_s: t_now_s,
                deliver_at_s: t_now_s,
                status: CommandQueueStatus::BlockedOcculted,
            };
            self.push_log(entry.clone());
            return entry;
        }

        let delay = one_way_light_time_s.clamp(0.05, 5.0);
        let entry = QueuedGroundCommand {
            id,
            kind,
            sent_at_s: t_now_s,
            deliver_at_s: t_now_s + delay,
            status: CommandQueueStatus::InFlight,
        };
        self.in_flight.push(entry.clone());
        entry
    }

    /// Poll commands whose light-time transit has completed at `t_now_s`.
    /// If the link becomes occulted before arrival (and Direct Local Override is off),
    /// the arriving packet is dropped as BlockedOcculted.
    pub fn poll_ready(&mut self, t_now_s: f64, link_state: LinkState) -> Vec<QueuedGroundCommand> {
        let mut ready = Vec::new();
        let mut remaining = Vec::new();
        let occluded = !self.direct_local_override
            && matches!(
                link_state,
                LinkState::Occulted
                    | LinkState::NoPower
                    | LinkState::Standby
                    | LinkState::PlasmaBlackout
            );
        let queued = std::mem::take(&mut self.in_flight);
        for mut cmd in queued {
            if t_now_s + 1e-9 >= cmd.deliver_at_s {
                if occluded && cmd.status != CommandQueueStatus::DirectLocal {
                    cmd.status = CommandQueueStatus::BlockedOcculted;
                    self.blocked_count = self.blocked_count.saturating_add(1);
                    self.push_log(cmd);
                } else {
                    if cmd.status != CommandQueueStatus::DirectLocal {
                        cmd.status = CommandQueueStatus::Delivered;
                    }
                    self.delivered_count = self.delivered_count.saturating_add(1);
                    self.push_log(cmd.clone());
                    ready.push(cmd);
                }
            } else {
                remaining.push(cmd);
            }
        }
        self.in_flight = remaining;
        ready
    }

    fn push_log(&mut self, entry: QueuedGroundCommand) {
        self.recent_log.push(entry);
        if self.recent_log.len() > 16 {
            let drain = self.recent_log.len() - 16;
            self.recent_log.drain(0..drain);
        }
    }
}

impl Default for CommsState {
    fn default() -> Self {
        Self {
            antenna_mode: AntennaMode::Hga,
            tx_mode: CommsTxMode::HighRateTx,
            link_state: LinkState::HgaLock,
            hga_gimbal_jammed: false,
            earth_occulted: false,
            earth_range_m: 384_400_000.0,
            earth_dir_mci: [1.0, 0.0, 0.0],
            pointing_error_deg: 0.4,
            fspl_db: 222.6,
            snr_db: 24.0,
            downlink_kbps: 2_048.0,
            one_way_light_time_s: 1.282,
            rtt_s: 2.564,
            signal_bars: 4,
            hga_pos_body_m: default_hga_pos(),
            hga_boresight_body: default_hga_bore(),
            dish_diameter_m: default_dish_d(),
            hga_gain_dbi: default_hga_gain(),
            lga_gain_dbi: default_lga_gain(),
            beamwidth_3db_deg: default_beamwidth(),
            gimbal_max_cone_deg: default_gimbal_cone(),
            gimbal_slew_deg_s: default_gimbal_slew(),
            gimbal_az_deg: 0.0,
            gimbal_el_deg: 0.0,
            hga_gimbal_limited: false,
            hga_body_masked: false,
            earth_dir_body: [0.170, -0.970, 0.170],
            hull_radius_m: default_comms_hull_r(),
            hull_center_xy_m: default_comms_hull_xy(),
            hull_z_min_m: default_comms_hull_zmin(),
            hull_z_max_m: default_comms_hull_zmax(),
            band: crate::systems::dsn::CommBand::X,
            dsn: crate::systems::dsn::DsnLinkSnapshot::default(),
            last_handover_jd_utc: 0.0,
            cmd_queue: GroundCommandQueue::default(),
        }
    }
}

impl CommsState {
    pub fn from_craft(pkg: &crate::craft::CraftPackage) -> Self {
        let c = &pkg.systems.comms;
        let b = c.hga_boresight_body;
        let bn = (b[0] * b[0] + b[1] * b[1] + b[2] * b[2]).sqrt().max(1e-9);
        Self {
            hga_pos_body_m: c.hga_pos_body_m,
            hga_boresight_body: [b[0] / bn, b[1] / bn, b[2] / bn],
            dish_diameter_m: c.dish_diameter_m,
            hga_gain_dbi: c.hga_gain_dbi,
            lga_gain_dbi: c.lga_gain_dbi,
            beamwidth_3db_deg: c.beamwidth_3db_deg.max(0.5),
            gimbal_max_cone_deg: c.gimbal_max_cone_deg.clamp(5.0, 180.0),
            gimbal_slew_deg_s: c.gimbal_slew_deg_s.max(0.5),
            hull_radius_m: pkg.manifest.hull_cylinder_radius_m,
            hull_center_xy_m: pkg.manifest.hull_center_xy_body_m,
            hull_z_min_m: pkg.manifest.hull_z_min_m,
            hull_z_max_m: pkg.manifest.hull_z_max_m,
            ..Self::default()
        }
    }

    /// True if ray from `pos_mci` toward unit `earth_dir` is blocked by the Moon sphere.
    pub fn check_lunar_occultation(pos_mci: [f64; 3], earth_dir: [f64; 3]) -> bool {
        let dot_pe = pos_mci[0] * earth_dir[0] + pos_mci[1] * earth_dir[1] + pos_mci[2] * earth_dir[2];
        if dot_pe >= 0.0 {
            return false;
        }
        let r2 = pos_mci[0] * pos_mci[0] + pos_mci[1] * pos_mci[1] + pos_mci[2] * pos_mci[2];
        let d_perp_sq = (r2 - dot_pe * dot_pe).max(0.0);
        d_perp_sq < (MOON_RADIUS_M - 100.0) * (MOON_RADIUS_M - 100.0)
    }

    /// Backwards-compatible step delegating with full slew & deployed HGA.
    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        dt_s: f64,
        jd_utc: f64,
        pos_mci: [f64; 3],
        quat_body_to_mci: [f64; 4],
        powered: bool,
        load_shed: bool,
        ssr: &mut ScienceBuffer,
    ) {
        self.step_with_constraints(
            dt_s,
            jd_utc,
            pos_mci,
            quat_body_to_mci,
            powered,
            load_shed,
            1.0,
            true,
            ssr,
        );
    }

    #[allow(clippy::too_many_arguments)]
    pub fn step_with_constraints(
        &mut self,
        dt_s: f64,
        jd_utc: f64,
        pos_mci: [f64; 3],
        quat_body_to_mci: [f64; 4],
        powered: bool,
        load_shed: bool,
        actuator_slew_scale: f64,
        hga_deployed: bool,
        ssr: &mut ScienceBuffer,
    ) {
        let sky = lunar_sky(jd_utc);
        let ed = sky.earth_dir;
        let en = (ed[0] * ed[0] + ed[1] * ed[1] + ed[2] * ed[2]).sqrt().max(1e-9);
        let earth_hat = [ed[0] / en, ed[1] / en, ed[2] / en];
        self.earth_dir_mci = earth_hat;

        // Slant range from craft to Earth center
        let ex = earth_hat[0] * sky.earth_distance_m - pos_mci[0];
        let ey = earth_hat[1] * sky.earth_distance_m - pos_mci[1];
        let ez = earth_hat[2] * sky.earth_distance_m - pos_mci[2];
        self.earth_range_m = (ex * ex + ey * ey + ez * ez).sqrt().max(1_000.0);
        self.one_way_light_time_s = self.earth_range_m / SPEED_OF_LIGHT_M_S;
        self.rtt_s = 2.0 * self.one_way_light_time_s;

        self.earth_occulted = Self::check_lunar_occultation(pos_mci, earth_hat);

        // Free-space path loss: 20 log10(4*pi*d*f/c)
        let fspl = 20.0 * ((4.0 * std::f64::consts::PI * self.earth_range_m * X_BAND_FREQ_HZ) / SPEED_OF_LIGHT_M_S).log10();
        self.fspl_db = fspl;

        // Earth vector in spacecraft body frame for gimbal cone limits & hull occlusion ray check.
        let earth_body = quat_inv_rotate(quat_body_to_mci, earth_hat);
        self.earth_dir_body = earth_body;
        let b_norm = (self.hga_boresight_body[0] * self.hga_boresight_body[0]
            + self.hga_boresight_body[1] * self.hga_boresight_body[1]
            + self.hga_boresight_body[2] * self.hga_boresight_body[2])
            .sqrt()
            .max(1e-9);
        let bore = [
            self.hga_boresight_body[0] / b_norm,
            self.hga_boresight_body[1] / b_norm,
            self.hga_boresight_body[2] / b_norm,
        ];
        let cone_dot = (bore[0] * earth_body[0] + bore[1] * earth_body[1] + bore[2] * earth_body[2])
            .clamp(-1.0, 1.0);
        let off_boresight_deg = cone_dot.acos().to_degrees();

        // Update gimbal azimuth/elevation display angles relative to body +X/+Y plane.
        let tgt_az = earth_body[1].atan2(earth_body[0]).to_degrees().clamp(-180.0, 180.0);
        let tgt_el = earth_body[2].clamp(-1.0, 1.0).asin().to_degrees();
        let max_step = (self.gimbal_slew_deg_s * actuator_slew_scale.clamp(0.0, 1.0)) * dt_s.max(0.0);
        if !self.hga_gimbal_jammed && powered && hga_deployed && dt_s > 0.0 {
            let daz = (tgt_az - self.gimbal_az_deg).clamp(-max_step, max_step);
            let del = (tgt_el - self.gimbal_el_deg).clamp(-max_step, max_step);
            self.gimbal_az_deg += daz;
            self.gimbal_el_deg += del;
        }

        // Hull cylinder body-mask check from HGA dish center toward Earth.
        self.hga_body_masked = crate::systems::eps::EpsState::ray_hits_hull_cylinder(
            self.hga_pos_body_m,
            earth_body,
            self.hull_center_xy_m,
            self.hull_radius_m,
            self.hull_z_min_m,
            self.hull_z_max_m,
        );
        self.hga_gimbal_limited = off_boresight_deg > self.gimbal_max_cone_deg;

        self.pointing_error_deg = if self.hga_gimbal_jammed || !hga_deployed {
            off_boresight_deg
        } else if self.hga_gimbal_limited {
            (off_boresight_deg - self.gimbal_max_cone_deg).max(0.0)
        } else {
            0.35 + (off_boresight_deg * 0.005).min(0.65)
        };

        if !powered {
            self.link_state = LinkState::NoPower;
            self.snr_db = -40.0;
            self.downlink_kbps = 0.0;
            self.signal_bars = 0;
            self.dsn.active_station_id = "OFF".to_owned();
            self.dsn.active_station_name = "Transponder Unpowered".to_owned();
            self.dsn.active_complex = "NONE".to_owned();
            self.dsn.any_station_visible = false;
            self.dsn.snr_db = -40.0;
            self.dsn.link_margin_db = -40.0;
            self.dsn.uplink_kbps = 0.0;
            self.dsn.downlink_kbps = 0.0;
            self.dsn.rtt_s = self.rtt_s;
            ssr.drain(dt_s, 0.0);
            return;
        }
        if self.earth_occulted {
            self.link_state = LinkState::Occulted;
            self.snr_db = -40.0;
            self.downlink_kbps = 0.0;
            self.signal_bars = 0;
            let upcoming = if (jd_utc - self.last_handover_jd_utc).abs() > (1800.0 / 86_400.0)
                || self.dsn.upcoming_handovers.is_empty()
            {
                self.last_handover_jd_utc = jd_utc;
                crate::systems::dsn::predict_handovers(jd_utc, pos_mci, self.band, 4)
            } else {
                self.dsn.upcoming_handovers.clone()
            };
            self.dsn = crate::systems::dsn::DsnLinkSnapshot {
                active_station_id: "OCC".to_owned(),
                active_station_name: "Lunar Occultation".to_owned(),
                active_complex: "NONE".to_owned(),
                dish_diameter_m: 0.0,
                band: self.band,
                elevation_deg: -90.0,
                slant_range_m: self.earth_range_m,
                fspl_db: self.fspl_db,
                atm_loss_db: 0.0,
                snr_db: -40.0,
                link_margin_db: -40.0,
                uplink_kbps: 0.0,
                downlink_kbps: 0.0,
                rtt_s: self.rtt_s,
                any_station_visible: false,
                upcoming_handovers: upcoming,
            };
            ssr.drain(dt_s, 0.0);
            return;
        }
        if self.tx_mode == CommsTxMode::Standby {
            self.link_state = LinkState::Standby;
            self.snr_db = 0.0;
            self.downlink_kbps = 0.0;
            self.signal_bars = 1;
            self.dsn.uplink_kbps = 0.0;
            self.dsn.downlink_kbps = 0.0;
            ssr.drain(dt_s, 0.0);
            return;
        }

        let eff_tx = if load_shed && self.tx_mode == CommsTxMode::HighRateTx {
            CommsTxMode::LowRateTx
        } else {
            self.tx_mode
        };
        let tx_dbw = match eff_tx {
            CommsTxMode::HighRateTx => 13.0,
            CommsTxMode::LowRateTx => 7.0,
            CommsTxMode::Rx => 0.0,
            CommsTxMode::Standby => -20.0,
        };

        // Automatic LGA/OMNI fallback when HGA is body-masked, out of gimbal limits, undeployed, or severely jammed.
        let hga_usable = self.antenna_mode == AntennaMode::Hga
            && hga_deployed
            && !self.hga_body_masked
            && !self.hga_gimbal_limited
            && self.pointing_error_deg < self.beamwidth_3db_deg * 2.5;

        let (ant_gain_dbi, pointing_loss_db, mode_link) = if hga_usable {
            let bw = self.beamwidth_3db_deg.max(0.5);
            let loss = (12.0 * (self.pointing_error_deg / bw).powi(2)).min(26.0);
            (self.hga_gain_dbi, loss, LinkState::HgaLock)
        } else {
            let body_pen = if self.hga_body_masked && self.antenna_mode == AntennaMode::Hga {
                4.5
            } else {
                0.2
            };
            (self.lga_gain_dbi, body_pen, LinkState::OmniLock)
        };

        // Real Earth-rotation DSN ground station evaluation (Goldstone / Madrid / Canberra).
        let prev_id = self.dsn.active_station_id.clone();
        let best_sta = crate::systems::dsn::select_best_station_with_sky(
            &sky,
            pos_mci,
            self.band,
            tx_dbw,
            ant_gain_dbi,
            pointing_loss_db,
            self.earth_occulted,
            &prev_id,
        );
        let (snr_db, link_margin_db) = if let Some(ref sta) = best_sta {
            self.fspl_db = sta.fspl_db;
            self.earth_range_m = sta.slant_range_m;
            self.one_way_light_time_s = sta.slant_range_m / SPEED_OF_LIGHT_M_S;
            self.rtt_s = 2.0 * self.one_way_light_time_s;
            (sta.snr_db, sta.link_margin_db)
        } else {
            (-40.0, -40.0)
        };
        self.snr_db = snr_db;

        let kbps = if eff_tx == CommsTxMode::Rx {
            if link_margin_db >= 0.0 { 2.0 } else { 0.0 }
        } else if link_margin_db < 0.0 || best_sta.is_none() {
            0.0
        } else {
            match (mode_link, eff_tx) {
                (LinkState::HgaLock, CommsTxMode::HighRateTx) => {
                    (256.0 * (snr_db / 10.0).clamp(0.25, 16.0)).min(4_096.0)
                }
                (LinkState::HgaLock, CommsTxMode::LowRateTx) => {
                    (32.0 * (snr_db / 8.0).clamp(0.25, 8.0)).min(256.0)
                }
                (_, _) => (4.0 * (snr_db / 6.0).clamp(0.25, 8.0)).min(32.0),
            }
        };
        let uplink_kbps = if best_sta.is_some() && link_margin_db >= 0.0 {
            if mode_link == LinkState::HgaLock { 64.0 } else { 2.0 }
        } else {
            0.0
        };
        self.downlink_kbps = kbps;
        self.link_state = if kbps <= 0.1 {
            if self.earth_occulted { LinkState::Occulted } else { LinkState::NoPower }
        } else {
            mode_link
        };
        self.signal_bars = crate::systems::dsn::signal_bars_from_margin(link_margin_db, kbps > 0.1);

        // Refresh upcoming 12-hour complex rise/set handovers every ~30 minutes of sim time.
        let upcoming = if (jd_utc - self.last_handover_jd_utc).abs() > (1800.0 / 86_400.0)
            || self.dsn.upcoming_handovers.is_empty()
        {
            self.last_handover_jd_utc = jd_utc;
            crate::systems::dsn::predict_handovers(jd_utc, pos_mci, self.band, 4)
        } else {
            self.dsn.upcoming_handovers.clone()
        };
        self.dsn = if let Some(sta) = best_sta {
            crate::systems::dsn::DsnLinkSnapshot {
                active_station_id: sta.id,
                active_station_name: sta.name,
                active_complex: sta.complex,
                dish_diameter_m: sta.dish_diameter_m,
                band: self.band,
                elevation_deg: sta.elevation_deg,
                slant_range_m: sta.slant_range_m,
                fspl_db: sta.fspl_db,
                atm_loss_db: sta.atm_loss_db,
                snr_db: sta.snr_db,
                link_margin_db: sta.link_margin_db,
                uplink_kbps,
                downlink_kbps: kbps,
                rtt_s: self.rtt_s,
                any_station_visible: true,
                upcoming_handovers: upcoming,
            }
        } else {
            crate::systems::dsn::DsnLinkSnapshot {
                active_station_id: if self.earth_occulted { "OCC".into() } else { "LOS".into() },
                active_station_name: if self.earth_occulted { "Lunar Occultation".into() } else { "No Station Visible".into() },
                active_complex: "NONE".into(),
                dish_diameter_m: 0.0,
                band: self.band,
                elevation_deg: -90.0,
                slant_range_m: self.earth_range_m,
                fspl_db: self.fspl_db,
                atm_loss_db: 0.0,
                snr_db: -40.0,
                link_margin_db: -40.0,
                uplink_kbps: 0.0,
                downlink_kbps: 0.0,
                rtt_s: self.rtt_s,
                any_station_visible: false,
                upcoming_handovers: upcoming,
            }
        };

        ssr.drain(dt_s, kbps);
    }
}

fn quat_inv_rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let qc = [q[0], -q[1], -q[2], -q[3]];
    let t = [
        2.0 * (qc[2] * v[2] - qc[3] * v[1]),
        2.0 * (qc[3] * v[0] - qc[1] * v[2]),
        2.0 * (qc[1] * v[1] - qc[2] * v[0]),
    ];
    [
        v[0] + qc[0] * t[0] + (qc[2] * t[2] - qc[3] * t[1]),
        v[1] + qc[0] * t[1] + (qc[3] * t[0] - qc[1] * t[2]),
        v[2] + qc[0] * t[2] + (qc[1] * t[1] - qc[2] * t[0]),
    ]
}
