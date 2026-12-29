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
}

impl LinkState {
    pub const fn badge_label(self) -> &'static str {
        match self {
            LinkState::HgaLock => "HGA",
            LinkState::OmniLock => "OMNI",
            LinkState::Occulted => "OCC",
            LinkState::NoPower => "LOS",
            LinkState::Standby => "STBY",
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
        }
    }
}

impl CommsState {
    /// True if ray from `pos_mci` toward unit `earth_dir` is blocked by the Moon sphere.
    pub fn check_lunar_occultation(pos_mci: [f64; 3], earth_dir: [f64; 3]) -> bool {
        let dot_pe = pos_mci[0] * earth_dir[0] + pos_mci[1] * earth_dir[1] + pos_mci[2] * earth_dir[2];
        if dot_pe >= 0.0 {
            return false;
        }
        let r2 = pos_mci[0] * pos_mci[0] + pos_mci[1] * pos_mci[1] + pos_mci[2] * pos_mci[2];
        let d_perp_sq = (r2 - dot_pe * dot_pe).max(0.0);
        // Occulted if closest approach to Moon center along Earth ray lies within lunar radius.
        d_perp_sq < (MOON_RADIUS_M - 100.0) * (MOON_RADIUS_M - 100.0)
    }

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

        // HGA boresight pointing error (gimbal auto-tracks unless jammed to body +X axis)
        let body_x_mci = quat_rotate(quat_body_to_mci, [1.0, 0.0, 0.0]);
        let raw_dot = (body_x_mci[0] * earth_hat[0] + body_x_mci[1] * earth_hat[1] + body_x_mci[2] * earth_hat[2]).clamp(-1.0, 1.0);
        let body_err_deg = raw_dot.acos().to_degrees();
        self.pointing_error_deg = if self.hga_gimbal_jammed {
            body_err_deg
        } else {
            0.35 + (body_err_deg * 0.005).min(0.65)
        };

        if !powered {
            self.link_state = LinkState::NoPower;
            self.snr_db = -30.0;
            self.downlink_kbps = 0.0;
            self.signal_bars = 0;
            ssr.drain(dt_s, 0.0);
            return;
        }
        if self.earth_occulted {
            self.link_state = LinkState::Occulted;
            self.snr_db = -40.0;
            self.downlink_kbps = 0.0;
            self.signal_bars = 0;
            ssr.drain(dt_s, 0.0);
            return;
        }
        if self.tx_mode == CommsTxMode::Standby {
            self.link_state = LinkState::Standby;
            self.snr_db = 0.0;
            self.downlink_kbps = 0.0;
            self.signal_bars = 1;
            ssr.drain(dt_s, 0.0);
            return;
        }

        let eff_tx = if load_shed && self.tx_mode == CommsTxMode::HighRateTx {
            CommsTxMode::LowRateTx
        } else {
            self.tx_mode
        };
        let tx_dbw = match eff_tx {
            CommsTxMode::HighRateTx => 13.0, // ~20 W RF
            CommsTxMode::LowRateTx => 7.0,   // ~5 W RF
            CommsTxMode::Rx => 0.0,
            CommsTxMode::Standby => -20.0,
        };
        let (ant_gain_dbi, pointing_loss_db, mode_link) = match self.antenna_mode {
            AntennaMode::Hga => {
                // 3.5 deg 3 dB beamwidth; jammed dish off boresight drops rapidly onto LGA fallback
                let loss = (12.0 * (self.pointing_error_deg / 3.5).powi(2)).min(26.0);
                (27.5, loss, LinkState::HgaLock)
            }
            AntennaMode::Lga => (3.0, 0.2, LinkState::OmniLock),
        };
        // DSN 34 m ground G/T ~= +54.0 dB/K, Boltzmann +228.6, reference 30 kHz noise BW
        let snr_db = (tx_dbw + ant_gain_dbi - pointing_loss_db - fspl + 54.0 + 228.6 - 10.0 * (500_000.0_f64).log10()).clamp(-20.0, 42.0);
        self.snr_db = snr_db;

        let kbps = if eff_tx == CommsTxMode::Rx {
            2.0
        } else if snr_db < 0.0 {
            0.0
        } else {
            match (mode_link, eff_tx) {
                (LinkState::HgaLock, CommsTxMode::HighRateTx) => (256.0 * (snr_db / 10.0).clamp(0.25, 16.0)).min(4_096.0),
                (LinkState::HgaLock, CommsTxMode::LowRateTx) => (32.0 * (snr_db / 8.0).clamp(0.25, 8.0)).min(256.0),
                (_, _) => (4.0 * (snr_db / 6.0).clamp(0.25, 8.0)).min(32.0),
            }
        };
        self.downlink_kbps = kbps;
        self.link_state = if kbps <= 0.1 {
            LinkState::NoPower
        } else {
            mode_link
        };
        self.signal_bars = if kbps <= 0.1 {
            0
        } else if snr_db >= 18.0 {
            4
        } else if snr_db >= 10.0 {
            3
        } else if snr_db >= 4.0 {
            2
        } else {
            1
        };

        ssr.drain(dt_s, kbps);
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
