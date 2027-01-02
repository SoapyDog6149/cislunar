//! Real Earth-rotation DSN Ground Station Network (`data/ground_stations.toml`).
//!
//! Computes live GMST/IAU-2009 rotated topocentric geometry for Goldstone (`DSS-14/24/25/26`),
//! Madrid (`DSS-63/54/55/56`), and Canberra (`DSS-43/34/35/36`), per-station elevation masks,
//! atmospheric attenuation, free-space path loss, SNR (dB), link margin (dB), bitrate, RTT,
//! automatic best-station handover with hysteresis, and 12-hour upcoming rise/set predictions.

use std::path::{Path, PathBuf};
use std::sync::OnceLock;

use serde::{Deserialize, Serialize};

use crate::ephemeris::lunar_sky;

const EARTH_RADIUS_M: f64 = 6_378_137.0;
const SPEED_OF_LIGHT_M_S: f64 = 299_792_458.0;
const X_BAND_FREQ_HZ: f64 = 8.42e9;
const S_BAND_FREQ_HZ: f64 = 2.29e9;
const KA_BAND_FREQ_HZ: f64 = 32.0e9;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum CommBand {
    S,
    #[default]
    X,
    Ka,
}

impl CommBand {
    pub const fn label(self) -> &'static str {
        match self {
            CommBand::S => "S-Band",
            CommBand::X => "X-Band",
            CommBand::Ka => "Ka-Band",
        }
    }

    pub const fn freq_hz(self) -> f64 {
        match self {
            CommBand::S => S_BAND_FREQ_HZ,
            CommBand::X => X_BAND_FREQ_HZ,
            CommBand::Ka => KA_BAND_FREQ_HZ,
        }
    }

    pub const fn short_code(self) -> &'static str {
        match self {
            CommBand::S => "S",
            CommBand::X => "X",
            CommBand::Ka => "Ka",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct GroundStationDef {
    pub id: String,
    pub name: String,
    pub complex: String,
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub dish_diameter_m: f64,
    pub bands: Vec<String>,
    pub g_over_t_s_db_k: f64,
    pub g_over_t_x_db_k: f64,
    pub g_over_t_ka_db_k: f64,
    pub eirp_dbw: f64,
    pub min_elevation_deg: f64,
}

impl GroundStationDef {
    pub fn supports_band(&self, band: CommBand) -> bool {
        self.bands.iter().any(|b| b.eq_ignore_ascii_case(band.short_code()))
    }

    pub fn g_over_t_db_k(&self, band: CommBand) -> f64 {
        match band {
            CommBand::S => self.g_over_t_s_db_k,
            CommBand::X => self.g_over_t_x_db_k,
            CommBand::Ka => self.g_over_t_ka_db_k,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct GroundStationCatalogFile {
    pub schema_version: u32,
    pub stations: Vec<GroundStationDef>,
}

const EMBED_GROUND_STATIONS: &str = include_str!("../../../../data/ground_stations.toml");

fn probe_ground_stations_path() -> Option<PathBuf> {
    let rel = Path::new("data/ground_stations.toml");
    for base in [PathBuf::from("."), PathBuf::from(".."), PathBuf::from("../..")] {
        let p = base.join(rel);
        if p.is_file() {
            return Some(p);
        }
    }
    if let Ok(exe) = std::env::current_exe() {
        let mut cur = exe.parent();
        for _ in 0..6 {
            if let Some(d) = cur {
                let p = d.join(rel);
                if p.is_file() {
                    return Some(p);
                }
                cur = d.parent();
            } else {
                break;
            }
        }
    }
    None
}

impl GroundStationCatalogFile {
    pub fn global() -> &'static GroundStationCatalogFile {
        static CAT: OnceLock<GroundStationCatalogFile> = OnceLock::new();
        CAT.get_or_init(|| {
            if let Some(p) = probe_ground_stations_path() {
                if let Ok(raw) = std::fs::read_to_string(p) {
                    if let Ok(parsed) = toml::from_str::<GroundStationCatalogFile>(&raw) {
                        if !parsed.stations.is_empty() {
                            return parsed;
                        }
                    }
                }
            }
            toml::from_str::<GroundStationCatalogFile>(EMBED_GROUND_STATIONS)
                .unwrap_or(GroundStationCatalogFile {
                    schema_version: 1,
                    stations: Vec::new(),
                })
        })
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct StationHandoverEvent {
    pub dt_from_now_s: f64,
    pub jd_utc: f64,
    pub station_id: String,
    pub complex: String,
    pub is_aos: bool,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct StationEval {
    pub id: String,
    pub name: String,
    pub complex: String,
    pub dish_diameter_m: f64,
    pub elevation_deg: f64,
    pub slant_range_m: f64,
    pub fspl_db: f64,
    pub atm_loss_db: f64,
    pub snr_db: f64,
    pub link_margin_db: f64,
    pub visible: bool,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct DsnLinkSnapshot {
    pub active_station_id: String,
    pub active_station_name: String,
    pub active_complex: String,
    pub dish_diameter_m: f64,
    pub band: CommBand,
    pub elevation_deg: f64,
    pub slant_range_m: f64,
    pub fspl_db: f64,
    pub atm_loss_db: f64,
    pub snr_db: f64,
    pub link_margin_db: f64,
    pub uplink_kbps: f64,
    pub downlink_kbps: f64,
    pub rtt_s: f64,
    pub any_station_visible: bool,
    pub upcoming_handovers: Vec<StationHandoverEvent>,
}

/// Evaluate one station's Earth-rotation topocentric elevation and RF link budget using a precomputed `LunarSky`.
#[allow(clippy::too_many_arguments)]
pub fn eval_station_with_sky(
    sta: &GroundStationDef,
    sky: &crate::ephemeris::LunarSky,
    pos_mci: [f64; 3],
    band: CommBand,
    tx_dbw: f64,
    sc_ant_gain_dbi: f64,
    pointing_loss_db: f64,
    earth_occulted: bool,
) -> StationEval {
    let lat = sta.lat_deg.to_radians();
    let lon = sta.lon_deg.to_radians();
    let clat = lat.cos();
    let ex = sky.earth_axis_x;
    let ey = sky.earth_axis_y;
    let ez = sky.earth_axis_z;
    // Earth surface normal at station (in Moon-fixed render frame).
    let nx = clat * lon.cos() * ex[0] + clat * lon.sin() * ey[0] + lat.sin() * ez[0];
    let ny = clat * lon.cos() * ex[1] + clat * lon.sin() * ey[1] + lat.sin() * ez[1];
    let nz = clat * lon.cos() * ex[2] + clat * lon.sin() * ey[2] + lat.sin() * ez[2];

    let earth_c = [
        sky.earth_dir[0] * sky.earth_distance_m,
        sky.earth_dir[1] * sky.earth_distance_m,
        sky.earth_dir[2] * sky.earth_distance_m,
    ];
    let sta_pos = [
        earth_c[0] + nx * EARTH_RADIUS_M,
        earth_c[1] + ny * EARTH_RADIUS_M,
        earth_c[2] + nz * EARTH_RADIUS_M,
    ];
    let dx = pos_mci[0] - sta_pos[0];
    let dy = pos_mci[1] - sta_pos[1];
    let dz = pos_mci[2] - sta_pos[2];
    let range_m = (dx * dx + dy * dy + dz * dz).sqrt().max(1_000.0);
    let sin_el = ((dx * nx + dy * ny + dz * nz) / range_m).clamp(-1.0, 1.0);
    let el_deg = sin_el.asin().to_degrees();

    let supported = sta.supports_band(band);
    let visible = !earth_occulted && supported && el_deg >= sta.min_elevation_deg;

    let freq = band.freq_hz();
    let fspl_db = 20.0 * ((4.0 * std::f64::consts::PI * range_m * freq) / SPEED_OF_LIGHT_M_S).log10();
    let zen_atm = match band {
        CommBand::S => 0.04,
        CommBand::X => 0.08,
        CommBand::Ka => 0.35,
    };
    let atm_loss_db = if el_deg > 1.0 {
        (zen_atm / el_deg.to_radians().sin().max(0.08)).min(6.0)
    } else {
        6.0
    };

    let g_over_t = sta.g_over_t_db_k(band);
    // 500 kHz reference noise bandwidth (dBHz = 56.99)
    let snr_db = if visible {
        (tx_dbw + sc_ant_gain_dbi - pointing_loss_db - fspl_db - atm_loss_db + g_over_t + 228.6
            - 10.0 * (500_000.0_f64).log10())
            .clamp(-25.0, 48.0)
    } else {
        -40.0
    };
    // Required SNR threshold for lock (~4.5 dB nominal LDPC/Turbo margin reference).
    let link_margin_db = if visible { snr_db - 4.5 } else { -40.0 };

    StationEval {
        id: sta.id.clone(),
        name: sta.name.clone(),
        complex: sta.complex.clone(),
        dish_diameter_m: sta.dish_diameter_m,
        elevation_deg: el_deg,
        slant_range_m: range_m,
        fspl_db,
        atm_loss_db,
        snr_db,
        link_margin_db,
        visible,
    }
}

/// Evaluate one station's Earth-rotation topocentric elevation and RF link budget.
#[allow(clippy::too_many_arguments)]
pub fn eval_station_at_jd(
    sta: &GroundStationDef,
    jd_utc: f64,
    pos_mci: [f64; 3],
    band: CommBand,
    tx_dbw: f64,
    sc_ant_gain_dbi: f64,
    pointing_loss_db: f64,
    earth_occulted: bool,
) -> StationEval {
    let sky = lunar_sky(jd_utc);
    eval_station_with_sky(sta, &sky, pos_mci, band, tx_dbw, sc_ant_gain_dbi, pointing_loss_db, earth_occulted)
}

/// Select the best visible DSN station using a precomputed `LunarSky` (with hysteresis against chatter).
#[allow(clippy::too_many_arguments)]
pub fn select_best_station_with_sky(
    sky: &crate::ephemeris::LunarSky,
    pos_mci: [f64; 3],
    band: CommBand,
    tx_dbw: f64,
    sc_ant_gain_dbi: f64,
    pointing_loss_db: f64,
    earth_occulted: bool,
    prev_station_id: &str,
) -> Option<StationEval> {
    let cat = GroundStationCatalogFile::global();
    let mut best: Option<StationEval> = None;
    let mut prev_eval: Option<StationEval> = None;

    for sta in &cat.stations {
        let ev = eval_station_with_sky(
            sta,
            sky,
            pos_mci,
            band,
            tx_dbw,
            sc_ant_gain_dbi,
            pointing_loss_db,
            earth_occulted,
        );
        if ev.visible {
            if ev.id == prev_station_id {
                prev_eval = Some(ev.clone());
            }
            let replace = match &best {
                None => true,
                Some(b) => ev.link_margin_db > b.link_margin_db + 0.05,
            };
            if replace {
                best = Some(ev);
            }
        }
    }

    // Apply 1.0 dB / 1.0 deg handover hysteresis if previous station stays cleanly visible.
    if let (Some(prev), Some(cand)) = (prev_eval, &best) {
        if prev.id != cand.id && cand.link_margin_db < prev.link_margin_db + 1.0 && prev.elevation_deg > 8.0 {
            return Some(prev);
        }
    }
    best
}

/// Select the best visible DSN station (with hysteresis against chatter on the previous station).
#[allow(clippy::too_many_arguments)]
pub fn select_best_station(
    jd_utc: f64,
    pos_mci: [f64; 3],
    band: CommBand,
    tx_dbw: f64,
    sc_ant_gain_dbi: f64,
    pointing_loss_db: f64,
    earth_occulted: bool,
    prev_station_id: &str,
) -> Option<StationEval> {
    let sky = lunar_sky(jd_utc);
    select_best_station_with_sky(
        &sky,
        pos_mci,
        band,
        tx_dbw,
        sc_ant_gain_dbi,
        pointing_loss_db,
        earth_occulted,
        prev_station_id,
    )
}

/// Predict upcoming primary complex AOS/LOS handovers over the next 12 hours (coarse 10-min scan).
pub fn predict_handovers(
    jd_utc: f64,
    pos_mci: [f64; 3],
    band: CommBand,
    max_events: usize,
) -> Vec<StationHandoverEvent> {
    let cat = GroundStationCatalogFile::global();
    // Pick one flagship 70 m station per complex to keep rise/set list readable.
    let primaries: Vec<&GroundStationDef> = cat
        .stations
        .iter()
        .filter(|s| s.dish_diameter_m >= 65.0)
        .collect();
    if primaries.is_empty() {
        return Vec::new();
    }
    let sky0 = lunar_sky(jd_utc);
    let mut prev_vis: Vec<bool> = primaries
        .iter()
        .map(|s| eval_station_with_sky(s, &sky0, pos_mci, band, 13.0, 27.5, 0.5, false).visible)
        .collect();
    let mut events = Vec::new();
    let step_s = 600.0;
    let total_steps = 12 * 6; // 12 hours
    for k in 1..=total_steps {
        let dt_s = k as f64 * step_s;
        let jd = jd_utc + dt_s / 86_400.0;
        let sky = lunar_sky(jd);
        for (i, s) in primaries.iter().enumerate() {
            let vis = eval_station_with_sky(s, &sky, pos_mci, band, 13.0, 27.5, 0.5, false).visible;
            if vis != prev_vis[i] {
                events.push(StationHandoverEvent {
                    dt_from_now_s: dt_s,
                    jd_utc: jd,
                    station_id: s.id.clone(),
                    complex: s.complex.clone(),
                    is_aos: vis,
                });
                prev_vis[i] = vis;
                if events.len() >= max_events {
                    return events;
                }
            }
        }
    }
    events
}

/// Convert link margin (dB) to top-left signal bar count (`0..=4`).
pub fn signal_bars_from_margin(link_margin_db: f64, connected: bool) -> u8 {
    if !connected || link_margin_db < 0.0 {
        0
    } else if link_margin_db >= 15.0 {
        4
    } else if link_margin_db >= 8.0 {
        3
    } else if link_margin_db >= 3.0 {
        2
    } else {
        1
    }
}

/// Evaluate rotating WGS84 ECEF DSN station visibility, elevation, slant range, and line-of-sight Doppler.
pub fn eval_station_wgs84_eci(
    sta: &GroundStationDef,
    jd_utc: f64,
    sc_pos_eci_m: [f64; 3],
    sc_vel_eci_mps: [f64; 3],
    plasma_blackout: bool,
) -> (bool, f64, f64, f64) {
    use crate::earth_env::{ecef_to_eci, geodetic_to_ecef, wgs84_up_ecef, EARTH_OMEGA_RAD_S};
    let lat = sta.lat_deg.to_radians();
    let lon = sta.lon_deg.to_radians();
    let sta_ecef = geodetic_to_ecef(lat, lon, 0.0);
    let up_ecef = wgs84_up_ecef(lat, lon);
    let sta_eci = ecef_to_eci(sta_ecef, jd_utc);
    let up_eci = ecef_to_eci(up_ecef, jd_utc);
    let sta_vel_eci = [-EARTH_OMEGA_RAD_S * sta_eci[1], EARTH_OMEGA_RAD_S * sta_eci[0], 0.0];

    let dx = sc_pos_eci_m[0] - sta_eci[0];
    let dy = sc_pos_eci_m[1] - sta_eci[1];
    let dz = sc_pos_eci_m[2] - sta_eci[2];
    let range_m = (dx * dx + dy * dy + dz * dz).sqrt().max(1.0);
    let sin_el = ((dx * up_eci[0] + dy * up_eci[1] + dz * up_eci[2]) / range_m).clamp(-1.0, 1.0);
    let el_deg = sin_el.asin().to_degrees();
    let dvx = sc_vel_eci_mps[0] - sta_vel_eci[0];
    let dvy = sc_vel_eci_mps[1] - sta_vel_eci[1];
    let dvz = sc_vel_eci_mps[2] - sta_vel_eci[2];
    let range_rate_mps = (dx * dvx + dy * dvy + dz * dvz) / range_m;
    let visible = !plasma_blackout && el_deg >= sta.min_elevation_deg;
    (visible, el_deg, range_m, range_rate_mps)
}
