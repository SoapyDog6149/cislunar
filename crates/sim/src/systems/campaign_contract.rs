//! Campaign-ready data contracts for spacecraft resources, anomalies, science recording,
//! refueling/docking transfer ports, and data-driven vehicle specifications.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::constants::{
    CG_Z_WET_DRY_M, DRY_MASS_KG, IXX_WET_DRY, IYY_WET_DRY, IZZ_WET_DRY, MAIN_PROP_INITIAL_KG,
    RCS_HE_INITIAL_KG, VR900_ISP_S, VR900_MAX_THRUST_N,
};

/// Typed resource identifier across current and future campaign vehicles/depots.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum ResourceId {
    Lox,
    Lch4,
    Helium,
    GHe,
    GN2,
    ElectricityWh,
    IgniterCharge,
    DataBufferMb,
    // Extensible future campaign resources:
    Lh2,
    O2,
    Water,
    Xenon,
    Hydrazine,
    N2O4,
    Mmh,
    Gox,
    Gch4,
    Htp,
}

impl ResourceId {
    pub const fn label(self) -> &'static str {
        match self {
            ResourceId::Lox => "LOX",
            ResourceId::Lch4 => "LCH4",
            ResourceId::Helium => "He (COPV)",
            ResourceId::GHe => "GHe",
            ResourceId::GN2 => "GN2",
            ResourceId::ElectricityWh => "EPS (Wh)",
            ResourceId::IgniterCharge => "Igniters",
            ResourceId::DataBufferMb => "SSR (MB)",
            ResourceId::Lh2 => "LH2",
            ResourceId::O2 => "O2",
            ResourceId::Water => "H2O",
            ResourceId::Xenon => "Xe",
            ResourceId::Hydrazine => "N2H4",
            ResourceId::N2O4 => "N2O4",
            ResourceId::Mmh => "MMH",
            ResourceId::Gox => "GOX",
            ResourceId::Gch4 => "GCH4",
            ResourceId::Htp => "HTP",
        }
    }

    pub const fn is_rcs_species(self) -> bool {
        matches!(
            self,
            ResourceId::GHe
                | ResourceId::GN2
                | ResourceId::Hydrazine
                | ResourceId::Mmh
                | ResourceId::N2O4
                | ResourceId::Gox
                | ResourceId::Gch4
                | ResourceId::Htp
        )
    }
}

/// Snapshot of vessel resource quantities for campaign saves, grading, and refueling hooks.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ResourceSnapshot {
    pub resources: BTreeMap<ResourceId, f64>,
    pub wet_mass_kg: f64,
    pub dry_mass_kg: f64,
    pub usable_prop_kg: f64,
    pub residual_prop_kg: f64,
}

/// Unified mission clock & UTC epoch descriptor.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MissionClockEpoch {
    pub epoch_jd_utc: f64,
    pub met_s: f64,
    pub utc_iso: String,
}

impl MissionClockEpoch {
    pub fn from_jd(epoch_jd_utc: f64, met_s: f64) -> Self {
        let jd = epoch_jd_utc + met_s / 86_400.0;
        Self {
            epoch_jd_utc,
            met_s,
            utc_iso: crate::ephemeris::format_jd_utc(jd),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum AnomalySeverity {
    Info,
    Caution,
    Warning,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum AnomalyCategory {
    Propulsion,
    Cryo,
    Eps,
    Thermal,
    Comms,
    Sensors,
    Structure,
    Fault,
}

/// Structured timestamped anomaly/event entry for master caution & campaign grading.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AnomalyEvent {
    pub t_s: f64,
    pub jd_utc: f64,
    pub severity: AnomalySeverity,
    pub category: AnomalyCategory,
    pub code: String,
    pub message: String,
    pub active: bool,
}

/// Onboard Solid-State Recorder (SSR) storing telemetry and campaign science payloads.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ScienceBuffer {
    pub capacity_mb: f64,
    pub science_mb: f64,
    pub telemetry_mb: f64,
    pub downlinked_science_mb: f64,
    pub downlinked_telemetry_mb: f64,
    pub record_rate_mb_s: f64,
    pub downlink_rate_mb_s: f64,
}

impl Default for ScienceBuffer {
    fn default() -> Self {
        Self {
            capacity_mb: 8_192.0,
            science_mb: 120.0,
            telemetry_mb: 48.0,
            downlinked_science_mb: 0.0,
            downlinked_telemetry_mb: 0.0,
            record_rate_mb_s: 0.012,
            downlink_rate_mb_s: 0.0,
        }
    }
}

impl ScienceBuffer {
    pub fn used_mb(&self) -> f64 {
        (self.science_mb + self.telemetry_mb).clamp(0.0, self.capacity_mb)
    }

    pub fn fill_frac(&self) -> f64 {
        if self.capacity_mb <= 0.0 {
            0.0
        } else {
            (self.used_mb() / self.capacity_mb).clamp(0.0, 1.0)
        }
    }

    /// Record continuous housekeeping telemetry and optional payload science data.
    pub fn record(&mut self, dt_s: f64, avionics_powered: bool, payload_active: bool) {
        if dt_s <= 0.0 || !avionics_powered {
            return;
        }
        let free = (self.capacity_mb - self.used_mb()).max(0.0);
        if free <= 0.0 {
            return;
        }
        let tlm_add = (0.004 * dt_s).min(free);
        self.telemetry_mb += tlm_add;
        let free_after = (free - tlm_add).max(0.0);
        if payload_active && free_after > 0.0 {
            let sci_add = (self.record_rate_mb_s * dt_s).min(free_after);
            self.science_mb += sci_add;
        }
    }

    /// Drain SSR over live comms link (kbps, decimal megabits -> MB = kbps * dt / 8000).
    /// Telemetry drains first for mission safety, remaining bandwidth drains science.
    pub fn drain(&mut self, dt_s: f64, bitrate_kbps: f64) -> f64 {
        if dt_s <= 0.0 || bitrate_kbps <= 0.0 {
            self.downlink_rate_mb_s = 0.0;
            return 0.0;
        }
        let rate_mb_s = bitrate_kbps / 8_000.0;
        self.downlink_rate_mb_s = rate_mb_s;
        let budget = rate_mb_s * dt_s;
        let tlm_sent = self.telemetry_mb.min(budget);
        self.telemetry_mb -= tlm_sent;
        self.downlinked_telemetry_mb += tlm_sent;
        let rem = (budget - tlm_sent).max(0.0);
        let sci_sent = self.science_mb.min(rem);
        self.science_mb -= sci_sent;
        self.downlinked_science_mb += sci_sent;
        tlm_sent + sci_sent
    }
}

/// Docking / orbital depot / ISRU refueling interface hook for future campaign logistics.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ResourceTransferPort {
    pub id: String,
    pub label: String,
    pub supported_resources: Vec<ResourceId>,
    pub max_flow_kg_s: f64,
    pub max_power_w: f64,
    pub connected_peer: Option<String>,
    pub transfer_active: bool,
}

impl ResourceTransferPort {
    pub fn can_transfer(&self, resource: ResourceId) -> bool {
        self.supported_resources.contains(&resource)
    }

    pub fn clamp_transfer_kg(&self, dt_s: f64, requested_kg: f64) -> f64 {
        if dt_s <= 0.0 || requested_kg <= 0.0 || !self.transfer_active {
            return 0.0;
        }
        requested_kg.min(self.max_flow_kg_s * dt_s)
    }
}

/// Data-driven vehicle specification reconciled with `crates/sim/src/constants.rs`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct VehicleSpec {
    pub id: String,
    pub display_name: String,
    pub dry_mass_kg: f64,
    pub z_dry_m: f64,
    pub inertia_wet: [f64; 3],
    pub inertia_dry: [f64; 3],
    pub main_prop_initial_kg: f64,
    pub nominal_of_ratio: f64,
    pub lox_volume_m3: f64,
    pub lch4_volume_m3: f64,
    pub lox_initial_vapor_kg: f64,
    pub lch4_initial_vapor_kg: f64,
    pub lox_tank_pos_body_m: [f64; 3],
    pub lch4_tank_pos_body_m: [f64; 3],
    pub residual_fraction: f64,
    pub copv_he_initial_kg: f64,
    pub lox_ullage_he_initial_kg: f64,
    pub lch4_ullage_he_initial_kg: f64,
    pub copv_volume_m3: f64,
    pub copv_pos_body_m: [f64; 3],
    pub rcs_prop_initial_kg: f64,
    pub rcs_tank_volume_m3: f64,
    pub rcs_pos_body_m: [f64; 3],
    pub rcs_isp_s: f64,
    pub main_max_thrust_n: f64,
    pub main_isp_s: f64,
    pub igniters_initial: u32,
    pub solar_peak_w: f64,
    pub battery_nominal_wh: f64,
    pub battery_strings: u8,
    pub cryocooler_equipped: bool,
    pub cryocooler_cooling_w: f64,
    pub cryocooler_power_w: f64,
    pub payload_default_w: f64,
}

impl VehicleSpec {
    /// Nova-C IM-3 specification reconciled exactly to `crates/sim/src/constants.rs`:
    /// - Dry mass: 940.0 kg (`z_dry = -0.32 m`)
    /// - Main methalox: 960.0 kg split O/F = 3.5:1 -> 746.6667 kg LOX / 213.3333 kg LCH4
    /// - Helium budget: 18.0 kg split -> 4.0 kg pressurant (COPV + initial ullage) / 14.0 kg RCS He
    /// - Total wet mass at t=0: 1918.0 kg, `z_cg(0) = +0.120000 m` (exact match to `CG_Z_WET_DRY_M.0`).
    pub fn nova_c_im3() -> Self {
        Self {
            id: "nova-c-im3".to_owned(),
            display_name: "Nova-C IM-3".to_owned(),
            dry_mass_kg: DRY_MASS_KG,
            z_dry_m: CG_Z_WET_DRY_M.1,
            inertia_wet: [IXX_WET_DRY.0, IYY_WET_DRY.0, IZZ_WET_DRY.0],
            inertia_dry: [IXX_WET_DRY.1, IYY_WET_DRY.1, IZZ_WET_DRY.1],
            main_prop_initial_kg: MAIN_PROP_INITIAL_KG,
            nominal_of_ratio: 3.5,
            lox_volume_m3: 0.720,
            lch4_volume_m3: 0.575,
            lox_initial_vapor_kg: 0.38,
            lch4_initial_vapor_kg: 0.14,
            lox_tank_pos_body_m: [0.0, 0.0, 0.36],
            lch4_tank_pos_body_m: [0.0, 0.0, 1.139_812_5],
            residual_fraction: 0.015,
            copv_he_initial_kg: 3.91,
            lox_ullage_he_initial_kg: 0.050,
            lch4_ullage_he_initial_kg: 0.040,
            copv_volume_m3: 0.085,
            copv_pos_body_m: [0.0, 0.0, 0.90],
            rcs_prop_initial_kg: RCS_HE_INITIAL_KG - 4.0,
            rcs_tank_volume_m3: 0.280,
            rcs_pos_body_m: [0.0, 0.0, 1.10],
            rcs_isp_s: 165.0,
            main_max_thrust_n: VR900_MAX_THRUST_N,
            main_isp_s: VR900_ISP_S,
            igniters_initial: 12,
            solar_peak_w: 420.0,
            battery_nominal_wh: 1_200.0,
            battery_strings: 3,
            cryocooler_equipped: false,
            cryocooler_cooling_w: 18.0,
            cryocooler_power_w: 120.0,
            payload_default_w: 15.0,
        }
    }

    pub fn initial_lox_total_kg(&self) -> f64 {
        self.main_prop_initial_kg * self.nominal_of_ratio / (self.nominal_of_ratio + 1.0)
    }

    pub fn initial_lch4_total_kg(&self) -> f64 {
        self.main_prop_initial_kg / (self.nominal_of_ratio + 1.0)
    }

    pub fn default_transfer_ports(&self) -> Vec<ResourceTransferPort> {
        vec![
            ResourceTransferPort {
                id: "qd_cryo_main".to_owned(),
                label: "Cryo Umbilical QD".to_owned(),
                supported_resources: vec![
                    ResourceId::Lox,
                    ResourceId::Lch4,
                    ResourceId::Helium,
                    ResourceId::GHe,
                    ResourceId::GN2,
                    ResourceId::Hydrazine,
                    ResourceId::Lh2,
                ],
                max_flow_kg_s: 0.85,
                max_power_w: 0.0,
                connected_peer: None,
                transfer_active: false,
            },
            ResourceTransferPort {
                id: "umbilical_pwr_data".to_owned(),
                label: "EPS / Data Umbilical".to_owned(),
                supported_resources: vec![ResourceId::ElectricityWh, ResourceId::DataBufferMb],
                max_flow_kg_s: 0.0,
                max_power_w: 600.0,
                connected_peer: None,
                transfer_active: false,
            },
        ]
    }
}
