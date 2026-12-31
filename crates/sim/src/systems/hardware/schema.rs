//! Per-craft TOML schemas for component-level hardware graphs under `crafts/<id>/`:
//! - `buses.toml`
//! - `electronics.toml`
//! - `actuators.toml`
//! - `valves.toml`
//! - `rf_pyro.toml`
//! - `transducers.toml`
//! - `fdir.toml`
//!
//! Every file is optional (backward-compatible defaults when omitted) and compiled at craft-load
//! time into a flat, cache-friendly SoA schedule with zero heap allocations inside `step()`.

use serde::{Deserialize, Serialize};

fn default_v1() -> u32 {
    1
}
fn default_true() -> bool {
    true
}
fn default_temp_k() -> f64 {
    293.15
}
fn default_copper_tc() -> f64 {
    0.00393
}

/// Maps a thermal node name from TOML onto `ThermalNodeId` index `0..12`.
pub fn parse_thermal_node_idx(name: &str) -> u8 {
    match name.trim().to_ascii_lowercase().as_str() {
        "outer_hull_mli" | "hull" | "mli" => 0,
        "solar_arrays" | "solar" => 1,
        "avionics_bay" | "avionics" | "fcc" => 2,
        "battery_pack" | "battery" | "eps" => 3,
        "lox_tank" | "lox" => 4,
        "lch4_tank" | "lch4" | "fuel" => 5,
        "copv_he" | "copv" | "he" => 6,
        "vr900_chamber" | "chamber" | "engine" | "main_engine" => 7,
        "rcs_quad_0" | "rcs0" | "q0" => 8,
        "rcs_quad_1" | "rcs1" | "q1" => 9,
        "rcs_quad_2" | "rcs2" | "q2" => 10,
        "rcs_quad_3" | "rcs3" | "q3" => 11,
        _ => 2, // default AvionicsBay
    }
}

// ============================================================================
// 1. buses.toml
// ============================================================================

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BusProtocol {
    Can,
    CanFd,
    MilStd1553B,
    SpaceWire,
    EthernetTsn,
    Spi,
    I2c,
    Rs422,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AnalogLineKind {
    Ma4To20,
    V0To5,
    V0To10,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BusDef {
    pub id: String,
    pub protocol: BusProtocol,
    #[serde(default = "default_bitrate")]
    pub bitrate_bps: u32,
    #[serde(default)]
    pub extended_id: bool,
    #[serde(default)]
    pub redundant_partner: Option<String>,
    #[serde(default = "default_true")]
    pub terminated_120_ohm: bool,
    #[serde(default)]
    pub rt_count: u8,
    #[serde(default = "default_credits")]
    pub max_credits: u16,
    #[serde(default)]
    pub rail_id: Option<String>,
    #[serde(default)]
    pub nodes: Vec<String>,
    #[serde(default)]
    pub cpol_cpha_mode: u8,
    #[serde(default = "default_i2c_addrs")]
    pub i2c_addr_count: u8,
    #[serde(default = "default_true")]
    pub spw_rmap_enabled: bool,
}

fn default_i2c_addrs() -> u8 {
    4
}

fn default_bitrate() -> u32 {
    1_000_000
}
fn default_credits() -> u16 {
    32
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HarnessDef {
    pub id: String,
    pub awg: u8,
    pub length_m: f64,
    #[serde(default = "default_conn_r")]
    pub connector_r_ohm: f64,
    #[serde(default)]
    pub source_id: String,
    #[serde(default)]
    pub sink_id: String,
    #[serde(default = "default_av_node")]
    pub thermal_node: String,
}

fn default_conn_r() -> f64 {
    0.008
}
fn default_av_node() -> String {
    "avionics_bay".to_owned()
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AnalogLineDef {
    pub id: String,
    pub kind: AnalogLineKind,
    #[serde(default)]
    pub nominal_val: f64,
    #[serde(default = "default_shield")]
    pub shield_factor: f64,
    #[serde(default)]
    pub source_id: String,
    #[serde(default)]
    pub sink_id: String,
}

fn default_shield() -> f64 {
    0.85
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ConnectorPinDef {
    pub id: String,
    #[serde(default)]
    pub harness_id: String,
    #[serde(default = "default_pin_count")]
    pub pin_count: u16,
    #[serde(default = "default_contact_r_mohm")]
    pub contact_r_mohm: f64,
    #[serde(default = "default_fretting_g")]
    pub fretting_g_thresh: f64,
    #[serde(default = "default_av_node")]
    pub thermal_node: String,
}

fn default_pin_count() -> u16 { 16 }
fn default_contact_r_mohm() -> f64 { 6.0 }
fn default_fretting_g() -> f64 { 2.5 }

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct BusesFile {
    #[serde(default = "default_v1")]
    pub schema_version: u32,
    #[serde(default)]
    pub buses: Vec<BusDef>,
    #[serde(default)]
    pub harnesses: Vec<HarnessDef>,
    #[serde(default)]
    pub analog_lines: Vec<AnalogLineDef>,
    #[serde(default)]
    pub connectors: Vec<ConnectorPinDef>,
}

// ============================================================================
// 2. electronics.toml
// ============================================================================

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ChargerTopology {
    Mppt,
    Det,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ChargerDef {
    pub id: String,
    pub topology: ChargerTopology,
    #[serde(default = "default_eff")]
    pub peak_efficiency: f64,
    #[serde(default = "default_ripple")]
    pub tracking_ripple_v: f64,
    #[serde(default = "default_shunt_max")]
    pub max_shunt_w: f64,
    #[serde(default = "default_av_node")]
    pub thermal_node: String,
}

fn default_eff() -> f64 {
    0.95
}
fn default_ripple() -> f64 {
    0.18
}
fn default_shunt_max() -> f64 {
    250.0
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RailTopology {
    DcDcBuck,
    DcDcBoost,
    PolLdo,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PowerRailDef {
    pub id: String,
    pub topology: RailTopology,
    #[serde(default)]
    pub parent_rail: Option<String>,
    pub v_in_nom: f64,
    pub v_out_nom: f64,
    #[serde(default = "default_dropout")]
    pub v_dropout: f64,
    #[serde(default = "default_pgood_frac")]
    pub pgood_min_frac: f64,
    #[serde(default = "default_imax")]
    pub i_max_a: f64,
    #[serde(default = "default_rail_eff")]
    pub nominal_efficiency: f64,
    #[serde(default = "default_base_load_a")]
    pub base_load_a: f64,
    #[serde(default = "default_shutdown_k")]
    pub thermal_shutdown_k: f64,
    #[serde(default)]
    pub feeds_fcc: bool,
    #[serde(default = "default_av_node")]
    pub thermal_node: String,
    #[serde(default = "default_f_sw_khz")]
    pub f_sw_khz: f64,
    #[serde(default = "default_ripple_mv")]
    pub ripple_mv_pp: f64,
    #[serde(default = "default_core_loss_w")]
    pub inductor_core_loss_w: f64,
    #[serde(default = "default_mosfet_rds")]
    pub mosfet_r_ds_on_20c_ohm: f64,
    #[serde(default)]
    pub uvlo_v: f64,
    #[serde(default)]
    pub tvs_clamp_v: f64,
}

fn default_f_sw_khz() -> f64 { 250.0 }
fn default_ripple_mv() -> f64 { 18.0 }
fn default_core_loss_w() -> f64 { 0.15 }
fn default_mosfet_rds() -> f64 { 0.015 }

fn default_dropout() -> f64 {
    0.45
}
fn default_pgood_frac() -> f64 {
    0.90
}
fn default_imax() -> f64 {
    6.0
}
fn default_rail_eff() -> f64 {
    0.90
}
fn default_base_load_a() -> f64 {
    0.8
}
fn default_shutdown_k() -> f64 {
    398.15
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SspcDef {
    pub id: String,
    #[serde(default)]
    pub rail_id: Option<String>,
    pub i_rated_a: f64,
    #[serde(default = "default_i2t")]
    pub i2t_trip_a2s: f64,
    #[serde(default = "default_soft_start")]
    pub soft_start_s: f64,
    #[serde(default = "default_true")]
    pub latching: bool,
    #[serde(default = "default_retry_s")]
    pub retry_delay_s: f64,
    #[serde(default = "default_r_ds")]
    pub r_ds_on_ohm: f64,
    #[serde(default = "default_av_node")]
    pub thermal_node: String,
}

fn default_i2t() -> f64 {
    12.0
}
fn default_soft_start() -> f64 {
    0.015
}
fn default_retry_s() -> f64 {
    1.5
}
fn default_r_ds() -> f64 {
    0.018
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DataConverterDef {
    pub id: String,
    #[serde(default = "default_bits")]
    pub bits: u8,
    #[serde(default = "default_vref")]
    pub v_ref_v: f64,
    #[serde(default = "default_vref_tc")]
    pub v_ref_tempco_ppm_k: f64,
    #[serde(default = "default_sh_tau")]
    pub sample_hold_tau_s: f64,
    #[serde(default = "default_mux")]
    pub mux_channels: u8,
    #[serde(default)]
    pub rail_id: Option<String>,
}

fn default_bits() -> u8 {
    16
}
fn default_vref() -> f64 {
    2.5
}
fn default_vref_tc() -> f64 {
    10.0
}
fn default_sh_tau() -> f64 {
    0.0005
}
fn default_mux() -> u8 {
    8
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ClockKind {
    Tcxo,
    Ocxo,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClockDef {
    pub id: String,
    pub kind: ClockKind,
    #[serde(default = "default_clk_hz")]
    pub freq_hz: f64,
    #[serde(default = "default_ppm_k")]
    pub ppm_per_k: f64,
    #[serde(default = "default_temp_k")]
    pub ref_temp_k: f64,
    #[serde(default = "default_pll_pull")]
    pub pll_pull_range_ppm: f64,
    #[serde(default)]
    pub rail_id: Option<String>,
    #[serde(default = "default_clk_aging")]
    pub aging_ppm_per_year: f64,
}

fn default_clk_aging() -> f64 { 1.5 }

fn default_clk_hz() -> f64 {
    10_000_000.0
}
fn default_ppm_k() -> f64 {
    0.5
}
fn default_pll_pull() -> f64 {
    50.0
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SupervisorDef {
    pub id: String,
    pub monitored_rail: String,
    #[serde(default = "default_wd_ms")]
    pub watchdog_ms: f64,
    #[serde(default)]
    pub fpga_glue: bool,
    #[serde(default)]
    pub window_min_ms: f64,
    #[serde(default = "default_reset_pulse_ms")]
    pub reset_pulse_ms: f64,
}

fn default_reset_pulse_ms() -> f64 { 200.0 }

fn default_wd_ms() -> f64 {
    150.0
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PvStringDef {
    pub id: String,
    #[serde(default)]
    pub panel_id: String,
    #[serde(default = "default_pv_series")]
    pub series_cells: u16,
    #[serde(default = "default_pv_parallel")]
    pub parallel_strings: u8,
    #[serde(default = "default_pv_substrings")]
    pub bypass_substrings: u8,
    #[serde(default = "default_voc_cell")]
    pub voc_cell_v: f64,
    #[serde(default = "default_isc_cell")]
    pub isc_cell_a: f64,
    #[serde(default = "default_voc_tc")]
    pub voc_tempco_v_k: f64,
    #[serde(default = "default_isc_tc")]
    pub isc_tempco_a_k: f64,
    #[serde(default = "default_block_vf")]
    pub blocking_diode_vf_v: f64,
    #[serde(default = "default_bypass_vf")]
    pub bypass_diode_vf_v: f64,
    #[serde(default = "default_solar_node")]
    pub thermal_node: String,
}

fn default_pv_series() -> u16 { 18 }
fn default_pv_parallel() -> u8 { 2 }
fn default_pv_substrings() -> u8 { 3 }
fn default_voc_cell() -> f64 { 2.68 }
fn default_isc_cell() -> f64 { 0.52 }
fn default_voc_tc() -> f64 { -0.0062 }
fn default_isc_tc() -> f64 { 0.00035 }
fn default_block_vf() -> f64 { 0.45 }
fn default_bypass_vf() -> f64 { 0.55 }
fn default_solar_node() -> String { "solar_arrays".to_owned() }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BatteryGroupDef {
    pub id: String,
    #[serde(default = "default_batt_ns")]
    pub n_series: u8,
    #[serde(default = "default_batt_np")]
    pub n_parallel: u8,
    #[serde(default = "default_batt_ah")]
    pub capacity_ah: f64,
    #[serde(default = "default_batt_nom_v")]
    pub nom_v: f64,
    #[serde(default = "default_batt_esr")]
    pub esr_20c_ohm: f64,
    #[serde(default = "default_bleed_ohm")]
    pub balance_bleed_ohm: f64,
    #[serde(default = "default_precharge_ohm")]
    pub precharge_r_ohm: f64,
    #[serde(default = "default_contactor_a")]
    pub contactor_coil_a: f64,
    #[serde(default = "default_batt_node")]
    pub thermal_node: String,
}

fn default_batt_ns() -> u8 { 8 }
fn default_batt_np() -> u8 { 4 }
fn default_batt_ah() -> f64 { 8.33 }
fn default_batt_nom_v() -> f64 { 28.8 }
fn default_batt_esr() -> f64 { 0.035 }
fn default_bleed_ohm() -> f64 { 33.0 }
fn default_precharge_ohm() -> f64 { 15.0 }
fn default_contactor_a() -> f64 { 0.18 }
fn default_batt_node() -> String { "battery_pack".to_owned() }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RadiationConfig {
    #[serde(default = "default_one")]
    pub spe_flux_mult: f64,
    #[serde(default = "default_gcr_flux")]
    pub gcr_flux_p_cm2_s: f64,
    #[serde(default = "default_sel_rate")]
    pub sel_rate_per_day: f64,
    #[serde(default = "default_set_rate")]
    pub set_rate_per_day: f64,
    #[serde(default = "default_tid_rate")]
    pub tid_krad_per_day: f64,
    #[serde(default = "default_rad_seed")]
    pub seed: u64,
}

fn default_one() -> f64 { 1.0 }
fn default_gcr_flux() -> f64 { 4.2 }
fn default_sel_rate() -> f64 { 0.02 }
fn default_set_rate() -> f64 { 0.5 }
fn default_tid_rate() -> f64 { 0.035 }
fn default_rad_seed() -> u64 { 0xC151_0A13_5EED_0001 }

impl Default for RadiationConfig {
    fn default() -> Self {
        Self {
            spe_flux_mult: default_one(),
            gcr_flux_p_cm2_s: default_gcr_flux(),
            sel_rate_per_day: default_sel_rate(),
            set_rate_per_day: default_set_rate(),
            tid_krad_per_day: default_tid_rate(),
            seed: default_rad_seed(),
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ElectronicsFile {
    #[serde(default = "default_v1")]
    pub schema_version: u32,
    #[serde(default)]
    pub chargers: Vec<ChargerDef>,
    #[serde(default)]
    pub pv_strings: Vec<PvStringDef>,
    #[serde(default)]
    pub battery_groups: Vec<BatteryGroupDef>,
    #[serde(default)]
    pub radiation: RadiationConfig,
    #[serde(default)]
    pub regulators: Vec<PowerRailDef>,
    #[serde(default)]
    pub sspcs: Vec<SspcDef>,
    #[serde(default)]
    pub converters: Vec<DataConverterDef>,
    #[serde(default)]
    pub clocks: Vec<ClockDef>,
    #[serde(default)]
    pub supervisors: Vec<SupervisorDef>,
}

// ============================================================================
// 3. actuators.toml
// ============================================================================

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ActuatorKind {
    TvcEma,
    HgaGimbal,
    Sada,
    RwBldc,
    Louver,
    Latch,
    RcsSolenoid,
    Stepper,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EncoderKind {
    Optical,
    Resolver,
    Hall,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ActuatorDef {
    pub id: String,
    pub kind: ActuatorKind,
    #[serde(default = "default_ke")]
    pub k_e_v_s_rad: f64,
    #[serde(default = "default_kt")]
    pub k_t_nm_a: f64,
    #[serde(default = "default_rw")]
    pub r_w_20c_ohm: f64,
    #[serde(default = "default_lw")]
    pub l_w_h: f64,
    #[serde(default = "default_copper_tc")]
    pub temp_coeff_per_k: f64,
    #[serde(default = "default_r_ds")]
    pub r_ds_on_ohm: f64,
    #[serde(default = "default_fsw")]
    pub f_sw_hz: f64,
    #[serde(default = "default_esw")]
    pub e_sw_j: f64,
    #[serde(default = "default_gear_ratio")]
    pub gear_ratio: f64,
    #[serde(default = "default_gear_eff")]
    pub gear_eff: f64,
    #[serde(default = "default_backlash")]
    pub backlash_rad: f64,
    #[serde(default = "default_stiction")]
    pub stiction_nm: f64,
    #[serde(default = "default_inertia")]
    pub inertia_kg_m2: f64,
    #[serde(default = "default_lim_min")]
    pub limit_min_rad: f64,
    #[serde(default = "default_lim_max")]
    pub limit_max_rad: f64,
    #[serde(default = "default_i_nom")]
    pub i_nom_a: f64,
    #[serde(default = "default_i2t_act")]
    pub i2t_limit_a2s: f64,
    #[serde(default = "default_hold_duty")]
    pub hold_duty: f64,
    #[serde(default = "default_pull_in_s")]
    pub pull_in_s: f64,
    #[serde(default = "default_enc_kind")]
    pub encoder_kind: EncoderKind,
    #[serde(default = "default_enc_bits")]
    pub encoder_bits: u8,
    #[serde(default = "default_drv_trip_k")]
    pub driver_trip_temp_k: f64,
    #[serde(default)]
    pub rail_id: Option<String>,
    #[serde(default)]
    pub sspc_id: Option<String>,
    #[serde(default)]
    pub bus_id: Option<String>,
    #[serde(default = "default_av_node")]
    pub thermal_node: String,
}

fn default_ke() -> f64 { 0.08 }
fn default_kt() -> f64 { 0.08 }
fn default_rw() -> f64 { 1.8 }
fn default_lw() -> f64 { 0.0025 }
fn default_fsw() -> f64 { 20_000.0 }
fn default_esw() -> f64 { 8.0e-6 }
fn default_gear_ratio() -> f64 { 50.0 }
fn default_gear_eff() -> f64 { 0.86 }
fn default_backlash() -> f64 { 0.0012 }
fn default_stiction() -> f64 { 0.04 }
fn default_inertia() -> f64 { 0.004 }
fn default_lim_min() -> f64 { -0.25 }
fn default_lim_max() -> f64 { 0.25 }
fn default_i_nom() -> f64 { 2.5 }
fn default_i2t_act() -> f64 { 18.0 }
fn default_hold_duty() -> f64 { 0.32 }
fn default_pull_in_s() -> f64 { 0.012 }
fn default_enc_kind() -> EncoderKind { EncoderKind::Resolver }
fn default_enc_bits() -> u8 { 14 }
fn default_drv_trip_k() -> f64 { 398.15 }

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ActuatorsFile {
    #[serde(default = "default_v1")]
    pub schema_version: u32,
    #[serde(default)]
    pub actuators: Vec<ActuatorDef>,
}

// ============================================================================
// 4. valves.toml
// ============================================================================

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ValveKind {
    SolenoidLatch,
    SpringReturnThruster,
    ProportionalStepper,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ValveDef {
    pub id: String,
    pub kind: ValveKind,
    #[serde(default = "default_v_r")]
    pub coil_r_20c_ohm: f64,
    #[serde(default = "default_v_pull")]
    pub pull_in_a: f64,
    #[serde(default = "default_v_hold")]
    pub hold_a: f64,
    #[serde(default = "default_v_ramp")]
    pub ramp_rate_per_s: f64,
    #[serde(default = "default_seat_leak")]
    pub seat_leak_kg_s: f64,
    #[serde(default)]
    pub initially_open: bool,
    #[serde(default)]
    pub rail_id: Option<String>,
    #[serde(default)]
    pub bus_id: Option<String>,
    #[serde(default = "default_av_node")]
    pub thermal_node: String,
    #[serde(default)]
    pub trace_heater_w: f64,
    #[serde(default = "default_freeze_k")]
    pub freeze_temp_k: f64,
    #[serde(default)]
    pub heater_rail_id: Option<String>,
    #[serde(default = "default_fluid_rho")]
    pub fluid_density_kg_m3: f64,
    #[serde(default = "default_acoustic_c")]
    pub acoustic_speed_m_s: f64,
    #[serde(default = "default_orifice_area")]
    pub orifice_area_m2: f64,
}

fn default_freeze_k() -> f64 { 180.0 }
fn default_fluid_rho() -> f64 { 1140.0 }
fn default_acoustic_c() -> f64 { 950.0 }
fn default_orifice_area() -> f64 { 2.0e-4 }

fn default_v_r() -> f64 { 14.0 }
fn default_v_pull() -> f64 { 1.6 }
fn default_v_hold() -> f64 { 0.45 }
fn default_v_ramp() -> f64 { 40.0 }
fn default_seat_leak() -> f64 { 1.0e-7 }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MechRegulatorDef {
    pub id: String,
    pub p_set_bar: f64,
    #[serde(default = "default_droop")]
    pub droop_bar_per_kg_s: f64,
    #[serde(default = "default_lockup")]
    pub lockup_bar: f64,
    #[serde(default = "default_creep")]
    pub seat_creep_bar_s: f64,
    #[serde(default = "default_wh_gain")]
    pub water_hammer_gain_bar_s_kg: f64,
}

fn default_droop() -> f64 { 0.85 }
fn default_lockup() -> f64 { 0.35 }
fn default_creep() -> f64 { 0.0005 }
fn default_wh_gain() -> f64 { 2.4 }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BurstDiscDef {
    pub id: String,
    pub burst_p_bar: f64,
    #[serde(default)]
    pub line_id: String,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CheckValveDef {
    pub id: String,
    #[serde(default = "default_crack_dp")]
    pub crack_dp_bar: f64,
    #[serde(default = "default_rev_leak")]
    pub reverse_leak_kg_s: f64,
    #[serde(default = "default_chatter_band")]
    pub chatter_band_bar: f64,
}

fn default_chatter_band() -> f64 { 0.15 }

fn default_crack_dp() -> f64 { 0.15 }
fn default_rev_leak() -> f64 { 1.0e-8 }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PrvDef {
    pub id: String,
    pub crack_bar: f64,
    pub reseat_bar: f64,
    #[serde(default = "default_prv_vent")]
    pub max_vent_kg_s: f64,
}

fn default_prv_vent() -> f64 { 0.025 }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FilterDef {
    pub id: String,
    #[serde(default = "default_filter_k")]
    pub clean_k_bar_per_kg2s2: f64,
    #[serde(default = "default_clog_rate")]
    pub clog_rate_per_kg: f64,
}

fn default_filter_k() -> f64 { 0.12 }
fn default_clog_rate() -> f64 { 0.0004 }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PmdScreenDef {
    pub id: String,
    #[serde(default = "default_bubble")]
    pub bubble_point_bar: f64,
    #[serde(default)]
    pub tank_id: String,
    #[serde(default = "default_slosh_ret")]
    pub slosh_retention_coeff: f64,
}

fn default_slosh_ret() -> f64 { 0.85 }

fn default_bubble() -> f64 { 0.045 }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HeatExchangerDef {
    pub id: String,
    #[serde(default = "default_ua")]
    pub ua_w_k: f64,
    #[serde(default = "default_hx_dp")]
    pub nominal_dp_bar: f64,
    #[serde(default = "default_eng_node")]
    pub thermal_node: String,
}

fn default_ua() -> f64 { 85.0 }
fn default_hx_dp() -> f64 { 0.65 }
fn default_eng_node() -> String { "vr900_chamber".to_owned() }

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ValvesFile {
    #[serde(default = "default_v1")]
    pub schema_version: u32,
    #[serde(default)]
    pub valves: Vec<ValveDef>,
    #[serde(default)]
    pub regulators: Vec<MechRegulatorDef>,
    #[serde(default)]
    pub burst_discs: Vec<BurstDiscDef>,
    #[serde(default)]
    pub check_valves: Vec<CheckValveDef>,
    #[serde(default)]
    pub prvs: Vec<PrvDef>,
    #[serde(default)]
    pub filters: Vec<FilterDef>,
    #[serde(default)]
    pub pmds: Vec<PmdScreenDef>,
    #[serde(default)]
    pub heat_exchangers: Vec<HeatExchangerDef>,
}

// ============================================================================
// 5. rf_pyro.toml
// ============================================================================

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RfAmpKind {
    Sspa,
    Twta,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RfAmpDef {
    pub id: String,
    pub kind: RfAmpKind,
    pub p_rf_max_w: f64,
    #[serde(default = "default_backoff")]
    pub backoff_db: f64,
    #[serde(default = "default_pae")]
    pub pae_max: f64,
    #[serde(default)]
    pub rail_id: Option<String>,
    #[serde(default = "default_av_node")]
    pub thermal_node: String,
    #[serde(default)]
    pub p1db_compression_w: f64,
    #[serde(default = "default_im3_backoff")]
    pub im3_backoff_db: f64,
}

fn default_im3_backoff() -> f64 { 3.0 }

fn default_backoff() -> f64 { 2.0 }
fn default_pae() -> f64 { 0.42 }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LnaDef {
    pub id: String,
    #[serde(default = "default_nf")]
    pub nf_ref_db: f64,
    #[serde(default = "default_lna_gain")]
    pub gain_db: f64,
    #[serde(default = "default_av_node")]
    pub thermal_node: String,
    #[serde(default = "default_pull_in_hz")]
    pub carrier_pull_in_hz: f64,
}

fn default_pull_in_hz() -> f64 { 1200.0 }

fn default_nf() -> f64 { 1.4 }
fn default_lna_gain() -> f64 { 26.0 }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WaveguideDef {
    pub id: String,
    #[serde(default = "default_wg_loss")]
    pub loss_db_per_m: f64,
    #[serde(default = "default_wg_len")]
    pub length_m: f64,
}

fn default_wg_loss() -> f64 { 0.35 }
fn default_wg_len() -> f64 { 1.6 }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RfSwitchDef {
    pub id: String,
    #[serde(default = "default_sw_loss")]
    pub insertion_loss_db: f64,
    #[serde(default)]
    pub default_antenna: u8,
}

fn default_sw_loss() -> f64 { 0.35 }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PyroCapBankDef {
    pub id: String,
    #[serde(default)]
    pub string_id: u8,
    #[serde(default = "default_cap_f")]
    pub capacitance_f: f64,
    #[serde(default = "default_v_charge")]
    pub v_charge_target_v: f64,
    #[serde(default = "default_r_chg")]
    pub r_charge_ohm: f64,
    #[serde(default = "default_r_dis")]
    pub r_discharge_ohm: f64,
    #[serde(default = "default_true")]
    pub safe_plug_removed: bool,
    #[serde(default)]
    pub rail_id: Option<String>,
}

fn default_cap_f() -> f64 { 0.0047 } // 4700 uF
fn default_v_charge() -> f64 { 28.0 }
fn default_r_chg() -> f64 { 22.0 }
fn default_r_dis() -> f64 { 1.2 }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PyroInitiatorDef {
    pub id: String,
    pub bank_id: String,
    #[serde(default = "default_bw_ohm")]
    pub bridgewire_nom_ohm: f64,
    #[serde(default = "default_fire_j")]
    pub fire_energy_req_j: f64,
}

fn default_bw_ohm() -> f64 { 1.05 }
fn default_fire_j() -> f64 { 0.25 }

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RfPyroFile {
    #[serde(default = "default_v1")]
    pub schema_version: u32,
    #[serde(default)]
    pub rf_amps: Vec<RfAmpDef>,
    #[serde(default)]
    pub lnas: Vec<LnaDef>,
    #[serde(default)]
    pub waveguides: Vec<WaveguideDef>,
    #[serde(default)]
    pub rf_switches: Vec<RfSwitchDef>,
    #[serde(default)]
    pub pyro_banks: Vec<PyroCapBankDef>,
    #[serde(default)]
    pub pyro_initiators: Vec<PyroInitiatorDef>,
}

// ============================================================================
// 6. transducers.toml
// ============================================================================

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TransducerKind {
    Pt100,
    Ntc,
    StrainGaugeP,
    Flowmeter,
    SiliconDiodeLevel,
    Encoder,
    Thermocouple,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PhysicalSignalSource {
    LoxTempK,
    Lch4TempK,
    AvionicsTempK,
    BatteryTempK,
    ChamberPressureBar,
    LoxPressureBar,
    Lch4PressureBar,
    CopvPressureBar,
    MainMassFlowKgS,
    LoxLiquidFrac,
    Lch4LiquidFrac,
    BusVoltageV,
    ActuatorAngleRad,
    /// Chilldown inlet RTD (feedline temperature).
    FeedlineTempK,
    /// NDL 3-beam slant range (m); \`source_index\` selects beam 0..2.
    NdlSlantM,
    /// IMU coning/sculling accumulator (rad).
    ImuConingScullingRad,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TransducerDef {
    pub id: String,
    pub kind: TransducerKind,
    pub source: PhysicalSignalSource,
    #[serde(default)]
    pub source_index: u16,
    #[serde(default = "default_i_exc")]
    pub excitation_a: f64,
    #[serde(default = "default_diss")]
    pub dissipation_mw_k: f64,
    #[serde(default = "default_range_min")]
    pub range_min: f64,
    #[serde(default = "default_range_max")]
    pub range_max: f64,
    #[serde(default)]
    pub adc_id: Option<String>,
    #[serde(default)]
    pub bus_id: Option<String>,
    #[serde(default)]
    pub rail_id: Option<String>,
    #[serde(default = "default_lead_r")]
    pub lead_r_ohm: f64,
    #[serde(default = "default_bridge_exc")]
    pub bridge_exc_v: f64,
    #[serde(default = "default_temp_k")]
    pub cjc_temp_k: f64,
}

fn default_lead_r() -> f64 { 1.2 }
fn default_bridge_exc() -> f64 { 5.0 }

fn default_i_exc() -> f64 { 0.002 } // 2 mA
fn default_diss() -> f64 { 1.5 }    // 1.5 mW/K
fn default_range_min() -> f64 { 0.0 }
fn default_range_max() -> f64 { 100.0 }

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct TransducersFile {
    #[serde(default = "default_v1")]
    pub schema_version: u32,
    #[serde(default)]
    pub transducers: Vec<TransducerDef>,
}


// ============================================================================
// 7. fdir.toml — Per-craft declarative Fault Detection, Isolation & Recovery
// ============================================================================

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FdirSeverity {
    Info,
    Caution,
    Warning,
    Critical,
}

impl Default for FdirSeverity {
    fn default() -> Self {
        Self::Warning
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FdirCondition {
    CanBusOff,
    I2cStuckSda,
    SelHighCurrent,
    BusVoltageDroop,
    WatchdogTimeout,
    RcsValveStuckOpen,
    OverTemp,
    MicroswitchMismatch,
    ConnectorFretting,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FdirAction {
    CanAutoRecover,
    I2cNineClockClear,
    PowerCycleBranch,
    BusTieLoadShed,
    FccFailover,
    IsolateValve,
    CutSspc,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FdirRuleDef {
    pub id: String,
    #[serde(default)]
    pub name: String,
    #[serde(default = "default_true")]
    pub enabled: bool,
    #[serde(default = "default_true")]
    pub armed: bool,
    #[serde(default)]
    pub inhibited: bool,
    #[serde(default)]
    pub severity: FdirSeverity,
    #[serde(default = "default_fdir_debounce")]
    pub debounce_s: f64,
    #[serde(default = "default_fdir_cooldown")]
    pub cooldown_s: f64,
    pub condition: FdirCondition,
    #[serde(default)]
    pub target_id: String,
    #[serde(default)]
    pub threshold: f64,
    pub action: FdirAction,
    #[serde(default)]
    pub action_target_id: String,
}

fn default_fdir_debounce() -> f64 { 0.05 }
fn default_fdir_cooldown() -> f64 { 1.0 }

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct FdirFile {
    #[serde(default = "default_v1")]
    pub schema_version: u32,
    #[serde(default)]
    pub rules: Vec<FdirRuleDef>,
}

/// Bundled per-craft hardware files loaded from `crafts/<id>/`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CraftHardwareFiles {
    pub buses: BusesFile,
    pub electronics: ElectronicsFile,
    pub actuators: ActuatorsFile,
    pub valves: ValvesFile,
    pub rf_pyro: RfPyroFile,
    pub transducers: TransducersFile,
    #[serde(default)]
    pub fdir: FdirFile,
}

impl CraftHardwareFiles {
    pub fn is_empty(&self) -> bool {
        self.buses.buses.is_empty()
            && self.electronics.regulators.is_empty()
            && self.actuators.actuators.is_empty()
            && self.valves.valves.is_empty()
            && self.rf_pyro.rf_amps.is_empty()
            && self.transducers.transducers.is_empty()
    }
}
