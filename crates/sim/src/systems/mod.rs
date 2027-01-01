//! Opt-in spacecraft systems simulation: resources, cryogenics, pressurization, plumbing,
//! EPS, 12-node + per-face thermal network, Earth-Moon comms/SSR, GNC sensor states,
//! dual FCC avionics, reaction wheels, deployables, crush-core wear, fault injection,
//! and campaign data contracts.
//!
//! Legacy headless benchmarks leave `PdiDescentSim::systems == None` for bit-identical parity.

pub mod avionics;
pub mod campaign_contract;
pub mod combustion_db;
pub mod comms;
pub mod dsn;
pub mod eps;
pub mod hardware;
pub mod health;
pub mod plumbing;
pub mod propulsion_sys;
pub mod sensors;
pub mod thermal;

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

pub use avionics::{
    AvionicsState, DeployableState, FccStringState, PyroChannel, PyroOrdnanceBus,
    ReactionWheelState,
};
pub use campaign_contract::{
    AnomalyCategory, AnomalyEvent, AnomalySeverity, MissionClockEpoch, ResourceId,
    ResourceSnapshot, ResourceTransferPort, ScienceBuffer, VehicleSpec,
};
pub use combustion_db::{
    CombustionDatabase, CombustionEval, CombustionQuery, EquilibriumMode, ExhaustSpecies,
};
pub use comms::{AntennaMode, CommsState, CommsTxMode, LinkState};
pub use dsn::{CommBand, DsnLinkSnapshot, GroundStationCatalogFile, StationHandoverEvent};
pub use eps::{
    BatteryPack, BreakerState, EpsState, EpsStepInput, FuseState, PowerBranchId, PowerGenerator,
    PowerGeneratorKind, SolarPanelSpec, SolarPanelTelemetry,
};
pub use hardware::{
    CraftHardwareFiles, HardwareGraphState, HardwareStepInput, HardwareStepOutput,
    HardwareTargetKind, PinFaultCommand, PinFaultKind,
};
pub use health::{
    CrushCoreState, FaultCommand, HealthState, SubsystemHealth, SubsystemId, WearCounters,
};
pub use plumbing::{PlumbingFlowInput, PlumbingFlowOutput, PlumbingGraph, PlumbingSegmentState};
pub use propulsion_sys::{
    IgnitionFailureCause, IgnitionState,
    CryoSpecies, CryoTank, GenericTank, MainBurnResult, PressurizationSystem,
    PropellantSloshState, PropulsionSystem, RcsPropellantKind, Valve, ValveState,
};
pub use sensors::{
    AltimeterTrnState, ImuState, OpticalCameraUnit, RangefinderUnit, SensorKind, SensorsState,
    StarTrackerState, StarTrackerUnit,
};
pub use thermal::{NOZZLE_THERMAL_RINGS, NozzleThermalSpec, NozzleThermalState, ThermalAttitudeExt, ThermalFaceState, ThermalNode, ThermalNodeId, ThermalState, ThermalStepInput};

use crate::craft::CraftPackage;
use crate::dynamics::{InertiaDiag, MassProperties};
use crate::ephemeris::lunar_solar_visibility;
use crate::frames::{Position, Vec3};
use crate::pdi_sim::SimStartSituation;

/// Selectable spacecraft systems fidelity preset (persisted in OS `config.toml`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum RealismPreset {
    /// Infinite power/pressurant, zero boiloff/ullage/chilldown/faults.
    Simplified,
    /// Live EPS, comms, boiloff, trapped residuals, and chilldown advisories without blocking ignition.
    Standard,
    /// Full cryo boiloff/PRV venting, mandatory ullage settling & chilldown, igniter budget,
    /// He pressurization, battery wear/brownout/cold-lockout, thermal lockouts, and wear/faults.
    #[default]
    Realistic,
}

impl RealismPreset {
    pub const ALL: [RealismPreset; 3] = [
        RealismPreset::Simplified,
        RealismPreset::Standard,
        RealismPreset::Realistic,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            RealismPreset::Simplified => "Simplified",
            RealismPreset::Standard => "Standard",
            RealismPreset::Realistic => "Realistic",
        }
    }

    pub const fn description(self) -> &'static str {
        match self {
            RealismPreset::Simplified => "Infinite EPS/He; zero boiloff, ullage, chilldown, or faults",
            RealismPreset::Standard => "Live EPS, comms, boiloff, residuals & chilldown advisories",
            RealismPreset::Realistic => "Full cryo PRV, ullage, chilldown, igniters, brownout & faults",
        }
    }
}

/// Configuration used to initialize `VehicleSystemsState` for interactive/campaign runs.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct VehicleSystemsConfig {
    pub preset: RealismPreset,
    pub spec: VehicleSpec,
    pub start_chilled: bool,
    pub start_settled: bool,
    /// Live 3×3 / Housner mass model (from crafts/*/mass_properties.toml).
    /// When `use_live_inertia` is false, MassLedger keeps the legacy diagonal lerp.
    #[serde(default)]
    pub mass_properties_file: crate::mass_properties::MassPropertiesFile,
}

impl Default for VehicleSystemsConfig {
    fn default() -> Self {
        Self {
            preset: RealismPreset::Realistic,
            spec: VehicleSpec::nova_c(),
            start_chilled: true,
            start_settled: true,
            mass_properties_file: crate::mass_properties::MassPropertiesFile::default(),
        }
    }
}

impl VehicleSystemsConfig {
    pub fn for_situation(preset: RealismPreset, situation: SimStartSituation) -> Self {
        let is_orbit = matches!(situation, SimStartSituation::Orbit { .. });
        Self {
            preset,
            spec: VehicleSpec::nova_c(),
            start_chilled: !is_orbit || !matches!(preset, RealismPreset::Realistic),
            start_settled: !is_orbit || !matches!(preset, RealismPreset::Realistic),
            mass_properties_file: crate::mass_properties::MassPropertiesFile::default(),
        }
    }
}

/// Auditable instantaneous mass, CoM, and inertia ledger feeding 6-DOF dynamics.
/// When `use_live_inertia` is active, `inertia_offdiag` holds I_xy/I_xz/I_yz from the
/// Huygens–Steiner 3×3 tensor; otherwise off-diagonals stay zero (legacy diagonal lerp).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct MassLedger {
    pub dry_kg: f64,
    pub lox_liquid_kg: f64,
    pub lox_vapor_kg: f64,
    pub lch4_liquid_kg: f64,
    pub lch4_vapor_kg: f64,
    pub copv_he_kg: f64,
    pub ullage_he_kg: f64,
    pub rcs_prop_kg: f64,
    #[serde(default)]
    pub extra_prop_kg: f64,
    pub total_wet_kg: f64,
    pub cg_body_m: [f64; 3],
    pub inertia_diag: [f64; 3],
    /// [I_xy, I_xz, I_yz] products of inertia (kg·m²). Zero on the legacy path.
    #[serde(default)]
    pub inertia_offdiag: [f64; 3],
    /// Live Housner first-mode slosh amplitude (m) and frequency (rad/s) for HUD.
    #[serde(default)]
    pub slosh_amp_m: f64,
    #[serde(default)]
    pub slosh_omega_rad_s: f64,
    /// TVC trim angles tracking live CG offset (rad).
    #[serde(default)]
    pub tvc_trim_pitch_rad: f64,
    #[serde(default)]
    pub tvc_trim_yaw_rad: f64,
    #[serde(default)]
    pub live_inertia_active: bool,
}

impl MassLedger {
    pub fn sum_components(&self) -> f64 {
        self.dry_kg
            + self.lox_liquid_kg
            + self.lox_vapor_kg
            + self.lch4_liquid_kg
            + self.lch4_vapor_kg
            + self.copv_he_kg
            + self.ullage_he_kg
            + self.rcs_prop_kg
            + self.extra_prop_kg
    }

    pub fn main_prop_total_kg(&self) -> f64 {
        self.lox_liquid_kg
            + self.lox_vapor_kg
            + self.lch4_liquid_kg
            + self.lch4_vapor_kg
            + self.extra_prop_kg
    }

    pub fn he_and_rcs_total_kg(&self) -> f64 {
        self.copv_he_kg + self.ullage_he_kg + self.rcs_prop_kg
    }

    pub fn to_mass_properties(&self) -> MassProperties {
        MassProperties {
            mass_kg: self.total_wet_kg.max(1.0),
            cg_body: Position(Vec3::new(self.cg_body_m[0], self.cg_body_m[1], self.cg_body_m[2])),
            inertia: InertiaDiag {
                ixx: self.inertia_diag[0].max(1.0),
                iyy: self.inertia_diag[1].max(1.0),
                izz: self.inertia_diag[2].max(1.0),
                ixy: self.inertia_offdiag[0],
                ixz: self.inertia_offdiag[1],
                iyz: self.inertia_offdiag[2],
            },
        }
    }
}

/// External kinematic/environment inputs for one spacecraft-systems update step.
#[derive(Clone, Copy, Debug)]
pub struct VehicleSystemsInput {
    pub jd_utc: f64,
    pub pos_mci: [f64; 3],
    pub sun_dir_mci: [f64; 3],
    pub quat_body_to_mci: [f64; 4],
    pub omega_body: [f64; 3],
    pub alt_agl_m: f64,
    pub axial_accel_m_s2: f64,
    pub main_throttle: f64,
    pub gimbal_activity: f64,
    pub active_rcs_mask: u16,
    pub settling_rcs_active: bool,
    pub footpad_normal_forces_n: [f64; 6],
}

/// Extended Phase 6 inputs passed via `step_with_ext` (leaving `VehicleSystemsInput` backwards-compatible).
#[derive(Clone, Copy, Debug, Default)]
pub struct VehicleSystemsExtInput {
    pub alpha_body: [f64; 3],
    pub terrain_ground_h_m: f64,
    pub landed_contacts: usize,
    pub rw_torque_req_body_nm: [f64; 3],
    pub sim_phase_tag: Option<&'static str>,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct VehicleSystemsStepOutput {
    pub parasitic_force_body_n: [f64; 3],
    pub parasitic_torque_body_nm: [f64; 3],
    pub prv_vent_intensity: f32,
    pub bus_power_level: f32,
    pub crush_core_yielded: bool,
}

/// Full `serde`-serializable spacecraft systems graph.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct VehicleSystemsState {
    pub config: VehicleSystemsConfig,
    pub propulsion: PropulsionSystem,
    pub eps: EpsState,
    pub thermal: ThermalState,
    #[serde(default)]
    pub nozzle_thermal: NozzleThermalState,
    pub comms: CommsState,
    pub sensors: SensorsState,
    pub health: HealthState,
    pub ssr: ScienceBuffer,
    pub transfer_ports: Vec<ResourceTransferPort>,
    pub anomalies: Vec<AnomalyEvent>,
    pub mass_ledger: MassLedger,
    pub met_s: f64,
    pub last_jd_utc: f64,
    prev_in_eclipse: bool,
    prev_occulted: bool,
    prev_bus_blackout: bool,
    prev_load_shed: bool,
    prev_low_voltage: bool,
    prev_thermal_warn: bool,
    prev_ullage_warn: bool,
    #[serde(default = "default_craft_id")]
    pub craft_id: String,
    #[serde(default)]
    pub plumbing: PlumbingGraph,
    #[serde(default)]
    pub avionics: AvionicsState,
    #[serde(default)]
    pub flight_computer: crate::flight_computer::FlightComputerState,
    #[serde(default)]
    pub hardware: HardwareGraphState,
    /// Stage 4 env/RF/NPSH telem (live-inertia only; never touched on legacy path).
    #[serde(default)]
    pub stage4_telem: crate::stage4_addendum::Stage4TelemState,
}

fn default_craft_id() -> String {
    "nova_c".to_owned()
}

impl VehicleSystemsState {
    pub fn new(config: VehicleSystemsConfig) -> Self {
        let propulsion = PropulsionSystem::from_spec(
            &config.spec,
            config.start_chilled,
            config.start_settled,
        );
        let eps = EpsState::from_spec(&config.spec);
        let thermal = ThermalState::nova_c_nominal();
        let transfer_ports = config.spec.default_transfer_ports();
        let mut s = Self {
            craft_id: config.spec.id.clone(),
            config,
            propulsion,
            eps,
            thermal,
            nozzle_thermal: NozzleThermalState::default(),
            comms: CommsState::default(),
            sensors: SensorsState::default(),
            health: HealthState::default(),
            ssr: ScienceBuffer::default(),
            transfer_ports,
            anomalies: Vec::new(),
            mass_ledger: MassLedger {
                dry_kg: 0.0,
                lox_liquid_kg: 0.0,
                lox_vapor_kg: 0.0,
                lch4_liquid_kg: 0.0,
                lch4_vapor_kg: 0.0,
                copv_he_kg: 0.0,
                ullage_he_kg: 0.0,
                rcs_prop_kg: 0.0,
                extra_prop_kg: 0.0,
                total_wet_kg: 0.0,
                cg_body_m: [0.0; 3],
                inertia_diag: [2200.0, 2200.0, 800.0],
                inertia_offdiag: [0.0; 3],
                slosh_amp_m: 0.0,
                slosh_omega_rad_s: 0.0,
                tvc_trim_pitch_rad: 0.0,
                tvc_trim_yaw_rad: 0.0,
                live_inertia_active: false,
            },
            met_s: 0.0,
            last_jd_utc: crate::ephemeris::DEFAULT_EPOCH_JD_UTC,
            prev_in_eclipse: false,
            prev_occulted: false,
            prev_bus_blackout: false,
            prev_load_shed: false,
            prev_low_voltage: false,
            prev_thermal_warn: false,
            prev_ullage_warn: false,
            plumbing: PlumbingGraph::nova_c_default(),
            avionics: AvionicsState::default(),
            flight_computer: crate::flight_computer::FlightComputerState::default(),
            hardware: HardwareGraphState::default(),
            stage4_telem: crate::stage4_addendum::Stage4TelemState::default(),
        };
        s.recompute_mass_ledger();
        s
    }

    /// Initialize every subsystem directly from a validated `CraftPackage` (`crafts/<id>/`).
    pub fn from_craft_package(
        pkg: &CraftPackage,
        preset: RealismPreset,
        start_chilled: bool,
        start_settled: bool,
    ) -> Self {
        let spec = pkg.to_vehicle_spec();
        let config = VehicleSystemsConfig {
            preset,
            spec: spec.clone(),
            start_chilled,
            start_settled,
            mass_properties_file: pkg.mass_properties.clone(),
        };
        let propulsion = PropulsionSystem::from_craft(pkg, start_chilled, start_settled);
        let eps = EpsState::from_craft(pkg);
        let thermal = ThermalState::from_craft(pkg);
        let nozzle_thermal = NozzleThermalState::from_craft(pkg);
        let comms = CommsState::from_craft(pkg);
        let sensors = SensorsState::from_craft(pkg);
        let plumbing = PlumbingGraph::from_defs(&pkg.systems.plumbing);
        let avionics = AvionicsState::from_defs(
            &pkg.systems.avionics,
            &pkg.systems.reaction_wheels,
            &pkg.systems.deployables,
        );
        let flight_computer = crate::flight_computer::FlightComputerState::from_config(&pkg.flight_computer);
        let mut health = HealthState::default();
        health.crush_core = CrushCoreState::from_legs(&pkg.systems.landing_legs);
        let mut ssr = ScienceBuffer::default();
        ssr.capacity_mb = pkg.systems.comms.ssr_capacity_mb.max(64.0);
        let transfer_ports = spec.default_transfer_ports();
        let hardware = HardwareGraphState::compile(&pkg.hardware);
        let mut s = Self {
            craft_id: pkg.manifest.id.clone(),
            config,
            propulsion,
            eps,
            thermal,
            nozzle_thermal,
            comms,
            sensors,
            health,
            ssr,
            transfer_ports,
            anomalies: Vec::new(),
            mass_ledger: MassLedger {
                dry_kg: 0.0,
                lox_liquid_kg: 0.0,
                lox_vapor_kg: 0.0,
                lch4_liquid_kg: 0.0,
                lch4_vapor_kg: 0.0,
                copv_he_kg: 0.0,
                ullage_he_kg: 0.0,
                rcs_prop_kg: 0.0,
                extra_prop_kg: 0.0,
                total_wet_kg: 0.0,
                cg_body_m: [0.0; 3],
                inertia_diag: pkg.manifest.inertia_wet_kg_m2,
                inertia_offdiag: [0.0; 3],
                slosh_amp_m: 0.0,
                slosh_omega_rad_s: 0.0,
                tvc_trim_pitch_rad: 0.0,
                tvc_trim_yaw_rad: 0.0,
                live_inertia_active: false,
            },
            met_s: 0.0,
            last_jd_utc: crate::ephemeris::DEFAULT_EPOCH_JD_UTC,
            prev_in_eclipse: false,
            prev_occulted: false,
            prev_bus_blackout: false,
            prev_load_shed: false,
            prev_low_voltage: false,
            prev_thermal_warn: false,
            prev_ullage_warn: false,
            plumbing,
            avionics,
            flight_computer,
            hardware,
            stage4_telem: crate::stage4_addendum::Stage4TelemState::default(),
        };
        s.recompute_mass_ledger();
        s
    }

    /// Recompute exact auditable mass ledger, dynamic CoM `r_com`, and inertia tensor.
    ///
    /// When `config.mass_properties_file.use_live_inertia` is true, uses the Huygens–Steiner
    /// 3×3 path (incl. off-diagonals + Housner fill geometry). Otherwise preserves the legacy
    /// wet↔dry diagonal lerp used by headless parity (systems-on path still differs from
    /// `PdiDescentSim::systems == None`, which calls `dynamics::mass_properties` directly).
    pub fn recompute_mass_ledger(&mut self) -> MassLedger {
        let spec = &self.config.spec;
        let lox_l = self.propulsion.lox.liquid_kg.max(0.0);
        let lox_v = self.propulsion.lox.vapor_kg.max(0.0);
        let lch4_l = self.propulsion.lch4.liquid_kg.max(0.0);
        let lch4_v = self.propulsion.lch4.vapor_kg.max(0.0);
        let copv_he = self.propulsion.pressurization.copv_he_kg.max(0.0);
        let ullage_he = self.propulsion.total_ullage_he_kg().max(0.0);
        let rcs_p = self.propulsion.rcs_prop_kg.max(0.0);
        let mut extra_p = 0.0;
        let mut extra_mx = 0.0;
        let mut extra_my = 0.0;
        let mut extra_mz = 0.0;
        for t in &self.propulsion.extra_tanks {
            let tm = t.total_mass_kg();
            extra_p += tm;
            extra_mx += tm * t.pos_body_m[0];
            extra_my += tm * t.pos_body_m[1];
            extra_mz += tm * t.pos_body_m[2];
        }

        let live = self.config.mass_properties_file.use_live_inertia
            && !self.config.mass_properties_file.components.is_empty();

        let (dry, wet, cg, inertia_diag, inertia_offdiag, slosh_amp, slosh_w, trim_p, trim_y) =
            if live {
                let mp = &self.config.mass_properties_file;
                let slosh_lox = [
                    self.propulsion.slosh.disp_m[0],
                    self.propulsion.slosh.disp_m[1],
                ];
                // Second tank shares the single oscillator for now (phase-13); amplitudes scale by fill.
                let slosh_lch4 = slosh_lox;
                let out = crate::mass_properties::evaluate_live_mass(
                    crate::mass_properties::LiveMassInput {
                        file: mp,
                        lox_liquid_kg: lox_l,
                        lox_vapor_kg: lox_v,
                        lox_ullage_he_kg: self.propulsion.lox.ullage_he_kg.max(0.0),
                        lch4_liquid_kg: lch4_l,
                        lch4_vapor_kg: lch4_v,
                        lch4_ullage_he_kg: self.propulsion.lch4.ullage_he_kg.max(0.0),
                        copv_he_kg: copv_he,
                        rcs_prop_kg: rcs_p,
                        a_eff_body: [0.0, 0.0, 1.62],
                        slosh_disp_lox: slosh_lox,
                        slosh_disp_lch4: slosh_lch4,
                    },
                );
                // Fold generic extra tanks as point masses into CG (inertia approx via parallel axis)
                let m_live = out.mass_kg + extra_p;
                let mut cg = out.cg_body_m;
                if extra_p > 0.0 {
                    let inv = 1.0 / m_live.max(1.0);
                    cg = [
                        (out.cg_body_m[0] * out.mass_kg + extra_mx) * inv,
                        (out.cg_body_m[1] * out.mass_kg + extra_my) * inv,
                        (out.cg_body_m[2] * out.mass_kg + extra_mz) * inv,
                    ];
                }
                // Conservation: wet mass is always the ledger component sum (live CG/I from Huygens).
                let wet_conserved = out.dry_kg
                    + lox_l
                    + lox_v
                    + lch4_l
                    + lch4_v
                    + copv_he
                    + ullage_he
                    + rcs_p
                    + extra_p;
                let amp = self.propulsion.slosh.disp_m[0]
                    .hypot(self.propulsion.slosh.disp_m[1]);
                let w = out.housner_lox.omega_1_rad_s
                    .max(out.housner_lch4.omega_1_rad_s);
                (
                    out.dry_kg,
                    wet_conserved,
                    cg,
                    out.inertia.diag_array(),
                    out.inertia.offdiag_array(),
                    amp,
                    w,
                    out.tvc_trim_pitch_rad,
                    out.tvc_trim_yaw_rad,
                )
            } else {
                let dry = spec.dry_mass_kg;
                let wet = dry
                    + lox_l
                    + lox_v
                    + lch4_l
                    + lch4_v
                    + copv_he
                    + ullage_he
                    + rcs_p
                    + extra_p;
                let lox_tot = lox_l + lox_v;
                let lch4_tot = lch4_l + lch4_v;
                let p_lox = spec.lox_tank_pos_body_m;
                let p_lch4 = spec.lch4_tank_pos_body_m;
                let p_copv = spec.copv_pos_body_m;
                let p_rcs = spec.rcs_pos_body_m;
                let inv_m = 1.0 / wet.max(1.0);
                let cg_x = (lox_tot * p_lox[0]
                    + lch4_tot * p_lch4[0]
                    + self.propulsion.lox.ullage_he_kg * p_lox[0]
                    + self.propulsion.lch4.ullage_he_kg * p_lch4[0]
                    + copv_he * p_copv[0]
                    + rcs_p * p_rcs[0]
                    + extra_mx)
                    * inv_m;
                let cg_y = (lox_tot * p_lox[1]
                    + lch4_tot * p_lch4[1]
                    + self.propulsion.lox.ullage_he_kg * p_lox[1]
                    + self.propulsion.lch4.ullage_he_kg * p_lch4[1]
                    + copv_he * p_copv[1]
                    + rcs_p * p_rcs[1]
                    + extra_my)
                    * inv_m;
                let cg_z = (dry * spec.z_dry_m
                    + lox_tot * p_lox[2]
                    + lch4_tot * p_lch4[2]
                    + self.propulsion.lox.ullage_he_kg * p_lox[2]
                    + self.propulsion.lch4.ullage_he_kg * p_lch4[2]
                    + copv_he * p_copv[2]
                    + rcs_p * p_rcs[2]
                    + extra_mz)
                    * inv_m;
                let main_frac = ((lox_tot + lch4_tot + extra_p)
                    / spec.main_prop_initial_kg.max(1.0))
                    .clamp(0.0, 1.0);
                let t_dry = 1.0 - main_frac;
                let lerp = |a: f64, b: f64| a + (b - a) * t_dry;
                let inertia_diag = [
                    lerp(spec.inertia_wet[0], spec.inertia_dry[0]),
                    lerp(spec.inertia_wet[1], spec.inertia_dry[1]),
                    lerp(spec.inertia_wet[2], spec.inertia_dry[2]),
                ];
                (
                    dry,
                    wet,
                    [cg_x, cg_y, cg_z],
                    inertia_diag,
                    [0.0, 0.0, 0.0],
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                )
            };

        let ledger = MassLedger {
            dry_kg: dry,
            lox_liquid_kg: lox_l,
            lox_vapor_kg: lox_v,
            lch4_liquid_kg: lch4_l,
            lch4_vapor_kg: lch4_v,
            copv_he_kg: copv_he,
            ullage_he_kg: ullage_he,
            rcs_prop_kg: rcs_p,
            extra_prop_kg: extra_p,
            total_wet_kg: wet,
            cg_body_m: cg,
            inertia_diag,
            inertia_offdiag,
            slosh_amp_m: slosh_amp,
            slosh_omega_rad_s: slosh_w,
            tvc_trim_pitch_rad: trim_p,
            tvc_trim_yaw_rad: trim_y,
            live_inertia_active: live,
        };
        self.mass_ledger = ledger;
        ledger
    }

    pub fn resource_snapshot(&self) -> ResourceSnapshot {
        let mut resources = BTreeMap::new();
        resources.insert(ResourceId::Lox, self.propulsion.lox.total_prop_kg());
        resources.insert(ResourceId::Lch4, self.propulsion.lch4.total_prop_kg());
        resources.insert(ResourceId::Helium, self.propulsion.total_he_budget_kg());
        *resources.entry(self.propulsion.rcs_species.resource_id()).or_insert(0.0) += self.propulsion.rcs_prop_kg;
        for t in &self.propulsion.extra_tanks {
            *resources.entry(t.resource).or_insert(0.0) += t.total_mass_kg();
        }
        resources.insert(ResourceId::ElectricityWh, self.eps.battery.stored_wh());
        resources.insert(ResourceId::IgniterCharge, self.propulsion.igniters_remaining as f64);
        resources.insert(ResourceId::DataBufferMb, self.ssr.used_mb());
        ResourceSnapshot {
            resources,
            wet_mass_kg: self.mass_ledger.total_wet_kg,
            dry_mass_kg: self.mass_ledger.dry_kg,
            usable_prop_kg: self.propulsion.usable_main_prop_kg(self.config.preset),
            residual_prop_kg: self.propulsion.residual_main_prop_kg(),
        }
    }

    pub fn mission_clock(&self, epoch_jd_utc: f64) -> MissionClockEpoch {
        MissionClockEpoch::from_jd(epoch_jd_utc, self.met_s)
    }

    pub fn active_anomalies(&self) -> impl Iterator<Item = &AnomalyEvent> {
        self.anomalies.iter().filter(|e| e.active)
    }

    pub fn active_anomaly_counts(&self) -> (usize, usize) {
        let mut caut = 0usize;
        let mut warn = 0usize;
        for e in &self.anomalies {
            if !e.active {
                continue;
            }
            match e.severity {
                AnomalySeverity::Caution => caut += 1,
                AnomalySeverity::Warning => warn += 1,
                AnomalySeverity::Info => {}
            }
        }
        (caut, warn)
    }

    pub(crate) fn log_anomaly(
        &mut self,
        severity: AnomalySeverity,
        category: AnomalyCategory,
        code: &str,
        message: impl Into<String>,
    ) {
        if self.anomalies.iter().any(|e| e.active && e.code == code) {
            return;
        }
        self.anomalies.push(AnomalyEvent {
            t_s: self.met_s,
            jd_utc: self.last_jd_utc,
            severity,
            category,
            code: code.to_owned(),
            message: message.into(),
            active: true,
        });
        if self.anomalies.len() > 64 {
            let overflow = self.anomalies.len() - 64;
            self.anomalies.drain(0..overflow);
        }
    }

    fn resolve_anomaly(&mut self, code: &str) {
        for e in &mut self.anomalies {
            if e.code == code {
                e.active = false;
            }
        }
    }

    /// Backwards-compatible step delegating to `step_with_ext`.
    pub fn step(&mut self, dt_s: f64, inp: &VehicleSystemsInput) -> VehicleSystemsStepOutput {
        self.step_with_ext(dt_s, inp, &VehicleSystemsExtInput::default())
    }

    /// Advance all coupled spacecraft subsystems by `dt_s` with Phase 6 attitude/sensor/plumbing coupling.
    /// Safe across both 200 Hz (`dt = 0.005 s`) descent physics and 1000x / 28-day soak steps.
    pub fn step_with_ext(
        &mut self,
        dt_s: f64,
        inp: &VehicleSystemsInput,
        ext: &VehicleSystemsExtInput,
    ) -> VehicleSystemsStepOutput {
        self.met_s += dt_s.max(0.0);
        self.last_jd_utc = inp.jd_utc;
        self.sensors.decay_pyroshock(dt_s);
        // Leg hold-down frangibolt: rising edge of deploy injects IMU pyroshock.
        for d in &self.avionics.deployables {
            if d.id.contains("leg_latch")
                && d.deploying
                && d.deploy_progress < 0.05
            {
                self.sensors.inject_pyroshock(35.0);
            }
        }
        let preset = self.config.preset;
        let allow_cryo = !matches!(preset, RealismPreset::Simplified);
        let allow_prv = !matches!(preset, RealismPreset::Simplified);

        // 1. Solar eclipse visibility & body-frame sun direction
        let eclipse_vis = lunar_solar_visibility(inp.pos_mci, inp.sun_dir_mci);
        let sun_dir_body = quat_inv_rotate(inp.quat_body_to_mci, inp.sun_dir_mci);

        // 2. Heater & cryocooler demand
        let heaters_powered = self.eps.branch_powered(PowerBranchId::Heaters)
            || (self.eps.solar_w >= 65.0 && self.thermal.battery_cold_lockout());
        let heater_demand_w = self.thermal.compute_heater_demand(heaters_powered, preset);
        let cryo_brk_closed = self.eps.branch_powered(PowerBranchId::Cryocooler);
        let cryo_pwr_w = self.propulsion.active_cryocooler_power_w(cryo_brk_closed);
        let cryo_cool_w = self.propulsion.active_cryocooler_cooling_w(cryo_brk_closed);

        // 3. Avionics redundancy, deployables, and reaction wheels
        let avn_powered_pre = !self.eps.bus_blackout;
        self.avionics.step(
            dt_s,
            avn_powered_pre,
            self.eps.battery.bus_voltage_v,
            inp.alt_agl_m < 25_000.0,
        );
        let (rw_tau_body, rw_pwr_w) =
            self.avionics
                .apply_reaction_wheels(ext.rw_torque_req_body_nm, dt_s, avn_powered_pre);
        self.eps.extra_avionics_load_w = rw_pwr_w + self.avionics.deployable_power_w;

        // 4. 12-node + per-face attitude-coupled Thermal Control System step
        let rcs_quads = [
            (inp.active_rcs_mask & 0x000F) != 0,
            (inp.active_rcs_mask & 0x00F0) != 0,
            (inp.active_rcs_mask & 0x0F00) != 0,
            (inp.active_rcs_mask & 0xF000) != 0,
        ];
        self.thermal.step_attitude(
            dt_s,
            preset,
            ThermalStepInput {
                pos_mci: inp.pos_mci,
                sun_dir_mci: inp.sun_dir_mci,
                eclipse_vis,
                avionics_waste_w: self.eps.waste_heat_avionics_w,
                battery_joule_w: self.eps.battery.joule_heat_w,
                main_throttle: inp.main_throttle,
                rcs_active_quads: rcs_quads,
                heaters_powered,
                lox_temp_k: self.propulsion.lox.temp_k,
                lch4_temp_k: self.propulsion.lch4.temp_k,
                cryocooler_w: cryo_cool_w,
            },
            ThermalAttitudeExt {
                quat_body_to_mci: inp.quat_body_to_mci,
                earth_dir_mci: self.comms.earth_dir_mci,
                dust_coating_frac: self.eps.dust_coating_frac,
                landed_contacts: ext.landed_contacts,
            },
        );
        // 4b. 1D axial transient nozzle thermal model (0 heap allocs)
        let pc_bar = (self.propulsion.chamber_pressure_bar).max(1.0);
        let of_ratio = self.config.spec.nominal_of_ratio.max(1.0);
        self.nozzle_thermal.step(dt_s, inp.main_throttle, pc_bar, of_ratio);

        // 5. Pressurization regulation, Cryo stratification / boiloff / PRV, aux tanks, and slosh
        let cg = self.mass_ledger.cg_body_m;
        let reg_on = !matches!(preset, RealismPreset::Simplified);
        self.propulsion.pressurization.copv_temp_k = self.thermal.temp_k(ThermalNodeId::CopvHe);
        self.propulsion
            .pressurization
            .regulate_tank(&mut self.propulsion.lox, dt_s, reg_on);
        self.propulsion
            .pressurization
            .regulate_tank(&mut self.propulsion.lch4, dt_s, reg_on);

        self.propulsion.lox.step_stratification(
            self.thermal.q_in_lox_w,
            inp.axial_accel_m_s2,
            dt_s,
            allow_cryo,
        );
        self.propulsion.lch4.step_stratification(
            self.thermal.q_in_lch4_w,
            inp.axial_accel_m_s2,
            dt_s,
            allow_cryo,
        );

        let v_lox = self.propulsion.lox.step_thermo_and_prv(
            self.thermal.q_in_lox_w,
            cryo_cool_w * 0.65,
            dt_s,
            allow_cryo,
            allow_prv,
            cg,
        );
        let v_lch4 = self.propulsion.lch4.step_thermo_and_prv(
            self.thermal.q_in_lch4_w,
            cryo_cool_w * 0.35,
            dt_s,
            allow_cryo,
            allow_prv,
            cg,
        );
        for t in &mut self.propulsion.extra_tanks {
            if t.resource == ResourceId::Lh2 {
                t.step_boiloff(2.4, cryo_cool_w * 0.25, dt_s, allow_cryo);
            }
        }
        let tank_z_rel = self.propulsion.lox.pos_body_m[2] - cg[2];
        let mp = &self.config.mass_properties_file;
        if mp.include_housner_slosh {
            let tank_r = mp
                .tanks
                .iter()
                .find(|t| t.resource == "lox")
                .map(|t| t.cylinder_radius_m)
                .unwrap_or(0.285);
            let zeta = mp
                .tanks
                .iter()
                .find(|t| t.resource == "lox")
                .map(|t| t.zeta_baffle)
                .unwrap_or(0.12);
            self.propulsion.slosh.step_housner(
                dt_s,
                self.propulsion.lox.fill_fraction(),
                self.propulsion.lox.liquid_kg,
                [0.0, 0.0, inp.axial_accel_m_s2],
                inp.omega_body,
                ext.alpha_body,
                tank_z_rel,
                tank_r,
                zeta,
                mp.slosh.a_bond_crit_m_s2,
                mp.slosh.x_max_m,
            );
        } else {
            self.propulsion.slosh.step(
                dt_s,
                self.propulsion.lox.fill_fraction(),
                self.propulsion.lox.liquid_kg,
                inp.axial_accel_m_s2,
                inp.omega_body,
                ext.alpha_body,
                tank_z_rel,
            );
        }
        // Couple slosh splash → ullage condensation pressure collapse (NPSH threat).
        let dp_collapse = self.propulsion.slosh.ullage_collapse_dp_bar;
        if dp_collapse > 0.0 {
            self.propulsion.lox.pressure_bar =
                (self.propulsion.lox.pressure_bar - dp_collapse * 0.55).max(0.3);
            self.propulsion.lch4.pressure_bar =
                (self.propulsion.lch4.pressure_bar - dp_collapse * 0.35).max(0.3);
        }

        if v_lox.prv_opened_edge || v_lch4.prv_opened_edge {
            self.health.wear.prv_vents += 1;
            self.log_anomaly(
                AnomalySeverity::Caution,
                AnomalyCategory::Cryo,
                "PRV_VENT",
                "Tank PRV cracked open — venting boiloff vapor",
            );
        } else if !self.propulsion.any_prv_open() {
            self.resolve_anomaly("PRV_VENT");
        }

        // 6. Fluid plumbing graph flow, ΔP, check valves, and isolatable leak accounting
        let of = self.propulsion.nominal_of_ratio.max(0.1);
        let mdot_lox = self.propulsion.last_main_mdot_kg_s * of / (of + 1.0);
        let mdot_lch4 = self.propulsion.last_main_mdot_kg_s / (of + 1.0);
        let flow = self.plumbing.step_flow(
            dt_s,
            PlumbingFlowInput {
                lox_tank_bar: self.propulsion.lox.pressure_bar,
                lch4_tank_bar: self.propulsion.lch4.pressure_bar,
                copv_bar: self.propulsion.pressurization.copv_pressure_bar,
                rcs_tank_bar: self.propulsion.rcs_tank_pressure_bar,
                mdot_lox_kg_s: mdot_lox,
                mdot_lch4_kg_s: mdot_lch4,
                mdot_rcs_kg_s: self.propulsion.last_rcs_mdot_kg_s,
                lox_prv_open: self.propulsion.lox.prv_open,
                lch4_prv_open: self.propulsion.lch4.prv_open,
                lox_vent_kg_s: self.propulsion.lox.vent_rate_kg_s,
                lch4_vent_kg_s: self.propulsion.lch4.vent_rate_kg_s,
            },
        );
        self.propulsion.main_feed_open = flow.lox_path_open && flow.lch4_path_open;
        self.propulsion.main_feed_drop_bar = flow.main_feed_drop_bar;
        if flow.leaked_lox_kg > 0.0 {
            self.propulsion.lox.liquid_kg =
                (self.propulsion.lox.liquid_kg - flow.leaked_lox_kg).max(0.0);
        }
        if flow.leaked_lch4_kg > 0.0 {
            self.propulsion.lch4.liquid_kg =
                (self.propulsion.lch4.liquid_kg - flow.leaked_lch4_kg).max(0.0);
        }
        if flow.leaked_he_kg > 0.0 {
            self.propulsion.pressurization.copv_he_kg =
                (self.propulsion.pressurization.copv_he_kg - flow.leaked_he_kg).max(0.0);
            self.propulsion.pressurization.recompute_copv_pressure();
        }
        if flow.leaked_rcs_kg > 0.0 {
            self.propulsion.rcs_prop_kg =
                (self.propulsion.rcs_prop_kg - flow.leaked_rcs_kg).max(0.0);
        }

        let omega_norm = (inp.omega_body[0] * inp.omega_body[0]
            + inp.omega_body[1] * inp.omega_body[1]
            + inp.omega_body[2] * inp.omega_body[2])
            .sqrt();
        self.propulsion.update_conditioning(
            dt_s,
            preset,
            inp.axial_accel_m_s2,
            omega_norm,
            inp.settling_rcs_active,
            self.thermal.temp_k(ThermalNodeId::OuterHullMli),
            self.thermal.temp_k(ThermalNodeId::Vr900Chamber),
            inp.main_throttle > 0.01,
        );

        // Sync tank bulk temps back into thermal nodes
        self.thermal.nodes[ThermalNodeId::LoxTank as usize].temp_k = self.propulsion.lox.temp_k;
        self.thermal.nodes[ThermalNodeId::Lch4Tank as usize].temp_k = self.propulsion.lch4.temp_k;

        // 7. EPS step
        self.eps.step(
            dt_s,
            preset,
            EpsStepInput {
                sun_dir_body,
                eclipse_vis,
                array_temp_k: self.thermal.temp_k(ThermalNodeId::SolarArrays),
                battery_temp_k: self.thermal.temp_k(ThermalNodeId::BatteryPack),
                heater_demand_w,
                cryocooler_demand_w: cryo_pwr_w,
                comms_mode: self.comms.tx_mode,
                alt_agl_m: inp.alt_agl_m,
                active_rcs_count: inp.active_rcs_mask.count_ones() as usize,
                main_thrusting: inp.main_throttle > 0.01,
                gimbal_activity: inp.gimbal_activity,
                met_s: self.met_s,
            },
        );

        // 8. Comms & SSR step (with gimbal cone limits, voltage-coupled slew & body-mask check)
        let avn_powered = !self.eps.bus_blackout;
        let comms_powered = self.eps.branch_powered(PowerBranchId::Comms);
        let payload_powered = self.eps.branch_powered(PowerBranchId::Payload);
        self.ssr.record(dt_s, avn_powered, payload_powered);
        let hga_ready = self.avionics.is_hga_deployable_ready();
        self.comms.step_with_constraints(
            dt_s,
            inp.jd_utc,
            inp.pos_mci,
            inp.quat_body_to_mci,
            comms_powered,
            self.eps.load_shed_active,
            self.avionics.actuator_slew_scale,
            hga_ready,
            &mut self.ssr,
        );

        // 9. GNC sensors (multi-star-tracker, raycast LiDAR/radar, optical cameras, IMU lever arm)
        let trn_powered = self.eps.branch_powered(PowerBranchId::NavTrn);
        self.sensors.step_detailed(
            dt_s,
            avn_powered,
            trn_powered,
            inp.alt_agl_m,
            inp.pos_mci,
            inp.sun_dir_mci,
            inp.quat_body_to_mci,
            inp.omega_body,
            ext.alpha_body,
            cg,
            ext.terrain_ground_h_m,
        );

        // 10. Crush-core permanent wear & subsystem health/anomalies
        let crush_yielded = self
            .health
            .crush_core
            .record_contact(inp.footpad_normal_forces_n, dt_s);
        if crush_yielded {
            self.health.wear.hard_landings += 1;
            self.health
                .set(SubsystemId::LandingGear, SubsystemHealth::Degraded);
            self.log_anomaly(
                AnomalySeverity::Warning,
                AnomalyCategory::Structure,
                "CRUSH_CORE",
                format!(
                    "Landing leg crush-core yielded ({:.0}% max stroke)",
                    self.health.crush_core.max_stroke_frac() * 100.0
                ),
            );
        }
        self.health.wear.battery_cycles = self.eps.battery.equivalent_cycles;
        self.health.wear.thermal_cycles = self.thermal.thermal_cycles_count;

        // 10b. Component-level electronics, heterogeneous buses, actuators, valves, RF/pyro & transducers
        let mut hw_bus_v = self.eps.battery.bus_voltage_v;
        let mut hw_pc_bar = self.propulsion.chamber_pressure_bar;
        if self.hardware.enabled {
            let mut node_temps = [293.15f64; 12];
            for (k, node) in self.thermal.nodes.iter().enumerate().take(12) {
                node_temps[k] = node.temp_k;
            }
            let lox_cap = (self.propulsion.lox.liquid_kg + self.propulsion.lox.vapor_kg).max(1.0);
            let lch4_cap = (self.propulsion.lch4.liquid_kg + self.propulsion.lch4.vapor_kg).max(1.0);
            let hw_inp = HardwareStepInput {
                main_bus_v: self.eps.battery.bus_voltage_v,
                main_bus_current_a: self.eps.battery.current_a.abs(),
                solar_in_w: self.eps.solar_w,
                battery_soc: self.eps.battery.soc,
                thermal_node_temps_k: node_temps,
                copv_bar: self.propulsion.pressurization.copv_pressure_bar,
                tank_p_bar: self.propulsion.lox.pressure_bar.max(self.propulsion.lch4.pressure_bar),
                chamber_p_bar: self.propulsion.chamber_pressure_bar,
                lox_p_bar: self.propulsion.lox.pressure_bar,
                lch4_p_bar: self.propulsion.lch4.pressure_bar,
                lox_temp_k: self.propulsion.lox.temp_k,
                lch4_temp_k: self.propulsion.lch4.temp_k,
                lox_liquid_frac: (self.propulsion.lox.liquid_kg / lox_cap).clamp(0.0, 1.0),
                lch4_liquid_frac: (self.propulsion.lch4.liquid_kg / lch4_cap).clamp(0.0, 1.0),
                main_mdot_kg_s: mdot_lox + mdot_lch4,
                settled: self.propulsion.ullage_settled > 0.5,
                axial_accel_m_s2: inp.axial_accel_m_s2,
                tx_active: !self.comms.earth_occulted && comms_powered,
                radial_vel_mps: 0.0,
                radial_accel_mps2: inp.axial_accel_m_s2,
                gimbal_activity: inp.gimbal_activity,
                active_rcs_mask: inp.active_rcs_mask,
                ignition_pulse: inp.main_throttle > 0.05 && self.propulsion.chamber_pressure_bar < 2.0,
                hat_m: inp.alt_agl_m,
                lateral_accel_m_s2: 0.0,
                vibration_g: if inp.main_throttle > 0.05 { 1.5 + 2.0 * inp.main_throttle } else { 0.05 },
                feedline_temp_k: self.propulsion.feedline_temp_k,
                ndl_slant_m: {
                    let mut s = [0.0_f64; 3];
                    for (i, rf) in self.sensors.rangefinders.iter().take(3).enumerate() {
                        if let Some(r) = rf.slant_range_m { s[i] = r; }
                    }
                    s
                },
                ndl_slant_valid: {
                    let mut v = [false; 3];
                    for (i, rf) in self.sensors.rangefinders.iter().take(3).enumerate() {
                        v[i] = rf.has_return && rf.slant_range_m.is_some();
                    }
                    v
                },
                imu_coning_sculling_rad: self.sensors.imu.coning_sculling_accum_rad,
            };
            let hw_out = self.hardware.step(dt_s, &hw_inp);
            if dt_s > 0.0 {
                for (k, node) in self.thermal.nodes.iter_mut().enumerate().take(12) {
                    let q_w = hw_out.node_heat_w[k];
                    if q_w > 0.0 {
                        let c_j_k = node.heat_cap_j_k.max(500.0);
                        node.temp_k = (node.temp_k + (q_w * dt_s) / c_j_k).clamp(50.0, 500.0);
                    }
                }
            }
            let q_len = self.hardware.anomaly_queue.len as usize;
            for idx in 0..q_len {
                let entry = self.hardware.anomaly_queue.entries[idx];
                self.log_anomaly(
                    entry.code.severity(),
                    entry.code.category(),
                    entry.code.code_str(),
                    entry.code.message_str(),
                );
            }
            if matches!(preset, RealismPreset::Realistic) {
                if hw_out.fcc_pgood_reset {
                    hw_bus_v = 0.0;
                } else if hw_out.bus_telem.has_bus_voltage {
                    hw_bus_v = hw_out.bus_telem.bus_voltage_v;
                }
                if hw_out.bus_telem.has_chamber_p {
                    hw_pc_bar = hw_out.bus_telem.chamber_p_bar;
                }
            }
        }

        self.update_status_anomalies(eclipse_vis);
        self.recompute_mass_ledger();

        let fc_frame = crate::flight_computer::FlightTelemetryFrame {
            phase_tag: if ext.landed_contacts > 0 {
                "landed".to_owned()
            } else if let Some(tag) = ext.sim_phase_tag {
                if tag == "landed_rest" {
                    "landed".to_owned()
                } else {
                    tag.to_owned()
                }
            } else if inp.main_throttle > 0.02 {
                "powered".to_owned()
            } else {
                "orbit".to_owned()
            },
            hat_m: inp.alt_agl_m,
            v_vert_mps: 0.0,
            v_horiz_mps: 0.0,
            throttle: inp.main_throttle,
            omega_body: inp.omega_body,
            rcs_mask: inp.active_rcs_mask,
            bus_voltage_v: hw_bus_v,
            min_bus_v: 21.5,
            battery_soc: self.eps.battery.soc,
            pc_bar: hw_pc_bar,
            of_ratio: self.propulsion.live_of_ratio,
            crashed: false,
        };
        // Couple AvionicsBay thermal node temperature into FlightComputer CPU die & inject CPU heat.
        let av_temp_k = self.thermal.temp_k(ThermalNodeId::AvionicsBay);
        self.flight_computer.cpu_temp_k = av_temp_k + self.flight_computer.cpu_heat_w * 0.85;
        self.flight_computer.step(dt_s, &fc_frame);
        if self.flight_computer.cpu_heat_w > 0.0 && dt_s > 0.0 {
            if let Some(node) = self.thermal.nodes.iter_mut().find(|n| n.id == ThermalNodeId::AvionicsBay) {
                let c_j_k = node.heat_cap_j_k.max(500.0);
                node.temp_k = (node.temp_k + (self.flight_computer.cpu_heat_w * dt_s) / c_j_k).clamp(50.0, 500.0);
            }
        }
        // Jet-damping torque from VR900 mass ejection (live CG).
        let mut jet_tau = [0.0_f64; 3];
        if self.config.mass_properties_file.include_jet_damping {
            if let Some(jd) = self.config.mass_properties_file.jet_damping.as_ref() {
                if jd.enabled && inp.main_throttle > 0.02 {
                    let mdot = self.propulsion.last_main_mdot_kg_s.max(0.0);
                    let ve = (self.config.spec.main_isp_s * 9.80665).max(1.0);
                    jet_tau = crate::mass_properties::jet_damping_torque_nm(
                        mdot,
                        ve,
                        self.mass_ledger.cg_body_m,
                        jd.exit_body_m,
                    );
                }
            }
        }
        // Gravity-gradient torque from live 3×3 inertia (nadir = −r̂ expressed in body).
        let mut gg_tau = [0.0_f64; 3];
        if self.mass_ledger.live_inertia_active {
            let rnorm = (inp.pos_mci[0].powi(2) + inp.pos_mci[1].powi(2) + inp.pos_mci[2].powi(2))
                .sqrt()
                .max(1.0e5);
            let q = inp.quat_body_to_mci; // body → mci
            let rx = -inp.pos_mci[0] / rnorm;
            let ry = -inp.pos_mci[1] / rnorm;
            let rz = -inp.pos_mci[2] / rnorm;
            // Rotate MCI vector into body: v_b = Rᵀ v = q̄ ⊗ v ⊗ q
            let qw = q[0];
            let qx = q[1];
            let qy = q[2];
            let qz = q[3];
            let tx = 2.0 * (qy * rz - qz * ry);
            let ty = 2.0 * (qz * rx - qx * rz);
            let tz = 2.0 * (qx * ry - qy * rx);
            let nx = rx - qw * tx + (qy * tz - qz * ty);
            let ny = ry - qw * ty + (qz * tx - qx * tz);
            let nz = rz - qw * tz + (qx * ty - qy * tx);
            let inertia = crate::mass_properties::InertiaTensor3 {
                ixx: self.mass_ledger.inertia_diag[0],
                iyy: self.mass_ledger.inertia_diag[1],
                izz: self.mass_ledger.inertia_diag[2],
                ixy: self.mass_ledger.inertia_offdiag[0],
                ixz: self.mass_ledger.inertia_offdiag[1],
                iyz: self.mass_ledger.inertia_offdiag[2],
            };
            gg_tau = crate::mass_properties::gravity_gradient_torque_nm(
                4.904_869_5e12,
                rnorm,
                [nx, ny, nz],
                inertia,
            );
        }
        // Facet-based SRP (bus-pure: tilted top PV + sides + hull); gated on live inertia.
        let mut srp_f = [0.0_f64; 3];
        let mut srp_tau = [0.0_f64; 3];
        if self.mass_ledger.live_inertia_active {
            let facets = crate::stage4_addendum::nova_c_srp_facets();
            let (f, tau) = crate::stage4_addendum::facet_srp_force_torque_n(
                &facets,
                sun_dir_body,
                4.56e-6,
            );
            srp_f = f;
            srp_tau = tau;
            // Stage 4 env/RF/NPSH/chug/dribble telem — gated off legacy (live_inertia only).
            let sun_elev = sun_dir_body[2].asin().to_degrees();
            let (surf_v, esd) = crate::stage4_addendum::lunar_surface_charging(
                sun_elev,
                false,
                sun_elev.abs() < 5.0,
            );
            let pol = crate::stage4_addendum::polarization_mismatch_loss_db(
                false, false, inp.omega_body[2] * 0.1,
            );
            let fec = crate::stage4_addendum::ccsds_fec_ber(self.comms.snr_db, 4.5);
            let ullage_pa = self.propulsion.lox.pressure_bar.max(0.0) * 1.0e5;
            let npsh = crate::stage4_addendum::npsh_margin_m(ullage_pa, 1.0e5, 1140.0, 1.5e4);
            let chug = crate::stage4_addendum::chugging_thrust_fraction(
                inp.main_throttle, self.met_s, true,
            );
            let dribble = if inp.main_throttle < 0.02 && self.propulsion.engine_was_lit {
                crate::stage4_addendum::meco_dribble_impulse_ns(0.35, 1100.0, 3100.0)
            } else {
                0.0
            };
            let mut ndl = [0.0_f64; 3];
            for (i, rf) in self.sensors.rangefinders.iter().take(3).enumerate() {
                if let Some(r) = rf.slant_range_m { ndl[i] = r; }
            }
            let press = &self.propulsion.pressurization;
            let dp_reg_bar = (press.copv_pressure_bar - press.regulator_target_bar).max(0.0);
            let mu_jt_he = crate::systems::propulsion_sys::RcsPropellantKind::ColdGasHe.joule_thomson_k_per_bar();
            // Negative Joule-Thomson coefficient (< 0 for He above inversion T ~40 K) warms gas across regulator drop
            let reg_out_t_k = press.copv_temp_k - mu_jt_he * dp_reg_bar;
            self.stage4_telem = crate::stage4_addendum::Stage4TelemState {
                surface_potential_v: surf_v,
                esd_clamp: esd,
                pol_loss_db: pol,
                fec_ber: fec,
                npsh_margin_m: npsh,
                chug_thrust_frac: chug,
                dribble_impulse_ns: dribble,
                feedline_temp_k: self.propulsion.feedline_temp_k,
                lox_ullage_bar: self.propulsion.lox.pressure_bar,
                lch4_ullage_bar: self.propulsion.lch4.pressure_bar,
                ndl_slant_m: ndl,
                imu_coning_sculling_rad: self.sensors.imu.coning_sculling_accum_rad,
                copv_temp_k: press.copv_temp_k,
                copv_pressure_bar: press.copv_pressure_bar,
                copv_reg_outlet_temp_k: reg_out_t_k,
                copv_he_mass_kg: press.copv_he_kg,
                bms_charge_inhibit: self.eps.battery.cold_charge_lockout,
                bms_min_cell_temp_k: self.eps.battery.temp_k,
                bms_plating_events: self.eps.battery.plating_degradation_count,
                pyroshock_peak_g: self.sensors.imu.pyroshock_g,
                pyroshock_event_count: self.sensors.imu.pyroshock_event_count,
            };
        }

        // cislunar-vbus-proto v2 IIO/GPIO/PWM + current-step Stage4 telem.
        // Live-inertia only; legacy systems path never reaches this.
        if self.mass_ledger.live_inertia_active && self.hardware.enabled {
            let s4 = Some(&self.stage4_telem);
            self.flight_computer.sync_yocto_v2_hardware(
                &self.craft_id,
                None,
                &mut self.hardware,
                s4,
            );
        }

        VehicleSystemsStepOutput {
            parasitic_force_body_n: [
                v_lox.force_body_n[0]
                    + v_lch4.force_body_n[0]
                    + self.propulsion.slosh.force_body_n[0]
                    + srp_f[0],
                v_lox.force_body_n[1]
                    + v_lch4.force_body_n[1]
                    + self.propulsion.slosh.force_body_n[1]
                    + srp_f[1],
                v_lox.force_body_n[2]
                    + v_lch4.force_body_n[2]
                    + self.propulsion.slosh.force_body_n[2]
                    + srp_f[2],
            ],
            parasitic_torque_body_nm: [
                v_lox.torque_body_nm[0]
                    + v_lch4.torque_body_nm[0]
                    + self.propulsion.slosh.torque_body_nm[0]
                    + rw_tau_body[0]
                    + jet_tau[0]
                    + gg_tau[0]
                    + srp_tau[0],
                v_lox.torque_body_nm[1]
                    + v_lch4.torque_body_nm[1]
                    + self.propulsion.slosh.torque_body_nm[1]
                    + rw_tau_body[1]
                    + jet_tau[1]
                    + gg_tau[1]
                    + srp_tau[1],
                v_lox.torque_body_nm[2]
                    + v_lch4.torque_body_nm[2]
                    + self.propulsion.slosh.torque_body_nm[2]
                    + rw_tau_body[2]
                    + jet_tau[2]
                    + gg_tau[2]
                    + srp_tau[2],
            ],
            prv_vent_intensity: self.propulsion.prv_vent_intensity(),
            bus_power_level: self.eps.bus_power_level(),
            crush_core_yielded: crush_yielded,
        }
    }

    /// Inject a pin-level hardware fault into the craft's compiled SoA hardware graph.
    pub fn inject_hardware_fault(&mut self, cmd: &PinFaultCommand) -> bool {
        self.hardware.inject_fault(cmd)
    }

    fn update_status_anomalies(&mut self, eclipse_vis: f64) {
        let in_eclipse = eclipse_vis < 0.05;
        if in_eclipse && !self.prev_in_eclipse {
            self.log_anomaly(
                AnomalySeverity::Info,
                AnomalyCategory::Eps,
                "ECLIPSE",
                "Entered lunar umbra — solar array output 0 W",
            );
        } else if !in_eclipse && self.prev_in_eclipse {
            self.resolve_anomaly("ECLIPSE");
            self.log_anomaly(
                AnomalySeverity::Info,
                AnomalyCategory::Eps,
                "ECLIPSE_EXIT",
                "Exited lunar umbra — solar generation restored",
            );
            self.resolve_anomaly("ECLIPSE_EXIT");
        }
        self.prev_in_eclipse = in_eclipse;

        let occ = self.comms.earth_occulted;
        if occ && !self.prev_occulted {
            self.log_anomaly(
                AnomalySeverity::Caution,
                AnomalyCategory::Comms,
                "EARTH_LOS",
                "Earth occulted by Moon — far-side DSN blackout",
            );
        } else if !occ && self.prev_occulted {
            self.resolve_anomaly("EARTH_LOS");
        }
        self.prev_occulted = occ;

        let low_v = self.eps.battery.bus_voltage_v < 24.6;
        if low_v && !self.prev_low_voltage {
            self.log_anomaly(
                AnomalySeverity::Caution,
                AnomalyCategory::Eps,
                "LOW_BUS_V",
                format!("Low bus voltage ({:.1} V)", self.eps.battery.bus_voltage_v),
            );
        } else if !low_v && self.prev_low_voltage {
            self.resolve_anomaly("LOW_BUS_V");
        }
        self.prev_low_voltage = low_v;

        if self.eps.load_shed_active && !self.prev_load_shed {
            self.log_anomaly(
                AnomalySeverity::Caution,
                AnomalyCategory::Eps,
                "LOAD_SHED",
                "Priority load shed engaged to protect battery bus",
            );
        } else if !self.eps.load_shed_active && self.prev_load_shed {
            self.resolve_anomaly("LOAD_SHED");
        }
        self.prev_load_shed = self.eps.load_shed_active;

        if self.eps.bus_blackout && !self.prev_bus_blackout {
            self.log_anomaly(
                AnomalySeverity::Warning,
                AnomalyCategory::Eps,
                "BLACKOUT",
                "Main bus blackout — authority suspended until solar charge",
            );
        } else if !self.eps.bus_blackout && self.prev_bus_blackout {
            self.resolve_anomaly("BLACKOUT");
        }
        self.prev_bus_blackout = self.eps.bus_blackout;

        let th_warn = self.thermal.battery_overheat()
            || self.thermal.avionics_overheat()
            || self.thermal.vr900_overheat()
            || self.thermal.battery_cold_lockout();
        if th_warn && !self.prev_thermal_warn {
            self.log_anomaly(
                AnomalySeverity::Warning,
                AnomalyCategory::Thermal,
                "THERMAL_LIMIT",
                "Thermal node exceeded operational temperature limit",
            );
        } else if !th_warn && self.prev_thermal_warn {
            self.resolve_anomaly("THERMAL_LIMIT");
        }
        self.prev_thermal_warn = th_warn;

        if self.propulsion.cavitation_warning && !self.prev_ullage_warn {
            self.log_anomaly(
                AnomalySeverity::Warning,
                AnomalyCategory::Propulsion,
                "ULLAGE_CAVIT",
                "Unsettled ullage or low pressure — thrust derated",
            );
        } else if !self.propulsion.cavitation_warning && self.prev_ullage_warn {
            self.resolve_anomaly("ULLAGE_CAVIT");
        }
        self.prev_ullage_warn = self.propulsion.cavitation_warning;

        // Phase 9: Crisp AnomalyEvent entries for ignition/ullage/chilldown/igniter faults.
        match self.propulsion.ignition_failure_cause {
            IgnitionFailureCause::NoIgniters => self.log_anomaly(
                AnomalySeverity::Warning,
                AnomalyCategory::Propulsion,
                "NO_IGNITERS",
                "Main engine igniter budget exhausted (0 remaining)",
            ),
            IgnitionFailureCause::UllageVapor => self.log_anomaly(
                AnomalySeverity::Caution,
                AnomalyCategory::Propulsion,
                "ULLAGE_VAPOR",
                format!("Unsettled propellant ullage ({:.0}%) — sputter/flameout risk", self.propulsion.ullage_settled * 100.0),
            ),
            IgnitionFailureCause::WarmFeedline => self.log_anomaly(
                AnomalySeverity::Caution,
                AnomalyCategory::Propulsion,
                "WARM_FEEDLINE",
                format!("Warm feedline ({:.1} K > {:.0} K) — chilldown required", self.propulsion.feedline_temp_k, self.propulsion.chilldown_req_k),
            ),
            IgnitionFailureCause::HeLow => self.log_anomaly(
                AnomalySeverity::Warning,
                AnomalyCategory::Propulsion,
                "HE_LOW",
                "Helium pressurization below minimum engine feed threshold",
            ),
            IgnitionFailureCause::HardStart => self.log_anomaly(
                AnomalySeverity::Warning,
                AnomalyCategory::Propulsion,
                "HARD_START",
                format!("Engine hard-start overpressure event (#{} )", self.propulsion.hard_start_events),
            ),
            _ => {
                self.resolve_anomaly("ULLAGE_VAPOR");
                self.resolve_anomaly("WARM_FEEDLINE");
                self.resolve_anomaly("HE_LOW");
            }
        }


    }

    // --------------------------------------------------------- interactive commands

    pub fn command_manual_vent(&mut self, vent_on: bool) {
        self.propulsion.lox.manual_vent = vent_on;
        self.propulsion.lch4.manual_vent = vent_on;
    }

    pub fn command_chilldown(&mut self, active: bool) {
        self.propulsion.chilldown_active = active;
    }

    pub fn command_settling_pulse(&mut self, duration_s: f64) {
        self.propulsion.settling_pulse_timer_s = duration_s.clamp(0.0, 30.0);
    }

    pub fn set_rcs_quad_valve(&mut self, quad_idx: usize, open: bool) {
        if let Some(v) = self.propulsion.rcs_quad_valves.get_mut(quad_idx) {
            v.set_commanded_open(open);
            let sub = match quad_idx {
                0 => SubsystemId::RcsQuad0,
                1 => SubsystemId::RcsQuad1,
                2 => SubsystemId::RcsQuad2,
                _ => SubsystemId::RcsQuad3,
            };
            if !open {
                self.health.set(sub, SubsystemHealth::Isolated);
            } else if matches!(v.state, ValveState::Open) {
                self.health.set(sub, SubsystemHealth::Nominal);
            }
        }
    }

    pub fn set_he_regulator_valve(&mut self, open: bool) {
        self.propulsion
            .pressurization
            .regulator_valve
            .set_commanded_open(open);
        self.health.set(
            SubsystemId::Pressurization,
            if open {
                SubsystemHealth::Nominal
            } else {
                SubsystemHealth::Isolated
            },
        );
    }

    pub fn set_cryocooler(&mut self, enabled: bool) {
        if !self.propulsion.cryocooler_equipped {
            self.propulsion.cryocooler_equipped = true;
        }
        self.propulsion.cryocooler_enabled = enabled;
    }

    pub fn set_breaker(&mut self, id: PowerBranchId, closed: bool) {
        self.eps.set_breaker_closed(id, closed);
    }

    pub fn set_antenna_mode(&mut self, mode: AntennaMode) {
        self.comms.antenna_mode = mode;
    }

    pub fn set_tx_mode(&mut self, mode: CommsTxMode) {
        self.comms.tx_mode = mode;
    }

    pub fn set_plumbing_open(&mut self, seg_id: &str, open: bool) -> bool {
        self.plumbing.set_open(seg_id, open)
    }

    pub fn set_plumbing_leak(&mut self, seg_id: &str, rate_kg_s: f64) {
        self.plumbing.set_leak(seg_id, rate_kg_s);
    }

    pub fn command_deployable(&mut self, dep_id: &str, deploy: bool) -> bool {
        self.avionics.command_deploy(dep_id, deploy)
    }

    pub fn command_thruster_test_fire(&mut self, thruster_idx: usize, duration_s: f64) {
        if self.propulsion.thruster_test_fire_timer_s.len() <= thruster_idx {
            self.propulsion
                .thruster_test_fire_timer_s
                .resize(thruster_idx + 1, 0.0);
        }
        self.propulsion.thruster_test_fire_timer_s[thruster_idx] = duration_s.clamp(0.0, 2.0);
    }

    /// Deterministic Apollo-style fault injection & recovery commands.
    pub fn inject_fault(&mut self, cmd: FaultCommand) {
        match cmd {
            FaultCommand::RcsQuadStuckOpen(q) => {
                let qi = (q as usize).min(3);
                self.propulsion.rcs_quad_stuck_open[qi] = true;
                let sub = [
                    SubsystemId::RcsQuad0,
                    SubsystemId::RcsQuad1,
                    SubsystemId::RcsQuad2,
                    SubsystemId::RcsQuad3,
                ][qi];
                self.health.set(sub, SubsystemHealth::Failed);
                self.log_anomaly(
                    AnomalySeverity::Warning,
                    AnomalyCategory::Fault,
                    "FLT_RCS_OPEN",
                    format!("Fault: RCS Quad {qi} stuck open — close latch valve to isolate"),
                );
            }
            FaultCommand::RcsQuadStuckClosed(q) => {
                let qi = (q as usize).min(3);
                self.propulsion.rcs_quad_valves[qi].state = ValveState::StuckClosed;
                let sub = [
                    SubsystemId::RcsQuad0,
                    SubsystemId::RcsQuad1,
                    SubsystemId::RcsQuad2,
                    SubsystemId::RcsQuad3,
                ][qi];
                self.health.set(sub, SubsystemHealth::Failed);
                self.log_anomaly(
                    AnomalySeverity::Caution,
                    AnomalyCategory::Fault,
                    "FLT_RCS_CLOSED",
                    format!("Fault: RCS Quad {qi} stuck closed"),
                );
            }
            FaultCommand::LatchValveLeak(q) => {
                let qi = (q as usize).min(3);
                self.propulsion.rcs_quad_valves[qi].state = ValveState::Leaking;
                let sub = [
                    SubsystemId::RcsQuad0,
                    SubsystemId::RcsQuad1,
                    SubsystemId::RcsQuad2,
                    SubsystemId::RcsQuad3,
                ][qi];
                self.health.set(sub, SubsystemHealth::Degraded);
                self.log_anomaly(
                    AnomalySeverity::Warning,
                    AnomalyCategory::Fault,
                    "FLT_VALVE_LEAK",
                    format!("Fault: RCS Quad {qi} manifold leaking — close valve to isolate"),
                );
            }
            FaultCommand::BatteryStringDrop => {
                if self.eps.battery.strings_active > 1 {
                    self.eps.battery.strings_active -= 1;
                    self.health
                        .set(SubsystemId::EpsBattery, SubsystemHealth::Degraded);
                    self.log_anomaly(
                        AnomalySeverity::Warning,
                        AnomalyCategory::Fault,
                        "FLT_BAT_DROP",
                        format!(
                            "Fault: Battery string dropped ({}/{} active)",
                            self.eps.battery.strings_active, self.eps.battery.strings_total
                        ),
                    );
                }
            }
            FaultCommand::RadiatorDamage(frac) => {
                self.thermal.radiator_damage_frac = frac.clamp(0.0, 0.90);
                self.health
                    .set(SubsystemId::ThermalRadiator, SubsystemHealth::Degraded);
                self.log_anomaly(
                    AnomalySeverity::Warning,
                    AnomalyCategory::Fault,
                    "FLT_RAD_DMG",
                    format!(
                        "Fault: Radiator efficiency reduced by {:.0}%",
                        frac.clamp(0.0, 0.90) * 100.0
                    ),
                );
            }
            FaultCommand::StuckPrvOpen(res) => match res {
                ResourceId::Lox => {
                    self.propulsion.lox.prv_fault_stuck_open = true;
                    self.health
                        .set(SubsystemId::CryoLox, SubsystemHealth::Failed);
                    self.log_anomaly(
                        AnomalySeverity::Warning,
                        AnomalyCategory::Fault,
                        "FLT_PRV_LOX",
                        "Fault: LOX PRV stuck open — continuous vapor vent",
                    );
                }
                ResourceId::Lch4 => {
                    self.propulsion.lch4.prv_fault_stuck_open = true;
                    self.health
                        .set(SubsystemId::CryoLch4, SubsystemHealth::Failed);
                    self.log_anomaly(
                        AnomalySeverity::Warning,
                        AnomalyCategory::Fault,
                        "FLT_PRV_LCH4",
                        "Fault: LCH4 PRV stuck open — continuous vapor vent",
                    );
                }
                _ => {}
            },
            FaultCommand::HgaGimbalJam => {
                self.comms.hga_gimbal_jammed = true;
                self.health
                    .set(SubsystemId::CommsHga, SubsystemHealth::Degraded);
                self.log_anomaly(
                    AnomalySeverity::Caution,
                    AnomalyCategory::Fault,
                    "FLT_HGA_JAM",
                    "Fault: HGA dish gimbal jammed",
                );
            }
            FaultCommand::SensorDropout(kind) => {
                match kind {
                    SensorKind::Imu => {
                        self.sensors.imu.healthy = false;
                        self.health
                            .set(SubsystemId::SensorImu, SubsystemHealth::Failed);
                    }
                    SensorKind::StarTracker => {
                        self.sensors.star_tracker.healthy = false;
                        for st in &mut self.sensors.star_trackers {
                            st.healthy = false;
                        }
                        self.health
                            .set(SubsystemId::SensorStarTracker, SubsystemHealth::Failed);
                    }
                    SensorKind::AltimeterTrn => {
                        self.sensors.altimeter_trn.healthy = false;
                        for rf in &mut self.sensors.rangefinders {
                            rf.healthy = false;
                        }
                        self.health
                            .set(SubsystemId::SensorTrn, SubsystemHealth::Failed);
                    }
                }
                self.log_anomaly(
                    AnomalySeverity::Caution,
                    AnomalyCategory::Fault,
                    "FLT_SENSOR",
                    format!("Fault: Sensor dropout ({kind:?})"),
                );
            }
            FaultCommand::FccSeu => {
                if let Some(id) = self.avionics.inject_spe_seu() {
                    self.log_anomaly(
                        AnomalySeverity::Caution,
                        AnomalyCategory::Fault,
                        "FLT_FCC_SEU",
                        format!("SPE Single-Event Upset on {id} — watchdog rebooting"),
                    );
                }
            }
            FaultCommand::MicrometeoroidHit => {
                self.avionics.inject_micrometeoroid_hit();
                self.thermal.radiator_damage_frac =
                    (self.thermal.radiator_damage_frac + 0.15).min(0.90);
                self.log_anomaly(
                    AnomalySeverity::Warning,
                    AnomalyCategory::Fault,
                    "FLT_MM_HIT",
                    "Micrometeoroid strike — radiator/MLI degradation",
                );
            }
            FaultCommand::PlumbingSegmentLeak(idx) => {
                if let Some(seg) = self.plumbing.segments.get_mut(idx) {
                    seg.leak_rate_kg_s = 0.015;
                    let sid = seg.id.clone();
                    self.log_anomaly(
                        AnomalySeverity::Warning,
                        AnomalyCategory::Fault,
                        "FLT_PIPE_LEAK",
                        format!("Plumbing segment '{sid}' leaking — close valve to isolate"),
                    );
                }
            }
            FaultCommand::DeployableJam(idx) => {
                if let Some(dep) = self.avionics.deployables.get_mut(idx) {
                    dep.stuck = true;
                    dep.deploying = false;
                    let dname = dep.name.clone();
                    self.log_anomaly(
                        AnomalySeverity::Caution,
                        AnomalyCategory::Fault,
                        "FLT_DEP_JAM",
                        format!("Deployable jammed: {dname}"),
                    );
                }
            }
            FaultCommand::ReactionWheelFail(idx) => {
                if let Some(rw) = self.avionics.reaction_wheels.get_mut(idx) {
                    rw.healthy = false;
                    let rid = rw.id.clone();
                    self.log_anomaly(
                        AnomalySeverity::Caution,
                        AnomalyCategory::Fault,
                        "FLT_RW_FAIL",
                        format!("Reaction wheel '{rid}' failed offline"),
                    );
                }
            }
            FaultCommand::ClearAll => {
                for q in &mut self.propulsion.rcs_quad_valves {
                    q.state = ValveState::Open;
                }
                self.propulsion.rcs_quad_stuck_open = [false; 4];
                self.propulsion.lox.prv_fault_stuck_open = false;
                self.propulsion.lch4.prv_fault_stuck_open = false;
                self.propulsion.lox.manual_vent = false;
                self.propulsion.lch4.manual_vent = false;
                self.propulsion.pressurization.regulator_valve.state = ValveState::Open;
                self.plumbing.clear_leaks_and_faults();
                self.eps.battery.strings_active = self.eps.battery.strings_total;
                self.thermal.radiator_damage_frac = 0.0;
                self.comms.hga_gimbal_jammed = false;
                self.sensors.imu.healthy = true;
                self.sensors.star_tracker.healthy = true;
                self.sensors.altimeter_trn.healthy = true;
                for st in &mut self.sensors.star_trackers {
                    st.healthy = true;
                }
                for rf in &mut self.sensors.rangefinders {
                    rf.healthy = true;
                }
                for f in &mut self.avionics.fcc_strings {
                    f.healthy = true;
                    f.watchdog_reboot_timer_s = 0.0;
                }
                for rw in &mut self.avionics.reaction_wheels {
                    rw.healthy = true;
                }
                for d in &mut self.avionics.deployables {
                    d.stuck = false;
                }
                for id in SubsystemId::ALL {
                    if id != SubsystemId::LandingGear {
                        self.health.set(id, SubsystemHealth::Nominal);
                    }
                }
                for e in &mut self.anomalies {
                    if e.category == AnomalyCategory::Fault || e.code == "PRV_VENT" {
                        e.active = false;
                    }
                }
            }
        }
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

#[cfg(test)]
mod tests;
