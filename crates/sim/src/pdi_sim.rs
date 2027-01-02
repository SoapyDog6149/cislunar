//! Closed-loop 6-DOF PDI -> Touchdown -> Post-Landing Rest lunar descent simulation.
//!
//! Uses the real 200 Hz RK4 6-DOF plant (`dynamics::step`), VR900 main engine with Isp
//! propellant depletion, 16-thruster 4-quad RCS + TVC attitude control, real `TerrainEval`
//! heights/slopes at any arbitrary selenographic site (zero pad-specific tuning), and
//! 400 Hz 6-leg `contact::step_200hz_with_400hz_contact` physical settling to rest.

use crate::actuators::{tvc_thrust_body, tvc_torque_body, GimbalAngles};
use crate::attitude_ctrl::{
    allocate_rcs_torque, attitude_torque_cmd, quat_error_body, AttitudeCommand, AttitudeGains,
};
use crate::constants::{
    DOI_TARGET_PE_ALT_M, FOOTPADS_BODY_M, G0_M_S2, MAIN_PROP_INITIAL_KG, MOON_MU_M3_S2,
    MOON_RADIUS_M, MOON_SIDEREAL_RATE_RAD_S, PHYSICS_DT_S, RCS_HE_INITIAL_KG,
    TVC_SERVO_TIME_CONSTANT_S, VR900_ISP_S, VR900_MAX_THRUST_N, VR900_THROTTLE_MAX,
    VR900_THROTTLE_MIN,
};
const RCS_HE_ISP_S: f64 = 165.0;
use crate::contact::{
    default_nova_c_probes, step_200hz_with_400hz_contact, step_200hz_with_400hz_contact_external,
    BoulderCollider, ContactProbe, LanderContactState, LocalSurfaceQuery, RegolithContactParams,
    TerrainEvalEnuSurface,
};
use crate::dynamics::{main_thrust_n, step, step_with_mass_props, ActuatorCommand, Vehicle, VehicleState};
use crate::ephemeris::{lunar_sky, DEFAULT_EPOCH_JD_UTC};
use crate::frames::{
    attitude_from_body_z_x, AngularRate, BodyAttitude, MoonCentered, Position, Vec3, Velocity,
};
use crate::gravity::GravityModel;
use crate::orbit::propagate_kepler;
use crate::aero::{
    fallback_aero_from_collider, step_aerothermal, AeroCoeffs, AeroConfigState, AeroLut,
    AerothermalConfig, AerothermalState,
};
use crate::collider::CraftColliderSpec;
use crate::earth_env::{
    earth_atmo_rel_vel_eci, ecef_to_geodetic, eci_to_ecef, nozzle_thrust_with_backpressure,
    sample_earth_atmosphere, sample_van_allen_belts, step_cislunar_rk4, step_earth_surface_contact,
    sun_pos_eci, AnalyticEarthTerrain, AtmoSample, CislunarState, DebrisPool,
    EarthSurfaceContactState, EarthTerrainProvider, NozzleBackpressureResult, PrimaryBody,
    VanAllenSample,
};
use crate::entry_recovery::{step_entry_recovery, EntryRecoveryState, RecoveryStage};
use crate::systems::{
    LinkState, RealismPreset, VehicleSystemsConfig, VehicleSystemsExtInput, VehicleSystemsInput,
    VehicleSystemsState,
};
use crate::terrain_eval::{TerrainEval, TileHeightProvider};

/// Flight phase of the closed-loop 6-DOF PDI -> Touchdown simulation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PdiPhase {
    Orbit,
    PdiBraking,
    Approach,
    TerminalDescent,
    TouchdownSettle,
    LandedRest,
    Crashed,
}

/// Interactive starting flight situation for arbitrary lunar landing sites.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SimStartSituation {
    /// True Keplerian lunar orbit passing over the target site at perilune.
    Orbit {
        apolune_alt_m: f64,
        perilune_alt_m: f64,
        inclination_deg: f64,
    },
    /// Powered Descent Initiation (~15.25 km periapsis uprange of site).
    Pdi,
    /// High Gate approach (~2.5 km AGL uprange of site).
    HighGate,
    /// Low Gate terminal approach (~500 m AGL uprange of site).
    LowGate,
    /// Terminal hover (~80 m AGL directly over site).
    TerminalHover,
    /// Landed at rest on the local terrain surface at site.
    Landed,
}

impl PdiPhase {
    pub fn as_str(self) -> &'static str {
        match self {
            PdiPhase::Orbit => "ORBIT",
            PdiPhase::PdiBraking => "PDI_BRAKING",
            PdiPhase::Approach => "APPROACH",
            PdiPhase::TerminalDescent => "TERMINAL_DESCENT",
            PdiPhase::TouchdownSettle => "TOUCHDOWN_SETTLE",
            PdiPhase::LandedRest => "LANDED_REST",
            PdiPhase::Crashed => "CRASHED",
        }
    }
}

impl PdiPhase {
    pub fn label(self) -> &'static str {
        match self {
            PdiPhase::Orbit => "orbit",
            PdiPhase::PdiBraking => "pdi_braking",
            PdiPhase::Approach => "approach",
            PdiPhase::TerminalDescent => "terminal",
            PdiPhase::TouchdownSettle => "touchdown",
            PdiPhase::LandedRest => "landed_rest",
            PdiPhase::Crashed => "crashed",
        }
    }
}

/// Live telemetry snapshot produced at every 200 Hz sim tick.
#[derive(Clone, Copy, Debug)]
pub struct PdiTelemetry {
    pub t_s: f64,
    pub phase: PdiPhase,
    /// Altitude above target site reference ground (m).
    pub alt_agl_m: f64,
    /// True height of lowest footpad sole above local `TerrainEval` surface directly beneath lander (m).
    pub hat_m: f64,
    /// Local vertical velocity (m/s, negative = descending).
    pub v_vert_mps: f64,
    /// Local horizontal groundspeed (m/s).
    pub v_horiz_mps: f64,
    /// Horizontal downrange distance to target site (m).
    pub range_to_site_m: f64,
    /// Commanded main-engine throttle [0, 1].
    pub throttle: f64,
    /// Remaining main propellant (kg).
    pub main_prop_kg: f64,
    /// Current tilt from local vertical (deg).
    pub tilt_deg: f64,
    /// Moon-centered inertial position (m).
    pub pos_mci: [f64; 3],
    /// Moon-centered inertial velocity (m/s).
    pub vel_mci: [f64; 3],
    /// Unit quaternion (w, x, y, z) rotating body frame -> MCI frame.
    pub quat_body_to_mci: [f64; 4],
    /// Active RCS thrusters firing count (0..=16).
    pub rcs_firing: usize,
    /// Peak instantaneous footpad normal force on this tick (N).
    pub max_leg_load_n: f64,
    /// Active footpad contact count (0..=6).
    pub footpad_contacts: usize,
}

/// End-of-flight summary report for headless or live Step 10 verification.
#[derive(Clone, Debug)]
pub struct PdiSummary {
    pub site_lat_deg: f64,
    pub site_lon_east_deg: f64,
    pub pdi_alt_m: f64,
    pub pdi_speed_mps: f64,
    pub flight_duration_s: f64,
    pub touchdown_t_s: f64,
    pub prop_used_kg: f64,
    pub prop_remaining_kg: f64,
    pub landing_offset_m: f64,
    pub touchdown_v_vert_mps: f64,
    pub touchdown_v_horiz_mps: f64,
    pub peak_leg_load_n: f64,
    pub peak_leg_loads_n: [f64; 6],
    pub max_tilt_deg: f64,
    pub settled_tilt_deg: f64,
    pub settled_speed_mps: f64,
    pub settled_footpad_clearance_mm: [f64; 6],
    pub any_non_finite: bool,
    pub landed_rest: bool,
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
fn norm3(a: [f64; 3]) -> f64 {
    dot3(a, a).sqrt()
}
fn normalize3(a: [f64; 3]) -> [f64; 3] {
    let n = norm3(a).max(1e-30);
    [a[0] / n, a[1] / n, a[2] / n]
}
fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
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
fn mat3_to_quat(c0: [f64; 3], c1: [f64; 3], c2: [f64; 3]) -> [f64; 4] {
    let m00 = c0[0]; let m01 = c1[0]; let m02 = c2[0];
    let m10 = c0[1]; let m11 = c1[1]; let m12 = c2[1];
    let m20 = c0[2]; let m21 = c1[2]; let m22 = c2[2];
    let tr = m00 + m11 + m22;
    let q = if tr > 0.0 {
        let s = (tr + 1.0).sqrt() * 2.0;
        [0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s]
    } else if m00 > m11 && m00 > m22 {
        let s = (1.0 + m00 - m11 - m22).sqrt() * 2.0;
        [(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s]
    } else if m11 > m22 {
        let s = (1.0 + m11 - m00 - m22).sqrt() * 2.0;
        [(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s]
    } else {
        let s = (1.0 + m22 - m00 - m11).sqrt() * 2.0;
        [(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s]
    };
    let l = (q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]).sqrt().max(1e-30);
    [q[0]/l, q[1]/l, q[2]/l, q[3]/l]
}

fn default_hull_envelope_probes() -> Vec<ContactProbe> {
    let mut out = Vec::with_capacity(8);
    for &z in &[-0.95_f64, 1.95_f64] {
        for &(x, y) in &[(0.82_f64, 0.0_f64), (-0.82, 0.0), (0.0, 0.82), (0.0, -0.82)] {
            out.push(ContactProbe {
                pos_body_m: [x, y, z],
                radius_m: 0.22,
                is_footpad: false,
            });
        }
    }
    out
}

/// Attitude hold target mode for RCAH (Rate Command / Attitude Hold).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum RcahHoldMode {
    #[default]
    Hold,
    Prograde,
    Retrograde,
    Normal,
    AntiNormal,
    RadialOut,
    RadialIn,
    Target,
}

impl RcahHoldMode {
    pub const ALL: [RcahHoldMode; 8] = [
        RcahHoldMode::Hold,
        RcahHoldMode::Prograde,
        RcahHoldMode::Retrograde,
        RcahHoldMode::Normal,
        RcahHoldMode::AntiNormal,
        RcahHoldMode::RadialOut,
        RcahHoldMode::RadialIn,
        RcahHoldMode::Target,
    ];

    pub const fn short_label(self) -> &'static str {
        match self {
            RcahHoldMode::Hold => "HLD",
            RcahHoldMode::Prograde => "PRO",
            RcahHoldMode::Retrograde => "RET",
            RcahHoldMode::Normal => "NRM",
            RcahHoldMode::AntiNormal => "ANM",
            RcahHoldMode::RadialOut => "RD+",
            RcahHoldMode::RadialIn => "RD-",
            RcahHoldMode::Target => "TGT",
        }
    }
}

/// Velocity reference frame for NavBall and RCAH vector holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum VelRefFrame {
    #[default]
    Surface,
    Orbital,
    Target,
}

impl VelRefFrame {
    pub const ALL: [VelRefFrame; 3] = [
        VelRefFrame::Surface,
        VelRefFrame::Orbital,
        VelRefFrame::Target,
    ];

    pub const fn short_label(self) -> &'static str {
        match self {
            VelRefFrame::Surface => "SRF",
            VelRefFrame::Orbital => "ORB",
            VelRefFrame::Target => "TGT",
        }
    }
}

/// Opt-in interactive manual / RCAH flight-control command routed into real 6-DOF physics.
/// When `active == false` (default), the headless autopilot / benchmark path is 100% bit-identical.
#[derive(Clone, Copy, Debug)]
pub struct ManualControlInput {
    /// When true, autopilot guidance is completely disconnected (zero fighting the player).
    pub active: bool,
    /// Rate Command / Attitude Hold: when stick is zero, actively holds attitude / vector target using RCS/TVC.
    pub rcah_enabled: bool,
    /// Enables 16-thruster cold-gas helium RCS firing for attitude torque & translation.
    pub rcs_enabled: bool,
    /// Caps-Lock precision mode (scales stick rate authority to 0.30x).
    pub precision_mode: bool,
    /// Pitch stick command in [-1, 1] (+1 = nose up = -omega_x per pilot.rs).
    pub pitch_cmd: f64,
    /// Yaw stick command in [-1, 1] (+1 = nose starboard = +omega_y per pilot.rs).
    pub yaw_cmd: f64,
    /// Roll stick command in [-1, 1] (+1 = positive right-hand roll = +omega_z per pilot.rs).
    pub roll_cmd: f64,
    /// Body-frame RCS translation command [x_starboard, y_dorsal, z_nose] in [-1, 1].
    pub trans_body: [f64; 3],
    /// Main engine throttle command in [0, 1] (real VR900 thrust & propellant burn).
    pub throttle: f64,
    /// Latched RCAH attitude / vector hold target mode.
    pub rcah_mode: RcahHoldMode,
    /// Reference frame for orbital/surface/target vector holds.
    pub vel_frame: VelRefFrame,
    /// Deadband rate (rad/s) for unpowered RCS hold chatter suppression.
    pub rcs_deadband_rad_s: f64,
}

impl Default for ManualControlInput {
    fn default() -> Self {
        Self {
            active: false,
            rcah_enabled: true,
            rcs_enabled: true,
            precision_mode: false,
            pitch_cmd: 0.0,
            yaw_cmd: 0.0,
            roll_cmd: 0.0,
            trans_body: [0.0; 3],
            throttle: 0.0,
            rcah_mode: RcahHoldMode::Hold,
            vel_frame: VelRefFrame::Surface,
            rcs_deadband_rad_s: 0.006,
        }
    }
}

/// Opt-in Earth-proximity physics state wired into `PdiDescentSim::step_200hz`.
///
/// Default on `PdiDescentSim` is `None`, keeping all existing lunar descent benchmarks
/// 100% bit-exact. When `Some(ep)` with `ep.active == true`, every 200 Hz tick steps:
/// - WGS84 + `J2–J4` Earth–Moon–Sun `f64` n-body dynamics + SOI handover (`earth_env.rs`)
/// - US Standard Atmosphere 1976 + thermosphere (`F10.7`) + rotating wind-relative velocity
/// - Per-craft `AeroLut` lookup or collider fallback (`aero.rs`), Sutton–Graves/radiative heating,
///   optional `Avcoat` pyrolysis/ablation, and RF plasma blackout (`LinkState::PlasmaBlackout`)
/// - Entry bank guidance, apex-cover pyroshock jettison, `2×` drogues, `3×` main chutes (`entry_recovery.rs`)
/// - Sub-stepped (`8×`) Earth ocean buoyancy/slamming vs. solid-land contact (`earth_env.rs`)
/// - 64-slot fixed-capacity zero-alloc `DebrisPool`
/// - Van Allen dipole `L`-shell radiation -> `HardwareGraphState` `TID`/`SET`/`SEL`
/// - Earth IR/albedo radiative heating -> 12-node `ThermalState`
/// - Nozzle ambient backpressure (`P_a = 0` exact in lunar vacuum)
///
/// Zero heap allocations occur inside `step_earth_proximity_200hz`.
#[derive(Clone, Debug)]
pub struct EarthProximitySimState {
    pub active: bool,
    pub cislunar: CislunarState,
    pub aero_lut: Option<AeroLut>,
    pub collider_fallback: CraftColliderSpec,
    pub aero_cfg_state: AeroConfigState,
    pub aerothermal_cfg: AerothermalConfig,
    pub aerothermal: AerothermalState,
    pub recovery: EntryRecoveryState,
    pub debris: DebrisPool,
    pub surface_contact: EarthSurfaceContactState,
    pub surface_contact_active: bool,
    pub last_atmo: AtmoSample,
    pub last_van_allen: VanAllenSample,
    pub last_aero_coeffs: AeroCoeffs,
    pub last_backpressure: NozzleBackpressureResult,
    pub last_earth_ir_albedo_applied: bool,
    pub f107: f64,
    pub trim_alpha_rad: f64,
    pub mass_kg: f64,
    pub s_ref_m2: f64,
    pub char_len_m: f64,
    pub righting_bags_active: bool,
    pub breakup_vel_mps: f64,
    pub terrain_h_m_override: Option<f64>,
    pub terrain_slope_normal_enu: [f64; 3],
    pub engine_throttle_cmd: f64,
    pub last_step_us: f64,
    pub soi_handovers: u32,
    pub breakup_debris_spawned: bool,
}

impl EarthProximitySimState {
    /// Construct an active Earth-proximity physics state for either `apollo_cm_test`
    /// (`has_heatshield = true`) or bus-pure `nova_c` (`has_heatshield = false`),
    /// optionally preloading a baked `AeroLut` and `CraftColliderSpec` once at setup.
    pub fn new(
        cislunar: CislunarState,
        aerothermal_cfg: AerothermalConfig,
        aero_lut: Option<AeroLut>,
        collider_fallback: CraftColliderSpec,
        mass_kg: f64,
    ) -> Self {
        let s_ref_m2 = aero_lut
            .as_ref()
            .map(|l| l.s_ref_m2 as f64)
            .unwrap_or(aerothermal_cfg.tps_area_m2.max(1.0));
        let char_len_m = aero_lut
            .as_ref()
            .map(|l| l.c_ref_m as f64)
            .unwrap_or(if aerothermal_cfg.has_heatshield { 3.93 } else { 2.40 });
        let trim_alpha_rad = if aerothermal_cfg.has_heatshield {
            22.0_f64.to_radians()
        } else {
            0.0
        };
        let aerothermal = AerothermalState::new(&aerothermal_cfg);
        let mut surface_contact = EarthSurfaceContactState::apollo_cm_water(10.0, 0.0, 0.0);
        surface_contact.mass_kg = mass_kg;
        if !aerothermal_cfg.has_heatshield {
            surface_contact.radius_m = 1.25;
            surface_contact.volume_m3 = 4.2;
        }
        Self {
            active: true,
            cislunar,
            aero_lut,
            collider_fallback,
            aero_cfg_state: AeroConfigState::Clean,
            aerothermal_cfg,
            aerothermal,
            recovery: EntryRecoveryState::new(),
            debris: DebrisPool::new(),
            surface_contact,
            surface_contact_active: false,
            last_atmo: AtmoSample::default(),
            last_van_allen: VanAllenSample::default(),
            last_aero_coeffs: AeroCoeffs::default(),
            last_backpressure: NozzleBackpressureResult {
                thrust_n: 0.0,
                isp_eff_s: 0.0,
                pe_over_pa: f64::INFINITY,
                flow_separation_warn: false,
            },
            last_earth_ir_albedo_applied: false,
            f107: 140.0,
            trim_alpha_rad,
            mass_kg,
            s_ref_m2,
            char_len_m,
            righting_bags_active: false,
            breakup_vel_mps: 18.0,
            terrain_h_m_override: None,
            terrain_slope_normal_enu: [0.0, 0.0, 1.0],
            engine_throttle_cmd: 0.0,
            last_step_us: 0.0,
            soi_handovers: 0,
            breakup_debris_spawned: false,
        }
    }
}

/// Closed-loop 6-DOF PDI -> Touchdown -> Post-Landing Rest simulator.
pub struct PdiDescentSim<P: TileHeightProvider> {
    pub site_lat_deg: f64,
    pub site_lon_east_deg: f64,
    pub site_dir: [f64; 3],
    pub site_east: [f64; 3],
    pub site_north: [f64; 3],
    pub site_ground_h_m: f64,
    pub site_surface_mci: [f64; 3],
    pub q_enu_to_mci: [f64; 4],

    pub vehicle: Vehicle,
    pub gravity: GravityModel,
    pub gains: AttitudeGains,
    pub state: VehicleState,
    pub phase: PdiPhase,

    // Touchdown contact solver state (active in TouchdownSettle & LandedRest)
    pub contact_state: Option<LanderContactState>,
    pub contact_probes: Vec<ContactProbe>,
    pub contact_params: RegolithContactParams,
    pub boulders: Vec<BoulderCollider>,
    pub terrain_eval: TerrainEval<P>,

    // Summary accumulators
    pub pdi_alt_m: f64,
    pub pdi_speed_mps: f64,
    pub touchdown_t_s: Option<f64>,
    pub touchdown_v_vert_mps: f64,
    pub touchdown_v_horiz_mps: f64,
    pub peak_leg_load_n: f64,
    pub peak_leg_loads_n: [f64; 6],
    pub max_tilt_deg: f64,
    pub calm_ticks: usize,
    pub settle_ticks: usize,
    pub tick_counter: usize,
    pub cached_ground_h_m: f64,
    pub any_non_finite: bool,
    pub last_telem: PdiTelemetry,
    manual_input: ManualControlInput,
    last_rcs_mask: u16,
    last_gimbal_rad: (f64, f64),
    epoch_jd_utc: f64,
    rcah_q_hold: Option<BodyAttitude>,
    rcah_int_err: [f64; 3],
    rcah_prev_key: (RcahHoldMode, VelRefFrame, bool),
    manual_gimbal_state: GimbalAngles,
    /// Opt-in spacecraft systems graph (`None` preserves bit-identical legacy benchmarks).
    systems: Option<VehicleSystemsState>,
    /// Opt-in Phase 14b Earth-proximity / TLI / TEI / entry / recovery physics state.
    /// Default `None` so all lunar runs remain 100% bit-exact.
    pub earth_proximity: Option<EarthProximitySimState>,
    last_systems_step_ms: f64,
    last_parasitic_force_body_n: [f64; 3],
    last_parasitic_torque_body_nm: [f64; 3],
    base_footpad_z_m: [f64; 6],
    prev_omega_body: [f64; 3],
    pub crash_field: Option<crate::crash::CrashDebrisField>,
    pub craft_debris_groups: Vec<crate::craft::DebrisGroupDef>,
    pub impact_limits: crate::crash::ImpactLimits,
    contact_lat_deg: f64,
    contact_lon_east_deg: f64,
    contact_origin_mci: [f64; 3],
    contact_east: [f64; 3],
    contact_north: [f64; 3],
    contact_up: [f64; 3],
    q_contact_enu_to_mci: [f64; 4],
    hull_probes: Vec<ContactProbe>,
}

impl<P: TileHeightProvider> PdiDescentSim<P> {
    /// Initialize Nova-C at real Powered Descent Initiation (PDI: 15.25 km periapsis altitude,
    /// ~1,692 m/s orbital braking velocity uprange of any arbitrary lunar coordinate).
    pub fn new(
        site_lat_deg: f64,
        site_lon_east_deg: f64,
        terrain_eval: TerrainEval<P>,
        boulders: Vec<BoulderCollider>,
    ) -> Self {
        let lat = site_lat_deg.to_radians();
        let lon = site_lon_east_deg.to_radians();
        let site_dir = [lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()];
        let e_raw = [-site_dir[2], 0.0, site_dir[0]];
        let site_east = if norm3(e_raw) < 1e-8 {
            [1.0, 0.0, 0.0]
        } else {
            normalize3(e_raw)
        };
        let site_north = normalize3(cross3(site_dir, site_east));
        let site_ground_h_m = terrain_eval.eval_height_only_m(site_dir).0 as f64;
        let r_site = MOON_RADIUS_M + site_ground_h_m;
        let site_surface_mci = [site_dir[0] * r_site, site_dir[1] * r_site, site_dir[2] * r_site];
        // ENU (+X=east, +Y=north, +Z=up) -> MCI quaternion
        let q_enu_to_mci = mat3_to_quat(site_east, site_north, site_dir);

        // True PDI orbital state at 15.25 km periapsis of 100 km x 15.25 km transfer ellipse:
        // v_pe = sqrt(mu * (2/r_pe - 2/(r_ap + r_pe))) ≈ 1692.4 m/s.
        let r_pe = MOON_RADIUS_M + site_ground_h_m + DOI_TARGET_PE_ALT_M;
        let r_ap = MOON_RADIUS_M + 100_000.0;
        let v_pe = (MOON_MU_M3_S2 * (2.0 / r_pe - 2.0 / (r_ap + r_pe))).sqrt();

        // Place PDI uprange along -site_east at the physical braking arc (~505 km downrange)
        // so closed-loop braking guidance arrives cleanly at the High Gate above (site_lat, site_lon).
        let uprange_m = 635_000.0_f64;
        let theta = uprange_m / r_pe;
        let pos_dir = normalize3([
            site_dir[0] * theta.cos() - site_east[0] * theta.sin(),
            site_dir[1] * theta.cos() - site_east[1] * theta.sin(),
            site_dir[2] * theta.cos() - site_east[2] * theta.sin(),
        ]);
        // Forward velocity tangent toward site (+east rotated by -theta)
        let vel_dir = normalize3([
            site_east[0] * theta.cos() + site_dir[0] * theta.sin(),
            site_east[1] * theta.cos() + site_dir[1] * theta.sin(),
            site_east[2] * theta.cos() + site_dir[2] * theta.sin(),
        ]);
        let pos_mci = Vec3::new(pos_dir[0] * r_pe, pos_dir[1] * r_pe, pos_dir[2] * r_pe);
        let vel_mci = Vec3::new(vel_dir[0] * v_pe, vel_dir[1] * v_pe, vel_dir[2] * v_pe);
        // Retrograde initial attitude (+z_body = -vel_dir)
        let att0 = attitude_from_body_z_x(
            Vec3::new(-vel_dir[0], -vel_dir[1], -vel_dir[2]),
            Vec3::new(site_north[0], site_north[1], site_north[2]),
        );

        let state = VehicleState {
            t_s: 0.0,
            position_mci: Position(pos_mci),
            velocity_mci: Velocity(vel_mci),
            attitude: att0,
            omega_body: AngularRate(Vec3::ZERO),
            main_prop_kg: MAIN_PROP_INITIAL_KG,
            he_kg: RCS_HE_INITIAL_KG,
        };

        let vehicle = Vehicle::default();
        let gains = AttitudeGains {
            k_att: 0.60,
            k_rate: 1200.0,
            w_max: 0.14,
        };

        let init_telem = PdiTelemetry {
            t_s: 0.0,
            phase: PdiPhase::PdiBraking,
            alt_agl_m: DOI_TARGET_PE_ALT_M,
            hat_m: DOI_TARGET_PE_ALT_M,
            v_vert_mps: 0.0,
            v_horiz_mps: v_pe,
            range_to_site_m: uprange_m,
            throttle: 1.0,
            main_prop_kg: MAIN_PROP_INITIAL_KG,
            tilt_deg: 90.0,
            pos_mci: [pos_mci.x, pos_mci.y, pos_mci.z],
            vel_mci: [vel_mci.x, vel_mci.y, vel_mci.z],
            quat_body_to_mci: [att0.w, att0.x, att0.y, att0.z],
            rcs_firing: 0,
            max_leg_load_n: 0.0,
            footpad_contacts: 0,
        };

        Self {
            site_lat_deg,
            site_lon_east_deg,
            site_dir,
            site_east,
            site_north,
            site_ground_h_m,
            site_surface_mci,
            q_enu_to_mci,
            vehicle,
            gravity: GravityModel::point_mass(),
            gains,
            state,
            phase: PdiPhase::PdiBraking,
            contact_state: None,
            contact_probes: default_nova_c_probes(),
            contact_params: RegolithContactParams::default(),
            boulders,
            terrain_eval,
            pdi_alt_m: DOI_TARGET_PE_ALT_M,
            pdi_speed_mps: v_pe,
            touchdown_t_s: None,
            touchdown_v_vert_mps: 0.0,
            touchdown_v_horiz_mps: 0.0,
            peak_leg_load_n: 0.0,
            peak_leg_loads_n: [0.0; 6],
            max_tilt_deg: 0.0,
            calm_ticks: 0,
            settle_ticks: 0,
            tick_counter: 0,
            cached_ground_h_m: site_ground_h_m,
            any_non_finite: false,
            last_telem: init_telem,
            manual_input: ManualControlInput::default(),
            last_rcs_mask: 0,
            last_gimbal_rad: (0.0, 0.0),
            epoch_jd_utc: DEFAULT_EPOCH_JD_UTC,
            rcah_q_hold: None,
            rcah_int_err: [0.0; 3],
            rcah_prev_key: (RcahHoldMode::Hold, VelRefFrame::Surface, true),
            manual_gimbal_state: GimbalAngles::default(),
            systems: None,
            earth_proximity: None,
            last_systems_step_ms: 0.0,
            last_parasitic_force_body_n: [0.0; 3],
            last_parasitic_torque_body_nm: [0.0; 3],
            base_footpad_z_m: [
                FOOTPADS_BODY_M[0][2],
                FOOTPADS_BODY_M[1][2],
                FOOTPADS_BODY_M[2][2],
                FOOTPADS_BODY_M[3][2],
                FOOTPADS_BODY_M[4][2],
                FOOTPADS_BODY_M[5][2],
            ],
            prev_omega_body: [0.0; 3],
            crash_field: None,
            craft_debris_groups: Vec::new(),
            impact_limits: crate::crash::ImpactLimits::default(),
            contact_lat_deg: site_lat_deg,
            contact_lon_east_deg: site_lon_east_deg,
            contact_origin_mci: site_surface_mci,
            contact_east: site_east,
            contact_north: site_north,
            contact_up: site_dir,
            q_contact_enu_to_mci: q_enu_to_mci,
            hull_probes: default_hull_envelope_probes(),
        }
    }

    /// Initialize Nova-C at an arbitrary lunar coordinate and starting situation
    /// (true Keplerian Orbit, PDI, High Gate, Low Gate, Terminal Hover, or Landed).
    /// Keeps `PdiDescentSim::new()` bit-identical for headless autopilot benchmarks.
    pub fn new_with_situation(
        site_lat_deg: f64,
        site_lon_east_deg: f64,
        situation: SimStartSituation,
        terrain_eval: TerrainEval<P>,
        boulders: Vec<BoulderCollider>,
    ) -> Self {
        let mut sim = Self::new(site_lat_deg, site_lon_east_deg, terrain_eval, boulders);
        let (pos_mci, vel_mci, att, phase, throttle, range_m, alt_agl_m, v_vert, v_horiz, tilt_deg) =
            match situation {
                SimStartSituation::Pdi => return sim,
                SimStartSituation::Orbit {
                    apolune_alt_m,
                    perilune_alt_m,
                    inclination_deg,
                } => {
                    let pe_alt = perilune_alt_m.min(apolune_alt_m).max(5_000.0);
                    let ap_alt = apolune_alt_m.max(perilune_alt_m).max(pe_alt);
                    let r_pe = MOON_RADIUS_M + pe_alt;
                    let r_ap = MOON_RADIUS_M + ap_alt;
                    let v_pe = (MOON_MU_M3_S2 * (2.0 / r_pe - 2.0 / (r_ap + r_pe))).sqrt();
                    let pos_mci = Vec3::new(
                        sim.site_dir[0] * r_pe,
                        sim.site_dir[1] * r_pe,
                        sim.site_dir[2] * r_pe,
                    );
                    let lat_rad = site_lat_deg.to_radians();
                    let inc_rad = inclination_deg.clamp(0.0, 180.0).to_radians();
                    let cos_lat = lat_rad.cos().abs().max(1e-4);
                    let cos_az = (inc_rad.cos() / cos_lat).clamp(-1.0, 1.0);
                    let sin_az = (1.0 - cos_az * cos_az).max(0.0).sqrt();
                    let vel_dir = normalize3([
                        sim.site_east[0] * cos_az + sim.site_north[0] * sin_az,
                        sim.site_east[1] * cos_az + sim.site_north[1] * sin_az,
                        sim.site_east[2] * cos_az + sim.site_north[2] * sin_az,
                    ]);
                    let vel_mci = Vec3::new(vel_dir[0] * v_pe, vel_dir[1] * v_pe, vel_dir[2] * v_pe);
                    // Right-side-up orbital attitude: +z_body = -vel_dir (retrograde), +y_body = +site_dir (sky on top!).
                    let x_orb = normalize3(cross3(sim.site_dir, [-vel_dir[0], -vel_dir[1], -vel_dir[2]]));
                    let att = attitude_from_body_z_x(
                        Vec3::new(-vel_dir[0], -vel_dir[1], -vel_dir[2]),
                        Vec3::new(x_orb[0], x_orb[1], x_orb[2]),
                    );
                    (pos_mci, vel_mci, att, PdiPhase::Orbit, 0.0, 0.0, pe_alt - sim.site_ground_h_m, 0.0, v_pe, 90.0)
                }
                SimStartSituation::HighGate => {
                    let alt_m = 2_500.0;
                    let uprange_m = 6_500.0;
                    let r = MOON_RADIUS_M + sim.site_ground_h_m + alt_m;
                    let theta = uprange_m / r;
                    let pos_dir = normalize3([
                        sim.site_dir[0] * theta.cos() - sim.site_east[0] * theta.sin(),
                        sim.site_dir[1] * theta.cos() - sim.site_east[1] * theta.sin(),
                        sim.site_dir[2] * theta.cos() - sim.site_east[2] * theta.sin(),
                    ]);
                    let east_dir = normalize3([
                        sim.site_east[0] * theta.cos() + sim.site_dir[0] * theta.sin(),
                        sim.site_east[1] * theta.cos() + sim.site_dir[1] * theta.sin(),
                        sim.site_east[2] * theta.cos() + sim.site_dir[2] * theta.sin(),
                    ]);
                    let v_h = 145.0;
                    let v_v = -22.0;
                    let pos_mci = Vec3::new(pos_dir[0] * r, pos_dir[1] * r, pos_dir[2] * r);
                    let vel_mci = Vec3::new(
                        east_dir[0] * v_h + pos_dir[0] * v_v,
                        east_dir[1] * v_h + pos_dir[1] * v_v,
                        east_dir[2] * v_h + pos_dir[2] * v_v,
                    );
                    let z_b = normalize3([
                        pos_dir[0] * 0.72 - east_dir[0] * 0.69,
                        pos_dir[1] * 0.72 - east_dir[1] * 0.69,
                        pos_dir[2] * 0.72 - east_dir[2] * 0.69,
                    ]);
                    let att = attitude_from_body_z_x(
                        Vec3::new(z_b[0], z_b[1], z_b[2]),
                        Vec3::new(sim.site_north[0], sim.site_north[1], sim.site_north[2]),
                    );
                    (pos_mci, vel_mci, att, PdiPhase::Approach, 0.0, uprange_m, alt_m, v_v, v_h, 44.0)
                }
                SimStartSituation::LowGate => {
                    let alt_m = 500.0;
                    let uprange_m = 1_200.0;
                    let r = MOON_RADIUS_M + sim.site_ground_h_m + alt_m;
                    let theta = uprange_m / r;
                    let pos_dir = normalize3([
                        sim.site_dir[0] * theta.cos() - sim.site_east[0] * theta.sin(),
                        sim.site_dir[1] * theta.cos() - sim.site_east[1] * theta.sin(),
                        sim.site_dir[2] * theta.cos() - sim.site_east[2] * theta.sin(),
                    ]);
                    let east_dir = normalize3([
                        sim.site_east[0] * theta.cos() + sim.site_dir[0] * theta.sin(),
                        sim.site_east[1] * theta.cos() + sim.site_dir[1] * theta.sin(),
                        sim.site_east[2] * theta.cos() + sim.site_dir[2] * theta.sin(),
                    ]);
                    let v_h = 38.0;
                    let v_v = -14.0;
                    let pos_mci = Vec3::new(pos_dir[0] * r, pos_dir[1] * r, pos_dir[2] * r);
                    let vel_mci = Vec3::new(
                        east_dir[0] * v_h + pos_dir[0] * v_v,
                        east_dir[1] * v_h + pos_dir[1] * v_v,
                        east_dir[2] * v_h + pos_dir[2] * v_v,
                    );
                    let z_b = normalize3([
                        pos_dir[0] * 0.90 - east_dir[0] * 0.43,
                        pos_dir[1] * 0.90 - east_dir[1] * 0.43,
                        pos_dir[2] * 0.90 - east_dir[2] * 0.43,
                    ]);
                    let att = attitude_from_body_z_x(
                        Vec3::new(z_b[0], z_b[1], z_b[2]),
                        Vec3::new(sim.site_north[0], sim.site_north[1], sim.site_north[2]),
                    );
                    (pos_mci, vel_mci, att, PdiPhase::TerminalDescent, 0.0, uprange_m, alt_m, v_v, v_h, 25.0)
                }
                SimStartSituation::TerminalHover => {
                    let alt_m = 80.0;
                    let r = MOON_RADIUS_M + sim.site_ground_h_m + alt_m;
                    let pos_mci = Vec3::new(sim.site_dir[0] * r, sim.site_dir[1] * r, sim.site_dir[2] * r);
                    let v_v = -2.5;
                    let vel_mci = Vec3::new(sim.site_dir[0] * v_v, sim.site_dir[1] * v_v, sim.site_dir[2] * v_v);
                    let att = attitude_from_body_z_x(
                        Vec3::new(sim.site_dir[0], sim.site_dir[1], sim.site_dir[2]),
                        Vec3::new(sim.site_east[0], sim.site_east[1], sim.site_east[2]),
                    );
                    (pos_mci, vel_mci, att, PdiPhase::TerminalDescent, 0.0, 0.0, alt_m, v_v, 0.0, 0.0)
                }
                SimStartSituation::Landed => {
                    let pad_clearance_m = 0.05;
                    let r = MOON_RADIUS_M + sim.site_ground_h_m + pad_clearance_m;
                    let pos_mci = Vec3::new(sim.site_dir[0] * r, sim.site_dir[1] * r, sim.site_dir[2] * r);
                    let att = attitude_from_body_z_x(
                        Vec3::new(sim.site_dir[0], sim.site_dir[1], sim.site_dir[2]),
                        Vec3::new(sim.site_east[0], sim.site_east[1], sim.site_east[2]),
                    );
                    (pos_mci, Vec3::ZERO, att, PdiPhase::LandedRest, 0.0, 0.0, pad_clearance_m, 0.0, 0.0, 0.0)
                }
            };

        sim.state.position_mci = Position(pos_mci);
        sim.state.velocity_mci = Velocity(vel_mci);
        sim.state.attitude = att;
        sim.state.omega_body = AngularRate(Vec3::ZERO);
        sim.phase = phase;
        let hat_m = match situation {
            SimStartSituation::Orbit { perilune_alt_m, apolune_alt_m, .. } => {
                perilune_alt_m.min(apolune_alt_m).max(5_000.0) - sim.site_ground_h_m
            }
            _ => alt_agl_m,
        };
        sim.last_telem = PdiTelemetry {
            t_s: 0.0,
            phase,
            alt_agl_m,
            hat_m: hat_m.max(0.0),
            v_vert_mps: v_vert,
            v_horiz_mps: v_horiz,
            range_to_site_m: range_m,
            throttle,
            main_prop_kg: sim.state.main_prop_kg,
            tilt_deg,
            pos_mci: [pos_mci.x, pos_mci.y, pos_mci.z],
            vel_mci: [vel_mci.x, vel_mci.y, vel_mci.z],
            quat_body_to_mci: [att.w, att.x, att.y, att.z],
            rcs_firing: 0,
            max_leg_load_n: 0.0,
            footpad_contacts: if phase == PdiPhase::LandedRest { 6 } else { 0 },
        };
        sim
    }

    /// Advance the closed-loop 6-DOF physics by one 200 Hz tick (`dt = 5 ms`).
    pub fn step_200hz(&mut self) -> PdiTelemetry {
        if self
            .earth_proximity
            .as_ref()
            .is_some_and(|ep| ep.active)
        {
            return self.step_earth_proximity_200hz();
        }
        match self.phase {
            PdiPhase::Orbit
            | PdiPhase::PdiBraking
            | PdiPhase::Approach
            | PdiPhase::TerminalDescent => self.step_flight_200hz(),
            PdiPhase::TouchdownSettle | PdiPhase::LandedRest => self.step_contact_200hz(),
            PdiPhase::Crashed => self.step_crashed_200hz(),
        }
    }

    /// Enable opt-in Earth-proximity physics (`earth_env`, `aero`, `entry_recovery`, `DebrisPool`,
    /// Van Allen radiation, Earth IR/albedo, nozzle backpressure, and ocean/land contact).
    /// Leaving `earth_proximity == None` preserves 100% bit-exact lunar benchmarks.
    pub fn enable_earth_proximity(&mut self, state: EarthProximitySimState) {
        self.epoch_jd_utc = state.cislunar.jd_utc - state.cislunar.t_s / 86_400.0;
        self.state.t_s = state.cislunar.t_s;
        self.earth_proximity = Some(state);
    }

    /// Convenience setup helper that loads `aero_lut.toml` (if present) and `collider.toml`
    /// once from a `CraftPackage` before entering the zero-alloc 200 Hz loop.
    pub fn enable_earth_proximity_from_craft(
        &mut self,
        cislunar: CislunarState,
        pkg: &crate::craft::CraftPackage,
        aerothermal_cfg: AerothermalConfig,
    ) {
        let lut_path = pkg.dir.join("aero_lut.toml");
        let aero_lut = std::fs::read_to_string(&lut_path)
            .ok()
            .and_then(|raw| toml::from_str::<AeroLut>(&raw).ok());
        let mass_kg = self
            .systems
            .as_ref()
            .map(|s| s.mass_ledger.total_wet_kg)
            .unwrap_or_else(|| {
                if aerothermal_cfg.has_heatshield {
                    5_560.0
                } else {
                    1_908.0
                }
            });
        let st = EarthProximitySimState::new(
            cislunar,
            aerothermal_cfg,
            aero_lut,
            pkg.collider.clone(),
            mass_kg,
        );
        self.enable_earth_proximity(st);
    }

    pub fn earth_proximity(&self) -> Option<&EarthProximitySimState> {
        self.earth_proximity.as_ref()
    }

    pub fn earth_proximity_mut(&mut self) -> Option<&mut EarthProximitySimState> {
        self.earth_proximity.as_mut()
    }

    /// Zero-allocation 200 Hz Earth-proximity physics step wired directly into `step_200hz`.
    fn step_earth_proximity_200hz(&mut self) -> PdiTelemetry {
        let t0 = std::time::Instant::now();
        let dt = PHYSICS_DT_S;
        let throttle_cmd = if self.manual_input.active {
            self.manual_input.throttle.clamp(0.0, 1.0)
        } else {
            self.earth_proximity
                .as_ref()
                .map(|ep| ep.engine_throttle_cmd.clamp(0.0, 1.0))
                .unwrap_or(0.0)
        };

        let ep = self
            .earth_proximity
            .as_mut()
            .expect("earth_proximity checked Some");

        let (r_eci, v_eci) = ep.cislunar.pos_vel_eci();
        let r_ecef = eci_to_ecef(r_eci, ep.cislunar.jd_utc);
        let (lat_rad, lon_rad, alt_m) = ecef_to_geodetic(r_ecef);
        let terrain_h_m = ep
            .terrain_h_m_override
            .unwrap_or_else(|| AnalyticEarthTerrain.height_m(lat_rad, lon_rad));
        let surface_z_m = terrain_h_m.max(0.0);
        let alt_agl_m = (alt_m - surface_z_m).max(0.0);

        let r_norm = norm3(r_eci).max(1.0);
        let r_hat = [r_eci[0] / r_norm, r_eci[1] / r_norm, r_eci[2] / r_norm];
        let v_rel = earth_atmo_rel_vel_eci(r_eci, v_eci);
        let speed = norm3(v_rel);
        let v_vert = dot3(v_rel, r_hat);
        let v_horiz_vec = [
            v_rel[0] - r_hat[0] * v_vert,
            v_rel[1] - r_hat[1] * v_vert,
            v_rel[2] - r_hat[2] * v_vert,
        ];
        let v_horiz = norm3(v_horiz_vec);

        // 1. US Standard Atmosphere 1976 + thermosphere (zero in lunar SOI / > 1,000 km)
        let in_earth_atmo = ep.cislunar.primary == PrimaryBody::Earth && alt_m < 1_000_000.0;
        let atmo = if in_earth_atmo {
            sample_earth_atmosphere(alt_m.max(0.0), speed, ep.char_len_m, ep.f107)
        } else {
            AtmoSample {
                alt_m,
                rho_kg_m3: 0.0,
                pressure_pa: 0.0,
                temp_k: 2.7,
                speed_of_sound_mps: 300.0,
                mean_free_path_m: 1e12,
                mach: 0.0,
                q_dyn_pa: 0.0,
                knudsen: 1e12,
            }
        };
        ep.last_atmo = atmo;

        // 2. Van Allen radiation belts (dipole L-shell -> HardwareGraphState TID/SET/SEL)
        let va = sample_van_allen_belts(r_ecef);
        ep.last_van_allen = va;

        // 3. Per-craft aerodynamics (`AeroLut` or on-the-spot collider fallback)
        let coeffs = if in_earth_atmo && atmo.rho_kg_m3 > 0.0 {
            if let Some(ref lut) = ep.aero_lut {
                lut.lookup_with_knudsen(ep.aero_cfg_state, &atmo, ep.trim_alpha_rad, 0.0)
            } else {
                fallback_aero_from_collider(
                    &ep.collider_fallback,
                    atmo.mach,
                    ep.trim_alpha_rad,
                    0.0,
                    atmo.knudsen,
                )
            }
        } else {
            AeroCoeffs::default()
        };
        ep.last_aero_coeffs = coeffs;

        // 4. Aerothermal heating, optional Avcoat ablation, and RF plasma blackout
        step_aerothermal(&ep.aerothermal_cfg, &mut ep.aerothermal, &atmo, speed, dt);

        // Unshielded vehicle structural/thermal breakup spawns pooled zero-alloc fragments
        if !ep.aerothermal_cfg.has_heatshield
            && ep.aerothermal.structural_failed
            && !ep.breakup_debris_spawned
        {
            ep.breakup_debris_spawned = true;
            for k in 0..8usize {
                let ang = (k as f64) * core::f64::consts::TAU / 8.0;
                let dv = [14.0 * ang.cos(), 14.0 * ang.sin(), 6.0 * ((k % 3) as f64 - 1.0)];
                ep.debris.spawn(
                    200 + k as u16,
                    r_eci,
                    [v_eci[0] + dv[0], v_eci[1] + dv[1], v_eci[2] + dv[2]],
                    18.0 + (k as f64) * 3.5,
                    0.32,
                    1.25,
                    ep.aerothermal.skin_temp_k.max(1_150.0),
                    45.0,
                    true,
                );
            }
        }

        // Effective mass reduced by ablated TPS mass
        let ablated_kg =
            (ep.aerothermal_cfg.ablator_initial_kg - ep.aerothermal.ablator_remaining_kg).max(0.0);
        let mass_now = (ep.mass_kg - ablated_kg).max(250.0);

        // 5. Entry recovery state machine (bank modulation, apex-cover pyroshock, drogues, mains)
        let f_drag_body = atmo.q_dyn_pa * ep.s_ref_m2 * coeffs.cd;
        let f_lift_body = atmo.q_dyn_pa * ep.s_ref_m2 * coeffs.cl;
        let aero_g = (f_drag_body * f_drag_body + f_lift_body * f_lift_body).sqrt()
            / (mass_now * G0_M_S2);
        let fpa_rad = (v_vert / speed.max(1e-6)).clamp(-1.0, 1.0).asin();
        let (chute_drag_n, bank_lift_cos) =
            if ep.aerothermal_cfg.has_heatshield && in_earth_atmo && !ep.surface_contact_active {
                let res = step_entry_recovery(
                    &mut ep.recovery,
                    &atmo,
                    fpa_rad,
                    aero_g,
                    mass_now,
                    r_eci,
                    v_eci,
                    &mut ep.debris,
                    ep.cislunar.t_s,
                    dt,
                );
                if ep.recovery.apex_cover_jettisoned {
                    ep.aero_cfg_state = AeroConfigState::ApexOff;
                }
                res
            } else {
                (0.0, 1.0)
            };

        // 6. Nozzle ambient backpressure (strictly P_a = 0.0 in lunar vacuum)
        let p_ambient_pa = if in_earth_atmo { atmo.pressure_pa } else { 0.0 };
        let bp = if let Some(ref sys) = self.systems {
            let f_vac = sys.propulsion.main_max_thrust_n.max(VR900_MAX_THRUST_N);
            sys.propulsion
                .vr900_thrust_with_ambient_pressure(f_vac, VR900_ISP_S, p_ambient_pa)
        } else {
            nozzle_thrust_with_backpressure(
                VR900_MAX_THRUST_N,
                VR900_ISP_S,
                p_ambient_pa,
                core::f64::consts::PI * 0.208 * 0.208,
                2_200.0,
            )
        };
        ep.last_backpressure = bp;

        // 7. Couple Van Allen radiation, Earth IR/albedo, and RF plasma blackout into VehicleSystemsState
        ep.last_earth_ir_albedo_applied = false;
        if let Some(ref mut sys) = self.systems {
            sys.hardware.apply_van_allen_radiation(va, dt);
            if ep.cislunar.primary == PrimaryBody::Earth && alt_m < 100_000_000.0 {
                let r_sun = sun_pos_eci(ep.cislunar.jd_utc);
                let sun_n = norm3(r_sun).max(1.0);
                let sun_cos = dot3(r_hat, [r_sun[0] / sun_n, r_sun[1] / sun_n, r_sun[2] / sun_n]);
                sys.thermal.apply_earth_ir_albedo_flux(alt_m, sun_cos, dt);
                ep.last_earth_ir_albedo_applied = true;
            }
            if ep.aerothermal.plasma_blackout {
                sys.comms.link_state = LinkState::PlasmaBlackout;
            } else if sys.comms.link_state == LinkState::PlasmaBlackout {
                sys.comms.link_state = LinkState::OmniLock;
            }
        }

        // 8. Step fixed-capacity zero-alloc debris pool
        if ep.debris.active_count() > 0 {
            ep.debris.step_earth_eci(dt);
        }

        // 9. Advance flight RK4 OR sub-stepped Earth ocean/land surface contact
        let mut out_alt_agl = alt_agl_m;
        let mut out_v_vert = v_vert;
        let mut out_v_horiz = v_horiz;
        let out_tilt_deg;
        let mut out_max_load_n = 0.0;
        let mut out_contacts = 0usize;

        if ep.cislunar.primary == PrimaryBody::Earth
            && (ep.surface_contact_active || alt_agl_m <= 10.0)
        {
            if !ep.surface_contact_active {
                ep.surface_contact_active = true;
                ep.surface_contact.pos_enu_m = [0.0, 0.0, alt_m];
                ep.surface_contact.vel_enu_mps = [v_horiz, 0.0, v_vert];
                ep.surface_contact.mass_kg = mass_now;
            }
            step_earth_surface_contact(
                &mut ep.surface_contact,
                terrain_h_m,
                lat_rad,
                ep.terrain_slope_normal_enu,
                ep.righting_bags_active,
                dt,
                ep.breakup_vel_mps,
            );
            if ep.surface_contact.on_ocean {
                ep.recovery.stage = RecoveryStage::Splashdown;
                out_contacts = 1;
            } else if ep.surface_contact.on_land {
                out_contacts = 1;
            }
            ep.cislunar.t_s += dt;
            ep.cislunar.jd_utc += dt / 86_400.0;
            out_alt_agl = (ep.surface_contact.pos_enu_m[2] - surface_z_m).max(0.0);
            out_v_vert = ep.surface_contact.vel_enu_mps[2];
            out_v_horiz = (ep.surface_contact.vel_enu_mps[0].powi(2)
                + ep.surface_contact.vel_enu_mps[1].powi(2))
            .sqrt();
            out_tilt_deg = ep.surface_contact.tilt_deg();
            out_max_load_n = ep.surface_contact.peak_impact_g * mass_now * G0_M_S2;
            self.phase = if ep.surface_contact.crush_or_breakup {
                PdiPhase::Crashed
            } else if ep.surface_contact.on_ocean || ep.surface_contact.on_land {
                PdiPhase::LandedRest
            } else {
                PdiPhase::TerminalDescent
            };
        } else {
            let mut accel_ext = [0.0; 3];
            if in_earth_atmo && speed > 1e-3 {
                let inv_v = 1.0 / speed;
                let v_hat = [v_rel[0] * inv_v, v_rel[1] * inv_v, v_rel[2] * inv_v];
                let a_drag = (f_drag_body + chute_drag_n) / mass_now;
                accel_ext[0] -= a_drag * v_hat[0];
                accel_ext[1] -= a_drag * v_hat[1];
                accel_ext[2] -= a_drag * v_hat[2];

                // Lifting direction lies in vertical plane perpendicular to v_rel, rolled by bank angle
                let rv = dot3(r_hat, v_hat);
                let l_raw = [
                    r_hat[0] - rv * v_hat[0],
                    r_hat[1] - rv * v_hat[1],
                    r_hat[2] - rv * v_hat[2],
                ];
                let l_n = norm3(l_raw);
                if l_n > 1e-6 && f_lift_body.abs() > 0.0 {
                    let a_lift = (f_lift_body * bank_lift_cos) / mass_now;
                    accel_ext[0] += a_lift * (l_raw[0] / l_n);
                    accel_ext[1] += a_lift * (l_raw[1] / l_n);
                    accel_ext[2] += a_lift * (l_raw[2] / l_n);
                }
            }
            if throttle_cmd > 1e-4 && bp.thrust_n > 0.0 {
                let v_mag = norm3(ep.cislunar.vel_mps).max(1e-6);
                let a_thr = (throttle_cmd * bp.thrust_n) / mass_now;
                accel_ext[0] += a_thr * (ep.cislunar.vel_mps[0] / v_mag);
                accel_ext[1] += a_thr * (ep.cislunar.vel_mps[1] / v_mag);
                accel_ext[2] += a_thr * (ep.cislunar.vel_mps[2] / v_mag);
            }
            if step_cislunar_rk4(&mut ep.cislunar, dt, accel_ext).is_some() {
                ep.soi_handovers += 1;
            }
            out_tilt_deg = ep.recovery.bank_angle_rad.abs().to_degrees();
            self.phase = if ep.aerothermal.structural_failed {
                PdiPhase::Crashed
            } else if ep.cislunar.primary == PrimaryBody::Earth && alt_m <= 140_000.0 {
                PdiPhase::TerminalDescent
            } else {
                PdiPhase::Orbit
            };
        }

        let pos = ep.cislunar.pos_m;
        let vel = ep.cislunar.vel_mps;
        if !(pos[0].is_finite()
            && pos[1].is_finite()
            && pos[2].is_finite()
            && vel[0].is_finite()
            && vel[1].is_finite()
            && vel[2].is_finite())
        {
            self.any_non_finite = true;
        }
        ep.last_step_us = t0.elapsed().as_secs_f64() * 1e6;

        self.state.t_s = ep.cislunar.t_s;
        self.state.position_mci = Position(Vec3::new(pos[0], pos[1], pos[2]));
        self.state.velocity_mci = Velocity(Vec3::new(vel[0], vel[1], vel[2]));
        let q = self.state.attitude;
        let telem = PdiTelemetry {
            t_s: self.state.t_s,
            phase: self.phase,
            alt_agl_m: out_alt_agl,
            hat_m: out_alt_agl,
            v_vert_mps: out_v_vert,
            v_horiz_mps: out_v_horiz,
            range_to_site_m: 0.0,
            throttle: throttle_cmd,
            main_prop_kg: self.state.main_prop_kg,
            tilt_deg: out_tilt_deg,
            pos_mci: pos,
            vel_mci: vel,
            quat_body_to_mci: [q.w, q.x, q.y, q.z],
            rcs_firing: 0,
            max_leg_load_n: out_max_load_n,
            footpad_contacts: out_contacts,
        };
        self.last_telem = telem;
        telem
    }

    /// Configure opt-in manual / RCAH flight-control inputs (real 6-DOF physics).
    pub fn set_manual_control(&mut self, input: ManualControlInput) {
        self.manual_input = input;
    }

    pub fn manual_control(&self) -> ManualControlInput {
        self.manual_input
    }

    pub fn disengage_manual_control(&mut self) {
        self.manual_input.active = false;
    }

    /// Enable the opt-in spacecraft systems graph (cryogenics, pressurization, EPS, thermal, comms, wear).
    /// Legacy headless benchmarks leave this disabled (`None`) for bit-identical parity.
    pub fn enable_vehicle_systems(&mut self, cfg: VehicleSystemsConfig) {
        let mut sys = VehicleSystemsState::new(cfg);
        sys.last_jd_utc = self.current_jd_utc();
        self.state.main_prop_kg = sys.mass_ledger.main_prop_total_kg();
        self.state.he_kg = sys.mass_ledger.he_and_rcs_total_kg();
        self.systems = Some(sys);
        self.last_systems_step_ms = 0.0;
        self.last_parasitic_force_body_n = [0.0; 3];
        self.last_parasitic_torque_body_nm = [0.0; 3];
    }

    /// Configure vehicle geometry, RCS, TVC, contact probes, and full systems graph from a `CraftPackage`.
    pub fn enable_craft_package(
        &mut self,
        pkg: &crate::craft::CraftPackage,
        preset: RealismPreset,
        start_chilled: bool,
        start_settled: bool,
    ) {
        self.vehicle.rcs = pkg.to_rcs_layout();
        self.vehicle.tvc = pkg.to_tvc_geometry();
        self.contact_probes = pkg.to_contact_probes();
        for i in 0..6 {
            self.base_footpad_z_m[i] = pkg
                .systems
                .landing_legs
                .get(i)
                .map(|l| l.footpad_body_m[2])
                .unwrap_or(FOOTPADS_BODY_M[i][2]);
        }
        let mut sys = VehicleSystemsState::from_craft_package(pkg, preset, start_chilled, start_settled);
        sys.last_jd_utc = self.current_jd_utc();
        self.state.main_prop_kg = sys.mass_ledger.main_prop_total_kg();
        self.state.he_kg = sys.mass_ledger.he_and_rcs_total_kg();
        self.systems = Some(sys);
        self.craft_debris_groups = pkg.manifest.debris_groups.clone();
        self.last_systems_step_ms = 0.0;
        self.last_parasitic_force_body_n = [0.0; 3];
        self.last_parasitic_torque_body_nm = [0.0; 3];
        self.prev_omega_body = [0.0; 3];
    }

    pub fn set_systems_realism(&mut self, preset: RealismPreset) {
        if let Some(ref mut sys) = self.systems {
            sys.config.preset = preset;
        }
    }

    pub fn vehicle_systems(&self) -> Option<&VehicleSystemsState> {
        self.systems.as_ref()
    }

    pub fn vehicle_systems_mut(&mut self) -> Option<&mut VehicleSystemsState> {
        self.systems.as_mut()
    }

    pub fn last_systems_step_ms(&self) -> f64 {
        self.last_systems_step_ms
    }

    /// Set the mission UTC epoch (Julian date) used by the ephemeris sun/terminator model.
    pub fn set_epoch_jd_utc(&mut self, jd_utc: f64) {
        self.epoch_jd_utc = jd_utc;
    }

    /// Current simulated UTC Julian date (`epoch_jd_utc + t_s / 86400`).
    pub fn current_jd_utc(&self) -> f64 {
        self.epoch_jd_utc + self.state.t_s / 86_400.0
    }

    /// Unit vector toward the Sun in the Moon body-fixed render/MCI frame at the current epoch.
    pub fn current_sun_dir(&self) -> [f64; 3] {
        lunar_sky(self.current_jd_utc()).sun_dir
    }

    /// Reference velocity vector in MCI/Moon-fixed frame for `Surface`, `Orbital`, or `Target` frames.
    /// Note: `PdiDescentSim`'s `position_mci`/`velocity_mci` are Moon-fixed (terrain & rest state use `r_hat`
    /// directly), so `Surface`/`Target` is `[v.x, v.y, v.z]` and `Orbital` adds sidereal `ω_moon × r`.
    pub fn reference_velocity_mci(&self, frame: VelRefFrame) -> [f64; 3] {
        let r = self.state.position_mci.0;
        let v = self.state.velocity_mci.0;
        match frame {
            VelRefFrame::Surface | VelRefFrame::Target => [v.x, v.y, v.z],
            VelRefFrame::Orbital => {
                // Moon rotates from +X (lon 0) toward +Z (lon 90E) about +Y (north).
                let v_rot = [
                    -MOON_SIDEREAL_RATE_RAD_S * r.z,
                    0.0,
                    MOON_SIDEREAL_RATE_RAD_S * r.x,
                ];
                [v.x + v_rot[0], v.y + v_rot[1], v.z + v_rot[2]]
            }
        }
    }

    /// Recompute `last_telem` immediately from `self.state` and `self.terrain_eval`.
    pub fn sync_telemetry_from_state(&mut self) {
        let r = self.state.position_mci.0;
        let v = self.state.velocity_mci.0;
        let r_norm = r.norm().max(1.0);
        let r_hat = [r.x / r_norm, r.y / r_norm, r.z / r_norm];
        let local_g = self.terrain_eval.eval_height_only_m(r_hat).0 as f64;
        self.cached_ground_h_m = local_g;
        let hat_m = (r_norm - (MOON_RADIUS_M + local_g) - 2.08).max(0.0);
        let alt_agl_m = (r_norm - (MOON_RADIUS_M + self.site_ground_h_m) - 2.08).max(0.0);
        let v_vert = r_hat[0] * v.x + r_hat[1] * v.y + r_hat[2] * v.z;
        let v_horiz = norm3([
            v.x - r_hat[0] * v_vert,
            v.y - r_hat[1] * v_vert,
            v.z - r_hat[2] * v_vert,
        ]);
        let cos_ang = dot3(r_hat, self.site_dir).clamp(-1.0, 1.0);
        let range_m = cos_ang.acos() * MOON_RADIUS_M;
        let bz_mci = self.state.attitude.rotate(Vec3::new(0.0, 0.0, 1.0));
        let tilt_deg = (bz_mci.x * r_hat[0] + bz_mci.y * r_hat[1] + bz_mci.z * r_hat[2])
            .clamp(-1.0, 1.0)
            .acos()
            .to_degrees();
        let q = self.state.attitude;
        self.last_telem = PdiTelemetry {
            t_s: self.state.t_s,
            phase: self.phase,
            alt_agl_m,
            hat_m,
            v_vert_mps: v_vert,
            v_horiz_mps: v_horiz,
            range_to_site_m: range_m,
            throttle: self.last_telem.throttle,
            main_prop_kg: self.state.main_prop_kg,
            tilt_deg,
            pos_mci: [r.x, r.y, r.z],
            vel_mci: [v.x, v.y, v.z],
            quat_body_to_mci: [q.w, q.x, q.y, q.z],
            rcs_firing: self.last_rcs_mask.count_ones() as usize,
            max_leg_load_n: self.last_telem.max_leg_load_n,
            footpad_contacts: self.last_telem.footpad_contacts,
        };
    }

    /// Analytic on-rails two-body Keplerian propagation for high orbital coast warp (up to 1000x).
    /// Updates position, velocity, elapsed sim time, and cached telemetry without firing thrusters.
    pub fn advance_on_rails_s(&mut self, dt_s: f64) -> PdiTelemetry {
        let r0 = [
            self.state.position_mci.0.x,
            self.state.position_mci.0.y,
            self.state.position_mci.0.z,
        ];
        let v0 = [
            self.state.velocity_mci.0.x,
            self.state.velocity_mci.0.y,
            self.state.velocity_mci.0.z,
        ];
        let (r1, v1) = propagate_kepler(r0, v0, dt_s, MOON_MU_M3_S2);
        self.state.position_mci = Position(Vec3::new(r1[0], r1[1], r1[2]));
        self.state.velocity_mci = Velocity(Vec3::new(v1[0], v1[1], v1[2]));
        // Phase 9: Persistent torque-free rigid-body rotation during high on-rails warp (5x..1000x).
        // Conserves angular momentum L = I*omega and rotational kinetic energy across arbitrary warp.
        let inertia_diag = self
            .systems
            .as_ref()
            .map(|sys| sys.mass_ledger.inertia_diag)
            .unwrap_or_else(|| {
                let mp = crate::dynamics::mass_properties(self.state.main_prop_kg, self.state.he_kg);
                [mp.inertia.ixx, mp.inertia.iyy, mp.inertia.izz]
            });
        let (q1, w1) = crate::dynamics::propagate_torque_free_rotation(
            self.state.attitude,
            self.state.omega_body.0,
            inertia_diag,
            dt_s,
        );
        self.state.attitude = q1;
        self.state.omega_body = AngularRate(w1);
        self.state.t_s += dt_s;
        self.last_rcs_mask = 0;
        self.last_gimbal_rad = (0.0, 0.0);
        self.manual_gimbal_state = GimbalAngles::default();

        let r_norm = norm3(r1).max(1.0);
        let r_hat = [r1[0] / r_norm, r1[1] / r_norm, r1[2] / r_norm];
        let local_g = self.terrain_eval.eval_height_only_m(r_hat).0 as f64;
        self.cached_ground_h_m = local_g;
        let hat_m = (r_norm - (MOON_RADIUS_M + local_g) - 2.08).max(0.0);
        let alt_agl_m = (r_norm - (MOON_RADIUS_M + self.site_ground_h_m) - 2.08).max(0.0);
        let v_vert = dot3(r_hat, v1);
        let v_horiz = norm3([
            v1[0] - r_hat[0] * v_vert,
            v1[1] - r_hat[1] * v_vert,
            v1[2] - r_hat[2] * v_vert,
        ]);
        let cos_ang = dot3(r_hat, self.site_dir).clamp(-1.0, 1.0);
        let range_m = cos_ang.acos() * MOON_RADIUS_M;
        let bz_mci = self.state.attitude.rotate(Vec3::new(0.0, 0.0, 1.0));
        let tilt_deg = (bz_mci.x * r_hat[0] + bz_mci.y * r_hat[1] + bz_mci.z * r_hat[2])
            .clamp(-1.0, 1.0)
            .acos()
            .to_degrees();
        let q = self.state.attitude;

        if self.systems.is_some() && dt_s > 0.0 {
            let jd_utc = self.current_jd_utc();
            let sun_dir_mci = lunar_sky(jd_utc).sun_dir;
            let t0 = std::time::Instant::now();
            let sys = self.systems.as_mut().expect("systems checked Some");
            let out = sys.step_with_ext(
                dt_s,
                &VehicleSystemsInput {
                    jd_utc,
                    pos_mci: r1,
                    sun_dir_mci,
                    quat_body_to_mci: [q.w, q.x, q.y, q.z],
                    omega_body: [w1.x, w1.y, w1.z],
                    alt_agl_m: hat_m,
                    axial_accel_m_s2: 0.0,
                    main_throttle: 0.0,
                    gimbal_activity: 0.0,
                    active_rcs_mask: 0,
                    settling_rcs_active: false,
                    footpad_normal_forces_n: [0.0; 6],
                },
                &VehicleSystemsExtInput {
                    alpha_body: [0.0; 3],
                    terrain_ground_h_m: local_g,
                    landed_contacts: 0,
                    rw_torque_req_body_nm: [0.0; 3],
                    sim_phase_tag: Some(self.phase.label()),
                },
            );
            self.last_systems_step_ms = t0.elapsed().as_secs_f64() * 1000.0;
            self.last_parasitic_force_body_n = out.parasitic_force_body_n;
            self.last_parasitic_torque_body_nm = out.parasitic_torque_body_nm;
            self.state.main_prop_kg = sys.mass_ledger.main_prop_total_kg();
            self.state.he_kg = sys.mass_ledger.he_and_rcs_total_kg();
        }

        let telem = PdiTelemetry {
            t_s: self.state.t_s,
            phase: self.phase,
            alt_agl_m,
            hat_m,
            v_vert_mps: v_vert,
            v_horiz_mps: v_horiz,
            range_to_site_m: range_m,
            throttle: 0.0,
            main_prop_kg: self.state.main_prop_kg,
            tilt_deg,
            pos_mci: r1,
            vel_mci: v1,
            quat_body_to_mci: [q.w, q.x, q.y, q.z],
            rcs_firing: 0,
            max_leg_load_n: 0.0,
            footpad_contacts: 0,
        };
        self.last_telem = telem;
        telem
    }

    pub fn last_rcs_mask(&self) -> u16 {
        self.last_rcs_mask
    }

    pub fn last_gimbal_rad(&self) -> (f64, f64) {
        self.last_gimbal_rad
    }

    pub fn state_omega_body(&self) -> [f64; 3] {
        [
            self.state.omega_body.0.x,
            self.state.omega_body.0.y,
            self.state.omega_body.0.z,
        ]
    }

    pub fn state_rcs_prop_kg(&self) -> f64 {
        self.systems
            .as_ref()
            .map(|s| s.propulsion.rcs_prop_kg)
            .unwrap_or(self.state.he_kg)
    }

    pub fn state_mass_kg(&self) -> f64 {
        self.systems
            .as_ref()
            .map(|s| s.mass_ledger.total_wet_kg)
            .unwrap_or_else(|| self.state.mass_properties().mass_kg)
    }

    /// Advance by `dt_s` seconds of simulation time (in exact 200 Hz fixed steps).
    pub fn advance_sim_s(&mut self, dt_s: f64) -> PdiTelemetry {
        let n = (dt_s / PHYSICS_DT_S).round().max(1.0) as usize;
        let mut t = self.last_telem;
        for _ in 0..n {
            t = self.step_200hz();
            if self.phase == PdiPhase::LandedRest && !self.manual_input.active {
                break;
            }
        }
        t
    }

    /// Minimum-rotation target quaternion aligning current body `+z_B` with `dir_mci`.
    fn min_roll_target_quat(&self, q_now: BodyAttitude, dir_mci: [f64; 3]) -> BodyAttitude {
        let z_cur = q_now.rotate(Vec3::new(0.0, 0.0, 1.0));
        let z_tgt = normalize3(dir_mci);
        let d = (z_cur.x * z_tgt[0] + z_cur.y * z_tgt[1] + z_cur.z * z_tgt[2]).clamp(-1.0, 1.0);
        let qd = if d > 0.999_999_5 {
            [1.0, 0.0, 0.0, 0.0]
        } else if d < -0.999_999_5 {
            let x_cur = q_now.rotate(Vec3::new(1.0, 0.0, 0.0));
            let ax = normalize3([x_cur.x, x_cur.y, x_cur.z]);
            [0.0, ax[0], ax[1], ax[2]]
        } else {
            let ax = cross3([z_cur.x, z_cur.y, z_cur.z], z_tgt);
            let w = 1.0 + d;
            let n = (w * w + ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]).sqrt().max(1e-30);
            [w / n, ax[0] / n, ax[1] / n, ax[2] / n]
        };
        let qt = quat_mul(qd, [q_now.w, q_now.x, q_now.y, q_now.z]);
        BodyAttitude::from_components(qt[0], qt[1], qt[2], qt[3]).unwrap_or(q_now)
    }

    /// Compute real 16-thruster RCS throttles, 16-bit firing mask, and TVC gimbal angles
    /// for manual / gain-scheduled RCAH inputs, including vector hold modes and servo lag.
    fn compute_manual_actuators(
        &mut self,
        q_now: BodyAttitude,
        omega_body: [f64; 3],
        throttle: f64,
    ) -> (Vec<f64>, u16, GimbalAngles) {
        let inp = self.manual_input;
        let mp = self
            .systems
            .as_ref()
            .map(|s| s.mass_ledger.to_mass_properties())
            .unwrap_or_else(|| self.state.mass_properties());
        let scale = if inp.precision_mode { 0.30 } else { 1.0 };

        // Reset integrator and re-latch attitude target whenever mode/frame/enable changes.
        let key = (inp.rcah_mode, inp.vel_frame, inp.rcah_enabled);
        if key != self.rcah_prev_key {
            self.rcah_int_err = [0.0; 3];
            self.rcah_q_hold = if inp.rcah_enabled && inp.rcah_mode == RcahHoldMode::Hold {
                Some(q_now)
            } else {
                None
            };
            self.rcah_prev_key = key;
        }

        // True plant thrust (respecting VR900 40% minimum floor when firing).
        let blackout_realistic = self
            .systems
            .as_ref()
            .is_some_and(|s| matches!(s.config.preset, RealismPreset::Realistic) && s.eps.bus_blackout);
        let main_avail = !blackout_realistic
            && self
                .systems
                .as_ref()
                .map(|s| s.propulsion.usable_main_prop_kg(s.config.preset) > 0.01)
                .unwrap_or(self.state.main_prop_kg > 0.01);
        let thrust_n = if main_avail && throttle > 0.0 {
            main_thrust_n(throttle)
        } else {
            0.0
        };
        let max_g = 5.5_f64.to_radians();
        let lever_z = self.vehicle.tvc.lever_arm_from_cg(mp.cg_body).0.z; // negative (~-1.64..-1.20 m)
        let lever_abs = lever_z.abs().max(0.5);

        // Live control authority per body axis.
        let rcs_prop = self
            .systems
            .as_ref()
            .map(|s| s.propulsion.rcs_prop_kg)
            .unwrap_or(self.state.he_kg);
        let rcs_avail = !blackout_realistic && inp.rcs_enabled && rcs_prop > 1e-4;
        let mut tau_rcs_dyn = [0.0_f64; 3];
        if rcs_avail {
            let mut pos_sum = [0.0_f64; 3];
            let mut neg_sum = [0.0_f64; 3];
            for t in &self.vehicle.rcs.thrusters {
                let r = [
                    t.position_body.0.x - mp.cg_body.0.x,
                    t.position_body.0.y - mp.cg_body.0.y,
                    t.position_body.0.z - mp.cg_body.0.z,
                ];
                let f = [
                    t.thrust_direction_body.x * t.max_thrust_n,
                    t.thrust_direction_body.y * t.max_thrust_n,
                    t.thrust_direction_body.z * t.max_thrust_n,
                ];
                let tau = cross3(r, f);
                for k in 0..3 {
                    if tau[k] > 0.0 {
                        pos_sum[k] += tau[k];
                    } else {
                        neg_sum[k] += -tau[k];
                    }
                }
            }
            for k in 0..3 {
                tau_rcs_dyn[k] = pos_sum[k].min(neg_sum[k]).max(0.0);
            }
        }
        let tau_tvc_xy: f64 = if thrust_n > 0.0 {
            thrust_n * lever_abs * max_g.sin()
        } else {
            0.0
        };
        let inertia = [mp.inertia.ixx, mp.inertia.iyy, mp.inertia.izz];
        let tau_avail = [
            (tau_rcs_dyn[0] + tau_tvc_xy).max(1e-6),
            (tau_rcs_dyn[1] + tau_tvc_xy).max(1e-6),
            tau_rcs_dyn[2].max(1e-6),
        ];

        // Gain-schedule natural frequency and critical damping (zeta = 0.95) from live authority.
        let tvc_active = thrust_n > 0.0;
        let zeta = 0.95_f64;
        let mut wn = [0.0_f64; 3];
        let mut kd = [0.0_f64; 3];
        let mut kp = [0.0_f64; 3];
        let mut ki = [0.0_f64; 3];
        for i in 0..3 {
            let alpha_max = tau_avail[i] / inertia[i].max(1.0);
            let cap: f64 = if i < 2 && tvc_active { 1.25 } else { 1.40 };
            wn[i] = cap.min(0.85 * (alpha_max * 2.5).sqrt().max(0.45));
            kd[i] = 2.0 * zeta * wn[i] * inertia[i];
            kp[i] = wn[i] * wn[i] * inertia[i];
            ki[i] = if tvc_active {
                0.0
            } else {
                0.10 * wn[i] * kp[i]
            };
        }

        // Pilot channel mapping (pilot.rs): pitch -> -omega_x, yaw -> +omega_y, roll -> +omega_z.
        let max_rate = 0.55 * scale;
        let stick_rate = [
            -inp.pitch_cmd.clamp(-1.0, 1.0) * max_rate,
            inp.yaw_cmd.clamp(-1.0, 1.0) * max_rate,
            inp.roll_cmd.clamp(-1.0, 1.0) * max_rate,
        ];
        let stick_norm = inp.pitch_cmd.abs() + inp.yaw_cmd.abs() + inp.roll_cmd.abs();
        let stick_active = stick_norm > 0.02;

        let mut tau_cmd = [0.0_f64; 3];
        if stick_active {
            self.rcah_q_hold = None;
            self.rcah_int_err = [0.0; 3];
            for i in 0..3 {
                let err_w = stick_rate[i] - omega_body[i];
                tau_cmd[i] = if inp.rcah_enabled {
                    (kd[i] * err_w).clamp(-tau_avail[i], tau_avail[i])
                } else {
                    (stick_rate[i] * inertia[i] * 3.0).clamp(-tau_avail[i], tau_avail[i])
                };
            }
        } else if inp.rcah_enabled {
            let q_target = match inp.rcah_mode {
                RcahHoldMode::Hold => *self.rcah_q_hold.get_or_insert(q_now),
                mode => {
                    let r = [
                        self.state.position_mci.0.x,
                        self.state.position_mci.0.y,
                        self.state.position_mci.0.z,
                    ];
                    let v_ref = self.reference_velocity_mci(inp.vel_frame);
                    let v_mag = norm3(v_ref);
                    let d_opt = match mode {
                        RcahHoldMode::Prograde if v_mag >= 0.5 => Some(normalize3(v_ref)),
                        RcahHoldMode::Retrograde if v_mag >= 0.5 => {
                            Some(normalize3([-v_ref[0], -v_ref[1], -v_ref[2]]))
                        }
                        RcahHoldMode::Normal if v_mag >= 0.5 => {
                            let h = cross3(r, v_ref);
                            if norm3(h) > 1e-3 {
                                Some(normalize3(h))
                            } else {
                                None
                            }
                        }
                        RcahHoldMode::AntiNormal if v_mag >= 0.5 => {
                            let h = cross3(r, v_ref);
                            if norm3(h) > 1e-3 {
                                Some(normalize3([-h[0], -h[1], -h[2]]))
                            } else {
                                None
                            }
                        }
                        RcahHoldMode::RadialOut => Some(normalize3(r)),
                        RcahHoldMode::RadialIn => Some(normalize3([-r[0], -r[1], -r[2]])),
                        RcahHoldMode::Target => {
                            let to_tgt = [
                                self.site_surface_mci[0] - r[0],
                                self.site_surface_mci[1] - r[1],
                                self.site_surface_mci[2] - r[2],
                            ];
                            if norm3(to_tgt) > 1.0 {
                                Some(normalize3(to_tgt))
                            } else {
                                None
                            }
                        }
                        _ => None,
                    };
                    if let Some(d_tgt) = d_opt {
                        let qt = self.min_roll_target_quat(q_now, d_tgt);
                        self.rcah_q_hold = Some(qt);
                        qt
                    } else {
                        *self.rcah_q_hold.get_or_insert(q_now)
                    }
                }
            };

            let qe = quat_error_body(q_now, q_target);
            // Multiply vector part by 2 to recover small-angle rotation vector (rad);
            // use exact axis-angle magnitude so large slews (90..180 deg) don't under-report.
            let qv_norm = (qe.x * qe.x + qe.y * qe.y + qe.z * qe.z).sqrt().min(1.0);
            let qw_abs = (1.0 - qv_norm * qv_norm).max(0.0).sqrt();
            let ang = 2.0 * qv_norm.atan2(qw_abs);
            let e_att = if qv_norm > 1e-9 {
                let s = ang / qv_norm;
                [qe.x * s, qe.y * s, qe.z * s]
            } else {
                [0.0; 3]
            };
            let w_norm = norm3(omega_body);
            let db = inp.rcs_deadband_rad_s.clamp(0.0, 0.05);
            let in_deadband = !tvc_active && ang < 0.0015 && w_norm < db;
            let w_slew_max = if tvc_active { 0.40 } else { 0.35 };
            for i in 0..3 {
                if in_deadband {
                    tau_cmd[i] = 0.0;
                    continue;
                }
                let alpha_max = tau_avail[i] / inertia[i].max(1.0);
                // Critically damped cascade: outer angle rate kp, inner rate gain kv = 4.2 * kp
                // (zeta = sqrt(kv / (4*kp)) = 1.025 -> zero overshoot, fast monotonic decay).
                let decel_frac = if tvc_active { 0.65 } else { 0.90 };
                let w_stop = (2.0 * alpha_max * decel_frac * e_att[i].abs()).sqrt();
                let kp_tvc = (1.15_f64).min(2.2 * alpha_max.sqrt().max(0.45));
                let w_pd = if tvc_active {
                    kp_tvc * e_att[i].abs()
                } else {
                    2.5 * e_att[i].abs()
                };
                let w_mag = w_pd.min(w_stop).min(w_slew_max);
                let w_des = w_mag.copysign(e_att[i]);
                let k_rate_eff = if tvc_active {
                    4.2 * kp_tvc * inertia[i]
                } else {
                    // Stiff enough to saturate RCS cleanly during slews, smooth inside capture.
                    (tau_avail[i] / 0.012).max(kd[i])
                };
                let tau_raw = k_rate_eff * (w_des - omega_body[i]) + ki[i] * self.rcah_int_err[i];
                if e_att[i].abs() < 0.08 && tau_raw.abs() < 0.80 * tau_avail[i] {
                    self.rcah_int_err[i] =
                        (self.rcah_int_err[i] + e_att[i] * PHYSICS_DT_S).clamp(-0.08, 0.08);
                } else if e_att[i].abs() >= 0.08 {
                    self.rcah_int_err[i] *= 0.90;
                }
                tau_cmd[i] = (k_rate_eff * (w_des - omega_body[i]) + ki[i] * self.rcah_int_err[i])
                    .clamp(-tau_avail[i], tau_avail[i]);
            }
        } else {
            self.rcah_q_hold = None;
            self.rcah_int_err = [0.0; 3];
        }

        // Split torque allocation (avoid double-commanding RCS + TVC on pitch/yaw).
        let (tau_tvc_req, tau_rcs_req) = if tvc_active {
            let tx_tvc = tau_cmd[0].clamp(-tau_tvc_xy, tau_tvc_xy);
            let ty_tvc = tau_cmd[1].clamp(-tau_tvc_xy, tau_tvc_xy);
            let tx_res = tau_cmd[0] - tx_tvc;
            let ty_res = tau_cmd[1] - ty_tvc;
            (
                [tx_tvc, ty_tvc],
                Vec3::new(tx_res, ty_res, tau_cmd[2]),
            )
        } else {
            ([0.0, 0.0], Vec3::new(tau_cmd[0], tau_cmd[1], tau_cmd[2]))
        };

        let mut rcs_throttle = vec![0.0_f64; self.vehicle.rcs.thrusters.len()];
        if rcs_avail {
            let rot_rcs = allocate_rcs_torque(&self.vehicle.rcs, tau_rcs_req, mp.cg_body);
            for (i, &v) in rot_rcs.iter().enumerate() {
                if i < rcs_throttle.len() {
                    rcs_throttle[i] = v;
                }
            }
            // Add translation thruster allocation along body [x, y, z] (including +Z/-Z outward-only nozzles).
            let tx = inp.trans_body[0].clamp(-1.0, 1.0) * scale;
            let ty = inp.trans_body[1].clamp(-1.0, 1.0) * scale;
            let tz = inp.trans_body[2].clamp(-1.0, 1.0) * scale;
            if tx.abs() > 1e-3 || ty.abs() > 1e-3 || tz.abs() > 1e-3 {
                for (i, t) in self.vehicle.rcs.thrusters.iter().enumerate() {
                    let align = t.thrust_direction_body.x * tx
                        + t.thrust_direction_body.y * ty
                        + t.thrust_direction_body.z * tz;
                    if align > 0.1 {
                        rcs_throttle[i] = (rcs_throttle[i] + align).clamp(0.0, 1.0);
                    }
                }
            }
        }
        let mut mask = 0u16;
        for (i, &u) in rcs_throttle.iter().enumerate() {
            if u > 0.01 {
                mask |= 1u16 << i;
            }
        }

        // Exact sign-consistent inversion of actuators::tvc_torque_body:
        //   tau_x = +lever_z * T * sin(delta_y)
        //   tau_y = +lever_z * T * sin(delta_p) * cos(delta_y)
        // where lever_z = pivot_z - cg_z < 0.
        let target_gimbal = if tvc_active {
            let sin_max = max_g.sin();
            let dy_cmd = (tau_tvc_req[0] / (lever_z * thrust_n))
                .clamp(-sin_max, sin_max)
                .asin();
            let dp_cmd = (tau_tvc_req[1] / (lever_z * thrust_n * dy_cmd.cos().max(0.5)))
                .clamp(-sin_max, sin_max)
                .asin();
            GimbalAngles {
                delta_p_rad: dp_cmd,
                delta_y_rad: dy_cmd,
            }
        } else {
            GimbalAngles::default()
        };

        // 1st-order TVC servo lag (45 ms) + 30 deg/s slew limit in manual mode.
        let alpha_lag = (PHYSICS_DT_S / TVC_SERVO_TIME_CONSTANT_S.max(PHYSICS_DT_S)).clamp(0.0, 1.0);
        let max_slew = 30.0_f64.to_radians() * PHYSICS_DT_S;
        let step_axis = |cur: f64, tgt: f64| -> f64 {
            let d = ((tgt - cur) * alpha_lag).clamp(-max_slew, max_slew);
            (cur + d).clamp(-max_g, max_g)
        };
        self.manual_gimbal_state = GimbalAngles {
            delta_p_rad: step_axis(self.manual_gimbal_state.delta_p_rad, target_gimbal.delta_p_rad),
            delta_y_rad: step_axis(self.manual_gimbal_state.delta_y_rad, target_gimbal.delta_y_rad),
        };
        (rcs_throttle, mask, self.manual_gimbal_state)
    }

    fn step_flight_200hz(&mut self) -> PdiTelemetry {
        let r = self.state.position_mci.0;
        let v = self.state.velocity_mci.0;
        let r_norm = r.norm().max(1.0);
        let r_hat = [r.x / r_norm, r.y / r_norm, r.z / r_norm];
        let alt_agl_m = (r_norm - (MOON_RADIUS_M + self.site_ground_h_m) - 2.08).max(0.0);
        if alt_agl_m < 600.0 || self.tick_counter % 20 == 0 {
            self.cached_ground_h_m = self.terrain_eval.eval_height_only_m(r_hat).0 as f64;
        }
        self.tick_counter += 1;
        let local_ground_h = self.cached_ground_h_m;
        // Lowest footpad sole is at body z = -1.92 m - 0.16 m radius = -2.08 m from CoM
        let com_alt_local = r_norm - (MOON_RADIUS_M + local_ground_h);
        let hat_m = (com_alt_local - 2.08).max(0.0);

        // Local vertical & horizontal velocity
        let v_vert = r_hat[0] * v.x + r_hat[1] * v.y + r_hat[2] * v.z;
        let v_horiz_vec = [
            v.x - r_hat[0] * v_vert,
            v.y - r_hat[1] * v_vert,
            v.z - r_hat[2] * v_vert,
        ];
        let v_horiz = norm3(v_horiz_vec);

        // Great-circle range & unit tangent direction toward target site
        let cos_ang = dot3(r_hat, self.site_dir).clamp(-1.0, 1.0);
        let range_m = cos_ang.acos() * MOON_RADIUS_M;
        let to_site_raw = [
            self.site_dir[0] - r_hat[0] * cos_ang,
            self.site_dir[1] - r_hat[1] * cos_ang,
            self.site_dir[2] - r_hat[2] * cos_ang,
        ];
        let to_site_hat = if norm3(to_site_raw) > 1e-9 {
            normalize3(to_site_raw)
        } else {
            self.site_east
        };

        // Phase transitions
        if self.phase == PdiPhase::PdiBraking && ((range_m < 3_500.0 && v_horiz < 55.0) || v_horiz < 28.0) {
            self.phase = PdiPhase::Approach;
        }
        if self.phase == PdiPhase::Approach && (hat_m < 110.0 || (hat_m < 150.0 && range_m < 100.0 && v_horiz < 10.0)) {
            self.phase = PdiPhase::TerminalDescent;
        }

        // Opt-in real 6-DOF manual / RCAH flight path (autopilot completely disconnected).
        if self.manual_input.active {
            let throttle_cmd = self.manual_input.throttle.clamp(0.0, 1.0);
            let omega = self.state_omega_body();
            let q_now = self.state.attitude;
            let (mut rcs_throttle, mut rcs_mask, gimbal) =
                self.compute_manual_actuators(q_now, omega, throttle_cmd);
            let mut throttle = if self.state.main_prop_kg > 0.01 {
                throttle_cmd
            } else {
                0.0
            };

            if self.systems.is_some() {
                let jd_utc = self.current_jd_utc();
                let sun_dir_mci = lunar_sky(jd_utc).sun_dir;
                let max_f: Vec<f64> = self
                    .vehicle
                    .rcs
                    .thrusters
                    .iter()
                    .map(|t| t.max_thrust_n)
                    .collect();
                let prev_gimbal = self.last_gimbal_rad;
                let gimbal_activity = ((gimbal.delta_p_rad - prev_gimbal.0).abs()
                    + (gimbal.delta_y_rad - prev_gimbal.1).abs())
                    / PHYSICS_DT_S;
                let prev_f_ext = self.last_parasitic_force_body_n;
                let prev_tau_ext = self.last_parasitic_torque_body_nm;

                let t0 = std::time::Instant::now();
                let sys = self.systems.as_mut().expect("systems checked Some");
                let preset = sys.config.preset;
                let blackout = sys.eps.bus_blackout;
                let chamber_t = sys.thermal.temp_k(crate::systems::ThermalNodeId::Vr900Chamber);
                let mp = sys.mass_ledger.to_mass_properties();

                let (filt_mask, _rcs_f_sum, pulses) = sys.propulsion.filter_and_consume_rcs(
                    &mut rcs_throttle,
                    &max_f,
                    PHYSICS_DT_S,
                    preset,
                    blackout,
                );
                sys.health.wear.rcs_pulses += pulses;
                rcs_mask = filt_mask;

                let burn = sys.propulsion.consume_main_engine(
                    throttle_cmd,
                    PHYSICS_DT_S,
                    preset,
                    chamber_t,
                    blackout,
                );
                if burn.ignition_event {
                    sys.health.wear.engine_ignitions += 1;
                }
                throttle = burn.actual_throttle;
                let eff_thrust = burn.actual_throttle * sys.propulsion.main_max_thrust_n;
                let f_main_v = tvc_thrust_body(eff_thrust, gimbal);
                let r_gimbal_v = self.vehicle.tvc.lever_arm_from_cg(mp.cg_body);
                let tau_main_v = tvc_torque_body(r_gimbal_v, f_main_v);
                let axial_accel = (eff_thrust / mp.mass_kg.max(1.0)).max(0.0);
                sys.recompute_mass_ledger();
                let mp_dyn = sys.mass_ledger.to_mass_properties();
                let sys_elapsed_pre = t0.elapsed();

                let cmd = ActuatorCommand {
                    main_throttle: 0.0,
                    gimbal,
                    rcs_throttle,
                };
                step_with_mass_props(
                    &self.vehicle,
                    &mut self.state,
                    &cmd,
                    &self.gravity,
                    mp_dyn,
                    Vec3::new(
                        f_main_v.0.x + prev_f_ext[0],
                        f_main_v.0.y + prev_f_ext[1],
                        f_main_v.0.z + prev_f_ext[2],
                    ),
                    Vec3::new(
                        tau_main_v.0.x + prev_tau_ext[0],
                        tau_main_v.0.y + prev_tau_ext[1],
                        tau_main_v.0.z + prev_tau_ext[2],
                    ),
                );
                self.last_rcs_mask = rcs_mask;
                self.last_gimbal_rad = (gimbal.delta_p_rad, gimbal.delta_y_rad);

                let t1 = std::time::Instant::now();
                let p2 = self.state.position_mci.0;
                let q2 = self.state.attitude;
                let w2 = self.state.omega_body.0;
                let r2_n = p2.norm().max(1.0);
                let r2_h = [p2.x / r2_n, p2.y / r2_n, p2.z / r2_n];
                let lg2 = self.terrain_eval.eval_height_only_m(r2_h).0 as f64;
                let hat_sys = (r2_n - (MOON_RADIUS_M + lg2) - 2.08).max(0.0);
                let sys = self.systems.as_mut().expect("systems checked Some");
                let settling_rcs = self.manual_input.trans_body[2] > 0.05
                    && self.manual_input.rcs_enabled
                    && sys.propulsion.rcs_prop_kg > 1e-4
                    && !(matches!(sys.config.preset, RealismPreset::Realistic) && sys.eps.bus_blackout)
                    && sys.propulsion.rcs_quad_valves.iter().any(|v| v.is_passing());
                if (settling_rcs || sys.propulsion.settling_pulse_timer_s > 0.0)
                    && !matches!(sys.config.preset, RealismPreset::Simplified)
                {
                    let dm = (0.010 * PHYSICS_DT_S).min(sys.propulsion.rcs_prop_kg);
                    sys.propulsion.rcs_prop_kg = (sys.propulsion.rcs_prop_kg - dm).max(0.0);
                }
                let alpha_body = [
                    (w2.x - self.prev_omega_body[0]) / PHYSICS_DT_S,
                    (w2.y - self.prev_omega_body[1]) / PHYSICS_DT_S,
                    (w2.z - self.prev_omega_body[2]) / PHYSICS_DT_S,
                ];
                self.prev_omega_body = [w2.x, w2.y, w2.z];
                let out = sys.step_with_ext(
                    PHYSICS_DT_S,
                    &VehicleSystemsInput {
                        jd_utc,
                        pos_mci: [p2.x, p2.y, p2.z],
                        sun_dir_mci,
                        quat_body_to_mci: [q2.w, q2.x, q2.y, q2.z],
                        omega_body: [w2.x, w2.y, w2.z],
                        alt_agl_m: hat_sys,
                        axial_accel_m_s2: axial_accel,
                        main_throttle: throttle,
                        gimbal_activity,
                        active_rcs_mask: rcs_mask,
                        settling_rcs_active: settling_rcs,
                        footpad_normal_forces_n: [0.0; 6],
                    },
                    &VehicleSystemsExtInput {
                        alpha_body,
                        terrain_ground_h_m: lg2,
                        landed_contacts: 0,
                        rw_torque_req_body_nm: [0.0; 3],
                        sim_phase_tag: Some(self.phase.label()),
                    },
                );
                self.last_systems_step_ms = (sys_elapsed_pre + t1.elapsed()).as_secs_f64() * 1000.0;
                self.last_parasitic_force_body_n = out.parasitic_force_body_n;
                self.last_parasitic_torque_body_nm = out.parasitic_torque_body_nm;
                self.state.main_prop_kg = sys.mass_ledger.main_prop_total_kg();
                self.state.he_kg = sys.mass_ledger.he_and_rcs_total_kg();
            } else {
                self.last_rcs_mask = rcs_mask;
                self.last_gimbal_rad = (gimbal.delta_p_rad, gimbal.delta_y_rad);

                // Deplete cold-gas helium RCS propellant during manual firing
                let mut rcs_f_sum = 0.0_f64;
                for (i, t) in self.vehicle.rcs.thrusters.iter().enumerate() {
                    if i < rcs_throttle.len() && rcs_throttle[i] > 0.0 {
                        rcs_f_sum += rcs_throttle[i] * t.max_thrust_n;
                    }
                }
                if rcs_f_sum > 0.0 {
                    let mdot_rcs = rcs_f_sum / (RCS_HE_ISP_S * G0_M_S2);
                    self.state.he_kg = (self.state.he_kg - mdot_rcs * PHYSICS_DT_S).max(0.0);
                }
                let cmd = ActuatorCommand {
                    main_throttle: throttle,
                    gimbal,
                    rcs_throttle,
                };
                step(&self.vehicle, &mut self.state, &cmd, &self.gravity);
            }
            let rcs_firing = rcs_mask.count_ones() as usize;

            // Recompute HAT after physics step and hand off to 400 Hz contact solver near surface
            let r2 = self.state.position_mci.0;
            let v2 = self.state.velocity_mci.0;
            let r2_norm = r2.norm().max(1.0);
            let r2_hat = [r2.x / r2_norm, r2.y / r2_norm, r2.z / r2_norm];
            let local_g2 = self.terrain_eval.eval_height_only_m(r2_hat).0 as f64;
            let hat2 = (r2_norm - (MOON_RADIUS_M + local_g2) - 2.08).max(0.0);
            let v_vert2 = r2_hat[0] * v2.x + r2_hat[1] * v2.y + r2_hat[2] * v2.z;
            let v_h2 = norm3([v2.x - r2_hat[0] * v_vert2, v2.y - r2_hat[1] * v_vert2, v2.z - r2_hat[2] * v_vert2]);
            let bz_mci = self.state.attitude.rotate(Vec3::new(0.0, 0.0, 1.0));
            let tilt_deg = (bz_mci.x * r2_hat[0] + bz_mci.y * r2_hat[1] + bz_mci.z * r2_hat[2])
                .clamp(-1.0, 1.0)
                .acos()
                .to_degrees();

            let contact_trig_hat = (0.35_f64).max((-v_vert2) * PHYSICS_DT_S * 1.6);
            if hat2 <= contact_trig_hat && v_vert2 <= 0.25 {
                self.enter_contact_phase();
            }

            let q = self.state.attitude;
            if !(r2.x.is_finite() && r2.y.is_finite() && r2.z.is_finite() && v2.x.is_finite()) {
                self.any_non_finite = true;
            }
            let telem = PdiTelemetry {
                t_s: self.state.t_s,
                phase: self.phase,
                alt_agl_m: (r2_norm - (MOON_RADIUS_M + self.site_ground_h_m) - 2.08).max(0.0),
                hat_m: hat2,
                v_vert_mps: v_vert2,
                v_horiz_mps: v_h2,
                range_to_site_m: range_m,
                throttle,
                main_prop_kg: self.state.main_prop_kg,
                tilt_deg,
                pos_mci: [r2.x, r2.y, r2.z],
                vel_mci: [v2.x, v2.y, v2.z],
                quat_body_to_mci: [q.w, q.x, q.y, q.z],
                rcs_firing,
                max_leg_load_n: 0.0,
                footpad_contacts: 0,
            };
            self.last_telem = telem;
            return telem;
        }

        // Gravity vector at current r
        let g_mag = MOON_MU_M3_S2 / (r_norm * r_norm);

        let mp = self
            .systems
            .as_ref()
            .map(|s| s.mass_ledger.to_mass_properties())
            .unwrap_or_else(|| self.state.mass_properties());
        let a_max = VR900_MAX_THRUST_N / mp.mass_kg;

        // Closed-loop guidance acceleration command (MCI)
        let a_thrust_cmd: Vec3<MoonCentered> = match self.phase {
            PdiPhase::Orbit => {
                // Free Keplerian orbital coast: zero main-engine thrust, never auto-relabel as PDI/Terminal.
                Vec3::ZERO
            }
            PdiPhase::PdiBraking => {
                // Spherical-Moon centrifugal-compensated braking guidance:
                // Kills orbital horizontal speed along great-circle arc toward target site while
                // smoothly descending from 15.25 km PDI to ~2.0 km High Gate (minimal gravity loss!).
                let v_along = dot3(v_horiz_vec, to_site_hat);
                let v_cross_vec = [
                    v_horiz_vec[0] - to_site_hat[0] * v_along,
                    v_horiz_vec[1] - to_site_hat[1] * v_along,
                    v_horiz_vec[2] - to_site_hat[2] * v_along,
                ];
                let d_rem = (range_m - 1_200.0).max(500.0);
                // Smooth altitude schedule from 15.25 km down to 2.0 km High Gate proportional to (v_horiz/v_pdi)
                let frac = (v_horiz / self.pdi_speed_mps.max(1.0)).clamp(0.0, 1.0);
                let alt_ref = 1_400.0 + (DOI_TARGET_PE_ALT_M - 1_400.0) * frac.powf(0.85);
                let v_r_cmd = ((alt_ref - alt_agl_m) * 0.030).clamp(-35.0, 10.0);
                // Centrifugal relief v_horiz^2 / r_norm cancels gravity at orbital speed!
                let g_eff = (g_mag - (v_horiz * v_horiz) / r_norm).max(0.0);
                let a_rad = (g_eff + 0.08 * (v_r_cmd - v_vert)).clamp(0.0, a_max * 0.60);
                let a_horiz_avail = (a_max * a_max - a_rad * a_rad).max(0.1).sqrt();
                // Constant-deceleration law a = -v^2 / (2*d) along track + cross-track nulling
                let a_along = if v_along > 0.0 {
                    -((v_along * v_along) / (2.0 * d_rem)).min(a_horiz_avail)
                } else {
                    (0.5 * (-v_along)).min(a_horiz_avail * 0.4)
                };
                let t_go_est = (2.0 * d_rem / v_along.abs().max(25.0)).clamp(15.0, 700.0);
                let a_cross = [
                    -v_cross_vec[0] * (2.0 / t_go_est).min(0.25),
                    -v_cross_vec[1] * (2.0 / t_go_est).min(0.25),
                    -v_cross_vec[2] * (2.0 / t_go_est).min(0.25),
                ];
                Vec3::new(
                    to_site_hat[0] * a_along + a_cross[0] + r_hat[0] * a_rad,
                    to_site_hat[1] * a_along + a_cross[1] + r_hat[1] * a_rad,
                    to_site_hat[2] * a_along + a_cross[2] + r_hat[2] * a_rad,
                )
            }
            PdiPhase::Approach => {
                // Globally stable velocity-scheduled approach guidance (zero 1/t_go^2 singularity):
                // Converges directly over (site_lat, site_lon) with smooth sqrt(hat) vertical braking.
                let dr = [
                    r.x - self.site_surface_mci[0],
                    r.y - self.site_surface_mci[1],
                    r.z - self.site_surface_mci[2],
                ];
                let dr_e = dot3(dr, self.site_east);
                let dr_n = dot3(dr, self.site_north);
                let ve = dot3([v.x, v.y, v.z], self.site_east);
                let vn = dot3([v.x, v.y, v.z], self.site_north);
                let ve_cmd = (-dr_e * 0.06).clamp(-28.0, 28.0);
                let vn_cmd = (-dr_n * 0.06).clamp(-28.0, 28.0);
                let ae = (0.45 * (ve_cmd - ve)).clamp(-1.2, 1.2);
                let an = (0.45 * (vn_cmd - vn)).clamp(-1.2, 1.2);
                let vz_cmd = -(2.0 * 0.18 * hat_m.max(0.0)).sqrt().clamp(2.0, 22.0);
                let az = (g_mag + 0.85 * (vz_cmd - v_vert)).clamp(1.15, a_max);
                Vec3::new(
                    self.site_east[0] * ae + self.site_north[0] * an + r_hat[0] * az,
                    self.site_east[1] * ae + self.site_north[1] * an + r_hat[1] * az,
                    self.site_east[2] * ae + self.site_north[2] * an + r_hat[2] * az,
                )
            }
            PdiPhase::TerminalDescent => {
                // Vertical constant-rate terminal descent: kill horizontal velocity, hold soft sink
                let v_vert_cmd = if hat_m > 25.0 {
                    -4.0
                } else if hat_m > 8.0 {
                    -2.0
                } else if hat_m > 2.5 {
                    -1.15
                } else {
                    -0.75
                };
                // Position hold gently toward site center while prioritizing vertical soft touchdown
                let dr = [
                    r.x - self.site_surface_mci[0],
                    r.y - self.site_surface_mci[1],
                    r.z - self.site_surface_mci[2],
                ];
                let dr_e = dot3(dr, self.site_east);
                let dr_n = dot3(dr, self.site_north);
                let ve = dot3([v.x, v.y, v.z], self.site_east);
                let vn = dot3([v.x, v.y, v.z], self.site_north);
                // Gentle critically-damped horizontal nulling (small tilt angle -> zero attitude-lag oscillation)
                let kp_pos = if hat_m > 20.0 { 0.015 } else { 0.0 };
                let a_h_lim = if hat_m > 12.0 { 0.55 } else { 0.22 };
                let ae_cmd = (-kp_pos * dr_e - 0.55 * ve).clamp(-a_h_lim, a_h_lim);
                let an_cmd = (-kp_pos * dr_n - 0.55 * vn).clamp(-a_h_lim, a_h_lim);
                let az_cmd = (g_mag + 1.2 * (v_vert_cmd - v_vert)).clamp(0.35, a_max);
                Vec3::new(
                    self.site_east[0] * ae_cmd + self.site_north[0] * an_cmd + r_hat[0] * az_cmd,
                    self.site_east[1] * ae_cmd + self.site_north[1] * an_cmd + r_hat[1] * az_cmd,
                    self.site_east[2] * ae_cmd + self.site_north[2] * an_cmd + r_hat[2] * az_cmd,
                )
            }
            _ => Vec3::ZERO,
        };

        let a_cmd_norm = a_thrust_cmd.norm();
        // MECO when footpad sole HAT <= 0.30 m in TerminalDescent (or out of propellant)
        let meco = (self.phase == PdiPhase::TerminalDescent && hat_m <= 0.30)
            || self.state.main_prop_kg <= 0.01;

        let throttle = if meco {
            0.0
        } else {
            let raw = a_cmd_norm / a_max;
            if self.phase == PdiPhase::TerminalDescent && raw < VR900_THROTTLE_MIN {
                // In terminal descent below 40% deep-throttle floor, pulse-modulate VR900
                if v_vert < -0.80 {
                    VR900_THROTTLE_MIN
                } else {
                    0.0
                }
            } else {
                raw.clamp(VR900_THROTTLE_MIN, VR900_THROTTLE_MAX)
            }
        };

        let desired_z = if a_cmd_norm > 1e-6 {
            a_thrust_cmd.scale(1.0 / a_cmd_norm)
        } else {
            Vec3::new(r_hat[0], r_hat[1], r_hat[2])
        };
        let att_cmd = AttitudeCommand {
            body_z_mci: desired_z,
            body_x_hint_mci: Vec3::new(self.site_north[0], self.site_north[1], self.site_north[2]),
        };
        let tau_body = attitude_torque_cmd(&self.state, att_cmd.as_quaternion(), self.gains, mp.inertia);
        let mut rcs_throttle = allocate_rcs_torque(&self.vehicle.rcs, tau_body, mp.cg_body);
        let (actual_throttle, rcs_firing) = if self.systems.is_some() {
            let jd_utc = self.current_jd_utc();
            let sun_dir_mci = lunar_sky(jd_utc).sun_dir;
            let max_f: Vec<f64> = self
                .vehicle
                .rcs
                .thrusters
                .iter()
                .map(|t| t.max_thrust_n)
                .collect();
            let prev_f_ext = self.last_parasitic_force_body_n;
            let prev_tau_ext = self.last_parasitic_torque_body_nm;

            let t0 = std::time::Instant::now();
            let sys = self.systems.as_mut().expect("systems checked Some");
            let preset = sys.config.preset;
            let blackout = sys.eps.bus_blackout;
            let chamber_t = sys.thermal.temp_k(crate::systems::ThermalNodeId::Vr900Chamber);
            let mp_sys = sys.mass_ledger.to_mass_properties();

            let (filt_mask, _rcs_f_sum, pulses) = sys.propulsion.filter_and_consume_rcs(
                &mut rcs_throttle,
                &max_f,
                PHYSICS_DT_S,
                preset,
                blackout,
            );
            sys.health.wear.rcs_pulses += pulses;

            let burn = sys.propulsion.consume_main_engine(
                throttle,
                PHYSICS_DT_S,
                preset,
                chamber_t,
                blackout,
            );
            if burn.ignition_event {
                sys.health.wear.engine_ignitions += 1;
            }
            let eff_thrust = burn.actual_throttle * sys.propulsion.main_max_thrust_n;
            let f_main_v = tvc_thrust_body(eff_thrust, GimbalAngles::default());
            let r_gimbal_v = self.vehicle.tvc.lever_arm_from_cg(mp_sys.cg_body);
            let tau_main_v = tvc_torque_body(r_gimbal_v, f_main_v);
            let axial_accel = (eff_thrust / mp_sys.mass_kg.max(1.0)).max(0.0);
            sys.recompute_mass_ledger();
            let mp_dyn = sys.mass_ledger.to_mass_properties();
            let sys_elapsed_pre = t0.elapsed();

            let cmd = ActuatorCommand {
                main_throttle: 0.0,
                gimbal: GimbalAngles::default(),
                rcs_throttle,
            };
            step_with_mass_props(
                &self.vehicle,
                &mut self.state,
                &cmd,
                &self.gravity,
                mp_dyn,
                Vec3::new(
                    f_main_v.0.x + prev_f_ext[0],
                    f_main_v.0.y + prev_f_ext[1],
                    f_main_v.0.z + prev_f_ext[2],
                ),
                Vec3::new(
                    tau_main_v.0.x + prev_tau_ext[0],
                    tau_main_v.0.y + prev_tau_ext[1],
                    tau_main_v.0.z + prev_tau_ext[2],
                ),
            );
            self.last_rcs_mask = filt_mask;
            self.last_gimbal_rad = (0.0, 0.0);

            let t1 = std::time::Instant::now();
            let p2 = self.state.position_mci.0;
            let q2 = self.state.attitude;
            let w2 = self.state.omega_body.0;
            let sys = self.systems.as_mut().expect("systems checked Some");
            let alpha_body = [
                (w2.x - self.prev_omega_body[0]) / PHYSICS_DT_S,
                (w2.y - self.prev_omega_body[1]) / PHYSICS_DT_S,
                (w2.z - self.prev_omega_body[2]) / PHYSICS_DT_S,
            ];
            self.prev_omega_body = [w2.x, w2.y, w2.z];
            let out = sys.step_with_ext(
                PHYSICS_DT_S,
                &VehicleSystemsInput {
                    jd_utc,
                    pos_mci: [p2.x, p2.y, p2.z],
                    sun_dir_mci,
                    quat_body_to_mci: [q2.w, q2.x, q2.y, q2.z],
                    omega_body: [w2.x, w2.y, w2.z],
                    alt_agl_m: hat_m,
                    axial_accel_m_s2: axial_accel,
                    main_throttle: burn.actual_throttle,
                    gimbal_activity: 0.0,
                    active_rcs_mask: filt_mask,
                    settling_rcs_active: false,
                    footpad_normal_forces_n: [0.0; 6],
                },
                &VehicleSystemsExtInput {
                    alpha_body,
                    terrain_ground_h_m: self.cached_ground_h_m,
                    landed_contacts: 0,
                    rw_torque_req_body_nm: [0.0; 3],
                    sim_phase_tag: Some(self.phase.label()),
                },
            );
            self.last_systems_step_ms = (sys_elapsed_pre + t1.elapsed()).as_secs_f64() * 1000.0;
            self.last_parasitic_force_body_n = out.parasitic_force_body_n;
            self.last_parasitic_torque_body_nm = out.parasitic_torque_body_nm;
            self.state.main_prop_kg = sys.mass_ledger.main_prop_total_kg();
            self.state.he_kg = sys.mass_ledger.he_and_rcs_total_kg();
            (burn.actual_throttle, filt_mask.count_ones() as usize)
        } else {
            let rcs_firing = rcs_throttle.iter().filter(|&&x| x > 0.01).count();
            let cmd = ActuatorCommand {
                main_throttle: throttle,
                gimbal: GimbalAngles::default(),
                rcs_throttle,
            };
            step(&self.vehicle, &mut self.state, &cmd, &self.gravity);
            (throttle, rcs_firing)
        };
        let throttle = actual_throttle;

        // Compute tilt from local vertical
        let bz_mci = self.state.attitude.rotate(Vec3::new(0.0, 0.0, 1.0));
        let cos_tilt = (bz_mci.x * r_hat[0] + bz_mci.y * r_hat[1] + bz_mci.z * r_hat[2]).clamp(-1.0, 1.0);
        let tilt_deg = cos_tilt.acos().to_degrees();

        // Hand off seamlessly to 400 Hz 6-leg contact solver at MECO / low HAT!
        if (meco && hat_m <= 15.0) || (self.phase == PdiPhase::TerminalDescent && hat_m <= 0.35) {
            self.enter_contact_phase();
        }

        let pos = self.state.position_mci.0;
        let vel = self.state.velocity_mci.0;
        let q = self.state.attitude;
        if !(pos.x.is_finite() && pos.y.is_finite() && pos.z.is_finite() && vel.x.is_finite()) {
            self.any_non_finite = true;
        }
        let telem = PdiTelemetry {
            t_s: self.state.t_s,
            phase: self.phase,
            alt_agl_m,
            hat_m,
            v_vert_mps: v_vert,
            v_horiz_mps: v_horiz,
            range_to_site_m: range_m,
            throttle,
            main_prop_kg: self.state.main_prop_kg,
            tilt_deg,
            pos_mci: [pos.x, pos.y, pos.z],
            vel_mci: [vel.x, vel.y, vel.z],
            quat_body_to_mci: [q.w, q.x, q.y, q.z],
            rcs_firing,
            max_leg_load_n: 0.0,
            footpad_contacts: 0,
        };
        self.last_telem = telem;
        telem
    }

    fn enter_contact_phase(&mut self) {
        let interactive = self.manual_input.active || self.systems.is_some();
        let r = self.state.position_mci.0;
        let v = self.state.velocity_mci.0;
        let r_norm = r.norm().max(1.0);
        let r_hat = [r.x / r_norm, r.y / r_norm, r.z / r_norm];

        // Re-anchor local contact ENU frame beneath craft when landing/crashing >500 m from target site.
        if interactive && dot3(r_hat, self.site_dir).clamp(-1.0, 1.0).acos() * MOON_RADIUS_M > 500.0 {
            let local_h = self.terrain_eval.eval_height_only_m(r_hat).0 as f64;
            let e_raw = [-r_hat[2], 0.0, r_hat[0]];
            let east = if norm3(e_raw) < 1e-8 { [1.0, 0.0, 0.0] } else { normalize3(e_raw) };
            let north = normalize3(cross3(r_hat, east));
            let r_s = MOON_RADIUS_M + local_h;
            self.contact_lat_deg = r_hat[1].clamp(-1.0, 1.0).asin().to_degrees();
            self.contact_lon_east_deg = r_hat[2].atan2(r_hat[0]).to_degrees();
            self.contact_up = r_hat;
            self.contact_east = east;
            self.contact_north = north;
            self.contact_origin_mci = [r_hat[0] * r_s, r_hat[1] * r_s, r_hat[2] * r_s];
            self.q_contact_enu_to_mci = mat3_to_quat(east, north, r_hat);
            self.cached_ground_h_m = local_h;
        } else {
            self.contact_lat_deg = self.site_lat_deg;
            self.contact_lon_east_deg = self.site_lon_east_deg;
            self.contact_up = self.site_dir;
            self.contact_east = self.site_east;
            self.contact_north = self.site_north;
            self.contact_origin_mci = self.site_surface_mci;
            self.q_contact_enu_to_mci = self.q_enu_to_mci;
        }

        let mp = self
            .systems
            .as_ref()
            .map(|s| s.mass_ledger.to_mass_properties())
            .unwrap_or_else(|| self.state.mass_properties());

        if interactive {
            let v_vert = dot3([v.x, v.y, v.z], self.contact_up);
            let v_horiz = norm3([
                v.x - self.contact_up[0] * v_vert,
                v.y - self.contact_up[1] * v_vert,
                v.z - self.contact_up[2] * v_vert,
            ]);
            let bz_mci = self.state.attitude.rotate(Vec3::new(0.0, 0.0, 1.0));
            let tilt_deg = dot3([bz_mci.x, bz_mci.y, bz_mci.z], self.contact_up)
                .clamp(-1.0, 1.0)
                .acos()
                .to_degrees();
            let hull_contact = tilt_deg >= 58.0;
            let (lox_kg, lch4_kg) = self
                .systems
                .as_ref()
                .map(|s| (s.propulsion.lox.liquid_kg, s.propulsion.lch4.liquid_kg))
                .unwrap_or((self.state.main_prop_kg * 0.778, self.state.main_prop_kg * 0.222));

            let outcome = crate::crash::classify_impact(
                &self.impact_limits,
                mp.mass_kg,
                v_vert,
                v_horiz,
                hull_contact,
                lox_kg,
                lch4_kg,
                tilt_deg,
            );
            match outcome {
                crate::crash::ImpactOutcome::Catastrophic {
                    vn_mps,
                    vt_mps,
                    peak_g,
                    energy_kj,
                    deflagration_yield,
                    breached_tanks,
                } => {
                    let ground_h = self.terrain_eval.eval_height_only_m(r_hat).0 as f64;
                    let anchor_r = MOON_RADIUS_M + ground_h + 0.45;
                    let anchor_mci = [r_hat[0] * anchor_r, r_hat[1] * anchor_r, r_hat[2] * anchor_r];
                    let q_b2m = [
                        self.state.attitude.w,
                        self.state.attitude.x,
                        self.state.attitude.y,
                        self.state.attitude.z,
                    ];
                    let field = crate::crash::CrashDebrisField::spawn_from_impact_with_groups(
                        anchor_mci,
                        [v.x, v.y, v.z],
                        q_b2m,
                        ground_h,
                        vn_mps,
                        vt_mps,
                        peak_g,
                        energy_kj,
                        deflagration_yield,
                        breached_tanks,
                        &self.craft_debris_groups,
                    );
                    let frag_n = field.summary.fragment_count;
                    self.crash_field = Some(field);
                    self.phase = PdiPhase::Crashed;
                    self.state.position_mci = Position(Vec3::new(anchor_mci[0], anchor_mci[1], anchor_mci[2]));
                    self.state.velocity_mci = Velocity(Vec3::ZERO);
                    self.state.omega_body = AngularRate(Vec3::ZERO);
                    self.last_rcs_mask = 0;
                    self.last_gimbal_rad = (0.0, 0.0);
                    self.contact_state = None;
                    if let Some(ref mut sys) = self.systems {
                        sys.log_anomaly(
                            crate::systems::AnomalySeverity::Warning,
                            crate::systems::AnomalyCategory::Structure,
                            "VEHICLE_DESTROYED",
                            format!(
                                "Catastrophic impact (vn={vn_mps:.1} m/s, vt={vt_mps:.1} m/s, {peak_g:.0} g, {frag_n} debris fragments)"
                            ),
                        );
                    }
                    self.last_telem = PdiTelemetry {
                        t_s: self.state.t_s,
                        phase: PdiPhase::Crashed,
                        alt_agl_m: 0.0,
                        hat_m: 0.0,
                        v_vert_mps: 0.0,
                        v_horiz_mps: 0.0,
                        range_to_site_m: dot3(r_hat, self.site_dir).clamp(-1.0, 1.0).acos() * MOON_RADIUS_M,
                        throttle: 0.0,
                        main_prop_kg: self.state.main_prop_kg,
                        tilt_deg,
                        pos_mci: anchor_mci,
                        vel_mci: [0.0; 3],
                        quat_body_to_mci: q_b2m,
                        rcs_firing: 0,
                        max_leg_load_n: mp.mass_kg * peak_g * G0_M_S2,
                        footpad_contacts: 0,
                    };
                    return;
                }
                crate::crash::ImpactOutcome::HardLanding {
                    collapsed_legs,
                    cracked_pv,
                    pipe_leak_segment,
                    peak_g,
                    energy_kj,
                } => {
                    if let Some(ref mut sys) = self.systems {
                        for (i, &c) in collapsed_legs.iter().enumerate() {
                            if c {
                                sys.health.crush_core.stroke_frac[i] =
                                    sys.health.crush_core.stroke_frac[i].max(0.85);
                            }
                        }
                        sys.health.crush_core.peak_g_load =
                            sys.health.crush_core.peak_g_load.max(peak_g);
                        sys.health.wear.hard_landings += 1;
                        if cracked_pv {
                            sys.eps.dust_coating_frac = (sys.eps.dust_coating_frac + 0.35).min(0.95);
                        }
                        if pipe_leak_segment.is_some() {
                            sys.inject_fault(crate::systems::FaultCommand::LatchValveLeak(0));
                        }
                        sys.log_anomaly(
                            crate::systems::AnomalySeverity::Warning,
                            crate::systems::AnomalyCategory::Structure,
                            "HARD_LANDING",
                            format!("Hard touchdown ({peak_g:.1} g, {energy_kj:.1} kJ); crush-cores yielded"),
                        );
                    }
                }
                crate::crash::ImpactOutcome::Nominal => {}
            }
        }

        self.phase = PdiPhase::TouchdownSettle;
        let dr = [
            r.x - self.contact_origin_mci[0],
            r.y - self.contact_origin_mci[1],
            r.z - self.contact_origin_mci[2],
        ];
        let mut pos_enu = [
            dot3(dr, self.contact_east),
            dot3(dr, self.contact_north),
            dot3(dr, self.contact_up),
        ];
        if interactive {
            let local_g = self.terrain_eval.eval_height_only_m(r_hat).0 as f64;
            let base_g = self.terrain_eval.eval_height_only_m(self.contact_up).0 as f64;
            let min_z = (local_g - base_g) + 2.08;
            if pos_enu[2] < min_z {
                pos_enu[2] = min_z;
            }
        }
        let vel_enu = [
            dot3([v.x, v.y, v.z], self.contact_east),
            dot3([v.x, v.y, v.z], self.contact_north),
            dot3([v.x, v.y, v.z], self.contact_up),
        ];
        // q_body_to_enu = conj(q_contact_enu_to_mci) * q_body_to_mci
        let q_mci_to_enu = [
            self.q_contact_enu_to_mci[0],
            -self.q_contact_enu_to_mci[1],
            -self.q_contact_enu_to_mci[2],
            -self.q_contact_enu_to_mci[3],
        ];
        let q_b2m = [
            self.state.attitude.w,
            self.state.attitude.x,
            self.state.attitude.y,
            self.state.attitude.z,
        ];
        let q_b2e = quat_mul(q_mci_to_enu, q_b2m);
        self.contact_state = Some(LanderContactState {
            pos_m: pos_enu,
            vel_mps: vel_enu,
            quat: q_b2e,
            omega_body: [
                self.state.omega_body.0.x,
                self.state.omega_body.0.y,
                self.state.omega_body.0.z,
            ],
            mass_kg: mp.mass_kg,
            inertia_body: [mp.inertia.ixx, mp.inertia.iyy, mp.inertia.izz],
        });
    }

    fn step_crashed_200hz(&mut self) -> PdiTelemetry {
        self.state.t_s += PHYSICS_DT_S;
        if let Some(ref mut field) = self.crash_field {
            field.step(PHYSICS_DT_S, &self.terrain_eval, &self.boulders);
            let p = field.summary.impact_pos_mci;
            self.state.position_mci = Position(Vec3::new(p[0], p[1], p[2]));
            self.state.velocity_mci = Velocity(Vec3::ZERO);
            self.last_telem.t_s = self.state.t_s;
            self.last_telem.phase = PdiPhase::Crashed;
            self.last_telem.hat_m = 0.0;
            self.last_telem.alt_agl_m = 0.0;
            self.last_telem.v_vert_mps = 0.0;
            self.last_telem.v_horiz_mps = 0.0;
            self.last_telem.throttle = 0.0;
            self.last_telem.rcs_firing = 0;
            self.last_telem.pos_mci = p;
            self.last_telem.vel_mci = [0.0; 3];
        }
        if let Some(ref mut sys) = self.systems {
            sys.flight_computer.current_situation = "LOSS OF VEHICLE".to_owned();
        }
        self.last_telem
    }

    fn step_contact_200hz(&mut self) -> PdiTelemetry {
        if let Some(ref sys) = self.systems {
            let shorten = sys.health.crush_core.leg_shortening_m();
            for i in 0..6.min(self.contact_probes.len()) {
                self.contact_probes[i].pos_body_m[2] = self.base_footpad_z_m[i] + shorten[i];
            }
        }
        if self.manual_input.active {
            let throttle_cmd = self.manual_input.throttle.clamp(0.0, 1.0);
            let mut throttle = if self.state.main_prop_kg > 0.01 {
                throttle_cmd
            } else {
                0.0
            };
            let omega_cur = self
                .contact_state
                .as_ref()
                .map(|c| c.omega_body)
                .unwrap_or([0.0; 3]);
            let q_b2e_cur = self
                .contact_state
                .as_ref()
                .map(|c| c.quat)
                .unwrap_or([1.0, 0.0, 0.0, 0.0]);
            let q_mci_arr = quat_mul(self.q_enu_to_mci, q_b2e_cur);
            let q_now = BodyAttitude::from_components(
                q_mci_arr[0],
                q_mci_arr[1],
                q_mci_arr[2],
                q_mci_arr[3],
            )
            .unwrap_or(self.state.attitude);
            let (mut rcs_throttle, mut rcs_mask, gimbal) =
                self.compute_manual_actuators(q_now, omega_cur, throttle_cmd);

            let (f_ext_body, tau_ext_body, mp2, sys_elapsed_pre, axial_accel, gimbal_activity, jd_utc, sun_dir_mci) =
                if self.systems.is_some() {
                    let jd_utc = self.current_jd_utc();
                    let sun_dir_mci = lunar_sky(jd_utc).sun_dir;
                    let max_f: Vec<f64> = self
                        .vehicle
                        .rcs
                        .thrusters
                        .iter()
                        .map(|t| t.max_thrust_n)
                        .collect();
                    let prev_gimbal = self.last_gimbal_rad;
                    let gimbal_activity = ((gimbal.delta_p_rad - prev_gimbal.0).abs()
                        + (gimbal.delta_y_rad - prev_gimbal.1).abs())
                        / PHYSICS_DT_S;
                    let prev_f_ext = self.last_parasitic_force_body_n;
                    let prev_tau_ext = self.last_parasitic_torque_body_nm;

                    let t0 = std::time::Instant::now();
                    let sys = self.systems.as_mut().expect("systems checked Some");
                    let preset = sys.config.preset;
                    let blackout = sys.eps.bus_blackout;
                    let chamber_t = sys.thermal.temp_k(crate::systems::ThermalNodeId::Vr900Chamber);
                    let mp = sys.mass_ledger.to_mass_properties();

                    let (filt_mask, _rcs_f_sum, pulses) = sys.propulsion.filter_and_consume_rcs(
                        &mut rcs_throttle,
                        &max_f,
                        PHYSICS_DT_S,
                        preset,
                        blackout,
                    );
                    sys.health.wear.rcs_pulses += pulses;
                    rcs_mask = filt_mask;

                    let burn = sys.propulsion.consume_main_engine(
                        throttle_cmd,
                        PHYSICS_DT_S,
                        preset,
                        chamber_t,
                        blackout,
                    );
                    if burn.ignition_event {
                        sys.health.wear.engine_ignitions += 1;
                    }
                    throttle = burn.actual_throttle;
                    let eff_thrust = burn.actual_throttle * sys.propulsion.main_max_thrust_n;
                    let f_main_v = tvc_thrust_body(eff_thrust, gimbal);
                    let r_gimbal_v = self.vehicle.tvc.lever_arm_from_cg(mp.cg_body);
                    let tau_main_v = tvc_torque_body(r_gimbal_v, f_main_v);
                    let mut f_ext = [
                        f_main_v.0.x + prev_f_ext[0],
                        f_main_v.0.y + prev_f_ext[1],
                        f_main_v.0.z + prev_f_ext[2],
                    ];
                    let mut tau_ext = [
                        tau_main_v.0.x + prev_tau_ext[0],
                        tau_main_v.0.y + prev_tau_ext[1],
                        tau_main_v.0.z + prev_tau_ext[2],
                    ];
                    for (i, t) in self.vehicle.rcs.thrusters.iter().enumerate() {
                        let u = rcs_throttle[i].clamp(0.0, 1.0);
                        if u > 0.0 {
                            let fmag = u * t.max_thrust_n;
                            let fi = [
                                t.thrust_direction_body.x * fmag,
                                t.thrust_direction_body.y * fmag,
                                t.thrust_direction_body.z * fmag,
                            ];
                            let ri = [
                                t.position_body.0.x - mp.cg_body.0.x,
                                t.position_body.0.y - mp.cg_body.0.y,
                                t.position_body.0.z - mp.cg_body.0.z,
                            ];
                            let ti = cross3(ri, fi);
                            for k in 0..3 {
                                f_ext[k] += fi[k];
                                tau_ext[k] += ti[k];
                            }
                        }
                    }
                    let axial_accel = (eff_thrust / mp.mass_kg.max(1.0)).max(0.0);
                    sys.recompute_mass_ledger();
                    let mp2 = sys.mass_ledger.to_mass_properties();
                    (f_ext, tau_ext, mp2, t0.elapsed(), axial_accel, gimbal_activity, jd_utc, sun_dir_mci)
                } else {
                    // Real main engine force, TVC torque, and propellant depletion (shared plant helpers).
                    let mp = self.state.mass_properties();
                    let thrust_n = main_thrust_n(throttle);
                    if thrust_n > 0.0 {
                        let mdot = thrust_n / (VR900_ISP_S * G0_M_S2);
                        self.state.main_prop_kg = (self.state.main_prop_kg - mdot * PHYSICS_DT_S).max(0.0);
                    }
                    let f_main_v = tvc_thrust_body(thrust_n, gimbal);
                    let r_gimbal_v = self.vehicle.tvc.lever_arm_from_cg(mp.cg_body);
                    let tau_main_v = tvc_torque_body(r_gimbal_v, f_main_v);
                    let mut f_ext_body = [f_main_v.0.x, f_main_v.0.y, f_main_v.0.z];
                    let mut tau_ext_body = [tau_main_v.0.x, tau_main_v.0.y, tau_main_v.0.z];

                    // Real 16-thruster RCS force, torque, and helium depletion
                    let mut rcs_thrust_sum = 0.0_f64;
                    for (i, t) in self.vehicle.rcs.thrusters.iter().enumerate() {
                        let u = rcs_throttle[i].clamp(0.0, 1.0);
                        if u > 0.0 {
                            let fmag = u * t.max_thrust_n;
                            rcs_thrust_sum += fmag;
                            let fi = [
                                t.thrust_direction_body.x * fmag,
                                t.thrust_direction_body.y * fmag,
                                t.thrust_direction_body.z * fmag,
                            ];
                            let ri = [
                                t.position_body.0.x - mp.cg_body.0.x,
                                t.position_body.0.y - mp.cg_body.0.y,
                                t.position_body.0.z - mp.cg_body.0.z,
                            ];
                            let ti = cross3(ri, fi);
                            for k in 0..3 {
                                f_ext_body[k] += fi[k];
                                tau_ext_body[k] += ti[k];
                            }
                        }
                    }
                    if rcs_thrust_sum > 0.0 {
                        let mdot_rcs = rcs_thrust_sum / (RCS_HE_ISP_S * G0_M_S2);
                        self.state.he_kg = (self.state.he_kg - mdot_rcs * PHYSICS_DT_S).max(0.0);
                    }
                    let mp2 = self.state.mass_properties();
                    (f_ext_body, tau_ext_body, mp2, std::time::Duration::ZERO, 0.0, 0.0, 0.0, [1.0, 0.0, 0.0])
                };

            self.last_rcs_mask = rcs_mask;
            self.last_gimbal_rad = (gimbal.delta_p_rad, gimbal.delta_y_rad);
            let rcs_firing = rcs_mask.count_ones() as usize;

            let surface = TerrainEvalEnuSurface::new(
                &&self.terrain_eval,
                self.contact_lat_deg,
                self.contact_lon_east_deg,
            );
            let cs = self.contact_state.as_mut().expect("contact state initialized");
            cs.mass_kg = mp2.mass_kg;
            cs.inertia_body = [mp2.inertia.ixx, mp2.inertia.iyy, mp2.inertia.izz];

            let mut probes_buf: Vec<ContactProbe>;
            let active_probes: &[ContactProbe] = if self.systems.is_some() {
                probes_buf = Vec::with_capacity(self.contact_probes.len() + self.hull_probes.len());
                probes_buf.extend_from_slice(&self.contact_probes);
                probes_buf.extend_from_slice(&self.hull_probes);
                &probes_buf
            } else {
                &self.contact_probes
            };
            let st = step_200hz_with_400hz_contact_external(
                cs,
                active_probes,
                &surface,
                &self.boulders,
                &self.contact_params,
                f_ext_body,
                tau_ext_body,
            );
            let (gz_c, _) = surface.query_enu(cs.pos_m[0], cs.pos_m[1]);
            // Strict non-penetration floor: prevent intact craft from tunneling or bouncing into the abyss.
            if cs.pos_m[2] < gz_c + 0.45 {
                cs.pos_m[2] = gz_c + 0.45;
                if cs.vel_mps[2] < 0.0 {
                    cs.vel_mps[2] = (-cs.vel_mps[2] * 0.16).min(1.5);
                }
            }
            self.state.t_s += PHYSICS_DT_S;
            let tilt = cs.tilt_deg();

            let pos_mci = [
                self.contact_origin_mci[0]
                    + self.contact_east[0] * cs.pos_m[0]
                    + self.contact_north[0] * cs.pos_m[1]
                    + self.contact_up[0] * cs.pos_m[2],
                self.contact_origin_mci[1]
                    + self.contact_east[1] * cs.pos_m[0]
                    + self.contact_north[1] * cs.pos_m[1]
                    + self.contact_up[1] * cs.pos_m[2],
                self.contact_origin_mci[2]
                    + self.contact_east[2] * cs.pos_m[0]
                    + self.contact_north[2] * cs.pos_m[1]
                    + self.contact_up[2] * cs.pos_m[2],
            ];
            let vel_mci = [
                self.contact_east[0] * cs.vel_mps[0]
                    + self.contact_north[0] * cs.vel_mps[1]
                    + self.contact_up[0] * cs.vel_mps[2],
                self.contact_east[1] * cs.vel_mps[0]
                    + self.contact_north[1] * cs.vel_mps[1]
                    + self.contact_up[1] * cs.vel_mps[2],
                self.contact_east[2] * cs.vel_mps[0]
                    + self.contact_north[2] * cs.vel_mps[1]
                    + self.contact_up[2] * cs.vel_mps[2],
            ];
            let q_b2m = quat_mul(self.q_contact_enu_to_mci, cs.quat);

            // Keep MCI VehicleState synchronized for seamless liftoff back to flight phase
            self.state.position_mci = Position(Vec3::new(pos_mci[0], pos_mci[1], pos_mci[2]));
            self.state.velocity_mci = Velocity(Vec3::new(vel_mci[0], vel_mci[1], vel_mci[2]));
            self.state.attitude = crate::frames::BodyAttitude::from_components(
                q_b2m[0], q_b2m[1], q_b2m[2], q_b2m[3],
            )
            .unwrap_or(crate::frames::BodyAttitude::IDENTITY);
            self.state.omega_body = AngularRate(Vec3::new(
                cs.omega_body[0],
                cs.omega_body[1],
                cs.omega_body[2],
            ));

            let hat_m = (cs.pos_m[2] - 2.08 - gz_c).max(0.0);
            let range_m = cs.pos_m[0].hypot(cs.pos_m[1]);
            let v_vert = cs.vel_mps[2];
            let v_horiz = cs.vel_mps[0].hypot(cs.vel_mps[1]);

            if self.systems.is_some() {
                let t1 = std::time::Instant::now();
                let omega_now = cs.omega_body;
                let sys = self.systems.as_mut().expect("systems checked Some");
                let settling_rcs = self.manual_input.trans_body[2] > 0.05
                    && self.manual_input.rcs_enabled
                    && sys.propulsion.rcs_prop_kg > 1e-4
                    && !(matches!(sys.config.preset, RealismPreset::Realistic) && sys.eps.bus_blackout)
                    && sys.propulsion.rcs_quad_valves.iter().any(|v| v.is_passing());
                if (settling_rcs || sys.propulsion.settling_pulse_timer_s > 0.0)
                    && !matches!(sys.config.preset, RealismPreset::Simplified)
                {
                    let dm = (0.010 * PHYSICS_DT_S).min(sys.propulsion.rcs_prop_kg);
                    sys.propulsion.rcs_prop_kg = (sys.propulsion.rcs_prop_kg - dm).max(0.0);
                }
                let alpha_body = [
                    (omega_now[0] - self.prev_omega_body[0]) / PHYSICS_DT_S,
                    (omega_now[1] - self.prev_omega_body[1]) / PHYSICS_DT_S,
                    (omega_now[2] - self.prev_omega_body[2]) / PHYSICS_DT_S,
                ];
                self.prev_omega_body = omega_now;
                let out = sys.step_with_ext(
                    PHYSICS_DT_S,
                    &VehicleSystemsInput {
                        jd_utc,
                        pos_mci,
                        sun_dir_mci,
                        quat_body_to_mci: q_b2m,
                        omega_body: omega_now,
                        alt_agl_m: hat_m,
                        axial_accel_m_s2: axial_accel.max(1.62 * (st.active_contacts > 0) as u8 as f64),
                        main_throttle: throttle,
                        gimbal_activity,
                        active_rcs_mask: rcs_mask,
                        settling_rcs_active: settling_rcs,
                        footpad_normal_forces_n: st.footpad_normal_forces_n,
                    },
                    &VehicleSystemsExtInput {
                        alpha_body,
                        terrain_ground_h_m: gz_c,
                        landed_contacts: st.active_contacts,
                        rw_torque_req_body_nm: [0.0; 3],
                        sim_phase_tag: Some(self.phase.label()),
                    },
                );
                self.last_systems_step_ms = (sys_elapsed_pre + t1.elapsed()).as_secs_f64() * 1000.0;
                self.last_parasitic_force_body_n = out.parasitic_force_body_n;
                self.last_parasitic_torque_body_nm = out.parasitic_torque_body_nm;
                self.state.main_prop_kg = sys.mass_ledger.main_prop_total_kg();
                self.state.he_kg = sys.mass_ledger.he_and_rcs_total_kg();
                let shorten = sys.health.crush_core.leg_shortening_m();
                for i in 0..6.min(self.contact_probes.len()) {
                    self.contact_probes[i].pos_body_m[2] = self.base_footpad_z_m[i] + shorten[i];
                }
            }

            // Seamless liftoff transition when player fires main engine and clears the regolith!
            if hat_m > 0.65 && st.active_contacts == 0 && v_vert > 0.15 {
                self.phase = PdiPhase::TerminalDescent;
                self.contact_state = None;
                self.calm_ticks = 0;
            } else if st.active_contacts == 0 && hat_m > 0.10 {
                self.phase = PdiPhase::TouchdownSettle;
                self.calm_ticks = 0;
            }

            let telem = PdiTelemetry {
                t_s: self.state.t_s,
                phase: self.phase,
                alt_agl_m: hat_m,
                hat_m,
                v_vert_mps: v_vert,
                v_horiz_mps: v_horiz,
                range_to_site_m: range_m,
                throttle,
                main_prop_kg: self.state.main_prop_kg,
                tilt_deg: tilt,
                pos_mci,
                vel_mci,
                quat_body_to_mci: q_b2m,
                rcs_firing,
                max_leg_load_n: st.max_normal_force_n,
                footpad_contacts: st.active_contacts,
            };
            self.last_telem = telem;
            return telem;
        }
        let surface = TerrainEvalEnuSurface::new(
            &&self.terrain_eval,
            self.site_lat_deg,
            self.site_lon_east_deg,
        );
        let cs = self.contact_state.as_mut().expect("contact state initialized");
        let st = step_200hz_with_400hz_contact(
            cs,
            &self.contact_probes,
            &surface,
            &self.boulders,
            &self.contact_params,
        );
        self.state.t_s += PHYSICS_DT_S;
        self.settle_ticks += 1;

        if st.active_contacts > 0 && self.touchdown_t_s.is_none() {
            self.touchdown_t_s = Some(self.state.t_s);
            self.touchdown_v_vert_mps = cs.vel_mps[2];
            self.touchdown_v_horiz_mps = cs.vel_mps[0].hypot(cs.vel_mps[1]);
        }
        self.peak_leg_load_n = self.peak_leg_load_n.max(st.max_normal_force_n);
        for i in 0..6 {
            self.peak_leg_loads_n[i] = self.peak_leg_loads_n[i].max(st.footpad_normal_forces_n[i]);
        }
        let tilt = cs.tilt_deg();
        self.max_tilt_deg = self.max_tilt_deg.max(tilt);

        let spd = norm3(cs.vel_mps);
        let omg = norm3(cs.omega_body);
        if self.touchdown_t_s.is_some() && spd < 0.015 && omg < 0.015 {
            self.calm_ticks += 1;
            if self.calm_ticks >= 300 {
                // 1.5 s at rest
                self.phase = PdiPhase::LandedRest;
            }
        } else {
            self.calm_ticks = 0;
        }

        // Compute MCI state from ENU contact state
        let pos_mci = [
            self.site_surface_mci[0]
                + self.site_east[0] * cs.pos_m[0]
                + self.site_north[0] * cs.pos_m[1]
                + self.site_dir[0] * cs.pos_m[2],
            self.site_surface_mci[1]
                + self.site_east[1] * cs.pos_m[0]
                + self.site_north[1] * cs.pos_m[1]
                + self.site_dir[1] * cs.pos_m[2],
            self.site_surface_mci[2]
                + self.site_east[2] * cs.pos_m[0]
                + self.site_north[2] * cs.pos_m[1]
                + self.site_dir[2] * cs.pos_m[2],
        ];
        let vel_mci = [
            self.site_east[0] * cs.vel_mps[0]
                + self.site_north[0] * cs.vel_mps[1]
                + self.site_dir[0] * cs.vel_mps[2],
            self.site_east[1] * cs.vel_mps[0]
                + self.site_north[1] * cs.vel_mps[1]
                + self.site_dir[1] * cs.vel_mps[2],
            self.site_east[2] * cs.vel_mps[0]
                + self.site_north[2] * cs.vel_mps[1]
                + self.site_dir[2] * cs.vel_mps[2],
        ];
        let q_b2m = quat_mul(self.q_enu_to_mci, cs.quat);
        let omega_now = cs.omega_body;
        let cs_vel = cs.vel_mps;
        let cs_quat = cs.quat;
        let has_contact = st.active_contacts > 0;
        let footpad_f = st.footpad_normal_forces_n;

        let (gz_c, _) = surface.query_enu(cs.pos_m[0], cs.pos_m[1]);
        let hat_m = (cs.pos_m[2] - 2.08 - gz_c).max(0.0);
        let range_m = cs.pos_m[0].hypot(cs.pos_m[1]);

        if self.systems.is_some() {
            let jd_utc = self.current_jd_utc();
            let sun_dir_mci = lunar_sky(jd_utc).sun_dir;
            let t0 = std::time::Instant::now();
            let sys = self.systems.as_mut().expect("systems checked Some");
            let alpha_body = [
                (omega_now[0] - self.prev_omega_body[0]) / PHYSICS_DT_S,
                (omega_now[1] - self.prev_omega_body[1]) / PHYSICS_DT_S,
                (omega_now[2] - self.prev_omega_body[2]) / PHYSICS_DT_S,
            ];
            self.prev_omega_body = omega_now;
            let out = sys.step_with_ext(
                PHYSICS_DT_S,
                &VehicleSystemsInput {
                    jd_utc,
                    pos_mci,
                    sun_dir_mci,
                    quat_body_to_mci: q_b2m,
                    omega_body: omega_now,
                    alt_agl_m: hat_m,
                    axial_accel_m_s2: 1.62 * (has_contact as u8 as f64),
                    main_throttle: 0.0,
                    gimbal_activity: 0.0,
                    active_rcs_mask: 0,
                    settling_rcs_active: false,
                    footpad_normal_forces_n: footpad_f,
                },
                &VehicleSystemsExtInput {
                    alpha_body,
                    terrain_ground_h_m: gz_c,
                    landed_contacts: st.active_contacts,
                    rw_torque_req_body_nm: [0.0; 3],
                    sim_phase_tag: Some(self.phase.label()),
                },
            );
            self.last_systems_step_ms = t0.elapsed().as_secs_f64() * 1000.0;
            self.last_parasitic_force_body_n = out.parasitic_force_body_n;
            self.last_parasitic_torque_body_nm = out.parasitic_torque_body_nm;
            self.state.main_prop_kg = sys.mass_ledger.main_prop_total_kg();
            self.state.he_kg = sys.mass_ledger.he_and_rcs_total_kg();
            let shorten = sys.health.crush_core.leg_shortening_m();
            for i in 0..6.min(self.contact_probes.len()) {
                self.contact_probes[i].pos_body_m[2] = self.base_footpad_z_m[i] + shorten[i];
            }
        }

        if !(pos_mci[0].is_finite() && cs_vel[0].is_finite() && cs_quat[0].is_finite()) {
            self.any_non_finite = true;
        }
        let telem = PdiTelemetry {
            t_s: self.state.t_s,
            phase: self.phase,
            alt_agl_m: hat_m,
            hat_m,
            v_vert_mps: cs_vel[2],
            v_horiz_mps: cs_vel[0].hypot(cs_vel[1]),
            range_to_site_m: range_m,
            throttle: 0.0,
            main_prop_kg: self.state.main_prop_kg,
            tilt_deg: tilt,
            pos_mci,
            vel_mci,
            quat_body_to_mci: q_b2m,
            rcs_firing: 0,
            max_leg_load_n: st.max_normal_force_n,
            footpad_contacts: st.active_contacts,
        };
        self.last_telem = telem;
        telem
    }

    /// Run headless from PDI until `LandedRest` (or `max_sim_s`) and return the full summary.
    pub fn run_to_rest(&mut self, max_sim_s: f64) -> PdiSummary {
        let max_ticks = (max_sim_s / PHYSICS_DT_S).ceil() as usize;
        for tick in 0..max_ticks {
            let t = self.step_200hz();
            if tick % 20_000 == 0 && std::env::var("NOVA_PDI_TRACE").as_deref() == Ok("1") {
                eprintln!(
                    "  t={:6.1}s phase={:?} alt={:8.1}m hat={:7.1}m rng={:8.1}m vh={:6.1} vv={:+6.1} thr={:.2} prop={:5.1}kg tilt={:5.1}",
                    t.t_s, t.phase, t.alt_agl_m, t.hat_m, t.range_to_site_m, t.v_horiz_mps, t.v_vert_mps, t.throttle, t.main_prop_kg, t.tilt_deg
                );
            }
            if self.phase == PdiPhase::LandedRest {
                break;
            }
        }
        self.summary()
    }

    pub fn summary(&self) -> PdiSummary {
        let surface = TerrainEvalEnuSurface::new(
            &self.terrain_eval,
            self.site_lat_deg,
            self.site_lon_east_deg,
        );
        let mut clear_mm = [0.0_f64; 6];
        let (landing_offset_m, settled_tilt_deg, settled_speed_mps) =
            if let Some(ref cs) = self.contact_state {
                for i in 0..6 {
                    let fp_w = quat_rotate(cs.quat, FOOTPADS_BODY_M[i]);
                    let px = cs.pos_m[0] + fp_w[0];
                    let py = cs.pos_m[1] + fp_w[1];
                    let sole_z = cs.pos_m[2] + fp_w[2] - 0.16;
                    let (gz, _) = surface.query_enu(px, py);
                    clear_mm[i] = (sole_z - gz) * 1000.0;
                }
                (
                    cs.pos_m[0].hypot(cs.pos_m[1]),
                    cs.tilt_deg(),
                    norm3(cs.vel_mps),
                )
            } else {
                (self.last_telem.range_to_site_m, self.last_telem.tilt_deg, self.last_telem.v_horiz_mps)
            };

        PdiSummary {
            site_lat_deg: self.site_lat_deg,
            site_lon_east_deg: self.site_lon_east_deg,
            pdi_alt_m: self.pdi_alt_m,
            pdi_speed_mps: self.pdi_speed_mps,
            flight_duration_s: self.state.t_s,
            touchdown_t_s: self.touchdown_t_s.unwrap_or(self.state.t_s),
            prop_used_kg: MAIN_PROP_INITIAL_KG - self.state.main_prop_kg,
            prop_remaining_kg: self.state.main_prop_kg,
            landing_offset_m,
            touchdown_v_vert_mps: self.touchdown_v_vert_mps,
            touchdown_v_horiz_mps: self.touchdown_v_horiz_mps,
            peak_leg_load_n: self.peak_leg_load_n,
            peak_leg_loads_n: self.peak_leg_loads_n,
            max_tilt_deg: self.max_tilt_deg,
            settled_tilt_deg,
            settled_speed_mps,
            settled_footpad_clearance_mm: clear_mm,
            any_non_finite: self.any_non_finite,
            landed_rest: self.phase == PdiPhase::LandedRest,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::terrain_eval::AnalyticHeightProvider;

    #[test]
    fn closed_loop_pdi_to_touchdown_lands_at_nominal_and_offsite_sites() {
        for &(lat, lon) in &[(7.5, -58.9), (8.2, -58.9)] {
            let te = TerrainEval::new(
                AnalyticHeightProvider { base_height_m: -1760.0 },
                lat,
                lon,
                8,
            );
            let mut sim = PdiDescentSim::new(lat, lon, te, Vec::new());
            let s = sim.run_to_rest(1200.0);
            println!(
                "PDI_SIM site=({:.2},{:.2}) landed={} T={:.1}s td={:.1}s prop_used={:.1}kg rem={:.1}kg off={:.1}m td_vv={:.2}m/s td_vh={:.2}m/s peak_F={:.0}N tilt={:.2}deg pads_mm={:?}",
                s.site_lat_deg, s.site_lon_east_deg, s.landed_rest, s.flight_duration_s,
                s.touchdown_t_s, s.prop_used_kg, s.prop_remaining_kg, s.landing_offset_m,
                s.touchdown_v_vert_mps, s.touchdown_v_horiz_mps, s.peak_leg_load_n,
                s.settled_tilt_deg, s.settled_footpad_clearance_mm
            );
            assert!(!s.any_non_finite, "NaN/Inf in PDI sim");
            assert!(s.landed_rest, "did not reach LandedRest at ({lat},{lon})");
            assert!(s.prop_remaining_kg > 10.0, "ran out of propellant: {}", s.prop_remaining_kg);
            assert!(s.touchdown_v_vert_mps.abs() < 3.5, "hard vertical touchdown: {}", s.touchdown_v_vert_mps);
            assert!(s.settled_tilt_deg < 20.0, "tipped over: {}", s.settled_tilt_deg);
            let max_6 = s.peak_leg_loads_n.iter().copied().fold(0.0_f64, f64::max);
            assert!(
                (s.peak_leg_load_n - max_6).abs() < 1e-3,
                "peak_leg_load_n ({}) must match max of 6 legs ({})",
                s.peak_leg_load_n,
                max_6
            );
        }
    }

    #[test]
    fn rcah_manual_torque_changes_omega_and_depletes_propellant_with_autopilot_disconnected() {
        let te = TerrainEval::new(
            AnalyticHeightProvider { base_height_m: -1760.0 },
            7.5,
            -58.9,
            8,
        );
        let mut sim = PdiDescentSim::new(7.5, -58.9, te, Vec::new());
        let rcs_before = sim.state_rcs_prop_kg();
        let main_before = sim.state.main_prop_kg;
        sim.set_manual_control(ManualControlInput {
            active: true,
            rcah_enabled: true,
            rcs_enabled: true,
            precision_mode: false,
            pitch_cmd: 1.0,
            yaw_cmd: 0.0,
            roll_cmd: 0.0,
            trans_body: [0.0; 3],
            throttle: 0.0,
            ..Default::default()
        });
        for _ in 0..400 {
            let last = sim.step_200hz();
            assert_eq!(last.throttle, 0.0, "autopilot must not write throttle in manual mode");
        }
        let omega = sim.state_omega_body();
        assert!(omega[0] < -0.01, "positive pitch stick must drive negative omega_x (pilot.rs), got {:?}", omega);
        assert!(sim.state_rcs_prop_kg() < rcs_before, "RCS helium propellant must deplete during manual torque");
        assert!((sim.state.main_prop_kg - main_before).abs() < 1e-9, "main prop must stay unchanged at 0% throttle");
        assert!(sim.last_rcs_mask() != 0, "RCS firing mask must be non-zero during pitch torque");
    }

    #[test]
    fn manual_main_throttle_lifts_off_against_lunar_gravity() {
        let te = TerrainEval::new(
            AnalyticHeightProvider { base_height_m: -1760.0 },
            7.5,
            -58.9,
            8,
        );
        let mut sim = PdiDescentSim::new(7.5, -58.9, te, Vec::new());
        let summary = sim.run_to_rest(1200.0);
        assert!(summary.landed_rest);
        let hat0 = sim.last_telem.hat_m;
        let prop0 = sim.state.main_prop_kg;

        sim.set_manual_control(ManualControlInput {
            active: true,
            rcah_enabled: true,
            rcs_enabled: true,
            precision_mode: false,
            pitch_cmd: 0.0,
            yaw_cmd: 0.0,
            roll_cmd: 0.0,
            trans_body: [0.0; 3],
            throttle: 1.0,
            ..Default::default()
        });
        let telem = sim.advance_sim_s(2.0);
        assert!(telem.v_vert_mps > 2.0, "100% throttle must accelerate spacecraft upward, got vv={}", telem.v_vert_mps);
        assert!(telem.hat_m > hat0 + 1.5, "spacecraft must lift off surface: hat0={hat0}, hat={}", telem.hat_m);
        assert!(sim.state.main_prop_kg < prop0 - 0.5, "main engine must consume propellant");
        assert_ne!(sim.phase, PdiPhase::LandedRest, "phase must exit LandedRest on liftoff");
    }

    #[test]
    fn manual_ground_torque_on_landed_rest_never_penetrates_terrain_or_boulder() {
        let te = TerrainEval::new(
            AnalyticHeightProvider { base_height_m: -1760.0 },
            7.5,
            -58.9,
            8,
        );
        let boulders = vec![BoulderCollider {
            base_enu_m: [1.6, 0.0, 0.0],
            radius_m: 0.55,
            full_height_m: 0.85,
            embed_frac: 0.25,
        }];
        let mut sim = PdiDescentSim::new(7.5, -58.9, te, boulders);
        let summary = sim.run_to_rest(1200.0);
        assert!(summary.landed_rest);

        sim.set_manual_control(ManualControlInput {
            active: true,
            rcah_enabled: false,
            rcs_enabled: true,
            precision_mode: false,
            pitch_cmd: 1.0,
            yaw_cmd: 1.0,
            roll_cmd: 1.0,
            trans_body: [1.0, 0.0, 0.0],
            throttle: 0.0,
            ..Default::default()
        });
        let te_check = TerrainEval::new(
            AnalyticHeightProvider { base_height_m: -1760.0 },
            7.5,
            -58.9,
            8,
        );
        let surface = TerrainEvalEnuSurface::new(&te_check, 7.5, -58.9);
        for _ in 0..600 {
            sim.step_200hz();
            if let Some(ref cs) = sim.contact_state {
                for probe in &sim.contact_probes {
                    let r_w = quat_rotate(cs.quat, probe.pos_body_m);
                    let px = cs.pos_m[0] + r_w[0];
                    let py = cs.pos_m[1] + r_w[1];
                    let sole_z = cs.pos_m[2] + r_w[2] - probe.radius_m;
                    let (gz, _) = surface.query_enu(px, py);
                    assert!(
                        sole_z >= gz - 0.025,
                        "probe penetrated terrain under manual ground torque: sole_z={sole_z:.4} < gz={gz:.4}"
                    );
                }
            }
        }
    }

    #[test]
    fn manual_pitch_and_yaw_sign_parity_between_rcs_and_tvc() {
        let make_sim = || {
            PdiDescentSim::new_with_situation(
                7.5,
                -58.9,
                SimStartSituation::Orbit {
                    apolune_alt_m: 120_000.0,
                    perilune_alt_m: 100_000.0,
                    inclination_deg: 28.5,
                },
                TerrainEval::new(AnalyticHeightProvider { base_height_m: 0.0 }, 7.5, -58.9, 8),
                vec![],
            )
        };
        for &(pitch, yaw) in &[(1.0, 0.0), (0.0, 1.0)] {
            // (a) RCS alone
            let mut s_rcs = make_sim();
            s_rcs.set_manual_control(ManualControlInput {
                active: true,
                rcah_enabled: true,
                rcs_enabled: true,
                pitch_cmd: pitch,
                yaw_cmd: yaw,
                throttle: 0.0,
                ..Default::default()
            });
            s_rcs.advance_sim_s(0.5);
            let w_rcs = s_rcs.state_omega_body();

            // (b) VR900 TVC alone (RCS disabled)
            let mut s_tvc = make_sim();
            s_tvc.set_manual_control(ManualControlInput {
                active: true,
                rcah_enabled: true,
                rcs_enabled: false,
                pitch_cmd: pitch,
                yaw_cmd: yaw,
                throttle: 1.0,
                ..Default::default()
            });
            s_tvc.advance_sim_s(0.5);
            let w_tvc = s_tvc.state_omega_body();

            if pitch > 0.0 {
                assert!(w_rcs[0] < -1e-4 && w_tvc[0] < -1e-4, "pitch sign mismatch rcs={w_rcs:?} tvc={w_tvc:?}");
            }
            if yaw > 0.0 {
                assert!(w_rcs[1] > 1e-4 && w_tvc[1] > 1e-4, "yaw sign mismatch rcs={w_rcs:?} tvc={w_tvc:?}");
            }
        }
    }

    #[test]
    fn vr900_tvc_rcah_converges_monotonically_at_100pct_throttle() {
        for &rcs_on in &[false, true] {
            let mut sim = PdiDescentSim::new_with_situation(
                7.5,
                -58.9,
                SimStartSituation::Orbit {
                    apolune_alt_m: 120_000.0,
                    perilune_alt_m: 100_000.0,
                    inclination_deg: 28.5,
                },
                TerrainEval::new(AnalyticHeightProvider { base_height_m: 0.0 }, 7.5, -58.9, 8),
                vec![],
            );
            // Latch Hold at current orientation, then perturb pitch +10 deg and yaw +10 deg.
            sim.set_manual_control(ManualControlInput {
                active: true,
                rcah_enabled: true,
                rcs_enabled: rcs_on,
                rcah_mode: RcahHoldMode::Hold,
                throttle: 1.0,
                ..Default::default()
            });
            let q_target = sim.state.attitude;
            let z_target = q_target.rotate(Vec3::new(0.0, 0.0, 1.0));
            let _ = sim.step_200hz();
            let half = (10.0_f64.to_radians()) * 0.5;
            let qt = [q_target.w, q_target.x, q_target.y, q_target.z];
            let dq_p = [half.cos(), half.sin(), 0.0, 0.0];
            let dq_y = [half.cos(), 0.0, half.sin(), 0.0];
            let q_pert = quat_mul(qt, quat_mul(dq_p, dq_y));
            sim.state.attitude =
                BodyAttitude::from_components(q_pert[0], q_pert[1], q_pert[2], q_pert[3]).unwrap();
            sim.state.omega_body = AngularRate(Vec3::ZERO);

            // Centerline TVC has pitch/yaw authority (pointing error); full 3-axis includes roll via RCS.
            let err_deg = |s: &PdiDescentSim<AnalyticHeightProvider>| -> f64 {
                if rcs_on {
                    let qe = quat_error_body(s.state.attitude, q_target);
                    (2.0 * (qe.x * qe.x + qe.y * qe.y + qe.z * qe.z).sqrt().min(1.0).asin()).to_degrees()
                } else {
                    let z_now = s.state.attitude.rotate(Vec3::new(0.0, 0.0, 1.0));
                    (z_now.x * z_target.x + z_now.y * z_target.y + z_now.z * z_target.z)
                        .clamp(-1.0, 1.0)
                        .acos()
                        .to_degrees()
                }
            };
            let e0 = err_deg(&sim);
            assert!(e0 > 12.0, "expected ~14 deg combined initial offset, got {e0:.2}");
            let mut prev_e = e0;
            for step_idx in 0..16 {
                sim.advance_sim_s(0.5);
                let e = err_deg(&sim);
                assert!(
                    e <= prev_e + 0.15,
                    "TVC+RCAH (rcs={rcs_on}) must converge monotonically at 100% throttle (step {step_idx}: {prev_e:.2} -> {e:.2} deg)"
                );
                prev_e = e;
            }
            assert!(
                prev_e < 0.25,
                "expected convergence < 0.25 deg after 8 s (rcs={rcs_on}), got {prev_e:.3} deg"
            );
        }
    }

    #[test]
    fn rcah_prograde_and_retrograde_slew_within_2_deg() {
        let mut sim = PdiDescentSim::new_with_situation(
            7.5,
            -58.9,
            SimStartSituation::Orbit {
                apolune_alt_m: 120_000.0,
                perilune_alt_m: 100_000.0,
                inclination_deg: 28.5,
            },
            TerrainEval::new(AnalyticHeightProvider { base_height_m: 0.0 }, 7.5, -58.9, 8),
            vec![],
        );
        // Test PRO slew from 40 deg off prograde (< 2 deg within 25 s).
        let v0 = sim.reference_velocity_mci(VelRefFrame::Orbital);
        let vn0 = normalize3(v0);
        let r0 = normalize3([
            sim.state.position_mci.0.x,
            sim.state.position_mci.0.y,
            sim.state.position_mci.0.z,
        ]);
        let x0 = normalize3(cross3(r0, vn0));
        let q_pro = attitude_from_body_z_x(
            Vec3::new(vn0[0], vn0[1], vn0[2]),
            Vec3::new(x0[0], x0[1], x0[2]),
        );
        let half = (40.0_f64.to_radians()) * 0.5;
        let q_pert_pro = quat_mul([q_pro.w, q_pro.x, q_pro.y, q_pro.z], [half.cos(), half.sin(), 0.0, 0.0]);
        sim.state.attitude =
            BodyAttitude::from_components(q_pert_pro[0], q_pert_pro[1], q_pert_pro[2], q_pert_pro[3]).unwrap();

        let angle_to = |s: &PdiDescentSim<AnalyticHeightProvider>, sign: f64| -> f64 {
            let z_b = s.state.attitude.rotate(Vec3::new(0.0, 0.0, 1.0));
            let v = s.reference_velocity_mci(VelRefFrame::Orbital);
            let vn = normalize3([v[0] * sign, v[1] * sign, v[2] * sign]);
            (z_b.x * vn[0] + z_b.y * vn[1] + z_b.z * vn[2])
                .clamp(-1.0, 1.0)
                .acos()
                .to_degrees()
        };
        assert!((angle_to(&sim, 1.0) - 40.0).abs() < 1.0);

        sim.set_manual_control(ManualControlInput {
            active: true,
            rcah_enabled: true,
            rcs_enabled: true,
            rcah_mode: RcahHoldMode::Prograde,
            vel_frame: VelRefFrame::Orbital,
            throttle: 0.0,
            ..Default::default()
        });
        sim.advance_sim_s(25.0);
        let err_pro = angle_to(&sim, 1.0);
        assert!(err_pro < 2.0, "PRO slew did not reach < 2 deg: got {err_pro:.2} deg");

        // Test RET slew from PRO (~180 deg flip) within 45 s.
        sim.set_manual_control(ManualControlInput {
            active: true,
            rcah_enabled: true,
            rcs_enabled: true,
            rcah_mode: RcahHoldMode::Retrograde,
            vel_frame: VelRefFrame::Orbital,
            throttle: 0.0,
            ..Default::default()
        });
        sim.advance_sim_s(45.0);
        let err_ret = angle_to(&sim, -1.0);
        assert!(err_ret < 2.0, "RET 180 deg slew did not reach < 2 deg: got {err_ret:.2} deg");
    }

    #[test]
    fn mission_epoch_changes_sun_dir_and_utc_clock() {
        let mut sim = PdiDescentSim::new(
            7.5,
            -58.9,
            TerrainEval::new(AnalyticHeightProvider { base_height_m: 0.0 }, 7.5, -58.9, 8),
            vec![],
        );
        let ep_a = crate::ephemeris::SimEpoch::parse_utc_iso("2026-03-14 04:12:00 UTC").unwrap();
        let ep_b = crate::ephemeris::SimEpoch::parse_utc_iso("2026-03-21 16:45:00 UTC").unwrap();
        sim.set_epoch_jd_utc(ep_a.epoch_jd_utc);
        let s_a = sim.current_sun_dir();
        assert_eq!(crate::ephemeris::format_jd_utc(sim.current_jd_utc()), "2026-03-14 04:12:00 UTC");
        sim.set_epoch_jd_utc(ep_b.epoch_jd_utc);
        let s_b = sim.current_sun_dir();
        assert_eq!(crate::ephemeris::format_jd_utc(sim.current_jd_utc()), "2026-03-21 16:45:00 UTC");
        let sep_deg = dot3(s_a, s_b).clamp(-1.0, 1.0).acos().to_degrees();
        assert!(sep_deg > 60.0, "expected > 60 deg Sun shift over 7.5 days, got {sep_deg:.2} deg");
    }

    #[test]
    fn on_rails_kepler_1000x_orbit_accuracy() {
        let mut sim = PdiDescentSim::new_with_situation(
            7.5,
            -58.9,
            SimStartSituation::Orbit {
                apolune_alt_m: 120_000.0,
                perilune_alt_m: 100_000.0,
                inclination_deg: 28.5,
            },
            TerrainEval::new(AnalyticHeightProvider { base_height_m: 0.0 }, 7.5, -58.9, 8),
            vec![],
        );
        let rp = MOON_RADIUS_M + 100_000.0;
        let ra = MOON_RADIUS_M + 120_000.0;
        let a = 0.5 * (rp + ra);
        let period = std::f64::consts::TAU * (a * a * a / MOON_MU_M3_S2).sqrt();
        let r0 = [sim.state.position_mci.0.x, sim.state.position_mci.0.y, sim.state.position_mci.0.z];
        let mut t = 0.0;
        while t < period {
            let dt = (period - t).min(50.0); // 1000x at 20 fps
            sim.advance_on_rails_s(dt);
            t += dt;
        }
        let r1 = [sim.state.position_mci.0.x, sim.state.position_mci.0.y, sim.state.position_mci.0.z];
        let dr = norm3([r1[0] - r0[0], r1[1] - r0[1], r1[2] - r0[2]]);
        assert!(dr < 1.0, "on-rails 1000x period closure dr={dr:.4} m");
        assert!((sim.state.t_s - period).abs() < 1e-6);
    }
}

    #[test]
    fn spawn_in_orbit_100x120_initializes_true_keplerian_state() {
        let mut sim = PdiDescentSim::new_with_situation(
            7.5,
            301.1,
            SimStartSituation::Orbit {
                apolune_alt_m: 120_000.0,
                perilune_alt_m: 100_000.0,
                inclination_deg: 28.5,
            },
            TerrainEval::new(crate::terrain_eval::AnalyticHeightProvider { base_height_m: 0.0 }, 7.5, 301.1, 8),
            vec![],
        );
        let t0 = sim.last_telem;
        assert_eq!(t0.phase, PdiPhase::Orbit);
        assert!(
            (99_500.0..=120_500.0).contains(&t0.hat_m),
            "expected 100-120 km orbit altitude, got {} m",
            t0.hat_m
        );
        assert!(
            (1_620.0..=1_640.0).contains(&t0.v_horiz_mps),
            "expected 1620-1640 m/s Keplerian perilune speed, got {} m/s",
            t0.v_horiz_mps
        );
        assert!(
            t0.v_vert_mps.abs() < 10.0,
            "expected |V/S| < 10 m/s at perilune, got {} m/s",
            t0.v_vert_mps
        );
        assert_eq!(t0.throttle, 0.0);
        sim.set_manual_control(ManualControlInput {
            active: true,
            rcah_enabled: true,
            rcs_enabled: true,
            throttle: 0.0,
            ..Default::default()
        });
        let t1 = sim.advance_sim_s(5.0);
        assert_eq!(t1.phase, PdiPhase::Orbit);
        assert!(t1.v_vert_mps.abs() < 10.0);
        assert!((99_500.0..=120_500.0).contains(&t1.hat_m));
    }

    #[test]
    fn non_default_site_and_situations_change_spawn_state() {
        let lat = 23.7;
        let lon_east = 312.6;
        let sim_orb = PdiDescentSim::new_with_situation(
            lat,
            lon_east,
            SimStartSituation::Orbit {
                apolune_alt_m: 120_000.0,
                perilune_alt_m: 100_000.0,
                inclination_deg: 25.0,
            },
            TerrainEval::new(crate::terrain_eval::AnalyticHeightProvider { base_height_m: 0.0 }, 7.5, 301.1, 8),
            vec![],
        );
        let p = sim_orb.last_telem.pos_mci;
        let r = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
        let spawn_lat = (p[1] / r).asin().to_degrees();
        let spawn_lon = p[2].atan2(p[0]).to_degrees().rem_euclid(360.0);
        assert!((spawn_lat - lat).abs() < 0.05, "spawn_lat={spawn_lat} != {lat}");
        assert!((spawn_lon - lon_east).abs() < 0.05, "spawn_lon={spawn_lon} != {lon_east}");
        assert_eq!(sim_orb.phase, PdiPhase::Orbit);

        let sim_hg = PdiDescentSim::new_with_situation(
            lat,
            lon_east,
            SimStartSituation::HighGate,
            TerrainEval::new(crate::terrain_eval::AnalyticHeightProvider { base_height_m: 0.0 }, 7.5, 301.1, 8),
            vec![],
        );
        assert_eq!(sim_hg.phase, PdiPhase::Approach);
        assert!((sim_hg.last_telem.hat_m - 2_500.0).abs() < 25.0);

        let sim_hover = PdiDescentSim::new_with_situation(
            lat,
            lon_east,
            SimStartSituation::TerminalHover,
            TerrainEval::new(crate::terrain_eval::AnalyticHeightProvider { base_height_m: 0.0 }, 7.5, 301.1, 8),
            vec![],
        );
        assert_eq!(sim_hover.phase, PdiPhase::TerminalDescent);
        assert!((sim_hover.last_telem.hat_m - 80.0).abs() < 5.0);

        let sim_landed = PdiDescentSim::new_with_situation(
            lat,
            lon_east,
            SimStartSituation::Landed,
            TerrainEval::new(crate::terrain_eval::AnalyticHeightProvider { base_height_m: 0.0 }, 7.5, 301.1, 8),
            vec![],
        );
        assert_eq!(sim_landed.phase, PdiPhase::LandedRest);
        assert!(sim_landed.last_telem.hat_m < 1.0);
    }
