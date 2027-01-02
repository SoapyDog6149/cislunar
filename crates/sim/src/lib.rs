//! Nova-C simulation crate — Phase 2 GNC on the Phase 1 6-DOF plant.
//!
//! - Fixed-step RK4 at 200 Hz (`constants::PHYSICS_DT_S`).
//! - Body-mounted RCS (approximate 4-quad layout) + TVC + optional actuator lag.
//! - Gravity: point-mass / GRAIL low-degree / mascons-TBD.
//! - Guidance: 3D PVG + 2D bilinear tangent (planar baseline), ZEM/ZEV, DOI closed-loop.
//! - 15-state MEKF (ideal consistency; ASSUMED noise when enabled).
//! - Headless tests only; no GPU / cockpit UI (Phase 3–4).

pub mod actuators;
pub mod aero;
pub mod attitude_ctrl;
pub mod config;
pub mod constants;
pub mod craft;
pub mod crash;
pub mod dynamics;
pub mod earth_env;
pub mod entry_recovery;
pub mod ephemeris;
pub mod flight_computer;
pub mod frames;
pub mod gravity;
pub mod hil;
pub mod maneuver;
pub mod monte_carlo;
pub mod nbody;
pub mod guidance;
pub mod log;
pub mod lunar_regions;
pub mod mass_properties;
pub mod stage4_addendum;
pub mod mekf;
pub mod mission;
pub mod orbit;
pub mod pilot;
pub mod rcs_layout;
pub mod replay;
pub mod schematics;
pub mod collider;
pub mod contact;
pub mod pdi_sim;
pub mod servo;
pub mod systems;
pub mod terrain_eval;

pub use actuators::{
    rcs_force_torque_body, rcs_torque_body, tvc_thrust_body, tvc_torque_body, GimbalAngles,
    RcsLayout, RcsThruster, TvcGeometry,
};
pub use attitude_ctrl::{
    allocate_rcs_torque, attitude_torque_cmd, command_from_mode, quat_error_body, AttitudeCommand,
    AttitudeGains, ManualCommand, PilotMode,
};
pub use config::{
    AssumptionToggles, GateConditions, GravityMode, GuidanceLawKind, LandingSite, PresetKind,
    RunConfig, SensorMode,
};
pub use dynamics::{
    angular_momentum_mci, main_thrust_n, mass_properties, step, step_with_external_torque,
    step_with_mass_props, ActuatorCommand, InertiaDiag, MassProperties, Vehicle, VehicleState,
};
pub use frames::{
    attitude_from_body_z_x, torque_from, AngularRate, Attitude, Body, BodyAttitude, Force, Frame,
    LeverArm, Lvlh, MoonCentered, Position, Torque, Vec3, Velocity,
};
pub use gravity::{GrailLowDegree, GravityModel, GRAIL_R_REF_M};
pub use guidance::{
    bilinear_steering_plane, run_doi_closed_loop, Bilinear2dSolution, Bilinear2dSolver,
    DoiBurnResult, HazardFlag, Pvg3dProblem, Pvg3dSolution, Pvg3dSolver, PvgSolveStatus,
    ZemZevCommand, ZemZevGuidance,
};
pub use log::BurnLog;
pub use mekf::Mekf;
pub use mission::{evaluate_gates, GateStatus, GncMode, MissionMode};
pub use orbit::{doi_delta_v_analytic, osculating, propagate_kepler, OsculatingElements};
pub use pdi_sim::{RcahHoldMode, VelRefFrame};
pub use pilot::{BodyAxis, PilotChannel};
pub use rcs_layout::{
    approximate_nova_c_rcs_layout, RCS_QUAD_ARM_M, RCS_QUAD_Z_M, RCS_THRUSTER_THRUST_N,
};
pub use servo::ActuatorLagState;
pub use systems::{
    AnomalyEvent, FaultCommand, MassLedger, RealismPreset, ResourceId, VehicleSystemsConfig,
    VehicleSystemsState,
};

#[cfg(test)]
mod tests;
#[cfg(test)]
mod phase10_tests;
#[cfg(test)]
mod phase14b_tests;
