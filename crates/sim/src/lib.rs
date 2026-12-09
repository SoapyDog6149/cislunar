//! Nova-C IM-3 simulation crate — Phase 1 deterministic 6-DOF core.
//!
//! - Fixed-step RK4 at 200 Hz (`constants::PHYSICS_DT_S`).
//! - Body-mounted RCS (approximate 4-quad layout) + TVC.
//! - Point-mass lunar gravity; spherical Moon radius for altitude.
//! - Locked pilot pitch/yaw/roll ↔ body-axis mapping (see `pilot`).
//! - Headless tests only; no GPU, no guidance (PVG/MEKF are Phase 2).

pub mod actuators;
pub mod constants;
pub mod dynamics;
pub mod frames;
pub mod log;
pub mod orbit;
pub mod pilot;
pub mod rcs_layout;

pub use actuators::{
    rcs_force_torque_body, rcs_torque_body, tvc_thrust_body, tvc_torque_body, GimbalAngles,
    RcsLayout, RcsThruster, TvcGeometry,
};
pub use dynamics::{
    angular_momentum_mci, main_thrust_n, mass_properties, step, step_with_external_torque,
    ActuatorCommand, InertiaDiag, MassProperties, Vehicle, VehicleState,
};
pub use frames::{
    attitude_from_body_z_x, torque_from, AngularRate, Attitude, Body, BodyAttitude, Force,
    Frame, LeverArm, Lvlh, MoonCentered, Position, Torque, Vec3, Velocity,
};
pub use log::BurnLog;
pub use orbit::{doi_delta_v_analytic, osculating, OsculatingElements};
pub use pilot::{BodyAxis, PilotChannel};
pub use rcs_layout::{
    approximate_nova_c_rcs_layout, RCS_QUAD_ARM_M, RCS_QUAD_Z_M, RCS_THRUSTER_THRUST_N,
};

#[cfg(test)]
mod tests;
