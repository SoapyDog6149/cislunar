//! Vehicle and Moon reference constants (handoff §3.1).

pub const MOON_RADIUS_M: f64 = 1_737_400.0;
pub const MOON_MU_M3_S2: f64 = 4.902_800_066e12;
pub const MOON_SIDEREAL_RATE_RAD_S: f64 = 2.661_699_5e-6;

pub const DRY_MASS_KG: f64 = 940.0;
pub const MAIN_PROP_INITIAL_KG: f64 = 960.0;
pub const WET_MASS_KG: f64 = 1_900.0;
pub const RCS_HE_INITIAL_KG: f64 = 18.0;

pub const VR900_MAX_THRUST_N: f64 = 4_000.0;
pub const VR900_ISP_S: f64 = 335.0;
/// Deep-throttle band (fraction of max thrust).
pub const VR900_THROTTLE_MIN: f64 = 0.40;
pub const VR900_THROTTLE_MAX: f64 = 1.00;
pub const TVC_GIMBAL_LIMIT_RAD: f64 = 8.0 * core::f64::consts::PI / 180.0;
pub const TVC_SERVO_TIME_CONSTANT_S: f64 = 0.045;

/// Standard gravity for Isp mass-flow (m/s²).
pub const G0_M_S2: f64 = 9.80665;

/// Inertia (kg·m²), wet → dry.
pub const IXX_WET_DRY: (f64, f64) = (2_200.0, 1_580.0);
pub const IYY_WET_DRY: (f64, f64) = (2_200.0, 1_580.0);
pub const IZZ_WET_DRY: (f64, f64) = (800.0, 620.0);
/// Axial CG, body z (m), wet → dry.
pub const CG_Z_WET_DRY_M: (f64, f64) = (0.12, -0.32);

/// Six hexagonal landing footpads (m), body frame (matched to Nova-C IM-1/IM-3 glTF mesh, r ≈ 2.01 m).
pub const FOOTPADS_BODY_M: [[f64; 3]; 6] = [
    [ 2.0125,  0.0319, -1.92],
    [ 1.0058,  1.7745, -1.92],
    [-1.0067,  1.7739, -1.92],
    [-2.0125,  0.0308, -1.92],
    [-1.0058, -1.7118, -1.92],
    [ 1.0067, -1.7112, -1.92],
];

/// Fixed physics step (handoff Phase 1: 200 Hz).
pub const PHYSICS_HZ: f64 = 200.0;
pub const PHYSICS_DT_S: f64 = 1.0 / PHYSICS_HZ;

/// Nominal DOI: circular altitude and target periapsis altitude (m).
pub const DOI_CIRCULAR_ALT_M: f64 = 100_000.0;
pub const DOI_TARGET_PE_ALT_M: f64 = 15_250.0;
