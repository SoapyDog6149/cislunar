//! Nova-C IM-3 simulation crate.
//!
//! Phase 0 scope: **type-level frame and torque contracts only.**
//! There is no integrator, no RCS dynamics, no guidance and no rendering here.
//! See `docs/design-frame-torque-contracts.md`.
//!
//! Conventions (engineering handoff §2.1, §3.1):
//! - Body frame `B`: `+x_B` starboard/right, `+y_B` dorsal/top, `+z_B` thrust/nose.
//!   Right-handed (`x_B × y_B = z_B`).
//! - Simulation state is `f64`, positions in a Moon-centered frame.

use core::marker::PhantomData;
use core::ops::{Add, Neg, Sub};

/// Marker trait for a reference frame. Implemented only by the zero-sized
/// frame tags below, so a `Vec3<F>` can never be silently mixed with a
/// `Vec3<G>` for `F != G`.
pub trait Frame: Copy + core::fmt::Debug + 'static {}

/// Moon-centered inertial-like frame used for simulation state (MCI).
/// Whether it is strictly inertial or Moon-fixed is fixed in Phase 1; the tag
/// only guarantees it is not the body or LVLH frame.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MoonCentered;
impl Frame for MoonCentered {}

/// Spacecraft body frame: `+x_B` starboard, `+y_B` dorsal, `+z_B` thrust/nose.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Body;
impl Frame for Body {}

/// Local-vertical / local-horizontal frame. LVLH Euler pitch/yaw/roll live
/// here and are **display/guidance quantities**, never body rates.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Lvlh;
impl Frame for Lvlh {}

/// A 3-vector whose reference frame is carried in the type.
#[derive(Debug)]
pub struct Vec3<F: Frame> {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    _frame: PhantomData<F>,
}

impl<F: Frame> Clone for Vec3<F> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<F: Frame> Copy for Vec3<F> {}

impl<F: Frame> PartialEq for Vec3<F> {
    fn eq(&self, other: &Self) -> bool {
        self.x == other.x && self.y == other.y && self.z == other.z
    }
}

impl<F: Frame> Vec3<F> {
    pub const ZERO: Self = Self::new(0.0, 0.0, 0.0);

    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z, _frame: PhantomData }
    }

    pub fn dot(self, rhs: Self) -> f64 {
        self.x * rhs.x + self.y * rhs.y + self.z * rhs.z
    }

    /// Right-handed cross product; result stays in the same frame.
    pub fn cross(self, rhs: Self) -> Self {
        Self::new(
            self.y * rhs.z - self.z * rhs.y,
            self.z * rhs.x - self.x * rhs.z,
            self.x * rhs.y - self.y * rhs.x,
        )
    }

    pub fn scale(self, s: f64) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }

    pub fn norm(self) -> f64 {
        self.dot(self).sqrt()
    }
}

impl<F: Frame> Add for Vec3<F> {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self::new(self.x + rhs.x, self.y + rhs.y, self.z + rhs.z)
    }
}
impl<F: Frame> Sub for Vec3<F> {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        Self::new(self.x - rhs.x, self.y - rhs.y, self.z - rhs.z)
    }
}
impl<F: Frame> Neg for Vec3<F> {
    type Output = Self;
    fn neg(self) -> Self {
        self.scale(-1.0)
    }
}

// ---------------------------------------------------------------------------
// Physical quantities. Each is a distinct type so that, e.g., a force can
// never be passed where a torque is expected, even within one frame.
// ---------------------------------------------------------------------------

macro_rules! quantity {
    ($(#[$m:meta])* $name:ident) => {
        $(#[$m])*
        #[derive(Clone, Copy, Debug, PartialEq)]
        pub struct $name<F: Frame>(pub Vec3<F>);
    };
}

quantity!(
    /// Position (m).
    Position
);
quantity!(
    /// Lever arm from the instantaneous centre of mass to a point of force
    /// application (m).
    LeverArm
);
quantity!(
    /// Force (N).
    Force
);
quantity!(
    /// Torque (N·m).
    Torque
);
quantity!(
    /// Angular velocity (rad/s) of the body relative to the frame the
    /// components are expressed in (always `Body` for body rates).
    AngularRate
);

/// `τ = r × F`, all in one frame.
pub fn torque_from<F: Frame>(r: LeverArm<F>, f: Force<F>) -> Torque<F> {
    Torque(r.0.cross(f.0))
}

// ---------------------------------------------------------------------------
// Attitude: unit quaternion with explicit from/to frames.
// ---------------------------------------------------------------------------

/// Hamilton quaternion, scalar-first `(w, x, y, z)`.
///
/// `Attitude<From, To>` re-expresses a vector given in `From` into `To`:
/// `v_To = q ⊗ v_From ⊗ q*`. The prototype mixed body-frame and inertial
/// attitude; the two type parameters make that a compile error.
#[derive(Debug)]
pub struct Attitude<From: Frame, To: Frame> {
    pub w: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    _frames: PhantomData<(From, To)>,
}

impl<A: Frame, B: Frame> Clone for Attitude<A, B> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<A: Frame, B: Frame> Copy for Attitude<A, B> {}

impl<A: Frame, B: Frame> Attitude<A, B> {
    pub const IDENTITY: Self = Self { w: 1.0, x: 0.0, y: 0.0, z: 0.0, _frames: PhantomData };

    /// Constructs and normalises. Returns `None` for a zero/non-finite quaternion.
    pub fn from_components(w: f64, x: f64, y: f64, z: f64) -> Option<Self> {
        let n = (w * w + x * x + y * y + z * z).sqrt();
        if !(n.is_finite() && n > 0.0) {
            return None;
        }
        Some(Self { w: w / n, x: x / n, y: y / n, z: z / n, _frames: PhantomData })
    }

    /// Reverse direction: `Attitude<To, From>`.
    pub fn inverse(self) -> Attitude<B, A> {
        Attitude { w: self.w, x: -self.x, y: -self.y, z: -self.z, _frames: PhantomData }
    }

    /// Rotate a vector from `A` into `B`.
    pub fn rotate(self, v: Vec3<A>) -> Vec3<B> {
        let u = Vec3::<A>::new(self.x, self.y, self.z);
        let t = u.cross(v).scale(2.0);
        let r = v + t.scale(self.w) + u.cross(t);
        Vec3::new(r.x, r.y, r.z)
    }
}

impl<B: Frame, C: Frame> Attitude<B, C> {
    /// Compose: apply `self` (B→C) after `rhs` (A→B).
    pub fn then_after<A: Frame>(self, rhs: Attitude<A, B>) -> Attitude<A, C> {
        let (w1, x1, y1, z1) = (self.w, self.x, self.y, self.z);
        let (w2, x2, y2, z2) = (rhs.w, rhs.x, rhs.y, rhs.z);
        Attitude {
            w: w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            x: w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            y: w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            z: w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            _frames: PhantomData,
        }
    }
}

/// Attitude of the body relative to the Moon-centered frame.
pub type BodyAttitude = Attitude<Body, MoonCentered>;

// ---------------------------------------------------------------------------
// Pilot / control channels. A channel is NOT a body axis.
// ---------------------------------------------------------------------------

/// Pilot attitude-rate channels (handoff §4.2 B: `W/S` pitch, `A/D` yaw,
/// `Q/E` roll). Prototype bug: pitch was sent to `targetWy` and yaw to
/// `targetWx`, and LVLH Euler angles were mixed with body rates.
///
/// Which body axis each channel drives is deliberately **not encoded** until
/// the Phase 1 sign tests fix it against the TVC/RCS geometry below.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PilotChannel {
    Pitch,
    Yaw,
    Roll,
}

/// Body-axis index for rates and torques, named by axis, never by channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyAxis {
    /// `+x_B` starboard/right.
    XStarboard,
    /// `+y_B` dorsal/top.
    YDorsal,
    /// `+z_B` thrust/nose.
    ZNose,
}

// ---------------------------------------------------------------------------
// TVC
// ---------------------------------------------------------------------------

/// Main-engine thrust vector control geometry, body frame.
///
/// Handoff: `r_gimbal = [0, 0, l_z]`, `l_z < 0`; gimbal pivot `z = -1.52 m`.
/// `l_z` is measured from the instantaneous CG, which migrates
/// `+0.12 m → -0.32 m` (wet → dry), so `l_z = z_pivot − z_cg`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TvcGeometry {
    /// Gimbal pivot location in body coordinates (m).
    pub pivot_body: Position<Body>,
}

impl TvcGeometry {
    pub const PIVOT_Z_M: f64 = -1.52;

    pub const fn handoff_nominal() -> Self {
        Self { pivot_body: Position(Vec3::new(0.0, 0.0, Self::PIVOT_Z_M)) }
    }

    /// Lever arm from the CG to the gimbal pivot.
    pub fn lever_arm_from_cg(&self, cg_body: Position<Body>) -> LeverArm<Body> {
        LeverArm(self.pivot_body.0 - cg_body.0)
    }
}

/// Gimbal deflection commands. The sign definitions are the handoff's:
/// `δ_p > 0 ⇒ F_x > 0` and `δ_y > 0 ⇒ F_y < 0`.
/// Note the labels: `δ_p` ("gimbal pitch") tilts thrust toward `+x_B` and
/// produces torque about `y_B`; `δ_y` ("gimbal yaw") produces torque about
/// `x_B`. See the design note before mapping pilot channels onto these.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GimbalAngles {
    pub delta_p_rad: f64,
    pub delta_y_rad: f64,
}

/// Thrust direction in body for gimbal angles, with the handoff sign rules.
/// Thrust is along `+z_B` at zero gimbal (exhaust goes `-z_B`).
/// Small-angle form is not assumed; exact rotation by the two gimbal angles.
pub fn tvc_thrust_body(thrust_n: f64, g: GimbalAngles) -> Force<Body> {
    let (sp, cp) = g.delta_p_rad.sin_cos();
    let (sy, cy) = g.delta_y_rad.sin_cos();
    // +δ_p tilts toward +x_B; +δ_y tilts toward −y_B.
    Force(Vec3::new(thrust_n * sp * cy, -thrust_n * sy, thrust_n * cp * cy))
}

/// `τ_TVC = r_gimbal × F` in body.
/// With `r = [0, 0, l_z]`: `τ = [−l_z F_y, +l_z F_x, 0]`.
pub fn tvc_torque_body(lever_arm: LeverArm<Body>, thrust: Force<Body>) -> Torque<Body> {
    torque_from(lever_arm, thrust)
}

// ---------------------------------------------------------------------------
// RCS: body-mounted thruster pods only. No abstract torque API.
// ---------------------------------------------------------------------------

/// One body-fixed cold-gas RCS thruster.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RcsThruster {
    /// Thruster location in body coordinates (m). **TBD**: not in the handoff.
    pub position_body: Position<Body>,
    /// Unit thrust direction on the vehicle, body frame (the plume goes the
    /// opposite way). **TBD**.
    pub thrust_direction_body: Vec3<Body>,
    /// Maximum thrust (N). **TBD**.
    pub max_thrust_n: f64,
}

/// The RCS layout. Intentionally has no default and no constructor with
/// coordinates: individual thruster positions are not in the handoff.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RcsLayout {
    pub thrusters: Vec<RcsThruster>,
}

/// `τ_RCS = Σ r_i × F_i`, lever arms taken from the instantaneous CG.
/// Per-thruster throttle in `[0, 1]`, same order as `layout.thrusters`.
pub fn rcs_torque_body(
    layout: &RcsLayout,
    throttle: &[f64],
    cg_body: Position<Body>,
) -> Torque<Body> {
    assert_eq!(layout.thrusters.len(), throttle.len(), "one throttle per thruster");
    let mut sum = Vec3::<Body>::ZERO;
    for (t, &u) in layout.thrusters.iter().zip(throttle) {
        let r = LeverArm(t.position_body.0 - cg_body.0);
        let f = Force(t.thrust_direction_body.scale(t.max_thrust_n * u.clamp(0.0, 1.0)));
        sum = sum + torque_from(r, f).0;
    }
    Torque(sum)
}

// ---------------------------------------------------------------------------
// Reference constants (handoff §3.1). Data only.
// ---------------------------------------------------------------------------

pub mod constants {
    pub const MOON_RADIUS_M: f64 = 1_737_400.0;
    pub const MOON_MU_M3_S2: f64 = 4.902_800_066e12;
    pub const MOON_SIDEREAL_RATE_RAD_S: f64 = 2.661_699_5e-6;

    pub const DRY_MASS_KG: f64 = 940.0;
    pub const MAIN_PROP_INITIAL_KG: f64 = 960.0;
    pub const WET_MASS_KG: f64 = 1_900.0;
    pub const RCS_HE_INITIAL_KG: f64 = 18.0;

    pub const VR900_MAX_THRUST_N: f64 = 4_000.0;
    pub const VR900_ISP_S: f64 = 335.0;
    pub const TVC_GIMBAL_LIMIT_RAD: f64 = 8.0 * core::f64::consts::PI / 180.0;
    pub const TVC_SERVO_TIME_CONSTANT_S: f64 = 0.045;

    /// Inertia (kg·m²), wet → dry.
    pub const IXX_WET_DRY: (f64, f64) = (2_200.0, 1_580.0);
    pub const IYY_WET_DRY: (f64, f64) = (2_200.0, 1_580.0);
    pub const IZZ_WET_DRY: (f64, f64) = (800.0, 620.0);
    /// Axial CG, body z (m), wet → dry.
    pub const CG_Z_WET_DRY_M: (f64, f64) = (0.12, -0.32);

    /// Four landing footpads (m), body frame.
    pub const FOOTPADS_BODY_M: [[f64; 3]; 4] = [
        [1.32, 1.32, -1.92],
        [1.32, -1.32, -1.92],
        [-1.32, 1.32, -1.92],
        [-1.32, -1.32, -1.92],
    ];

    /// Fixed physics step (handoff Phase 1: 200 Hz).
    pub const PHYSICS_HZ: f64 = 200.0;
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lz_for_cg_z(cg_z: f64) -> f64 {
        TvcGeometry::PIVOT_Z_M - cg_z
    }

    #[test]
    fn body_frame_is_right_handed() {
        let x = Vec3::<Body>::new(1.0, 0.0, 0.0);
        let y = Vec3::<Body>::new(0.0, 1.0, 0.0);
        let z = Vec3::<Body>::new(0.0, 0.0, 1.0);
        assert_eq!(x.cross(y), z);
    }

    #[test]
    fn lever_arm_is_negative_wet_and_dry() {
        let (wet, dry) = constants::CG_Z_WET_DRY_M;
        assert!(lz_for_cg_z(wet) < 0.0);
        assert!(lz_for_cg_z(dry) < 0.0);
        assert!((lz_for_cg_z(wet) + 1.64).abs() < 1e-12);
        assert!((lz_for_cg_z(dry) + 1.20).abs() < 1e-12);
    }

    #[test]
    fn tvc_torque_matches_handoff_expansion() {
        // τ = [-l_z F_y, +l_z F_x, 0]
        let lz = -1.64;
        let r = LeverArm(Vec3::<Body>::new(0.0, 0.0, lz));
        let f = Force(Vec3::<Body>::new(300.0, -200.0, 3_900.0));
        let t = tvc_torque_body(r, f).0;
        assert!((t.x - (-lz * f.0.y)).abs() < 1e-9);
        assert!((t.y - (lz * f.0.x)).abs() < 1e-9);
        assert_eq!(t.z, 0.0);
    }

    #[test]
    fn positive_gimbal_pitch_gives_negative_tau_y() {
        let g = GimbalAngles { delta_p_rad: 0.05, delta_y_rad: 0.0 };
        let f = tvc_thrust_body(4_000.0, g);
        assert!(f.0.x > 0.0, "δ_p > 0 ⇒ F_x > 0");
        let r = LeverArm(Vec3::<Body>::new(0.0, 0.0, -1.64));
        assert!(tvc_torque_body(r, f).0.y < 0.0);
    }

    #[test]
    fn positive_gimbal_yaw_gives_negative_tau_x() {
        let g = GimbalAngles { delta_p_rad: 0.0, delta_y_rad: 0.05 };
        let f = tvc_thrust_body(4_000.0, g);
        assert!(f.0.y < 0.0, "δ_y > 0 ⇒ F_y < 0");
        let r = LeverArm(Vec3::<Body>::new(0.0, 0.0, -1.64));
        assert!(tvc_torque_body(r, f).0.x < 0.0);
    }

    #[test]
    fn zero_gimbal_is_pure_plus_z_thrust_and_no_torque() {
        let f = tvc_thrust_body(4_000.0, GimbalAngles::default());
        assert_eq!(f.0, Vec3::<Body>::new(0.0, 0.0, 4_000.0));
        let r = LeverArm(Vec3::<Body>::new(0.0, 0.0, -1.64));
        assert_eq!(tvc_torque_body(r, f).0, Vec3::<Body>::ZERO);
    }

    #[test]
    fn attitude_round_trip_body_mci() {
        // 90° about +z.
        let s = core::f64::consts::FRAC_1_SQRT_2;
        let q: BodyAttitude = Attitude::from_components(s, 0.0, 0.0, s).unwrap();
        let v_b = Vec3::<Body>::new(1.0, 0.0, 0.0);
        let v_i = q.rotate(v_b);
        assert!((v_i.y - 1.0).abs() < 1e-12 && v_i.x.abs() < 1e-12);
        let back = q.inverse().rotate(v_i);
        assert!((back - v_b).norm() < 1e-12);
        let id = q.inverse().then_after(q);
        assert!((id.w - 1.0).abs() < 1e-12);
    }

    #[test]
    fn rcs_layout_starts_empty_tbd() {
        let layout = RcsLayout::default();
        assert!(layout.thrusters.is_empty(), "RCS thruster positions are TBD");
        let t = rcs_torque_body(&layout, &[], Position(Vec3::ZERO));
        assert_eq!(t.0, Vec3::<Body>::ZERO);
    }
}
