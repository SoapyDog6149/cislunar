//! Frame-tagged vectors, attitudes, and physical quantities.
//!
//! Conventions (engineering handoff §2.1, §3.1):
//! - Body frame `B`: `+x_B` starboard/right, `+y_B` dorsal/top, `+z_B` thrust/nose.
//!   Right-handed (`x_B × y_B = z_B`).
//! - Simulation state is `f64`, positions in a Moon-centered inertial frame (MCI).

use core::marker::PhantomData;
use core::ops::{Add, Mul, Neg, Sub};

/// Marker trait for a reference frame.
pub trait Frame: Copy + core::fmt::Debug + 'static {}

/// Moon-centered inertial frame (MCI). Phase 1: non-rotating; gravity is
/// point-mass toward the origin. Sidereal Moon rotation is not applied to the
/// gravity field here.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MoonCentered;
impl Frame for MoonCentered {}

/// Spacecraft body frame: `+x_B` starboard, `+y_B` dorsal, `+z_B` thrust/nose.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Body;
impl Frame for Body {}

/// Local-vertical / local-horizontal. Display/guidance only; never body rates.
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
        Self {
            x,
            y,
            z,
            _frame: PhantomData,
        }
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

    pub fn normalized(self) -> Self {
        let n = self.norm();
        if n > 0.0 {
            self.scale(1.0 / n)
        } else {
            Self::ZERO
        }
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
impl<F: Frame> Mul<f64> for Vec3<F> {
    type Output = Self;
    fn mul(self, s: f64) -> Self {
        self.scale(s)
    }
}

macro_rules! quantity {
    ($(#[$m:meta])* $name:ident) => {
        $(#[$m])*
        #[derive(Clone, Copy, Debug, PartialEq)]
        pub struct $name<F: Frame>(pub Vec3<F>);
        impl<F: Frame> $name<F> {
            pub fn zero() -> Self {
                Self(Vec3::ZERO)
            }
        }
    };
}

quantity!(
    /// Position (m).
    Position
);
quantity!(
    /// Velocity (m/s).
    Velocity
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
    /// Angular velocity (rad/s). Body rates are `AngularRate<Body>`.
    AngularRate
);

/// `τ = r × F`, all in one frame.
pub fn torque_from<F: Frame>(r: LeverArm<F>, f: Force<F>) -> Torque<F> {
    Torque(r.0.cross(f.0))
}

/// Hamilton quaternion, scalar-first `(w, x, y, z)`.
///
/// `Attitude<From, To>` re-expresses a vector given in `From` into `To`:
/// `v_To = q ⊗ v_From ⊗ q*`.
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
    pub const IDENTITY: Self = Self {
        w: 1.0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
        _frames: PhantomData,
    };

    /// Constructs and normalises. Returns `None` for a zero/non-finite quaternion.
    pub fn from_components(w: f64, x: f64, y: f64, z: f64) -> Option<Self> {
        let n = (w * w + x * x + y * y + z * z).sqrt();
        if !(n.is_finite() && n > 0.0) {
            return None;
        }
        Some(Self {
            w: w / n,
            x: x / n,
            y: y / n,
            z: z / n,
            _frames: PhantomData,
        })
    }

    pub fn inverse(self) -> Attitude<B, A> {
        Attitude {
            w: self.w,
            x: -self.x,
            y: -self.y,
            z: -self.z,
            _frames: PhantomData,
        }
    }

    /// Rotate a vector from `A` into `B`.
    pub fn rotate(self, v: Vec3<A>) -> Vec3<B> {
        let u = Vec3::<A>::new(self.x, self.y, self.z);
        let t = u.cross(v).scale(2.0);
        let r = v + t.scale(self.w) + u.cross(t);
        Vec3::new(r.x, r.y, r.z)
    }

    /// Renormalise in place (RK4 drift control).
    pub fn renormalize(&mut self) {
        let n = (self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z).sqrt();
        if n > 0.0 {
            self.w /= n;
            self.x /= n;
            self.y /= n;
            self.z /= n;
        }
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

/// Attitude of the body relative to the Moon-centered frame (`Body` → `MCI`).
pub type BodyAttitude = Attitude<Body, MoonCentered>;

/// Build a body-to-MCI attitude that aligns body +z with `body_z_mci` and
/// body +x with the projection of `body_x_hint_mci` (Gram–Schmidt).
pub fn attitude_from_body_z_x(
    body_z_mci: Vec3<MoonCentered>,
    body_x_hint_mci: Vec3<MoonCentered>,
) -> BodyAttitude {
    let z = body_z_mci.normalized();
    let x = (body_x_hint_mci - z.scale(body_x_hint_mci.dot(z))).normalized();
    let y = z.cross(x); // right-handed: x × y = z ⇒ y = z × x
    mat3_to_attitude(x, y, z)
}

fn mat3_to_attitude(
    x: Vec3<MoonCentered>,
    y: Vec3<MoonCentered>,
    z: Vec3<MoonCentered>,
) -> BodyAttitude {
    let m00 = x.x;
    let m01 = y.x;
    let m02 = z.x;
    let m10 = x.y;
    let m11 = y.y;
    let m12 = z.y;
    let m20 = x.z;
    let m21 = y.z;
    let m22 = z.z;
    let trace = m00 + m11 + m22;
    let (w, qx, qy, qz) = if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
        (0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s)
    } else if m00 > m11 && m00 > m22 {
        let s = (1.0 + m00 - m11 - m22).sqrt() * 2.0;
        ((m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s)
    } else if m11 > m22 {
        let s = (1.0 + m11 - m00 - m22).sqrt() * 2.0;
        ((m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s)
    } else {
        let s = (1.0 + m22 - m00 - m11).sqrt() * 2.0;
        ((m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s)
    };
    Attitude::from_components(w, qx, qy, qz).unwrap_or(Attitude::IDENTITY)
}
