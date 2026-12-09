//! Locked pilot-channel ↔ body-axis mapping (Phase 1).
//!
//! Selected mapping (right-hand body: +x starboard, +y dorsal, +z nose):
//! - Pilot **pitch** ↔ rotation about **x_B**. Positive pilot pitch = **nose up**
//!   (toward +y_B) = **negative** ω_x.
//! - Pilot **yaw** ↔ rotation about **y_B**. Positive pilot yaw = **nose to
//!   starboard** = **positive** ω_y.
//! - Pilot **roll** ↔ rotation about **z_B**. Positive pilot roll = positive
//!   right-hand rotation about +z_B = **positive** ω_z.
//!
//! This is the opposite of the prototype (`pitch → targetWy`, `yaw → targetWx`).
//! Gimbal labels `δ_p` / `δ_y` stay as handoff subscripts and are **not** renamed
//! to pilot channels: `δ_p` torques about y_B (yaw axis); `δ_y` torques about x_B
//! (pitch axis).

use crate::frames::Body;
use crate::frames::Vec3;

/// Pilot attitude-rate channels (handoff §4.2 B: `W/S` pitch, `A/D` yaw, `Q/E` roll).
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

impl PilotChannel {
    /// Body axis this pilot channel rotates about.
    pub const fn body_axis(self) -> BodyAxis {
        match self {
            PilotChannel::Pitch => BodyAxis::XStarboard,
            PilotChannel::Yaw => BodyAxis::YDorsal,
            PilotChannel::Roll => BodyAxis::ZNose,
        }
    }

    /// Sign relating a **positive pilot command** to the body-rate component
    /// on [`body_axis`](Self::body_axis): `ω_axis = sign * |ω_cmd|`.
    ///
    /// Pitch is −1 (nose-up ⇒ negative ω_x). Yaw and roll are +1.
    pub const fn positive_command_rate_sign(self) -> f64 {
        match self {
            PilotChannel::Pitch => -1.0,
            PilotChannel::Yaw => 1.0,
            PilotChannel::Roll => 1.0,
        }
    }

    /// Unit body-rate vector for a positive unit pilot command on this channel.
    pub fn positive_command_rate_body(self) -> Vec3<Body> {
        let s = self.positive_command_rate_sign();
        match self.body_axis() {
            BodyAxis::XStarboard => Vec3::new(s, 0.0, 0.0),
            BodyAxis::YDorsal => Vec3::new(0.0, s, 0.0),
            BodyAxis::ZNose => Vec3::new(0.0, 0.0, s),
        }
    }
}
