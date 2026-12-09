//! Guidance laws and mission sequencing (Phase 2).
//!
//! Laws compared on the same plant (plan §13):
//! - [`pvg3d`] — 3D Lawden primer / PEG
//! - [`bilinear2d`] — planar bilinear-tangent baseline (uniform-gravity optimal)
//!
//! Terminal [`zemzev`] glideslope + HDA gate interface.
//! DOI closed-loop retrograde burn in [`doi`].

pub mod bilinear2d;
pub mod doi;
pub mod pvg3d;
pub mod zemzev;

pub use bilinear2d::{bilinear_steering_plane, Bilinear2dSolution, Bilinear2dSolver};
pub use doi::{run_doi_closed_loop, DoiBurnResult};
pub use pvg3d::{Pvg3dProblem, Pvg3dSolution, Pvg3dSolver, PvgSolveStatus};
pub use zemzev::{HazardFlag, ZemZevCommand, ZemZevGuidance};
