//! Nova-C IM-3 offline asset tooling (terrain tile baking, model prep) later.
//!
//! Asset policy:
//! - Lander mesh/textures live under `assets/lander/`.
//! - Zip lunar ground (`Moon_Moon_0`, `Moon_Surface_*`, `Ground_opacity.jpg`) is
//!   **not** the lunar-surface source; loose copies are archived under
//!   `assets/discarded-zip-lunar-ground/` only.
//! - Lunar surface data comes from NASA (SLDEM2015/LOLA, LROC WAC, LROC NAC DTMs)
//!   or processed RSS-Textures Moon presets.
//! - The original model zip (~111 MB) stays out of git (GitHub 100 MB limit).
