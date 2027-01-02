//! Phase 14b Stage 3: FAR-Inspired Per-Craft Aerodynamics & Aerothermal Engine.
//!
//! Clean-room Rust implementation covering:
//! - Offline mesh voxelization (`48³` occupancy grid) & multi-axis area distribution `A(z)`
//!   for Sears–Haack / area-rule transonic wave drag (`M ≈ 0.8–1.2`)
//! - Subsonic / transonic / supersonic continuum (skin friction, base drag, normal force, `C_m`)
//! - Hypersonic (`M > 5`) Modified Newtonian impact theory over outward mesh facets
//!   (`C_p = C_{p,max} sin²θ`, Rayleigh Pitot `C_{p,max}` with dissociating `γ: 1.4 → 1.18`)
//! - Rarefied / free-molecular (`Kn > 10`) Schaaf–Chambre limits bridged across `0.01 < Kn < 10`
//! - Zero-alloc trilinear LUT lookup (`< 2 µs` at `200 Hz`) + on-the-spot collider/debris fallback
//! - Sutton–Graves convective stagnation heating + hyperbolic radiative estimate, optional
//!   ablative heatshield (`Avcoat` on `apollo_cm_test`, NONE on bus-pure `nova_c`), and
//!   plasma RF blackout threshold.

use serde::{Deserialize, Serialize};

use crate::collider::CraftColliderSpec;
use crate::earth_env::AtmoSample;

pub const N_MACH: usize = 18;
pub const N_ALPHA: usize = 19;
pub const N_BETA: usize = 5;
pub const LUT_STRIDE: usize = N_MACH * N_ALPHA * N_BETA;
pub const VOXEL_RES: usize = 48;

pub const MACH_GRID: [f32; N_MACH] = [
    0.0, 0.3, 0.6, 0.8, 0.9, 1.0, 1.05, 1.15, 1.3, 1.6, 2.2, 3.0, 4.5, 6.0, 9.0, 14.0, 22.0, 35.0,
];

pub const ALPHA_GRID_DEG: [f32; N_ALPHA] = [
    -90.0, -60.0, -45.0, -35.0, -28.0, -22.0, -16.0, -10.0, -5.0, 0.0, 5.0, 10.0, 16.0, 22.0, 28.0,
    35.0, 45.0, 60.0, 90.0,
];

pub const BETA_GRID_DEG: [f32; N_BETA] = [0.0, 5.0, 15.0, 30.0, 45.0];

const DEG: f64 = core::f64::consts::PI / 180.0;
const SIGMA_SB: f64 = 5.670_374_419e-8;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum AeroConfigState {
    Clean = 0,
    ApexOff = 1,
    HeatshieldBare = 2,
    LegsDeployed = 3,
}

/// Six-component aerodynamic coefficients + derived `L/D`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct AeroCoeffs {
    pub cd: f64,
    pub cl: f64,
    pub cy: f64,
    pub c_roll: f64,
    pub c_pitch: f64,
    pub c_yaw: f64,
}

impl AeroCoeffs {
    #[inline]
    pub fn l_over_d(&self) -> f64 {
        if self.cd.abs() > 1e-6 {
            self.cl / self.cd
        } else {
            0.0
        }
    }
}

/// Serializable compact aero lookup table stored at `crafts/<craft>/aero_lut.toml`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AeroLut {
    pub craft_id: String,
    pub s_ref_m2: f32,
    pub c_ref_m: f32,
    pub nose_radius_m: f32,
    pub cg_offset_body_m: [f32; 3],
    pub r_cp_body_m: [f32; 3],
    pub voxel_res: u32,
    pub sears_haack_wave_cd_peak: f32,
    pub area_dist_z: Vec<f32>,
    /// 16-bin windward exposure weights (equator/elevation bands) feeding reentry plasma shaders.
    pub windward_heat_weights: [f32; 16],
    /// Flattened `(N_MACH * N_ALPHA * N_BETA)` table of `[C_D, C_L, C_Y, C_l, C_m, C_n]`.
    pub coeffs: Vec<[f32; 6]>,
}

/// Fast zero-alloc runtime lookup from `AeroLut` via trilinear interpolation in `(M, α, β)`.
impl AeroLut {
    #[inline]
    fn find_interval(grid: &[f32], x: f32) -> (usize, f32) {
        if x <= grid[0] {
            return (0, 0.0);
        }
        let last = grid.len() - 1;
        if x >= grid[last] {
            return (last - 1, 1.0);
        }
        let mut lo = 0usize;
        while lo + 1 < last && grid[lo + 1] < x {
            lo += 1;
        }
        let span = (grid[lo + 1] - grid[lo]).max(1e-6);
        let t = ((x - grid[lo]) / span).clamp(0.0, 1.0);
        (lo, t)
    }

    #[inline]
    pub fn lookup(&self, _cfg: AeroConfigState, mach: f64, alpha_rad: f64, beta_rad: f64) -> AeroCoeffs {
        if self.coeffs.len() < LUT_STRIDE {
            return AeroCoeffs {
                cd: 1.2,
                ..Default::default()
            };
        }
        let m = (mach as f32).clamp(0.0, 35.0);
        let a_deg = (alpha_rad.to_degrees() as f32).clamp(-90.0, 90.0);
        let b_sign = if beta_rad < 0.0 { -1.0_f64 } else { 1.0_f64 };
        let b_deg = (beta_rad.abs().to_degrees() as f32).clamp(0.0, 45.0);

        let (im, tm) = Self::find_interval(&MACH_GRID, m);
        let (ia, ta) = Self::find_interval(&ALPHA_GRID_DEG, a_deg);
        let (ib, tb) = Self::find_interval(&BETA_GRID_DEG, b_deg);

        let idx = |mi: usize, ai: usize, bi: usize| -> usize {
            (mi * N_ALPHA + ai) * N_BETA + bi
        };

        let mut out = [0.0_f32; 6];
        let wm0 = 1.0 - tm;
        let wa0 = 1.0 - ta;
        let wb0 = 1.0 - tb;
        let c000 = self.coeffs[idx(im, ia, ib)];
        let c001 = self.coeffs[idx(im, ia, ib + 1)];
        let c010 = self.coeffs[idx(im, ia + 1, ib)];
        let c011 = self.coeffs[idx(im, ia + 1, ib + 1)];
        let c100 = self.coeffs[idx(im + 1, ia, ib)];
        let c101 = self.coeffs[idx(im + 1, ia, ib + 1)];
        let c110 = self.coeffs[idx(im + 1, ia + 1, ib)];
        let c111 = self.coeffs[idx(im + 1, ia + 1, ib + 1)];

        for k in 0..6 {
            let y00 = c000[k] * wb0 + c001[k] * tb;
            let y01 = c010[k] * wb0 + c011[k] * tb;
            let y10 = c100[k] * wb0 + c101[k] * tb;
            let y11 = c110[k] * wb0 + c111[k] * tb;
            let z0 = y00 * wa0 + y01 * ta;
            let z1 = y10 * wa0 + y11 * ta;
            out[k] = z0 * wm0 + z1 * tm;
        }

        AeroCoeffs {
            cd: out[0] as f64,
            cl: out[1] as f64,
            cy: (out[2] as f64) * b_sign,
            c_roll: (out[3] as f64) * b_sign,
            c_pitch: out[4] as f64,
            c_yaw: (out[5] as f64) * b_sign,
        }
    }

    /// Lookup blended smoothly with rarefied Schaaf–Chambre free-molecular limits using Knudsen number.
    #[inline]
    pub fn lookup_with_knudsen(
        &self,
        cfg: AeroConfigState,
        atmo: &AtmoSample,
        alpha_rad: f64,
        beta_rad: f64,
    ) -> AeroCoeffs {
        let cont = self.lookup(cfg, atmo.mach, alpha_rad, beta_rad);
        if atmo.knudsen <= 0.005 {
            return cont;
        }
        let fm = schaaf_chambre_free_molecular(alpha_rad, beta_rad);
        // Smooth transitional bridge (0.01 < Kn < 10)
        let w_fm = 1.0 / (1.0 + (atmo.knudsen / 0.35).powf(-1.15));
        AeroCoeffs {
            cd: cont.cd * (1.0 - w_fm) + fm.cd * w_fm,
            cl: cont.cl * (1.0 - w_fm) + fm.cl * w_fm,
            cy: cont.cy * (1.0 - w_fm) + fm.cy * w_fm,
            c_roll: cont.c_roll * (1.0 - w_fm),
            c_pitch: cont.c_pitch * (1.0 - w_fm),
            c_yaw: cont.c_yaw * (1.0 - w_fm),
        }
    }

    /// Compute aerodynamic force & torque vectors in body frame (`+Z` nose, `-Z` aft heatshield).
    #[inline]
    pub fn force_torque_body(
        &self,
        cfg: AeroConfigState,
        atmo: &AtmoSample,
        vel_air_body: [f64; 3],
    ) -> ([f64; 3], [f64; 3], AeroCoeffs) {
        let speed = (vel_air_body[0] * vel_air_body[0]
            + vel_air_body[1] * vel_air_body[1]
            + vel_air_body[2] * vel_air_body[2])
            .sqrt();
        if speed < 0.1 || atmo.rho_kg_m3 <= 0.0 {
            return ([0.0; 3], [0.0; 3], AeroCoeffs::default());
        }
        // In blunt-body reentry convention, velocity toward -Z_body gives alpha = 0 (heatshield forward).
        let vx = vel_air_body[0] / speed;
        let vy = vel_air_body[1] / speed;
        let vz = vel_air_body[2] / speed;
        let alpha = vy.atan2(-vz);
        let beta = vx.clamp(-1.0, 1.0).asin();

        let c = self.lookup_with_knudsen(cfg, atmo, alpha, beta);
        let q_s = atmo.q_dyn_pa * self.s_ref_m2 as f64;
        let q_sc = q_s * self.c_ref_m as f64;

        // Drag opposes vel_air_body
        let d_hat = [-vx, -vy, -vz];
        // Lift lies in the pitch plane perpendicular to drag, biased toward +Y_body for positive Cl
        let mut l_vec = [0.0, 1.0, 0.0];
        let l_dot_d = l_vec[1] * d_hat[1];
        l_vec = [
            -l_dot_d * d_hat[0],
            l_vec[1] - l_dot_d * d_hat[1],
            -l_dot_d * d_hat[2],
        ];
        let l_norm = (l_vec[0] * l_vec[0] + l_vec[1] * l_vec[1] + l_vec[2] * l_vec[2]).sqrt().max(1e-9);
        let l_hat = [l_vec[0] / l_norm, l_vec[1] / l_norm, l_vec[2] / l_norm];

        let force = [
            q_s * (c.cd * d_hat[0] + c.cl * l_hat[0] + c.cy),
            q_s * (c.cd * d_hat[1] + c.cl * l_hat[1]),
            q_s * (c.cd * d_hat[2] + c.cl * l_hat[2]),
        ];
        let torque = [
            q_sc * c.c_pitch,
            q_sc * c.c_yaw,
            q_sc * c.c_roll,
        ];
        (force, torque, c)
    }
}

// ---------------------------------------------------------------------------
// Analytical Physics Primitives (Rayleigh Pitot, Schaaf–Chambre, Fallback)
// ---------------------------------------------------------------------------

/// Rayleigh Pitot tube formula for stagnation pressure coefficient `C_{p,max}` at Mach `M`
/// with effective specific-heat ratio `γ` (dissociating air transitions `1.4 → 1.18` at high Mach).
#[inline]
pub fn rayleigh_pitot_cp_max(mach: f64) -> f64 {
    if mach < 1.0 {
        // Isentropic compressible stagnation coefficient
        let g = 1.4;
        let pt_p = (1.0 + 0.5 * (g - 1.0) * mach * mach).powf(g / (g - 1.0));
        return ((pt_p - 1.0) / (0.5 * g * mach.max(0.05).powi(2))).clamp(1.0, 1.3);
    }
    let g = if mach > 5.0 {
        (1.4 - 0.22 * ((mach - 5.0) / 18.0).clamp(0.0, 1.0)).clamp(1.16, 1.4)
    } else {
        1.4
    };
    let m2 = mach * mach;
    let term1 = ((g + 1.0) * m2 / 2.0).powf(g / (g - 1.0));
    let term2 = ((g + 1.0) / (2.0 * g * m2 - (g - 1.0))).powf(1.0 / (g - 1.0));
    let p02_p1 = term1 * term2;
    ((p02_p1 - 1.0) / (0.5 * g * m2)).clamp(1.2, 1.92)
}

/// Schaaf–Chambre rarefied free-molecular blunt-body limits (`Kn > 10`).
#[inline]
pub fn schaaf_chambre_free_molecular(alpha_rad: f64, beta_rad: f64) -> AeroCoeffs {
    let ca = alpha_rad.cos();
    let sa = alpha_rad.sin();
    let cb = beta_rad.cos();
    // Free-molecular drag for blunt capsule/sphere sits around C_D ≈ 2.05–2.25
    let cd = 2.05 + 0.20 * sa * sa;
    let cl = 0.08 * sa * ca * cb;
    let cy = -0.06 * beta_rad.sin();
    AeroCoeffs {
        cd,
        cl,
        cy,
        ..Default::default()
    }
}

/// On-the-spot runtime fallback aero model when `aero_lut.toml` is absent.
pub fn fallback_aero_from_collider(
    collider: &CraftColliderSpec,
    mach: f64,
    alpha_rad: f64,
    beta_rad: f64,
    knudsen: f64,
) -> AeroCoeffs {
    let _ = collider;
    let cp_max = rayleigh_pitot_cp_max(mach.max(0.1));
    let sa = alpha_rad.sin();
    let ca = alpha_rad.cos();
    // Bluff-body baseline + transonic bump
    let wave = 0.30 * (-((mach - 1.08) / 0.28).powi(2)).exp();
    let cd_cont = 0.85 + 0.35 * cp_max * (0.65 + 0.35 * ca * ca) + wave;
    let cl_cont = 0.22 * sa * ca;
    let cy_cont = -0.25 * beta_rad.sin();
    let fm = schaaf_chambre_free_molecular(alpha_rad, beta_rad);
    let w_fm = if knudsen > 0.005 {
        1.0 / (1.0 + (knudsen / 0.35).powf(-1.15))
    } else {
        0.0
    };
    AeroCoeffs {
        cd: cd_cont * (1.0 - w_fm) + fm.cd * w_fm,
        cl: cl_cont * (1.0 - w_fm) + fm.cl * w_fm,
        cy: cy_cont * (1.0 - w_fm) + fm.cy * w_fm,
        c_roll: 0.0,
        c_pitch: -0.08 * sa,
        c_yaw: -0.06 * beta_rad.sin(),
    }
}

/// On-the-spot drag coefficient fallback for tumbling debris fragments.
#[inline]
pub fn fallback_aero_for_debris(_radius_m: f64, mach: f64, knudsen: f64) -> f64 {
    let wave = 0.28 * (-((mach - 1.05) / 0.30).powi(2)).exp();
    let cd_cont = (0.95 + 0.28 * (mach / 3.0).min(1.0) + wave).clamp(0.85, 1.65);
    let w_fm = if knudsen > 0.005 {
        1.0 / (1.0 + (knudsen / 0.35).powf(-1.15))
    } else {
        0.0
    };
    cd_cont * (1.0 - w_fm) + 2.15 * w_fm
}

// ---------------------------------------------------------------------------
// Offline FAR-Inspired Mesh Voxelization + Modified Newtonian Baker
// ---------------------------------------------------------------------------

/// Triangle in Cislunar body frame (`+Z` nose, `-Z` aft heatshield, `+Y` dorsal/windows).
#[derive(Clone, Copy, Debug)]
pub struct BodyTri {
    pub v0: [f64; 3],
    pub v1: [f64; 3],
    pub v2: [f64; 3],
    pub normal: [f64; 3],
    pub area: f64,
    pub center: [f64; 3],
}

impl BodyTri {
    pub fn from_verts(v0: [f64; 3], v1: [f64; 3], v2: [f64; 3]) -> Option<Self> {
        let e1 = [v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]];
        let e2 = [v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]];
        let c = [
            e1[1] * e2[2] - e1[2] * e2[1],
            e1[2] * e2[0] - e1[0] * e2[2],
            e1[0] * e2[1] - e1[1] * e2[0],
        ];
        let twice_a = (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt();
        if twice_a < 1e-8 || !twice_a.is_finite() {
            return None;
        }
        Some(Self {
            v0,
            v1,
            v2,
            normal: [c[0] / twice_a, c[1] / twice_a, c[2] / twice_a],
            area: 0.5 * twice_a,
            center: [
                (v0[0] + v1[0] + v2[0]) / 3.0,
                (v0[1] + v1[1] + v2[1]) / 3.0,
                (v0[2] + v1[2] + v2[2]) / 3.0,
            ],
        })
    }
}

/// Offline FAR-inspired baker:
/// 1. `48³` voxel occupancy grid → axial area distribution `A(z)` → Sears–Haack wave-drag peak
/// 2. Modified Newtonian integration over outward facets (`C_p = C_{p,max} sin²θ`) about CG
/// 3. Subsonic/transonic/supersonic continuum blend + windward heat exposure weights
pub fn bake_aero_lut_from_mesh(
    craft_id: &str,
    tris: &[BodyTri],
    cg_body_m: [f64; 3],
    nose_radius_m: f64,
    s_ref_override_m2: Option<f64>,
) -> AeroLut {
    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];
    for t in tris {
        for v in [t.v0, t.v1, t.v2] {
            for k in 0..3 {
                bmin[k] = bmin[k].min(v[k]);
                bmax[k] = bmax[k].max(v[k]);
            }
        }
    }
    if !bmin[0].is_finite() {
        bmin = [-1.0, -1.0, -1.0];
        bmax = [1.0, 1.0, 1.0];
    }
    let ext = [
        (bmax[0] - bmin[0]).max(0.1),
        (bmax[1] - bmin[1]).max(0.1),
        (bmax[2] - bmin[2]).max(0.1),
    ];

    // 1. 48³ voxel occupancy grid (surface + bounding envelope) for area-rule cross-section A(z)
    let mut grid = vec![0u8; VOXEL_RES * VOXEL_RES * VOXEL_RES];
    let vox = |p: [f64; 3]| -> (usize, usize, usize) {
        let fx = (((p[0] - bmin[0]) / ext[0]) * (VOXEL_RES - 1) as f64).round() as isize;
        let fy = (((p[1] - bmin[1]) / ext[1]) * (VOXEL_RES - 1) as f64).round() as isize;
        let fz = (((p[2] - bmin[2]) / ext[2]) * (VOXEL_RES - 1) as f64).round() as isize;
        (
            fx.clamp(0, VOXEL_RES as isize - 1) as usize,
            fy.clamp(0, VOXEL_RES as isize - 1) as usize,
            fz.clamp(0, VOXEL_RES as isize - 1) as usize,
        )
    };
    for t in tris {
        for p in [t.v0, t.v1, t.v2, t.center] {
            let (ix, iy, iz) = vox(p);
            grid[(iz * VOXEL_RES + iy) * VOXEL_RES + ix] = 1;
        }
    }
    let cell_area_xy = (ext[0] / VOXEL_RES as f64) * (ext[1] / VOXEL_RES as f64);
    let mut area_dist_z = vec![0.0_f32; VOXEL_RES];
    let mut max_area = 0.0_f64;
    for iz in 0..VOXEL_RES {
        let mut count_xy = 0usize;
        for iy in 0..VOXEL_RES {
            let mut xmin = VOXEL_RES;
            let mut xmax = 0usize;
            for ix in 0..VOXEL_RES {
                if grid[(iz * VOXEL_RES + iy) * VOXEL_RES + ix] != 0 {
                    xmin = xmin.min(ix);
                    xmax = xmax.max(ix);
                }
            }
            if xmin <= xmax {
                count_xy += xmax - xmin + 1;
            }
        }
        let a = count_xy as f64 * cell_area_xy;
        area_dist_z[iz] = a as f32;
        max_area = max_area.max(a);
    }

    let c_ref = ext[0].max(ext[1]).max(0.5);
    let s_ref = s_ref_override_m2.unwrap_or_else(|| max_area.max(core::f64::consts::PI * (0.5 * c_ref).powi(2)));
    let fineness = (ext[2] / c_ref).clamp(0.4, 10.0);

    // Sears–Haack / area-rule transonic wave drag peak proxy from second derivative of A(z)
    let mut area_roughness = 0.0_f64;
    for iz in 1..(VOXEL_RES - 1) {
        let d2a = (area_dist_z[iz + 1] - 2.0 * area_dist_z[iz] + area_dist_z[iz - 1]) as f64;
        area_roughness += (d2a / s_ref).abs();
    }
    let sh_wave_peak = (0.18 + 0.08 * area_roughness.min(2.5) + 0.25 / fineness.sqrt()).clamp(0.18, 0.52);

    // 2. Compute 16-bin windward heating weights (pitching around +X at nominal aft heatshield entry)
    let mut windward_heat_weights = [0.0_f32; 16];
    let mut w_max = 1e-6_f32;
    for t in tris {
        // Bin by polar angle from -Z (aft heatshield = bin 0, nose = bin 15)
        let cos_aft = (-t.normal[2]).clamp(-1.0, 1.0);
        let bin = (((1.0 - cos_aft) * 0.5) * 15.999).clamp(0.0, 15.0) as usize;
        windward_heat_weights[bin] += (t.area * cos_aft.max(0.0)) as f32;
        w_max = w_max.max(windward_heat_weights[bin]);
    }
    for w in &mut windward_heat_weights {
        *w /= w_max;
    }

    // 3. Evaluate (M, α, β) coefficient grid via Modified Newtonian + continuum blending
    let mut avg_cp = [0.0_f64; 3];
    let mut cp_samples = 0.0_f64;
    let total_wetted: f64 = tris.iter().map(|t| t.area).sum();
    let cf_skin = 0.0038 * (total_wetted / s_ref).clamp(1.0, 6.0);

    // 40×40 orthographic z-buffer per (α, β) so internal/double-layered meshes never double-count
    const ZB_RES: usize = 40;
    let b_center = [
        0.5 * (bmin[0] + bmax[0]),
        0.5 * (bmin[1] + bmax[1]),
        0.5 * (bmin[2] + bmax[2]),
    ];
    let b_rad = 0.52 * (ext[0] * ext[0] + ext[1] * ext[1] + ext[2] * ext[2]).sqrt();
    let cell_w = (2.0 * b_rad) / ZB_RES as f64;
    let cell_area = cell_w * cell_w;
    let mut zbuf = vec![f64::NEG_INFINITY; ZB_RES * ZB_RES];
    let mut tbuf = vec![u32::MAX; ZB_RES * ZB_RES];

    let mut coeffs = vec![[0.0_f32; 6]; LUT_STRIDE];
    let n_a = ALPHA_GRID_DEG.len();
    let n_b = BETA_GRID_DEG.len();

    for (ia, &a_deg) in ALPHA_GRID_DEG.iter().enumerate() {
        let alpha = (a_deg as f64) * DEG;
        let (sa, ca) = alpha.sin_cos();

        for (ib, &b_deg) in BETA_GRID_DEG.iter().enumerate() {
            let beta = (b_deg as f64) * DEG;
            let (sb, cb) = beta.sin_cos();

            // Incoming freestream velocity direction in body frame (alpha=0 -> moving toward -Z_body)
            let v_hat = [sb, sa * cb, -ca * cb];
            let d_hat = [-v_hat[0], -v_hat[1], -v_hat[2]];
            // Pitch-plane lift axis perpendicular to v_hat
            let l_raw = [-v_hat[0] * v_hat[1], 1.0 - v_hat[1] * v_hat[1], -v_hat[2] * v_hat[1]];
            let l_n = (l_raw[0] * l_raw[0] + l_raw[1] * l_raw[1] + l_raw[2] * l_raw[2])
                .sqrt()
                .max(1e-9);
            let l_hat = [l_raw[0] / l_n, l_raw[1] / l_n, l_raw[2] / l_n];
            let y_hat = [cb, -sb * sa, sb * ca];

            // Build frontmost visible windward surface buffer ONCE per (α, β)
            zbuf.fill(f64::NEG_INFINITY);
            tbuf.fill(u32::MAX);
            let dot_p = |p: [f64; 3], a: [f64; 3]| -> f64 {
                (p[0] - b_center[0]) * a[0]
                    + (p[1] - b_center[1]) * a[1]
                    + (p[2] - b_center[2]) * a[2]
            };
            for (ti, t) in tris.iter().enumerate() {
                let sin_theta =
                    t.normal[0] * v_hat[0] + t.normal[1] * v_hat[1] + t.normal[2] * v_hat[2];
                if sin_theta <= 0.02 {
                    continue;
                }
                let u0 = (dot_p(t.v0, y_hat) + b_rad) / cell_w;
                let w0 = (dot_p(t.v0, l_hat) + b_rad) / cell_w;
                let z0 = dot_p(t.v0, v_hat);
                let u1 = (dot_p(t.v1, y_hat) + b_rad) / cell_w;
                let w1 = (dot_p(t.v1, l_hat) + b_rad) / cell_w;
                let z1 = dot_p(t.v1, v_hat);
                let u2 = (dot_p(t.v2, y_hat) + b_rad) / cell_w;
                let w2 = (dot_p(t.v2, l_hat) + b_rad) / cell_w;
                let z2 = dot_p(t.v2, v_hat);

                let area2 = (u1 - u0) * (w2 - w0) - (u2 - u0) * (w1 - w0);
                if area2.abs() < 1e-6 {
                    continue;
                }
                let inv_a2 = 1.0 / area2;
                let min_u = u0.min(u1).min(u2).floor().max(0.0) as usize;
                let max_u = u0.max(u1).max(u2).ceil().min((ZB_RES - 1) as f64) as usize;
                let min_w = w0.min(w1).min(w2).floor().max(0.0) as usize;
                let max_w = w0.max(w1).max(w2).ceil().min((ZB_RES - 1) as f64) as usize;

                for iw in min_w..=max_w {
                    let pw = iw as f64 + 0.5;
                    for iu in min_u..=max_u {
                        let pu = iu as f64 + 0.5;
                        let b0 = ((u1 - pu) * (w2 - pw) - (u2 - pu) * (w1 - pw)) * inv_a2;
                        let b1 = ((u2 - pu) * (w0 - pw) - (u0 - pu) * (w2 - pw)) * inv_a2;
                        let b2 = 1.0 - b0 - b1;
                        if b0 >= -1e-4 && b1 >= -1e-4 && b2 >= -1e-4 {
                            let pz = b0 * z0 + b1 * z1 + b2 * z2;
                            let idx = iw * ZB_RES + iu;
                            if pz > zbuf[idx] {
                                zbuf[idx] = pz;
                                tbuf[idx] = ti as u32;
                            }
                        }
                    }
                }
            }

            // Integrate unit-Cp_max Newtonian force/moment over visible windward cells
            let mut f_unit = [0.0_f64; 3];
            let mut m_unit = [0.0_f64; 3];
            let mut cp_w = 0.0_f64;
            let mut cp_pos = [0.0_f64; 3];
            for &ti in &tbuf {
                if ti == u32::MAX {
                    continue;
                }
                let t = &tris[ti as usize];
                let sin_theta = (t.normal[0] * v_hat[0]
                    + t.normal[1] * v_hat[1]
                    + t.normal[2] * v_hat[2])
                    .max(0.0);
                // Projected area per cell is `cell_area`; true surface area is `cell_area / sin_theta`.
                let df = sin_theta * cell_area;
                let fx = -df * t.normal[0];
                let fy = -df * t.normal[1];
                let fz = -df * t.normal[2];
                f_unit[0] += fx;
                f_unit[1] += fy;
                f_unit[2] += fz;

                let rx = t.center[0] - cg_body_m[0];
                let ry = t.center[1] - cg_body_m[1];
                let rz = t.center[2] - cg_body_m[2];
                m_unit[0] += ry * fz - rz * fy;
                m_unit[1] += rz * fx - rx * fz;
                m_unit[2] += rx * fy - ry * fx;

                cp_w += df;
                cp_pos[0] += df * t.center[0];
                cp_pos[1] += df * t.center[1];
                cp_pos[2] += df * t.center[2];
            }

            let cd_unit = (f_unit[0] * d_hat[0] + f_unit[1] * d_hat[1] + f_unit[2] * d_hat[2]) / s_ref;
            let cl_unit = (f_unit[0] * l_hat[0] + f_unit[1] * l_hat[1] + f_unit[2] * l_hat[2]) / s_ref;
            let cy_unit = (f_unit[0] * y_hat[0] + f_unit[1] * y_hat[1] + f_unit[2] * y_hat[2]) / s_ref;
            let cmx_unit = m_unit[0] / (s_ref * c_ref);
            let cmy_unit = m_unit[1] / (s_ref * c_ref);
            let cmz_unit = m_unit[2] / (s_ref * c_ref);

            for (im, &m_f32) in MACH_GRID.iter().enumerate() {
                let mach = m_f32 as f64;
                let cp_max = rayleigh_pitot_cp_max(mach);
                let wave_bump = if mach > 0.72 {
                    let z = (mach - 1.08) / (if mach < 1.08 { 0.16 } else { 0.55 });
                    sh_wave_peak * (-z * z).exp()
                } else {
                    0.0
                };
                let sub_scale = if mach < 5.0 {
                    0.78 + 0.22 * (mach / 5.0)
                } else {
                    1.0
                };
                let w_hyp = ((mach - 1.2) / 3.8).clamp(0.0, 1.0);
                let shoulder_eff = 0.94 - 0.14 * w_hyp;

                let cd_newt = cd_unit * cp_max * shoulder_eff;
                let cl_newt = cl_unit * cp_max * shoulder_eff;
                let cy_newt = cy_unit * cp_max * shoulder_eff;
                let base_cd = (0.34 / (1.0 + 0.35 * mach * mach)) * (1.0 - 0.55 * w_hyp);
                let cd = ((cd_newt * sub_scale) + base_cd + cf_skin + wave_bump).clamp(0.05, 2.8);
                let cl = cl_newt * (0.72 + 0.28 * w_hyp);
                let cy = cy_newt * (0.75 + 0.25 * w_hyp);

                if mach > 9.0 && (a_deg - 22.0).abs() < 1.0 && b_deg < 0.1 && cp_w > 1e-6 {
                    avg_cp[0] += cp_pos[0] / cp_w;
                    avg_cp[1] += cp_pos[1] / cp_w;
                    avg_cp[2] += cp_pos[2] / cp_w;
                    cp_samples += 1.0;
                }

                let idx = (im * n_a + ia) * n_b + ib;
                coeffs[idx] = [
                    cd as f32,
                    cl as f32,
                    cy as f32,
                    (cmz_unit * cp_max) as f32,
                    (cmx_unit * cp_max) as f32,
                    (cmy_unit * cp_max) as f32,
                ];
            }
        }
    }

    let r_cp_body_m = if cp_samples > 0.0 {
        [
            (avg_cp[0] / cp_samples) as f32,
            (avg_cp[1] / cp_samples) as f32,
            (avg_cp[2] / cp_samples) as f32,
        ]
    } else {
        [0.0, 0.0, bmin[2] as f32]
    };

    AeroLut {
        craft_id: craft_id.to_owned(),
        s_ref_m2: s_ref as f32,
        c_ref_m: c_ref as f32,
        nose_radius_m: nose_radius_m as f32,
        cg_offset_body_m: [cg_body_m[0] as f32, cg_body_m[1] as f32, cg_body_m[2] as f32],
        r_cp_body_m,
        voxel_res: VOXEL_RES as u32,
        sears_haack_wave_cd_peak: sh_wave_peak as f32,
        area_dist_z,
        windward_heat_weights,
        coeffs,
    }
}

// ---------------------------------------------------------------------------
// Aerothermal Heating, Optional Avcoat Ablation & Plasma RF Blackout
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct AerothermalConfig {
    /// True ONLY for vehicles equipped with a TPS heatshield (`apollo_cm_test`).
    /// Strictly `false` for bus-pure `nova_c`.
    pub has_heatshield: bool,
    pub ablator_initial_kg: f64,
    pub ablator_thickness_m: f64,
    /// Effective heat of ablation Q* (J/kg). Avcoat ≈ 1.4e7 – 2.2e7 J/kg.
    pub q_star_j_per_kg: f64,
    pub nose_radius_m: f64,
    pub tps_area_m2: f64,
    pub max_skin_temp_k: f64,
    pub max_q_dyn_pa: f64,
}

impl AerothermalConfig {
    /// Apollo CM Block II `Avcoat` 5026-39 lunar-return TPS (`JSC-26098` / `ROCapsules`).
    pub fn apollo_cm() -> Self {
        Self {
            has_heatshield: true,
            ablator_initial_kg: 606.5, // aft HS 421.66 + CM 184.84
            ablator_thickness_m: 0.068, // peak aft Avcoat thickness ~6.8 cm
            q_star_j_per_kg: 1.95e7,
            nose_radius_m: 4.69,
            tps_area_m2: 12.02,
            max_skin_temp_k: 3_150.0,
            max_q_dyn_pa: 65_000.0,
        }
    }

    /// Bus-pure `Nova-C` (ZERO heatshield — aluminum/MLI lunar lander breaks up on Earth entry!).
    pub fn nova_c_unshielded() -> Self {
        Self {
            has_heatshield: false,
            ablator_initial_kg: 0.0,
            ablator_thickness_m: 0.0,
            q_star_j_per_kg: 0.0,
            nose_radius_m: 0.72,
            tps_area_m2: 4.2,
            max_skin_temp_k: 950.0,
            max_q_dyn_pa: 18_000.0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct AerothermalState {
    pub q_conv_w_m2: f64,
    pub q_rad_w_m2: f64,
    pub q_total_w_m2: f64,
    pub peak_q_w_m2: f64,
    pub heat_load_j_m2: f64,
    pub skin_temp_k: f64,
    pub soakback_temp_k: f64,
    pub ablator_remaining_kg: f64,
    pub ablator_thickness_m: f64,
    pub char_progress: f64,
    pub plasma_blackout: bool,
    pub structural_failed: bool,
    pub failed_thermal: bool,
    pub failed_q_dyn: bool,
}

impl AerothermalState {
    pub fn new(cfg: &AerothermalConfig) -> Self {
        Self {
            skin_temp_k: 280.0,
            soakback_temp_k: 280.0,
            ablator_remaining_kg: cfg.ablator_initial_kg,
            ablator_thickness_m: cfg.ablator_thickness_m,
            ..Default::default()
        }
    }
}

/// Sutton–Graves Earth convective stagnation heat flux (`W/m²`):
/// `q_c = 1.7415e-4 * sqrt(rho / R_n) * v^3`.
#[inline]
pub fn sutton_graves_earth_w_m2(rho_kg_m3: f64, nose_radius_m: f64, speed_mps: f64) -> f64 {
    if rho_kg_m3 <= 0.0 || speed_mps <= 0.0 {
        return 0.0;
    }
    1.7415e-4 * (rho_kg_m3 / nose_radius_m.max(0.05)).sqrt() * speed_mps.powi(3)
}

/// Step aerothermal heating, optional `Avcoat` pyrolysis/char, soakback, RF blackout, and failure flags.
/// Zero heap allocations.
pub fn step_aerothermal(
    cfg: &AerothermalConfig,
    st: &mut AerothermalState,
    atmo: &AtmoSample,
    speed_mps: f64,
    dt_s: f64,
) {
    let q_c = sutton_graves_earth_w_m2(atmo.rho_kg_m3, cfg.nose_radius_m, speed_mps);
    // Tauber–Sutton inspired hyperbolic radiative shock heating estimate (significant > 9 km/s)
    let q_r = if speed_mps > 8_500.0 && atmo.rho_kg_m3 > 0.0 {
        let v_km = speed_mps * 1e-3;
        let f_v = ((v_km - 8.5) / 2.5).clamp(0.0, 2.5).powf(2.6);
        1.1e5 * cfg.nose_radius_m.powf(0.45) * (atmo.rho_kg_m3 / 1e-4).powf(1.2) * f_v
    } else {
        0.0
    };
    let q_tot = q_c + q_r;
    st.q_conv_w_m2 = q_c;
    st.q_rad_w_m2 = q_r;
    st.q_total_w_m2 = q_tot;
    st.peak_q_w_m2 = st.peak_q_w_m2.max(q_tot);
    st.heat_load_j_m2 += q_tot * dt_s;

    // Radiative equilibrium temperature (emissivity ~0.85)
    let t_eq = (q_tot / (0.85 * SIGMA_SB)).powf(0.25).max(220.0);
    let tau_skin = if cfg.has_heatshield { 2.4 } else { 1.1 };
    st.skin_temp_k += (t_eq - st.skin_temp_k) * (dt_s / tau_skin).min(1.0);

    // Optional Avcoat pyrolysis / mass-loss / char progression
    if cfg.has_heatshield && st.ablator_remaining_kg > 0.0 && st.skin_temp_k > 820.0 {
        let t_rerad = st.skin_temp_k.min(2_150.0);
        let q_net = (q_tot * 0.72 - 0.85 * SIGMA_SB * t_rerad.powi(4)).max(0.0);
        let mdot_abl = (q_net * cfg.tps_area_m2) / cfg.q_star_j_per_kg.max(1e6);
        let dm = (mdot_abl * dt_s).min(st.ablator_remaining_kg);
        st.ablator_remaining_kg -= dm;
        let frac_left = if cfg.ablator_initial_kg > 0.0 {
            st.ablator_remaining_kg / cfg.ablator_initial_kg
        } else {
            0.0
        };
        st.ablator_thickness_m = cfg.ablator_thickness_m * frac_left;
        st.char_progress = (1.0 - frac_left).clamp(0.0, 1.0);
        // Active ablation clamps surface peak temperature near pyrolysis plateau (~2,950 K)
        if st.ablator_remaining_kg > 0.0 {
            st.skin_temp_k = st.skin_temp_k.min(2_980.0);
        }
        // Slow internal soakback through honeycomb insulation
        let t_sb_target = 280.0 + (st.skin_temp_k - 280.0) * (0.04 + 0.06 * st.char_progress);
        st.soakback_temp_k += (t_sb_target - st.soakback_temp_k) * (dt_s / 180.0).min(1.0);
    } else {
        let sb_rate = if cfg.has_heatshield { 120.0 } else { 8.0 };
        st.soakback_temp_k += (st.skin_temp_k - st.soakback_temp_k) * (dt_s / sb_rate).min(1.0);
    }

    // Plasma RF blackout (~40–90 km, ionized sheath electron-density proxy)
    let in_ion_band = (35_000.0..=98_000.0).contains(&atmo.alt_m);
    st.plasma_blackout = in_ion_band && speed_mps > 3_200.0 && q_tot > 3.5e4;

    // Thermal & dynamic-pressure failure checks
    if st.skin_temp_k > cfg.max_skin_temp_k {
        st.failed_thermal = true;
        st.structural_failed = true;
    }
    if atmo.q_dyn_pa > cfg.max_q_dyn_pa {
        st.failed_q_dyn = true;
        st.structural_failed = true;
    }
}
