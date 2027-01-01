//! Live 3×3 parallel-axis mass properties, tank fill geometry, Housner/Dodge slosh
//! parameters, and jet-damping helpers (Phase 13 Stage 4).
//!
//! Legacy wet↔dry diagonal lerp in `dynamics::mass_properties` / `MassLedger` remains the
//! default path when `use_live_inertia = false` or when `PdiDescentSim::systems == None`.

use serde::{Deserialize, Serialize};

/// Symmetric inertia tensor about CG (kg·m²). Off-diagonals are products of inertia
/// with engineering sign convention I_xy = −∫xy dm (stored as the +∫ products here so
/// `H = I ω` uses the conventional matrix form).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct InertiaTensor3 {
    pub ixx: f64,
    pub iyy: f64,
    pub izz: f64,
    pub ixy: f64,
    pub ixz: f64,
    pub iyz: f64,
}

impl InertiaTensor3 {
    pub fn from_diag(ixx: f64, iyy: f64, izz: f64) -> Self {
        Self {
            ixx,
            iyy,
            izz,
            ixy: 0.0,
            ixz: 0.0,
            iyz: 0.0,
        }
    }

    pub fn diag_array(self) -> [f64; 3] {
        [self.ixx, self.iyy, self.izz]
    }

    pub fn offdiag_array(self) -> [f64; 3] {
        [self.ixy, self.ixz, self.iyz]
    }

    /// H = I · ω
    #[inline]
    pub fn apply(self, wx: f64, wy: f64, wz: f64) -> [f64; 3] {
        [
            self.ixx * wx + self.ixy * wy + self.ixz * wz,
            self.ixy * wx + self.iyy * wy + self.iyz * wz,
            self.ixz * wx + self.iyz * wy + self.izz * wz,
        ]
    }

    /// Solve I · α = h for α (analytic inverse of SPD 3×3). Falls back to diagonal
    /// inverse if the determinant is near-singular.
    pub fn inverse_apply(self, hx: f64, hy: f64, hz: f64) -> [f64; 3] {
        let a = self.ixx;
        let b = self.ixy;
        let c = self.ixz;
        let d = self.iyy;
        let e = self.iyz;
        let f = self.izz;
        // Cofactors
        let c00 = d * f - e * e;
        let c01 = c * e - b * f;
        let c02 = b * e - c * d;
        let c11 = a * f - c * c;
        let c12 = b * c - a * e;
        let c22 = a * d - b * b;
        let det = a * c00 + b * c01 + c * c02;
        if det.abs() < 1e-9 {
            return [
                hx / a.max(1e-6),
                hy / d.max(1e-6),
                hz / f.max(1e-6),
            ];
        }
        let inv = 1.0 / det;
        [
            (c00 * hx + c01 * hy + c02 * hz) * inv,
            (c01 * hx + c11 * hy + c12 * hz) * inv,
            (c02 * hx + c12 * hy + c22 * hz) * inv,
        ]
    }

    /// Huygens–Steiner: I_cg += I_local + m (‖r‖² E − r rᵀ) where r = r_comp − r_cg.
    pub fn add_parallel_axis(&mut self, mass_kg: f64, r: [f64; 3], i_local: [f64; 3]) {
        let m = mass_kg.max(0.0);
        let (x, y, z) = (r[0], r[1], r[2]);
        let r2 = x * x + y * y + z * z;
        self.ixx += i_local[0] + m * (r2 - x * x);
        self.iyy += i_local[1] + m * (r2 - y * y);
        self.izz += i_local[2] + m * (r2 - z * z);
        self.ixy += m * (-x * y);
        self.ixz += m * (-x * z);
        self.iyz += m * (-y * z);
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MassComponentDef {
    pub id: String,
    #[serde(default)]
    pub label: String,
    pub mass_kg: f64,
    pub centroid_body_m: [f64; 3],
    /// Local principal inertia about component centroid [Ixx, Iyy, Izz].
    pub i_local: [f64; 3],
    #[serde(default)]
    pub source: String,
    #[serde(default)]
    pub optional_payload: bool,
    #[serde(default)]
    pub payload_id: String,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TankGeometryDef {
    pub id: String,
    pub resource: String,
    pub cylinder_axis_body: [f64; 3],
    pub cylinder_center_body_m: [f64; 3],
    pub cylinder_radius_m: f64,
    pub cylinder_half_height_m: f64,
    pub dome_height_m: f64,
    pub density_liquid_kg_m3: f64,
    #[serde(default = "default_zeta")]
    pub zeta_baffle: f64,
    #[serde(default = "default_pmd")]
    pub pmd_retention: f64,
}

fn default_zeta() -> f64 {
    0.12
}
fn default_pmd() -> f64 {
    0.85
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PressurantDef {
    pub id: String,
    pub mass_kg_initial: f64,
    pub centroid_body_m: [f64; 3],
    pub i_local: [f64; 3],
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct JetDampingDef {
    pub exit_body_m: [f64; 3],
    #[serde(default)]
    pub tvc_pivot_body_m: Option<[f64; 3]>,
    #[serde(default = "default_true")]
    pub enabled: bool,
}

fn default_true() -> bool {
    true
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SloshConfigDef {
    #[serde(default = "default_abond")]
    pub a_bond_crit_m_s2: f64,
    #[serde(default = "default_xmax")]
    pub x_max_m: f64,
}

fn default_abond() -> f64 {
    0.05
}
fn default_xmax() -> f64 {
    0.22
}

impl Default for SloshConfigDef {
    fn default() -> Self {
        Self {
            a_bond_crit_m_s2: 0.05,
            x_max_m: 0.22,
        }
    }
}

/// Per-craft `mass_properties.toml`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MassPropertiesFile {
    pub schema_version: u32,
    #[serde(default = "default_true")]
    pub use_live_inertia: bool,
    #[serde(default = "default_true")]
    pub include_jet_damping: bool,
    #[serde(default = "default_true")]
    pub include_housner_slosh: bool,
    #[serde(default)]
    pub components: Vec<MassComponentDef>,
    #[serde(default)]
    pub tanks: Vec<TankGeometryDef>,
    #[serde(default)]
    pub pressurant: Vec<PressurantDef>,
    #[serde(default)]
    pub jet_damping: Option<JetDampingDef>,
    #[serde(default)]
    pub slosh: SloshConfigDef,
}

impl Default for MassPropertiesFile {
    fn default() -> Self {
        Self {
            schema_version: 1,
            use_live_inertia: false,
            include_jet_damping: false,
            include_housner_slosh: false,
            components: Vec::new(),
            tanks: Vec::new(),
            pressurant: Vec::new(),
            jet_damping: None,
            slosh: SloshConfigDef::default(),
        }
    }
}

/// Instantaneous tank liquid fill state used by the live inertia / slosh models.
#[derive(Clone, Copy, Debug, Default)]
pub struct TankFillState {
    pub liquid_kg: f64,
    pub vapor_kg: f64,
    pub ullage_he_kg: f64,
    /// Body-frame effective acceleration (including thrust & gravity residual).
    pub a_eff_body: [f64; 3],
}

/// Housner/Dodge first-mode parameters for one tank at the current fill.
#[derive(Clone, Copy, Debug, Default)]
pub struct HousnerMode {
    pub m0_kg: f64,
    pub m1_kg: f64,
    pub omega_1_rad_s: f64,
    pub zeta_1: f64,
    pub h_fill_m: f64,
    pub r_liquid_cg_body: [f64; 3],
    pub low_g_regime: bool,
}

/// Approximate cylinder+dome tank volume (m³).
pub fn tank_internal_volume_m3(t: &TankGeometryDef) -> f64 {
    let r = t.cylinder_radius_m.max(1e-3);
    let h_cyl = (2.0 * t.cylinder_half_height_m).max(0.0);
    let h_dome = t.dome_height_m.clamp(0.0, r);
    let v_cyl = std::f64::consts::PI * r * r * h_cyl;
    // Hemispheroid dome volume ≈ (2/3) π r² h each end
    let v_domes = 2.0 * (2.0 / 3.0) * std::f64::consts::PI * r * r * h_dome;
    v_cyl + v_domes
}

/// Liquid fill height along cylinder axis from tank bottom (including lower dome).
pub fn liquid_fill_height_m(t: &TankGeometryDef, liquid_kg: f64) -> f64 {
    let rho = t.density_liquid_kg_m3.max(1.0);
    let v = (liquid_kg.max(0.0) / rho).min(tank_internal_volume_m3(t));
    let r = t.cylinder_radius_m.max(1e-3);
    let h_dome = t.dome_height_m.clamp(0.0, r);
    let h_cyl = (2.0 * t.cylinder_half_height_m).max(0.0);
    let v_lower_dome = (2.0 / 3.0) * std::f64::consts::PI * r * r * h_dome;
    if v <= v_lower_dome {
        // Partially filled lower dome (linearized)
        return h_dome * (v / v_lower_dome.max(1e-9)).cbrt();
    }
    let v_rem = v - v_lower_dome;
    let v_cyl = std::f64::consts::PI * r * r * h_cyl;
    if v_rem <= v_cyl {
        return h_dome + v_rem / (std::f64::consts::PI * r * r);
    }
    let v_upper = v_rem - v_cyl;
    let v_upper_dome = (2.0 / 3.0) * std::f64::consts::PI * r * r * h_dome;
    let frac = (v_upper / v_upper_dome.max(1e-9)).clamp(0.0, 1.0);
    h_dome + h_cyl + h_dome * frac
}

/// Liquid CG in body frame for a partially filled upright cylinder+dome tank.
/// `a_eff_body` tilts the free surface (small-angle); for large tilt we still use
/// the axial fill height but offset laterally by a simple hydrostatic wedge.
pub fn liquid_cg_body(t: &TankGeometryDef, liquid_kg: f64, a_eff_body: [f64; 3]) -> [f64; 3] {
    let h = liquid_fill_height_m(t, liquid_kg);
    let h_dome = t.dome_height_m.max(0.0);
    let _h_cyl = 2.0 * t.cylinder_half_height_m;
    let z_bottom = t.cylinder_center_body_m[2] - t.cylinder_half_height_m - h_dome;
    // CG of a partially filled vertical column ≈ halfway up the liquid column
    let z_cg = z_bottom + 0.5 * h;
    let a_lat = (a_eff_body[0] * a_eff_body[0] + a_eff_body[1] * a_eff_body[1]).sqrt();
    let a_ax = a_eff_body[2].abs().max(0.02);
    let tilt = (a_lat / a_ax).min(0.35);
    let r = t.cylinder_radius_m;
    let dx = if a_lat > 1e-6 {
        tilt * r * 0.35 * (a_eff_body[0] / a_lat)
    } else {
        0.0
    };
    let dy = if a_lat > 1e-6 {
        tilt * r * 0.35 * (a_eff_body[1] / a_lat)
    } else {
        0.0
    };
    [
        t.cylinder_center_body_m[0] + dx,
        t.cylinder_center_body_m[1] + dy,
        z_cg.clamp(
            z_bottom,
            t.cylinder_center_body_m[2] + t.cylinder_half_height_m + h_dome,
        ),
    ]
}

/// Housner/Dodge spring-mass-pendulum analog for a cylindrical tank.
///
/// Rigid mass m0, sloshing mass m1(h), ω1(h, a_eff), ζ1 from baffle + low-g blend.
pub fn housner_mode(t: &TankGeometryDef, fill: &TankFillState, cfg: &SloshConfigDef) -> HousnerMode {
    let m_liq = fill.liquid_kg.max(0.0);
    if m_liq < 1.0 {
        return HousnerMode::default();
    }
    let r = t.cylinder_radius_m.max(1e-3);
    let h = liquid_fill_height_m(t, m_liq);
    let h_r = (h / r).clamp(0.05, 8.0);
    // Classical Housner: m1/m ≈ (tanh(1.84 h/R) * R) / (1.84 h) * const; use compact fit
    let m1_frac = (0.46 * (1.84 * h_r).tanh() / h_r.max(0.2)).clamp(0.02, 0.55);
    let m1 = m_liq * m1_frac;
    let m0 = (m_liq - m1).max(0.0);
    let a_eff = (fill.a_eff_body[0].powi(2)
        + fill.a_eff_body[1].powi(2)
        + fill.a_eff_body[2].powi(2))
    .sqrt()
    .max(1e-4);
    let low_g = a_eff < cfg.a_bond_crit_m_s2;
    // ω1² ≈ (1.84 g_eff / R) tanh(1.84 h/R)
    let omega_1 = if low_g {
        // Surface-tension dominated: soft spring
        (0.08 / r).sqrt()
    } else {
        ((1.84 * a_eff / r) * (1.84 * h_r).tanh()).sqrt()
    };
    let zeta = if low_g {
        (t.zeta_baffle * 0.35 + 0.25).clamp(0.05, 0.6)
    } else {
        t.zeta_baffle.clamp(0.02, 0.4)
    };
    HousnerMode {
        m0_kg: m0,
        m1_kg: m1,
        omega_1_rad_s: omega_1,
        zeta_1: zeta,
        h_fill_m: h,
        r_liquid_cg_body: liquid_cg_body(t, m_liq, fill.a_eff_body),
        low_g_regime: low_g,
    }
}

/// Point-mass inertia contribution about an arbitrary CG (no local tensor).
fn point_mass_parallel(i: &mut InertiaTensor3, mass_kg: f64, r: [f64; 3]) {
    i.add_parallel_axis(mass_kg, r, [0.0, 0.0, 0.0]);
}

/// Inputs for one live mass-properties evaluation (zero heap: caller owns buffers).
#[derive(Clone, Copy, Debug)]
pub struct LiveMassInput<'a> {
    pub file: &'a MassPropertiesFile,
    pub lox_liquid_kg: f64,
    pub lox_vapor_kg: f64,
    pub lox_ullage_he_kg: f64,
    pub lch4_liquid_kg: f64,
    pub lch4_vapor_kg: f64,
    pub lch4_ullage_he_kg: f64,
    pub copv_he_kg: f64,
    pub rcs_prop_kg: f64,
    pub a_eff_body: [f64; 3],
    /// Lateral slosh displacements per tank (lox, lch4) in body X/Y (m).
    pub slosh_disp_lox: [f64; 2],
    pub slosh_disp_lch4: [f64; 2],
}

#[derive(Clone, Copy, Debug, Default)]
pub struct LiveMassOutput {
    pub mass_kg: f64,
    pub cg_body_m: [f64; 3],
    pub inertia: InertiaTensor3,
    pub dry_kg: f64,
    pub tvc_trim_pitch_rad: f64,
    pub tvc_trim_yaw_rad: f64,
    pub housner_lox: HousnerMode,
    pub housner_lch4: HousnerMode,
}

/// Recompute instantaneous mass, CG, and full 3×3 I_cg (zero allocations).
pub fn evaluate_live_mass(inp: LiveMassInput<'_>) -> LiveMassOutput {
    let f = inp.file;
    let mut out = LiveMassOutput::default();

    // ---- dry components ----
    let mut m_sum = 0.0;
    let mut mx = 0.0;
    let mut my = 0.0;
    let mut mz = 0.0;
    for c in &f.components {
        if c.optional_payload && c.mass_kg <= 0.0 {
            continue;
        }
        let m = c.mass_kg.max(0.0);
        let cen = c.centroid_body_m;
        m_sum += m;
        mx += m * cen[0];
        my += m * cen[1];
        mz += m * cen[2];
    }
    out.dry_kg = m_sum;

    // ---- propellant / pressurant point masses ----
    let lox_t = f.tanks.iter().find(|t| t.resource == "lox");
    let lch4_t = f.tanks.iter().find(|t| t.resource == "lch4");

    let fill_lox = TankFillState {
        liquid_kg: inp.lox_liquid_kg,
        vapor_kg: inp.lox_vapor_kg,
        ullage_he_kg: inp.lox_ullage_he_kg,
        a_eff_body: inp.a_eff_body,
    };
    let fill_lch4 = TankFillState {
        liquid_kg: inp.lch4_liquid_kg,
        vapor_kg: inp.lch4_vapor_kg,
        ullage_he_kg: inp.lch4_ullage_he_kg,
        a_eff_body: inp.a_eff_body,
    };

    let (lox_cg, housner_lox) = if let Some(t) = lox_t {
        let h = housner_mode(t, &fill_lox, &f.slosh);
        let mut cg = h.r_liquid_cg_body;
        // Slosh mass offset shifts instantaneous liquid CG
        cg[0] += inp.slosh_disp_lox[0] * (h.m1_kg / inp.lox_liquid_kg.max(1.0));
        cg[1] += inp.slosh_disp_lox[1] * (h.m1_kg / inp.lox_liquid_kg.max(1.0));
        (cg, h)
    } else {
        ([0.0, 0.78, 0.18], HousnerMode::default())
    };
    let (lch4_cg, housner_lch4) = if let Some(t) = lch4_t {
        let h = housner_mode(t, &fill_lch4, &f.slosh);
        let mut cg = h.r_liquid_cg_body;
        cg[0] += inp.slosh_disp_lch4[0] * (h.m1_kg / inp.lch4_liquid_kg.max(1.0));
        cg[1] += inp.slosh_disp_lch4[1] * (h.m1_kg / inp.lch4_liquid_kg.max(1.0));
        (cg, h)
    } else {
        ([0.0, -0.72, 0.09], HousnerMode::default())
    };
    out.housner_lox = housner_lox;
    out.housner_lch4 = housner_lch4;

    let add_point = |m: f64, p: [f64; 3], ms: &mut f64, mx: &mut f64, my: &mut f64, mz: &mut f64| {
        let mm = m.max(0.0);
        *ms += mm;
        *mx += mm * p[0];
        *my += mm * p[1];
        *mz += mm * p[2];
    };

    add_point(inp.lox_liquid_kg, lox_cg, &mut m_sum, &mut mx, &mut my, &mut mz);
    add_point(
        inp.lox_vapor_kg + inp.lox_ullage_he_kg,
        [
            lox_t.map(|t| t.cylinder_center_body_m[0]).unwrap_or(0.0),
            lox_t.map(|t| t.cylinder_center_body_m[1]).unwrap_or(0.78),
            lox_t.map(|t| t.cylinder_center_body_m[2]).unwrap_or(0.35) + 0.25,
        ],
        &mut m_sum,
        &mut mx,
        &mut my,
        &mut mz,
    );
    add_point(inp.lch4_liquid_kg, lch4_cg, &mut m_sum, &mut mx, &mut my, &mut mz);
    add_point(
        inp.lch4_vapor_kg + inp.lch4_ullage_he_kg,
        [
            lch4_t.map(|t| t.cylinder_center_body_m[0]).unwrap_or(0.0),
            lch4_t.map(|t| t.cylinder_center_body_m[1]).unwrap_or(-0.72),
            lch4_t.map(|t| t.cylinder_center_body_m[2]).unwrap_or(0.20) + 0.20,
        ],
        &mut m_sum,
        &mut mx,
        &mut my,
        &mut mz,
    );

    for p in &f.pressurant {
        let m = if p.id.contains("rcs") {
            inp.rcs_prop_kg
        } else {
            inp.copv_he_kg
        };
        add_point(m, p.centroid_body_m, &mut m_sum, &mut mx, &mut my, &mut mz);
    }

    let inv = 1.0 / m_sum.max(1.0);
    let cg = [mx * inv, my * inv, mz * inv];
    out.mass_kg = m_sum;
    out.cg_body_m = cg;

    // ---- assemble I_cg ----
    let mut inertia = InertiaTensor3::default();
    for c in &f.components {
        if c.optional_payload && c.mass_kg <= 0.0 {
            continue;
        }
        let cen = c.centroid_body_m;
        let r = [cen[0] - cg[0], cen[1] - cg[1], cen[2] - cg[2]];
        inertia.add_parallel_axis(c.mass_kg, r, c.i_local);
    }
    // Solid right-circular cylinder local principal inertia about its own CG (axis along +Z).
    // Including local column inertia makes liquid fill a true rigid subset (Steiner monotonicity).
    let cyl_local_i = |m_kg: f64, r_m: f64, h_m: f64| -> [f64; 3] {
        if m_kg <= 0.0 {
            return [0.0; 3];
        }
        let r2 = r_m * r_m;
        let h2 = h_m * h_m;
        let i_trans = m_kg * (3.0 * r2 + h2) / 12.0;
        let i_axial = 0.5 * m_kg * r2;
        [i_trans, i_trans, i_axial]
    };
    // Liquid as cylindrical column (m0 rigid + m1 sloshing), each carrying its proportional local inertia
    if let Some(t) = lox_t {
        let h = housner_lox;
        let r0 = [
            h.r_liquid_cg_body[0] - cg[0],
            h.r_liquid_cg_body[1] - cg[1],
            h.r_liquid_cg_body[2] - cg[2],
        ];
        let i0 = cyl_local_i(h.m0_kg, t.cylinder_radius_m, h.h_fill_m);
        inertia.add_parallel_axis(h.m0_kg, r0, i0);
        let r1 = [
            h.r_liquid_cg_body[0] + inp.slosh_disp_lox[0] - cg[0],
            h.r_liquid_cg_body[1] + inp.slosh_disp_lox[1] - cg[1],
            h.r_liquid_cg_body[2] - cg[2],
        ];
        let i1 = cyl_local_i(h.m1_kg, t.cylinder_radius_m, h.h_fill_m);
        inertia.add_parallel_axis(h.m1_kg, r1, i1);
        // vapor + ullage He near top
        let top = [
            t.cylinder_center_body_m[0] - cg[0],
            t.cylinder_center_body_m[1] - cg[1],
            t.cylinder_center_body_m[2] + 0.25 - cg[2],
        ];
        point_mass_parallel(
            &mut inertia,
            inp.lox_vapor_kg + inp.lox_ullage_he_kg,
            top,
        );
    } else {
        point_mass_parallel(
            &mut inertia,
            inp.lox_liquid_kg + inp.lox_vapor_kg + inp.lox_ullage_he_kg,
            [lox_cg[0] - cg[0], lox_cg[1] - cg[1], lox_cg[2] - cg[2]],
        );
    }
    if let Some(t) = lch4_t {
        let h = housner_lch4;
        let r0 = [
            h.r_liquid_cg_body[0] - cg[0],
            h.r_liquid_cg_body[1] - cg[1],
            h.r_liquid_cg_body[2] - cg[2],
        ];
        let i0 = cyl_local_i(h.m0_kg, t.cylinder_radius_m, h.h_fill_m);
        inertia.add_parallel_axis(h.m0_kg, r0, i0);
        let r1 = [
            h.r_liquid_cg_body[0] + inp.slosh_disp_lch4[0] - cg[0],
            h.r_liquid_cg_body[1] + inp.slosh_disp_lch4[1] - cg[1],
            h.r_liquid_cg_body[2] - cg[2],
        ];
        let i1 = cyl_local_i(h.m1_kg, t.cylinder_radius_m, h.h_fill_m);
        inertia.add_parallel_axis(h.m1_kg, r1, i1);
        let top = [
            t.cylinder_center_body_m[0] - cg[0],
            t.cylinder_center_body_m[1] - cg[1],
            t.cylinder_center_body_m[2] + 0.20 - cg[2],
        ];
        point_mass_parallel(
            &mut inertia,
            inp.lch4_vapor_kg + inp.lch4_ullage_he_kg,
            top,
        );
    } else {
        point_mass_parallel(
            &mut inertia,
            inp.lch4_liquid_kg + inp.lch4_vapor_kg + inp.lch4_ullage_he_kg,
            [
                lch4_cg[0] - cg[0],
                lch4_cg[1] - cg[1],
                lch4_cg[2] - cg[2],
            ],
        );
    }
    for p in &f.pressurant {
        let m = if p.id.contains("rcs") {
            inp.rcs_prop_kg
        } else {
            inp.copv_he_kg
        };
        let r = [
            p.centroid_body_m[0] - cg[0],
            p.centroid_body_m[1] - cg[1],
            p.centroid_body_m[2] - cg[2],
        ];
        inertia.add_parallel_axis(m, r, p.i_local);
    }

    // Floor diagonals for numerical safety
    inertia.ixx = inertia.ixx.max(1.0);
    inertia.iyy = inertia.iyy.max(1.0);
    inertia.izz = inertia.izz.max(1.0);
    out.inertia = inertia;

    // Exact TVC trim to align thrust vector from gimbal pivot through live CG
    if let Some(jd) = f.jet_damping.as_ref().filter(|j| j.enabled) {
        let piv = jd.tvc_pivot_body_m.unwrap_or(jd.exit_body_m);
        let dz = (cg[2] - piv[2]).max(0.05);
        out.tvc_trim_pitch_rad = (cg[0] - piv[0]).atan2(dz);
        out.tvc_trim_yaw_rad = (cg[1] - piv[1]).atan2(dz);
    }

    out
}

/// Jet-damping torque from propellant mass leaving the nozzle (N·m).
/// τ = −ṁ (r_exit − r_cg) × v_exit_body; for axial exhaust v ≈ (0,0,−ve).
pub fn jet_damping_torque_nm(
    mdot_kg_s: f64,
    ve_m_s: f64,
    r_cg: [f64; 3],
    r_exit: [f64; 3],
) -> [f64; 3] {
    if mdot_kg_s <= 0.0 || ve_m_s <= 0.0 {
        return [0.0, 0.0, 0.0];
    }
    let rx = r_exit[0] - r_cg[0];
    let ry = r_exit[1] - r_cg[1];
    let rz = r_exit[2] - r_cg[2];
    // v_exit ≈ (0, 0, −ve) in body
    let vx = 0.0;
    let vy = 0.0;
    let vz = -ve_m_s;
    let hx = ry * vz - rz * vy;
    let hy = rz * vx - rx * vz;
    let hz = rx * vy - ry * vx;
    [-mdot_kg_s * hx, -mdot_kg_s * hy, -mdot_kg_s * hz]
}

/// Gravity-gradient torque τ = 3μ/r³ â × (I â) where â is the body-frame nadir unit vector.
pub fn gravity_gradient_torque_nm(
    mu_m3_s2: f64,
    r_mci_m: f64,
    nadir_body: [f64; 3],
    inertia: InertiaTensor3,
) -> [f64; 3] {
    let r = r_mci_m.max(1.0e5);
    let k = 3.0 * mu_m3_s2 / (r * r * r);
    let h = inertia.apply(nadir_body[0], nadir_body[1], nadir_body[2]);
    // â × H
    [
        k * (nadir_body[1] * h[2] - nadir_body[2] * h[1]),
        k * (nadir_body[2] * h[0] - nadir_body[0] * h[2]),
        k * (nadir_body[0] * h[1] - nadir_body[1] * h[0]),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_file() -> MassPropertiesFile {
        let raw = include_str!("../../../crafts/nova_c/mass_properties.toml");
        toml::from_str(raw).expect("parse nova_c mass_properties.toml")
    }

    #[test]
    fn asymmetric_drain_shifts_cg_and_offdiag() {
        let f = sample_file();
        assert!(f.use_live_inertia);
        let full = evaluate_live_mass(LiveMassInput {
            file: &f,
            lox_liquid_kg: 746.0,
            lox_vapor_kg: 0.3,
            lox_ullage_he_kg: 0.05,
            lch4_liquid_kg: 213.0,
            lch4_vapor_kg: 0.1,
            lch4_ullage_he_kg: 0.04,
            copv_he_kg: 3.9,
            rcs_prop_kg: 14.0,
            a_eff_body: [0.0, 0.0, 1.62],
            slosh_disp_lox: [0.0, 0.0],
            slosh_disp_lch4: [0.0, 0.0],
        });
        let asym = evaluate_live_mass(LiveMassInput {
            file: &f,
            lox_liquid_kg: 100.0,
            lox_vapor_kg: 0.3,
            lox_ullage_he_kg: 0.05,
            lch4_liquid_kg: 200.0,
            lch4_vapor_kg: 0.1,
            lch4_ullage_he_kg: 0.04,
            copv_he_kg: 3.9,
            rcs_prop_kg: 14.0,
            a_eff_body: [0.0, 0.0, 1.62],
            slosh_disp_lox: [0.0, 0.0],
            slosh_disp_lch4: [0.0, 0.0],
        });
        // Exact analytical first-moment dCG_z for draining lower LOX (746 -> 100 kg) & upper LCH4 (213 -> 200 kg)
        let lox_t = f.tanks.iter().find(|t| t.resource == "lox").unwrap();
        let lch4_t = f.tanks.iter().find(|t| t.resource == "lch4").unwrap();
        let a_eff = [0.0, 0.0, 1.62];
        let z_lox_full = liquid_cg_body(lox_t, 746.0, a_eff)[2];
        let z_lch4_full = liquid_cg_body(lch4_t, 213.0, a_eff)[2];
        let z_lox_asym = liquid_cg_body(lox_t, 100.0, a_eff)[2];
        let z_lch4_asym = liquid_cg_body(lch4_t, 200.0, a_eff)[2];
        let m_fixed = full.mass_kg - 746.0 - 213.0;
        let mz_fixed = full.mass_kg * full.cg_body_m[2] - 746.0 * z_lox_full - 213.0 * z_lch4_full;
        let expected_z_asym = (mz_fixed + 100.0 * z_lox_asym + 200.0 * z_lch4_asym) / (m_fixed + 100.0 + 200.0);
        let expected_dz = expected_z_asym - full.cg_body_m[2];
        let actual_dz = asym.cg_body_m[2] - full.cg_body_m[2];
        assert!(
            expected_dz > 0.04,
            "expected substantial upward CG_z shift on lower-LOX drain, got expected_dz={expected_dz:.6}"
        );
        assert!(
            (actual_dz - expected_dz).abs() <= 0.005,
            "actual dCG_z ({actual_dz:.6} m) must match analytical expected ({expected_dz:.6} m) within 5 mm"
        );
        assert!(
            asym.inertia.ixy.abs() + asym.inertia.ixz.abs() + asym.inertia.iyz.abs() > 1e-3,
            "expected nonzero off-diagonal products: {:?}",
            asym.inertia
        );
        assert!(
            asym.tvc_trim_pitch_rad.abs() + asym.tvc_trim_yaw_rad.abs() > 1e-4,
            "CG offset must force nonzero TVC trim"
        );
        // Ixx/Iyy vs Izz change disproportionately when propellant drains
        let d_xx = (full.inertia.ixx - asym.inertia.ixx).abs();
        let d_zz = (full.inertia.izz - asym.inertia.izz).abs();
        assert!(d_xx > 1.0 || d_zz > 1.0);
    }

    #[test]
    fn housner_mode_peaks_at_mid_fill() {
        let f = sample_file();
        let t = f.tanks.iter().find(|t| t.resource == "lox").unwrap();
        let mid = housner_mode(
            t,
            &TankFillState {
                liquid_kg: 400.0,
                a_eff_body: [0.0, 0.0, 1.62],
                ..TankFillState::default()
            },
            &f.slosh,
        );
        let empty = housner_mode(
            t,
            &TankFillState {
                liquid_kg: 5.0,
                a_eff_body: [0.0, 0.0, 1.62],
                ..TankFillState::default()
            },
            &f.slosh,
        );
        assert!(mid.m1_kg > empty.m1_kg);
        assert!(mid.omega_1_rad_s > 0.1);
    }

    #[test]
    fn gravity_gradient_matches_analytical_diag() {
        let i = InertiaTensor3::from_diag(2000.0, 2000.0, 800.0);
        let nadir = [0.0, 0.0, 1.0];
        let mu = 4.904_869_5e12_f64;
        let r = 1_837_000.0_f64 + 100_000.0;
        let tau = gravity_gradient_torque_nm(mu, r, nadir, i);
        // â = ẑ, I â = (0,0,Izz), â × Iâ = 0 for principal alignment
        assert!(tau[0].abs() < 1e-9 && tau[1].abs() < 1e-9 && tau[2].abs() < 1e-9);
        let nadir2 = [0.0, 1.0 / 2f64.sqrt(), 1.0 / 2f64.sqrt()];
        let tau2 = gravity_gradient_torque_nm(mu, r, nadir2, i);
        let k = 3.0 * mu / (r * r * r);
        let h = i.apply(nadir2[0], nadir2[1], nadir2[2]);
        let expect = [
            k * (nadir2[1] * h[2] - nadir2[2] * h[1]),
            k * (nadir2[2] * h[0] - nadir2[0] * h[2]),
            k * (nadir2[0] * h[1] - nadir2[1] * h[0]),
        ];
        assert!((tau2[0] - expect[0]).abs() < 1e-9);
        assert!(tau2[0].abs() + tau2[1].abs() + tau2[2].abs() > 1e-6);
    }

    #[test]
    fn inertia_monotonicity_tvc_trim_and_slosh_w1_invariants() {
        let f = sample_file();
        let eval = |lox: f64, lch4: f64| {
            evaluate_live_mass(LiveMassInput {
                file: &f,
                lox_liquid_kg: lox,
                lox_vapor_kg: 0.0,
                lox_ullage_he_kg: 0.0,
                lch4_liquid_kg: lch4,
                lch4_vapor_kg: 0.0,
                lch4_ullage_he_kg: 0.0,
                copv_he_kg: 3.91,
                rcs_prop_kg: 14.0,
                a_eff_body: [0.0, 0.0, 1.62],
                slosh_disp_lox: [0.0, 0.0],
                slosh_disp_lch4: [0.0, 0.0],
            })
        };
        let full = eval(746.0, 213.0);
        let wet25 = eval(746.0 * 0.25, 213.0 * 0.25);
        let dry = eval(0.0, 0.0);

        // Steiner's theorem monotonicity for static rigid subsets: FULL >= 25% >= DRY on all 3 axes
        assert!(full.inertia.ixx >= wet25.inertia.ixx && wet25.inertia.ixx >= dry.inertia.ixx,
            "Ixx non-monotonic: full={} wet25={} dry={}", full.inertia.ixx, wet25.inertia.ixx, dry.inertia.ixx);
        assert!(full.inertia.iyy >= wet25.inertia.iyy && wet25.inertia.iyy >= dry.inertia.iyy,
            "Iyy non-monotonic: full={} wet25={} dry={}", full.inertia.iyy, wet25.inertia.iyy, dry.inertia.iyy);
        assert!(full.inertia.izz >= wet25.inertia.izz && wet25.inertia.izz >= dry.inertia.izz,
            "Izz non-monotonic: full={} wet25={} dry={}", full.inertia.izz, wet25.inertia.izz, dry.inertia.izz);
        assert!(full.inertia.iyy - dry.inertia.iyy > 100.0,
            "959 kg propellant must add substantial Iyy inertia, got delta={}", full.inertia.iyy - dry.inertia.iyy);

        // Exact atan2 TVC trim about gimbal pivot
        let piv = f.jet_damping.as_ref().unwrap().tvc_pivot_body_m.unwrap();
        for s in [full, wet25, dry] {
            let dz = s.cg_body_m[2] - piv[2];
            let exp_p = (s.cg_body_m[0] - piv[0]).atan2(dz);
            let exp_y = (s.cg_body_m[1] - piv[1]).atan2(dz);
            assert!((s.tvc_trim_pitch_rad - exp_p).abs() < 1e-12);
            assert!((s.tvc_trim_yaw_rad - exp_y).abs() < 1e-12);
        }

        // Fill-height slosh w1 dependence via tanh(1.84 * h / R)
        assert!(full.housner_lox.omega_1_rad_s > wet25.housner_lox.omega_1_rad_s + 0.05,
            "expected slosh w1(full) > w1(25%): full={} wet25={}",
            full.housner_lox.omega_1_rad_s, wet25.housner_lox.omega_1_rad_s);
    }
}
