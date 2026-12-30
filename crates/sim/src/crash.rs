//! Lunar crash physics, per-part structural impact damage, catastrophic breakup into
//! real `model.gltf`-derived ballistic rigid-body debris fragments, crater-scaling
//! terrain bowl + raised rim state, vacuum ejecta / deflagration cues, and strict
//! heightfield non-penetration (`h >= h_terrain(lat, lon) + dh_crater` for every fragment).

use serde::{Deserialize, Serialize};

use crate::constants::{MOON_MU_M3_S2, MOON_RADIUS_M};
use crate::contact::BoulderCollider;
use crate::craft::DebrisGroupDef;
use crate::terrain_eval::{TerrainEval, TileHeightProvider};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ImpactLimits {
    pub nominal_vn_mps: f64,
    pub hard_vn_mps: f64,
    pub catastrophic_vt_mps: f64,
    pub hull_impact_limit_mps: f64,
}

impl Default for ImpactLimits {
    fn default() -> Self {
        Self {
            nominal_vn_mps: 3.0,
            hard_vn_mps: 12.0,
            catastrophic_vt_mps: 14.0,
            hull_impact_limit_mps: 6.5,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ImpactOutcome {
    Nominal,
    HardLanding {
        collapsed_legs: [bool; 6],
        cracked_pv: bool,
        pipe_leak_segment: Option<String>,
        peak_g: f64,
        energy_kj: f64,
    },
    Catastrophic {
        vn_mps: f64,
        vt_mps: f64,
        peak_g: f64,
        energy_kj: f64,
        deflagration_yield: f64,
        breached_tanks: Vec<String>,
    },
}

pub fn classify_impact(
    limits: &ImpactLimits,
    mass_kg: f64,
    vn_mps: f64,
    vt_mps: f64,
    hull_contact: bool,
    lox_kg: f64,
    lch4_kg: f64,
    tilt_deg: f64,
) -> ImpactOutcome {
    let vn = vn_mps.abs();
    let vt = vt_mps.abs();
    let energy_kj = 0.5 * mass_kg.max(1.0) * (vn * vn + vt * vt) * 1e-3;
    let peak_g = ((vn.hypot(vt) / 0.045) / 9.80665).clamp(1.0, 450.0);

    let hull_crash = hull_contact && vn.hypot(vt) >= limits.hull_impact_limit_mps;
    let vertical_crash = vn >= limits.hard_vn_mps;
    let horiz_crash = vt >= limits.catastrophic_vt_mps && vn >= 2.2;
    let tipped_slam = tilt_deg >= 62.0 && vn.hypot(vt) >= limits.hull_impact_limit_mps;

    if hull_crash || vertical_crash || horiz_crash || tipped_slam {
        let mut breached = Vec::new();
        if lox_kg > 0.1 {
            breached.push("lox_main".to_owned());
        }
        if lch4_kg > 0.1 {
            breached.push("lch4_main".to_owned());
        }
        let deflag = if lox_kg > 0.5 && lch4_kg > 0.5 {
            (lox_kg.min(lch4_kg * 3.5) / 300.0).clamp(0.25, 1.0)
        } else {
            0.0
        };
        return ImpactOutcome::Catastrophic {
            vn_mps: vn,
            vt_mps: vt,
            peak_g,
            energy_kj,
            deflagration_yield: deflag,
            breached_tanks: breached,
        };
    }

    if vn > limits.nominal_vn_mps || vt > 5.0 || (hull_contact && vn > 1.8) {
        let severity = ((vn - limits.nominal_vn_mps)
            / (limits.hard_vn_mps - limits.nominal_vn_mps).max(1.0))
        .clamp(0.1, 1.0);
        let n_collapse = ((severity * 4.0).ceil() as usize).clamp(1, 6);
        let mut collapsed = [false; 6];
        for i in 0..n_collapse {
            collapsed[i] = true;
        }
        let cracked_pv = severity > 0.45 || hull_contact;
        let pipe_leak_segment = if severity > 0.30 {
            Some("rcs_latch_q0".to_owned())
        } else {
            None
        };
        return ImpactOutcome::HardLanding {
            collapsed_legs: collapsed,
            cracked_pv,
            pipe_leak_segment,
            peak_g,
            energy_kj,
        };
    }

    ImpactOutcome::Nominal
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum DebrisPartKind {
    LandingLeg,
    SolarPanel,
    TankHalf,
    MliPanel,
    EngineBell,
    BusChunk,
    Antenna,
    RcsPod,
}

impl DebrisPartKind {
    pub fn from_tag(tag: &str) -> Self {
        match tag {
            "leg" | "landing_leg" => Self::LandingLeg,
            "solar_panel" => Self::SolarPanel,
            "tank_shell" | "tank_half" => Self::TankHalf,
            "mli_shred" | "mli_panel" => Self::MliPanel,
            "engine_bell" => Self::EngineBell,
            "hga_dish" | "antenna" => Self::Antenna,
            "rcs_pod" => Self::RcsPod,
            _ => Self::BusChunk,
        }
    }
}

/// Persistent dynamic impact crater bowl + raised ejecta rim + velocity-aligned ray decal.
/// Uses the exact same analytical radial profile as `shader.wgsl` so settled debris rests
/// directly inside the visual crater bowl / rim with zero floating or terrain clipping.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ImpactCraterState {
    pub active: bool,
    pub center_mci: [f64; 3],
    pub up_mci: [f64; 3],
    /// Unit horizontal downrange velocity vector in MCI (for asymmetric oblique ejecta rays).
    pub vel_dir_mci: [f64; 3],
    /// Crater bowl radius (m) from gravity-regime scaling `D ~ k * (E_k / (rho_reg * g))^0.25`.
    pub radius_m: f64,
    /// Bowl depth at `r = 0` (m, positive downward).
    pub depth_m: f64,
    /// Raised ejecta rim peak at `r ≈ radius_m` (m, positive upward).
    pub rim_height_m: f64,
    /// Darkened overturned-regolith / soot ray strength [0, 1].
    pub scorch_strength: f64,
    /// Oblique impact asymmetry [0, 1] (`0` = vertical, `1` = shallow grazing).
    pub asymmetry: f64,
}

impl ImpactCraterState {
    /// Compute crater parameters from impact kinetic energy and velocity geometry.
    pub fn from_impact(
        center_mci: [f64; 3],
        up_mci: [f64; 3],
        vel_dir_mci: [f64; 3],
        energy_kj: f64,
        vn_mps: f64,
        vt_mps: f64,
        deflagration_yield: f64,
    ) -> Self {
        let e_j = (energy_kj.max(1.0)) * 1000.0;
        const RHO_REGOLITH: f64 = 1500.0;
        const G_MOON: f64 = 1.622;
        // Gravity-regime lunar impact scaling law: D ~ k * (E / (rho * g))^0.25
        let diameter_m = (1.42 * (e_j / (RHO_REGOLITH * G_MOON)).powf(0.25)).clamp(3.6, 15.0);
        let radius_m = 0.5 * diameter_m;
        let depth_m = (radius_m * 0.21).clamp(0.32, 1.45);
        let rim_height_m = (depth_m * 0.34).clamp(0.11, 0.48);
        let asymmetry = (vt_mps.abs() / (vn_mps.abs() + vt_mps.abs()).max(1.0)).clamp(0.0, 0.92);
        let scorch_strength = (0.52 + 0.38 * deflagration_yield + 0.10 * (energy_kj / 1200.0).min(1.0))
            .clamp(0.40, 1.0);
        Self {
            active: true,
            center_mci,
            up_mci,
            vel_dir_mci,
            radius_m,
            depth_m,
            rim_height_m,
            scorch_strength,
            asymmetry,
        }
    }

    /// Exact radial height displacement `dh(r)` (m, negative inside bowl, positive on raised rim).
    /// Must stay matched to `eval_crash_crater_dh` in `crates/render/src/shader.wgsl`.
    #[inline]
    pub fn height_offset_at_radius(&self, r_m: f64) -> f64 {
        if !self.active || self.radius_m <= 1e-3 {
            return 0.0;
        }
        let u = r_m / self.radius_m;
        if u >= 2.8 {
            return 0.0;
        }
        let bowl = if u < 1.0 {
            -self.depth_m * (1.0 - u * u).powf(1.55)
        } else {
            0.0
        };
        let rim_d = (u - 1.06) / 0.42;
        let rim = self.rim_height_m * (-rim_d * rim_d).exp();
        bowl + rim
    }

    /// Analytical crater height offset at an arbitrary MCI point `pos_mci`.
    pub fn height_offset_m(&self, pos_mci: [f64; 3]) -> f64 {
        if !self.active || self.radius_m <= 1e-3 {
            return 0.0;
        }
        let dx = [
            pos_mci[0] - self.center_mci[0],
            pos_mci[1] - self.center_mci[1],
            pos_mci[2] - self.center_mci[2],
        ];
        let dn = dot3(dx, self.up_mci);
        let t = [
            dx[0] - self.up_mci[0] * dn,
            dx[1] - self.up_mci[1] * dn,
            dx[2] - self.up_mci[2] * dn,
        ];
        self.height_offset_at_radius(norm3(t))
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DebrisFragment {
    pub id: String,
    pub kind: DebrisPartKind,
    /// Real `model.gltf` sub-mesh partition ID (matches `crafts/<id>/craft.toml` `[[debris_groups]]`).
    #[serde(default)]
    pub mesh_group_id: String,
    /// Source glTF node reference from `craft.toml`.
    #[serde(default)]
    pub gltf_node: String,
    pub pos_mci: [f64; 3],
    pub vel_mci: [f64; 3],
    pub quat: [f64; 4],
    pub omega_body: [f64; 3],
    pub half_extents_m: [f64; 3],
    #[serde(default)]
    pub inertia_body_kg_m2: [f64; 3],
    pub radius_m: f64,
    pub mass_kg: f64,
    pub settled: bool,
    pub bounce_count: u32,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DebrisDustPuff {
    pub pos_mci: [f64; 3],
    pub age_s: f32,
    pub max_age_s: f32,
    pub scale_m: f32,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CrashSummary {
    pub impact_vn_mps: f64,
    pub impact_vt_mps: f64,
    pub peak_g: f64,
    pub impact_energy_kj: f64,
    pub deflagration_yield: f64,
    pub breached_tanks: Vec<String>,
    pub fragment_count: usize,
    pub impact_pos_mci: [f64; 3],
    pub impact_up_mci: [f64; 3],
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CrashDebrisField {
    pub summary: CrashSummary,
    #[serde(default)]
    pub crater: ImpactCraterState,
    pub fragments: Vec<DebrisFragment>,
    pub dust_puffs: Vec<DebrisDustPuff>,
    pub elapsed_s: f64,
    pub all_settled: bool,
}

fn norm3(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn quat_rot(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let t = [
        2.0 * (q[2] * v[2] - q[3] * v[1]),
        2.0 * (q[3] * v[0] - q[1] * v[2]),
        2.0 * (q[1] * v[1] - q[2] * v[0]),
    ];
    [
        v[0] + q[0] * t[0] + (q[2] * t[2] - q[3] * t[1]),
        v[1] + q[0] * t[1] + (q[3] * t[0] - q[1] * t[2]),
        v[2] + q[0] * t[2] + (q[1] * t[1] - q[2] * t[0]),
    ]
}

/// Exact projected half-height of an oriented bounding box along unit `up_world`
/// so settled debris pieces rest directly on the lunar regolith / crater floor (attached shadows).
fn obb_support_height(quat: [f64; 4], half: [f64; 3], up_world: [f64; 3]) -> f64 {
    let ex = quat_rot(quat, [1.0, 0.0, 0.0]);
    let ey = quat_rot(quat, [0.0, 1.0, 0.0]);
    let ez = quat_rot(quat, [0.0, 0.0, 1.0]);
    (dot3(ex, up_world).abs() * half[0]
        + dot3(ey, up_world).abs() * half[1]
        + dot3(ez, up_world).abs() * half[2])
    .max(0.035)
}

fn lcg(seed: &mut u64) -> f64 {
    *seed = seed
        .wrapping_mul(6364136223846793005)
        .wrapping_add(1442695040888963407);
    ((*seed >> 11) as f64) * (1.0 / ((1u64 << 53) as f64))
}

/// Fallback 20 structural part descriptors matching `crafts/nova_c_im3/craft.toml`
/// when `spawn_from_impact` is invoked directly without a `CraftPackage`.
pub fn default_nova_c_debris_groups() -> Vec<DebrisGroupDef> {
    let raw: &[(&str, &str, &str, [f64; 3], [f64; 3], f64)] = &[
        ("leg_0", "leg", "M-1_A_M-1_A_0:leg0", [1.45, 0.03, -1.35], [0.58, 0.24, 0.72], 14.5),
        ("leg_1", "leg", "M-1_A_M-1_A_0:leg1", [0.74, 1.28, -1.35], [0.45, 0.52, 0.72], 14.5),
        ("leg_2", "leg", "M-1_A_M-1_A_0:leg2", [-0.74, 1.28, -1.35], [0.45, 0.52, 0.72], 14.5),
        ("leg_3", "leg", "M-1_A_M-1_A_0:leg3", [-1.45, 0.03, -1.35], [0.58, 0.24, 0.72], 14.5),
        ("leg_4", "leg", "M-1_A_M-1_A_0:leg4", [-0.74, -1.24, -1.35], [0.45, 0.52, 0.72], 14.5),
        ("leg_5", "leg", "M-1_A_M-1_A_0:leg5", [0.74, -1.24, -1.35], [0.45, 0.52, 0.72], 14.5),
        ("vr900_bell", "engine_bell", "M-1_A_M-1_A_0:c463", [0.00, 0.03, -1.44], [0.26, 0.26, 0.45], 42.0),
        ("sp_top", "solar_panel", "M-1_B_M-1_B_0:sp_top", [0.00, 0.03, 1.98], [0.76, 0.68, 0.14], 16.0),
        ("sp_stbd", "solar_panel", "M-1_B_M-1_B_0:sp_stbd", [0.68, -0.25, 0.52], [0.22, 0.42, 0.85], 9.5),
        ("sp_port", "solar_panel", "M-1_B_M-1_B_0:sp_port", [-0.68, -0.25, 0.52], [0.22, 0.42, 0.85], 9.5),
        ("hga_dish", "hga_dish", "M-1_A_M-1_A_0:hga", [0.18, -0.82, 1.18], [0.30, 0.24, 0.30], 7.2),
        ("rcs_pod_0", "rcs_pod", "M-1_A_M-1_A_0:c364", [1.12, 0.42, 1.67], [0.22, 0.22, 0.20], 3.6),
        ("rcs_pod_1", "rcs_pod", "M-1_A_M-1_A_0:c365", [1.11, -0.38, 1.67], [0.22, 0.22, 0.20], 3.6),
        ("rcs_pod_2", "rcs_pod", "M-1_A_M-1_A_0:c396", [-1.11, 0.44, 1.67], [0.22, 0.22, 0.20], 3.6),
        ("rcs_pod_3", "rcs_pod", "M-1_A_M-1_A_0:c395", [-1.12, -0.35, 1.67], [0.22, 0.22, 0.20], 3.6),
        ("bus_decal_a", "bus_panel", "M-1_A_M-1_A_0:bus_upper_a", [0.00, 0.45, 1.05], [0.58, 0.34, 0.62], 72.0),
        ("bus_decal_b", "bus_panel", "M-1_A_M-1_A_0:bus_upper_b", [0.00, -0.35, 1.05], [0.58, 0.34, 0.62], 72.0),
        ("tank_lox_shell", "tank_shell", "M-1_A_M-1_A_0:core_stbd", [0.32, 0.03, -0.15], [0.38, 0.48, 0.56], 54.0),
        ("tank_lch4_shell", "tank_shell", "M-1_A_M-1_A_0:core_port", [-0.32, 0.03, -0.15], [0.38, 0.48, 0.56], 54.0),
        ("mli_gold_a", "mli_shred", "M-1_B_M-1_B_0:mli_lower", [0.00, -0.38, -0.25], [0.56, 0.34, 0.52], 32.0),
    ];
    raw.iter()
        .map(|(id, kind, node, c, h, m)| DebrisGroupDef {
            id: (*id).to_owned(),
            label: (*id).to_owned(),
            kind: (*kind).to_owned(),
            gltf_node: (*node).to_owned(),
            center_body_m: *c,
            half_extents_m: *h,
            mass_kg: *m,
            model_bounds: None,
        })
        .collect()
}

impl CrashDebrisField {
    #[allow(clippy::too_many_arguments)]
    pub fn spawn_from_impact(
        impact_pos_mci: [f64; 3],
        vel_mci: [f64; 3],
        quat_b2m: [f64; 4],
        ground_h_m: f64,
        vn_mps: f64,
        vt_mps: f64,
        peak_g: f64,
        energy_kj: f64,
        deflagration_yield: f64,
        breached_tanks: Vec<String>,
    ) -> Self {
        let defaults = default_nova_c_debris_groups();
        Self::spawn_from_impact_with_groups(
            impact_pos_mci,
            vel_mci,
            quat_b2m,
            ground_h_m,
            vn_mps,
            vt_mps,
            peak_g,
            energy_kj,
            deflagration_yield,
            breached_tanks,
            &defaults,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn spawn_from_impact_with_groups(
        impact_pos_mci: [f64; 3],
        vel_mci: [f64; 3],
        quat_b2m: [f64; 4],
        ground_h_m: f64,
        vn_mps: f64,
        vt_mps: f64,
        peak_g: f64,
        energy_kj: f64,
        deflagration_yield: f64,
        breached_tanks: Vec<String>,
        groups: &[DebrisGroupDef],
    ) -> Self {
        let r0 = norm3(impact_pos_mci).max(1.0);
        let up = [
            impact_pos_mci[0] / r0,
            impact_pos_mci[1] / r0,
            impact_pos_mci[2] / r0,
        ];
        let hint = if up[1].abs() > 0.9 {
            [0.0, 0.0, 1.0]
        } else {
            [0.0, 1.0, 0.0]
        };
        let east_raw = cross3(hint, up);
        let en = norm3(east_raw).max(1e-9);
        let east = [east_raw[0] / en, east_raw[1] / en, east_raw[2] / en];
        let north = cross3(up, east);

        let ground_anchor_r = MOON_RADIUS_M + ground_h_m;
        let crater_center = [
            up[0] * ground_anchor_r,
            up[1] * ground_anchor_r,
            up[2] * ground_anchor_r,
        ];
        let anchor_r = ground_anchor_r + 0.35;
        let anchor = [up[0] * anchor_r, up[1] * anchor_r, up[2] * anchor_r];

        let vt_vec = {
            let vn_c = dot3(vel_mci, up);
            [
                vel_mci[0] - up[0] * vn_c,
                vel_mci[1] - up[1] * vn_c,
                vel_mci[2] - up[2] * vn_c,
            ]
        };
        let vt_mag = norm3(vt_vec);
        let vel_dir_mci = if vt_mag > 0.2 {
            [vt_vec[0] / vt_mag, vt_vec[1] / vt_mag, vt_vec[2] / vt_mag]
        } else {
            east
        };

        let crater = ImpactCraterState::from_impact(
            crater_center,
            up,
            vel_dir_mci,
            energy_kj,
            vn_mps,
            vt_mps,
            deflagration_yield,
        );

        let owned_fallback;
        let active_groups = if groups.is_empty() {
            owned_fallback = default_nova_c_debris_groups();
            owned_fallback.as_slice()
        } else {
            groups
        };

        let mut seed = 0xDEAD_BEEF_9001_u64;
        let eject_scale =
            (3.6 + 0.19 * vn_mps.hypot(vt_mps) + 5.2 * deflagration_yield).clamp(3.2, 20.0);
        let mut fragments = Vec::with_capacity(active_groups.len());

        for (idx, grp) in active_groups.iter().enumerate() {
            let half = grp.half_extents_m;
            let rad = (half[0] * half[0] + half[1] * half[1] + half[2] * half[2])
                .sqrt()
                .clamp(0.10, 0.85);
            let mass = grp.mass_kg.max(1.0);
            // Rigid cuboid principal inertia tensor I = m/3 * (b^2 + c^2)
            let inertia = [
                (mass / 3.0) * (half[1] * half[1] + half[2] * half[2]),
                (mass / 3.0) * (half[0] * half[0] + half[2] * half[2]),
                (mass / 3.0) * (half[0] * half[0] + half[1] * half[1]),
            ];

            let off_mci = quat_rot(quat_b2m, grp.center_body_m);
            let sup_h = obb_support_height(quat_b2m, half, up);
            let raw_p = [
                anchor[0] + off_mci[0] * 0.72,
                anchor[1] + off_mci[1] * 0.72,
                anchor[2] + off_mci[2] * 0.72,
            ];
            let pn = norm3(raw_p).max(1.0);
            let crater_dz = crater.height_offset_m(raw_p);
            let pr = MOON_RADIUS_M + ground_h_m + crater_dz + sup_h + 0.18 + (idx % 3) as f64 * 0.14;
            let pos = [raw_p[0] / pn * pr, raw_p[1] / pn * pr, raw_p[2] / pn * pr];

            // Heavier structural cores travel shorter distances and often settle inside or near the crater rim;
            // lighter panels/legs scatter outward along the downrange trajectory.
            let mass_factor = (22.0 / (mass + 12.0)).sqrt().clamp(0.42, 1.25);
            let ang = (idx as f64 / active_groups.len().max(1) as f64) * std::f64::consts::TAU
                + (lcg(&mut seed) - 0.5) * 0.35;
            let spd_lat = eject_scale * mass_factor * (0.38 + 0.58 * lcg(&mut seed));
            let spd_up = (1.6 + eject_scale * mass_factor * (0.18 + 0.26 * lcg(&mut seed))).min(10.5);
            let vt_keep = (0.20 + 0.20 * lcg(&mut seed)) * mass_factor.min(1.0);
            let vel = [
                vt_vec[0] * vt_keep
                    + east[0] * ang.cos() * spd_lat
                    + north[0] * ang.sin() * spd_lat
                    + up[0] * spd_up,
                vt_vec[1] * vt_keep
                    + east[1] * ang.cos() * spd_lat
                    + north[1] * ang.sin() * spd_lat
                    + up[1] * spd_up,
                vt_vec[2] * vt_keep
                    + east[2] * ang.cos() * spd_lat
                    + north[2] * ang.sin() * spd_lat
                    + up[2] * spd_up,
            ];
            let spin_scale = (4.8 * mass_factor).clamp(1.6, 6.5);
            let omega = [
                (lcg(&mut seed) - 0.5) * spin_scale,
                (lcg(&mut seed) - 0.5) * spin_scale,
                (lcg(&mut seed) - 0.5) * spin_scale,
            ];
            fragments.push(DebrisFragment {
                id: grp.id.clone(),
                kind: DebrisPartKind::from_tag(&grp.kind),
                mesh_group_id: grp.id.clone(),
                gltf_node: grp.gltf_node.clone(),
                pos_mci: pos,
                vel_mci: vel,
                quat: quat_b2m,
                omega_body: omega,
                half_extents_m: half,
                inertia_body_kg_m2: inertia,
                radius_m: rad,
                mass_kg: mass,
                settled: false,
                bounce_count: 0,
            });
        }

        let summary = CrashSummary {
            impact_vn_mps: vn_mps,
            impact_vt_mps: vt_mps,
            peak_g,
            impact_energy_kj: energy_kj,
            deflagration_yield,
            breached_tanks,
            fragment_count: fragments.len(),
            impact_pos_mci: crater_center,
            impact_up_mci: up,
        };
        let dust_puffs = vec![DebrisDustPuff {
            pos_mci: crater_center,
            age_s: 0.0,
            max_age_s: 2.2,
            scale_m: (2.2 + 1.6 * deflagration_yield) as f32,
        }];
        Self {
            summary,
            crater,
            fragments,
            dust_puffs,
            elapsed_s: 0.0,
            all_settled: false,
        }
    }

    /// Integrate ballistic debris fragments over `dt_s` with fragment-fragment, fragment-boulder,
    /// and strict terrain + dynamic crater bowl/rim non-penetration (`clearance >= 0.0 m`).
    pub fn step<H: TileHeightProvider>(
        &mut self,
        dt_s: f64,
        terrain: &TerrainEval<H>,
        boulders: &[BoulderCollider],
    ) {
        if dt_s <= 0.0 {
            return;
        }
        self.elapsed_s += dt_s;
        for puff in &mut self.dust_puffs {
            puff.age_s += dt_s as f32;
        }
        self.dust_puffs.retain(|p| p.age_s < p.max_age_s);

        if self.all_settled {
            return;
        }

        // Precompute local ENU basis at impact site for boulder world-space centers.
        let up_site = self.summary.impact_up_mci;
        let elen = (up_site[2] * up_site[2] + up_site[0] * up_site[0]).sqrt();
        let east_site = if elen > 1e-6 {
            [-up_site[2] / elen, 0.0, up_site[0] / elen]
        } else {
            [1.0, 0.0, 0.0]
        };
        let north_site = [
            up_site[1] * east_site[2] - up_site[2] * east_site[1],
            up_site[2] * east_site[0] - up_site[0] * east_site[2],
            up_site[0] * east_site[1] - up_site[1] * east_site[0],
        ];
        let boulder_spheres: Vec<([f64; 3], f64)> = boulders
            .iter()
            .map(|b| {
                let (c_enu, r_b) = b.crown_sphere();
                let r_m = MOON_RADIUS_M + c_enu[2];
                let c_mci = [
                    up_site[0] * r_m + east_site[0] * c_enu[0] + north_site[0] * c_enu[1],
                    up_site[1] * r_m + east_site[1] * c_enu[0] + north_site[1] * c_enu[1],
                    up_site[2] * r_m + east_site[2] * c_enu[0] + north_site[2] * c_enu[1],
                ];
                (c_mci, r_b.max(0.12))
            })
            .collect();

        let max_sub = 0.02;
        let n_sub = (dt_s / max_sub).ceil().clamp(1.0, 20.0) as usize;
        let h = dt_s / n_sub as f64;
        let n_frags = self.fragments.len();

        let quat_inv_rot = |q: [f64; 4], v: [f64; 3]| -> [f64; 3] {
            let qi = [q[0], -q[1], -q[2], -q[3]];
            quat_rot(qi, v)
        };

        for _ in 0..n_sub {
            // 1. Free ballistic + spin integration for active fragments.
            for frag in &mut self.fragments {
                if frag.settled {
                    continue;
                }
                let r = norm3(frag.pos_mci).max(1.0);
                let g_mag = MOON_MU_M3_S2 / (r * r);
                let r_hat = [frag.pos_mci[0] / r, frag.pos_mci[1] / r, frag.pos_mci[2] / r];

                for k in 0..3 {
                    frag.vel_mci[k] -= r_hat[k] * g_mag * h;
                    frag.pos_mci[k] += frag.vel_mci[k] * h;
                }

                let w = frag.omega_body;
                let dq = [
                    0.5 * (-frag.quat[1] * w[0] - frag.quat[2] * w[1] - frag.quat[3] * w[2]),
                    0.5 * (frag.quat[0] * w[0] + frag.quat[2] * w[2] - frag.quat[3] * w[1]),
                    0.5 * (frag.quat[0] * w[1] + frag.quat[3] * w[0] - frag.quat[1] * w[2]),
                    0.5 * (frag.quat[0] * w[2] + frag.quat[1] * w[1] - frag.quat[2] * w[0]),
                ];
                let qn = [
                    frag.quat[0] + dq[0] * h,
                    frag.quat[1] + dq[1] * h,
                    frag.quat[2] + dq[2] * h,
                    frag.quat[3] + dq[3] * h,
                ];
                let ql = (qn[0] * qn[0] + qn[1] * qn[1] + qn[2] * qn[2] + qn[3] * qn[3])
                    .sqrt()
                    .max(1e-12);
                frag.quat = [qn[0] / ql, qn[1] / ql, qn[2] / ql, qn[3] / ql];
            }

            // 2. Broad-phase pruned fragment <-> fragment rigid-body collision impulses + spin exchange.
            for i in 0..n_frags {
                for j in (i + 1)..n_frags {
                    if self.fragments[i].settled && self.fragments[j].settled {
                        continue;
                    }
                    let pi = self.fragments[i].pos_mci;
                    let pj = self.fragments[j].pos_mci;
                    let dx = [pj[0] - pi[0], pj[1] - pi[1], pj[2] - pi[2]];
                    let dist2 = dot3(dx, dx);
                    let ri = (self.fragments[i].radius_m * 0.85).max(0.10);
                    let rj = (self.fragments[j].radius_m * 0.85).max(0.10);
                    let r_sum = ri + rj;
                    if dist2 >= r_sum * r_sum {
                        continue;
                    }
                    let dist = dist2.sqrt();
                    let n = if dist > 1e-6 {
                        [dx[0] / dist, dx[1] / dist, dx[2] / dist]
                    } else {
                        [1.0, 0.0, 0.0]
                    };
                    let pen = r_sum - dist;
                    let inv_mi = 1.0 / self.fragments[i].mass_kg.max(0.5);
                    let inv_mj = 1.0 / self.fragments[j].mass_kg.max(0.5);
                    let inv_m_sum = inv_mi + inv_mj;

                    // Positional Baumgarte separation (with 2 mm slop)
                    let corr = ((pen - 0.002).max(0.0) * 0.80) / inv_m_sum;
                    for k in 0..3 {
                        self.fragments[i].pos_mci[k] -= n[k] * corr * inv_mi;
                        self.fragments[j].pos_mci[k] += n[k] * corr * inv_mj;
                    }

                    // Contact lever arms in world frame
                    let arm_i = [n[0] * ri, n[1] * ri, n[2] * ri];
                    let arm_j = [-n[0] * rj, -n[1] * rj, -n[2] * rj];
                    let wi_mci = quat_rot(self.fragments[i].quat, self.fragments[i].omega_body);
                    let wj_mci = quat_rot(self.fragments[j].quat, self.fragments[j].omega_body);
                    let cross3 = |a: [f64; 3], b: [f64; 3]| -> [f64; 3] {
                        [
                            a[1] * b[2] - a[2] * b[1],
                            a[2] * b[0] - a[0] * b[2],
                            a[0] * b[1] - a[1] * b[0],
                        ]
                    };
                    let wi_x_ri = cross3(wi_mci, arm_i);
                    let wj_x_rj = cross3(wj_mci, arm_j);
                    let v_rel = [
                        (self.fragments[j].vel_mci[0] + wj_x_rj[0])
                            - (self.fragments[i].vel_mci[0] + wi_x_ri[0]),
                        (self.fragments[j].vel_mci[1] + wj_x_rj[1])
                            - (self.fragments[i].vel_mci[1] + wi_x_ri[1]),
                        (self.fragments[j].vel_mci[2] + wj_x_rj[2])
                            - (self.fragments[i].vel_mci[2] + wi_x_ri[2]),
                    ];
                    let vn = dot3(v_rel, n);
                    if vn >= 0.0 {
                        continue;
                    }

                    // Wake struck resting fragment if impulse is significant
                    if vn < -0.15 {
                        self.fragments[i].settled = false;
                        self.fragments[j].settled = false;
                    }

                    // Normal plastic impulse (e = 0.22)
                    let e = 0.22;
                    let jn = -(1.0 + e) * vn / inv_m_sum;
                    let imp_n = [n[0] * jn, n[1] * jn, n[2] * jn];

                    // Tangential Coulomb friction impulse (mu = 0.55) -> drives real spin exchange!
                    let vt = [
                        v_rel[0] - n[0] * vn,
                        v_rel[1] - n[1] * vn,
                        v_rel[2] - n[2] * vn,
                    ];
                    let vt_mag = norm3(vt);
                    let imp_t = if vt_mag > 1e-6 {
                        let t_dir = [vt[0] / vt_mag, vt[1] / vt_mag, vt[2] / vt_mag];
                        let jt = (-vt_mag / inv_m_sum).clamp(-0.55 * jn, 0.55 * jn);
                        [t_dir[0] * jt, t_dir[1] * jt, t_dir[2] * jt]
                    } else {
                        [0.0; 3]
                    };
                    let imp = [
                        imp_n[0] + imp_t[0],
                        imp_n[1] + imp_t[1],
                        imp_n[2] + imp_t[2],
                    ];

                    for k in 0..3 {
                        self.fragments[i].vel_mci[k] -= imp[k] * inv_mi;
                        self.fragments[j].vel_mci[k] += imp[k] * inv_mj;
                    }

                    // Angular spin impulse: d_omega_body = I^-1 * R^T * (r x J)
                    let tau_i_mci = cross3(arm_i, [-imp[0], -imp[1], -imp[2]]);
                    let tau_j_mci = cross3(arm_j, imp);
                    let tau_i_b = quat_inv_rot(self.fragments[i].quat, tau_i_mci);
                    let tau_j_b = quat_inv_rot(self.fragments[j].quat, tau_j_mci);
                    for k in 0..3 {
                        let ii = self.fragments[i].inertia_body_kg_m2[k].max(0.05);
                        let ij = self.fragments[j].inertia_body_kg_m2[k].max(0.05);
                        self.fragments[i].omega_body[k] =
                            (self.fragments[i].omega_body[k] + tau_i_b[k] / ii).clamp(-25.0, 25.0);
                        self.fragments[j].omega_body[k] =
                            (self.fragments[j].omega_body[k] + tau_j_b[k] / ij).clamp(-25.0, 25.0);
                    }
                    self.fragments[i].bounce_count = self.fragments[i].bounce_count.saturating_add(1);
                    self.fragments[j].bounce_count = self.fragments[j].bounce_count.saturating_add(1);
                }
            }

            // 3. Fragment <-> boulder collisions (against rocks::collider_rocks_in_bubble).
            if !boulder_spheres.is_empty() {
                for frag in &mut self.fragments {
                    if frag.settled {
                        continue;
                    }
                    let rf = (frag.radius_m * 0.85).max(0.10);
                    for &(bc, br) in &boulder_spheres {
                        let dx = [
                            frag.pos_mci[0] - bc[0],
                            frag.pos_mci[1] - bc[1],
                            frag.pos_mci[2] - bc[2],
                        ];
                        let dist2 = dot3(dx, dx);
                        let r_sum = rf + br;
                        if dist2 >= r_sum * r_sum {
                            continue;
                        }
                        let dist = dist2.sqrt();
                        let n = if dist > 1e-6 {
                            [dx[0] / dist, dx[1] / dist, dx[2] / dist]
                        } else {
                            self.summary.impact_up_mci
                        };
                        let pen = r_sum - dist;
                        for k in 0..3 {
                            frag.pos_mci[k] += n[k] * pen;
                        }
                        let vn = dot3(frag.vel_mci, n);
                        if vn < 0.0 {
                            let vt = [
                                frag.vel_mci[0] - n[0] * vn,
                                frag.vel_mci[1] - n[1] * vn,
                                frag.vel_mci[2] - n[2] * vn,
                            ];
                            let e = 0.24;
                            let vn_new = if vn.abs() > 0.35 { -vn * e } else { 0.0 };
                            let fric = 0.55;
                            frag.vel_mci = [
                                n[0] * vn_new + vt[0] * fric,
                                n[1] * vn_new + vt[1] * fric,
                                n[2] * vn_new + vt[2] * fric,
                            ];
                            // Impart realistic tumble spin from rock grazing
                            let cross_vt = [
                                n[1] * vt[2] - n[2] * vt[1],
                                n[2] * vt[0] - n[0] * vt[2],
                                n[0] * vt[1] - n[1] * vt[0],
                            ];
                            let spin_b = quat_inv_rot(frag.quat, cross_vt);
                            for k in 0..3 {
                                frag.omega_body[k] = (frag.omega_body[k] * 0.65 + spin_b[k] * 0.8)
                                    .clamp(-25.0, 25.0);
                            }
                            frag.bounce_count = frag.bounce_count.saturating_add(1);
                        }
                        if norm3(frag.vel_mci) < 0.10 && norm3(frag.omega_body) < 0.15 {
                            frag.vel_mci = [0.0; 3];
                            frag.omega_body = [0.0; 3];
                            frag.settled = true;
                        }
                    }
                }
            }

            // 4. Strict terrain + dynamic crater bowl/rim non-penetration (clearance >= 0.0 m).
            for frag in &mut self.fragments {
                if frag.settled {
                    continue;
                }
                let rn = norm3(frag.pos_mci).max(1.0);
                let rh = [
                    frag.pos_mci[0] / rn,
                    frag.pos_mci[1] / rn,
                    frag.pos_mci[2] / rn,
                ];
                let ground_h = terrain.eval_height_only_m(rh).0 as f64;
                let crater_dz = self.crater.height_offset_m(frag.pos_mci);
                let support_h = obb_support_height(frag.quat, frag.half_extents_m, rh);
                let min_r = MOON_RADIUS_M + ground_h + crater_dz + support_h;
                if rn <= min_r {
                    frag.pos_mci = [rh[0] * min_r, rh[1] * min_r, rh[2] * min_r];
                    let vn = dot3(frag.vel_mci, rh);
                    if vn < 0.0 {
                        let vt = [
                            frag.vel_mci[0] - rh[0] * vn,
                            frag.vel_mci[1] - rh[1] * vn,
                            frag.vel_mci[2] - rh[2] * vn,
                        ];
                        // Low regolith restitution (0.14) + strong Coulomb sliding friction (0.72).
                        let vn_new = if vn.abs() > 0.35 { -vn * 0.14 } else { 0.0 };
                        let fric = (1.0 - 0.72 * h * 18.0).clamp(0.12, 0.70);
                        frag.vel_mci = [
                            rh[0] * vn_new + vt[0] * fric,
                            rh[1] * vn_new + vt[1] * fric,
                            rh[2] * vn_new + vt[2] * fric,
                        ];
                        for wk in &mut frag.omega_body {
                            *wk *= 0.42;
                        }
                        if vn.abs() > 1.2 && self.dust_puffs.len() < 32 {
                            self.dust_puffs.push(DebrisDustPuff {
                                pos_mci: frag.pos_mci,
                                age_s: 0.0,
                                max_age_s: 1.2,
                                scale_m: (0.35 + (vn.abs() * 0.06)).min(1.2) as f32,
                            });
                        }
                        frag.bounce_count = frag.bounce_count.saturating_add(1);
                    }
                    // Continuous regolith sliding & rolling drag while in ground contact (even at vn == 0).
                    let roll_damp = (-4.5 * h).exp();
                    for wk in &mut frag.omega_body {
                        *wk *= roll_damp;
                    }
                    let slide_damp = (-3.2 * h).exp();
                    for vk in &mut frag.vel_mci {
                        *vk *= slide_damp;
                    }
                    let spd = norm3(frag.vel_mci);
                    let omg = norm3(frag.omega_body);
                    if spd < 0.10 && omg < 0.15 {
                        frag.vel_mci = [0.0; 3];
                        frag.omega_body = [0.0; 3];
                        frag.settled = true;
                    }
                }
            }
        }
        self.all_settled = self.fragments.iter().all(|f| f.settled);
    }

    pub fn is_fragment_above_terrain<H: TileHeightProvider>(
        &self,
        frag: &DebrisFragment,
        terrain: &TerrainEval<H>,
    ) -> bool {
        let rn = norm3(frag.pos_mci);
        if !rn.is_finite() {
            return false;
        }
        let rh = [
            frag.pos_mci[0] / rn.max(1.0),
            frag.pos_mci[1] / rn.max(1.0),
            frag.pos_mci[2] / rn.max(1.0),
        ];
        let gh = terrain.eval_height_only_m(rh).0 as f64 + self.crater.height_offset_m(frag.pos_mci);
        rn + 1e-3 >= MOON_RADIUS_M + gh
    }
}
