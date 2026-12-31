//! Step 6: 400 Hz sub-stepped lunar surface contact solver (`dt = 2.5 ms`, 2x per 200 Hz sim tick).
//!
//! - Per-footpad point/sphere probes + hull/nozzle probes querying `TerrainEval`.
//! - Inelastic regolith spring-damper + Coulomb static/kinetic friction + swept anti-tunneling.
//! - Consumes `BoulderCollider` instances matching `rocks::collider_rocks_in_bubble` (0–50 m,
//!   height > 0.20 m) offset by the exact 20–35% visual embed depth.

use crate::constants::{DRY_MASS_KG, FOOTPADS_BODY_M, IXX_WET_DRY, IYY_WET_DRY, IZZ_WET_DRY, MOON_MU_M3_S2, MOON_RADIUS_M};
use crate::terrain_eval::{TerrainEval, TileHeightProvider};

/// 400 Hz contact substep (`dt = 2.5 ms`, 2 substeps per 200 Hz physics tick).
pub const CONTACT_SUBSTEP_DT_S: f64 = 0.0025;
pub const CONTACT_SUBSTEPS_PER_200HZ_TICK: usize = 2;

/// Local surface-frame rigid-body state (+Z = local up, +X = east, +Y = north).
#[derive(Clone, Debug)]
pub struct LanderContactState {
    pub pos_m: [f64; 3],
    pub vel_mps: [f64; 3],
    /// Unit quaternion (w, x, y, z) rotating body frame -> local ENU frame.
    pub quat: [f64; 4],
    /// Body-frame angular velocity (rad/s).
    pub omega_body: [f64; 3],
    pub mass_kg: f64,
    pub inertia_body: [f64; 3],
}

impl LanderContactState {
    pub fn nova_c_dry(pos_m: [f64; 3], vel_mps: [f64; 3]) -> Self {
        Self {
            pos_m,
            vel_mps,
            quat: [1.0, 0.0, 0.0, 0.0],
            omega_body: [0.0, 0.0, 0.0],
            mass_kg: DRY_MASS_KG,
            inertia_body: [IXX_WET_DRY.1, IYY_WET_DRY.1, IZZ_WET_DRY.1],
        }
    }

    /// Tilt angle of body +Z axis from local +Z up (degrees).
    pub fn tilt_deg(&self) -> f64 {
        let up_b = quat_rotate(self.quat, [0.0, 0.0, 1.0]);
        up_b[2].clamp(-1.0, 1.0).acos().to_degrees()
    }
}

/// Spherical/point contact probe attached in body coordinates.
#[derive(Clone, Copy, Debug)]
pub struct ContactProbe {
    pub pos_body_m: [f64; 3],
    pub radius_m: f64,
    pub is_footpad: bool,
}

/// Embedded boulder collider matching `rocks::collider_rocks_in_bubble` (> 0.20 m inside 0–50 m).
#[derive(Clone, Copy, Debug)]
pub struct BoulderCollider {
    /// Local ENU position of the rock's surface-contact base (x=east, y=north, z=ground height_m).
    pub base_enu_m: [f64; 3],
    /// Horizontal bounding radius (m).
    pub radius_m: f64,
    /// Total unembedded rock height (m).
    pub full_height_m: f64,
    /// Visual embed fraction in `[0.20, 0.35]` matching `rocks.rs`.
    pub embed_frac: f64,
}

impl BoulderCollider {
    /// Exposed crown height above local terrain after applying the exact 20–35% embed depth.
    #[inline]
    pub fn exposed_crown_height_m(&self) -> f64 {
        self.full_height_m * (1.0 - self.embed_frac.clamp(0.20, 0.35))
    }

    /// Sphere center in local ENU coordinates representing the exposed boulder crown.
    #[inline]
    pub fn crown_sphere(&self) -> ([f64; 3], f64) {
        let crown_h = self.exposed_crown_height_m();
        let r = self.radius_m.max(0.15);
        // Place sphere top at base_z + crown_h
        let cz = self.base_enu_m[2] + crown_h - r;
        ([self.base_enu_m[0], self.base_enu_m[1], cz], r)
    }
}

/// Regolith contact material parameters.
#[derive(Clone, Copy, Debug)]
pub struct RegolithContactParams {
    pub k_normal_n_per_m: f64,
    pub c_normal_ns_per_m: f64,
    pub mu_static: f64,
    pub mu_kinetic: f64,
    pub stick_vel_mps: f64,
    pub gravity_mps2: f64,
}

impl Default for RegolithContactParams {
    fn default() -> Self {
        Self {
            // Inelastic lunar regolith: stiff enough to prevent > 3 cm sink under 940 kg * 1.62 m/s^2,
            // heavily damped (zeta ~ 0.9) so touchdown settles without trampoline bounce.
            k_normal_n_per_m: 1.4e5,
            c_normal_ns_per_m: 2.2e4,
            mu_static: 0.72,
            mu_kinetic: 0.58,
            stick_vel_mps: 0.04,
            gravity_mps2: MOON_MU_M3_S2 / (MOON_RADIUS_M * MOON_RADIUS_M),
        }
    }
}

/// Default Nova-C probe set: 6 hexagonal footpads + engine nozzle + lower tank ring + upper bus safety probes.
pub fn default_nova_c_probes() -> Vec<ContactProbe> {
    let mut probes = Vec::with_capacity(15);
    for &fp in &FOOTPADS_BODY_M {
        probes.push(ContactProbe {
            pos_body_m: fp,
            radius_m: 0.16,
            is_footpad: true,
        });
    }
    // Engine nozzle exit probe (centerline, above footpad plane)
    probes.push(ContactProbe {
        pos_body_m: [0.0, 0.0, -1.45],
        radius_m: 0.25,
        is_footpad: false,
    });
    // Lower hull/tank probes
    for &(x, y) in &[(0.85, 0.0), (-0.85, 0.0), (0.0, 0.85), (0.0, -0.85)] {
        probes.push(ContactProbe {
            pos_body_m: [x, y, -0.60],
            radius_m: 0.22,
            is_footpad: false,
        });
    }
    // Upper bus / top-deck safety probes (catch full tip-over past 60 deg)
    for &(x, y) in &[(0.72, 0.0), (-0.72, 0.0), (0.0, 0.72), (0.0, -0.72)] {
        probes.push(ContactProbe {
            pos_body_m: [x, y, 1.55],
            radius_m: 0.22,
            is_footpad: false,
        });
    }
    probes
}

/// Local surface height & normal query abstraction (satisfied by `TerrainEval` + analytic slopes).
pub trait LocalSurfaceQuery {
    /// Returns `(ground_z_m, unit_normal_enu)` at local horizontal `(east_m, north_m)`.
    fn query_enu(&self, east_m: f64, north_m: f64) -> (f64, [f64; 3]);
}

/// Adapter binding `TerrainEval` at a landing site to `LocalSurfaceQuery`.
pub struct TerrainEvalEnuSurface<'a, P: TileHeightProvider> {
    pub eval: &'a TerrainEval<P>,
    pub site_dir: [f64; 3],
    pub east: [f64; 3],
    pub north: [f64; 3],
    pub ref_height_m: f64,
}

impl<'a, P: TileHeightProvider> TerrainEvalEnuSurface<'a, P> {
    pub fn new(eval: &'a TerrainEval<P>, site_lat_deg: f64, site_lon_east_deg: f64) -> Self {
        let lat = site_lat_deg.to_radians();
        let lon = site_lon_east_deg.to_radians();
        let site_dir = [lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()];
        let east_raw = [-site_dir[2], 0.0, site_dir[0]];
        let elen = (east_raw[0] * east_raw[0] + east_raw[2] * east_raw[2]).sqrt();
        let east = if elen < 1e-8 {
            [1.0, 0.0, 0.0]
        } else {
            [east_raw[0] / elen, 0.0, east_raw[2] / elen]
        };
        let north = cross3(site_dir, east);
        let ref_h = eval.eval_height_and_normal(site_dir).height_m as f64;
        Self {
            eval,
            site_dir,
            east,
            north,
            ref_height_m: ref_h,
        }
    }
}

impl<'a, P: TileHeightProvider> LocalSurfaceQuery for TerrainEvalEnuSurface<'a, P> {
    fn query_enu(&self, east_m: f64, north_m: f64) -> (f64, [f64; 3]) {
        let d_e = east_m / MOON_RADIUS_M;
        let d_n = north_m / MOON_RADIUS_M;
        let raw = [
            self.site_dir[0] + self.east[0] * d_e + self.north[0] * d_n,
            self.site_dir[1] + self.east[1] * d_e + self.north[1] * d_n,
            self.site_dir[2] + self.east[2] * d_e + self.north[2] * d_n,
        ];
        let l = norm3(raw).max(1e-30);
        let dir = [raw[0] / l, raw[1] / l, raw[2] / l];
        let s = self.eval.eval_height_and_normal(dir);
        let nw = [s.normal_local[0] as f64, s.normal_local[1] as f64, s.normal_local[2] as f64];
        let n_enu = normalize3([dot3(nw, self.east), dot3(nw, self.north), dot3(nw, self.site_dir)]);
        ((s.height_m as f64) - self.ref_height_m, n_enu)
    }
}

/// Telemetry from a contact step / drop simulation.
#[derive(Clone, Copy, Debug, Default)]
pub struct ContactStepStats {
    pub active_contacts: usize,
    pub boulder_contacts: usize,
    pub hull_contacts: usize,
    pub max_penetration_m: f64,
    pub max_normal_force_n: f64,
    /// Exact peak normal contact force (spring + damping, terrain + boulder) per footpad probe 0..6.
    pub footpad_normal_forces_n: [f64; 6],
    pub swept_clamps: usize,
}

/// Advance rigid body by one 200 Hz sim tick using 2x 400 Hz contact substeps (`dt = 2.5 ms`).
/// Advance rigid body by one 200 Hz sim tick using 2x 400 Hz contact substeps with optional
/// body-frame external force (N) and torque (N·m) from active main engine / RCS thrusters.
/// Strictly enforces non-penetration against terrain and embedded boulder colliders.
pub fn step_200hz_with_400hz_contact_external<S: LocalSurfaceQuery>(
    state: &mut LanderContactState,
    probes: &[ContactProbe],
    surface: &S,
    boulders: &[BoulderCollider],
    params: &RegolithContactParams,
    f_ext_body_n: [f64; 3],
    tau_ext_body_nm: [f64; 3],
) -> ContactStepStats {
    let mut agg = ContactStepStats::default();
    for _ in 0..CONTACT_SUBSTEPS_PER_200HZ_TICK {
        let st = step_400hz_substep_ext(
            state,
            probes,
            surface,
            boulders,
            params,
            CONTACT_SUBSTEP_DT_S,
            f_ext_body_n,
            tau_ext_body_nm,
            true,
        );
        agg.active_contacts = agg.active_contacts.max(st.active_contacts);
        agg.boulder_contacts = agg.boulder_contacts.max(st.boulder_contacts);
        agg.hull_contacts = agg.hull_contacts.max(st.hull_contacts);
        agg.max_penetration_m = agg.max_penetration_m.max(st.max_penetration_m);
        agg.max_normal_force_n = agg.max_normal_force_n.max(st.max_normal_force_n);
        for i in 0..6 {
            agg.footpad_normal_forces_n[i] = agg.footpad_normal_forces_n[i].max(st.footpad_normal_forces_n[i]);
        }
        agg.swept_clamps += st.swept_clamps;
    }
    agg
}

pub fn step_200hz_with_400hz_contact<S: LocalSurfaceQuery>(
    state: &mut LanderContactState,
    probes: &[ContactProbe],
    surface: &S,
    boulders: &[BoulderCollider],
    params: &RegolithContactParams,
) -> ContactStepStats {
    let mut agg = ContactStepStats::default();
    for _ in 0..CONTACT_SUBSTEPS_PER_200HZ_TICK {
        let st = step_400hz_substep(state, probes, surface, boulders, params, CONTACT_SUBSTEP_DT_S);
        agg.active_contacts = agg.active_contacts.max(st.active_contacts);
        agg.boulder_contacts = agg.boulder_contacts.max(st.boulder_contacts);
        agg.hull_contacts = agg.hull_contacts.max(st.hull_contacts);
        agg.max_penetration_m = agg.max_penetration_m.max(st.max_penetration_m);
        agg.max_normal_force_n = agg.max_normal_force_n.max(st.max_normal_force_n);
        for i in 0..6 {
            agg.footpad_normal_forces_n[i] = agg.footpad_normal_forces_n[i].max(st.footpad_normal_forces_n[i]);
        }
        agg.swept_clamps += st.swept_clamps;
    }
    agg
}

fn step_400hz_substep<S: LocalSurfaceQuery>(
    state: &mut LanderContactState,
    probes: &[ContactProbe],
    surface: &S,
    boulders: &[BoulderCollider],
    params: &RegolithContactParams,
    dt: f64,
) -> ContactStepStats {
    let mut stats = ContactStepStats::default();
    let mut f_total = [0.0, 0.0, -state.mass_kg * params.gravity_mps2];
    let mut tau_world = [0.0, 0.0, 0.0];
    let omega_world = quat_rotate(state.quat, state.omega_body);

    let mut max_swept_lift = 0.0_f64;

    let mut footpad_idx = 0usize;
    for probe in probes {
        let cur_fp = if probe.is_footpad && footpad_idx < 6 {
            let idx = footpad_idx;
            footpad_idx += 1;
            Some(idx)
        } else {
            None
        };
        let r_world = quat_rotate(state.quat, probe.pos_body_m);
        let p_world = add3(state.pos_m, r_world);
        let v_probe = add3(state.vel_mps, cross3(omega_world, r_world));

        // 1. Terrain contact with swept anti-tunneling check
        let (gz, gnorm) = surface.query_enu(p_world[0], p_world[1]);
        // Signed distance along surface normal from terrain plane to probe sphere bottom
        let dz = (p_world[2] - gz) * gnorm[2];
        let pen = probe.radius_m - dz;

        // Swept anti-tunneling: predict next probe z and clamp if moving rapidly into surface
        let p_next_z = p_world[2] + v_probe[2] * dt;
        let next_pen = probe.radius_m - (p_next_z - gz) * gnorm[2];
        if pen > 0.0 || next_pen > 0.08 {
            let eff_pen = pen.max(0.0);
            stats.active_contacts += 1;
            if !probe.is_footpad {
                stats.hull_contacts += 1;
            }
            stats.max_penetration_m = stats.max_penetration_m.max(eff_pen);

            let vn = dot3(v_probe, gnorm);
            // Unilateral inelastic spring-damper (Fn >= 0)
            let fn_mag = (params.k_normal_n_per_m * eff_pen - params.c_normal_ns_per_m * vn).max(0.0);
            stats.max_normal_force_n = stats.max_normal_force_n.max(fn_mag);
            if let Some(fi) = cur_fp {
                stats.footpad_normal_forces_n[fi] = stats.footpad_normal_forces_n[fi].max(fn_mag);
            }

            // Tangential velocity for Coulomb static / kinetic friction
            let v_tang = sub3(v_probe, scale3(gnorm, vn));
            let vt_speed = norm3(v_tang);
            let f_fric = if vt_speed > 1e-9 && fn_mag > 0.0 {
                let mu = if vt_speed < params.stick_vel_mps {
                    params.mu_static
                } else {
                    params.mu_kinetic
                };
                // Proportional stick damping capped by Coulomb cone mu * Fn
                let max_f = mu * fn_mag;
                let desired_f = (state.mass_kg * 0.25) * (vt_speed / dt) * 0.65;
                let f_mag = desired_f.min(max_f);
                scale3(v_tang, -f_mag / vt_speed)
            } else {
                [0.0, 0.0, 0.0]
            };

            let f_contact = add3(scale3(gnorm, fn_mag), f_fric);
            f_total = add3(f_total, f_contact);
            tau_world = add3(tau_world, cross3(r_world, f_contact));

            // Hard swept anti-tunneling positional guard (prevents > 6 cm deep penetration on fast impacts)
            if eff_pen > 0.06 {
                max_swept_lift = max_swept_lift.max(eff_pen - 0.06);
                stats.swept_clamps += 1;
            }
        }

        // 2. Embedded boulder collider contacts (> 0.20 m boulders inside 0–50 m bubble)
        for b in boulders {
            let (bc, br) = b.crown_sphere();
            let dvec = sub3(p_world, bc);
            let dist = norm3(dvec);
            let sum_r = probe.radius_m + br;
            if dist < sum_r && dist > 1e-9 {
                let bnorm = scale3(dvec, 1.0 / dist);
                // Only engage on upper/side exposed hemisphere above terrain
                if p_world[2] >= b.base_enu_m[2] - 0.05 {
                    let bpen = sum_r - dist;
                    stats.active_contacts += 1;
                    stats.boulder_contacts += 1;
                    if !probe.is_footpad {
                        stats.hull_contacts += 1;
                    }
                    stats.max_penetration_m = stats.max_penetration_m.max(bpen);

                    let vn = dot3(v_probe, bnorm);
                    let fn_mag = (params.k_normal_n_per_m * 1.35 * bpen
                        - params.c_normal_ns_per_m * 1.15 * vn)
                        .max(0.0);
                    stats.max_normal_force_n = stats.max_normal_force_n.max(fn_mag);
                    if let Some(fi) = cur_fp {
                        stats.footpad_normal_forces_n[fi] = stats.footpad_normal_forces_n[fi].max(fn_mag);
                    }

                    let v_tang = sub3(v_probe, scale3(bnorm, vn));
                    let vt_speed = norm3(v_tang);
                    let f_fric = if vt_speed > 1e-9 && fn_mag > 0.0 {
                        let mu = if vt_speed < params.stick_vel_mps {
                            params.mu_static
                        } else {
                            params.mu_kinetic
                        };
                        let f_mag = ((state.mass_kg * 0.25) * (vt_speed / dt) * 0.6).min(mu * fn_mag);
                        scale3(v_tang, -f_mag / vt_speed)
                    } else {
                        [0.0, 0.0, 0.0]
                    };

                    let f_contact = add3(scale3(bnorm, fn_mag), f_fric);
                    f_total = add3(f_total, f_contact);
                    tau_world = add3(tau_world, cross3(r_world, f_contact));
                    if bpen > 0.06 {
                        max_swept_lift = max_swept_lift.max(bpen - 0.06);
                        stats.swept_clamps += 1;
                    }
                }
            }
        }
    }

    // Symplectic Euler integration at 400 Hz (dt = 2.5 ms)
    let acc = scale3(f_total, 1.0 / state.mass_kg.max(1e-6));
    state.vel_mps = add3(state.vel_mps, scale3(acc, dt));
    state.pos_m = add3(state.pos_m, scale3(state.vel_mps, dt));
    if max_swept_lift > 0.0 {
        state.pos_m[2] += max_swept_lift;
        if state.vel_mps[2] < 0.0 {
            state.vel_mps[2] = 0.0;
        }
    }

    // Rotational dynamics in body frame: I * d(omega)/dt + omega x (I * omega) = tau_body
    let tau_body = quat_rotate(quat_conj(state.quat), tau_world);
    let iw = [
        state.inertia_body[0] * state.omega_body[0],
        state.inertia_body[1] * state.omega_body[1],
        state.inertia_body[2] * state.omega_body[2],
    ];
    let gyro = cross3(state.omega_body, iw);
    let alpha = [
        (tau_body[0] - gyro[0]) / state.inertia_body[0].max(1e-6),
        (tau_body[1] - gyro[1]) / state.inertia_body[1].max(1e-6),
        (tau_body[2] - gyro[2]) / state.inertia_body[2].max(1e-6),
    ];
    state.omega_body = add3(state.omega_body, scale3(alpha, dt));
    // Gentle numerical angular damping only when in ground contact to model regolith pad-shear damping
    if stats.active_contacts > 0 {
        let damp = (-0.8 * dt).exp();
        state.omega_body = scale3(state.omega_body, damp);
    }

    // Quaternion kinematic integration: dq/dt = 0.5 * q * (0, omega_body)
    let q = state.quat;
    let w = state.omega_body;
    let dq = [
        0.5 * (-q[1] * w[0] - q[2] * w[1] - q[3] * w[2]),
        0.5 * (q[0] * w[0] + q[2] * w[2] - q[3] * w[1]),
        0.5 * (q[0] * w[1] - q[1] * w[2] + q[3] * w[0]),
        0.5 * (q[0] * w[2] + q[1] * w[1] - q[2] * w[0]),
    ];
    let qn = [
        q[0] + dq[0] * dt,
        q[1] + dq[1] * dt,
        q[2] + dq[2] * dt,
        q[3] + dq[3] * dt,
    ];
    let ql = (qn[0] * qn[0] + qn[1] * qn[1] + qn[2] * qn[2] + qn[3] * qn[3]).sqrt().max(1e-12);
    state.quat = [qn[0] / ql, qn[1] / ql, qn[2] / ql, qn[3] / ql];

    stats
}

fn step_400hz_substep_ext<S: LocalSurfaceQuery>(
    state: &mut LanderContactState,
    probes: &[ContactProbe],
    surface: &S,
    boulders: &[BoulderCollider],
    params: &RegolithContactParams,
    dt: f64,
    f_ext_body_n: [f64; 3],
    tau_ext_body_nm: [f64; 3],
    strict_non_penetration: bool,
) -> ContactStepStats {
    let mut stats = ContactStepStats::default();
    let f_ext_world = quat_rotate(state.quat, f_ext_body_n);
    let tau_ext_world = quat_rotate(state.quat, tau_ext_body_nm);
    let mut f_total = add3([0.0, 0.0, -state.mass_kg * params.gravity_mps2], f_ext_world);
    let mut tau_world = tau_ext_world;
    let omega_world = quat_rotate(state.quat, state.omega_body);

    let mut max_swept_lift = 0.0_f64;
    let mut boulder_push = [0.0_f64; 3];
    let pen_clamp = if strict_non_penetration { 0.015 } else { 0.06 };

    let mut footpad_idx = 0usize;
    for probe in probes {
        let cur_fp = if probe.is_footpad && footpad_idx < 6 {
            let idx = footpad_idx;
            footpad_idx += 1;
            Some(idx)
        } else {
            None
        };
        let r_world = quat_rotate(state.quat, probe.pos_body_m);
        let p_world = add3(state.pos_m, r_world);
        let v_probe = add3(state.vel_mps, cross3(omega_world, r_world));

        // 1. Terrain contact
        let (gz, gnorm) = surface.query_enu(p_world[0], p_world[1]);
        let dz = (p_world[2] - gz) * gnorm[2];
        let pen = probe.radius_m - dz;
        let p_next_z = p_world[2] + v_probe[2] * dt;
        let next_pen = probe.radius_m - (p_next_z - gz) * gnorm[2];
        if pen > 0.0 || next_pen > 0.04 {
            let eff_pen = pen.max(0.0);
            stats.active_contacts += 1;
            if !probe.is_footpad {
                stats.hull_contacts += 1;
            }
            stats.max_penetration_m = stats.max_penetration_m.max(eff_pen);
            let vn = dot3(v_probe, gnorm);
            let fn_mag = (params.k_normal_n_per_m * eff_pen - params.c_normal_ns_per_m * vn).max(0.0);
            stats.max_normal_force_n = stats.max_normal_force_n.max(fn_mag);
            if let Some(fi) = cur_fp {
                stats.footpad_normal_forces_n[fi] = stats.footpad_normal_forces_n[fi].max(fn_mag);
            }
            let v_tang = sub3(v_probe, scale3(gnorm, vn));
            let vt_speed = norm3(v_tang);
            let f_fric = if vt_speed > 1e-9 && fn_mag > 0.0 {
                let mu = if vt_speed < params.stick_vel_mps { params.mu_static } else { params.mu_kinetic };
                let f_mag = ((state.mass_kg * 0.25) * (vt_speed / dt) * 0.65).min(mu * fn_mag);
                scale3(v_tang, -f_mag / vt_speed)
            } else {
                [0.0, 0.0, 0.0]
            };
            let f_contact = add3(scale3(gnorm, fn_mag), f_fric);
            f_total = add3(f_total, f_contact);
            tau_world = add3(tau_world, cross3(r_world, f_contact));
            if eff_pen > pen_clamp {
                max_swept_lift = max_swept_lift.max(eff_pen - pen_clamp);
                stats.swept_clamps += 1;
            }
        }

        // 2. Embedded boulder collider contacts
        for b in boulders {
            let (bc, br) = b.crown_sphere();
            let dvec = sub3(p_world, bc);
            let dist = norm3(dvec);
            let sum_r = probe.radius_m + br;
            if dist < sum_r && dist > 1e-9 && p_world[2] >= b.base_enu_m[2] - 0.05 {
                let bnorm = scale3(dvec, 1.0 / dist);
                let bpen = sum_r - dist;
                stats.active_contacts += 1;
                stats.boulder_contacts += 1;
                if !probe.is_footpad {
                    stats.hull_contacts += 1;
                }
                stats.max_penetration_m = stats.max_penetration_m.max(bpen);
                let vn = dot3(v_probe, bnorm);
                let fn_mag = (params.k_normal_n_per_m * 1.6 * bpen - params.c_normal_ns_per_m * 1.2 * vn).max(0.0);
                stats.max_normal_force_n = stats.max_normal_force_n.max(fn_mag);
                if let Some(fi) = cur_fp {
                    stats.footpad_normal_forces_n[fi] = stats.footpad_normal_forces_n[fi].max(fn_mag);
                }
                let v_tang = sub3(v_probe, scale3(bnorm, vn));
                let vt_speed = norm3(v_tang);
                let f_fric = if vt_speed > 1e-9 && fn_mag > 0.0 {
                    let mu = if vt_speed < params.stick_vel_mps { params.mu_static } else { params.mu_kinetic };
                    let f_mag = ((state.mass_kg * 0.25) * (vt_speed / dt) * 0.6).min(mu * fn_mag);
                    scale3(v_tang, -f_mag / vt_speed)
                } else {
                    [0.0, 0.0, 0.0]
                };
                let f_contact = add3(scale3(bnorm, fn_mag), f_fric);
                f_total = add3(f_total, f_contact);
                tau_world = add3(tau_world, cross3(r_world, f_contact));
                if bpen > pen_clamp {
                    let push = bpen - pen_clamp;
                    for k in 0..3 {
                        if (bnorm[k] * push).abs() > boulder_push[k].abs() {
                            boulder_push[k] = bnorm[k] * push;
                        }
                    }
                    stats.swept_clamps += 1;
                }
            }
        }
    }

    let acc = scale3(f_total, 1.0 / state.mass_kg.max(1e-6));
    state.vel_mps = add3(state.vel_mps, scale3(acc, dt));
    state.pos_m = add3(state.pos_m, scale3(state.vel_mps, dt));
    if max_swept_lift > 0.0 {
        state.pos_m[2] += max_swept_lift;
        if state.vel_mps[2] < 0.0 {
            state.vel_mps[2] = 0.0;
        }
    }
    if norm3(boulder_push) > 0.0 {
        state.pos_m = add3(state.pos_m, boulder_push);
        let pn = normalize3(boulder_push);
        let vn = dot3(state.vel_mps, pn);
        if vn < 0.0 {
            state.vel_mps = sub3(state.vel_mps, scale3(pn, vn));
        }
    }

    let tau_body = quat_rotate(quat_conj(state.quat), tau_world);
    let iw = [
        state.inertia_body[0] * state.omega_body[0],
        state.inertia_body[1] * state.omega_body[1],
        state.inertia_body[2] * state.omega_body[2],
    ];
    let gyro = cross3(state.omega_body, iw);
    let alpha = [
        (tau_body[0] - gyro[0]) / state.inertia_body[0].max(1e-6),
        (tau_body[1] - gyro[1]) / state.inertia_body[1].max(1e-6),
        (tau_body[2] - gyro[2]) / state.inertia_body[2].max(1e-6),
    ];
    state.omega_body = add3(state.omega_body, scale3(alpha, dt));
    if stats.active_contacts > 0 {
        let damp = (-0.8 * dt).exp();
        state.omega_body = scale3(state.omega_body, damp);
    }

    let q = state.quat;
    let w = state.omega_body;
    let dq = [
        0.5 * (-q[1] * w[0] - q[2] * w[1] - q[3] * w[2]),
        0.5 * (q[0] * w[0] + q[2] * w[2] - q[3] * w[1]),
        0.5 * (q[0] * w[1] - q[1] * w[2] + q[3] * w[0]),
        0.5 * (q[0] * w[2] + q[1] * w[1] - q[2] * w[0]),
    ];
    let qn = [q[0] + dq[0] * dt, q[1] + dq[1] * dt, q[2] + dq[2] * dt, q[3] + dq[3] * dt];
    let ql = (qn[0] * qn[0] + qn[1] * qn[1] + qn[2] * qn[2] + qn[3] * qn[3]).sqrt().max(1e-12);
    state.quat = [qn[0] / ql, qn[1] / ql, qn[2] / ql, qn[3] / ql];

    // Post-integration strict terrain non-penetration projection so rotating/thrusting
    // on the ground can rock or lift off, never sink a footpad or hull probe below regolith.
    if strict_non_penetration {
        let mut worst_sink = 0.0_f64;
        for probe in probes {
            let r_w = quat_rotate(state.quat, probe.pos_body_m);
            let p_w = add3(state.pos_m, r_w);
            let (gz, _) = surface.query_enu(p_w[0], p_w[1]);
            let sole_z = p_w[2] - probe.radius_m;
            if sole_z < gz {
                worst_sink = worst_sink.max(gz - sole_z);
            }
        }
        if worst_sink > 0.0 {
            state.pos_m[2] += worst_sink;
            if state.vel_mps[2] < 0.0 {
                state.vel_mps[2] = 0.0;
            }
        }
    }

    stats
}

#[inline]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
#[inline]
fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
#[inline]
fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
#[inline]
fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
#[inline]
fn scale3(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}
#[inline]
fn norm3(a: [f64; 3]) -> f64 {
    dot3(a, a).sqrt()
}
#[inline]
fn normalize3(a: [f64; 3]) -> [f64; 3] {
    let l = norm3(a).max(1e-12);
    scale3(a, 1.0 / l)
}
#[inline]
fn quat_conj(q: [f64; 4]) -> [f64; 4] {
    [q[0], -q[1], -q[2], -q[3]]
}
#[inline]
fn quat_rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let qv = [q[1], q[2], q[3]];
    let t = scale3(cross3(qv, v), 2.0);
    add3(add3(v, scale3(t, q[0])), cross3(qv, t))
}


// ---------------------------------------------------------------------------
// Phase 10: Bekker-Wong Regolith Sinkage, Lateral Plowing & Per-Strut Stress
// ---------------------------------------------------------------------------

/// Data-driven lunar regolith bearing-strength presets (Apollo / Surveyor soil mechanics).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RegolithSoilPreset {
    /// Loose mare dust (low bearing modulus, higher sinkage).
    SoftMare,
    /// Compacted highland regolith (firmer bearing modulus).
    FirmHighland,
    /// Coarse crater ejecta blanket (high friction angle, low sinkage).
    CraterEjecta,
}

/// Bekker-Wong pressure-sinkage + Janosi-Hanamoto lateral shear plowing parameters.
/// Pressure-sinkage law: p(z) = (k_c / b + k_phi) * z^n.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BekkerWongParams {
    pub preset: RegolithSoilPreset,
    /// Cohesive modulus k_c (N / m^(n+1)).
    pub k_c: f64,
    /// Frictional modulus k_phi (N / m^(n+2)).
    pub k_phi: f64,
    /// Sinkage exponent n (typically 0.85..1.15 for lunar regolith).
    pub n_exp: f64,
    /// Regolith cohesion c (Pa).
    pub cohesion_pa: f64,
    /// Internal friction angle phi (deg).
    pub friction_angle_deg: f64,
    /// Footpad contact area (m^2).
    pub footpad_area_m2: f64,
    /// Footpad characteristic width / diameter b (m).
    pub footpad_width_m: f64,
}

impl BekkerWongParams {
    pub fn from_preset(preset: RegolithSoilPreset) -> Self {
        match preset {
            RegolithSoilPreset::SoftMare => Self {
                preset,
                k_c: 1_400.0,
                k_phi: 380_000.0,
                n_exp: 1.0,
                cohesion_pa: 520.0,
                friction_angle_deg: 32.0,
                footpad_area_m2: 0.0804, // r = 0.16 m circular pad
                footpad_width_m: 0.32,
            },
            RegolithSoilPreset::FirmHighland => Self {
                preset,
                k_c: 4_200.0,
                k_phi: 1_650_000.0,
                n_exp: 1.05,
                cohesion_pa: 1_400.0,
                friction_angle_deg: 41.0,
                footpad_area_m2: 0.0804,
                footpad_width_m: 0.32,
            },
            RegolithSoilPreset::CraterEjecta => Self {
                preset,
                k_c: 6_500.0,
                k_phi: 2_400_000.0,
                n_exp: 1.1,
                cohesion_pa: 1_800.0,
                friction_angle_deg: 45.0,
                footpad_area_m2: 0.0804,
                footpad_width_m: 0.32,
            },
        }
    }

    /// Combined bearing modulus k_eq = k_c / b + k_phi (Pa / m^n).
    #[inline]
    pub fn k_eq(&self) -> f64 {
        self.k_c / self.footpad_width_m.max(0.05) + self.k_phi
    }
}

/// Equilibrium Bekker-Wong footpad sinkage z (m) under normal force F_n (N).
pub fn bekker_wong_sinkage_m(normal_force_n: f64, soil: &BekkerWongParams) -> f64 {
    if normal_force_n <= 0.0 {
        return 0.0;
    }
    let pressure_pa = normal_force_n / soil.footpad_area_m2.max(1e-3);
    let k_eq = soil.k_eq().max(1.0);
    (pressure_pa / k_eq).powf(1.0 / soil.n_exp.max(0.25)).clamp(0.0, 0.45)
}

/// Bekker-Wong vertical bearing reaction force F_n (N) at sinkage z (m).
pub fn bekker_wong_normal_force_n(sinkage_m: f64, soil: &BekkerWongParams) -> f64 {
    if sinkage_m <= 0.0 {
        return 0.0;
    }
    let p_pa = soil.k_eq() * sinkage_m.powf(soil.n_exp.max(0.25));
    p_pa * soil.footpad_area_m2.max(1e-3)
}

/// Lateral shear + regolith bulldozing/plowing resistance force (N) at sinkage z (m).
pub fn bekker_wong_lateral_plowing_n(
    sinkage_m: f64,
    normal_force_n: f64,
    soil: &BekkerWongParams,
) -> f64 {
    if sinkage_m <= 0.0 && normal_force_n <= 0.0 {
        return 0.0;
    }
    let phi = soil.friction_angle_deg.to_radians();
    let shear_max = soil.cohesion_pa * soil.footpad_area_m2 + normal_force_n.max(0.0) * phi.tan();
    // Passive Rankine bulldozing force on embedded pad rim
    let kp = ((std::f64::consts::FRAC_PI_4 + 0.5 * phi).tan()).powi(2);
    let rho_regolith = 1_550.0;
    let g_moon = 1.625;
    let plow = 0.5 * rho_regolith * g_moon * sinkage_m * sinkage_m * soil.footpad_width_m * kp;
    (shear_max + plow).max(0.0)
}

/// Per-strut live structural stress & safety factor telemetry.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StrutLoadTelemetry {
    pub axial_force_n: f64,
    pub lateral_force_n: f64,
    pub axial_stress_mpa: f64,
    pub bending_stress_mpa: f64,
    pub safety_factor: f64,
    pub sinkage_m: f64,
}

/// Compute per-pad Bekker-Wong sinkage and per-strut axial/bending stress & safety factor
/// for a 6-leg lander (6061-T6 / 7075-T6 tubular struts, yield ~ 320 MPa).
pub fn evaluate_bekker_strut_loads(
    footpad_normal_forces_n: [f64; 6],
    lateral_shear_ratio: f64,
    soil: &BekkerWongParams,
) -> [StrutLoadTelemetry; 6] {
    let mut out = [StrutLoadTelemetry::default(); 6];
    let area_m2 = 2.8e-4; // tubular strut cross-section (~280 mm^2)
    let section_mod_m3 = 5.2e-6; // tubular section modulus
    let moment_arm_m = 0.42;
    let yield_mpa = 320.0;

    for i in 0..6 {
        let fn_n = footpad_normal_forces_n[i].max(0.0);
        let z = bekker_wong_sinkage_m(fn_n, soil);
        let lat_cap = bekker_wong_lateral_plowing_n(z, fn_n, soil);
        let fl_n = (fn_n * lateral_shear_ratio.abs().clamp(0.0, 1.0)).min(lat_cap);
        let axial_mpa = (fn_n / area_m2) * 1e-6;
        let bending_mpa = ((fl_n * moment_arm_m) / section_mod_m3) * 1e-6;
        let combined = (axial_mpa + bending_mpa).max(1e-3);
        out[i] = StrutLoadTelemetry {
            axial_force_n: fn_n,
            lateral_force_n: fl_n,
            axial_stress_mpa: axial_mpa,
            bending_stress_mpa: bending_mpa,
            safety_factor: (yield_mpa / combined).min(99.9),
            sinkage_m: z,
        };
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    struct SlopedPlaneSurface {
        slope_x: f64, // dz/dx = tan(slope_rad)
    }

    impl LocalSurfaceQuery for SlopedPlaneSurface {
        fn query_enu(&self, east_m: f64, _north_m: f64) -> (f64, [f64; 3]) {
            let z = self.slope_x * east_m;
            let n = normalize3([-self.slope_x, 0.0, 1.0]);
            (z, n)
        }
    }

    #[test]
    fn drop_test_1_flat_mare_clean_touchdown() {
        let surface = SlopedPlaneSurface { slope_x: 1.0_f64.to_radians().tan() }; // 1 deg (< 2 deg)
        let probes = default_nova_c_probes();
        let params = RegolithContactParams::default();
        // Footpads at z_body = -1.92 m, radius 0.16 m -> touchdown at pos_z ~ 2.08 m; drop from +1.0 m above ground
        let mut state = LanderContactState::nova_c_dry([0.0, 0.0, 3.08], [0.0, 0.0, -1.2]);
        let mut max_pen = 0.0_f64;
        let mut max_fn = 0.0_f64;
        for _ in 0..800 {
            // 4.0 s @ 200 Hz (1600 substeps @ 400 Hz)
            let st = step_200hz_with_400hz_contact(&mut state, &probes, &surface, &[], &params);
            max_pen = max_pen.max(st.max_penetration_m);
            max_fn = max_fn.max(st.max_normal_force_n);
        }
        let speed = norm3(state.vel_mps);
        let tilt = state.tilt_deg();
        println!(
            "DROP1 flat_mare(1 deg): final_z={:.3}m speed={:.4}m/s tilt={:.2}deg max_pen={:.4}m max_fn={:.0}N",
            state.pos_m[2], speed, tilt, max_pen, max_fn
        );
        assert!(speed < 0.02, "lander did not settle: speed={speed}");
        assert!(tilt < 2.5, "excessive tilt on flat mare: {tilt}");
        assert!(max_pen < 0.07, "excessive penetration: {max_pen}");
        assert!(state.pos_m[2] > 1.95 && state.pos_m[2] < 2.20, "bad settled height: {}", state.pos_m[2]);
    }

    #[test]
    fn drop_test_2_crater_wall_12deg_slope() {
        let slope_deg = 12.0_f64;
        let surface = SlopedPlaneSurface { slope_x: slope_deg.to_radians().tan() };
        let probes = default_nova_c_probes();
        let params = RegolithContactParams::default();
        let mut state = LanderContactState::nova_c_dry([0.0, 0.0, 2.95], [0.0, 0.0, -1.0]);
        let mut max_pen = 0.0_f64;
        for _ in 0..1000 {
            // 5.0 s @ 200 Hz
            let st = step_200hz_with_400hz_contact(&mut state, &probes, &surface, &[], &params);
            max_pen = max_pen.max(st.max_penetration_m);
        }
        let speed = norm3(state.vel_mps);
        let tilt = state.tilt_deg();
        println!(
            "DROP2 crater_wall(12 deg): final_pos=({:.2},{:.2},{:.2})m speed={:.4}m/s tilt={:.2}deg max_pen={:.4}m",
            state.pos_m[0], state.pos_m[1], state.pos_m[2], speed, tilt, max_pen
        );
        assert!(speed < 0.05, "downhill slide not arrested by Coulomb friction: speed={speed}");
        assert!((tilt - slope_deg).abs() < 3.0, "lander should align with 12 deg wall, got {tilt:.2} deg");
        assert!(max_pen < 0.08, "tunneling on sloped wall: max_pen={max_pen}");
    }

    #[test]
    fn drop_test_3_straddling_embedded_boulder() {
        let surface = SlopedPlaneSurface { slope_x: 0.0 };
        let probes = default_nova_c_probes();
        let params = RegolithContactParams::default();
        // 0.60 m boulder embedded 28% -> exposed crown height = 0.432 m under footpad 0
        let boulder = BoulderCollider {
            base_enu_m: [FOOTPADS_BODY_M[0][0], FOOTPADS_BODY_M[0][1], 0.0],
            radius_m: 0.38,
            full_height_m: 0.60,
            embed_frac: 0.28,
        };
        let mut state = LanderContactState::nova_c_dry([0.0, 0.0, 3.00], [0.0, 0.0, -0.9]);
        let mut boulder_hits = 0usize;
        let mut max_pen = 0.0_f64;
        for _ in 0..900 {
            let st = step_200hz_with_400hz_contact(&mut state, &probes, &surface, &[boulder], &params);
            boulder_hits += st.boulder_contacts;
            max_pen = max_pen.max(st.max_penetration_m);
        }
        let speed = norm3(state.vel_mps);
        let tilt = state.tilt_deg();
        println!(
            "DROP3 embedded_boulder(h=0.60m,embed=28%,crown={:.3}m): hits={boulder_hits} final_speed={:.4}m/s tilt={:.2}deg max_pen={:.4}m",
            boulder.exposed_crown_height_m(), speed, tilt, max_pen
        );
        assert!(boulder_hits > 100, "footpad did not engage boulder collider");
        assert!(tilt > 4.0 && tilt < 22.0, "expected realistic boulder-induced tilt, got {tilt:.2} deg");
        assert!(speed < 0.05, "lander did not settle on boulder: speed={speed}");
        assert!(max_pen < 0.07, "excessive interpenetration: {max_pen}");
    }

    #[test]
    fn drop_test_4_lateral_drift_coulomb_arrest() {
        let surface = SlopedPlaneSurface { slope_x: 0.0 };
        let probes = default_nova_c_probes();
        let params = RegolithContactParams::default();
        // 1.5 m/s lateral drift + -0.8 m/s vertical touchdown
        let mut state = LanderContactState::nova_c_dry([0.0, 0.0, 2.55], [1.5, 0.0, -0.8]);
        let mut max_tilt = 0.0_f64;
        let mut max_pen = 0.0_f64;
        for _ in 0..1000 {
            let st = step_200hz_with_400hz_contact(&mut state, &probes, &surface, &[], &params);
            max_tilt = max_tilt.max(state.tilt_deg());
            max_pen = max_pen.max(st.max_penetration_m);
        }
        let final_lat = (state.vel_mps[0].hypot(state.vel_mps[1])).abs();
        let final_tilt = state.tilt_deg();
        println!(
            "DROP4 lateral_drift(1.5m/s): slide_dist={:.2}m final_lat_v={:.4}m/s peak_tilt={:.2}deg final_tilt={:.2}deg max_pen={:.4}m",
            state.pos_m[0], final_lat, max_tilt, final_tilt, max_pen
        );
        assert!(final_lat < 0.02, "lateral drift not arrested: {final_lat}");
        assert!(state.pos_m[0] > 0.25 && state.pos_m[0] < 3.5, "unexpected slide distance: {}", state.pos_m[0]);
        assert!(max_tilt > 1.0 && final_tilt < 5.0, "expected realistic pitch rocking then upright settle: peak={max_tilt:.2} final={final_tilt:.2}");
        assert!(max_pen < 0.07, "tunneling during lateral drift: {max_pen}");
    }

    #[test]
    fn drop_test_5_tip_over_hull_nozzle_catch() {
        // Steep 24 deg slope + 2.6 m/s downhill lateral velocity + initial roll-over rate
        // forces CoM outside the leg stability polygon so hull/nozzle backup probes catch the vehicle.
        let slope_deg = 24.0_f64;
        let surface = SlopedPlaneSurface {
            slope_x: slope_deg.to_radians().tan(),
        };
        let probes = default_nova_c_probes();
        let params = RegolithContactParams::default();
        // Start above sloped ground with downhill lateral drift & tip-over angular rate
        let mut state = LanderContactState::nova_c_dry([0.0, 0.0, 3.15], [-2.6, 0.0, -0.8]);
        state.omega_body = [0.0, -0.95, 0.0];
        let mut hull_contact_ticks = 0usize;
        let mut max_tilt = 0.0_f64;
        let mut max_pen = 0.0_f64;
        let mut max_fn = 0.0_f64;
        let mut max_swept = 0usize;
        let mut settle_time_s: Option<f64> = None;
        let mut calm_ticks = 0usize;
        for tick in 0..9000 {
            // Up to 45.0 s @ 200 Hz (18000 substeps @ 400 Hz) until full rest.
            let st = step_200hz_with_400hz_contact(&mut state, &probes, &surface, &[], &params);
            if st.hull_contacts > 0 {
                hull_contact_ticks += 1;
            }
            max_tilt = max_tilt.max(state.tilt_deg());
            max_pen = max_pen.max(st.max_penetration_m);
            max_fn = max_fn.max(st.max_normal_force_n);
            max_swept += st.swept_clamps;
            assert!(
                state.pos_m.iter().all(|v| v.is_finite())
                    && state.vel_mps.iter().all(|v| v.is_finite())
                    && state.quat.iter().all(|v| v.is_finite())
                    && state.omega_body.iter().all(|v| v.is_finite()),
                "NaN/Inf in tip-over state: {state:?}"
            );
            let spd = norm3(state.vel_mps);
            let omg = norm3(state.omega_body);
            if hull_contact_ticks > 20 && spd < 0.05 && omg < 0.05 {
                calm_ticks += 1;
                if calm_ticks >= 40 {
                    settle_time_s = Some((tick + 1) as f64 / 200.0);
                    break;
                }
            } else {
                calm_ticks = 0;
            }
        }
        let final_speed = norm3(state.vel_mps);
        let final_omega = norm3(state.omega_body);
        let final_tilt = state.tilt_deg();
        let (gz, _) = surface.query_enu(state.pos_m[0], state.pos_m[1]);
        let com_clearance = state.pos_m[2] - gz;
        println!(
            "DROP5 tip_over(24deg,-2.1m/s): settle_t={:?}s hull_ticks={} max_tilt={:.2}deg final_tilt={:.2}deg final_speed={:.4}m/s final_omega={:.4}rad/s com_clear={:.3}m max_pen={:.4}m max_fn={:.0}N swept={}",
            settle_time_s, hull_contact_ticks, max_tilt, final_tilt, final_speed, final_omega, com_clearance, max_pen, max_fn, max_swept
        );
        assert!(hull_contact_ticks > 20, "hull/nozzle backup probes never engaged during tip-over: {hull_contact_ticks}");
        assert!(max_tilt > 45.0, "vehicle did not actually tip past leg stability polygon: max_tilt={max_tilt:.2} deg");
        assert!(final_speed < 0.05, "vehicle did not reach full rest after tip-over: final_speed={final_speed:.4} m/s");
        assert!(com_clearance > 0.30, "CoM tunneled into terrain: clearance={com_clearance:.3} m");
        assert!(max_pen < 0.10, "excessive penetration during tip-over: {max_pen}");
        assert!(max_fn < 2.0e5, "unbounded contact impulse during tip-over: {max_fn}");
    }

    #[test]
    fn default_nova_c_probes_has_six_hexagonal_footpads() {
        let probes = default_nova_c_probes();
        let pads: Vec<_> = probes.iter().filter(|p| p.is_footpad).collect();
        assert_eq!(pads.len(), 6, "Nova-C has 6 landing legs / footpads");
        for p in &pads {
            let r = p.pos_body_m[0].hypot(p.pos_body_m[1]);
            assert!((r - 2.01).abs() < 0.08, "expected hex footpad radius ~2.01 m, got {r:.3}");
            assert!((p.pos_body_m[2] - (-1.92)).abs() < 1e-6);
        }
    }

    #[test]
    fn terrain_eval_enu_surface_handles_lunar_poles_without_singularity() {
        let te = TerrainEval::new(crate::terrain_eval::AnalyticHeightProvider { base_height_m: 0.0 }, -90.0, 0.0, 9);
        let surf = TerrainEvalEnuSurface::new(&te, -90.0, 0.0);
        assert!((norm3(surf.east) - 1.0).abs() < 1e-9);
        assert!((norm3(surf.north) - 1.0).abs() < 1e-9);
        let (h, n) = surf.query_enu(10.0, -5.0);
        assert!(h.is_finite() && n[0].is_finite() && n[1].is_finite() && n[2].is_finite());
        assert!((norm3(n) - 1.0).abs() < 1e-6);
    }
}

/// Per-footpad 1.0x terrain grounding measurement (all pads sampled independently).
#[derive(Clone, Copy, Debug)]
pub struct PadGroundingSample {
    pub pad_index: usize,
    pub east_m: f64,
    pub north_m: f64,
    pub terrain_h_m: f64,
    pub pad_bottom_h_m: f64,
    /// Positive = clearance above terrain, negative = Bekker-Wong sinkage into regolith.
    pub clearance_mm: f64,
    pub leg_crush_m: f64,
    pub sinkage_m: f64,
}

/// Fitted support plane + per-leg crush settling all footpads onto 1.0x local terrain within < 5 mm.
#[derive(Clone, Debug)]
pub struct PadGroundingResult {
    /// Center height of lander footpad-sole plane (m above MOON_RADIUS_M).
    pub center_h_m: f64,
    /// Terrain slope dh/deast (rad, small-angle).
    pub slope_east: f64,
    /// Terrain slope dh/dnorth (rad, small-angle).
    pub slope_north: f64,
    /// Fitted body-up unit vector in local ENU [e, n, u].
    pub body_up_enu: [f64; 3],
    /// Per-leg telescoping crush compression (m) to absorb non-coplanar local micro-relief.
    pub leg_crush_m: [f64; 6],
    /// Per-pad grounding audit rows.
    pub pads: Vec<PadGroundingSample>,
    /// Maximum absolute clearance error across all pads (mm).
    pub max_abs_clearance_mm: f64,
}

/// Independently sample 1.0x terrain height under every footpad, fit the least-squares
/// support plane, and absorb residual non-coplanar micro-relief via per-leg crush + Bekker-Wong sinkage
/// so every footpad rests within < 5 mm of local terrain (zero center-only float on slopes).
pub fn settle_lander_pads_on_terrain<F>(
    pad_xy_enu: &[[f64; 2]],
    sinkage_target_m: f64,
    sample_h: F,
) -> PadGroundingResult
where
    F: Fn(f64, f64) -> f64,
{
    let n = pad_xy_enu.len().max(1);
    let mut hs = Vec::with_capacity(n);
    let (mut sx, mut sy, mut sh) = (0.0, 0.0, 0.0);
    for &[e, no] in pad_xy_enu {
        let h = sample_h(e, no);
        hs.push(h);
        sx += e;
        sy += no;
        sh += h;
    }
    let nf = n as f64;
    let mx = sx / nf;
    let my = sy / nf;
    let mh = sh / nf;

    let (mut sxx, mut syy, mut sxy, mut sxh, mut syh) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for (i, &[e, no]) in pad_xy_enu.iter().enumerate() {
        let dx = e - mx;
        let dy = no - my;
        let dh = hs[i] - mh;
        sxx += dx * dx;
        syy += dy * dy;
        sxy += dx * dy;
        sxh += dx * dh;
        syh += dy * dh;
    }
    let det = sxx * syy - sxy * sxy;
    let (slope_east, slope_north) = if det.abs() > 1e-9 {
        ((syy * sxh - sxy * syh) / det, (sxx * syh - sxy * sxh) / det)
    } else {
        (0.0, 0.0)
    };
    let mut center_h = mh - slope_east * mx - slope_north * my;

    // Shift plane down to the lowest residual so no pad ever floats; high pads compress legs slightly
    let mut min_res = f64::INFINITY;
    for (i, &[e, no]) in pad_xy_enu.iter().enumerate() {
        let plane_h = center_h + slope_east * e + slope_north * no;
        let res = hs[i] - plane_h; // >0 means terrain is higher than plane -> leg compresses
        if res < min_res {
            min_res = res;
        }
    }
    if min_res.is_finite() {
        center_h += min_res;
    }
    // Apply subtle Bekker-Wong sinkage (typically 2-4 mm on compacted lunar regolith)
    let sink = sinkage_target_m.clamp(0.0, 0.015);
    center_h -= sink;

    let mut leg_crush_m = [0.0_f64; 6];
    let mut pads = Vec::with_capacity(n);
    let mut max_abs_mm = 0.0_f64;
    for (i, &[e, no]) in pad_xy_enu.iter().enumerate() {
        let plane_h = center_h + slope_east * e + slope_north * no;
        let crush = (hs[i] - sink - plane_h).clamp(0.0, 0.20);
        if i < 6 {
            leg_crush_m[i] = crush;
        }
        let pad_bottom = plane_h + crush;
        let clearance_mm = (pad_bottom - hs[i]) * 1000.0;
        let abs_mm = clearance_mm.abs();
        if abs_mm > max_abs_mm {
            max_abs_mm = abs_mm;
        }
        pads.push(PadGroundingSample {
            pad_index: i,
            east_m: e,
            north_m: no,
            terrain_h_m: hs[i],
            pad_bottom_h_m: pad_bottom,
            clearance_mm,
            leg_crush_m: crush,
            sinkage_m: (hs[i] - pad_bottom).max(0.0),
        });
    }

    let up_len = (slope_east * slope_east + slope_north * slope_north + 1.0).sqrt();
    let body_up_enu = [-slope_east / up_len, -slope_north / up_len, 1.0 / up_len];

    PadGroundingResult {
        center_h_m: center_h,
        slope_east,
        slope_north,
        body_up_enu,
        leg_crush_m,
        pads,
        max_abs_clearance_mm: max_abs_mm,
    }
}
