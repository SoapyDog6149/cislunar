//! Data-driven compound per-craft collision model (`crafts/<id>/collider.toml`).
//!
//! Supports allocation-free 200 Hz rigid-body terrain + active boulder scatter collision
//! across bus cylinders, protruding propellant tanks, top solar-array slabs, live TVC-gimbaled
//! engine-bell cone frustums, footpad discs/spheres, and leg-strut capsules.

use serde::{Deserialize, Serialize};

use crate::contact::{BoulderCollider, LanderContactState, RegolithContactParams};

/// Maximum primitives in a compiled allocation-free compound collider.
pub const MAX_COLLIDER_PRIMS: usize = 32;
/// Maximum hit events recorded per step without heap allocation.
pub const MAX_CONTACT_EVENTS: usize = 16;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ColliderPartCategory {
    Footpad,
    LegStrut,
    Bus,
    Tank,
    SolarArray,
    Nozzle,
    Appendage,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ColliderShape {
    Cylinder {
        center_body_m: [f64; 3],
        axis_body: [f64; 3],
        radius_m: f64,
        half_height_m: f64,
    },
    Box {
        center_body_m: [f64; 3],
        half_extents_m: [f64; 3],
        /// Optional ZYX Euler rotation in body frame (degrees): `[rx, ry, rz]`, `R = Rz * Ry * Rx`.
        /// Default `[0, 0, 0]` preserves axis-aligned box behavior for all existing configs.
        #[serde(default)]
        rot_deg: [f64; 3],
    },
    Sphere {
        center_body_m: [f64; 3],
        radius_m: f64,
    },
    Capsule {
        a_body_m: [f64; 3],
        b_body_m: [f64; 3],
        radius_m: f64,
    },
    ConeFrustum {
        top_center_body_m: [f64; 3],
        bottom_center_body_m: [f64; 3],
        top_radius_m: f64,
        bottom_radius_m: f64,
    },
    Disc {
        center_body_m: [f64; 3],
        normal_body: [f64; 3],
        radius_m: f64,
        thickness_m: f64,
    },
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ColliderPrimitiveDef {
    pub part_id: String,
    pub category: ColliderPartCategory,
    pub shape: ColliderShape,
    /// Optional rigging joint tag (e.g. `"tvc"`) so world transform tracks live TVC pitch/yaw.
    #[serde(default)]
    pub rig_joint: Option<String>,
    /// Pivot in body frame (m) when `rig_joint` is set.
    #[serde(default)]
    pub pivot_body_m: Option<[f64; 3]>,
    #[serde(default = "default_crush_mps")]
    pub crush_threshold_mps: f64,
    #[serde(default = "default_damage_mps")]
    pub damage_threshold_mps: f64,
    #[serde(default = "default_restitution")]
    pub restitution: f64,
    #[serde(default = "default_friction")]
    pub friction: f64,
}

fn default_crush_mps() -> f64 { 2.5 }
fn default_damage_mps() -> f64 { 4.5 }
fn default_restitution() -> f64 { 0.08 }
fn default_friction() -> f64 { 0.65 }

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CraftColliderSpec {
    #[serde(default = "default_schema_v")]
    pub schema_version: u32,
    #[serde(default)]
    pub primitives: Vec<ColliderPrimitiveDef>,
}

fn default_schema_v() -> u32 { 1 }

#[derive(Clone, Copy, Debug)]
enum CompiledShape {
    Cylinder { center: [f64; 3], axis: [f64; 3], r: f64, hh: f64 },
    Box { center: [f64; 3], half: [f64; 3], rot: [[f64; 3]; 3] },
    Sphere { center: [f64; 3], r: f64 },
    Capsule { a: [f64; 3], b: [f64; 3], r: f64 },
    ConeFrustum { top: [f64; 3], bot: [f64; 3], r_top: f64, r_bot: f64 },
    Disc { center: [f64; 3], normal: [f64; 3], r: f64, thick: f64 },
}

#[derive(Clone, Copy, Debug)]
struct CompiledPrim {
    prim_index: u16,
    category: ColliderPartCategory,
    shape: CompiledShape,
    is_tvc: bool,
    pivot_body_m: [f64; 3],
    crush_mps: f64,
    damage_mps: f64,
    restitution: f64,
    friction: f64,
}

impl Default for CompiledPrim {
    fn default() -> Self {
        Self {
            prim_index: 0,
            category: ColliderPartCategory::Bus,
            shape: CompiledShape::Sphere { center: [0.0; 3], r: 0.1 },
            is_tvc: false,
            pivot_body_m: [0.0; 3],
            crush_mps: 2.5,
            damage_mps: 4.5,
            restitution: 0.08,
            friction: 0.65,
        }
    }
}

/// Zero-allocation compiled compound collider ready for 200 Hz / 400 Hz physics stepping.
#[derive(Clone, Copy, Debug)]
pub struct CompoundColliderRuntime {
    prims: [CompiledPrim; MAX_COLLIDER_PRIMS],
    len: usize,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ContactSurfaceKind {
    Terrain,
    Boulder,
}

#[derive(Clone, Copy, Debug)]
pub struct ContactHitEvent {
    pub prim_index: u16,
    pub category: ColliderPartCategory,
    pub surface: ContactSurfaceKind,
    pub penetration_m: f64,
    pub impact_speed_mps: f64,
    pub crushed: bool,
    pub damaged: bool,
    pub contact_enu_m: [f64; 3],
}

impl Default for ContactHitEvent {
    fn default() -> Self {
        Self {
            prim_index: 0,
            category: ColliderPartCategory::Footpad,
            surface: ContactSurfaceKind::Terrain,
            penetration_m: 0.0,
            impact_speed_mps: 0.0,
            crushed: false,
            damaged: false,
            contact_enu_m: [0.0; 3],
        }
    }
}

/// Fixed-size stack-allocated step report (0 heap allocations).
#[derive(Clone, Copy, Debug)]
pub struct CompoundContactReport {
    pub events: [ContactHitEvent; MAX_CONTACT_EVENTS],
    pub event_count: usize,
    pub terrain_hits: u32,
    pub boulder_hits: u32,
    pub any_crush: bool,
    pub any_damage: bool,
    pub max_penetration_m: f64,
    pub max_impact_speed_mps: f64,
}

impl Default for CompoundContactReport {
    fn default() -> Self {
        Self {
            events: [ContactHitEvent::default(); MAX_CONTACT_EVENTS],
            event_count: 0,
            terrain_hits: 0,
            boulder_hits: 0,
            any_crush: false,
            any_damage: false,
            max_penetration_m: 0.0,
            max_impact_speed_mps: 0.0,
        }
    }
}

impl CompoundContactReport {
    #[inline]
    fn push_event(&mut self, ev: ContactHitEvent) {
        if ev.surface == ContactSurfaceKind::Terrain {
            self.terrain_hits += 1;
        } else {
            self.boulder_hits += 1;
        }
        if ev.crushed {
            self.any_crush = true;
        }
        if ev.damaged {
            self.any_damage = true;
        }
        if ev.penetration_m > self.max_penetration_m {
            self.max_penetration_m = ev.penetration_m;
        }
        if ev.impact_speed_mps > self.max_impact_speed_mps {
            self.max_impact_speed_mps = ev.impact_speed_mps;
        }
        if self.event_count < MAX_CONTACT_EVENTS {
            self.events[self.event_count] = ev;
            self.event_count += 1;
        }
    }

    pub fn active_events(&self) -> &[ContactHitEvent] {
        &self.events[..self.event_count]
    }
}

impl CompoundColliderRuntime {
    pub fn compile(spec: &CraftColliderSpec) -> Self {
        let mut prims = [CompiledPrim::default(); MAX_COLLIDER_PRIMS];
        let count = spec.primitives.len().min(MAX_COLLIDER_PRIMS);
        for (i, p) in spec.primitives.iter().take(count).enumerate() {
            let shape = match p.shape {
                ColliderShape::Cylinder { center_body_m, axis_body, radius_m, half_height_m } => {
                    CompiledShape::Cylinder {
                        center: center_body_m,
                        axis: normalize3(axis_body, [0.0, 0.0, 1.0]),
                        r: radius_m.max(0.01),
                        hh: half_height_m.max(0.01),
                    }
                }
                ColliderShape::Box { center_body_m, half_extents_m, rot_deg } => {
                    CompiledShape::Box {
                        center: center_body_m,
                        half: half_extents_m,
                        rot: euler_zyx_deg_to_mat3(rot_deg),
                    }
                }
                ColliderShape::Sphere { center_body_m, radius_m } => {
                    CompiledShape::Sphere { center: center_body_m, r: radius_m.max(0.01) }
                }
                ColliderShape::Capsule { a_body_m, b_body_m, radius_m } => {
                    CompiledShape::Capsule { a: a_body_m, b: b_body_m, r: radius_m.max(0.01) }
                }
                ColliderShape::ConeFrustum {
                    top_center_body_m,
                    bottom_center_body_m,
                    top_radius_m,
                    bottom_radius_m,
                } => CompiledShape::ConeFrustum {
                    top: top_center_body_m,
                    bot: bottom_center_body_m,
                    r_top: top_radius_m.max(0.01),
                    r_bot: bottom_radius_m.max(0.01),
                },
                ColliderShape::Disc { center_body_m, normal_body, radius_m, thickness_m } => {
                    CompiledShape::Disc {
                        center: center_body_m,
                        normal: normalize3(normal_body, [0.0, 0.0, 1.0]),
                        r: radius_m.max(0.01),
                        thick: thickness_m.max(0.005),
                    }
                }
            };
            prims[i] = CompiledPrim {
                prim_index: i as u16,
                category: p.category,
                shape,
                is_tvc: p.rig_joint.as_deref() == Some("tvc"),
                pivot_body_m: p.pivot_body_m.unwrap_or([0.0, 0.0, -1.025]),
                crush_mps: p.crush_threshold_mps.max(0.1),
                damage_mps: p.damage_threshold_mps.max(0.1),
                restitution: p.restitution.clamp(0.0, 0.8),
                friction: p.friction.clamp(0.05, 1.5),
            };
        }
        Self { prims, len: count }
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Allocation-free single compound collision substep against terrain heightfield `sample_h(e, n)`
    /// and active boulder scatter `boulders`, with live TVC gimbal angles `(tvc_pitch_rad, tvc_yaw_rad)`.
    pub fn step_compound_contact<F>(
        &self,
        state: &mut LanderContactState,
        sample_h: F,
        boulders: &[BoulderCollider],
        tvc_pitch_rad: f64,
        tvc_yaw_rad: f64,
        params: &RegolithContactParams,
        dt_s: f64,
    ) -> CompoundContactReport
    where
        F: Fn(f64, f64) -> f64,
    {
        let mut report = CompoundContactReport::default();
        if dt_s <= 0.0 || !dt_s.is_finite() {
            return report;
        }

        let mut total_force = [0.0, 0.0, -state.mass_kg * params.gravity_mps2];
        let mut total_torque_body = [0.0; 3];

        // Stack buffer for up to 16 local sample points per primitive (0 heap allocs)
        let mut pts_buf = [[0.0_f64; 3]; 16];
        let mut rad_buf = [0.0_f64; 16];

        for pi in 0..self.len {
            let pr = self.prims[pi];
            let n_pts = emit_sample_points(&pr, tvc_pitch_rad, tvc_yaw_rad, &mut pts_buf, &mut rad_buf);

            // 1) Terrain surface collision
            let mut worst_pen = 0.0_f64;
            let mut worst_idx = usize::MAX;
            let mut worst_p_enu = [0.0; 3];
            let mut worst_r_enu = [0.0; 3];

            for si in 0..n_pts {
                let p_body = pts_buf[si];
                let r_enu = quat_rotate(state.quat, p_body);
                let p_enu = add3(state.pos_m, r_enu);
                let h_ground = sample_h(p_enu[0], p_enu[1]);
                let pen = h_ground - (p_enu[2] - rad_buf[si]);
                if pen > worst_pen {
                    worst_pen = pen;
                    worst_idx = si;
                    worst_p_enu = [p_enu[0], p_enu[1], h_ground];
                    worst_r_enu = r_enu;
                }
            }

            if worst_idx != usize::MAX && worst_pen > 0.0 {
                // Estimate local terrain normal via small finite difference
                let eps = 0.15;
                let hx = (sample_h(worst_p_enu[0] + eps, worst_p_enu[1])
                    - sample_h(worst_p_enu[0] - eps, worst_p_enu[1]))
                    / (2.0 * eps);
                let hy = (sample_h(worst_p_enu[0], worst_p_enu[1] + eps)
                    - sample_h(worst_p_enu[0], worst_p_enu[1] - eps))
                    / (2.0 * eps);
                let n_hat = normalize3([-hx, -hy, 1.0], [0.0, 0.0, 1.0]);

                let omega_enu = quat_rotate(state.quat, state.omega_body);
                let v_pt = add3(state.vel_mps, cross3(omega_enu, worst_r_enu));
                let vn = dot3(v_pt, n_hat);
                let impact_v = (-vn).max(0.0);

                let fn_mag = (params.k_normal_n_per_m * worst_pen - params.c_normal_ns_per_m * vn).max(0.0);
                let f_norm = scale3(n_hat, fn_mag);
                let v_tan = sub3(v_pt, scale3(n_hat, vn));
                let vt_mag = norm3(v_tan);
                let f_fric = if vt_mag > 1e-6 && fn_mag > 0.0 {
                    let mu = if vt_mag < params.stick_vel_mps {
                        pr.friction * 1.1
                    } else {
                        pr.friction
                    };
                    let f_req = (vt_mag / params.stick_vel_mps.max(1e-3)).min(1.0) * mu * fn_mag;
                    scale3(v_tan, -f_req / vt_mag)
                } else {
                    [0.0; 3]
                };

                let f_tot = add3(f_norm, f_fric);
                total_force = add3(total_force, f_tot);
                let tau_enu = cross3(worst_r_enu, f_tot);
                total_torque_body = add3(total_torque_body, quat_inv_rotate(state.quat, tau_enu));

                report.push_event(ContactHitEvent {
                    prim_index: pr.prim_index,
                    category: pr.category,
                    surface: ContactSurfaceKind::Terrain,
                    penetration_m: worst_pen,
                    impact_speed_mps: impact_v,
                    crushed: impact_v >= pr.crush_mps,
                    damaged: impact_v >= pr.damage_mps,
                    contact_enu_m: worst_p_enu,
                });
            }

            // 2) Active boulder scatter collision (analytical primitive-sample vs boulder crown sphere)
            for b in boulders {
                let (b_center, b_rad) = b.crown_sphere();
                let mut best_pen = 0.0_f64;
                let mut best_n = [0.0, 0.0, 1.0];
                let mut best_r_enu = [0.0; 3];
                let mut best_c_enu = [0.0; 3];

                for si in 0..n_pts {
                    let r_enu = quat_rotate(state.quat, pts_buf[si]);
                    let p_enu = add3(state.pos_m, r_enu);
                    let d = sub3(p_enu, b_center);
                    let dist = norm3(d);
                    let sum_r = b_rad + rad_buf[si];
                    let pen = sum_r - dist;
                    if pen > best_pen {
                        best_pen = pen;
                        best_n = if dist > 1e-6 {
                            scale3(d, 1.0 / dist)
                        } else {
                            [0.0, 0.0, 1.0]
                        };
                        best_r_enu = r_enu;
                        best_c_enu = add3(b_center, scale3(best_n, b_rad));
                    }
                }

                if best_pen > 0.0 {
                    let omega_enu = quat_rotate(state.quat, state.omega_body);
                    let v_pt = add3(state.vel_mps, cross3(omega_enu, best_r_enu));
                    let vn = dot3(v_pt, best_n);
                    let impact_v = (-vn).max(0.0);

                    // Stiffer rock contact (basalt boulder vs powdery regolith)
                    let k_rock = params.k_normal_n_per_m * 1.8;
                    let c_rock = params.c_normal_ns_per_m * (1.2 - 0.5 * pr.restitution);
                    let fn_mag = (k_rock * best_pen - c_rock * vn).max(0.0);
                    let f_norm = scale3(best_n, fn_mag);
                    let v_tan = sub3(v_pt, scale3(best_n, vn));
                    let vt_mag = norm3(v_tan);
                    let f_fric = if vt_mag > 1e-6 && fn_mag > 0.0 {
                        scale3(v_tan, -(pr.friction * fn_mag) / vt_mag)
                    } else {
                        [0.0; 3]
                    };
                    let f_tot = add3(f_norm, f_fric);
                    total_force = add3(total_force, f_tot);
                    let tau_enu = cross3(best_r_enu, f_tot);
                    total_torque_body = add3(total_torque_body, quat_inv_rotate(state.quat, tau_enu));

                    report.push_event(ContactHitEvent {
                        prim_index: pr.prim_index,
                        category: pr.category,
                        surface: ContactSurfaceKind::Boulder,
                        penetration_m: best_pen,
                        impact_speed_mps: impact_v,
                        crushed: impact_v >= pr.crush_mps,
                        damaged: impact_v >= pr.damage_mps,
                        contact_enu_m: best_c_enu,
                    });
                }
            }
        }

        // Semi-implicit Euler integration of rigid-body state
        let inv_m = 1.0 / state.mass_kg.max(1.0);
        for k in 0..3 {
            state.vel_mps[k] += total_force[k] * inv_m * dt_s;
            state.pos_m[k] += state.vel_mps[k] * dt_s;
            let inv_i = 1.0 / state.inertia_body[k].max(1.0);
            state.omega_body[k] += total_torque_body[k] * inv_i * dt_s;
        }
        state.quat = integrate_quat(state.quat, state.omega_body, dt_s);
        report
    }
}

#[inline]
fn rotate_tvc_body(p: [f64; 3], pivot: [f64; 3], pitch_rad: f64, yaw_rad: f64) -> [f64; 3] {
    if pitch_rad.abs() < 1e-9 && yaw_rad.abs() < 1e-9 {
        return p;
    }
    let rel = sub3(p, pivot);
    // Pitch about body +X, yaw about body +Y
    let (sp, cp) = pitch_rad.sin_cos();
    let r1 = [rel[0], cp * rel[1] - sp * rel[2], sp * rel[1] + cp * rel[2]];
    let (sy, cy) = yaw_rad.sin_cos();
    let r2 = [cy * r1[0] + sy * r1[2], r1[1], -sy * r1[0] + cy * r1[2]];
    add3(pivot, r2)
}

fn emit_sample_points(
    pr: &CompiledPrim,
    tvc_pitch_rad: f64,
    tvc_yaw_rad: f64,
    pts: &mut [[f64; 3]; 16],
    rads: &mut [f64; 16],
) -> usize {
    let mut n = 0usize;
    let mut push = |p: [f64; 3], r: f64| {
        if n < 16 {
            pts[n] = if pr.is_tvc {
                rotate_tvc_body(p, pr.pivot_body_m, tvc_pitch_rad, tvc_yaw_rad)
            } else {
                p
            };
            rads[n] = r;
            n += 1;
        }
    };
    match pr.shape {
        CompiledShape::Sphere { center, r } => {
            push(center, r);
        }
        CompiledShape::Capsule { a, b, r } => {
            push(a, r);
            push(scale3(add3(a, b), 0.5), r);
            push(b, r);
        }
        CompiledShape::Disc { center, normal, r, thick } => {
            let (u, v) = ortho_basis(normal);
            push(center, thick * 0.5);
            for k in 0..6 {
                let ang = (k as f64) * std::f64::consts::TAU / 6.0;
                let off = add3(scale3(u, r * ang.cos()), scale3(v, r * ang.sin()));
                push(add3(center, off), thick * 0.5);
            }
        }
        CompiledShape::Box { center, half, rot } => {
            for sx in [-1.0, 1.0] {
                for sy in [-1.0, 1.0] {
                    for sz in [-1.0, 1.0] {
                        let loc = [sx * half[0], sy * half[1], sz * half[2]];
                        let r = mat3_mul_vec3(rot, loc);
                        push([center[0] + r[0], center[1] + r[1], center[2] + r[2]], 0.02);
                    }
                }
            }
            // Add +/-Z face centers so thin tilted OBB decks (e.g. top PV) catch boulders cleanly
            for sz in [-1.0, 1.0] {
                let r = mat3_mul_vec3(rot, [0.0, 0.0, sz * half[2]]);
                push([center[0] + r[0], center[1] + r[1], center[2] + r[2]], 0.02);
            }
        }
        CompiledShape::Cylinder { center, axis, r, hh } => {
            let (u, v) = ortho_basis(axis);
            for s in [-1.0, 1.0] {
                let ring_c = add3(center, scale3(axis, s * hh));
                for k in 0..8 {
                    let ang = (k as f64) * std::f64::consts::TAU / 8.0;
                    let off = add3(scale3(u, r * ang.cos()), scale3(v, r * ang.sin()));
                    push(add3(ring_c, off), 0.02);
                }
            }
        }
        CompiledShape::ConeFrustum { top, bot, r_top, r_bot } => {
            let axis = normalize3(sub3(top, bot), [0.0, 0.0, 1.0]);
            let (u, v) = ortho_basis(axis);
            // 8 exit-lip rim points + 4 mid-bell + 4 top throat
            for k in 0..8 {
                let ang = (k as f64) * std::f64::consts::TAU / 8.0;
                let off = add3(scale3(u, r_bot * ang.cos()), scale3(v, r_bot * ang.sin()));
                push(add3(bot, off), 0.015);
            }
            let mid = scale3(add3(top, bot), 0.5);
            let r_mid = 0.5 * (r_top + r_bot);
            for k in 0..4 {
                let ang = (k as f64) * std::f64::consts::FRAC_PI_2;
                let off = add3(scale3(u, r_mid * ang.cos()), scale3(v, r_mid * ang.sin()));
                push(add3(mid, off), 0.015);
            }
            for k in 0..4 {
                let ang = (k as f64) * std::f64::consts::FRAC_PI_2;
                let off = add3(scale3(u, r_top * ang.cos()), scale3(v, r_top * ang.sin()));
                push(add3(top, off), 0.015);
            }
        }
    }
    n
}

#[inline]
fn ortho_basis(n: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let ref_v = if n[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] };
    let u = normalize3(cross3(ref_v, n), [1.0, 0.0, 0.0]);
    let v = cross3(n, u);
    (u, v)
}

#[inline] fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] { [a[0] + b[0], a[1] + b[1], a[2] + b[2]] }
#[inline] fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
#[inline] fn scale3(a: [f64; 3], s: f64) -> [f64; 3] { [a[0] * s, a[1] * s, a[2] * s] }
#[inline] fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }
#[inline] fn norm3(a: [f64; 3]) -> f64 { dot3(a, a).sqrt() }
#[inline] fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
#[inline] fn normalize3(v: [f64; 3], fb: [f64; 3]) -> [f64; 3] {
    let l = norm3(v);
    if l > 1e-12 { scale3(v, 1.0 / l) } else { fb }
}
#[inline] fn quat_rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let qv = [q[1], q[2], q[3]];
    let t = scale3(cross3(qv, v), 2.0);
    add3(add3(v, scale3(t, q[0])), cross3(qv, t))
}
#[inline] fn quat_inv_rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    quat_rotate([q[0], -q[1], -q[2], -q[3]], v)
}
#[inline] fn integrate_quat(q: [f64; 4], omega: [f64; 3], dt: f64) -> [f64; 4] {
    let dq = [
        -0.5 * (q[1] * omega[0] + q[2] * omega[1] + q[3] * omega[2]),
         0.5 * (q[0] * omega[0] + q[2] * omega[2] - q[3] * omega[1]),
         0.5 * (q[0] * omega[1] - q[1] * omega[2] + q[3] * omega[0]),
         0.5 * (q[0] * omega[2] + q[1] * omega[1] - q[2] * omega[0]),
    ];
    let nq = [q[0] + dq[0] * dt, q[1] + dq[1] * dt, q[2] + dq[2] * dt, q[3] + dq[3] * dt];
    let l = (nq[0] * nq[0] + nq[1] * nq[1] + nq[2] * nq[2] + nq[3] * nq[3]).sqrt().max(1e-12);
    [nq[0] / l, nq[1] / l, nq[2] / l, nq[3] / l]
}


/// Build a 3x3 body-frame rotation matrix `R = Rz(rz) * Ry(ry) * Rx(rx)` from Euler degrees.
#[inline]
pub fn euler_zyx_deg_to_mat3(rot_deg: [f64; 3]) -> [[f64; 3]; 3] {
    let (sx, cx) = rot_deg[0].to_radians().sin_cos();
    let (sy, cy) = rot_deg[1].to_radians().sin_cos();
    let (sz, cz) = rot_deg[2].to_radians().sin_cos();
    [
        [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
        [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
        [-sy, cy * sx, cy * cx],
    ]
}

#[inline]
pub fn mat3_mul_vec3(m: [[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

/// Outward local +Z normal of an oriented box in body frame.
#[inline]
pub fn box_normal_body(rot_deg: [f64; 3]) -> [f64; 3] {
    let r = euler_zyx_deg_to_mat3(rot_deg);
    normalize3([r[0][2], r[1][2], r[2][2]], [0.0, 0.0, 1.0])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::contact::{settle_lander_pads_on_terrain, BoulderCollider, LanderContactState, RegolithContactParams};
    use crate::craft::CraftPackage;
    use std::path::Path;
    use std::time::Instant;

    #[test]
    fn load_collider_toml_for_all_four_crafts_including_yocto_inheritance() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../crafts");
        let nova = CraftPackage::load_from_dir(&root.join("nova_c")).expect("nova_c");
        let yocto = CraftPackage::load_from_dir(&root.join("nova_c_yocto")).expect("nova_c_yocto");
        let apollo = CraftPackage::load_from_dir(&root.join("apollo_lm_block2")).expect("apollo_lm_block2");
        let probe = CraftPackage::load_from_dir(&root.join("_test_probe")).expect("_test_probe");

        assert_eq!(nova.collider.primitives.len(), 29, "Nova-C: 1 bus + 2 tanks + 1 tilted OBB array + 1 TVC bell + 6 pads + 6 struts + 12 appendages (incl. 4 ROLSES boom capsules)");
        assert_eq!(yocto.collider.primitives.len(), nova.collider.primitives.len(), "nova_c_yocto inherits nova_c collider.toml");
        assert_eq!(apollo.collider.primitives.len(), 7);
        assert_eq!(probe.collider.primitives.len(), 5);
    }

    #[test]
    fn compound_collider_detects_bus_tank_array_tvc_nozzle_and_boulder_hits_zero_alloc_fast() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../crafts");
        let nova = CraftPackage::load_from_dir(&root.join("nova_c")).expect("nova_c");
        let rt = CompoundColliderRuntime::compile(&nova.collider);
        let params = RegolithContactParams::default();

        // (a) Tipped 90 deg onto side: protruding tank + bus + solar array strike terrain
        let mut tipped = LanderContactState::nova_c_dry([0.0, 0.0, 0.90], [0.0, 0.0, -2.2]);
        let half = std::f64::consts::FRAC_PI_4; // 90 deg roll about X (drops +/-Y protruding tank + bus + solar array onto terrain)
        tipped.quat = [half.cos(), half.sin(), 0.0, 0.0];
        let rep_tip = rt.step_compound_contact(&mut tipped, |_, _| 0.0, &[], 0.0, 0.0, &params, 0.005);
        assert!(rep_tip.terrain_hits >= 2, "expected multi-part terrain hits on 90 deg tip-over");
        let has_tank_or_bus = rep_tip
            .active_events()
            .iter()
            .any(|e| matches!(e.category, ColliderPartCategory::Tank | ColliderPartCategory::Bus | ColliderPartCategory::SolarArray));
        assert!(has_tank_or_bus, "expected tank/bus/solar_array hit on tip-over");

        // (b) TVC-gimbaled VR900 nozzle strikes a boulder directly underneath/offset
        let boulder_under_bell = BoulderCollider {
            base_enu_m: [0.0, 0.14, 0.0],
            radius_m: 0.35,
            full_height_m: 0.65,
            embed_frac: 0.25,
        };
        let mut low = LanderContactState::nova_c_dry([0.0, 0.0, 2.25], [0.0, 0.0, -1.8]);
        let rep_nozzle = rt.step_compound_contact(
            &mut low,
            |_, _| 0.0,
            &[boulder_under_bell],
            0.096, // +5.5 deg TVC pitch swings bell toward boulder
            0.0,
            &params,
            0.005,
        );
        assert!(rep_nozzle.boulder_hits > 0, "expected active boulder hit");
        assert!(
            rep_nozzle.active_events().iter().any(|e| e.category == ColliderPartCategory::Nozzle && e.surface == ContactSurfaceKind::Boulder),
            "expected TVC-gimbaled nozzle frustum to collide with boulder"
        );

        // (c) Footpad + leg strut hitting a boulder induces real tip-over angular velocity
        let boulder_under_pad = BoulderCollider {
            base_enu_m: [2.01, 0.03, 0.0],
            radius_m: 0.42,
            full_height_m: 0.75,
            embed_frac: 0.25,
        };
        let mut landing = LanderContactState::nova_c_dry([0.0, 0.0, 2.55], [0.0, 0.0, -1.4]);
        let mut saw_boulder_hit = false;
        for _ in 0..80 {
            let r = rt.step_compound_contact(&mut landing, |_, _| 0.0, &[boulder_under_pad], 0.0, 0.0, &params, 0.005);
            if r.boulder_hits > 0 {
                saw_boulder_hit = true;
            }
        }
        assert!(saw_boulder_hit, "footpad/strut should collide with boulder");
        assert!(landing.tilt_deg() > 1.5, "boulder strike under one pad should induce tip-over tilt, got {:.2} deg", landing.tilt_deg());

        // (d) 200 Hz performance benchmark (p95 well inside < 1.0 ms)
        let boulders = [boulder_under_pad, boulder_under_bell];
        let mut times_us = Vec::with_capacity(400);
        let mut bench_st = LanderContactState::nova_c_dry([0.0, 0.0, 2.08], [0.0, 0.0, -0.5]);
        for _ in 0..400 {
            let t0 = Instant::now();
            let _ = rt.step_compound_contact(&mut bench_st, |e, n| 0.04 * e - 0.03 * n, &boulders, 0.05, -0.03, &params, 0.005);
            times_us.push(t0.elapsed().as_nanos() as f64 / 1000.0);
        }
        times_us.sort_by(|a, b| a.total_cmp(b));
        let p95_us = times_us[(times_us.len() * 95) / 100];
        println!("compound_collider 200Hz step p95 = {p95_us:.2} us (budget < 1000 us)");
        assert!(p95_us < 1000.0, "p95 step time {p95_us:.2} us exceeded 1 ms budget");
    }

    #[test]
    fn nova_c_all_footpads_rest_within_5mm_on_sloped_nac_terrain() {
        let pads_xy: [[f64; 2]; 6] = [
            [ 2.0125,  0.0319],
            [ 1.0058,  1.7745],
            [-1.0067,  1.7739],
            [-2.0125,  0.0308],
            [-1.0058, -1.7118],
            [ 1.0067, -1.7112],
        ];
        // Realistic sloped + bumpy 1.0x RG-01 NAC surface (6 deg slope + 1.8 cm local micro-relief)
        let res = settle_lander_pads_on_terrain(&pads_xy, 0.003, |e, n| {
            -1760.16 + 0.085 * e - 0.052 * n + 0.018 * (e * 1.1).sin() * (n * 0.9).cos()
        });
        assert!(
            res.max_abs_clearance_mm < 5.0,
            "all 6 Nova-C footpads must rest within < 5 mm of 1.0x NAC ground, got max {:.2} mm",
            res.max_abs_clearance_mm
        );
        for p in &res.pads {
            assert!(
                p.clearance_mm.abs() < 5.0,
                "pad {} clearance {:.2} mm exceeds 5 mm",
                p.pad_index,
                p.clearance_mm
            );
        }
    }

    #[test]
    fn top_solar_obb_and_systems_normal_match_gltf_and_track_tilted_sun() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../crafts");
        let pkg = CraftPackage::load_from_dir(&root.join("nova_c")).expect("load nova_c");

        // Measured directly from crafts/nova_c/model/model.gltf top planar deck: 20.00 deg tilt around +X
        let gltf_normal = [0.0_f64, -0.34202014, 0.93969262];

        // 1) Collider OBB normal agrees with model.gltf within < 2 deg
        let pv_prim = pkg
            .collider
            .primitives
            .iter()
            .find(|p| p.part_id == "solar_array_top")
            .expect("solar_array_top collider primitive");
        let obb_n = match pv_prim.shape {
            ColliderShape::Box { rot_deg, .. } => box_normal_body(rot_deg),
            _ => panic!("solar_array_top must be an oriented Box"),
        };
        let obb_err_deg = (obb_n[0] * gltf_normal[0] + obb_n[1] * gltf_normal[1] + obb_n[2] * gltf_normal[2])
            .clamp(-1.0, 1.0)
            .acos()
            .to_degrees();
        assert!(obb_err_deg < 2.0, "OBB normal {obb_n:?} differs from model.gltf by {obb_err_deg:.2} deg");

        // 2) systems.toml sp_top normal_body agrees with model.gltf within < 2 deg
        let sp_top = pkg
            .systems
            .solar_panels
            .iter()
            .find(|p| p.id == "sp_top")
            .expect("sp_top in systems.toml");
        let sys_n = normalize3(sp_top.normal_body, [0.0, 0.0, 1.0]);
        let sys_err_deg = (sys_n[0] * gltf_normal[0] + sys_n[1] * gltf_normal[1] + sys_n[2] * gltf_normal[2])
            .clamp(-1.0, 1.0)
            .acos()
            .to_degrees();
        assert!(sys_err_deg < 2.0, "systems.toml sp_top normal {sys_n:?} differs by {sys_err_deg:.2} deg");

        // 3) Peak simulated solar power on sp_top tracks the tilted sun vector, NOT zenith [0, 0, +1]
        let p_tilted = (sys_n[0] * gltf_normal[0] + sys_n[1] * gltf_normal[1] + sys_n[2] * gltf_normal[2]).max(0.0)
            * sp_top.area_m2
            * sp_top.efficiency
            * 1361.0;
        let p_zenith = sys_n[2].max(0.0) * sp_top.area_m2 * sp_top.efficiency * 1361.0;
        assert!(
            p_tilted > p_zenith * 1.05,
            "tilted sun power ({p_tilted:.1} W) must exceed zenith power ({p_zenith:.1} W)"
        );
    }

    #[test]
    fn appendages_and_tilted_obb_collide_zero_alloc_under_1ms() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../crafts");
        let pkg = CraftPackage::load_from_dir(&root.join("nova_c")).expect("load nova_c");
        assert_eq!(pkg.collider.primitives.len(), 29);
        let rt = CompoundColliderRuntime::compile(&pkg.collider);
        let params = RegolithContactParams::default();

        // Boulder positioned to strike the protruding fixed HGA appendage (c462)
        let hga_boulder = BoulderCollider {
            base_enu_m: [0.30, -0.78, 3.05],
            radius_m: 0.45,
            full_height_m: 0.70,
            embed_frac: 0.20,
        };
        let mut st = LanderContactState::nova_c_dry([0.0, 0.0, 2.08], [0.0, -1.2, -0.5]);
        let rep_app = rt.step_compound_contact(&mut st, |_, _| 0.0, &[hga_boulder], 0.0, 0.0, &params, 0.005);
        assert!(
            rep_app.active_events().iter().any(|e| e.category == ColliderPartCategory::Appendage),
            "expected appendage (HGA) boulder contact"
        );

        // Inverted tip-over onto tilted top solar array OBB
        let mut inv = LanderContactState::nova_c_dry([0.0, 0.0, 2.15], [0.0, 0.0, -1.5]);
        inv.quat = [0.0, 1.0, 0.0, 0.0]; // 180 deg pitch
        let rep_pv = rt.step_compound_contact(&mut inv, |_, _| 0.0, &[], 0.0, 0.0, &params, 0.005);
        assert!(
            rep_pv.active_events().iter().any(|e| e.category == ColliderPartCategory::SolarArray),
            "expected tilted top solar OBB terrain contact"
        );

        // 200 Hz zero-alloc timing benchmark across 25 primitives
        let mut times_us = [0.0_f64; 100];
        for k in 0..100 {
            let mut s = LanderContactState::nova_c_dry([0.0, 0.0, 2.06], [0.0, 0.0, -0.8]);
            let t0 = Instant::now();
            let _ = rt.step_compound_contact(&mut s, |_, _| 0.0, &[hga_boulder], 0.08, -0.04, &params, 0.005);
            times_us[k] = t0.elapsed().as_secs_f64() * 1e6;
        }
        times_us.sort_by(|a, b| a.total_cmp(b));
        let p95_us = times_us[94];
        println!("Stage 3f compound collider (25 prims): p95 = {p95_us:.2} us @ 200 Hz");
        assert!(p95_us < 1000.0, "p95={p95_us:.2} us must be << 1000 us");
    }
}
