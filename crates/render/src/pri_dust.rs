//! Phase 4A Vacuum Lunar Plume-Regolith Interaction (PSI) & RCS Gas Exhaust Jets.
//!
//! Strictly physically grounded for lunar vacuum:
//! - NO billowing Earth smoke clouds or self-lit grey fog washing out footpads.
//! - Low-angle radial ballistic dust sheet & streaks racing nearly tangentially in a 360°
//!   annulus, curving down under lunar gravity (1.6242 m/s²), shaded strictly by `sun_dir`
//!   with analytic lander-body shadow occlusion (bright sunlit arcs, dark in lander shadow).
//! - Subtle coarse grit / pebble ejecta along ballistic arcs + radial surface-impingement
//!   disturbance ring expanding as HAT -> 0.
//! - Crisp, narrow, diverging translucent icy-white/pale-cyan RCS vacuum gas jets
//!   (~0.6–1.4 m visible close up, clearly legible against black sky, faint against sunlit
//!   ground, zero smoke curls), plus minor dust kicks if a downward-angled jet fires within ~5 m.
//! - Strictly gated off in `llo` / orbital views and at HAT > 50 m (unless RCS jets fire).

use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec3};
use wgpu::util::DeviceExt;

use crate::mesh::GpuMesh;
use crate::mesh::Vertex;

/// Maximum height above terrain (m) where lunar PSI dust activates (scales strongly below 15–20 m).
pub const PRI_MAX_HAT_M: f32 = 50.0;
/// Minimum throttle required to sustain active plume impingement.
pub const PRI_MIN_THROTTLE: f32 = 0.05;
/// Lunar surface gravity (m/s²).
pub const LUNAR_G_MPS2: f32 = 1.6242;

/// One active RCS vacuum gas jet in camera-relative world space.
#[derive(Clone, Copy, Debug)]
pub struct RcsJetVisual {
    /// Thruster nozzle position in camera-relative world space (m).
    pub origin_cam: Vec3,
    /// Unit exhaust jet direction in world space (m).
    pub dir_world: Vec3,
    /// Jet intensity [0, 1].
    pub intensity: f32,
}

/// One active cryogenic PRV boiloff vent wisp in camera-relative world space.
#[derive(Clone, Copy, Debug)]
pub struct PrvVentVisual {
    /// Vent port position in camera-relative world space (m).
    pub origin_cam: Vec3,
    /// Unit vent direction in world space.
    pub dir_world: Vec3,
    /// Vent intensity [0, 1].
    pub intensity: f32,
}

/// Exterior spacecraft status beacon dimmed by main EPS bus power level.
#[derive(Clone, Copy, Debug)]
pub struct BeaconVisual {
    /// Beacon position in camera-relative world space (m).
    pub origin_cam: Vec3,
    /// EPS bus power multiplier [0, 1] (0.0 = blackout / extinguished).
    pub power_level: f32,
}

/// GPU-instanced ballistic vacuum impact ejecta curtain (1,500–4,000 grains/clods),
/// sub-150 ms kinetic flash, and brief translucent methalox vapor flash (zero Earth fireball).
#[derive(Clone, Debug)]
pub struct CrashEjectaVisual {
    pub anchor_cam: Vec3,
    pub up_world: Vec3,
    pub vel_dir_world: Vec3,
    pub elapsed_s: f32,
    pub energy_kj: f32,
    pub deflagration_yield: f32,
    pub crater_radius_m: f32,
    pub asymmetry: f32,
    pub particle_budget: u32,
}

/// Per-frame physical state driving lunar PSI dust, far-field vacuum plume, RCS jets, PRV vents, beacons, and crash ejecta.
#[derive(Clone, Debug)]
pub struct PriDustState {
    pub hat_m: f32,
    pub throttle: f32,
    pub thrust_n: f32,
    /// Gimbaled nozzle exit center in camera-relative world space (m).
    pub nozzle_origin_cam: Vec3,
    /// Gimbaled unit exhaust direction in world space (pointing downstream).
    pub thrust_dir_world: Vec3,
    /// Raycasted terrain impingement point along the gimbaled thrust axis (camera-relative, m).
    pub hit_point_cam: Vec3,
    /// Local terrain unit surface normal at `hit_point_cam`.
    pub hit_normal: Vec3,
    /// Unit sun direction in world space.
    pub sun_dir: Vec3,
    pub exposure: f32,
    pub ambient: f32,
    /// Seconds elapsed since MECO / CUTOFF (0.0 while thrusting).
    pub time_since_cutoff_s: f32,
    /// Total footpad contact load (N).
    pub pad_contact_load_n: f32,
    /// Simulation clock (s) for ballistic streak advection & subtle high-freq plume flicker.
    pub sim_time_s: f32,
    /// Camera-relative lander footpad-plane origin (for analytic lander shadow on dust).
    pub lander_origin_cam: Vec3,
    /// Unit lander body +up vector in world space.
    pub lander_up: Vec3,
    /// Active RCS gas jets (0..=16).
    pub rcs_jets: Vec<RcsJetVisual>,
    /// Active cryogenic PRV boiloff vapor vents (0..=2).
    pub prv_vents: Vec<PrvVentVisual>,
    /// Exterior status beacons dimmed by EPS bus power (0..=2).
    pub beacons: Vec<BeaconVisual>,
    /// Optional ballistic vacuum crash ejecta curtain + sub-150 ms kinetic/vapor flash.
    pub crash_ejecta: Option<CrashEjectaVisual>,
}

impl PriDustState {
    /// Active PSI dust drive in [0, 1]. Zero above 50 m or after cutoff ballistic drain.
    /// Scales strongly below 15–20 m down to CUTOFF.
    pub fn active_drive(&self) -> f32 {
        if !self.hat_m.is_finite() || self.hat_m >= PRI_MAX_HAT_M {
            return 0.0;
        }
        let h = self.hat_m.max(0.0);
        // Gentle onset 50 -> 20 m, strong ramp 20 -> 0 m.
        let far_t = ((PRI_MAX_HAT_M - h) / (PRI_MAX_HAT_M - 18.0)).clamp(0.0, 1.0);
        let near_t = ((20.0 - h) / 20.0).clamp(0.0, 1.0);
        let alt_factor = 0.12 * far_t * far_t + 0.88 * near_t.powf(1.35);

        if self.throttle >= PRI_MIN_THROTTLE {
            (self.throttle.clamp(0.0, 1.0) * alt_factor).clamp(0.0, 1.0)
        } else if self.time_since_cutoff_s > 0.0 && self.time_since_cutoff_s < 2.2 {
            // Vacuum ballistic drain: particles clear out cleanly within ~2 s (zero lingering smoke).
            let decay = (-self.time_since_cutoff_s * 3.1).exp();
            let post_drive = 0.55 * alt_factor * decay;
            if post_drive < 0.004 { 0.0 } else { post_drive }
        } else {
            0.0
        }
    }

    /// Subtle ground impingement glow intensity [0, 1] directly under the nozzle.
    pub fn ground_glow_intensity(&self) -> f32 {
        if self.throttle < PRI_MIN_THROTTLE || self.hat_m >= 18.0 {
            return 0.0;
        }
        let h = self.hat_m.max(0.15);
        let inv = (2.6 / (h + 1.4)).powf(1.6).clamp(0.0, 1.0);
        (self.throttle.clamp(0.0, 1.0) * inv * 0.12).clamp(0.0, 0.12)
    }

    /// Dynamic impingement scour pressure factor [0, 1].
    pub fn scour_pressure(&self) -> f32 {
        if self.throttle < PRI_MIN_THROTTLE || self.hat_m >= 28.0 {
            return 0.0;
        }
        let h = self.hat_m.max(0.2);
        let alt = ((28.0 - h) / 28.0).clamp(0.0, 1.0).powf(1.8);
        (self.throttle.clamp(0.0, 1.0) * alt).clamp(0.0, 1.0)
    }

    /// Normalized footpad contact load factor [0, 1].
    pub fn footpad_load_factor(&self) -> f32 {
        (self.pad_contact_load_n / 6000.0).clamp(0.0, 1.0)
    }
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct PriInstance {
    /// World camera-relative center (xyz) + base half-width radius (w).
    pub pos_radius: [f32; 4],
    /// Outward radial/plume/jet direction (unit xyz) + length aspect ratio (w).
    pub dir_aspect: [f32; 4],
    /// x = opacity, y = sun_lit_factor (incl. lander shadow), z = kind, w = radial_t.
    /// kind:
    ///   0.0 = ballistic radial vacuum dust sheet / low-angle streak
    ///   1.0 = coarse grit / pebble ballistic ejecta
    ///   2.0 = tenuous far-field vacuum plume expansion slice (strictly downstream of lip)
    ///   3.0 = radial surface-impingement disturbance ring card
    ///   4.0 = crisp narrow diverging RCS vacuum gas jet
    ///   5.0 = faint backlit vacuum PRV boiloff vapor wisp
    ///   6.0 = dimmable exterior navigation/status beacon (EPS bus power)
    pub params: [f32; 4],
}

impl PriInstance {
    pub fn layout() -> wgpu::VertexBufferLayout<'static> {
        wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<Self>() as u64,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &[
                wgpu::VertexAttribute {
                    offset: 0,
                    shader_location: 3,
                    format: wgpu::VertexFormat::Float32x4,
                },
                wgpu::VertexAttribute {
                    offset: 16,
                    shader_location: 4,
                    format: wgpu::VertexFormat::Float32x4,
                },
                wgpu::VertexAttribute {
                    offset: 32,
                    shader_location: 5,
                    format: wgpu::VertexFormat::Float32x4,
                },
            ],
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct PriUniforms {
    view_proj: [[f32; 4]; 4],
    sun_dir: [f32; 4],
    up_dir: [f32; 4],
    /// x = exposure, y = ambient, z = glow_intensity, w = hat_m
    params: [f32; 4],
}

fn hash_u32(mut x: u32) -> f32 {
    x ^= x >> 16;
    x = x.wrapping_mul(0x7feb_352d);
    x ^= x >> 15;
    x = x.wrapping_mul(0x846c_a68b);
    x ^= x >> 16;
    (x & 0x00ff_ffff) as f32 / 16_777_216.0
}

fn tangent_basis(n: Vec3) -> (Vec3, Vec3) {
    let ref_v = if n.y.abs() > 0.9 { Vec3::X } else { Vec3::Y };
    let t1 = ref_v.cross(n).normalize();
    let t2 = n.cross(t1).normalize();
    (t1, t2)
}

/// Analytic lander-body shadow occlusion test along `sun_dir`.
/// Returns a light visibility multiplier in [0.06, 1.0]: dark in lander shadow, bright in sun.
fn lander_shadow_visibility(p_cam: Vec3, state: &PriDustState) -> f32 {
    let sun = state.sun_dir.normalize_or_zero();
    if sun.length_squared() < 0.5 {
        return 1.0;
    }
    let up = state.lander_up.normalize_or_zero();
    // Approximate lander core + solar bus cylinder: height 0.55..4.15 m above sole, radius 1.18 m.
    let cyl_c = state.lander_origin_cam + up * 2.25;
    let rel = cyl_c - p_cam;
    let t_along = rel.dot(sun);
    if t_along <= 0.1 {
        return 1.0; // point is sunward of lander
    }
    let closest = p_cam + sun * t_along;
    let d_vec = closest - cyl_c;
    let h_off = d_vec.dot(up).abs();
    let r_off = (d_vec - up * d_vec.dot(up)).length();
    if h_off < 1.95 && r_off < 1.25 {
        let edge_r = ((1.25 - r_off) / 0.35).clamp(0.0, 1.0);
        let edge_h = ((1.95 - h_off) / 0.40).clamp(0.0, 1.0);
        let occ = edge_r * edge_h;
        1.0 - 0.92 * occ
    } else {
        1.0
    }
}

/// Build all Phase 4A/5 GPU-instanced propulsion, PSI, cryo PRV vent & status beacon cards:
/// 1. Tenuous far-field Prandtl-Meyer vacuum plume expansion (strictly downstream of CAD exit lip).
/// 2. Low-angle 360° radial ballistic lunar dust sheet & streaks curving under 1.6242 m/s².
/// 3. Coarse grit / pebble ballistic ejecta arcs.
/// 4. Expanding radial surface-impingement disturbance ring as HAT -> 0.
/// 5. Crisp, narrow, diverging icy-white/pale-cyan RCS vacuum gas jets + low-HAT dust kicks.
/// 6. Faint backlit cryogenic PRV boiloff vapor wisps.
/// 7. Dimmable exterior navigation/status beacon coupled to EPS bus power.
pub fn build_pri_instances(state: &PriDustState) -> Vec<PriInstance> {
    let drive = state.active_drive();
    let has_plume = state.throttle >= PRI_MIN_THROTTLE;
    let has_rcs = !state.rcs_jets.is_empty();
    let has_prv = state.prv_vents.iter().any(|v| v.intensity > 0.01);
    let has_beacon = state.beacons.iter().any(|b| b.power_level > 0.02);
    if drive <= 0.001 && !has_plume && !has_rcs && !has_prv && !has_beacon {
        return Vec::new();
    }

    let mut out = Vec::with_capacity(380);
    let sun = state.sun_dir.normalize_or_zero();
    let n = state.hit_normal.normalize_or_zero();
    let (t1, t2) = tangent_basis(n);
    let t_s = state.sim_time_s;

    // -------------------------------------------------------------------------
    // 1. Tenuous far-field Prandtl-Meyer vacuum plume over-expansion (kind = 2.0)
    // Strictly anchored downstream of the CAD exit lip (s >= 0.14 m, r0 = 0.184 m < 0.204 m)
    // so it NEVER clips the outer bell skirt from any angle.
    // -------------------------------------------------------------------------
    if has_plume && state.hat_m < 50.0 {
        let thr = state.throttle.clamp(0.0, 1.0);
        let axis = state.thrust_dir_world.normalize_or_zero();
        let flicker = 1.0 + 0.045 * (t_s * 265.0).sin() * (t_s * 458.0 + 1.1).cos();
        let max_len = (1.2 + 1.6 * thr).min((state.hat_m + 0.18).max(0.30));
        let slices = 10usize;
        for si in 0..slices {
            let f = (si as f32 + 0.5) / slices as f32;
            let s = 0.14 + f * (max_len - 0.14).max(0.10);
            let r = 0.184 + s * (0.42 + 0.18 * thr) * (0.75 + 0.50 * f);
            let pos = state.nozzle_origin_cam + axis * s;
            let axial_fade = (-f * 3.8).exp() * (1.0 - f).powf(1.6);
            let opacity = (0.022 * thr * axial_fade * flicker).clamp(0.0, 0.032);
            if opacity > 0.002 {
                out.push(PriInstance {
                    pos_radius: [pos.x, pos.y, pos.z, r],
                    dir_aspect: [axis.x, axis.y, axis.z, 0.42 + 0.25 * f],
                    params: [opacity, 1.0, 2.0, f],
                });
            }
        }
    }

    // -------------------------------------------------------------------------
    // 2. Low-angle 360° radial ballistic vacuum dust sheet & streaks (kind = 0.0)
    // Races nearly tangentially (3°..12° elevation), curves down under lunar g = 1.6242 m/s².
    // Shaded strictly by sun_dir + analytic lander-body shadow occlusion.
    // -------------------------------------------------------------------------
    if drive > 0.002 {
        let h = state.hat_m.max(0.15);
        // Inner stagnation clearance expands slightly with altitude, shrinks tight as HAT -> 0.
        let r_inner = (0.65 + 0.14 * h).clamp(0.65, 5.5);
        let r_outer = (9.0 + 18.0 * drive + 0.45 * h).clamp(9.0, 34.0);
        let v_sheet = 14.0 + 22.0 * drive; // ballistic horizontal speed (m/s)
        let n_streaks = 96usize;
        let rings = 2usize;

        for ring in 0..rings {
            for si in 0..n_streaks {
                let seed = (ring as u32) * 1009 + (si as u32) * 37 + 17;
                let h0 = hash_u32(seed);
                let h1 = hash_u32(seed + 11);
                let h2 = hash_u32(seed + 23);

                let az = ((si as f32 + (h0 - 0.5) * 0.72) / n_streaks as f32) * std::f32::consts::TAU;
                let rad_dir = (t1 * az.cos() + t2 * az.sin()).normalize();

                // Continuous ballistic advection outward along rad_dir.
                let phase = (h1 + t_s * (0.45 + 0.35 * drive) + (ring as f32) * 0.47).fract();
                let radial_t = (0.04 + 0.96 * phase).clamp(0.04, 1.0);
                let dist = r_inner + radial_t * (r_outer - r_inner);

                // Ballistic arc: low grazing launch angle (3°..11°), dropping under lunar g = 1.6242 m/s².
                let flight_t = (dist - r_inner).max(0.0) / v_sheet;
                let launch_vy = (0.055 + 0.135 * h2) * v_sheet * (0.55 + 0.45 * drive);
                let y_ballistic = (launch_vy * flight_t - 0.5 * LUNAR_G_MPS2 * flight_t * flight_t)
                    .clamp(0.03, 0.38 + 0.12 * dist.min(12.0));

                let pos = state.hit_point_cam + rad_dir * dist + n * y_ballistic;

                // Strict sun_dir shading + lander-body shadow occlusion.
                let sun_elev = n.dot(sun).max(0.0);
                let fwd_scatter = 0.55 + 0.45 * (0.5 + 0.5 * rad_dir.dot(sun));
                let shadow_vis = lander_shadow_visibility(pos, state);
                let lit_factor = (sun_elev.powf(0.65) * fwd_scatter * shadow_vis).clamp(0.02, 1.0);

                // Phase 4D: broad isotropic-to-radial dust puffs (low aspect 1.15..1.85, varied lift)
                // to eliminate horizontal scanline ripple banding while keeping radial PSI blowout crisp.
                let h3 = hash_u32(seed + 41);
                let half_w = (0.62 + 1.55 * radial_t) * (0.70 + 0.60 * h2);
                let aspect = 1.15 + 0.70 * (1.0 - 0.45 * radial_t) * (0.65 + 0.70 * h3);
                let env = (radial_t / 0.14).min(1.0) * (1.0 - radial_t).powf(1.45);
                let opacity = (drive * env * (0.20 + 0.14 * h0)).clamp(0.0, 0.34);

                if opacity > 0.004 {
                    let vy_now = launch_vy - LUNAR_G_MPS2 * flight_t + (h3 - 0.35) * 2.6;
                    let vel_dir = (rad_dir * v_sheet + n * vy_now).normalize();
                    out.push(PriInstance {
                        pos_radius: [pos.x, pos.y, pos.z, half_w],
                        dir_aspect: [vel_dir.x, vel_dir.y, vel_dir.z, aspect],
                        params: [opacity, lit_factor, 0.0, radial_t],
                    });
                }
            }
        }

        // ---------------------------------------------------------------------
        // 3. Coarse grit / pebble ballistic ejecta (kind = 1.0)
        // ---------------------------------------------------------------------
        let n_grit = 64usize;
        for gi in 0..n_grit {
            let seed = 4099 + (gi as u32) * 53;
            let h0 = hash_u32(seed);
            let h1 = hash_u32(seed + 7);
            let h2 = hash_u32(seed + 19);
            let az = ((gi as f32 + h0) / n_grit as f32) * std::f32::consts::TAU;
            let rad_dir = (t1 * az.cos() + t2 * az.sin()).normalize();

            let phase = (h1 + t_s * (0.75 + 0.45 * drive)).fract();
            let dist = r_inner * 0.85 + phase * (7.5 + 11.0 * drive);
            let v_grit = 9.0 + 13.0 * h2;
            let ft = (dist - r_inner * 0.85).max(0.0) / v_grit;
            let vy0 = (0.14 + 0.24 * h0) * v_grit;
            let y_arc = (vy0 * ft - 0.5 * LUNAR_G_MPS2 * ft * ft).max(0.02);
            let pos = state.hit_point_cam + rad_dir * dist + n * y_arc;

            let sun_elev = n.dot(sun).max(0.0);
            let shadow_vis = lander_shadow_visibility(pos, state);
            let lit_factor = (sun_elev.powf(0.6) * (0.6 + 0.4 * h2) * shadow_vis).clamp(0.02, 1.0);
            let vy_now = vy0 - LUNAR_G_MPS2 * ft;
            let vel_dir = (rad_dir * v_grit + n * vy_now).normalize();

            let radius = 0.055 + 0.095 * h2;
            let aspect = 3.2 + 3.5 * drive;
            let env = (1.0 - phase).powf(1.2);
            let opacity = (drive * env * (0.34 + 0.22 * h1)).clamp(0.0, 0.52);
            if opacity > 0.006 {
                out.push(PriInstance {
                    pos_radius: [pos.x, pos.y, pos.z, radius],
                    dir_aspect: [vel_dir.x, vel_dir.y, vel_dir.z, aspect],
                    params: [opacity, lit_factor, 1.0, phase],
                });
            }
        }

        // ---------------------------------------------------------------------
        // 4. Radial surface-impingement disturbance ring expanding as HAT -> 0 (kind = 3.0)
        // ---------------------------------------------------------------------
        let ring_r = (1.35 + (1.0 - (h / 20.0).clamp(0.0, 1.0)) * 3.4).clamp(1.35, 4.8);
        let n_ring = 32usize;
        for ri in 0..n_ring {
            let az = (ri as f32 / n_ring as f32) * std::f32::consts::TAU;
            let rad_dir = (t1 * az.cos() + t2 * az.sin()).normalize();
            let jitter = 0.90 + 0.20 * hash_u32(7919 + (ri as u32) * 29);
            let pos = state.hit_point_cam + rad_dir * (ring_r * jitter) + n * 0.06;
            let sun_elev = n.dot(sun).max(0.0);
            let shadow_vis = lander_shadow_visibility(pos, state);
            let lit_factor = (sun_elev.powf(0.65) * shadow_vis).clamp(0.02, 1.0);
            let opacity = (drive * 0.24).clamp(0.0, 0.26);
            if opacity > 0.004 {
                out.push(PriInstance {
                    pos_radius: [pos.x, pos.y, pos.z, 0.42 + 0.25 * drive],
                    dir_aspect: [rad_dir.x, rad_dir.y, rad_dir.z, 1.85],
                    params: [opacity, lit_factor, 3.0, 0.15],
                });
            }
        }
    }

    // -------------------------------------------------------------------------
    // 5. Crisp, narrow, diverging icy-white/pale-cyan RCS vacuum gas jets (kind = 4.0)
    // Plus minor dust kick if a downward-angled jet fires within ~5 m of regolith.
    // -------------------------------------------------------------------------
    for (ji, jet) in state.rcs_jets.iter().enumerate() {
        let inten = jet.intensity.clamp(0.0, 1.0);
        if inten <= 0.01 {
            continue;
        }
        let dir = jet.dir_world.normalize_or_zero();
        if dir.length_squared() < 0.5 {
            continue;
        }
        // 3 overlapping narrow diverging slices from 0.04 m to ~1.25 m downstream.
        let jet_len = 0.85 + 0.45 * inten;
        for si in 0..4usize {
            let f = (si as f32 + 0.5) / 4.0;
            let dist = 0.04 + f * jet_len;
            // Narrow 11° diverging vacuum jet: r = 0.028 + dist * 0.19
            let r = 0.028 + dist * 0.19;
            let pos = jet.origin_cam + dir * dist;
            let fade = (-f * 2.2).exp() * (1.0 - f).powf(0.8);
            let opacity = (0.52 * inten * fade).clamp(0.0, 0.58);
            if opacity > 0.004 {
                out.push(PriInstance {
                    pos_radius: [pos.x, pos.y, pos.z, r],
                    dir_aspect: [dir.x, dir.y, dir.z, 2.2 + 0.8 * f],
                    params: [opacity, 1.0, 4.0, f],
                });
            }
        }

        // Minor dust kick if a downward-angled RCS jet fires within ~5 m of regolith.
        let down_dot = -dir.dot(n);
        if down_dot > 0.25 && state.hat_m < 5.0 {
            let t_hit = (state.hit_point_cam - jet.origin_cam).dot(n) / dir.dot(n).min(-0.05);
            if t_hit > 0.2 && t_hit < 8.0 {
                let kick_p = jet.origin_cam + dir * t_hit + n * 0.05;
                let shadow_vis = lander_shadow_visibility(kick_p, state);
                let sun_elev = n.dot(sun).max(0.0);
                let lit_factor = (sun_elev.powf(0.65) * shadow_vis).clamp(0.02, 1.0);
                for ki in 0..4usize {
                    let az = ((ki as f32 + 0.25 * ji as f32) / 4.0) * std::f32::consts::TAU;
                    let rdir = (t1 * az.cos() + t2 * az.sin()).normalize();
                    out.push(PriInstance {
                        pos_radius: [
                            kick_p.x + rdir.x * 0.35,
                            kick_p.y + rdir.y * 0.35,
                            kick_p.z + rdir.z * 0.35,
                            0.22,
                        ],
                        dir_aspect: [rdir.x, rdir.y, rdir.z, 1.8],
                        params: [0.14 * inten * (1.0 - state.hat_m / 5.0), lit_factor, 0.0, 0.35],
                    });
                }
            }
        }
    }

    // -------------------------------------------------------------------------
    // 6. Faint backlit cryogenic PRV boiloff vapor wisps (kind = 5.0)
    // -------------------------------------------------------------------------
    for vent in &state.prv_vents {
        let inten = vent.intensity.clamp(0.0, 1.0);
        if inten <= 0.01 {
            continue;
        }
        let dir = vent.dir_world.normalize_or_zero();
        if dir.length_squared() < 0.5 {
            continue;
        }
        let shadow_vis = lander_shadow_visibility(vent.origin_cam + dir * 0.4, state);
        let back_lit = 0.35 + 0.65 * (0.5 + 0.5 * (-dir.dot(sun)));
        let sun_floor = if state.ambient > 0.002 { 0.25 } else { 0.08 };
        let sun_vis = (back_lit * shadow_vis).max(sun_floor).clamp(0.08, 1.0);
        let len = 1.1 + 1.0 * inten;
        let side = dir.cross(Vec3::Y).normalize_or_zero();
        let side = if side.length_squared() < 0.25 { dir.cross(Vec3::X).normalize_or_zero() } else { side };
        let upv = side.cross(dir).normalize_or_zero();
        // ~28 overlapping jittered micro-wisps: low varying alpha, irregular spacing,
        // so the plume reads as one feathered volume instead of a few circular shells.
        for si in 0..28usize {
            let jitter = ((si as f32) * 1.37 + 0.21).sin() * 0.35;
            let f = ((si as f32 + 0.5 + jitter) / 28.0).clamp(0.02, 0.98);
            let dist = 0.03 + f * len * 0.96;
            let r = 0.055 + dist * 0.28;
            let shimmer = 0.85 + 0.15 * (t_s * 0.7 + si as f32 * 0.41).sin();
            let j1 = ((si as f32) * 2.17 + 0.4).sin() * (0.012 + 0.055 * f);
            let j2 = ((si as f32) * 1.63 + 1.1).cos() * (0.010 + 0.048 * f);
            let pos = vent.origin_cam + dir * dist + side * j1 + upv * j2;
            let fade = (-f * 1.35).exp() * (1.0 - f).powf(0.65);
            let opacity = (0.045 * inten * fade * shimmer).clamp(0.0, 0.07);
            if opacity > 0.004 {
                out.push(PriInstance {
                    pos_radius: [pos.x, pos.y, pos.z, r],
                    dir_aspect: [dir.x, dir.y, dir.z, 1.6 + 0.7 * f],
                    params: [opacity, sun_vis, 5.0, f],
                });
            }
        }
    }

    // -------------------------------------------------------------------------
    // 7. Dimmable exterior status beacon coupled to EPS bus power (kind = 6.0)
    // -------------------------------------------------------------------------
    for b in &state.beacons {
        let p = b.power_level.clamp(0.0, 1.0);
        if p <= 0.02 {
            continue;
        }
        out.push(PriInstance {
            pos_radius: [b.origin_cam.x, b.origin_cam.y, b.origin_cam.z, 0.055 + 0.03 * p],
            dir_aspect: [state.lander_up.x, state.lander_up.y, state.lander_up.z, 1.0],
            params: [0.85 * p, p, 6.0, p],
        });
    }

    // -------------------------------------------------------------------------
    // 8. Phase 8: Vacuum crash kinetic flash (< 160 ms), brief translucent methalox
    //    vapor/frost flash (no Earth fireball), and 1,500–4,000 ballistic ejecta
    //    grains + angular rocky clods along an authentic 35–45° inverted cone.
    // -------------------------------------------------------------------------
    if let Some(ref ce) = state.crash_ejecta {
        let el = ce.elapsed_s.max(0.0);
        let up = ce.up_world.normalize_or(Vec3::Y);
        let fwd_raw = ce.vel_dir_world - up * ce.vel_dir_world.dot(up);
        let fwd = fwd_raw.normalize_or(if up.y.abs() > 0.9 { Vec3::X } else { Vec3::Y });
        let right = up.cross(fwd).normalize_or(Vec3::Z);
        let sun_up = sun.dot(up).max(0.0);
        let lit_base = (0.16 + 0.84 * sun_up).clamp(0.16, 1.0);
        let e_scale = (ce.energy_kj / 800.0).clamp(0.35, 2.2);
        let r_crater = ce.crater_radius_m.clamp(1.6, 8.0);

        // 8a. Sub-150 ms crisp white-yellow kinetic flash (completely gone by 0.16 s).
        if el < 0.16 {
            let f = (1.0 - el / 0.16).powf(1.35);
            let rad = (0.45 + el * 8.5) * e_scale.sqrt().clamp(0.7, 1.4);
            out.push(PriInstance {
                pos_radius: [
                    ce.anchor_cam.x + up.x * 0.32,
                    ce.anchor_cam.y + up.y * 0.32,
                    ce.anchor_cam.z + up.z * 0.32,
                    rad,
                ],
                dir_aspect: [up.x, up.y, up.z, 1.0],
                params: [(0.92 * f).clamp(0.0, 0.92), 1.0, 8.0, 0.0],
            });
        }

        // 8b. Brief translucent vacuum methalox vapor flash ONLY when oxidizer + fuel breached.
        //     Thin translucent amber core fades rapidly into dispersing frost/vapor crystals by ~1.2 s.
        if ce.deflagration_yield > 0.01 && el < 1.25 {
            if el < 0.52 {
                let f = ((1.0 - el / 0.52).powf(1.45) * ce.deflagration_yield).clamp(0.0, 1.0);
                let rad = 0.65 + el * 5.2;
                out.push(PriInstance {
                    pos_radius: [
                        ce.anchor_cam.x + up.x * (0.35 + el * 1.4),
                        ce.anchor_cam.y + up.y * (0.35 + el * 1.4),
                        ce.anchor_cam.z + up.z * (0.35 + el * 1.4),
                        rad,
                    ],
                    dir_aspect: [up.x, up.y, up.z, 1.0],
                    params: [(0.42 * f).clamp(0.0, 0.42), 1.0, 8.0, 0.55],
                });
            }
            // Rapidly expanding vacuum frost/vapor crystal plumes (kind = 5.0 backlit cryo vapor).
            let vf = (1.0 - el / 1.25).clamp(0.0, 1.0) * ce.deflagration_yield;
            if vf > 0.02 {
                for vi in 0..14usize {
                    let ang = (vi as f32 / 14.0) * std::f32::consts::TAU + 0.21;
                    let horiz = fwd * ang.cos() + right * ang.sin();
                    let elev = 0.35 + 0.35 * ((vi * 17 % 7) as f32 / 6.0);
                    let dir = (horiz + up * elev).normalize();
                    let dist = 0.6 + el * (5.5 + (vi % 4) as f32 * 1.4);
                    let pos = ce.anchor_cam + dir * dist;
                    out.push(PriInstance {
                        pos_radius: [pos.x, pos.y, pos.z, 0.28 + el * 0.65],
                        dir_aspect: [dir.x, dir.y, dir.z, 1.65],
                        params: [(0.24 * vf).clamp(0.0, 0.26), lit_base, 5.0, (el / 1.25).clamp(0.0, 1.0)],
                    });
                }
            }
        }

        // 8c. 1,500–4,000 ballistic regolith grains + angular rocky clods launched along an
        //     authentic 35–45° inverted conical ejecta curtain under lunar gravity (1.622 m/s²).
        if el < 14.0 {
            let budget = ce.particle_budget.clamp(1500, 4000) as usize;
            let g_moon = 1.622_f32;
            out.reserve(budget + 180);

            for pi in 0..budget {
                let h1 = hash_u32_f32(pi as u32 ^ 0x9E37_79B9);
                let h2 = hash_u32_f32((pi as u32).wrapping_mul(2654435761) ^ 0x517C_C1B7);
                let h3 = hash_u32_f32((pi as u32).wrapping_mul(2246822519) ^ 0x243F_6A88);
                let h4 = hash_u32_f32((pi as u32).wrapping_mul(3266489917) ^ 0xB7E1_5162);

                // Azimuth biased downrange along impact velocity vector for oblique impacts.
                let mut ang = h1 * std::f32::consts::TAU;
                if ce.asymmetry > 0.05 {
                    ang -= ce.asymmetry * 0.42 * ang.sin();
                }
                let horiz = fwd * ang.cos() + right * ang.sin();

                // Authentic 35–45° inverted conical curtain (plus ~12% steep inner clods).
                let is_clod = h4 > 0.84;
                let elev_deg = if is_clod {
                    30.0 + h2 * 24.0
                } else {
                    35.0 + h2 * 10.5
                };
                let elev = elev_deg.to_radians();
                let r0 = r_crater * (0.22 + 0.78 * h3.sqrt());
                let downrange_boost = 1.0 + ce.asymmetry * 0.45 * horiz.dot(fwd).max(0.0);
                let v0 = (2.1 + 11.2 * h3.powf(1.35)) * e_scale.powf(0.32) * downrange_boost;
                let vz0 = v0 * elev.sin();
                let vh0 = v0 * elev.cos();

                let t_flight = (2.0 * vz0) / g_moon;
                let post_settle = el - t_flight;
                if post_settle > 0.45 {
                    continue;
                }

                let t_eff = el.min(t_flight);
                let r_horiz = r0 + vh0 * t_eff;
                let z_rel = (vz0 * t_eff - 0.5 * g_moon * t_eff * t_eff).max(0.03);
                let pos = ce.anchor_cam + horiz * r_horiz + up * z_rel;

                let vz = vz0 - g_moon * t_eff;
                let v_vec = (horiz * vh0 + up * vz).normalize_or(up);
                let settle_fade = if post_settle > 0.0 {
                    (1.0 - post_settle / 0.45).clamp(0.0, 1.0)
                } else {
                    1.0
                };
                let age_fade = (1.0 - el / 14.0).clamp(0.0, 1.0);
                let sun_side = (0.38 + 0.62 * (0.5 + 0.5 * horiz.dot(sun))).clamp(0.22, 1.0);
                let lit = (lit_base * sun_side).clamp(0.10, 1.0);

                let (radius, aspect, opacity, clod_flag) = if is_clod {
                    // Angular rocky lunar regolith clods
                    (0.045 + 0.095 * h4, 1.25 + 0.55 * h2, 0.78 * settle_fade * age_fade, 1.0)
                } else {
                    // Fine ballistic regolith curtain grains
                    (0.022 + 0.055 * (1.0 - h3), 2.0 + 1.8 * h2, 0.52 * settle_fade * age_fade, 0.0)
                };

                if opacity > 0.01 {
                    out.push(PriInstance {
                        pos_radius: [pos.x, pos.y, pos.z, radius],
                        dir_aspect: [v_vec.x, v_vec.y, v_vec.z, aspect],
                        params: [opacity, lit, 7.0, clod_flag],
                    });
                }
            }

            // 8d. Fast ground-hugging horizontal fine-dust sheet that clears cleanly within ~2.2 s.
            if el < 2.2 {
                let sf = (1.0 - el / 2.2).powf(1.25);
                for si in 0..160usize {
                    let h1 = hash_u32_f32(si as u32 ^ 0xA5A5_1234);
                    let h2 = hash_u32_f32((si as u32).wrapping_mul(1103515245) ^ 0x7F4A_7C15);
                    let ang = h1 * std::f32::consts::TAU;
                    let horiz = fwd * ang.cos() + right * ang.sin();
                    let speed = (6.5 + 11.0 * h2) * e_scale.powf(0.25);
                    let r_d = r_crater * 0.55 + speed * el;
                    let z_d = 0.06 + 0.28 * (1.0 - sf) * h2;
                    let pos = ce.anchor_cam + horiz * r_d + up * z_d;
                    let sun_side = (0.35 + 0.65 * (0.5 + 0.5 * horiz.dot(sun))).clamp(0.20, 1.0);
                    out.push(PriInstance {
                        pos_radius: [pos.x, pos.y, pos.z, 0.16 + 0.36 * el],
                        dir_aspect: [horiz.x, horiz.y, horiz.z, 2.4 + 1.2 * h2],
                        params: [(0.24 * sf).clamp(0.0, 0.26), lit_base * sun_side, 0.0, (el / 2.2).clamp(0.0, 1.0)],
                    });
                }
            }
        }
    }

    out
}

#[inline]
fn hash_u32_f32(mut x: u32) -> f32 {
    x ^= x >> 16;
    x = x.wrapping_mul(0x7FEB_352D);
    x ^= x >> 15;
    x = x.wrapping_mul(0x846C_A68B);
    x ^= x >> 16;
    (x >> 8) as f32 * (1.0 / 16_777_216.0)
}

/// One-shot PRI dust pass (kept for legacy callers).
pub struct PriDustPass {
    pub pipeline: wgpu::RenderPipeline,
    pub bind_group: wgpu::BindGroup,
    pub mesh: GpuMesh,
    pub instance_buffer: wgpu::Buffer,
    pub instance_count: u32,
}

fn unit_quad_mesh(device: &wgpu::Device) -> GpuMesh {
    let verts = [
        Vertex { position: [-1.0, -1.0, 0.0], normal: [0.0, 0.0, 1.0], uv: [-1.0, -1.0] },
        Vertex { position: [ 1.0, -1.0, 0.0], normal: [0.0, 0.0, 1.0], uv: [ 1.0, -1.0] },
        Vertex { position: [ 1.0,  1.0, 0.0], normal: [0.0, 0.0, 1.0], uv: [ 1.0,  1.0] },
        Vertex { position: [-1.0,  1.0, 0.0], normal: [0.0, 0.0, 1.0], uv: [-1.0,  1.0] },
    ];
    let indices = [0u32, 1, 2, 0, 2, 3];
    GpuMesh::upload(device, &verts, &indices)
}

fn create_pri_pipeline(
    device: &wgpu::Device,
    color_format: wgpu::TextureFormat,
    depth_format: wgpu::TextureFormat,
    sample_count: u32,
) -> (wgpu::RenderPipeline, wgpu::BindGroupLayout) {
    let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("pri-dust-bgl"),
        entries: &[wgpu::BindGroupLayoutEntry {
            binding: 0,
            visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Uniform,
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        }],
    });
    let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("pri-dust-shader"),
        source: wgpu::ShaderSource::Wgsl(PRI_DUST_WGSL.into()),
    });
    let pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("pri-dust-pl"),
        bind_group_layouts: &[&bgl],
        push_constant_ranges: &[],
    });
    let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("pri-dust-pipeline"),
        layout: Some(&pl),
        vertex: wgpu::VertexState {
            module: &shader,
            entry_point: Some("vs_pri"),
            buffers: &[Vertex::layout(), PriInstance::layout()],
            compilation_options: Default::default(),
        },
        fragment: Some(wgpu::FragmentState {
            module: &shader,
            entry_point: Some("fs_pri"),
            targets: &[Some(wgpu::ColorTargetState {
                format: color_format,
                blend: Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING),
                write_mask: wgpu::ColorWrites::ALL,
            })],
            compilation_options: Default::default(),
        }),
        primitive: wgpu::PrimitiveState {
            topology: wgpu::PrimitiveTopology::TriangleList,
            cull_mode: None,
            ..Default::default()
        },
        depth_stencil: Some(wgpu::DepthStencilState {
            format: depth_format,
            depth_write_enabled: false,
            depth_compare: wgpu::CompareFunction::GreaterEqual,
            stencil: wgpu::StencilState::default(),
            bias: wgpu::DepthBiasState::default(),
        }),
        multisample: wgpu::MultisampleState {
            count: sample_count,
            mask: !0,
            alpha_to_coverage_enabled: false,
        },
        multiview: None,
        cache: None,
    });
    (pipeline, bgl)
}

pub fn build_pri_dust_pass(
    device: &wgpu::Device,
    color_format: wgpu::TextureFormat,
    depth_format: wgpu::TextureFormat,
    view_proj: Mat4,
    state: &PriDustState,
) -> Option<PriDustPass> {
    let instances = build_pri_instances(state);
    if instances.is_empty() {
        return None;
    }
    let (pipeline, bgl) = create_pri_pipeline(device, color_format, depth_format, 1);
    let mesh = unit_quad_mesh(device);
    let u = PriUniforms {
        view_proj: view_proj.to_cols_array_2d(),
        sun_dir: [state.sun_dir.x, state.sun_dir.y, state.sun_dir.z, 0.0],
        up_dir: [state.hit_normal.x, state.hit_normal.y, state.hit_normal.z, 0.0],
        params: [state.exposure, state.ambient, state.ground_glow_intensity(), state.hat_m],
    };
    let ubuf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("pri-dust-ubuf"),
        contents: bytemuck::bytes_of(&u),
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
    });
    let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("pri-dust-bg"),
        layout: &bgl,
        entries: &[wgpu::BindGroupEntry {
            binding: 0,
            resource: ubuf.as_entire_binding(),
        }],
    });
    let instance_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("pri-dust-instances"),
        contents: bytemuck::cast_slice(&instances),
        usage: wgpu::BufferUsages::VERTEX,
    });
    Some(PriDustPass {
        pipeline,
        bind_group,
        mesh,
        instance_buffer,
        instance_count: instances.len() as u32,
    })
}

/// Persistent GPU-instanced PRI dust + vacuum plume + RCS gas jet renderer.
pub struct PriDustRenderer {
    pub pipeline: wgpu::RenderPipeline,
    pub pipeline_hdr: wgpu::RenderPipeline,
    _bgl: wgpu::BindGroupLayout,
    pub mesh: GpuMesh,
    ubuf: wgpu::Buffer,
    pub bind_group: wgpu::BindGroup,
    pub instance_buffer: wgpu::Buffer,
    instance_capacity: usize,
}

impl PriDustRenderer {
    pub fn new(
        device: &wgpu::Device,
        color_format: wgpu::TextureFormat,
        depth_format: wgpu::TextureFormat,
    ) -> Self {
        Self::new_msaa(device, color_format, depth_format, 1)
    }

    pub fn new_msaa(
        device: &wgpu::Device,
        color_format: wgpu::TextureFormat,
        depth_format: wgpu::TextureFormat,
        sample_count: u32,
    ) -> Self {
        Self::new_msaa_hdr(device, color_format, depth_format, sample_count, sample_count)
    }

    pub fn new_msaa_hdr(
        device: &wgpu::Device,
        color_format: wgpu::TextureFormat,
        depth_format: wgpu::TextureFormat,
        sample_count: u32,
        hdr_sample_count: u32,
    ) -> Self {
        let (pipeline, bgl) = create_pri_pipeline(device, color_format, depth_format, sample_count);
        let (pipeline_hdr, _bgl_hdr) = create_pri_pipeline(
            device,
            wgpu::TextureFormat::Rgba16Float,
            depth_format,
            hdr_sample_count,
        );
        let mesh = unit_quad_mesh(device);
        let u = PriUniforms {
            view_proj: Mat4::IDENTITY.to_cols_array_2d(),
            sun_dir: [0.0, 1.0, 0.0, 0.0],
            up_dir: [0.0, 1.0, 0.0, 0.0],
            params: [1.0, 0.008, 0.0, 100.0],
        };
        let ubuf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("pri-dust-ubuf-persistent"),
            contents: bytemuck::bytes_of(&u),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("pri-dust-bg-persistent"),
            layout: &bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: ubuf.as_entire_binding(),
            }],
        });
        let init_cap = 512usize;
        let instance_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("pri-dust-instances-persistent"),
            size: (init_cap * std::mem::size_of::<PriInstance>()) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        Self {
            pipeline,
            pipeline_hdr,
            _bgl: bgl,
            mesh,
            ubuf,
            bind_group,
            instance_buffer,
            instance_capacity: init_cap,
        }
    }

    pub fn prepare_frame(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        view_proj: Mat4,
        state: &PriDustState,
    ) -> Option<u32> {
        let instances = build_pri_instances(state);
        if instances.is_empty() {
            return None;
        }
        if instances.len() > self.instance_capacity {
            let new_cap = instances.len().next_power_of_two().max(512);
            self.instance_buffer = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("pri-dust-instances-persistent"),
                size: (new_cap * std::mem::size_of::<PriInstance>()) as u64,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            self.instance_capacity = new_cap;
        }
        let u = PriUniforms {
            view_proj: view_proj.to_cols_array_2d(),
            sun_dir: [state.sun_dir.x, state.sun_dir.y, state.sun_dir.z, 0.0],
            up_dir: [state.hit_normal.x, state.hit_normal.y, state.hit_normal.z, 0.0],
            params: [state.exposure, state.ambient, state.ground_glow_intensity(), state.hat_m],
        };
        queue.write_buffer(&self.ubuf, 0, bytemuck::bytes_of(&u));
        queue.write_buffer(&self.instance_buffer, 0, bytemuck::cast_slice(&instances));
        Some(instances.len() as u32)
    }
}

const PRI_DUST_WGSL: &str = r#"
struct PriUniforms {
    view_proj: mat4x4<f32>,
    sun_dir: vec4<f32>,
    up_dir: vec4<f32>,
    params: vec4<f32>, // x=exposure, y=ambient, z=glow_intensity, w=hat_m
};

@group(0) @binding(0) var<uniform> u: PriUniforms;

struct VsIn {
    @location(0) corner: vec3<f32>,
    @location(1) _n: vec3<f32>,
    @location(2) uv: vec2<f32>,
    @location(3) pos_radius: vec4<f32>,
    @location(4) dir_aspect: vec4<f32>,
    @location(5) params: vec4<f32>, // x=opacity, y=sun_lit, z=kind, w=radial_t
};

struct VsOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) color_alpha: vec4<f32>,
    @location(2) kind_rt: vec2<f32>,
};

fn tonemap_filmic_pri(x: vec3<f32>) -> vec3<f32> {
    let a = 2.51;
    let b = 0.03;
    let c = 2.43;
    let d = 0.59;
    let e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), vec3<f32>(0.0), vec3<f32>(1.0));
}

@vertex
fn vs_pri(in: VsIn) -> VsOut {
    let center = in.pos_radius.xyz;
    let radius = in.pos_radius.w;
    let dir = normalize(in.dir_aspect.xyz);
    let aspect = in.dir_aspect.w;
    let kind = in.params.z;
    let radial_t = in.params.w;

    let to_cam = normalize(-center);
    var side = cross(dir, to_cam);
    if (dot(side, side) < 1e-6) {
        side = normalize(cross(dir, u.up_dir.xyz));
    } else {
        side = normalize(side);
    }

    var world_p: vec3<f32>;
    if (kind > 7.5) {
        // Sub-150 ms kinetic flash / brief translucent vacuum vapor core billboard.
        let up_b = normalize(cross(to_cam, side));
        world_p = center + side * (in.corner.x * radius) + up_b * (in.corner.y * radius);
    } else if (kind > 6.5) {
        // Ballistic lunar regolith ejecta grain or angular rocky clod aligned with velocity.
        let w_scale = select(0.45, 0.85, radial_t > 0.5);
        world_p = center + dir * (in.corner.x * radius * aspect) + side * (in.corner.y * radius * w_scale);
    } else if (kind > 5.5) {
        // True camera-facing circular billboard for exterior status beacon.
        let up_b = normalize(cross(to_cam, side));
        world_p = center + side * (in.corner.x * radius) + up_b * (in.corner.y * radius);
    } else if (kind > 4.5) {
        // Softly expanding cryogenic PRV boiloff vapor wisp cone.
        let cone_w = 0.65 + 0.95 * (0.5 + 0.5 * in.corner.x);
        world_p = center + dir * (in.corner.x * radius * aspect) + side * (in.corner.y * radius * cone_w);
    } else if (kind > 3.5) {
        // Crisp narrow diverging RCS vacuum gas jet.
        let cone_w = 0.55 + 0.65 * (0.5 + 0.5 * in.corner.x);
        world_p = center + dir * (in.corner.x * radius * aspect) + side * (in.corner.y * radius * cone_w);
    } else if (kind > 2.5) {
        // Surface-impingement disturbance ring card (low grazing profile).
        world_p = center + dir * (in.corner.x * radius * aspect) + side * (in.corner.y * radius * 0.32);
    } else if (kind > 1.5) {
        // Far-field Prandtl-Meyer vacuum plume expansion slice.
        world_p = center + dir * (in.corner.x * radius * aspect) + side * (in.corner.y * radius);
    } else if (kind > 0.5) {
        // Coarse ballistic grit / pebble streak.
        world_p = center + dir * (in.corner.x * radius * aspect) + side * (in.corner.y * radius * 0.28);
    } else {
        // Low-angle radial ballistic vacuum dust sheet / streak (softer vertical profile avoids horizontal bands).
        world_p = center + dir * (in.corner.x * radius * aspect) + side * (in.corner.y * radius * 0.46);
    }

    let is_hdr = u.params.x < 0.0;
    let exp_abs = abs(u.params.x);
    var col: vec3<f32>;
    if (kind > 7.5) {
        // Crisp sub-150 ms white-yellow kinetic flash (rt=0) or thin translucent amber vapor flash (rt=0.55).
        let flash_tint = mix(vec3<f32>(1.00, 0.96, 0.84), vec3<f32>(0.98, 0.64, 0.26), radial_t);
        let gain = select(1.45, 0.62, radial_t > 0.25);
        let raw = flash_tint * gain * exp_abs;
        col = select(tonemap_filmic_pri(raw), raw, is_hdr);
    } else if (kind > 6.5) {
        // Sunlit ballistic lunar regolith grains & angular basalt/anorthosite clods (zero self-lit glow).
        let clod_alb = mix(vec3<f32>(0.135, 0.131, 0.126), vec3<f32>(0.095, 0.092, 0.088), radial_t);
        let raw = clod_alb * (u.params.y * 0.5 + 2.75 * in.params.y) * exp_abs;
        col = select(tonemap_filmic_pri(raw), raw, is_hdr);
    } else if (kind > 5.5) {
        // Exterior navigation/status beacon: crisp green-cyan at nominal bus, warm amber on brownout.
        let beacon_tint = mix(vec3<f32>(1.00, 0.62, 0.20), vec3<f32>(0.36, 0.95, 0.62), radial_t);
        let raw = beacon_tint * (0.35 + 1.35 * radial_t) * exp_abs * 0.55;
        col = select(tonemap_filmic_pri(raw), raw, is_hdr);
    } else if (kind > 4.5) {
        // Backlit pale icy-white/cyan cryogenic PRV boiloff vapor wisp.
        let vent_tint = mix(vec3<f32>(0.94, 0.97, 1.00), vec3<f32>(0.76, 0.88, 0.98), radial_t);
        let raw = vent_tint * (0.35 + 0.85 * in.params.y) * exp_abs * 0.42;
        col = select(tonemap_filmic_pri(raw), raw, is_hdr);
    } else if (kind > 3.5) {
        // Icy-white / pale-cyan vacuum RCS cold-gas / bipropellant jet.
        let rcs_tint = mix(vec3<f32>(0.90, 0.97, 1.00), vec3<f32>(0.68, 0.88, 1.00), radial_t);
        let raw = rcs_tint * (0.85 + 0.55 * (1.0 - radial_t)) * exp_abs * 0.42;
        col = select(tonemap_filmic_pri(raw), raw, is_hdr);
    } else if (kind > 1.5 && kind < 2.5) {
        // Pale blue-violet / white vacuum methalox plume over-expansion (no orange campfire flame).
        let core_tint = mix(vec3<f32>(0.84, 0.90, 1.00), vec3<f32>(0.62, 0.72, 0.96), radial_t);
        let raw = core_tint * (0.42 + 0.48 * (1.0 - radial_t)) * exp_abs * 0.36;
        col = select(tonemap_filmic_pri(raw), raw, is_hdr);
    } else {
        // Strict sun_dir-shaded lunar regolith dust (bright sunlit arcs, dark in lander shadow).
        let lit_s = in.params.y;
        let base_dust = vec3<f32>(0.125, 0.122, 0.118);
        // Zero self-lit grey fog: only subtle ambient floor + strict directional sunlight.
        let sun_lit = base_dust * (u.params.y * 0.6 + 2.65 * lit_s);
        // Subtle warm bell-reflection tint only very close to the stagnation zone.
        let core_w = (1.0 - radial_t) * (1.0 - radial_t);
        let glow_inner = vec3<f32>(0.95, 0.74, 0.52) * u.params.z * core_w * 0.14;
        let raw = (sun_lit + glow_inner) * exp_abs;
        col = select(tonemap_filmic_pri(raw), raw, is_hdr);
    }

    var out: VsOut;
    out.clip = u.view_proj * vec4<f32>(world_p, 1.0);
    out.uv = in.uv;
    out.color_alpha = vec4<f32>(col, in.params.x);
    out.kind_rt = vec2<f32>(kind, radial_t);
    return out;
}

@fragment
fn fs_pri(in: VsOut) -> @location(0) vec4<f32> {
    let r2 = dot(in.uv, in.uv);
    if (r2 >= 1.0) {
        discard;
    }
    let kind = in.kind_rt.x;

    // Sub-150 ms kinetic flash / brief translucent vapor flash (kind = 8): tight Gaussian core, zero lingering blob.
    if (kind > 7.5) {
        let sharpness = select(5.8, 3.2, in.kind_rt.y > 0.25);
        let glow = exp(-r2 * sharpness) * (1.0 - r2);
        let a = clamp(in.color_alpha.a * glow, 0.0, 0.90);
        if (a < 0.002) {
            discard;
        }
        return vec4<f32>(in.color_alpha.rgb * a, 0.0);
    }

    // Ballistic regolith curtain grains & angular rocky clods (kind = 7): sharp matte premultiplied alpha.
    if (kind > 6.5) {
        let is_clod = in.kind_rt.y > 0.5;
        var shape: f32;
        if (is_clod) {
            // Faceted rocky clod silhouette
            let ang = atan2(in.uv.y, in.uv.x);
            let facet = 0.82 + 0.16 * cos(ang * 3.0 + 0.7) + 0.09 * sin(ang * 5.0);
            shape = smoothstep(facet, facet * 0.58, sqrt(r2));
        } else {
            let along = (1.0 - in.uv.x * in.uv.x);
            let across = exp(-in.uv.y * in.uv.y * 5.5);
            shape = along * across * (1.0 - r2);
        }
        let a = clamp(in.color_alpha.a * shape, 0.0, 0.88);
        if (a < 0.004) {
            discard;
        }
        return vec4<f32>(in.color_alpha.rgb * a, a);
    }

    // Exterior status beacon (kind = 6): compact glowing dot dimmed by EPS bus power.
    if (kind > 5.5) {
        let glow = exp(-r2 * 5.2) * (1.0 - r2);
        let a = clamp(in.color_alpha.a * glow, 0.0, 0.95);
        if (a < 0.002) {
            discard;
        }
        return vec4<f32>(in.color_alpha.rgb * a, 0.0);
    }

    // Backlit cryogenic PRV boiloff vapor wisp (kind = 5): soft expanding vacuum puff.
    if (kind > 4.5) {
        // Continuous feathered vapor: Gaussian core multiplied by a window that reaches exactly
        // zero (value and slope) at the card boundary, so no card edge can draw a hard arc.
        let rr = in.uv.x * in.uv.x + in.uv.y * in.uv.y;
        let edge_w = 1.0 - smoothstep(0.25, 1.0, rr);
        let puff = exp(-rr * 1.7) * edge_w * edge_w;
        let axial = smoothstep(-1.0, -0.35, in.uv.x);
        let a = clamp(in.color_alpha.a * puff * axial, 0.0, 0.45);
        if (a < 0.002) {
            discard;
        }
        return vec4<f32>(in.color_alpha.rgb * a, 0.0);
    }

    // RCS vacuum gas jet (kind = 4): crisp narrow diverging additive cone, legible against black sky.
    if (kind > 3.5) {
        let trans = exp(-in.uv.y * in.uv.y * 7.5);
        let axial = (1.0 - in.uv.x * in.uv.x) * smoothstep(-1.0, -0.55, in.uv.x);
        let a = clamp(in.color_alpha.a * trans * axial, 0.0, 0.72);
        if (a < 0.002) {
            discard;
        }
        return vec4<f32>(in.color_alpha.rgb * a, 0.0);
    }

    // Far-field vacuum plume slice (kind = 2): pure additive emission, soft Gaussian feather.
    if (kind > 1.5 && kind < 2.5) {
        let trans_gauss = exp(-in.uv.y * in.uv.y * 5.2);
        let axial_soft = (1.0 - in.uv.x * in.uv.x);
        let radial_edge = pow(1.0 - r2, 2.0);
        let a = clamp(in.color_alpha.a * trans_gauss * axial_soft * radial_edge, 0.0, 0.36);
        if (a < 0.001) {
            discard;
        }
        return vec4<f32>(in.color_alpha.rgb * a, 0.0);
    }

    // Dust sheet (kind = 0), ballistic grit (kind = 1), impingement ring (kind = 3).
    var falloff: f32;
    if (kind > 2.5) {
        // Disturbance ring
        falloff = pow(1.0 - r2, 1.9);
    } else if (kind > 0.5) {
        // Crisp ballistic grit / pebble streak
        let along = (1.0 - in.uv.x * in.uv.x);
        let across = exp(-in.uv.y * in.uv.y * 6.5);
        falloff = along * across * (1.0 - r2);
    } else {
        // Directional ballistic dust sheet streak (clean laminar vacuum flow, no smoke curls)
        let along = (1.0 - in.uv.x * in.uv.x);
        let across = exp(-in.uv.y * in.uv.y * 3.8);
        falloff = along * across * pow(1.0 - r2, 1.35);
    }
    let a = clamp(in.color_alpha.a * falloff, 0.0, 0.72);
    if (a < 0.002) {
        discard;
    }
    return vec4<f32>(in.color_alpha.rgb * a, a);
}
"#;

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_state(hat_m: f32, throttle: f32, cutoff_s: f32) -> PriDustState {
        PriDustState {
            hat_m,
            throttle,
            thrust_n: 3100.0 * throttle,
            nozzle_origin_cam: Vec3::new(0.0, hat_m + 0.21, -15.0),
            thrust_dir_world: -Vec3::Y,
            hit_point_cam: Vec3::new(0.0, 0.0, -15.0),
            hit_normal: Vec3::Y,
            sun_dir: Vec3::new(0.5, 0.25, 0.8).normalize(),
            exposure: 3.16,
            ambient: 0.0083,
            time_since_cutoff_s: cutoff_s,
            pad_contact_load_n: 0.0,
            sim_time_s: 1.0,
            lander_origin_cam: Vec3::new(0.0, hat_m, -15.0),
            lander_up: Vec3::Y,
            rcs_jets: Vec::new(),
            prv_vents: Vec::new(),
            beacons: Vec::new(),
            crash_ejecta: None,
        }
    }

    #[test]
    fn pri_dust_gates_strictly_below_50m_and_throttle_above_005() {
        assert_eq!(sample_state(50.0, 0.8, 0.0).active_drive(), 0.0);
        assert_eq!(sample_state(100_000.0, 1.0, 0.0).active_drive(), 0.0);
        assert_eq!(sample_state(5.0, 0.04, 0.0).active_drive(), 0.0);
        assert!(sample_state(20.0, 0.65, 0.0).active_drive() > 0.02);
        assert!(sample_state(10.0, 0.65, 0.0).active_drive() > 0.20);
        assert!(sample_state(2.0, 0.60, 0.0).ground_glow_intensity() > sample_state(10.0, 0.65, 0.0).ground_glow_intensity());
    }

    #[test]
    fn pri_dust_clears_out_rapidly_after_engine_cutoff() {
        let burning = sample_state(2.0, 0.60, 0.0).active_drive();
        let after_05s = sample_state(2.0, 0.0, 0.5).active_drive();
        let after_15s = sample_state(2.0, 0.0, 1.5).active_drive();
        let after_25s = sample_state(2.0, 0.0, 2.5).active_drive();
        assert!(burning > 0.30);
        assert!(after_05s < burning * 0.25, "t=0.5s should drain rapidly: {after_05s} vs {burning}");
        assert!(after_15s < 0.01, "t=1.5s should be nearly cleared: {after_15s}");
        assert_eq!(after_25s, 0.0, "t=2.5s should be fully cleared");
    }

    #[test]
    fn rcs_jets_emit_instances_even_at_high_altitude() {
        let mut st = sample_state(1000.0, 0.0, 10.0);
        st.rcs_jets.push(RcsJetVisual {
            origin_cam: Vec3::new(0.8, 3.4, -10.0),
            dir_world: Vec3::X,
            intensity: 1.0,
        });
        let inst = build_pri_instances(&st);
        assert_eq!(inst.len(), 4);
        assert!((inst[0].params[2] - 4.0).abs() < 1e-4);
    }

    #[test]
    fn prv_vents_emit_backlit_wisp_instances() {
        let mut st = sample_state(100_000.0, 0.0, 100.0);
        st.prv_vents.push(PrvVentVisual {
            origin_cam: Vec3::new(0.62, 2.25, -9.0),
            dir_world: Vec3::new(1.0, 0.15, 0.0).normalize(),
            intensity: 0.85,
        });
        let inst = build_pri_instances(&st);
        assert!(inst.len() >= 20 && inst.len() <= 28, "micro-wisp count {}", inst.len());
        for item in &inst {
            assert!((item.params[2] - 5.0).abs() < 1e-4);
            assert!(item.params[0] > 0.0 && item.params[0] <= 0.30);
        }
    }

    #[test]
    fn beacon_extinguishes_in_bus_blackout() {
        let mut st = sample_state(100_000.0, 0.0, 100.0);
        st.beacons.push(BeaconVisual {
            origin_cam: Vec3::new(0.0, 4.18, -9.0),
            power_level: 1.0,
        });
        let on_inst = build_pri_instances(&st);
        assert_eq!(on_inst.len(), 1);
        assert!((on_inst[0].params[2] - 6.0).abs() < 1e-4);

        st.beacons[0].power_level = 0.0;
        let off_inst = build_pri_instances(&st);
        assert!(off_inst.is_empty());
    }
}
