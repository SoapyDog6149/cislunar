//! Lunar crash physics, per-part structural impact damage, catastrophic breakup into
//! ballistic rigid-body debris fragments, vacuum ejecta / deflagration cues, and strict
//! heightfield non-penetration (`h >= h_terrain(lat, lon)` for every fragment).

use serde::{Deserialize, Serialize};

use crate::constants::{MOON_MU_M3_S2, MOON_RADIUS_M};
use crate::contact::BoulderCollider;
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
        let severity = ((vn - limits.nominal_vn_mps) / (limits.hard_vn_mps - limits.nominal_vn_mps).max(1.0))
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

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DebrisFragment {
    pub id: String,
    pub kind: DebrisPartKind,
    pub pos_mci: [f64; 3],
    pub vel_mci: [f64; 3],
    pub quat: [f64; 4],
    pub omega_body: [f64; 3],
    pub half_extents_m: [f64; 3],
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

fn lcg(seed: &mut u64) -> f64 {
    *seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
    ((*seed >> 11) as f64) * (1.0 / ((1u64 << 53) as f64))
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
        let r0 = norm3(impact_pos_mci).max(1.0);
        let up = [
            impact_pos_mci[0] / r0,
            impact_pos_mci[1] / r0,
            impact_pos_mci[2] / r0,
        ];
        let hint = if up[1].abs() > 0.9 { [0.0, 0.0, 1.0] } else { [0.0, 1.0, 0.0] };
        let east_raw = cross3(hint, up);
        let en = norm3(east_raw).max(1e-9);
        let east = [east_raw[0] / en, east_raw[1] / en, east_raw[2] / en];
        let north = cross3(up, east);

        let anchor_r = MOON_RADIUS_M + ground_h_m + 0.45;
        let anchor = [up[0] * anchor_r, up[1] * anchor_r, up[2] * anchor_r];

        let vt_vec = {
            let vn_c = dot3(vel_mci, up);
            [
                vel_mci[0] - up[0] * vn_c,
                vel_mci[1] - up[1] * vn_c,
                vel_mci[2] - up[2] * vn_c,
            ]
        };

        // 20 physical fragments derived from Nova-C structural parts.
        let parts: &[(&str, DebrisPartKind, [f64; 3], [f64; 3], f64, f64)] = &[
            ("leg_0", DebrisPartKind::LandingLeg, [1.5, 0.0, -1.0], [0.10, 0.10, 0.65], 0.24, 14.0),
            ("leg_1", DebrisPartKind::LandingLeg, [0.8, 1.3, -1.0], [0.10, 0.10, 0.65], 0.24, 14.0),
            ("leg_2", DebrisPartKind::LandingLeg, [-0.8, 1.3, -1.0], [0.10, 0.10, 0.65], 0.24, 14.0),
            ("leg_3", DebrisPartKind::LandingLeg, [-1.5, 0.0, -1.0], [0.10, 0.10, 0.65], 0.24, 14.0),
            ("leg_4", DebrisPartKind::LandingLeg, [-0.8, -1.3, -1.0], [0.10, 0.10, 0.65], 0.24, 14.0),
            ("leg_5", DebrisPartKind::LandingLeg, [0.8, -1.3, -1.0], [0.10, 0.10, 0.65], 0.24, 14.0),
            ("sp_top", DebrisPartKind::SolarPanel, [0.0, 0.1, 1.8], [0.62, 0.48, 0.04], 0.16, 14.0),
            ("sp_stbd", DebrisPartKind::SolarPanel, [0.7, -0.35, 0.4], [0.05, 0.34, 0.72], 0.14, 7.5),
            ("sp_port", DebrisPartKind::SolarPanel, [-0.7, -0.35, 0.4], [0.05, 0.34, 0.72], 0.14, 7.5),
            ("tank_lox_a", DebrisPartKind::TankHalf, [0.25, 0.0, 0.2], [0.38, 0.38, 0.30], 0.34, 24.0),
            ("tank_lox_b", DebrisPartKind::TankHalf, [-0.25, 0.0, 0.2], [0.38, 0.38, 0.30], 0.34, 24.0),
            ("tank_lch4_a", DebrisPartKind::TankHalf, [0.0, 0.28, 1.0], [0.35, 0.35, 0.28], 0.30, 18.0),
            ("tank_lch4_b", DebrisPartKind::TankHalf, [0.0, -0.28, 1.0], [0.35, 0.35, 0.28], 0.30, 18.0),
            ("vr900_bell", DebrisPartKind::EngineBell, [0.0, 0.0, -0.8], [0.22, 0.22, 0.35], 0.26, 42.0),
            ("bus_core", DebrisPartKind::BusChunk, [0.0, 0.0, 0.6], [0.52, 0.46, 0.42], 0.42, 160.0),
            ("hga_dish", DebrisPartKind::Antenna, [0.35, -0.80, 1.2], [0.20, 0.20, 0.12], 0.16, 6.5),
            ("mli_a", DebrisPartKind::MliPanel, [0.55, 0.55, 0.6], [0.42, 0.04, 0.48], 0.10, 3.2),
            ("mli_b", DebrisPartKind::MliPanel, [-0.55, 0.55, 0.6], [0.42, 0.04, 0.48], 0.10, 3.2),
            ("rcs_pod_0", DebrisPartKind::RcsPod, [1.1, 0.4, 1.5], [0.12, 0.12, 0.12], 0.14, 3.2),
            ("rcs_pod_2", DebrisPartKind::RcsPod, [-1.1, 0.4, 1.5], [0.12, 0.12, 0.12], 0.14, 3.2),
        ];

        let mut seed = 0xDEAD_BEEF_9001_u64;
        let eject_scale = (4.5 + 0.22 * vn_mps.hypot(vt_mps) + 7.5 * deflagration_yield).clamp(4.0, 26.0);
        let mut fragments = Vec::with_capacity(parts.len());

        for (idx, (id, kind, local_off, half, rad, mass)) in parts.iter().enumerate() {
            let off_mci = quat_rot(quat_b2m, *local_off);
            let pr = MOON_RADIUS_M + ground_h_m + (*rad + 0.35 + (idx % 3) as f64 * 0.18);
            let raw_p = [
                anchor[0] + off_mci[0] * 0.65,
                anchor[1] + off_mci[1] * 0.65,
                anchor[2] + off_mci[2] * 0.65,
            ];
            let pn = norm3(raw_p).max(1.0);
            let pos = [raw_p[0] / pn * pr, raw_p[1] / pn * pr, raw_p[2] / pn * pr];

            let ang = (idx as f64 / parts.len() as f64) * std::f64::consts::TAU + (lcg(&mut seed) - 0.5) * 0.35;
            let spd_lat = eject_scale * (0.45 + 0.65 * lcg(&mut seed));
            let spd_up = (2.2 + eject_scale * (0.22 + 0.32 * lcg(&mut seed))).min(12.5);
            let vt_keep = 0.28 + 0.22 * lcg(&mut seed);
            let vel = [
                vt_vec[0] * vt_keep + east[0] * ang.cos() * spd_lat + north[0] * ang.sin() * spd_lat + up[0] * spd_up,
                vt_vec[1] * vt_keep + east[1] * ang.cos() * spd_lat + north[1] * ang.sin() * spd_lat + up[1] * spd_up,
                vt_vec[2] * vt_keep + east[2] * ang.cos() * spd_lat + north[2] * ang.sin() * spd_lat + up[2] * spd_up,
            ];
            let omega = [
                (lcg(&mut seed) - 0.5) * 7.0,
                (lcg(&mut seed) - 0.5) * 7.0,
                (lcg(&mut seed) - 0.5) * 7.0,
            ];
            fragments.push(DebrisFragment {
                id: (*id).to_owned(),
                kind: *kind,
                pos_mci: pos,
                vel_mci: vel,
                quat: quat_b2m,
                omega_body: omega,
                half_extents_m: *half,
                radius_m: *rad,
                mass_kg: *mass,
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
            impact_pos_mci: anchor,
            impact_up_mci: up,
        };
        let dust_puffs = vec![DebrisDustPuff {
            pos_mci: anchor,
            age_s: 0.0,
            max_age_s: 2.8,
            scale_m: (3.2 + 2.5 * deflagration_yield) as f32,
        }];
        Self {
            summary,
            fragments,
            dust_puffs,
            elapsed_s: 0.0,
            all_settled: false,
        }
    }

    /// Integrate ballistic debris fragments over `dt_s` with strict `h >= h_terrain` clamping.
    pub fn step<H: TileHeightProvider>(
        &mut self,
        dt_s: f64,
        terrain: &TerrainEval<H>,
        _boulders: &[BoulderCollider],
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

        let mut any_moving = false;
        let max_sub = 0.02;
        let n_sub = (dt_s / max_sub).ceil().clamp(1.0, 20.0) as usize;
        let h = dt_s / n_sub as f64;

        for frag in &mut self.fragments {
            if frag.settled {
                continue;
            }
            for _ in 0..n_sub {
                let r = norm3(frag.pos_mci).max(1.0);
                let g_mag = MOON_MU_M3_S2 / (r * r);
                let r_hat = [frag.pos_mci[0] / r, frag.pos_mci[1] / r, frag.pos_mci[2] / r];

                // Semi-implicit Euler ballistic gravity
                for k in 0..3 {
                    frag.vel_mci[k] -= r_hat[k] * g_mag * h;
                    frag.pos_mci[k] += frag.vel_mci[k] * h;
                }

                // Integrate spin quaternion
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
                let ql = (qn[0] * qn[0] + qn[1] * qn[1] + qn[2] * qn[2] + qn[3] * qn[3]).sqrt().max(1e-12);
                frag.quat = [qn[0] / ql, qn[1] / ql, qn[2] / ql, qn[3] / ql];

                // Strict terrain heightfield non-penetration (ZERO abyss bounce/tunneling)
                let rn = norm3(frag.pos_mci).max(1.0);
                let rh = [frag.pos_mci[0] / rn, frag.pos_mci[1] / rn, frag.pos_mci[2] / rn];
                let ground_h = terrain.eval_height_only_m(rh).0 as f64;
                let min_r = MOON_RADIUS_M + ground_h + frag.radius_m * 0.65;
                if rn <= min_r {
                    frag.pos_mci = [rh[0] * min_r, rh[1] * min_r, rh[2] * min_r];
                    let vn = dot3(frag.vel_mci, rh);
                    if vn < 0.0 {
                        let vt = [
                            frag.vel_mci[0] - rh[0] * vn,
                            frag.vel_mci[1] - rh[1] * vn,
                            frag.vel_mci[2] - rh[2] * vn,
                        ];
                        // Low regolith restitution (0.16) + strong Coulomb sliding friction (0.65).
                        let vn_new = if vn.abs() > 0.35 { -vn * 0.16 } else { 0.0 };
                        let fric = (1.0 - 0.65 * h * 18.0).clamp(0.15, 0.72);
                        frag.vel_mci = [
                            rh[0] * vn_new + vt[0] * fric,
                            rh[1] * vn_new + vt[1] * fric,
                            rh[2] * vn_new + vt[2] * fric,
                        ];
                        for wk in &mut frag.omega_body {
                            *wk *= 0.45;
                        }
                        if vn.abs() > 1.2 && self.dust_puffs.len() < 32 {
                            self.dust_puffs.push(DebrisDustPuff {
                                pos_mci: frag.pos_mci,
                                age_s: 0.0,
                                max_age_s: 1.4,
                                scale_m: (0.45 + (vn.abs() * 0.08)).min(1.6) as f32,
                            });
                        }
                        frag.bounce_count = frag.bounce_count.saturating_add(1);
                    }
                    let spd = norm3(frag.vel_mci);
                    let omg = norm3(frag.omega_body);
                    if spd < 0.08 && omg < 0.12 {
                        frag.vel_mci = [0.0; 3];
                        frag.omega_body = [0.0; 3];
                        frag.settled = true;
                        break;
                    }
                }
            }
            if !frag.settled {
                any_moving = true;
            }
        }
        self.all_settled = !any_moving;
    }

    pub fn is_fragment_above_terrain<H: TileHeightProvider>(&self, frag: &DebrisFragment, terrain: &TerrainEval<H>) -> bool {
        let rn = norm3(frag.pos_mci);
        if !rn.is_finite() {
            return false;
        }
        let rh = [frag.pos_mci[0] / rn.max(1.0), frag.pos_mci[1] / rn.max(1.0), frag.pos_mci[2] / rn.max(1.0)];
        let gh = terrain.eval_height_only_m(rh).0 as f64;
        rn + 1e-3 >= MOON_RADIUS_M + gh
    }
}
