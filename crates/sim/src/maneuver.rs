//! Phase 10 Maneuver Node Solver Backend (TLI / LOI / TEI / Apsis Change)
//! supporting both impulsive and finite-burn (live mass + CEA Isp) previews.

use crate::constants::{G0_M_S2, MOON_MU_M3_S2, MOON_RADIUS_M};
use crate::frames::{MoonCentered, Position, Vec3, Velocity};
use crate::nbody::LUNAR_SOI_M;
use crate::orbit::{osculating, propagate_kepler};
use serde::{Deserialize, Serialize};

/// A planned orbital maneuver node expressed in the local Prograde / Normal / Radial (PNR) basis.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ManeuverNode {
    pub id: u32,
    pub name: String,
    /// Mission elapsed time (s) at node ignition (impulsive epoch or burn center).
    pub t_epoch_s: f64,
    /// Delta-V components in local orbital frame: [prograde, normal, radial_out] (m/s).
    pub dv_pnr_mps: [f64; 3],
    /// When true, evaluate via finite-burn RK4 integration using live thrust and Isp.
    pub finite_burn: bool,
}

impl ManeuverNode {
    pub fn dv_mag_mps(&self) -> f64 {
        let [p, n, r] = self.dv_pnr_mps;
        (p * p + n * n + r * r).sqrt()
    }
}

/// SOI crossing classification for post-maneuver trajectory preview.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SoiCrossing {
    None,
    LunarEscape,
    LunarCapture,
}

/// Complete post-maneuver preview for Map View and HUD readouts.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ManeuverPreview {
    pub dv_mag_mps: f64,
    pub dv_mci_mps: [f64; 3],
    pub burn_duration_s: f64,
    pub prop_mass_kg: f64,
    pub post_apoapsis_alt_m: f64,
    pub post_periapsis_alt_m: f64,
    pub post_eccentricity: f64,
    pub post_inclination_deg: f64,
    pub soi_crossing: SoiCrossing,
    pub impact_predicted: bool,
    pub impact_time_s: Option<f64>,
    pub post_r_mci_m: [f64; 3],
    pub post_v_mci_mps: [f64; 3],
    /// Sampled post-burn trajectory points in MCI (m) for Map View dashed polyline.
    pub trajectory_mci: Vec<[f64; 3]>,
}

/// Compute local orthonormal [prograde, normal, radial_out] unit vectors from MCI (r, v).
pub fn pnr_basis(r: [f64; 3], v: [f64; 3]) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let norm = |a: [f64; 3]| -> [f64; 3] {
        let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt().max(1e-12);
        [a[0] / l, a[1] / l, a[2] / l]
    };
    let cross = |a: [f64; 3], b: [f64; 3]| -> [f64; 3] {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let prograde = norm(v);
    let normal = norm(cross(r, v));
    let radial = norm(cross(prograde, normal));
    (prograde, normal, radial)
}

/// Convert a [prograde, normal, radial_out] delta-V vector to MCI.
pub fn pnr_to_mci(r: [f64; 3], v: [f64; 3], dv_pnr: [f64; 3]) -> [f64; 3] {
    let (p, n, rad) = pnr_basis(r, v);
    [
        p[0] * dv_pnr[0] + n[0] * dv_pnr[1] + rad[0] * dv_pnr[2],
        p[1] * dv_pnr[0] + n[1] * dv_pnr[1] + rad[1] * dv_pnr[2],
        p[2] * dv_pnr[0] + n[2] * dv_pnr[1] + rad[2] * dv_pnr[2],
    ]
}

/// Tsiolkovsky finite-burn propellant consumption and burn duration.
pub fn finite_burn_stats(dv_mps: f64, mass_kg: f64, thrust_n: f64, isp_s: f64) -> (f64, f64) {
    if dv_mps <= 0.0 || mass_kg <= 0.0 || thrust_n <= 0.0 || isp_s <= 0.0 {
        return (0.0, 0.0);
    }
    let ve = isp_s * G0_M_S2;
    let prop_kg = mass_kg * (1.0 - (-dv_mps / ve).exp());
    let mdot = thrust_n / ve;
    let dur_s = prop_kg / mdot.max(1e-9);
    (dur_s, prop_kg)
}

/// Evaluate a ManeuverNode from current state (r0, v0) at t_now_s.
pub fn evaluate_maneuver_node(
    r0_mci: [f64; 3],
    v0_mci: [f64; 3],
    t_now_s: f64,
    node: &ManeuverNode,
    mass_kg: f64,
    thrust_n: f64,
    isp_s: f64,
    preview_samples: usize,
) -> ManeuverPreview {
    let dt_to_node = (node.t_epoch_s - t_now_s).max(0.0);
    let (r_node, v_node) = propagate_kepler(r0_mci, v0_mci, dt_to_node, MOON_MU_M3_S2);
    let dv_mag = node.dv_mag_mps();
    let dv_mci = pnr_to_mci(r_node, v_node, node.dv_pnr_mps);
    let (burn_duration_s, prop_mass_kg) = finite_burn_stats(dv_mag, mass_kg, thrust_n, isp_s);

    let (post_r, post_v) = if node.finite_burn && burn_duration_s > 0.05 && thrust_n > 0.0 && isp_s > 0.0 {
        simulate_finite_burn(
            r_node,
            v_node,
            dv_mci,
            burn_duration_s,
            mass_kg,
            thrust_n,
            isp_s,
        )
    } else {
        (
            r_node,
            [
                v_node[0] + dv_mci[0],
                v_node[1] + dv_mci[1],
                v_node[2] + dv_mci[2],
            ],
        )
    };

    let els = osculating(
        Position(Vec3::<MoonCentered>::new(post_r[0], post_r[1], post_r[2])),
        Velocity(Vec3::<MoonCentered>::new(post_v[0], post_v[1], post_v[2])),
    );
    let pre_els = osculating(
        Position(Vec3::<MoonCentered>::new(r_node[0], r_node[1], r_node[2])),
        Velocity(Vec3::<MoonCentered>::new(v_node[0], v_node[1], v_node[2])),
    );

    let soi_crossing = if pre_els.eccentricity >= 1.0 && els.eccentricity < 1.0 {
        SoiCrossing::LunarCapture
    } else if els.eccentricity >= 1.0 || els.apoapsis_radius_m > LUNAR_SOI_M {
        SoiCrossing::LunarEscape
    } else {
        SoiCrossing::None
    };

    let post_ap_alt = if els.apoapsis_radius_m.is_finite() {
        els.apoapsis_radius_m - MOON_RADIUS_M
    } else {
        f64::INFINITY
    };
    let post_pe_alt = els.periapsis_radius_m - MOON_RADIUS_M;

    // Sample post-burn trajectory for Map View dashed arc and impact check.
    let n_pts = preview_samples.max(8);
    let span_s = if els.eccentricity < 1.0 && els.sma_m > 0.0 {
        (2.0 * std::f64::consts::PI * (els.sma_m.powi(3) / MOON_MU_M3_S2).sqrt())
            .min(86_400.0 * 7.0)
    } else {
        3600.0 * 12.0
    };
    let mut trajectory_mci = Vec::with_capacity(n_pts + 1);
    let mut impact_predicted = false;
    let mut impact_time_s = None;
    for i in 0..=n_pts {
        let frac = i as f64 / n_pts as f64;
        let t_rel = frac * span_s;
        let (rp, _) = propagate_kepler(post_r, post_v, t_rel, MOON_MU_M3_S2);
        let r_mag = (rp[0] * rp[0] + rp[1] * rp[1] + rp[2] * rp[2]).sqrt();
        trajectory_mci.push(rp);
        if i > 0 && r_mag <= MOON_RADIUS_M && !impact_predicted {
            impact_predicted = true;
            impact_time_s = Some(t_rel);
            break;
        }
        if r_mag > LUNAR_SOI_M * 1.1 {
            break;
        }
    }

    ManeuverPreview {
        dv_mag_mps: dv_mag,
        dv_mci_mps: dv_mci,
        burn_duration_s,
        prop_mass_kg,
        post_apoapsis_alt_m: post_ap_alt,
        post_periapsis_alt_m: post_pe_alt,
        post_eccentricity: els.eccentricity,
        post_inclination_deg: {
            let hx = post_r[1] * post_v[2] - post_r[2] * post_v[1];
            let hy = post_r[2] * post_v[0] - post_r[0] * post_v[2];
            let hz = post_r[0] * post_v[1] - post_r[1] * post_v[0];
            let hm = (hx * hx + hy * hy + hz * hz).sqrt().max(1e-9);
            (hz / hm).clamp(-1.0, 1.0).acos().to_degrees()
        },
        soi_crossing,
        impact_predicted,
        impact_time_s,
        post_r_mci_m: post_r,
        post_v_mci_mps: post_v,
        trajectory_mci,
    }
}

/// Finite-burn RK4 propagator with constant thrust direction along `dv_mci` and live mass depletion.
pub fn simulate_finite_burn(
    r0: [f64; 3],
    v0: [f64; 3],
    dv_mci: [f64; 3],
    burn_duration_s: f64,
    mut mass_kg: f64,
    thrust_n: f64,
    isp_s: f64,
) -> ([f64; 3], [f64; 3]) {
    let dv_mag = (dv_mci[0] * dv_mci[0] + dv_mci[1] * dv_mci[1] + dv_mci[2] * dv_mci[2]).sqrt();
    if dv_mag < 1e-9 || burn_duration_s <= 0.0 {
        return (r0, v0);
    }
    let dir = [dv_mci[0] / dv_mag, dv_mci[1] / dv_mag, dv_mci[2] / dv_mag];
    let ve = isp_s * G0_M_S2;
    let mdot = thrust_n / ve;

    // Back-propagate half the burn duration so the finite burn is centered on the node epoch.
    let (mut r, mut v) = propagate_kepler(r0, v0, -0.5 * burn_duration_s, MOON_MU_M3_S2);
    let steps = ((burn_duration_s / 1.0).ceil() as usize).clamp(8, 2000);
    let h = burn_duration_s / steps as f64;
    let accel = |rp: [f64; 3], m: f64| -> [f64; 3] {
        let r2 = rp[0] * rp[0] + rp[1] * rp[1] + rp[2] * rp[2];
        let rm = r2.sqrt().max(1.0);
        let g = -MOON_MU_M3_S2 / (r2 * rm);
        let a_t = thrust_n / m.max(10.0);
        [
            g * rp[0] + a_t * dir[0],
            g * rp[1] + a_t * dir[1],
            g * rp[2] + a_t * dir[2],
        ]
    };
    let add3 = |a: [f64; 3], b: [f64; 3], k: f64| [a[0] + b[0] * k, a[1] + b[1] * k, a[2] + b[2] * k];
    for _ in 0..steps {
        let m1 = mass_kg;
        let m_mid = (mass_kg - 0.5 * mdot * h).max(10.0);
        let m4 = (mass_kg - mdot * h).max(10.0);

        let k1_r = v;
        let k1_v = accel(r, m1);

        let r2 = add3(r, k1_r, 0.5 * h);
        let v2 = add3(v, k1_v, 0.5 * h);
        let k2_r = v2;
        let k2_v = accel(r2, m_mid);

        let r3 = add3(r, k2_r, 0.5 * h);
        let v3 = add3(v, k2_v, 0.5 * h);
        let k3_r = v3;
        let k3_v = accel(r3, m_mid);

        let r4 = add3(r, k3_r, h);
        let v4 = add3(v, k3_v, h);
        let k4_r = v4;
        let k4_v = accel(r4, m4);

        for i in 0..3 {
            r[i] += (h / 6.0) * (k1_r[i] + 2.0 * k2_r[i] + 2.0 * k3_r[i] + k4_r[i]);
            v[i] += (h / 6.0) * (k1_v[i] + 2.0 * k2_v[i] + 2.0 * k3_v[i] + k4_v[i]);
        }
        mass_kg = m4;
    }
    (r, v)
}

/// Solve an impulsive tangential burn at the current apsis (r_node, v_node)
/// to set the opposite apsis altitude to `target_opposite_alt_m`.
pub fn solve_apsis_change(
    r_node: [f64; 3],
    v_node: [f64; 3],
    t_epoch_s: f64,
    target_opposite_alt_m: f64,
    name: &str,
) -> ManeuverNode {
    let r_cur = (r_node[0] * r_node[0] + r_node[1] * r_node[1] + r_node[2] * r_node[2]).sqrt();
    let v_cur = (v_node[0] * v_node[0] + v_node[1] * v_node[1] + v_node[2] * v_node[2]).sqrt();
    let r_opp = MOON_RADIUS_M + target_opposite_alt_m.max(0.0);
    let a_target = 0.5 * (r_cur + r_opp);
    let v_target = (MOON_MU_M3_S2 * (2.0 / r_cur - 1.0 / a_target)).max(0.0).sqrt();
    let dv_prograde = v_target - v_cur;
    ManeuverNode {
        id: 1,
        name: name.to_owned(),
        t_epoch_s,
        dv_pnr_mps: [dv_prograde, 0.0, 0.0],
        finite_burn: false,
    }
}

/// Solve Lunar Orbit Insertion (LOI) capture burn at perilune into a target apoapsis altitude.
pub fn solve_loi_capture(
    r_perilune: [f64; 3],
    v_perilune: [f64; 3],
    t_epoch_s: f64,
    target_apoapsis_alt_m: f64,
) -> ManeuverNode {
    solve_apsis_change(r_perilune, v_perilune, t_epoch_s, target_apoapsis_alt_m, "LOI Capture")
}

/// Solve Trans-Earth Injection (TEI) lunar escape burn to achieve hyperbolic excess speed `v_inf_mps`.
pub fn solve_tei_escape(
    r_node: [f64; 3],
    v_node: [f64; 3],
    t_epoch_s: f64,
    target_v_inf_mps: f64,
) -> ManeuverNode {
    let r_cur = (r_node[0] * r_node[0] + r_node[1] * r_node[1] + r_node[2] * r_node[2]).sqrt();
    let v_cur = (v_node[0] * v_node[0] + v_node[1] * v_node[1] + v_node[2] * v_node[2]).sqrt();
    let v_target = (2.0 * MOON_MU_M3_S2 / r_cur + target_v_inf_mps * target_v_inf_mps).sqrt();
    ManeuverNode {
        id: 2,
        name: "TEI Escape".to_owned(),
        t_epoch_s,
        dv_pnr_mps: [v_target - v_cur, 0.0, 0.0],
        finite_burn: false,
    }
}

/// Solve Trans-Lunar Injection (TLI) reference delta-V from circular LEO altitude to lunar distance.
pub fn solve_tli_injection(leo_alt_m: f64, lunar_dist_m: f64) -> f64 {
    let r_earth = 6_378_137.0;
    let mu_earth = crate::nbody::EARTH_MU_M3_S2;
    let r1 = r_earth + leo_alt_m;
    let a = 0.5 * (r1 + lunar_dist_m);
    let v_circ = (mu_earth / r1).sqrt();
    let v_trans = (mu_earth * (2.0 / r1 - 1.0 / a)).sqrt();
    v_trans - v_circ
}

// ---------------------------------------------------------------------------
// Phase 14b: Multi-Body Earth–Moon TLI/TEI Maneuver Predictor
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum EntryCorridorStatus {
    None,
    /// `γ_EI > -5.0°` — capsule risks skipping back out of the atmosphere.
    SkipOut,
    /// `γ_EI ∈ [-7.5°, -5.0°]` — nominal lunar-return Apollo entry corridor.
    Nominal,
    /// `γ_EI < -7.5°` — steep entry exceeding structural/thermal g-load limits.
    SteepOverload,
}

impl EntryCorridorStatus {
    pub const fn label(self) -> &'static str {
        match self {
            EntryCorridorStatus::None => "NONE",
            EntryCorridorStatus::SkipOut => "SKIP-OUT",
            EntryCorridorStatus::Nominal => "NOMINAL",
            EntryCorridorStatus::SteepOverload => "STEEP",
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CislunarManeuverPreview {
    pub dv_mag_mps: f64,
    pub soi_switched_to_moon: bool,
    pub soi_switched_to_earth: bool,
    pub min_moon_alt_m: Option<f64>,
    pub b_plane_bt_km: Option<f64>,
    pub b_plane_br_km: Option<f64>,
    pub time_to_lunar_pe_s: Option<f64>,
    pub reached_earth_ei: bool,
    pub ei_time_s: Option<f64>,
    pub ei_gamma_deg: Option<f64>,
    pub predicted_earth_pe_km: Option<f64>,
    pub corridor: EntryCorridorStatus,
    pub est_splashdown_lat_deg: Option<f64>,
    pub est_splashdown_lon_deg: Option<f64>,
    pub trajectory_eci_m: Vec<[f64; 3]>,
}

/// Propagate a post-burn `CislunarState` across `EARTH ↔ MOON` SOI transitions to predict
/// LEO→Moon TLI (`Periapsis` / B-plane) or LLO→Earth TEI (`EI = 121.92 km`, `γ_EI`, corridor, splashdown).
pub fn evaluate_cislunar_maneuver(
    initial: crate::earth_env::CislunarState,
    dv_pnr_mps: [f64; 3],
    max_duration_s: f64,
    sample_stride: usize,
) -> CislunarManeuverPreview {
    use crate::earth_env::{
        ecef_to_geodetic, eci_to_ecef, step_cislunar_rk4, EARTH_EI_ALT_M, EARTH_MU_M3_S2,
        PrimaryBody, WGS84_A_M,
    };

    let mut st = initial;
    let dv_vec = pnr_to_mci(st.pos_m, st.vel_mps, dv_pnr_mps);
    let dv_mag_mps = (dv_vec[0] * dv_vec[0] + dv_vec[1] * dv_vec[1] + dv_vec[2] * dv_vec[2]).sqrt();
    for k in 0..3 {
        st.vel_mps[k] += dv_vec[k];
    }

    let mut switched_moon = false;
    let mut switched_earth = false;
    let mut min_moon_alt_m: Option<f64> = None;
    let mut time_to_lunar_pe_s: Option<f64> = None;
    let mut b_plane_bt_km: Option<f64> = None;
    let mut b_plane_br_km: Option<f64> = None;
    let mut reached_ei = false;
    let mut ei_time_s = None;
    let mut ei_gamma_deg = None;
    let mut pred_pe_km = None;
    let mut corridor = EntryCorridorStatus::None;
    let mut est_lat = None;
    let mut est_lon = None;

    let mut traj = Vec::with_capacity(512);
    let (r0_eci, _) = st.pos_vel_eci();
    traj.push(r0_eci);

    let t0 = st.t_s;
    let mut step_idx = 0usize;
    let stride = sample_stride.max(1);

    while st.t_s - t0 < max_duration_s {
        // Adaptive RK4 step: tight near Earth EI or lunar periapsis, larger in mid-cislunar coast
        let r_e = st.earth_dist_m();
        let r_m = st.moon_dist_m();
        let dt: f64 = if r_e < WGS84_A_M + 2_500_000.0 || r_m < MOON_RADIUS_M + 1_500_000.0 {
            15.0
        } else if r_e < WGS84_A_M + 25_000_000.0 || r_m < 25_000_000.0 {
            60.0
        } else {
            180.0
        };
        let dt = dt.min(max_duration_s - (st.t_s - t0)).max(1.0);
        if let Some((_, new_body)) = step_cislunar_rk4(&mut st, dt, [0.0; 3]) {
            match new_body {
                PrimaryBody::Moon => switched_moon = true,
                PrimaryBody::Earth => switched_earth = true,
            }
        }
        step_idx += 1;

        let (r_eci, v_eci) = st.pos_vel_eci();
        if step_idx % stride == 0 {
            traj.push(r_eci);
        }

        // Track closest lunar approach (TLI)
        let moon_alt = st.moon_dist_m() - MOON_RADIUS_M;
        if (st.primary == PrimaryBody::Moon || switched_moon)
            && min_moon_alt_m.map_or(true, |prev| moon_alt < prev)
        {
            min_moon_alt_m = Some(moon_alt);
            time_to_lunar_pe_s = Some(st.t_s - t0);
            if st.primary == PrimaryBody::Moon {
                let (rm, vm) = (st.pos_m, st.vel_mps);
                // Simplified B-plane projection using orbital angular momentum vs radial distance
                let v_n = (vm[0] * vm[0] + vm[1] * vm[1] + vm[2] * vm[2]).sqrt().max(1.0);
                let s_hat = [vm[0] / v_n, vm[1] / v_n, vm[2] / v_n];
                let t_hat = [s_hat[1], -s_hat[0], 0.0];
                let tn = (t_hat[0] * t_hat[0] + t_hat[1] * t_hat[1]).sqrt().max(1e-6);
                let t_u = [t_hat[0] / tn, t_hat[1] / tn, 0.0];
                let r_u = [
                    s_hat[1] * t_u[2] - s_hat[2] * t_u[1],
                    s_hat[2] * t_u[0] - s_hat[0] * t_u[2],
                    s_hat[0] * t_u[1] - s_hat[1] * t_u[0],
                ];
                b_plane_bt_km = Some((rm[0] * t_u[0] + rm[1] * t_u[1] + rm[2] * t_u[2]) * 1e-3);
                b_plane_br_km = Some((rm[0] * r_u[0] + rm[1] * r_u[1] + rm[2] * r_u[2]) * 1e-3);
            }
        }

        // Check Earth Entry Interface crossing (EI = 121.92 km)
        let r_ecef = eci_to_ecef(r_eci, st.jd_utc);
        let (lat, lon, alt_e) = ecef_to_geodetic(r_ecef);
        let vr = (r_eci[0] * v_eci[0] + r_eci[1] * v_eci[1] + r_eci[2] * v_eci[2])
            / (r_eci[0] * r_eci[0] + r_eci[1] * r_eci[1] + r_eci[2] * r_eci[2]).sqrt().max(1.0);
        if alt_e <= EARTH_EI_ALT_M && vr < 0.0 && st.t_s - t0 > 300.0 {
            reached_ei = true;
            ei_time_s = Some(st.t_s - t0);
            let v_mag = (v_eci[0] * v_eci[0] + v_eci[1] * v_eci[1] + v_eci[2] * v_eci[2]).sqrt().max(1.0);
            let gamma_deg = (vr / v_mag).clamp(-1.0, 1.0).asin().to_degrees();
            ei_gamma_deg = Some(gamma_deg);
            corridor = if gamma_deg > -5.0 {
                EntryCorridorStatus::SkipOut
            } else if gamma_deg < -7.5 {
                EntryCorridorStatus::SteepOverload
            } else {
                EntryCorridorStatus::Nominal
            };
            // Vacuum osculating periapsis altitude (km)
            let r_mag = (r_eci[0] * r_eci[0] + r_eci[1] * r_eci[1] + r_eci[2] * r_eci[2]).sqrt();
            let eps = 0.5 * v_mag * v_mag - EARTH_MU_M3_S2 / r_mag;
            let hx = r_eci[1] * v_eci[2] - r_eci[2] * v_eci[1];
            let hy = r_eci[2] * v_eci[0] - r_eci[0] * v_eci[2];
            let hz = r_eci[0] * v_eci[1] - r_eci[1] * v_eci[0];
            let h2 = hx * hx + hy * hy + hz * hz;
            let ecc = (1.0 + 2.0 * eps * h2 / (EARTH_MU_M3_S2 * EARTH_MU_M3_S2)).max(0.0).sqrt();
            let sma = -EARTH_MU_M3_S2 / (2.0 * eps.min(-1.0));
            let r_pe = sma * (1.0 - ecc);
            pred_pe_km = Some((r_pe - WGS84_A_M) * 1e-3);
            // Approximate Apollo lifting entry downrange (~22 deg eastward along ground track)
            est_lat = Some(lat.to_degrees());
            est_lon = Some((lon.to_degrees() + 18.0 + 180.0).rem_euclid(360.0) - 180.0);
            traj.push(r_eci);
            break;
        }
    }

    CislunarManeuverPreview {
        dv_mag_mps,
        soi_switched_to_moon: switched_moon,
        soi_switched_to_earth: switched_earth,
        min_moon_alt_m,
        b_plane_bt_km,
        b_plane_br_km,
        time_to_lunar_pe_s,
        reached_earth_ei: reached_ei,
        ei_time_s,
        ei_gamma_deg,
        predicted_earth_pe_km: pred_pe_km,
        corridor,
        est_splashdown_lat_deg: est_lat,
        est_splashdown_lon_deg: est_lon,
        trajectory_eci_m: traj,
    }
}
