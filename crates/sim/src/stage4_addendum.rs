//! Stage 4 addendum fidelity helpers (gated; legacy headless parity path untouched).
//!
//! These APIs are opt-in from systems/render call sites. They do not run when
//! `use_live_inertia=false` / `systems=None`.

#![allow(dead_code)]

/// Facet for solar-radiation-pressure force/torque (body frame).
#[derive(Clone, Copy, Debug)]
pub struct SrpFacet {
    pub area_m2: f64,
    /// Unit outward normal (body).
    pub normal_body: [f64; 3],
    /// Centroid relative to CG (body, m).
    pub centroid_from_cg_m: [f64; 3],
    /// Specular reflectance [0,1]; remainder treated as diffuse/absorbed.
    pub specularity: f64,
}

/// Default Nova-C facet set: tilted +20° top PV, two side panels, cylindrical hull proxy, optional ROLSES booms.
pub fn nova_c_srp_facets(rolses_deployed: bool) -> [SrpFacet; 8] {
    let tilt = 20.0_f64.to_radians();
    let (s, c) = (tilt.sin(), tilt.cos());
    // Top PV OBB normal ≈ rotate +Z by +20° about +X → (0, -s, c)
    let top = SrpFacet {
        area_m2: 4.2,
        normal_body: [0.0, -s, c],
        centroid_from_cg_m: [0.0, 0.05, 1.55],
        specularity: 0.18,
    };
    let side_stbd = SrpFacet {
        area_m2: 1.6,
        normal_body: [0.0, 1.0, 0.0],
        centroid_from_cg_m: [0.0, 0.85, 0.4],
        specularity: 0.12,
    };
    let side_port = SrpFacet {
        area_m2: 1.6,
        normal_body: [0.0, -1.0, 0.0],
        centroid_from_cg_m: [0.0, -0.85, 0.4],
        specularity: 0.12,
    };
    let hull = SrpFacet {
        area_m2: 3.5,
        normal_body: [1.0, 0.0, 0.0],
        centroid_from_cg_m: [0.7, 0.0, 0.3],
        specularity: 0.08,
    };
    let mut facets = [
        top,
        side_stbd,
        side_port,
        hull,
        SrpFacet {
            area_m2: 0.0,
            normal_body: [1.0, 0.0, 0.0],
            centroid_from_cg_m: [0.0; 3],
            specularity: 0.0,
        },
        SrpFacet {
            area_m2: 0.0,
            normal_body: [1.0, 0.0, 0.0],
            centroid_from_cg_m: [0.0; 3],
            specularity: 0.0,
        },
        SrpFacet {
            area_m2: 0.0,
            normal_body: [1.0, 0.0, 0.0],
            centroid_from_cg_m: [0.0; 3],
            specularity: 0.0,
        },
        SrpFacet {
            area_m2: 0.0,
            normal_body: [1.0, 0.0, 0.0],
            centroid_from_cg_m: [0.0; 3],
            specularity: 0.0,
        },
    ];
    if rolses_deployed {
        let boom_dirs = [
            [0.55, -0.15, 0.82],
            [0.75, -0.20, -0.10],
            [-0.35, -0.15, 0.85],
            [0.10, -0.95, 0.05],
        ];
        for (i, d) in boom_dirs.iter().enumerate() {
            let n = {
                let len = f64::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).max(1e-9);
                [d[0] / len, d[1] / len, d[2] / len]
            };
            facets[4 + i] = SrpFacet {
                area_m2: 0.045, // thin monopole projected
                normal_body: n,
                centroid_from_cg_m: [n[0] * 1.2, n[1] * 1.2, n[2] * 1.2 + 0.5],
                specularity: 0.35,
            };
        }
    }
    facets
}

/// Facet-based SRP force (N) and torque (N·m) in body frame.
/// `sun_body` unit vector toward sun; `solar_pressure_pa` ≈ 4.56e-6 * (1 AU / r_au)^2.
pub fn facet_srp_force_torque_n(
    facets: &[SrpFacet],
    sun_body: [f64; 3],
    solar_pressure_pa: f64,
) -> ([f64; 3], [f64; 3]) {
    let mut f = [0.0; 3];
    let mut tau = [0.0; 3];
    let p = solar_pressure_pa.max(0.0);
    for fac in facets {
        if fac.area_m2 <= 0.0 {
            continue;
        }
        let nds = fac.normal_body[0] * sun_body[0]
            + fac.normal_body[1] * sun_body[1]
            + fac.normal_body[2] * sun_body[2];
        if nds <= 0.0 {
            continue; // back-face
        }
        let ca = nds.clamp(0.0, 1.0);
        // Cannonball-like with specular share along normal, diffuse along sun.
        let abs_diff = (1.0 - fac.specularity) * ca;
        let spec = fac.specularity * ca * ca;
        let mag = p * fac.area_m2;
        let fx = mag * (abs_diff * sun_body[0] + 2.0 * spec * fac.normal_body[0]);
        let fy = mag * (abs_diff * sun_body[1] + 2.0 * spec * fac.normal_body[1]);
        let fz = mag * (abs_diff * sun_body[2] + 2.0 * spec * fac.normal_body[2]);
        f[0] += fx;
        f[1] += fy;
        f[2] += fz;
        let r = fac.centroid_from_cg_m;
        tau[0] += r[1] * fz - r[2] * fy;
        tau[1] += r[2] * fx - r[0] * fz;
        tau[2] += r[0] * fy - r[1] * fx;
    }
    (f, tau)
}

/// Restrained lunar nightside Earthshine scale [0,1]: zero on bright dayside (sun_elev>5°).
pub fn restrained_earthshine_scale(sun_elev_deg: f64, earth_phase: f64, earth_visible: bool) -> f64 {
    if !earth_visible || sun_elev_deg > 5.0 {
        return 0.0;
    }
    let night = ((5.0 - sun_elev_deg) / 5.0).clamp(0.0, 1.0);
    night * earth_phase.clamp(0.0, 1.0) * 0.35
}

/// Lightweight surface-potential model → ROLSES noise floor (V) and ESD clamp flag.
pub fn surface_charging_rolses(
    sun_elev_deg: f64,
    in_magnetotail: bool,
    terminator_zone: bool,
) -> (f64, bool) {
    let mut v = if sun_elev_deg > 10.0 {
        8.0 // mild +V photoemission dayside
    } else if terminator_zone || sun_elev_deg > -5.0 {
        -35.0
    } else {
        -80.0
    };
    if in_magnetotail {
        v *= 1.4;
    }
    let esd = v < -60.0 && (v as i64 % 17 == 0); // sparse clamp events
    (v, esd)
}

/// LHCP/RHCP polarization mismatch loss (dB). Same-sense → 0; cross-sense → ~30 dB.
pub fn polarization_mismatch_loss_db(tx_lhcp: bool, rx_lhcp: bool, roll_mismatch_rad: f64) -> f64 {
    if tx_lhcp == rx_lhcp {
        // residual from finite axial ratio + attitude roll
        0.15 + 0.5 * roll_mismatch_rad.sin().abs()
    } else {
        28.0 + 2.0 * roll_mismatch_rad.cos().abs()
    }
}

/// CCSDS LDPC/RS FEC decode cliff: BER jumps when Eb/N0 drops below threshold.
pub fn ccsds_fec_ber(eb_n0_db: f64, cliff_db: f64) -> f64 {
    if eb_n0_db >= cliff_db + 0.5 {
        1e-9
    } else if eb_n0_db <= cliff_db - 1.5 {
        0.5
    } else {
        let x = (cliff_db - eb_n0_db) / 2.0;
        (1e-9_f64).max((0.5 * (1.0 + (x * 3.0).tanh())).min(0.5))
    }
}

/// DSN handover/slew acquisition lag (s).
pub fn dsn_handover_lag_s(dish_slew_deg: f64, slew_rate_deg_s: f64) -> f64 {
    2.0 + dish_slew_deg.abs() / slew_rate_deg_s.max(0.05)
}

/// Allan-deviation style one-way ranging bias growth (m) over dt.
pub fn allan_ranging_bias_m(sigma_a_s: f64, dt_s: f64, c_m_s: f64) -> f64 {
    // σ_y(τ) * c * τ  (order-of-magnitude one-way bias)
    sigma_a_s * c_m_s * dt_s
}

/// POST/watchdog safe-mode latch: repeated FCC resets shed payloads + sun-point hold.
#[derive(Clone, Debug, Default)]
pub struct SafeModeLatch {
    pub reset_count: u32,
    pub latched: bool,
    pub sun_point_hold: bool,
    pub payloads_shed: bool,
}

impl SafeModeLatch {
    pub fn note_fcc_reset(&mut self) {
        self.reset_count = self.reset_count.saturating_add(1);
        if self.reset_count >= 3 {
            self.latched = true;
            self.sun_point_hold = true;
            self.payloads_shed = true;
        }
    }
    pub fn clear_after_ground(&mut self) {
        self.reset_count = 0;
        self.latched = false;
        self.sun_point_hold = false;
        self.payloads_shed = false;
    }
}

/// Optional low-order structural flex (solar-array / landing-gear cantilever).
#[derive(Clone, Debug)]
pub struct StructuralFlexState {
    pub enabled: bool,
    pub q: f64,
    pub qdot: f64,
    pub omega_rad_s: f64,
    pub zeta: f64,
    pub gain_imu: f64,
}

impl Default for StructuralFlexState {
    fn default() -> Self {
        Self {
            enabled: false,
            q: 0.0,
            qdot: 0.0,
            omega_rad_s: 12.0,
            zeta: 0.04,
            gain_imu: 0.015,
        }
    }
}

impl StructuralFlexState {
    pub fn step(&mut self, dt_s: f64, accel_force_n: f64) {
        if !self.enabled {
            return;
        }
        let w2 = self.omega_rad_s * self.omega_rad_s;
        let qddot = -2.0 * self.zeta * self.omega_rad_s * self.qdot - w2 * self.q + accel_force_n * 1e-5;
        self.qdot += qddot * dt_s;
        self.q += self.qdot * dt_s;
    }
    pub fn imu_rate_contamination_rad_s(&self) -> f64 {
        if !self.enabled {
            0.0
        } else {
            self.gain_imu * self.qdot
        }
    }
}

/// Footpad ball-joint angular stop + crush-core hysteresis helper.
#[derive(Clone, Copy, Debug)]
pub struct FootpadArticulation {
    pub tip_rad: f64,
    pub tip_rate: f64,
    pub stop_rad: f64,
    pub crush_plastic_m: f64,
}

impl Default for FootpadArticulation {
    fn default() -> Self {
        Self {
            tip_rad: 0.0,
            tip_rate: 0.0,
            stop_rad: 25.0_f64.to_radians(),
            crush_plastic_m: 0.0,
        }
    }
}

impl FootpadArticulation {
    /// Integrate tip angle; clamp at stop; accumulate plastic crush on rebound overload.
    pub fn step(&mut self, dt_s: f64, moment_nm: f64, inertia: f64, rebound_overload: bool) {
        let alpha = moment_nm / inertia.max(1e-3);
        self.tip_rate += alpha * dt_s;
        self.tip_rad += self.tip_rate * dt_s;
        if self.tip_rad.abs() > self.stop_rad {
            self.tip_rad = self.stop_rad.copysign(self.tip_rad);
            self.tip_rate = 0.0;
            if rebound_overload {
                self.crush_plastic_m = (self.crush_plastic_m + 0.001).min(0.04);
            }
        }
    }
}

/// Deep-throttle chugging oscillation amplitude (fraction of thrust) near 20% throttle.
pub fn chugging_thrust_fraction(throttle: f64, t_s: f64, feedline_coupled: bool) -> f64 {
    if !(0.12..=0.28).contains(&throttle) {
        return 0.0;
    }
    let f_hz = if feedline_coupled { 35.0 } else { 18.0 };
    0.04 * (2.0 * std::f64::consts::PI * f_hz * t_s).sin()
}

/// Post-MECO dribble tail-off impulse (N·s) from residual manifold volume.
pub fn meco_dribble_impulse_ns(manifold_volume_l: f64, density_kg_m3: f64, ve_m_s: f64) -> f64 {
    let m = manifold_volume_l * 1e-3 * density_kg_m3;
    m * ve_m_s * 0.35
}

/// Warm-start vapor-lock / hard-start ΔP spike flag.
pub fn warm_start_risk(feedline_temp_k: f64, chilldown_req_k: f64) -> (bool, f64) {
    if feedline_temp_k <= chilldown_req_k {
        (false, 0.0)
    } else {
        let over = feedline_temp_k - chilldown_req_k;
        (true, (0.4 + 0.01 * over).min(2.5))
    }
}

/// NPSH margin (m); negative ⇒ cavitation risk / thrust droop.
pub fn npsh_margin_m(ullage_pressure_pa: f64, vapor_pressure_pa: f64, density: f64, loss_pa: f64) -> f64 {
    let g = 1.62;
    (ullage_pressure_pa - vapor_pressure_pa - loss_pa) / (density.max(1.0) * g)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn facet_srp_nonzero_with_tilted_pv() {
        let facets = nova_c_srp_facets(true);
        let sun = [0.0, 0.2, 0.98];
        let (f, tau) = facet_srp_force_torque_n(&facets, sun, 4.56e-6);
        assert!(f[0].abs() + f[1].abs() + f[2].abs() > 1e-8);
        assert!(tau[0].abs() + tau[1].abs() + tau[2].abs() > 0.0);
    }

    #[test]
    fn earthshine_zero_on_dayside() {
        assert_eq!(restrained_earthshine_scale(25.0, 1.0, true), 0.0);
        assert!(restrained_earthshine_scale(-10.0, 1.0, true) > 0.1);
    }

    #[test]
    fn polarization_cross_sense_cliff() {
        let same = polarization_mismatch_loss_db(true, true, 0.1);
        let cross = polarization_mismatch_loss_db(true, false, 0.1);
        assert!(same < 2.0);
        assert!(cross > 20.0);
    }

    #[test]
    fn fec_cliff_and_safe_mode() {
        assert!(ccsds_fec_ber(5.0, 3.5) < 1e-6);
        assert!(ccsds_fec_ber(1.0, 3.5) > 0.2);
        let mut sm = SafeModeLatch::default();
        sm.note_fcc_reset();
        sm.note_fcc_reset();
        sm.note_fcc_reset();
        assert!(sm.latched && sm.payloads_shed && sm.sun_point_hold);
    }

    #[test]
    fn flex_and_footpad_stops() {
        let mut flex = StructuralFlexState {
            enabled: true,
            ..Default::default()
        };
        flex.step(0.01, 5000.0);
        assert!(flex.q.abs() + flex.qdot.abs() > 0.0);
        let mut pad = FootpadArticulation::default();
        for _ in 0..200 {
            pad.step(0.01, 80.0, 0.5, true);
        }
        assert!(pad.tip_rad.abs() <= pad.stop_rad + 1e-9);
        assert!(pad.crush_plastic_m > 0.0);
    }

    #[test]
    fn propulsion_transients() {
        assert!(chugging_thrust_fraction(0.2, 0.01, true).abs() > 0.0);
        assert!(meco_dribble_impulse_ns(0.4, 1100.0, 3100.0) > 0.0);
        let (risk, dp) = warm_start_risk(200.0, 145.0);
        assert!(risk && dp > 0.0);
        assert!(npsh_margin_m(2.0e5, 1.5e5, 1100.0, 1.0e4) > 0.0);
    }
}

/// Host-side Stage 4 telemetry snapshot (live-inertia path). Serialized onto vbus Stage4TelemFrame.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Stage4TelemState {
    pub surface_potential_v: f64,
    pub esd_clamp: bool,
    pub pol_loss_db: f64,
    pub fec_ber: f64,
    pub npsh_margin_m: f64,
    pub chug_thrust_frac: f64,
    pub dribble_impulse_ns: f64,
    pub feedline_temp_k: f64,
    pub lox_ullage_bar: f64,
    pub lch4_ullage_bar: f64,
    pub ndl_slant_m: [f64; 3],
    pub imu_coning_sculling_rad: f64,
}

impl Stage4TelemState {
    pub fn to_vbus_frame(&self) -> fc_yocto::VBusStage4TelemFrame {
        fc_yocto::VBusStage4TelemFrame {
            surface_potential_v: self.surface_potential_v,
            esd_clamp: self.esd_clamp,
            pol_loss_db: self.pol_loss_db,
            fec_ber: self.fec_ber,
            npsh_margin_m: self.npsh_margin_m,
            chug_thrust_frac: self.chug_thrust_frac,
            dribble_impulse_ns: self.dribble_impulse_ns,
            feedline_temp_k: self.feedline_temp_k,
            lox_ullage_bar: self.lox_ullage_bar,
            lch4_ullage_bar: self.lch4_ullage_bar,
            ndl_slant_m: self.ndl_slant_m,
            imu_coning_sculling_rad: self.imu_coning_sculling_rad,
        }
    }
}
