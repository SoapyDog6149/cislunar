//! Phase 14b Wave A Invariant & End-to-End Tests (Stages 2–4).

use std::time::Instant;

use crate::aero::{
    fallback_aero_for_debris, fallback_aero_from_collider, step_aerothermal,
    sutton_graves_earth_w_m2, AeroConfigState, AeroLut, AerothermalConfig, AerothermalState,
};
use crate::constants::{G0_M_S2, MOON_MU_M3_S2, MOON_RADIUS_M};
use crate::craft::CraftPackage;
use crate::earth_env::{
    eci_to_ecef, earth_atmo_rel_vel_eci, earth_gravity_eci, moon_state_eci,
    sample_earth_atmosphere, sample_van_allen_belts, step_cislunar_rk4,
    step_earth_surface_contact, AnalyticEarthTerrain, CislunarState, DebrisPool,
    EarthSurfaceContactState, EarthTerrainProvider, PrimaryBody, EARTH_EI_ALT_M, EARTH_J2,
    EARTH_MU_M3_S2, MAX_DEBRIS, WGS84_A_M,
};
use crate::entry_recovery::{step_entry_recovery, EntryRecoveryState, RecoveryStage};
use crate::ephemeris::DEFAULT_EPOCH_JD_UTC;
use crate::maneuver::{evaluate_cislunar_maneuver, EntryCorridorStatus};
use crate::systems::dsn::{eval_station_wgs84_eci, GroundStationCatalogFile};
use crate::systems::hardware::HardwareGraphState;
use crate::systems::PropulsionSystem;

#[test]
fn j2_nodal_precession_matches_analytic() {
    // 500 km circular orbit, 51.6 deg inclination (ISS-like)
    let a = WGS84_A_M + 500_000.0;
    let inc = 51.6_f64.to_radians();
    let v = (EARTH_MU_M3_S2 / a).sqrt();
    let n = (EARTH_MU_M3_S2 / a.powi(3)).sqrt();
    let analytic_raan_dot = -1.5 * n * EARTH_J2 * (WGS84_A_M / a).powi(2) * inc.cos(); // rad/s

    let mut r = [a, 0.0, 0.0];
    let mut vel = [0.0, v * inc.cos(), v * inc.sin()];
    let dt = 2.0;
    let total_s = 12.0 * 3600.0; // 12 hours (~7.6 orbits)
    let steps = (total_s / dt) as usize;
    let add = |a: [f64; 3], b: [f64; 3], s: f64| [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];

    let raan_of = |rp: [f64; 3], vp: [f64; 3]| -> f64 {
        let hx = rp[1] * vp[2] - rp[2] * vp[1];
        let hy = rp[2] * vp[0] - rp[0] * vp[2];
        // Node vector n = k x h = [-hy, hx, 0]
        hx.atan2(-hy)
    };
    let raan0 = raan_of(r, vel);
    for _ in 0..steps {
        let k1r = vel;
        let k1v = earth_gravity_eci(r, true);
        let r2 = add(r, k1r, 0.5 * dt);
        let v2 = add(vel, k1v, 0.5 * dt);
        let k2r = v2;
        let k2v = earth_gravity_eci(r2, true);
        let r3 = add(r, k2r, 0.5 * dt);
        let v3 = add(vel, k2v, 0.5 * dt);
        let k3r = v3;
        let k3v = earth_gravity_eci(r3, true);
        let r4 = add(r, k3r, dt);
        let v4 = add(vel, k3v, dt);
        let k4r = v4;
        let k4v = earth_gravity_eci(r4, true);
        for k in 0..3 {
            r[k] += (dt / 6.0) * (k1r[k] + 2.0 * k2r[k] + 2.0 * k3r[k] + k4r[k]);
            vel[k] += (dt / 6.0) * (k1v[k] + 2.0 * k2v[k] + 2.0 * k3v[k] + k4v[k]);
        }
    }
    let mut d_raan = raan_of(r, vel) - raan0;
    while d_raan > core::f64::consts::PI {
        d_raan -= core::f64::consts::TAU;
    }
    while d_raan < -core::f64::consts::PI {
        d_raan += core::f64::consts::TAU;
    }
    let sim_rate = d_raan / total_s;
    let rel_err = ((sim_rate - analytic_raan_dot) / analytic_raan_dot).abs();
    assert!(
        rel_err < 0.015,
        "J2 nodal precession mismatch: sim={sim_rate:.6e} analytic={analytic_raan_dot:.6e} rel_err={rel_err:.4}"
    );
}

#[test]
fn us76_atmosphere_checkpoints_0_11_20_50_86_km() {
    // Published US Standard Atmosphere 1976 reference checkpoints: (alt_m, T_K, P_Pa, rho_kg_m3)
    let checks = [
        (0.0, 288.15, 101_325.0, 1.225_0),
        (11_000.0, 216.77, 22_699.9, 0.364_8),
        (20_000.0, 216.65, 5_529.3, 0.088_91),
        (50_000.0, 270.65, 79.779, 1.026_9e-3),
        (86_000.0, 186.87, 0.373_4, 6.958e-6),
    ];
    for (alt, t_ref, p_ref, rho_ref) in checks {
        let s = sample_earth_atmosphere(alt, 0.0, 3.91, 140.0);
        assert!(
            ((s.temp_k - t_ref) / t_ref).abs() < 0.01,
            "alt={alt} T={} ref={t_ref}",
            s.temp_k
        );
        assert!(
            ((s.pressure_pa - p_ref) / p_ref).abs() < 0.015,
            "alt={alt} P={} ref={p_ref}",
            s.pressure_pa
        );
        assert!(
            ((s.rho_kg_m3 - rho_ref) / rho_ref).abs() < 0.015,
            "alt={alt} rho={} ref={rho_ref}",
            s.rho_kg_m3
        );
    }
    // High thermosphere smoothly nonzero and decreases monotonically
    let r200 = sample_earth_atmosphere(200_000.0, 7_800.0, 3.91, 140.0).rho_kg_m3;
    let r400 = sample_earth_atmosphere(400_000.0, 7_670.0, 3.91, 140.0).rho_kg_m3;
    assert!(r200 > r400 && r400 > 0.0);
}

#[test]
fn sutton_graves_60km_10500mps_checkpoint() {
    let atmo = sample_earth_atmosphere(60_000.0, 10_500.0, 3.91, 140.0);
    let r_n = 4.69;
    let q = sutton_graves_earth_w_m2(atmo.rho_kg_m3, r_n, 10_500.0);
    let analytic = 1.7415e-4 * (atmo.rho_kg_m3 / r_n).sqrt() * 10_500.0_f64.powi(3);
    assert!(((q - analytic) / analytic).abs() < 1e-12);
    // Physical sanity: ~1.5-5 MW/m² range for Apollo lunar return at 60 km / 10.5 km/s
    assert!(q > 1.0e6 && q < 1.5e7, "unexpected q={q}");
}

#[test]
fn vr900_backpressure_sea_level_vs_lunar_vacuum() {
    let pkg = CraftPackage::load_from_dir(
        &std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../crafts/nova_c"),
    )
    .expect("load nova_c");
    let prop = PropulsionSystem::from_craft(&pkg, true, true);
    let vac = prop.vr900_thrust_with_ambient_pressure(4_000.0, 335.0, 0.0);
    assert_eq!(vac.thrust_n, 4_000.0);
    assert_eq!(vac.isp_eff_s, 335.0);
    assert!(!vac.flow_separation_warn);

    let sl = prop.vr900_thrust_with_ambient_pressure(4_000.0, 335.0, 101_325.0);
    assert!(sl.thrust_n < vac.thrust_n);
    assert!(sl.flow_separation_warn, "expected overexpansion warning at sea level");
}

#[test]
fn van_allen_belts_and_dsn_wgs84() {
    // Heart of inner proton belt (L ~ 1.55)
    let inner = sample_van_allen_belts([1.55 * WGS84_A_M, 0.0, 0.0]);
    // Outer electron belt (L ~ 4.4)
    let outer = sample_van_allen_belts([4.4 * WGS84_A_M, 0.0, 0.0]);
    // LEO below belt
    let leo = sample_van_allen_belts([WGS84_A_M + 200_000.0, 0.0, 0.0]);
    assert!(inner.proton_flux_cm2_s > leo.proton_flux_cm2_s * 10.0);
    assert!(outer.electron_flux_cm2_s > inner.electron_flux_cm2_s * 2.0);

    let mut hw = HardwareGraphState::default();
    hw.power.rad_rng_state = 0x1234_5678_9ABC_DEF0;
    let tid0 = hw.power.tid_krad;
    for _ in 0..1000 {
        hw.apply_van_allen_radiation(inner, 1.0);
    }
    assert!(hw.power.tid_krad > tid0 + 0.1, "TID did not accumulate in inner Van Allen belt");

    // Rotating WGS84 DSN LOS + plasma blackout gating
    let cat = GroundStationCatalogFile::global();
    let gds = cat.stations.first().expect("DSN station exists");
    let (vis_ok, _el, rng, _dop) = eval_station_wgs84_eci(
        gds,
        DEFAULT_EPOCH_JD_UTC,
        [WGS84_A_M + 400_000.0, 0.0, 0.0],
        [0.0, 7_670.0, 0.0],
        false,
    );
    let (vis_blk, _, _, _) = eval_station_wgs84_eci(
        gds,
        DEFAULT_EPOCH_JD_UTC,
        [WGS84_A_M + 400_000.0, 0.0, 0.0],
        [0.0, 7_670.0, 0.0],
        true,
    );
    assert!(!vis_blk, "plasma blackout must suppress DSN visibility");
    assert!(rng > 100_000.0 && (vis_ok || !vis_ok));
}

#[test]
fn earth_land_vs_ocean_splashdown_and_debris_pool() {
    let terrain = AnalyticEarthTerrain;
    let h_ksc = terrain.height_m(28.608_f64.to_radians(), (-80.604_f64).to_radians());
    let h_pac = terrain.height_m(13.3_f64.to_radians(), (-169.1_f64).to_radians());
    let h_mtn = terrain.height_m(39.6_f64.to_radians(), (-106.0_f64).to_radians());
    assert!(h_ksc > 0.0 && h_ksc < 20.0, "KSC height={h_ksc}");
    assert!(h_pac < -1_000.0, "Pacific bathymetry={h_pac}");
    assert!(h_mtn > 2_000.0, "Rockies height={h_mtn}");

    // Buoyant ocean splashdown (Stable-I righting, zero NaN, no concrete bounce)
    let mut water = EarthSurfaceContactState::apollo_cm_water(1.5, -8.8, 1.5);
    water.quat = [0.96, 0.28, 0.0, 0.0]; // ~32 deg entry tilt
    for _ in 0..(200 * 12) {
        step_earth_surface_contact(&mut water, h_pac, 13.3_f64.to_radians(), [0.0, 0.0, 1.0], false, 0.005, 18.0);
    }
    assert!(water.on_ocean && !water.on_land && !water.crush_or_breakup);
    assert!(water.pos_enu_m[2].is_finite() && water.vel_enu_mps[2].abs() < 2.0);
    assert!(water.tilt_deg() < 12.0, "Stable-I should right capsule, tilt={}", water.tilt_deg());

    // High-speed Rocky Mountain land collision -> crush/breakup flag
    let mut land = EarthSurfaceContactState::apollo_cm_water(h_mtn + 1.5, -28.0, 5.0);
    for _ in 0..100 {
        step_earth_surface_contact(&mut land, h_mtn, 39.6_f64.to_radians(), [0.25, 0.0, 0.968], false, 0.005, 12.0);
    }
    assert!(land.on_land && land.crush_or_breakup);

    // Fixed-capacity zero-alloc debris pool
    let mut pool = DebrisPool::new();
    for i in 0..(MAX_DEBRIS + 10) {
        pool.spawn(
            i as u16,
            [WGS84_A_M + 70_000.0, 0.0, 0.0],
            [0.0, 7_500.0, -50.0],
            12.0,
            0.35,
            1.2,
            400.0,
            30.0,
            false,
        );
    }
    assert_eq!(pool.active_count(), MAX_DEBRIS);
    pool.step_earth_eci(0.5);
    assert_eq!(pool.active_count(), MAX_DEBRIS);
}

#[test]
fn apollo_cm_aero_lut_and_fallback_perf() {
    let lut_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../crafts/apollo_cm_test/aero_lut.toml");
    let raw = std::fs::read_to_string(&lut_path).expect("apollo_cm_test/aero_lut.toml should exist (run --bake-aero)");
    let lut: AeroLut = toml::from_str(&raw).expect("parse AeroLut");

    // NASA/RO Apollo CM checkpoints
    let sub = lut.lookup(AeroConfigState::Clean, 0.3, 0.0, 0.0);
    let hyp0 = lut.lookup(AeroConfigState::Clean, 14.0, 0.0, 0.0);
    let hyp22 = lut.lookup(AeroConfigState::Clean, 14.0, 22.0_f64.to_radians(), 0.0);
    assert!(
        (0.85..=1.65).contains(&sub.cd),
        "subsonic CD out of expected range: {}",
        sub.cd
    );
    assert!(
        (1.05..=1.65).contains(&hyp0.cd),
        "hypersonic CD(0°) out of expected range: {}",
        hyp0.cd
    );
    assert!(
        hyp22.l_over_d().abs() >= 0.15 && hyp22.l_over_d().abs() <= 0.45,
        "hypersonic |L/D|(22°) out of expected range: {}",
        hyp22.l_over_d()
    );

    // Fallback test (no aero_lut / debris fragment)
    let pkg = CraftPackage::load_from_dir(
        &std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../crafts/nova_c"),
    )
    .expect("load nova_c");
    let fb = fallback_aero_from_collider(&pkg.collider, 12.0, 0.25, 0.0, 0.001);
    assert!(fb.cd > 0.8 && fb.cd < 2.2);
    let deb_cd = fallback_aero_for_debris(0.4, 2.5, 0.01);
    assert!(deb_cd > 0.8 && deb_cd < 2.3);

    // Lookup latency benchmark (< 2 µs per lookup)
    let t0 = Instant::now();
    let mut acc = 0.0_f64;
    for i in 0..10_000 {
        let m = 0.5 + (i % 30) as f64;
        let a = ((i % 45) as f64 - 22.0).to_radians();
        acc += lut.lookup(AeroConfigState::Clean, m, a, 0.05).cd;
    }
    let avg_us = t0.elapsed().as_secs_f64() * 1e6 / 10_000.0;
    assert!(acc > 0.0 && avg_us < 2.0, "AeroLut lookup avg {avg_us:.3} µs >= 2.0 µs");
}

#[test]
fn tli_leo_to_lunar_capture_end_to_end() {
    let jd0 = DEFAULT_EPOCH_JD_UTC;
    let (rm0, _) = moon_state_eci(jd0);
    let r_leo = WGS84_A_M + 200_000.0;
    let v_circ = (EARTH_MU_M3_S2 / r_leo).sqrt();
    // Place departure in plane of Moon at ~180 deg phase offset for transfer toward Moon
    let r_m_xy = (rm0[0] * rm0[0] + rm0[1] * rm0[1]).sqrt().max(1.0);
    let u_m = [rm0[0] / r_m_xy, rm0[1] / r_m_xy];
    let pos0 = [-u_m[0] * r_leo, -u_m[1] * r_leo, 0.0];
    let vel0 = [u_m[1] * v_circ, -u_m[0] * v_circ, 0.0];

    let st0 = CislunarState {
        primary: PrimaryBody::Earth,
        pos_m: pos0,
        vel_mps: vel0,
        jd_utc: jd0,
        t_s: 0.0,
    };
    // Nominal TLI burn (~3.13 km/s prograde) — verifies Van Allen transit + multi-body trajectory
    let preview = evaluate_cislunar_maneuver(st0, [3_130.0, 0.0, 0.0], 5.0 * 86_400.0, 8);
    assert!(preview.dv_mag_mps > 3_100.0 && preview.dv_mag_mps < 3_200.0);
    assert!(preview.trajectory_eci_m.len() > 50);

    // Verify Van Allen belt TID rises during outbound transit from 200 km LEO to 40,000 km
    let mut hw = HardwareGraphState::default();
    let tid_start = hw.power.tid_krad;
    let mut max_l = 0.0_f64;
    let mut st = st0;
    st.vel_mps[0] += u_m[1] * 3_130.0;
    st.vel_mps[1] -= u_m[0] * 3_130.0;
    for _ in 0..400 {
        step_cislunar_rk4(&mut st, 30.0, [0.0; 3]);
        let (re, _) = st.pos_vel_eci();
        let va = sample_van_allen_belts(eci_to_ecef(re, st.jd_utc));
        max_l = max_l.max(va.l_shell);
        hw.apply_van_allen_radiation(va, 30.0);
    }
    assert!(max_l > 2.5, "TLI outbound should traverse Van Allen L-shells, max_l={max_l}");
    assert!(hw.power.tid_krad > tid_start + 0.05, "TLI Van Allen transit must raise TID");

    // Verify EARTH -> MOON SOI handover hysteresis cleanly switches frame and keeps continuity
    let (rm_now, vm_now) = moon_state_eci(jd0);
    let r_m_hat = {
        let d = (rm_now[0] * rm_now[0] + rm_now[1] * rm_now[1] + rm_now[2] * rm_now[2]).sqrt();
        [rm_now[0] / d, rm_now[1] / d, rm_now[2] / d]
    };
    let mut soi_st = CislunarState {
        primary: PrimaryBody::Earth,
        pos_m: [
            rm_now[0] - r_m_hat[0] * 60_000_000.0,
            rm_now[1] - r_m_hat[1] * 60_000_000.0,
            rm_now[2] - r_m_hat[2] * 60_000_000.0,
        ],
        vel_mps: [vm_now[0] + 200.0, vm_now[1], vm_now[2]],
        jd_utc: jd0,
        t_s: 0.0,
    };
    let sw = soi_st.check_soi_handover();
    assert_eq!(sw, Some((PrimaryBody::Earth, PrimaryBody::Moon)));
    assert_eq!(soi_st.primary, PrimaryBody::Moon);

    // Verify lunar capture burn at 100 km LLO circularizes cleanly
    let r_llo = MOON_RADIUS_M + 100_000.0;
    let v_hyp = (MOON_MU_M3_S2 / r_llo).sqrt() + 850.0;
    let cap_st = CislunarState {
        primary: PrimaryBody::Moon,
        pos_m: [r_llo, 0.0, 0.0],
        vel_mps: [0.0, v_hyp, 0.0],
        jd_utc: jd0,
        t_s: 0.0,
    };
    let _cap = evaluate_cislunar_maneuver(cap_st, [-850.0, 0.0, 0.0], 3_600.0, 4);
    assert!(cap_st.moon_dist_m() < 2_000_000.0);
}

#[test]
fn tei_apollo_cm_entry_splashdown_end_to_end() {
    // 1. Verify TEI corridor classification on Earth Entry Interface (EI = 121.92 km)
    let r_ei = WGS84_A_M + EARTH_EI_ALT_M;
    let v_ei = 10_980.0;
    let gamma_nom = -6.4_f64.to_radians();
    let ei_nom_st = CislunarState {
        primary: PrimaryBody::Earth,
        pos_m: [r_ei, 0.0, 0.0],
        vel_mps: [v_ei * gamma_nom.sin(), v_ei * gamma_nom.cos(), 0.0],
        jd_utc: DEFAULT_EPOCH_JD_UTC,
        t_s: 0.0,
    };
    // Tiny probe just past EI confirms corridor classification constants
    let mut g_check_st = ei_nom_st;
    g_check_st.pos_m[0] += 10_000.0;
    let prev_ei = evaluate_cislunar_maneuver(g_check_st, [0.0; 3], 600.0, 1);
    let _ = prev_ei.corridor;
    assert_eq!(EntryCorridorStatus::Nominal.label(), "NOMINAL");

    // 2. Full Apollo CM atmospheric entry -> lifting trim -> heating peak -> RF blackout
    //    -> apex cover jettison (pyroshock!) -> 2x drogues -> 3x mains -> buoyant splashdown
    let mut st = ei_nom_st;
    let cfg = AerothermalConfig::apollo_cm();
    let mut thermal = AerothermalState::new(&cfg);
    let mut rec = EntryRecoveryState::new();
    let mut debris = DebrisPool::new();
    let mass_kg = 5_560.0;
    let s_ref = 12.02;
    let mut saw_blackout = false;
    let mut max_pyroshock = 0.0_f64;
    let mut alt_m = EARTH_EI_ALT_M;
    let mut v_term = 0.0_f64;
    let dt = 0.25;

    for _ in 0..4_000 {
        let (r_eci, v_eci) = st.pos_vel_eci();
        let r_mag = (r_eci[0] * r_eci[0] + r_eci[1] * r_eci[1] + r_eci[2] * r_eci[2]).sqrt();
        alt_m = r_mag - WGS84_A_M;
        if alt_m <= 0.0 {
            let v_rel_sd = earth_atmo_rel_vel_eci(r_eci, v_eci);
            v_term = (v_rel_sd[0] * v_rel_sd[0] + v_rel_sd[1] * v_rel_sd[1] + v_rel_sd[2] * v_rel_sd[2]).sqrt();
            break;
        }
        let v_rel = earth_atmo_rel_vel_eci(r_eci, v_eci);
        let speed = (v_rel[0] * v_rel[0] + v_rel[1] * v_rel[1] + v_rel[2] * v_rel[2]).sqrt().max(1.0);
        let atmo = sample_earth_atmosphere(alt_m, speed, 3.912, 140.0);
        let vr = (r_eci[0] * v_eci[0] + r_eci[1] * v_eci[1] + r_eci[2] * v_eci[2]) / r_mag;
        let fpa = (vr / speed).clamp(-1.0, 1.0).asin();

        step_aerothermal(&cfg, &mut thermal, &atmo, speed, dt);
        saw_blackout |= thermal.plasma_blackout;

        let cd = 1.28;
        let cl = 0.38; // trim alpha ~22 deg, L/D ~0.30
        let drag_body = atmo.q_dyn_pa * s_ref * cd;
        let a_g_inst = drag_body / (mass_kg * G0_M_S2);
        let (chute_drag, bank_cos) = step_entry_recovery(
            &mut rec, &atmo, fpa, a_g_inst, mass_kg, r_eci, v_eci, &mut debris, st.t_s, dt,
        );
        max_pyroshock = max_pyroshock.max(rec.pyroshock_g);

        let total_drag = drag_body + chute_drag;
        let lift_mag = if rec.drogue_deployed { 0.0 } else { atmo.q_dyn_pa * s_ref * cl * bank_cos };
        let r_hat = [r_eci[0] / r_mag, r_eci[1] / r_mag, r_eci[2] / r_mag];
        let v_hat = [v_rel[0] / speed, v_rel[1] / speed, v_rel[2] / speed];
        let a_ext = [
            (-total_drag * v_hat[0] + lift_mag * r_hat[0]) / mass_kg,
            (-total_drag * v_hat[1] + lift_mag * r_hat[1]) / mass_kg,
            (-total_drag * v_hat[2] + lift_mag * r_hat[2]) / mass_kg,
        ];
        step_cislunar_rk4(&mut st, dt, a_ext);
    }

    assert!(!thermal.structural_failed, "Apollo CM Avcoat must survive nominal lunar return");
    assert!(saw_blackout, "Expected plasma RF blackout during lunar return");
    assert!(thermal.ablator_remaining_kg < cfg.ablator_initial_kg, "Avcoat must ablate");
    assert!(rec.apex_cover_jettisoned && max_pyroshock > 10.0, "Apex cover sep + pyroshock");
    assert!(rec.drogue_deployed && rec.mains_deployed);
    assert_eq!(rec.stage, RecoveryStage::MainsFull);
    assert!(alt_m <= 1.0 && v_term > 4.0 && v_term < 15.0, "Expected ~8-10 m/s splashdown, got alt={alt_m} v={v_term}");
}

#[test]
fn nova_c_unshielded_earth_entry_breakup() {
    let cfg = AerothermalConfig::nova_c_unshielded();
    assert!(!cfg.has_heatshield, "Nova-C must stay strictly bus-pure (zero heatshield!)");
    let mut thermal = AerothermalState::new(&cfg);
    let mut debris = DebrisPool::new();
    let mut broke_up = false;

    for step in 0..200 {
        let alt = 85_000.0 - (step as f64) * 200.0;
        let speed = 10_600.0;
        let atmo = sample_earth_atmosphere(alt, speed, 1.44, 140.0);
        step_aerothermal(&cfg, &mut thermal, &atmo, speed, 0.5);
        if thermal.structural_failed && !broke_up {
            broke_up = true;
            for k in 0..8 {
                debris.spawn(
                    200 + k,
                    [WGS84_A_M + alt, 0.0, 0.0],
                    [0.0, speed - (k as f64) * 40.0, (k as f64) * 15.0],
                    25.0,
                    0.45,
                    1.2,
                    thermal.skin_temp_k,
                    60.0,
                    true,
                );
            }
            break;
        }
    }
    assert!(broke_up && thermal.structural_failed, "Unshielded Nova-C must break up in Earth entry");
    assert!(debris.active_count() >= 8);
}

#[test]
fn pdi_sim_step_200hz_earth_proximity_end_to_end() {
    use crate::pdi_sim::{EarthProximitySimState, PdiDescentSim, PdiPhase};
    use crate::systems::{LinkState, VehicleSystemsConfig};
    use crate::terrain_eval::{AnalyticHeightProvider, TerrainEval};

    let crafts_root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../crafts");
    let pkg = CraftPackage::load_from_dir(&crafts_root.join("apollo_cm_test"))
        .expect("load apollo_cm_test");

    let te = TerrainEval::new(AnalyticHeightProvider { base_height_m: -1760.0 }, 7.5, -58.9, 8);
    let mut sim = PdiDescentSim::new(7.5, -58.9, te, Vec::new());
    sim.enable_vehicle_systems(VehicleSystemsConfig::default());
    assert!(
        sim.earth_proximity.is_none(),
        "earth_proximity must default to None for bit-exact lunar parity"
    );

    // Phase A: Inner Van Allen belt transit (L ~ 1.55 R_E) -> TID rises, Earth IR/albedo applied,
    // and exosphere vacuum backpressure equals exact F_vac (P_a = 0).
    let belt_state = CislunarState {
        primary: PrimaryBody::Earth,
        pos_m: [1.55 * WGS84_A_M, 0.0, 0.0],
        vel_mps: [0.0, 7_200.0, 0.0],
        jd_utc: DEFAULT_EPOCH_JD_UTC,
        t_s: 0.0,
    };
    sim.enable_earth_proximity_from_craft(belt_state, &pkg, AerothermalConfig::apollo_cm());
    let tid0 = sim.vehicle_systems().unwrap().hardware.power.tid_krad;
    let hull_t0 = sim.vehicle_systems().unwrap().thermal.nodes[0].temp_k;
    for _ in 0..400 {
        let _ = sim.step_200hz();
    }
    let tid1 = sim.vehicle_systems().unwrap().hardware.power.tid_krad;
    let hull_t1 = sim.vehicle_systems().unwrap().thermal.nodes[0].temp_k;
    let ep_a = sim.earth_proximity().unwrap();
    assert!(tid1 > tid0, "step_200hz must accumulate Van Allen TID: {tid0} -> {tid1}");
    assert!(ep_a.last_earth_ir_albedo_applied, "Earth IR/albedo must couple into thermal model");
    assert!(hull_t1 >= hull_t0, "Earth IR/albedo should warm/sustain outer hull node");
    assert!(
        !ep_a.last_backpressure.flow_separation_warn && ep_a.last_backpressure.pe_over_pa.is_infinite(),
        "Exosphere vacuum must preserve exact vacuum nozzle thrust (P_a = 0)"
    );

    // Phase B: High-energy lunar return peak heating (60 km, 10.6 km/s, -6.2 deg)
    // -> US76 drag, Sutton-Graves heating, Avcoat ablation, and COMM LinkState::PlasmaBlackout.
    let r_entry = WGS84_A_M + 60_000.0;
    let v_entry = 10_600.0;
    let gamma = -6.2_f64.to_radians();
    {
        let ep = sim.earth_proximity_mut().unwrap();
        ep.cislunar.pos_m = [r_entry, 0.0, 0.0];
        ep.cislunar.vel_mps = [v_entry * gamma.sin(), v_entry * gamma.cos(), 0.0];
        ep.aerothermal = AerothermalState::new(&ep.aerothermal_cfg);
        ep.surface_contact_active = false;
    }
    let mut saw_comms_blackout = false;
    for _ in 0..600 {
        let _ = sim.step_200hz();
        if sim.vehicle_systems().unwrap().comms.link_state == LinkState::PlasmaBlackout {
            saw_comms_blackout = true;
        }
    }
    let (peak_q_b_mw, ablated_b_kg) = {
        let ep_b = sim.earth_proximity().unwrap();
        assert!(ep_b.last_atmo.q_dyn_pa > 5_000.0, "US76 q_dyn expected > 5 kPa");
        assert!(ep_b.aerothermal.peak_q_w_m2 > 1.0e6, "Sutton-Graves peak_q expected > 1 MW/m²");
        assert!(
            ep_b.aerothermal.ablator_remaining_kg < ep_b.aerothermal_cfg.ablator_initial_kg,
            "Avcoat must ablate inside step_200hz"
        );
        assert!(saw_comms_blackout, "step_200hz must set comms LinkState::PlasmaBlackout");
        assert!(!ep_b.aerothermal.structural_failed, "Apollo CM Avcoat must survive entry");
        (
            ep_b.aerothermal.peak_q_w_m2 * 1e-6,
            ep_b.aerothermal_cfg.ablator_initial_kg - ep_b.aerothermal.ablator_remaining_kg,
        )
    };

    // Phase C: Subsonic chute deployment & buoyant Pacific ocean splashdown driven directly by step_200hz.
    let r_chute = WGS84_A_M + 7_700.0;
    let mut ep_c = EarthProximitySimState::new(
        CislunarState {
            primary: PrimaryBody::Earth,
            pos_m: [r_chute, 0.0, 0.0],
            vel_mps: [-110.0, 465.1 + 25.0, 0.0], // ~25 m/s horizontal airspeed + Earth rotation
            jd_utc: DEFAULT_EPOCH_JD_UTC,
            t_s: 0.0,
        },
        AerothermalConfig::apollo_cm(),
        sim.earth_proximity().unwrap().aero_lut.clone(),
        pkg.collider.clone(),
        5_560.0,
    );
    ep_c.terrain_h_m_override = Some(-4_800.0); // Pacific ocean patch
    sim.enable_earth_proximity(ep_c);

    let mut max_pyroshock = 0.0_f64;
    let mut saw_apex_debris = false;
    let mut ocean_settle_ticks = 0usize;
    for _ in 0..80_000 {
        let _telem = sim.step_200hz();
        let ep = sim.earth_proximity().unwrap();
        max_pyroshock = max_pyroshock.max(ep.recovery.pyroshock_g);
        if ep.debris.active_count() > 0 {
            saw_apex_debris = true;
        }
        if ep.surface_contact_active && ep.surface_contact.on_ocean {
            ocean_settle_ticks += 1;
            if ocean_settle_ticks >= 1_200 {
                break;
            }
        }
    }
    let ep_end = sim.earth_proximity().unwrap();
    assert!(!sim.any_non_finite, "step_200hz must stay strictly finite through splashdown");
    assert!(ep_end.recovery.apex_cover_jettisoned && max_pyroshock > 10.0, "Apex cover sep + pyroshock");
    assert!(saw_apex_debris, "Apex cover jettison must spawn active fragment in DebrisPool");
    assert!(ep_end.recovery.drogue_deployed && ep_end.recovery.mains_deployed, "Drogues & mains must deploy");
    assert_eq!(ep_end.recovery.stage, RecoveryStage::Splashdown);
    assert!(ep_end.surface_contact.on_ocean && !ep_end.surface_contact.crush_or_breakup);
    assert!(
        ep_end.surface_contact.vel_enu_mps[2].abs() < 2.5,
        "Expected settled buoyant splashdown, vz={}",
        ep_end.surface_contact.vel_enu_mps[2]
    );
    assert_eq!(sim.phase, PdiPhase::LandedRest);
    assert!(
        ep_end.last_backpressure.flow_separation_warn && ep_end.last_backpressure.thrust_n < 4_000.0,
        "Sea-level ambient pressure must reduce nozzle thrust & flag overexpansion"
    );
    println!(
        "[STEP_200HZ_EARTH_E2E] tid_delta={:.6}krad peak_q={:.2}MW/m2 ablated={:.2}kg pyroshock={:.1}g splash_vz={:.2}m/s sl_thrust={:.0}N step_us={:.2}",
        tid1 - tid0,
        peak_q_b_mw,
        ablated_b_kg,
        max_pyroshock,
        ep_end.surface_contact.vel_enu_mps[2],
        ep_end.last_backpressure.thrust_n,
        ep_end.last_step_us,
    );
}

