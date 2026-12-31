//! Phase 10 Stage 1 comprehensive automated verification suite.

use crate::constants::{MOON_MU_M3_S2, MOON_RADIUS_M};
use crate::contact::{
    bekker_wong_sinkage_m, evaluate_bekker_strut_loads, BekkerWongParams, RegolithSoilPreset,
};
use crate::craft::CraftPackage;
use crate::ephemeris::julian_day_utc;
use crate::flight_computer::bus::{BusPriority, VirtualBusState};
use crate::flight_computer::ekf::{ImuPacket, OnboardEkf};
use crate::flight_computer::{FlightComputerBackend, YaAgcAdapter, YaAgcConfig, YaAgcStatus};
use crate::gravity::LunarHarmonicsTable;
use crate::hil::{HilActuatorCommand, HilBridgeConfig, HilResponse, HilServer, HilTelemetryPacket};
use crate::maneuver::{
    evaluate_maneuver_node, solve_loi_capture, solve_tei_escape, solve_tli_injection, SoiCrossing,
};
use crate::monte_carlo::{run_monte_carlo, MonteCarloConfig};
use crate::nbody::{
    correct_periodic_halo, jacobi_constant, lagrange_points, propagate_cr3bp, NBodyConfig,
    NBodyPropagator, OrbitProfilePreset, MU_EARTH_MOON,
};
use crate::systems::campaign_contract::VehicleSpec;
use crate::systems::comms::{
    CommandQueueStatus, GroundCommandKind, GroundCommandQueue, LinkState,
};
use crate::systems::eps::{EpsState, EpsStepInput, FuseState, PowerBranchId};
use crate::systems::health::{DustContaminationState, SpaceEnvironmentState};
use crate::systems::plumbing::PlumbingGraph;
use crate::systems::propulsion_sys::{CryoSpecies, CryoTank, PressurizationSystem, Valve};
use crate::systems::{CommsTxMode, RealismPreset};
use fc_yocto::bridge::{discover_local_yocto_image, YoctoQemuBridge};
use fc_yocto::fswd::YoctoVmConfig;
use std::io::{BufRead, BufReader, Write};
use std::net::TcpStream;
use std::path::Path;
use std::time::{Duration, Instant};

fn raan_rad(r: [f64; 3], v: [f64; 3]) -> f64 {
    let hx = r[1] * v[2] - r[2] * v[1];
    let hy = r[2] * v[0] - r[0] * v[2];
    let nx = -hy;
    let ny = hx;
    ny.atan2(nx)
}

#[test]
fn phase10_gravity_harmonics_precession_cr3bp_jacobi_and_perf() {
    // 1. Verify TOML and CSV loaders both work cleanly
    let table = LunarHarmonicsTable::builtin_grgm1200();
    assert!(table.max_degree >= 8);
    assert!(table.mascons.len() >= 6);
    let csv = "# LP165P sample
n,m,c,s
2,0,-9.08843393474243e-5,0.0
2,2,3.46730964706963e-5,9.07918983437229e-10
";
    let csv_tbl = LunarHarmonicsTable::from_csv_str(csv, MOON_MU_M3_S2, 1_738_000.0, true, vec![])
        .expect("CSV parse");
    assert_eq!(csv_tbl.max_degree, 2);

    // 2. 14-day inclined lunar orbit: J2/C22 + mascons + 3rd-body precesses RAAN vs flat Keplerian
    let r_alt = MOON_RADIUS_M + 120_000.0;
    let v_circ = (MOON_MU_M3_S2 / r_alt).sqrt();
    let inc = 52.0_f64.to_radians();
    let r0 = [r_alt, 0.0, 0.0];
    let v0 = [0.0, v_circ * inc.cos(), v_circ * inc.sin()];
    let jd0 = julian_day_utc(2026, 12, 31, 0, 0, 0.0);

    let kep_prop = NBodyPropagator::new(NBodyConfig::default()); // degree 0 point mass
    let pert_prop = NBodyPropagator::new(NBodyConfig {
        harmonics_degree: 8,
        include_mascons: true,
        lunar_sidereal_rotation: true,
        include_earth_3rd_body: true,
        include_sun_3rd_body: true,
        include_srp: true,
        ..Default::default()
    });

    let mut rk = r0;
    let mut vk = v0;
    let mut rp = r0;
    let mut vp = v0;
    let dt = 120.0; // 2 min step -> 10080 steps = 14 days
    let steps = (14 * 86_400) / 120;
    for i in 0..steps {
        let t = i as f64 * dt;
        (rk, vk) = kep_prop.step_rk4(rk, vk, jd0, t, dt);
        (rp, vp) = pert_prop.step_rk4(rp, vp, jd0, t, dt);
    }
    let raan0 = raan_rad(r0, v0);
    let d_raan_kep = (raan_rad(rk, vk) - raan0).abs();
    let d_raan_pert = (raan_rad(rp, vp) - raan0).abs();
    assert!(
        d_raan_kep < 1e-4,
        "Keplerian RAAN should stay flat, got {d_raan_kep} rad"
    );
    assert!(
        d_raan_pert > 5e-3,
        "J2/C22 + mascons + 3rd-body must precess RAAN over 14 days, got {d_raan_pert} rad"
    );

    // 3. CR3BP Lagrange points + Jacobi constant conservation < 1e-6 over multi-period NRHO & Halo
    let lp = lagrange_points(MU_EARTH_MOON);
    assert!(lp.l1[0] > 0.80 && lp.l1[0] < 0.88);
    assert!(lp.l2[0] > 1.12 && lp.l2[0] < 1.19);
    for preset in [OrbitProfilePreset::L2Southern9To2Nrho, OrbitProfilePreset::L1Halo] {
        let (s0, period) = preset.cr3bp_initial_state();
        let c0 = jacobi_constant(s0, MU_EARTH_MOON);
        let sf = propagate_cr3bp(s0, 2.0 * period, 0.002, MU_EARTH_MOON);
        let cf = jacobi_constant(sf, MU_EARTH_MOON);
        let drift = (cf - c0).abs();
        assert!(
            drift < 1e-6,
            "{preset:?} Jacobi constant drift {drift:.2e} exceeded 1e-6"
        );
    }
    // Differential corrector sanity check
    let (h0, hp) = OrbitProfilePreset::L1Halo.cr3bp_initial_state();
    let (hc, t_corr) = correct_periodic_halo(h0, 0.5 * hp, MU_EARTH_MOON, 6);
    assert!(t_corr > 1.0 && hc.r[0].is_finite() && hc.v[1].is_finite());

    // 4. 1000x warp step cost (< 0.40 ms p95)
    let mut times_us = Vec::with_capacity(200);
    let mut rt = r0;
    let mut vt = v0;
    for i in 0..200 {
        let t0 = Instant::now();
        // 1000x warp at 60 FPS -> ~16.67 s sim step
        (rt, vt) = pert_prop.step_rk4(rt, vt, jd0, i as f64 * 16.67, 16.67);
        times_us.push(t0.elapsed().as_secs_f64() * 1e6);
    }
    times_us.sort_by(|a, b| a.total_cmp(b));
    let p95_ms = times_us[(times_us.len() * 95) / 100] / 1000.0;
    assert!(
        p95_ms < 0.40,
        "1000x warp N-body+harmonics+mascon p95={p95_ms:.4} ms exceeded 0.40 ms"
    );
}

#[test]
fn phase10_maneuver_planner_and_deterministic_monte_carlo() {
    // 1. LOI capture from hyperbolic perilune to 100 km circular
    let r_pe = [MOON_RADIUS_M + 100_000.0, 0.0, 0.0];
    let v_hyp = [0.0, 2_550.0, 0.0]; // hyperbolic approach at 100 km perilune
    let loi = solve_loi_capture(r_pe, v_hyp, 0.0, 100_000.0);
    let prev_imp = evaluate_maneuver_node(r_pe, v_hyp, 0.0, &loi, 1_800.0, 3_500.0, 335.0, 48);
    assert_eq!(prev_imp.soi_crossing, SoiCrossing::LunarCapture);
    assert!(
        (prev_imp.post_apoapsis_alt_m - 100_000.0).abs() < 250.0,
        "LOI target Ap=100km, got {:.1} m",
        prev_imp.post_apoapsis_alt_m
    );
    assert!(
        (prev_imp.post_periapsis_alt_m - 100_000.0).abs() < 250.0,
        "LOI target Pe=100km, got {:.1} m",
        prev_imp.post_periapsis_alt_m
    );

    // Finite-burn evaluation produces finite post-burn elements & positive burn duration
    let mut loi_fin = loi.clone();
    loi_fin.finite_burn = true;
    let prev_fin = evaluate_maneuver_node(r_pe, v_hyp, 0.0, &loi_fin, 1_800.0, 3_500.0, 335.0, 32);
    assert!(prev_fin.burn_duration_s > 10.0 && prev_fin.post_eccentricity < 1.0);

    // 2. TEI escape from 100 km circular LLO
    let v_circ = [0.0, (MOON_MU_M3_S2 / (MOON_RADIUS_M + 100_000.0)).sqrt(), 0.0];
    let tei = solve_tei_escape(r_pe, v_circ, 0.0, 850.0);
    let prev_tei = evaluate_maneuver_node(r_pe, v_circ, 0.0, &tei, 1_200.0, 3_500.0, 335.0, 32);
    assert_eq!(prev_tei.soi_crossing, SoiCrossing::LunarEscape);

    // 3. TLI reference delta-V from 200 km LEO to 384,400 km
    let dv_tli = solve_tli_injection(200_000.0, 384_400_000.0);
    assert!(dv_tli > 3_050.0 && dv_tli < 3_250.0, "TLI dV={dv_tli:.1} m/s");

    // 4. Deterministic Monte Carlo 3-sigma ellipse reproducibility
    let cfg = MonteCarloConfig {
        num_runs: 250,
        seed: 42_007,
        ..Default::default()
    };
    let (r1, s1) = run_monte_carlo(&cfg);
    let (_r2, s2) = run_monte_carlo(&cfg);
    assert_eq!(r1.len(), 250);
    assert_eq!(s1.semi_major_m.to_bits(), s2.semi_major_m.to_bits());
    assert_eq!(s1.semi_minor_m.to_bits(), s2.semi_minor_m.to_bits());
    assert_eq!(s1.azimuth_deg.to_bits(), s2.azimuth_deg.to_bits());
    assert!(s1.semi_major_m.is_finite() && s1.semi_major_m > s1.semi_minor_m && s1.semi_minor_m > 0.0);
    assert!(r1.iter().all(|r| r.miss_m.is_finite() && r.tilt_deg.is_finite()));
}

#[test]
fn phase10_two_zone_cryo_2rc_battery_and_bekker_wong() {
    // 1. Two-zone cryo stratification + settling-pulse pressure drop
    let mut tank = CryoTank::new(
        "lox_main",
        CryoSpecies::Lox,
        420.0,
        3.5,
        0.12,
        12.0,
        0.55,
        92.0,
        [0.0, 0.0, 0.1],
        [1.0, 0.0, 0.0],
    );
    tank.recompute_pressure();
    // Zero-g coast builds thermal stratification
    for _ in 0..40 {
        tank.step_stratification(45.0, 0.0, 30.0, true);
    }
    assert!(
        tank.surface_film_temp_k > tank.temp_k + 2.0,
        "expected warm stratified film, bulk={} film={}",
        tank.temp_k,
        tank.surface_film_temp_k
    );
    let p_strat = tank.pressure_bar;
    // +H settling pulse triggers convective mixing & condensation pressure drop
    tank.step_stratification(45.0, 1.5, 4.0, true);
    assert!(
        tank.pressure_bar < p_strat && tank.last_strat_mix_dp_bar < 0.0,
        "settling pulse must shift stratified pressure down: before={p_strat:.4} after={:.4} dp={:.4}",
        tank.pressure_bar,
        tank.last_strat_mix_dp_bar
    );

    // Valve cold sluggishness & COPV safety factor & plumbing cavitation
    let mut v = Valve::open("ox_main");
    v.set_commanded_open(false);
    v.step_actuation(0.05, 95.0); // cryogenic cold sluggishness
    assert!(v.position > 0.0 && v.position < 1.0, "expected partial travel, pos={}", v.position);
    let press = PressurizationSystem::from_spec(&VehicleSpec::nova_c());
    assert!(press.copv_safety_factor() >= 2.0);
    let mut plumb = PlumbingGraph::nova_c_default();
    let cd_cav = plumb.segments[1].update_cavitation(1.15, 1.12, 1140.0);
    assert!(cd_cav < 0.95, "low NPSH should attenuate Cd, got {cd_cav}");

    // 2. 2-RC Thevenin battery sag & recovery + Bus A/B tie + one-shot fuse
    let mut eps = EpsState::from_spec(&VehicleSpec::nova_c());
    let base_inp = EpsStepInput {
        sun_dir_body: [0.0, 1.0, 0.0],
        eclipse_vis: 0.0, // in eclipse so battery carries full load
        array_temp_k: 180.0,
        battery_temp_k: 285.0,
        heater_demand_w: 20.0,
        cryocooler_demand_w: 0.0,
        comms_mode: CommsTxMode::Standby,
        alt_agl_m: 50_000.0,
        active_rcs_count: 0,
        main_thrusting: false,
        gimbal_activity: 0.0,
        met_s: 0.0,
    };
    eps.step(1.0, RealismPreset::Realistic, base_inp);
    let v_idle = eps.battery.bus_voltage_v;

    // Peak TVC + RCS + HighRateTx spike
    let spike_inp = EpsStepInput {
        comms_mode: CommsTxMode::HighRateTx,
        active_rcs_count: 6,
        main_thrusting: true,
        gimbal_activity: 1.0,
        alt_agl_m: 2_000.0,
        ..base_inp
    };
    for _ in 0..10 {
        eps.step(0.5, RealismPreset::Realistic, spike_inp);
    }
    let v_sag = eps.battery.bus_voltage_v;
    assert!(
        v_sag < v_idle - 0.15 && eps.battery.v_rc1_v > 0.05,
        "expected fast R0 + V_rc1 sag: idle={v_idle:.3}V sag={v_sag:.3}V v_rc1={:.3}V",
        eps.battery.v_rc1_v
    );

    // Drop back to idle -> voltage recovers smoothly
    for _ in 0..12 {
        eps.step(1.0, RealismPreset::Realistic, base_inp);
    }
    assert!(
        eps.battery.bus_voltage_v > v_sag + 0.05,
        "expected polarization recovery: sag={v_sag:.3}V recovered={:.3}V",
        eps.battery.bus_voltage_v
    );

    // One-shot pyro fuse cannot be reset once blown
    if let Some(b) = eps.breakers.get_mut(&PowerBranchId::Payload) {
        b.is_one_shot_fuse = true;
        b.fuse = FuseState::Blown;
    }
    assert!(!eps.reset_breaker(PowerBranchId::Payload));

    // Diode-OR Bus A/B backup through BusTie
    eps.bus_a_online = false;
    eps.bus_b_online = true;
    eps.bus_tie_closed = true;
    eps.step(0.1, RealismPreset::Realistic, base_inp);
    assert!(eps.bus_a_voltage_v > 20.0 && eps.bus_a_voltage_v < eps.bus_b_voltage_v);

    // 3. Bekker-Wong loose mare vs firm highland sinkage + strut loads + dust/SPE
    let mare = BekkerWongParams::from_preset(RegolithSoilPreset::SoftMare);
    let highland = BekkerWongParams::from_preset(RegolithSoilPreset::FirmHighland);
    let z_mare = bekker_wong_sinkage_m(650.0, &mare);
    let z_high = bekker_wong_sinkage_m(650.0, &highland);
    assert!(
        z_mare > z_high * 2.0,
        "loose mare ({z_mare:.4} m) must sink deeper than firm highland ({z_high:.4} m)"
    );
    let struts = evaluate_bekker_strut_loads([650.0; 6], 0.25, &mare);
    assert!(struts[0].safety_factor > 1.0 && struts[0].axial_stress_mpa > 0.0);

    let mut dust = DustContaminationState::default();
    dust.step_plume_dust(4.0, 3_200.0, 6.0);
    assert!(dust.optical_transmission < 1.0 && dust.pv_output_factor < 1.0);
    let mut env = SpaceEnvironmentState::default();
    env.spe_active = true;
    env.spe_flux_pfu = 5_000.0;
    let _ = env.step(true, 0.8, 1.0);
    assert!(env.earthshine_flux_w_m2 > 0.2 && env.seu_rate_per_s > 1e-3);
}

#[test]
fn phase10_ekf_edac_light_time_yocto_prompt_reload_hil_and_yaagc() {
    // 1. Onboard EKF drift under IMU bias + blinded Star Tracker, then convergence on re-acquisition
    let truth_q = [1.0, 0.0, 0.0, 0.0];
    let mut ekf = OnboardEkf::from_initial([MOON_RADIUS_M + 15_000.0, 0.0, 0.0], [0.0, 1600.0, 0.0], truth_q);
    let biased_imu = ImuPacket {
        omega_body_rad_s: [0.015, -0.01, 0.008], // uncompensated gyro bias while true omega = 0
        specific_force_body_m_s2: [0.0, 0.0, 0.0],
        lever_arm_body_m: [0.1, 0.0, 0.3],
    };
    for _ in 0..40 {
        ekf.predict_imu(&biased_imu, [-1.6, 0.0, 0.0], 0.1);
        ekf.update_star_tracker(truth_q, true, 0.1); // blinded!
    }
    let err_blinded = ekf.attitude_error_rad(truth_q);
    assert!(
        err_blinded > 0.05,
        "EKF should drift under gyro bias while Star Tracker blinded, err={err_blinded:.4} rad"
    );
    // Re-acquire Star Tracker
    for _ in 0..12 {
        ekf.predict_imu(&biased_imu, [-1.6, 0.0, 0.0], 0.1);
        ekf.update_star_tracker(truth_q, false, 0.1);
    }
    let err_reacq = ekf.attitude_error_rad(truth_q);
    assert!(
        err_reacq < err_blinded * 0.25,
        "EKF should converge on Star Tracker re-acquisition: blinded={err_blinded:.4} reacq={err_reacq:.4}"
    );

    // 2. EDAC CE scrub vs UE reboot + bus arbitration
    let mut bus = VirtualBusState::default();
    bus.inject_edac_ce();
    assert_eq!(bus.edac.ce_count, 1);
    assert_eq!(bus.edac.reboot_count, 0);
    assert!(!bus.edac.take_pending_reboot());
    bus.inject_edac_ue();
    assert_eq!(bus.edac.ue_count, 1);
    assert_eq!(bus.edac.reboot_count, 1);
    assert!(bus.edac.take_pending_reboot());
    assert!(bus.arbitrate_frame(BusPriority::Critical) < bus.arbitrate_frame(BusPriority::Telemetry));

    // 3. Light-time command queue (~1.28 s delay + OCCULTED block + Direct Local Override)
    let mut q = GroundCommandQueue::default();
    let c1 = q.enqueue(GroundCommandKind::Chill, 10.0, 1.28, LinkState::HgaLock);
    assert_eq!(c1.status, CommandQueueStatus::InFlight);
    assert!(q.poll_ready(10.8, LinkState::HgaLock).is_empty());
    let ready = q.poll_ready(11.30, LinkState::HgaLock);
    assert_eq!(ready.len(), 1);
    assert_eq!(ready[0].status, CommandQueueStatus::Delivered);

    let c_occ = q.enqueue(GroundCommandKind::Settle, 12.0, 1.28, LinkState::Occulted);
    assert_eq!(c_occ.status, CommandQueueStatus::BlockedOcculted);
    assert_eq!(q.blocked_count, 1);

    q.direct_local_override = true;
    let c_loc = q.enqueue(GroundCommandKind::FswReload, 13.0, 1.28, LinkState::Occulted);
    assert_eq!(c_loc.status, CommandQueueStatus::DirectLocal);
    assert_eq!(q.poll_ready(13.0, LinkState::Occulted).len(), 1);

    // 4. Yocto prompt echo fix + fswctl reload + SSR ring buffer
    let mut vm_cfg = YoctoVmConfig::default();
    vm_cfg.hostname = "nova-c-fcc".to_owned();
    vm_cfg.app_user = "fsw".to_owned();
    vm_cfg.default_login_user = "fsw".to_owned();
    let bridge = YoctoQemuBridge::start_with_config(vm_cfg, None).expect("yocto bridge");
    bridge.send_console_command("whoami");
    bridge.send_console_command("fswctl reload");
    bridge.send_console_command("ssr status");
    bridge.flush_wait(Duration::from_millis(500));
    let snap = bridge.snapshot();
    assert!(
        snap.console_lines.iter().any(|l| l.contains("fsw@nova-c-fcc:~$ whoami")),
        "expected configured fsw@nova-c-fcc prompt, got: {:?}",
        snap.console_lines
    );
    assert!(
        !snap.console_lines.iter().any(|l| l.contains("root@cislunar-fcc")),
        "stale root@cislunar-fcc prompt must not appear: {:?}",
        snap.console_lines
    );
    assert!(
        snap.console_lines.iter().any(|l| l.contains("reload #1")),
        "expected fswctl reload output, got: {:?}",
        snap.console_lines
    );
    let _disc = discover_local_yocto_image();

    // 5. Opt-in HIL bridge: disabled by default, rejects bad auth/framing, accepts valid PD hover roundtrip
    let def_hil = HilBridgeConfig::default();
    assert!(!def_hil.enabled);
    assert!(HilServer::start_if_enabled(&def_hil).unwrap().is_none());

    let hil_cfg = HilBridgeConfig {
        enabled: true,
        port: 0, // OS-assigned ephemeral localhost port
        auth_token: "test-secret-10".to_owned(),
    };
    let srv = HilServer::start_if_enabled(&hil_cfg).unwrap().expect("hil started");
    srv.publish_telemetry(HilTelemetryPacket {
        seq: 1,
        alt_agl_m: 20.0,
        vs_mps: -1.2,
        bus_voltage_v: 28.2,
        ..Default::default()
    });
    let mut sock = TcpStream::connect(srv.addr).expect("connect hil");
    let mut reader = BufReader::new(sock.try_clone().unwrap());
    let mut line = String::new();

    // Bad framing
    sock.write_all(b"{not valid json
").unwrap();
    reader.read_line(&mut line).unwrap();
    let r_bad: HilResponse = serde_json::from_str(&line).unwrap();
    assert!(!r_bad.ok && r_bad.error.as_deref() == Some("malformed_json"));

    // Bad auth token
    line.clear();
    let bad_auth = HilActuatorCommand {
        token: "wrong".to_owned(),
        seq: 1,
        throttle: 0.5,
        ..Default::default()
    };
    sock.write_all(format!("{}
", serde_json::to_string(&bad_auth).unwrap()).as_bytes()).unwrap();
    reader.read_line(&mut line).unwrap();
    let r_unauth: HilResponse = serde_json::from_str(&line).unwrap();
    assert!(!r_unauth.ok && r_unauth.error.as_deref() == Some("unauthorized"));

    // Valid authenticated PD hover roundtrip
    line.clear();
    let ok_cmd = HilActuatorCommand {
        token: "test-secret-10".to_owned(),
        seq: 2,
        throttle: 0.58,
        ..Default::default()
    };
    sock.write_all(format!("{}
", serde_json::to_string(&ok_cmd).unwrap()).as_bytes()).unwrap();
    reader.read_line(&mut line).unwrap();
    let r_ok: HilResponse = serde_json::from_str(&line).unwrap();
    assert!(r_ok.ok);
    assert!((r_ok.telemetry.unwrap().alt_agl_m - 20.0).abs() < 1e-6);
    let polled = srv.poll_command(&mut bus).expect("polled cmd");
    assert!((polled.throttle - 0.58).abs() < 1e-6);
    let (acc, rej_a, rej_f) = srv.stats();
    assert_eq!((acc, rej_a, rej_f), (1, 1, 1));

    // 6. yaAGC graceful fallback + apollo_lm_block2 craft load
    let yaagc = YaAgcAdapter::connect_or_fallback(YaAgcConfig {
        binary_path: Some("/tmp/does_not_exist_yaagc".to_owned()),
        rom_path: Some("/tmp/does_not_exist_rom".to_owned()),
        port: 19698,
    });
    assert!(matches!(yaagc.status, YaAgcStatus::MissingBinary(_) | YaAgcStatus::MissingRom(_)));

    let apollo_dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../crafts/apollo_lm_block2");
    let pkg = CraftPackage::load_from_dir(&apollo_dir).expect("load apollo_lm_block2");
    assert!(pkg.manifest.has_virtual_cockpit);
    assert_eq!(pkg.flight_computer.backend, FlightComputerBackend::YaAgc);
}
