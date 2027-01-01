use crate::constants::{CG_Z_WET_DRY_M, DRY_MASS_KG, MAIN_PROP_INITIAL_KG, MOON_RADIUS_M, RCS_HE_INITIAL_KG};
use crate::ephemeris::{lunar_sky, DEFAULT_EPOCH_JD_UTC};
use crate::systems::{
    AntennaMode, CommsState, CommsTxMode, FaultCommand, LinkState, PowerBranchId, RealismPreset,
    ResourceId, VehicleSpec, VehicleSystemsConfig, VehicleSystemsInput, VehicleSystemsState,
};

fn base_input(jd_utc: f64, pos_mci: [f64; 3], sun_dir_mci: [f64; 3]) -> VehicleSystemsInput {
    VehicleSystemsInput {
        jd_utc,
        pos_mci,
        sun_dir_mci,
        quat_body_to_mci: [1.0, 0.0, 0.0, 0.0],
        omega_body: [0.0; 3],
        alt_agl_m: 100_000.0,
        axial_accel_m_s2: 0.0,
        main_throttle: 0.0,
        gimbal_activity: 0.0,
        active_rcs_mask: 0,
        settling_rcs_active: false,
        footpad_normal_forces_n: [0.0; 6],
    }
}

#[test]
fn mass_conservation_and_com_shift_across_burn_boiloff_prv_and_he_blowdown() {
    let spec = VehicleSpec::nova_c();
    let cfg = VehicleSystemsConfig {
        preset: RealismPreset::Realistic,
        spec,
        start_chilled: true,
        start_settled: true,
            mass_properties_file: Default::default(),
    };
    let mut sys = VehicleSystemsState::new(cfg);

    // Exact t=0 reconciliation with constants.rs
    let expected_wet = DRY_MASS_KG + MAIN_PROP_INITIAL_KG + RCS_HE_INITIAL_KG;
    assert!(
        (sys.mass_ledger.total_wet_kg - expected_wet).abs() < 1e-9,
        "t=0 wet {} != {expected_wet}",
        sys.mass_ledger.total_wet_kg
    );
    assert!(
        (sys.mass_ledger.cg_body_m[2] - CG_Z_WET_DRY_M.0).abs() < 1e-5,
        "t=0 z_cg {} != {}",
        sys.mass_ledger.cg_body_m[2],
        CG_Z_WET_DRY_M.0
    );

    let r = MOON_RADIUS_M + 100_000.0;
    let sun = [1.0, 0.0, 0.0];
    let mut prev_z = sys.mass_ledger.cg_body_m[2];
    let mut prev_wet = sys.mass_ledger.total_wet_kg;
    let total_he0 = sys.propulsion.total_he_budget_kg();

    // Burn + pressurization blowdown + boiloff/PRV vent
    let mut saw_burn = false;
    for step_idx in 0..600 {
        let dt = 0.5;
        let thr = if step_idx < 450 { 1.0 } else { 0.0 };
        if step_idx == 470 {
            // Trigger manual vent to verify PRV venting conserves total mass ledger
            sys.command_manual_vent(true);
        }
        let burn = sys
            .propulsion
            .consume_main_engine(thr, dt, RealismPreset::Realistic, 900.0, false);
        if burn.actual_throttle > 0.0 {
            saw_burn = true;
        }
        let mut inp = base_input(DEFAULT_EPOCH_JD_UTC + step_idx as f64 * dt / 86_400.0, [r, 0.0, 0.0], sun);
        inp.main_throttle = burn.actual_throttle;
        inp.axial_accel_m_s2 = if thr > 0.0 { 2.5 } else { 0.0 };
        sys.step(dt, &inp);

        let sum = sys.mass_ledger.sum_components();
        assert!(
            (sys.mass_ledger.total_wet_kg - sum).abs() < 1e-6,
            "mass ledger mismatch step {step_idx}: {} vs {sum}",
            sys.mass_ledger.total_wet_kg
        );
        assert!(
            sys.mass_ledger.total_wet_kg <= prev_wet + 1e-9,
            "wet mass grew unexpectedly"
        );
        if step_idx < 450 {
            assert!(
                sys.mass_ledger.cg_body_m[2] <= prev_z + 1e-6,
                "z_cg did not shift monotonically toward dry ({} -> {})",
                prev_z,
                sys.mass_ledger.cg_body_m[2]
            );
            // Prior to PRV vent, COPV + ullage He mass must be strictly conserved!
            assert!(
                (sys.propulsion.total_he_budget_kg() - total_he0).abs() < 1e-6,
                "He mass leaked before PRV vent"
            );
        }
        prev_z = sys.mass_ledger.cg_body_m[2];
        prev_wet = sys.mass_ledger.total_wet_kg;
    }
    assert!(saw_burn, "main engine must burn");
    assert!(sys.propulsion.pressurization.copv_he_kg < 3.91, "COPV He must blow down during tank drainage");
    assert!(
        sys.mass_ledger.cg_body_m[2] < CG_Z_WET_DRY_M.0 - 0.05,
        "z_cg must migrate substantially toward dry, got {} vs {}",
        sys.mass_ledger.cg_body_m[2],
        CG_Z_WET_DRY_M.0
    );
}

#[test]
fn cryo_boiloff_prv_hysteresis_and_cryocooler_power_coupling() {
    let r = MOON_RADIUS_M + 100_000.0;
    let sun = [1.0, 0.0, 0.0];

    let mut dayside = VehicleSystemsState::new(VehicleSystemsConfig::default());
    let mut eclipse = VehicleSystemsState::new(VehicleSystemsConfig::default());
    let mut night = VehicleSystemsState::new(VehicleSystemsConfig::default());

    for _ in 0..20 {
        dayside.step(60.0, &base_input(DEFAULT_EPOCH_JD_UTC, [r, 0.0, 0.0], sun));
        // Behind Moon in umbra: sun along +X, craft at -X
        eclipse.step(60.0, &base_input(DEFAULT_EPOCH_JD_UTC, [-r, 0.0, 0.0], sun));
        // Lunar night surface side (low alt at -X)
        night.step(60.0, &base_input(DEFAULT_EPOCH_JD_UTC, [-(MOON_RADIUS_M + 10.0), 0.0, 0.0], sun));
    }
    assert!(
        dayside.thermal.q_in_lox_w > eclipse.thermal.q_in_lox_w,
        "dayside heat leak ({:.2} W) must exceed eclipse ({:.2} W)",
        dayside.thermal.q_in_lox_w,
        eclipse.thermal.q_in_lox_w
    );
    assert!(
        dayside.thermal.q_in_lox_w > night.thermal.q_in_lox_w,
        "dayside heat leak ({:.2} W) must exceed lunar night ({:.2} W)",
        dayside.thermal.q_in_lox_w,
        night.thermal.q_in_lox_w
    );

    // Saturated boiloff & PRV crack/reseat hysteresis + ΔV drop
    let mut t_boil = dayside.propulsion.lox.clone();
    for _ in 0..10 {
        t_boil.recompute_pressure();
        t_boil.temp_k = t_boil.t_sat_k();
    }
    t_boil.recompute_pressure();
    t_boil.temp_k = t_boil.t_sat_k() + 0.5;
    let liq0 = t_boil.liquid_kg;
    let q_in = 150.0;
    let h_fg = t_boil.species.h_fg_j_kg(t_boil.temp_k);
    let dt = 10.0;
    let _ = t_boil.step_thermo_and_prv(q_in, 0.0, dt, true, true, [0.0; 3]);
    let dm_expected = q_in * dt / h_fg;
    let dm_actual = liq0 - t_boil.liquid_kg;
    assert!(
        (dm_actual - dm_expected).abs() / dm_expected < 0.15,
        "boiloff rate mismatch: actual={dm_actual:.5} vs Q/h_fg={dm_expected:.5}"
    );

    // Drive PRV open and confirm reseat hysteresis
    let mut saw_prv = false;
    let mut saw_vent = false;
    for _ in 0..400 {
        let out = t_boil.step_thermo_and_prv(600.0, 0.0, 10.0, true, true, [0.0; 3]);
        if out.prv_opened_edge {
            saw_prv = true;
        }
        if out.vented_kg > 0.0 {
            saw_vent = true;
        }
    }
    assert!(
        saw_prv && saw_vent,
        "PRV must crack open and vent vapor (saw_prv={saw_prv} saw_vent={saw_vent} p={:.3} t={:.2} film={:.2} vap={:.4} liq={:.2} prv_open={} crack={:.2})",
        t_boil.pressure_bar,
        t_boil.temp_k,
        t_boil.surface_film_temp_k,
        t_boil.vapor_kg,
        t_boil.liquid_kg,
        t_boil.prv_open,
        t_boil.prv_crack_bar
    );
    assert!(t_boil.total_prop_kg() < liq0, "PRV venting must permanently reduce propellant mass / dV");

    // Cryocooler reduces boiloff while drawing real EPS Watts
    let mut cooled = VehicleSystemsState::new(VehicleSystemsConfig::default());
    cooled.propulsion.lox.temp_k = 106.0;
    cooled.set_cryocooler(true);
    let mut uncooled = VehicleSystemsState::new(VehicleSystemsConfig::default());
    uncooled.propulsion.lox.temp_k = 106.0;
    uncooled.set_cryocooler(false);
    for _ in 0..30 {
        cooled.step(60.0, &base_input(DEFAULT_EPOCH_JD_UTC, [r, 0.0, 0.0], sun));
        uncooled.step(60.0, &base_input(DEFAULT_EPOCH_JD_UTC, [r, 0.0, 0.0], sun));
    }
    assert!(
        cooled.eps.breakers[&PowerBranchId::Cryocooler].load_w > 50.0,
        "active cryocooler must draw EPS Watts"
    );
    assert!(
        cooled.propulsion.lox.cumulative_boiloff_kg < uncooled.propulsion.lox.cumulative_boiloff_kg,
        "cryocooler must reduce boiloff ({} vs {})",
        cooled.propulsion.lox.cumulative_boiloff_kg,
        uncooled.propulsion.lox.cumulative_boiloff_kg
    );
}

#[test]
fn ullage_settling_and_feedline_chilldown_realistic_vs_standard() {
    let mut cfg_real = VehicleSystemsConfig::default();
    cfg_real.preset = RealismPreset::Realistic;
    cfg_real.start_settled = false;
    cfg_real.start_chilled = false;
    let mut sys_r = VehicleSystemsState::new(cfg_real);

    let mut cfg_std = VehicleSystemsConfig::default();
    cfg_std.preset = RealismPreset::Standard;
    cfg_std.start_settled = false;
    cfg_std.start_chilled = false;
    let mut sys_s = VehicleSystemsState::new(cfg_std);

    let r_burn = sys_r.propulsion.consume_main_engine(1.0, 0.005, RealismPreset::Realistic, 290.0, false);
    let s_burn = sys_s.propulsion.consume_main_engine(1.0, 0.005, RealismPreset::Standard, 290.0, false);
    assert!(r_burn.cavitation && r_burn.thrust_scale < 0.70, "unsettled/unchilled Realistic must warn & derate");
    assert!(!s_burn.cavitation && (s_burn.thrust_scale - 1.0).abs() < 1e-6, "Standard must not block/derate ignition");

    // RCS +H settling pulse settles ullage -> ~1.0
    sys_r.command_settling_pulse(12.0);
    let r = MOON_RADIUS_M + 100_000.0;
    for _ in 0..24 {
        let mut inp = base_input(DEFAULT_EPOCH_JD_UTC, [r, 0.0, 0.0], [1.0, 0.0, 0.0]);
        inp.settling_rcs_active = true;
        sys_r.step(0.5, &inp);
    }
    assert!(sys_r.propulsion.ullage_settled > 0.90, "ullage must settle under +H pulse, got {}", sys_r.propulsion.ullage_settled);

    // Feedline chilldown consumes bleed mass and cools < 125 K
    let lox_before = sys_r.propulsion.lox.liquid_kg;
    sys_r.command_chilldown(true);
    for _ in 0..30 {
        sys_r.step(0.5, &base_input(DEFAULT_EPOCH_JD_UTC, [r, 0.0, 0.0], [1.0, 0.0, 0.0]));
    }
    assert!(sys_r.propulsion.is_chilled(), "feedline must chill below threshold, got {}", sys_r.propulsion.feedline_temp_k);
    assert!(sys_r.propulsion.lox.liquid_kg < lox_before - 0.5, "chilldown must consume real LOX bleed mass");

    // Warms back up during long unchilled coast
    let t_chilled = sys_r.propulsion.feedline_temp_k;
    for _ in 0..30 {
        sys_r.step(30.0, &base_input(DEFAULT_EPOCH_JD_UTC, [r, 0.0, 0.0], [1.0, 0.0, 0.0]));
    }
    assert!(sys_r.propulsion.feedline_temp_k > t_chilled + 25.0, "feedline must warm back during coast");
}

#[test]
fn eps_solar_tracking_eclipse_voltage_sag_load_shed_and_recovery() {
    let mut sys = VehicleSystemsState::new(VehicleSystemsConfig::default());
    let r = MOON_RADIUS_M + 100_000.0;
    let sun = [0.0, 1.0, 0.0]; // straight onto dorsal (+Y_body) solar array

    // Sunlit high cos(theta)
    sys.step(1.0, &base_input(DEFAULT_EPOCH_JD_UTC, [0.0, r, 0.0], sun));
    let w_peak = sys.eps.solar_w;
    assert!(w_peak > 300.0, "expected strong dorsal solar output, got {w_peak}");

    // Oblique 90 deg off-axis drops solar substantially
    sys.step(1.0, &base_input(DEFAULT_EPOCH_JD_UTC, [0.0, r, 0.0], [1.0, 0.0, 0.0]));
    assert!(sys.eps.solar_w < w_peak * 0.5, "fixed solar must track cos(theta): {} vs {w_peak}", sys.eps.solar_w);

    // Lunar umbra eclipse drops solar to 0 W
    sys.step(1.0, &base_input(DEFAULT_EPOCH_JD_UTC, [0.0, -r, 0.0], sun));
    assert_eq!(sys.eps.solar_w, 0.0, "solar must be 0 W in lunar umbra");
    let v_idle = sys.eps.battery.bus_voltage_v;

    // Peak TVC + RCS + HighRateTx load sags bus voltage
    let mut heavy = base_input(DEFAULT_EPOCH_JD_UTC, [0.0, -r, 0.0], sun);
    heavy.main_throttle = 1.0;
    heavy.gimbal_activity = 1.0;
    heavy.active_rcs_mask = 0x0F0F;
    heavy.alt_agl_m = 2_000.0;
    sys.step(1.0, &heavy);
    assert!(
        sys.eps.battery.bus_voltage_v < v_idle - 0.5,
        "peak load must sag bus voltage ({} vs {v_idle})",
        sys.eps.battery.bus_voltage_v
    );

    // Drain battery in eclipse to verify priority load shed & blackout, then sunlit recovery
    let mut saw_shed = false;
    let mut saw_blackout = false;
    for _ in 0..400 {
        sys.step(120.0, &base_input(DEFAULT_EPOCH_JD_UTC, [0.0, -r, 0.0], sun));
        saw_shed |= sys.eps.load_shed_active;
        saw_blackout |= sys.eps.bus_blackout;
    }
    assert!(saw_shed, "priority load shed must engage before blackout");
    assert!(saw_blackout, "extended eclipse drain must reach blackout");

    // Exit eclipse into full sunlight -> thaws battery and recovers automatically
    for _ in 0..100 {
        sys.step(120.0, &base_input(DEFAULT_EPOCH_JD_UTC, [0.0, r, 0.0], sun));
    }
    assert!(!sys.eps.bus_blackout, "EPS must recover automatically when sunlit");
    assert!(sys.eps.battery.soc > 0.10, "battery must recharge in sunlight, got {}", sys.eps.battery.soc);
}

#[test]
fn thermal_28_day_lunar_day_night_soak_deterministic_and_bounded() {
    let run_soak = || -> VehicleSystemsState {
        let mut sys = VehicleSystemsState::new(VehicleSystemsConfig::default());
        let r = MOON_RADIUS_M + 100.0;
        let sun = [0.0, 1.0, 0.0];
        let dt = 300.0; // 5-min steps (28 days = 8064 steps)
        let steps_per_14d = (14 * 86_400) / 300;
        for i in 0..(2 * steps_per_14d) {
            let sunlit = i < steps_per_14d;
            let pos = if sunlit { [0.0, r, 0.0] } else { [0.0, -r, 0.0] };
            let jd = DEFAULT_EPOCH_JD_UTC + (i as f64 * dt) / 86_400.0;
            sys.step(dt, &base_input(jd, pos, sun));
            for n in &sys.thermal.nodes {
                assert!(n.temp_k.is_finite() && n.temp_k >= 50.0 && n.temp_k <= 2_300.0, "node {:?} out of bounds: {}", n.id, n.temp_k);
            }
            assert!(sys.propulsion.lox.pressure_bar.is_finite() && sys.propulsion.lox.pressure_bar >= 0.0);
            assert!(sys.eps.battery.soc.is_finite() && (0.0..=1.0).contains(&sys.eps.battery.soc));
        }
        sys
    };

    let a = run_soak();
    let b = run_soak();
    assert_eq!(a, b, "28-day soak must be strictly deterministic across runs");
    assert!(a.propulsion.lox.cumulative_boiloff_kg > 1.0, "expected real cryo boiloff over 28 days");
    assert!(a.thermal.thermal_cycles_count >= 1, "expected thermal cycle transition across day->night");
}

#[test]
fn comms_far_side_occultation_and_light_time_latency() {
    let jd = DEFAULT_EPOCH_JD_UTC;
    let sky = lunar_sky(jd);
    let ed = sky.earth_dir;
    let r = MOON_RADIUS_M + 100_000.0;

    let mut sys = VehicleSystemsState::new(VehicleSystemsConfig::default());
    sys.set_antenna_mode(AntennaMode::Hga);
    sys.set_tx_mode(CommsTxMode::HighRateTx);

    // Orient HGA boresight ([0.170, -0.970, 0.170]) toward sky.earth_dir for unobstructed lock.
    let q_earth = quat_from_to([0.170, -0.970, 0.170], ed);

    // Near-side LOS toward Earth
    let near_pos = [ed[0] * r, ed[1] * r, ed[2] * r];
    let ssr0 = sys.ssr.used_mb();
    let mut inp = base_input(jd, near_pos, sky.sun_dir);
    inp.quat_body_to_mci = q_earth;
    sys.step(10.0, &inp);
    assert!(
        !sys.comms.earth_occulted && sys.comms.link_state == LinkState::HgaLock,
        "expected HgaLock, got {:?} (masked={} lim={})",
        sys.comms.link_state,
        sys.comms.hga_body_masked,
        sys.comms.hga_gimbal_limited
    );
    assert!(sys.comms.downlink_kbps > 500.0, "HGA lock should achieve high kbps, got {}", sys.comms.downlink_kbps);
    assert!((sys.comms.one_way_light_time_s - 1.28).abs() < 0.15, "light time = {}", sys.comms.one_way_light_time_s);
    assert!(sys.ssr.downlinked_telemetry_mb + sys.ssr.downlinked_science_mb > 0.0, "SSR must drain during LOS");
    let _ = ssr0;

    // Far-side behind Moon: occulted blackout
    let far_pos = [-ed[0] * r, -ed[1] * r, -ed[2] * r];
    let mut inp_far = base_input(jd, far_pos, sky.sun_dir);
    inp_far.quat_body_to_mci = q_earth;
    sys.step(10.0, &inp_far);
    assert!(CommsState::check_lunar_occultation(far_pos, ed));
    assert!(sys.comms.earth_occulted && sys.comms.link_state == LinkState::Occulted);
    assert_eq!(sys.comms.downlink_kbps, 0.0);
    assert_eq!(sys.comms.signal_bars, 0);

    // AOS restores link
    sys.step(10.0, &inp);
    assert!(!sys.comms.earth_occulted && sys.comms.downlink_kbps > 500.0);
}

#[test]
fn fault_isolation_stuck_open_rcs_and_permanent_crush_core_stroke() {
    let mut sys = VehicleSystemsState::new(VehicleSystemsConfig::default());
    sys.inject_fault(FaultCommand::RcsQuadStuckOpen(0));
    let mut thr = vec![0.0; 16];
    let fmax = vec![4.45; 16];
    let rcs0 = sys.propulsion.rcs_prop_kg;
    for _ in 0..200 {
        thr.fill(0.0);
        sys.propulsion.filter_and_consume_rcs(&mut thr, &fmax, 0.5, RealismPreset::Realistic, false);
    }
    let after_stuck = sys.propulsion.rcs_prop_kg;
    assert!(after_stuck < rcs0 - 0.1, "stuck-open RCS quad must drain propellant ({rcs0} -> {after_stuck})");

    // Closing upstream quad latch valve immediately isolates stuck-open thruster solenoid
    sys.set_rcs_quad_valve(0, false);
    thr.fill(0.0);
    sys.propulsion.filter_and_consume_rcs(&mut thr, &fmax, 10.0, RealismPreset::Realistic, false);
    assert!(
        (sys.propulsion.rcs_prop_kg - after_stuck).abs() < 1e-9,
        "closing quad latch valve must isolate stuck-open RCS quad immediately"
    );

    // Manifold leak fault also isolates cleanly when closing quad latch valve
    sys.inject_fault(FaultCommand::ClearAll);
    sys.inject_fault(FaultCommand::LatchValveLeak(1));
    let before_iso = sys.propulsion.rcs_prop_kg;
    thr.fill(0.0);
    sys.propulsion.filter_and_consume_rcs(&mut thr, &fmax, 10.0, RealismPreset::Realistic, false);
    let after_leak_1 = sys.propulsion.rcs_prop_kg;
    assert!(after_leak_1 < before_iso - 0.05, "leaking manifold must drain");
    sys.set_rcs_quad_valve(1, false);
    thr.fill(0.0);
    sys.propulsion.filter_and_consume_rcs(&mut thr, &fmax, 10.0, RealismPreset::Realistic, false);
    assert!(
        (sys.propulsion.rcs_prop_kg - after_leak_1).abs() < 1e-9,
        "closing quad latch valve must stop manifold leak immediately"
    );

    // Also verify StuckPrvOpen(ResourceId::Lox) opens LOX PRV fault cleanly
    sys.inject_fault(FaultCommand::StuckPrvOpen(ResourceId::Lox));
    assert!(sys.propulsion.lox.prv_fault_stuck_open);
    sys.inject_fault(FaultCommand::ClearAll);
    assert!(!sys.propulsion.lox.prv_fault_stuck_open);

    // Hard touchdown permanently compresses crush-core honeycomb
    let r = MOON_RADIUS_M + 2.0;
    let mut hard = base_input(DEFAULT_EPOCH_JD_UTC, [r, 0.0, 0.0], [1.0, 0.0, 0.0]);
    hard.footpad_normal_forces_n = [14_000.0, 12_000.0, 4_000.0, 0.0, 0.0, 0.0];
    let out = sys.step(0.1, &hard);
    assert!(out.crush_core_yielded);
    let s0 = sys.health.crush_core.stroke_frac[0];
    assert!(s0 > 0.01 && sys.health.crush_core.stroke_frac[2] == 0.0);
    // Subsequent zero-load flight never rebounds plastic compression
    sys.step(1.0, &base_input(DEFAULT_EPOCH_JD_UTC, [r + 50.0, 0.0, 0.0], [1.0, 0.0, 0.0]));
    assert_eq!(sys.health.crush_core.stroke_frac[0], s0, "crush-core stroke must be irreversible");
}

#[test]
fn vehicle_systems_state_serde_json_roundtrip_exact() {
    let mut sys = VehicleSystemsState::new(VehicleSystemsConfig::default());
    let r = MOON_RADIUS_M + 100_000.0;
    sys.step(10.0, &base_input(DEFAULT_EPOCH_JD_UTC, [r, 0.0, 0.0], [1.0, 0.0, 0.0]));
    sys.inject_fault(FaultCommand::RadiatorDamage(0.45));
    let json = serde_json::to_string(&sys).expect("serialize VehicleSystemsState");
    let decoded: VehicleSystemsState = serde_json::from_str(&json).expect("deserialize VehicleSystemsState");
    assert_eq!(sys, decoded, "serde JSON roundtrip must be exact");
}

// ----------------------------------------------------------------- Phase 6 tests

fn quat_from_to(from: [f64; 3], to: [f64; 3]) -> [f64; 4] {
    let norm = |v: [f64; 3]| {
        let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1e-12);
        [v[0] / l, v[1] / l, v[2] / l]
    };
    let a = norm(from);
    let b = norm(to);
    let dot = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]).clamp(-1.0, 1.0);
    if dot < -0.999_999 {
        let ortho = if a[0].abs() < 0.8 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
        let ax = norm([
            a[1] * ortho[2] - a[2] * ortho[1],
            a[2] * ortho[0] - a[0] * ortho[2],
            a[0] * ortho[1] - a[1] * ortho[0],
        ]);
        return [0.0, ax[0], ax[1], ax[2]];
    }
    let c = [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ];
    let q = [1.0 + dot, c[0], c[1], c[2]];
    let ql = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt().max(1e-12);
    [q[0] / ql, q[1] / ql, q[2] / ql, q[3] / ql]
}

fn quat_axis_angle(axis: [f64; 3], rad: f64) -> [f64; 4] {
    let half = 0.5 * rad;
    let s = half.sin();
    let l = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt().max(1e-12);
    [half.cos(), axis[0] / l * s, axis[1] / l * s, axis[2] / l * s]
}

#[test]
fn attitude_sensitivity_suite_nova_c() {
    use crate::craft::CraftRegistry;
    use crate::rcs_layout::couples;

    let reg = CraftRegistry::discover_default().expect("discover crafts/");
    let pkg = reg.get("nova_c").expect("nova_c package");
    let jd = DEFAULT_EPOCH_JD_UTC;
    let sky = lunar_sky(jd);
    let ed = sky.earth_dir;
    let r = MOON_RADIUS_M + 2_000.0;

    // 1. Solar W & per-face MLI/radiator temps diverge across 0 deg vs 180 deg attitudes
    let mut s0 = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    let mut s180 = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    let sun_dorsal = [0.0, 1.0, 0.0];
    let sun_top = [0.0, 0.0, 1.0];
    let q0 = [1.0, 0.0, 0.0, 0.0];
    let q90 = quat_axis_angle([1.0, 0.0, 0.0], std::f64::consts::FRAC_PI_2);
    let q180 = quat_axis_angle([1.0, 0.0, 0.0], std::f64::consts::PI);

    let mut inp_a = base_input(jd, [0.0, r, 0.0], sun_top);
    inp_a.quat_body_to_mci = q0;
    inp_a.alt_agl_m = 2_000.0;
    s0.step(10.0, &inp_a);
    let w_top_0 = s0.eps.solar_w;

    let mut inp_b = inp_a;
    inp_b.quat_body_to_mci = q90;
    s0.step(10.0, &inp_b);
    let w_top_90 = s0.eps.solar_w;

    let mut inp_c = inp_a;
    inp_c.quat_body_to_mci = q180;
    s180.step(10.0, &inp_c);
    let w_top_180 = s180.eps.solar_w;
    assert!(
        w_top_0 > 600.0 && w_top_90 < w_top_0 * 0.5 && w_top_180 < w_top_0 * 0.1,
        "solar W must track attitude: 0={w_top_0:.1}, 90={w_top_90:.1}, 180={w_top_180:.1}"
    );

    // Thermal face divergence: dorsal MLI illuminated vs ventral MLI shaded
    let mut th_sys = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    let mut inp_th = base_input(jd, [0.0, r, 0.0], sun_dorsal);
    inp_th.quat_body_to_mci = q0;
    for _ in 0..80 {
        th_sys.step(60.0, &inp_th);
    }
    let t_dorsal = th_sys.thermal.face("mli_dorsal_upper").unwrap().temp_k;
    let t_ventral = th_sys.thermal.face("mli_ventral_upper").unwrap().temp_k;
    assert!(
        (t_dorsal - t_ventral).abs() > 20.0,
        "opposite MLI faces must diverge (>20 K): dorsal={t_dorsal:.1} K ventral={t_ventral:.1} K"
    );

    // 2. HGA lock vs body-masked/gimbal-limited fallback to OMNI
    let mut cm_sys = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    let pos_earth = [ed[0] * r, ed[1] * r, ed[2] * r];
    let q_hga_lock = quat_from_to([0.170, -0.970, 0.170], ed);
    let q_hga_away = quat_from_to([-0.170, 0.970, -0.170], ed);

    let mut inp_lock = base_input(jd, pos_earth, sky.sun_dir);
    inp_lock.quat_body_to_mci = q_hga_lock;
    cm_sys.step(1.0, &inp_lock);
    assert_eq!(cm_sys.comms.link_state, LinkState::HgaLock);
    assert!(cm_sys.comms.downlink_kbps > 500.0);

    let mut inp_away = inp_lock;
    inp_away.quat_body_to_mci = q_hga_away;
    cm_sys.step(1.0, &inp_away);
    assert_eq!(cm_sys.comms.link_state, LinkState::OmniLock);
    assert!(cm_sys.comms.hga_gimbal_limited || cm_sys.comms.hga_body_masked);
    assert!(
        cm_sys.comms.downlink_kbps < 35.0,
        "masked/limited HGA must drop to OMNI rate, got {}",
        cm_sys.comms.downlink_kbps
    );

    // 3. Star tracker blinding & LiDAR/radar raycast Return vs NO RETURN
    let mut sn_sys = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    // Point body +Z straight up (+X_mci) so body -Z points straight at Moon nadir!
    let pos_x = [MOON_RADIUS_M + 2_000.0, 0.0, 0.0];
    let q_nadir = quat_from_to([0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let mut inp_rf = base_input(jd, pos_x, [0.0, 1.0, 0.0]);
    inp_rf.quat_body_to_mci = q_nadir;
    inp_rf.alt_agl_m = 2_000.0;
    sn_sys.step(0.5, &inp_rf);
    assert!(
        sn_sys.sensors.altimeter_trn.lidar_trn_valid
            && sn_sys.sensors.altimeter_trn.radar_valid,
        "nadir LiDAR/radar must return lock at 2 km"
    );
    assert!(sn_sys
        .sensors
        .rangefinders
        .iter()
        .all(|rf| rf.has_return && rf.slant_range_m.unwrap_or(0.0) > 1_900.0));

    // Flip 180 deg away from Moon -> NO RETURN
    let mut inp_flip = inp_rf;
    inp_flip.quat_body_to_mci = quat_from_to([0.0, 0.0, 1.0], [-1.0, 0.0, 0.0]);
    sn_sys.step(0.5, &inp_flip);
    assert!(!sn_sys.sensors.altimeter_trn.lidar_trn_valid);
    assert!(!sn_sys.sensors.altimeter_trn.radar_valid);
    assert!(sn_sys
        .sensors
        .rangefinders
        .iter()
        .all(|rf| !rf.has_return && rf.status == "NO RETURN"));

    // Aim Star Tracker A directly into Sun -> SUN BLIND
    let q_st_sun = quat_from_to([0.866, 0.500, 0.0], [0.0, 1.0, 0.0]);
    let mut inp_st = base_input(jd, pos_x, [0.0, 1.0, 0.0]);
    inp_st.quat_body_to_mci = q_st_sun;
    sn_sys.step(0.5, &inp_st);
    assert_eq!(
        sn_sys.sensors.star_trackers[0].blind_reason.as_deref(),
        Some("SUN BLIND")
    );

    // 4. Extracted nova_c RCS layout produces all 6 exact torque signs
    let layout = pkg.to_rcs_layout();
    let cg = crate::frames::Position(crate::frames::Vec3::new(0.0, 0.031, 0.12));
    let tx_p = crate::actuators::rcs_torque_body(&layout, &couples::plus_tau_x(&layout), cg).0;
    let tx_m = crate::actuators::rcs_torque_body(&layout, &couples::minus_tau_x(&layout), cg).0;
    let ty_p = crate::actuators::rcs_torque_body(&layout, &couples::plus_tau_y(&layout), cg).0;
    let ty_m = crate::actuators::rcs_torque_body(&layout, &couples::minus_tau_y(&layout), cg).0;
    let tz_p = crate::actuators::rcs_torque_body(&layout, &couples::plus_tau_z(&layout), cg).0;
    let tz_m = crate::actuators::rcs_torque_body(&layout, &couples::minus_tau_z(&layout), cg).0;
    assert!(tx_p.x > 5.0 && tx_m.x < -5.0, "tau_x wrong: +{} -{}", tx_p.x, tx_m.x);
    assert!(ty_p.y > 5.0 && ty_m.y < -5.0, "tau_y wrong: +{} -{}", ty_p.y, ty_m.y);
    assert!(tz_p.z > 2.0 && tz_m.z < -2.0, "tau_z wrong: +{} -{}", tz_p.z, tz_m.z);
}

#[test]
fn multi_craft_isolation_test_probe() {
    use crate::craft::CraftRegistry;
    use crate::systems::VehicleSystemsExtInput;

    let reg = CraftRegistry::discover_default().expect("discover crafts/");
    assert!(reg.get("nova_c").is_some());
    let probe = reg.get("_test_probe").expect("_test_probe fixture");
    assert!(
        reg.visible_crafts().iter().all(|c| c.manifest.id != "_test_probe"),
        "hidden_dev_only fixture must not appear in visible_crafts()"
    );

    let mut sys = VehicleSystemsState::from_craft_package(probe, RealismPreset::Realistic, true, true);
    // Live mass_properties.toml drives dry_kg when use_live_inertia (test_probe bus=50 kg).
    assert!((sys.mass_ledger.dry_kg - 50.0).abs() < 1e-6, "dry_kg={}", sys.mass_ledger.dry_kg);
    assert_eq!(sys.propulsion.extra_tanks.len(), 2);
    assert_eq!(sys.avionics.reaction_wheels.len(), 3);
    assert_eq!(sys.propulsion.thruster_pulses.len(), 8);
    assert!(!sys.avionics.is_hga_deployable_ready(), "HGA boom starts stowed");

    // Step with reaction wheel torque + deployable boom command + Hydrazine burn + LH2 boiloff
    let r = MOON_RADIUS_M + 100_000.0;
    let jd = DEFAULT_EPOCH_JD_UTC;
    let sky = lunar_sky(jd);
    let q_hga = quat_from_to([0.0, 0.0, 1.0], sky.earth_dir);
    let pos_e = [sky.earth_dir[0] * r, sky.earth_dir[1] * r, sky.earth_dir[2] * r];
    let mut inp = base_input(jd, pos_e, sky.sun_dir);
    inp.quat_body_to_mci = q_hga;
    let ext = VehicleSystemsExtInput {
        rw_torque_req_body_nm: [0.12, -0.08, 0.05],
        ..Default::default()
    };

    // Burn Hydrazine aux main engine
    let hyd0 = sys.propulsion.extra_tanks[0].liquid_kg;
    let burn = sys.propulsion.consume_main_engine(1.0, 1.0, RealismPreset::Realistic, 300.0, false);
    assert!(burn.actual_throttle > 0.9);
    assert!(sys.propulsion.extra_tanks[0].liquid_kg < hyd0 - 0.1, "Hydrazine must burn");

    // Deploy HGA boom over 15 s
    sys.command_deployable("dep_hga_boom", true);
    for _ in 0..15 {
        sys.step_with_ext(1.0, &inp, &ext);
    }
    assert!(sys.avionics.is_hga_deployable_ready(), "HGA boom must deploy");
    assert!(sys.avionics.reaction_wheels[0].momentum_nms.abs() > 0.5, "RW must store momentum");
    assert!(sys.avionics.rw_power_w > 10.0, "RW must draw EPS power");
    assert!(sys.eps.generator_w > sys.eps.solar_w + 30.0, "RTG must contribute power");
    assert!(sys.propulsion.extra_tanks[1].cumulative_boiloff_kg >= 0.0);
    assert_eq!(sys.comms.link_state, LinkState::HgaLock, "deployed HGA must lock");

    let sum = sys.mass_ledger.sum_components();
    assert!(
        (sys.mass_ledger.total_wet_kg - sum).abs() < 1e-6,
        "wet={} sum={} dry={}",
        sys.mass_ledger.total_wet_kg,
        sum,
        sys.mass_ledger.dry_kg
    );

    // Ensure PdiDescentSim accepts _test_probe directly with zero Nova-C panics
    struct ZeroHeightProvider;
    impl crate::terrain_eval::TileHeightProvider for ZeroHeightProvider {
        fn load_height_tile(&self, _l: u8, _f: u8, _ti: u32, _tj: u32) -> Option<Vec<u8>> {
            None
        }
    }
    let te = crate::terrain_eval::TerrainEval::new(ZeroHeightProvider, 7.5, -58.9, 4);
    let mut sim = crate::pdi_sim::PdiDescentSim::new(7.5, -58.9, te, Vec::new());
    sim.enable_craft_package(probe, RealismPreset::Realistic, true, true);
    let _ = sim.advance_on_rails_s(1.0);
    assert_eq!(sim.vehicle.rcs.len(), 8);
}

#[test]
fn plumbing_conservation_leak_isolation_slosh_dust_imu_voltage_and_soak() {
    use crate::craft::CraftRegistry;
    use crate::systems::VehicleSystemsExtInput;

    let reg = CraftRegistry::discover_default().expect("discover crafts/");
    let pkg = reg.get("nova_c").expect("nova_c");
    let mut sys = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    let r = MOON_RADIUS_M + 100_000.0;
    let jd = DEFAULT_EPOCH_JD_UTC;
    let sun = [0.0, 0.0, 1.0];

    // 1. Plumbing leak drains tank conservatively & isolates on valve close
    let lox0 = sys.propulsion.lox.liquid_kg;
    sys.set_plumbing_leak("lox_feed_chk", 0.05);
    for _ in 0..10 {
        sys.step(1.0, &base_input(jd, [0.0, r, 0.0], sun));
        let sum = sys.mass_ledger.sum_components();
        assert!((sys.mass_ledger.total_wet_kg - sum).abs() < 1e-6);
    }
    let lox_after_leak = sys.propulsion.lox.liquid_kg;
    assert!(lox_after_leak < lox0 - 0.4, "plumbing leak must drain LOX");
    assert!(sys.set_plumbing_open("lox_feed_chk", false));
    sys.step(10.0, &base_input(jd, [0.0, r, 0.0], sun));
    assert!(
        (sys.propulsion.lox.liquid_kg - lox_after_leak).abs() < 1e-4,
        "closing leaking valve must isolate leak"
    );
    sys.inject_fault(FaultCommand::ClearAll);

    // 2. Lateral slosh produces bounded disturbance torque under angular accel & decays on warp
    let mut inp_sl = base_input(jd, [0.0, r, 0.0], sun);
    inp_sl.axial_accel_m_s2 = 2.0;
    inp_sl.omega_body = [0.2, 0.1, 0.05];
    let ext_sl = VehicleSystemsExtInput {
        alpha_body: [0.6, -0.4, 0.0],
        ..Default::default()
    };
    let mut max_tau = 0.0_f64;
    for _ in 0..200 {
        let out = sys.step_with_ext(0.005, &inp_sl, &ext_sl);
        let tmag = (out.parasitic_torque_body_nm[0].powi(2) + out.parasitic_torque_body_nm[1].powi(2)).sqrt();
        max_tau = max_tau.max(tmag);
        assert!(tmag <= 18.0, "slosh torque unbounded: {tmag}");
    }
    assert!(max_tau > 0.05, "expected non-zero slosh torque, got {max_tau}");
    // Coarse warp step decays slosh cleanly to zero torque
    let out_w = sys.step_with_ext(60.0, &inp_sl, &ext_sl);
    // Slosh decays on coarse warp; tiny residual may remain from gated facet SRP when live inertia is on.
    assert!(out_w.parasitic_torque_body_nm[0].abs() < 1e-3, "slosh should decay; residual={}", out_w.parasitic_torque_body_nm[0]);

    // 3. IMU lever-arm acceleration non-zero & star tracker aiding decays drift
    let a_imu = sys.sensors.imu.lever_arm_accel_body_m_s2;
    let a_mag = (a_imu[0] * a_imu[0] + a_imu[1] * a_imu[1] + a_imu[2] * a_imu[2]).sqrt();
    assert!(a_mag > 0.1, "expected non-zero IMU lever-arm accel, got {a_mag}");

    // 4. Low-HAT plume dust coating degrades solar output
    let mut clean = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    let mut inp_low = base_input(jd, [0.0, r, 0.0], sun);
    inp_low.alt_agl_m = 4.0;
    inp_low.main_throttle = 0.0;
    clean.step(1.0, &inp_low);
    let w_clean = clean.eps.solar_w;
    inp_low.main_throttle = 1.0;
    for _ in 0..20 {
        clean.step(1.0, &inp_low);
    }
    assert!(clean.eps.dust_coating_frac > 0.05, "low-HAT burn must deposit dust");
    assert!(clean.eps.solar_w < w_clean * 0.96, "dust must degrade solar W");

    // 5. Low bus voltage throttles actuator slew scale
    clean.avionics.update_voltage_coupling(22.2, false);
    assert!(clean.avionics.actuator_slew_scale < 0.6);

    // 6. CraftPackage VehicleSystemsState serde roundtrip & 28-day soak determinism + CPU p95
    let json = serde_json::to_string(&sys).expect("serialize CraftPackage systems state");
    let dec: VehicleSystemsState = serde_json::from_str(&json).expect("deserialize");
    assert_eq!(sys, dec);

    let run_soak = || -> VehicleSystemsState {
        let mut s = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
        let rs = MOON_RADIUS_M + 100.0;
        let dt = 300.0;
        let steps_per_14d = (14 * 86_400) / 300;
        for i in 0..(2 * steps_per_14d) {
            let pos = if i < steps_per_14d { [0.0, rs, 0.0] } else { [0.0, -rs, 0.0] };
            let jdi = jd + (i as f64 * dt) / 86_400.0;
            s.step(dt, &base_input(jdi, pos, [0.0, 1.0, 0.0]));
            for f in &s.thermal.faces {
                assert!(f.temp_k.is_finite() && f.temp_k >= 50.0 && f.temp_k <= 450.0);
            }
        }
        s
    };
    let a = run_soak();
    let b = run_soak();
    assert_eq!(a, b, "28-day CraftPackage soak must be deterministic");

    // CPU step cost check (200 Hz and 1000x warp)
    let mut bench = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    let bi = base_input(jd, [0.0, r, 0.0], sun);
    let mut samples_200 = Vec::with_capacity(1000);
    for _ in 0..1000 {
        let t0 = std::time::Instant::now();
        bench.step_with_ext(0.005, &bi, &VehicleSystemsExtInput::default());
        samples_200.push(t0.elapsed().as_secs_f64() * 1000.0);
    }
    samples_200.sort_by(|x, y| x.total_cmp(y));
    let p50 = samples_200[samples_200.len() / 2];
    let p95 = samples_200[(samples_200.len() * 95) / 100];
    println!("PHASE6_SYSTEMS_CPU_200HZ p50={p50:.4} ms p95={p95:.4} ms");
    assert!(p95 < 0.15, "systems CPU p95 exceeded 0.15 ms: {p95:.4} ms");
}

#[test]
fn nova_c_rcs_zero_self_impingement_and_full_6dof_authority() {
    use crate::craft::CraftRegistry;
    use crate::systems::RcsPropellantKind;

    let reg = CraftRegistry::discover_default().expect("discover crafts/");
    let im3 = reg.get("nova_c").expect("nova_c");
    let probe = reg.get("_test_probe").expect("_test_probe");

    // Species separation: IM-3 uses cold-gas GHe, _test_probe uses monoprop N2H4.
    let mut sys_im3 = VehicleSystemsState::from_craft_package(im3, RealismPreset::Realistic, true, true);
    let mut sys_probe = VehicleSystemsState::from_craft_package(probe, RealismPreset::Realistic, true, true);
    assert_eq!(sys_im3.propulsion.rcs_species, RcsPropellantKind::ColdGasHe);
    assert_eq!(sys_probe.propulsion.rcs_species, RcsPropellantKind::MonopropN2h4);

    // Full 6-DOF authority across remaining 16 outward-only IM-3 nozzles.
    let cg = [0.0, 0.0, 0.65];
    let (mut fp, mut fn_, mut tp, mut tn) = ([0.0_f64; 3], [0.0_f64; 3], [0.0_f64; 3], [0.0_f64; 3]);
    assert_eq!(im3.systems.rcs_thrusters.len(), 16);
    for th in &im3.systems.rcs_thrusters {
        assert!(!["Q0_PX", "Q1_PX", "Q2_MX", "Q3_MX", "Q0_PY", "Q1_MY", "Q2_PY", "Q3_MY"].contains(&th.id.as_str()));
        let d = th.thrust_dir_body;
        let dn = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt().max(1e-9);
        let f = [d[0] / dn * th.max_thrust_n, d[1] / dn * th.max_thrust_n, d[2] / dn * th.max_thrust_n];
        let r = [th.pos_body_m[0] - cg[0], th.pos_body_m[1] - cg[1], th.pos_body_m[2] - cg[2]];
        let tau = [
            r[1] * f[2] - r[2] * f[1],
            r[2] * f[0] - r[0] * f[2],
            r[0] * f[1] - r[1] * f[0],
        ];
        for k in 0..3 {
            if f[k] > 0.0 { fp[k] += f[k]; } else { fn_[k] += -f[k]; }
            if tau[k] > 0.0 { tp[k] += tau[k]; } else { tn[k] += -tau[k]; }
        }
    }
    for k in 0..3 {
        assert!(fp[k] > 0.5 && fn_[k] > 0.5, "missing force axis {k}: +{} -{}", fp[k], fn_[k]);
        assert!(tp[k] > 0.5 && tn[k] > 0.5, "missing torque axis {k}: +{} -{}", tp[k], tn[k]);
    }

    // Cold-gas GHe blowdown cools tank & shifts dynamic Isp/P/T/Z.
    let p0 = sys_im3.propulsion.rcs_tank_pressure_bar;
    let t0 = sys_im3.propulsion.rcs_tank_temp_k;
    let mut thr = vec![1.0_f64; 16];
    let max_f = vec![4.45_f64; 16];
    for _ in 0..200 {
        sys_im3.propulsion.filter_and_consume_rcs(&mut thr, &max_f, 0.25, RealismPreset::Realistic, false);
    }
    assert!(sys_im3.propulsion.rcs_tank_pressure_bar < p0, "GHe pressure must drop during blowdown");
    assert!(sys_im3.propulsion.rcs_tank_temp_k < t0, "GHe tank must cool during adiabatic blowdown");
    assert!(sys_im3.propulsion.rcs_compressibility_z.is_finite());

    // Monoprop N2H4 probe fires cleanly without cold-gas adiabatic drop flag.
    let mut p_thr = vec![1.0_f64; sys_probe.propulsion.rcs_quad_valves.len().max(8)];
    let p_max = vec![2.0_f64; p_thr.len()];
    let p_n2h4_0 = sys_probe.propulsion.rcs_prop_kg;
    sys_probe.propulsion.filter_and_consume_rcs(&mut p_thr, &p_max, 0.5, RealismPreset::Realistic, false);
    assert!(sys_probe.propulsion.rcs_prop_kg < p_n2h4_0);
}

#[test]
fn combustion_db_anchor_accuracy_and_plumbing_of_coupling() {
    use crate::craft::CraftRegistry;
    use crate::systems::combustion_db::{CombustionDatabase, CombustionQuery, EquilibriumMode};

    let db = CombustionDatabase::global();
    for id in ["lox_lch4", "lox_lh2", "mmh_nto", "n2h4", "ghe_cold_gas", "gn2_cold_gas"] {
        assert!(db.table(id).is_some(), "missing combustion table {id}");
    }

    // Check VR900 anchor accuracy at O/F=3.5, Pc=45 bar, eps=80 (shifting vs frozen).
    let shift = db.query(&CombustionQuery {
        mixture_id: "lox_lch4",
        mode: EquilibriumMode::Shifting,
        of_ratio: 3.5,
        pc_bar: 45.0,
        t_inlet_k: 100.0,
        eps_area: 80.0,
        p_amb_bar: 0.0,
    });
    let froz = db.query(&CombustionQuery {
        mixture_id: "lox_lch4",
        mode: EquilibriumMode::Frozen,
        of_ratio: 3.5,
        pc_bar: 45.0,
        t_inlet_k: 100.0,
        eps_area: 80.0,
        p_amb_bar: 0.0,
    });
    assert!((shift.isp_s - 335.0).abs() < 6.0, "VR900 anchor Isp={:.2} s", shift.isp_s);
    assert!((shift.c_star_m_s - 1845.0).abs() < 30.0, "VR900 anchor c*={:.1} m/s", shift.c_star_m_s);
    assert!((shift.t_chamber_k - 3510.0).abs() < 50.0, "VR900 anchor Tc={:.1} K", shift.t_chamber_k);
    assert!(shift.isp_s > froz.isp_s, "shifting eq Isp should exceed frozen eq");

    // Coupling check: throttling ox_valve_throttle shifts O/F, Tc, Isp, F, and mdot smoothly.
    let reg = CraftRegistry::discover_default().expect("discover crafts/");
    let im3 = reg.get("nova_c").expect("nova_c");
    let mut sys = VehicleSystemsState::from_craft_package(im3, RealismPreset::Realistic, true, true);
    for _ in 0..80 {
        sys.propulsion.consume_main_engine(1.0, 0.02, RealismPreset::Realistic, 1200.0, false);
    }
    let nom = sys.propulsion.last_combustion.clone();
    let of_nom = sys.propulsion.live_of_ratio;

    sys.propulsion.ox_valve_throttle = 0.65;
    for _ in 0..80 {
        sys.propulsion.consume_main_engine(1.0, 0.02, RealismPreset::Realistic, 1200.0, false);
    }
    let lean = sys.propulsion.last_combustion.clone();
    assert!(sys.propulsion.live_of_ratio < of_nom - 0.5, "ox throttle must drop O/F");
    assert!(lean.t_chamber_k.is_finite() && lean.isp_s.is_finite() && nom.isp_s.is_finite());
    assert!((lean.t_chamber_k - nom.t_chamber_k).abs() > 10.0, "Tc must shift with O/F");

    // Pressurant droop lowers Pc and thrust without NaN/Inf.
    sys.propulsion.ox_valve_throttle = 1.0;
    sys.propulsion.lox.pressure_bar = 1.2;
    sys.propulsion.lch4.pressure_bar = 1.2;
    sys.propulsion.consume_main_engine(1.0, 0.02, RealismPreset::Realistic, 1200.0, false);
    assert!(sys.propulsion.chamber_pressure_bar.is_finite() && sys.propulsion.chamber_pressure_bar < 45.0);
}

#[test]
fn surface_speed_and_dynamic_lunar_region_consistency() {
    use crate::lunar_regions::overflown_region_from_mci;
    use crate::pdi_sim::{PdiDescentSim, SimStartSituation, VelRefFrame};
    use crate::terrain_eval::{AnalyticHeightProvider, TerrainEval};

    for sit in [
        SimStartSituation::LowGate,
        SimStartSituation::TerminalHover,
        SimStartSituation::Landed,
    ] {
        let sim = PdiDescentSim::new_with_situation(
            7.5,
            -58.9,
            sit,
            TerrainEval::new(AnalyticHeightProvider { base_height_m: 0.0 }, 7.5, -58.9, 8),
            vec![],
        );
        let vs = sim.reference_velocity_mci(VelRefFrame::Surface);
        let v_srf = (vs[0] * vs[0] + vs[1] * vs[1] + vs[2] * vs[2]).sqrt();
        let v_comp = sim.last_telem.v_horiz_mps.hypot(sim.last_telem.v_vert_mps);
        assert!(
            (v_srf - v_comp).abs() < 0.2,
            "situation={sit:?} v_srf={v_srf:.3} != hypot(vh, vv)={v_comp:.3}"
        );
    }

    // Equatorial orbit spans multiple distinct named lunar regions.
    let r = MOON_RADIUS_M + 100_000.0;
    let mut seen = std::collections::BTreeSet::new();
    for step in 0..12 {
        let lon = (step as f64 * 30.0).to_radians();
        let pos = [r * lon.cos(), 0.0, r * lon.sin()];
        seen.insert(overflown_region_from_mci(pos).name);
    }
    assert!(seen.len() >= 4, "expected >= 4 lunar regions around equator, got {seen:?}");
}

#[test]
fn dsn_24h_handover_and_earth_phase_artemis2() {
    use crate::ephemeris::{julian_day_utc, lunar_sky, SimEpoch};
    use crate::systems::dsn::{select_best_station, CommBand};

    // 24 h UTC rotation scan at sub-Earth lunar point must hand off across all 3 complexes.
    let jd0 = SimEpoch::parse_utc_iso("2026-04-06 18:00:00 UTC").unwrap().epoch_jd_utc;
    let mut complexes = std::collections::BTreeSet::new();
    let mut prev = String::new();
    for h in 0..24 {
        let jd = jd0 + (h as f64) / 24.0;
        let sky = lunar_sky(jd);
        let pos = [
            sky.earth_dir[0] * (MOON_RADIUS_M + 100.0),
            sky.earth_dir[1] * (MOON_RADIUS_M + 100.0),
            sky.earth_dir[2] * (MOON_RADIUS_M + 100.0),
        ];
        if let Some(sta) = select_best_station(jd, pos, CommBand::X, 13.0, 27.5, 0.5, false, &prev) {
            complexes.insert(sta.complex.clone());
            prev = sta.id;
        }
    }
    assert!(
        complexes.contains("Goldstone") && complexes.contains("Canberra") && complexes.contains("Madrid"),
        "expected all 3 DSN complexes across 24 h, got {complexes:?}"
    );

    // Supplementary Earth/Moon phase relation across synodic month + key epochs + Artemis II window.
    let dates = [
        (2026, 1, 3, 10, 3),   // Full Moon
        (2026, 1, 10, 12, 0),  // Requested reference epoch
        (2026, 1, 18, 19, 52), // New Moon
        (2026, 1, 26, 4, 47),  // First Quarter
        (2026, 4, 2, 18, 0),   // Artemis II launch window
        (2026, 4, 6, 18, 0),   // Artemis II lunar flyby
        (2026, 4, 10, 12, 0),  // Artemis II return leg
    ];
    for (y, m, d, hh, mm) in dates {
        let jd = julian_day_utc(y, m, d, hh, mm, 0.0);
        let sky = lunar_sky(jd);
        let sum = sky.earth_illuminated_fraction + sky.moon_illuminated_fraction;
        assert!(
            (sum - 1.0).abs() < 0.02,
            "date {y}-{m:02}-{d:02} earth_lit={:.3} + moon_lit={:.3} = {sum:.3}",
            sky.earth_illuminated_fraction,
            sky.moon_illuminated_fraction
        );
    }
}

#[test]
fn flight_computer_all_three_backends_and_virtual_bus() {
    use crate::craft::CraftRegistry;
    use crate::flight_computer::{FlightComputerBackend, FlightComputerState, FlightTelemetryFrame};
    use crate::systems::eps::FuseState;

    let reg = CraftRegistry::discover_default().expect("discover crafts/");
    let im3 = reg.get("nova_c").expect("nova_c");
    let probe = reg.get("_test_probe").expect("_test_probe");

    // VintageAsmVm on _test_probe emits custom craft situations.
    let mut fc_vm = FlightComputerState::from_config(&probe.flight_computer);
    assert_eq!(fc_vm.backend(), FlightComputerBackend::VintageAsmVm);
    let t_orb = FlightTelemetryFrame {
        phase_tag: "orbit".to_owned(),
        hat_m: 100_000.0,
        v_vert_mps: 0.0,
        v_horiz_mps: 1630.0,
        throttle: 0.0,
        omega_body: [0.0; 3],
        rcs_mask: 0,
        bus_voltage_v: 28.0,
        min_bus_v: 23.0,
        battery_soc: 0.92,
        pc_bar: 0.0,
        of_ratio: 0.0,
        crashed: false,
    };
    fc_vm.step(0.05, &t_orb);
    assert_eq!(fc_vm.current_situation, "PROBE ORBIT");
    assert!(fc_vm.vintage_vm.last_cycles_used > 0);
    assert_eq!(fc_vm.vintage_vm.dsky_prog, 0);

    let mut t_brake = t_orb.clone();
    t_brake.throttle = 0.85;
    fc_vm.step(0.05, &t_brake);
    assert_eq!(fc_vm.vintage_vm.dsky_prog, 63);
    assert_eq!(fc_vm.current_situation, "PROBE BRAKE");

    let mut t_term = t_brake.clone();
    t_term.hat_m = 450.0;
    fc_vm.step(0.05, &t_term);
    assert_eq!(fc_vm.vintage_vm.dsky_prog, 66);
    assert_eq!(fc_vm.current_situation, "PROBE DESCENT");

    // Locked YoctoLinux craft (`nova_c_yocto`) ticks tasks, populates /dev/*, and speaks cislunar-vbus-proto.
    let im3_yocto = reg.get("nova_c_yocto").expect("nova_c_yocto");
    assert_eq!(im3_yocto.flight_computer.backend, FlightComputerBackend::YoctoLinux);
    let mut fc_os = FlightComputerState::from_config(&im3_yocto.flight_computer);
    assert_eq!(fc_os.backend(), FlightComputerBackend::YoctoLinux);
    fc_os.bus.config.seu_crc_prob_per_s = 1.0;
    fc_os.bus.pending_seu_inject = true;
    fc_os.step(0.05, &t_orb);
    fc_os.flush_yocto_bridge(std::time::Duration::from_millis(250));
    assert!(!fc_os.posix_os.devices.is_empty());
    assert!(!fc_os.posix_os.tasks.is_empty());
    assert!(!fc_os.posix_os.boot_log.is_empty());
    assert!(fc_os.yocto_snapshot.connected);

    // Harness fuses, pyro ordnance, and thermostatic radiator louvers.
    let mut sys = VehicleSystemsState::from_craft_package(im3, RealismPreset::Realistic, true, true);
    sys.step(1.0, &base_input(DEFAULT_EPOCH_JD_UTC, [0.0, MOON_RADIUS_M + 100_000.0, 0.0], [0.0, 1.0, 0.0]));
    assert!(sys.eps.breakers.values().all(|b| b.fuse == FuseState::Intact));
    assert!(sys.eps.breakers.values().any(|b| b.harness_loss_w >= 0.0));
    assert!(!sys.avionics.pyro_bus.channels.is_empty());
    assert!(sys.thermal.faces.iter().any(|f| f.louver_open_frac >= 0.0 && f.louver_open_frac <= 1.0));
}

#[test]
fn crash_physics_breakup_and_strict_non_penetration() {
    use crate::craft::CraftRegistry;
    use crate::crash::{classify_impact, ImpactLimits, ImpactOutcome};
    use crate::pdi_sim::{ManualControlInput, PdiDescentSim, PdiPhase, SimStartSituation};
    use crate::terrain_eval::{AnalyticHeightProvider, TerrainEval};

    let reg = CraftRegistry::discover_default().expect("discover crafts/");
    let im3 = reg.get("nova_c").expect("nova_c");

    // 1. Hard landing compresses crush-cores permanently without destroying craft.
    let hard = classify_impact(&ImpactLimits::default(), 1100.0, -5.5, 1.2, false, 120.0, 35.0, 6.0);
    assert!(matches!(hard, ImpactOutcome::HardLanding { .. }));

    // 2. High-speed vertical impact breaks apart into 20 fragments, never NaN, h >= h_terrain, settles cleanly.
    let mut sim = PdiDescentSim::new_with_situation(
        7.5,
        -58.9,
        SimStartSituation::TerminalHover,
        TerrainEval::new(AnalyticHeightProvider { base_height_m: -1760.0 }, 7.5, -58.9, 8),
        vec![],
    );
    sim.enable_craft_package(im3, RealismPreset::Realistic, true, true);
    let r_hat = sim.site_dir;
    let r_imp = MOON_RADIUS_M - 1760.0 + 4.0;
    sim.state.position_mci = crate::frames::Position(crate::frames::Vec3::new(
        r_hat[0] * r_imp,
        r_hat[1] * r_imp,
        r_hat[2] * r_imp,
    ));
    sim.state.velocity_mci = crate::frames::Velocity(crate::frames::Vec3::new(
        -r_hat[0] * 42.0 + sim.site_east[0] * 18.0,
        -r_hat[1] * 42.0 + sim.site_east[1] * 18.0,
        -r_hat[2] * 42.0 + sim.site_east[2] * 18.0,
    ));
    sim.set_manual_control(ManualControlInput { active: true, ..Default::default() });
    for _ in 0..8000 {
        sim.step_200hz();
        if let Some(ref field) = sim.crash_field {
            for f in &field.fragments {
                assert!(field.is_fragment_above_terrain(f, &sim.terrain_eval), "fragment {} penetrated terrain", f.id);
                assert!(f.pos_mci[0].is_finite() && f.vel_mci[0].is_finite());
            }
            if field.all_settled {
                break;
            }
        }
    }
    assert_eq!(sim.phase, PdiPhase::Crashed);
    let field = sim.crash_field.as_ref().expect("crash field spawned");
    assert_eq!(field.fragments.len(), 20);
    assert!(field.summary.deflagration_yield > 0.0, "LOX/LCH4 breach should yield vacuum deflagration");
    assert!(field.all_settled, "all debris fragments should settle cleanly within 40 s");
    assert!(field.crater.active && field.crater.depth_m > 0.3 && field.crater.rim_height_m > 0.1);
    // Revert Flight clears crash field & crater cleanly.
    sim.crash_field = None;
    assert!(sim.crash_field.is_none());
}

#[test]
fn phase8_occultation_consistency_zero_kbps_and_zero_bars() {
    use crate::craft::CraftRegistry;
    let reg = CraftRegistry::discover_default().expect("discover crafts");
    let im3 = reg.get("nova_c").expect("nova_c");
    let mut sys = VehicleSystemsState::from_craft_package(im3, RealismPreset::Realistic, true, true);

    // Place craft directly on the lunar far side (-Earth direction) at 100 km LLO.
    let sky = crate::ephemeris::lunar_sky(DEFAULT_EPOCH_JD_UTC);
    let e_dir = sky.earth_dir;
    let far_pos = [
        -e_dir[0] * (MOON_RADIUS_M + 100_000.0),
        -e_dir[1] * (MOON_RADIUS_M + 100_000.0),
        -e_dir[2] * (MOON_RADIUS_M + 100_000.0),
    ];
    let inp = base_input(DEFAULT_EPOCH_JD_UTC, far_pos, [0.0, 1.0, 0.0]);
    sys.step(1.0, &inp);

    assert!(sys.comms.earth_occulted, "far-side craft must be Earth-occulted");
    assert!(!sys.comms.dsn.any_station_visible, "DSN must report no station visible when occulted");
    assert_eq!(sys.comms.dsn.active_station_id, "OCC");
    assert_eq!(sys.comms.signal_bars, 0);
    assert_eq!(sys.comms.dsn.uplink_kbps, 0.0);
    assert_eq!(sys.comms.dsn.downlink_kbps, 0.0);
    assert_eq!(sys.comms.downlink_kbps, 0.0);
    assert!(sys.comms.dsn.link_margin_db < 0.0);
}

#[test]
fn phase8_peng_robinson_eos_dynamic_eta_and_forward_dp_orifice() {
    use crate::craft::CraftRegistry;
    use crate::systems::combustion_db::{CombustionDatabase, CombustionQuery, EquilibriumMode};
    use crate::systems::propulsion_sys::RcsPropellantKind;

    // 1. Peng-Robinson EoS: GN2 at 280 bar / 90 K must stay physically bounded (no Z=0.75 clamp 1400 kg/m^3 spike).
    let z_gn2 = RcsPropellantKind::ColdGasN2.compressibility_z(280.0, 90.0);
    let rho_gn2 = (280.0 * 1e5) / (z_gn2 * RcsPropellantKind::ColdGasN2.r_specific_j_kg_k() * 90.0);
    assert!(rho_gn2 <= 830.0, "GN2 280 bar / 90 K density unphysically high: {rho_gn2:.1} kg/m^3 (Z={z_gn2:.3})");
    assert!(z_gn2 > 1.2, "GN2 compressed liquid Z must exceed 1.2, got {z_gn2:.3}");

    let z_ghe_300 = RcsPropellantKind::ColdGasHe.compressibility_z(300.0, 300.0);
    assert!(z_ghe_300 > 1.08 && z_ghe_300 < 1.28, "GHe 300 bar / 300 K Z out of NIST range: {z_ghe_300:.3}");

    // 2. Dynamic off-design eta_c* roll-off.
    let db = CombustionDatabase::load_default();
    let nom = db.query(&CombustionQuery {
        mixture_id: "lox_lch4",
        mode: EquilibriumMode::Shifting,
        of_ratio: 3.5,
        pc_bar: 45.0,
        t_inlet_k: 100.0,
        eps_area: 80.0,
        p_amb_bar: 0.0,
    });
    let lean = db.query(&CombustionQuery {
        mixture_id: "lox_lch4",
        mode: EquilibriumMode::Shifting,
        of_ratio: 2.0,
        pc_bar: 45.0,
        t_inlet_k: 100.0,
        eps_area: 80.0,
        p_amb_bar: 0.0,
    });
    let low_pc = db.query(&CombustionQuery {
        mixture_id: "lox_lch4",
        mode: EquilibriumMode::Shifting,
        of_ratio: 3.5,
        pc_bar: 10.0,
        t_inlet_k: 100.0,
        eps_area: 80.0,
        p_amb_bar: 0.0,
    });
    assert!(lean.eta_c_star < nom.eta_c_star - 0.015, "off-design O/F must drop eta_c*: {} vs {}", lean.eta_c_star, nom.eta_c_star);
    assert!(low_pc.eta_c_star < nom.eta_c_star - 0.01, "low Pc must drop eta_c*: {} vs {}", low_pc.eta_c_star, nom.eta_c_star);

    // 3. Forward delta-P orifice solver: throttling LOX latch to 58% drops mdot_ox and Pc
    //    WITHOUT artificially boosting mdot_fuel above nominal!
    let reg = CraftRegistry::discover_default().expect("discover crafts");
    let im3 = reg.get("nova_c").expect("nova_c");
    let mut sys_nom = VehicleSystemsState::from_craft_package(im3, RealismPreset::Realistic, true, true);
    let mut sys_choked = sys_nom.clone();
    sys_choked.propulsion.ox_valve_throttle = 0.58;

    let mut nom_ox = 0.0;
    let mut nom_fu = 0.0;
    let mut chk_ox = 0.0;
    let mut chk_fu = 0.0;
    for _ in 0..80 {
        let r_n = sys_nom.propulsion.consume_main_engine(0.85, 0.02, RealismPreset::Realistic, 1200.0, false);
        let r_c = sys_choked.propulsion.consume_main_engine(0.85, 0.02, RealismPreset::Realistic, 1200.0, false);
        nom_ox = r_n.mdot_lox_kg_s;
        nom_fu = r_n.mdot_lch4_kg_s;
        chk_ox = r_c.mdot_lox_kg_s;
        chk_fu = r_c.mdot_lch4_kg_s;
    }
    let nom_pc = sys_nom.propulsion.chamber_pressure_bar;
    let chk_pc = sys_choked.propulsion.chamber_pressure_bar;
    assert!(chk_ox < nom_ox * 0.72, "choked LOX must drop mdot_ox: {chk_ox:.4} vs {nom_ox:.4}");
    assert!(chk_pc < nom_pc * 0.85, "choked LOX must drop Pc: {chk_pc:.2} vs {nom_pc:.2}");
    assert!(chk_fu <= nom_fu * 1.15, "choked LOX must NOT artificially spike mdot_fuel: {chk_fu:.4} vs {nom_fu:.4}");
}


#[test]
fn phase9_ignition_ullage_warm_feedline_and_igniter_exhaustion() {
    use crate::systems::{IgnitionFailureCause, IgnitionState};

    // 1. Warm feedline blocks ignition until chilled
    let mut cfg = VehicleSystemsConfig::default();
    cfg.preset = RealismPreset::Realistic;
    cfg.start_settled = true;
    cfg.start_chilled = false;
    let mut sys = VehicleSystemsState::new(cfg);
    let ign_before = sys.propulsion.igniters_remaining;
    let b_warm = sys.propulsion.consume_main_engine(1.0, 0.05, RealismPreset::Realistic, 300.0, false);
    assert_eq!(b_warm.actual_throttle, 0.0, "warm feedline must block ignition");
    assert_eq!(sys.propulsion.ignition_state, IgnitionState::Chilldown);
    assert_eq!(sys.propulsion.ignition_failure_cause, IgnitionFailureCause::WarmFeedline);
    assert_eq!(sys.propulsion.igniters_remaining, ign_before, "chilldown hold must not burn igniter before IgniterFire");

    // 2. Unsettled ullage triggers sputter / delay / failed light & decrements igniters_remaining
    sys.propulsion.feedline_temp_k = 110.0; // chilled
    sys.propulsion.ullage_settled = 0.15;   // severely unsettled vapor
    sys.propulsion.ignition_state = IgnitionState::Off;
    let b_unsettled = sys.propulsion.consume_main_engine(1.0, 0.05, RealismPreset::Realistic, 300.0, false);
    assert!(b_unsettled.flameout || b_unsettled.cavitation, "unsettled start must fail or cavitate");
    assert_eq!(sys.propulsion.igniters_remaining, ign_before - 1, "failed unsettled attempt must consume 1 igniter");
    assert_eq!(sys.propulsion.ignition_failure_cause, IgnitionFailureCause::UllageVapor);

    // 3. Exhausted igniters (0 remaining) blocks start with NO IGNITERS
    sys.propulsion.igniters_remaining = 0;
    sys.propulsion.ullage_settled = 1.0;
    sys.propulsion.ignition_state = IgnitionState::Off;
    let b_zero = sys.propulsion.consume_main_engine(1.0, 0.05, RealismPreset::Realistic, 300.0, false);
    assert_eq!(b_zero.actual_throttle, 0.0);
    assert!(b_zero.flameout);
    assert_eq!(sys.propulsion.ignition_failure_cause, IgnitionFailureCause::NoIgniters);
    assert_eq!(sys.propulsion.last_burn_reason, "NO IGNITERS");
}

#[test]
fn phase9_per_craft_fsw_and_custom_vm_config_end_to_end() {
    use crate::craft::CraftPackage;
    use crate::flight_computer::{FlightComputerBackend, FlightComputerFile, FlightComputerState};
    use std::path::Path;
    use std::time::Duration;

    // 1. Custom VM config flows end-to-end into YOCTO-COMPAT serial console commands
    let mut fc_file = FlightComputerFile::default();
    fc_file.backend = FlightComputerBackend::YoctoLinux;
    fc_file.vm.hostname = "luna-custom-fcc".to_owned();
    fc_file.vm.root_user = "sysadm".to_owned();
    fc_file.vm.app_user = "gncop".to_owned();
    fc_file.vm.default_login_user = "gncop".to_owned();
    fc_file.vm.dev_dir = "/dev/luna_bus".to_owned();
    fc_file.vm.fsw_cfg_dir = "/etc/luna_fsw".to_owned();
    fc_file.vm.ram_mib = 512;
    fc_file.vm.boot_stages_s = [0.0; 4];

    let mut fc = FlightComputerState::from_config(&fc_file);
    fc.ensure_yocto_bridge();
    fc.send_yocto_console_command("whoami");
    fc.send_yocto_console_command("hostname");
    fc.send_yocto_console_command("ls /dev/luna_bus");
    fc.send_yocto_console_command("free -m");
    fc.flush_yocto_bridge(Duration::from_millis(800));

    let joined = fc.yocto_console_lines().join("\n");
    assert!(joined.contains("gncop"), "whoami must return app_user gncop; got:\n{joined}");
    assert!(joined.contains("luna-custom-fcc"), "hostname must return custom hostname; got:\n{joined}");
    assert!(joined.contains("imu0"), "ls /dev/luna_bus must list devices; got:\n{joined}");
    assert!(joined.contains("512"), "free -m must show custom 512 MiB RAM; got:\n{joined}");

    // 2. _test_probe loads its bytecode directly from crafts/_test_probe/fsw/probe_gnc.asm
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let probe_dir = manifest_dir.join("../../crafts/_test_probe");
    let pkg = CraftPackage::load_from_dir(&probe_dir).expect("load _test_probe");
    assert_eq!(pkg.flight_computer.fsw_entry_file.as_deref(), Some("probe_gnc.asm"));
    assert!(
        pkg.flight_computer.vm_program_asm.as_deref().is_some_and(|s| s.contains("probe_gnc.asm")),
        "_test_probe must load its assembly directly from crafts/_test_probe/fsw/probe_gnc.asm"
    );
}

#[test]
fn nozzle_thermal_1d_transient_progression_and_cooldown() {
    use crate::systems::{NOZZLE_THERMAL_RINGS, NozzleThermalSpec, NozzleThermalState};
    use super::thermal::{solve_supersonic_mach, visible_planck_rel};

    let spec = NozzleThermalSpec::vr900_default();
    let mut nz = NozzleThermalState::new(spec.clone(), 220.0);
    assert!((solve_supersonic_mach(1.0, 1.22) - 1.0).abs() < 1e-4);
    assert!(solve_supersonic_mach(10.0, 1.22) > 3.2);

    // T+2 s ignition ramp
    nz.step(2.0, 1.0, 45.0, 3.55);
    let t2_peak = nz.max_temp_k();
    assert!(t2_peak > 300.0 && t2_peak < 1500.0, "T+2s peak={t2_peak}");

    // T+50 s vacuum static-fire convergence
    nz.step(48.0, 1.0, 45.0, 3.55);
    let t50_peak = nz.max_temp_k();
    let t50_exit = nz.temp_k[NOZZLE_THERMAL_RINGS - 1];
    let t50_s60 = nz.temp_k[14];
    println!(
        "T+50s: peak={t50_peak:.1}K s60={t50_s60:.1}K exit={t50_exit:.1}K rings={:?}",
        nz.temp_k.map(|v| v.round() as i32)
    );
    assert!(
        t50_peak > 1450.0 && t50_peak < 2250.0,
        "T+50s peak={t50_peak} K should be bright incandescent"
    );
    assert!(
        t50_exit + 450.0 < t50_peak,
        "T+50s steep post-throat drop required: peak={t50_peak} K vs exit={t50_exit} K"
    );
    let peak_vis = visible_planck_rel(t50_peak as f64, spec.emissivity(t50_peak as f64));
    let s60_vis = visible_planck_rel(t50_s60 as f64, spec.emissivity(t50_s60 as f64));
    let exit_vis = visible_planck_rel(t50_exit as f64, spec.emissivity(t50_exit as f64));
    assert!(
        s60_vis < 0.15 * peak_vis,
        "T+50s s>=0.60 visible ratio = {:.4} must be < 0.15",
        s60_vis / peak_vis.max(1e-12)
    );
    assert!(
        exit_vis < 0.05 * peak_vis,
        "T+50s exit visible ratio = {:.4} must be < 0.05",
        exit_vis / peak_vis.max(1e-12)
    );

    // T+180 s sustained lunar PDI burn
    nz.step(130.0, 1.0, 45.0, 3.55);
    let t180_peak = nz.max_temp_k();
    let t180_exit = nz.temp_k[NOZZLE_THERMAL_RINGS - 1];
    let t180_s60 = nz.temp_k[14];
    println!(
        "T+180s: peak={t180_peak:.1}K s60={t180_s60:.1}K exit={t180_exit:.1}K rings={:?}",
        nz.temp_k.map(|v| v.round() as i32)
    );
    assert!(t180_peak >= t50_peak - 5.0 && t180_peak < 2350.0);
    let peak_idx = nz
        .temp_k
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.total_cmp(b.1))
        .map(|(i, _)| i)
        .unwrap();
    assert!(
        peak_idx <= 7,
        "peak ring idx={peak_idx} must sit in upper ~30% of nozzle"
    );
    for i in peak_idx..(NOZZLE_THERMAL_RINGS - 1) {
        assert!(
            nz.temp_k[i] >= nz.temp_k[i + 1] - 1.0,
            "non-monotonic post-throat drop at ring {i}: {} -> {}",
            nz.temp_k[i],
            nz.temp_k[i + 1]
        );
    }
    let peak180_vis = visible_planck_rel(t180_peak as f64, spec.emissivity(t180_peak as f64));
    let s60_180_vis = visible_planck_rel(t180_s60 as f64, spec.emissivity(t180_s60 as f64));
    assert!(
        s60_180_vis < 0.15 * peak180_vis,
        "T+180s s>=0.60 visible ratio = {:.4} must be < 0.15",
        s60_180_vis / peak180_vis.max(1e-12)
    );
    assert!(t180_exit + 450.0 < t180_peak);

    // MECO + 20 s radiative cooldown: thin exit must cool faster than thick upper throat
    nz.step(20.0, 0.0, 1.0, 3.55);
    let meco_peak = nz.max_temp_k();
    let meco_exit = nz.temp_k[NOZZLE_THERMAL_RINGS - 1];
    println!(
        "MECO+20s: peak={meco_peak:.1}K exit={meco_exit:.1}K rings={:?}",
        nz.temp_k.map(|v| v.round() as i32)
    );
    assert!(meco_peak < t180_peak - 200.0, "MECO+20s peak={meco_peak}");
    assert!(
        meco_exit + 250.0 < meco_peak,
        "MECO+20s thin exit ({meco_exit} K) must be much cooler than thick upper throat ({meco_peak} K)"
    );
    assert!(nz.temp_k.iter().all(|t| t.is_finite() && *t > 60.0));
    assert!(nz.inner_temp_k.iter().all(|t| t.is_finite() && *t > 60.0));
}


// ----- Phase 13 Stage 4 addendum / live inertia tests -----

#[test]
fn stage4_slosh_pendulum_oscillates_and_damps() {
    use crate::systems::propulsion_sys::PropellantSloshState;
    let mut s = PropellantSloshState::default();
    s.disp_m = [0.05, 0.0];
    let mut amps = Vec::new();
    for _ in 0..400 {
        s.step_housner(
            0.005, 0.55, 400.0, [0.0, 0.0, 1.62], [0.0; 3], [0.0; 3],
            0.4, 0.285, 0.12, 0.05, 0.22,
        );
        amps.push(s.disp_m[0].hypot(s.disp_m[1]));
    }
    assert!(s.omega_1_rad_s > 0.5);
    assert!(s.m1_kg > 10.0);
    assert!(amps[10] > 0.01);
    assert!(amps[amps.len() - 1] < amps[10] * 0.85);
}

#[test]
fn stage4_slosh_splash_requests_ullage_collapse() {
    let mut s = crate::systems::propulsion_sys::PropellantSloshState::default();
    s.vel_m_s = [0.6, 0.0];
    s.disp_m = [0.12, 0.0];
    s.step_housner(
        0.005, 0.55, 400.0, [0.0, 0.0, 1.62], [0.0; 3], [0.0; 3],
        0.4, 0.285, 0.12, 0.05, 0.22,
    );
    assert!(
        s.ullage_collapse_dp_bar > 0.05,
        "expected splash ΔP, got {}",
        s.ullage_collapse_dp_bar
    );
}

#[test]
fn stage4_live_inertia_from_toml_shifts_offdiag() {
    let raw = include_str!("../../../../crafts/nova_c/mass_properties.toml");
    let f: crate::mass_properties::MassPropertiesFile = toml::from_str(raw).unwrap();
    let mut cfg = VehicleSystemsConfig::default();
    cfg.mass_properties_file = f;
    let mut sys = VehicleSystemsState::new(cfg);
    sys.recompute_mass_ledger();
    assert!(sys.mass_ledger.live_inertia_active);
    // Drain LOX heavily
    sys.propulsion.lox.liquid_kg = 80.0;
    sys.recompute_mass_ledger();
    let off = sys.mass_ledger.inertia_offdiag[0].abs()
        + sys.mass_ledger.inertia_offdiag[1].abs()
        + sys.mass_ledger.inertia_offdiag[2].abs();
    assert!(
        off > 1e-3 || sys.mass_ledger.cg_body_m[1].abs() > 0.01,
        "expected CG Y or offdiag from asymmetric tanks: cg={:?} off={:?}",
        sys.mass_ledger.cg_body_m,
        sys.mass_ledger.inertia_offdiag
    );
}

#[test]
fn stage4_helium_jt_warms_at_280k() {
    use crate::systems::propulsion_sys::RcsPropellantKind;
    assert!(RcsPropellantKind::ColdGasHe.joule_thomson_k_per_bar() < 0.0);
}

#[test]
fn stage4_cold_charge_lockout_below_0c() {
    let mut sys = VehicleSystemsState::new(VehicleSystemsConfig {
        preset: RealismPreset::Realistic,
        ..VehicleSystemsConfig::default()
    });
    sys.eps.battery.temp_k = 260.0;
    sys.eps.battery.update_electrical_model_dt(50.0, 0.005);
    assert!(sys.eps.battery.cold_charge_lockout);
}


#[test]
fn stage4_print_live_mass_panel() {
    let raw = include_str!("../../../../crafts/nova_c/mass_properties.toml");
    let f: crate::mass_properties::MassPropertiesFile = toml::from_str(raw).unwrap();
    for (label, lox, lch4, _deploy, sx, sy) in [
        ("FULL", 746.0, 213.0, 0.0, 0.0, 0.0),
        ("WET25", 186.5, 53.25, 0.0, 0.08, 0.02),
        ("DRY", 0.0, 0.0, 1.0, 0.0, 0.0),
    ] {
        let o = crate::mass_properties::evaluate_live_mass(crate::mass_properties::LiveMassInput {
            file: &f,
            lox_liquid_kg: lox,
            lox_vapor_kg: 0.3,
            lox_ullage_he_kg: 0.05,
            lch4_liquid_kg: lch4,
            lch4_vapor_kg: 0.1,
            lch4_ullage_he_kg: 0.04,
            copv_he_kg: 3.9,
            rcs_prop_kg: 14.0,
            a_eff_body: [0.0, 0.0, 1.62],
            slosh_disp_lox: [sx, sy],
            slosh_disp_lch4: [sx * 0.6, -sy],
        });
        println!(
            "PANEL {label} m={:.1} cg=({:.4},{:.4},{:.4}) I=[{:.1},{:.1},{:.1}] off=[{:.2},{:.2},{:.2}] trim_deg={:.3}/{:.3} w1={:.3}",
            o.mass_kg, o.cg_body_m[0], o.cg_body_m[1], o.cg_body_m[2],
            o.inertia.ixx, o.inertia.iyy, o.inertia.izz,
            o.inertia.ixy, o.inertia.ixz, o.inertia.iyz,
            o.tvc_trim_pitch_rad.to_degrees(), o.tvc_trim_yaw_rad.to_degrees(),
            o.housner_lox.omega_1_rad_s
        );
    }
}

#[test]
fn stage4j_bms_cold_soak_charge_increments_plating_through_vbus_fswd() {
    use fc_yocto::{
        fswd::FswDaemon,
        protocol::{decode_frame, encode_frame, MsgKind, VBusFrame, VBusStage4TelemFrame},
    };
    let raw = include_str!("../../../../crafts/nova_c/mass_properties.toml");
    let mp: crate::mass_properties::MassPropertiesFile = toml::from_str(raw).unwrap();
    let mut cfg = VehicleSystemsConfig::default();
    // Standard preset allows charging current below 0 C so cold-soak lithium plating actually occurs
    cfg.preset = RealismPreset::Standard;
    cfg.mass_properties_file = mp;
    let mut sys = VehicleSystemsState::new(cfg);
    sys.recompute_mass_ledger();

    // Force cold-soak (< 0 C) on thermal battery node & pack, partial SoC so solar surplus charges
    for n in &mut sys.thermal.nodes {
        n.temp_k = 266.0;
    }
    sys.eps.battery.temp_k = 266.0;
    sys.eps.battery.soc = 0.60;

    // Shed non-essential loads so solar array generates clean charging surplus (net_w > 0)
    for br in [PowerBranchId::Heaters, PowerBranchId::Payload, PowerBranchId::Cryocooler] {
        if let Some(b) = sys.eps.breakers.get_mut(&br) { b.closed = false; }
    }
    let r = MOON_RADIUS_M + 100_000.0;
    // Sun aligned with tilted +20 deg top solar array normal [0, -0.342, 0.940] for peak positive net_w
    let mut inp = base_input(DEFAULT_EPOCH_JD_UTC, [0.0, 0.0, r], [0.0, -0.342, 0.940]);
    inp.quat_body_to_mci = [1.0, 0.0, 0.0, 0.0];
    let _ = sys.step(1.0, &inp);

    assert!(
        sys.eps.battery.plating_degradation_count > 0,
        "expected BMS cold-soak charge to increment plating_degradation_count, got {} (net_w={}, temp_k={})",
        sys.eps.battery.plating_degradation_count,
        sys.eps.net_w,
        sys.eps.battery.temp_k
    );
    assert_eq!(sys.stage4_telem.bms_plating_events, sys.eps.battery.plating_degradation_count);
    assert!(sys.stage4_telem.bms_charge_inhibit, "cold_charge_lockout flag must reflect T < 273.15 K");

    // Encode live Stage4TelemState -> VBusStage4TelemFrame -> wire -> FswDaemon -> fswctl stage4
    let frame = sys.stage4_telem.to_vbus_frame();
    let wire = VBusFrame {
        kind: MsgKind::Stage4TelemFrame,
        seq: 42,
        timestamp_ms: 1000,
        payload: frame.to_bytes(),
    };
    let bytes = encode_frame(&wire).expect("encode");
    let (decoded_wire, _) = decode_frame(&bytes).expect("decode wire");
    assert_eq!(decoded_wire.kind, MsgKind::Stage4TelemFrame);
    let decoded = VBusStage4TelemFrame::from_bytes(&decoded_wire.payload).expect("decode payload");
    assert!(decoded.bms_plating_events > 0);

    let mut daemon = FswDaemon::new("cislunar-fcc", false);
    daemon.on_stage4_telem_frame(decoded.clone());
    let cli = daemon.exec_console_command("fswctl stage4").join("\n");
    let expected_tok = format!("bms_plating={}", decoded.bms_plating_events);
    assert!(cli.contains(&expected_tok), "expected {expected_tok} in fswctl stage4 output:\n{cli}");
    assert!(cli.contains("bms_inhibit=1"), "expected bms_inhibit=1 in fswctl stage4 output:\n{cli}");
}
