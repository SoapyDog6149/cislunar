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
    let spec = VehicleSpec::nova_c_im3();
    let cfg = VehicleSystemsConfig {
        preset: RealismPreset::Realistic,
        spec,
        start_chilled: true,
        start_settled: true,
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
    assert!(saw_prv && saw_vent, "PRV must crack open and vent vapor");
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

    // Near-side LOS toward Earth
    let near_pos = [ed[0] * r, ed[1] * r, ed[2] * r];
    let ssr0 = sys.ssr.used_mb();
    sys.step(10.0, &base_input(jd, near_pos, sky.sun_dir));
    assert!(!sys.comms.earth_occulted && sys.comms.link_state == LinkState::HgaLock);
    assert!(sys.comms.downlink_kbps > 500.0, "HGA lock should achieve high kbps, got {}", sys.comms.downlink_kbps);
    assert!((sys.comms.one_way_light_time_s - 1.28).abs() < 0.15, "light time = {}", sys.comms.one_way_light_time_s);
    assert!(sys.ssr.downlinked_telemetry_mb + sys.ssr.downlinked_science_mb > 0.0, "SSR must drain during LOS");
    let _ = ssr0;

    // Far-side behind Moon: occulted blackout
    let far_pos = [-ed[0] * r, -ed[1] * r, -ed[2] * r];
    sys.step(10.0, &base_input(jd, far_pos, sky.sun_dir));
    assert!(CommsState::check_lunar_occultation(far_pos, ed));
    assert!(sys.comms.earth_occulted && sys.comms.link_state == LinkState::Occulted);
    assert_eq!(sys.comms.downlink_kbps, 0.0);
    assert_eq!(sys.comms.signal_bars, 0);

    // AOS restores link
    sys.step(10.0, &base_input(jd, near_pos, sky.sun_dir));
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
