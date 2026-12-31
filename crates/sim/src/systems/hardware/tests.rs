//! Phase 11 Stage 2 automated test suite covering actuators/drivers, heterogeneous virtual buses,
//! harnesses/EMI, power electronics/LDO/SSPC, valves/fluid/burst-discs, transducers, RF/pyro,
//! serde snapshots, and multi-craft performance.

use std::path::PathBuf;

use crate::craft::CraftPackage;
use crate::systems::hardware::*;

fn crafts_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .join("crafts")
}

fn load_hw(craft_id: &str) -> HardwareGraphState {
    let pkg = CraftPackage::load_from_dir(&crafts_root().join(craft_id))
        .unwrap_or_else(|e| panic!("failed to load craft {craft_id}: {e}"));
    let hw = HardwareGraphState::compile(&pkg.hardware);
    assert!(hw.enabled, "craft {craft_id} hardware graph should be enabled");
    hw
}

#[test]
fn stage2_actuator_motor_driver_stall_i2t_heating_backlash_and_faults() {
    let mut hw = load_hw("nova_c");
    let inp = HardwareStepInput::default();

    // 1. Verify R_w(T) copper temp coefficient (+0.39%/K)
    let r20 = hw.actuators.r_w_20c[0];
    hw.actuators.coil_temp_k[0] = 393.15; // +100 K above 20 C
    hw.actuators.cmd_pos_rad[0] = 0.12;
    hw.actuators.cmd_active[0] = true;
    hw.step(0.005, &inp);
    let r_hot = hw.actuators.r_w_live_ohm[0];
    assert!(
        (r_hot / r20 - 1.393).abs() < 0.03,
        "copper R_w(+100 K) expected ~1.393x, got {:.3}x",
        r_hot / r20
    );

    // 2. Jam gear -> stall current -> I^2 t foldback & H-bridge R_ds(on) heating into thermal node
    hw.actuators.coil_temp_k[0] = 293.15;
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::Actuator,
        0,
        PinFaultKind::JammedGear,
    ));
    let mut saw_foldback = false;
    let mut total_drv_heat = 0.0;
    let mut node_heat_seen = 0.0;
    for _ in 0..400 {
        let out = hw.step(0.005, &inp);
        if hw.actuators.i2t_foldback_scale[0] < 0.5 {
            saw_foldback = true;
        }
        total_drv_heat += hw.actuators.driver_heat_w[0];
        let tnode = hw.actuators.thermal_node_idx[0] as usize;
        node_heat_seen += out.node_heat_w[tnode];
    }
    assert!(saw_foldback, "stalled actuator must trigger I^2 t foldback");
    assert!(total_drv_heat > 10.0, "H-bridge R_ds(on) + switching loss must heat driver");
    assert!(node_heat_seen > 10.0, "driver/coil waste heat must dump into linked thermal node");
    assert!(hw.actuators.driver_temp_k[0] > 293.5, "driver die temp must rise under stall");

    // 3. Gearbox backlash & stiction on actuator 1 (tvc_yaw)
    hw.actuators.cmd_pos_rad[1] = 0.0;
    hw.actuators.pos_rad[1] = 0.0;
    hw.actuators.vel_rad_s[1] = 0.0;
    hw.actuators.backlash_play_rad[1] = -0.5 * hw.actuators.backlash_rad[1];
    hw.actuators.cmd_pos_rad[1] = 0.0002; // tiny command inside stiction/backlash deadband
    hw.step(0.005, &inp);
    assert!(
        hw.actuators.pos_rad[1].abs() < 1e-4,
        "tiny command below stiction/backlash must not jump output shaft"
    );

    // 4. FET short & encoder slip fault propagation
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::Actuator,
        1,
        PinFaultKind::FetShort,
    ));
    hw.step(0.005, &inp);
    assert!(
        hw.actuators.current_a[1].abs() > 15.0,
        "FET short must draw high short-circuit current, got {:.2} A",
        hw.actuators.current_a[1]
    );
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::Actuator,
        1,
        PinFaultKind::Repair,
    ));
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::Actuator,
        1,
        PinFaultKind::EncoderSlip { slip_deg: 5.0 },
    ));
    hw.step(0.005, &inp);
    let slip_err_deg = (hw.actuators.encoder_pos_rad[1] - hw.actuators.pos_rad[1]).to_degrees();
    assert!(
        (slip_err_deg - 5.0).abs() < 0.2,
        "encoder slip expected ~5.0 deg, got {slip_err_deg:.2} deg"
    );
}

#[test]
fn stage2_virtual_buses_can_1553b_i2c_harness_and_emi() {
    // 1. CAN priority arbitration + missing 120 Ohm termination -> BusOff -> auto-recovery
    assert_eq!(BusesSoa::arbitrate_can(&[0x240, 0x101, 0x120]), 0x101);
    let mut hw = load_hw("nova_c");
    let inp = HardwareStepInput::default();
    let can_a_idx = hw.buses.ids.iter().position(|x| x == "can_a").unwrap();

    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::Bus,
        can_a_idx,
        PinFaultKind::Missing120OhmTerm,
    ));
    for _ in 0..40 {
        hw.step(0.005, &inp);
    }
    assert_eq!(
        hw.buses.can_state[can_a_idx],
        CanBusState::BusOff,
        "missing 120 Ohm termination must drive CAN into BusOff"
    );
    assert!(hw.buses.tec[can_a_idx] >= 256);
    // Redundant partner CAN-B keeps the route healthy!
    assert!(hw.buses.is_route_healthy(can_a_idx as i16));

    // Restore 120 Ohm termination -> auto-recovery back to ErrorActive
    hw.buses.terminated_120_ohm[can_a_idx] = true;
    for _ in 0..15 {
        hw.step(0.005, &inp);
    }
    assert_eq!(
        hw.buses.can_state[can_a_idx],
        CanBusState::ErrorActive,
        "restoring 120 Ohm termination must allow BusOff auto-recovery"
    );

    // 2. I2C stuck-SDA 9-clock recovery routine
    let i2c_idx = hw.buses.ids.iter().position(|x| x == "i2c_housekeeping").unwrap();
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::Bus,
        i2c_idx,
        PinFaultKind::I2cStuckSda,
    ));
    hw.step(0.005, &inp);
    assert!(hw.buses.i2c_sda_stuck[i2c_idx], "I2C SDA should initially remain stuck");
    for _ in 0..12 {
        hw.step(0.005, &inp);
    }
    assert!(
        !hw.buses.i2c_sda_stuck[i2c_idx] && hw.buses.i2c_recoveries_completed[i2c_idx] >= 1,
        "9-clock SCL recovery must release stuck SDA"
    );

    // 3. AWG harness I^2 R voltage drop & EMI crosstalk spike on analog line
    let mut emi_inp = HardwareStepInput::default();
    emi_inp.main_bus_current_a = 18.0;
    emi_inp.ignition_pulse = true;
    emi_inp.gimbal_activity = 1.0;
    hw.step(0.005, &emi_inp);
    assert!(
        hw.harnesses.v_drop_v[0] > 0.05 && hw.harnesses.joule_heat_w[0] > 0.5,
        "harness must compute AWG I*R drop ({:.4} V) and I^2*R heat ({:.4} W)",
        hw.harnesses.v_drop_v[0],
        hw.harnesses.joule_heat_w[0]
    );
    assert!(
        hw.analog_lines.emi_spike_val[0] > 0.05,
        "ignition/PWM switching must induce EMI crosstalk spike on analog line, got {:.4}",
        hw.analog_lines.emi_spike_val[0]
    );

    // 4. MIL-STD-1553B BC -> RT -> BM word schedule on apollo_lm_block2
    let mut lm = load_hw("apollo_lm_block2");
    let b1553 = lm.buses.ids.iter().position(|x| x == "mil1553b_a").unwrap();
    assert_eq!(lm.buses.protocol[b1553], BusProtocol::MilStd1553B);
    for _ in 0..20 {
        lm.step(0.005, &inp);
    }
    assert!(lm.buses.mil1553_bc_words[b1553] >= 160);
    assert!(lm.buses.mil1553_rt_words[b1553] >= 800);
    assert_eq!(
        lm.buses.mil1553_bm_words[b1553],
        lm.buses.mil1553_bc_words[b1553] + lm.buses.mil1553_rt_words[b1553]
    );
}

#[test]
fn stage2_power_electronics_valves_transducers_and_rf_pyro() {
    let mut hw = load_hw("nova_c");
    let mut inp = HardwareStepInput::default();

    // 1. LDO dropout under severe 2-RC sag triggering PGOOD reset
    hw.step(0.005, &inp);
    let ldo_idx = hw.power.rail_ids.iter().position(|x| x == "rail_3v3_fcc").unwrap();
    assert!(hw.power.rail_pgood[ldo_idx]);
    inp.main_bus_v = 4.2; // severe upstream sag -> 12V -> 5V -> 3.3V LDO drops out!
    let out_sag = hw.step(0.005, &inp);
    assert!(!hw.power.rail_pgood[ldo_idx], "LDO must lose PGOOD under deep sag");
    assert!(hw.power.rail_pgood_reset_count[ldo_idx] >= 1);
    assert!(out_sag.fcc_pgood_reset, "FCC PGOOD reset must assert when FCC rail drops out");

    // Restore nominal bus
    inp.main_bus_v = 28.0;
    hw.step(0.005, &inp);
    assert!(hw.power.rail_pgood[ldo_idx]);

    // 2. SSPC I^2 t overcurrent trip
    let sspc_idx = hw.power.sspc_ids.iter().position(|x| x == "sspc_tvc").unwrap();
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::Sspc,
        sspc_idx,
        PinFaultKind::ShortToGnd,
    ));
    for _ in 0..20 {
        hw.step(0.005, &inp);
    }
    assert!(hw.power.sspc_tripped[sspc_idx], "SSPC short-to-GND must trip I^2 t curve");
    assert!(!hw.power.sspc_closed[sspc_idx]);

    // 3. Mechanical regulator droop & water-hammer spike
    let mut flow_inp = inp;
    flow_inp.main_mdot_kg_s = 2.5;
    hw.step(0.005, &flow_inp);
    let p_flowing = hw.valves.reg_p_out_bar[0];
    assert!(
        p_flowing < hw.valves.reg_p_set_bar[0],
        "regulator must droop under flow ({p_flowing:.3} vs set {:.3})",
        hw.valves.reg_p_set_bar[0]
    );
    // Sudden valve closure -> water hammer pressure spike
    flow_inp.main_mdot_kg_s = 0.0;
    hw.step(0.005, &flow_inp);
    assert!(
        hw.valves.reg_water_hammer_bar[0] > 0.5,
        "sudden flow stop must trigger water-hammer spike, got {:.3} bar",
        hw.valves.reg_water_hammer_bar[0]
    );

    // 4. Burst disc irreversible rupture
    let mut overp_inp = inp;
    overp_inp.tank_p_bar = 32.0; // > 30.0 bar burst rating
    hw.step(0.005, &overp_inp);
    assert!(hw.valves.bd_ruptured[0], "burst disc must rupture at >= burst_p_bar");
    overp_inp.tank_p_bar = 15.0;
    hw.step(0.005, &overp_inp);
    assert!(hw.valves.bd_ruptured[0], "burst disc rupture must be irreversible");

    // 5. Valve microswitch lie vs actual pintle
    hw.valves.valve_cmd_open[0] = 1.0;
    hw.step(0.005, &inp);
    assert!(hw.valves.valve_pintle_pos[0] > 0.5);
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::Valve,
        0,
        PinFaultKind::ValveMicroswitchLie { forced_open: false },
    ));
    hw.step(0.005, &inp);
    assert!(!hw.valves.valve_microswitch_open[0]);
    assert!(hw.valves.valve_mismatch_active[0], "microswitch lie must flag mismatch vs pintle");

    // 6. PT100 self-heating & silicon-diode false-empty during zero-g unsettled slosh
    let pt_idx = hw.transducers.ids.iter().position(|x| x == "pt100_lox").unwrap();
    let diode_idx = hw.transducers.ids.iter().position(|x| x == "diode_lox_lvl").unwrap();
    let mut slosh_inp = inp;
    slosh_inp.lox_liquid_frac = 0.65;
    slosh_inp.settled = true;
    hw.step(0.005, &slosh_inp);
    assert!(hw.transducers.self_heat_dt_k[pt_idx] > 0.01, "PT100 must exhibit I^2 R self-heating");
    assert!(hw.transducers.diode_wet[diode_idx], "settled tank must read wet");

    slosh_inp.settled = false;
    hw.step(0.005, &slosh_inp);
    assert!(
        !hw.transducers.diode_wet[diode_idx],
        "unsettled zero-g slosh must cause silicon-diode false-empty"
    );

    // 7. Pyro bridgewire open continuity test & 1/2 C V^2 firing cap bank charge/discharge curve
    hw.rf_pyro.bank_armed[0] = true;
    for _ in 0..100 {
        hw.step(0.005, &inp);
    }
    let c = hw.rf_pyro.bank_cap_f[0];
    let v = hw.rf_pyro.bank_v_cap_v[0];
    let e = hw.rf_pyro.bank_energy_j[0];
    assert!(v > 25.0, "armed pyro cap bank must charge toward 28 V, got {v:.2} V");
    assert!((e - 0.5 * c * v * v).abs() < 1e-6, "cap bank energy must equal 1/2 C V^2");

    // Bridgewire open fault blocks firing and reports PyroContinuity::Open
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::PyroInitiator,
        0,
        PinFaultKind::PyroBridgewireOpen,
    ));
    hw.rf_pyro.init_fire_cmd[0] = true;
    hw.step(0.005, &inp);
    assert_eq!(hw.rf_pyro.init_continuity[0], PyroContinuity::Open);
    assert!(!hw.rf_pyro.init_fired[0], "open bridgewire must not fire");

    // Repair bridgewire and fire -> cap bank discharges and initiator fires
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::PyroInitiator,
        0,
        PinFaultKind::Repair,
    ));
    hw.rf_pyro.init_fire_cmd[0] = true;
    for _ in 0..10 {
        hw.step(0.005, &inp);
    }
    assert!(hw.rf_pyro.init_fired[0], "healthy bridgewire must fire from charged cap bank");
    assert!(hw.rf_pyro.bank_v_cap_v[0] < v * 0.5, "cap bank must discharge during firing");
}

#[test]
fn stage2_multicraft_serde_and_cpu_budget_p95() {
    let crafts = ["nova_c", "nova_c_yocto", "apollo_lm_block2", "_test_probe"];
    let inp = HardwareStepInput::default();

    for cid in crafts {
        let mut hw = load_hw(cid);
        // Serde JSON round-trip snapshot check
        let json = serde_json::to_string(&hw).expect("serialize hardware snapshot");
        let restored: HardwareGraphState =
            serde_json::from_str(&json).expect("deserialize hardware snapshot");
        assert_eq!(hw, restored, "serde snapshot round-trip mismatch for {cid}");

        // 200 Hz descent timing (500 ticks)
        let mut times_200hz_us = Vec::with_capacity(500);
        for _ in 0..500 {
            hw.step(0.005, &inp);
            times_200hz_us.push(hw.last_step_us_total);
        }
        assert!(hw.all_finite(), "{cid} produced NaN/Inf at 200 Hz");
        times_200hz_us.sort_by(|a, b| a.total_cmp(b));
        let p95_200 = times_200hz_us[(times_200hz_us.len() * 95) / 100];
        assert!(
            p95_200 < 750.0,
            "{cid} 200 Hz CPU p95 = {p95_200:.1} us exceeds 750 us budget"
        );

        // 1000x warp timing (200 ticks at dt = 5.0 s)
        let mut times_warp_us = Vec::with_capacity(200);
        for _ in 0..200 {
            hw.step(5.0, &inp);
            times_warp_us.push(hw.last_step_us_total);
        }
        assert!(hw.all_finite(), "{cid} produced NaN/Inf at 1000x warp");
        times_warp_us.sort_by(|a, b| a.total_cmp(b));
        let p95_warp = times_warp_us[(times_warp_us.len() * 95) / 100];
        assert!(
            p95_warp < 750.0,
            "{cid} 1000x warp CPU p95 = {p95_warp:.1} us exceeds 750 us budget"
        );
    }
}

// ============================================================================
// Phase 13 Stage 2 Automated Tests
// ============================================================================

#[test]
fn phase13_stage2_electronics_radiation_bms_and_transducers() {
    let mut hw = load_hw("nova_c");
    let mut inp = HardwareStepInput::default();
    // Run baseline step
    hw.step(0.005, &inp);

    // 1. Shaded PV sub-string conducts bypass diode (no flat global area scaling)
    let p_unshaded = hw.power.pv_power_w[0];
    assert!(p_unshaded > 10.0, "unshaded PV string must produce power, got {p_unshaded}");
    assert_eq!(hw.power.pv_bypass_active_mask[0], 0);

    // Shade sub-string 0 of 3 to 5% illumination
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::PvString,
        0,
        PinFaultKind::PvShadow { substring_mask: 0b001, illum: 0.05 },
    ));
    hw.step(0.005, &inp);
    let p_shaded = hw.power.pv_power_w[0];
    assert_eq!(
        hw.power.pv_bypass_active_mask[0], 0b001,
        "shaded sub-string 0 must conduct its bypass diode"
    );
    // Bypass keeps ~2/3 of string voltage minus Vf instead of collapsing entire string to 5%
    assert!(
        p_shaded > p_unshaded * 0.45 && p_shaded < p_unshaded * 0.75,
        "bypassed 1/3 shaded string should yield ~55-66% power (got {p_shaded:.2} vs {p_unshaded:.2})"
    );

    // 2. Li-Ion BMS cell imbalance bleed & pre-charge resistor limiting inrush
    assert!(hw.power.batt_ids.len() >= 2);
    hw.power.batt_soc[0] = 0.90;
    hw.power.batt_soc[1] = 0.80;
    hw.power.begin_battery_precharge(0, 0.0);
    for _ in 0..80 {
        hw.step(0.005, &inp);
    }
    assert!(hw.power.batt_bleed_active[0], "higher-SoC cell group must engage passive balance bleed");
    let v_pack = hw.power.batt_v_group[0];
    let r_pre = hw.power.batt_precharge_r_ohm[0];
    let i_lim = v_pack / r_pre + 0.05;
    assert!(
        hw.power.batt_peak_inrush_a[0] > 0.5 && hw.power.batt_peak_inrush_a[0] <= i_lim,
        "pre-charge resistor must limit peak inrush <= {i_lim:.2} A, got {:.2} A",
        hw.power.batt_peak_inrush_a[0]
    );
    assert_eq!(
        hw.power.batt_contactor_state[0], CONTACTOR_CLOSED,
        "contactor must latch closed once bus capacitor pre-charges >= 95%"
    );

    // 3. SEL spikes branch current until FDIR power-cycles that branch
    let r12 = hw.power.rail_ids.iter().position(|x| x == "rail_12v_act").unwrap();
    let i_nom = hw.power.rail_i_out_a[r12];
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::PowerRail,
        r12,
        PinFaultKind::SelLatchUp,
    ));
    // Step 1 tick (5 ms < 20 ms FDIR debounce) -> SEL spike visible before FDIR clears it
    hw.step(0.005, &inp);
    assert!(hw.power.rail_sel_latched[r12], "SEL latch-up must persist during debounce");
    assert!(
        hw.power.rail_i_out_a[r12] > i_nom + 5.0,
        "SEL must spike rail current (+6.5 A), got {:.2} A vs nom {i_nom:.2} A",
        hw.power.rail_i_out_a[r12]
    );
    // Continue stepping so FDIR debounces (20 ms) and power-cycles rail_12v_act
    let mut fdir_fired = false;
    for _ in 0..20 {
        hw.step(0.005, &inp);
        if hw.fdir.event_queue.len > 0 {
            fdir_fired = true;
        }
    }
    assert!(fdir_fired, "FDIR must trigger power-cycle on SEL latch-up");
    assert!(!hw.power.rail_sel_latched[r12], "FDIR power-cycle must clear SEL latch-up");

    // 4. TID drifts ADC offset monotonically
    let off0 = hw.power.tid_adc_offset_mv;
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::DataConverter,
        0,
        PinFaultKind::TidDose { krad: 10.0 },
    ));
    hw.step(0.005, &inp);
    let off1 = hw.power.tid_adc_offset_mv;
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::DataConverter,
        0,
        PinFaultKind::TidDose { krad: 15.0 },
    ));
    hw.step(0.005, &inp);
    let off2 = hw.power.tid_adc_offset_mv;
    assert!(
        off1 > off0 && off2 > off1,
        "TID ADC offset must drift monotonically: {off0:.3} -> {off1:.3} -> {off2:.3} mV"
    );

    // 5. 4-wire RTD open sense wire & thermocouple CJC drift shift readouts
    // Clear TID offset for clean delta measurement
    hw.power.tid_krad = 0.0;
    hw.power.tid_adc_offset_mv = 0.0;
    let pt_idx = hw.transducers.ids.iter().position(|x| x == "pt100_lox").unwrap();
    let tc_idx = hw.transducers.ids.iter().position(|x| x == "tc_chamber_wall").unwrap();
    inp.lox_temp_k = 92.0;
    for _ in 0..10 {
        hw.step(0.005, &inp);
    }
    let pt_nom = hw.transducers.routed_val[pt_idx];
    let tc_nom = hw.transducers.routed_val[tc_idx];

    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::Transducer,
        pt_idx,
        PinFaultKind::RtdOpenSense,
    ));
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::Transducer,
        tc_idx,
        PinFaultKind::CjcDrift { delta_k: 12.0 },
    ));
    for _ in 0..10 {
        hw.step(0.005, &inp);
    }
    let pt_open = hw.transducers.routed_val[pt_idx];
    let tc_drift = hw.transducers.routed_val[tc_idx];
    assert!(
        (pt_open - pt_nom) > 4.0,
        "RTD open sense wire must shift PT100 readout upward by +2*R_lead (~6.2 K), got {:.2} K",
        pt_open - pt_nom
    );
    assert!(
        (tc_drift - tc_nom - 12.0).abs() < 1.5,
        "thermocouple CJC +12 K drift must shift readout by ~+12 K, got {:.2} K",
        tc_drift - tc_nom
    );
}

#[test]
fn phase13_stage2_bus_framing_connectors_and_fluid_transients() {
    let mut hw = load_hw("nova_c");
    let mut inp = HardwareStepInput::default();

    // 1. CAN-FD arbitration latency histogram & DLC framing
    let can_a = hw.buses.ids.iter().position(|x| x == "can_a").unwrap();
    for _ in 0..20 {
        hw.step(0.005, &inp);
    }
    let hist_sum: u32 = hw.buses.can_arb_latency_hist[can_a].iter().sum();
    assert!(hist_sum >= 20, "CAN-FD arbitration latency histogram must record frames");
    assert!(hw.buses.can_arb_latency_us[can_a] > 0.0);

    // 2. MIL-STD-1553B minor/major frame sync & Bus A/B retry on no-response
    let mut lm = load_hw("apollo_lm_block2");
    let b1553 = lm.buses.ids.iter().position(|x| x == "mil1553b_a").unwrap();
    lm.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::Bus,
        b1553,
        PinFaultKind::Rs422ParityBurst,
    ));
    for _ in 0..16 {
        lm.step(0.005, &inp);
    }
    assert!(lm.buses.mil1553_major_frame[b1553] >= 1, "1553B must advance major frames");
    assert!(lm.buses.mil1553_bus_b_retries[b1553] >= 16, "1553B must retry on Bus B");

    // 3. SpaceWire RMAP & credit starvation
    let spw = hw.buses.ids.iter().position(|x| x == "spw_nav").unwrap();
    assert!(hw.buses.spw_rmap_txns[spw] > 0, "SpaceWire RMAP transactions must increment");
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::Bus,
        spw,
        PinFaultKind::SpwCreditStarve,
    ));
    for _ in 0..12 {
        hw.step(0.005, &inp);
    }
    assert!(hw.buses.spw_credit_starved[spw], "SpaceWire must detect credit starvation");
    assert_eq!(hw.buses.spw_credits[spw], 0);

    // 4. Connector pin vibration fretting -> intermittent open
    assert!(!hw.connectors.ids.is_empty());
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::Connector,
        0,
        PinFaultKind::ConnectorFretting,
    ));
    for _ in 0..15 {
        hw.step(0.005, &inp);
    }
    assert!(
        hw.connectors.open_events[0] >= 2,
        "fretting connector must exhibit intermittent open-pin dropouts"
    );

    // 5. Water-hammer ΔP = ρ c Δv on fast valve slam
    let lv_idx = hw.valves.valve_ids.iter().position(|x| x == "lv_lox_main").unwrap();
    hw.valves.valve_cmd_open[lv_idx] = 1.0;
    inp.main_mdot_kg_s = 2.0;
    for _ in 0..10 {
        hw.step(0.005, &inp);
    }
    assert!(hw.valves.valve_pintle_pos[lv_idx] > 0.9);
    // Slam valve shut while flowing
    hw.valves.valve_cmd_open[lv_idx] = 0.0;
    hw.step(0.005, &inp);
    assert!(
        hw.valves.valve_water_hammer_bar[lv_idx] > 1.5,
        "fast valve slam must generate water-hammer ΔP spike, got {:.2} bar",
        hw.valves.valve_water_hammer_bar[lv_idx]
    );

    // 6. Cold unheated valve freeze-lock on trace-heater trip
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::Valve,
        lv_idx,
        PinFaultKind::TraceHeaterTrip,
    ));
    // Cryogenic ambient at LOX tank node (idx 4)
    inp.thermal_node_temps_k[4] = 95.0;
    for _ in 0..40 {
        hw.step(0.25, &inp);
    }
    assert!(hw.valves.valve_frozen[lv_idx], "unheated cryo valve must freeze-lock below freeze_temp_k");
    let pos_frozen = hw.valves.valve_pintle_pos[lv_idx];
    hw.valves.valve_cmd_open[lv_idx] = 1.0;
    hw.step(0.005, &inp);
    assert!(
        (hw.valves.valve_pintle_pos[lv_idx] - pos_frozen).abs() < 1e-6,
        "frozen valve pintle must refuse to actuate"
    );
}

#[test]
fn phase13_stage2_fdir_determinism_replay_markers_and_cpu_budget() {
    use crate::replay::{ReplayEventKind, ReplayHeader, ReplayInitialState, ReplayMarkerKind, ReplayRecorder};

    // 1. Verify distinct per-craft fdir.toml rulesets across all 4 crafts
    let hw_nc = load_hw("nova_c");
    let hw_yo = load_hw("nova_c_yocto");
    let hw_lm = load_hw("apollo_lm_block2");
    let hw_pr = load_hw("_test_probe");
    assert_ne!(hw_nc.fdir.ids, hw_yo.fdir.ids);
    assert_ne!(hw_nc.fdir.ids, hw_lm.fdir.ids);
    assert_ne!(hw_lm.fdir.ids, hw_pr.fdir.ids);
    assert!(hw_nc.fdir.ids.len() >= 5);

    // 2. Deterministic FDIR debounce -> trigger -> .cslrep ReplayMarkerKind::FdirAction
    let mut hw = load_hw("nova_c");
    let inp = HardwareStepInput::default();
    let mut rec = ReplayRecorder::new(
        ReplayHeader {
            magic: "CSLREP".to_owned(),
            format_version: 1,
            git_sha: "stage2".to_owned(),
            craft_id: "nova_c".to_owned(),
            craft_fsw_hash: "0".to_owned(),
            utc_epoch_jd: 2461405.5,
            gravity_mode: "spherical".to_owned(),
            nbody_mode: "off".to_owned(),
            realism_preset: "Realistic".to_owned(),
            site_lat_deg: 7.5,
            site_lon_east_deg: -58.9,
            initial_state: ReplayInitialState::default(),
            rng_seed: 42,
        },
        0.5,
    );
    let r12 = hw.power.rail_ids.iter().position(|x| x == "rail_12v_act").unwrap();
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::PowerRail,
        r12,
        PinFaultKind::SelLatchUp,
    ));
    for _ in 0..20 {
        hw.step(0.005, &inp);
        let qlen = hw.fdir.event_queue.len as usize;
        for k in 0..qlen {
            let ev = hw.fdir.event_queue.entries[k];
            rec.record_event(ReplayEventKind::Marker {
                marker: ReplayMarkerKind::FdirAction,
                detail: format!("{}:{:?}", hw.fdir.ids[ev.rule_idx as usize], ev.action),
            });
        }
    }
    let fdir_markers: Vec<_> = rec
        .events
        .iter()
        .filter(|e| matches!(e.kind, ReplayEventKind::Marker { marker: ReplayMarkerKind::FdirAction, .. }))
        .collect();
    assert!(!fdir_markers.is_empty(), "FDIR action must emit ReplayMarkerKind::FdirAction into .cslrep");

    // 3. Measure p50 / p95 / p99 CPU budget (< 1.0 ms = 1000 us) for 200 Hz & 1000x warp
    for cid in ["nova_c", "nova_c_yocto", "apollo_lm_block2", "_test_probe"] {
        let mut h = load_hw(cid);
        let mut t200 = Vec::with_capacity(500);
        for _ in 0..500 {
            h.step(0.005, &inp);
            t200.push(h.last_step_us_total);
        }
        t200.sort_by(|a, b| a.total_cmp(b));
        let p50 = t200[t200.len() / 2];
        let p95 = t200[(t200.len() * 95) / 100];
        let p99 = t200[(t200.len() * 99) / 100];
        eprintln!("[CPU 200Hz {cid}] p50={p50:.2}us p95={p95:.2}us p99={p99:.2}us");
        assert!(p95 < 1000.0, "{cid} 200Hz p95={p95:.2}us >= 1000us");
    }
}

#[test]
fn phase13_stage2_yocto_vbus_v2_hil_rail_gating_microswitch_and_i2c_recovery() {
    use std::time::{Duration, Instant};
    use fc_yocto::YoctoQemuBridge;

    let pkg = CraftPackage::load_from_dir(&crafts_root().join("nova_c_yocto"))
        .expect("load nova_c_yocto");
    let mut hw = HardwareGraphState::compile(&pkg.hardware);
    let inp = HardwareStepInput::default();
    hw.step(0.005, &inp);

    let bridge = YoctoQemuBridge::start("nova-c-fcc", None).expect("start loopback bridge");
    let manifest = build_peripheral_manifest("nova_c_yocto", &pkg.hardware, &hw);
    assert!(bridge.try_send_manifest(manifest));
    bridge.flush_wait(Duration::from_millis(500));

    let snap0 = bridge.snapshot();
    assert!(
        snap0.vbus_backend_label.contains("YOCTO-COMPAT"),
        "loopback must be transparently badged YOCTO-COMPAT, got {}",
        snap0.vbus_backend_label
    );
    let boot_count_initial = snap0.boot_count.max(1);

    // (a) Cutting rail_12v_act keeps Linux (rail_3v3_fcc) running while tvc_pitch times out
    let r12 = hw.power.rail_ids.iter().position(|x| x == "rail_12v_act").unwrap();
    let r3v3 = hw.power.rail_ids.iter().position(|x| x == "rail_3v3_fcc").unwrap();
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::PowerRail,
        r12,
        PinFaultKind::ShortToGnd,
    ));
    hw.step(0.005, &inp);
    assert!(!hw.power.rail_pgood[r12], "rail_12v_act must lose PGOOD");
    assert!(hw.power.rail_pgood[r3v3], "rail_3v3_fcc must remain PGOOD when rail_12v_act fails");

    let (iio, gpio, pwm, buses) = pack_v2_frames(&hw);
    assert!(bridge.try_send_v2_peripherals(iio, gpio, pwm, buses));
    bridge.flush_wait(Duration::from_millis(500));
    let snap_a = bridge.snapshot();
    assert!(snap_a.boot_complete, "Linux guest must remain alive when only rail_12v_act is cut");
    assert_eq!(snap_a.boot_count, boot_count_initial, "Linux must NOT reboot when rail_12v_act is cut");
    assert!(
        snap_a.timed_out_actuators.iter().any(|id| id == "tvc_pitch"),
        "tvc_pitch must time out on bus when rail_12v_act is cut; got {:?}",
        snap_a.timed_out_actuators
    );

    // Restore rail_12v_act
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::PowerRail,
        r12,
        PinFaultKind::Repair,
    ));
    hw.step(0.005, &inp);

    // (b) Injecting lv_lox_main microswitch lie is observed differently on cmd vs gpio readback inside fswd
    let lv = hw.valves.valve_ids.iter().position(|x| x == "lv_lox_main").unwrap();
    hw.valves.valve_cmd_open[lv] = 1.0;
    hw.step(0.005, &inp);
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::Valve,
        lv,
        PinFaultKind::ValveMicroswitchLie { forced_open: false },
    ));
    hw.step(0.005, &inp);
    let (iio_b, gpio_b, pwm_b, buses_b) = pack_v2_frames(&hw);
    assert!(bridge.try_send_v2_peripherals(iio_b, gpio_b, pwm_b, buses_b));
    bridge.flush_wait(Duration::from_millis(500));
    let snap_b = bridge.snapshot();
    assert!(
        snap_b.valve_mismatches.iter().any(|id| id == "lv_lox_main"),
        "cislunar-fswd must detect lv_lox_main cmd vs gpio microswitch mismatch; got {:?}",
        snap_b.valve_mismatches
    );
    // Verify fswctl gpio console command shows cmd=OPEN vs gpio_sw=CLOSED [MISMATCH]
    bridge.send_console_command("fswctl gpio");
    bridge.flush_wait(Duration::from_millis(500));
    let gpio_out = bridge.snapshot().console_lines.join("\n");
    assert!(
        gpio_out.contains("lv_lox_main_sw cmd=OPEN gpio_sw=CLOSED [MISMATCH]"),
        "fswctl gpio must distinguish cmd vs microswitch readback; got:\n{gpio_out}"
    );

    // (c) I2C stuck-SDA recovery executes via cislunar-fswd over vbus-proto v2
    let i2c_idx = hw.buses.ids.iter().position(|x| x == "i2c_housekeeping").unwrap();
    hw.inject_fault(&PinFaultCommand::by_index(
        HardwareTargetKind::Bus,
        i2c_idx,
        PinFaultKind::I2cStuckSda,
    ));
    assert!(hw.buses.i2c_sda_stuck[i2c_idx]);
    let (iio_c, gpio_c, pwm_c, buses_c) = pack_v2_frames(&hw);
    assert!(bridge.try_send_v2_peripherals(iio_c, gpio_c, pwm_c, buses_c));
    bridge.flush_wait(Duration::from_millis(500));
    let cmds = bridge.drain_peripheral_cmds();
    assert!(
        cmds.iter().any(|c| matches!(c, fc_yocto::VBusPeripheralCmd::BusI2cNineClockRecover { bus_idx } if *bus_idx as usize == i2c_idx)),
        "cislunar-fswd must emit BusI2cNineClockRecover over vbus-proto v2; got {cmds:?}"
    );
    for c in cmds {
        apply_v2_command(&mut hw, c);
    }
    assert!(
        !hw.buses.i2c_sda_stuck[i2c_idx],
        "applying v2 BusI2cNineClockRecover must clear stuck I2C SDA on host"
    );

    // (d) Zero frame-time stall from non-blocking IPC (host step + try_send p95 < 1.0 ms)
    let mut step_us = Vec::with_capacity(100);
    for _ in 0..100 {
        let t0 = Instant::now();
        hw.step(0.005, &inp);
        let (ii, gp, pw, bu) = pack_v2_frames(&hw);
        let _ = bridge.try_send_v2_peripherals(ii, gp, pw, bu);
        step_us.push(t0.elapsed().as_secs_f64() * 1e6);
    }
    step_us.sort_by(|a, b| a.total_cmp(b));
    let p95 = step_us[(step_us.len() * 95) / 100];
    assert!(p95 < 1000.0, "non-blocking v2 IPC + host SoA p95={p95:.1}us >= 1000us");
}

#[test]
fn stage4_iio_frame_includes_chilldown_ullage_ndl_coning() {
    let hw = load_hw("nova_c_yocto");
    let want = [
        "pt100_feedline_inlet",
        "sg_lox_ullage",
        "sg_lch4_ullage",
        "ndl_beam_a",
        "ndl_beam_b",
        "ndl_beam_c",
        "imu_coning_sculling",
    ];
    for id in want {
        assert!(
            hw.transducers.ids.iter().any(|x| x == id),
            "missing transducer {id}; have {:?}",
            hw.transducers.ids
        );
    }
    let (iio, _, _, _) = pack_v2_frames(&hw);
    assert_eq!(
        iio.samples.len(),
        hw.transducers.ids.len(),
        "IIO frame must carry every compiled transducer, including Stage 4 mirrors"
    );
    assert!(iio.samples.len() <= 64, "IIO wire format caps at 64 samples");
    for id in want {
        let idx = hw.transducers.ids.iter().position(|x| x == id).unwrap() as u16;
        assert!(
            iio.samples.iter().any(|s| s.node_idx == idx),
            "IIO frame missing node {id} idx {idx}"
        );
    }
    let decoded = fc_yocto::VBusIioFrame::from_bytes(&iio.to_bytes()).expect("iio roundtrip");
    assert_eq!(decoded.samples.len(), iio.samples.len());
}
