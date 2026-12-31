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
    let mut hw = load_hw("nova_c_im3");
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
    let mut hw = load_hw("nova_c_im3");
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
    let mut hw = load_hw("nova_c_im3");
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
    let crafts = ["nova_c_im3", "nova_c_im3_yocto", "apollo_lm_block2", "_test_probe"];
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
