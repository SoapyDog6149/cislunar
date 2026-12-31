//! Host-side `cislunar-vbus-proto v2` adapter linking `CraftHardwareFiles` /
//! `HardwareGraphState` to `fc_yocto::YoctoQemuBridge` (`cislunar-fswd`).
//!
//! - Builds typed per-node peripheral descriptors directly from `buses.toml`, `electronics.toml`,
//!   `actuators.toml`, `valves.toml`, `rf_pyro.toml`, and `transducers.toml`.
//! - Packs raw quantized ADC counts (IIO), per-rail PGOOD/SEL + SSPC + valve cmd vs microswitch +
//!   pyro continuity (GPIO), actuator encoder/temp/online (PWM), and protocol bus telemetry.
//! - Applies guest-emitted `VBusPeripheralCmd` recovery/control commands (e.g. I2C 9-clock clear)
//!   back onto `HardwareGraphState`.

use fc_yocto::{
    VBusBusDesc, VBusBusStatus, VBusBusStatusFrame, VBusGpioPowerFrame, VBusIioDesc,
    VBusIioFrame, VBusIioSample, VBusPeripheralCmd, VBusPeripheralManifest, VBusPwmDesc,
    VBusPwmFrame, VBusPwmState, VBusPyroDesc, VBusRailDesc, VBusSspcDesc, VBusValveDesc,
    BUS_PROTO_1553B, BUS_PROTO_CAN, BUS_PROTO_CAN_FD, BUS_PROTO_ETH_TSN, BUS_PROTO_I2C,
    BUS_PROTO_RS422, BUS_PROTO_SPACEWIRE, BUS_PROTO_SPI,
};

use super::buses::CanBusState;
use super::rf_pyro::PyroContinuity;
use super::schema::{BusProtocol, CraftHardwareFiles};
use super::HardwareGraphState;

fn proto_to_u8(p: BusProtocol) -> u8 {
    match p {
        BusProtocol::Can => BUS_PROTO_CAN,
        BusProtocol::CanFd => BUS_PROTO_CAN_FD,
        BusProtocol::MilStd1553B => BUS_PROTO_1553B,
        BusProtocol::SpaceWire => BUS_PROTO_SPACEWIRE,
        BusProtocol::EthernetTsn => BUS_PROTO_ETH_TSN,
        BusProtocol::Spi => BUS_PROTO_SPI,
        BusProtocol::I2c => BUS_PROTO_I2C,
        BusProtocol::Rs422 => BUS_PROTO_RS422,
    }
}

/// Generate Linux-authentic per-node peripheral manifest directly from the craft's TOMLs.
pub fn build_peripheral_manifest(
    craft_id: &str,
    files: &CraftHardwareFiles,
    hw: &HardwareGraphState,
) -> VBusPeripheralManifest {
    let mut can_n = 0usize;
    let mut i2c_n = 0usize;
    let mut spi_n = 0usize;
    let mut spw_n = 0usize;
    let mut tty_n = 0usize;
    let mut m1553_n = 0usize;

    let buses = files
        .buses
        .buses
        .iter()
        .enumerate()
        .map(|(i, b)| {
            let dev_name = match b.protocol {
                BusProtocol::Can | BusProtocol::CanFd => {
                    let s = format!("can{can_n}");
                    can_n += 1;
                    s
                }
                BusProtocol::I2c => {
                    let s = format!("i2c-{i2c_n}");
                    i2c_n += 1;
                    s
                }
                BusProtocol::Spi => {
                    let s = format!("spidev{spi_n}.0");
                    spi_n += 1;
                    s
                }
                BusProtocol::SpaceWire | BusProtocol::EthernetTsn => {
                    let s = format!("spw{spw_n}");
                    spw_n += 1;
                    s
                }
                BusProtocol::MilStd1553B => {
                    let s = format!("mil1553-{m1553_n}");
                    m1553_n += 1;
                    s
                }
                BusProtocol::Rs422 => {
                    let s = format!("ttyRS{tty_n}");
                    tty_n += 1;
                    s
                }
            };
            VBusBusDesc {
                id: b.id.clone(),
                dev_name,
                protocol: proto_to_u8(b.protocol),
                rail_idx: hw.buses.rail_idx.get(i).copied().unwrap_or(-1),
            }
        })
        .collect();

    let rails = hw
        .power
        .rail_ids
        .iter()
        .enumerate()
        .map(|(i, id)| VBusRailDesc {
            id: id.clone(),
            feeds_fcc: hw.power.rail_feeds_fcc[i],
            v_nom_mv: (hw.power.rail_v_out_nom[i] * 1000.0).round() as i32,
        })
        .collect();

    let sspcs = hw
        .power
        .sspc_ids
        .iter()
        .enumerate()
        .map(|(i, id)| VBusSspcDesc {
            id: id.clone(),
            rail_idx: hw.power.sspc_rail_idx[i],
        })
        .collect();

    let iio_nodes = hw
        .transducers
        .ids
        .iter()
        .enumerate()
        .map(|(i, id)| {
            let aidx = hw.transducers.adc_idx[i];
            let bits = if aidx >= 0 && (aidx as usize) < hw.power.adc_bits.len() {
                hw.power.adc_bits[aidx as usize]
            } else {
                16
            };
            VBusIioDesc {
                id: id.clone(),
                kind: format!("{:?}", hw.transducers.kind[i]),
                bits,
                rail_idx: hw.transducers.rail_idx[i],
                bus_idx: hw.transducers.bus_idx[i],
            }
        })
        .collect();

    let valves = hw
        .valves
        .valve_ids
        .iter()
        .enumerate()
        .map(|(i, id)| VBusValveDesc {
            id: id.clone(),
            rail_idx: hw.valves.valve_rail_idx[i],
            bus_idx: hw.valves.valve_bus_idx[i],
        })
        .collect();

    let pwm_nodes = hw
        .actuators
        .ids
        .iter()
        .enumerate()
        .map(|(i, id)| VBusPwmDesc {
            id: id.clone(),
            rail_idx: hw.actuators.rail_idx[i],
            sspc_idx: hw.actuators.sspc_idx[i],
            bus_idx: hw.actuators.bus_idx[i],
        })
        .collect();

    let pyros = files
        .rf_pyro
        .pyro_initiators
        .iter()
        .map(|p| VBusPyroDesc {
            id: p.id.clone(),
            bank_id: p.bank_id.clone(),
        })
        .collect();

    VBusPeripheralManifest {
        craft_id: craft_id.to_owned(),
        rails,
        sspcs,
        buses,
        iio_nodes,
        valves,
        pwm_nodes,
        pyros,
    }
}

/// Snapshot current `HardwareGraphState` into v2 IIO / GPIO-Power / PWM / BusStatus wire frames.
pub fn pack_v2_frames(
    hw: &HardwareGraphState,
) -> (VBusIioFrame, VBusGpioPowerFrame, VBusPwmFrame, VBusBusStatusFrame) {
    // 1. Raw quantized IIO samples (NOT pre-cleaned sim floats)
    let mut samples = Vec::with_capacity(hw.transducers.ids.len());
    for i in 0..hw.transducers.ids.len() {
        let aidx = hw.transducers.adc_idx[i];
        let bits = if aidx >= 0 && (aidx as usize) < hw.power.adc_bits.len() {
            hw.power.adc_bits[aidx as usize]
        } else {
            16
        };
        let mut fflags = 0u16;
        if hw.transducers.open_circuit[i] {
            fflags |= 0x0001;
        }
        if hw.transducers.short_to_gnd[i] {
            fflags |= 0x0002;
        }
        if hw.transducers.rtd_open_sense[i] {
            fflags |= 0x0004;
        }
        samples.push(VBusIioSample {
            node_idx: i as u16,
            raw_counts: hw.transducers.adc_code[i],
            bits,
            set_glitch: hw.power.set_glitch_active,
            stale: hw.transducers.stale[i],
            fault_flags: fflags,
        });
    }

    // 2. GPIO / Power rails / SSPCs / Valve cmd vs independent microswitch / Pyros
    let mut gpio = VBusGpioPowerFrame::default();
    for i in 0..hw.power.rail_ids.len().min(32) {
        if hw.power.rail_pgood[i] {
            gpio.rail_pgood_mask |= 1u32 << i;
        }
        if hw.power.rail_feeds_fcc[i] {
            gpio.rail_fcc_mask |= 1u32 << i;
        }
        if hw.power.rail_sel_latched[i] {
            gpio.rail_sel_mask |= 1u32 << i;
        }
    }
    for i in 0..hw.power.sspc_ids.len().min(32) {
        if hw.power.sspc_closed[i] {
            gpio.sspc_closed_mask |= 1u32 << i;
        }
        if hw.power.sspc_tripped[i] {
            gpio.sspc_tripped_mask |= 1u32 << i;
        }
    }
    for i in 0..hw.valves.valve_ids.len().min(32) {
        if hw.valves.valve_cmd_open[i] > 0.5 {
            gpio.valve_cmd_mask |= 1u32 << i;
        }
        if hw.valves.valve_microswitch_open[i] {
            gpio.valve_sw_mask |= 1u32 << i;
        }
    }
    for i in 0..hw.rf_pyro.init_ids.len().min(16) {
        if hw.rf_pyro.init_continuity[i] == PyroContinuity::Healthy {
            gpio.pyro_cont_mask |= 1u16 << i;
        }
    }
    for i in 0..hw.rf_pyro.bank_ids.len().min(16) {
        if hw.rf_pyro.bank_armed[i] {
            gpio.pyro_arm_mask |= 1u16 << i;
        }
    }

    // 3. PWM Actuators (encoder counts, driver temp, online gated by rail + bus)
    let mut pwm_nodes = Vec::with_capacity(hw.actuators.ids.len());
    for i in 0..hw.actuators.ids.len() {
        let ridx = hw.actuators.rail_idx[i];
        let rail_ok = if ridx >= 0 && (ridx as usize) < hw.power.rail_pgood.len() {
            hw.power.rail_pgood[ridx as usize]
        } else {
            true
        };
        let bus_ok = hw.buses.is_route_healthy(hw.actuators.bus_idx[i]);
        let online = rail_ok && bus_ok;
        let duty_q15 = (hw.actuators.pwm_duty[i].clamp(-1.0, 1.0) * 32767.0).round() as i16;
        let enc_counts = (hw.actuators.encoder_pos_rad[i] * 10_000.0).round() as i32;
        let temp_dk = (hw.actuators.driver_temp_k[i].clamp(0.0, 6500.0) * 10.0).round() as u16;
        pwm_nodes.push(VBusPwmState {
            node_idx: i as u16,
            duty_q15,
            enable: hw.actuators.cmd_active[i],
            online,
            encoder_counts: enc_counts,
            driver_temp_dk: temp_dk,
            fault_flags: hw.actuators.fault_flags[i],
        });
    }

    // 4. Protocol-level Bus Status
    let mut buses = Vec::with_capacity(hw.buses.ids.len());
    for i in 0..hw.buses.ids.len() {
        buses.push(VBusBusStatus {
            bus_idx: i as u16,
            protocol: proto_to_u8(hw.buses.protocol[i]),
            dlc: hw.buses.last_dlc[i],
            frame_id: hw.buses.last_winning_arb_id[i],
            tec: hw.buses.tec[i],
            rec: hw.buses.rec[i],
            bus_off: hw.buses.can_state[i] == CanBusState::BusOff,
            i2c_sda_stuck: hw.buses.i2c_sda_stuck[i],
            spi_cs_err: hw.buses.spi_cs_errors[i].min(u16::MAX as u64) as u16,
            rs422_parity_err: hw.buses.rs422_parity_errors[i].min(u16::MAX as u64) as u16,
        });
    }

    (
        VBusIioFrame { samples },
        gpio,
        VBusPwmFrame { nodes: pwm_nodes },
        VBusBusStatusFrame { buses },
    )
}

/// Apply one guest-emitted `VBusPeripheralCmd` back onto the host `HardwareGraphState`.
pub fn apply_v2_command(hw: &mut HardwareGraphState, cmd: VBusPeripheralCmd) -> bool {
    match cmd {
        VBusPeripheralCmd::GpioSetSspc { sspc_idx, closed } => {
            if let Some(slot) = hw.power.sspc_cmd_closed.get_mut(sspc_idx as usize) {
                *slot = closed;
                return true;
            }
            false
        }
        VBusPeripheralCmd::GpioSetValve { valve_idx, open } => {
            if let Some(slot) = hw.valves.valve_cmd_open.get_mut(valve_idx as usize) {
                *slot = if open { 1.0 } else { 0.0 };
                return true;
            }
            false
        }
        VBusPeripheralCmd::PwmSetActuator { node_idx, duty_q15, enable } => {
            let idx = node_idx as usize;
            if idx < hw.actuators.ids.len() {
                hw.actuators.cmd_active[idx] = enable;
                hw.actuators.cmd_pos_rad[idx] = (duty_q15 as f64 / 32767.0) * 0.12;
                return true;
            }
            false
        }
        VBusPeripheralCmd::BusI2cNineClockRecover { bus_idx } => {
            hw.buses.trigger_i2c_nine_clock_recovery(bus_idx as usize)
        }
        VBusPeripheralCmd::BusCanRecover { bus_idx } => {
            hw.buses.trigger_can_bus_off_recovery(bus_idx as usize)
        }
        VBusPeripheralCmd::PowerCycleRail { rail_idx } => {
            if (rail_idx as usize) < hw.power.rail_ids.len() {
                hw.power.power_cycle_rail(rail_idx as usize, 0.05);
                return true;
            }
            false
        }
    }
}
