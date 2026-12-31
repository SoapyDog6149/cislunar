//! Real Yocto Linux Flight Computer emulation stack for Cislunar.
//!
//! - [`protocol`] (`cislunar-vbus-proto`): Versioned binary framed wire protocol with IEEE CRC-32,
//!   sequence numbers, timestamps, SEU bit-flip fault injection, and EPS power-rail events.
//! - [`fswd`]: Real flight-software daemon (`cislunar-fswd`) runnable both inside a `qemuarm64`
//!   Yocto Linux guest over `virtio-serial`/TCP and natively over host TCP loopback.
//! - [`bridge`]: Non-blocking background IPC bridge (`YoctoQemuBridge`) connecting the 200 Hz
//!   simulation loop to either a live QEMU kernel (`YOCTO-QEMU (LIVE KERNEL)`) or the compiled
//!   daemon over local loopback (`YOCTO-COMPAT (HOST LOOPBACK)`).

pub mod bridge;
pub mod fswd;
pub mod protocol;
pub mod vbus_devd;

pub use bridge::{discover_local_yocto_image, LocalYoctoImageDiscovery, YoctoBridgeSnapshot, YoctoQemuBridge, YoctoTransportMode};
pub use fswd::{FswDaemon, FswSituationRule};
pub use protocol::{
    decode_frame, encode_frame, ieee_crc32, inject_bitflip, FrameError, MsgKind, VBusActuatorCmd,
    VBusBusDesc, VBusBusStatus, VBusBusStatusFrame, VBusFrame, VBusGpioPowerFrame, VBusIioDesc,
    VBusIioFrame, VBusIioSample, VBusStage4TelemFrame, VBusPeripheralCmd, VBusPeripheralManifest, VBusPowerRail,
    VBusPwmDesc, VBusPwmFrame, VBusPwmState, VBusPyroDesc, VBusRailDesc, VBusSensorFrame,
    VBusSspcDesc, VBusValveDesc, BUS_PROTO_1553B, BUS_PROTO_CAN, BUS_PROTO_CAN_FD,
    BUS_PROTO_ETH_TSN, BUS_PROTO_I2C, BUS_PROTO_RS422, BUS_PROTO_SPACEWIRE, BUS_PROTO_SPI,
    VBUS_MAGIC, VBUS_VERSION, VBUS_VERSION_V1, VBUS_VERSION_V2,
};
pub use vbus_devd::VBusDevd;

#[cfg(test)]
mod tests {
    use std::time::{Duration, Instant};

    use super::*;
    use crate::protocol::PHASE_TERMINAL;

    #[test]
    fn vbus_protocol_crc32_framing_and_seu_bitflip_rejection() {
        let sf = VBusSensorFrame {
            sim_time_s: 42.5,
            phase_code: PHASE_TERMINAL,
            crashed: false,
            powered: true,
            hat_m: 185.0,
            v_vert_mps: -8.5,
            v_horiz_mps: 3.2,
            throttle_meas: 0.55,
            omega_body: [0.12, -0.08, 0.04],
            bus_voltage_v: 28.4,
            battery_soc: 0.87,
            pc_bar: 44.5,
            of_ratio: 3.5,
            rcs_mask: 0b101,
        };
        let frame = VBusFrame {
            kind: MsgKind::SensorFrame,
            seq: 7,
            timestamp_ms: 42_500,
            payload: sf.to_bytes(),
        };
        let wire = encode_frame(&frame).expect("encode");
        let (decoded, consumed) = decode_frame(&wire).expect("decode");
        assert_eq!(consumed, wire.len());
        assert_eq!(decoded, frame);
        let sf_back = VBusSensorFrame::from_bytes(&decoded.payload).expect("payload");
        assert_eq!(sf_back, sf);

        // SEU single-bit flip anywhere in payload must be rejected by IEEE CRC-32.
        let mut corrupt = wire.clone();
        inject_bitflip(&mut corrupt, 26, 2);
        let err = decode_frame(&corrupt).expect_err("bitflip must fail CRC-32");
        assert!(matches!(err, FrameError::CrcMismatch { .. }));
    }

    #[test]
    fn yocto_bridge_loopback_roundtrip_seu_brownout_reboot_and_non_blocking() {
        let bridge = YoctoQemuBridge::start("cislunar-fcc", None).expect("start loopback bridge");
        assert_eq!(bridge.mode(), YoctoTransportMode::HostLoopback);

        // 1. Sensor -> actuator roundtrip over real TCP socket + CRC-32 framing.
        let sf = VBusSensorFrame {
            sim_time_s: 1.0,
            phase_code: PHASE_TERMINAL,
            crashed: false,
            powered: true,
            hat_m: 120.0,
            v_vert_mps: -9.0,
            v_horiz_mps: 2.0,
            throttle_meas: 0.0,
            omega_body: [0.25, -0.15, 0.05],
            bus_voltage_v: 28.2,
            battery_soc: 0.90,
            pc_bar: 44.0,
            of_ratio: 3.5,
            rcs_mask: 0,
        };
        assert!(bridge.try_send_sensor(sf.clone(), false));
        bridge.flush_wait(Duration::from_millis(500));
        let snap1 = bridge.snapshot();
        assert!(snap1.connected);
        assert!(snap1.frames_rx >= 1, "expected actuator ack frame");
        assert_eq!(snap1.last_cmd.situation, "TERMINAL DESCENT");
        assert!(snap1.last_cmd.rcs_torque_cmd[0] < -0.1, "RCAH damping should oppose +omega_x");
        assert!(snap1.last_cmd.throttle_cmd > 0.1, "terminal descent throttle supervision active");

        // 2. SEU bit-flip injection increments CRC errors without crashing daemon.
        assert!(bridge.try_send_sensor(sf.clone(), true));
        bridge.flush_wait(Duration::from_millis(500));
        let snap2 = bridge.snapshot();
        assert!(snap2.crc_errors >= 1, "SEU bit-flip must increment CRC errors");

        // 3. Power-rail brownout halts daemon; rail restore triggers cold boot #2.
        bridge.send_power_rail(false, 12_500);
        std::thread::sleep(Duration::from_millis(60));
        let snap_off = bridge.snapshot();
        assert_eq!(snap_off.last_cmd.situation, "FCC POWER LOSS");
        assert!(!snap_off.last_cmd.watchdog_ok);

        bridge.send_power_rail(true, 28_400);
        std::thread::sleep(Duration::from_millis(60));
        bridge.send_console_command("ls /dev/cislunar");
        bridge.send_console_command("fswctl status");
        bridge.flush_wait(Duration::from_millis(500));
        let snap_on = bridge.snapshot();
        let joined = snap_on.console_lines.join("\n");
        assert!(joined.contains("imu0") && joined.contains("tvc0"), "missing /dev/cislunar listing: {joined}");
        assert!(joined.contains("YOCTO-COMPAT"), "missing honest YOCTO-COMPAT badge in fswctl status: {joined}");

        // 4. Non-blocking overrun protection: 500 rapid calls return well under 25 ms (never stalls 200 Hz).
        let t0 = Instant::now();
        for i in 0..500u32 {
            let mut f = sf.clone();
            f.sim_time_s = 2.0 + i as f64 * 0.005;
            let _ = bridge.try_send_sensor(f, false);
        }
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
        assert!(elapsed_ms < 25.0, "non-blocking bridge stalled: {elapsed_ms:.2} ms");
    }
}

pub use fswd::YoctoVmConfig;
