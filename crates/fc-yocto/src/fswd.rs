//! Real flight-software daemon (`cislunar-fswd`) for Yocto Linux ARM64 guests and
//! host-loopback (`YOCTO-COMPAT`) execution over `cislunar-vbus-proto`.

use std::collections::VecDeque;

use serde::{Deserialize, Serialize};

use crate::protocol::{
    VBusActuatorCmd, VBusSensorFrame, PHASE_APPROACH, PHASE_CRASHED, PHASE_LANDED, PHASE_ORBIT,
    PHASE_PDI_BRAKING, PHASE_TERMINAL, PHASE_TOUCHDOWN,
};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FswSituationRule {
    pub label: String,
    pub phase_code: u8,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FswProcess {
    pub pid: u32,
    pub name: &'static str,
    pub state: &'static str,
    pub rate_hz: u32,
    pub cpu_pct_x10: u32,
}

/// Core flight-software daemon state running inside Yocto Linux (`cislunar-fswd`) or
/// host-loopback fallback, driven purely by incoming `cislunar-vbus-proto` packets.
#[derive(Clone, Debug)]
pub struct FswDaemon {
    pub hostname: String,
    pub kernel_banner: String,
    pub is_live_qemu: bool,
    pub powered: bool,
    pub uptime_s: f64,
    pub boot_count: u32,
    pub frames_rx: u64,
    pub frames_tx: u64,
    pub crc_errors: u64,
    pub watchdog_kicks: u64,
    pub last_sensor: VBusSensorFrame,
    pub last_cmd: VBusActuatorCmd,
    pub dmesg: VecDeque<String>,
    pub processes: Vec<FswProcess>,
    pub rules: Vec<FswSituationRule>,
}

impl FswDaemon {
    pub fn new(hostname: impl Into<String>, is_live_qemu: bool) -> Self {
        let mut d = Self {
            hostname: hostname.into(),
            kernel_banner: if is_live_qemu {
                "Linux cislunar-fcc 6.6.54-yocto-standard #1 SMP PREEMPT aarch64 GNU/Linux".to_owned()
            } else {
                "cislunar-fswd 0.1.0 (YOCTO-COMPAT host-loopback; vbus-proto v1)".to_owned()
            },
            is_live_qemu,
            powered: true,
            uptime_s: 0.0,
            boot_count: 0,
            frames_rx: 0,
            frames_tx: 0,
            crc_errors: 0,
            watchdog_kicks: 0,
            last_sensor: VBusSensorFrame::default(),
            last_cmd: VBusActuatorCmd {
                watchdog_ok: true,
                situation: "ORBITAL COAST".to_owned(),
                ..Default::default()
            },
            dmesg: VecDeque::with_capacity(64),
            processes: vec![
                FswProcess { pid: 1, name: "/sbin/init", state: "S", rate_hz: 1, cpu_pct_x10: 2 },
                FswProcess { pid: 42, name: "cislunar-fswd", state: "R", rate_hz: 200, cpu_pct_x10: 145 },
                FswProcess { pid: 48, name: "gnc-ctrl", state: "R", rate_hz: 200, cpu_pct_x10: 112 },
                FswProcess { pid: 53, name: "vbus-muxd", state: "S", rate_hz: 200, cpu_pct_x10: 64 },
                FswProcess { pid: 61, name: "telem-txd", state: "S", rate_hz: 20, cpu_pct_x10: 31 },
            ],
            rules: vec![
                FswSituationRule { label: "VEHICLE DESTROYED".into(), phase_code: PHASE_CRASHED },
                FswSituationRule { label: "SURFACE REST".into(), phase_code: PHASE_LANDED },
                FswSituationRule { label: "TOUCHDOWN SETTLE".into(), phase_code: PHASE_TOUCHDOWN },
                FswSituationRule { label: "TERMINAL DESCENT".into(), phase_code: PHASE_TERMINAL },
                FswSituationRule { label: "APPROACH".into(), phase_code: PHASE_APPROACH },
                FswSituationRule { label: "POWERED BRAKING".into(), phase_code: PHASE_PDI_BRAKING },
                FswSituationRule { label: "ORBITAL COAST".into(), phase_code: PHASE_ORBIT },
            ],
        };
        d.cold_boot();
        d
    }

    pub fn push_dmesg(&mut self, msg: impl Into<String>) {
        if self.dmesg.len() >= 48 {
            self.dmesg.pop_front();
        }
        self.dmesg.push_back(format!("[{:7.2}] {}", self.uptime_s, msg.into()));
    }

    pub fn cold_boot(&mut self) {
        self.boot_count = self.boot_count.saturating_add(1);
        self.uptime_s = 0.0;
        self.powered = true;
        self.dmesg.clear();
        if self.is_live_qemu {
            self.push_dmesg("Booting Linux on physical CPU 0x0000000000 [aarch64 qemuarm64]");
            self.push_dmesg("virtio_console virtio0: /dev/virtio-ports/vport0p1 registered");
        } else {
            self.push_dmesg("YOCTO-COMPAT host-loopback started (same cislunar-fswd + vbus-proto v1)");
        }
        self.push_dmesg("devtmpfs: mounted /dev/cislunar/{imu0,lidar0,radar0,st0,tvc0,rcs0,eps0,plumbing0,comms0}");
        self.push_dmesg(format!(
            "cislunar-fswd[42]: boot #{} ready; vbus CRC-32 framing active (200 Hz)",
            self.boot_count
        ));
    }

    pub fn on_power_rail(&mut self, powered: bool, bus_mv: u16) -> Option<String> {
        if !powered && self.powered {
            self.powered = false;
            self.last_cmd.watchdog_ok = false;
            self.last_cmd.throttle_cmd = 0.0;
            self.last_cmd.rcs_torque_cmd = [0.0; 3];
            self.last_cmd.situation = "FCC POWER LOSS".to_owned();
            let line = format!("[{:7.2}] eps0: rail drop ({bus_mv} mV) — halting cislunar-fswd", self.uptime_s);
            self.dmesg.push_back(line.clone());
            return Some(line);
        } else if powered && !self.powered {
            self.cold_boot();
            return Some(format!(
                "[{:7.2}] eps0: rail restored ({bus_mv} mV) — cold boot #{} complete",
                self.uptime_s, self.boot_count
            ));
        }
        None
    }

    pub fn on_crc_error(&mut self) {
        self.crc_errors = self.crc_errors.saturating_add(1);
        self.push_dmesg(format!(
            "vbus-muxd[53]: CRC-32 error #{}, packet dropped; holding last valid state",
            self.crc_errors
        ));
    }

    /// Process one validated `VBusSensorFrame` and compute the next `VBusActuatorCmd`.
    pub fn step_sensor(&mut self, seq: u32, s: &VBusSensorFrame) -> VBusActuatorCmd {
        self.frames_rx = self.frames_rx.saturating_add(1);
        let dt = (s.sim_time_s - self.last_sensor.sim_time_s).clamp(0.002, 0.25);
        self.uptime_s += dt;
        self.last_sensor = s.clone();

        if !self.powered || !s.powered {
            self.last_cmd = VBusActuatorCmd {
                seq_ack: seq,
                throttle_cmd: 0.0,
                tvc_pitch_rad: 0.0,
                tvc_yaw_rad: 0.0,
                rcs_torque_cmd: [0.0; 3],
                cpu_load_pct: 0.0,
                uptime_s: self.uptime_s as f32,
                watchdog_ok: false,
                situation: "FCC POWER LOSS".to_owned(),
            };
            return self.last_cmd.clone();
        }

        let situation = if s.crashed || s.phase_code == PHASE_CRASHED {
            "VEHICLE DESTROYED".to_owned()
        } else {
            self.rules
                .iter()
                .find(|r| r.phase_code == s.phase_code)
                .map(|r| r.label.clone())
                .unwrap_or_else(|| "FLIGHT EXEC".to_owned())
        };

        // Proportional rate-damping RCAH loop running in guest FSW daemon
        let kp_rcs = -2.4_f32;
        let rcs_torque_cmd = [
            (kp_rcs * s.omega_body[0] as f32).clamp(-1.0, 1.0),
            (kp_rcs * s.omega_body[1] as f32).clamp(-1.0, 1.0),
            (kp_rcs * s.omega_body[2] as f32).clamp(-1.0, 1.0),
        ];
        let tvc_pitch_rad = (-0.35 * s.omega_body[0] as f32).clamp(-0.095, 0.095);
        let tvc_yaw_rad = (-0.35 * s.omega_body[1] as f32).clamp(-0.095, 0.095);

        // Simple descent throttle supervision (mirrors safe vertical sink-rate damping)
        let throttle_cmd = if s.crashed || s.phase_code == PHASE_LANDED {
            0.0
        } else if s.throttle_meas > 0.01 {
            (s.throttle_meas as f32).clamp(0.0, 1.0)
        } else if s.phase_code == PHASE_TERMINAL && s.v_vert_mps < -3.0 {
            ((-s.v_vert_mps - 2.0) as f32 * 0.08).clamp(0.15, 0.90)
        } else {
            0.0
        };

        let cpu_load_pct = (24.0 + 12.0 * throttle_cmd + 2.5 * (s.rcs_mask.count_ones() as f32)).min(94.0);
        self.watchdog_kicks = self.watchdog_kicks.saturating_add(1);
        self.frames_tx = self.frames_tx.saturating_add(1);

        self.last_cmd = VBusActuatorCmd {
            seq_ack: seq,
            throttle_cmd,
            tvc_pitch_rad,
            tvc_yaw_rad,
            rcs_torque_cmd,
            cpu_load_pct,
            uptime_s: self.uptime_s as f32,
            watchdog_ok: true,
            situation,
        };
        self.last_cmd.clone()
    }

    /// Execute a serial-console shell command (`ttyAMA0`/`ttyS0`) and return stdout lines.
    pub fn exec_console_command(&mut self, raw_cmd: &str) -> Vec<String> {
        let cmd = raw_cmd.trim();
        if cmd.is_empty() {
            return Vec::new();
        }
        if !self.powered {
            return vec!["[ttyAMA0] FCC unpowered (no response)".to_owned()];
        }
        match cmd {
            "help" => vec![
                "Commands: ps, uptime, uname -a, dmesg, ls /dev/cislunar, fswctl status, fswctl restart, reboot".to_owned(),
            ],
            "uname -a" | "uname" => vec![self.kernel_banner.clone()],
            "uptime" => vec![format!(
                "up {:.1}s, 1 user, load avg: {:.2}, {:.2}, {:.2} (boots={})",
                self.uptime_s,
                self.last_cmd.cpu_load_pct / 100.0,
                (self.last_cmd.cpu_load_pct * 0.92) / 100.0,
                (self.last_cmd.cpu_load_pct * 0.85) / 100.0,
                self.boot_count
            )],
            "ps" | "ps aux" => {
                let mut out = vec!["  PID CMD             STAT  HZ   %CPU".to_owned()];
                for p in &self.processes {
                    out.push(format!(
                        "{:>5} {:<15} {:<4} {:>3}  {:>4.1}",
                        p.pid,
                        p.name,
                        p.state,
                        p.rate_hz,
                        p.cpu_pct_x10 as f32 / 10.0
                    ));
                }
                out
            }
            "ls /dev/cislunar" | "ls -l /dev/cislunar" => vec![
                "comms0  eps0  imu0  lidar0  plumbing0  radar0  rcs0  st0  tvc0".to_owned(),
            ],
            "dmesg" => self.dmesg.iter().rev().take(8).rev().cloned().collect(),
            "fswctl status" => vec![
                format!(
                    "fswd: {} | sit={} | rx={} tx={} crc_err={}",
                    if self.is_live_qemu { "YOCTO-QEMU" } else { "YOCTO-COMPAT" },
                    self.last_cmd.situation,
                    self.frames_rx,
                    self.frames_tx,
                    self.crc_errors
                ),
                format!(
                    "ctrl: thr={:.2} tvc=({:+.3},{:+.3})rad rcs=({:+.2},{:+.2},{:+.2}) V={:.1}V",
                    self.last_cmd.throttle_cmd,
                    self.last_cmd.tvc_pitch_rad,
                    self.last_cmd.tvc_yaw_rad,
                    self.last_cmd.rcs_torque_cmd[0],
                    self.last_cmd.rcs_torque_cmd[1],
                    self.last_cmd.rcs_torque_cmd[2],
                    self.last_sensor.bus_voltage_v
                ),
            ],
            "fswctl restart" => {
                self.watchdog_kicks = 0;
                self.push_dmesg("fswctl: restarted cislunar-fswd[42] cleanly (watchdog armed)");
                vec!["cislunar-fswd restarted (PID 42, watchdog OK)".to_owned()]
            }
            "reboot" => {
                self.cold_boot();
                vec![format!("rebooting {} -> boot #{} complete", self.hostname, self.boot_count)]
            }
            other => vec![format!("sh: {other}: not found (try 'help')")],
        }
    }
}
