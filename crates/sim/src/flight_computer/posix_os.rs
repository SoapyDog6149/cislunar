//! Embedded deterministic POSIX-style Flight OS scheduler & virtual `/dev/*` snapshot model,
//! plus optional feature-gated TCP/Unix IPC bridge (`--features flight-os-ipc`).

use std::collections::VecDeque;

use serde::{Deserialize, Serialize};

use crate::flight_computer::FlightTelemetryFrame;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PosixTaskEntry {
    pub pid: u32,
    pub name: String,
    pub rate_hz: f64,
    pub cpu_pct: f64,
    pub ticks: u64,
    pub state: String,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct VirtualDeviceSnapshot {
    pub path: String,
    pub summary: String,
    pub healthy: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PosixFlightOsState {
    pub uptime_s: f64,
    pub cpu_load_pct: f64,
    pub watchdog_timer_s: f64,
    pub watchdog_resets: u32,
    pub tasks: Vec<PosixTaskEntry>,
    pub devices: Vec<VirtualDeviceSnapshot>,
    pub boot_log: VecDeque<String>,
    pub ipc_connected: bool,
}

impl Default for PosixFlightOsState {
    fn default() -> Self {
        let mut boot_log = VecDeque::with_capacity(24);
        for line in [
            "[0.000] cislunar-rtos 6.1.0-fsw booting on dual FCC-A/B",
            "[0.012] devfs: mounted /dev/imu0 /dev/lidar0 /dev/rcs0 /dev/tvc0",
            "[0.018] devfs: mounted /dev/eps0 /dev/plumbing0",
            "[0.025] sched: started 7 deterministic flight tasks",
            "[0.030] wd0: hardware watchdog armed (timeout 2.50 s)",
        ] {
            boot_log.push_back(line.to_owned());
        }
        Self {
            uptime_s: 0.0,
            cpu_load_pct: 22.4,
            watchdog_timer_s: 2.5,
            watchdog_resets: 0,
            tasks: vec![
                PosixTaskEntry { pid: 1, name: "init".into(), rate_hz: 1.0, cpu_pct: 0.3, ticks: 1, state: "SLEEP".into() },
                PosixTaskEntry { pid: 2, name: "bus_poll".into(), rate_hz: 200.0, cpu_pct: 4.2, ticks: 0, state: "RUN".into() },
                PosixTaskEntry { pid: 3, name: "nav_ekf".into(), rate_hz: 100.0, cpu_pct: 6.8, ticks: 0, state: "READY".into() },
                PosixTaskEntry { pid: 4, name: "gnc_ctrl".into(), rate_hz: 200.0, cpu_pct: 5.5, ticks: 0, state: "READY".into() },
                PosixTaskEntry { pid: 5, name: "tcs_mon".into(), rate_hz: 10.0, cpu_pct: 1.4, ticks: 0, state: "SLEEP".into() },
                PosixTaskEntry { pid: 6, name: "telem_tx".into(), rate_hz: 20.0, cpu_pct: 3.1, ticks: 0, state: "READY".into() },
                PosixTaskEntry { pid: 7, name: "watchdog".into(), rate_hz: 5.0, cpu_pct: 1.1, ticks: 0, state: "RUN".into() },
            ],
            devices: Vec::new(),
            boot_log,
            ipc_connected: false,
        }
    }
}

impl PosixFlightOsState {
    pub fn push_log(&mut self, msg: impl Into<String>) {
        if self.boot_log.len() >= 24 {
            self.boot_log.pop_front();
        }
        self.boot_log.push_back(format!("[{:7.2}] {}", self.uptime_s, msg.into()));
    }

    pub fn step(&mut self, dt_s: f64, frame: &FlightTelemetryFrame, brownout: bool) {
        if dt_s <= 0.0 {
            return;
        }
        if brownout {
            self.watchdog_timer_s = (self.watchdog_timer_s - dt_s).max(0.0);
            if self.watchdog_timer_s <= 0.0 {
                self.watchdog_resets = self.watchdog_resets.saturating_add(1);
                self.watchdog_timer_s = 2.5;
                self.push_log("wd0: BROWNOUT RESET -> rebooting task scheduler");
            }
            self.cpu_load_pct = 0.0;
            return;
        }

        self.uptime_s += dt_s;
        self.watchdog_timer_s = 2.5;
        let mut load = 0.0_f64;
        for t in &mut self.tasks {
            let add = (t.rate_hz * dt_s.min(10.0)).max(0.0).floor() as u64;
            t.ticks = t.ticks.saturating_add(add.max(1));
            t.cpu_pct = match t.name.as_str() {
                "gnc_ctrl" => if frame.throttle > 0.01 { 8.4 } else { 5.2 },
                "nav_ekf" => if frame.hat_m < 5_000.0 { 9.2 } else { 6.1 },
                _ => t.cpu_pct,
            };
            t.state = if add > 0 || t.rate_hz >= 50.0 {
                "RUN".into()
            } else {
                "SLEEP".into()
            };
            load += t.cpu_pct;
        }
        self.cpu_load_pct = load.clamp(0.0, 99.9);

        self.devices = vec![
            VirtualDeviceSnapshot {
                path: "/dev/imu0".into(),
                summary: format!("w=({:+.3},{:+.3},{:+.3}) rad/s", frame.omega_body[0], frame.omega_body[1], frame.omega_body[2]),
                healthy: !brownout,
            },
            VirtualDeviceSnapshot {
                path: "/dev/lidar0".into(),
                summary: format!("HAT={:.1} m vs={:+.2} m/s", frame.hat_m, frame.v_vert_mps),
                healthy: frame.hat_m < 25_000.0,
            },
            VirtualDeviceSnapshot {
                path: "/dev/rcs0".into(),
                summary: format!("mask=0x{:04X}", frame.rcs_mask),
                healthy: true,
            },
            VirtualDeviceSnapshot {
                path: "/dev/tvc0".into(),
                summary: format!("thr={:.0}%", frame.throttle * 100.0),
                healthy: true,
            },
            VirtualDeviceSnapshot {
                path: "/dev/eps0".into(),
                summary: format!("V={:.2}V SoC={:.0}%", frame.bus_voltage_v, frame.battery_soc * 100.0),
                healthy: frame.bus_voltage_v >= 22.0,
            },
            VirtualDeviceSnapshot {
                path: "/dev/plumbing0".into(),
                summary: format!("Pc={:.1}bar O/F={:.2}", frame.pc_bar, frame.of_ratio),
                healthy: !frame.crashed,
            },
        ];
    }
}

/// Optional feature-gated TCP/JSON-line bridge for connecting an external Linux/QEMU FSW process.
#[cfg(feature = "flight-os-ipc")]
pub mod ipc {
    use std::io::{BufRead, BufReader, Write};
    use std::net::{TcpListener, TcpStream};

    pub struct IpcBridgeServer {
        listener: TcpListener,
        stream: Option<TcpStream>,
    }

    impl IpcBridgeServer {
        pub fn bind(addr: &str) -> std::io::Result<Self> {
            let listener = TcpListener::bind(addr)?;
            listener.set_nonblocking(true)?;
            Ok(Self { listener, stream: None })
        }

        pub fn poll_exchange(&mut self, tx_json_line: &str) -> Option<String> {
            if self.stream.is_none() {
                if let Ok((st, _)) = self.listener.accept() {
                    let _ = st.set_nonblocking(true);
                    self.stream = Some(st);
                }
            }
            let st = self.stream.as_mut()?;
            if st.write_all(tx_json_line.as_bytes()).is_err() || st.write_all(b"\n").is_err() {
                self.stream = None;
                return None;
            }
            let mut reader = BufReader::new(st.try_clone().ok()?);
            let mut line = String::new();
            match reader.read_line(&mut line) {
                Ok(0) => {
                    self.stream = None;
                    None
                }
                Ok(_) => Some(line.trim().to_owned()),
                Err(_) => None,
            }
        }
    }
}
