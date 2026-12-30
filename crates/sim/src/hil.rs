//! Phase 10 Opt-In External HIL / Telemetry Bridge (`cislunar-hil-gw`).
//!
//! - Strictly localhost-bound (`127.0.0.1`), **disabled by default** in `config.toml`
//!   (`hil_bridge_enabled = false`).
//! - Framed JSON-over-TCP (newline-delimited) with mandatory bearer `auth_token` validation.
//! - Rejects unauthenticated or malformed frames cleanly without panicking.
//! - Streams live spacecraft state & sensor packets and routes authenticated actuator/maneuver
//!   commands through `VirtualBusState`.

use crate::flight_computer::bus::{BusPriority, VirtualBusState};
use serde::{Deserialize, Serialize};
use std::io::{BufRead, BufReader, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

/// Configuration for the opt-in localhost HIL bridge.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct HilBridgeConfig {
    /// Disabled by default for security; user must opt in via Settings / config.toml.
    #[serde(default)]
    pub enabled: bool,
    /// Localhost TCP port (0 = OS-assigned ephemeral port for tests).
    #[serde(default = "default_hil_port")]
    pub port: u16,
    /// Shared authentication token required in every inbound command frame.
    #[serde(default = "default_hil_token")]
    pub auth_token: String,
}

fn default_hil_port() -> u16 {
    19690
}
fn default_hil_token() -> String {
    "cislunar-hil-local".to_owned()
}

impl Default for HilBridgeConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            port: default_hil_port(),
            auth_token: default_hil_token(),
        }
    }
}

/// Outbound spacecraft state & sensor packet streamed to HIL clients.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct HilTelemetryPacket {
    pub seq: u64,
    pub met_s: f64,
    pub alt_agl_m: f64,
    pub pos_mci_m: [f64; 3],
    pub vel_mci_mps: [f64; 3],
    pub vs_mps: f64,
    pub q_body_to_mci: [f64; 4],
    pub omega_body_rad_s: [f64; 3],
    pub mass_kg: f64,
    pub bus_voltage_v: f64,
}

/// Inbound authenticated actuator / maneuver command from an external HIL guidance client.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct HilActuatorCommand {
    pub token: String,
    pub seq: u64,
    pub throttle: f64,
    #[serde(default)]
    pub tvc_pitch_rad: f64,
    #[serde(default)]
    pub tvc_yaw_rad: f64,
    #[serde(default)]
    pub rcs_torque_nm: [f64; 3],
    #[serde(default)]
    pub maneuver_dv_pnr: Option<[f64; 3]>,
}

/// Response frame sent back to HIL client on every request.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct HilResponse {
    pub ok: bool,
    pub error: Option<String>,
    pub telemetry: Option<HilTelemetryPacket>,
}

#[derive(Default)]
struct HilShared {
    latest_telemetry: HilTelemetryPacket,
    latest_cmd: Option<HilActuatorCommand>,
    accepted_cmds: u64,
    rejected_auth: u64,
    rejected_framing: u64,
}

/// Running localhost-only HIL gateway server.
pub struct HilServer {
    pub addr: SocketAddr,
    shared: Arc<Mutex<HilShared>>,
    shutdown: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl HilServer {
    /// Start the HIL bridge ONLY if `cfg.enabled` is true. Returns `Ok(None)` when disabled.
    pub fn start_if_enabled(cfg: &HilBridgeConfig) -> std::io::Result<Option<Self>> {
        if !cfg.enabled {
            return Ok(None);
        }
        let bind_addr: SocketAddr = ([127, 0, 0, 1], cfg.port).into();
        let listener = TcpListener::bind(bind_addr)?;
        listener.set_nonblocking(true)?;
        let addr = listener.local_addr()?;

        let shared = Arc::new(Mutex::new(HilShared::default()));
        let shutdown = Arc::new(AtomicBool::new(false));
        let token = cfg.auth_token.clone();

        let shared_bg = Arc::clone(&shared);
        let shutdown_bg = Arc::clone(&shutdown);
        let handle = thread::Builder::new()
            .name("cislunar-hil-gw".to_owned())
            .spawn(move || {
                while !shutdown_bg.load(Ordering::Relaxed) {
                    match listener.accept() {
                        Ok((stream, _peer)) => {
                            handle_hil_client(stream, &token, &shared_bg, &shutdown_bg);
                        }
                        Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                            thread::sleep(Duration::from_millis(5));
                        }
                        Err(_) => break,
                    }
                }
            })?;

        Ok(Some(Self {
            addr,
            shared,
            shutdown,
            thread: Some(handle),
        }))
    }

    /// Publish latest simulation telemetry snapshot for external HIL clients.
    pub fn publish_telemetry(&self, telem: HilTelemetryPacket) {
        if let Ok(mut g) = self.shared.lock() {
            g.latest_telemetry = telem;
        }
    }

    /// Poll latest authenticated command and route it through `VirtualBusState`.
    pub fn poll_command(&self, bus: &mut VirtualBusState) -> Option<HilActuatorCommand> {
        let cmd = self.shared.lock().ok().and_then(|mut g| g.latest_cmd.take())?;
        bus.arbitrate_frame(BusPriority::Critical);
        bus.packets_rx = bus.packets_rx.saturating_add(1);
        Some(cmd)
    }

    /// Return `(accepted_cmds, rejected_auth, rejected_framing)` counters.
    pub fn stats(&self) -> (u64, u64, u64) {
        match self.shared.lock() {
            Ok(g) => (g.accepted_cmds, g.rejected_auth, g.rejected_framing),
            Err(_) => (0, 0, 0),
        }
    }
}

impl Drop for HilServer {
    fn drop(&mut self) {
        self.shutdown.store(true, Ordering::Relaxed);
        if let Some(h) = self.thread.take() {
            let _ = h.join();
        }
    }
}

fn handle_hil_client(
    mut stream: TcpStream,
    expected_token: &str,
    shared: &Arc<Mutex<HilShared>>,
    shutdown: &Arc<AtomicBool>,
) {
    let _ = stream.set_read_timeout(Some(Duration::from_millis(200)));
    let _ = stream.set_write_timeout(Some(Duration::from_millis(200)));
    let Ok(read_clone) = stream.try_clone() else {
        return;
    };
    let mut reader = BufReader::new(read_clone);
    let mut line = String::new();

    while !shutdown.load(Ordering::Relaxed) {
        line.clear();
        match reader.read_line(&mut line) {
            Ok(0) => break,
            Ok(_) => {
                let trimmed = line.trim();
                if trimmed.is_empty() {
                    continue;
                }
                if trimmed.len() > 8192 {
                    if let Ok(mut g) = shared.lock() {
                        g.rejected_framing += 1;
                    }
                    let resp = HilResponse {
                        ok: false,
                        error: Some("frame_too_large".to_owned()),
                        telemetry: None,
                    };
                    let _ = write_json_line(&mut stream, &resp);
                    continue;
                }
                match serde_json::from_str::<HilActuatorCommand>(trimmed) {
                    Ok(mut cmd) => {
                        if cmd.token != expected_token {
                            if let Ok(mut g) = shared.lock() {
                                g.rejected_auth += 1;
                            }
                            let resp = HilResponse {
                                ok: false,
                                error: Some("unauthorized".to_owned()),
                                telemetry: None,
                            };
                            let _ = write_json_line(&mut stream, &resp);
                        } else {
                            cmd.throttle = cmd.throttle.clamp(0.0, 1.0);
                            let telem = if let Ok(mut g) = shared.lock() {
                                g.accepted_cmds += 1;
                                g.latest_cmd = Some(cmd);
                                g.latest_telemetry.clone()
                            } else {
                                HilTelemetryPacket::default()
                            };
                            let resp = HilResponse {
                                ok: true,
                                error: None,
                                telemetry: Some(telem),
                            };
                            let _ = write_json_line(&mut stream, &resp);
                        }
                    }
                    Err(_) => {
                        if let Ok(mut g) = shared.lock() {
                            g.rejected_framing += 1;
                        }
                        let resp = HilResponse {
                            ok: false,
                            error: Some("malformed_json".to_owned()),
                            telemetry: None,
                        };
                        let _ = write_json_line(&mut stream, &resp);
                    }
                }
            }
            Err(e)
                if e.kind() == std::io::ErrorKind::WouldBlock
                    || e.kind() == std::io::ErrorKind::TimedOut =>
            {
                continue;
            }
            Err(_) => break,
        }
    }
}

fn write_json_line<T: Serialize>(stream: &mut TcpStream, msg: &T) -> std::io::Result<()> {
    let mut s = serde_json::to_string(msg).unwrap_or_else(|_| "{\"ok\":false}".to_owned());
    s.push('\n');
    stream.write_all(s.as_bytes())?;
    stream.flush()
}
