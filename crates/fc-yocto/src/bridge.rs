//! Non-blocking async host bridge (`YoctoQemuBridge`) connecting Cislunar's 200 Hz simulation
//! loop to either a live QEMU Yocto ARM64 kernel (`YOCTO-QEMU (LIVE KERNEL)`) or the compiled
//! `cislunar-fswd` daemon over local TCP loopback (`YOCTO-COMPAT (HOST LOOPBACK)`).
//!
//! All socket I/O runs on a dedicated background thread with bounded channels so guest OS
//! jitter or stalls NEVER block the physics step or render thread.

use std::collections::VecDeque;
use std::io::{ErrorKind, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, SyncSender, TrySendError};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use crate::fswd::{FswDaemon, YoctoVmConfig};
use crate::protocol::{
    decode_frame, encode_frame, inject_bitflip, read_frame, write_frame, MsgKind, VBusActuatorCmd,
    VBusBusStatusFrame, VBusFrame, VBusGpioPowerFrame, VBusIioFrame, VBusPeripheralCmd,
    VBusPeripheralManifest, VBusPowerRail, VBusPwmFrame, VBusSensorFrame, VBusStage4TelemFrame,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum YoctoTransportMode {
    QemuLiveKernel,
    HostLoopback,
}

impl YoctoTransportMode {
    pub fn badge(self) -> &'static str {
        match self {
            Self::QemuLiveKernel => "YOCTO-QEMU (LIVE KERNEL)",
            Self::HostLoopback => "YOCTO-COMPAT (HOST LOOPBACK)",
        }
    }

    pub fn short_badge(self) -> &'static str {
        match self {
            Self::QemuLiveKernel => "YOCTO-QEMU",
            Self::HostLoopback => "YOCTO-COMPAT",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct YoctoBridgeSnapshot {
    pub mode: YoctoTransportMode,
    pub connected: bool,
    pub endpoint: String,
    pub last_cmd: VBusActuatorCmd,
    pub frames_tx: u64,
    pub frames_rx: u64,
    pub crc_errors: u64,
    pub tx_overruns: u64,
    pub watchdog_stalls: u64,
    pub rtt_us: u32,
    pub console_lines: Vec<String>,
    #[serde(default)]
    pub vm_cfg: YoctoVmConfig,
    #[serde(default)]
    pub boot_complete: bool,
    #[serde(default)]
    pub boot_stage: String,
    #[serde(default)]
    pub cpu_heat_w: f64,
    #[serde(default)]
    pub ram_used_mib: u32,
    #[serde(default)]
    pub watchdog_bites: u32,
    #[serde(default)]
    pub boot_count: u32,
    #[serde(default)]
    pub vbus_backend_label: String,
    #[serde(default)]
    pub timed_out_actuators: Vec<String>,
    #[serde(default)]
    pub valve_mismatches: Vec<String>,
    #[serde(default)]
    pub i2c_recoveries_issued: u32,
    #[serde(default)]
    pub v2_frames_tx: u64,
}

impl Default for YoctoBridgeSnapshot {
    fn default() -> Self {
        Self {
            mode: YoctoTransportMode::HostLoopback,
            connected: false,
            endpoint: String::new(),
            last_cmd: VBusActuatorCmd {
                watchdog_ok: true,
                situation: "ORBITAL COAST".to_owned(),
                ..Default::default()
            },
            frames_tx: 0,
            frames_rx: 0,
            crc_errors: 0,
            tx_overruns: 0,
            watchdog_stalls: 0,
            rtt_us: 0,
            console_lines: Vec::new(),
            vm_cfg: YoctoVmConfig::default(),
            boot_complete: true,
            boot_stage: "READY".to_owned(),
            cpu_heat_w: 8.5,
            ram_used_mib: 52,
            watchdog_bites: 0,
            boot_count: 1,
            vbus_backend_label: "YOCTO-COMPAT (loopback vbus-devd)".to_owned(),
            timed_out_actuators: Vec::new(),
            valve_mismatches: Vec::new(),
            i2c_recoveries_issued: 0,
            v2_frames_tx: 0,
        }
    }
}

enum BridgeRequest {
    Sensor {
        frame: VBusSensorFrame,
        inject_seu: bool,
    },
    PowerRail {
        powered: bool,
        bus_mv: u16,
    },
    ConsoleCmd(String),
    Manifest(VBusPeripheralManifest),
    V2Peripherals {
        iio: VBusIioFrame,
        gpio: VBusGpioPowerFrame,
        pwm: VBusPwmFrame,
        buses: VBusBusStatusFrame,
    },
    Stage4Telem(VBusStage4TelemFrame),
    Shutdown,
}

struct SharedState {
    snap: YoctoBridgeSnapshot,
    console_ring: VecDeque<String>,
    pending_frames: u32,
    outbound_cmds: VecDeque<VBusPeripheralCmd>,
}

impl SharedState {
    fn push_console(&mut self, line: String) {
        if self.console_ring.len() >= 48 {
            self.console_ring.pop_front();
        }
        self.console_ring.push_back(line);
        self.snap.console_lines = self.console_ring.iter().cloned().collect();
    }
}

/// Non-blocking IPC bridge to a Yocto Linux `cislunar-fswd` guest.
/// Local Yocto QEMU image discovery result.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LocalYoctoImageDiscovery {
    pub qemu_bin: Option<String>,
    pub kernel_path: Option<String>,
    pub rootfs_path: Option<String>,
}

impl LocalYoctoImageDiscovery {
    pub fn ready(&self) -> bool {
        self.qemu_bin.is_some() && self.kernel_path.is_some() && self.rootfs_path.is_some()
    }
}

/// Auto-discover local `qemu-system-aarch64` and cached Yocto kernel + rootfs images.
pub fn discover_local_yocto_image() -> LocalYoctoImageDiscovery {
    let qemu_bin = std::env::var("PATH").ok().and_then(|p| {
        std::env::split_paths(&p).find_map(|dir| {
            let cand = dir.join("qemu-system-aarch64");
            if cand.is_file() {
                Some(cand.to_string_lossy().into_owned())
            } else {
                None
            }
        })
    });
    let roots = [
        std::env::var("CISLUNAR_YOCTO_DIR").ok(),
        Some("yocto/build".to_owned()),
        Some("build/yocto/build-qemuarm64/tmp/deploy/images/qemuarm64".to_owned()),
    ];
    let mut kernel_path = None;
    let mut rootfs_path = None;
    for r in roots.into_iter().flatten() {
        let base = std::path::Path::new(&r);
        for k in ["Image", "Image-qemuarm64.bin"] {
            let p = base.join(k);
            if p.is_file() && kernel_path.is_none() {
                kernel_path = Some(p.to_string_lossy().into_owned());
            }
        }
        for fs in [
            "cislunar-fsw-image-qemuarm64.ext4",
            "core-image-minimal-qemuarm64.ext4",
        ] {
            let p = base.join(fs);
            if p.is_file() && rootfs_path.is_none() {
                rootfs_path = Some(p.to_string_lossy().into_owned());
            }
        }
    }
    LocalYoctoImageDiscovery {
        qemu_bin,
        kernel_path,
        rootfs_path,
    }
}

pub struct YoctoQemuBridge {
    mode: YoctoTransportMode,
    prompt: String,
    tx: SyncSender<BridgeRequest>,
    shared: Arc<Mutex<SharedState>>,
    shutdown: Arc<AtomicBool>,
    io_thread: Option<JoinHandle<()>>,
    loopback_thread: Option<JoinHandle<()>>,
}

impl std::fmt::Debug for YoctoQemuBridge {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("YoctoQemuBridge")
            .field("mode", &self.mode)
            .finish()
    }
}

impl YoctoQemuBridge {
    /// Start the bridge. If `explicit_addr` or `CISLUNAR_YOCTO_ADDR` points to a reachable
    /// QEMU `virtio-serial` / TCP chardev endpoint, attaches in [`YoctoTransportMode::QemuLiveKernel`].
    /// Otherwise starts an authentic local TCP loopback running the exact same [`FswDaemon`]
    /// over `cislunar-vbus-proto` and badges itself [`YoctoTransportMode::HostLoopback`].
    pub fn start(hostname: &str, explicit_addr: Option<&str>) -> std::io::Result<Self> {
        let mut cfg = YoctoVmConfig::default();
        cfg.hostname = hostname.to_owned();
        Self::start_with_config(cfg, explicit_addr)
    }

    pub fn start_with_config(vm_cfg: YoctoVmConfig, explicit_addr: Option<&str>) -> std::io::Result<Self> {
        let env_addr = std::env::var("CISLUNAR_YOCTO_ADDR").ok();
        let target_addr = explicit_addr
            .map(str::to_owned)
            .or(env_addr)
            .filter(|s| !s.trim().is_empty());

        let shutdown = Arc::new(AtomicBool::new(false));
        let mut loopback_thread = None;
        let (mode, endpoint, stream) = if let Some(addr) = target_addr {
            match TcpStream::connect_timeout(
                &addr.parse().map_err(|e| {
                    std::io::Error::new(ErrorKind::InvalidInput, format!("bad yocto addr {addr}: {e}"))
                })?,
                Duration::from_millis(250),
            ) {
                Ok(s) => (YoctoTransportMode::QemuLiveKernel, addr, s),
                Err(_) => {
                    let (ep, s, handle) = spawn_loopback_daemon_cfg(vm_cfg.clone(), Arc::clone(&shutdown))?;
                    loopback_thread = Some(handle);
                    (YoctoTransportMode::HostLoopback, ep, s)
                }
            }
        } else {
            let (ep, s, handle) = spawn_loopback_daemon_cfg(vm_cfg.clone(), Arc::clone(&shutdown))?;
            loopback_thread = Some(handle);
            (YoctoTransportMode::HostLoopback, ep, s)
        };

        let _ = stream.set_nodelay(true);
        let _ = stream.set_read_timeout(Some(Duration::from_millis(40)));
        let _ = stream.set_write_timeout(Some(Duration::from_millis(40)));

        let mut init_ring = VecDeque::with_capacity(48);
        init_ring.push_back(format!(
            "[{}] {} connected -> {} ({}@{})",
            vm_cfg.serial_tty,
            mode.badge(),
            endpoint,
            vm_cfg.active_user(),
            vm_cfg.hostname
        ));
        if mode == YoctoTransportMode::HostLoopback {
            init_ring.push_back(format!(
                "[{}] qemu-system-{} not attached; running cislunar-fswd over local vbus TCP ({} MiB RAM, {})",
                vm_cfg.serial_tty, vm_cfg.arch, vm_cfg.ram_mib, vm_cfg.init_system
            ));
        }
        let init_lines: Vec<String> = init_ring.iter().cloned().collect();
        let shared = Arc::new(Mutex::new(SharedState {
            snap: YoctoBridgeSnapshot {
                mode,
                connected: true,
                endpoint: endpoint.clone(),
                console_lines: init_lines,
                boot_complete: vm_cfg.total_boot_s() <= 1e-6,
                boot_stage: if vm_cfg.total_boot_s() <= 1e-6 { "READY".to_owned() } else { "BOOTLOADER".to_owned() },
                ram_used_mib: (vm_cfg.ram_mib / 5).max(24),
                vm_cfg: vm_cfg.clone(),
                ..Default::default()
            },
            console_ring: init_ring,
            pending_frames: 0,
            outbound_cmds: VecDeque::with_capacity(32),
        }));

        // Bounded queue prevents unbounded backlog if guest stalls.
        let (tx, rx) = mpsc::sync_channel::<BridgeRequest>(16);
        let shared_bg = Arc::clone(&shared);
        let shutdown_bg = Arc::clone(&shutdown);

        let io_thread = thread::Builder::new()
            .name("cislunar-yocto-vbus".to_owned())
            .spawn(move || {
                run_bridge_io(stream, rx, shared_bg, shutdown_bg);
            })?;

        // Kick an initial `dmesg` so the console immediately shows authentic daemon boot output.
        let _ = tx.try_send(BridgeRequest::ConsoleCmd("dmesg".to_owned()));

        let prompt = vm_cfg.render_prompt();
        Ok(Self {
            mode,
            prompt,
            tx,
            shared,
            shutdown,
            io_thread: Some(io_thread),
            loopback_thread,
        })
    }

    pub fn mode(&self) -> YoctoTransportMode {
        self.mode
    }

    /// Non-blocking enqueue of a sensor frame onto the virtual bus.
    /// Returns `false` if the bounded ring is saturated (overrun counted, never blocks).
    pub fn try_send_sensor(&self, frame: VBusSensorFrame, inject_seu: bool) -> bool {
        match self.tx.try_send(BridgeRequest::Sensor { frame, inject_seu }) {
            Ok(()) => {
                if let Ok(mut g) = self.shared.try_lock() {
                    g.pending_frames = g.pending_frames.saturating_add(1);
                }
                true
            }
            Err(TrySendError::Full(_)) | Err(TrySendError::Disconnected(_)) => {
                if let Ok(mut g) = self.shared.try_lock() {
                    g.snap.tx_overruns = g.snap.tx_overruns.saturating_add(1);
                }
                false
            }
        }
    }

    /// Non-blocking EPS power-rail change notification (triggers guest halt / cold reboot).
    pub fn send_power_rail(&self, powered: bool, bus_mv: u16) {
        let _ = self.tx.try_send(BridgeRequest::PowerRail { powered, bus_mv });
    }

    /// Non-blocking serial console command (`ps`, `uptime`, `dmesg`, `ls /dev/cislunar`, `fswctl status`, `reboot`, ...).
    pub fn send_console_command(&self, cmd: &str) {
        let trimmed = cmd.trim();
        if trimmed.is_empty() {
            return;
        }
        if let Ok(mut g) = self.shared.lock() {
            g.push_console(format!("{}{trimmed}", self.prompt));
            g.pending_frames = g.pending_frames.saturating_add(1);
        }
        let _ = self.tx.try_send(BridgeRequest::ConsoleCmd(trimmed.to_owned()));
    }

    /// Read latest non-blocking snapshot for 200 Hz simulation / UI rendering.

    /// Non-blocking send of craft peripheral manifest (`vbus-proto v2`).
    pub fn try_send_manifest(&self, manifest: VBusPeripheralManifest) -> bool {
        if let Ok(mut g) = self.shared.lock() {
            g.pending_frames = g.pending_frames.saturating_add(1);
        }
        match self.tx.try_send(BridgeRequest::Manifest(manifest)) {
            Ok(()) => true,
            Err(_) => {
                if let Ok(mut g) = self.shared.lock() {
                    g.pending_frames = g.pending_frames.saturating_sub(1);
                    g.snap.tx_overruns = g.snap.tx_overruns.saturating_add(1);
                }
                false
            }
        }
    }

    /// Non-blocking send of v2 IIO / GPIO-Power / PWM / BusStatus frames. Never blocks sim step!
    pub fn try_send_v2_peripherals(
        &self,
        iio: VBusIioFrame,
        gpio: VBusGpioPowerFrame,
        pwm: VBusPwmFrame,
        buses: VBusBusStatusFrame,
    ) -> bool {
        if let Ok(mut g) = self.shared.lock() {
            g.pending_frames = g.pending_frames.saturating_add(1);
        }
        match self.tx.try_send(BridgeRequest::V2Peripherals { iio, gpio, pwm, buses }) {
            Ok(()) => true,
            Err(_) => {
                if let Ok(mut g) = self.shared.lock() {
                    g.pending_frames = g.pending_frames.saturating_sub(1);
                    g.snap.tx_overruns = g.snap.tx_overruns.saturating_add(1);
                }
                false
            }
        }
    }

    /// Drain autonomous hardware recovery/control commands emitted by `cislunar-fswd` over v2.
    /// Non-blocking Stage 4 env/RF/NPSH telem (live-inertia path). Never blocks sim step.
    pub fn try_send_stage4_telem(&self, frame: VBusStage4TelemFrame) -> bool {
        if let Ok(mut g) = self.shared.lock() {
            g.pending_frames = g.pending_frames.saturating_add(1);
        }
        match self.tx.try_send(BridgeRequest::Stage4Telem(frame)) {
            Ok(()) => true,
            Err(_) => {
                if let Ok(mut g) = self.shared.lock() {
                    g.pending_frames = g.pending_frames.saturating_sub(1);
                    g.snap.tx_overruns = g.snap.tx_overruns.saturating_add(1);
                }
                false
            }
        }
    }

    pub fn drain_peripheral_cmds(&self) -> Vec<VBusPeripheralCmd> {
        if let Ok(mut g) = self.shared.lock() {
            g.outbound_cmds.drain(..).collect()
        } else {
            Vec::new()
        }
    }

    pub fn snapshot(&self) -> YoctoBridgeSnapshot {
        match self.shared.lock() {
            Ok(g) => g.snap.clone(),
            Err(p) => p.into_inner().snap.clone(),
        }
    }

    /// Test/capture helper: wait briefly until queued frames have been acknowledged by the daemon.
    pub fn flush_wait(&self, timeout: Duration) {
        let start = Instant::now();
        while start.elapsed() < timeout {
            if let Ok(g) = self.shared.lock() {
                if g.pending_frames == 0 {
                    return;
                }
            }
            thread::sleep(Duration::from_millis(2));
        }
    }
}

impl Drop for YoctoQemuBridge {
    fn drop(&mut self) {
        self.shutdown.store(true, Ordering::Relaxed);
        let _ = self.tx.try_send(BridgeRequest::Shutdown);
        if let Some(h) = self.io_thread.take() {
            let _ = h.join();
        }
        if let Some(h) = self.loopback_thread.take() {
            let _ = h.join();
        }
    }
}

fn spawn_loopback_daemon_cfg(
    vm_cfg: YoctoVmConfig,
    shutdown: Arc<AtomicBool>,
) -> std::io::Result<(String, TcpStream, JoinHandle<()>)> {
    let listener = TcpListener::bind("127.0.0.1:0")?;
    let local_addr = listener.local_addr()?;

    let handle = thread::Builder::new()
        .name("cislunar-fswd-loopback".to_owned())
        .spawn(move || {
            let _ = listener.set_nonblocking(false);
            if let Ok((mut srv_stream, _)) = listener.accept() {
                let _ = srv_stream.set_nodelay(true);
                let _ = srv_stream.set_read_timeout(Some(Duration::from_millis(50)));
                serve_daemon_stream_cfg(&mut srv_stream, vm_cfg, false, &shutdown);
            }
        })?;

    let client = TcpStream::connect(local_addr)?;
    Ok((local_addr.to_string(), client, handle))
}

/// Core framing server loop shared by both host-loopback and the standalone `cislunar-fswd` binary.
pub fn serve_daemon_stream<S: Read + Write>(
    stream: &mut S,
    hostname: &str,
    is_live_qemu: bool,
    shutdown: &AtomicBool,
) {
    let mut cfg = YoctoVmConfig::default();
    cfg.hostname = hostname.to_owned();
    serve_daemon_stream_cfg(stream, cfg, is_live_qemu, shutdown);
}

pub fn serve_daemon_stream_cfg<S: Read + Write>(
    stream: &mut S,
    vm_cfg: YoctoVmConfig,
    is_live_qemu: bool,
    shutdown: &AtomicBool,
) {
    let mut daemon = FswDaemon::with_vm_config(vm_cfg, is_live_qemu);
    let mut rx_buf = Vec::with_capacity(4096);
    let mut tmp = [0u8; 1024];

    while !shutdown.load(Ordering::Relaxed) {
        match stream.read(&mut tmp) {
            Ok(0) => break,
            Ok(n) => {
                rx_buf.extend_from_slice(&tmp[..n]);
                process_rx_buffer(&mut rx_buf, stream, &mut daemon);
            }
            Err(e)
                if matches!(
                    e.kind(),
                    ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted
                ) =>
            {
                continue;
            }
            Err(_) => break,
        }
    }
}

fn process_rx_buffer<W: Write>(rx_buf: &mut Vec<u8>, stream: &mut W, daemon: &mut FswDaemon) {
    loop {
        if rx_buf.len() < 24 {
            return;
        }
        // Resync on magic header if corrupted bytes preceded a valid frame.
        if &rx_buf[0..4] != b"CSLV" {
            if let Some(pos) = rx_buf.windows(4).position(|w| w == b"CSLV") {
                rx_buf.drain(..pos);
            } else {
                rx_buf.clear();
                return;
            }
            if rx_buf.len() < 24 {
                return;
            }
        }

        match decode_frame(rx_buf) {
            Ok((frame, consumed)) => {
                rx_buf.drain(..consumed);
                handle_daemon_frame(frame, stream, daemon);
            }
            Err(crate::protocol::FrameError::Truncated { .. }) => return,
            Err(crate::protocol::FrameError::CrcMismatch { .. }) => {
                // Consume the corrupt frame length if payload_len is sane, and log CRC error.
                let plen = u16::from_le_bytes([rx_buf[18], rx_buf[19]]) as usize;
                let total = (20 + plen + 4).min(rx_buf.len());
                rx_buf.drain(..total);
                daemon.on_crc_error();
                let resp = VBusFrame {
                    kind: MsgKind::SeuFaultEvent,
                    seq: daemon.crc_errors as u32,
                    timestamp_ms: (daemon.uptime_s * 1000.0) as u64,
                    payload: format!("CRC-32 mismatch #{}; packet rejected", daemon.crc_errors)
                        .into_bytes(),
                };
                let _ = write_frame(stream, &resp);
            }
            Err(_) => {
                rx_buf.drain(..1);
            }
        }
    }
}

fn handle_daemon_frame<W: Write>(frame: VBusFrame, stream: &mut W, daemon: &mut FswDaemon) {
    match frame.kind {
        MsgKind::SensorFrame => {
            if let Ok(sensor) = VBusSensorFrame::from_bytes(&frame.payload) {
                let cmd = daemon.step_sensor(frame.seq, &sensor);
                let out = VBusFrame {
                    kind: MsgKind::ActuatorCmd,
                    seq: frame.seq,
                    timestamp_ms: frame.timestamp_ms,
                    payload: cmd.to_bytes(),
                };
                let _ = write_frame(stream, &out);
            }
        }
        MsgKind::PowerRailEvent => {
            if let Ok(pr) = VBusPowerRail::from_bytes(&frame.payload) {
                if let Some(msg) = daemon.on_power_rail(pr.powered, pr.bus_mv) {
                    let out = VBusFrame {
                        kind: MsgKind::ConsoleOutput,
                        seq: frame.seq,
                        timestamp_ms: frame.timestamp_ms,
                        payload: msg.into_bytes(),
                    };
                    let _ = write_frame(stream, &out);
                }
                let ack = VBusFrame {
                    kind: MsgKind::ActuatorCmd,
                    seq: frame.seq,
                    timestamp_ms: frame.timestamp_ms,
                    payload: daemon.last_cmd.to_bytes(),
                };
                let _ = write_frame(stream, &ack);
            }
        }
        MsgKind::ConsoleInput => {
            let cmd = String::from_utf8_lossy(&frame.payload);
            let lines = daemon.exec_console_command(&cmd);
            let joined = lines.join("\n");
            let out = VBusFrame {
                kind: MsgKind::ConsoleOutput,
                seq: frame.seq,
                timestamp_ms: frame.timestamp_ms,
                payload: joined.into_bytes(),
            };
            let _ = write_frame(stream, &out);
        }

        MsgKind::PeripheralManifest => {
            if let Ok(m) = VBusPeripheralManifest::from_bytes(&frame.payload) {
                daemon.on_peripheral_manifest(m);
            }
            let ack = VBusFrame {
                kind: MsgKind::Heartbeat,
                seq: frame.seq,
                timestamp_ms: frame.timestamp_ms,
                payload: daemon.devd.backend_label().as_bytes().to_vec(),
            };
            let _ = write_frame(stream, &ack);
        }
        MsgKind::IioSampleFrame => {
            if let Ok(f) = VBusIioFrame::from_bytes(&frame.payload) {
                daemon.on_iio_frame(f);
            }
            let ack = VBusFrame { kind: MsgKind::Heartbeat, seq: frame.seq, timestamp_ms: frame.timestamp_ms, payload: b"IIO".to_vec() };
            let _ = write_frame(stream, &ack);
        }
        MsgKind::GpioPowerFrame => {
            if let Ok(f) = VBusGpioPowerFrame::from_bytes(&frame.payload) {
                daemon.on_gpio_power_frame(f);
            }
            let summary = format!(
                "{}|{}|{}|{}",
                daemon.boot_count,
                if daemon.powered { 1 } else { 0 },
                daemon.devd.timed_out_actuators().join(","),
                daemon.devd.valve_mismatches().join(",")
            );
            let ack = VBusFrame { kind: MsgKind::Heartbeat, seq: frame.seq, timestamp_ms: frame.timestamp_ms, payload: summary.into_bytes() };
            let _ = write_frame(stream, &ack);
        }
        MsgKind::PwmActuatorFrame => {
            if let Ok(f) = VBusPwmFrame::from_bytes(&frame.payload) {
                daemon.on_pwm_frame(f);
            }
            let ack = VBusFrame { kind: MsgKind::Heartbeat, seq: frame.seq, timestamp_ms: frame.timestamp_ms, payload: b"PWM".to_vec() };
            let _ = write_frame(stream, &ack);
        }
        MsgKind::BusStatusFrame => {
            if let Ok(f) = VBusBusStatusFrame::from_bytes(&frame.payload) {
                let cmds = daemon.on_bus_status_frame(f);
                for c in cmds {
                    let cf = VBusFrame {
                        kind: MsgKind::PeripheralCommand,
                        seq: frame.seq,
                        timestamp_ms: frame.timestamp_ms,
                        payload: c.to_bytes(),
                    };
                    let _ = write_frame(stream, &cf);
                }
            }
            let ack = VBusFrame { kind: MsgKind::Heartbeat, seq: frame.seq, timestamp_ms: frame.timestamp_ms, payload: b"BUS".to_vec() };
            let _ = write_frame(stream, &ack);
        }
        MsgKind::Heartbeat => {
            let out = VBusFrame {
                kind: MsgKind::Heartbeat,
                seq: frame.seq,
                timestamp_ms: frame.timestamp_ms,
                payload: b"OK".to_vec(),
            };
            let _ = write_frame(stream, &out);
        }
        MsgKind::Stage4TelemFrame => {
            if let Ok(s4) = VBusStage4TelemFrame::from_bytes(&frame.payload) {
                daemon.on_stage4_telem_frame(s4);
            }
            let ack = VBusFrame {
                kind: MsgKind::Heartbeat,
                seq: frame.seq,
                timestamp_ms: frame.timestamp_ms,
                payload: b"S4".to_vec(),
            };
            let _ = write_frame(stream, &ack);
        }
        _ => {}
    }
}

fn run_bridge_io(
    mut stream: TcpStream,
    rx: mpsc::Receiver<BridgeRequest>,
    shared: Arc<Mutex<SharedState>>,
    shutdown: Arc<AtomicBool>,
) {
    let mut seq: u32 = 0;
    while !shutdown.load(Ordering::Relaxed) {
        let req = match rx.recv_timeout(Duration::from_millis(25)) {
            Ok(r) => r,
            Err(mpsc::RecvTimeoutError::Timeout) => continue,
            Err(mpsc::RecvTimeoutError::Disconnected) => break,
        };

        match req {
            BridgeRequest::Shutdown => break,
            BridgeRequest::Sensor { frame, inject_seu } => {
                seq = seq.wrapping_add(1);
                let t0 = Instant::now();
                let vframe = VBusFrame {
                    kind: MsgKind::SensorFrame,
                    seq,
                    timestamp_ms: (frame.sim_time_s * 1000.0).max(0.0) as u64,
                    payload: frame.to_bytes(),
                };
                let mut wire = match encode_frame(&vframe) {
                    Ok(w) => w,
                    Err(_) => continue,
                };
                if inject_seu {
                    inject_bitflip(&mut wire, 24, 3);
                }
                let write_ok = stream.write_all(&wire).and_then(|_| stream.flush()).is_ok();
                if !write_ok {
                    if let Ok(mut g) = shared.lock() {
                        g.snap.connected = false;
                        g.snap.watchdog_stalls = g.snap.watchdog_stalls.saturating_add(1);
                        g.snap.last_cmd.watchdog_ok = false;
                        g.pending_frames = g.pending_frames.saturating_sub(1);
                    }
                    continue;
                }
                if let Ok(mut g) = shared.lock() {
                    g.snap.frames_tx = g.snap.frames_tx.saturating_add(1);
                }
                match read_frame(&mut stream) {
                    Ok(resp) => {
                        let rtt_us = t0.elapsed().as_micros().min(u32::MAX as u128) as u32;
                        if let Ok(mut g) = shared.lock() {
                            g.snap.rtt_us = rtt_us;
                            g.pending_frames = g.pending_frames.saturating_sub(1);
                            match resp.kind {
                                MsgKind::ActuatorCmd => {
                                    if let Ok(cmd) = VBusActuatorCmd::from_bytes(&resp.payload) {
                                        g.snap.frames_rx = g.snap.frames_rx.saturating_add(1);
                                        g.snap.last_cmd = cmd;
                                    }
                                }
                                MsgKind::SeuFaultEvent => {
                                    g.snap.crc_errors = g.snap.crc_errors.saturating_add(1);
                                    let note = String::from_utf8_lossy(&resp.payload).into_owned();
                                    g.push_console(format!("[vbus] {note}"));
                                }
                                _ => {}
                            }
                        }
                    }
                    Err(_) => {
                        if let Ok(mut g) = shared.lock() {
                            g.snap.watchdog_stalls = g.snap.watchdog_stalls.saturating_add(1);
                            g.snap.last_cmd.watchdog_ok = false;
                            g.pending_frames = g.pending_frames.saturating_sub(1);
                        }
                    }
                }
            }
            BridgeRequest::PowerRail { powered, bus_mv } => {
                seq = seq.wrapping_add(1);
                let vframe = VBusFrame {
                    kind: MsgKind::PowerRailEvent,
                    seq,
                    timestamp_ms: 0,
                    payload: VBusPowerRail { powered, bus_mv }.to_bytes(),
                };
                if write_frame(&mut stream, &vframe).is_ok() {
                    // Daemon emits optional ConsoleOutput + ActuatorCmd ack.
                    for _ in 0..2 {
                        match read_frame(&mut stream) {
                            Ok(resp) if resp.kind == MsgKind::ConsoleOutput => {
                                let text = String::from_utf8_lossy(&resp.payload);
                                if let Ok(mut g) = shared.lock() {
                                    for line in text.lines() {
                                        g.push_console(line.to_owned());
                                    }
                                }
                            }
                            Ok(resp) if resp.kind == MsgKind::ActuatorCmd => {
                                if let Ok(cmd) = VBusActuatorCmd::from_bytes(&resp.payload) {
                                    if let Ok(mut g) = shared.lock() {
                                        g.snap.last_cmd = cmd;
                                    }
                                }
                                break;
                            }
                            _ => break,
                        }
                    }
                }
            }

            BridgeRequest::Manifest(m) => {
                seq = seq.wrapping_add(1);
                if let Ok(payload) = m.to_bytes() {
                    let vf = VBusFrame { kind: MsgKind::PeripheralManifest, seq, timestamp_ms: 0, payload };
                    if write_frame(&mut stream, &vf).is_ok() {
                        if let Ok(resp) = read_frame(&mut stream) {
                            let label = String::from_utf8_lossy(&resp.payload).into_owned();
                            if let Ok(mut g) = shared.lock() {
                                g.snap.vbus_backend_label = label;
                                g.snap.v2_frames_tx = g.snap.v2_frames_tx.saturating_add(1);
                            }
                        }
                    }
                }
                if let Ok(mut g) = shared.lock() {
                    g.pending_frames = g.pending_frames.saturating_sub(1);
                }
            }
            BridgeRequest::V2Peripherals { iio, gpio, pwm, buses } => {
                // 1. IIO
                seq = seq.wrapping_add(1);
                let _ = write_frame(&mut stream, &VBusFrame { kind: MsgKind::IioSampleFrame, seq, timestamp_ms: 0, payload: iio.to_bytes() });
                let _ = read_frame(&mut stream);
                // 2. GPIO / Power Rails
                seq = seq.wrapping_add(1);
                if write_frame(&mut stream, &VBusFrame { kind: MsgKind::GpioPowerFrame, seq, timestamp_ms: 0, payload: gpio.to_bytes() }).is_ok() {
                    if let Ok(resp) = read_frame(&mut stream) {
                        let txt = String::from_utf8_lossy(&resp.payload);
                        let parts: Vec<&str> = txt.split('|').collect();
                        if parts.len() >= 4 {
                            let boot_c: u32 = parts[0].parse().unwrap_or(1);
                            let powered_ok = parts[1] == "1";
                            let timed_out: Vec<String> = parts[2].split(',').filter(|s| !s.is_empty()).map(|s| s.to_owned()).collect();
                            let mismatches: Vec<String> = parts[3].split(',').filter(|s| !s.is_empty()).map(|s| s.to_owned()).collect();
                            if let Ok(mut g) = shared.lock() {
                                g.snap.boot_count = boot_c;
                                g.snap.boot_complete = powered_ok;
                                if !powered_ok {
                                    g.snap.boot_stage = "UNPOWERED".to_owned();
                                }
                                g.snap.timed_out_actuators = timed_out;
                                g.snap.valve_mismatches = mismatches;
                            }
                        }
                    }
                }
                // 3. PWM Actuators
                seq = seq.wrapping_add(1);
                let _ = write_frame(&mut stream, &VBusFrame { kind: MsgKind::PwmActuatorFrame, seq, timestamp_ms: 0, payload: pwm.to_bytes() });
                let _ = read_frame(&mut stream);
                // 4. Bus Status -> may return 0..N PeripheralCommand frames before Heartbeat ack
                seq = seq.wrapping_add(1);
                if write_frame(&mut stream, &VBusFrame { kind: MsgKind::BusStatusFrame, seq, timestamp_ms: 0, payload: buses.to_bytes() }).is_ok() {
                    loop {
                        match read_frame(&mut stream) {
                            Ok(resp) if resp.kind == MsgKind::PeripheralCommand => {
                                if let Ok(pcmd) = VBusPeripheralCmd::from_bytes(&resp.payload) {
                                    if let Ok(mut g) = shared.lock() {
                                        if matches!(pcmd, VBusPeripheralCmd::BusI2cNineClockRecover { .. }) {
                                            g.snap.i2c_recoveries_issued = g.snap.i2c_recoveries_issued.saturating_add(1);
                                        }
                                        g.outbound_cmds.push_back(pcmd);
                                    }
                                }
                            }
                            _ => break,
                        }
                    }
                }
                if let Ok(mut g) = shared.lock() {
                    g.snap.v2_frames_tx = g.snap.v2_frames_tx.saturating_add(4);
                    g.pending_frames = g.pending_frames.saturating_sub(1);
                }
            }
            BridgeRequest::ConsoleCmd(cmd) => {
                seq = seq.wrapping_add(1);
                let vframe = VBusFrame {
                    kind: MsgKind::ConsoleInput,
                    seq,
                    timestamp_ms: 0,
                    payload: cmd.into_bytes(),
                };
                if write_frame(&mut stream, &vframe).is_ok() {
                    if let Ok(resp) = read_frame(&mut stream) {
                        if resp.kind == MsgKind::ConsoleOutput {
                            let text = String::from_utf8_lossy(&resp.payload);
                            if let Ok(mut g) = shared.lock() {
                                for line in text.lines() {
                                    g.push_console(line.to_owned());
                                }
                                g.pending_frames = g.pending_frames.saturating_sub(1);
                            }
                            continue;
                        }
                    }
                }
                if let Ok(mut g) = shared.lock() {
                    g.pending_frames = g.pending_frames.saturating_sub(1);
                }
            }

            BridgeRequest::Stage4Telem(frame) => {
                seq = seq.wrapping_add(1);
                let vf = VBusFrame {
                    kind: MsgKind::Stage4TelemFrame,
                    seq,
                    timestamp_ms: 0,
                    payload: frame.to_bytes(),
                };
                if write_frame(&mut stream, &vf).is_ok() {
                    let _ = read_frame(&mut stream);
                    if let Ok(mut g) = shared.lock() {
                        g.snap.v2_frames_tx = g.snap.v2_frames_tx.saturating_add(1);
                    }
                }
                if let Ok(mut g) = shared.lock() {
                    g.pending_frames = g.pending_frames.saturating_sub(1);
                }
            }
        }
    }
}


#[cfg(test)]
mod stage4_telem_tests {
    use super::*;
    use crate::fswd::FswDaemon;
    use crate::protocol::{decode_frame, encode_frame};

    #[test]
    fn stage4_telem_frame_roundtrip_stored_by_daemon() {
        let sent = VBusStage4TelemFrame {
            surface_potential_v: -35.0,
            esd_clamp: false,
            pol_loss_db: 0.15,
            fec_ber: 1e-9,
            npsh_margin_m: 4.2,
            chug_thrust_frac: 0.01,
            dribble_impulse_ns: 12.0,
            feedline_temp_k: 118.5,
            lox_ullage_bar: 17.25,
            lch4_ullage_bar: 16.40,
            ndl_slant_m: [120.0, 95.5, 88.25],
            imu_coning_sculling_rad: 1.5e-6,
            copv_temp_k: 268.4,
            copv_pressure_bar: 242.5,
            copv_reg_outlet_temp_k: 282.3,
            copv_he_mass_kg: 3.412,
            bms_charge_inhibit: true,
            bms_min_cell_temp_k: 266.5,
            bms_plating_events: 2,
            pyroshock_peak_g: 35.0,
            pyroshock_event_count: 1,
        };
        let wire = VBusFrame {
            kind: MsgKind::Stage4TelemFrame,
            seq: 7,
            timestamp_ms: 0,
            payload: sent.to_bytes(),
        };
        let encoded = encode_frame(&wire).expect("encode");
        let (decoded_frame, _) = decode_frame(&encoded).expect("decode frame");
        assert_eq!(decoded_frame.kind, MsgKind::Stage4TelemFrame);
        let decoded = VBusStage4TelemFrame::from_bytes(&decoded_frame.payload).expect("decode payload");
        assert_eq!(decoded, sent);

        let mut daemon = FswDaemon::new("cislunar-fcc", false);
        assert!(daemon.last_stage4.is_none());
        let mut out = Vec::new();
        handle_daemon_frame(decoded_frame, &mut out, &mut daemon);
        let stored = daemon.last_stage4.as_ref().expect("daemon stored stage4");
        assert_eq!(stored.feedline_temp_k, 118.5);
        assert_eq!(stored.lox_ullage_bar, 17.25);
        assert_eq!(stored.lch4_ullage_bar, 16.40);
        assert_eq!(stored.ndl_slant_m, [120.0, 95.5, 88.25]);
        assert_eq!(stored.imu_coning_sculling_rad, 1.5e-6);
        assert_eq!(daemon.stage4_frames_rx, 1);

        let lines = daemon.exec_console_command("fswctl stage4").join("\n");
        assert!(lines.contains("feedline_k=118.500"), "{lines}");
        assert!(lines.contains("lox_ullage_bar=17.250"), "{lines}");
        assert!(lines.contains("lch4_ullage_bar=16.400"), "{lines}");
        assert!(decoded.copv_reg_outlet_temp_k > decoded.copv_temp_k, "negative-JT warming must show outlet T > bottle T");
        assert!(lines.contains("copv_t_k=268.40 copv_p_bar=242.50 reg_out_t_k=282.30 copv_he_kg=3.412"), "{lines}");
        assert!(lines.contains("bms_inhibit=1 bms_min_t_k=266.50 bms_plating=2 pyro_peak_g=35.00 pyro_events=1"), "{lines}");
        assert!(lines.contains("ndl_slant_m=[120.000,95.500,88.250]"), "{lines}");
    }
}
