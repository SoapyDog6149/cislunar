//! Craft-configurable, strictly immutable `FlightComputer`, `VirtualBus`, and Situation state machine.
//!
//! Each craft supplies `crafts/<id>/flight_computer.toml` locking its single architecture at spawn
//! (NEVER switchable in flight):
//! - `NativeAutopilot` (`NATIVE-FCC`): Rust guidance/RCAH stack (exact parity default for `nova_c`)
//! - `YoctoLinux`      (`YOCTO-QEMU` / `YOCTO-COMPAT`): Real Yocto Linux ARM64 guest or host-loopback
//!   `cislunar-fswd` daemon speaking `cislunar-vbus-proto` (CRC-32 framed) over non-blocking async IPC
//! - `VintageAsmVm`    (`AGC-VM`): AGC-inspired 16-bit register/word VM + DSKY + program alarms

pub mod bus;
pub mod ekf;
pub mod native;
pub mod posix_os;
pub mod vintage_vm;

use std::path::Path;
use std::sync::Arc;
use std::time::Duration;

use fc_yocto::protocol::{
    VBusSensorFrame, PHASE_APPROACH, PHASE_CRASHED, PHASE_LANDED, PHASE_ORBIT, PHASE_PDI_BRAKING,
    PHASE_TERMINAL, PHASE_TOUCHDOWN,
};
use fc_yocto::{YoctoBridgeSnapshot, YoctoQemuBridge, YoctoTransportMode, YoctoVmConfig};
use serde::{Deserialize, Serialize};

pub use bus::{BusPriority, EdacState, VirtualBusConfig, VirtualBusState};
pub use fc_yaagc::{AgcActuatorOutputs, DskyDisplayState, YaAgcAdapter, YaAgcConfig, YaAgcStatus};
pub use ekf::{FccEstimatedState, ImuPacket, OnboardEkf};
pub use native::NativeAutopilotState;
pub use posix_os::{PosixFlightOsState, PosixTaskEntry, VirtualDeviceSnapshot};
pub use vintage_vm::{assemble, VintageAsmVmState};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FlightComputerBackend {
    #[default]
    NativeAutopilot,
    #[serde(alias = "posix_flight_os")]
    YoctoLinux,
    VintageAsmVm,
    #[serde(alias = "yaagc")]
    YaAgc,
}

impl FlightComputerBackend {
    pub const fn label(self) -> &'static str {
        match self {
            FlightComputerBackend::NativeAutopilot => "Native 6-DOF FCC",
            FlightComputerBackend::YoctoLinux => "Yocto Linux (ARM64) + cislunar-fswd",
            FlightComputerBackend::VintageAsmVm => "AGC-style VM",
            FlightComputerBackend::YaAgc => "Apollo AGC Block II (yaAGC IPC)",
        }
    }

    pub const fn short_label(self) -> &'static str {
        match self {
            FlightComputerBackend::NativeAutopilot => "NATIVE-FCC",
            FlightComputerBackend::YoctoLinux => "YOCTO-LINUX",
            FlightComputerBackend::VintageAsmVm => "AGC-VM",
            FlightComputerBackend::YaAgc => "yaAGC",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SituationRule {
    pub label: String,
    pub match_phase: String,
    #[serde(default)]
    pub min_hat_m: Option<f64>,
    #[serde(default)]
    pub max_hat_m: Option<f64>,
    #[serde(default)]
    pub min_throttle: Option<f64>,
    #[serde(default)]
    pub max_abs_vs_mps: Option<f64>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FlightComputerFile {
    #[serde(default = "default_schema_v1")]
    pub schema_version: u32,
    #[serde(default)]
    pub backend: FlightComputerBackend,
    #[serde(default = "default_display_name")]
    pub name: String,
    #[serde(default)]
    pub yocto_hostname: Option<String>,
    #[serde(default)]
    pub yocto_endpoint: Option<String>,
    #[serde(default)]
    pub virtual_bus: VirtualBusConfig,
    #[serde(default)]
    pub situations: Vec<SituationRule>,
    #[serde(default)]
    pub vm_labels: Option<[String; 5]>,
    #[serde(default)]
    pub vm_program_asm: Option<String>,
    /// Optional craft-owned FSW source/bytecode filename under `crafts/<id>/fsw/`.
    #[serde(default)]
    pub fsw_entry_file: Option<String>,
    /// Full craft-configurable VM / Linux guest identity, paths, and hardware profile.
    #[serde(default)]
    pub vm: YoctoVmConfig,
}

fn default_schema_v1() -> u32 {
    1
}
fn default_display_name() -> String {
    "Nova-C FCC".to_owned()
}

impl Default for FlightComputerFile {
    fn default() -> Self {
        Self {
            schema_version: 1,
            backend: FlightComputerBackend::NativeAutopilot,
            name: "Nova-C FCC".to_owned(),
            yocto_hostname: None,
            yocto_endpoint: None,
            virtual_bus: VirtualBusConfig::default(),
            situations: vec![
                SituationRule { label: "VEHICLE DESTROYED".into(), match_phase: "crashed".into(), min_hat_m: None, max_hat_m: None, min_throttle: None, max_abs_vs_mps: None },
                SituationRule { label: "SURFACE REST".into(), match_phase: "landed".into(), min_hat_m: None, max_hat_m: None, min_throttle: None, max_abs_vs_mps: None },
                SituationRule { label: "TOUCHDOWN SETTLE".into(), match_phase: "touchdown".into(), min_hat_m: None, max_hat_m: None, min_throttle: None, max_abs_vs_mps: None },
                SituationRule { label: "TERMINAL DESCENT".into(), match_phase: "terminal".into(), min_hat_m: None, max_hat_m: None, min_throttle: None, max_abs_vs_mps: None },
                SituationRule { label: "APPROACH".into(), match_phase: "approach".into(), min_hat_m: None, max_hat_m: None, min_throttle: None, max_abs_vs_mps: None },
                SituationRule { label: "POWERED BRAKING".into(), match_phase: "pdi_braking".into(), min_hat_m: None, max_hat_m: None, min_throttle: None, max_abs_vs_mps: None },
                SituationRule { label: "ORBITAL COAST".into(), match_phase: "orbit".into(), min_hat_m: None, max_hat_m: None, min_throttle: None, max_abs_vs_mps: None },
            ],
            vm_labels: None,
            vm_program_asm: None,
            fsw_entry_file: None,
            vm: YoctoVmConfig::default(),
        }
    }
}

impl FlightComputerFile {
    pub fn load_from_path(path: &Path) -> Result<Self, String> {
        let raw = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        toml::from_str::<Self>(&raw).map_err(|e| format!("{}: {e}", path.display()))
    }
}

#[derive(Clone, Debug, Default)]
pub struct FlightTelemetryFrame {
    pub phase_tag: String,
    pub hat_m: f64,
    pub v_vert_mps: f64,
    pub v_horiz_mps: f64,
    pub throttle: f64,
    pub omega_body: [f64; 3],
    pub rcs_mask: u16,
    pub bus_voltage_v: f64,
    pub min_bus_v: f64,
    pub battery_soc: f64,
    pub pc_bar: f64,
    pub of_ratio: f64,
    pub crashed: bool,
}

fn phase_tag_to_code(tag: &str, crashed: bool) -> u8 {
    if crashed {
        return PHASE_CRASHED;
    }
    match tag {
        "crashed" => PHASE_CRASHED,
        "landed" => PHASE_LANDED,
        "touchdown" => PHASE_TOUCHDOWN,
        "terminal" => PHASE_TERMINAL,
        "approach" => PHASE_APPROACH,
        "pdi_braking" => PHASE_PDI_BRAKING,
        _ => PHASE_ORBIT,
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct FlightComputerState {
    pub name: String,
    /// Strictly immutable per craft (locked at construction from `flight_computer.toml`).
    backend: FlightComputerBackend,
    pub bus: VirtualBusState,
    pub native: NativeAutopilotState,
    pub posix_os: PosixFlightOsState,
    pub vintage_vm: VintageAsmVmState,
    #[serde(default)]
    pub ekf: OnboardEkf,
    pub situations: Vec<SituationRule>,
    pub current_situation: String,
    #[serde(default)]
    pub yocto_hostname: String,
    #[serde(default)]
    pub vm_cfg: YoctoVmConfig,
    #[serde(default)]
    pub fsw_entry_file: Option<String>,
    #[serde(default)]
    pub cpu_heat_w: f64,
    #[serde(default)]
    pub cpu_temp_k: f64,
    #[serde(default)]
    pub thermal_throttled: bool,
    #[serde(default)]
    pub boot_elapsed_s: f64,
    #[serde(default = "default_true")]
    pub boot_complete: bool,
    #[serde(default)]
    pub boot_stage: String,
    #[serde(default)]
    pub watchdog_bites: u32,
    #[serde(default)]
    pub adc_jitter_lsb: f32,
    #[serde(default)]
    pub yocto_endpoint: Option<String>,
    #[serde(default)]
    pub yocto_snapshot: YoctoBridgeSnapshot,
    #[serde(skip)]
    pub yocto_manifest_sent: bool,
    #[serde(default)]
    yocto_sim_time_s: f64,
    #[serde(default = "default_true")]
    yocto_last_powered: bool,
    #[serde(skip)]
    yocto_bridge: Option<Arc<YoctoQemuBridge>>,
}

fn default_true() -> bool {
    true
}

impl PartialEq for FlightComputerState {
    fn eq(&self, other: &Self) -> bool {
        self.name == other.name
            && self.backend == other.backend
            && self.bus == other.bus
            && self.native == other.native
            && self.posix_os == other.posix_os
            && self.vintage_vm == other.vintage_vm
            && self.situations == other.situations
            && self.current_situation == other.current_situation
            && self.yocto_hostname == other.yocto_hostname
            && self.vm_cfg == other.vm_cfg
            && self.yocto_endpoint == other.yocto_endpoint
            && self.yocto_snapshot == other.yocto_snapshot
            && self.yocto_sim_time_s == other.yocto_sim_time_s
            && self.yocto_last_powered == other.yocto_last_powered
    }
}

impl Default for FlightComputerState {
    fn default() -> Self {
        Self::from_config(&FlightComputerFile::default())
    }
}

impl FlightComputerState {
    pub fn from_config(cfg: &FlightComputerFile) -> Self {
        let mut vm = VintageAsmVmState::default();
        if let Some(ref labels) = cfg.vm_labels {
            vm = vm.with_labels(labels.clone());
        }
        if let Some(ref asm) = cfg.vm_program_asm {
            if let Ok(words) = assemble(asm) {
                if !words.is_empty() {
                    vm.rom = words;
                }
            }
        }
        Self {
            name: cfg.name.clone(),
            backend: cfg.backend,
            bus: VirtualBusState::new(cfg.virtual_bus.clone()),
            native: NativeAutopilotState::default(),
            posix_os: PosixFlightOsState::default(),
            vintage_vm: vm,
            ekf: OnboardEkf::default(),
            situations: cfg.situations.clone(),
            current_situation: cfg
                .situations
                .last()
                .map(|r| r.label.clone())
                .unwrap_or_else(|| "ORBIT".to_owned()),
            yocto_hostname: cfg
                .yocto_hostname
                .clone()
                .unwrap_or_else(|| cfg.vm.hostname.clone()),
            vm_cfg: {
                let mut v = cfg.vm.clone();
                if let Some(ref h) = cfg.yocto_hostname {
                    if !h.trim().is_empty() && v.hostname == "cislunar-fcc" {
                        v.hostname = h.clone();
                    }
                }
                v
            },
            fsw_entry_file: cfg.fsw_entry_file.clone(),
            cpu_heat_w: 8.5,
            cpu_temp_k: 298.0,
            thermal_throttled: false,
            boot_elapsed_s: 0.0,
            boot_complete: cfg.vm.total_boot_s() <= 1e-6,
            boot_stage: if cfg.vm.total_boot_s() <= 1e-6 {
                "READY".to_owned()
            } else {
                "BOOTLOADER".to_owned()
            },
            watchdog_bites: 0,
            adc_jitter_lsb: 0.5,
            yocto_endpoint: cfg.yocto_endpoint.clone(),
            yocto_snapshot: YoctoBridgeSnapshot::default(),
            yocto_manifest_sent: false,
            yocto_sim_time_s: 0.0,
            yocto_last_powered: true,
            yocto_bridge: None,
        }
    }

    /// Read-only accessor for the craft's locked flight-computer backend (immutable in flight).
    #[inline]
    pub const fn backend(&self) -> FlightComputerBackend {
        self.backend
    }

    /// Read-only architecture badge displayed in the locked Flight Computer UI.
    pub fn architecture_badge(&self) -> &'static str {
        match self.backend {
            FlightComputerBackend::NativeAutopilot => "NATIVE-FCC",
            FlightComputerBackend::YoctoLinux => self.yocto_snapshot.mode.badge(),
            FlightComputerBackend::VintageAsmVm => "AGC-VM",
            FlightComputerBackend::YaAgc => "yaAGC",
        }
    }

    /// Compact read-only architecture badge.
    pub fn short_architecture_badge(&self) -> &'static str {
        match self.backend {
            FlightComputerBackend::NativeAutopilot => "NATIVE-FCC",
            FlightComputerBackend::YoctoLinux => self.yocto_snapshot.mode.short_badge(),
            FlightComputerBackend::VintageAsmVm => "AGC-VM",
            FlightComputerBackend::YaAgc => "yaAGC",
        }
    }

    pub fn yocto_transport_mode(&self) -> Option<YoctoTransportMode> {
        (self.backend == FlightComputerBackend::YoctoLinux).then_some(self.yocto_snapshot.mode)
    }

    pub fn yocto_console_lines(&self) -> &[String] {
        &self.yocto_snapshot.console_lines
    }

    /// Lazily connect the non-blocking `YoctoQemuBridge` for `YoctoLinux` crafts.
    pub fn ensure_yocto_bridge(&mut self) {
        if self.backend != FlightComputerBackend::YoctoLinux || self.yocto_bridge.is_some() {
            return;
        }
        if let Ok(bridge) =
            YoctoQemuBridge::start_with_config(self.vm_cfg.clone(), self.yocto_endpoint.as_deref())
        {
            self.yocto_snapshot = bridge.snapshot();
            self.yocto_bridge = Some(Arc::new(bridge));
        }
    }

    /// Send an interactive serial console command (`ttyAMA0`) to a `YoctoLinux` flight computer.
    pub fn send_yocto_console_command(&mut self, cmd: &str) {
        if self.backend != FlightComputerBackend::YoctoLinux {
            return;
        }
        self.ensure_yocto_bridge();
        if let Some(ref bridge) = self.yocto_bridge {
            bridge.send_console_command(cmd);
            self.yocto_snapshot = bridge.snapshot();
        }
    }

    /// Wait briefly for queued non-blocking Yocto frames to round-trip (used by tests & captures).
    pub fn flush_yocto_bridge(&mut self, timeout: Duration) {
        if let Some(ref bridge) = self.yocto_bridge {
            bridge.flush_wait(timeout);
            self.yocto_snapshot = bridge.snapshot();
        }
    }


    /// Non-blocking `cislunar-vbus-proto v2` sync between `HardwareGraphState` and `cislunar-fswd`.
    /// Sends manifest once on connect, streams IIO/GPIO/PWM/Bus frames without blocking, and applies
    /// returned `VBusPeripheralCmd`s (e.g., I2C 9-clock recovery) back onto `hw`.
    pub fn sync_yocto_v2_hardware(
        &mut self,
        craft_id: &str,
        hw_files: Option<&crate::systems::hardware::CraftHardwareFiles>,
        hw: &mut crate::systems::hardware::HardwareGraphState,
        stage4: Option<&crate::stage4_addendum::Stage4TelemState>,
    ) {
        if self.backend != FlightComputerBackend::YoctoLinux || !hw.enabled {
            return;
        }
        self.ensure_yocto_bridge();
        if let Some(ref bridge) = self.yocto_bridge {
            if !self.yocto_manifest_sent {
                let default_files = crate::systems::hardware::CraftHardwareFiles::default();
                let files = hw_files.unwrap_or(&default_files);
                let manifest = crate::systems::hardware::build_peripheral_manifest(craft_id, files, hw);
                if bridge.try_send_manifest(manifest) {
                    self.yocto_manifest_sent = true;
                }
            }
            let (iio, gpio, pwm, buses) = crate::systems::hardware::pack_v2_frames(hw);
            let _ = bridge.try_send_v2_peripherals(iio, gpio, pwm, buses);
            if let Some(s4) = stage4 {
                let _ = bridge.try_send_stage4_telem(s4.to_vbus_frame());
            }
            for cmd in bridge.drain_peripheral_cmds() {
                crate::systems::hardware::apply_v2_command(hw, cmd);
            }
            self.yocto_snapshot = bridge.snapshot();
        }
    }

    pub fn step(&mut self, dt_s: f64, frame: &FlightTelemetryFrame) {
        let seu_pending = self.bus.pending_seu_inject;
        let load_factor = if frame.throttle > 0.01 { 1.45 } else { 1.0 };
        self.bus.step(dt_s, frame.bus_voltage_v, frame.min_bus_v, load_factor);
        self.thermal_throttled = self.cpu_temp_k > 358.0;
        self.adc_jitter_lsb = if self.bus.brownout_fault { 8.0 } else { 0.5 + 0.15 * load_factor as f32 };
        if !self.boot_complete && self.backend != FlightComputerBackend::YoctoLinux {
            self.boot_elapsed_s += dt_s.max(0.0);
            if self.boot_elapsed_s >= self.vm_cfg.total_boot_s() {
                self.boot_complete = true;
                self.boot_stage = "READY".to_owned();
            }
        }
        if self.backend != FlightComputerBackend::YoctoLinux {
            self.cpu_heat_w = if self.bus.brownout_fault { 0.0 } else { 6.0 + 4.5 * load_factor };
        }

        match self.backend {
            FlightComputerBackend::NativeAutopilot => {
                self.native.step(&self.situations, frame);
                self.current_situation = self.native.active_situation.clone();
            }
            FlightComputerBackend::YoctoLinux => {
                self.posix_os.step(dt_s, frame, self.bus.brownout_fault);
                self.ensure_yocto_bridge();
                self.yocto_sim_time_s += dt_s.max(0.0);
                let powered = !self.bus.brownout_fault;
                if let Some(ref bridge) = self.yocto_bridge {
                    if powered != self.yocto_last_powered {
                        let bus_mv = (frame.bus_voltage_v.clamp(0.0, 65.0) * 1000.0) as u16;
                        bridge.send_power_rail(powered, bus_mv);
                        self.yocto_last_powered = powered;
                    }
                    let sf = VBusSensorFrame {
                        sim_time_s: self.yocto_sim_time_s,
                        phase_code: phase_tag_to_code(&frame.phase_tag, frame.crashed),
                        crashed: frame.crashed,
                        powered,
                        hat_m: frame.hat_m,
                        v_vert_mps: frame.v_vert_mps,
                        v_horiz_mps: frame.v_horiz_mps,
                        throttle_meas: frame.throttle,
                        omega_body: frame.omega_body,
                        bus_voltage_v: frame.bus_voltage_v,
                        battery_soc: frame.battery_soc,
                        pc_bar: frame.pc_bar,
                        of_ratio: frame.of_ratio,
                        rcs_mask: frame.rcs_mask,
                    };
                    let _ = bridge.try_send_sensor(sf, seu_pending);
                    self.yocto_snapshot = bridge.snapshot();
                    self.cpu_heat_w = self.yocto_snapshot.cpu_heat_w;
                    self.boot_complete = self.yocto_snapshot.boot_complete;
                    self.boot_stage = self.yocto_snapshot.boot_stage.clone();
                    self.watchdog_bites = self.yocto_snapshot.watchdog_bites;
                }
                if self.bus.brownout_fault {
                    self.current_situation = "FCC POWER LOSS".to_owned();
                } else if !self.yocto_snapshot.last_cmd.situation.is_empty() {
                    self.current_situation = self.yocto_snapshot.last_cmd.situation.clone();
                } else {
                    self.native.step(&self.situations, frame);
                    self.current_situation = self.native.active_situation.clone();
                }
            }
            FlightComputerBackend::VintageAsmVm | FlightComputerBackend::YaAgc => {
                let overload =
                    self.bus.bandwidth_util_pct > 95.0 || (self.bus.crc_errors > 0 && seu_pending);
                self.vintage_vm.step(frame, overload);
                self.current_situation = self.vintage_vm.active_situation.clone();
            }
        }
    }
}
