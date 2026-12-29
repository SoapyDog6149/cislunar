//! Craft-configurable `FlightComputer`, `VirtualBus`, and Situation state machine.
//!
//! Each craft supplies `crafts/<id>/flight_computer.toml` selecting its default backend:
//! - `NativeAutopilot` (Rust guidance/RCAH stack, exact parity default for `nova_c_im3`)
//! - `PosixFlightOs`   (deterministic mini-OS scheduler + `/dev/*` + optional IPC bridge)
//! - `VintageAsmVm`    (AGC-inspired 16-bit register/word VM + DSKY + program alarms)

pub mod bus;
pub mod native;
pub mod posix_os;
pub mod vintage_vm;

use std::path::Path;

use serde::{Deserialize, Serialize};

pub use bus::{VirtualBusConfig, VirtualBusState};
pub use native::NativeAutopilotState;
pub use posix_os::{PosixFlightOsState, PosixTaskEntry, VirtualDeviceSnapshot};
pub use vintage_vm::{assemble, VintageAsmVmState};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FlightComputerBackend {
    #[default]
    NativeAutopilot,
    PosixFlightOs,
    VintageAsmVm,
}

impl FlightComputerBackend {
    pub const ALL: [FlightComputerBackend; 3] = [
        FlightComputerBackend::NativeAutopilot,
        FlightComputerBackend::PosixFlightOs,
        FlightComputerBackend::VintageAsmVm,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            FlightComputerBackend::NativeAutopilot => "Native Rust",
            FlightComputerBackend::PosixFlightOs => "POSIX Flight OS",
            FlightComputerBackend::VintageAsmVm => "Vintage AGC VM",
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
    pub virtual_bus: VirtualBusConfig,
    #[serde(default)]
    pub situations: Vec<SituationRule>,
    #[serde(default)]
    pub vm_labels: Option<[String; 5]>,
    #[serde(default)]
    pub vm_program_asm: Option<String>,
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
            virtual_bus: VirtualBusConfig::default(),
            situations: vec![
                SituationRule { label: "SURFACE REST".into(), match_phase: "landed".into(), min_hat_m: None, max_hat_m: None, min_throttle: None, max_abs_vs_mps: None },
                SituationRule { label: "TOUCHDOWN SETTLE".into(), match_phase: "touchdown".into(), min_hat_m: None, max_hat_m: None, min_throttle: None, max_abs_vs_mps: None },
                SituationRule { label: "TERMINAL DESCENT".into(), match_phase: "terminal".into(), min_hat_m: None, max_hat_m: None, min_throttle: None, max_abs_vs_mps: None },
                SituationRule { label: "APPROACH".into(), match_phase: "approach".into(), min_hat_m: None, max_hat_m: None, min_throttle: None, max_abs_vs_mps: None },
                SituationRule { label: "POWERED BRAKING".into(), match_phase: "pdi_braking".into(), min_hat_m: None, max_hat_m: None, min_throttle: None, max_abs_vs_mps: None },
                SituationRule { label: "ORBITAL COAST".into(), match_phase: "orbit".into(), min_hat_m: None, max_hat_m: None, min_throttle: None, max_abs_vs_mps: None },
            ],
            vm_labels: None,
            vm_program_asm: None,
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

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FlightComputerState {
    pub name: String,
    pub backend: FlightComputerBackend,
    pub bus: VirtualBusState,
    pub native: NativeAutopilotState,
    pub posix_os: PosixFlightOsState,
    pub vintage_vm: VintageAsmVmState,
    pub situations: Vec<SituationRule>,
    pub current_situation: String,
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
            situations: cfg.situations.clone(),
            current_situation: cfg
                .situations
                .last()
                .map(|r| r.label.clone())
                .unwrap_or_else(|| "ORBIT".to_owned()),
        }
    }

    pub fn set_backend(&mut self, backend: FlightComputerBackend) {
        self.backend = backend;
        self.posix_os.push_log(format!("fsw: switched active backend -> {}", backend.label()));
    }

    pub fn step(&mut self, dt_s: f64, frame: &FlightTelemetryFrame) {
        let load_factor = if frame.throttle > 0.01 { 1.45 } else { 1.0 };
        self.bus.step(dt_s, frame.bus_voltage_v, frame.min_bus_v, load_factor);
        self.native.step(&self.situations, frame);
        self.posix_os.step(dt_s, frame, self.bus.brownout_fault);
        let overload = self.bus.bandwidth_util_pct > 95.0 || self.bus.crc_errors > 0 && self.bus.pending_seu_inject;
        self.vintage_vm.step(frame, overload);

        self.current_situation = match self.backend {
            FlightComputerBackend::NativeAutopilot => self.native.active_situation.clone(),
            FlightComputerBackend::PosixFlightOs => {
                if self.bus.brownout_fault {
                    "RTOS BROWNOUT".to_owned()
                } else {
                    self.native.active_situation.clone()
                }
            }
            FlightComputerBackend::VintageAsmVm => self.vintage_vm.active_situation.clone(),
        };
    }
}
