//! Pin-level fault injection API and zero-allocation fixed-capacity hardware anomaly queue.

use serde::{Deserialize, Serialize};

use crate::systems::campaign_contract::{AnomalyCategory, AnomalySeverity};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HardwareTargetKind {
    Bus,
    Harness,
    Connector,
    AnalogLine,
    Charger,
    PvString,
    BatteryGroup,
    PowerRail,
    Sspc,
    DataConverter,
    Clock,
    Actuator,
    Valve,
    MechRegulator,
    BurstDisc,
    CheckValve,
    Prv,
    Filter,
    RfAmp,
    Lna,
    PyroBank,
    PyroInitiator,
    Transducer,
    FdirRule,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PinFaultKind {
    ShortToGnd,
    OpenCircuit,
    FetShort,
    OpenPhase,
    Missing120OhmTerm,
    I2cStuckSda,
    I2cAddrCollision,
    SpiCsConflict,
    SpiModeMismatch,
    SpwCreditStarve,
    ConnectorFretting,
    BusOff,
    ValveMicroswitchLie { forced_open: bool },
    ValveJammed,
    TraceHeaterTrip,
    CheckValveChatter,
    BurstDiscPop,
    LdoThermalTrip,
    SelLatchUp,
    SetGlitch { mv: f64 },
    TidDose { krad: f64 },
    PowerCycle,
    PvShadow { substring_mask: u8, illum: f64 },
    CellShort,
    RtdOpenSense,
    CjcDrift { delta_k: f64 },
    BridgeExcitationDrift { scale: f64 },
    EncoderSlip { slip_deg: f64 },
    JammedGear,
    PyroBridgewireOpen,
    PyroBridgewireShort,
    Rs422ParityBurst,
    FdirInhibit,
    FdirArm,
    Repair,
    ResetAll,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PinFaultCommand {
    pub target_kind: HardwareTargetKind,
    pub target_index: Option<usize>,
    pub target_id: Option<String>,
    pub fault: PinFaultKind,
}

impl PinFaultCommand {
    pub fn by_index(target_kind: HardwareTargetKind, idx: usize, fault: PinFaultKind) -> Self {
        Self {
            target_kind,
            target_index: Some(idx),
            target_id: None,
            fault,
        }
    }

    pub fn by_id(target_kind: HardwareTargetKind, id: impl Into<String>, fault: PinFaultKind) -> Self {
        Self {
            target_kind,
            target_index: None,
            target_id: Some(id.into()),
            fault,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum HardwareAnomalyCode {
    None,
    ActuatorI2tFoldback,
    ActuatorDriverTrip,
    ActuatorFetShort,
    BusOff,
    I2cStuckSda,
    LdoDropoutPgoodReset,
    SspcTrip,
    SelLatchUp,
    SetGlitch,
    CellGroupIsolated,
    ConnectorFretting,
    ValveFreezeLock,
    WaterHammerSpike,
    BurstDiscRupture,
    ValveMicroswitchMismatch,
    PyroContinuityFault,
    ClockPllUnlock,
    FdirTriggered,
}

impl HardwareAnomalyCode {
    pub const fn code_str(self) -> &'static str {
        match self {
            HardwareAnomalyCode::None => "HW_NONE",
            HardwareAnomalyCode::ActuatorI2tFoldback => "HW_ACT_I2T",
            HardwareAnomalyCode::ActuatorDriverTrip => "HW_ACT_THERM",
            HardwareAnomalyCode::ActuatorFetShort => "HW_FET_SHORT",
            HardwareAnomalyCode::BusOff => "HW_BUS_OFF",
            HardwareAnomalyCode::I2cStuckSda => "HW_I2C_SDA",
            HardwareAnomalyCode::LdoDropoutPgoodReset => "HW_PGOOD_RST",
            HardwareAnomalyCode::SspcTrip => "HW_SSPC_TRIP",
            HardwareAnomalyCode::SelLatchUp => "HW_SEL_LATCHUP",
            HardwareAnomalyCode::SetGlitch => "HW_SET_GLITCH",
            HardwareAnomalyCode::CellGroupIsolated => "HW_BMS_ISO",
            HardwareAnomalyCode::ConnectorFretting => "HW_CONN_FRET",
            HardwareAnomalyCode::ValveFreezeLock => "HW_VALVE_FREEZE",
            HardwareAnomalyCode::WaterHammerSpike => "HW_WATER_HAMMER",
            HardwareAnomalyCode::BurstDiscRupture => "HW_BURST_DISC",
            HardwareAnomalyCode::ValveMicroswitchMismatch => "HW_VALVE_MSW",
            HardwareAnomalyCode::PyroContinuityFault => "HW_PYRO_CONT",
            HardwareAnomalyCode::ClockPllUnlock => "HW_PLL_UNLOCK",
            HardwareAnomalyCode::FdirTriggered => "HW_FDIR_ACTION",
        }
    }

    pub const fn category(self) -> AnomalyCategory {
        match self {
            HardwareAnomalyCode::None => AnomalyCategory::Eps,
            HardwareAnomalyCode::ActuatorI2tFoldback
            | HardwareAnomalyCode::ActuatorDriverTrip
            | HardwareAnomalyCode::ActuatorFetShort
            | HardwareAnomalyCode::LdoDropoutPgoodReset
            | HardwareAnomalyCode::SspcTrip
            | HardwareAnomalyCode::SelLatchUp
            | HardwareAnomalyCode::SetGlitch
            | HardwareAnomalyCode::CellGroupIsolated
            | HardwareAnomalyCode::FdirTriggered => AnomalyCategory::Eps,
            HardwareAnomalyCode::BusOff
            | HardwareAnomalyCode::I2cStuckSda
            | HardwareAnomalyCode::ConnectorFretting
            | HardwareAnomalyCode::ClockPllUnlock => AnomalyCategory::Comms,
            HardwareAnomalyCode::BurstDiscRupture
            | HardwareAnomalyCode::ValveMicroswitchMismatch
            | HardwareAnomalyCode::ValveFreezeLock
            | HardwareAnomalyCode::WaterHammerSpike
            | HardwareAnomalyCode::PyroContinuityFault => AnomalyCategory::Propulsion,
        }
    }

    pub const fn severity(self) -> AnomalySeverity {
        match self {
            HardwareAnomalyCode::None => AnomalySeverity::Info,
            HardwareAnomalyCode::ActuatorI2tFoldback
            | HardwareAnomalyCode::I2cStuckSda
            | HardwareAnomalyCode::SetGlitch
            | HardwareAnomalyCode::ConnectorFretting
            | HardwareAnomalyCode::WaterHammerSpike
            | HardwareAnomalyCode::ValveMicroswitchMismatch
            | HardwareAnomalyCode::ClockPllUnlock
            | HardwareAnomalyCode::FdirTriggered => AnomalySeverity::Caution,
            HardwareAnomalyCode::ActuatorDriverTrip
            | HardwareAnomalyCode::SspcTrip
            | HardwareAnomalyCode::CellGroupIsolated
            | HardwareAnomalyCode::ValveFreezeLock
            | HardwareAnomalyCode::PyroContinuityFault => AnomalySeverity::Warning,
            HardwareAnomalyCode::ActuatorFetShort
            | HardwareAnomalyCode::BusOff
            | HardwareAnomalyCode::SelLatchUp
            | HardwareAnomalyCode::LdoDropoutPgoodReset
            | HardwareAnomalyCode::BurstDiscRupture => AnomalySeverity::Warning,
        }
    }

    pub const fn message_str(self) -> &'static str {
        match self {
            HardwareAnomalyCode::None => "",
            HardwareAnomalyCode::ActuatorI2tFoldback => "Actuator I2t thermal foldback active",
            HardwareAnomalyCode::ActuatorDriverTrip => "Motor driver over-temperature shutdown",
            HardwareAnomalyCode::ActuatorFetShort => "H-bridge FET short-circuit fault",
            HardwareAnomalyCode::BusOff => "Virtual data bus entered BUS-OFF state",
            HardwareAnomalyCode::I2cStuckSda => "I2C bus SDA stuck low — running 9-clock recovery",
            HardwareAnomalyCode::LdoDropoutPgoodReset => "Power rail dropout — PGOOD reset asserted",
            HardwareAnomalyCode::SspcTrip => "SSPC / eFuse I2t overcurrent trip",
            HardwareAnomalyCode::SelLatchUp => "Single-Event Latch-Up (SEL) high-current spike on CMOS rail",
            HardwareAnomalyCode::SetGlitch => "Single-Event Transient (SET) pulse on analog ADC channel",
            HardwareAnomalyCode::CellGroupIsolated => "Li-Ion BMS isolated shorted cell group",
            HardwareAnomalyCode::ConnectorFretting => "Harness connector pin vibration fretting / intermittent open",
            HardwareAnomalyCode::ValveFreezeLock => "Valve seat frozen after trace-heater loss",
            HardwareAnomalyCode::WaterHammerSpike => "Hydraulic water-hammer pressure transient on valve slam",
            HardwareAnomalyCode::BurstDiscRupture => "One-shot burst disc irreversibly ruptured",
            HardwareAnomalyCode::ValveMicroswitchMismatch => "Valve microswitch disagrees with pintle position",
            HardwareAnomalyCode::PyroContinuityFault => "Pyro bridgewire continuity check failed",
            HardwareAnomalyCode::ClockPllUnlock => "TCXO/OCXO PLL sync lost",
            HardwareAnomalyCode::FdirTriggered => "Autonomous FDIR rule executed recovery action",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct PendingHardwareAnomaly {
    pub code: HardwareAnomalyCode,
    pub target_index: u16,
}

/// Fixed-size zero-allocation queue for anomalies raised inside `step()`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct HardwareAnomalyQueue {
    pub entries: [PendingHardwareAnomaly; 16],
    pub len: u8,
}

impl Default for HardwareAnomalyQueue {
    fn default() -> Self {
        Self {
            entries: [PendingHardwareAnomaly {
                code: HardwareAnomalyCode::None,
                target_index: 0,
            }; 16],
            len: 0,
        }
    }
}

impl HardwareAnomalyQueue {
    #[inline]
    pub fn push(&mut self, code: HardwareAnomalyCode, target_index: u16) {
        let n = self.len as usize;
        // Deduplicate against already queued entries in this step.
        for i in 0..n {
            if self.entries[i].code == code && self.entries[i].target_index == target_index {
                return;
            }
        }
        if n < self.entries.len() {
            self.entries[n] = PendingHardwareAnomaly { code, target_index };
            self.len += 1;
        }
    }

    #[inline]
    pub fn clear(&mut self) {
        self.len = 0;
    }
}
