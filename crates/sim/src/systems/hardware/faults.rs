//! Pin-level fault injection API and zero-allocation fixed-capacity hardware anomaly queue.

use serde::{Deserialize, Serialize};

use crate::systems::campaign_contract::{AnomalyCategory, AnomalySeverity};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HardwareTargetKind {
    Bus,
    Harness,
    AnalogLine,
    Charger,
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
    BusOff,
    ValveMicroswitchLie { forced_open: bool },
    ValveJammed,
    BurstDiscPop,
    LdoThermalTrip,
    EncoderSlip { slip_deg: f64 },
    JammedGear,
    PyroBridgewireOpen,
    PyroBridgewireShort,
    Rs422ParityBurst,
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
    BurstDiscRupture,
    ValveMicroswitchMismatch,
    PyroContinuityFault,
    ClockPllUnlock,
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
            HardwareAnomalyCode::BurstDiscRupture => "HW_BURST_DISC",
            HardwareAnomalyCode::ValveMicroswitchMismatch => "HW_VALVE_MSW",
            HardwareAnomalyCode::PyroContinuityFault => "HW_PYRO_CONT",
            HardwareAnomalyCode::ClockPllUnlock => "HW_PLL_UNLOCK",
        }
    }

    pub const fn category(self) -> AnomalyCategory {
        match self {
            HardwareAnomalyCode::None => AnomalyCategory::Eps,
            HardwareAnomalyCode::ActuatorI2tFoldback
            | HardwareAnomalyCode::ActuatorDriverTrip
            | HardwareAnomalyCode::ActuatorFetShort
            | HardwareAnomalyCode::LdoDropoutPgoodReset
            | HardwareAnomalyCode::SspcTrip => AnomalyCategory::Eps,
            HardwareAnomalyCode::BusOff
            | HardwareAnomalyCode::I2cStuckSda
            | HardwareAnomalyCode::ClockPllUnlock => AnomalyCategory::Comms,
            HardwareAnomalyCode::BurstDiscRupture
            | HardwareAnomalyCode::ValveMicroswitchMismatch
            | HardwareAnomalyCode::PyroContinuityFault => AnomalyCategory::Propulsion,
        }
    }

    pub const fn severity(self) -> AnomalySeverity {
        match self {
            HardwareAnomalyCode::None => AnomalySeverity::Info,
            HardwareAnomalyCode::ActuatorI2tFoldback
            | HardwareAnomalyCode::I2cStuckSda
            | HardwareAnomalyCode::ValveMicroswitchMismatch
            | HardwareAnomalyCode::ClockPllUnlock => AnomalySeverity::Caution,
            HardwareAnomalyCode::ActuatorDriverTrip
            | HardwareAnomalyCode::ActuatorFetShort
            | HardwareAnomalyCode::BusOff
            | HardwareAnomalyCode::LdoDropoutPgoodReset
            | HardwareAnomalyCode::SspcTrip
            | HardwareAnomalyCode::BurstDiscRupture
            | HardwareAnomalyCode::PyroContinuityFault => AnomalySeverity::Warning,
        }
    }

    pub const fn message_str(self) -> &'static str {
        match self {
            HardwareAnomalyCode::None => "",
            HardwareAnomalyCode::ActuatorI2tFoldback => "Actuator I2t stall foldback active",
            HardwareAnomalyCode::ActuatorDriverTrip => "Actuator H-bridge driver thermal trip",
            HardwareAnomalyCode::ActuatorFetShort => "Actuator MOSFET short-circuit fault",
            HardwareAnomalyCode::BusOff => "Avionics bus entered BUS-OFF state",
            HardwareAnomalyCode::I2cStuckSda => "I2C bus SDA stuck low — running 9-clock recovery",
            HardwareAnomalyCode::LdoDropoutPgoodReset => "Power rail dropout — PGOOD reset asserted",
            HardwareAnomalyCode::SspcTrip => "SSPC / eFuse I2t overcurrent trip",
            HardwareAnomalyCode::BurstDiscRupture => "One-shot burst disc irreversibly ruptured",
            HardwareAnomalyCode::ValveMicroswitchMismatch => "Valve microswitch disagrees with pintle position",
            HardwareAnomalyCode::PyroContinuityFault => "Pyro bridgewire continuity check failed",
            HardwareAnomalyCode::ClockPllUnlock => "TCXO/OCXO PLL sync lost",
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
