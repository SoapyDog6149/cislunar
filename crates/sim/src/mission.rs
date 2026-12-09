//! Mission phases and headless GNC tick (Phase 2). No cockpit UI.

use crate::attitude_ctrl::PilotMode;
use crate::config::{GateConditions, GuidanceLawKind};

/// Mission / procedure phases (handoff §4.2 A).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MissionMode {
    Doi,
    Coast,
    PdiBraking,
    Pitchover,
    Landed,
}

impl MissionMode {
    pub fn as_str(self) -> &'static str {
        match self {
            MissionMode::Doi => "DOI",
            MissionMode::Coast => "COAST",
            MissionMode::PdiBraking => "PDI BRAKING",
            MissionMode::Pitchover => "PITCHOVER",
            MissionMode::Landed => "LANDED",
        }
    }
}

/// Descent-gate evaluation against editable thresholds.
#[derive(Clone, Copy, Debug)]
pub struct GateStatus {
    pub doi_periapsis_ok: bool,
    pub high_gate: bool,
    pub hda: bool,
    pub meco: bool,
    pub touchdown_sink_ok: bool,
}

pub fn evaluate_gates(
    gates: &GateConditions,
    pe_alt_m: f64,
    altitude_m: f64,
    range_m: f64,
    sink_m_s: f64,
) -> GateStatus {
    GateStatus {
        doi_periapsis_ok: pe_alt_m <= gates.doi_periapsis_alt_m + 500.0
            && pe_alt_m >= gates.doi_periapsis_alt_m - 5_000.0,
        high_gate: altitude_m <= gates.high_gate_alt_m * 1.2
            && range_m <= gates.high_gate_range_m * 1.2,
        hda: altitude_m <= gates.hda_alt_m,
        meco: altitude_m <= gates.meco_alt_m,
        touchdown_sink_ok: sink_m_s <= gates.touchdown_sink_max_m_s,
    }
}

/// Active GNC selection for a headless run.
#[derive(Clone, Copy, Debug)]
pub struct GncMode {
    pub mission: MissionMode,
    pub pilot: PilotMode,
    pub law: GuidanceLawKind,
}
