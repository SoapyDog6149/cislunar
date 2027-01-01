//! Pre-resolved zero-alloc schematic telemetry bindings, energization/flow propagation,
//! and operator command dispatch against `VehicleSystemsState` and `HardwareGraphState`.

use std::fmt::Write as _;

use sim::schematics::{CompiledDiagram, CompiledNode, SchematicDomain, SymbolKind};
use sim::systems::hardware::{
    CanBusState, HardwareGraphState, HardwareTargetKind, PyroContinuity, FAULT_ENCODER_SLIP,
    FAULT_FET_SHORT, FAULT_JAMMED_GEAR, FAULT_OPEN_CIRCUIT, FAULT_OPEN_PHASE, FAULT_SHORT_GND,
    FAULT_THERMAL_TRIP,
};
use sim::systems::{PowerBranchId, ThermalNodeId, VehicleSystemsState};

use crate::schematics::symbols::SymbolState;

pub const MAX_DIAGRAM_NODES: usize = 128;

/// Stack-allocated short string buffer for zero-alloc per-frame formatting.
#[derive(Clone, Copy)]
pub struct ShortBuf<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> Default for ShortBuf<N> {
    fn default() -> Self {
        Self {
            buf: [0u8; N],
            len: 0,
        }
    }
}

impl<const N: usize> ShortBuf<N> {
    #[inline]
    pub fn clear(&mut self) {
        self.len = 0;
    }

    #[inline]
    pub fn as_str(&self) -> &str {
        std::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }

    #[inline]
    pub fn set_str(&mut self, s: &str) {
        let bytes = s.as_bytes();
        let n = bytes.len().min(N);
        self.buf[..n].copy_from_slice(&bytes[..n]);
        self.len = n;
    }
}

impl<const N: usize> core::fmt::Write for ShortBuf<N> {
    #[inline]
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let rem = N.saturating_sub(self.len);
        let bytes = s.as_bytes();
        let n = bytes.len().min(rem);
        self.buf[self.len..self.len + n].copy_from_slice(&bytes[..n]);
        self.len += n;
        Ok(())
    }
}

/// Pre-compiled binding enum resolved once at diagram load/reload time (zero string parsing per frame).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResolvedBind {
    Unknown,
    // Prop
    PropCopvHe,
    PropRcsHe,
    PropLoxTank,
    PropLch4Tank,
    PropTank(usize),
    PropTankPrv(usize),
    PropTankIso(usize),
    PropRegMain,
    PropRcsReg,
    PropRcsXfeed,
    PropHePurge,
    PropRcsQuad(u8),
    PropValve(usize),
    PropCheck(usize),
    PropBurst(usize),
    PropPrv(usize),
    PropFilter(usize),
    PropHx(usize),
    PropVentPrv(bool), // true = stbd/lox, false = port/lch4
    PropEngine,
    PropChilldown,
    // Elec
    ElecPv(usize),
    ElecPanel(usize),
    ElecMppt,
    ElecBus28v,
    ElecContactor,
    ElecBms,
    ElecGnd,
    ElecRail(usize),
    ElecSspc(usize),
    ElecBreaker(PowerBranchId),
    // Bus
    BusFcc(bool), // true = FCC-A, false = FCC-B
    BusSup(usize),
    BusClk(usize),
    BusBus(usize),
    BusAct(usize),
    BusPyroBank(usize),
    BusPyroInit(usize),
    BusAdc(usize),
    BusXdcr(usize),
    // Comm
    CommTxRx,
    CommAmp(usize),
    CommLna(usize),
    CommRfSw,
    CommWaveguide,
    CommHga,
    CommLga,
    CommDsn,
    CommLink,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResolvedControl {
    None,
    PropHeRegToggle,
    PropManualVentToggle,
    PropChilldownToggle,
    PropXfeedToggle,
    PropRcsQuadToggle(u8),
    ElecBmsOvrdToggle,
    ElecBreakerToggle(PowerBranchId),
    CommAntToggle,
    CommTxToggle,
}

#[derive(Clone, Copy, Debug)]
pub struct CompiledNodeBinding {
    pub bind: ResolvedBind,
    pub control: ResolvedControl,
    pub hw_target: Option<(HardwareTargetKind, usize)>,
}

impl Default for CompiledNodeBinding {
    fn default() -> Self {
        Self {
            bind: ResolvedBind::Unknown,
            control: ResolvedControl::None,
            hw_target: None,
        }
    }
}

#[derive(Clone, Debug)]
pub struct CompiledBindings {
    pub domain: SchematicDomain,
    pub nodes: Vec<CompiledNodeBinding>,
    pub edge_flow_binds: Vec<ResolvedBind>,
    pub edge_status_binds: Vec<ResolvedBind>,
}

fn parse_breaker_id(s: &str) -> Option<PowerBranchId> {
    match s {
        "avn" => Some(PowerBranchId::Avionics),
        "com" => Some(PowerBranchId::Comms),
        "htr" => Some(PowerBranchId::Heaters),
        "trn" => Some(PowerBranchId::NavTrn),
        "cryo" | "cry" => Some(PowerBranchId::Cryocooler),
        "pld" | "pay" => Some(PowerBranchId::Payload),
        "tie" => Some(PowerBranchId::BusTie),
        _ => None,
    }
}

pub fn resolve_bind(key: &str, sys: &VehicleSystemsState) -> (ResolvedBind, Option<(HardwareTargetKind, usize)>) {
    let hw = &sys.hardware;
    match key {
        "prop.copv_he" => return (ResolvedBind::PropCopvHe, None),
        "prop.rcs_he" => return (ResolvedBind::PropRcsHe, None),
        "prop.lox_tank" => return (ResolvedBind::PropLoxTank, None),
        "prop.lch4_tank" => return (ResolvedBind::PropLch4Tank, None),
        "prop.reg_main" => return (ResolvedBind::PropRegMain, None),
        "prop.rcs_reg" => return (ResolvedBind::PropRcsReg, None),
        "prop.rcs_xfeed" => return (ResolvedBind::PropRcsXfeed, None),
        "prop.he_purge" => return (ResolvedBind::PropHePurge, None),
        "prop.engine" => return (ResolvedBind::PropEngine, None),
        "prop.chilldown" => return (ResolvedBind::PropChilldown, None),
        "elec.mppt" => return (ResolvedBind::ElecMppt, None),
        "elec.bus_28v" => return (ResolvedBind::ElecBus28v, None),
        "elec.contactor" => return (ResolvedBind::ElecContactor, None),
        "elec.bms" => return (ResolvedBind::ElecBms, None),
        "elec.gnd" => return (ResolvedBind::ElecGnd, None),
        "bus.fcc.a" => return (ResolvedBind::BusFcc(true), None),
        "bus.fcc.b" => return (ResolvedBind::BusFcc(false), None),
        "comm.txrx" => return (ResolvedBind::CommTxRx, None),
        "comm.rf_sw" => return (ResolvedBind::CommRfSw, None),
        "comm.waveguide" => return (ResolvedBind::CommWaveguide, None),
        "comm.hga" => return (ResolvedBind::CommHga, None),
        "comm.lga" => return (ResolvedBind::CommLga, None),
        "comm.dsn" => return (ResolvedBind::CommDsn, None),
        "comm.link" => return (ResolvedBind::CommLink, None),
        _ => {}
    }

    if let Some(rest) = key.strip_prefix("prop.valve.") {
        if let Some(i) = hw.valves.valve_ids.iter().position(|x| x == rest) {
            return (ResolvedBind::PropValve(i), Some((HardwareTargetKind::Valve, i)));
        }
    }
    if let Some(rest) = key.strip_prefix("prop.check.") {
        if let Some(i) = hw.valves.cv_ids.iter().position(|x| x == rest) {
            return (ResolvedBind::PropCheck(i), Some((HardwareTargetKind::CheckValve, i)));
        }
    }
    if let Some(rest) = key.strip_prefix("prop.burst.") {
        if let Some(i) = hw.valves.bd_ids.iter().position(|x| x == rest) {
            return (ResolvedBind::PropBurst(i), Some((HardwareTargetKind::BurstDisc, i)));
        }
    }
    if let Some(rest) = key.strip_prefix("prop.prv.") {
        if let Some(i) = hw.valves.prv_ids.iter().position(|x| x == rest) {
            return (ResolvedBind::PropPrv(i), None);
        }
    }
    if let Some(rest) = key.strip_prefix("prop.filter.") {
        if let Some(i) = hw.valves.flt_ids.iter().position(|x| x == rest) {
            return (ResolvedBind::PropFilter(i), None);
        }
    }
    if let Some(rest) = key.strip_prefix("prop.hx.") {
        if let Some(i) = hw.valves.hx_ids.iter().position(|x| x == rest) {
            return (ResolvedBind::PropHx(i), None);
        }
    }
    if let Some(rest) = key.strip_prefix("prop.vent.") {
        let is_stbd = rest.contains("stbd") || rest.contains("lox");
        return (ResolvedBind::PropVentPrv(is_stbd), None);
    }
    if let Some(rest) = key.strip_prefix("prop.rcs_quad.") {
        if let Ok(q) = rest.parse::<u8>() {
            return (ResolvedBind::PropRcsQuad(q.min(3)), None);
        }
    }
    if let Some(rest) = key.strip_prefix("prop.tank.") {
        if let Some(i) = sys.propulsion.extra_tanks.iter().position(|t| t.id == rest) {
            return (ResolvedBind::PropTank(i), None);
        }
        return (if rest.contains("ch4") { ResolvedBind::PropLch4Tank } else { ResolvedBind::PropLoxTank }, None);
    }
    if let Some(rest) = key.strip_prefix("prop.tank_prv.") {
        if let Some(i) = sys.propulsion.extra_tanks.iter().position(|t| t.id == rest) {
            return (ResolvedBind::PropTankPrv(i), None);
        }
        return (ResolvedBind::PropVentPrv(!rest.contains("ch4")), None);
    }
    if let Some(rest) = key.strip_prefix("prop.tank_iso.") {
        if let Some(i) = sys.propulsion.extra_tanks.iter().position(|t| t.id == rest) {
            return (ResolvedBind::PropTankIso(i), None);
        }
        return (ResolvedBind::PropRegMain, None);
    }
    if let Some(rest) = key.strip_prefix("elec.pv.") {
        if let Some(i) = hw.power.pv_ids.iter().position(|x| x == rest) {
            return (ResolvedBind::ElecPv(i), None);
        }
    }
    if let Some(rest) = key.strip_prefix("elec.panel.") {
        if let Ok(i) = rest.parse::<usize>() {
            return (ResolvedBind::ElecPanel(i), None);
        }
    }
    if let Some(rest) = key.strip_prefix("elec.rail.") {
        if let Some(i) = hw.power.rail_ids.iter().position(|x| x == rest) {
            return (ResolvedBind::ElecRail(i), Some((HardwareTargetKind::PowerRail, i)));
        }
    }
    if let Some(rest) = key.strip_prefix("elec.sspc.") {
        if let Some(i) = hw.power.sspc_ids.iter().position(|x| x == rest) {
            return (ResolvedBind::ElecSspc(i), Some((HardwareTargetKind::Sspc, i)));
        }
    }
    if let Some(rest) = key.strip_prefix("elec.breaker.") {
        if let Some(id) = parse_breaker_id(rest) {
            return (ResolvedBind::ElecBreaker(id), None);
        }
    }
    if let Some(rest) = key.strip_prefix("bus.sup.") {
        if let Some(i) = hw.power.sup_ids.iter().position(|x| x == rest) {
            return (ResolvedBind::BusSup(i), None);
        }
    }
    if let Some(rest) = key.strip_prefix("bus.clk.") {
        if let Some(i) = hw.power.clk_ids.iter().position(|x| x == rest) {
            return (ResolvedBind::BusClk(i), None);
        }
    }
    if let Some(rest) = key.strip_prefix("bus.bus.") {
        if let Some(i) = hw.buses.ids.iter().position(|x| x == rest) {
            return (ResolvedBind::BusBus(i), Some((HardwareTargetKind::Bus, i)));
        }
    }
    if let Some(rest) = key.strip_prefix("bus.act.") {
        if let Some(i) = hw.actuators.ids.iter().position(|x| x == rest) {
            return (ResolvedBind::BusAct(i), Some((HardwareTargetKind::Actuator, i)));
        }
    }
    if let Some(rest) = key.strip_prefix("bus.pyro_bank.") {
        if let Some(i) = hw.rf_pyro.bank_ids.iter().position(|x| x == rest) {
            return (ResolvedBind::BusPyroBank(i), Some((HardwareTargetKind::PyroBank, i)));
        }
    }
    if let Some(rest) = key.strip_prefix("bus.pyro_init.") {
        if let Some(i) = hw.rf_pyro.init_ids.iter().position(|x| x == rest) {
            return (ResolvedBind::BusPyroInit(i), Some((HardwareTargetKind::PyroInitiator, i)));
        }
    }
    if let Some(rest) = key.strip_prefix("bus.adc.") {
        if let Some(i) = hw.power.adc_ids.iter().position(|x| x == rest) {
            return (ResolvedBind::BusAdc(i), None);
        }
    }
    if let Some(rest) = key.strip_prefix("bus.xdcr.") {
        if let Some(i) = hw.transducers.ids.iter().position(|x| x == rest) {
            return (ResolvedBind::BusXdcr(i), Some((HardwareTargetKind::Transducer, i)));
        }
    }
    if let Some(rest) = key.strip_prefix("comm.amp.") {
        if let Some(i) = hw.rf_pyro.amp_ids.iter().position(|x| x == rest) {
            return (ResolvedBind::CommAmp(i), None);
        }
    }
    if let Some(rest) = key.strip_prefix("comm.lna.") {
        if let Some(i) = hw.rf_pyro.lna_ids.iter().position(|x| x == rest) {
            return (ResolvedBind::CommLna(i), None);
        }
    }
    (ResolvedBind::Unknown, None)
}

pub fn resolve_control(ctrl: Option<&str>) -> ResolvedControl {
    let Some(s) = ctrl else {
        return ResolvedControl::None;
    };
    match s {
        "prop.he_reg_toggle" => ResolvedControl::PropHeRegToggle,
        "prop.manual_vent_toggle" => ResolvedControl::PropManualVentToggle,
        "prop.chilldown_toggle" => ResolvedControl::PropChilldownToggle,
        "prop.xfeed_toggle" => ResolvedControl::PropXfeedToggle,
        "elec.bms_ovrd_toggle" => ResolvedControl::ElecBmsOvrdToggle,
        "comm.ant_toggle" => ResolvedControl::CommAntToggle,
        "comm.tx_toggle" => ResolvedControl::CommTxToggle,
        _ => {
            if let Some(rest) = s.strip_prefix("prop.rcs_quad_toggle.") {
                if let Ok(q) = rest.parse::<u8>() {
                    return ResolvedControl::PropRcsQuadToggle(q.min(3));
                }
            }
            if let Some(rest) = s.strip_prefix("elec.breaker_toggle.") {
                if let Some(id) = parse_breaker_id(rest) {
                    return ResolvedControl::ElecBreakerToggle(id);
                }
            }
            ResolvedControl::None
        }
    }
}

pub fn compile_bindings(diagram: &CompiledDiagram, sys: &VehicleSystemsState) -> CompiledBindings {
    let nodes = diagram
        .nodes
        .iter()
        .map(|n| {
            let (bind, hw_target) = resolve_bind(&n.def.bind, sys);
            let control = resolve_control(n.def.control.as_deref());
            CompiledNodeBinding {
                bind,
                control,
                hw_target,
            }
        })
        .collect();
    let edge_flow_binds = diagram
        .edges
        .iter()
        .map(|e| {
            e.def
                .bind_flow
                .as_deref()
                .map(|k| resolve_bind(k, sys).0)
                .unwrap_or(ResolvedBind::Unknown)
        })
        .collect();
    let edge_status_binds = diagram
        .edges
        .iter()
        .map(|e| {
            e.def
                .bind_status
                .as_deref()
                .map(|k| resolve_bind(k, sys).0)
                .unwrap_or(ResolvedBind::Unknown)
        })
        .collect();
    CompiledBindings {
        domain: diagram.domain,
        nodes,
        edge_flow_binds,
        edge_status_binds,
    }
}

#[derive(Clone, Copy)]
pub struct LiveNodeData {
    pub state: SymbolState,
    pub line1: ShortBuf<24>,
    pub line2: ShortBuf<24>,
    pub tooltip_val: ShortBuf<24>,
    pub rail_tag: &'static str,
    pub bus_tag: &'static str,
    pub fill_frac: f32,
    pub slosh_tilt: f32,
    pub cmd_open: Option<bool>,
    pub sw_open: Option<bool>,
    pub normally_open: bool,
    pub heater_on: bool,
    pub transmits_downstream: bool,
    pub actively_flowing: bool,
    pub source_energized: bool,
}

impl Default for LiveNodeData {
    fn default() -> Self {
        Self {
            state: SymbolState::NominalIdle,
            line1: ShortBuf::default(),
            line2: ShortBuf::default(),
            tooltip_val: ShortBuf::default(),
            rail_tag: "--",
            bus_tag: "--",
            fill_frac: 0.0,
            slosh_tilt: 0.0,
            cmd_open: None,
            sw_open: None,
            normally_open: true,
            heater_on: false,
            transmits_downstream: true,
            actively_flowing: false,
            source_energized: true,
        }
    }
}

fn rail_short_tag(hw: &HardwareGraphState, idx: i16) -> &'static str {
    if idx < 0 {
        return "28V";
    }
    let Some(id) = hw.power.rail_ids.get(idx as usize) else {
        return "28V";
    };
    if id.contains("12v") {
        "12V"
    } else if id.contains("5v") {
        "5V"
    } else if id.contains("3v3") {
        "3.3V"
    } else if id.contains("p15") {
        "+15V"
    } else if id.contains("m15") {
        "-15V"
    } else {
        "28V"
    }
}

fn bus_short_tag(hw: &HardwareGraphState, idx: i16) -> &'static str {
    if idx < 0 {
        return "--";
    }
    let Some(id) = hw.buses.ids.get(idx as usize) else {
        return "--";
    };
    if id.contains("can_a") {
        "CAN-A"
    } else if id.contains("can_b") {
        "CAN-B"
    } else if id.contains("spw") {
        "SpW"
    } else if id.contains("i2c") {
        "I2C"
    } else if id.contains("spi") {
        "SPI"
    } else if id.contains("422") {
        "422"
    } else if id.contains("tsn") {
        "TSN"
    } else {
        "BUS"
    }
}

fn rail_is_dead(hw: &HardwareGraphState, idx: i16) -> bool {
    idx >= 0
        && (idx as usize) < hw.power.rail_pgood.len()
        && !hw.power.rail_pgood[idx as usize]
}

pub fn evaluate_node(
    node_def: &CompiledNode,
    b: &CompiledNodeBinding,
    sys: &VehicleSystemsState,
    throttle: f32,
) -> LiveNodeData {
    let mut out = LiveNodeData::default();
    let hw = &sys.hardware;
    let p = &sys.propulsion;
    let s4 = &sys.stage4_telem;
    let batt = &sys.eps.battery;
    let dsn = &sys.comms.dsn;

    out.normally_open = node_def
        .def
        .params
        .get("norm")
        .map(|s| s.eq_ignore_ascii_case("NO"))
        .unwrap_or(true);
    if node_def.def.params.get("heater").is_some() {
        out.heater_on = sys.eps.breakers.get(&PowerBranchId::Heaters).map(|br| br.closed).unwrap_or(false);
    }

    match b.bind {
        ResolvedBind::PropCopvHe => {
            let p_bar = s4.copv_pressure_bar;
            out.fill_frac = (p_bar / 320.0).clamp(0.0, 1.0) as f32;
            out.state = if p_bar < 40.0 { SymbolState::Degraded } else { SymbolState::NominalIdle };
            let _ = write!(out.line1, "{p_bar:.0}b");
            let _ = write!(out.line2, "{:.0}K", s4.copv_temp_k);
            let _ = write!(out.tooltip_val, "{p_bar:.1}b {:.1}K {:.2}kg", s4.copv_temp_k, s4.copv_he_mass_kg);
            out.rail_tag = "MECH";
            out.bus_tag = "SPI";
        }
        ResolvedBind::PropRcsHe => {
            let p_bar = p.rcs_tank_pressure_bar;
            out.fill_frac = (p_bar / 280.0).clamp(0.0, 1.0) as f32;
            out.state = if p_bar < 25.0 { SymbolState::Degraded } else { SymbolState::NominalIdle };
            let _ = write!(out.line1, "{p_bar:.0}b");
            let _ = write!(out.line2, "{:.0}K", p.rcs_tank_temp_k);
            let _ = write!(out.tooltip_val, "{p_bar:.1}b {:.1}K {:.2}kg", p.rcs_tank_temp_k, p.rcs_prop_kg);
            out.rail_tag = "MECH";
        }
        ResolvedBind::PropLoxTank => {
            let f = p.lox.fill_fraction().clamp(0.0, 1.0) as f32;
            out.fill_frac = f;
            out.slosh_tilt = (p.slosh.disp_m[0] * 3.8).clamp(-0.35, 0.35) as f32;
            out.state = if p.lox.pressure_bar < 1.2 {
                SymbolState::Failed
            } else if throttle > 0.05 {
                SymbolState::ActiveFlow
            } else {
                SymbolState::NominalIdle
            };
            out.actively_flowing = throttle > 0.05;
            let _ = write!(out.line1, "{:.0}%", f * 100.0);
            let _ = write!(out.line2, "{:.2}b", p.lox.pressure_bar);
            let _ = write!(out.tooltip_val, "{:.1}% {:.2}b {:.1}K", f * 100.0, p.lox.pressure_bar, p.lox.temp_k);
            out.rail_tag = "MECH";
            out.bus_tag = "SPI";
        }
        ResolvedBind::PropLch4Tank => {
            let f = p.lch4.fill_fraction().clamp(0.0, 1.0) as f32;
            out.fill_frac = f;
            out.slosh_tilt = (p.slosh.disp_m[1] * 3.8).clamp(-0.35, 0.35) as f32;
            out.state = if p.lch4.pressure_bar < 1.2 {
                SymbolState::Failed
            } else if throttle > 0.05 {
                SymbolState::ActiveFlow
            } else {
                SymbolState::NominalIdle
            };
            out.actively_flowing = throttle > 0.05;
            let _ = write!(out.line1, "{:.0}%", f * 100.0);
            let _ = write!(out.line2, "{:.2}b", p.lch4.pressure_bar);
            let _ = write!(out.tooltip_val, "{:.1}% {:.2}b {:.1}K", f * 100.0, p.lch4.pressure_bar, p.lch4.temp_k);
            out.rail_tag = "MECH";
            out.bus_tag = "SPI";
        }
        ResolvedBind::PropTank(i) => {
            if let Some(t) = p.extra_tanks.get(i) {
                let f = (t.liquid_kg / (t.volume_m3 * 1000.0).max(1.0)).clamp(0.0, 1.0) as f32;
                out.fill_frac = f;
                out.state = if throttle > 0.05 { SymbolState::ActiveFlow } else { SymbolState::NominalIdle };
                let _ = write!(out.line1, "{:.0}%", f * 100.0);
                let _ = write!(out.line2, "{:.0}K", t.temp_k);
                let _ = write!(out.tooltip_val, "{:.1}kg {:.1}K", t.liquid_kg, t.temp_k);
            }
        }
        ResolvedBind::PropTankPrv(i) => {
            if let Some(t) = p.extra_tanks.get(i) {
                out.state = if t.pressure_bar > 4.2 { SymbolState::Open } else { SymbolState::Closed };
                let _ = write!(out.line1, "{:.1}b", t.pressure_bar);
                out.transmits_downstream = out.state == SymbolState::Open;
            }
        }
        ResolvedBind::PropTankIso(_) => {
            let op = p.pressurization.regulator_valve.is_passing();
            out.cmd_open = Some(op);
            out.sw_open = Some(op);
            out.state = if op { SymbolState::Open } else { SymbolState::Closed };
            out.transmits_downstream = op;
        }
        ResolvedBind::PropRegMain => {
            let op = p.pressurization.regulator_valve.is_passing();
            out.cmd_open = Some(op);
            out.sw_open = Some(op);
            out.transmits_downstream = op;
            out.actively_flowing = op && throttle > 0.05;
            out.state = if !op {
                SymbolState::Closed
            } else if throttle > 0.05 {
                SymbolState::ActiveFlow
            } else {
                SymbolState::Open
            };
            let _ = write!(out.line1, "{:.0}K", s4.copv_reg_outlet_temp_k);
            let _ = write!(out.tooltip_val, "JT {:.1}K P_out {:.2}b", s4.copv_reg_outlet_temp_k, p.lox.pressure_bar);
            out.rail_tag = "12V";
            out.bus_tag = "CAN-A";
        }
        ResolvedBind::PropRcsReg => {
            out.state = SymbolState::NominalIdle;
            out.transmits_downstream = p.rcs_tank_pressure_bar > 1.0;
            let _ = write!(out.line1, "{:.1}b", p.rcs_regulator_bar);
            let _ = write!(out.tooltip_val, "RCS REG {:.2}b", p.rcs_regulator_bar);
            out.rail_tag = "MECH";
        }
        ResolvedBind::PropRcsXfeed => {
            let op = sys.plumbing.crossfeed_open;
            out.cmd_open = Some(op);
            out.sw_open = Some(op);
            out.transmits_downstream = true;
            out.state = if op { SymbolState::Open } else { SymbolState::Closed };
            let _ = write!(out.tooltip_val, "XFEED {}", if op { "OPEN" } else { "CLSD" });
            out.rail_tag = "12V";
            out.bus_tag = "CAN-A";
        }
        ResolvedBind::PropHePurge => {
            let op = false;
            out.cmd_open = Some(op);
            out.sw_open = Some(op);
            out.transmits_downstream = false;
            out.state = SymbolState::Closed;
            out.tooltip_val.set_str("PURGE CLSD");
            out.rail_tag = "12V";
        }
        ResolvedBind::PropRcsQuad(q) => {
            let qi = q as usize;
            let op = p.rcs_quad_valves[qi].is_passing();
            let stuck = p.rcs_quad_stuck_open[qi];
            out.cmd_open = Some(op);
            out.sw_open = Some(op || stuck);
            out.state = if stuck {
                SymbolState::Failed
            } else if op {
                SymbolState::Open
            } else {
                SymbolState::Closed
            };
            let _ = write!(out.line1, "{}", if stuck { "STUCK" } else if op { "OPEN" } else { "ISOL" });
            let _ = write!(out.tooltip_val, "Q{qi} {}", if stuck { "STUCK-OPEN" } else if op { "ARMED" } else { "CLSD" });
            out.rail_tag = "12V";
            out.bus_tag = "CAN-A";
        }
        ResolvedBind::PropValve(i) if i < hw.valves.valve_ids.len() => {
            let cmd = hw.valves.valve_cmd_open[i] > 0.5;
            let sw = hw.valves.valve_microswitch_open[i];
            let mismatch = hw.valves.valve_mismatch_active[i];
            let jammed = hw.valves.valve_jammed[i];
            let frozen = hw.valves.valve_frozen[i];
            let ridx = hw.valves.valve_rail_idx[i];
            let bidx = hw.valves.valve_bus_idx[i];
            let r_dead = rail_is_dead(hw, ridx);
            let h_dead = hw.valves.valve_heater_tripped[i];
            out.rail_tag = rail_short_tag(hw, ridx);
            out.bus_tag = bus_short_tag(hw, bidx);
            out.heater_on = !h_dead && hw.valves.valve_trace_heater_w[i] > 0.1;
            out.cmd_open = Some(cmd);
            out.sw_open = Some(sw);
            out.transmits_downstream = hw.valves.valve_pintle_pos[i] > 0.15;
            out.actively_flowing = out.transmits_downstream && throttle > 0.05;
            out.state = if r_dead {
                SymbolState::InvalidXX
            } else if frozen {
                SymbolState::FreezeLock
            } else if mismatch {
                SymbolState::CmdSwMismatch
            } else if jammed {
                SymbolState::Failed
            } else if (hw.valves.valve_pintle_pos[i] - hw.valves.valve_cmd_open[i]).abs() > 0.15 {
                SymbolState::InTransit
            } else if out.actively_flowing {
                SymbolState::ActiveFlow
            } else if sw {
                SymbolState::Open
            } else {
                SymbolState::Closed
            };
            let _ = write!(out.line1, "{:.0}%", hw.valves.valve_pintle_pos[i] * 100.0);
            let _ = write!(out.tooltip_val, "P{:.0}% {:.2}A {:.0}K", hw.valves.valve_pintle_pos[i] * 100.0, hw.valves.valve_coil_current_a[i], hw.valves.valve_seat_temp_k[i]);
        }
        ResolvedBind::PropCheck(i) if i < hw.valves.cv_ids.len() => {
            let chatter = hw.valves.cv_chatter_active[i] || hw.valves.cv_chatter_fault[i];
            let open = hw.valves.cv_open[i];
            out.transmits_downstream = open;
            out.actively_flowing = open && throttle > 0.05;
            out.state = if chatter {
                SymbolState::Chatter
            } else if open {
                SymbolState::Open
            } else {
                SymbolState::Closed
            };
            let _ = write!(out.tooltip_val, "CHK {}", if chatter { "CHATTER" } else if open { "FWD" } else { "SEAT" });
            out.rail_tag = "MECH";
        }
        ResolvedBind::PropBurst(i) if i < hw.valves.bd_ids.len() => {
            let pop = hw.valves.bd_ruptured[i];
            out.state = if pop { SymbolState::Failed } else { SymbolState::NominalIdle };
            out.transmits_downstream = pop;
            let _ = write!(out.line1, "{:.0}b", hw.valves.bd_burst_p_bar[i]);
            let _ = write!(out.tooltip_val, "{:.1}/{:.0}b {}", hw.valves.bd_last_p_bar[i], hw.valves.bd_burst_p_bar[i], if pop { "POPPED" } else { "INTACT" });
            out.rail_tag = "MECH";
        }
        ResolvedBind::PropPrv(i) if i < hw.valves.prv_ids.len() => {
            let op = hw.valves.prv_open[i];
            out.transmits_downstream = op;
            out.actively_flowing = op && hw.valves.prv_vent_mdot_kg_s[i] > 1e-5;
            out.state = if op { SymbolState::Open } else { SymbolState::Closed };
            let _ = write!(out.line1, "{:.1}b", hw.valves.prv_crack_bar[i]);
            let _ = write!(out.tooltip_val, "CRK {:.2}b VENT {:.4}kg/s", hw.valves.prv_crack_bar[i], hw.valves.prv_vent_mdot_kg_s[i]);
            out.rail_tag = "MECH";
        }
        ResolvedBind::PropFilter(i) if i < hw.valves.flt_ids.len() => {
            let clog = hw.valves.flt_clog_factor[i];
            out.state = if clog > 0.6 { SymbolState::Degraded } else { SymbolState::NominalIdle };
            let _ = write!(out.tooltip_val, "dP {:.3}b clog {:.0}%", hw.valves.flt_dp_bar[i], clog * 100.0);
            out.rail_tag = "MECH";
        }
        ResolvedBind::PropHx(i) if i < hw.valves.hx_ids.len() => {
            out.state = if throttle > 0.05 { SymbolState::ActiveFlow } else { SymbolState::NominalIdle };
            out.actively_flowing = throttle > 0.05;
            let _ = write!(out.line1, "{:.0}K", hw.valves.hx_t_coolant_out_k[i]);
            let _ = write!(out.tooltip_val, "T_out {:.1}K Q {:.0}W", hw.valves.hx_t_coolant_out_k[i], hw.valves.hx_q_transfer_w[i]);
            out.rail_tag = "MECH";
        }
        ResolvedBind::PropVentPrv(is_stbd) => {
            let venting = if is_stbd {
                p.lox.manual_vent || p.lox.prv_open
            } else {
                p.lch4.manual_vent || p.lch4.prv_open
            };
            out.state = if venting { SymbolState::ActiveFlow } else { SymbolState::NominalIdle };
            out.actively_flowing = venting;
            let _ = write!(out.tooltip_val, "VENT {}", if venting { "OPEN" } else { "STBY" });
            out.rail_tag = "MECH";
        }
        ResolvedBind::PropEngine => {
            let throat = sys.thermal.temp_k(ThermalNodeId::Vr900Chamber);
            out.state = if throat > 1450.0 {
                SymbolState::Failed
            } else if throttle > 0.05 {
                SymbolState::ActiveFlow
            } else {
                SymbolState::NominalIdle
            };
            out.actively_flowing = throttle > 0.05;
            let _ = write!(out.line1, "{:.0}K", throat);
            let _ = write!(out.line2, "{:.0}%", throttle * 100.0);
            let _ = write!(out.tooltip_val, "THR {:.0}% T {:.0}K", throttle * 100.0, throat);
            out.rail_tag = "12V";
            out.bus_tag = "CAN-A";
        }
        ResolvedBind::PropChilldown => {
            let ok = s4.feedline_temp_k <= p.feedline_chilled_threshold_k;
            out.state = if ok { SymbolState::NominalIdle } else { SymbolState::Degraded };
            let _ = write!(out.line1, "{:.0}K", s4.feedline_temp_k);
            let _ = write!(out.tooltip_val, "CHILL {:.1}K", s4.feedline_temp_k);
        }
        ResolvedBind::ElecPv(i) if i < hw.power.pv_ids.len() => {
            let w = hw.power.pv_power_w[i];
            let byp = hw.power.pv_bypass_active_mask[i];
            out.actively_flowing = w > 1.0;
            out.source_energized = w > 0.5;
            out.state = if byp != 0 {
                SymbolState::Degraded
            } else if w > 1.0 {
                SymbolState::ActiveFlow
            } else {
                SymbolState::NominalIdle
            };
            let _ = write!(out.line1, "{w:.0}W {:.0}V", hw.power.pv_v_mppt[i]);
            let _ = write!(out.line2, "{:.1}V", hw.power.pv_v_mppt[i]);
            let _ = write!(out.tooltip_val, "{w:.1}W {:.1}V {:.2}A BYP:{byp:02b}", hw.power.pv_v_mppt[i], hw.power.pv_i_mppt[i]);
            out.rail_tag = "PV";
        }
        ResolvedBind::ElecPanel(_) => {
            let w = sys.eps.generator_w / 3.0;
            out.actively_flowing = w > 1.0;
            out.state = if w > 1.0 { SymbolState::ActiveFlow } else { SymbolState::NominalIdle };
            let _ = write!(out.line1, "{w:.0}W");
        }
        ResolvedBind::ElecMppt => {
            let w = sys.eps.generator_w;
            let eff = hw.power.chg_eff_live.first().copied().unwrap_or(0.96);
            out.actively_flowing = w > 1.0;
            out.state = if w > 1.0 { SymbolState::ActiveFlow } else { SymbolState::NominalIdle };
            let _ = write!(out.line1, "{w:.0}W");
            let _ = write!(out.line2, "{:.0}%", eff * 100.0);
            let _ = write!(out.tooltip_val, "{w:.1}W eff {:.1}%", eff * 100.0);
            out.rail_tag = "28V";
        }
        ResolvedBind::ElecBus28v => {
            let v = batt.bus_voltage_v;
            out.source_energized = v >= 16.0;
            out.actively_flowing = v >= 20.0 && sys.eps.total_load_w > 1.0;
            out.state = if v < 18.0 {
                SymbolState::InvalidXX
            } else if v < 24.0 {
                SymbolState::Degraded
            } else {
                SymbolState::ActiveFlow
            };
            let _ = write!(out.line1, "{v:.1} VDC");
            let _ = write!(out.tooltip_val, "{v:.2} VDC LOAD {:.0}W", sys.eps.total_load_w);
            out.rail_tag = "28V";
        }
        ResolvedBind::ElecContactor => {
            let st = hw.power.batt_contactor_state.first().copied().unwrap_or(2);
            let closed = st >= 1;
            out.transmits_downstream = closed;
            out.state = if st == 0 {
                SymbolState::Open
            } else if st == 1 {
                SymbolState::InTransit
            } else {
                SymbolState::Closed
            };
            let _ = write!(out.tooltip_val, "CNT ST:{st}");
            out.rail_tag = "28V";
        }
        ResolvedBind::ElecBms => {
            let soc = batt.soc * 100.0;
            let cold = batt.cold_charge_lockout && !batt.cold_charge_inhibit_override;
            let pltg = batt.plating_degradation_count;
            out.fill_frac = batt.soc.clamp(0.0, 1.0) as f32;
            out.state = if cold || pltg > 0 {
                SymbolState::Degraded
            } else if batt.cold_charge_inhibit_override {
                SymbolState::Open
            } else {
                SymbolState::NominalIdle
            };
            let _ = write!(out.line1, "{soc:.0}%");
            let _ = write!(out.line2, "{:.0}K P{pltg}", batt.temp_k);
            let _ = write!(out.tooltip_val, "SOC {soc:.1}% {:.1}K PLTG:{pltg}", batt.temp_k);
            out.rail_tag = "28V";
            out.bus_tag = "I2C";
        }
        ResolvedBind::ElecGnd => {
            out.state = SymbolState::NominalIdle;
            out.tooltip_val.set_str("CHASSIS GND RTN");
        }
        ResolvedBind::ElecRail(i) if i < hw.power.rail_ids.len() => {
            let v_nom = hw.power.rail_v_out_nom[i];
            let v_out = hw.power.rail_v_out[i];
            let i_out = hw.power.rail_i_out_a[i];
            let pgood = hw.power.rail_pgood[i];
            let short_g = hw.power.rail_short_to_gnd[i];
            let therm = hw.power.rail_thermal_tripped[i];
            let sel = hw.power.rail_sel_latched[i];
            out.source_energized = pgood;
            out.transmits_downstream = pgood;
            out.actively_flowing = pgood && i_out > 0.05;
            out.state = if short_g {
                SymbolState::Short
            } else if therm {
                SymbolState::Tripped
            } else if sel {
                SymbolState::Failed
            } else if !pgood {
                SymbolState::InvalidXX
            } else {
                SymbolState::NominalIdle
            };
            if pgood {
                let _ = write!(out.line1, "{v_out:.1}V");
                let _ = write!(out.line2, "{i_out:.2}A");
                let _ = write!(out.tooltip_val, "{v_out:.2}V {i_out:.2}A {:.0}K", hw.power.rail_temp_k[i]);
            } else {
                out.line1.set_str("XX");
                out.line2.set_str("NO DATA");
                let _ = write!(out.tooltip_val, "XX NOM {v_nom:.1}V DROP");
            }
            out.rail_tag = rail_short_tag(hw, i as i16);
        }
        ResolvedBind::ElecSspc(i) if i < hw.power.sspc_ids.len() => {
            let trip = hw.power.sspc_tripped[i];
            let closed = hw.power.sspc_closed[i];
            let cur = hw.power.sspc_current_a[i];
            out.transmits_downstream = closed && !trip;
            out.actively_flowing = closed && !trip && cur > 0.05;
            out.state = if trip {
                SymbolState::Tripped
            } else if !closed {
                SymbolState::Open
            } else {
                SymbolState::Closed
            };
            let _ = write!(out.line1, "{cur:.1}A");
            let _ = write!(out.tooltip_val, "{cur:.2}/{:.1}A I2t:{:.2}", hw.power.sspc_i_rated_a[i], hw.power.sspc_i2t_accum[i]);
            out.rail_tag = rail_short_tag(hw, hw.power.sspc_rail_idx[i]);
        }
        ResolvedBind::ElecBreaker(id) => {
            let (closed, tripped) = sys
                .eps
                .breakers
                .get(&id)
                .map(|br| (br.closed, br.auto_shed || br.fuse != sim::systems::FuseState::Intact))
                .unwrap_or((false, false));
            out.cmd_open = Some(!closed);
            out.sw_open = Some(!closed);
            out.transmits_downstream = closed && !tripped;
            out.state = if tripped {
                SymbolState::Tripped
            } else if closed {
                SymbolState::Closed
            } else {
                SymbolState::Open
            };
            let _ = write!(out.line1, "{}", if tripped { "TRIP" } else if closed { "CLSD" } else { "OPEN" });
            let _ = write!(out.tooltip_val, "PDU {} {}", if tripped { "TRIP" } else if closed { "CLOSED" } else { "OPEN" }, if id == PowerBranchId::BusTie { "GUARDED" } else { "" });
            out.rail_tag = "28V";
        }
        ResolvedBind::BusFcc(is_a) => {
            let safe = sys.eps.avionics_safe_mode;
            out.state = if safe {
                SymbolState::Degraded
            } else if is_a {
                SymbolState::ActiveFlow
            } else {
                SymbolState::NominalIdle
            };
            out.line1.set_str(sys.flight_computer.architecture_badge());
            let _ = write!(out.line2, "{}", if safe { "SAFE MODE" } else if is_a { "PRIMARY" } else { "REDUND" });
            let _ = write!(out.tooltip_val, "{} {}", sys.flight_computer.architecture_badge(), if safe { "SAFE" } else { "NOM" });
            out.rail_tag = "3.3V";
        }
        ResolvedBind::BusSup(i) if i < hw.power.sup_ids.len() => {
            let rst = hw.power.sup_reset_asserted[i];
            out.state = if rst { SymbolState::Failed } else { SymbolState::NominalIdle };
            let _ = write!(out.line1, "RST {}", hw.power.sup_reset_count[i]);
            let _ = write!(out.tooltip_val, "WDT {:.0}ms", hw.power.sup_watchdog_ms[i]);
            out.rail_tag = rail_short_tag(hw, hw.power.sup_rail_idx[i]);
        }
        ResolvedBind::BusClk(i) if i < hw.power.clk_ids.len() => {
            let f_mhz = hw.power.clk_freq_hz[i] / 1e6;
            out.state = SymbolState::NominalIdle;
            let _ = write!(out.line1, "{f_mhz:.0} MHz");
            let _ = write!(out.tooltip_val, "{f_mhz:.3} MHz");
            out.rail_tag = rail_short_tag(hw, hw.power.clk_rail_idx[i]);
        }
        ResolvedBind::BusBus(i) if i < hw.buses.ids.len() => {
            let ridx = hw.buses.rail_idx[i];
            let r_dead = rail_is_dead(hw, ridx);
            let bus_off = hw.buses.forced_bus_off[i] || hw.buses.can_state[i] == CanBusState::BusOff;
            let sda = hw.buses.i2c_sda_stuck[i];
            let no_term = !hw.buses.terminated_120_ohm[i]
                && matches!(hw.buses.protocol[i], sim::systems::hardware::BusProtocol::Can | sim::systems::hardware::BusProtocol::CanFd);
            let parity = hw.buses.rs422_parity_fault[i];
            let util = hw.buses.util_pct[i];
            out.source_energized = !r_dead;
            out.transmits_downstream = !r_dead && !bus_off;
            out.actively_flowing = !r_dead && !bus_off && util > 0.5;
            out.state = if r_dead {
                SymbolState::InvalidXX
            } else if bus_off || sda {
                SymbolState::Failed
            } else if no_term || parity || !hw.buses.bus_healthy[i] {
                SymbolState::Degraded
            } else {
                SymbolState::NominalIdle
            };
            if r_dead {
                out.line1.set_str("XX");
            } else {
                let _ = write!(out.line1, "{:.0}% E{}", util, hw.buses.error_frames[i]);
            }
            let _ = write!(out.tooltip_val, "{:.1}% TX{} TEC{} REC{}", util, hw.buses.frames_tx[i], hw.buses.tec[i], hw.buses.rec[i]);
            out.rail_tag = rail_short_tag(hw, ridx);
            out.bus_tag = bus_short_tag(hw, i as i16);
        }
        ResolvedBind::BusAct(i) if i < hw.actuators.ids.len() => {
            let ff = hw.actuators.fault_flags[i];
            let fold = hw.actuators.i2t_foldback_scale[i] < 0.99;
            let r_dead = rail_is_dead(hw, hw.actuators.rail_idx[i]);
            out.state = if r_dead {
                SymbolState::InvalidXX
            } else if (ff & FAULT_FET_SHORT) != 0 {
                SymbolState::Short
            } else if (ff & FAULT_THERMAL_TRIP) != 0 {
                SymbolState::Tripped
            } else if (ff & (FAULT_JAMMED_GEAR | FAULT_SHORT_GND | FAULT_OPEN_CIRCUIT | FAULT_OPEN_PHASE)) != 0 {
                SymbolState::Failed
            } else if (ff & FAULT_ENCODER_SLIP) != 0 || fold {
                SymbolState::Degraded
            } else {
                SymbolState::NominalIdle
            };
            let _ = write!(out.line1, "{:.0}%", hw.actuators.pwm_duty[i] * 100.0);
            let _ = write!(out.line2, "{:.2}A", hw.actuators.current_a[i]);
            let _ = write!(out.tooltip_val, "PWM {:.0}% {:.2}A {:.0}K", hw.actuators.pwm_duty[i] * 100.0, hw.actuators.current_a[i], hw.actuators.driver_temp_k[i]);
            out.rail_tag = rail_short_tag(hw, hw.actuators.rail_idx[i]);
            out.bus_tag = bus_short_tag(hw, hw.actuators.bus_idx[i]);
        }
        ResolvedBind::BusPyroBank(i) if i < hw.rf_pyro.bank_ids.len() => {
            let arm = hw.rf_pyro.bank_armed[i];
            out.state = if arm { SymbolState::Open } else { SymbolState::NominalIdle };
            let _ = write!(out.line1, "{:.1}V", hw.rf_pyro.bank_v_cap_v[i]);
            let _ = write!(out.line2, "{:.2}J", hw.rf_pyro.bank_energy_j[i]);
            let _ = write!(out.tooltip_val, "{:.1}V {:.2}J {}", hw.rf_pyro.bank_v_cap_v[i], hw.rf_pyro.bank_energy_j[i], if arm { "ARMED" } else { "SAFE" });
            out.rail_tag = rail_short_tag(hw, hw.rf_pyro.bank_rail_idx[i]);
        }
        ResolvedBind::BusPyroInit(i) if i < hw.rf_pyro.init_ids.len() => {
            let cont = hw.rf_pyro.init_continuity[i];
            let fired = hw.rf_pyro.init_fired[i];
            out.state = if fired {
                SymbolState::Open
            } else if matches!(cont, PyroContinuity::Short) {
                SymbolState::Short
            } else if matches!(cont, PyroContinuity::Open) {
                SymbolState::Failed
            } else {
                SymbolState::Closed
            };
            let _ = write!(out.line1, "{:.1}R", hw.rf_pyro.init_bw_live_ohm[i]);
            let _ = write!(out.tooltip_val, "{cont:?} {:.2}ohm", hw.rf_pyro.init_bw_live_ohm[i]);
        }
        ResolvedBind::BusAdc(i) if i < hw.power.adc_ids.len() => {
            let r_dead = rail_is_dead(hw, hw.power.adc_rail_idx[i]);
            out.state = if r_dead { SymbolState::InvalidXX } else { SymbolState::NominalIdle };
            let _ = write!(out.line1, "{}b", hw.power.adc_bits[i]);
            let _ = write!(out.tooltip_val, "{}b Vref {:.3}V", hw.power.adc_bits[i], hw.power.adc_v_ref_live[i]);
            out.rail_tag = rail_short_tag(hw, hw.power.adc_rail_idx[i]);
            out.bus_tag = "SPI";
        }
        ResolvedBind::BusXdcr(i) if i < hw.transducers.ids.len() => {
            let sh = hw.transducers.short_to_gnd[i];
            let op = hw.transducers.open_circuit[i];
            let st = hw.transducers.stale[i];
            let r_dead = rail_is_dead(hw, hw.transducers.rail_idx[i]);
            out.state = if r_dead {
                SymbolState::InvalidXX
            } else if sh {
                SymbolState::Short
            } else if op {
                SymbolState::Failed
            } else if st {
                SymbolState::Degraded
            } else {
                SymbolState::NominalIdle
            };
            let v = hw.transducers.routed_val[i];
            if r_dead || op || sh {
                out.line1.set_str("XX");
            } else {
                let _ = write!(out.line1, "{v:.1}");
            }
            let _ = write!(out.tooltip_val, "VAL {v:.2} ADC {}", hw.transducers.adc_code[i]);
            out.rail_tag = rail_short_tag(hw, hw.transducers.rail_idx[i]);
            out.bus_tag = bus_short_tag(hw, hw.transducers.bus_idx[i]);
        }
        ResolvedBind::CommTxRx => {
            let on = !matches!(sys.comms.tx_mode, sim::systems::CommsTxMode::Standby);
            out.state = if on { SymbolState::ActiveFlow } else { SymbolState::NominalIdle };
            out.actively_flowing = on;
            out.line1.set_str(sys.comms.band.short_code());
            out.line2.set_str("RHCP");
            let _ = write!(out.tooltip_val, "{} {:?} {:?} ", sys.comms.band.short_code(), sys.comms.tx_mode, sys.comms.link_state);
            out.rail_tag = "12V";
        }
        ResolvedBind::CommAmp(i) if i < hw.rf_pyro.amp_ids.len() => {
            let r_dead = rail_is_dead(hw, hw.rf_pyro.amp_rail_idx[i]);
            let p_out = hw.rf_pyro.amp_p_rf_out_w[i];
            out.state = if r_dead {
                SymbolState::InvalidXX
            } else if hw.rf_pyro.amp_in_compression[i] {
                SymbolState::Degraded
            } else if p_out > 0.5 {
                SymbolState::ActiveFlow
            } else {
                SymbolState::NominalIdle
            };
            out.actively_flowing = !r_dead && p_out > 0.5;
            if r_dead {
                out.line1.set_str("XX");
            } else {
                let _ = write!(out.line1, "{p_out:.1}W");
            }
            let _ = write!(out.tooltip_val, "RF {p_out:.1}W DC {:.1}W", hw.rf_pyro.amp_p_dc_in_w[i]);
            out.rail_tag = rail_short_tag(hw, hw.rf_pyro.amp_rail_idx[i]);
        }
        ResolvedBind::CommLna(i) if i < hw.rf_pyro.lna_ids.len() => {
            let lk = hw.rf_pyro.lna_carrier_locked[i];
            out.state = if lk { SymbolState::ActiveFlow } else { SymbolState::Degraded };
            let _ = write!(out.line1, "{:.2}dB", hw.rf_pyro.lna_nf_live_db[i]);
            let _ = write!(out.tooltip_val, "NF {:.2}dB Tsys {:.0}K", hw.rf_pyro.lna_nf_live_db[i], hw.rf_pyro.lna_t_sys_k[i]);
            out.rail_tag = "5V";
        }
        ResolvedBind::CommRfSw => {
            out.state = SymbolState::NominalIdle;
            let _ = write!(out.line1, "{:.2}dB", hw.rf_pyro.sw_insertion_loss_db);
            let _ = write!(out.tooltip_val, "LOSS {:.2}dB", hw.rf_pyro.sw_insertion_loss_db);
            out.rail_tag = "12V";
        }
        ResolvedBind::CommWaveguide => {
            out.state = SymbolState::NominalIdle;
            let _ = write!(out.line1, "{:.2}dB", hw.rf_pyro.wg_total_loss_db);
            let _ = write!(out.tooltip_val, "WG LOSS {:.2}dB", hw.rf_pyro.wg_total_loss_db);
        }
        ResolvedBind::CommHga => {
            let active = !sys.comms.hga_body_masked && !sys.comms.hga_gimbal_limited;
            out.state = if sys.comms.hga_gimbal_jammed {
                SymbolState::Failed
            } else if active {
                SymbolState::ActiveFlow
            } else {
                SymbolState::Unpowered
            };
            let _ = write!(out.line1, "{:.1}dBi", sys.comms.hga_gain_dbi);
            let _ = write!(out.tooltip_val, "HGA {:.1}dBi err {:.1}deg", sys.comms.hga_gain_dbi, sys.comms.pointing_error_deg);
        }
        ResolvedBind::CommLga => {
            let fallback = sys.comms.hga_body_masked || sys.comms.hga_gimbal_limited;
            out.state = if fallback { SymbolState::ActiveFlow } else { SymbolState::NominalIdle };
            let _ = write!(out.line1, "{:.1}dBi", sys.comms.lga_gain_dbi);
            let _ = write!(out.tooltip_val, "4xLGA RHCP {:.1}dBi", sys.comms.lga_gain_dbi);
        }
        ResolvedBind::CommDsn => {
            let live = !sys.comms.earth_occulted && dsn.link_margin_db > -20.0;
            out.state = if !live {
                SymbolState::InvalidXX
            } else if dsn.link_margin_db < 3.0 {
                SymbolState::Degraded
            } else {
                SymbolState::ActiveFlow
            };
            if live {
                let _ = write!(out.line1, "{:.1}dB", dsn.link_margin_db);
            } else {
                out.line1.set_str("LOS");
            }
            let _ = write!(out.line2, "{}", if dsn.active_station_id.is_empty() { "DSN" } else { &dsn.active_station_id });
            let _ = write!(out.tooltip_val, "MARG {:.1}dB SNR {:.1}dB", dsn.link_margin_db, dsn.snr_db);
        }
        ResolvedBind::CommLink => {
            let live = !sys.comms.earth_occulted && dsn.link_margin_db > -20.0;
            out.actively_flowing = live;
            out.source_energized = live;
            out.state = if live { SymbolState::ActiveFlow } else { SymbolState::InvalidXX };
        }
        _ => {
            out.state = SymbolState::NominalIdle;
            if node_def.def.symbol == SymbolKind::InstrumentBubble {
                out.line1.set_str("--");
            }
        }
    }

    out
}

/// Fixed-capacity zero-alloc energization & flow propagation across `CompiledDiagram`.
pub fn propagate_energization_and_flow(
    diagram: &CompiledDiagram,
    edge_status_binds: &[ResolvedBind],
    comm_link_live: bool,
    node_data: &mut [LiveNodeData; MAX_DIAGRAM_NODES],
    edge_energized: &mut [bool; 256],
    edge_flow: &mut [bool; 256],
) {
    let n_nodes = diagram.nodes.len().min(MAX_DIAGRAM_NODES);
    let n_edges = diagram.edges.len().min(256);

    let mut energized = [true; MAX_DIAGRAM_NODES];
    for i in 0..n_nodes {
        if matches!(node_data[i].state, SymbolState::InvalidXX | SymbolState::Unpowered) || !node_data[i].source_energized {
            energized[i] = false;
        }
    }

    // 3 relaxation passes propagate shutdown downstream cleanly with zero allocations.
    for _ in 0..3 {
        for ei in 0..n_edges {
            let e = &diagram.edges[ei];
            let Some(u) = e.from_node_idx else { continue };
            let Some(v) = e.to_node_idx else { continue };
            if u >= n_nodes || v >= n_nodes {
                continue;
            }
            if edge_status_binds.get(ei) == Some(&ResolvedBind::CommLink) && !comm_link_live {
                edge_energized[ei] = false;
                edge_flow[ei] = false;
                continue;
            }
            let src_ok = energized[u] && node_data[u].transmits_downstream;
            if !src_ok {
                edge_energized[ei] = false;
                edge_flow[ei] = false;
                // Only demote destination if ALL its upstream edges are off (except busbar/engine sinks)
                if diagram.nodes[v].upstream_edges.len() == 1
                    && !matches!(diagram.nodes[v].def.symbol, SymbolKind::GroundReturn | SymbolKind::BusTrunk | SymbolKind::InstrumentBubble)
                {
                    if node_data[v].state == SymbolState::NominalIdle {
                        node_data[v].state = SymbolState::Unpowered;
                    }
                    energized[v] = false;
                }
            } else {
                edge_energized[ei] = true;
                edge_flow[ei] = node_data[u].actively_flowing || node_data[v].actively_flowing;
            }
        }
    }
}

pub fn execute_control(ctrl: ResolvedControl, sys: &mut VehicleSystemsState) {
    match ctrl {
        ResolvedControl::None => {}
        ResolvedControl::PropHeRegToggle => {
            let cur = sys.propulsion.pressurization.regulator_valve.is_passing();
            sys.set_he_regulator_valve(!cur);
        }
        ResolvedControl::PropManualVentToggle => {
            let cur = sys.propulsion.lox.manual_vent;
            sys.command_manual_vent(!cur);
        }
        ResolvedControl::PropChilldownToggle => {
            let cur = sys.propulsion.chilldown_active;
            sys.command_chilldown(!cur);
        }
        ResolvedControl::PropXfeedToggle => {
            let cur = sys.plumbing.crossfeed_open;
            sys.plumbing.set_crossfeed(!cur);
        }
        ResolvedControl::PropRcsQuadToggle(q) => {
            let qi = q as usize;
            let cur = sys.propulsion.rcs_quad_valves[qi].is_passing();
            sys.set_rcs_quad_valve(qi, !cur);
        }
        ResolvedControl::ElecBmsOvrdToggle => {
            sys.eps.battery.cold_charge_inhibit_override = !sys.eps.battery.cold_charge_inhibit_override;
        }
        ResolvedControl::ElecBreakerToggle(id) => {
            let cur = sys.eps.breakers.get(&id).map(|b| b.closed).unwrap_or(false);
            sys.set_breaker(id, !cur);
        }
        ResolvedControl::CommAntToggle => {
            let next = match sys.comms.antenna_mode {
                sim::systems::AntennaMode::Hga => sim::systems::AntennaMode::Lga,
                sim::systems::AntennaMode::Lga => sim::systems::AntennaMode::Hga,
            };
            sys.set_antenna_mode(next);
        }
        ResolvedControl::CommTxToggle => {
            let next = match sys.comms.tx_mode {
                sim::systems::CommsTxMode::Standby => sim::systems::CommsTxMode::HighRateTx,
                _ => sim::systems::CommsTxMode::Standby,
            };
            sys.set_tx_mode(next);
        }
    }
}
